use std::collections::VecDeque;
use std::f32::consts::{PI, TAU};
use std::io::BufRead;
use std::net::SocketAddr;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use eframe::egui::{
    self, Align2, Color32, CornerRadius, FontId, Mesh, Painter, Pos2, Rect, Sense, Shape, Stroke,
    StrokeKind, Vec2,
};

use crate::control::{open_telemetry_stream, send_control_command};
use crate::presets::{resolve_preset, PRESETS};
use crate::scsi::DriveEngine;
use crate::telemetry::{OpState, TelemetryHub, TelemetrySnapshot};

/// Data source powering the native visualizer window.
pub enum VizBackend {
    /// Connect to a running `spindlesim` process over its local loopback control socket.
    Remote { control_addr: SocketAddr },
    /// Attach directly to an in-process `spindlesim --viz` instance without locking `DriveEngine` for reads.
    Local {
        telemetry: Arc<TelemetryHub>,
        engine: Arc<Mutex<DriveEngine>>,
        cache_mb_override: Option<usize>,
        shutdown: Arc<AtomicBool>,
    },
}

/// Launch the native mechanical hard drive visualizer window on the main thread.
pub fn run_visualizer(backend: VizBackend) -> Result<(), String> {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("spindlesim — Mechanical HDD Visualizer")
            .with_inner_size([520.0, 720.0])
            .with_min_inner_size([380.0, 540.0])
            .with_resizable(true),
        ..Default::default()
    };

    eframe::run_native(
        "spindlesim",
        options,
        Box::new(move |cc| {
            configure_theme(&cc.egui_ctx);
            Ok(Box::new(SpindleVizApp::new(backend)))
        }),
    )
    .map_err(|err| format!("failed to launch visualizer window: {err}"))
}

fn configure_theme(ctx: &egui::Context) {
    let mut visuals = egui::Visuals::dark();
    visuals.window_fill = Color32::from_rgb(11, 13, 17);
    visuals.panel_fill = Color32::from_rgb(11, 13, 17);
    visuals.extreme_bg_color = Color32::from_rgb(15, 18, 24);
    ctx.set_visuals(visuals);
}

#[derive(Clone)]
struct TrackFlash {
    radial_pos: f32,
    is_write: bool,
    created_at: Instant,
}

enum SourceHandle {
    Remote {
        control_addr: SocketAddr,
        latest: Arc<Mutex<Option<TelemetrySnapshot>>>,
        connected: Arc<AtomicBool>,
        stop: Arc<AtomicBool>,
    },
    Local {
        telemetry: Arc<TelemetryHub>,
        engine: Arc<Mutex<DriveEngine>>,
        cache_mb_override: Option<usize>,
        shutdown: Arc<AtomicBool>,
    },
}

impl SourceHandle {
    fn from_backend(backend: VizBackend) -> Self {
        match backend {
            VizBackend::Remote { control_addr } => {
                let latest = Arc::new(Mutex::new(None));
                let connected = Arc::new(AtomicBool::new(false));
                let stop = Arc::new(AtomicBool::new(false));

                let latest_bg = Arc::clone(&latest);
                let connected_bg = Arc::clone(&connected);
                let stop_bg = Arc::clone(&stop);

                thread::spawn(move || {
                    while !stop_bg.load(Ordering::Relaxed) {
                        match open_telemetry_stream(control_addr, 60) {
                            Ok(mut reader) => {
                                connected_bg.store(true, Ordering::Relaxed);
                                let mut line = String::new();
                                while !stop_bg.load(Ordering::Relaxed) {
                                    line.clear();
                                    match reader.read_line(&mut line) {
                                        Ok(0) => break,
                                        Ok(_) => {
                                            if let Ok(snap) = TelemetrySnapshot::from_json(&line) {
                                                if let Ok(mut guard) = latest_bg.lock() {
                                                    *guard = Some(snap);
                                                }
                                            }
                                        }
                                        Err(err)
                                            if err.kind() == std::io::ErrorKind::WouldBlock
                                                || err.kind() == std::io::ErrorKind::TimedOut =>
                                        {
                                            continue;
                                        }
                                        Err(_) => break,
                                    }
                                }
                                connected_bg.store(false, Ordering::Relaxed);
                            }
                            Err(_) => {
                                connected_bg.store(false, Ordering::Relaxed);
                                thread::sleep(Duration::from_millis(350));
                            }
                        }
                    }
                });

                Self::Remote {
                    control_addr,
                    latest,
                    connected,
                    stop,
                }
            }
            VizBackend::Local {
                telemetry,
                engine,
                cache_mb_override,
                shutdown,
            } => Self::Local {
                telemetry,
                engine,
                cache_mb_override,
                shutdown,
            },
        }
    }

    fn poll_snapshot(&self) -> (Option<TelemetrySnapshot>, bool) {
        match self {
            Self::Remote {
                latest, connected, ..
            } => {
                let is_conn = connected.load(Ordering::Relaxed);
                let snap = latest.lock().ok().and_then(|g| g.clone());
                (snap, is_conn)
            }
            Self::Local { telemetry, .. } => (Some(telemetry.snapshot()), true),
        }
    }

    fn request_preset_switch(&self, preset_id: &'static str) {
        match self {
            Self::Remote { control_addr, .. } => {
                let addr = *control_addr;
                thread::spawn(move || {
                    let _ = send_control_command(addr, &format!("SWITCH {preset_id}"));
                });
            }
            Self::Local {
                engine,
                cache_mb_override,
                ..
            } => {
                let engine = Arc::clone(engine);
                let cache_override = *cache_mb_override;
                thread::spawn(move || {
                    if let Some(preset) = resolve_preset(preset_id) {
                        if let Ok(mut eng) = engine.lock() {
                            eng.switch_preset(preset, cache_override);
                        }
                    }
                });
            }
        }
    }

    fn request_turbo_toggle(&self) {
        match self {
            Self::Remote { control_addr, .. } => {
                let addr = *control_addr;
                thread::spawn(move || {
                    let _ = send_control_command(addr, "TURBO TOGGLE");
                });
            }
            Self::Local { telemetry, .. } => {
                telemetry.toggle_turbo();
            }
        }
    }

    fn shutdown_on_close(&self) {
        match self {
            Self::Remote { stop, .. } => {
                stop.store(true, Ordering::Relaxed);
            }
            Self::Local { shutdown, .. } => {
                shutdown.store(true, Ordering::SeqCst);
            }
        }
    }
}

struct SpindleVizApp {
    source: SourceHandle,
    last_frame: Instant,
    visual_angle_rad: f32,
    smooth_radial: f32,
    last_read_pulse: u64,
    last_write_pulse: u64,
    flashes: VecDeque<TrackFlash>,
    status_toast: Option<(String, Instant)>,
}

impl SpindleVizApp {
    fn new(backend: VizBackend) -> Self {
        Self {
            source: SourceHandle::from_backend(backend),
            last_frame: Instant::now(),
            visual_angle_rad: 0.0,
            smooth_radial: 1.0, // start parked on inner landing zone
            last_read_pulse: 0,
            last_write_pulse: 0,
            flashes: VecDeque::with_capacity(24),
            status_toast: None,
        }
    }

    fn switch_preset(&mut self, index: usize) {
        if let Some(preset) = PRESETS.get(index) {
            self.source.request_preset_switch(preset.id);
            self.status_toast = Some((format!("Switching to {}", preset.display_name), Instant::now()));
        }
    }

    fn toggle_turbo(&mut self, currently_on: bool) {
        self.source.request_turbo_toggle();
        let msg = if currently_on {
            "Host SSD Turbo OFF — vintage timing resumed"
        } else {
            "Host SSD Turbo ON — full host SSD speed"
        };
        self.status_toast = Some((msg.to_string(), Instant::now()));
    }

    fn update_animation(&mut self, snap: Option<&TelemetrySnapshot>, now: Instant) {
        let dt = now
            .duration_since(self.last_frame)
            .as_secs_f32()
            .clamp(0.001, 0.1);
        self.last_frame = now;

        if let Some(s) = snap {
            // Smooth, alias-free platter rotation scaled directly by live RPM:
            // At low RPM (spin-up/down), closely tracks physical revolutions; at 5400/7200 RPM,
            // runs at a crisp visually readable angular speed proportional to RPM so 7200 RPM
            // is unmistakably faster than 5400 RPM without 60 Hz stroboscopic aliasing.
            let rpm = s.rpm as f32;
            let visual_rps = if rpm < 1.0 {
                0.0
            } else {
                let norm = (rpm / 7200.0).clamp(0.0, 2.0);
                // Smooth curve: 0..4.15 visual rev/s at 7200 RPM, ~3.11 rev/s at 5400 RPM.
                norm * 4.15
            };
            self.visual_angle_rad = (self.visual_angle_rad + visual_rps * TAU * dt).rem_euclid(TAU);

            // Smoothly track actuator radial position (parked -> 1.08 inner landing zone).
            let desired_radial = if matches!(s.op_state, OpState::Parked | OpState::SpinDown) {
                1.08
            } else {
                s.radial_pos as f32
            };
            let alpha = 1.0 - (-dt * 38.0).exp();
            self.smooth_radial += (desired_radial - self.smooth_radial) * alpha;

            // Capture read/write pulses for glowing track highlights.
            if s.read_pulse > self.last_read_pulse {
                self.last_read_pulse = s.read_pulse;
                self.push_flash(s.last_io_radial as f32, false, now);
            }
            if s.write_pulse > self.last_write_pulse {
                self.last_write_pulse = s.write_pulse;
                self.push_flash(s.last_io_radial as f32, true, now);
            }
        } else {
            // Gently park arm when disconnected.
            let alpha = 1.0 - (-dt * 8.0).exp();
            self.smooth_radial += (1.08 - self.smooth_radial) * alpha;
        }

        // Expire old track flashes after 620 ms.
        while let Some(front) = self.flashes.front() {
            if now.duration_since(front.created_at).as_secs_f32() > 0.62 {
                self.flashes.pop_front();
            } else {
                break;
            }
        }
    }

    fn push_flash(&mut self, radial_pos: f32, is_write: bool, now: Instant) {
        if self.flashes.len() >= 18 {
            self.flashes.pop_front();
        }
        self.flashes.push_back(TrackFlash {
            radial_pos: radial_pos.clamp(0.0, 1.0),
            is_write,
            created_at: now,
        });
    }
}

impl eframe::App for SpindleVizApp {
    fn on_exit(&mut self, _gl: Option<&eframe::glow::Context>) {
        self.source.shutdown_on_close();
    }

    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        let now = Instant::now();
        let (snap_opt, connected) = self.source.poll_snapshot();
        let turbo_on = snap_opt.as_ref().map(|s| s.turbo).unwrap_or(false);

        // Keyboard shortcuts: 1-4 for preset switching, T for Host SSD Turbo toggle.
        ctx.input(|i| {
            if i.key_pressed(egui::Key::Num1) {
                self.switch_preset(0);
            } else if i.key_pressed(egui::Key::Num2) {
                self.switch_preset(1);
            } else if i.key_pressed(egui::Key::Num3) {
                self.switch_preset(2);
            } else if i.key_pressed(egui::Key::Num4) {
                self.switch_preset(3);
            } else if i.key_pressed(egui::Key::T) {
                self.toggle_turbo(turbo_on);
            }
        });

        self.update_animation(snap_opt.as_ref(), now);

        egui::CentralPanel::default()
            .frame(egui::Frame::new().fill(Color32::from_rgb(11, 13, 17)).inner_margin(12.0))
            .show(ui, |ui| {
                let avail = ui.available_size();
                let dock_height = 198.0f32.min(avail.y * 0.39).max(174.0);
                let canvas_height = (avail.y - dock_height - 10.0).max(200.0);

                // Top section: Mechanical HDD cutaway canvas.
                let (canvas_rect, _resp) = ui.allocate_exact_size(
                    Vec2::new(avail.x, canvas_height),
                    Sense::hover(),
                );
                draw_hdd_cutaway(
                    ui.painter_at(canvas_rect),
                    canvas_rect,
                    snap_opt.as_ref(),
                    connected,
                    self.visual_angle_rad,
                    self.smooth_radial,
                    &self.flashes,
                    now,
                );

                ui.add_space(10.0);

                // Bottom section: Compact iOS-inspired telemetry, preset & Host SSD turbo dock.
                match draw_telemetry_dock(
                    ui,
                    snap_opt.as_ref(),
                    connected,
                    self.status_toast.as_ref(),
                    now,
                ) {
                    DockAction::SwitchPreset(idx) => self.switch_preset(idx),
                    DockAction::ToggleTurbo => self.toggle_turbo(turbo_on),
                    DockAction::None => {}
                }
            });

        // Drive smooth 60 FPS animation.
        ctx.request_repaint_after(Duration::from_millis(16));
    }
}

/// Exact circle-circle intersection solver for the pivoting actuator arm tip.
/// Returns the world-space position of the read/write head slider on track radius `r_track`.
pub fn solve_actuator_head_pos(
    platter_center: Pos2,
    pivot: Pos2,
    arm_len: f32,
    r_track: f32,
) -> Pos2 {
    let dx = platter_center.x - pivot.x;
    let dy = platter_center.y - pivot.y;
    let d = (dx * dx + dy * dy).sqrt().max(1e-3);
    let r = r_track.clamp((d - arm_len).abs() + 1.0, d + arm_len - 1.0);

    let a = (arm_len * arm_len - r * r + d * d) / (2.0 * d);
    let h_sq = (arm_len * arm_len - a * a).max(0.0);
    let h = h_sq.sqrt();

    let ux = dx / d;
    let uy = dy / d;
    let mid_x = pivot.x + a * ux;
    let mid_y = pivot.y + a * uy;

    // Choose the intersection on the right/lower side of the pivot-to-center line
    // so the arm sweeps naturally across the lower-right platter surface.
    let cand1 = Pos2::new(mid_x - h * uy, mid_y + h * ux);
    let cand2 = Pos2::new(mid_x + h * uy, mid_y - h * ux);
    if cand1.x >= cand2.x {
        cand1
    } else {
        cand2
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_hdd_cutaway(
    painter: Painter,
    bounds: Rect,
    snap: Option<&TelemetrySnapshot>,
    connected: bool,
    visual_angle_rad: f32,
    smooth_radial: f32,
    flashes: &VecDeque<TrackFlash>,
    now: Instant,
) {
    // Fit authentic 3.5-inch HDD top-down proportions (width : height = 1.0 : 1.06) inside bounds.
    let aspect = 1.0 / 1.06;
    let (cw, ch) = if bounds.width() / bounds.height() > aspect {
        (bounds.height() * aspect, bounds.height())
    } else {
        (bounds.width(), bounds.width() / aspect)
    };
    let chassis = Rect::from_center_size(bounds.center(), Vec2::new(cw, ch));
    let rounding = cw * 0.055;

    // Outer ambient shadow.
    painter.rect_filled(
        chassis.translate(Vec2::new(0.0, 5.0)).expand(2.0),
        CornerRadius::same(rounding as u8),
        Color32::from_rgba_unmultiplied(0, 0, 0, 120),
    );

    // Dark brushed-aluminum outer chassis body (smooth machined metallic fill, no edge scalloping).
    painter.rect_filled(
        chassis,
        CornerRadius::same(rounding as u8),
        Color32::from_rgb(35, 40, 49),
    );
    // Subtle top metallic specular wash.
    let top_sheen = Rect::from_min_max(
        chassis.min + Vec2::new(1.5, 1.5),
        Pos2::new(chassis.right() - 1.5, chassis.top() + ch * 0.36),
    );
    painter.rect_filled(
        top_sheen,
        CornerRadius {
            nw: (rounding as u8).saturating_sub(1),
            ne: (rounding as u8).saturating_sub(1),
            sw: 0,
            se: 0,
        },
        Color32::from_rgba_unmultiplied(255, 255, 255, 9),
    );

    // Subtle horizontal brushed-aluminum grain lines clipped inside the chassis bezel.
    let grain_step = (ch / 56.0).max(4.0);
    let mut gy = chassis.top() + rounding * 0.55;
    while gy < chassis.bottom() - rounding * 0.55 {
        let alpha = if ((gy as i32) % 3) == 0 { 9 } else { 4 };
        painter.line_segment(
            [Pos2::new(chassis.left() + 3.0, gy), Pos2::new(chassis.right() - 3.0, gy)],
            Stroke::new(1.0, Color32::from_rgba_unmultiplied(255, 255, 255, alpha)),
        );
        gy += grain_step;
    }

    // Outer machined aluminum chamfer border.
    painter.rect_stroke(
        chassis,
        CornerRadius::same(rounding as u8),
        Stroke::new(1.5, Color32::from_rgba_unmultiplied(185, 198, 220, 52)),
        StrokeKind::Inside,
    );

    // Recessed dark anodized interior cavity.
    let cavity = chassis.shrink(cw * 0.055);
    let cavity_rounding = rounding * 0.72;
    painter.rect_filled(
        cavity,
        CornerRadius::same(cavity_rounding as u8),
        Color32::from_rgb(13, 16, 22),
    );
    painter.rect_stroke(
        cavity,
        CornerRadius::same(cavity_rounding as u8),
        Stroke::new(1.2, Color32::from_rgba_unmultiplied(0, 0, 0, 170)),
        StrokeKind::Inside,
    );

    // Platter & actuator layout inside the chassis.
    let platter_center = Pos2::new(chassis.center().x, chassis.top() + ch * 0.435);
    let platter_r = cw * 0.395;
    let r_outer = platter_r * 0.935;
    let r_inner = platter_r * 0.355;
    let hub_r = platter_r * 0.255;
    let pivot = Pos2::new(chassis.left() + cw * 0.245, chassis.bottom() - ch * 0.195);
    let arm_len = cw * 0.425;

    // Subtle cast-aluminum circular shroud wall around the platter cavity.
    painter.circle_filled(
        platter_center,
        platter_r + cw * 0.022,
        Color32::from_rgb(18, 22, 29),
    );
    painter.circle_stroke(
        platter_center,
        platter_r + cw * 0.022,
        Stroke::new(1.2, Color32::from_rgba_unmultiplied(255, 255, 255, 18)),
    );

    // Subtle stamped serial/era engraving in bottom-right interior corner of chassis.
    let (label_text, label_color) = match snap {
        Some(s) if s.turbo => (
            "HOST SSD TURBO".to_string(),
            Color32::from_rgba_unmultiplied(52, 211, 153, 215),
        ),
        Some(s) => (
            format!("{} RPM", s.target_rpm.round() as u32),
            Color32::from_rgba_unmultiplied(150, 165, 188, 95),
        ),
        None => (
            "STANDBY".to_string(),
            Color32::from_rgba_unmultiplied(150, 165, 188, 95),
        ),
    };
    painter.text(
        Pos2::new(cavity.right() - cw * 0.03, cavity.bottom() - cw * 0.03),
        Align2::RIGHT_BOTTOM,
        label_text,
        FontId::monospace((cw * 0.026).clamp(9.0, 13.0)),
        label_color,
    );

    // Draw spinning metallic platter with anisotropic radial sheen.
    let live_rpm = snap.map(|s| s.rpm as f32).unwrap_or(0.0);
    draw_metallic_platter(
        &painter,
        platter_center,
        platter_r,
        visual_angle_rad,
        live_rpm,
    );

    // Draw subtle 16 ZBR zone rings & highlight active ZBR zone.
    let total_zones = snap.map(|s| s.total_zones).unwrap_or(16).max(1);
    let active_zone = snap.map(|s| s.active_zone).unwrap_or(0);
    let is_spinning = snap
        .map(|s| !matches!(s.op_state, OpState::Parked))
        .unwrap_or(false);

    for z in 0..=total_zones {
        let frac = z as f32 / total_zones as f32;
        let rz = r_outer - frac * (r_outer - r_inner);
        painter.circle_stroke(
            platter_center,
            rz,
            Stroke::new(0.8, Color32::from_rgba_unmultiplied(255, 255, 255, 14)),
        );
    }

    if is_spinning && active_zone < total_zones {
        let f0 = active_zone as f32 / total_zones as f32;
        let f1 = (active_zone + 1) as f32 / total_zones as f32;
        let rz_mid = r_outer - 0.5 * (f0 + f1) * (r_outer - r_inner);
        let band_w = ((r_outer - r_inner) / total_zones as f32).max(1.5);
        painter.circle_stroke(
            platter_center,
            rz_mid,
            Stroke::new(band_w, Color32::from_rgba_unmultiplied(56, 189, 248, 16)),
        );
    }

    // Subtle target-cylinder ghost ring during active seeks.
    if let Some(s) = snap {
        if s.op_state == OpState::Seek && (s.target_radial_pos as f32 - smooth_radial).abs() > 0.015
        {
            let r_target = r_outer - (s.target_radial_pos as f32) * (r_outer - r_inner);
            painter.circle_stroke(
                platter_center,
                r_target,
                Stroke::new(1.2, Color32::from_rgba_unmultiplied(148, 163, 184, 75)),
            );
        }
    }

    // Draw glowing read (cyan) / write (amber) track highlights originating directly from the head contact point.
    for flash in flashes {
        let age = now.duration_since(flash.created_at).as_secs_f32();
        let fade = (1.0 - age / 0.62).clamp(0.0, 1.0);
        let fade_sq = fade * fade;
        let r_track = r_outer - flash.radial_pos * (r_outer - r_inner);
        let flash_head = solve_actuator_head_pos(platter_center, pivot, arm_len, r_track);
        let contact_angle = (flash_head.y - platter_center.y).atan2(flash_head.x - platter_center.x);
        let (r, g, b) = if flash.is_write {
            (245u8, 158u8, 11u8) // Amber write
        } else {
            (34u8, 211u8, 238u8) // Cyan read
        };

        // Soft full-track halo.
        painter.circle_stroke(
            platter_center,
            r_track,
            Stroke::new(
                4.5,
                Color32::from_rgba_unmultiplied(r, g, b, (36.0 * fade_sq) as u8),
            ),
        );
        // Bright trailing sector arc emerging from under the read/write head slider!
        let arc_span = 1.65 * fade + 0.35;
        draw_arc(
            &painter,
            platter_center,
            r_track,
            contact_angle,
            contact_angle + arc_span,
            Stroke::new(
                2.4,
                Color32::from_rgba_unmultiplied(r, g, b, (235.0 * fade) as u8),
            ),
        );
    }

    // Draw machined spindle hub with 6 rotating clamp screws + index dot.
    draw_spindle_hub(&painter, platter_center, hub_r, visual_angle_rad);

    // Draw pivoting Voice Coil Motor (VCM) + Actuator Arm + Read/Write Head Slider.
    let r_head = r_outer - smooth_radial * (r_outer - r_inner);
    let head_pos = solve_actuator_head_pos(platter_center, pivot, arm_len, r_head);
    draw_actuator_assembly(&painter, pivot, head_pos, cw, snap);

    // Draw 6 authentic Torx T8 corner/side screws on the brushed aluminum chassis.
    let screw_r = cw * 0.025;
    let inset = cw * 0.042;
    let screw_positions = [
        Pos2::new(chassis.left() + inset, chassis.top() + inset),
        Pos2::new(chassis.right() - inset, chassis.top() + inset),
        Pos2::new(chassis.left() + inset, chassis.bottom() - inset),
        Pos2::new(chassis.right() - inset, chassis.bottom() - inset),
        Pos2::new(chassis.left() + inset, chassis.center().y),
        Pos2::new(chassis.right() - inset, chassis.center().y),
    ];
    for pos in screw_positions {
        draw_torx_screw(&painter, pos, screw_r);
    }

    // Subtle disconnected badge overlay if waiting for spindlesim.
    if !connected {
        let badge_rect = Rect::from_center_size(
            Pos2::new(chassis.center().x, chassis.bottom() - ch * 0.085),
            Vec2::new(cw * 0.62, 26.0),
        );
        painter.rect_filled(
            badge_rect,
            CornerRadius::same(13),
            Color32::from_rgba_unmultiplied(15, 20, 28, 220),
        );
        painter.rect_stroke(
            badge_rect,
            CornerRadius::same(13),
            Stroke::new(1.0, Color32::from_rgba_unmultiplied(251, 191, 36, 120)),
            StrokeKind::Inside,
        );
        painter.text(
            badge_rect.center(),
            Align2::CENTER_CENTER,
            "Waiting for spindlesim control socket…",
            FontId::proportional(11.5),
            Color32::from_rgb(251, 191, 36),
        );
    }
}

fn draw_metallic_platter(
    painter: &Painter,
    center: Pos2,
    radius: f32,
    angle_rad: f32,
    live_rpm: f32,
) {
    // Build a smooth 96-segment anisotropic brushed-metal conic gradient mesh!
    let segments = 96usize;
    let mut mesh = Mesh::default();
    mesh.colored_vertex(center, Color32::from_rgb(138, 148, 162));

    let spin_blur = (live_rpm / 7200.0).clamp(0.0, 1.0);
    for i in 0..=segments {
        let theta = (i as f32 / segments as f32) * TAU;
        // Static overhead studio light + rotating anisotropic micro-sheen lobes.
        let static_sheen = (2.0 * (theta - 0.65)).cos();
        let rotating_sheen = (2.0 * (theta - angle_rad)).cos() * (0.45 - 0.12 * spin_blur);
        let fine_sheen = (6.0 * (theta - angle_rad)).cos() * 0.08;
        let lum = (0.56 + 0.22 * static_sheen + 0.14 * rotating_sheen + fine_sheen).clamp(0.24, 0.92);

        let r = (lum * 198.0 + 18.0) as u8;
        let g = (lum * 206.0 + 22.0) as u8;
        let b = (lum * 222.0 + 28.0) as u8;

        let p = Pos2::new(center.x + radius * theta.cos(), center.y + radius * theta.sin());
        mesh.colored_vertex(p, Color32::from_rgb(r, g, b));
    }

    for i in 0..segments {
        mesh.add_triangle(0, (i + 1) as u32, (i + 2) as u32);
    }
    painter.add(Shape::mesh(mesh));

    // Crisp rotating index sheen ray so platter speed is immediately visible.
    let idx_dir = Vec2::new(angle_rad.cos(), angle_rad.sin());
    let p_start = center + idx_dir * (radius * 0.28);
    let p_end = center + idx_dir * (radius * 0.96);
    painter.line_segment(
        [p_start, p_end],
        Stroke::new(
            2.2,
            Color32::from_rgba_unmultiplied(255, 255, 255, (72.0 - 20.0 * spin_blur) as u8),
        ),
    );
    // Secondary subtle opposing reflection streak.
    let opp_start = center - idx_dir * (radius * 0.28);
    let opp_end = center - idx_dir * (radius * 0.94);
    painter.line_segment(
        [opp_start, opp_end],
        Stroke::new(1.4, Color32::from_rgba_unmultiplied(220, 235, 255, 38)),
    );

    // Machined chamfered outer platter rim.
    painter.circle_stroke(
        center,
        radius,
        Stroke::new(2.2, Color32::from_rgba_unmultiplied(215, 224, 238, 160)),
    );
    painter.circle_stroke(
        center,
        radius - 2.0,
        Stroke::new(1.0, Color32::from_rgba_unmultiplied(15, 20, 28, 120)),
    );
}

fn draw_spindle_hub(painter: &Painter, center: Pos2, hub_r: f32, angle_rad: f32) {
    // Outer hub shadow & chamfer.
    painter.circle_filled(
        center,
        hub_r * 1.08,
        Color32::from_rgba_unmultiplied(8, 10, 14, 150),
    );
    // Brushed titanium clamp ring.
    painter.circle_filled(center, hub_r, Color32::from_rgb(92, 101, 115));
    painter.circle_stroke(
        center,
        hub_r,
        Stroke::new(1.6, Color32::from_rgb(176, 186, 202)),
    );

    // Inner recessed motor cap.
    painter.circle_filled(center, hub_r * 0.56, Color32::from_rgb(30, 35, 44));
    painter.circle_stroke(
        center,
        hub_r * 0.56,
        Stroke::new(1.2, Color32::from_rgb(122, 132, 148)),
    );
    painter.circle_filled(center, hub_r * 0.22, Color32::from_rgb(66, 74, 88));

    // 6 rotating hub clamp screws + 1 bright machined index notch.
    let screw_orbit = hub_r * 0.77;
    let screw_r = (hub_r * 0.115).max(2.0);
    for k in 0..6 {
        let a = angle_rad + (k as f32) * (TAU / 6.0);
        let pos = Pos2::new(center.x + screw_orbit * a.cos(), center.y + screw_orbit * a.sin());
        painter.circle_filled(pos, screw_r, Color32::from_rgb(28, 33, 42));
        painter.circle_stroke(
            pos,
            screw_r,
            Stroke::new(0.9, Color32::from_rgb(185, 195, 210)),
        );
    }

    // Index marker dot on the inner spindle cap.
    let dot_pos = Pos2::new(
        center.x + hub_r * 0.38 * angle_rad.cos(),
        center.y + hub_r * 0.38 * angle_rad.sin(),
    );
    painter.circle_filled(
        dot_pos,
        (hub_r * 0.085).max(1.8),
        Color32::from_rgb(56, 189, 248),
    );
}

fn draw_actuator_assembly(
    painter: &Painter,
    pivot: Pos2,
    head_pos: Pos2,
    cw: f32,
    snap: Option<&TelemetrySnapshot>,
) {
    let dir = (head_pos - pivot).normalized();
    let perp = Vec2::new(-dir.y, dir.x);
    let arm_len = (head_pos - pivot).length();
    let pivot_r = cw * 0.068;

    // 1. Voice Coil Motor (VCM) stator magnet yoke behind the pivot (tucked cleanly inside cavity).
    let vcm_dir = Vec2::new(-0.62, 0.78).normalized();
    let vcm_angle = vcm_dir.y.atan2(vcm_dir.x);
    let vcm_r = cw * 0.122;
    draw_arc(
        painter,
        pivot,
        vcm_r,
        vcm_angle - 0.56,
        vcm_angle + 0.56,
        Stroke::new(cw * 0.048, Color32::from_rgb(38, 44, 54)),
    );
    draw_arc(
        painter,
        pivot,
        vcm_r,
        vcm_angle - 0.52,
        vcm_angle + 0.52,
        Stroke::new(cw * 0.038, Color32::from_rgb(56, 63, 76)),
    );

    // Rotating copper voice coil frame opposite the actuator arm.
    let coil_center_angle = (-dir.y).atan2(-dir.x);
    draw_arc(
        painter,
        pivot,
        cw * 0.108,
        coil_center_angle - 0.34,
        coil_center_angle + 0.34,
        Stroke::new(cw * 0.020, Color32::from_rgb(194, 102, 34)),
    );
    draw_arc(
        painter,
        pivot,
        cw * 0.108,
        coil_center_angle - 0.30,
        coil_center_angle + 0.30,
        Stroke::new(cw * 0.009, Color32::from_rgb(245, 158, 66)),
    );
    // Struts connecting pivot to voice coil.
    for sign in [-1.0f32, 1.0f32] {
        let a = coil_center_angle + sign * 0.31;
        let tip = Pos2::new(
            pivot.x + cw * 0.108 * a.cos(),
            pivot.y + cw * 0.108 * a.sin(),
        );
        painter.line_segment([pivot, tip], Stroke::new(cw * 0.013, Color32::from_rgb(138, 148, 165)));
    }

    // 2. Soft drop shadow under actuator arm for crisp 3D elevation above the platter.
    let shadow_off = Vec2::new(3.0, 5.0);
    let arm_pts = build_arm_polygon(pivot, dir, perp, arm_len, pivot_r);
    let shadow_pts: Vec<Pos2> = arm_pts.iter().map(|p| *p + shadow_off).collect();
    painter.add(Shape::convex_polygon(
        shadow_pts,
        Color32::from_rgba_unmultiplied(0, 0, 0, 95),
        Stroke::NONE,
    ));

    // 3. Tapered brushed-aluminum E-block actuator arm.
    painter.add(Shape::convex_polygon(
        arm_pts,
        Color32::from_rgb(184, 194, 208),
        Stroke::new(1.1, Color32::from_rgb(226, 232, 240)),
    ));

    // Weight-reduction cutout window inside the E-block arm.
    let cut_p0 = pivot + dir * (arm_len * 0.24) + perp * (pivot_r * 0.34);
    let cut_p1 = pivot + dir * (arm_len * 0.24) - perp * (pivot_r * 0.34);
    let cut_p2 = pivot + dir * (arm_len * 0.56);
    painter.add(Shape::convex_polygon(
        vec![cut_p0, cut_p1, cut_p2],
        Color32::from_rgba_unmultiplied(24, 30, 40, 175),
        Stroke::new(0.8, Color32::from_rgba_unmultiplied(255, 255, 255, 40)),
    ));

    // 4. Stainless-steel head suspension flexure & ceramic read/write slider tip.
    let flex_start = pivot + dir * (arm_len * 0.72);
    painter.line_segment(
        [flex_start, head_pos],
        Stroke::new((cw * 0.011).max(2.0), Color32::from_rgb(212, 222, 235)),
    );

    // Dark ceramic slider block at head tip.
    let slider_len = (cw * 0.028).max(6.0);
    let slider_w = (cw * 0.015).max(3.5);
    let s0 = head_pos - dir * (slider_len * 0.5) + perp * (slider_w * 0.5);
    let s1 = head_pos + dir * (slider_len * 0.5) + perp * (slider_w * 0.5);
    let s2 = head_pos + dir * (slider_len * 0.5) - perp * (slider_w * 0.5);
    let s3 = head_pos - dir * (slider_len * 0.5) - perp * (slider_w * 0.5);
    painter.add(Shape::convex_polygon(
        vec![s0, s1, s2, s3],
        Color32::from_rgb(30, 41, 59),
        Stroke::new(0.9, Color32::from_rgb(148, 163, 184)),
    ));

    // Active read/write micro-glow right under the head slider!
    if let Some(s) = snap {
        let active_glow = match s.op_state {
            OpState::Read => Some(Color32::from_rgb(34, 211, 238)),
            OpState::Write => Some(Color32::from_rgb(245, 158, 11)),
            OpState::Seek => Some(Color32::from_rgb(148, 163, 184)),
            _ => None,
        };
        if let Some(c) = active_glow {
            painter.circle_filled(
                head_pos,
                cw * 0.022,
                Color32::from_rgba_unmultiplied(c.r(), c.g(), c.b(), 65),
            );
            painter.circle_filled(head_pos, (cw * 0.007).max(2.2), c);
        }
    }

    // 5. Machined pivot bearing & center fastener.
    painter.circle_filled(pivot, pivot_r, Color32::from_rgb(110, 120, 136));
    painter.circle_stroke(
        pivot,
        pivot_r,
        Stroke::new(1.6, Color32::from_rgb(205, 214, 226)),
    );
    painter.circle_filled(pivot, pivot_r * 0.62, Color32::from_rgb(46, 52, 64));
    painter.circle_stroke(
        pivot,
        pivot_r * 0.62,
        Stroke::new(1.1, Color32::from_rgb(156, 168, 185)),
    );
    draw_torx_screw(painter, pivot, pivot_r * 0.38);
}

fn build_arm_polygon(pivot: Pos2, dir: Vec2, perp: Vec2, arm_len: f32, pivot_r: f32) -> Vec<Pos2> {
    let base_w = pivot_r * 0.78;
    let tip_w = pivot_r * 0.16;
    let tip_dist = arm_len * 0.76;
    vec![
        pivot + perp * base_w,
        pivot + dir * tip_dist + perp * tip_w,
        pivot + dir * tip_dist - perp * tip_w,
        pivot - perp * base_w,
    ]
}

fn draw_torx_screw(painter: &Painter, center: Pos2, radius: f32) {
    // Counterbore shadow.
    painter.circle_filled(
        center,
        radius * 1.15,
        Color32::from_rgba_unmultiplied(0, 0, 0, 150),
    );
    // Machined metallic head.
    painter.circle_filled(center, radius, Color32::from_rgb(98, 107, 122));
    painter.circle_stroke(
        center,
        radius,
        Stroke::new(1.0, Color32::from_rgba_unmultiplied(215, 224, 238, 130)),
    );
    // 6-lobe Torx star socket.
    let star_r_out = radius * 0.56;
    let star_r_in = radius * 0.28;
    let mut pts = Vec::with_capacity(12);
    for i in 0..12 {
        let a = (i as f32) * (PI / 6.0);
        let r = if i % 2 == 0 { star_r_out } else { star_r_in };
        pts.push(Pos2::new(center.x + r * a.cos(), center.y + r * a.sin()));
    }
    painter.add(Shape::convex_polygon(
        pts,
        Color32::from_rgb(20, 24, 31),
        Stroke::NONE,
    ));
}

fn draw_arc(
    painter: &Painter,
    center: Pos2,
    radius: f32,
    start_angle: f32,
    end_angle: f32,
    stroke: Stroke,
) {
    let steps = 28usize;
    let mut pts = Vec::with_capacity(steps + 1);
    for i in 0..=steps {
        let t = i as f32 / steps as f32;
        let a = start_angle + (end_angle - start_angle) * t;
        pts.push(Pos2::new(center.x + radius * a.cos(), center.y + radius * a.sin()));
    }
    painter.add(Shape::line(pts, stroke));
}

enum DockAction {
    None,
    SwitchPreset(usize),
    ToggleTurbo,
}

fn draw_telemetry_dock(
    ui: &mut egui::Ui,
    snap: Option<&TelemetrySnapshot>,
    connected: bool,
    toast: Option<&(String, Instant)>,
    now: Instant,
) -> DockAction {
    let mut action = DockAction::None;
    let turbo_on = snap.map(|s| s.turbo).unwrap_or(false);

    egui::Frame::new()
        .fill(Color32::from_rgb(20, 24, 32))
        .stroke(Stroke::new(
            1.0,
            if turbo_on {
                Color32::from_rgba_unmultiplied(52, 211, 153, 85)
            } else {
                Color32::from_rgba_unmultiplied(255, 255, 255, 24)
            },
        ))
        .corner_radius(CornerRadius::same(14))
        .inner_margin(egui::Margin::symmetric(14, 10))
        .show(ui, |ui| {
            // Row 1: Activity LED + Drive Model + Live RPM + State Pill.
            ui.horizontal(|ui| {
                let (led_color, state_label) = match (connected, snap) {
                    (false, _) => (Color32::from_rgb(100, 116, 139), "OFFLINE"),
                    (true, None) => (Color32::from_rgb(100, 116, 139), "SYNC"),
                    (true, Some(s)) if s.turbo => (Color32::from_rgb(52, 211, 153), "SSD TURBO"),
                    (true, Some(s)) => match s.op_state {
                        OpState::Read => (Color32::from_rgb(34, 211, 238), "READ"),
                        OpState::Write => (Color32::from_rgb(245, 158, 11), "WRITE"),
                        OpState::Seek => (Color32::from_rgb(125, 211, 252), "SEEK"),
                        OpState::Flush => (Color32::from_rgb(167, 139, 250), "FLUSH"),
                        OpState::SpinUp => (Color32::from_rgb(96, 165, 250), "SPIN-UP"),
                        OpState::SpinDown => (Color32::from_rgb(251, 146, 60), "SPIN-DN"),
                        OpState::Idle => (Color32::from_rgb(52, 211, 153), "IDLE"),
                        OpState::Parked => (Color32::from_rgb(100, 116, 139), "PARKED"),
                    },
                };

                // Glowing LED dot.
                let (led_rect, _) = ui.allocate_exact_size(Vec2::splat(14.0), Sense::hover());
                ui.painter().circle_filled(
                    led_rect.center(),
                    7.0,
                    Color32::from_rgba_unmultiplied(led_color.r(), led_color.g(), led_color.b(), 55),
                );
                ui.painter().circle_filled(led_rect.center(), 4.2, led_color);

                let model_name = snap
                    .map(|s| s.display_name.as_str())
                    .unwrap_or("spindlesim (disconnected)");
                ui.add(
                    egui::Label::new(
                        egui::RichText::new(model_name)
                            .size(13.5)
                            .strong()
                            .color(Color32::from_rgb(241, 245, 249)),
                    )
                    .truncate(),
                );

                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    // Status pill.
                    egui::Frame::new()
                        .fill(Color32::from_rgba_unmultiplied(
                            led_color.r(),
                            led_color.g(),
                            led_color.b(),
                            30,
                        ))
                        .stroke(Stroke::new(
                            1.0,
                            Color32::from_rgba_unmultiplied(
                                led_color.r(),
                                led_color.g(),
                                led_color.b(),
                                105,
                            ),
                        ))
                        .corner_radius(CornerRadius::same(8))
                        .inner_margin(egui::Margin::symmetric(7, 2))
                        .show(ui, |ui| {
                            ui.label(
                                egui::RichText::new(state_label)
                                    .size(10.5)
                                    .strong()
                                    .color(led_color),
                            );
                        });

                    let rpm_str = snap
                        .map(|s| format!("{:.0} RPM", s.rpm))
                        .unwrap_or_else(|| "— RPM".to_string());
                    ui.label(
                        egui::RichText::new(rpm_str)
                            .monospace()
                            .size(12.5)
                            .strong()
                            .color(Color32::from_rgb(203, 213, 225)),
                    );
                });
            });

            ui.add_space(7.0);

            // Row 2: 4 compact telemetry readouts (single-line uniform tiles).
            let (cyl_txt, zone_txt, seek_txt, perf_txt) = if let Some(s) = snap {
                (
                    format!("{} / {}", s.current_cylinder, s.total_cylinders),
                    format!("Z{:02} / {}", s.active_zone + 1, s.total_zones),
                    if s.turbo {
                        "BYPASS".to_string()
                    } else {
                        format!("{:.1} ms", s.last_seek_ms)
                    },
                    format!("{:.0}/s · {:.1}M/s", s.iops, s.throughput_mb_s),
                )
            } else {
                (
                    "—".to_string(),
                    "—".to_string(),
                    "—".to_string(),
                    "0/s · 0.0M/s".to_string(),
                )
            };

            ui.columns(4, |cols| {
                draw_metric_tile(&mut cols[0], "CYLINDER", &cyl_txt);
                draw_metric_tile(&mut cols[1], "ZBR ZONE", &zone_txt);
                draw_metric_tile(&mut cols[2], "LAST SEEK", &seek_txt);
                draw_metric_tile(&mut cols[3], "LIVE I/O", &perf_txt);
            });

            ui.add_space(8.0);

            // Row 3: Clickable iOS-style preset selector buttons (1-4).
            let active_id = snap.map(|s| s.preset_id.as_str()).unwrap_or("");
            let short_labels = [
                ("1  Fireball", "7200"),
                ("2  Maxtor", "7200"),
                ("3  Deskstar", "7200"),
                ("4  Caviar", "5400"),
            ];

            ui.columns(4, |cols| {
                for (idx, preset) in PRESETS.iter().enumerate() {
                    let is_active = preset.id == active_id;
                    let (name, rpm_tag) = short_labels.get(idx).copied().unwrap_or((preset.id, ""));
                    let btn_fill = if is_active {
                        Color32::from_rgb(38, 49, 68)
                    } else {
                        Color32::from_rgb(26, 31, 41)
                    };
                    let btn_stroke = if is_active {
                        Stroke::new(1.2, Color32::from_rgba_unmultiplied(56, 189, 248, 160))
                    } else {
                        Stroke::new(1.0, Color32::from_rgba_unmultiplied(255, 255, 255, 18))
                    };
                    let text_col = if is_active {
                        Color32::from_rgb(241, 245, 249)
                    } else {
                        Color32::from_rgb(156, 168, 186)
                    };

                    let btn = egui::Button::new(
                        egui::RichText::new(format!("{name}\n{rpm_tag} RPM"))
                            .size(10.5)
                            .color(text_col),
                    )
                    .fill(btn_fill)
                    .stroke(btn_stroke)
                    .corner_radius(CornerRadius::same(9))
                    .min_size(Vec2::new(cols[idx].available_width(), 34.0));

                    if cols[idx]
                        .add(btn)
                        .on_hover_text(format!("{} ({})", preset.display_name, preset.year))
                        .clicked()
                    {
                        action = DockAction::SwitchPreset(idx);
                    }
                }
            });

            ui.add_space(7.0);

            // Row 4: Full-width clickable Host SSD (Turbo) bypass toggle bar (shortcut: T).
            let (turbo_fill, turbo_stroke, turbo_label, turbo_text_col) = if turbo_on {
                (
                    Color32::from_rgb(15, 52, 40),
                    Stroke::new(1.4, Color32::from_rgb(52, 211, 153)),
                    "Host SSD (Turbo): ON  —  Full Host SSD Speed   [T]",
                    Color32::from_rgb(167, 243, 208),
                )
            } else {
                (
                    Color32::from_rgb(26, 31, 41),
                    Stroke::new(1.0, Color32::from_rgba_unmultiplied(255, 255, 255, 24)),
                    "Host SSD (Turbo): OFF  —  Click for Full Host SSD Speed   [T]",
                    Color32::from_rgb(186, 198, 214),
                )
            };

            let turbo_btn = egui::Button::new(
                egui::RichText::new(turbo_label)
                    .size(11.5)
                    .strong()
                    .color(turbo_text_col),
            )
            .fill(turbo_fill)
            .stroke(turbo_stroke)
            .corner_radius(CornerRadius::same(9))
            .min_size(Vec2::new(ui.available_width(), 32.0));

            if ui
                .add(turbo_btn)
                .on_hover_text(
                    "Bypass vintage seek, rotational, and ZBR delays to run at full host SSD speed (press T)",
                )
                .clicked()
            {
                action = DockAction::ToggleTurbo;
            }

            if let Some((msg, ts)) = toast {
                if now.duration_since(*ts).as_secs_f32() < 2.2 {
                    ui.add_space(3.0);
                    ui.label(
                        egui::RichText::new(msg)
                            .size(10.5)
                            .color(Color32::from_rgb(125, 211, 252)),
                    );
                }
            }
        });

    action
}

fn draw_metric_tile(ui: &mut egui::Ui, label: &str, value: &str) {
    egui::Frame::new()
        .fill(Color32::from_rgb(15, 18, 25))
        .stroke(Stroke::new(1.0, Color32::from_rgba_unmultiplied(255, 255, 255, 12)))
        .corner_radius(CornerRadius::same(8))
        .inner_margin(egui::Margin::symmetric(8, 5))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.label(
                egui::RichText::new(label)
                    .size(9.0)
                    .strong()
                    .color(Color32::from_rgb(115, 128, 148)),
            );
            ui.add(
                egui::Label::new(
                    egui::RichText::new(value)
                        .monospace()
                        .size(10.5)
                        .strong()
                        .color(Color32::from_rgb(226, 232, 240)),
                )
                .truncate(),
            );
        });
}
