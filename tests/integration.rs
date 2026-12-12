use std::io::{BufRead, Read, Write};
use std::net::{SocketAddr, TcpStream};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use spindlesim::audio::{render_demo_wav, AudioHandle, HddSynth};
use spindlesim::control::{
    fetch_telemetry, handle_interactive_key, open_telemetry_stream, send_control_command,
    ControlServer,
};
use spindlesim::iscsi::{format_target_portal, IscsiConfig, IscsiServer};
use spindlesim::physics::{DrivePhysics, MechanicalEvent, SpindleState, ZbrGeometry};
use spindlesim::presets::{find_preset, resolve_preset, DEFAULT_30GB_SECTORS, PRESETS};
use spindlesim::scsi::DriveEngine;
use spindlesim::storage::{SparseDisk, SECTOR_SIZE};
use spindlesim::telemetry::{OpState, TelemetrySnapshot};
use spindlesim::viz::solve_actuator_head_pos;

fn temp_path(name: &str) -> std::path::PathBuf {
    let mut p = std::env::temp_dir();
    let nanos = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap()
        .as_nanos();
    p.push(format!("spindlesim_{name}_{nanos}"));
    p
}

#[test]
fn test_zbr_geometry_all_presets() {
    for preset in PRESETS {
        let geom = ZbrGeometry::build(preset, DEFAULT_30GB_SECTORS, preset.rpm);
        assert_eq!(geom.zones.len(), preset.zbr_zones);
        assert!(geom.zones.first().unwrap().sectors_per_track > geom.zones.last().unwrap().sectors_per_track);
        assert!(geom.zones.first().unwrap().transfer_rate_bps > geom.zones.last().unwrap().transfer_rate_bps);

        let outer = geom.lba_to_chs(0);
        assert_eq!(outer.zone, 0);
        assert_eq!(outer.cylinder, 0);
        assert_eq!(outer.head, 0);
        assert_eq!(outer.sector, 0);

        let mid = geom.lba_to_chs(DEFAULT_30GB_SECTORS / 2);
        let inner = geom.lba_to_chs(DEFAULT_30GB_SECTORS - 1);
        assert!(mid.cylinder > outer.cylinder);
        assert!(inner.cylinder > mid.cylinder);
        assert_eq!(inner.zone, geom.zones.len() - 1);
    }
}

#[test]
fn test_seek_curve_and_rotational_physics() {
    let preset = find_preset("quantum-fireball").unwrap();
    let mut phys = DrivePhysics::new(preset.clone(), DEFAULT_30GB_SECTORS, None);
    phys.set_simulated_clock(0.0);

    // Calibrated seek curve checks.
    let (t0, _) = phys.seek_time_ms(0);
    let (t1, v1) = phys.seek_time_ms(1);
    let d_avg = phys.geometry.total_cylinders / 3;
    let (t_avg, v_avg) = phys.seek_time_ms(d_avg);
    let d_max = phys.geometry.total_cylinders - 1;
    let (t_full, v_full) = phys.seek_time_ms(d_max);

    assert_eq!(t0, 0.0);
    assert!((t1 - preset.track_to_track_ms).abs() < 1e-6);
    assert!((t_avg - preset.avg_seek_ms).abs() < 0.05);
    assert!((t_full - preset.full_stroke_ms).abs() < 0.05);
    assert!(t1 < t_avg && t_avg < t_full);
    assert!(v1 < v_avg && v_avg <= v_full);

    // Continuous platter angle wraps cleanly at 60/RPM seconds.
    let rev_secs = 60.0 / phys.geometry.rpm;
    assert!((phys.platter_angle_at(0.0) - 0.0).abs() < 1e-9);
    assert!((phys.platter_angle_at(rev_secs * 0.25) - 0.25).abs() < 1e-6);
    assert!((phys.platter_angle_at(rev_secs * 1.5) - 0.5).abs() < 1e-6);

    // Spindle state transitions + spin-up wait.
    let mut events = Vec::new();
    let wait = phys.spin_up(&mut events);
    assert!((wait - preset.spin_up_secs * 1000.0).abs() < 1e-3);
    assert!(matches!(phys.spindle_state, SpindleState::SpinningUp { .. }));
    assert!(matches!(events[0], MechanicalEvent::SpinUp { .. }));

    phys.advance_simulated_clock(preset.spin_up_secs + 0.1);
    phys.update_spindle();
    assert_eq!(phys.spindle_state, SpindleState::Running);

    // Outer vs inner transfer rate & full-stroke seek timing.
    events.clear();
    let outer_io = phys.simulate_io(0, 64, &mut events);
    assert_eq!(outer_io.spin_wait_ms, 0.0);
    assert_eq!(outer_io.seek_ms, 0.0);
    assert!(outer_io.rotational_ms >= 0.0 && outer_io.rotational_ms <= rev_secs * 1000.0);

    events.clear();
    let inner_io = phys.simulate_io(DEFAULT_30GB_SECTORS - 128, 64, &mut events);
    assert!(inner_io.seek_ms > 15.0, "expected full-stroke seek > 15 ms, got {}", inner_io.seek_ms);
    assert!(inner_io.transfer_ms > outer_io.transfer_ms, "inner zone should transfer slower than outer zone");
    assert!(events.iter().any(|e| matches!(e, MechanicalEvent::Seek { .. })));

    // Spin-down emits HeadPark and SpinDown.
    events.clear();
    phys.current_cylinder = 10;
    phys.spin_down(&mut events);
    assert_eq!(phys.current_cylinder, phys.geometry.total_cylinders - 1);
    assert!(events.iter().any(|e| matches!(e, MechanicalEvent::HeadPark)));
    assert!(matches!(events.as_slice(), [MechanicalEvent::HeadPark, MechanicalEvent::SpinDown { .. }]));
    events.clear();
    phys.spin_down(&mut events);
    assert!(events.is_empty(), "a repeated stop must not re-trigger the latch");
}

#[test]
fn test_sparse_30gb_disk_creation_and_io() {
    let path = temp_path("sparse30g.img");
    let mut disk = SparseDisk::open_or_create(&path, DEFAULT_30GB_SECTORS).unwrap();
    assert_eq!(disk.total_bytes(), DEFAULT_30GB_SECTORS * SECTOR_SIZE as u64);

    #[cfg(unix)]
    {
        use std::os::unix::fs::MetadataExt;
        let meta = std::fs::metadata(&path).unwrap();
        assert_eq!(meta.len(), DEFAULT_30GB_SECTORS * SECTOR_SIZE as u64);
        // Sparse file must consume almost zero physical disk blocks before writes.
        assert!(meta.blocks() * 512 < 1024 * 1024);
    }

    let pattern: Vec<u8> = (0..4096).map(|i| (i * 37 % 251) as u8).collect();
    disk.write_sectors(128, &pattern).unwrap();
    disk.write_sectors(DEFAULT_30GB_SECTORS - 16, &pattern).unwrap();
    disk.sync().unwrap();

    let mut readback = vec![0u8; 4096];
    disk.read_sectors(128, &mut readback).unwrap();
    assert_eq!(readback, pattern);
    disk.read_sectors(DEFAULT_30GB_SECTORS - 16, &mut readback).unwrap();
    assert_eq!(readback, pattern);

    let _ = std::fs::remove_file(&path);
}

#[test]
fn test_audio_synthesis_distinct_waveforms_and_wav_render() {
    let wav_path = temp_path("demo.wav");
    let preset = find_preset("maxtor-diamondmax").unwrap();
    let summary = render_demo_wav(&wav_path, preset.acoustic, preset.rpm, 0.9, 0.7).unwrap();

    // Verify WAV file exists, has valid RIFF/WAVE header, and non-trivial PCM payload.
    let bytes = std::fs::read(&wav_path).unwrap();
    assert!(bytes.len() > 44 + 44100 * 2 * 8);
    assert_eq!(&bytes[0..4], b"RIFF");
    assert_eq!(&bytes[8..12], b"WAVE");
    assert_eq!(&bytes[36..40], b"data");

    // Verify all acoustic states are non-silent and distinct in amplitude/energy.
    assert!(summary.spin_up_rms > 0.005, "spin-up should be audible");
    assert!(summary.idle_rms > 0.005, "idle spindle whine should be audible");
    assert!(
        summary.short_seek_peak > summary.idle_peak * 1.4,
        "short seeks ({}) should clearly stand out over idle ({})",
        summary.short_seek_peak,
        summary.idle_peak
    );
    assert!(
        summary.long_seek_peak > summary.short_seek_peak,
        "long seeks ({}) should hit harder than short seeks ({})",
        summary.long_seek_peak,
        summary.short_seek_peak
    );
    assert!(
        summary.spin_down_peak > summary.idle_peak * 1.5,
        "head-park clunk ({}) should be distinct on spin-down",
        summary.spin_down_peak
    );

    // Also verify spindle decays to silence after spin-down finishes.
    let mut synth = HddSynth::new(44_100.0, preset.acoustic, 0.9, 0.7);
    synth.apply_event(MechanicalEvent::SpinUp {
        target_rpm: 7200.0,
        duration_secs: 0.2,
    });
    for _ in 0..15_000 {
        synth.next_sample();
    }
    assert!(synth.current_rpm() > 7000.0);
    synth.apply_event(MechanicalEvent::SpinDown {
        from_rpm: 7200.0,
        duration_secs: 0.2,
    });
    for _ in 0..15_000 {
        synth.next_sample();
    }
    assert!(synth.current_rpm() < 1.0);
    let tail_sample = synth.next_sample().abs();
    assert!(tail_sample < 0.001, "stopped spindle should decay to silence");

    let _ = std::fs::remove_file(&wav_path);
}

// --- Minimal RFC 3720 iSCSI client harness for end-to-end protocol testing ---

struct TestIscsiClient {
    stream: TcpStream,
    cmd_sn: u32,
    itt: u32,
}

impl TestIscsiClient {
    fn connect(addr: SocketAddr) -> Self {
        let stream = TcpStream::connect(addr).unwrap();
        stream.set_nodelay(true).unwrap();
        stream.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        Self {
            stream,
            cmd_sn: 1,
            itt: 1,
        }
    }

    fn send_pdu(&mut self, bhs: &mut [u8; 48], data: &[u8]) {
        let len = data.len();
        bhs[4] = 0;
        bhs[5] = ((len >> 16) & 0xFF) as u8;
        bhs[6] = ((len >> 8) & 0xFF) as u8;
        bhs[7] = (len & 0xFF) as u8;
        self.stream.write_all(bhs).unwrap();
        if !data.is_empty() {
            self.stream.write_all(data).unwrap();
            let pad = (4 - (len % 4)) % 4;
            if pad > 0 {
                self.stream.write_all(&[0u8; 3][..pad]).unwrap();
            }
        }
    }

    fn recv_pdu(&mut self) -> ([u8; 48], Vec<u8>) {
        let mut bhs = [0u8; 48];
        self.stream.read_exact(&mut bhs).unwrap();
        let data_len = ((bhs[5] as usize) << 16) | ((bhs[6] as usize) << 8) | (bhs[7] as usize);
        let mut data = vec![0u8; data_len];
        if data_len > 0 {
            self.stream.read_exact(&mut data).unwrap();
            let pad = (4 - (data_len % 4)) % 4;
            if pad > 0 {
                let mut pad_buf = [0u8; 3];
                self.stream.read_exact(&mut pad_buf[..pad]).unwrap();
            }
        }
        (bhs, data)
    }

    fn login(&mut self, csg: u8, nsg: u8, transit: bool, kvs: &[(&str, &str)]) -> ([u8; 48], String) {
        let mut bhs = [0u8; 48];
        bhs[0] = 0x43; // Immediate + Login Request
        bhs[1] = if transit { 0x80 } else { 0x00 } | ((csg & 3) << 2) | (nsg & 3);
        bhs[8..14].copy_from_slice(&[0x00, 0x02, 0x3d, 0x01, 0x00, 0x01]);
        bhs[16..20].copy_from_slice(&self.itt.to_be_bytes());
        self.itt += 1;
        bhs[24..28].copy_from_slice(&self.cmd_sn.to_be_bytes());

        let mut payload = Vec::new();
        for (k, v) in kvs {
            payload.extend_from_slice(k.as_bytes());
            payload.push(b'=');
            payload.extend_from_slice(v.as_bytes());
            payload.push(0);
        }
        self.send_pdu(&mut bhs, &payload);
        let (rbhs, rdata) = self.recv_pdu();
        assert_eq!(rbhs[0] & 0x3F, 0x23, "expected Login Response");
        assert_eq!(rbhs[36], 0, "expected Login Success status class");
        assert_eq!(rbhs[37], 0, "expected Login Success status detail");
        (rbhs, String::from_utf8_lossy(&rdata).to_string())
    }

    fn text_send_targets(&mut self) -> String {
        let mut bhs = [0u8; 48];
        bhs[0] = 0x04; // Text Request
        bhs[1] = 0x80; // Final
        bhs[16..20].copy_from_slice(&self.itt.to_be_bytes());
        self.itt += 1;
        bhs[20..24].copy_from_slice(&0xFFFF_FFFFu32.to_be_bytes());
        bhs[24..28].copy_from_slice(&self.cmd_sn.to_be_bytes());
        self.cmd_sn += 1;
        self.send_pdu(&mut bhs, b"SendTargets=All\0");
        let (rbhs, rdata) = self.recv_pdu();
        assert_eq!(rbhs[0] & 0x3F, 0x24, "expected Text Response");
        String::from_utf8_lossy(&rdata).to_string()
    }

    fn scsi_read_cmd(&mut self, cdb: [u8; 16], expected_len: usize) -> (u8, Vec<u8>) {
        let mut bhs = [0u8; 48];
        bhs[0] = 0x01; // SCSI Command
        bhs[1] = 0x80 | if expected_len > 0 { 0x40 } else { 0x00 }; // F | R
        bhs[16..20].copy_from_slice(&self.itt.to_be_bytes());
        self.itt += 1;
        bhs[20..24].copy_from_slice(&(expected_len as u32).to_be_bytes());
        bhs[24..28].copy_from_slice(&self.cmd_sn.to_be_bytes());
        self.cmd_sn += 1;
        bhs[32..48].copy_from_slice(&cdb);
        self.send_pdu(&mut bhs, &[]);

        let mut out = Vec::new();
        loop {
            let (rbhs, rdata) = self.recv_pdu();
            match rbhs[0] & 0x3F {
                0x25 => {
                    out.extend_from_slice(&rdata);
                    if (rbhs[1] & 0x01) != 0 {
                        return (rbhs[3], out);
                    }
                }
                0x21 => return (rbhs[3], out),
                other => panic!("unexpected PDU opcode 0x{other:02x}"),
            }
        }
    }

    fn scsi_write_cmd(&mut self, cdb: [u8; 16], data: &[u8], send_immediate: usize) -> u8 {
        let imm = send_immediate.min(data.len());
        let itt = self.itt;
        self.itt += 1;

        let mut bhs = [0u8; 48];
        bhs[0] = 0x01; // SCSI Command
        bhs[1] = 0x80 | 0x20; // F | W
        bhs[16..20].copy_from_slice(&itt.to_be_bytes());
        bhs[20..24].copy_from_slice(&(data.len() as u32).to_be_bytes());
        bhs[24..28].copy_from_slice(&self.cmd_sn.to_be_bytes());
        self.cmd_sn += 1;
        bhs[32..48].copy_from_slice(&cdb);
        self.send_pdu(&mut bhs, &data[..imm]);

        loop {
            let (rbhs, _rdata) = self.recv_pdu();
            match rbhs[0] & 0x3F {
                0x31 => {
                    // R2T: send requested slice via Data-Out PDU.
                    let ttt = &rbhs[20..24];
                    let off = u32::from_be_bytes([rbhs[40], rbhs[41], rbhs[42], rbhs[43]]) as usize;
                    let len = u32::from_be_bytes([rbhs[44], rbhs[45], rbhs[46], rbhs[47]]) as usize;
                    let mut dbhs = [0u8; 48];
                    dbhs[0] = 0x05; // Data-Out
                    dbhs[1] = 0x80; // Final
                    dbhs[16..20].copy_from_slice(&itt.to_be_bytes());
                    dbhs[20..24].copy_from_slice(ttt);
                    dbhs[40..44].copy_from_slice(&(off as u32).to_be_bytes());
                    self.send_pdu(&mut dbhs, &data[off..off + len]);
                }
                0x21 => return rbhs[3],
                other => panic!("unexpected opcode 0x{other:02x} during write"),
            }
        }
    }

    fn logout(&mut self) {
        let mut bhs = [0u8; 48];
        bhs[0] = 0x46; // Immediate + Logout
        bhs[1] = 0x80;
        bhs[16..20].copy_from_slice(&self.itt.to_be_bytes());
        self.itt += 1;
        bhs[24..28].copy_from_slice(&self.cmd_sn.to_be_bytes());
        self.send_pdu(&mut bhs, &[]);
        let (rbhs, _) = self.recv_pdu();
        assert_eq!(rbhs[0] & 0x3F, 0x26);
        assert_eq!(rbhs[2], 0);
    }
}

#[test]
fn test_iscsi_discovery_login_and_rw_integrity() {
    let disk_path = temp_path("iscsi_test.img");
    let preset = find_preset("maxtor-diamondmax").unwrap();
    let disk = SparseDisk::open_or_create(&disk_path, DEFAULT_30GB_SECTORS).unwrap();
    let physics = DrivePhysics::new(preset, DEFAULT_30GB_SECTORS, None);
    let engine = Arc::new(Mutex::new(DriveEngine::new(
        disk,
        physics,
        2,
        AudioHandle::disabled(),
        false, // disable delay for fast protocol integrity test
    )));
    let shutdown = Arc::new(AtomicBool::new(false));
    let iqn = "iqn.2000-01.local.spindlesim:test0".to_string();

    let server = IscsiServer::bind(
        IscsiConfig {
            bind_addr: "127.0.0.1:0".parse().unwrap(),
            target_iqn: iqn.clone(),
            verbose: false,
        },
        Arc::clone(&engine),
        Arc::clone(&shutdown),
    )
    .unwrap();
    let addr = server.local_addr();
    let handle = thread::spawn(move || server.run().unwrap());

    // 1. Discovery session + SendTargets=All.
    {
        let mut disc = TestIscsiClient::connect(addr);
        disc.login(
            0,
            1,
            true,
            &[
                ("InitiatorName", "iqn.2008-04.org.virtualbox:test"),
                ("SessionType", "Discovery"),
                ("AuthMethod", "None"),
            ],
        );
        disc.login(
            1,
            3,
            true,
            &[
                ("HeaderDigest", "None"),
                ("DataDigest", "None"),
                ("MaxRecvDataSegmentLength", "65536"),
            ],
        );
        let targets = disc.text_send_targets();
        assert!(targets.contains(&format!("TargetName={iqn}")));
        assert!(targets.contains("TargetAddress=127.0.0.1:"));
        disc.logout();
    }

    // 2. Normal session: INQUIRY, READ CAPACITY 10/16, MODE SENSE, WRITE (immediate + R2T), SYNC, READ.
    {
        let mut client = TestIscsiClient::connect(addr);
        client.login(
            0,
            1,
            true,
            &[
                ("InitiatorName", "iqn.2008-04.org.virtualbox:test"),
                ("TargetName", &iqn),
                ("SessionType", "Normal"),
                ("AuthMethod", "None"),
            ],
        );
        let (lbhs, _) = client.login(
            1,
            3,
            true,
            &[
                ("HeaderDigest", "None"),
                ("DataDigest", "None"),
                ("InitialR2T", "Yes"),
                ("ImmediateData", "Yes"),
                ("MaxRecvDataSegmentLength", "8192"),
                ("MaxBurstLength", "65536"),
            ],
        );
        assert_ne!(&lbhs[14..16], &[0, 0], "TSIH should be non-zero in FFP");
        let exp_cmd_sn = u32::from_be_bytes([lbhs[28], lbhs[29], lbhs[30], lbhs[31]]);
        let max_cmd_sn = u32::from_be_bytes([lbhs[32], lbhs[33], lbhs[34], lbhs[35]]);
        assert_eq!(max_cmd_sn, exp_cmd_sn, "single-queue IDE drive should advertise 1-command window");

        // TEST UNIT READY
        let (st, _) = client.scsi_read_cmd([0u8; 16], 0);
        assert_eq!(st, 0);

        // INQUIRY (standard)
        let mut inq_cdb = [0u8; 16];
        inq_cdb[0] = 0x12;
        inq_cdb[4] = 36;
        let (st, inq) = client.scsi_read_cmd(inq_cdb, 36);
        assert_eq!(st, 0);
        assert_eq!(&inq[8..16], b"MAXTOR  ");
        assert_eq!(inq[7] & 0x02, 0, "CmdQue bit should be cleared for single-queue IDE drive");

        // READ CAPACITY (10)
        let mut rc10 = [0u8; 16];
        rc10[0] = 0x25;
        let (st, cap10) = client.scsi_read_cmd(rc10, 8);
        assert_eq!(st, 0);
        let last_lba = u32::from_be_bytes([cap10[0], cap10[1], cap10[2], cap10[3]]) as u64;
        let blk_size = u32::from_be_bytes([cap10[4], cap10[5], cap10[6], cap10[7]]);
        assert_eq!(last_lba, DEFAULT_30GB_SECTORS - 1);
        assert_eq!(blk_size, 512);

        // MODE SENSE (6)
        let mut ms6 = [0u8; 16];
        ms6[0] = 0x1A;
        ms6[2] = 0x3F;
        ms6[4] = 192;
        let (st, mode_data) = client.scsi_read_cmd(ms6, 192);
        assert_eq!(st, 0);
        assert!(mode_data.len() >= 4);

        // WRITE (10) 24 KiB (48 sectors) with 4 KiB immediate + 20 KiB via R2T!
        let payload: Vec<u8> = (0..(48 * 512)).map(|i| ((i * 13 + 7) % 256) as u8).collect();
        let mut w10 = [0u8; 16];
        w10[0] = 0x2A;
        w10[2..6].copy_from_slice(&1024u32.to_be_bytes());
        w10[7..9].copy_from_slice(&48u16.to_be_bytes());
        let st = client.scsi_write_cmd(w10, &payload, 4096);
        assert_eq!(st, 0);

        // SYNCHRONIZE CACHE (10)
        let mut sync_cdb = [0u8; 16];
        sync_cdb[0] = 0x35;
        let (st, _) = client.scsi_read_cmd(sync_cdb, 0);
        assert_eq!(st, 0);

        // READ (10) 24 KiB back across multiple 8 KiB Data-In PDUs!
        let mut r10 = [0u8; 16];
        r10[0] = 0x28;
        r10[2..6].copy_from_slice(&1024u32.to_be_bytes());
        r10[7..9].copy_from_slice(&48u16.to_be_bytes());
        let (st, read_back) = client.scsi_read_cmd(r10, payload.len());
        assert_eq!(st, 0);
        assert_eq!(read_back, payload);

        client.logout();
    }

    shutdown.store(true, Ordering::SeqCst);
    handle.join().unwrap();
    let _ = std::fs::remove_file(&disk_path);
}

#[test]
fn test_mechanical_delay_enforced_over_iscsi() {
    let disk_path = temp_path("iscsi_delay.img");
    let mut preset = find_preset("wd-caviar").unwrap();
    preset.spin_up_secs = 0.05; // Keep test fast while still testing real seek delay.
    let disk = SparseDisk::open_or_create(&disk_path, DEFAULT_30GB_SECTORS).unwrap();
    let physics = DrivePhysics::new(preset, DEFAULT_30GB_SECTORS, None);
    let engine = Arc::new(Mutex::new(DriveEngine::new(
        disk,
        physics,
        0, // cache disabled to measure pure mechanical seek delay
        AudioHandle::disabled(),
        true,
    )));
    let shutdown = Arc::new(AtomicBool::new(false));
    let iqn = "iqn.2000-01.local.spindlesim:delay0".to_string();

    let server = IscsiServer::bind(
        IscsiConfig {
            bind_addr: "127.0.0.1:0".parse().unwrap(),
            target_iqn: iqn.clone(),
            verbose: false,
        },
        Arc::clone(&engine),
        Arc::clone(&shutdown),
    )
    .unwrap();
    let addr = server.local_addr();
    let handle = thread::spawn(move || server.run().unwrap());

    let mut client = TestIscsiClient::connect(addr);
    client.login(
        0,
        3,
        true,
        &[
            ("InitiatorName", "iqn.2008-04.org.virtualbox:delaytest"),
            ("TargetName", &iqn),
            ("SessionType", "Normal"),
            ("AuthMethod", "None"),
        ],
    );
    thread::sleep(Duration::from_millis(70));

    // Read outer track (LBA 0), then seek full-stroke to inner track (last cylinder).
    let mut r_outer = [0u8; 16];
    r_outer[0] = 0x28;
    r_outer[8] = 1;
    let (st, _) = client.scsi_read_cmd(r_outer, 512);
    assert_eq!(st, 0);

    let mut r_inner = [0u8; 16];
    r_inner[0] = 0x28;
    r_inner[2..6].copy_from_slice(&((DEFAULT_30GB_SECTORS - 8) as u32).to_be_bytes());
    r_inner[8] = 1;

    let start = Instant::now();
    let (st, _) = client.scsi_read_cmd(r_inner, 512);
    let elapsed = start.elapsed();
    assert_eq!(st, 0);
    // WD Caviar full-stroke seek is ~21.5 ms + rotational latency.
    assert!(
        elapsed >= Duration::from_millis(18),
        "expected full-stroke mechanical delay >= 18ms, measured {:?}",
        elapsed
    );

    client.logout();
    shutdown.store(true, Ordering::SeqCst);
    handle.join().unwrap();
    let _ = std::fs::remove_file(&disk_path);
}

#[test]
fn test_iscsi_nop_out_mid_multi_pdu_write() {
    let disk_path = temp_path("iscsi_nop_write.img");
    let preset = find_preset("quantum-fireball").unwrap();
    let disk = SparseDisk::open_or_create(&disk_path, DEFAULT_30GB_SECTORS).unwrap();
    let physics = DrivePhysics::new(preset, DEFAULT_30GB_SECTORS, None);
    let engine = Arc::new(Mutex::new(DriveEngine::new(
        disk,
        physics,
        2,
        AudioHandle::disabled(),
        false,
    )));
    let shutdown = Arc::new(AtomicBool::new(false));
    let iqn = "iqn.2000-01.local.spindlesim:noptest".to_string();

    let server = IscsiServer::bind(
        IscsiConfig {
            bind_addr: "127.0.0.1:0".parse().unwrap(),
            target_iqn: iqn.clone(),
            verbose: false,
        },
        Arc::clone(&engine),
        Arc::clone(&shutdown),
    )
    .unwrap();
    let addr = server.local_addr();
    let handle = thread::spawn(move || server.run().unwrap());

    let mut client = TestIscsiClient::connect(addr);
    client.login(
        0,
        3,
        true,
        &[
            ("InitiatorName", "iqn.2008-04.org.virtualbox:noptest"),
            ("TargetName", &iqn),
            ("SessionType", "Normal"),
            ("AuthMethod", "None"),
        ],
    );

    // Send WRITE (10) for 16 KiB (32 sectors) with 4 KiB immediate so the target issues R2T.
    let payload: Vec<u8> = (0..(32 * 512)).map(|i| ((i * 29 + 3) % 251) as u8).collect();
    let write_itt = client.itt;
    client.itt += 1;
    let mut w10 = [0u8; 16];
    w10[0] = 0x2A;
    w10[2..6].copy_from_slice(&2048u32.to_be_bytes());
    w10[7..9].copy_from_slice(&32u16.to_be_bytes());

    let mut cmd_bhs = [0u8; 48];
    cmd_bhs[0] = 0x01; // SCSI Command
    cmd_bhs[1] = 0x80 | 0x20; // F | W
    cmd_bhs[16..20].copy_from_slice(&write_itt.to_be_bytes());
    cmd_bhs[20..24].copy_from_slice(&(payload.len() as u32).to_be_bytes());
    cmd_bhs[24..28].copy_from_slice(&client.cmd_sn.to_be_bytes());
    client.cmd_sn += 1;
    cmd_bhs[32..48].copy_from_slice(&w10);
    client.send_pdu(&mut cmd_bhs, &payload[..4096]);

    // Receive R2T for remaining 12 KiB.
    let (r2t_bhs, _) = client.recv_pdu();
    assert_eq!(r2t_bhs[0] & 0x3F, 0x31, "expected R2T");
    let ttt = [r2t_bhs[20], r2t_bhs[21], r2t_bhs[22], r2t_bhs[23]];
    let off = u32::from_be_bytes([r2t_bhs[40], r2t_bhs[41], r2t_bhs[42], r2t_bhs[43]]) as usize;
    let len = u32::from_be_bytes([r2t_bhs[44], r2t_bhs[45], r2t_bhs[46], r2t_bhs[47]]) as usize;
    assert_eq!(off, 4096);
    assert_eq!(len, payload.len() - 4096);

    // Interleave an immediate NOP-Out keepalive BEFORE sending the R2T Data-Out PDU.
    let nop_itt = client.itt;
    client.itt += 1;
    let mut nop_bhs = [0u8; 48];
    nop_bhs[0] = 0x40; // Immediate | NOP-Out
    nop_bhs[1] = 0x80;
    nop_bhs[16..20].copy_from_slice(&nop_itt.to_be_bytes());
    nop_bhs[20..24].copy_from_slice(&0xFFFF_FFFFu32.to_be_bytes());
    nop_bhs[24..28].copy_from_slice(&client.cmd_sn.to_be_bytes());
    client.send_pdu(&mut nop_bhs, b"ping");

    let (nop_in_bhs, nop_in_data) = client.recv_pdu();
    assert_eq!(nop_in_bhs[0] & 0x3F, 0x20, "expected NOP-In response mid-write");
    assert_eq!(&nop_in_bhs[16..20], &nop_itt.to_be_bytes());
    assert_eq!(nop_in_data, b"ping");

    // Now send the R2T Data-Out payload and confirm write succeeds cleanly.
    let mut dout_bhs = [0u8; 48];
    dout_bhs[0] = 0x05; // Data-Out
    dout_bhs[1] = 0x80; // Final
    dout_bhs[16..20].copy_from_slice(&write_itt.to_be_bytes());
    dout_bhs[20..24].copy_from_slice(&ttt);
    dout_bhs[40..44].copy_from_slice(&(off as u32).to_be_bytes());
    client.send_pdu(&mut dout_bhs, &payload[off..off + len]);

    let (resp_bhs, _) = client.recv_pdu();
    assert_eq!(resp_bhs[0] & 0x3F, 0x21, "expected SCSI Response after R2T Data-Out");
    assert_eq!(resp_bhs[3], 0x00, "expected GOOD status");

    // Read back and verify byte-for-byte integrity.
    let mut r10 = [0u8; 16];
    r10[0] = 0x28;
    r10[2..6].copy_from_slice(&2048u32.to_be_bytes());
    r10[7..9].copy_from_slice(&32u16.to_be_bytes());
    let (st, readback) = client.scsi_read_cmd(r10, payload.len());
    assert_eq!(st, 0);
    assert_eq!(readback, payload);

    client.logout();
    shutdown.store(true, Ordering::SeqCst);
    handle.join().unwrap();
    let _ = std::fs::remove_file(&disk_path);
}

#[test]
fn test_iscsi_zero_expected_transfer_length_no_hang() {
    let disk_path = temp_path("iscsi_zero_edtl.img");
    let preset = find_preset("ibm-deskstar-75gxp").unwrap();
    let disk = SparseDisk::open_or_create(&disk_path, DEFAULT_30GB_SECTORS).unwrap();
    let physics = DrivePhysics::new(preset, DEFAULT_30GB_SECTORS, None);
    let engine = Arc::new(Mutex::new(DriveEngine::new(
        disk,
        physics,
        2,
        AudioHandle::disabled(),
        false,
    )));
    let shutdown = Arc::new(AtomicBool::new(false));
    let iqn = "iqn.2000-01.local.spindlesim:zeroedtl".to_string();

    let server = IscsiServer::bind(
        IscsiConfig {
            bind_addr: "127.0.0.1:0".parse().unwrap(),
            target_iqn: iqn.clone(),
            verbose: false,
        },
        Arc::clone(&engine),
        Arc::clone(&shutdown),
    )
    .unwrap();
    let addr = server.local_addr();
    let handle = thread::spawn(move || server.run().unwrap());

    let mut client = TestIscsiClient::connect(addr);
    client.login(
        0,
        3,
        true,
        &[
            ("InitiatorName", "iqn.2008-04.org.virtualbox:zeroedtl"),
            ("TargetName", &iqn),
            ("SessionType", "Normal"),
            ("AuthMethod", "None"),
        ],
    );

    // Send INQUIRY requesting 36 bytes in CDB, but with ExpectedDataTransferLength == 0 in iSCSI BHS.
    let mut inq_cdb = [0u8; 16];
    inq_cdb[0] = 0x12;
    inq_cdb[4] = 36;

    let mut bhs = [0u8; 48];
    bhs[0] = 0x01;
    bhs[1] = 0x80; // F=1, R=0, W=0
    bhs[16..20].copy_from_slice(&client.itt.to_be_bytes());
    client.itt += 1;
    bhs[20..24].copy_from_slice(&0u32.to_be_bytes()); // ExpectedDataTransferLength = 0
    bhs[24..28].copy_from_slice(&client.cmd_sn.to_be_bytes());
    client.cmd_sn += 1;
    bhs[32..48].copy_from_slice(&inq_cdb);
    client.send_pdu(&mut bhs, &[]);

    let (resp_bhs, _) = client.recv_pdu();
    assert_eq!(resp_bhs[0] & 0x3F, 0x21, "expected SCSI Response PDU, not a hang");
    assert_eq!(resp_bhs[3], 0x00, "expected STATUS_GOOD");
    assert_ne!(resp_bhs[1] & 0x04, 0, "expected Residual Overflow (O) bit set");
    let residual = u32::from_be_bytes([resp_bhs[44], resp_bhs[45], resp_bhs[46], resp_bhs[47]]);
    assert_eq!(residual, 36, "expected ResidualCount == 36");

    client.logout();
    shutdown.store(true, Ordering::SeqCst);
    handle.join().unwrap();
    let _ = std::fs::remove_file(&disk_path);
}

#[test]
fn test_ipv6_target_portal_formatting() {
    assert_eq!(
        format_target_portal("127.0.0.1:3260".parse().unwrap()),
        "127.0.0.1:3260"
    );
    assert_eq!(
        format_target_portal("0.0.0.0:3260".parse().unwrap()),
        "127.0.0.1:3260"
    );
    assert_eq!(
        format_target_portal("[::1]:3260".parse().unwrap()),
        "[::1]:3260"
    );
    assert_eq!(
        format_target_portal("[::]:3260".parse().unwrap()),
        "[::1]:3260"
    );
    assert_eq!(
        format_target_portal("[fe80::1]:3260".parse().unwrap()),
        "[fe80::1]:3260"
    );
}

#[test]
fn test_live_audio_synth_profile_switch_smooth_ramp_and_no_glitch() {
    let qf = find_preset("quantum-fireball").unwrap();
    let wd = find_preset("wd-caviar").unwrap();
    let ibm = find_preset("ibm-deskstar-75gxp").unwrap();

    // 1. Switching while stopped updates profile without spinning up.
    let mut stopped_synth = HddSynth::new(44_100.0, qf.acoustic, 0.9, 0.7);
    stopped_synth.apply_event(MechanicalEvent::SwitchProfile {
        profile: wd.acoustic,
        target_rpm: wd.rpm,
        ramp_secs: 0.5,
    });
    for _ in 0..4_410 {
        assert!(stopped_synth.next_sample().abs() < 1e-5);
    }
    assert!(stopped_synth.current_rpm() < 1.0);
    assert_eq!(stopped_synth.profile(), wd.acoustic);

    // 2. Spin up to 7200 RPM, then live-switch to 5400 RPM WD Caviar and verify smooth ramp.
    let mut synth = HddSynth::new(44_100.0, qf.acoustic, 0.85, 0.70);
    synth.apply_event(MechanicalEvent::SpinUp {
        target_rpm: qf.rpm,
        duration_secs: 0.1,
    });
    for _ in 0..8_820 {
        synth.next_sample();
    }
    assert!(
        (synth.current_rpm() - 7200.0).abs() < 20.0,
        "expected ~7200 RPM before switch, got {}",
        synth.current_rpm()
    );

    let prev_sample = synth.next_sample();
    synth.apply_event(MechanicalEvent::SwitchProfile {
        profile: wd.acoustic,
        target_rpm: wd.rpm,
        ramp_secs: 0.4,
    });

    // Check first 50 ms of transition for absence of sudden step clicks/glitches.
    let mut last = prev_sample;
    let mut max_step = 0.0f32;
    for _ in 0..2_205 {
        let s = synth.next_sample();
        assert!(s.is_finite(), "synthesizer emitted non-finite sample");
        max_step = max_step.max((s - last).abs());
        last = s;
    }
    assert!(
        max_step < 0.25,
        "live profile switch produced a large discontinuity step: {max_step}"
    );

    // Advance past the 0.4s ramp and confirm RPM settled smoothly at 5400 RPM.
    for _ in 0..22_050 {
        synth.next_sample();
    }
    assert!(
        (synth.current_rpm() - 5400.0).abs() < 20.0,
        "expected ~5400 RPM after switch, got {}",
        synth.current_rpm()
    );

    // Switch back up to 7200 RPM IBM Deskstar and verify RPM + seek profile update.
    synth.apply_event(MechanicalEvent::SwitchProfile {
        profile: ibm.acoustic,
        target_rpm: ibm.rpm,
        ramp_secs: 0.3,
    });
    for _ in 0..20_000 {
        synth.next_sample();
    }
    assert!(
        (synth.current_rpm() - 7200.0).abs() < 20.0,
        "expected ~7200 RPM after switching back to Deskstar, got {}",
        synth.current_rpm()
    );
    assert_eq!(synth.profile(), ibm.acoustic);
}

#[test]
fn test_live_preset_switch_over_control_socket_without_iscsi_disconnect() {
    let disk_path = temp_path("iscsi_live_switch.img");
    let qf = find_preset("quantum-fireball").unwrap();
    let disk = SparseDisk::open_or_create(&disk_path, DEFAULT_30GB_SECTORS).unwrap();
    let mut physics = DrivePhysics::new(qf, DEFAULT_30GB_SECTORS, None);
    physics.set_simulated_clock(0.0);

    let engine = Arc::new(Mutex::new(DriveEngine::new(
        disk,
        physics,
        2,
        AudioHandle::disabled(),
        false,
    )));
    let shutdown = Arc::new(AtomicBool::new(false));
    let iqn = "iqn.2000-01.local.spindlesim:liveswitch".to_string();

    let server = IscsiServer::bind(
        IscsiConfig {
            bind_addr: "127.0.0.1:0".parse().unwrap(),
            target_iqn: iqn.clone(),
            verbose: false,
        },
        Arc::clone(&engine),
        Arc::clone(&shutdown),
    )
    .unwrap();
    let iscsi_addr = server.local_addr();
    let iscsi_handle = thread::spawn(move || server.run().unwrap());

    let control = ControlServer::start(
        "127.0.0.1:0".parse().unwrap(),
        Arc::clone(&engine),
        None,
        Arc::clone(&shutdown),
    )
    .unwrap();
    let ctrl_addr = control.local_addr();

    // Open one persistent iSCSI session and keep it active across multiple preset switches.
    let mut client = TestIscsiClient::connect(iscsi_addr);
    client.login(
        0,
        3,
        true,
        &[
            ("InitiatorName", "iqn.2008-04.org.virtualbox:liveswitch"),
            ("TargetName", &iqn),
            ("SessionType", "Normal"),
            ("AuthMethod", "None"),
        ],
    );

    // Write initial payload under Quantum Fireball (7200 RPM).
    let payload_a: Vec<u8> = (0..(16 * 512)).map(|i| ((i * 17 + 5) % 251) as u8).collect();
    let mut w10 = [0u8; 16];
    w10[0] = 0x2A;
    w10[2..6].copy_from_slice(&4096u32.to_be_bytes());
    w10[7..9].copy_from_slice(&16u16.to_be_bytes());
    assert_eq!(client.scsi_write_cmd(w10, &payload_a, 4096), 0);

    // Query STATUS and LIST over control socket.
    let status1 = send_control_command(ctrl_addr, "STATUS").unwrap();
    assert!(status1.starts_with("OK quantum-fireball"));
    let list_reply = send_control_command(ctrl_addr, "LIST").unwrap();
    assert!(list_reply.contains("wd-caviar") && list_reply.contains("ibm-deskstar-75gxp"));

    // Live-switch to 5400 RPM WD Caviar over control socket while iSCSI session is open.
    let sw1 = send_control_command(ctrl_addr, "SWITCH wd-caviar").unwrap();
    assert!(sw1.starts_with("OK switched to wd-caviar"), "got: {sw1}");

    // Verify invalid preset returns ERR without breaking server or iSCSI session.
    let bad = send_control_command(ctrl_addr, "SWITCH nonexistent-drive").unwrap();
    assert!(bad.starts_with("ERR "));

    // Verify READ CAPACITY (10) still reports the exact same 30 GB sector count on the same session.
    let mut rc10 = [0u8; 16];
    rc10[0] = 0x25;
    let (st, cap10) = client.scsi_read_cmd(rc10, 8);
    assert_eq!(st, 0);
    let last_lba = u32::from_be_bytes([cap10[0], cap10[1], cap10[2], cap10[3]]) as u64;
    assert_eq!(last_lba, DEFAULT_30GB_SECTORS - 1);

    // Verify physics updated to WD Caviar (5400 RPM, ~21.5 ms full stroke).
    {
        let eng = engine.lock().unwrap();
        assert_eq!(eng.physics.preset.id, "wd-caviar");
        assert!((eng.physics.geometry.rpm - 5400.0).abs() < 1e-6);
        let (full_ms, _) = eng
            .physics
            .seek_time_ms(eng.physics.geometry.total_cylinders - 1);
        assert!((full_ms - 21.5).abs() < 0.1);
    }

    // Read back data written before the switch on the same uninterrupted session.
    let mut r10 = [0u8; 16];
    r10[0] = 0x28;
    r10[2..6].copy_from_slice(&4096u32.to_be_bytes());
    r10[7..9].copy_from_slice(&16u16.to_be_bytes());
    let (st, read_a) = client.scsi_read_cmd(r10, payload_a.len());
    assert_eq!(st, 0);
    assert_eq!(read_a, payload_a);

    // Live-switch again via interactive keybind '3' (ibm-deskstar-75gxp) and check 'p' status.
    let key_msg = handle_interactive_key('3', &engine, None).unwrap();
    assert!(key_msg.contains("ibm-deskstar-75gxp"));
    let info_msg = handle_interactive_key('p', &engine, None).unwrap();
    assert!(info_msg.contains("ibm-deskstar-75gxp") && info_msg.contains("7200 RPM"));
    assert_eq!(resolve_preset("4").unwrap().id, "wd-caviar");

    // Write and read another block on the same iSCSI session after the second live switch.
    let payload_b: Vec<u8> = (0..(8 * 512)).map(|i| ((i * 31 + 11) % 251) as u8).collect();
    let mut w10_b = [0u8; 16];
    w10_b[0] = 0x2A;
    w10_b[2..6].copy_from_slice(&8192u32.to_be_bytes());
    w10_b[7..9].copy_from_slice(&8u16.to_be_bytes());
    assert_eq!(client.scsi_write_cmd(w10_b, &payload_b, 4096), 0);

    let mut r10_b = [0u8; 16];
    r10_b[0] = 0x28;
    r10_b[2..6].copy_from_slice(&8192u32.to_be_bytes());
    r10_b[7..9].copy_from_slice(&8u16.to_be_bytes());
    let (st, read_b) = client.scsi_read_cmd(r10_b, payload_b.len());
    assert_eq!(st, 0);
    assert_eq!(read_b, payload_b);

    client.logout();
    shutdown.store(true, Ordering::SeqCst);
    iscsi_handle.join().unwrap();
    control.join();
    let _ = std::fs::remove_file(&disk_path);
}

fn band_rms_energy(samples: &[f32], sample_rate: f32, f_lo: f32, f_hi: f32) -> f32 {
    let n = samples.len();
    let bin_hz = sample_rate / n as f32;
    let k_lo = ((f_lo / bin_hz).ceil() as usize).max(1);
    let k_hi = ((f_hi / bin_hz).floor() as usize).min(n / 2);
    let mut power = 0.0f64;
    for k in k_lo..=k_hi {
        let mut re = 0.0f64;
        let mut im = 0.0f64;
        let step = std::f64::consts::TAU * k as f64 / n as f64;
        for (i, &x) in samples.iter().enumerate() {
            // Hann window to avoid spectral leakage.
            let w = 0.5 * (1.0 - (std::f64::consts::TAU * i as f64 / n as f64).cos());
            let v = x as f64 * w;
            let angle = step * i as f64;
            re += v * angle.cos();
            im -= v * angle.sin();
        }
        power += (re * re + im * im) / ((n as f64) * (n as f64));
    }
    power.sqrt() as f32
}

#[test]
fn test_caviar_spindle_approaches_90hz() {
    let preset = find_preset("wd-caviar").unwrap();
    let sr = 24_000.0;
    let mut synth = HddSynth::new(sr, preset.acoustic, 1.0, 1.0);
    synth.apply_event(MechanicalEvent::SpinUp {
        target_rpm: preset.rpm,
        duration_secs: preset.spin_up_secs,
    });
    // The 5400 RPM spindle should already be close to 90 Hz late in startup.
    for _ in 0..((preset.spin_up_secs - 1.1) * sr as f64) as usize {
        synth.next_sample();
    }
    let segment: Vec<_> = (0..7200).map(|_| synth.next_sample()).collect();
    let shaft = band_rms_energy(&segment, sr, 84.0, 97.0);
    let overspeed = band_rms_energy(&segment, sr, 110.0, 123.0);
    assert!(shaft > 2.0 * overspeed, "shaft={shaft}, overspeed={overspeed}");
}

#[test]
fn test_short_coast_does_not_raise_spindle_pitch() {
    let sr = 24_000.0;
    for name in ["quantum-fireball", "ibm-deskstar-75gxp"] {
        let preset = find_preset(name).unwrap();
        let mut synth = HddSynth::new(sr, preset.acoustic, 1.0, 1.0);
        synth.apply_event(MechanicalEvent::SpinDown {
            from_rpm: preset.rpm,
            duration_secs: preset.spin_down_secs,
        });
        // Isolate the coast 150–330 ms after stopping, clear of the idle blend.
        for _ in 0..3600 {
            synth.next_sample();
        }
        let coast: Vec<_> = (0..4320).map(|_| synth.next_sample()).collect();
        let shaft = band_rms_energy(&coast, sr, 95.0, 120.0);
        let overspeed = band_rms_energy(&coast, sr, 130.0, 160.0);
        assert!(shaft > overspeed, "{name} shaft={shaft}, overspeed={overspeed}");
    }
}

#[test]
fn test_interrupted_startup_cancels_delayed_unpark() {
    let sr = 48_000;
    let mut synth = HddSynth::new(sr as f32, PRESETS[0].acoustic, 1.0, 1.0);
    synth.apply_event(MechanicalEvent::SpinUp { target_rpm: 7200.0, duration_secs: 1.0 });
    for _ in 0..sr / 10 {
        synth.next_sample();
    }
    synth.apply_event(MechanicalEvent::HeadPark);
    synth.apply_event(MechanicalEvent::SpinDown { from_rpm: 7200.0, duration_secs: 0.2 });
    for _ in 0..sr / 2 {
        synth.next_sample();
    }
    for _ in 0..sr / 2 {
        assert!(synth.next_sample().abs() < 1e-5);
    }
}

#[test]
fn test_telemetry_snapshot_json_roundtrip() {
    let original = TelemetrySnapshot {
        preset_id: "ibm-deskstar-75gxp".to_string(),
        display_name: "IBM Deskstar 75GXP 30GB (DTLA-307030)".to_string(),
        year: 2000,
        rpm: 7200.0,
        target_rpm: 7200.0,
        platter_angle: 0.421875,
        current_cylinder: 14_250,
        total_cylinders: 38_144,
        radial_pos: 0.37359,
        target_cylinder: 22_100,
        target_radial_pos: 0.57939,
        op_state: OpState::Seek,
        active_zone: 6,
        total_zones: 16,
        active_head: 2,
        iops: 118.5,
        throughput_mb_s: 24.375,
        last_seek_ms: 8.42,
        reads: 420,
        writes: 135,
        cache_hits: 99,
        read_pulse: 420,
        write_pulse: 135,
        last_io_radial: 0.57939,
        last_io_is_write: true,
        last_io_age_ms: 14.2,
        turbo: true,
    };

    let json = original.to_json();
    assert!(!json.contains('\n'));
    let parsed = TelemetrySnapshot::from_json(&json).expect("valid telemetry JSON");
    assert_eq!(parsed.preset_id, original.preset_id);
    assert_eq!(parsed.display_name, original.display_name);
    assert_eq!(parsed.year, original.year);
    assert!((parsed.rpm - original.rpm).abs() < 0.05);
    assert!((parsed.platter_angle - original.platter_angle).abs() < 1e-4);
    assert_eq!(parsed.current_cylinder, original.current_cylinder);
    assert_eq!(parsed.total_cylinders, original.total_cylinders);
    assert!((parsed.radial_pos - original.radial_pos).abs() < 1e-4);
    assert_eq!(parsed.target_cylinder, original.target_cylinder);
    assert_eq!(parsed.op_state, OpState::Seek);
    assert_eq!(parsed.active_zone, 6);
    assert_eq!(parsed.total_zones, 16);
    assert_eq!(parsed.active_head, 2);
    assert!((parsed.iops - original.iops).abs() < 0.1);
    assert!((parsed.throughput_mb_s - original.throughput_mb_s).abs() < 0.01);
    assert!((parsed.last_seek_ms - original.last_seek_ms).abs() < 0.01);
    assert_eq!(parsed.reads, 420);
    assert_eq!(parsed.writes, 135);
    assert_eq!(parsed.cache_hits, 99);
    assert_eq!(parsed.read_pulse, 420);
    assert_eq!(parsed.write_pulse, 135);
    assert!(parsed.last_io_is_write);
    assert!(parsed.turbo);
}

#[test]
fn test_lock_free_telemetry_and_control_stream() {
    let path = temp_path("telemetry_ctrl.img");
    let total_sectors = 131_072; // 64 MiB test disk
    let disk = SparseDisk::open_or_create(&path, total_sectors).unwrap();
    let preset = find_preset("quantum-fireball").unwrap();
    let physics = DrivePhysics::new(preset.clone(), total_sectors, None);
    let engine = Arc::new(Mutex::new(DriveEngine::new(
        disk,
        physics,
        0, // disable cache so every I/O hits simulated mechanics
        AudioHandle::disabled(),
        false,
    )));
    let shutdown = Arc::new(AtomicBool::new(false));
    let ctrl = ControlServer::start(
        "127.0.0.1:0".parse().unwrap(),
        Arc::clone(&engine),
        None,
        Arc::clone(&shutdown),
    )
    .unwrap();
    let addr = ctrl.local_addr();

    // Initially parked.
    let s0 = fetch_telemetry(addr).expect("initial TELEMETRY snapshot");
    assert_eq!(s0.preset_id, "quantum-fireball");
    assert_eq!(s0.op_state, OpState::Parked);
    assert_eq!(s0.rpm, 0.0);

    // Trigger a write near the inner zone and verify pulses, radial position, and IOPS update.
    {
        let mut eng = engine.lock().unwrap();
        let data = vec![0x5Au8; 16 * SECTOR_SIZE];
        let lba = (total_sectors - 64) as u32;
        let mut cdb = [0u8; 10];
        cdb[0] = 0x2A; // WRITE(10)
        cdb[2..6].copy_from_slice(&lba.to_be_bytes());
        cdb[7..9].copy_from_slice(&16u16.to_be_bytes());
        let resp = eng.execute_cdb(0, &cdb, &data);
        assert_eq!(resp.status, 0);
    }

    let s1 = fetch_telemetry(addr).expect("post-write TELEMETRY snapshot");
    assert_eq!(s1.writes, 1);
    assert_eq!(s1.write_pulse, 1);
    assert!(s1.last_io_is_write);
    assert!(s1.target_radial_pos > 0.85, "expected inner-zone radial > 0.85, got {}", s1.target_radial_pos);
    assert!(s1.iops > 0.0);

    // Open a live STREAM subscription and prove it delivers snapshots EVEN WHILE `engine.lock()`
    // is held by another thread (verifying lock-free non-blocking telemetry!).
    let mut reader = open_telemetry_stream(addr, 60).expect("open STREAM 60");
    {
        let _held_lock = engine.lock().unwrap();
        let mut line = String::new();
        reader.read_line(&mut line).expect("receive streamed snapshot while engine locked");
        let streamed = TelemetrySnapshot::from_json(&line).expect("valid streamed JSON");
        assert_eq!(streamed.preset_id, "quantum-fireball");
        assert_eq!(streamed.writes, 1);

        // Single-shot TELEMETRY must also succeed without blocking while engine is locked.
        let nonblocking = fetch_telemetry(addr).expect("TELEMETRY while engine locked");
        assert_eq!(nonblocking.writes, 1);
    }

    // Existing STATUS and SWITCH commands must remain fully compatible while STREAM is active.
    let sw = send_control_command(addr, "SWITCH wd-caviar").expect("SWITCH wd-caviar");
    assert!(sw.starts_with("OK switched to wd-caviar"), "unexpected reply: {sw}");
    let st = send_control_command(addr, "STATUS").expect("STATUS");
    assert!(st.starts_with("OK wd-caviar"), "unexpected STATUS: {st}");

    // Read a few streamed lines until the switched preset appears.
    let mut saw_caviar = false;
    for _ in 0..10 {
        let mut line = String::new();
        if reader.read_line(&mut line).is_ok() {
            if let Ok(snap) = TelemetrySnapshot::from_json(&line) {
                if snap.preset_id == "wd-caviar" {
                    saw_caviar = true;
                    break;
                }
            }
        }
    }
    assert!(saw_caviar, "expected STREAM to reflect live preset switch to wd-caviar");

    drop(reader);
    shutdown.store(true, Ordering::SeqCst);
    ctrl.join();
    let _ = std::fs::remove_file(&path);
}

#[test]
fn test_actuator_head_kinematics_stays_on_track_radius() {
    use eframe::egui::Pos2;

    let platter_center = Pos2::new(260.0, 230.0);
    let pivot = Pos2::new(112.0, 445.0);
    let arm_len = 232.0;
    let r_outer = 192.0;
    let r_inner = 74.0;

    for step in 0..=10 {
        let frac = step as f32 / 10.0;
        let r_track = r_outer - frac * (r_outer - r_inner);
        let head = solve_actuator_head_pos(platter_center, pivot, arm_len, r_track);
        let dist_to_center = (head - platter_center).length();
        let dist_to_pivot = (head - pivot).length();
        assert!(
            (dist_to_center - r_track).abs() < 0.25,
            "head distance to platter center ({dist_to_center}) should match r_track ({r_track})"
        );
        assert!(
            (dist_to_pivot - arm_len).abs() < 0.25,
            "head distance to pivot ({dist_to_pivot}) should match arm_len ({arm_len})"
        );
    }
}

#[test]
fn test_turbo_mode_bypasses_mechanical_delays_and_toggles_via_control() {
    let path = temp_path("turbo_ctrl.img");
    let total_sectors = 131_072; // 64 MiB test disk
    let disk = SparseDisk::open_or_create(&path, total_sectors).unwrap();
    let preset = find_preset("wd-caviar").unwrap();
    let mut physics = DrivePhysics::new(preset.clone(), total_sectors, None);
    physics.set_simulated_clock(0.0);
    let mut engine_inner = DriveEngine::new(
        disk,
        physics,
        0, // no cache so every I/O exercises mechanical vs turbo path
        AudioHandle::disabled(),
        true, // simulate_delay enabled
    );
    engine_inner.spin_up_now();
    engine_inner.physics.advance_simulated_clock(10.0);
    engine_inner.physics.update_spindle();

    let engine = Arc::new(Mutex::new(engine_inner));
    let shutdown = Arc::new(AtomicBool::new(false));
    let ctrl = ControlServer::start(
        "127.0.0.1:0".parse().unwrap(),
        Arc::clone(&engine),
        None,
        Arc::clone(&shutdown),
    )
    .unwrap();
    let addr = ctrl.local_addr();

    // Helper to build a READ(10) CDB.
    let read_cdb = |lba: u32, blocks: u16| -> [u8; 10] {
        let mut cdb = [0u8; 10];
        cdb[0] = 0x28;
        cdb[2..6].copy_from_slice(&lba.to_be_bytes());
        cdb[7..9].copy_from_slice(&blocks.to_be_bytes());
        cdb
    };

    // Baseline: turbo off -> full-stroke seek to inner zone incurs authentic > 15 ms delay.
    let snap0 = fetch_telemetry(addr).expect("initial telemetry");
    assert!(!snap0.turbo);
    let st0 = send_control_command(addr, "STATUS").expect("initial STATUS");
    assert!(st0.contains("turbo: off"), "expected turbo: off in {st0}");

    {
        let mut eng = engine.lock().unwrap();
        let resp = eng.execute_cdb(0, &read_cdb((total_sectors - 32) as u32, 16), &[]);
        assert_eq!(resp.status, 0);
        assert!(
            resp.delay >= Duration::from_millis(15),
            "expected vintage seek delay >= 15 ms, got {:?}",
            resp.delay
        );
    }

    // Enable turbo via control socket: lock-free, preserves wd-caviar preset, bypasses all delays.
    let on_reply = send_control_command(addr, "TURBO ON").expect("TURBO ON");
    assert!(on_reply.starts_with("OK turbo=on"), "unexpected reply: {on_reply}");
    let snap1 = fetch_telemetry(addr).expect("telemetry with turbo on");
    assert!(snap1.turbo);
    assert_eq!(snap1.preset_id, "wd-caviar");
    let st1 = send_control_command(addr, "STATUS").expect("STATUS with turbo on");
    assert!(st1.contains("turbo: on"), "expected turbo: on in {st1}");

    {
        let mut eng = engine.lock().unwrap();
        // Full-stroke read back to outer zone (LBA 0) must have ZERO delay in turbo mode.
        let r_resp = eng.execute_cdb(0, &read_cdb(0, 16), &[]);
        assert_eq!(r_resp.status, 0);
        assert_eq!(r_resp.delay, Duration::ZERO);

        // Full-stroke write to inner zone must also have ZERO delay in turbo mode.
        let mut w_cdb = [0u8; 10];
        w_cdb[0] = 0x2A;
        w_cdb[2..6].copy_from_slice(&((total_sectors - 32) as u32).to_be_bytes());
        w_cdb[7..9].copy_from_slice(&16u16.to_be_bytes());
        let data = vec![0x3Cu8; 16 * SECTOR_SIZE];
        let w_resp = eng.execute_cdb(0, &w_cdb, &data);
        assert_eq!(w_resp.status, 0);
        assert_eq!(w_resp.delay, Duration::ZERO);
    }

    // Toggle turbo back off via TURBO TOGGLE: authentic mechanical delays resume immediately.
    let off_reply = send_control_command(addr, "TURBO TOGGLE").expect("TURBO TOGGLE");
    assert!(off_reply.starts_with("OK turbo=off"), "unexpected reply: {off_reply}");
    let snap2 = fetch_telemetry(addr).expect("telemetry with turbo off");
    assert!(!snap2.turbo);

    {
        let mut eng = engine.lock().unwrap();
        let resp = eng.execute_cdb(0, &read_cdb(0, 16), &[]);
        assert_eq!(resp.status, 0);
        assert!(
            resp.delay >= Duration::from_millis(15),
            "expected vintage seek delay >= 15 ms after turbo off, got {:?}",
            resp.delay
        );
    }

    shutdown.store(true, Ordering::SeqCst);
    ctrl.join();
    let _ = std::fs::remove_file(&path);
}

#[test]
fn each_rendered_idle_retains_its_own_recorded_motor_line() {
    // Four measured narrow bands after adapting the donor shaft speeds.
    // Compare against the other recordings at identical output rates.
    let tones = [9119., 575., 1443., 6269.];
    for rate in [44_100., 48_000.] {
        let mut energy = [[0.; 4]; 4];
        for (i, p) in PRESETS.iter().enumerate() {
            let mut player = HddSynth::new(rate, p.acoustic, 0.85, 0.7);
            player.apply_event(MechanicalEvent::SpinUp {
                target_rpm: p.rpm,
                duration_secs: p.spin_up_secs,
            });
            for _ in 0..((p.spin_up_secs + 0.3) * rate as f64) as usize {
                player.next_sample();
            }
            let idle: Vec<_> = (0..16384).map(|_| player.next_sample()).collect();
            let hz = p.rpm as f32 / 60.;
            assert!(band_rms_energy(&idle, rate, hz - 10., hz + 10.) > 0.001);
            for (j, tone) in tones.iter().enumerate() {
                energy[i][j] = band_rms_energy(&idle, rate, tone - 12., tone + 12.);
            }
        }
        for i in 0..4 {
            for j in 0..4 {
                if i != j {
                    assert!(
                        energy[i][i] > energy[j][i],
                        "recording {i}, {rate} Hz: {energy:?}"
                    );
                }
            }
        }
    }
}
