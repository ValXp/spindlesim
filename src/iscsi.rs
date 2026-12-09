use std::collections::HashMap;
use std::io::{self, Read, Write};
use std::net::{SocketAddr, TcpListener, TcpStream};
use std::sync::atomic::{AtomicBool, AtomicU16, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

use crate::scsi::{DriveEngine, STATUS_GOOD};

const OP_NOP_OUT: u8 = 0x00;
const OP_SCSI_CMD: u8 = 0x01;
const OP_LOGIN_REQ: u8 = 0x03;
const OP_TEXT_REQ: u8 = 0x04;
const OP_DATA_OUT: u8 = 0x05;
const OP_LOGOUT_REQ: u8 = 0x06;

const OP_NOP_IN: u8 = 0x20;
const OP_SCSI_RESP: u8 = 0x21;
const OP_LOGIN_RESP: u8 = 0x23;
const OP_TEXT_RESP: u8 = 0x24;
const OP_DATA_IN: u8 = 0x25;
const OP_LOGOUT_RESP: u8 = 0x26;
const OP_R2T: u8 = 0x31;

const DEFAULT_MAX_RECV_DATA_SEGMENT_LEN: usize = 8192;
const TARGET_MAX_RECV_DATA_SEGMENT_LEN: usize = 262_144;
const DEFAULT_MAX_BURST_LEN: usize = 262_144;

/// Configuration for the local iSCSI target server.
#[derive(Debug, Clone)]
pub struct IscsiConfig {
    pub bind_addr: SocketAddr,
    pub target_iqn: String,
    pub verbose: bool,
}

/// RFC 3720 / 7143 iSCSI target server backed by a `DriveEngine`.
pub struct IscsiServer {
    listener: TcpListener,
    local_addr: SocketAddr,
    target_iqn: String,
    verbose: bool,
    engine: Arc<Mutex<DriveEngine>>,
    shutdown: Arc<AtomicBool>,
    next_tsih: Arc<AtomicU16>,
}

impl IscsiServer {
    pub fn bind(
        config: IscsiConfig,
        engine: Arc<Mutex<DriveEngine>>,
        shutdown: Arc<AtomicBool>,
    ) -> io::Result<Self> {
        let listener = TcpListener::bind(config.bind_addr)?;
        let local_addr = listener.local_addr()?;
        listener.set_nonblocking(true)?;
        Ok(Self {
            listener,
            local_addr,
            target_iqn: config.target_iqn,
            verbose: config.verbose,
            engine,
            shutdown,
            next_tsih: Arc::new(AtomicU16::new(1)),
        })
    }

    pub fn local_addr(&self) -> SocketAddr {
        self.local_addr
    }

    pub fn run(&self) -> io::Result<()> {
        while !self.shutdown.load(Ordering::Relaxed) {
            match self.listener.accept() {
                Ok((stream, peer)) => {
                    let _ = stream.set_nodelay(true);
                    let _ = stream.set_nonblocking(false);
                    let _ = stream.set_read_timeout(Some(Duration::from_millis(500)));
                    let engine = Arc::clone(&self.engine);
                    let shutdown = Arc::clone(&self.shutdown);
                    let target_iqn = self.target_iqn.clone();
                    let local_addr = self.local_addr;
                    let verbose = self.verbose;
                    let tsih = self.next_tsih.fetch_add(1, Ordering::Relaxed).max(1);

                    thread::spawn(move || {
                        if verbose {
                            eprintln!("[iscsi] connection from {peer}");
                        }
                        if let Err(err) = handle_connection(
                            stream,
                            local_addr,
                            target_iqn,
                            tsih,
                            verbose,
                            engine,
                            shutdown,
                        ) {
                            if verbose && err.kind() != io::ErrorKind::UnexpectedEof {
                                eprintln!("[iscsi] connection {peer} closed: {err}");
                            }
                        } else if verbose {
                            eprintln!("[iscsi] connection {peer} logged out");
                        }
                    });
                }
                Err(err) if err.kind() == io::ErrorKind::WouldBlock => {
                    thread::sleep(Duration::from_millis(25));
                }
                Err(err) => return Err(err),
            }
        }
        Ok(())
    }
}

struct SessionState {
    target_iqn: String,
    local_addr: SocketAddr,
    tsih: u16,
    isid: [u8; 6],
    stat_sn: u32,
    exp_cmd_sn: u32,
    max_recv_data_seg_len: usize,
    max_burst_len: usize,
    initial_r2t: bool,
    immediate_data: bool,
    discovery: bool,
    full_feature: bool,
    next_ttt: u32,
    verbose: bool,
}

impl SessionState {
    fn new(target_iqn: String, local_addr: SocketAddr, tsih: u16, verbose: bool) -> Self {
        Self {
            target_iqn,
            local_addr,
            tsih,
            isid: [0; 6],
            stat_sn: 0,
            exp_cmd_sn: 0,
            max_recv_data_seg_len: DEFAULT_MAX_RECV_DATA_SEGMENT_LEN,
            max_burst_len: DEFAULT_MAX_BURST_LEN,
            initial_r2t: true,
            immediate_data: true,
            discovery: false,
            full_feature: false,
            next_ttt: 1,
            verbose,
        }
    }

    fn max_cmd_sn(&self) -> u32 {
        // Single-command window matching a single-queue 2000-era IDE drive.
        self.exp_cmd_sn
    }

    fn alloc_ttt(&mut self) -> u32 {
        let ttt = self.next_ttt;
        self.next_ttt = self.next_ttt.wrapping_add(1);
        if self.next_ttt == 0 || self.next_ttt == 0xFFFF_FFFF {
            self.next_ttt = 1;
        }
        ttt
    }
}

struct Pdu {
    bhs: [u8; 48],
    data: Vec<u8>,
}

fn read_pdu(stream: &mut TcpStream, shutdown: &AtomicBool) -> io::Result<Option<Pdu>> {
    let mut bhs = [0u8; 48];
    let mut offset = 0usize;
    while offset < 48 {
        if shutdown.load(Ordering::Relaxed) {
            return Ok(None);
        }
        match stream.read(&mut bhs[offset..]) {
            Ok(0) => {
                if offset == 0 {
                    return Ok(None);
                }
                return Err(io::Error::new(
                    io::ErrorKind::UnexpectedEof,
                    "truncated iSCSI BHS",
                ));
            }
            Ok(n) => offset += n,
            Err(err)
                if err.kind() == io::ErrorKind::WouldBlock
                    || err.kind() == io::ErrorKind::TimedOut =>
            {
                continue;
            }
            Err(err) => return Err(err),
        }
    }

    let ahs_bytes = (bhs[4] as usize) * 4;
    let data_len = ((bhs[5] as usize) << 16) | ((bhs[6] as usize) << 8) | (bhs[7] as usize);

    if ahs_bytes > 0 {
        let mut ahs = vec![0u8; ahs_bytes];
        read_exact_with_timeout(stream, &mut ahs)?;
    }

    let mut data = vec![0u8; data_len];
    if data_len > 0 {
        read_exact_with_timeout(stream, &mut data)?;
        let pad = (4 - (data_len % 4)) % 4;
        if pad > 0 {
            let mut pad_buf = [0u8; 3];
            read_exact_with_timeout(stream, &mut pad_buf[..pad])?;
        }
    }

    Ok(Some(Pdu { bhs, data }))
}

fn read_exact_with_timeout(stream: &mut TcpStream, mut buf: &mut [u8]) -> io::Result<()> {
    while !buf.is_empty() {
        match stream.read(buf) {
            Ok(0) => {
                return Err(io::Error::new(
                    io::ErrorKind::UnexpectedEof,
                    "unexpected EOF reading iSCSI payload",
                ));
            }
            Ok(n) => {
                let tmp = buf;
                buf = &mut tmp[n..];
            }
            Err(err)
                if err.kind() == io::ErrorKind::WouldBlock
                    || err.kind() == io::ErrorKind::TimedOut =>
            {
                continue;
            }
            Err(err) => return Err(err),
        }
    }
    Ok(())
}

fn write_pdu(stream: &mut TcpStream, bhs: &mut [u8; 48], data: &[u8]) -> io::Result<()> {
    let len = data.len();
    bhs[4] = 0; // TotalAHSLength = 0
    bhs[5] = ((len >> 16) & 0xFF) as u8;
    bhs[6] = ((len >> 8) & 0xFF) as u8;
    bhs[7] = (len & 0xFF) as u8;

    stream.write_all(bhs)?;
    if !data.is_empty() {
        stream.write_all(data)?;
        let pad = (4 - (len % 4)) % 4;
        if pad > 0 {
            let zeros = [0u8; 3];
            stream.write_all(&zeros[..pad])?;
        }
    }
    Ok(())
}

fn parse_kv_pairs(data: &[u8]) -> Vec<(String, String)> {
    let mut pairs = Vec::new();
    for entry in data.split(|&b| b == 0) {
        if entry.is_empty() {
            continue;
        }
        if let Ok(s) = std::str::from_utf8(entry) {
            if let Some((k, v)) = s.split_once('=') {
                pairs.push((k.to_string(), v.to_string()));
            }
        }
    }
    pairs
}

fn encode_kv_pairs(pairs: &[(&str, String)]) -> Vec<u8> {
    let mut out = Vec::new();
    for (k, v) in pairs {
        out.extend_from_slice(k.as_bytes());
        out.push(b'=');
        out.extend_from_slice(v.as_bytes());
        out.push(0);
    }
    out
}

fn handle_connection(
    mut stream: TcpStream,
    local_addr: SocketAddr,
    target_iqn: String,
    tsih: u16,
    verbose: bool,
    engine: Arc<Mutex<DriveEngine>>,
    shutdown: Arc<AtomicBool>,
) -> io::Result<()> {
    let mut sess = SessionState::new(target_iqn, local_addr, tsih, verbose);

    while let Some(pdu) = read_pdu(&mut stream, &shutdown)? {
        let opcode = pdu.bhs[0] & 0x3F;
        let immediate = (pdu.bhs[0] & 0x40) != 0;

        match opcode {
            OP_LOGIN_REQ => {
                handle_login(&mut stream, &mut sess, &pdu, &engine)?;
            }
            OP_TEXT_REQ => {
                handle_text(&mut stream, &mut sess, &pdu, immediate)?;
            }
            OP_NOP_OUT => {
                handle_nop_out(&mut stream, &mut sess, &pdu, immediate)?;
            }
            OP_SCSI_CMD => {
                handle_scsi_cmd(&mut stream, &mut sess, &pdu, immediate, &engine, &shutdown)?;
            }
            OP_LOGOUT_REQ => {
                handle_logout(&mut stream, &mut sess, &pdu, immediate)?;
                break;
            }
            other => {
                if sess.verbose {
                    eprintln!("[iscsi] ignoring unsupported opcode 0x{other:02x}");
                }
                break;
            }
        }
    }

    Ok(())
}

fn handle_login(
    stream: &mut TcpStream,
    sess: &mut SessionState,
    pdu: &Pdu,
    engine: &Arc<Mutex<DriveEngine>>,
) -> io::Result<()> {
    let transit = (pdu.bhs[1] & 0x80) != 0;
    let csg = (pdu.bhs[1] >> 2) & 0x03;
    let nsg = pdu.bhs[1] & 0x03;
    sess.isid.copy_from_slice(&pdu.bhs[8..14]);
    let itt = &pdu.bhs[16..20];
    let cmd_sn = u32::from_be_bytes([pdu.bhs[24], pdu.bhs[25], pdu.bhs[26], pdu.bhs[27]]);

    if !sess.full_feature && sess.stat_sn == 0 {
        sess.exp_cmd_sn = cmd_sn;
    }

    let kvs: HashMap<String, String> = parse_kv_pairs(&pdu.data).into_iter().collect();
    if let Some(st) = kvs.get("SessionType") {
        sess.discovery = st.eq_ignore_ascii_case("Discovery");
    }

    let mut reply_kvs: Vec<(&str, String)> = Vec::new();

    if csg == 0 && kvs.contains_key("AuthMethod") {
        reply_kvs.push(("AuthMethod", "None".to_string()));
    }

    if csg == 1 || (csg == 0 && transit && nsg == 3) {
        reply_kvs.push(("TargetPortalGroupTag", "1".to_string()));

        if kvs.contains_key("HeaderDigest") {
            reply_kvs.push(("HeaderDigest", "None".to_string()));
        }
        if kvs.contains_key("DataDigest") {
            reply_kvs.push(("DataDigest", "None".to_string()));
        }
        if let Some(v) = kvs.get("MaxRecvDataSegmentLength") {
            if let Ok(parsed) = v.parse::<usize>() {
                sess.max_recv_data_seg_len = parsed.max(512);
            }
            reply_kvs.push((
                "MaxRecvDataSegmentLength",
                TARGET_MAX_RECV_DATA_SEGMENT_LEN.to_string(),
            ));
        }
        if !sess.discovery {
            if let Some(v) = kvs.get("MaxBurstLength") {
                if let Ok(parsed) = v.parse::<usize>() {
                    sess.max_burst_len = parsed.clamp(4096, DEFAULT_MAX_BURST_LEN);
                }
                reply_kvs.push(("MaxBurstLength", sess.max_burst_len.to_string()));
            }
            if let Some(v) = kvs.get("FirstBurstLength") {
                let first = v
                    .parse::<usize>()
                    .unwrap_or(65_536)
                    .clamp(4096, sess.max_burst_len);
                reply_kvs.push(("FirstBurstLength", first.to_string()));
            }
            if let Some(v) = kvs.get("InitialR2T") {
                sess.initial_r2t = v.eq_ignore_ascii_case("Yes");
                reply_kvs.push((
                    "InitialR2T",
                    if sess.initial_r2t { "Yes" } else { "No" }.to_string(),
                ));
            }
            if let Some(v) = kvs.get("ImmediateData") {
                sess.immediate_data = v.eq_ignore_ascii_case("Yes");
                reply_kvs.push((
                    "ImmediateData",
                    if sess.immediate_data { "Yes" } else { "No" }.to_string(),
                ));
            }
            if kvs.contains_key("MaxConnections") {
                reply_kvs.push(("MaxConnections", "1".to_string()));
            }
            if kvs.contains_key("MaxOutstandingR2T") {
                reply_kvs.push(("MaxOutstandingR2T", "1".to_string()));
            }
            if kvs.contains_key("DataPDUInOrder") {
                reply_kvs.push(("DataPDUInOrder", "Yes".to_string()));
            }
            if kvs.contains_key("DataSequenceInOrder") {
                reply_kvs.push(("DataSequenceInOrder", "Yes".to_string()));
            }
        }
        if kvs.contains_key("DefaultTime2Wait") {
            reply_kvs.push(("DefaultTime2Wait", "2".to_string()));
        }
        if kvs.contains_key("DefaultTime2Retain") {
            reply_kvs.push(("DefaultTime2Retain", "0".to_string()));
        }
        if kvs.contains_key("ErrorRecoveryLevel") {
            reply_kvs.push(("ErrorRecoveryLevel", "0".to_string()));
        }
    }

    let entering_ffp = transit && nsg == 3;
    if entering_ffp {
        sess.full_feature = true;
        if !sess.discovery {
            if let Ok(mut eng) = engine.lock() {
                eng.spin_up_now();
            }
        }
    }

    let mut resp_bhs = [0u8; 48];
    resp_bhs[0] = OP_LOGIN_RESP;
    resp_bhs[1] = if transit { 0x80 } else { 0x00 } | ((csg & 0x03) << 2) | (nsg & 0x03);
    resp_bhs[2] = 0x00; // Version-max
    resp_bhs[3] = 0x00; // Version-active
    resp_bhs[8..14].copy_from_slice(&sess.isid);
    if entering_ffp {
        resp_bhs[14..16].copy_from_slice(&sess.tsih.to_be_bytes());
    }
    resp_bhs[16..20].copy_from_slice(itt);
    resp_bhs[24..28].copy_from_slice(&sess.stat_sn.to_be_bytes());
    sess.stat_sn = sess.stat_sn.wrapping_add(1);
    resp_bhs[28..32].copy_from_slice(&sess.exp_cmd_sn.to_be_bytes());
    resp_bhs[32..36].copy_from_slice(&sess.max_cmd_sn().to_be_bytes());
    resp_bhs[36] = 0x00; // Status-Class: Success
    resp_bhs[37] = 0x00; // Status-Detail: Success

    let payload = encode_kv_pairs(&reply_kvs);
    write_pdu(stream, &mut resp_bhs, &payload)
}

fn handle_text(
    stream: &mut TcpStream,
    sess: &mut SessionState,
    pdu: &Pdu,
    immediate: bool,
) -> io::Result<()> {
    let cmd_sn = u32::from_be_bytes([pdu.bhs[24], pdu.bhs[25], pdu.bhs[26], pdu.bhs[27]]);
    if !immediate {
        sess.exp_cmd_sn = cmd_sn.wrapping_add(1);
    }

    let kvs = parse_kv_pairs(&pdu.data);
    let mut reply_kvs: Vec<(&str, String)> = Vec::new();

    for (k, v) in &kvs {
        if k == "SendTargets" && (v == "All" || v == &sess.target_iqn || v.is_empty()) {
            let portal = format_target_portal(sess.local_addr);
            reply_kvs.push(("TargetName", sess.target_iqn.clone()));
            reply_kvs.push(("TargetAddress", format!("{portal},1")));
        }
    }

    let mut resp_bhs = [0u8; 48];
    resp_bhs[0] = OP_TEXT_RESP;
    resp_bhs[1] = 0x80; // Final
    resp_bhs[8..16].copy_from_slice(&pdu.bhs[8..16]);
    resp_bhs[16..20].copy_from_slice(&pdu.bhs[16..20]);
    resp_bhs[20..24].copy_from_slice(&0xFFFF_FFFFu32.to_be_bytes());
    resp_bhs[24..28].copy_from_slice(&sess.stat_sn.to_be_bytes());
    sess.stat_sn = sess.stat_sn.wrapping_add(1);
    resp_bhs[28..32].copy_from_slice(&sess.exp_cmd_sn.to_be_bytes());
    resp_bhs[32..36].copy_from_slice(&sess.max_cmd_sn().to_be_bytes());

    let payload = encode_kv_pairs(&reply_kvs);
    write_pdu(stream, &mut resp_bhs, &payload)
}

fn handle_nop_out(
    stream: &mut TcpStream,
    sess: &mut SessionState,
    pdu: &Pdu,
    immediate: bool,
) -> io::Result<()> {
    let itt = u32::from_be_bytes([pdu.bhs[16], pdu.bhs[17], pdu.bhs[18], pdu.bhs[19]]);
    let cmd_sn = u32::from_be_bytes([pdu.bhs[24], pdu.bhs[25], pdu.bhs[26], pdu.bhs[27]]);
    if !immediate {
        sess.exp_cmd_sn = cmd_sn.wrapping_add(1);
    }
    if itt == 0xFFFF_FFFF {
        return Ok(());
    }

    let mut resp_bhs = [0u8; 48];
    resp_bhs[0] = OP_NOP_IN;
    resp_bhs[1] = 0x80;
    resp_bhs[8..16].copy_from_slice(&pdu.bhs[8..16]);
    resp_bhs[16..20].copy_from_slice(&pdu.bhs[16..20]);
    resp_bhs[20..24].copy_from_slice(&0xFFFF_FFFFu32.to_be_bytes());
    resp_bhs[24..28].copy_from_slice(&sess.stat_sn.to_be_bytes());
    sess.stat_sn = sess.stat_sn.wrapping_add(1);
    resp_bhs[28..32].copy_from_slice(&sess.exp_cmd_sn.to_be_bytes());
    resp_bhs[32..36].copy_from_slice(&sess.max_cmd_sn().to_be_bytes());

    write_pdu(stream, &mut resp_bhs, &pdu.data)
}

fn handle_logout(
    stream: &mut TcpStream,
    sess: &mut SessionState,
    pdu: &Pdu,
    immediate: bool,
) -> io::Result<()> {
    let cmd_sn = u32::from_be_bytes([pdu.bhs[24], pdu.bhs[25], pdu.bhs[26], pdu.bhs[27]]);
    if !immediate {
        sess.exp_cmd_sn = cmd_sn.wrapping_add(1);
    }

    let mut resp_bhs = [0u8; 48];
    resp_bhs[0] = OP_LOGOUT_RESP;
    resp_bhs[1] = 0x80;
    resp_bhs[2] = 0x00; // Closed successfully
    resp_bhs[16..20].copy_from_slice(&pdu.bhs[16..20]);
    resp_bhs[24..28].copy_from_slice(&sess.stat_sn.to_be_bytes());
    sess.stat_sn = sess.stat_sn.wrapping_add(1);
    resp_bhs[28..32].copy_from_slice(&sess.exp_cmd_sn.to_be_bytes());
    resp_bhs[32..36].copy_from_slice(&sess.max_cmd_sn().to_be_bytes());

    write_pdu(stream, &mut resp_bhs, &[])
}

fn handle_scsi_cmd(
    stream: &mut TcpStream,
    sess: &mut SessionState,
    pdu: &Pdu,
    immediate: bool,
    engine: &Arc<Mutex<DriveEngine>>,
    shutdown: &AtomicBool,
) -> io::Result<()> {
    let mut final_bit = (pdu.bhs[1] & 0x80) != 0;
    let is_read = (pdu.bhs[1] & 0x40) != 0;
    let is_write = (pdu.bhs[1] & 0x20) != 0;
    let lun = u16::from_be_bytes([pdu.bhs[8], pdu.bhs[9]]) as u64;
    let itt = [pdu.bhs[16], pdu.bhs[17], pdu.bhs[18], pdu.bhs[19]];
    let expected_len =
        u32::from_be_bytes([pdu.bhs[20], pdu.bhs[21], pdu.bhs[22], pdu.bhs[23]]) as usize;
    let cmd_sn = u32::from_be_bytes([pdu.bhs[24], pdu.bhs[25], pdu.bhs[26], pdu.bhs[27]]);
    let cdb = &pdu.bhs[32..48];

    if !immediate {
        sess.exp_cmd_sn = cmd_sn.wrapping_add(1);
    }

    // Collect full Data-Out payload for write commands (immediate + unsolicited + R2T).
    let mut write_buf = Vec::new();
    if is_write && expected_len > 0 {
        write_buf.resize(expected_len, 0);
        let imm_len = pdu.data.len().min(expected_len);
        write_buf[..imm_len].copy_from_slice(&pdu.data[..imm_len]);
        let mut received = imm_len;

        // Drain any remaining unsolicited Data-Out PDUs if F=0.
        while !final_bit && received < expected_len {
            let Some(dpdu) = read_pdu(stream, shutdown)? else {
                return Err(io::Error::new(
                    io::ErrorKind::UnexpectedEof,
                    "EOF waiting for unsolicited Data-Out",
                ));
            };
            let op = dpdu.bhs[0] & 0x3F;
            if op == OP_NOP_OUT {
                handle_nop_out(stream, sess, &dpdu, (dpdu.bhs[0] & 0x40) != 0)?;
                continue;
            }
            if op != OP_DATA_OUT {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    "expected SCSI Data-Out PDU",
                ));
            }
            final_bit = (dpdu.bhs[1] & 0x80) != 0;
            let buf_off = u32::from_be_bytes([
                dpdu.bhs[40],
                dpdu.bhs[41],
                dpdu.bhs[42],
                dpdu.bhs[43],
            ]) as usize;
            let copy_end = (buf_off + dpdu.data.len()).min(expected_len);
            if buf_off < copy_end {
                write_buf[buf_off..copy_end].copy_from_slice(&dpdu.data[..copy_end - buf_off]);
                received = received.max(copy_end);
            }
        }

        // Request remaining write data via R2T PDUs.
        let mut r2t_sn = 0u32;
        while received < expected_len {
            let chunk = (expected_len - received).min(sess.max_burst_len);
            let ttt = sess.alloc_ttt();

            let mut r2t_bhs = [0u8; 48];
            r2t_bhs[0] = OP_R2T;
            r2t_bhs[1] = 0x80;
            r2t_bhs[8..16].copy_from_slice(&pdu.bhs[8..16]);
            r2t_bhs[16..20].copy_from_slice(&itt);
            r2t_bhs[20..24].copy_from_slice(&ttt.to_be_bytes());
            r2t_bhs[24..28].copy_from_slice(&sess.stat_sn.to_be_bytes());
            r2t_bhs[28..32].copy_from_slice(&sess.exp_cmd_sn.to_be_bytes());
            r2t_bhs[32..36].copy_from_slice(&sess.max_cmd_sn().to_be_bytes());
            r2t_bhs[36..40].copy_from_slice(&r2t_sn.to_be_bytes());
            r2t_bhs[40..44].copy_from_slice(&(received as u32).to_be_bytes());
            r2t_bhs[44..48].copy_from_slice(&(chunk as u32).to_be_bytes());
            write_pdu(stream, &mut r2t_bhs, &[])?;
            r2t_sn = r2t_sn.wrapping_add(1);

            let target_end = received + chunk;
            loop {
                let Some(dpdu) = read_pdu(stream, shutdown)? else {
                    return Err(io::Error::new(
                        io::ErrorKind::UnexpectedEof,
                        "EOF waiting for R2T Data-Out",
                    ));
                };
                let op = dpdu.bhs[0] & 0x3F;
                if op == OP_NOP_OUT {
                    handle_nop_out(stream, sess, &dpdu, (dpdu.bhs[0] & 0x40) != 0)?;
                    continue;
                }
                if op != OP_DATA_OUT {
                    return Err(io::Error::new(
                        io::ErrorKind::InvalidData,
                        "expected Data-Out for R2T",
                    ));
                }
                let is_final = (dpdu.bhs[1] & 0x80) != 0;
                let buf_off = u32::from_be_bytes([
                    dpdu.bhs[40],
                    dpdu.bhs[41],
                    dpdu.bhs[42],
                    dpdu.bhs[43],
                ]) as usize;
                let copy_end = (buf_off + dpdu.data.len()).min(expected_len);
                if buf_off < copy_end {
                    write_buf[buf_off..copy_end].copy_from_slice(&dpdu.data[..copy_end - buf_off]);
                    received = received.max(copy_end);
                }
                if is_final || received >= target_end {
                    break;
                }
            }
        }
    }

    // Execute SCSI command and simulate exact mechanical delay while holding the single-actuator lock.
    let scsi_resp = {
        let mut eng = engine
            .lock()
            .map_err(|_| io::Error::other("drive engine lock poisoned"))?;
        let resp = eng.execute_cdb(lun, cdb, &write_buf);
        if !resp.delay.is_zero() {
            thread::sleep(resp.delay);
        }
        resp
    };

    if sess.verbose {
        if let Some(t) = scsi_resp.timing {
            eprintln!(
                "[io] op=0x{:02x} cyl={} zone={} seek={:.2}ms rot={:.2}ms xfer={:.2}ms total={:.2}ms{}",
                cdb[0],
                t.target_cylinder,
                t.target_zone,
                t.seek_ms,
                t.rotational_ms,
                t.transfer_ms,
                t.total_ms(),
                if t.cache_hit { " (cache)" } else { "" }
            );
        }
    }

    // Send Data-In PDUs (with piggybacked GOOD status on final PDU when appropriate) or SCSI Response.
    let send_len = scsi_resp.data_in.len().min(expected_len);
    if scsi_resp.status == STATUS_GOOD && send_len > 0 {
        let underflow = expected_len.saturating_sub(send_len);
        let overflow = scsi_resp.data_in.len().saturating_sub(expected_len);
        let max_seg = sess.max_recv_data_seg_len.max(512);

        let mut offset = 0usize;
        let mut data_sn = 0u32;
        while offset < send_len {
            let chunk_len = (send_len - offset).min(max_seg);
            let is_last = offset + chunk_len >= send_len;

            let mut di_bhs = [0u8; 48];
            di_bhs[0] = OP_DATA_IN;
            if is_last {
                let mut flags = 0x80 | 0x01; // F=1, S=1 (phase collapse with GOOD status)
                if underflow > 0 {
                    flags |= 0x02; // U
                } else if overflow > 0 {
                    flags |= 0x04; // O
                }
                di_bhs[1] = flags;
                di_bhs[3] = STATUS_GOOD;
                di_bhs[24..28].copy_from_slice(&sess.stat_sn.to_be_bytes());
                sess.stat_sn = sess.stat_sn.wrapping_add(1);
                let residual = if underflow > 0 {
                    underflow as u32
                } else {
                    overflow as u32
                };
                di_bhs[44..48].copy_from_slice(&residual.to_be_bytes());
            } else {
                di_bhs[1] = 0x00;
            }
            di_bhs[16..20].copy_from_slice(&itt);
            di_bhs[20..24].copy_from_slice(&0xFFFF_FFFFu32.to_be_bytes());
            di_bhs[28..32].copy_from_slice(&sess.exp_cmd_sn.to_be_bytes());
            di_bhs[32..36].copy_from_slice(&sess.max_cmd_sn().to_be_bytes());
            di_bhs[36..40].copy_from_slice(&data_sn.to_be_bytes());
            di_bhs[40..44].copy_from_slice(&(offset as u32).to_be_bytes());

            write_pdu(stream, &mut di_bhs, &scsi_resp.data_in[offset..offset + chunk_len])?;
            offset += chunk_len;
            data_sn = data_sn.wrapping_add(1);
        }
        return Ok(());
    }

    // SCSI Response PDU (zero-data GOOD, zero-expected-length overflow, or CHECK CONDITION with Sense Data).
    let mut resp_bhs = [0u8; 48];
    resp_bhs[0] = OP_SCSI_RESP;
    let mut resp_flags = 0x80u8;
    if scsi_resp.status == STATUS_GOOD {
        if scsi_resp.data_in.len() > expected_len {
            resp_flags |= 0x04; // Residual Overflow (O)
            let residual = (scsi_resp.data_in.len() - expected_len) as u32;
            resp_bhs[44..48].copy_from_slice(&residual.to_be_bytes());
        } else if is_read && expected_len > scsi_resp.data_in.len() {
            resp_flags |= 0x02; // Residual Underflow (U)
            let residual = (expected_len - scsi_resp.data_in.len()) as u32;
            resp_bhs[44..48].copy_from_slice(&residual.to_be_bytes());
        }
    }
    resp_bhs[1] = resp_flags;
    resp_bhs[2] = 0x00; // Command Completed at Target
    resp_bhs[3] = scsi_resp.status;
    resp_bhs[16..20].copy_from_slice(&itt);
    resp_bhs[24..28].copy_from_slice(&sess.stat_sn.to_be_bytes());
    sess.stat_sn = sess.stat_sn.wrapping_add(1);
    resp_bhs[28..32].copy_from_slice(&sess.exp_cmd_sn.to_be_bytes());
    resp_bhs[32..36].copy_from_slice(&sess.max_cmd_sn().to_be_bytes());

    let mut sense_payload = Vec::new();
    if let Some(sense) = scsi_resp.sense {
        let slen = sense.len() as u16;
        sense_payload.extend_from_slice(&slen.to_be_bytes());
        sense_payload.extend_from_slice(&sense);
    }

    write_pdu(stream, &mut resp_bhs, &sense_payload)
}

/// Format an iSCSI TargetAddress host:port portal per RFC 3720 (bracketing IPv6 addresses).
pub fn format_target_portal(addr: SocketAddr) -> String {
    match addr {
        SocketAddr::V4(v4) => {
            let ip = if v4.ip().is_unspecified() {
                std::net::Ipv4Addr::LOCALHOST
            } else {
                *v4.ip()
            };
            format!("{ip}:{}", v4.port())
        }
        SocketAddr::V6(v6) => {
            let ip = if v6.ip().is_unspecified() {
                std::net::Ipv6Addr::LOCALHOST
            } else {
                *v6.ip()
            };
            format!("[{ip}]:{}", v6.port())
        }
    }
}
