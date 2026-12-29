//! Two-device F64 Ethernet/IP simulation proof harness.
//!
//! Two emulated F64 devices (master 192.168.64.1 / ..:02, listener
//! 192.168.64.2 / ..:01), each running FreeRTOS + lwIP firmware,
//! joined by a virtual wire: this harness steps both CPUs in
//! deterministic interleaved slices synchronised on simulated time
//! (mtime), drains each device's `eth_out` into the peer's queue and
//! injects at most one frame at a time, only when the peer's
//! single-frame RX buffer is free (the MAC has no DMA and one RX
//! frame slot; unpaced delivery would measure overflow, not the
//! stack).  Every frame on the wire is recorded to a pcap file
//! (frames include FCS, as on the wire) with simulated timestamps,
//! so a rerun is byte-identical.
//!
//! Fault injection (drop one TCP data frame, bad FCS, runt,
//! oversize, other-unicast, broadcast, IP-checksum corruption,
//! burst overflow, link-down) is done by the harness between
//! firmware phases, which it drives over each device's UART.
//!
//! Claim ceiling: proved in simulation between two emulated F64
//! devices.  Nothing here says anything about FPGA hardware.
//! SPDX-License-Identifier: MIT

use f64_emu::{eth_fcs, eth_wire, Config, Cpu};
use std::collections::{BTreeMap, VecDeque};
use std::io::Write;
use std::time::Instant;

const MASTER: usize = 0;
const LISTENER: usize = 1;
const NAMES: [&str; 2] = ["master", "listener"];
const ETH_BASE: u64 = 0x1000_9000;
const LOAD_ADDR: u64 = 0x10_0000;

struct Check {
    row: &'static str,
    name: String,
    pass: bool,
    required: bool,
    detail: String,
}

struct Device {
    cpu: Cpu,
    uart_seen: usize,
    line_buf: Vec<u8>,
    lines: Vec<String>,
    ready: bool,
    trap: Option<String>,
}

impl Device {
    fn new(image: &[u8]) -> Device {
        let mut cpu = Cpu::new(Config {
            mem_size: 32 * 1024 * 1024,
            pc: LOAD_ADDR,
            dispatch_traps: true,
            sd_blocks: 64,
            ..Config::default()
        });
        cpu.load_flat(LOAD_ADDR, image);
        Device {
            cpu,
            uart_seen: 0,
            line_buf: Vec::new(),
            lines: Vec::new(),
            ready: false,
            trap: None,
        }
    }
    fn counter(&mut self, i: u64) -> u64 {
        self.cpu
            .read_mem(ETH_BASE + 0x58 + 8 * i, 8, 0)
            .unwrap_or(u64::MAX)
    }
    fn counters(&mut self) -> [u64; 6] {
        let mut c = [0u64; 6];
        for i in 0..6 {
            c[i as usize] = self.counter(i);
        }
        c
    }
    fn rx_ready(&mut self) -> bool {
        self.cpu.read_mem(ETH_BASE + 0x08, 8, 0).unwrap_or(0) & 4 != 0
    }
}

struct Harness {
    dev: [Device; 2],
    /// Frames waiting to be injected into each device.
    queue: [VecDeque<Vec<u8>>; 2],
    /// (simulated ts in microseconds, wire frame incl. FCS)
    pcap: Vec<(u64, Vec<u8>)>,
    transcript: Vec<String>,
    checks: Vec<Check>,
    quantum: u64,
    rounds: u64,
    verbose: bool,
    harness_injected: u64,
    dropped: u64,
    drop_armed: bool,
    csum_checked: u64,
    csum_invalid: u64,
    last_arp_req: Option<Vec<u8>>,
    last_udp: Option<Vec<u8>>,
    last_icmp_req: Option<Vec<u8>>,
    tcp_syn: u64,
    tcp_synack: u64,
    tcp_fin: [u64; 2],
    tcp_data_segs: Vec<(usize, u16, u16, u32, usize)>, // (from, sport, dport, seq, payload)
}

fn mac_str(b: &[u8]) -> String {
    b.iter()
        .map(|x| format!("{x:02x}"))
        .collect::<Vec<_>>()
        .join(":")
}
fn ip_str(b: &[u8]) -> String {
    b.iter()
        .map(|x| format!("{x}"))
        .collect::<Vec<_>>()
        .join(".")
}

/// Internet checksum validity: sum over data (incl. checksum field)
/// must fold to 0xffff.
fn csum_valid(data: &[u8]) -> bool {
    let mut sum: u32 = 0;
    let mut i = 0;
    while i + 1 < data.len() {
        sum += u16::from_be_bytes([data[i], data[i + 1]]) as u32;
        i += 2;
    }
    if i < data.len() {
        sum += (data[i] as u32) << 8;
    }
    while sum >> 16 != 0 {
        sum = (sum & 0xffff) + (sum >> 16);
    }
    sum == 0xffff
}

fn frame_summary(wire: &[u8]) -> String {
    if wire.len() < 18 {
        return format!("runt {}B", wire.len());
    }
    let f = &wire[..wire.len() - 4]; // strip FCS for parsing
    let dst = mac_str(&f[0..6]);
    let src = mac_str(&f[6..12]);
    let etype = u16::from_be_bytes([f[12], f[13]]);
    match etype {
        0x0806 if f.len() >= 42 => {
            let op = u16::from_be_bytes([f[20], f[21]]);
            format!(
                "ARP {} {} ({}) -> {} ({}) len={}",
                if op == 1 { "request" } else { "reply" },
                ip_str(&f[28..32]),
                mac_str(&f[22..28]),
                ip_str(&f[38..42]),
                mac_str(&f[32..38]),
                wire.len()
            )
        }
        0x0800 if f.len() >= 34 => {
            let ihl = ((f[14] & 0x0f) as usize) * 4;
            let total = u16::from_be_bytes([f[16], f[17]]) as usize;
            let proto = f[23];
            let sip = ip_str(&f[26..30]);
            let dip = ip_str(&f[30..34]);
            let p = &f[14 + ihl..(14 + total).min(f.len())];
            match proto {
                1 if p.len() >= 8 => format!(
                    "ICMP {} {} -> {} id={} seq={} len={}",
                    if p[0] == 8 { "echo-req" } else { "echo-reply" },
                    sip,
                    dip,
                    u16::from_be_bytes([p[4], p[5]]),
                    u16::from_be_bytes([p[6], p[7]]),
                    wire.len()
                ),
                17 if p.len() >= 8 => format!(
                    "UDP {}:{} -> {}:{} payload={} len={}",
                    sip,
                    u16::from_be_bytes([p[0], p[1]]),
                    dip,
                    u16::from_be_bytes([p[2], p[3]]),
                    p.len() - 8,
                    wire.len()
                ),
                6 if p.len() >= 20 => {
                    let doff = ((p[12] >> 4) as usize) * 4;
                    let flags = p[13];
                    let mut fl = String::new();
                    if flags & 0x02 != 0 { fl.push_str("SYN "); }
                    if flags & 0x10 != 0 { fl.push_str("ACK "); }
                    if flags & 0x01 != 0 { fl.push_str("FIN "); }
                    if flags & 0x04 != 0 { fl.push_str("RST "); }
                    if flags & 0x08 != 0 { fl.push_str("PSH "); }
                    format!(
                        "TCP {}:{} -> {}:{} [{}] seq={} ack={} payload={} len={}",
                        sip,
                        u16::from_be_bytes([p[0], p[1]]),
                        dip,
                        u16::from_be_bytes([p[2], p[3]]),
                        fl.trim(),
                        u32::from_be_bytes([p[4], p[5], p[6], p[7]]),
                        u32::from_be_bytes([p[8], p[9], p[10], p[11]]),
                        p.len().saturating_sub(doff),
                        wire.len()
                    )
                }
                _ => format!("IPv4 proto={proto} {sip} -> {dip} len={}", wire.len()),
            }
        }
        _ => format!("ethertype={etype:#06x} {src} -> {dst} len={}", wire.len()),
    }
}

impl Harness {
    fn log(&mut self, line: String) {
        if self.verbose {
            println!("{line}");
        }
        self.transcript.push(line);
    }

    fn check(&mut self, row: &'static str, name: &str, pass: bool, detail: String) {
        self.check_req(row, name, pass, true, detail);
    }
    fn check_req(
        &mut self,
        row: &'static str,
        name: &str,
        pass: bool,
        required: bool,
        detail: String,
    ) {
        let line = format!(
            "[check] row {row} {} {name} -- {detail}",
            if pass { "PASS" } else { "FAIL" }
        );
        self.log(line);
        self.checks.push(Check {
            row,
            name: name.to_string(),
            pass,
            required,
            detail,
        });
    }

    fn sim_us(&self) -> u64 {
        // mtime counts at a nominal 10 MHz.
        self.dev[0].cpu.mtime.min(self.dev[1].cpu.mtime) / 10
    }

    fn record_frame(&mut self, wire: &[u8], disposition: &str) {
        let ts = self.sim_us();
        self.pcap.push((ts, wire.to_vec()));
        let n = self.pcap.len();
        self.log(format!(
            "[wire] #{n} t={}us {disposition}: {}",
            ts,
            frame_summary(wire)
        ));
    }

    /// Validate checksums of a device-originated IPv4 frame.
    fn validate_csum(&mut self, wire: &[u8]) {
        if wire.len() < 34 {
            return;
        }
        let f = &wire[..wire.len() - 4];
        if u16::from_be_bytes([f[12], f[13]]) != 0x0800 {
            return;
        }
        let ihl = ((f[14] & 0x0f) as usize) * 4;
        let total = u16::from_be_bytes([f[16], f[17]]) as usize;
        if 14 + total > f.len() || ihl < 20 {
            self.csum_checked += 1;
            self.csum_invalid += 1;
            return;
        }
        let ip = &f[14..14 + total];
        self.csum_checked += 1;
        if !csum_valid(&ip[..ihl]) {
            self.csum_invalid += 1;
            return;
        }
        let p = &ip[ihl..];
        let proto = ip[9];
        let ok = match proto {
            1 => csum_valid(p),
            17 | 6 => {
                // pseudo-header + segment
                let mut buf = Vec::with_capacity(12 + p.len());
                buf.extend_from_slice(&ip[12..20]);
                buf.push(0);
                buf.push(proto);
                buf.extend_from_slice(&(p.len() as u16).to_be_bytes());
                buf.extend_from_slice(p);
                if proto == 17 && p.len() >= 8 && p[6] == 0 && p[7] == 0 {
                    true // UDP checksum disabled (lwIP generates; be lenient)
                } else {
                    csum_valid(&buf)
                }
            }
            _ => true,
        };
        if !ok {
            self.csum_invalid += 1;
        }
    }

    fn observe(&mut self, from: usize, wire: &[u8]) {
        if wire.len() < 18 {
            return;
        }
        let f = &wire[..wire.len() - 4];
        let etype = u16::from_be_bytes([f[12], f[13]]);
        if etype == 0x0806 && from == MASTER {
            self.last_arp_req = Some(wire.to_vec());
        }
        if etype == 0x0800 && f.len() >= 34 {
            let ihl = ((f[14] & 0x0f) as usize) * 4;
            let total = u16::from_be_bytes([f[16], f[17]]) as usize;
            if 14 + total > f.len() {
                return;
            }
            let p = &f[14 + ihl..14 + total];
            match f[23] {
                17 if from == MASTER => self.last_udp = Some(wire.to_vec()),
                1 if from == MASTER && !p.is_empty() && p[0] == 8 => {
                    self.last_icmp_req = Some(wire.to_vec())
                }
                6 if p.len() >= 20 => {
                    let doff = ((p[12] >> 4) as usize) * 4;
                    let flags = p[13];
                    if flags & 0x02 != 0 && flags & 0x10 == 0 {
                        self.tcp_syn += 1;
                    }
                    if flags & 0x02 != 0 && flags & 0x10 != 0 {
                        self.tcp_synack += 1;
                    }
                    if flags & 0x01 != 0 {
                        self.tcp_fin[from] += 1;
                    }
                    let payload = p.len().saturating_sub(doff);
                    if payload > 0 {
                        let seq = u32::from_be_bytes([p[4], p[5], p[6], p[7]]);
                        self.tcp_data_segs.push((from, u16::from_be_bytes([p[0], p[1]]), u16::from_be_bytes([p[2], p[3]]), seq, payload));
                    }
                }
                _ => {}
            }
        }
    }

    fn is_tcp_data_from_master(wire: &[u8]) -> bool {
        if wire.len() < 54 {
            return false;
        }
        let f = &wire[..wire.len() - 4];
        if u16::from_be_bytes([f[12], f[13]]) != 0x0800 || f[23] != 6 {
            return false;
        }
        let ihl = ((f[14] & 0x0f) as usize) * 4;
        let total = u16::from_be_bytes([f[16], f[17]]) as usize;
        if 14 + total > f.len() || total < ihl + 20 {
            return false;
        }
        let p = &f[14 + ihl..14 + total];
        let doff = ((p[12] >> 4) as usize) * 4;
        p.len() > doff
    }

    /// One deterministic round: step both CPUs to a common simulated
    /// -time target, move frames across the wire (paced), collect
    /// UART output.
    fn round(&mut self) {
        self.rounds += 1;
        let target = self.dev[0].cpu.mtime.min(self.dev[1].cpu.mtime) + self.quantum;
        for d in 0..2 {
            let mut steps = 0u64;
            while self.dev[d].cpu.mtime < target && steps < 300_000 {
                match self.dev[d].cpu.step() {
                    Ok(()) => steps += 1,
                    Err(t) => {
                        if self.dev[d].trap.is_none() {
                            self.dev[d].trap = Some(format!(
                                "trap cause={} epc={:#x} tval={:#x}",
                                t.cause, t.epc, t.tval
                            ));
                        }
                        break;
                    }
                }
            }
        }
        // Drain transmitted frames into the peer queue (or drop one
        // armed TCP data frame for the retransmission test).
        for from in 0..2 {
            let out = std::mem::take(&mut self.dev[from].cpu.eth_out);
            for wire in out {
                self.validate_csum(&wire);
                self.observe(from, &wire);
                if self.drop_armed && from == MASTER && Self::is_tcp_data_from_master(&wire) {
                    self.drop_armed = false;
                    self.dropped += 1;
                    self.record_frame(&wire, "master->listener DROPPED-BY-WIRE");
                } else {
                    self.record_frame(
                        &wire,
                        &format!("{}->{}", NAMES[from], NAMES[1 - from]),
                    );
                    self.queue[1 - from].push_back(wire);
                }
            }
        }
        // Paced injection: one frame per device per round, only when
        // its single RX slot is free and it has booted (MAC address
        // programmed) and the link is up.
        for d in 0..2 {
            if self.dev[d].ready
                && self.dev[d].cpu.eth_link_up
                && !self.queue[d].is_empty()
                && !self.dev[d].rx_ready()
            {
                let wire = self.queue[d].pop_front().unwrap();
                self.dev[d].cpu.eth_inject(&wire);
            }
        }
        // UART lines.
        for d in 0..2 {
            let new: Vec<u8> = self.dev[d].cpu.uart_out[self.dev[d].uart_seen..].to_vec();
            self.dev[d].uart_seen = self.dev[d].cpu.uart_out.len();
            for b in new {
                if b == b'\n' {
                    let line = String::from_utf8_lossy(&self.dev[d].line_buf)
                        .trim_end_matches('\r')
                        .to_string();
                    self.dev[d].line_buf.clear();
                    if line == format!("READY {}", NAMES[d]) {
                        self.dev[d].ready = true;
                    }
                    self.log(format!("[{}] {line}", NAMES[d]));
                    self.dev[d].lines.push(line);
                } else {
                    self.dev[d].line_buf.push(b);
                }
            }
        }
    }

    fn mark(&self, d: usize) -> usize {
        self.dev[d].lines.len()
    }

    /// Run rounds until a line containing `substr` appears on device
    /// `d` at/after `mark`, or the round/wall budget runs out.
    fn wait_line(
        &mut self,
        d: usize,
        mark: usize,
        substr: &str,
        max_rounds: u64,
    ) -> Option<String> {
        let t0 = Instant::now();
        for _ in 0..max_rounds {
            if let Some(l) = self.dev[d].lines[mark..]
                .iter()
                .find(|l| l.contains(substr))
            {
                return Some(l.clone());
            }
            if self.dev[d].trap.is_some() || t0.elapsed().as_secs() > 180 {
                return None;
            }
            self.round();
        }
        self.dev[d].lines[mark..]
            .iter()
            .find(|l| l.contains(substr))
            .cloned()
    }

    /// Send a UART command byte; wait for its DONE line.
    fn command(&mut self, d: usize, cmd: u8, max_rounds: u64) -> Option<bool> {
        let mark = self.mark(d);
        self.log(format!("[harness] -> {} command '{}'", NAMES[d], cmd as char));
        self.dev[d].cpu.uart_in.push_back(cmd);
        let done = format!("DONE {} ", cmd as char);
        self.wait_line(d, mark, &done, max_rounds)
            .map(|l| l.contains("PASS"))
    }

    fn stats(&mut self, d: usize) -> BTreeMap<String, String> {
        let mark = self.mark(d);
        self.dev[d].cpu.uart_in.push_back(b'S');
        let _ = self.wait_line(d, mark, "DONE S ", 50_000);
        let mut map = BTreeMap::new();
        if let Some(line) = self.dev[d].lines[mark..]
            .iter()
            .find(|l| l.starts_with("STATS "))
            .cloned()
        {
            for tok in line.split_whitespace().skip(1) {
                if let Some((k, v)) = tok.split_once('=') {
                    map.insert(k.to_string(), v.to_string());
                }
            }
        }
        map
    }

    /// Run until both wire queues are empty and no new frames appear
    /// for a while (or budget out).
    fn settle(&mut self, max_rounds: u64) {
        let mut quiet = 0u64;
        for _ in 0..max_rounds {
            let before = self.pcap.len();
            self.round();
            if self.queue[0].is_empty()
                && self.queue[1].is_empty()
                && self.pcap.len() == before
            {
                quiet += 1;
                if quiet >= 100 {
                    return;
                }
            } else {
                quiet = 0;
            }
        }
    }

    /// Direct (unpaced, harness-originated) injection: fault/burst
    /// frames.  Recorded in the pcap like any wire frame.
    fn inject_fault(&mut self, d: usize, wire: &[u8], what: &str) {
        self.harness_injected += 1;
        self.record_frame(wire, &format!("harness->{} {what}", NAMES[d]));
        self.dev[d].cpu.eth_inject(wire);
    }
}

fn stat_i64(m: &BTreeMap<String, String>, k: &str) -> i64 {
    m.get(k).and_then(|v| v.parse().ok()).unwrap_or(-1)
}

fn main() {
    let argv: Vec<String> = std::env::args().skip(1).collect();
    let mut master_img = "build/master-f64.bin".to_string();
    let mut listener_img = "build/listener-f64.bin".to_string();
    let mut out_dir = "evidence".to_string();
    let mut verbose = false;
    let mut i = 0;
    while i < argv.len() {
        match argv[i].as_str() {
            "--master" => { i += 1; master_img = argv[i].clone(); }
            "--listener" => { i += 1; listener_img = argv[i].clone(); }
            "--out" => { i += 1; out_dir = argv[i].clone(); }
            "--verbose" => verbose = true,
            other => {
                eprintln!("unknown argument {other}");
                std::process::exit(2);
            }
        }
        i += 1;
    }
    let master_bytes = std::fs::read(&master_img).expect("master image");
    let listener_bytes = std::fs::read(&listener_img).expect("listener image");

    let mut h = Harness {
        dev: [Device::new(&master_bytes), Device::new(&listener_bytes)],
        queue: [VecDeque::new(), VecDeque::new()],
        pcap: Vec::new(),
        transcript: Vec::new(),
        checks: Vec::new(),
        quantum: 2000, // mtime units = 0.2 tick at 1 kHz / 10 MHz
        rounds: 0,
        verbose,
        harness_injected: 0,
        dropped: 0,
        drop_armed: false,
        csum_checked: 0,
        csum_invalid: 0,
        last_arp_req: None,
        last_udp: None,
        last_icmp_req: None,
        tcp_syn: 0,
        tcp_synack: 0,
        tcp_fin: [0, 0],
        tcp_data_segs: Vec::new(),
    };
    h.log("[harness] F64 Ethernet/IP simulation proof: two emulated F64 devices,".into());
    h.log("[harness] FreeRTOS+lwIP each end, virtual wire paced to single-frame RX,".into());
    h.log("[harness] master 192.168.64.1/02:00:00:64:00:02 listener 192.168.64.2/02:00:00:64:00:01".into());

    // Boot both to READY.
    let m0 = h.mark(MASTER);
    let l0 = h.mark(LISTENER);
    let boot_m = h.wait_line(MASTER, m0, "READY master", 200_000).is_some();
    let boot_l = h.wait_line(LISTENER, l0, "READY listener", 200_000).is_some();
    h.check("0", "both devices boot to READY", boot_m && boot_l,
            format!("master={boot_m} listener={boot_l} rounds={}", h.rounds));
    h.settle(5_000);
    let base_m = h.stats(MASTER);
    let base_l = h.stats(LISTENER);
    h.log(format!("[harness] baseline master stats: {base_m:?}"));
    h.log(format!("[harness] baseline listener stats: {base_l:?}"));

    // ---- Rows 1+2: MAC/driver RX + ARP ----
    // (Boot already exchanged gratuitous ARP broadcasts; measure
    // deltas around this phase so the unicast reply path is what
    // is being proved -- that is the path the MAC_HI bug broke.)
    let lc0 = h.dev[LISTENER].counters();
    let mc0 = h.dev[MASTER].counters();
    let lclaims0 = h.dev[LISTENER].cpu.plic_claims[7];
    let arp = h.command(MASTER, b'1', 200_000);
    h.settle(5_000);
    let lc = h.dev[LISTENER].counters();
    let mc = h.dev[MASTER].counters();
    let lclaims = h.dev[LISTENER].cpu.plic_claims[7];
    h.check("1", "MAC/driver RX: ARP request reaches listener via PLIC IRQ, unicast reply accepted by master",
            lc[1] > lc0[1] && lclaims > lclaims0
                && lc[3] == lc0[3] && lc[4] == lc0[4] && lc[5] == lc0[5]
                && mc[1] > mc0[1] && mc[4] == mc0[4],
            format!("listener rx {}->{}, PLIC src7 claims {}->{}, rxerr/filt/ovf deltas {}/{}/{}; master rx {}->{}, filt delta {}",
                    lc0[1], lc[1], lclaims0, lclaims,
                    lc[3] - lc0[3], lc[4] - lc0[4], lc[5] - lc0[5],
                    mc0[1], mc[1], mc[4] - mc0[4]));
    h.check("2", "ARP resolve listener, cache holds 02:00:00:64:00:01",
            arp == Some(true),
            format!("master phase result {arp:?}"));

    // Wrong-MAC ARP reply (cache poisoning attempt).  lwIP follows
    // RFC 826: an ARP reply updates an existing cache entry, so this
    // is recorded as observed behaviour, then re-resolution must
    // restore the correct entry.
    {
        let mut f = Vec::new();
        f.extend_from_slice(&[0x02, 0, 0, 0x64, 0, 0x02]); // dst master
        f.extend_from_slice(&[0x02, 0, 0, 0x64, 0, 0x99]); // src bogus
        f.extend_from_slice(&[0x08, 0x06]);
        f.extend_from_slice(&[0, 1, 0x08, 0, 6, 4, 0, 2]); // eth/ip, reply
        f.extend_from_slice(&[0x02, 0, 0, 0x64, 0, 0x99]); // sender MAC
        f.extend_from_slice(&[192, 168, 64, 2]);           // sender IP
        f.extend_from_slice(&[0x02, 0, 0, 0x64, 0, 0x02]); // target MAC
        f.extend_from_slice(&[192, 168, 64, 1]);           // target IP
        let wire = eth_wire(&f);
        h.settle(2_000);
        h.inject_fault(MASTER, &wire, "wrong-MAC ARP reply");
        h.settle(5_000);
        let chk = h.command(MASTER, b'A', 200_000);
        h.check_req("2", "wrong-MAC ARP reply rejected (cache unchanged)",
                    chk == Some(true), false,
                    format!("master cache check after poison attempt: {chk:?} \
                             (lwIP RFC826 updates existing entries; observed, not required)"));
        let re = h.command(MASTER, b'1', 200_000);
        h.settle(5_000);
        let chk2 = h.command(MASTER, b'A', 200_000);
        h.check("2", "ARP re-resolution restores correct MAC",
                re == Some(true) && chk2 == Some(true),
                format!("re-resolve={re:?} cache={chk2:?}"));
    }

    // ---- Row 3: ICMP ----
    let ping = h.command(MASTER, b'3', 200_000);
    h.settle(5_000);
    h.check("3", "ICMP echo x3 across wire, payload intact",
            ping == Some(true), format!("master phase result {ping:?}"));

    // ---- Row 4: UDP sizes + burst overflow ----
    let udp = h.command(MASTER, b'4', 200_000);
    h.settle(5_000);
    let lst = h.stats(LISTENER);
    h.check("4", "UDP echo 1/64/512/1472 bytes, zero loss paced",
            udp == Some(true),
            format!("master={udp:?} listener udp_echo={}",
                    lst.get("udp_echo").cloned().unwrap_or_default()));
    {
        // Burst: replay a captured master UDP frame 8x back-to-back
        // with no stepping in between.  One RX slot: first accepted,
        // rest must count as overflow.
        h.settle(5_000);
        let before = h.dev[LISTENER].counters();
        let frame = h.last_udp.clone().unwrap_or_else(|| vec![0u8; 64]);
        for _ in 0..8 {
            h.inject_fault(LISTENER, &frame, "burst replay");
        }
        let after = h.dev[LISTENER].counters();
        h.check("4", "UDP burst: overflow drops counted truthfully",
                after[5] == before[5] + 7 && after[1] == before[1] + 1,
                format!("rx {}->{}, ovf {}->{} (8 injected unpaced)",
                        before[1], after[1], before[5], after[5]));
        h.settle(10_000);
        let alive = h.command(MASTER, b'u', 200_000);
        h.settle(5_000);
        h.check("4", "UDP still works after burst", alive == Some(true),
                format!("post-burst echo {alive:?}"));
    }

    // ---- Row 5: TCP ----
    let tcp4 = h.command(MASTER, b'5', 300_000);
    h.settle(10_000);
    h.check("5", "TCP connect + 4 KiB echo + orderly close",
            tcp4 == Some(true),
            format!("master={tcp4:?} SYN={} SYN-ACK={} FIN m/l={}/{}",
                    h.tcp_syn, h.tcp_synack, h.tcp_fin[0], h.tcp_fin[1]));
    let tcp64 = h.command(MASTER, b'6', 300_000);
    h.settle(10_000);
    h.check("5", "TCP 64 KiB echo pattern-verified",
            tcp64 == Some(true), format!("master={tcp64:?}"));
    {
        h.settle(5_000);
        h.drop_armed = true;
        h.log("[harness] armed: drop next master->listener TCP data frame".into());
        let r = h.command(MASTER, b'R', 300_000);
        h.settle(10_000);
        // A retransmission is a repeated (from, seq, payload) segment.
        let mut seen = std::collections::HashSet::new();
        let mut dups = 0u64;
        for s in &h.tcp_data_segs {
            if !seen.insert(*s) {
                dups += 1;
            }
        }
        h.check("5", "TCP retransmission recovers from dropped data frame",
                r == Some(true) && h.dropped == 1 && dups >= 1,
                format!("master={r:?} dropped={} duplicate-data-segments={}",
                        h.dropped, dups));
    }

    // ---- Row 6: negative / fault ----
    {
        h.settle(5_000);
        let pre_stats = h.stats(LISTENER);
        // bad FCS
        let mut bad = h.last_udp.clone().unwrap_or_else(|| eth_wire(&[0x02,0,0,0x64,0,0x01, 0x02,0,0,0x64,0,0x02, 0x08,0x00]));
        let n = bad.len();
        bad[n - 1] ^= 0xff;
        let b = h.dev[LISTENER].counters();
        h.inject_fault(LISTENER, &bad, "bad FCS");
        let a = h.dev[LISTENER].counters();
        h.check("6", "bad FCS: rx_errors++, not delivered",
                a[3] == b[3] + 1 && a[1] == b[1],
                format!("rxerr {}->{}, rx {}->{}", b[3], a[3], b[1], a[1]));
        // runt
        let runt = bad[..40].to_vec();
        let b = h.dev[LISTENER].counters();
        h.inject_fault(LISTENER, &runt, "runt 40B");
        let a = h.dev[LISTENER].counters();
        h.check("6", "runt frame: rx_errors++, not delivered",
                a[3] == b[3] + 1 && a[1] == b[1],
                format!("rxerr {}->{}, rx {}->{}", b[3], a[3], b[1], a[1]));
        // oversize
        let mut big = vec![0u8; 1596];
        big[0..6].copy_from_slice(&[0x02, 0, 0, 0x64, 0, 0x01]);
        big[6..12].copy_from_slice(&[0x02, 0, 0, 0x64, 0, 0x02]);
        big[12] = 0x08;
        let fcs = eth_fcs(&big);
        big.extend_from_slice(&fcs);
        let b = h.dev[LISTENER].counters();
        h.inject_fault(LISTENER, &big, "oversize 1600B");
        let a = h.dev[LISTENER].counters();
        h.check("6", "oversize frame: rx_errors++, not delivered",
                a[3] == b[3] + 1 && a[1] == b[1],
                format!("rxerr {}->{}, rx {}->{}", b[3], a[3], b[1], a[1]));
        // other-unicast filtered
        let mut other = bad.clone();
        other.truncate(other.len() - 4);
        other[5] = 0x99;
        let other = eth_wire(&other);
        let b = h.dev[LISTENER].counters();
        h.inject_fault(LISTENER, &other, "other-unicast");
        let a = h.dev[LISTENER].counters();
        h.check("6", "other-unicast: rx_filtered++, not delivered",
                a[4] == b[4] + 1 && a[1] == b[1],
                format!("filt {}->{}, rx {}->{}", b[4], a[4], b[1], a[1]));
        // broadcast accepted (replay master's ARP request)
        let arp_req = h.last_arp_req.clone().unwrap_or_else(|| eth_wire(&[0xff;14]));
        let b = h.dev[LISTENER].counters();
        h.inject_fault(LISTENER, &arp_req, "broadcast ARP replay");
        let a = h.dev[LISTENER].counters();
        h.settle(10_000);
        let a2 = h.dev[LISTENER].counters();
        h.check("6", "broadcast accepted and answered",
                a[1] == b[1] + 1 && a2[0] > b[0],
                format!("rx {}->{}, listener tx {}->{} after settle",
                        b[1], a[1], b[0], a2[0]));
        // IP checksum corruption: MAC accepts, lwIP drops, no reply.
        let mut corrupt = h.last_icmp_req.clone().unwrap_or_else(|| bad.clone());
        corrupt.truncate(corrupt.len() - 4);
        corrupt[14 + 8] ^= 0xff; // TTL, without fixing IP checksum
        let corrupt = eth_wire(&corrupt);
        h.settle(5_000);
        let b = h.dev[LISTENER].counters();
        h.inject_fault(LISTENER, &corrupt, "IP-checksum corrupt ICMP");
        h.settle(10_000);
        let a = h.dev[LISTENER].counters();
        let post_stats = h.stats(LISTENER);
        h.check("6", "IP checksum corruption dropped by lwIP, no reply",
                a[1] == b[1] + 1 && a[0] == b[0]
                    && stat_i64(&post_stats, "ip_drop") > stat_i64(&pre_stats, "ip_drop"),
                format!("listener rx {}->{}, tx {}->{}, ip_drop {}->{}",
                        b[1], a[1], b[0], a[0],
                        stat_i64(&pre_stats, "ip_drop"),
                        stat_i64(&post_stats, "ip_drop")));
        // stack unaffected
        let alive = h.command(MASTER, b'3', 200_000);
        h.settle(5_000);
        h.check("6", "stack unaffected after fault injections",
                alive == Some(true), format!("ICMP echo again {alive:?}"));
        // link-down TX error path
        h.settle(5_000);
        let b = h.dev[LISTENER].counters();
        let pcap_before = h.pcap.len();
        h.dev[LISTENER].cpu.eth_link_up = false;
        h.log("[harness] listener link DOWN".into());
        let t = h.command(LISTENER, b'T', 50_000);
        let a = h.dev[LISTENER].counters();
        h.check("6", "link-down: TX error counted, no frame on wire",
                a[2] == b[2] + 1 && a[0] == b[0] && h.pcap.len() == pcap_before,
                format!("tx-probe done={t:?} txerr {}->{}, tx {}->{}, pcap {}->{}",
                        b[2], a[2], b[0], a[0], pcap_before, h.pcap.len()));
        h.dev[LISTENER].cpu.eth_link_up = true;
        h.log("[harness] listener link UP".into());
        let t2 = h.command(LISTENER, b'T', 50_000);
        h.settle(10_000);
        let a2 = h.dev[LISTENER].counters();
        h.check("6", "link restored: TX works again",
                a2[0] == b[0] + 1,
                format!("tx-probe done={t2:?} tx {}->{}", b[0], a2[0]));
    }

    // ---- Row 7: soak ----
    let pre_m = h.stats(MASTER);
    let pre_l = h.stats(LISTENER);
    let soak = h.command(MASTER, b'7', 300_000);
    h.settle(10_000);
    let post_m = h.stats(MASTER);
    let post_l = h.stats(LISTENER);
    h.check("7", "soak mixed UDP+TCP+ICMP completes",
            soak == Some(true), format!("master={soak:?}"));
    h.check("7", "zero missed RTOS ticks both ends",
            stat_i64(&post_m, "missed") == 0 && stat_i64(&post_l, "missed") == 0,
            format!("master missed={} listener missed={}",
                    stat_i64(&post_m, "missed"), stat_i64(&post_l, "missed")));
    let heap_dm = (stat_i64(&post_m, "heap") - stat_i64(&pre_m, "heap")).abs();
    let heap_dl = (stat_i64(&post_l, "heap") - stat_i64(&pre_l, "heap")).abs();
    h.check("7", "heap accounting stable across soak (no leak)",
            heap_dm <= 8192 && heap_dl <= 8192
                && stat_i64(&post_m, "memerr") == stat_i64(&pre_m, "memerr")
                && stat_i64(&post_l, "memerr") == stat_i64(&pre_l, "memerr")
                && stat_i64(&post_m, "pbuf_used") <= 4
                && stat_i64(&post_l, "pbuf_used") <= 4,
            format!("heap delta master={} listener={} bytes; memerr m {}->{} l {}->{}; \
                     pbuf_used m={} (max {}) l={} (max {})",
                    heap_dm, heap_dl,
                    stat_i64(&pre_m, "memerr"), stat_i64(&post_m, "memerr"),
                    stat_i64(&pre_l, "memerr"), stat_i64(&post_l, "memerr"),
                    stat_i64(&post_m, "pbuf_used"), stat_i64(&post_m, "pbuf_max"),
                    stat_i64(&post_l, "pbuf_used"), stat_i64(&post_l, "pbuf_max")));

    // ---- Whole-run reconciliation ----
    h.settle(10_000);
    let mc = h.dev[MASTER].counters();
    let lc = h.dev[LISTENER].counters();
    let originated = mc[0] + lc[0];
    let pcap_total = h.pcap.len() as u64;
    h.check("7", "pcap reconciles: frames = device TX + harness-injected",
            pcap_total == originated + h.harness_injected,
            format!("pcap={pcap_total} master_tx={} listener_tx={} harness_injected={}",
                    mc[0], lc[0], h.harness_injected));
    let delivered = pcap_total - h.dropped;
    let classified = (mc[1] + mc[3] + mc[4] + mc[5])
        + (lc[1] + lc[3] + lc[4] + lc[5]);
    h.check("7", "every delivered frame classified exactly once by MAC counters",
            delivered == classified,
            format!("delivered={delivered} (pcap {pcap_total} - dropped {}) \
                     master rx/rxerr/filt/ovf={}/{}/{}/{} listener={}/{}/{}/{}",
                    h.dropped, mc[1], mc[3], mc[4], mc[5],
                    lc[1], lc[3], lc[4], lc[5]));
    h.check("3", "all device-originated IP/ICMP/UDP/TCP checksums valid in pcap",
            h.csum_invalid == 0 && h.csum_checked > 0,
            format!("checked={} invalid={}", h.csum_checked, h.csum_invalid));
    for d in 0..2 {
        if let Some(t) = &h.dev[d].trap {
            let msg = t.clone();
            h.check("0", &format!("{} no fatal trap", NAMES[d]), false, msg);
        }
    }
    h.log(format!(
        "[harness] done: rounds={} sim_time={}us master instret={} listener instret={} \
         master mtime={} listener mtime={}",
        h.rounds,
        h.sim_us(),
        h.dev[MASTER].cpu.instret,
        h.dev[LISTENER].cpu.instret,
        h.dev[MASTER].cpu.mtime,
        h.dev[LISTENER].cpu.mtime
    ));

    // ---- Evidence artefacts ----
    std::fs::create_dir_all(&out_dir).expect("out dir");
    // pcap (linktype Ethernet; frames include FCS as on the wire)
    let mut pcap_bytes: Vec<u8> = Vec::new();
    pcap_bytes.extend_from_slice(&0xa1b2_c3d4u32.to_le_bytes());
    pcap_bytes.extend_from_slice(&2u16.to_le_bytes());
    pcap_bytes.extend_from_slice(&4u16.to_le_bytes());
    pcap_bytes.extend_from_slice(&0i32.to_le_bytes());
    pcap_bytes.extend_from_slice(&0u32.to_le_bytes());
    pcap_bytes.extend_from_slice(&65535u32.to_le_bytes());
    pcap_bytes.extend_from_slice(&1u32.to_le_bytes());
    for (ts_us, frame) in &h.pcap {
        pcap_bytes.extend_from_slice(&((ts_us / 1_000_000) as u32).to_le_bytes());
        pcap_bytes.extend_from_slice(&((ts_us % 1_000_000) as u32).to_le_bytes());
        pcap_bytes.extend_from_slice(&(frame.len() as u32).to_le_bytes());
        pcap_bytes.extend_from_slice(&(frame.len() as u32).to_le_bytes());
        pcap_bytes.extend_from_slice(frame);
    }
    std::fs::write(format!("{out_dir}/wire.pcap"), &pcap_bytes).expect("pcap");
    let transcript = h.transcript.join("\n") + "\n";
    std::fs::write(format!("{out_dir}/transcript.txt"), &transcript).expect("transcript");

    let mut results = String::new();
    results.push_str("F64 Ethernet/IP simulation proof -- results\n");
    results.push_str("Claim ceiling: proved in simulation between two emulated F64 devices\n");
    results.push_str("(FreeRTOS+lwIP each end, virtual wire). Not hardware.\n\n");
    let mut required_fail = 0;
    for c in &h.checks {
        results.push_str(&format!(
            "row {} {} {} -- {}{}\n",
            c.row,
            if c.pass { "PASS" } else { "FAIL" },
            c.name,
            c.detail,
            if c.required { "" } else { " [informational]" }
        ));
        if c.required && !c.pass {
            required_fail += 1;
        }
    }
    results.push_str(&format!(
        "\nframes in pcap: {} (device TX {}, harness-injected {}, wire-dropped {})\n",
        h.pcap.len(),
        originated,
        h.harness_injected,
        h.dropped
    ));
    results.push_str(&format!(
        "rounds: {}  simulated time: {} us  master instret {}  listener instret {}\n",
        h.rounds,
        h.sim_us(),
        h.dev[MASTER].cpu.instret,
        h.dev[LISTENER].cpu.instret
    ));
    results.push_str(&format!(
        "required checks failed: {required_fail}\n"
    ));
    std::fs::write(format!("{out_dir}/results.txt"), &results).expect("results");
    print!("{results}");
    let _ = std::io::stdout().flush();
    std::process::exit(if required_fail == 0 { 0 } else { 1 });
}
