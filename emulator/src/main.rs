//! f64-emu CLI: load a flat image (direct RAM load) or an SD card
//! image (boot ROM loads it), run with serial on stdio, optionally
//! dump the commit trace, final state and a framebuffer PNG.
//!
//! Examples:
//!   f64-emu --image lenaos-f64.bin --load 0x100000 --max-steps 500M \
//!           --fb-png desktop.png
//!   f64-emu --sd card.img            # boot ROM path
//!   f64-emu --image prog.bin --load 0 --mem 256K --trace trace.txt

use f64_emu::{Config, Cpu, Mode, BOOTROM_BASE, RAM_SIZE_DEFAULT};
use std::io::{Read, Write};
use std::sync::mpsc;
use std::time::Instant;

fn parse_num(s: &str) -> u64 {
    let (s, mult) = if let Some(x) = s.strip_suffix(['K', 'k']) {
        (x, 1024u64)
    } else if let Some(x) = s.strip_suffix(['M', 'm']) {
        (x, 1024 * 1024)
    } else if let Some(x) = s.strip_suffix(['G', 'g']) {
        (x, 1024 * 1024 * 1024)
    } else {
        (s, 1)
    };
    let v = if let Some(hex) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        u64::from_str_radix(hex, 16).expect("bad hex number")
    } else {
        s.parse::<u64>().expect("bad number")
    };
    v * mult
}

struct Args {
    image: Option<String>,
    load: u64,
    pc: Option<u64>,
    sd: Option<String>,
    sd_blocks: Option<u64>,
    mem: u64,
    max_steps: u64,
    trace: Option<String>,
    state: Option<String>,
    fb_png: Option<String>,
    uart_in: Vec<u8>,
    serial_stdio: bool,
    quiet: bool,
    dispatch: bool,
    watch: Option<(u64, u64)>,
}

fn usage() -> ! {
    eprintln!(
        "usage: f64-emu [--image FILE [--load ADDR]] [--sd FILE] [--pc ADDR]\n\
         \x20              [--mem SIZE] [--max-steps N] [--uart-in STR|--uart-in-file FILE]\n\
         \x20              [--serial-stdio] [--trace FILE] [--state FILE]\n\
         \x20              [--fb-png FILE] [--no-dispatch] [--quiet]\n\
         default: boot ROM at {BOOTROM_BASE:#x} with pattern SD card;\n\
         --image loads flat at --load (default 0x100000) and starts there;\n\
         --sd boots via the boot ROM from that card image."
    );
    std::process::exit(2);
}

fn main() {
    let argv: Vec<String> = std::env::args().skip(1).collect();
    let mut a = Args {
        image: None,
        load: 0x10_0000,
        pc: None,
        sd: None,
        sd_blocks: None,
        mem: RAM_SIZE_DEFAULT,
        max_steps: 100_000_000,
        trace: None,
        state: None,
        fb_png: None,
        uart_in: Vec::new(),
        serial_stdio: false,
        quiet: false,
        dispatch: true,
        watch: None,
    };
    let mut i = 0;
    while i < argv.len() {
        let arg = argv[i].as_str();
        let mut val = || {
            i += 1;
            argv.get(i).cloned().unwrap_or_else(|| usage())
        };
        match arg {
            "--image" => a.image = Some(val()),
            "--load" => a.load = parse_num(&val()),
            "--pc" => a.pc = Some(parse_num(&val())),
            "--sd" => a.sd = Some(val()),
            "--sd-blocks" => a.sd_blocks = Some(parse_num(&val())),
            "--mem" => a.mem = parse_num(&val()),
            "--max-steps" => a.max_steps = parse_num(&val()),
            "--trace" => a.trace = Some(val()),
            "--state" => a.state = Some(val()),
            "--fb-png" => a.fb_png = Some(val()),
            "--uart-in" => a.uart_in = val().into_bytes(),
            "--uart-in-file" => a.uart_in = std::fs::read(val()).expect("uart-in-file"),
            "--serial-stdio" => a.serial_stdio = true,
            "--no-dispatch" => a.dispatch = false,
            "--watch" => {
                let v = val();
                let (x, y) = v.split_once(':').expect("--watch ADDR:LEN");
                a.watch = Some((parse_num(x), parse_num(y)));
            }
            "--quiet" => a.quiet = true,
            "-h" | "--help" => usage(),
            _ => {
                eprintln!("unknown argument {arg}");
                usage();
            }
        }
        i += 1;
    }

    let sd_card = a.sd.as_ref().map(|p| std::fs::read(p).expect("sd image"));
    let sd_blocks = a.sd_blocks.unwrap_or_else(|| match &sd_card {
        Some(c) => ((c.len() as u64) + 511) / 512,
        None => 1024,
    });
    let start_pc = a.pc.unwrap_or(if a.image.is_some() {
        a.load
    } else {
        BOOTROM_BASE
    });
    let mut cpu = Cpu::new(Config {
        mem_size: a.mem,
        pc: start_pc,
        dispatch_traps: a.dispatch,
        uart_in: a.uart_in.clone(),
        sd_blocks,
        sd_card,
        ..Config::default()
    });
    if let Some(path) = &a.image {
        let blob = std::fs::read(path).expect("image");
        cpu.load_flat(a.load, &blob);
        if !a.quiet {
            eprintln!(
                "[f64-emu] loaded {} bytes at {:#x}, pc={:#x}, mem={} MiB",
                blob.len(),
                a.load,
                cpu.pc,
                a.mem / (1024 * 1024)
            );
        }
    }
    cpu.trace_on = a.trace.is_some();
    cpu.watch = a.watch;

    // Optional interactive serial: stdin bytes feed UART RX.
    let (tx, rx) = mpsc::channel::<u8>();
    if a.serial_stdio {
        std::thread::spawn(move || {
            let mut stdin = std::io::stdin().lock();
            let mut buf = [0u8; 256];
            loop {
                match stdin.read(&mut buf) {
                    Ok(0) | Err(_) => break,
                    Ok(n) => {
                        for &b in &buf[..n] {
                            if tx.send(b).is_err() {
                                return;
                            }
                        }
                    }
                }
            }
        });
    }

    let t0 = Instant::now();
    let mut seen = 0usize;
    let mut result = "step-limit";
    let mut trap = None;
    let stdout = std::io::stdout();
    // Budget counts steps (incl. interrupt/trap dispatches, which do
    // not retire), mirroring golden run(max_steps): an interrupt
    // storm must still terminate at the cap.
    let mut remaining = a.max_steps;
    while remaining > 0 {
        if a.serial_stdio {
            while let Ok(b) = rx.try_recv() {
                cpu.uart_in.push_back(b);
            }
        }
        let chunk = remaining.min(1_000_000);
        remaining -= chunk;
        match cpu.run(chunk) {
            Ok(r) => result = r,
            Err(t) => {
                result = "trap";
                trap = Some(t);
            }
        }
        if cpu.uart_out.len() > seen {
            if !a.quiet {
                let mut out = stdout.lock();
                let _ = out.write_all(&cpu.uart_out[seen..]);
                let _ = out.flush();
            }
            seen = cpu.uart_out.len();
        }
        if result != "step-limit" {
            break;
        }
    }
    let elapsed = t0.elapsed().as_secs_f64();
    let mips = if elapsed > 0.0 {
        cpu.instret as f64 / elapsed / 1e6
    } else {
        0.0
    };
    eprintln!(
        "[f64-emu] result={result} instret={} pc={:#x} traps={} uart={}B elapsed={elapsed:.3}s {mips:.2} MIPS",
        cpu.instret,
        cpu.pc,
        cpu.trap_count,
        cpu.uart_out.len()
    );
    eprintln!(
        "[f64-emu] diag traps exc={:?} irq(ss/st/se)={}/{}/{} plic_claims[1..=8]={:?} disp ctrl={} fb={:#x} {}x{} stride={} fmt={} frames={} hash={:#x} enable_writes={} disable_writes={} last_exc cause={} epc={:#x} tval={:#x} mtimecmp={} mtime={}",
        &cpu.trap_by_cause[..16],
        cpu.trap_by_cause[17], cpu.trap_by_cause[21], cpu.trap_by_cause[25],
        &cpu.plic_claims[1..=8],
        cpu.disp_ctrl, cpu.disp_fb_base, cpu.disp_width, cpu.disp_height,
        cpu.disp_stride, cpu.disp_format, cpu.disp_frame_count,
        cpu.disp_frame_hash, cpu.disp_enable_writes,
        cpu.disp_disable_writes, cpu.last_exception.0,
        cpu.last_exception.1, cpu.last_exception.2,
        cpu.soc_mtimecmp[0], cpu.mtime
    );
    for e in &cpu.first_exceptions {
        eprintln!("[f64-emu] first_exc {e}");
    }
    if cpu.watch.is_some() {
        eprintln!("[f64-emu] watch hits={}", cpu.watch_hit_count);
        for h in &cpu.watch_hits {
            eprintln!("[f64-emu] watch {h}");
        }
    }
    {
        let stvec = cpu.csrs[3] & !3;
        if (stvec as usize) + 16 <= cpu.mem.len() {
            eprintln!("[f64-emu] stvec={stvec:#x} bytes={:02x?}", &cpu.mem[stvec as usize..stvec as usize + 16]);
        }
    }
    if let Some(t) = trap {
        eprintln!(
            "[f64-emu] trap cause={} epc={:#x} tval={:#x}",
            t.cause, t.epc, t.tval
        );
    }

    if let Some(path) = &a.trace {
        let mut s = String::new();
        for (pc, rd, v) in &cpu.trace {
            s.push_str(&format!("{pc:x} {rd} {v:x}\n"));
        }
        std::fs::write(path, s).expect("trace file");
    }
    if let Some(path) = &a.state {
        std::fs::write(path, state_dump(&cpu, result, trap)).expect("state file");
    }
    if let Some(path) = &a.fb_png {
        match write_fb_png(&cpu, path) {
            Ok((w, h)) => {
                let raw = cpu.disp_frame_bytes();
                let nz = raw.iter().filter(|&&b| b != 0).count();
                eprintln!("[f64-emu] framebuffer {w}x{h} nonzero_bytes={nz}/{} -> {path}", raw.len())
            }
            Err(e) => eprintln!("[f64-emu] framebuffer dump failed: {e}"),
        }
    }
    std::process::exit(if result == "trap" { 2 } else { 0 });
}

/// Deterministic final-state dump for trace-diffing against Python.
fn state_dump(cpu: &Cpu, result: &str, trap: Option<f64_emu::Trap>) -> String {
    let mut s = String::new();
    s.push_str(&format!("result {result}\n"));
    if let Some(t) = trap {
        s.push_str(&format!("trap {} {:x} {:x}\n", t.cause, t.epc, t.tval));
    }
    s.push_str(&format!(
        "pc {:x} instret {} traps {} mode {} mtime {}\n",
        cpu.pc,
        cpu.instret,
        cpu.trap_count,
        if cpu.mode == Mode::S { "S" } else { "U" },
        cpu.mtime
    ));
    for (i, r) in cpu.regs.iter().enumerate() {
        s.push_str(&format!("r{i} {r:x}\n"));
    }
    for (i, r) in cpu.vregs.iter().enumerate() {
        s.push_str(&format!("v{i} {r:x}\n"));
    }
    for (i, r) in cpu.kregs.iter().enumerate() {
        s.push_str(&format!("k{i} {r:x}\n"));
    }
    for (i, c) in cpu.csrs.iter().enumerate() {
        s.push_str(&format!("csr{i} {c:x}\n"));
    }
    let uart_hex: String = cpu.uart_out.iter().map(|b| format!("{b:02x}")).collect();
    s.push_str(&format!("uart {uart_hex}\n"));
    let n = (cpu.mem_size as usize).min(1024 * 1024);
    s.push_str(&format!(
        "mem1m {:x}\n",
        f64_emu::fnv1a32(&cpu.mem[..n], f64_emu::FNV1A32_OFFSET)
    ));
    s.push_str(&format!(
        "disp {} {:x} {:x} {:x} {} {} {} {}\n",
        cpu.disp_ctrl,
        cpu.disp_fb_base,
        cpu.disp_width,
        cpu.disp_height,
        cpu.disp_stride,
        cpu.disp_format,
        cpu.disp_frame_count,
        cpu.disp_frame_hash
    ));
    for a in &cpu.accel {
        s.push_str(&format!(
            "accel {} {} {} {} {:x} {} {} {} {} {}\n",
            a.ctrl, a.done as u64, a.error as u64, a.err, a.ring_base,
            a.ring_size, a.ring_head, a.ring_tail, a.completed, a.errors
        ));
    }
    s
}

// -- minimal PNG writer (stored-deflate zlib, no crates) --------------------
fn crc32(data: &[u8]) -> u32 {
    let mut crc: u32 = 0xFFFF_FFFF;
    for &b in data {
        crc ^= b as u32;
        for _ in 0..8 {
            crc = if crc & 1 != 0 {
                (crc >> 1) ^ 0xEDB8_8320
            } else {
                crc >> 1
            };
        }
    }
    !crc
}
fn png_chunk(out: &mut Vec<u8>, name: &[u8; 4], data: &[u8]) {
    out.extend_from_slice(&(data.len() as u32).to_be_bytes());
    out.extend_from_slice(name);
    out.extend_from_slice(data);
    let mut crc_data = name.to_vec();
    crc_data.extend_from_slice(data);
    out.extend_from_slice(&crc32(&crc_data).to_be_bytes());
}
fn write_fb_png(cpu: &Cpu, path: &str) -> Result<(u64, u64), String> {
    let w = cpu.disp_width;
    let h = cpu.disp_height;
    let raw = cpu.disp_frame_bytes();
    let bpp = if cpu.disp_format == 0 { 4 } else { 2 };
    if raw.len() < (w * h * bpp) as usize {
        return Err("display mode invalid / framebuffer outside RAM".into());
    }
    // Convert to RGB rows with filter byte 0.
    let mut rgb = Vec::with_capacity((w * h * 3 + h) as usize);
    if cpu.disp_format == 0 {
        // XRGB8888 in RAM little-endian: B,G,R,X
        for y in 0..h as usize {
            rgb.push(0);
            for x in 0..w as usize {
                let o = (y * w as usize + x) * 4;
                rgb.extend_from_slice(&[raw[o + 2], raw[o + 1], raw[o]]);
            }
        }
    } else {
        // RGB565 little-endian
        for y in 0..h as usize {
            rgb.push(0);
            for x in 0..w as usize {
                let o = (y * w as usize + x) * 2;
                let v = u16::from_le_bytes([raw[o], raw[o + 1]]) as u32;
                let r = ((v >> 11) & 31) * 255 / 31;
                let g = ((v >> 5) & 63) * 255 / 63;
                let b = (v & 31) * 255 / 31;
                rgb.extend_from_slice(&[r as u8, g as u8, b as u8]);
            }
        }
    }
    // zlib stream of stored blocks + Adler-32.
    let mut z = vec![0x78u8, 0x01];
    let mut chunks = rgb.chunks(65535).peekable();
    while let Some(c) = chunks.next() {
        z.push(if chunks.peek().is_none() { 1 } else { 0 });
        z.extend_from_slice(&(c.len() as u16).to_le_bytes());
        z.extend_from_slice(&(!(c.len() as u16)).to_le_bytes());
        z.extend_from_slice(c);
    }
    let (mut a1, mut a2) = (1u32, 0u32);
    for &b in &rgb {
        a1 = (a1 + b as u32) % 65521;
        a2 = (a2 + a1) % 65521;
    }
    z.extend_from_slice(&((a2 << 16) | a1).to_be_bytes());

    let mut png = vec![137, 80, 78, 71, 13, 10, 26, 10];
    let mut ihdr = Vec::new();
    ihdr.extend_from_slice(&(w as u32).to_be_bytes());
    ihdr.extend_from_slice(&(h as u32).to_be_bytes());
    ihdr.extend_from_slice(&[8, 2, 0, 0, 0]); // 8-bit RGB
    png_chunk(&mut png, b"IHDR", &ihdr);
    png_chunk(&mut png, b"IDAT", &z);
    png_chunk(&mut png, b"IEND", &[]);
    std::fs::write(path, png).map_err(|e| e.to_string())?;
    Ok((w, h))
}
