//! f2emu: run an MB90540/545-series ROM image.
//!
//!     f2emu ROM.bin [options]
//!
//! The image is the internal ROM (64-256 KB), mapped at the top of memory.
//! The CPU starts at the reset vector (FFFFDC) unless --start says otherwise.
//!
//! Options:
//!   --seconds S         emulated time to run (default 1)
//!   --osc MHZ           oscillator frequency (default 4)
//!   --flash             model the MB90F549G's flash command interface
//!   --ext FILE@ADDR     external memory, read-only (repeatable)
//!   --ext-ram SIZE@ADDR external RAM (repeatable)
//!   --start ADDR        start at ADDR instead of the reset vector
//!   --uart N            UART whose output goes to stdout: 0 or 1 (default 1)
//!   --hex               write that output as hex, 16 bytes a line
//!   --stdin N           feed stdin to UART N's receiver
//!   --pin PXY=L[@T]     drive input pin PXY (e.g. P91) to L (0 or 1), at T s
//!   --trace ADDR[:N]    trace N instructions (default 100) from ADDR
//!
//! A summary goes to stderr at the end. Addresses are hex.

use f2mc16_emulator::{Emulator, Mcu};
use std::io::{Read, Write};

fn hex(s: &str) -> u32 {
    u32::from_str_radix(s.trim_start_matches("0x"), 16).unwrap_or_else(|_| die(&format!("bad hex number: {}", s)))
}

fn die(msg: &str) -> ! {
    eprintln!("f2emu: {}", msg);
    std::process::exit(2)
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.is_empty() || args[0] == "-h" || args[0] == "--help" {
        eprintln!("usage: f2emu ROM.bin [--seconds S] [--osc MHZ] [--flash] [--ext FILE@ADDR] [--ext-ram SIZE@ADDR]");
        eprintln!("             [--start ADDR] [--uart N] [--hex] [--stdin N] [--pin PXY=L[@T]] [--trace ADDR[:N]]");
        std::process::exit(2);
    }
    let rom = std::fs::read(&args[0]).unwrap_or_else(|e| die(&format!("{}: {}", args[0], e)));
    let mut mcu = Mcu::new(rom);
    let (mut seconds, mut start, mut uart, mut as_hex, mut stdin_uart) = (1.0f64, None, 1usize, false, None);
    let mut pins: Vec<(f64, usize, u8, bool)> = Vec::new();
    let mut trace: Option<(u32, u32)> = None;
    let mut i = 1;
    while i < args.len() {
        let opt = args[i].clone();
        let mut val = || {
            i += 1;
            args.get(i).cloned().unwrap_or_else(|| die(&format!("{} needs a value", opt)))
        };
        match opt.as_str() {
            "--seconds" => seconds = val().parse().unwrap_or_else(|_| die("bad --seconds")),
            "--osc" => mcu.osc_hz = val().parse::<f64>().unwrap_or_else(|_| die("bad --osc")) * 1e6,
            "--flash" => mcu = mcu.with_flash(),
            "--ext" => {
                let v = val();
                let (f, a) = v.split_once('@').unwrap_or_else(|| die("--ext FILE@ADDR"));
                let data = std::fs::read(f).unwrap_or_else(|e| die(&format!("{}: {}", f, e)));
                mcu = mcu.with_region(hex(a), data, false);
            }
            "--ext-ram" => {
                let v = val();
                let (n, a) = v.split_once('@').unwrap_or_else(|| die("--ext-ram SIZE@ADDR"));
                mcu = mcu.with_region(hex(a), vec![0; hex(n) as usize], true);
            }
            "--start" => start = Some(hex(&val())),
            "--uart" => uart = val().parse().ok().filter(|n| *n < 2).unwrap_or_else(|| die("--uart 0 or 1")),
            "--hex" => as_hex = true,
            "--stdin" => stdin_uart = Some(val().parse().ok().filter(|n: &usize| *n < 2).unwrap_or_else(|| die("--stdin 0 or 1"))),
            "--pin" => {
                let v = val();
                let (p, rest) = v.split_once('=').unwrap_or_else(|| die("--pin PXY=L[@T]"));
                let (l, t) = rest.split_once('@').map(|(l, t)| (l, t.parse().unwrap_or_else(|_| die("bad pin time")))).unwrap_or((rest, 0.0));
                let pb = p.trim_start_matches(['P', 'p']);
                if pb.len() != 2 {
                    die("pin names are P<port><bit>, e.g. P91");
                }
                let port = hex(&pb[..1]) as usize;
                let bit = pb[1..].parse::<u8>().ok().filter(|b| *b < 8).unwrap_or_else(|| die("bad pin bit"));
                if port > 10 {
                    die("ports are 0-A");
                }
                pins.push((t, port, bit, l == "1"));
            }
            "--trace" => {
                let v = val();
                let (a, n) = v.split_once(':').map(|(a, n)| (a, n.parse().unwrap_or(100))).unwrap_or((v.as_str(), 100));
                trace = Some((hex(a), n));
            }
            other => die(&format!("unknown option {}", other)),
        }
        i += 1;
    }
    pins.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());

    let mut emu = Emulator::new(mcu);
    if let Some(a) = start {
        emu.set_pc(a);
    }
    if let Some(n) = stdin_uart {
        let mut input = Vec::new();
        let _ = std::io::stdin().read_to_end(&mut input);
        emu.cpu.bus.uart_rx(n, &input);
    }

    let stdout = std::io::stdout();
    let mut out = stdout.lock();
    let mut written = 0usize;
    let mut hex_col = 0;
    let mut tracing = 0u32;
    let end = seconds * 1e9;
    let mut next_pin = 0;
    while emu.cpu.bus.time_ns() < end {
        while next_pin < pins.len() && pins[next_pin].0 * 1e9 <= emu.cpu.bus.time_ns() {
            let (_, port, bit, high) = pins[next_pin];
            emu.cpu.bus.drive_pin(port, bit, high);
            next_pin += 1;
        }
        let pc = emu.pc();
        if let Some((at, n)) = trace {
            if pc == at && tracing == 0 {
                tracing = n;
                trace = None;
            }
        }
        if tracing > 0 && !emu.cpu.bus.sleeping {
            let c = &mut emu.cpu;
            let r = [c.rw(0), c.rw(1), c.rw(2), c.rw(3)];
            eprintln!("TRACE {:06X} A={:08X} RW0-3={:04X} {:04X} {:04X} {:04X} SP={:04X} PS={:04X}",
                pc, c.acc, r[0], r[1], r[2], r[3], c.sp(), c.ps);
            tracing -= 1;
        }
        if emu.step() == 0 {
            break;
        }
        let tx = &emu.cpu.bus.uart_tx[uart];
        if tx.len() > written {
            for &b in &tx[written..] {
                if as_hex {
                    let _ = write!(out, "{:02x}{}", b, if hex_col == 15 { "\n" } else { " " });
                    hex_col = (hex_col + 1) % 16;
                } else {
                    let _ = out.write_all(&[b]);
                }
            }
            written = tx.len();
        }
    }
    if as_hex && hex_col != 0 {
        let _ = writeln!(out);
    }
    let _ = out.flush();

    let b = &emu.cpu.bus;
    eprintln!("f2emu: {:.6} s, {} instructions, PC {:06X}, machine clock {:.3} MHz{}",
        b.time_ns() / 1e9, emu.cpu.instructions, emu.pc(), b.machine_hz() / 1e6,
        if b.sleeping { ", in a low-power mode" } else { "" });
    eprintln!("f2emu: UART0 sent {} bytes, UART1 {}, serial I/O {}", b.uart_tx[0].len(), b.uart_tx[1].len(), b.sio_tx.len());
    if let Some(f) = &emu.cpu.fault {
        eprintln!("f2emu: CPU stopped: {}", f);
    }
    for n in &b.notes {
        eprintln!("f2emu: {}", n);
    }
    if !b.unknown.is_empty() {
        let u: Vec<_> = b.unknown.iter().take(20).cloned().collect();
        eprintln!("f2emu: {} accesses to nothing, e.g. {}", b.unknown.len(), u.join(", "));
    }
}
