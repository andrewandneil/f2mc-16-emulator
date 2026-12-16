//! f2emu: run an MB90540/545-series ROM image, on its own or on a board.
//!
//! ```text
//! f2emu ROM.bin [options]
//! ```
//!
//! The image is the internal ROM (64-256 KB), mapped at the top of memory.
//! The CPU starts at the reset vector (FFFFDC) unless --start says otherwise.
//!
//! ```text
//! --board NAME[:OPT...]  what the MCU sits on (default: nothing); --boards lists them
//! --seconds S            emulated time to run (default 1)
//! --osc MHZ              oscillator frequency (default 4)
//! --flash                model the MB90F549G's flash command interface
//! --ext FILE@ADDR        external memory, read-only (repeatable)
//! --ext-ram SIZE@ADDR    external RAM (repeatable)
//! --start ADDR           start at ADDR instead of the reset vector
//! --uart N               UART whose output goes to stdout: 0 or 1 (default 1)
//! --hex                  write that output as hex, 16 bytes a line
//! --stdin N              feed stdin to UART N's receiver
//! --pin PXY=L[@T]        drive input pin PXY (e.g. P91) to L (0 or 1), at T s
//! --trace ADDR[:N]       trace N instructions (default 100) from ADDR
//! --watch ADDR           note writes to a bank-00 address (repeatable)
//! --load                 print the time per clock mode every second
//! ```
//!
//! Board and MCU messages go to stderr as they happen, time-stamped, and a
//! summary at the end. Addresses are hex.

use f2mc16_emulator::flash::Flash;
use f2mc16_emulator::{Board, Emulator, Load, Mcu, Region};
use std::io::{Read, Write};

fn hex(s: &str) -> u32 {
    u32::from_str_radix(s.trim_start_matches("0x"), 16).unwrap_or_else(|_| die(&format!("bad hex number: {}", s)))
}

fn die(msg: &str) -> ! {
    eprintln!("f2emu: {}", msg);
    std::process::exit(2)
}

/// The boards compiled in, with their options.
const BOARDS: &[(&str, &str)] = &[
    #[cfg(feature = "rx8")]
    ("rx8", "Mazda RX-8 head unit (MB90F549G, 256 KB image); options: md, power=off|acc|ign, variant=N"),
];

#[derive(Default)]
struct Opts {
    board: Option<String>,
    seconds: f64,
    osc: Option<f64>,
    flash: bool,
    ext: Vec<(u32, Vec<u8>, bool)>,
    start: Option<u32>,
    uart: usize,
    as_hex: bool,
    stdin_uart: Option<usize>,
    pins: Vec<(f64, usize, u8, bool)>,
    trace: Option<(u32, u32)>,
    watch: Vec<u32>,
    load: bool,
}

fn parse(args: &[String]) -> Opts {
    let mut o = Opts { seconds: 1.0, uart: 1, ..Default::default() };
    let mut i = 1;
    while i < args.len() {
        let opt = args[i].clone();
        let mut val = || {
            i += 1;
            args.get(i).cloned().unwrap_or_else(|| die(&format!("{} needs a value", opt)))
        };
        match opt.as_str() {
            "--board" => o.board = Some(val()),
            "--seconds" => o.seconds = val().parse().unwrap_or_else(|_| die("bad --seconds")),
            "--osc" => o.osc = Some(val().parse::<f64>().unwrap_or_else(|_| die("bad --osc")) * 1e6),
            "--flash" => o.flash = true,
            "--ext" => {
                let v = val();
                let (f, a) = v.split_once('@').unwrap_or_else(|| die("--ext FILE@ADDR"));
                let data = std::fs::read(f).unwrap_or_else(|e| die(&format!("{}: {}", f, e)));
                o.ext.push((hex(a), data, false));
            }
            "--ext-ram" => {
                let v = val();
                let (n, a) = v.split_once('@').unwrap_or_else(|| die("--ext-ram SIZE@ADDR"));
                o.ext.push((hex(a), vec![0; hex(n) as usize], true));
            }
            "--start" => o.start = Some(hex(&val())),
            "--uart" => o.uart = val().parse().ok().filter(|n| *n < 2).unwrap_or_else(|| die("--uart 0 or 1")),
            "--hex" => o.as_hex = true,
            "--stdin" => o.stdin_uart = Some(val().parse().ok().filter(|n: &usize| *n < 2).unwrap_or_else(|| die("--stdin 0 or 1"))),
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
                o.pins.push((t, port, bit, l == "1"));
            }
            "--trace" => {
                let v = val();
                let (a, n) = v.split_once(':').map(|(a, n)| (a, n.parse().unwrap_or(100))).unwrap_or((v.as_str(), 100));
                o.trace = Some((hex(a), n));
            }
            "--watch" => o.watch.push(hex(&val())),
            "--load" => o.load = true,
            other => die(&format!("unknown option {}", other)),
        }
        i += 1;
    }
    o.pins.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
    o
}

/// Settings that apply to the MCU whatever the board.
fn setup(mcu: &mut Mcu, o: &Opts) {
    if let Some(hz) = o.osc {
        mcu.osc_hz = hz;
    }
    if o.flash && mcu.flash.is_none() {
        if mcu.rom.len() != 0x40000 {
            die("--flash needs a 256 KB MB90F549G image");
        }
        mcu.flash = Some(Flash::new(1000)); // time in ns
    }
    for (base, data, writable) in &o.ext {
        mcu.ext.push(Region { base: *base, data: data.clone(), writable: *writable });
    }
    mcu.watch.extend(o.watch.iter().copied());
}

fn stamp(ns: f64) -> String {
    format!("{:10.6}", ns / 1e9)
}

fn run<B: Board>(board: B, o: &Opts) {
    let mut emu = Emulator::new(board);
    setup(emu.mcu_mut(), o);
    if let Some(a) = o.start {
        emu.set_pc(a);
    }
    if let Some(n) = o.stdin_uart {
        let mut input = Vec::new();
        let _ = std::io::stdin().read_to_end(&mut input);
        emu.mcu_mut().uart_rx(n, &input);
    }

    let stdout = std::io::stdout();
    let mut out = stdout.lock();
    let (mut written, mut hex_col, mut tracing, mut next_pin) = (0usize, 0, 0u32, 0);
    let mut trace = o.trace;
    let mut load_prev = Load::default();
    let mut load_at = 1e9;
    let end = o.seconds * 1e9;
    while emu.time_ns() < end {
        let now = emu.time_ns();
        while next_pin < o.pins.len() && o.pins[next_pin].0 * 1e9 <= now {
            let (_, port, bit, high) = o.pins[next_pin];
            emu.mcu_mut().drive_pin(port, bit, high);
            next_pin += 1;
        }
        if let Some((at, n)) = trace {
            if emu.pc() == at && tracing == 0 {
                tracing = n;
                trace = None;
            }
        }
        if tracing > 0 && !emu.mcu().sleeping {
            eprintln!("{}", emu.trace_line());
            tracing -= 1;
        }
        let ok = emu.step() != 0;
        for m in emu.messages() {
            eprintln!("{} {}", stamp(emu.time_ns()), m);
        }
        if o.load && emu.time_ns() >= load_at {
            let mut d = Load::default();
            for (k, n) in d.ns.iter_mut().enumerate() {
                *n = emu.load.ns[k] - load_prev.ns[k];
            }
            load_prev = emu.load;
            let p = d.percent();
            eprintln!("{} LOAD run main/sub {:.0}/{:.0}%, sleep main/sub {:.0}/{:.0}%, timer {:.0}%, stop {:.0}%",
                stamp(emu.time_ns()), p[0], p[1], p[2], p[3], p[4], p[5]);
            load_at += 1e9;
        }
        let tx = &emu.mcu().uart_tx[o.uart];
        if tx.len() > written {
            for &b in &tx[written..] {
                if o.as_hex {
                    let _ = write!(out, "{:02x}{}", b, if hex_col == 15 { "\n" } else { " " });
                    hex_col = (hex_col + 1) % 16;
                } else {
                    let _ = out.write_all(&[b]);
                }
            }
            written = tx.len();
        }
        if !ok {
            break;
        }
    }
    if o.as_hex && hex_col != 0 {
        let _ = writeln!(out);
    }
    let _ = out.flush();

    let m = emu.mcu();
    eprintln!("f2emu: {:.6} s, {} instructions, PC {:06X}, machine clock {:.3} MHz{}",
        m.time_ns() / 1e9, emu.cpu.instructions, emu.pc(), m.machine_hz() / 1e6,
        if m.sleeping { ", in a low-power mode" } else { "" });
    eprintln!("f2emu: UART0 sent {} bytes, UART1 {}, serial I/O {}; CPU asleep {:.1}% of the time",
        m.uart_tx[0].len(), m.uart_tx[1].len(), m.sio_tx.len(),
        emu.load.asleep_ns() * 100.0 / emu.load.total_ns().max(1e-9));
    if let Some(f) = &emu.cpu.fault {
        eprintln!("f2emu: CPU stopped: {}", f);
    }
    let m = emu.mcu();
    if !m.unknown.is_empty() {
        let u: Vec<_> = m.unknown.iter().take(20).cloned().collect();
        eprintln!("f2emu: {} accesses to nothing, e.g. {}", m.unknown.len(), u.join(", "));
    }
}

#[cfg(feature = "rx8")]
fn rx8(rom: Vec<u8>, opts: &[&str]) -> radiosim::board::Board {
    use radiosim::board::{Board, Power};
    if rom.len() != 0x40000 {
        die("--board rx8 needs a 256 KB MB90F549G image");
    }
    let mut b = Board::new(rom);
    for opt in opts {
        let (k, v) = opt.split_once('=').unwrap_or((opt, ""));
        match k {
            "md" => b.deck = Some(radiosim::deck::Deck::new(12)),
            "power" => b.set_power(Power::parse(v).unwrap_or_else(|| die("power=off, acc or ign"))),
            "variant" => b.set_variant(v.parse().unwrap_or_else(|_| die("variant=N"))),
            _ => die(&format!("rx8: unknown option {}", opt)),
        }
    }
    b
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if args.get(1).map(String::as_str) == Some("--boards") {
        for (n, d) in BOARDS {
            println!("{n:8} {d}");
        }
        return;
    }
    if args.len() < 2 || args[1] == "-h" || args[1] == "--help" {
        eprintln!("usage: f2emu ROM.bin [--board NAME[:OPT...]] [--seconds S] [--osc MHZ] [--flash] [--ext FILE@ADDR]");
        eprintln!("             [--ext-ram SIZE@ADDR] [--start ADDR] [--uart N] [--hex] [--stdin N] [--pin PXY=L[@T]]");
        eprintln!("             [--trace ADDR[:N]] [--watch ADDR] [--load]");
        eprintln!("       f2emu --boards");
        std::process::exit(2);
    }
    let rom = std::fs::read(&args[1]).unwrap_or_else(|e| die(&format!("{}: {}", args[1], e)));
    let o = parse(&args[1..]);
    let spec = o.board.clone().unwrap_or_default();
    let mut parts = spec.split(':');
    match parts.next().unwrap_or("") {
        "" | "none" => run(Mcu::new(rom), &o),
        #[cfg(feature = "rx8")]
        "rx8" => run(rx8(rom, &parts.collect::<Vec<_>>()), &o),
        other => die(&format!("unknown board {} (--boards lists them)", other)),
    }
}
