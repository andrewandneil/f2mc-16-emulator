//! radiosim: runs the Mazda RX-8 head unit's MB90F549G firmware image.
//!
//! ```text
//! radiosim IMAGE [--seconds 5] [--realtime] [--hot]
//!          [--trace-at FC7C53] [--trace-count 200] [--stats]
//!          [--press KEY@T[:HOLD] ...] [--panel-debug] [--pin P54=0]
//!          [--watch 0302] [--pin-reads]
//! ```
//!
//! Panel keys (--press, logical key bits of the firmware's table at FFCF7E,
//! panel type 2), found by pressing each one in the simulator:
//! ```text
//! 0 power on        1 audio menu (Audio Pilot)   2-7 presets 1-6
//! 8 FM band         9 AM/MW                       13/14 seek up/down
//! 16 TP seek        17 auto-memory               others: no visible effect
//!                                                 in radio mode yet
//! ```
//! e.g. radiosim mb90f549g.bin --seconds 8 --press 0@3.5 --press 4@6
//!
//! Output lines (stdout), prefixed with simulated time HH:MM:SS mmm:
//! ```text
//! LCD| C80 D20 D54 ...   bytes sent to the information display, in the
//!                        same format as the relay Nano's sniffer, so
//!                        rx8lcd --replay can show them
//! LCD "  TAPE PLAY "     the 12-character text line when it changes
//! UART0| / UART1| / SIO|  bytes the firmware transmits
//! NOTE ...               simulator messages
//! ```
//! The firmware image contains the radio's code and is not distributed.

use crate::board::{self, Board, Event, MHZ};
use crate::cpu::Cpu;
use crate::deck;
use std::collections::HashMap;
use std::io::Write;
use std::time::{Duration, Instant};

struct Opts {
    image: String,
    seconds: f64,
    realtime: bool,
    hot: bool,
    stats: bool,
    trace_at: Option<u32>,
    trace_count: u32,
    /// (port, bit, level) input pin settings
    pins: Vec<(usize, u8, bool, f64)>,
    watch: Vec<usize>,
    pin_reads: bool,
    /// (key bit, press time s, hold s)
    presses: Vec<(u32, f64, f64)>,
    /// key switch changes: (position, time s)
    power: Vec<(board::Power, f64)>,
    ac: Option<[u8; 5]>,
    ambient: Option<f32>,
    ac_loopback: bool,
    panel_debug: bool,
    md_tracks: Option<u8>,
    deck_addr: u8,
    i2c_log: bool,
    /// EEPROM image file: loaded if present, written back at the end
    eeprom: Option<String>,
    /// tuner can's EEPROM (A0) image: loaded only, never written back
    tuner_eeprom: Option<String>,
    adc: Vec<(usize, u16, f64)>,
    dump_ram: Option<String>,
    /// --kernel FILE[@ADDR]: run a RAM program as the boot ROM would
    kernel: Option<(String, u16)>,
    /// programming header pin 7 held low: the external watchdog is off
    pin7_low: bool,
    save_flash: Option<String>,
    /// UART1 to the host: stdin feeds its receiver, its transmitter goes
    /// raw to stdout, and the log moves to stderr
    uart1_stdio: bool,
    erase_ms: Option<f64>,
    stations: Option<Vec<u32>>,
    /// per-station levels from --stations F@LEVEL
    station_levels: Vec<(u32, u16)>,
    levels: Option<(u16, u16)>,
    variant: Option<u8>,
    /// print the CPU load (time not asleep) every second
    load: bool,
    /// write the machine cycles spent at each address to this file
    profile: Option<String>,
    /// --rds: None = defaults, Some(list) replaces them
    rds: Option<Vec<(u32, crate::rds::Station)>>,
    /// timed tuner events: (time s, event)
    tuner_events: Vec<(f64, TunerEvent)>,
    /// (knob, clicks, time s)
    turns: Vec<(usize, i32, f64)>,
}

#[derive(Clone, Copy)]
enum TunerEvent {
    /// start/end a traffic announcement on the network of this frequency
    Ta(u32, bool),
    /// a station going off or back on the air
    OnAir(u32, bool),
}

fn parse() -> Opts {
    let mut o = Opts {
        image: String::new(),
        seconds: 10.0,
        realtime: false,
        hot: false,
        stats: false,
        trace_at: None,
        trace_count: 100,
        pins: vec![],
        watch: vec![],
        pin_reads: false,
        presses: vec![],
        power: vec![],
        ac: None,
        ambient: None,
        ac_loopback: false,
        panel_debug: false,
        md_tracks: None,
        deck_addr: 7,
        i2c_log: false,
        eeprom: None,
        tuner_eeprom: None,
        adc: vec![],
        dump_ram: None,
        kernel: None,
        pin7_low: false,
        save_flash: None,
        uart1_stdio: false,
        erase_ms: None,
        stations: None,
        station_levels: vec![],
        levels: None,
        variant: None,
        load: false,
        profile: None,
        rds: None,
        tuner_events: vec![],
        turns: vec![],
    };
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        let mut val = || args.next().unwrap_or_else(|| panic!("{} needs a value", a));
        match a.as_str() {
            "--seconds" => o.seconds = val().parse().expect("seconds"),
            "--realtime" => o.realtime = true,
            "--hot" => o.hot = true,
            "--stats" => o.stats = true,
            "--load" => o.load = true,
            "--profile" => o.profile = Some(val()),
            "--trace-at" => o.trace_at = Some(u32::from_str_radix(&val(), 16).expect("hex address")),
            "--trace-count" => o.trace_count = val().parse().expect("count"),
            "--watch" => o.watch.push(usize::from_str_radix(&val(), 16).expect("hex address")),
            "--pin-reads" => o.pin_reads = true,
            "--panel-debug" => o.panel_debug = true,
            "--i2c" => o.i2c_log = true,
            "--eeprom" => o.eeprom = Some(val()),
            "--tuner-eeprom" => o.tuner_eeprom = Some(val()),
            "--adc" => {
                // --adc CH=VALUE[@T] (10-bit), e.g. --adc 0=900, or
                // --adc 4=500@6 to change a channel at 6 s (a steering
                // switch press, say)
                let v = val();
                let (c, x) = v.split_once('=').expect("--adc CH=VALUE[@T]");
                let (x, t) = match x.split_once('@') {
                    Some((x, t)) => (x, t.parse().expect("time")),
                    None => (x, 0.0),
                };
                o.adc.push((c.parse().expect("channel"), x.parse().expect("value"), t));
            }
            "--dump-ram" => o.dump_ram = Some(val()),
            "--kernel" => {
                // --kernel FILE[@ADDR]: load a RAM program (default at 0990,
                // where the boot ROM's run command jumps) and start there
                let v = val();
                let (f, a) = match v.split_once('@') {
                    Some((f, a)) => (f.to_string(), u16::from_str_radix(a, 16).expect("hex address")),
                    None => (v, 0x0990),
                };
                o.kernel = Some((f, a));
            }
            "--pin7-low" => o.pin7_low = true,
            "--uart1-stdio" => o.uart1_stdio = true,
            "--save-flash" => o.save_flash = Some(val()),
            "--erase-ms" => o.erase_ms = Some(val().parse().expect("milliseconds")),
            "--levels" => {
                // --levels ON,OFF : A/D level on a station and off one
                let v = val();
                let (a, b) = v.split_once(',').expect("--levels ON,OFF");
                o.levels = Some((a.parse().expect("level"), b.parse().expect("level")));
            }
            "--stations" => {
                // --stations 88.1,98.1@600,909 : MHz for FM, kHz for MW,
                // optionally @ the signal level (A/D value)
                let v = val();
                let mut list = vec![];
                for x in v.split(',').filter(|x| *x != "none") {
                    let (f, lvl) = match x.split_once('@') {
                        Some((f, l)) => (f, Some(l.parse::<u16>().expect("level"))),
                        None => (x, None),
                    };
                    let f = crate::rds::parse_freq(f).expect("station");
                    list.push(f);
                    if let Some(l) = lvl {
                        o.station_levels.push((f, l));
                    }
                }
                o.stations = Some(list);
            }
            "--variant" => o.variant = Some(val().parse().ok().filter(|v| *v < 8).expect("--variant 0-7")),
            "--rds" => {
                // --rds 98.1=C201:NAME[:PTY][:tp][:ta][:af=88.1/97.6] or none
                let v = val();
                let list = o.rds.get_or_insert_with(Vec::new);
                if v != "none" {
                    let (f, spec) = v.split_once('=').expect("--rds FREQ=PI:PS[:PTY][:tp][:ta][:af=F/F]");
                    let f = crate::rds::parse_freq(f).expect("--rds frequency");
                    list.push((f, crate::rds::Station::parse(spec).unwrap_or_else(|e| panic!("--rds: {e}"))));
                }
            }
            "--ta" => {
                // --ta FREQ@T[:DUR] : traffic announcement on that station's network
                let v = val();
                let (f, rest) = v.split_once('@').expect("--ta FREQ@T[:DUR]");
                let f = crate::rds::parse_freq(f).expect("--ta frequency");
                let (t, d) = match rest.split_once(':') {
                    Some((t, d)) => (t.parse::<f64>().expect("time"), Some(d.parse::<f64>().expect("duration"))),
                    None => (rest.parse().expect("time"), None),
                };
                o.tuner_events.push((t, TunerEvent::Ta(f, true)));
                if let Some(d) = d {
                    o.tuner_events.push((t + d, TunerEvent::Ta(f, false)));
                }
            }
            "--drop" | "--restore" => {
                // --drop FREQ@T : the station goes off the air (or comes back)
                let on = a == "--restore";
                let v = val();
                let (f, t) = v.split_once('@').expect("--drop FREQ@T");
                let f = crate::rds::parse_freq(f).expect("frequency");
                o.tuner_events.push((t.parse().expect("time"), TunerEvent::OnAir(f, on)));
            }
            "--md" => o.md_tracks = Some(12),
            "--cd" => {
                o.md_tracks = Some(12);
                o.deck_addr = 3;
            }
            "--tape" => {
                o.md_tracks = Some(12);
                o.deck_addr = 0;
            }
            "--turn" => {
                // --turn KNOB:CLICKS@T, knob vol, audio, climate1, climate2
                let v = val();
                let (kc, t) = v.split_once('@').expect("--turn KNOB:CLICKS@T");
                let (k, c) = kc.split_once(':').expect("--turn KNOB:CLICKS@T");
                let k = match k {
                    "vol" => crate::KNOB_VOLUME,
                    "audio" => crate::KNOB_AUDIO,
                    "climate1" => crate::KNOB_CLIMATE1,
                    "climate2" => crate::KNOB_CLIMATE2,
                    _ => panic!("knob: vol, audio, climate1, climate2"),
                };
                o.turns.push((k, c.parse().expect("clicks"), t.parse().expect("time")));
            }
            "--md-tracks" => o.md_tracks = Some(val().parse().expect("track count")),
            "--ac" => {
                // --ac H,D1,D2,D3,D4 : climate unit status (hex; H = header low bits)
                let v: Vec<u8> = val().split(',').map(|x| u8::from_str_radix(x.trim(), 16).expect("hex")).collect();
                o.ac = Some([v[0], v[1], v[2], v[3], v[4]]);
            }
            "--ac-loopback" => o.ac_loopback = true,
            "--ambient" => o.ambient = Some(val().parse().expect("degrees C")),
            "--power" => {
                // --power off|acc|ign[@T] : key switch (at the start, or at time T)
                let v = val();
                let (p, t) = v.split_once('@').unwrap_or((&v, "0"));
                o.power.push((board::Power::parse(p).expect("--power off|acc|ign[@T]"), t.parse().expect("time")));
            }
            "--press" => {
                // --press KEY@T[:HOLD]  e.g. --press 3@2.5:0.3
                let v = val();
                let (k, rest) = v.split_once('@').expect("--press KEY@T[:HOLD]");
                let (t, h) = rest.split_once(':').unwrap_or((rest, "0.2"));
                o.presses.push((k.parse().expect("key bit 0-31"), t.parse().expect("time"), h.parse().expect("hold")));
            }
            "--pin" => {
                // --pin P54=0 : port 5 bit 4 low; --pin P54=0@6 : from 6 s
                let full = val();
                let (v, t) = full.split_once('@').unwrap_or((&full, "0"));
                let t: f64 = t.parse().expect("time");
                let b = v.as_bytes();
                let ok = b.len() == 5 && b[0] == b'P' && b[3] == b'=';
                let port = usize::from_str_radix(&v[1..2], 16).ok().filter(|_| ok).expect("--pin Pxb=0|1");
                o.pins.push((port, b[2] - b'0', b[4] == b'1', t));
            }
            "-h" | "--help" => {
                eprintln!("usage: radiosim IMAGE [--seconds N] [--realtime] [--hot] [--stats] [--trace-at HEX] [--trace-count N] [--pin P54=0 ...] [--press KEY@T[:HOLD] ...] [--panel-debug]");
                eprintln!("       tuner: [--variant N] [--stations F[@LEVEL],...] [--rds F=PI:PS[:PTY][:tp][:ta][:af=F/F][:eon=PI/PI][:ber=N]] [--ta F@T[:DUR]] [--drop F@T] [--restore F@T]");
                eprintln!("       (see radiosim's README for the rest)");
                std::process::exit(0);
            }
            _ => o.image = a,
        }
    }
    if o.image.is_empty() {
        eprintln!("usage: radiosim IMAGE [options]  (see --help)");
        std::process::exit(2);
    }
    o
}

/// Groups display bytes into lines and tracks the text, like the Nano does.
struct LcdOut {
    tokens: Vec<String>,
    last_byte: u64,
    text: [u8; 12],
    shown: [u8; 12],
    addr: u8,
    cgram: bool,
    /// when the text last changed (it is printed once it has held 100 ms,
    /// as the firmware keeps the link busy redrawing the custom glyphs)
    changed_at: u64,
    pending: [u8; 12],
}

impl LcdOut {
    fn byte(&mut self, b: u8, rs: bool, ac: bool, now: u64) {
        self.tokens.push(format!("{}{:02X}", if ac { 'G' } else if rs { 'D' } else { 'C' }, b));
        self.last_byte = now;
        if ac {
            self.cgram = true;
        } else if !rs {
            if b == 0x01 {
                self.text = [b' '; 12];
            }
            if b & 0x80 != 0 {
                self.addr = b;
                self.cgram = false;
            }
        } else if !self.cgram {
            if (0x80..0x8C).contains(&self.addr) {
                self.text[(self.addr - 0x80) as usize] = if (0x20..0x7F).contains(&b) { b } else { b'?' };
            }
            self.addr = self.addr.wrapping_add(1);
        }
    }
    fn flush(&mut self, now: u64, force: bool, out: &mut impl Write) {
        let quiet = now - self.last_byte >= 30_000 * MHZ;
        if !self.tokens.is_empty() && (quiet || force || self.tokens.len() >= 24) {
            let _ = writeln!(out, "{} LCD| {}", stamp(now), self.tokens.join(" "));
            self.tokens.clear();
        }
        if self.text != self.pending {
            self.pending = self.text;
            self.changed_at = now;
        }
        let held = now - self.changed_at >= 100_000 * MHZ;
        if self.text != self.shown && (quiet || force || held) {
            self.shown = self.text;
            let _ = writeln!(out, "{} LCD \"{}\"", stamp(now), String::from_utf8_lossy(&self.text));
        }
    }
}

fn stamp(cycles: u64) -> String {
    let ms = cycles / (1000 * MHZ);
    let s = ms / 1000;
    format!("{:02}:{:02}:{:02} {:03}", s / 3600, (s / 60) % 60, s % 60, ms % 1000)
}

/// The `radiosim` command line (arguments from the environment).
pub fn main() {
    let o = parse();
    let rom = std::fs::read(&o.image).unwrap_or_else(|e| panic!("{}: {}", o.image, e));
    let mut board = Board::new(rom);
    for &(p, bit, lvl, t) in &o.pins {
        if t == 0.0 {
            if lvl { board.mcu.pins[p] |= 1 << bit } else { board.mcu.pins[p] &= !(1 << bit) }
        }
    }
    let mut pin_events: Vec<(u64, usize, u8, bool)> =
        o.pins.iter().filter(|x| x.3 > 0.0).map(|&(p, b, l, t)| ((t * 1e6) as u64 * MHZ, p, b, l)).collect();
    pin_events.sort_by_key(|x| x.0);
    let mut pin_events = pin_events.into_iter().peekable();
    board.watch.extend(o.watch.iter().copied());
    board.watch_reads = o.pin_reads;
    board.panel.debug = o.panel_debug;
    board.i2c.verbose = o.i2c_log;
    board.i2c2.verbose = o.i2c_log;
    if let Some((a, b)) = o.levels {
        board.level_on = a;
        board.level_off = b;
    }
    if let Some(st) = &o.stations {
        board.stations = st.clone();
    }
    if let Some(v) = o.variant {
        board.set_variant(v);
    }
    board.levels.extend(o.station_levels.iter().copied());
    if let Some(list) = &o.rds {
        board.rds.clear();
        for (f, st) in list {
            board.rds.insert(*f, st.clone());
            if !board.stations.contains(f) {
                board.stations.push(*f);
            }
        }
    }
    let mut tuner_events: Vec<(u64, TunerEvent)> =
        o.tuner_events.iter().map(|&(t, e)| ((t * 1e6) as u64 * MHZ, e)).collect();
    tuner_events.sort_by_key(|x| x.0);
    let mut tuner_events = tuner_events.into_iter().peekable();
    for &(c, v, t) in &o.adc {
        if t <= 0.0 {
            board.mcu.adc_in[c] = v;
        }
    }
    let mut adc_events: Vec<(u64, usize, u16)> =
        o.adc.iter().filter(|x| x.2 > 0.0).map(|&(c, v, t)| ((t * 1e6) as u64 * MHZ, c, v)).collect();
    adc_events.sort_by_key(|x| x.0);
    let mut adc_events = adc_events.into_iter().peekable();
    if let Some(f) = &o.eeprom {
        if let Ok(img) = std::fs::read(f) {
            if img.len() == 256 {
                board.i2c.eeprom().unwrap().mem = img;
            }
        }
    }
    if let Some(f) = &o.tuner_eeprom {
        let img = std::fs::read(f).unwrap_or_else(|e| panic!("{}: {}", f, e));
        assert!(img.len() == 256, "--tuner-eeprom: 256 bytes needed");
        board.i2c2.eeprom().unwrap().mem = img;
    }
    if let Some(n) = o.md_tracks {
        let mut d = deck::Deck::new(n);
        d.addr = o.deck_addr;
        board.deck = Some(d);
    }
    // key changes as (cycle, key bit, down)
    let mut key_events: Vec<(u64, u32, bool)> = vec![];
    for &(k, t, h) in &o.presses {
        key_events.push(((t * 1e6) as u64 * MHZ, k, true));
        key_events.push((((t + h) * 1e6) as u64 * MHZ, k, false));
    }
    key_events.sort();
    let mut key_events = key_events.into_iter().peekable();
    board.climate.verbose = true;
    board.climate.loopback = o.ac_loopback;
    if let Some(t) = o.ambient {
        board.climate.ambient_c = t;
    }
    if let Some(a) = o.ac {
        board.climate.raw = Some(a);
    }
    let mut power: Vec<(u64, board::Power)> = vec![];
    for &(p, t) in &o.power {
        if t == 0.0 {
            board.set_power(p);
        } else {
            power.push(((t * 1e6) as u64 * MHZ, p));
        }
    }
    power.sort_by_key(|x| x.0);
    let mut power = power.into_iter().peekable();
    let mut turns: Vec<(u64, usize, i32)> = o.turns.iter().map(|&(k, c, t)| ((t * 1e6) as u64 * MHZ, k, c)).collect();
    turns.sort();
    let mut turns = turns.into_iter().peekable();
    if let Some(ms) = o.erase_ms {
        board.mcu.flash.as_mut().unwrap().erase_cycles = (ms * 1e6) as u64; // flash times are in ns
    }
    let mut cpu = Cpu::new(board);
    let stdout = std::io::stdout();
    let mut out: Box<dyn Write> = if o.uart1_stdio { Box::new(std::io::stderr()) } else { Box::new(stdout.lock()) };
    // --uart1-stdio: a thread reads stdin; None marks the end of input
    let host_rx = if o.uart1_stdio {
        let (tx, rx) = std::sync::mpsc::channel::<Option<Vec<u8>>>();
        std::thread::spawn(move || {
            use std::io::Read;
            let mut stdin = std::io::stdin();
            let mut buf = [0u8; 4096];
            loop {
                match stdin.read(&mut buf) {
                    Ok(0) | Err(_) => {
                        let _ = tx.send(None);
                        break;
                    }
                    Ok(n) => {
                        if tx.send(Some(buf[..n].to_vec())).is_err() {
                            break;
                        }
                    }
                }
            }
        });
        Some(rx)
    } else {
        None
    };
    let mut host_out = std::io::stdout();
    let mut host_eof: Option<u64> = None;
    if let Some((f, a)) = &o.kernel {
        // as after the boot ROM's run command: the program in RAM, FMCS
        // write enable left set, interrupts off
        let code = std::fs::read(f).unwrap_or_else(|e| panic!("{}: {}", f, e));
        for (i, b) in code.iter().enumerate() {
            cpu.bus.poke(*a as usize + i, *b);
        }
        cpu.bus.poke(0xAE, 0x20);
        cpu.pcb = 0;
        cpu.pc = *a;
        // the boot ROM's stack and PS at the jump, measured on the bench
        // (a RAM survey kernel): SP 0170 in bank 00, PS 00A0 (RP 0, ILM 0)
        cpu.ps = 0x00A0;
        cpu.ssb = 0;
        cpu.usb = 0;
        cpu.ssp = 0x0170;
        cpu.usp = 0x0170;
        let _ = writeln!(out, "{} NOTE kernel: {} bytes from {} at {:04X}; pin 7 {}", stamp(0), code.len(), f, a,
            if o.pin7_low { "held low (watchdog off)" } else { "free (watchdog on: needs PA0 toggling)" });
    }
    // the board's external watchdog (programming header pin 7, PA0): only
    // modelled for kernels; the firmware feeds it itself
    let mut pa0_last = (cpu.bus.peek(0x0A) & 1, 0u64);
    let _ = writeln!(out, "{} NOTE reset: PC {:02X}{:04X}", stamp(0), cpu.pcb, cpu.pc);

    let end = (o.seconds * 1e6) as u64 * MHZ;
    let mut lcd = LcdOut { tokens: vec![], last_byte: 0, text: [b' '; 12], shown: [b' '; 12], addr: 0x80, cgram: false, changed_at: 0, pending: [b' '; 12] };
    let mut hot: HashMap<u32, u64> = HashMap::new();
    let mut tracing = 0u32;
    let start = Instant::now();
    let mut next_flush = 0u64;
    let mut uart_line: [Vec<u8>; 3] = [vec![], vec![], vec![]];
    let mut uart_last = [0u64; 3];
    let mut beep_at = 0u64;

    // CPU load: time (16 MHz units) spent in sleep, stop or timer mode
    let mut asleep = 0u64;
    let mut cycles_at: HashMap<u32, u64> = HashMap::new();
    let (mut load_at, mut load_asleep) = (1_000_000 * MHZ, 0u64);
    // time per state for --load: running on the main clock, running on the
    // subclock, sleep (main / sub), timer mode, stop mode
    let mut modes = [0u64; 6];
    let (mut mode_t, mut mode_k) = (0u64, 0usize);
    while cpu.bus.now() < end {
        if o.load {
            let now = cpu.bus.now();
            modes[mode_k] += now - mode_t;
            mode_t = now;
            let main_clk = cpu.bus.peek(0xA1) & 0x08 != 0;
            mode_k = if cpu.bus.mcu.sleeping {
                match cpu.bus.mcu.lp_kind { 2 => 4, 3 => 5, _ => if main_clk { 2 } else { 3 } }
            } else if main_clk { 0 } else { 1 };
        }
        if o.load && cpu.bus.now() >= load_at {
            let busy = 100.0 - (asleep - load_asleep) as f64 * 100.0 / (1_000_000 * MHZ) as f64;
            let tot = modes.iter().sum::<u64>().max(1) as f64;
            let pc: Vec<String> = modes.iter().map(|m| format!("{:.0}", *m as f64 * 100.0 / tot)).collect();
            let _ = writeln!(out, "{} LOAD {:.1}% (run main/sub {}/{}%, sleep main/sub {}/{}%, timer {}%, stop {}%)",
                stamp(cpu.bus.now()), busy, pc[0], pc[1], pc[2], pc[3], pc[4], pc[5]);
            modes = [0; 6];
            load_at += 1_000_000 * MHZ;
            load_asleep = asleep;
        }
        if cpu.bus.mcu.sleeping {
            if cpu.bus.wake_request() {
                cpu.bus.mcu.sleeping = false;
            } else {
                let t = cpu.bus.now();
                cpu.bus.tick(64);
                asleep += cpu.bus.now() - t; // in 16 MHz units, whatever the clock
                continue;
            }
        }
        let pc = (cpu.pcb as u32) << 16 | cpu.pc as u32;
        if Some(pc) == o.trace_at && tracing == 0 {
            tracing = o.trace_count;
        }
        if tracing > 0 {
            let r = [cpu.rw(0), cpu.rw(1), cpu.rw(2), cpu.rw(3)];
            let _ = writeln!(
                out,
                "TRACE {:06X} A={:08X} RW0-3={:04X} {:04X} {:04X} {:04X} SP={:04X} PS={:04X}",
                pc, cpu.acc, r[0], r[1], r[2], r[3], cpu.sp(), cpu.ps
            );
            tracing -= 1;
        }
        if o.hot && cpu.instructions % 97 == 0 {
            *hot.entry(pc).or_default() += 1;
        }
        cpu.bus.mcu.cur_pc = pc;
        let c = cpu.step();
        cpu.bus.tick(c as u64);
        if o.profile.is_some() {
            *cycles_at.entry(pc).or_default() += c as u64;
        }
        if let Some(f) = cpu.fault.take() {
            let _ = writeln!(out, "{} NOTE CPU stopped: {}", stamp(cpu.bus.now()), f);
            break;
        }
        if o.kernel.is_some() {
            let now = cpu.bus.now();
            let pa0 = cpu.bus.peek(0x0A) & cpu.bus.peek(0x1A) & 1;
            if pa0 != pa0_last.0 {
                pa0_last = (pa0, now);
            } else if !o.pin7_low && now - pa0_last.1 > 2_830_000 * MHZ {
                let _ = writeln!(out, "{} NOTE external watchdog reset: no PA0 edge for 2.83 s and pin 7 not held low", stamp(now));
                break;
            }
        }
        if !cpu.bus.events.is_empty() {
            let now = cpu.bus.now();
            for e in std::mem::take(&mut cpu.bus.events) {
                match e {
                    Event::Lcd(b, rs, ac) => lcd.byte(b, rs, ac, now),
                    Event::UartTx(1, b) if o.uart1_stdio => {
                        let _ = host_out.write_all(&[b]);
                        let _ = host_out.flush();
                    }
                    Event::UartTx(n, b) => {
                        uart_line[n as usize].push(b);
                        uart_last[n as usize] = now;
                    }
                    Event::SioTx(b) => {
                        uart_line[2].push(b);
                        uart_last[2] = now;
                    }
                    Event::Note(s) => {
                        let _ = writeln!(out, "{} NOTE {}", stamp(now), s);
                    }
                    Event::Beep(hz, duty) => {
                        if hz > 0 {
                            beep_at = now;
                            // a square wave is logged as before
                            if duty == 500 {
                                let _ = writeln!(out, "{} BEEP {} Hz", stamp(now), hz);
                            } else {
                                let _ = writeln!(out, "{} BEEP {} Hz, {:.1}% duty", stamp(now), hz, duty as f64 / 10.0);
                            }
                        } else {
                            let ms = (now - beep_at) / (1000 * MHZ);
                            let _ = writeln!(out, "{} BEEP off ({} ms)", stamp(now), ms);
                        }
                    }
                }
            }
        }
        if cpu.bus.now() >= next_flush {
            let now = cpu.bus.now();
            if let Some(rx) = &host_rx {
                while let Ok(m) = rx.try_recv() {
                    match m {
                        Some(v) => cpu.bus.mcu.uart_rx(1, &v),
                        None => host_eof = Some(now),
                    }
                }
                // input finished and delivered: stop 200 ms later
                if let Some(t) = host_eof {
                    if cpu.bus.mcu.uart_rx_pending(1) == 0 && now - t > 200_000 * MHZ {
                        let _ = writeln!(out, "{} NOTE host input ended", stamp(now));
                        break;
                    }
                }
            }
            while let Some(&(t, p, b, l)) = pin_events.peek() {
                if t > now {
                    break;
                }
                pin_events.next();
                cpu.bus.drive_pin(p, b, l);
                let _ = writeln!(out, "{} PIN P{:X}{}={}", stamp(now), p, b, l as u8);
            }
            while let Some(&(t, c, v)) = adc_events.peek() {
                if t > now {
                    break;
                }
                adc_events.next();
                cpu.bus.mcu.adc_in[c] = v;
                let _ = writeln!(out, "{} ADC {}={}", stamp(now), c, v);
            }
            while let Some(&(t, p)) = power.peek() {
                if t > now {
                    break;
                }
                power.next();
                cpu.bus.set_power(p);
                let _ = writeln!(out, "{} POWER {}", stamp(now), p.name());
            }
            while let Some(&(t, k, down)) = key_events.peek() {
                if t > now {
                    break;
                }
                key_events.next();
                let keys = if down { cpu.bus.panel.keys | 1 << k } else { cpu.bus.panel.keys & !(1 << k) };
                cpu.bus.set_keys(keys);
                let _ = writeln!(out, "{} KEY {} {}", stamp(now), k, if down { "down" } else { "up" });
            }
            while let Some(&(t, e)) = tuner_events.peek() {
                if t > now {
                    break;
                }
                tuner_events.next();
                match e {
                    TunerEvent::Ta(f, on) => match cpu.bus.rds.get(&f).map(|s| s.pi) {
                        Some(pi) => cpu.bus.set_ta(pi, on),
                        None => eprintln!("--ta: no RDS station on {f}"),
                    },
                    TunerEvent::OnAir(f, on) => {
                        cpu.bus.stations.retain(|&s| s != f);
                        if on {
                            cpu.bus.stations.push(f);
                        }
                        let _ = writeln!(out, "{} NOTE tuner: {} {}", stamp(now), f, if on { "back on the air" } else { "off the air" });
                    }
                }
            }
            while let Some(&(t, k, c)) = turns.peek() {
                if t > now {
                    break;
                }
                turns.next();
                cpu.bus.turn(k, c);
                let _ = writeln!(out, "{} TURN knob {} by {}", stamp(now), k, c);
            }
            next_flush = now + 1000 * MHZ;
            lcd.flush(now, false, &mut out);
            for n in 0..3 {
                if !uart_line[n].is_empty() && (now - uart_last[n] > 5000 * MHZ || uart_line[n].len() >= 32) {
                    let name = ["UART0", "UART1", "SIO"][n];
                    let hex: Vec<String> = uart_line[n].iter().map(|b| format!("{:02X}", b)).collect();
                    let _ = writeln!(out, "{} {}| {}", stamp(now), name, hex.join(" "));
                    uart_line[n].clear();
                }
            }
            if o.realtime {
                let sim = Duration::from_micros(now / MHZ);
                if let Some(d) = sim.checked_sub(start.elapsed()) {
                    let _ = out.flush();
                    std::thread::sleep(d);
                }
            }
        }
    }
    lcd.flush(cpu.bus.now(), true, &mut out);
    for n in 0..3 {
        if !uart_line[n].is_empty() {
            let hex: Vec<String> = uart_line[n].iter().map(|b| format!("{:02X}", b)).collect();
            let _ = writeln!(out, "{} {}| {}", stamp(cpu.bus.now()), ["UART0", "UART1", "SIO"][n], hex.join(" "));
        }
    }
    if cpu.bus.mcu.uart_overruns[1] > 0 {
        let _ = writeln!(out, "{} NOTE UART1 receive overruns: {}", stamp(cpu.bus.now()), cpu.bus.mcu.uart_overruns[1]);
    }
    if o.kernel.is_some() || cpu.bus.mcu.flash.as_ref().unwrap().programs + cpu.bus.mcu.flash.as_ref().unwrap().erases > 0 {
        let _ = writeln!(out, "{} NOTE flash: {} program(s), {} sector erase(s)", stamp(cpu.bus.now()),
            cpu.bus.mcu.flash.as_ref().unwrap().programs, cpu.bus.mcu.flash.as_ref().unwrap().erases);
    }
    if let Some(f) = &o.save_flash {
        let _ = std::fs::write(f, &cpu.bus.mcu.rom);
        let _ = writeln!(out, "{} NOTE flash image saved to {}", stamp(cpu.bus.now()), f);
    }
    if let Some(f) = &o.dump_ram {
        let ram: Vec<u8> = (0..0x2100).map(|a| cpu.bus.peek(a)).collect();
        let _ = std::fs::write(f, ram);
    }
    if let Some(f) = &o.eeprom {
        if let Some(e) = cpu.bus.i2c.eeprom() {
            if e.dirty {
                let _ = std::fs::write(f, &e.mem);
                let _ = writeln!(out, "{} NOTE EEPROM saved to {}", stamp(cpu.bus.now()), f);
            }
        }
    }

    let wall = start.elapsed().as_secs_f64();
    let sim = cpu.bus.now() as f64 / (MHZ as f64 * 1e6);
    let _ = writeln!(
        out,
        "{} NOTE end: {:.2} s simulated in {:.2} s ({:.1}x), {} instructions, PC {:02X}{:04X}, ILM {}, PS {:04X}",
        stamp(cpu.bus.now()),
        sim,
        wall,
        sim / wall.max(1e-9),
        cpu.instructions,
        cpu.pcb,
        cpu.pc,
        cpu.ilm(),
        cpu.ps
    );
    let _ = writeln!(
        out,
        "{} NOTE CPU awake {:.1}% of the time (asleep {:.2} s; the firmware itself never sleeps while running, so this needs an image that does)",
        stamp(cpu.bus.now()),
        100.0 - asleep as f64 * 100.0 / cpu.bus.now().max(1) as f64,
        asleep as f64 / (MHZ as f64 * 1e6)
    );
    let _ = writeln!(
        out,
        "{} NOTE PPG borrows lost (PUF still set): unit 0 {}, unit 1 (tick) {}, unit 2 {}, unit 3 {}",
        stamp(cpu.bus.now()),
        cpu.bus.mcu.ppg_lost[0],
        cpu.bus.mcu.ppg_lost[1],
        cpu.bus.mcu.ppg_lost[2],
        cpu.bus.mcu.ppg_lost[3]
    );
    if o.stats {
        let mut v: Vec<_> = cpu.bus.tick_lost_at.iter().collect();
        v.sort_by(|a, b| b.1.cmp(a.1));
        for (pc, n) in v.into_iter().take(15) {
            let _ = writeln!(out, "NOTE tick lost at {:06X}: {}", pc, n);
        }
        for u in &cpu.bus.mcu.unknown {
            let _ = writeln!(out, "NOTE unmapped {}", u);
        }
        let mut icr = String::new();
        for i in 0xB0..0xC0 {
            icr += &format!(" {:02X}", cpu.bus.peek(i));
        }
        let _ = writeln!(out, "NOTE ICR{}", icr);
    }
    if let Some(path) = &o.profile {
        // "ADDRESS CYCLES" per instruction address, then the time asleep
        let mut v: Vec<_> = cycles_at.into_iter().collect();
        v.sort();
        let mut text = String::new();
        for (pc, n) in v {
            text += &format!("{:06X} {}\n", pc, n);
        }
        text += &format!("asleep {}\ntotal {}\n", asleep, cpu.bus.now());
        std::fs::write(path, text).unwrap_or_else(|e| eprintln!("--profile {path}: {e}"));
    }
    if o.hot {
        let mut v: Vec<_> = hot.into_iter().collect();
        v.sort_by(|a, b| b.1.cmp(&a.1));
        for (pc, n) in v.into_iter().take(25) {
            let _ = writeln!(out, "HOT {:06X} {}", pc, n);
        }
    }
}
