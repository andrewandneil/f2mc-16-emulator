//! radiosim-gui: the simulated radio with its information display and a
//! clickable control panel.
//!
//! ```text
//! radiosim-gui [IMAGE] [--no-md] [--fast] [--variant N]
//!              [--press KEY@T[:HOLD] ...] [--power off|acc|ign@T ...]
//!              [--screenshot OUT.png@T]
//! ```
//!
//! --press holds a panel key at simulated time T (as in radiosim);
//! --power turns the key switch at T (the window's OFF/ACC/IGN buttons do the
//! same); the radio starts in ACC.
//! --screenshot saves the window at simulated time T and quits (for testing).
//! --mute starts with the beeper sound off (the "sound" box turns it on).
//! --variant sets the unit-variant straps (default 7; 4 is the RDS unit,
//! whose panel has the AF and PTY keys; also a box in the window).
//!
//! The tuner receives the simulator's default stations, some with RDS
//! (see Board::default_rds); "traffic news" starts or ends a traffic
//! announcement on the network of the station being received.
//!
//! The beeper (P83) plays through `aplay`, so it needs alsa-utils (on
//! PipeWire systems aplay goes through PipeWire's ALSA plugin).
//!
//! IMAGE defaults to dumps/mb90f549g.bin in the current directory. Buttons are held
//! for as long as the mouse button is down. Keyboard: P power, K CLK, S SET, 1-6 presets,
//! F FM, A AM, M MD, C CD, D DISP, Up/Down seek, +/- volume, [ ] audio knob.

use eframe::egui;
use crate::board::{Board, Event, Power, MHZ};
use f2mc16_emulator::Emulator;
use crate::{deck, KNOB_AUDIO, KNOB_CLIMATE1, KNOB_CLIMATE2, KNOB_VOLUME};
use rx8lcd::{view::LcdView, Nju6623};
use std::collections::VecDeque;
use std::io::Write;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

const LOG_LINES: usize = 400;

/// Beeper tone the radio is making (Hz, 0 = silent), and whether to play it.
static TONE: AtomicU32 = AtomicU32::new(0);
static SOUND: AtomicBool = AtomicBool::new(true);

/// Streams the beeper to `aplay` as 48 kHz mono: a square wave while the
/// radio's PPG is running, silence otherwise. Writing blocks, which paces
/// the thread; the short buffer keeps the delay to about 50 ms.
fn start_audio() -> Result<(), String> {
    const RATE: f64 = 48_000.0;
    let mut child = std::process::Command::new("aplay")
        .args(["-q", "-t", "raw", "-f", "S16_LE", "-r", "48000", "-c", "1", "--buffer-time=50000", "-"])
        .stdin(std::process::Stdio::piped())
        .stderr(std::process::Stdio::null())
        .spawn()
        .map_err(|e| format!("aplay: {e}"))?;
    let mut pipe = child.stdin.take().ok_or("aplay: no stdin")?;
    std::thread::spawn(move || {
        let mut phase = 0.0f64;
        let mut buf = vec![0u8; 2 * 240]; // 5 ms
        loop {
            let hz = TONE.load(Ordering::Relaxed);
            let on = hz > 0 && SOUND.load(Ordering::Relaxed);
            for i in 0..240 {
                let v: i16 = if on {
                    phase += hz as f64 / RATE;
                    phase -= phase.floor();
                    if phase < 0.5 { 3000 } else { -3000 }
                } else {
                    0
                };
                buf[2 * i..2 * i + 2].copy_from_slice(&v.to_le_bytes());
            }
            if pipe.write_all(&buf).is_err() {
                return;
            }
        }
    });
    std::mem::forget(child);
    Ok(())
}

#[derive(Default)]
struct Shared {
    lcd: Nju6623,
    lcd_seq: u64,
    keys: u32,
    turns: Vec<(usize, i32)>,
    log: VecDeque<String>,
    sim_us: u64,
    speed: f64,
    realtime: bool,
    md: bool,
    /// key switch position
    power: Power,
    restart: bool,
    stopped: Option<String>,
    /// scripted presses: (start us, end us, key)
    script: Vec<(u64, u64, u32)>,
    /// scripted key switch changes: (us, position), applied once each
    power_script: Vec<(u64, Power)>,
    /// scripted RAM writes: (us, address, value), applied once each
    pokes: Vec<(u64, usize, u8)>,
    /// unit-variant straps (applied on restart)
    variant: u8,
    /// toggle a traffic announcement on the received network
    ta_toggle: bool,
    /// what the tuner is on, for the status line
    tuned: String,
}

impl Shared {
    fn log(&mut self, s: String) {
        if self.log.len() >= LOG_LINES {
            self.log.pop_front();
        }
        self.log.push_back(s);
    }
}

fn stamp(cycles: u64) -> String {
    let ms = cycles / (1000 * MHZ);
    let s = ms / 1000;
    format!("{:02}:{:02}.{:03}", s / 60, s % 60, ms % 1000)
}

/// The simulation thread: runs the radio in 5 ms slices, kept to real time
/// unless `realtime` is off, and swaps inputs and outputs with the window.
fn run_sim(rom: Vec<u8>, sh: Arc<Mutex<Shared>>, ctx: egui::Context) {
    loop {
        let md = {
            let mut s = sh.lock().unwrap();
            s.restart = false;
            s.stopped = None;
            s.lcd = Nju6623::default();
            s.lcd_seq += 1;
            TONE.store(0, Ordering::Relaxed);
            let msg = format!("--- reset{} ---", if s.md { ", MD deck fitted" } else { "" });
            s.log(msg);
            s.md
        };
        let mut board = Board::new(rom.clone());
        board.climate.verbose = true;
        board.set_variant(sh.lock().unwrap().variant);
        if md {
            board.deck = Some(deck::Deck::new(12));
        }
        let mut emu = Emulator::new(board);
        let mut lcd = Nju6623::default();
        let mut keys = 0u32;
        let mut key_at = [0u64; 32];
        let mut power = sh.lock().unwrap().power;
        emu.cpu.bus.set_power(power);
        let wall0 = Instant::now();
        let mut sim0 = 0u64; // sim time at wall0 (moves when switching speed)
        let mut was_realtime = true;
        let mut speed_t = (Instant::now(), 0u64);
        let mut fault: Option<String> = None;
        loop {
            // one slice
            let slice_end = emu.cpu.bus.now() + 5_000 * MHZ;
            while fault.is_none() && emu.cpu.bus.now() < slice_end {
                let pc = emu.pc();
                emu.step();
                if let Some(f) = emu.cpu.fault.take() {
                    fault = Some(format!("CPU stopped at {:06X}: {}", pc, f));
                }
            }
            let mut lcd_changed = false;
            let mut notes = Vec::new();
            for e in std::mem::take(&mut emu.cpu.bus.events) {
                match e {
                    Event::Lcd(b, rs, ac) => {
                        lcd.feed(if ac { 'G' } else if rs { 'D' } else { 'C' }, b);
                        lcd_changed = true;
                    }
                    Event::Note(n) => notes.push(n),
                    Event::Beep(hz, _) => {
                        TONE.store(hz, Ordering::Relaxed);
                        if hz > 0 {
                            notes.push(format!("BEEP {hz} Hz"));
                        }
                    }
                    Event::UartTx(..) | Event::SioTx(_) => {}
                }
            }
            let realtime;
            {
                let mut s = sh.lock().unwrap();
                let now = emu.cpu.bus.now();
                for n in notes {
                    s.log(format!("{} {}", stamp(now), n));
                }
                if lcd_changed && s.lcd != lcd {
                    s.lcd = lcd.clone();
                    s.lcd_seq += 1;
                }
                while let Some(i) = s.pokes.iter().position(|&(t, _, _)| now / MHZ >= t) {
                    let (_, a, v) = s.pokes.remove(i);
                    emu.cpu.bus.poke(a, v);
                    s.log(format!("{} POKE {:04X} = {:02X}", stamp(now), a, v));
                }
                if s.power != power {
                    power = s.power;
                    emu.cpu.bus.set_power(power);
                    s.log(format!("{} POWER {}", stamp(now), power.name()));
                }
                if s.keys != keys {
                    let (old, new) = (keys, s.keys);
                    for k in 0..32 {
                        let m = 1u32 << k;
                        if new & m != 0 && old & m == 0 {
                            key_at[k] = now;
                            s.log(format!("{} KEY {} down", stamp(now), k));
                        } else if old & m != 0 && new & m == 0 {
                            let held = (now - key_at[k]) as f64 / (MHZ as f64 * 1e6);
                            s.log(format!("{} KEY {} up (held {:.2} s)", stamp(now), k, held));
                        }
                    }
                    keys = new;
                    emu.cpu.bus.set_keys(keys);
                }
                for (k, c) in std::mem::take(&mut s.turns) {
                    emu.cpu.bus.turn(k, c);
                }
                let st = emu.cpu.bus.rds_station().map(|r| (r.pi, r.ta, String::from_utf8_lossy(&r.ps).trim().to_string()));
                if std::mem::take(&mut s.ta_toggle) {
                    match st {
                        Some((pi, ta, _)) => emu.cpu.bus.set_ta(pi, !ta),
                        None => s.log("no RDS station tuned: no traffic news to start".into()),
                    }
                }
                let (band, f) = emu.cpu.bus.tuned();
                s.tuned = match (band, st) {
                    (0, Some((pi, ta, ps))) => format!("FM {}.{:02} \"{ps}\" PI {pi:04X}{}", f / 100, f % 100, if ta { " TA" } else { "" }),
                    (0, None) => format!("FM {}.{:02}", f / 100, f % 100),
                    _ => format!("AM {f} kHz"),
                };
                s.sim_us = now / MHZ;
                if speed_t.0.elapsed() >= Duration::from_millis(500) {
                    let sim = (now - speed_t.1) as f64 / (MHZ as f64 * 1e6);
                    s.speed = sim / speed_t.0.elapsed().as_secs_f64();
                    speed_t = (Instant::now(), now);
                }
                if let Some(f) = &fault {
                    if s.stopped.is_none() {
                        s.log(f.clone());
                        s.stopped = Some(f.clone());
                    }
                }
                if s.restart {
                    break;
                }
                realtime = s.realtime;
            }
            ctx.request_repaint();
            if fault.is_some() {
                std::thread::sleep(Duration::from_millis(50));
                continue;
            }
            // pace to real time
            if realtime {
                if !was_realtime {
                    sim0 = emu.cpu.bus.now() - (wall0.elapsed().as_micros() as u64) * MHZ;
                }
                let target = Duration::from_micros((emu.cpu.bus.now() - sim0) / MHZ);
                if let Some(d) = target.checked_sub(wall0.elapsed()) {
                    std::thread::sleep(d);
                }
            }
            was_realtime = realtime;
        }
    }
}

struct App {
    sh: Arc<Mutex<Shared>>,
    view: LcdView,
    lcd: Nju6623,
    lcd_seq: u64,
    follow_log: bool,
    shot: Option<(String, u64)>,
    shot_sent: bool,
}

impl App {
    /// A panel button; returns true while it is held.
    fn key(ui: &mut egui::Ui, label: &str, w: f32) -> bool {
        let r = ui.add_sized([w, 30.0], egui::Button::new(egui::RichText::new(label).strong()));
        r.is_pointer_button_down_on()
    }

    fn knob(ui: &mut egui::Ui, name: &str, turns: &mut Vec<(usize, i32)>, k: usize) {
        ui.vertical(|ui| {
            ui.label(egui::RichText::new(name).small());
            ui.horizontal(|ui| {
                if ui.add_sized([30.0, 30.0], egui::Button::new("\u{2212}")).clicked() {
                    turns.push((k, -1));
                }
                let r = ui.add_sized([30.0, 30.0], egui::Button::new("\u{27f3}")).on_hover_text("scroll to turn");
                if r.hovered() {
                    let wheel: Vec<f32> = ui.input(|i| {
                        i.events
                            .iter()
                            .filter_map(|e| if let egui::Event::MouseWheel { delta, .. } = e { Some(delta.y) } else { None })
                            .collect()
                    });
                    for dy in wheel.into_iter().filter(|d| *d != 0.0) {
                        turns.push((k, if dy > 0.0 { 1 } else { -1 }));
                    }
                }
                if ui.add_sized([30.0, 30.0], egui::Button::new("+")).clicked() {
                    turns.push((k, 1));
                }
            });
        });
    }
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        let display_powered;
        {
            let s = self.sh.lock().unwrap();
            // the information display takes its supply from ACC
            display_powered = s.power != Power::Off;
            if s.lcd_seq != self.lcd_seq {
                self.lcd = s.lcd.clone();
                self.lcd_seq = s.lcd_seq;
            }
        }
        let mut keys = 0u32;
        let mut turns = Vec::new();

        egui::CentralPanel::default().show(ui, |ui| {
            egui::Frame::NONE.fill(egui::Color32::BLACK).inner_margin(6.0).show(ui, |ui| {
                if display_powered {
                    self.view.show(ui, &self.lcd);
                } else {
                    let dark = Nju6623 { on: false, ..self.lcd.clone() };
                    self.view.show(ui, &dark);
                }
            });
            ui.add_space(6.0);

            // control panel
            ui.horizontal(|ui| {
                ui.vertical(|ui| {
                    ui.horizontal(|ui| {
                        for (k, l) in [(0, "POWER"), (1, "AUDIO CONT"), (22, "DISP"), (20, "CLK"), (21, "SET")] {
                            if Self::key(ui, l, 86.0) {
                                keys |= 1 << k;
                            }
                        }
                    });
                    ui.horizontal(|ui| {
                        for k in 2..=7u32 {
                            if Self::key(ui, &format!("{}", k - 1), 52.0) {
                                keys |= 1 << k;
                            }
                        }
                        ui.add_space(8.0);
                        for (k, l) in [(13, "SEEK \u{25b2}"), (14, "SEEK \u{25bc}")] {
                            if Self::key(ui, l, 74.0) {
                                keys |= 1 << k;
                            }
                        }
                    });
                    ui.horizontal(|ui| {
                        for (k, l) in [(8, "FM"), (9, "AM"), (12, "CD"), (11, "MD/TAPE"), (10, "CD src"), (17, "AUTO-M"), (15, "SCAN"), (16, "TA")] {
                            if Self::key(ui, l, 62.0) {
                                keys |= 1 << k;
                            }
                        }
                    });
                    ui.horizontal(|ui| {
                        for (k, l) in [(18, "AF"), (19, "PTY"), (23, "key 23")] {
                            if Self::key(ui, l, 62.0) {
                                keys |= 1 << k;
                            }
                        }
                        ui.label(egui::RichText::new("A/C switches:").small());
                        for k in 24..32u32 {
                            if Self::key(ui, &format!("{k}"), 32.0) {
                                keys |= 1 << k;
                            }
                        }
                    });
                });
                ui.add_space(12.0);
                ui.vertical(|ui| {
                    Self::knob(ui, "VOLUME", &mut turns, KNOB_VOLUME);
                    Self::knob(ui, "TEXT / AUDIO CONT", &mut turns, KNOB_AUDIO);
                });
                ui.vertical(|ui| {
                    Self::knob(ui, "climate dial 1", &mut turns, KNOB_CLIMATE1);
                    Self::knob(ui, "climate dial 2", &mut turns, KNOB_CLIMATE2);
                });
            });

            // keyboard
            if !ctx.egui_wants_keyboard_input() {
                ui.input(|i| {
                    use egui::Key::*;
                    let held = [(P, 0), (Num1, 2), (Num2, 3), (Num3, 4), (Num4, 5), (Num5, 6), (Num6, 7), (F, 8), (A, 9),
                        (M, 11), (C, 12), (ArrowUp, 13), (ArrowDown, 14), (D, 22), (K, 20), (S, 21)];
                    for (key, bit) in held {
                        if i.key_down(key) {
                            keys |= 1 << bit;
                        }
                    }
                    if i.key_pressed(Plus) || i.key_pressed(Equals) {
                        turns.push((KNOB_VOLUME, 1));
                    }
                    if i.key_pressed(Minus) {
                        turns.push((KNOB_VOLUME, -1));
                    }
                    if i.key_pressed(CloseBracket) {
                        turns.push((KNOB_AUDIO, 1));
                    }
                    if i.key_pressed(OpenBracket) {
                        turns.push((KNOB_AUDIO, -1));
                    }
                });
            }

            ui.separator();
            let mut s = self.sh.lock().unwrap();
            for &(t0, t1, k) in &s.script {
                if (t0..t1).contains(&s.sim_us) {
                    keys |= 1 << k;
                }
            }
            s.keys = keys;
            let now_us = s.sim_us;
            if let Some(i) = s.power_script.iter().position(|&(t, _)| now_us >= t) {
                let (_, p) = s.power_script.remove(i);
                s.power = p;
            }
            if let Some((path, t)) = &self.shot {
                if s.sim_us >= *t && !self.shot_sent {
                    let (path, c2) = (path.clone(), ctx.clone());
                    ctx.request_screenshot(move |img| {
                        let rgba: Vec<u8> = img.pixels().iter().flat_map(|p| p.to_array()).collect();
                        let r = rx8lcd::save_rgba_png(img.width() as u32, img.height() as u32, rgba, std::path::Path::new(&path));
                        println!("screenshot {path}: {r:?}");
                        c2.send_viewport_cmd(egui::ViewportCommand::Close);
                        c2.request_repaint();
                    });
                    self.shot_sent = true;
                }
            }
            s.turns.extend(turns);
            ui.horizontal(|ui| {
                if ui.button("Restart").clicked() {
                    s.restart = true;
                }
                ui.label("key:");
                for p in [Power::Off, Power::Acc, Power::Ign] {
                    if ui.selectable_label(s.power == p, egui::RichText::new(p.name()).strong()).clicked() {
                        s.power = p;
                    }
                }
                ui.separator();
                let mut md = s.md;
                if ui.checkbox(&mut md, "MD deck (applies on restart)").changed() {
                    s.md = md;
                }
                let mut rt = s.realtime;
                if ui.checkbox(&mut rt, "real time").changed() {
                    s.realtime = rt;
                }
                ui.checkbox(&mut self.follow_log, "follow log");
                let mut rds = s.variant == 4;
                if ui.checkbox(&mut rds, "RDS unit (variant 4, on restart)").changed() {
                    s.variant = if rds { 4 } else { 7 };
                }
                if ui.button("traffic news").clicked() {
                    s.ta_toggle = true;
                }
                let mut snd = SOUND.load(Ordering::Relaxed);
                if ui.checkbox(&mut snd, "sound").changed() {
                    SOUND.store(snd, Ordering::Relaxed);
                }
            });
            ui.horizontal(|ui| {
                ui.label(
                    egui::RichText::new(format!(
                        "sim {}   {:.1}x   text \"{}\"   {}",
                        stamp(s.sim_us * MHZ),
                        s.speed,
                        self.lcd.text(),
                        s.tuned
                    ))
                    .monospace(),
                );
                if let Some(st) = &s.stopped {
                    ui.colored_label(egui::Color32::RED, st);
                }
            });
            egui::ScrollArea::vertical().stick_to_bottom(self.follow_log).auto_shrink([false, false]).show(ui, |ui| {
                for l in &s.log {
                    ui.label(egui::RichText::new(l).monospace().small());
                }
            });
        });
        ctx.request_repaint_after(Duration::from_millis(30));
    }
}

/// The `radiosim-gui` window. `default_image` is the firmware image used
/// when none is given on the command line.
pub fn main(default_image: &str) {
    let mut image = default_image.to_string();
    let (mut md, mut realtime) = (true, true);
    let mut script = Vec::new();
    let mut power_script = Vec::new();
    let mut pokes = Vec::new();
    let mut shot = None;
    let mut variant = 7u8;
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        match a.as_str() {
            "--press" => {
                let v = args.next().expect("--press KEY@T[:HOLD]");
                let (k, rest) = v.split_once('@').expect("--press KEY@T[:HOLD]");
                let (t, h) = rest.split_once(':').unwrap_or((rest, "0.2"));
                let (t, h): (f64, f64) = (t.parse().expect("time"), h.parse().expect("hold"));
                script.push(((t * 1e6) as u64, ((t + h) * 1e6) as u64, k.parse().expect("key")));
            }
            "--power" => {
                let v = args.next().expect("--power off|acc|ign@T");
                let (p, t) = v.split_once('@').expect("--power off|acc|ign@T");
                power_script.push(((t.parse::<f64>().expect("time") * 1e6) as u64, Power::parse(p).expect("off|acc|ign")));
            }
            "--poke" => {
                let v = args.next().expect("--poke HEX=VAL@T");
                let (av, t) = v.split_once('@').expect("--poke HEX=VAL@T");
                let (a, val) = av.split_once('=').expect("--poke HEX=VAL@T");
                let num = |x: &str| match x.strip_prefix("0x") { Some(h) => u8::from_str_radix(h, 16), None => x.parse() };
                pokes.push(((t.parse::<f64>().expect("time") * 1e6) as u64, usize::from_str_radix(a, 16).expect("hex address"), num(val).expect("value 0-255 or 0xHH")));
            }
            "--screenshot" => {
                let v = args.next().expect("--screenshot OUT.png@T");
                let (p, t) = v.rsplit_once('@').expect("--screenshot OUT.png@T");
                shot = Some((p.to_string(), (t.parse::<f64>().expect("time") * 1e6) as u64));
            }
            "--variant" => variant = args.next().and_then(|v| v.parse().ok()).filter(|v| *v < 8).expect("--variant 0-7"),
            "--no-md" => md = false,
            "--mute" => SOUND.store(false, Ordering::Relaxed),
            "--fast" => realtime = false,
            "-h" | "--help" => {
                println!("usage: radiosim-gui [IMAGE] [--no-md] [--fast] [--mute] [--variant N] [--press KEY@T[:HOLD]] [--power off|acc|ign@T] [--poke HEX=VAL@T] [--screenshot OUT.png@T]");
                return;
            }
            _ => image = a,
        }
    }
    let rom = std::fs::read(&image).unwrap_or_else(|e| {
        eprintln!("radiosim-gui: {image}: {e}");
        std::process::exit(2)
    });
    let sh = Arc::new(Mutex::new(Shared { md, realtime, script, power_script, pokes, variant, ..Default::default() }));
    if let Err(e) = start_audio() {
        eprintln!("radiosim-gui: no beeper sound ({e})");
    }
    let opts = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default().with_title("RX-8 radio simulator").with_inner_size([1200.0, 640.0]),
        ..Default::default()
    };
    eframe::run_native(
        "radiosim-gui",
        opts,
        Box::new(move |cc| {
            let ctx = cc.egui_ctx.clone();
            let sh2 = sh.clone();
            std::thread::spawn(move || run_sim(rom, sh2, ctx));
            Ok(Box::new(App { sh, view: LcdView::default(), lcd: Nju6623::default(), lcd_seq: u64::MAX, follow_log: true, shot, shot_sent: false }))
        }),
    )
    .unwrap_or_else(|e| {
        eprintln!("radiosim-gui: {e}");
        std::process::exit(1)
    });
}
