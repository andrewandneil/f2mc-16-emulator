//! rx8lcd: shows what the radio is drawing on the RX-8's centre information
//! display, from the bytes the relay Nano sniffs off the display link
//! (firmware/nano-acc-relay, `LCD| C80 D20 ...` lines with LCDRAW 1).
//!
//! ```text
//! rx8lcd                         live, Nano on /dev/ttyUSB0
//! rx8lcd --port /dev/ttyUSB1
//! rx8lcd --replay sim.log        play a saved log (also radiosim output)
//! rx8lcd --replay LOG --png out.png    render the final state, no window
//! ```
//!
//! While live it also keeps, so others can follow without the port:
//! ```text
//! logs/lcd-live.log   every screen change ("SCREEN" lines) plus the Nano's
//!                     other lines, timestamped
//! logs/lcd-live.png   the current screen, refreshed at most once a second
//! ```
//! Turn this off with --no-share. The text box sends a line to the Nano
//! (e.g. ON, OFF, STATUS, LCDRAW 0).

use eframe::egui;
use crate::{save_png, view::LcdView, Nju6623};
use std::io::{BufRead, BufReader, Read, Write};
use std::path::PathBuf;
use std::sync::mpsc::{channel, Receiver, Sender};
use std::time::{Duration, Instant};

/// The radio refreshes about 5 times a second; this long without data = off.
const OFF_AFTER: Duration = Duration::from_millis(1000);

struct Opts {
    port: String,
    replay: Option<String>,
    speed: f64,
    png: Option<String>,
    share: bool,
}

fn parse() -> Opts {
    let mut o = Opts { port: "/dev/ttyUSB0".into(), replay: None, speed: 1.0, png: None, share: true };
    let mut a = std::env::args().skip(1);
    while let Some(x) = a.next() {
        let mut v = || a.next().unwrap_or_else(|| die(&format!("{x} needs a value")));
        match x.as_str() {
            "--port" => o.port = v(),
            "--replay" => o.replay = Some(v()),
            "--speed" => o.speed = v().parse().unwrap_or_else(|_| die("--speed")),
            "--png" => o.png = Some(v()),
            "--no-share" => o.share = false,
            "-h" | "--help" => {
                println!("usage: rx8lcd [--port DEV] [--replay LOG [--speed X] [--png OUT]] [--no-share]");
                std::process::exit(0);
            }
            _ => die(&format!("unknown argument {x}")),
        }
    }
    o
}

fn die(m: &str) -> ! {
    eprintln!("rx8lcd: {m}");
    std::process::exit(2)
}

fn clock() -> String {
    // local time of day, HH:MM:SS, without pulling in a time crate
    let out = std::process::Command::new("date").arg("+%H:%M:%S").output();
    out.ok().map(|o| String::from_utf8_lossy(&o.stdout).trim().to_string()).unwrap_or_default()
}


enum Msg {
    Line(String),
    Status(String),
}

fn start_replay(path: String, speed: f64, tx: Sender<Msg>, ctx: egui::Context) {
    std::thread::spawn(move || {
        let f = match std::fs::File::open(&path) {
            Ok(f) => f,
            Err(e) => return drop(tx.send(Msg::Status(format!("{path}: {e}")))),
        };
        let mut last: Option<u64> = None;
        for l in BufReader::new(f).lines().map_while(Result::ok) {
            // timestamps "HH:MM:SS" (Nano logs) or "HH:MM:SS mmm" (radiosim)
            let b = l.as_bytes();
            if b.len() >= 9 && b[2] == b':' && b[5] == b':' {
                let num = |s: &str| s.parse::<u64>().ok();
                if let (Some(h), Some(m), Some(s)) = (num(&l[0..2]), num(&l[3..5]), num(&l[6..8])) {
                    let ms = if b.len() >= 12 { num(&l[9..12]).unwrap_or(0) } else { 0 };
                    let t = ((h * 60 + m) * 60 + s) * 1000 + ms;
                    if let Some(p) = last {
                        if t > p {
                            std::thread::sleep(Duration::from_secs_f64((t - p) as f64 / 1000.0 / speed));
                        }
                    }
                    last = Some(t);
                }
            }
            if tx.send(Msg::Line(l)).is_err() {
                return;
            }
            ctx.request_repaint();
        }
        let _ = tx.send(Msg::Status("replay finished".into()));
        ctx.request_repaint();
    });
}

fn start_serial(port: String, tx: Sender<Msg>, ctx: egui::Context) -> Option<Sender<String>> {
    let (cmd_tx, cmd_rx) = channel::<String>();
    std::thread::spawn(move || {
        let mut sp = match serialport::new(&port, 115200).timeout(Duration::from_millis(200)).open() {
            Ok(p) => p,
            Err(e) => return drop(tx.send(Msg::Status(format!("{port}: {e}")))),
        };
        let _ = tx.send(Msg::Status(format!("{port} open; waiting for the Nano to reset")));
        ctx.request_repaint();
        std::thread::sleep(Duration::from_millis(2500)); // the Nano resets when the port opens
        let _ = sp.write_all(b"LCDRAW 1\n");
        let mut buf = Vec::new();
        let mut chunk = [0u8; 4096];
        loop {
            while let Ok(c) = cmd_rx.try_recv() {
                let _ = sp.write_all(format!("{}\n", c.trim()).as_bytes());
            }
            match sp.read(&mut chunk) {
                Ok(n) => buf.extend_from_slice(&chunk[..n]),
                Err(e) if e.kind() == std::io::ErrorKind::TimedOut => {}
                Err(e) => {
                    let _ = tx.send(Msg::Status(format!("{port}: {e}")));
                    ctx.request_repaint();
                    return;
                }
            }
            while let Some(i) = buf.iter().position(|&c| c == b'\n') {
                let line: Vec<u8> = buf.drain(..=i).collect();
                let s = String::from_utf8_lossy(&line).trim_end().to_string();
                if tx.send(Msg::Line(s)).is_err() {
                    return;
                }
            }
            ctx.request_repaint();
        }
    });
    Some(cmd_tx)
}

struct App {
    lcd: Nju6623,
    view: LcdView,
    rx: Receiver<Msg>,
    cmd: Option<Sender<String>>,
    cmd_text: String,
    status: String,
    last_rx: Option<Instant>,
    live: bool,
    share_log: Option<std::fs::File>,
    png_path: Option<PathBuf>,
    png_due: bool,
    png_at: Instant,
    last_screen: Option<Nju6623>,
}

impl App {
    fn share(&mut self, line: &str) {
        if let Some(f) = self.share_log.as_mut() {
            let _ = writeln!(f, "{} {}", clock(), line);
        }
    }

    fn screen_changed(&mut self) {
        if self.share_log.is_none() || self.last_screen.as_ref().is_some_and(|l| l.same_screen(&self.lcd)) {
            return;
        }
        self.last_screen = Some(self.lcd.clone());
        self.png_due = true;
        let l = if self.lcd.on {
            format!("SCREEN \"{}\" icons {}", self.lcd.text(), self.lcd.icon_hex())
        } else {
            "SCREEN off (command 08)".to_string()
        };
        self.share(&l);
    }
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        while let Ok(m) = self.rx.try_recv() {
            match m {
                Msg::Status(s) => self.status = s,
                Msg::Line(l) => {
                    if self.lcd.feed_line(&l) {
                        self.last_rx = Some(Instant::now());
                        self.screen_changed();
                        self.status = format!(
                            "text \"{}\"  icons {}  contrast {}",
                            self.lcd.text(),
                            self.lcd.icon_hex(),
                            self.lcd.contrast
                        );
                    } else if !l.trim().is_empty() {
                        self.share(l.trim());
                        self.status = l.trim().to_string();
                    }
                }
            }
        }
        // silence = the radio stopped driving the display
        if self.live && self.lcd.on && self.last_rx.is_some_and(|t| t.elapsed() > OFF_AFTER) {
            self.lcd.on = false;
            self.status = "display off (no data from the radio)".into();
            if self.share_log.is_some() {
                self.share("SCREEN off (no data)");
                self.last_screen = None;
                self.png_due = true;
            }
        }
        if self.png_due && self.png_at.elapsed() >= Duration::from_secs(1) {
            if let Some(p) = &self.png_path {
                let _ = save_png(&self.lcd, p, 2.0);
            }
            self.png_due = false;
            self.png_at = Instant::now();
        }

        egui::CentralPanel::default().frame(egui::Frame::NONE.fill(egui::Color32::BLACK)).show(ui, |ui| {
            self.view.show(ui, &self.lcd);
            ui.horizontal(|ui| {
                if let Some(cmd) = &self.cmd {
                    let r = ui.add(egui::TextEdit::singleline(&mut self.cmd_text).hint_text("Nano command").desired_width(140.0));
                    if r.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter)) && !self.cmd_text.trim().is_empty() {
                        let _ = cmd.send(self.cmd_text.clone());
                        self.cmd_text.clear();
                        r.request_focus();
                    }
                }
                ui.label(egui::RichText::new(&self.status).monospace().color(egui::Color32::LIGHT_GRAY));
            });
        });
        ctx.request_repaint_after(Duration::from_millis(250));
    }
}

/// The `rx8lcd` viewer. `logs` is where the shared log and PNG go.
pub fn main(logs: PathBuf) {
    let o = parse();
    if let Some(png) = &o.png {
        let path = o.replay.as_deref().unwrap_or_else(|| die("--png needs --replay"));
        let text = std::fs::read_to_string(path).unwrap_or_else(|e| die(&format!("{path}: {e}")));
        let mut lcd = Nju6623::default();
        for l in text.lines() {
            lcd.feed_line(l);
        }
        save_png(&lcd, std::path::Path::new(png), 1.0).unwrap_or_else(|e| die(&e));
        println!("{png}: \"{}\"", lcd.text());
        return;
    }

    let live = o.replay.is_none();
    let (share_log, png_path) = if live && o.share {
        let dir = logs.clone();
        let _ = std::fs::create_dir_all(&dir);
        let f = std::fs::OpenOptions::new().create(true).append(true).open(dir.join("lcd-live.log")).ok();
        (f, Some(dir.join("lcd-live.png")))
    } else {
        (None, None)
    };

    let opts = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default().with_title("RX-8 information display").with_inner_size([1200.0, 175.0]),
        ..Default::default()
    };
    eframe::run_native(
        "rx8lcd",
        opts,
        Box::new(move |cc| {
            let (tx, rx) = channel();
            let cmd = match &o.replay {
                Some(r) => {
                    start_replay(r.clone(), o.speed, tx, cc.egui_ctx.clone());
                    None
                }
                None => start_serial(o.port.clone(), tx, cc.egui_ctx.clone()),
            };
            let mut app = App {
                lcd: Nju6623::default(),
                view: LcdView::default(),
                rx,
                cmd,
                cmd_text: String::new(),
                status: String::new(),
                last_rx: None,
                live,
                share_log,
                png_path,
                png_due: false,
                png_at: Instant::now(),
                last_screen: None,
            };
            app.share("viewer started (rx8lcd)");
            Ok(Box::new(app))
        }),
    )
    .unwrap_or_else(|e| die(&e.to_string()));
}
