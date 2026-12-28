//! A MiniDisc deck on the radio's one-wire module bus, ported from the bus
//! side of firmware/md-emulator/src/md_deck.cpp (address 7, no phone).
//!
//! Bus: idles high; whoever sends pulls it low. A bit is a low pulse:
//! ~0.5 ms = 0, ~1.7 ms = 1, ~3 ms per bit, nibbles MSB first, frames end with
//! a checksum nibble (XOR of the others, + 1). Sender addresses with the top
//! bit set mean "to the base unit" (MD -> radio frames start with F).

use std::collections::VecDeque;

const US: u64 = 16; // machine cycles per microsecond

pub fn checksum(n: &[u8]) -> u8 {
    (n.iter().fold(0u8, |a, &b| a ^ b) + 1) & 0xF
}

fn hex(n: &[u8]) -> String {
    n.iter().map(|v| format!("{:X}", v)).collect()
}

pub struct Deck {
    /// bus address: 7 MD (default), 3 CD player, 0 tape (--cd, --tape:
    /// the same model, which the radio's CD and tape drivers, written from
    /// the same source as the MD driver, talk to in the same frames), 5 the
    /// external six-disc CD changer (--xcd: its own frames, see on_frame_xcd)
    pub addr: u8,
    /// external changer: the disc playing (1-6)
    disc: u8,
    pub tracks: u8,
    track: u8,
    playing: bool,
    seek_state: u8,
    repeat: bool,
    shuffle: bool,
    scan: bool,
    disc_in: bool,
    /// play position: seconds at `pos_at`
    pos_s: u64,
    pos_at: u64,
    last_status_s: Option<u64>,
    last_status_at: u64,
    pub disc_title: String,
    pub track_titles: Vec<String>,

    // physical layer
    pub low: bool, // this deck is pulling the bus low
    rx_bits: Vec<u8>,
    fell_at: Option<u64>,
    rose_at: u64,
    tx_queue: VecDeque<Vec<u8>>, // frames waiting, with checksum
    tx_edges: VecDeque<(u64, bool)>,
    next_tx_at: u64,
    /// titles for the radio's serial port (SIO2): bytes, MSB first
    pub text_out: VecDeque<Vec<u8>>,
    pub log: Vec<String>,
}

impl Deck {
    pub fn new(tracks: u8) -> Deck {
        Deck {
            addr: 7,
            disc: 1,
            tracks,
            track: 1,
            playing: false,
            seek_state: 0,
            repeat: false,
            shuffle: false,
            scan: false,
            disc_in: true,
            pos_s: 0,
            pos_at: 0,
            last_status_s: None,
            last_status_at: 0,
            disc_title: "RADIOSIM".into(),
            track_titles: (1..=tracks).map(|i| format!("Track {}", i)).collect(),
            low: false,
            rx_bits: vec![],
            fell_at: None,
            rose_at: 0,
            tx_queue: VecDeque::new(),
            tx_edges: VecDeque::new(),
            next_tx_at: 0,
            text_out: VecDeque::new(),
            log: vec![],
        }
    }

    fn elapsed(&self, now: u64) -> u64 {
        if self.playing {
            self.pos_s + (now - self.pos_at) / (1_000_000 * US)
        } else {
            self.pos_s
        }
    }

    fn freeze(&mut self, now: u64) {
        self.pos_s = self.elapsed(now);
        self.pos_at = now;
    }

    fn send(&mut self, hexstr: &str) {
        let mut n: Vec<u8> = hexstr.chars().map(|c| c.to_digit(16).unwrap() as u8).collect();
        // replies are written for the MD (F = 8 | 7): the first nibble is
        // the sender's address with the top bit set
        n[0] = 8 | self.addr;
        n.push(checksum(&n));
        self.tx_queue.push_back(n);
    }

    fn send_status_at(&mut self, t: u64) {
        if self.addr == 5 {
            return self.send_xcd_status(t);
        }
        let state = if self.seek_state != 0 { self.seek_state } else if self.playing { 4 } else { 0 };
        let (mm, ss) = ((t / 60).min(99), t % 60);
        let s = format!(
            "F9{:X}{:02}01{:02}{:02}{:X}{:X}01",
            state,
            self.track,
            mm,
            ss,
            if self.repeat { 4 } else { 0 },
            (if self.shuffle { 2 } else { 0 }) | (if self.scan { 8 } else { 0 })
        );
        self.send(&s);
    }

    fn send_status(&mut self, now: u64) {
        let t = self.elapsed(now);
        self.send_status_at(t);
        self.last_status_s = Some(t);
        self.last_status_at = now;
    }

    fn send_hw_status(&mut self) {
        if self.addr == 0 {
            // tape: the third nibble's bit 2 says a cassette is in (u0_rx_hw)
            self.send(if self.playing { "FB914000001" } else { "FB91400000C" });
            return;
        }
        if !self.disc_in {
            self.send("FB91004000C");
        } else if self.playing {
            self.send("FB910000001");
        } else {
            self.send("FB91000000C");
        }
    }

    fn send_disc_info(&mut self) {
        let s = format!("FC101{:02}9959F", self.tracks);
        self.send(&s);
    }

    /// Title packet as the ESP32 sends it (title_port.cpp): F0|kind, length,
    /// text (at most 48 bytes), then a checksum making the byte sum zero.
    fn queue_text(&mut self, kind: u8, s: &str) {
        let text: Vec<u8> = s.bytes().filter(|c| (0x20..0x7F).contains(c)).take(48).collect();
        let mut b = vec![0xF0 | kind, text.len() as u8];
        b.extend(&text);
        let sum = b.iter().fold(0u8, |a, &x| a.wrapping_add(x));
        b.push(sum.wrapping_neg());
        self.text_out.push_back(b);
    }

    // ---- the external CD changer (address 5) ----------------------------
    // Frames as the 9.55 firmware's changer driver sends and reads them
    // (docs/protocol.md in mazda-radio-reverse-engineering). Replies start
    // with D (8 | 5). Six discs of `tracks` tracks each, all slots full.

    /// D9: state, track, disc, minutes, seconds (BCD), repeat 4, random 2 /
    /// scan 8, then two zero nibbles
    fn send_xcd_status(&mut self, t: u64) {
        let state = if self.seek_state != 0 { self.seek_state } else if self.playing { 4 } else { 0 };
        let (mm, ss) = ((t / 60).min(99), t % 60);
        let s = format!(
            "D9{:X}{:02}0{:X}{:02}{:02}{:X}{:X}00",
            state,
            self.track,
            self.disc,
            mm,
            ss,
            if self.repeat { 4 } else { 0 },
            (if self.shuffle { 2 } else { 0 }) | (if self.scan { 8 } else { 0 })
        );
        self.send(&s);
    }

    /// DB: 9 loaded (B loading), disc, track, detail 0, the play modes
    fn send_xcd_hw(&mut self, state: u8) {
        let s = format!(
            "DB{:X}{:X}{:02}0{:X}{:X}00",
            state,
            self.disc,
            self.track,
            if self.repeat { 4 } else { 0 },
            (if self.shuffle { 2 } else { 0 }) | (if self.scan { 8 } else { 0 })
        );
        self.send(&s);
    }

    /// DC: disc, two unread nibbles, last track, four unread, F = read
    fn send_xcd_info(&mut self) {
        let s = format!("DC{:X}01{:02}0000F", self.disc, self.tracks);
        self.send(&s);
    }

    fn on_frame_xcd(&mut self, body: &[u8], now: u64) {
        if body.len() == 2 && body[1] == 8 {
            self.send("D81");
            self.send_xcd_hw(9);
            return;
        }
        if body.len() == 2 && body[1] == 9 {
            self.send_xcd_hw(9);
            self.send("DD123456000000800"); // slots 1-6 full
            self.send_xcd_info();
            if self.playing {
                self.send_status(now);
            }
            return;
        }
        if body[1] != 1 || body.len() < 4 {
            return;
        }
        match body[2] {
            1 if body.len() >= 5 => {
                let cmd = body[3] << 4 | body[4];
                self.log.push(format!("xcd: playback command {:02X}", cmd));
                match cmd {
                    0x04 => self.seek_state = 6,
                    0x08 => self.seek_state = 7,
                    0x01 => {
                        self.seek_state = 0;
                        if !self.playing {
                            self.freeze(now);
                            self.playing = true;
                            self.log.push("xcd: play".into());
                        }
                    }
                    0x40 => {
                        self.seek_state = 0;
                        if self.playing {
                            self.freeze(now);
                            self.playing = false;
                            self.log.push("xcd: stop".into());
                        }
                    }
                    _ => {}
                }
                self.send_status(now);
            }
            3 if body.len() >= 6 => {
                let (d, t) = (body[3], body[4] * 10 + body[5]);
                if d == 0 {
                    if (1..=self.tracks).contains(&t) {
                        self.track = t;
                        self.log.push(format!("xcd: go to track {}", t));
                    }
                } else if (1..=6).contains(&d) {
                    self.disc = d;
                    self.track = 1;
                    self.log.push(format!("xcd: go to disc {}", d));
                    self.send_xcd_hw(0xB); // changing
                    self.send_xcd_hw(9); // loaded
                    self.send_xcd_info();
                }
                self.pos_s = 0;
                self.pos_at = now;
                self.send_status(now);
            }
            4 if body.len() >= 6 => {
                self.repeat = body[3] & 4 != 0;
                self.shuffle = body[4] & 2 != 0;
                self.scan = body[4] & 8 != 0;
                self.log.push(format!(
                    "xcd: modes repeat {} random {} scan {}",
                    self.repeat as u8, self.shuffle as u8, self.scan as u8
                ));
                self.send_status(now);
            }
            _ => {}
        }
    }

    fn on_frame(&mut self, n: &[u8], now: u64) {
        if n.len() < 3 || n[0] != self.addr {
            return;
        }
        if self.addr == 5 {
            return self.on_frame_xcd(&n[..n.len() - 1], now);
        }
        let body = &n[..n.len() - 1];
        if body.len() == 2 && body[1] == 8 {
            self.send("F81");
            self.send_hw_status();
            return;
        }
        if body.len() == 2 && body[1] == 9 {
            self.send_hw_status();
            self.send_disc_info();
            if self.playing && self.elapsed(now) == 0 {
                self.send_status_at(1);
            }
            self.send_status(now);
            return;
        }
        if body[1] != 1 || body.len() < 4 {
            return;
        }
        match body[2] {
            1 if body.len() >= 5 => {
                let cmd = body[3] << 4 | body[4];
                self.log.push(format!("deck: playback command {:02X}", cmd));
                if cmd == 0x04 || cmd == 0x08 {
                    self.seek_state = if cmd == 0x04 { 6 } else { 7 };
                } else if cmd & 0x01 != 0 {
                    self.seek_state = 0;
                    if !self.playing {
                        self.freeze(now);
                        self.playing = true;
                        self.log.push("deck: play".into());
                    }
                } else if cmd & 0x60 != 0 {
                    self.seek_state = 0;
                    if self.playing {
                        self.freeze(now);
                        self.playing = false;
                        self.log.push("deck: stop".into());
                    }
                }
                self.send_status(now);
                self.send_hw_status();
            }
            3 if body.len() >= 6 => {
                let t = body[4] * 10 + body[5];
                if (1..=self.tracks).contains(&t) {
                    self.track = t;
                    self.pos_s = 0;
                    self.pos_at = now;
                    self.log.push(format!("deck: go to track {}", t));
                }
                self.send_status(now);
            }
            4 if body.len() >= 6 => {
                self.repeat = body[3] & 4 != 0;
                self.shuffle = body[4] & 2 != 0;
                self.scan = body[4] & 8 != 0;
                self.send_status(now);
                match body[5] {
                    1 => {
                        let t = self.disc_title.clone();
                        self.log.push(format!("deck: disc title request -> {:?}", t));
                        self.queue_text(0, &t);
                    }
                    2 => {
                        let t = self.track_titles.get(self.track as usize - 1).cloned().unwrap_or_default();
                        self.log.push(format!("deck: track title request -> {:?}", t));
                        self.queue_text(1, &t);
                    }
                    _ => {}
                }
            }
            _ => {}
        }
    }

    /// Bus level changed (true = high). `own` = the change came from us.
    pub fn bus_edge(&mut self, high: bool, own: bool, now: u64) {
        if own || !self.tx_edges.is_empty() {
            return;
        }
        if !high {
            self.fell_at = Some(now);
        } else if let Some(f) = self.fell_at.take() {
            let low_us = (now - f) / US;
            self.rx_bits.push((low_us > 1100) as u8);
            self.rose_at = now;
        }
    }

    /// Advance time; returns Some(new pulling-low state) when it changes.
    pub fn tick(&mut self, now: u64, bus_high: bool) -> Option<bool> {
        // a radio frame ends after 5 ms of idle bus
        if !self.rx_bits.is_empty() && bus_high && self.fell_at.is_none() && now - self.rose_at > 5000 * US {
            let bits = std::mem::take(&mut self.rx_bits);
            let n: Vec<u8> = bits.chunks(4).filter(|c| c.len() == 4).map(|c| c.iter().fold(0, |a, &b| a << 1 | b)).collect();
            if !n.is_empty() {
                let ok = checksum(&n[..n.len() - 1]) == n[n.len() - 1];
                self.log.push(format!("bus> {}{}", hex(&n), if ok { "" } else { " (bad checksum)" }));
                if ok {
                    self.on_frame(&n, now);
                    self.next_tx_at = self.next_tx_at.max(now + 10_000 * US);
                }
            }
        }

        // status once a second while playing
        if self.playing && self.tx_queue.is_empty() && self.tx_edges.is_empty() {
            let t = self.elapsed(now);
            if Some(t) != self.last_status_s || now - self.last_status_at > 1_000_000 * US {
                self.send_status(now);
            }
        }

        // start the next frame when the bus is free
        if self.tx_edges.is_empty() && now >= self.next_tx_at && bus_high && self.rx_bits.is_empty() && self.fell_at.is_none() {
            if let Some(f) = self.tx_queue.pop_front() {
                self.log.push(format!("bus< {}", hex(&f)));
                let mut t = now;
                for nib in &f {
                    for i in (0..4).rev() {
                        let one = nib >> i & 1 != 0;
                        let (lo, hi) = if one { (1700, 1300) } else { (500, 2500) };
                        self.tx_edges.push_back((t, true));
                        self.tx_edges.push_back((t + lo * US, false));
                        t += (lo + hi) * US;
                    }
                }
                self.next_tx_at = t + 8_000 * US;
            }
        }
        let mut change = None;
        while let Some(&(t, low)) = self.tx_edges.front() {
            if t > now {
                break;
            }
            self.tx_edges.pop_front();
            self.low = low;
            change = Some(low);
        }
        change
    }
}
