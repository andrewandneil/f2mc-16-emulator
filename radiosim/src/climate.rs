//! The climate control side of the car, as the radio sees it on UART1
//! (P43 SIN1 / P45 SOT1): the A/C amplifier, which takes the climate panel's
//! switches and dials from the radio and sends back what the information
//! display should show.
//!
//! From the 10.01 firmware ("The radio relays the
//! climate-control panel"):
//!
//! - While the panel reports the climate side present (frame byte 0 bit 0
//!   low, which needs IGN), the radio sends `04 sw1 sw2 dials ck` every
//!   37.5 ms (0xFC1364, check byte 0xFC179B; every byte after the header has
//!   bit 7 set). sw1/sw2 are the eight A/C switches (panel keys 24-31: key 24
//!   is sw2 0x20, keys 25-31 are sw1 0x04, 0x20, 0x08, 0x01, 0x10, 0x40,
//!   0x02). `dials` carries signed 3-bit deltas since the last packet: the
//!   fan dial in bits 4-6, the temperature dial in bits 0-2 (the radio's own
//!   dial test labels them FAN and TEMP).
//! - Two wires (radio out, radio in). If the radio hears a 5-byte `04`
//!   packet, it is in the workshop manual's climate diagnostic (A/C
//!   amplifier terminals 1P and 1R shorted, so the radio hears itself): it
//!   compares the packet with what it sent (0x030C-0x0310, 0xFC1609),
//!   blanks the climate icons (0xFD6AC0) and, on a match, sets the six
//!   0x03D7 bits: the climate switch indicators, which the manual says
//!   should all light. `loopback` models that test.
//! - The amplifier answers `H d1 d2 d3 d4 ck`: H = 0x0C | flags, data bytes
//!   with bit 7 set, all six summing to 0 mod 128 (0xFC165A). The radio
//!   decodes them at 0xFD65C2 into icon bytes 0x96-0x9D and the three
//!   temperature digits. Flags are active low (a 0 lights the icon):
//!     H   bit 0 AMB, bit 1 thermometer
//!     d1  bits 0-3 first digit, bit 4 decimal point, bit 5 degF, bit 6 degC
//!     d2  bits 0-3 second digit, bits 4-6 fan: n lights n+2 of the 8 fan
//!         segments (0xFFE946), 7 = none
//!     d3  bits 0-3 third digit, bit 4 ECO, bit 5 A/C, bit 6 AUTO
//!     d4  bits 0-2 airflow (0 face, 1 feet+demist, 2 face+feet, 3 feet,
//!         5 demist, 7 none and no seated figure), bits 3-4 intake (0 fresh,
//!         1 recirculate, 2 both, 3 neither), bits 5-6 two switch
//!         indicators with no display icon
//!   Digit codes: 0-9, 13 = minus, 14 = all segments, others blank.
//!   The panel's six switch indicators (0x03D7, sent to the panel after each
//!   frame; 0xFC182E) follow the reply: bit 4 AUTO (d3 bit 6), bit 5 A/C
//!   (d3 bit 5), bit 2 fresh and bit 1 recirculate (intake, via 0xFFD160),
//!   bit 3 (d4 bit 6) and bit 0 (d4 bit 5). Those last two are probably the
//!   demister switches; here d4 bit 6 lights in Demist, a guess.
//!
//! Which switch is which on the real panel is not known yet; `SWITCHES`
//! below is a guess, and so are the amplifier's reactions (it is a model of
//! a plausible automatic climate control, not of Mazda's).

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Mode {
    Face,
    BiLevel,
    Feet,
    FeetDemist,
    Demist,
}

impl Mode {
    fn code(self) -> u8 {
        match self {
            Mode::Face => 0,
            Mode::FeetDemist => 1,
            Mode::BiLevel => 2,
            Mode::Feet => 3,
            Mode::Demist => 5,
        }
    }
    fn next(self) -> Mode {
        match self {
            Mode::Face => Mode::BiLevel,
            Mode::BiLevel => Mode::Feet,
            Mode::Feet => Mode::FeetDemist,
            _ => Mode::Face,
        }
    }
}

/// Guessed meaning of each A/C switch, by panel key bit (24-31).
pub const SWITCHES: [(u32, &str); 8] = [
    (24, "AUTO"),
    (25, "A/C"),
    (26, "MODE"),
    (27, "REC/FRESH"),
    (28, "DEF"),
    (29, "ECO"),
    (30, "OFF"),
    (31, "AMB"),
];

/// (key bit, packet byte index 1 or 2, mask)
const SWITCH_BITS: [(u32, usize, u8); 8] =
    [(24, 2, 0x20), (25, 1, 0x04), (26, 1, 0x20), (27, 1, 0x08), (28, 1, 0x01), (29, 1, 0x10), (30, 1, 0x40), (31, 1, 0x02)];

pub struct Climate {
    pub on: bool,
    pub auto: bool,
    pub ac: bool,
    pub eco: bool,
    pub recirc: bool,
    pub mode: Mode,
    /// manual fan speed, 1-7
    pub fan: u8,
    /// set temperature, degrees C
    pub set_c: f32,
    /// outside temperature, degrees C
    pub ambient_c: f32,
    /// packets left showing the outside temperature
    amb_left: u32,
    /// raw status override (header flags, d1-d4), for experiments
    pub raw: Option<[u8; 5]>,
    /// 1P-1R shorted: the radio hears its own packets, no amplifier
    pub loopback: bool,
    last_sw: [u8; 2],
    rx: Vec<u8>,
    pub log: Vec<String>,
    pub verbose: bool,
}

fn sext3(v: u8) -> i32 {
    let v = (v & 7) as i32;
    if v >= 4 {
        v - 8
    } else {
        v
    }
}

impl Climate {
    pub fn new() -> Climate {
        Climate {
            on: true,
            auto: true,
            ac: true,
            eco: false,
            recirc: false,
            mode: Mode::Face,
            fan: 3,
            set_c: 22.0,
            ambient_c: 12.0,
            amb_left: 0,
            raw: None,
            loopback: false,
            last_sw: [0, 0],
            rx: vec![],
            log: vec![],
            verbose: false,
        }
    }

    /// Fan speed and airflow as the amplifier would run them.
    fn running(&self) -> (u8, Mode) {
        if !self.auto {
            return (self.fan, self.mode);
        }
        let d = (self.set_c - self.ambient_c).abs();
        let fan = (1.0 + d / 4.0).clamp(1.0, 7.0) as u8;
        let mode = if self.set_c > self.ambient_c + 4.0 {
            Mode::Feet
        } else if self.set_c + 4.0 < self.ambient_c {
            Mode::Face
        } else {
            Mode::BiLevel
        };
        (fan, mode)
    }

    /// The four status bytes and header flags.
    fn status(&self) -> [u8; 5] {
        if let Some(r) = self.raw {
            return r;
        }
        let showing_amb = self.amb_left > 0;
        let (fan, mode) = self.running();
        // digits: tens (blank if zero, minus if negative), units, tenths
        let t = if showing_amb { self.ambient_c } else { self.set_c };
        let tenths = (t.abs() * 10.0).round() as i32;
        let (tens, units, frac) = ((tenths / 100) % 10, (tenths / 10) % 10, tenths % 10);
        let d_tens: u8 = if t < 0.0 {
            13
        } else if tens == 0 {
            15
        } else {
            tens as u8
        };
        let blank = !self.on && !showing_amb;
        let (dg1, dg2, dg3) = if blank { (15, 15, 15) } else { (d_tens, units as u8, frac as u8) };
        let low = |on: bool, bit: u8| if on { 0 } else { bit };
        let hdr = if showing_amb { 0 } else { 3 };
        let d1 = dg1 | low(!blank, 0x10) | 0x20 | low(!blank, 0x40);
        let fan_field = if self.on { fan.clamp(1, 7) - 1 } else { 7 };
        let d2 = dg2 | fan_field << 4;
        let d3 = dg3 | low(self.on && self.eco, 0x10) | low(self.on && self.ac, 0x20) | low(self.on && self.auto, 0x40);
        let airflow = if self.on { mode.code() } else { 7 };
        let intake = if self.recirc { 1 } else { 0 };
        let def = if self.on && mode == Mode::Demist { 0 } else { 0x40 };
        let d4 = airflow | intake << 3 | 0x20 | def;
        [hdr, d1, d2, d3, d4]
    }

    /// The reply packet for the current status.
    pub fn reply(&self) -> Vec<u8> {
        let s = self.status();
        let mut p = vec![0x0C | (s[0] & 3)];
        for &d in &s[1..] {
            p.push(0x80 | (d & 0x7F));
        }
        let sum: u32 = p.iter().map(|&b| b as u32).sum();
        p.push(0x80 | ((128 - (sum % 128)) % 128) as u8);
        p
    }

    fn note(&mut self, s: String) {
        if self.verbose {
            self.log.push(s);
        }
    }

    /// Act on one packet from the radio: switches (on press) and dials.
    fn panel(&mut self, p: &[u8]) {
        let sw = [p[1] & 0x7F, p[2] & 0x7F];
        for &(key, byte, mask) in &SWITCH_BITS {
            let now = sw[byte - 1] & mask != 0;
            let was = self.last_sw[byte - 1] & mask != 0;
            if now && !was {
                self.switch(key);
            }
        }
        self.last_sw = sw;
        let (fan_d, temp_d) = (sext3(p[3] >> 4), sext3(p[3]));
        if fan_d != 0 {
            let (cur, _) = self.running();
            self.fan = (cur as i32 + fan_d).clamp(1, 7) as u8;
            self.auto = false;
            self.on = true;
            self.note(format!("ac: fan {}", self.fan));
        }
        if temp_d != 0 {
            self.set_c = (self.set_c + 0.5 * temp_d as f32).clamp(18.0, 32.0);
            self.note(format!("ac: set {:.1} C", self.set_c));
        }
        self.amb_left = self.amb_left.saturating_sub(1);
    }

    fn switch(&mut self, key: u32) {
        let name = SWITCHES.iter().find(|s| s.0 == key).map(|s| s.1).unwrap_or("?");
        match name {
            "AUTO" => {
                self.on = true;
                self.auto = true;
                self.ac = true;
            }
            "A/C" => self.ac = !self.ac,
            "MODE" => {
                let (_, m) = self.running();
                self.mode = m.next();
                self.auto = false;
                self.on = true;
            }
            "REC/FRESH" => self.recirc = !self.recirc,
            "DEF" => {
                self.mode = Mode::Demist;
                self.auto = false;
                self.on = true;
            }
            "ECO" => self.eco = !self.eco,
            "OFF" => self.on = false,
            "AMB" => self.amb_left = 133, // about 5 s of packets
            _ => {}
        }
        self.note(format!("ac: key {key} ({name}) -> {}", self.describe()));
    }

    pub fn describe(&self) -> String {
        let (fan, mode) = self.running();
        if !self.on {
            return "off".into();
        }
        format!(
            "{}{}{} fan {} {:?} {} set {:.1} C",
            if self.auto { "AUTO " } else { "" },
            if self.ac { "A/C " } else { "" },
            if self.eco { "ECO " } else { "" },
            fan,
            mode,
            if self.recirc { "recirc" } else { "fresh" },
            self.set_c
        )
    }

    /// A byte the radio sent. Returns what arrives at the radio's receiver:
    /// the amplifier's reply after a whole packet, or the byte itself in
    /// loopback.
    pub fn radio_byte(&mut self, b: u8) -> Vec<u8> {
        if self.loopback {
            return vec![b];
        }
        let mut out = vec![];
        if b & 0x80 == 0 {
            self.rx.clear();
        }
        self.rx.push(b);
        if self.rx.len() == 5 && self.rx[0] == 0x04 {
            let p = std::mem::take(&mut self.rx);
            self.panel(&p);
            out.extend(self.reply());
        }
        out
    }
}
