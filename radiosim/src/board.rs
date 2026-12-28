//! The RX-8 head unit's main board around its MB90F549G: the chip itself
//! is f2mc16_emulator's `Mcu`; this adds what is wired to it. Board
//! timings are in 16 MHz units (the firmware runs the PLL at x4), taken
//! from the emulated time, so they hold whatever the clock is.
//!
//! Outside the chip: the information display link (P70-P73, P56) is decoded
//! into display bytes; the tuner (its chip on the second I²C bus, station
//! detect, levels and RDS) follows a list of stations; everything else
//! reads back as idle (inputs high).

use crate::deck::Deck;
use crate::i2c;
use crate::rds;
use crate::lcdlog::LcdLog;
use f2mc16_emulator::Mcu;
use std::collections::BTreeMap;

pub use f2mc16_emulator::flash::Flash;

/// Board timings: machine cycles at the firmware's 16 MHz.
pub const MHZ: u64 = 16;

/// Something the simulated radio did that the front end may want to show.
#[derive(Debug, Clone)]
pub enum Event {
    /// Byte sent to the information display: (byte, RS, AC).
    Lcd(u8, bool, bool),
    UartTx(u8, u8),
    SioTx(u8),
    Note(String),
    /// The beeper tone on P83 (PPG unit 3, 0xFC92C1) changed: Hz (0 = off)
    /// and the high time's share of the period in tenths of a percent.
    Beep(u32, u32),
}

/// The audio control panel, seen from the radio's MCU:
///   P74 out  panel power/enable
///   P76 out  clock; the radio samples P77 just after each rising edge
///   P77 in   panel data, 8 bytes LSB first; bytes 0-4 carry odd parity in bit 7
///   P75 i/o  panel request line (high = "I have news"); the radio drives it
///            low as an acknowledge after byte 0 and sends its one reply byte
///            on it (LSB first, sampled by the panel on rising clock edges)
pub struct Panel {
    /// logical key mask: bit n set = the key that the firmware's table maps to bit n
    pub keys: u32,
    /// knob movement not yet sent, one per frame nibble that FC19E8 reads as
    /// a signed 4-bit delta: byte 5 high (0x0330, climate dial), byte 5 low
    /// (0x0331, climate dial), byte 6 high (0x032F, TEXT/AUDIO CONT knob),
    /// byte 6 low (0x032E, volume), byte 7 low (0x0332)
    pub knob: [i32; 5],
    pub byte0_bit0: bool,
    frame: [u8; 8],
    sent_keys: Option<u32>,
    edges: u32,
    reply: u8,
    pub last_reply: Option<u8>,
    last_edge: u64,
    clk: bool,
    pub frames: u64,
    pub debug: bool,
}

/// Key switch position.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Power {
    Off,
    Acc,
    Ign,
}

impl Default for Power {
    fn default() -> Self {
        Power::Acc
    }
}

impl Power {
    pub fn parse(s: &str) -> Option<Power> {
        match s.to_ascii_lowercase().as_str() {
            "off" | "lock" => Some(Power::Off),
            "acc" => Some(Power::Acc),
            "ign" | "on" => Some(Power::Ign),
            _ => None,
        }
    }
    pub fn name(self) -> &'static str {
        match self {
            Power::Off => "OFF",
            Power::Acc => "ACC",
            Power::Ign => "IGN",
        }
    }
}

pub struct Board {
    /// the MCU: memory, on-chip peripherals, flash
    pub mcu: Mcu,
    /// the firmware's panel key table (byte/bit -> key), FFCF7E in the
    /// 10.01; FFCFAE in the 9.55 (--key-table)
    pub key_table: u32,
    pub events: Vec<Event>,
    /// PPG unit 1 (the firmware's tick) borrows lost, by instruction address
    pub tick_lost_at: BTreeMap<u32, u64>,
    /// current beeper tone in Hz (0 = silent) and duty (per mille)
    pub tone: u32,
    pub tone_duty: u32,
    uart_seen: [usize; 2],
    beep_regs: u64,
    sio_seen: usize,
    lcd_scl: bool,
    lcd_cs: bool,
    lcd_shift: u8,
    lcd_bits: u8,
    pub panel: Panel,
    pub deck: Option<Deck>,
    /// stations the simulated tuner receives: FM in 10 kHz units (9810 =
    /// 98.10 MHz), MW in kHz (909)
    pub stations: Vec<u32>,
    /// per-station level on AN0/AN1, for stations not at level_on
    pub levels: BTreeMap<u32, u16>,
    /// what each FM station broadcasts over RDS, by frequency
    pub rds: BTreeMap<u32, rds::Station>,
    rds_enc: rds::Encoder,
    rds_at: u64,
    rds_clk_low: bool,
    /// the tuner chip's frequency (is_fm, value), from its PLL writes
    chip_freq: Option<(bool, u32)>,
    tuner_at: u64,
    pub power: Power,
    /// the climate control unit, present (powered) with IGN
    pub climate: crate::climate::Climate,
    pub level_on: u16,
    pub level_off: u16,
    pub i2c: i2c::Bus,
    /// second, polled I²C bus: P36 SCL, P37 SDA out, P35 SDA in
    pub i2c2: i2c::Bus,
    bus_high: bool,
    next_text_at: u64,
    /// PPG unit 1 borrows lost before the last tick, to attribute new ones
    tick_lost: u64,
    /// display text tracker for `messages` (f2emu and other generic hosts)
    log_lcd: LcdLog,
    beep_at: u64,
}

impl Board {
    pub fn new(rom: Vec<u8>) -> Board {
        assert_eq!(rom.len(), 0x40000, "expected a 256 KB MB90F549G image (FC0000-FFFFFF)");
        let mut mcu = Mcu::new(rom).with_flash();
        mcu.ram_size = 0x2000; // RAM 0100-20FF
        let mut b = Board {
            mcu,
            key_table: 0xFFCF7E,
            events: Vec::new(),
            tick_lost_at: BTreeMap::new(),
            tone: 0,
            tone_duty: 0,
            uart_seen: [0; 2],
            beep_regs: u64::MAX,
            sio_seen: 0,
            lcd_scl: true,
            lcd_cs: true,
            lcd_shift: 0,
            lcd_bits: 0,
            panel: Panel {
                keys: 0,
                knob: [0; 5],
                byte0_bit0: true,
                frame: [0; 8],
                sent_keys: None,
                edges: 0,
                reply: 0,
                last_reply: None,
                last_edge: 0,
                clk: false,
                frames: 0,
                debug: false,
            },
            deck: None,
            stations: vec![8810, 8990, 9130, 9350, 9580, 9760, 9810, 10000, 10250, 10510, 693, 909, 1089, 1215],
            levels: BTreeMap::new(),
            rds: default_rds(),
            rds_enc: rds::Encoder::default(),
            rds_at: 0,
            rds_clk_low: false,
            chip_freq: None,
            tuner_at: 0,
            power: Power::Acc,
            climate: crate::climate::Climate::new(),
            level_on: 820,
            level_off: 120,
            i2c: i2c::Bus::radio(),
            i2c2: i2c::Bus::tuner(),
            bus_high: true,
            next_text_at: 0,
            tick_lost: 0,
            log_lcd: LcdLog::new(),
            beep_at: 0,
        };
        b.mcu.pins[7] &= !0x20; // panel request line idle low
        b
    }

    /// Emulated time in 16 MHz cycles (the board's timing unit).
    pub fn now(&self) -> u64 {
        (self.mcu.time_ns() * MHZ as f64 / 1000.0) as u64
    }

    /// Plain RAM read with no side effects (for the front end).
    pub fn peek(&self, a: usize) -> u8 {
        self.mcu.peek(a)
    }
    pub fn poke(&mut self, a: usize, v: u8) {
        self.mcu.poke(a, v)
    }

    pub fn drive_pin(&mut self, port: usize, bit: u8, high: bool) {
        self.mcu.drive_pin(port, bit, high);
    }

    /// Bytes the MCU has sent since last time: events, and UART1 to the
    /// climate unit when it is powered.
    fn outputs(&mut self) {
        for n in 0..2 {
            while self.uart_seen[n] < self.mcu.uart_tx[n].len() {
                let v = self.mcu.uart_tx[n][self.uart_seen[n]];
                self.uart_seen[n] += 1;
                self.events.push(Event::UartTx(n as u8, v));
                if n == 1 && self.power == Power::Ign {
                    let back = self.climate.radio_byte(v);
                    self.mcu.uart_rx(1, &back);
                    for l in self.climate.log.drain(..) {
                        self.events.push(Event::Note(l));
                    }
                }
            }
        }
        while self.sio_seen < self.mcu.sio_tx.len() {
            self.events.push(Event::SioTx(self.mcu.sio_tx[self.sio_seen]));
            self.sio_seen += 1;
        }
        for l in self.mcu.notes.drain(..) {
            self.events.push(Event::Note(l));
        }
    }

    /// Port writes drive what is wired to the pins.
    fn port_written(&mut self, o: usize) {
        if o & 0x0F == 5 || o & 0x0F == 7 {
            self.lcd_lines();
        }
        if o & 0x0F == 7 {
            self.panel_lines();
        }
        if o & 0x0F == 2 {
            self.bus_update(false);
            self.i2c_update();
        }
        if o & 0x0F == 3 {
            self.i2c2_update();
        }
    }

    // ---- display link ---------------------------------------------------------------
    fn lcd_lines(&mut self) {
        let p7 = self.mcu.port(7);
        let p5 = self.mcu.port(5);
        let (scl, data, cs) = (p7 & 0x04 != 0, p7 & 0x08 != 0, p5 & 0x40 != 0);
        if cs != self.lcd_cs {
            self.lcd_bits = 0;
            self.lcd_cs = cs;
        }
        if scl && !self.lcd_scl {
            self.lcd_shift = (self.lcd_shift << 1) | data as u8;
            self.lcd_bits += 1;
            if self.lcd_bits == 8 {
                self.lcd_bits = 0;
                self.events.push(Event::Lcd(self.lcd_shift, p7 & 0x01 != 0, p7 & 0x02 != 0));
            }
        }
        self.lcd_scl = scl;
    }

    // ---- I²C: P24 SCL, P25 SDA (open drain) ----
    fn i2c_update(&mut self) {
        let (pdr, ddr) = (self.mcu.peek(0x02), self.mcu.peek(0x12));
        let scl = ddr & 0x10 == 0 || pdr & 0x10 != 0;
        let sda = ddr & 0x20 == 0 || pdr & 0x20 != 0;
        self.i2c.update(scl, sda);
        if self.i2c.pull { self.mcu.pins[2] &= !0x20 } else { self.mcu.pins[2] |= 0x20 }
        for l in self.i2c.log.drain(..) {
            self.events.push(Event::Note(l));
        }
    }

    fn i2c2_update(&mut self) {
        let (pdr, ddr) = (self.mcu.peek(0x03), self.mcu.peek(0x13));
        let scl = ddr & 0x40 == 0 || pdr & 0x40 != 0;
        let sda = ddr & 0x80 == 0 || pdr & 0x80 != 0;
        self.i2c2.update(scl, sda);
        let level = sda && !self.i2c2.pull;
        if level { self.mcu.pins[3] |= 0x20 } else { self.mcu.pins[3] &= !0x20 }
        if let Some(chip) = self.i2c2.tuner_chip() {
            if chip.retuned {
                chip.retuned = false;
                let f = chip.freq();
                if f != self.chip_freq {
                    self.chip_freq = f;
                    self.rds_enc.reset();
                    self.tuner_tick();
                }
            }
        }
        for l in self.i2c2.log.drain(..) {
            self.events.push(Event::Note(format!("bus2 {l}")));
        }
    }

    // ---- tuner ----
    /// The frequency the tuner is on, as (band, value): band 0 FM, 2 AM;
    /// FM in 10 kHz units, AM in kHz. From the tuner chip's PLL word once
    /// the firmware has written one (so AF checks, which jump the chip to
    /// another frequency for a moment, are seen); before that from the
    /// firmware's own variables (0x16D band, 0x13E4 FM divider, 0x16C AM
    /// channel).
    pub fn tuned(&self) -> (u8, u32) {
        if let Some((fm, f)) = self.chip_freq {
            return (if fm { 0 } else { 2 }, f);
        }
        let band = self.mcu.peek(0x16D);
        if band < 2 {
            let pll = u16::from_le_bytes([self.mcu.peek(0x13E4), self.mcu.peek(0x13E5)]) as u32;
            (0, (pll * 5).saturating_sub(1070))
        } else {
            (2, 396 + 9 * self.mcu.peek(0x16C) as u32)
        }
    }

    /// The station on the tuned frequency, if any.
    fn on_station(&self) -> Option<u32> {
        let (band, f) = self.tuned();
        self.stations.iter().copied().find(|&s| (band < 2 && s >= 8000 && s == f) || (band >= 2 && s < 2000 && s == f))
    }

    /// The RDS station being received, if the tuner is on one.
    pub fn rds_station(&self) -> Option<&rds::Station> {
        self.on_station().filter(|&f| f >= 8000).and_then(|f| self.rds.get(&f))
    }

    /// The networks a station's EON list names, one station each, with all
    /// the frequencies it is on (those on the air) as its AFs.
    fn eon_networks(&self, s: &rds::Station) -> Vec<rds::Station> {
        s.eon
            .iter()
            .filter_map(|&pi| {
                let mut fs = self.rds.iter().filter(|(f, o)| o.pi == pi && self.stations.contains(f));
                let (_, first) = fs.next()?;
                let mut o = first.clone();
                o.af = self.rds.iter().filter(|(f, o)| o.pi == pi && self.stations.contains(f)).map(|(f, _)| *f).collect();
                Some(o)
            })
            .collect()
    }

    /// Start or end a traffic announcement on every station of a network
    /// (all frequencies with this PI).
    pub fn set_ta(&mut self, pi: u16, on: bool) {
        for st in self.rds.values_mut().filter(|s| s.pi == pi) {
            st.ta = on;
        }
        self.events.push(Event::Note(format!("rds: TA {} on PI {pi:04X}", if on { "on" } else { "off" })));
    }

    /// Station detect (P46, active low) and the tuner chip's status bit,
    /// stereo (P44, FM only) and the level inputs AN0-AN2 follow whether
    /// the tuned frequency is in the station list.
    fn tuner_tick(&mut self) {
        if self.stations.is_empty() {
            return; // tuner model off: pins and levels as set by hand
        }
        let st = self.on_station();
        let on = st.is_some();
        let (band, _) = self.tuned();
        if let Some(chip) = self.i2c2.tuner_chip() {
            chip.found = on;
        }
        if on { self.mcu.pins[4] &= !0x40 } else { self.mcu.pins[4] |= 0x40 }
        // P44: stereo pilot detected (active low), sampled every 0.4 s by
        // 0xFF30C6; five low samples in a row light ST (0x096A bit 2)
        if on && band < 2 { self.mcu.pins[4] &= !0x10 } else { self.mcu.pins[4] |= 0x10 }
        // AN0/AN1 rise with signal strength; AN2 is the noise/multipath
        // reading, high on an empty channel (a high AN2 makes seek reject it)
        let strong = st.and_then(|f| self.levels.get(&f).copied()).unwrap_or(self.level_on);
        let weak = self.level_off;
        self.mcu.adc_in[0] = if on { strong } else { weak };
        self.mcu.adc_in[1] = if on { strong } else { weak };
        self.mcu.adc_in[2] = if on { weak } else { self.level_on };
    }

    /// The RDS demodulator: one bit every 1/1187.5 s, data on P31, clock on
    /// P92 (INT2 on the falling edge; the data holds until the next one).
    fn rds_tick(&mut self) {
        const BIT: u64 = 16_000_000 * 2 / 2375; // machine cycles per bit
        while self.now() >= self.rds_at {
            if self.rds_clk_low {
                self.drive_pin(9, 2, true);
                self.rds_clk_low = false;
                self.rds_at += BIT - BIT / 2;
            } else {
                let st = self.rds_station().cloned();
                let others = match (&st, self.rds_enc.group_start()) {
                    (Some(s), true) => self.eon_networks(s),
                    _ => vec![],
                };
                let bit = self.rds_enc.next_bit(st.as_ref(), &others);
                if bit { self.mcu.pins[3] |= 0x02 } else { self.mcu.pins[3] &= !0x02 }
                self.drive_pin(9, 2, false);
                self.rds_clk_low = true;
                self.rds_at += BIT / 2;
            }
        }
    }

    /// The key switch. The audio unit has only B+ (1B, always on here) and
    /// ACC (1R); there is no ignition terminal, so IGN is ACC as far as the
    /// radio itself goes. In the car IGN also powers the climate control,
    /// whose link (UART1) is not modelled yet.
    ///
    /// ACC reaches the MCU twice: P90 (INT0), which starts the power-down
    /// (0xFE8798), and P91 (INT1), presumably the switched supply, which the
    /// firmware waits to see fall before it enters timer mode (0xFDFF77).
    pub fn set_power(&mut self, p: Power) {
        self.power = p;
        // The panel reports the climate side as present in frame byte 0
        // bit 0 (low = present; the radio copies it to 0x03D6 bit 0 at
        // 0xFC7DFC and only relays the climate panel on UART1 while it is
        // low). The climate half of the panel runs from IG, so IGN clears it.
        let ign = p == Power::Ign;
        if self.panel.byte0_bit0 == ign {
            self.panel.byte0_bit0 = !ign;
            // force a fresh frame (the radio only reads one on request)
            self.panel.sent_keys = None;
            if self.mcu.port(7) & 0x10 != 0 {
                self.mcu.pins[7] |= 0x20;
            }
        }
        let on = p != Power::Off;
        self.drive_pin(9, 0, on);
        self.drive_pin(9, 1, on);
    }

    // ---- module bus (P20 drives it low through a transistor, P51 reads it) ----
    fn bus_update(&mut self, own: bool) {
        let radio_low = self.mcu.port(2) & 1 != 0 && self.mcu.peek(0x12) & 1 != 0;
        let deck_low = self.deck.as_ref().is_some_and(|d| d.low);
        let high = !(radio_low || deck_low);
        if high == self.bus_high {
            return;
        }
        self.bus_high = high;
        // P51 is INT4: the MCU sees the edge as ELVR selects
        self.mcu.drive_pin(5, 1, high);
        let now = self.now();
        if let Some(d) = self.deck.as_mut() {
            d.bus_edge(high, own, now);
        }
    }

    fn deck_tick(&mut self) {
        let now = self.now();
        let high = self.bus_high;
        let Some(d) = self.deck.as_mut() else { return };
        let change = d.tick(now, high);
        for l in d.log.drain(..) {
            self.events.push(Event::Note(l));
        }
        // titles: one byte per ~0.3 ms into the radio's SIO2 (external clock),
        // inverted, as the board's buffer does, whenever the port is armed
        let armed = self.mcu.peek(0x2D) >> 5 == 5 && self.mcu.peek(0x2D) & 0x0C == 0x04;
        if armed && now >= self.next_text_at {
            if let Some(front) = d.text_out.front_mut() {
                let b = front.remove(0);
                if front.is_empty() {
                    d.text_out.pop_front();
                }
                self.mcu.poke(0x2E, !b);
                self.mcu.poke(0x2D, (self.mcu.peek(0x2D) & !0x04) | 0x08); // !BUSY, SIR
                self.next_text_at = now + 300 * MHZ;
            }
        }
        if change.is_some() {
            self.bus_update(true);
        }
    }

    // ---- control panel ------------------------------------------------------------
    /// Panel table as the firmware picks it from the unit variant (13CB,
    /// the P16/P17/P55 straps): 7 -> 2, otherwise the variant (0-4).
    fn panel_type(&self) -> usize {
        // the unit-variant straps (bit 0 P16, bit 1 P17, bit 2 P55), which
        // the firmware copies to RAM (0x13CB in the 10.01, 0x13DB in the
        // 9.55): read from the pins, so any firmware version works
        let v = (self.mcu.pins[1] >> 6 & 1) | (self.mcu.pins[1] >> 7 & 1) << 1 | (self.mcu.pins[5] >> 5 & 1) << 2;
        match v {
            7 => 2,
            t => (t as usize).min(4),
        }
    }

    /// Set the unit-variant straps the firmware reads at power-up
    /// (0x13CB: bit 0 P16, bit 1 P17, bit 2 P55). The default, all high,
    /// is 7; 4 is the RDS variant, whose panel has TA, AF and PTY keys.
    pub fn set_variant(&mut self, v: u8) {
        let set = |p: &mut u8, m: u8, on: bool| if on { *p |= m } else { *p &= !m };
        set(&mut self.mcu.pins[1], 0x40, v & 1 != 0);
        set(&mut self.mcu.pins[1], 0x80, v & 2 != 0);
        set(&mut self.mcu.pins[5], 0x20, v & 4 != 0);
    }

    /// Build the 8-byte frame for the current key mask, inverting the
    /// firmware's own byte/bit -> key table (key_table).
    fn panel_frame(&self) -> [u8; 8] {
        let base = (self.key_table - 0xFC0000) as usize + self.panel_type() * 0x50;
        let mut f = [0u8; 8];
        for byte in 0..5 {
            for bit in 0..8 {
                let i = base + (byte * 8 + bit) * 2;
                let sh = i16::from_le_bytes([self.mcu.rom[i], self.mcu.rom[i + 1]]);
                if sh == 0x63 {
                    continue;
                }
                let key = bit as i32 + sh as i32;
                // keys are active low: a released key sends 1
                if (0..32).contains(&key) && self.panel.keys >> key & 1 == 0 {
                    f[byte] |= 1 << bit;
                }
            }
        }
        if self.panel.byte0_bit0 {
            f[0] |= 1;
        }
        for b in f.iter_mut().take(5) {
            if b.count_ones() % 2 == 0 {
                *b ^= 0x80;
            }
        }
        let nib = |v: i32| (v.clamp(-7, 7) as u8) & 0xF;
        let k = &self.panel.knob;
        f[5] = nib(k[0]) << 4 | nib(k[1]);
        f[6] = nib(k[2]) << 4 | nib(k[3]);
        f[7] = nib(k[4]);
        f
    }

    fn panel_data_bit(&mut self) {
        let n = self.panel.edges as usize;
        let bit = if n < 64 { self.panel.frame[n / 8] >> (n % 8) & 1 } else { 1 };
        if bit != 0 { self.mcu.pins[7] |= 0x80 } else { self.mcu.pins[7] &= !0x80 }
    }

    fn panel_lines(&mut self) {
        let p7 = self.mcu.port(7);
        let powered = p7 & 0x10 != 0;
        let clk = p7 & 0x40 != 0;
        if !powered {
            self.panel.edges = 0;
            self.panel.clk = clk;
            self.mcu.pins[7] &= !0x20;
            self.mcu.pins[7] |= 0x80;
            return;
        }
        // a long quiet spell means the next clock starts a new frame
        if self.panel.edges != 0 && self.now() - self.panel.last_edge > 5_000 * MHZ {
            self.panel.edges = 0;
        }
        if self.panel.edges == 0 && !self.panel.clk {
            // between frames: keep the frame and first bit ready
            self.panel.frame = self.panel_frame();
            self.panel_data_bit();
        }
        if clk && !self.panel.clk {
            self.panel.last_edge = self.now();
            if self.panel.edges == 0 {
                self.panel.frame = self.panel_frame();
                self.panel.sent_keys = Some(self.panel.keys);
                // the knob movement in this frame has been delivered
                for k in self.panel.knob.iter_mut() {
                    *k -= (*k).clamp(-7, 7);
                }
                self.mcu.pins[7] &= !0x20; // request answered
                if self.panel.debug {
                    let hex: Vec<String> = self.panel.frame.iter().map(|b| format!("{:02X}", b)).collect();
                    self.events.push(Event::Note(format!("panel frame {}", hex.join(" "))));
                }
            }
            let n = self.panel.edges;
            if (64..72).contains(&n) {
                if p7 & 0x20 != 0 {
                    self.panel.reply |= 1 << (n - 64);
                } else {
                    self.panel.reply &= !(1 << (n - 64));
                }
            }
            self.panel.edges += 1;
            if self.panel.edges == 72 {
                self.panel.edges = 0;
                self.panel.frames += 1;
                if self.panel.knob.iter().any(|&k| k != 0) || self.panel.sent_keys != Some(self.panel.keys) {
                    self.mcu.pins[7] |= 0x20; // more to tell
                }
                if self.panel.last_reply != Some(self.panel.reply) {
                    self.panel.last_reply = Some(self.panel.reply);
                    self.events.push(Event::Note(format!("panel reply {:02X}", self.panel.reply)));
                }
            }
        }
        if !clk && self.panel.clk {
            // shift the next bit out on the falling edge
            self.panel_data_bit();
        }
        self.panel.clk = clk;
    }

    /// Turn a panel knob by `clicks` (see the `knob` field for the order).
    pub fn turn(&mut self, knob: usize, clicks: i32) {
        self.panel.knob[knob] += clicks;
        if self.mcu.port(7) & 0x10 != 0 {
            self.mcu.pins[7] |= 0x20;
        }
    }

    /// Change the keys held on the panel; raises the request line if needed.
    pub fn set_keys(&mut self, keys: u32) {
        self.panel.keys = keys;
        if self.panel.sent_keys != Some(keys) && self.mcu.port(7) & 0x10 != 0 {
            self.mcu.pins[7] |= 0x20;
        }
    }

    // ---- time -------------------------------------------------------------------------
    /// Board side of a step, after the MCU has ticked.
    fn board_tick(&mut self) {
        let lost = self.mcu.ppg_lost[1];
        if lost > self.tick_lost {
            *self.tick_lost_at.entry(self.mcu.cur_pc).or_insert(0) += lost - self.tick_lost;
            self.tick_lost = lost;
        }
        let now = self.now();
        if self.deck.is_some() {
            self.deck_tick();
        }
        if now >= self.rds_at {
            self.rds_tick();
        }
        if now >= self.tuner_at {
            self.tuner_at = now + 500 * MHZ;
            self.tuner_tick();
        }
        self.beeper();
        self.outputs();
    }

    /// The beeper: PPG unit 3 in 16-bit mode with its output on P83
    /// (pin PPG3). 0xFC92C1 loads the reloads from the beep table at
    /// 0xFFE7E4 and sets PEN and PE in both channels (0xA0A0).
    /// The low bytes of the reloads are the low time, the high bytes the
    /// high time (16-bit mode: channel 7's byte above channel 6's).
    fn beeper(&mut self) {
        let m = &self.mcu;
        let regs = [0x44, 0x45, 0x46, 0x390C, 0x390D, 0x390E, 0x390F, 0xA1]
            .iter()
            .fold(0u64, |k, &a| k << 8 | m.peek(a) as u64);
        if regs == self.beep_regs {
            return;
        }
        self.beep_regs = regs;
        let (tone, duty) = {
            let (c0, c1, clk) = (m.peek(0x44), m.peek(0x45), m.peek(0x46));
            if c1 & 0x80 != 0 && (c0 | c1) & 0x20 != 0 {
                let r = |i: usize| m.peek(0x390C + i) as u64;
                let hclk512 = (512.0 * m.machine_hz() / m.osc_hz).round() as u64;
                let div = match (clk >> 2) & 7 { 0 => 1, 1 => 2, 2 => 4, 3 => 8, 4 => 16, _ => hclk512 };
                let (lo, hi) = if (c1 >> 1) & 3 == 3 {
                    ((r(2) << 8 | r(0)) + 1, (r(3) << 8 | r(1)) + 1)
                } else {
                    (r(2) + 1, r(3) + 1)
                };
                let period = (lo + hi) * div;
                ((m.machine_hz() / period as f64).round() as u32, (hi * 1000 / (lo + hi)) as u32)
            } else {
                (0, 0)
            }
        };
        if tone != self.tone || duty != self.tone_duty {
            self.tone = tone;
            self.tone_duty = duty;
            self.events.push(Event::Beep(tone, duty));
        }
    }

    pub fn wake_request(&self) -> bool {
        self.mcu.wake_request()
    }
}

impl f2mc16_emulator::Board for Board {
    fn mcu(&self) -> &Mcu {
        &self.mcu
    }
    fn mcu_mut(&mut self) -> &mut Mcu {
        &mut self.mcu
    }

    /// Port data and direction writes drive what is wired to the pins.
    fn io_written(&mut self, a: u32, _v: u8) {
        if matches!(a, 0x00..=0x0A | 0x10..=0x1A) {
            self.port_written(a as usize);
        }
    }

    fn ticked(&mut self) {
        self.board_tick();
    }

    /// The display text, beeps and notes, for hosts that don't read
    /// `events` themselves (f2emu). UART and SIO bytes are left out: the
    /// host sees them in the MCU.
    fn messages(&mut self, out: &mut Vec<String>) {
        let now = self.now();
        for e in std::mem::take(&mut self.events) {
            match e {
                Event::Lcd(b, rs, ac) => self.log_lcd.byte(b, rs, ac, now),
                Event::Note(s) => out.push(s),
                Event::Beep(0, _) => out.push(format!("BEEP off ({} ms)", (now - self.beep_at) / (1000 * MHZ))),
                Event::Beep(hz, _) => {
                    self.beep_at = now;
                    out.push(format!("BEEP {} Hz", hz));
                }
                Event::UartTx(..) | Event::SioTx(_) => {}
            }
        }
        if let Some(t) = self.log_lcd.text_line(now, false) {
            out.push(t);
        }
    }
}


/// The stations the simulator broadcasts RDS on by default: two networks
/// on two frequencies each (so AF switching has somewhere to go), two
/// single stations (CLASSIC carries no traffic news but points to SIM
/// FM's over EON), and the rest of the list without RDS. The names and PI
/// codes are made up.
pub fn default_rds() -> BTreeMap<u32, rds::Station> {
    let mut m = BTreeMap::new();
    for (fs, spec) in [
        (&[8810u32, 9760][..], "C201:SIM FM:10:tp"),
        (&[8990, 9810], "C202:SIM NEWS:1:tp"),
        (&[9130], "C203:CLASSIC:14:eon=C201"),
        (&[9350], "C204:SPORTS:4"),
    ] {
        let mut st = rds::Station::parse(spec).unwrap();
        st.af = if fs.len() > 1 { fs.to_vec() } else { vec![] };
        for &f in fs {
            m.insert(f, st.clone());
        }
    }
    m
}
