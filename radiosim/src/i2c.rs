//! The radio's bit-banged I²C bus (P24 = SCL, P25 = SDA, driven from the PPG
//! timer interrupt by 0xFC07B0 / 0xFC08D6) and the chips on it.
//!
//! The bus model is open drain: a line is low if the MCU drives it low or a
//! device pulls it low. Devices answer by address; anything unknown is not
//! acknowledged, as on a board where the chip is missing.

/// One device on the bus.
pub trait Device {
    /// 8-bit address with R/W = 0 (e.g. 0xA0).
    fn addr(&self) -> u8;
    /// Start of a write (after the address byte).
    fn write_start(&mut self) {}
    fn write(&mut self, b: u8) -> bool;
    fn read(&mut self) -> u8;
    fn stop(&mut self) {}
    fn as_eeprom(&mut self) -> Option<&mut Eeprom> {
        None
    }
    fn as_tuner(&mut self) -> Option<&mut TunerChip> {
        None
    }
}

/// 24C02-style EEPROM: 256 bytes, a word address, then sequential reads or
/// page writes (8 bytes, wrapping inside the page).
pub struct Eeprom {
    pub base: u8,
    pub mem: Vec<u8>,
    ptr: u8,
    got_ptr: bool,
    pub dirty: bool,
}

impl Eeprom {
    pub fn new(base: u8, mem: Vec<u8>) -> Eeprom {
        Eeprom { base, mem, ptr: 0, got_ptr: false, dirty: false }
    }
}

impl Device for Eeprom {
    fn addr(&self) -> u8 {
        self.base
    }
    fn write_start(&mut self) {
        self.got_ptr = false;
    }
    fn write(&mut self, b: u8) -> bool {
        if !self.got_ptr {
            self.ptr = b;
            self.got_ptr = true;
        } else {
            self.mem[self.ptr as usize] = b;
            self.dirty = true;
            self.ptr = (self.ptr & 0xF8) | (self.ptr.wrapping_add(1) & 7);
        }
        true
    }
    fn as_eeprom(&mut self) -> Option<&mut Eeprom> {
        Some(self)
    }
    fn read(&mut self) -> u8 {
        let v = self.mem[self.ptr as usize];
        self.ptr = self.ptr.wrapping_add(1);
        v
    }
}

/// A chip that accepts everything written to it (audio processor, tuner
/// control) and reads back a fixed byte.
pub struct Sink {
    pub base: u8,
    pub read_value: u8,
}

impl Device for Sink {
    fn addr(&self) -> u8 {
        self.base
    }
    fn write(&mut self, _b: u8) -> bool {
        true
    }
    fn read(&mut self) -> u8 {
        self.read_value
    }
}

/// The AM/FM tuner chip at B6, as the firmware's iic module drives it
/// (decomp src/iic/iic.c): a subaddress, then registers written in
/// sequence. 0x0D is the step/detect setting (0x3A starts station
/// detection, 0x38 stops it), 0x0E 0x21, 0x0F the control byte (0x6E FM,
/// 0x66 AM), 0x10/0x11 the PLL word. FM: (f + 10.7 MHz) / 50 kHz. AM:
/// f = |word * 0.9 kHz - 10.8 MHz| (the firmware tunes three MW channels
/// from below). A read gives one status byte; bit 0 is "station found",
/// which seek, AF checks and AF searches test along with P46.
pub struct TunerChip {
    pub regs: [u8; 0x20],
    ptr: u8,
    got_ptr: bool,
    /// a PLL word has been written since the last look
    pub retuned: bool,
    /// set by the board: a station is on the tuned frequency
    pub found: bool,
}

impl TunerChip {
    pub fn new() -> TunerChip {
        TunerChip { regs: [0; 0x20], ptr: 0, got_ptr: false, retuned: false, found: false }
    }

    /// The tuned frequency as (is_fm, value): FM in 10 kHz units, AM in
    /// kHz; None before the first PLL write.
    pub fn freq(&self) -> Option<(bool, u32)> {
        let word = u16::from_le_bytes([self.regs[0x10], self.regs[0x11]]) as i64;
        if word == 0 {
            return None;
        }
        if self.regs[0x0F] & 0x08 != 0 {
            Some((true, (word * 5 - 1070).max(0) as u32))
        } else {
            Some((false, (word * 9 / 10 - 10800).unsigned_abs() as u32))
        }
    }
}

impl Device for TunerChip {
    fn addr(&self) -> u8 {
        0xB6
    }
    fn write_start(&mut self) {
        self.got_ptr = false;
    }
    fn write(&mut self, b: u8) -> bool {
        if !self.got_ptr {
            self.ptr = b;
            self.got_ptr = true;
        } else {
            if (self.ptr as usize) < self.regs.len() {
                self.regs[self.ptr as usize] = b;
                if self.ptr == 0x10 || self.ptr == 0x11 || self.ptr == 0x0F {
                    self.retuned = true;
                }
            }
            self.ptr = self.ptr.wrapping_add(1);
        }
        true
    }
    fn read(&mut self) -> u8 {
        0xFE | self.found as u8
    }
    fn as_tuner(&mut self) -> Option<&mut TunerChip> {
        Some(self)
    }
}

#[derive(PartialEq, Clone, Copy)]
enum St {
    Idle,
    Addr,
    Write,
    Read,
    Ignore,
}

pub struct Bus {
    pub devices: Vec<Box<dyn Device + Send>>,
    scl: bool,
    sda: bool,
    st: St,
    shift: u8,
    bits: u8,
    cur: Option<usize>,
    /// a device is pulling SDA low
    pub pull: bool,
    ack_phase: bool,
    rd_byte: u8,
    /// transaction being logged: address byte, data bytes, NACKed
    tx: Vec<u8>,
    nack: bool,
    pub log: Vec<String>,
    pub verbose: bool,
}

impl Bus {
    /// The radio's own bus: the settings EEPROM (IC602, 24C02 at A2) and the
    /// TDA7437N audio processor (IC401, 8A).
    pub fn radio() -> Bus {
        let mut b = Bus::new();
        b.devices.push(Box::new(Eeprom::new(0xA2, vec![0xFF; 256])));
        b.devices.push(Box::new(Sink { base: 0x8A, read_value: 0xFF }));
        b
    }

    /// The tuner's bus: the AM/FM tuner chip at B6 (TunerChip), a second
    /// chip at 32 (registers 0x20-0x27, set with the band; written only),
    /// and the tuner can's alignment EEPROM at A0 (read once, 40 bytes;
    /// contents unknown, so blank).
    pub fn tuner() -> Bus {
        let mut b = Bus::new();
        b.devices.push(Box::new(Eeprom::new(0xA0, vec![0xFF; 256])));
        b.devices.push(Box::new(TunerChip::new()));
        b.devices.push(Box::new(Sink { base: 0x32, read_value: 0xFF }));
        b
    }

    pub fn eeprom(&mut self) -> Option<&mut Eeprom> {
        self.devices.iter_mut().find_map(|d| d.as_eeprom())
    }

    pub fn tuner_chip(&mut self) -> Option<&mut TunerChip> {
        self.devices.iter_mut().find_map(|d| d.as_tuner())
    }

    pub fn new() -> Bus {
        Bus {
            devices: vec![],
            scl: true,
            sda: true,
            st: St::Idle,
            shift: 0,
            bits: 0,
            cur: None,
            pull: false,
            ack_phase: false,
            rd_byte: 0xFF,
            tx: vec![],
            nack: false,
            log: vec![],
            verbose: false,
        }
    }

    fn flush_tx(&mut self) {
        if self.verbose && !self.tx.is_empty() {
            let a = self.tx[0];
            let data: Vec<String> = self.tx[1..].iter().map(|b| format!("{:02X}", b)).collect();
            self.log.push(format!(
                "i2c {} {:02X}{} {}",
                if a & 1 != 0 { "rd" } else { "wr" },
                a & 0xFE,
                if self.nack { " (no ack)" } else { "" },
                data.join(" ")
            ));
        }
        self.tx.clear();
        self.nack = false;
    }

    /// Line levels as the MCU leaves them (true = released/high).
    pub fn update(&mut self, scl: bool, sda_mcu: bool) {
        let sda = sda_mcu && !self.pull;
        if scl && self.scl && sda != self.sda {
            if !sda {
                // start (or repeated start)
                self.flush_tx();
                self.st = St::Addr;
                self.bits = 0;
                self.shift = 0;
                self.pull = false;
                self.ack_phase = false;
            } else {
                // stop
                if let Some(i) = self.cur {
                    self.devices[i].stop();
                }
                self.flush_tx();
                self.st = St::Idle;
                self.cur = None;
                self.pull = false;
            }
        } else if scl && !self.scl {
            // rising clock: sample
            if !self.ack_phase && matches!(self.st, St::Addr | St::Write | St::Ignore) {
                self.shift = self.shift << 1 | sda as u8;
                self.bits += 1;
            } else if self.ack_phase && self.st == St::Read {
                // master's ack: low = more, high = done
                if sda {
                    self.st = St::Ignore;
                }
            }
        } else if !scl && self.scl {
            // falling clock: change what we drive
            self.falling();
        }
        self.scl = scl;
        self.sda = sda_mcu && !self.pull;
    }

    fn falling(&mut self) {
        if self.ack_phase {
            self.ack_phase = false;
            self.pull = false;
            self.bits = 0;
            self.shift = 0;
            if self.st == St::Read {
                let i = self.cur.unwrap();
                self.rd_byte = self.devices[i].read();
                self.tx.push(self.rd_byte);
                self.pull = self.rd_byte & 0x80 == 0;
                self.bits = 1;
            }
            return;
        }
        match self.st {
            St::Addr | St::Write if self.bits == 8 => {
                let b = self.shift;
                self.tx.push(b);
                let ack = if self.st == St::Addr {
                    self.cur = self.devices.iter().position(|d| d.addr() == b & 0xFE);
                    match self.cur {
                        Some(i) if b & 1 == 0 => {
                            self.devices[i].write_start();
                            self.st = St::Write;
                            true
                        }
                        Some(_) => {
                            self.st = St::Read;
                            true
                        }
                        None => {
                            self.st = St::Ignore;
                            false
                        }
                    }
                } else {
                    let i = self.cur.unwrap();
                    self.devices[i].write(b)
                };
                if !ack {
                    self.nack = true;
                }
                self.pull = ack;
                self.ack_phase = true;
            }
            St::Read => {
                if self.bits < 8 {
                    self.pull = self.rd_byte >> (7 - self.bits) & 1 == 0;
                    self.bits += 1;
                } else {
                    // 8 bits out: release for the master's ack
                    self.pull = false;
                    self.ack_phase = true;
                }
            }
            St::Ignore if self.bits == 8 => {
                self.bits = 0;
                self.shift = 0;
                self.pull = false;
            }
            _ => {}
        }
    }
}
