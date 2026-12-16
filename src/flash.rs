//! The MB90F549G's 2 Mbit flash command interface, from the MB90540/545
//! hardware manual, chapter 24: the command sequences of table 24.5-1, the
//! hardware sequence flags (DQ7 data polling, DQ6 toggle, DQ3 sector erase
//! timer) and FMCS's RDY bit.
//!
//! - Commands are only seen while FMCS WE (bit 5) is set. Each cycle is a
//!   word write; the low byte, at the even address, is the command, and
//!   only the low 16 address bits are checked (FxAAAA, Fx5554).
//! - Program is a word at an even address and can only clear bits.
//! - Sector erase sets the sector to 0xFF after `erase_cycles`. Chip erase
//!   is not modelled: it is logged and ignored.
//! - FMCS bit 3 (reserved, "for testing"): the boot ROM sets it to read the
//!   bank-FF flash through bank FE while its own ROM covers bank FF. Here,
//!   with it set, bank-FE accesses go to bank FF.
//! - Auto-select reads 0x00 at offset 0, 0x3B (`device_code`) at 2 and 0x00
//!   (not protected) at 4, in any sector.
//!
//! Times are in the units of the `now` passed in; `Flash::new(n)` takes
//! units per microsecond.

pub const BASE: u32 = 0xFC0000;

/// The seven sectors: (name, first, last).
pub const SECTORS: [(&str, u32, u32); 7] = [
    ("SA0", 0xFC0000, 0xFCFFFF),
    ("SA1", 0xFD0000, 0xFDFFFF),
    ("SA2", 0xFE0000, 0xFEFFFF),
    ("SA3", 0xFF0000, 0xFF7FFF),
    ("SA4", 0xFF8000, 0xFF9FFF),
    ("SA5", 0xFFA000, 0xFFBFFF),
    ("SA6", 0xFFC000, 0xFFFFFF),
];

pub fn sector_of(a: u32) -> usize {
    SECTORS.iter().position(|s| a >= s.1 && a <= s.2).unwrap_or(0)
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum Busy {
    Program { addr: u32, last7: bool },
    Erase { sector: usize },
}

pub struct Flash {
    /// unlock cycle reached: 0 none, 1 after AA, 2 after 55, 3 after 80,
    /// 4 after 80 AA, 5 after 80 AA 55; 10 waiting for program data
    step: u8,
    prog_lo: Option<(u32, u8)>,
    autoselect: bool,
    busy: Option<(Busy, u64)>,
    toggle: bool,
    pub erase_cycles: u64,
    pub program_cycles: u64,
    pub device_code: u8,
    pub log: Vec<String>,
    /// count of programs and erases done, for the summary
    pub programs: u32,
    pub erases: u32,
}

impl Flash {
    pub fn new(mhz: u64) -> Flash {
        Flash {
            step: 0,
            prog_lo: None,
            autoselect: false,
            busy: None,
            toggle: false,
            erase_cycles: 500_000 * mhz, // 0.5 s
            program_cycles: 16 * mhz,    // 16 us
            device_code: 0x3B,
            log: vec![],
            programs: 0,
            erases: 0,
        }
    }

    /// Map a CPU address through FMCS bit 3 (bank FE -> FF).
    pub fn map(a: u32, fmcs: u8) -> u32 {
        if fmcs & 0x08 != 0 && a >> 16 == 0xFE {
            a | 0x010000
        } else {
            a
        }
    }

    fn finish(&mut self, rom: &mut [u8], now: u64) {
        if let Some((b, until)) = self.busy {
            if now >= until {
                if let Busy::Erase { sector } = b {
                    let (_, s, e) = SECTORS[sector];
                    for x in &mut rom[(s - BASE) as usize..=(e - BASE) as usize] {
                        *x = 0xFF;
                    }
                    self.log.push(format!("flash: {} erased", SECTORS[sector].0));
                }
                self.busy = None;
            }
        }
    }

    pub fn ready(&mut self, rom: &mut [u8], now: u64) -> bool {
        self.finish(rom, now);
        self.busy.is_none()
    }

    /// A read from the flash area; None = plain array read.
    pub fn read(&mut self, rom: &mut [u8], a: u32, now: u64) -> Option<u8> {
        self.finish(rom, now);
        if let Some((b, _)) = self.busy {
            self.toggle = !self.toggle;
            let dq6 = if self.toggle { 0x40 } else { 0 };
            return Some(match b {
                Busy::Program { last7, .. } => (if last7 { 0 } else { 0x80 }) | dq6,
                Busy::Erase { .. } => dq6 | 0x08 | if self.toggle { 0x04 } else { 0 },
            });
        }
        if self.autoselect {
            return Some(match a & 0xFF {
                0x00 => 0x00,
                0x01 => 0x00,
                0x02 => self.device_code,
                0x03 => 0x00,
                0x04 => 0x00,
                _ => 0x00,
            });
        }
        None
    }

    pub fn write(&mut self, rom: &mut [u8], a: u32, v: u8, fmcs: u8, now: u64) {
        self.finish(rom, now);
        if fmcs & 0x20 == 0 {
            self.log.push(format!("flash: write {:06X} = {:02X} with FMCS WE clear, ignored", a, v));
            return;
        }
        // program data: the low byte at the even address, then the high byte
        if self.step == 10 {
            if a & 1 == 0 {
                self.prog_lo = Some((a, v));
            } else if let Some((pa, lo)) = self.prog_lo.take() {
                if pa + 1 != a {
                    self.log.push(format!("flash: program data split {:06X}/{:06X}, ignored", pa, a));
                } else if self.busy.is_some() {
                    self.log.push(format!("flash: program at {:06X} while busy, ignored", pa));
                } else {
                    let o = (pa - BASE) as usize;
                    let word = (hi_lo(v, lo), (rom[o + 1] as u16) << 8 | rom[o] as u16);
                    let new = word.0 & word.1;
                    if new != word.0 {
                        self.log.push(format!(
                            "flash: program {:06X} = {:04X} over {:04X}: bits can only be cleared, got {:04X}",
                            pa, word.0, word.1, new
                        ));
                    } else {
                        self.log.push(format!("flash: program {:06X} = {:04X}", pa, word.0));
                    }
                    rom[o] = new as u8;
                    rom[o + 1] = (new >> 8) as u8;
                    self.busy = Some((Busy::Program { addr: pa, last7: lo & 0x80 != 0 }, now + self.program_cycles));
                    self.programs += 1;
                }
                self.step = 0;
            }
            return;
        }
        if a & 1 == 1 {
            return; // the high byte of a command word: ignored
        }
        let lo = a & 0xFFFF;
        if v == 0xF0 {
            if self.autoselect {
                self.log.push("flash: read/reset (auto-select off)".into());
            }
            self.step = 0;
            self.autoselect = false;
            return;
        }
        if self.busy.is_some() {
            self.log.push(format!("flash: write {:06X} = {:02X} while busy, ignored", a, v));
            return;
        }
        self.step = match (self.step, lo, v) {
            (0, 0xAAAA, 0xAA) => 1,
            (1, 0x5554, 0x55) => 2,
            (2, 0xAAAA, 0x90) => {
                self.autoselect = true;
                self.log.push(format!("flash: auto-select (bank {:02X})", a >> 16));
                0
            }
            (2, 0xAAAA, 0xA0) => 10,
            (2, 0xAAAA, 0x80) => 3,
            (2, 0xAAAA, 0xF0) => 0,
            (3, 0xAAAA, 0xAA) => 4,
            (4, 0x5554, 0x55) => 5,
            (5, 0xAAAA, 0x10) => {
                self.log.push("flash: chip erase requested: not modelled, ignored".into());
                0
            }
            (5, _, 0x30) => {
                let s = sector_of(a);
                self.log.push(format!("flash: sector erase {} ({:06X})", SECTORS[s].0, a));
                self.busy = Some((Busy::Erase { sector: s }, now + self.erase_cycles));
                self.erases += 1;
                0
            }
            (st, _, _) => {
                self.log.push(format!("flash: unexpected write {:06X} = {:02X} at step {}, back to read", a, v, st));
                0
            }
        };
    }
}

fn hi_lo(hi: u8, lo: u8) -> u16 {
    (hi as u16) << 8 | lo as u16
}
