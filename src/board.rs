//! Boards: what is wired to the MCU's pins.
//!
//! A board owns its [`Mcu`] and adds the outside world through a few hooks:
//! I/O register writes (pins changing), time passing, and the external bus.
//! Every `Board` is a [`Bus`] for the CPU core, so `Emulator<MyBoard>` runs
//! it. [`Mcu`] itself is the empty board: nothing connected.
//!
//! ```no_run
//! use f2mc16_emulator::{Board, Emulator, Mcu};
//!
//! /// An LED on P00 that logs when it changes.
//! struct Led { mcu: Mcu, lit: bool, log: Vec<String> }
//!
//! impl Board for Led {
//!     fn mcu(&self) -> &Mcu { &self.mcu }
//!     fn mcu_mut(&mut self) -> &mut Mcu { &mut self.mcu }
//!     fn io_written(&mut self, addr: u32, _v: u8) {
//!         if addr == 0x00 || addr == 0x10 {
//!             let lit = self.mcu.port(0) & 1 != 0;
//!             if lit != self.lit {
//!                 self.lit = lit;
//!                 self.log.push(format!("LED {}", if lit { "on" } else { "off" }));
//!             }
//!         }
//!     }
//!     fn messages(&mut self, out: &mut Vec<String>) {
//!         out.append(&mut self.log);
//!     }
//! }
//!
//! let rom = std::fs::read("rom.bin").unwrap();
//! let mut emu = Emulator::new(Led { mcu: Mcu::new(rom), lit: false, log: vec![] });
//! emu.run_for(1.0);
//! ```

use crate::bus::Bus;
use crate::mb90540::Mcu;

pub trait Board {
    /// The MCU on the board.
    fn mcu(&self) -> &Mcu;
    fn mcu_mut(&mut self) -> &mut Mcu;

    /// The CPU wrote `v` to I/O register `addr` (bank 00, 0000-00FF), after
    /// the MCU has taken it: ports and other outputs may have changed.
    fn io_written(&mut self, _addr: u32, _v: u8) {}

    /// Called after every instruction, and every slice of a low-power mode,
    /// once the MCU's clock and peripherals have caught up (see
    /// [`Mcu::time_ns`]).
    fn ticked(&mut self) {}

    /// A read the MCU doesn't answer (the external bus): `Some` if a device
    /// on the board does.
    fn ext_read(&mut self, _addr: u32) -> Option<u8> {
        None
    }

    /// A write the MCU doesn't take: `true` if a device on the board does.
    fn ext_write(&mut self, _addr: u32, _v: u8) -> bool {
        false
    }

    /// Log lines since the last call, without time stamps. The default
    /// passes on the MCU's notes.
    fn messages(&mut self, out: &mut Vec<String>) {
        out.append(&mut self.mcu_mut().notes);
    }
}

impl Board for Mcu {
    fn mcu(&self) -> &Mcu {
        self
    }
    fn mcu_mut(&mut self) -> &mut Mcu {
        self
    }
}

impl<B: Board> Bus for B {
    fn r8(&mut self, a: u32) -> u8 {
        if let Some(v) = self.mcu_mut().read(a) {
            return v;
        }
        if let Some(v) = self.ext_read(a) {
            return v;
        }
        self.mcu_mut().unknown.insert(format!("read {:06X}", a));
        0xFF
    }

    fn w8(&mut self, a: u32, v: u8) {
        if self.mcu_mut().write(a, v) {
            if a < 0x100 {
                self.io_written(a, v);
            }
            return;
        }
        if !self.ext_write(a, v) {
            self.mcu_mut().unknown.insert(format!("write {:06X}", a));
        }
    }

    fn pending_irq(&self) -> Option<(u8, u8)> {
        self.mcu().irq()
    }

    fn irq_taken(&mut self, _vector: u8) {
        self.mcu_mut().sleeping = false;
    }
}
