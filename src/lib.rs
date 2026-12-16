//! An emulator for Fujitsu F2MC-16LX microcontrollers of the MB90540/545
//! series (MB90F549G, MB90549G, MB90F543, ...): the CPU core, the on-chip
//! peripherals and the flash command interface.
//!
//! ```no_run
//! use f2mc16_emulator::{Emulator, Mcu};
//! let rom = std::fs::read("rom.bin").unwrap();   // e.g. 256 KB at FC0000
//! let mut emu = Emulator::new(Mcu::new(rom));
//! emu.run_for(1.0);                              // one emulated second
//! print!("{}", String::from_utf8_lossy(&emu.cpu.bus.uart_tx[1]));
//! ```

pub mod bus;
pub mod cpu;
pub mod flash;
pub mod mb90540;

pub use bus::Bus;
pub use cpu::Cpu;
pub use mb90540::{Mcu, Region};

/// A CPU and its MCU, stepped together.
pub struct Emulator {
    pub cpu: Cpu<Mcu>,
}

impl Emulator {
    /// Reset: the CPU starts at the reset vector (FFFFDC).
    pub fn new(mcu: Mcu) -> Emulator {
        Emulator { cpu: Cpu::new(mcu) }
    }

    /// Start at `addr` instead of the reset vector (as external vector mode
    /// would, or to run a test program).
    pub fn set_pc(&mut self, addr: u32) {
        self.cpu.pcb = (addr >> 16) as u8;
        self.cpu.pc = addr as u16;
    }

    /// The address of the next instruction.
    pub fn pc(&self) -> u32 {
        (self.cpu.pcb as u32) << 16 | self.cpu.pc as u32
    }

    /// Run one instruction (or take one interrupt, or wait in a low-power
    /// mode). Returns the machine cycles used, 0 once the CPU has stopped
    /// on something it can't execute (see `cpu.fault`).
    pub fn step(&mut self) -> u32 {
        if self.cpu.fault.is_some() {
            return 0;
        }
        if self.cpu.bus.sleeping {
            if self.cpu.bus.wake_request() {
                self.cpu.bus.sleeping = false;
            } else {
                self.cpu.bus.tick(64);
                return 64;
            }
        }
        self.cpu.bus.cur_pc = self.pc();
        let c = self.cpu.step();
        self.cpu.bus.tick(c as u64);
        c
    }

    /// Run for `seconds` of emulated time, or until the CPU faults.
    pub fn run_for(&mut self, seconds: f64) {
        let end = self.cpu.bus.time_ns() + seconds * 1e9;
        while self.cpu.bus.time_ns() < end {
            if self.step() == 0 {
                break;
            }
        }
    }
}
