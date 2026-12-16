//! An emulator for Fujitsu F2MC-16LX microcontrollers of the MB90540/545
//! series (MB90F549G, MB90549G, MB90F543, ...): the CPU core, the on-chip
//! peripherals and the flash command interface, and a [`Board`] trait for
//! modelling what is wired to the pins.
//!
//! ```no_run
//! use f2mc16_emulator::{Emulator, Mcu};
//! let rom = std::fs::read("rom.bin").unwrap();   // e.g. 256 KB at FC0000
//! let mut emu = Emulator::new(Mcu::new(rom));
//! emu.run_for(1.0);                              // one emulated second
//! print!("{}", String::from_utf8_lossy(&emu.mcu().uart_tx[1]));
//! ```

pub mod board;
pub mod bus;
pub mod cpu;
pub mod flash;
pub mod mb90540;

pub use board::Board;
pub use bus::Bus;
pub use cpu::Cpu;
pub use mb90540::{Mcu, Region};

/// What the chip is doing, for [`Load`].
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Mode {
    /// running on the main clock (or PLL)
    RunMain = 0,
    /// running on the subclock
    RunSub = 1,
    SleepMain = 2,
    SleepSub = 3,
    /// timer mode: only the watch timer runs
    Timer = 4,
    Stop = 5,
}

/// Emulated time spent in each [`Mode`], in ns.
#[derive(Clone, Copy, Default, Debug)]
pub struct Load {
    pub ns: [f64; 6],
}

impl Load {
    /// Time the CPU was not running (sleep, timer and stop modes), ns.
    pub fn asleep_ns(&self) -> f64 {
        self.ns[2..].iter().sum()
    }
    pub fn total_ns(&self) -> f64 {
        self.ns.iter().sum()
    }
    /// Percentages per mode, in `Mode` order.
    pub fn percent(&self) -> [f64; 6] {
        let t = self.total_ns().max(1e-9);
        self.ns.map(|n| n * 100.0 / t)
    }
}

/// A board (by default just the MCU) and its CPU, stepped together.
pub struct Emulator<B: Board = Mcu> {
    pub cpu: Cpu<B>,
    /// time per mode since the start (or since it was last reset)
    pub load: Load,
}

impl<B: Board> Emulator<B> {
    /// Reset: the CPU starts at the reset vector (FFFFDC).
    pub fn new(board: B) -> Emulator<B> {
        Emulator { cpu: Cpu::new(board), load: Load::default() }
    }

    /// The board.
    pub fn board(&self) -> &B {
        &self.cpu.bus
    }
    pub fn board_mut(&mut self) -> &mut B {
        &mut self.cpu.bus
    }
    /// The MCU on the board.
    pub fn mcu(&self) -> &Mcu {
        self.cpu.bus.mcu()
    }
    pub fn mcu_mut(&mut self) -> &mut Mcu {
        self.cpu.bus.mcu_mut()
    }

    /// Emulated time since reset, ns.
    pub fn time_ns(&self) -> f64 {
        self.mcu().time_ns()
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

    /// What the chip is doing now.
    pub fn mode(&self) -> Mode {
        let m = self.mcu();
        let main = m.peek(0xA1) & 0x08 != 0;
        match (m.sleeping, m.lp_kind) {
            (true, 2) => Mode::Timer,
            (true, 3) => Mode::Stop,
            (true, _) => if main { Mode::SleepMain } else { Mode::SleepSub },
            (false, _) => if main { Mode::RunMain } else { Mode::RunSub },
        }
    }

    /// Run one instruction (or take one interrupt, or wait a slice of a
    /// low-power mode), then let the board catch up. Returns the machine
    /// cycles used, 0 once the CPU has stopped on something it can't
    /// execute (see `cpu.fault`).
    pub fn step(&mut self) -> u32 {
        if self.cpu.fault.is_some() {
            return 0;
        }
        let t0 = self.time_ns();
        let mode = self.mode();
        let c = if self.mcu().sleeping && !self.mcu().wake_request() {
            64
        } else {
            self.mcu_mut().sleeping = false;
            let pc = self.pc();
            self.mcu_mut().cur_pc = pc;
            self.cpu.step()
        };
        self.mcu_mut().tick(c as u64);
        self.cpu.bus.ticked();
        self.load.ns[mode as usize] += self.time_ns() - t0;
        if self.cpu.fault.is_some() {
            return 0;
        }
        c
    }

    /// Run for `seconds` of emulated time, or until the CPU faults.
    pub fn run_for(&mut self, seconds: f64) {
        let end = self.time_ns() + seconds * 1e9;
        while self.time_ns() < end {
            if self.step() == 0 {
                break;
            }
        }
    }

    /// Log lines from the board (and the MCU's notes) since the last call.
    pub fn messages(&mut self) -> Vec<String> {
        let mut v = Vec::new();
        self.cpu.bus.messages(&mut v);
        v
    }

    /// One trace line for the instruction about to run.
    pub fn trace_line(&mut self) -> String {
        let pc = self.pc();
        let c = &mut self.cpu;
        let r = [c.rw(0), c.rw(1), c.rw(2), c.rw(3)];
        format!("TRACE {:06X} A={:08X} RW0-3={:04X} {:04X} {:04X} {:04X} SP={:04X} PS={:04X}",
            pc, c.acc, r[0], r[1], r[2], r[3], c.sp(), c.ps)
    }
}
