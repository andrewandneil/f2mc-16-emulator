//! An MB90540/545-series MCU: memory map and on-chip peripherals, modelled
//! from the Fujitsu MB90540/545 hardware manual.
//!
//! Memory map:
//! - 000000-0000FF I/O registers;
//! - 000100 up: internal RAM (`ram_size`, 6 KB on the MB90F549G);
//! - 003900-003FFF extended I/O (PPG reloads, output compare, ...);
//! - 004000-00FFFF: bank FF of the ROM when ROMM's MI bit is set (reset);
//! - the internal ROM at the top of memory (256 KB: FC0000-FFFFFF);
//! - anything else: the external `Region`s, or FF.
//!
//! Peripherals: ports and external interrupts (INT0-INT7), timebase timer,
//! watch timer, PPG, 16-bit free-running timer and output compare, UART0,
//! UART1, serial I/O, A/D converter, low-power modes, interrupt control
//! registers, clock selection (main clock, PLL x1-x4, subclock; the main
//! oscillator, and so the timebase timer, stops in subclock mode, and only
//! the watch timer runs in timer mode) and the
//! flash command interface (if enabled). Not modelled: the watchdog (it
//! never resets), CAN, DMA (EI2OS), the 16-bit reload timers, input capture.

use crate::flash::{self, Flash};
use std::collections::{BTreeSet, VecDeque};

/// A block of external memory (e.g. what an external bus would see).
pub struct Region {
    pub base: u32,
    pub data: Vec<u8>,
    pub writable: bool,
}

#[derive(Default, Clone)]
struct Ppg {
    /// machine cycles since each channel's last borrow (16-bit mode uses [0])
    acc: [u64; 2],
    /// whether each channel is counting its "H" width (false: "L")
    high: [bool; 2],
}

#[derive(Default)]
struct Uart {
    /// time (ns) when the transmitter is free again
    tx_free_at: f64,
    /// time (ns) when the receiver can take the next byte
    rx_next_at: f64,
    rx: VecDeque<u8>,
    rx_data: u8,
    rdrf: bool,
}

pub struct Mcu {
    pub rom: Vec<u8>,
    /// first address of the internal ROM (top of memory minus its size)
    pub rom_base: u32,
    /// flash command interface, for flash parts (see `with_flash`)
    pub flash: Option<Flash>,
    ram: Vec<u8>, // bank 0, 64 KB (I/O, RAM, extended I/O)
    pub ram_size: usize,
    pub ext: Vec<Region>,
    /// oscillator and subclock frequencies, Hz
    pub osc_hz: f64,
    pub sub_hz: f64,
    /// levels on the port pins (for bits set as inputs)
    pub pins: [u8; 11],
    /// A/D inputs, 10-bit
    pub adc_in: [u16; 8],
    /// machine cycles since reset
    pub now: u64,
    time_ns: f64,
    /// bytes each UART has sent, and the serial I/O
    pub uart_tx: [Vec<u8>; 2],
    pub sio_tx: Vec<u8>,
    /// flash log and other notes
    pub notes: Vec<String>,
    /// in sleep, timer or stop mode, until an interrupt request
    pub sleeping: bool,
    /// the low-power mode last requested through LPMCR: 1 sleep, 2 timer,
    /// 3 stop
    pub lp_kind: u8,
    /// PPG borrows that came while the unit's PUF was still set, so made no
    /// second interrupt, per unit
    pub ppg_lost: [u64; 4],
    /// received bytes lost to overrun, per UART
    pub uart_overruns: [u64; 2],
    /// accesses to addresses with nothing there
    pub unknown: BTreeSet<String>,
    /// address of the instruction being executed (for notes)
    pub cur_pc: u32,
    /// bank-00 addresses whose writes are noted (when the value changes)
    pub watch: BTreeSet<u32>,
    /// note reads of port input bits (first per port, mask and instruction)
    pub watch_reads: bool,
    tb_acc: f64,
    wt_acc: f64,
    frt_acc: u64,
    ppg: [Ppg; 4],
    uart: [Uart; 2],
    sio_done_at: Option<f64>,
    adc_done_at: Option<f64>,
}

impl Mcu {
    /// An MCU with `rom` as its internal ROM, mapped at the top of memory.
    /// 4 MHz oscillator, 32.768 kHz subclock, 6 KB RAM.
    pub fn new(rom: Vec<u8>) -> Mcu {
        assert!(!rom.is_empty() && rom.len() <= 0x40000 && rom.len() % 0x10000 == 0,
            "the internal ROM must be 64, 128, 192 or 256 KB");
        let rom_base = 0x100_0000 - rom.len() as u32;
        let mut m = Mcu {
            rom,
            rom_base,
            flash: None,
            ram: vec![0; 0x10000],
            ram_size: 0x1800,
            ext: Vec::new(),
            osc_hz: 4e6,
            sub_hz: 32768.0,
            pins: [0xFF; 11],
            adc_in: [0x200; 8],
            now: 0,
            time_ns: 0.0,
            uart_tx: Default::default(),
            sio_tx: Vec::new(),
            notes: Vec::new(),
            sleeping: false,
            lp_kind: 0,
            ppg_lost: [0; 4],
            uart_overruns: [0; 2],
            unknown: BTreeSet::new(),
            cur_pc: 0,
            watch: BTreeSet::new(),
            watch_reads: false,
            tb_acc: 0.0,
            wt_acc: 0.0,
            frt_acc: 0,
            ppg: Default::default(),
            uart: Default::default(),
            sio_done_at: None,
            adc_done_at: None,
        };
        // reset values of the registers that matter
        m.ram[0x1B] = 0xFF; // ADER
        m.ram[0x21] = 0x10; // USR0: TDRE
        m.ram[0x25] = 0x04; // SCR1: REC reads 1
        m.ram[0x27] = 0x08; // SSR1: TDRE
        m.ram[0x28] = 0x0F; // CDCR
        m.ram[0x2D] = 0x02; // SMCS: STOP
        for i in [0x38, 0x3C, 0x40, 0x44] {
            m.ram[i] = 0x01;
            m.ram[i + 1] = 0x01;
        }
        m.ram[0x6F] = 0x01; // ROMM: bank FF mirrored at 004000
        m.ram[0xA0] = 0x18; // LPMCR
        m.ram[0xA1] = 0xFC; // CKSCR: main clock, PLL off
        m.ram[0xA8] = 0x07 | 0x80; // WDTC: power-on reset
        m.ram[0xA9] = 0x84; // TBTC
        m.ram[0xAA] = 0xC0; // WTC: WDCS, SCE (subclock stable)
        for i in 0xB0..0xC0 {
            m.ram[i] = 0x07; // ICRs: level 7 (off)
        }
        m
    }

    /// Model the flash command interface (256 KB flash parts: MB90F549G).
    pub fn with_flash(mut self) -> Mcu {
        assert_eq!(self.rom.len(), 0x40000, "the flash model is the MB90F549G's 256 KB");
        self.flash = Some(Flash::new(1000)); // time in ns
        self
    }

    /// Add external memory at `base`.
    pub fn with_region(mut self, base: u32, data: Vec<u8>, writable: bool) -> Mcu {
        self.ext.push(Region { base, data, writable });
        self
    }

    /// Emulated time since reset, ns.
    pub fn time_ns(&self) -> f64 {
        self.time_ns
    }

    /// The machine clock, Hz, from CKSCR: the subclock / 4 when SCS = 0,
    /// the oscillator / 2 when MCS = 1, else the PLL (oscillator x (CS + 1)).
    pub fn machine_hz(&self) -> f64 {
        let ck = self.ram[0xA1];
        if ck & 0x08 == 0 {
            self.sub_hz / 4.0
        } else if ck & 0x04 != 0 {
            self.osc_hz / 2.0
        } else {
            self.osc_hz * ((ck & 3) + 1) as f64
        }
    }

    // ---- memory -------------------------------------------------------------------

    fn rom_read(&mut self, a: u32) -> u8 {
        if let Some(f) = self.flash.as_mut() {
            let a = Flash::map(a, self.ram[0xAE]);
            let v = f.read(&mut self.rom, a, self.time_ns as u64);
            self.flash_notes();
            return v.unwrap_or(self.rom[(a - flash::BASE) as usize]);
        }
        self.rom[(a - self.rom_base) as usize]
    }

    fn ext_read(&mut self, a: u32) -> Option<u8> {
        self.ext.iter().find(|r| a >= r.base && ((a - r.base) as usize) < r.data.len()).map(|r| r.data[(a - r.base) as usize])
    }

    fn flash_notes(&mut self) {
        if let Some(f) = self.flash.as_mut() {
            self.notes.extend(f.log.drain(..));
        }
    }

    fn is_ram(&self, o: usize) -> bool {
        (0x100..0x100 + self.ram_size).contains(&o) || (0x3900..0x4000).contains(&o)
    }

    /// Read RAM or I/O with no side effects.
    pub fn peek(&self, a: usize) -> u8 {
        self.ram[a & 0xFFFF]
    }
    pub fn poke(&mut self, a: usize, v: u8) {
        self.ram[a & 0xFFFF] = v;
    }

    fn port_level(&self, p: usize) -> u8 {
        let (pdr, ddr) = (self.ram[p], self.ram[0x10 + p]);
        (pdr & ddr) | (self.pins[p] & !ddr)
    }

    /// The level a port drives (outputs) or sees (inputs).
    pub fn port(&self, p: usize) -> u8 {
        self.port_level(p)
    }

    fn io_read(&mut self, o: usize) -> u8 {
        match o {
            0x00..=0x0A => self.port_level(o),
            0x22 => {
                self.ram[0x21] &= !0x80;
                self.uart[0].rdrf = false;
                self.uart[0].rx_data
            }
            0x26 => {
                self.ram[0x27] &= !0x10;
                self.uart[1].rdrf = false;
                self.uart[1].rx_data
            }
            0xA1 => {
                let v = self.ram[0xA1] & 0x3F;
                // SCM follows SCS, MCM follows MCS (clock switches are immediate)
                v | (v & 0x08) << 4 | (v & 0x04) << 4
            }
            0xA9 | 0xAA => self.ram[o] | if o == 0xAA { 0x48 } else { 0x00 },
            // FMCS: RDY (bit 4) follows the flash's automatic algorithm
            0xAE => {
                let now = self.time_ns as u64;
                let ready = match self.flash.as_mut() {
                    Some(f) => f.ready(&mut self.rom, now),
                    None => true,
                };
                self.flash_notes();
                (self.ram[0xAE] & !0x10) | if ready { 0x10 } else { 0 }
            }
            _ => self.ram[o],
        }
    }

    fn io_write(&mut self, o: usize, v: u8) {
        match o {
            0x21 => self.ram[0x21] = (self.ram[0x21] & 0xF3) | (v & 0x0C), // RIE, TIE
            0x22 => self.uart_send(0, v),
            0x26 => self.uart_send(1, v),
            // SCR1: writing 0 to REC (bit 2) clears PE, ORE and FRE
            0x25 => {
                self.ram[0x25] = v | 0x04;
                if v & 0x04 == 0 {
                    self.ram[0x27] &= !0xE0;
                }
            }
            0x27 => self.ram[0x27] = (self.ram[0x27] & 0xFC) | (v & 0x03), // RIE, TIE
            0x2D => {
                // SMCS high byte: SIR is cleared by writing 0; STRT starts a byte
                let sir = if v & 0x08 == 0 { 0 } else { self.ram[0x2D] & 0x08 };
                self.ram[0x2D] = (v & 0xF2) | sir | (self.ram[0x2D] & 0x04);
                if v & 0x01 != 0 {
                    self.ram[0x2D] |= 0x04; // BUSY
                    self.ram[0x2D] &= !0x02;
                    if v >> 5 != 5 {
                        // internal shift clock: the byte goes out by itself
                        // (about 16 us a bit; the rate isn't modelled)
                        self.sio_done_at = Some(self.time_ns + 8.0 * 16_000.0);
                        self.sio_tx.push(self.ram[0x2E]);
                    }
                    // external clock (SMD = 101): waits for an external clock,
                    // which isn't modelled
                }
            }
            0x31 => self.ram[0x31] &= v, // EIRR: write 0 to clear
            0x35 => {
                let busy = self.ram[0x35] & 0x80;
                let int = if v & 0x40 == 0 { 0 } else { self.ram[0x35] & 0x40 };
                self.ram[0x35] = (v & 0x3C) | int | busy;
                if v & 0x80 == 0 {
                    self.ram[0x35] &= !0x80;
                    self.adc_done_at = None;
                }
                if v & 0x02 != 0 {
                    let n = self.adc_channels();
                    self.ram[0x35] |= 0x80;
                    self.adc_done_at = Some(self.time_ns + 26_300.0 * n as f64);
                }
            }
            0x38 | 0x39 | 0x3C | 0x3D | 0x40 | 0x41 | 0x44 | 0x45 => {
                // PUF (bit 3) is cleared by writing 0, unaffected by 1
                let puf = if v & 0x08 == 0 { 0 } else { self.ram[o] & 0x08 };
                let was_on = self.ram[o & !1] & 0x80 != 0;
                self.ram[o] = (v & !0x08) | puf;
                let unit = (o - 0x38) / 4;
                if !was_on && self.ram[o & !1] & 0x80 != 0 {
                    self.ppg[unit] = Ppg::default();
                }
            }
            0x58 => {
                // OCS0: ICP0/ICP1 cleared by writing 0
                let keep = self.ram[0x58] & v & 0xC0;
                self.ram[0x58] = (v & 0x3F) | keep;
            }
            0x6E => {
                let ivf = if v & 0x40 == 0 { 0 } else { self.ram[0x6E] & 0x40 };
                self.ram[0x6E] = (v & 0xBB) | ivf;
                if v & 0x04 != 0 {
                    self.ram[0x6C] = 0;
                    self.ram[0x6D] = 0;
                }
            }
            0xA0 => {
                self.ram[0xA0] = v & 0x3F;
                // STP or SLP, or TMD = 0 (timer mode): the CPU stops until an
                // interrupt request.
                if v & 0xC0 != 0 || v & 0x08 == 0 {
                    self.sleeping = true;
                    self.lp_kind = if v & 0x80 != 0 { 3 } else if v & 0x08 == 0 { 2 } else { 1 };
                }
            }
            0xA1 => {
                // to the subclock: the timebase timer is cleared (manual 11.4)
                if self.ram[0xA1] & 0x08 != 0 && v & 0x08 == 0 {
                    self.tb_acc = 0.0;
                }
                self.ram[0xA1] = v;
            }
            0xA9 => {
                let tbof = if v & 0x08 == 0 { 0 } else { self.ram[0xA9] & 0x08 };
                self.ram[0xA9] = (v & 0x97) | tbof;
                if v & 0x02 == 0 {
                    self.tb_acc = 0.0; // TBR = 0 clears the counter
                }
            }
            0xAA => {
                let wtof = if v & 0x10 == 0 { 0 } else { self.ram[0xAA] & 0x10 };
                self.ram[0xAA] = (v & 0xA7) | wtof | 0x40;
                if v & 0x08 == 0 {
                    self.wt_acc = 0.0;
                }
            }
            _ => self.ram[o] = v,
        }
    }

    fn adc_channels(&self) -> u64 {
        let c = self.ram[0x34];
        let (s, e) = ((c >> 3) & 7, c & 7);
        if e >= s { (e - s + 1) as u64 } else { (e + 8 - s + 1) as u64 }
    }

    /// Time for one 10-bit frame, ns. UART1 follows CDCR and SMR1's baud
    /// generator setting; UART0 and UART1's timer/external clocks are taken
    /// as 1 ms.
    fn byte_ns(&self, n: usize) -> f64 {
        if n == 1 {
            let cdcr = self.ram[0x28];
            let div = if cdcr & 0x80 != 0 { (16 - (cdcr & 0x0F) as u32).max(1) } else { 1 };
            let per_bit = match (self.ram[0x24] >> 3) & 7 {
                0 => 208.0,
                1 => 416.0,
                2 => 832.0,
                3 => 1664.0,
                4 => 64.0,
                _ => return 1e6,
            };
            if self.ram[0x24] >> 6 == 2 {
                // CLK synchronous: (phi/div) / 2^(CS+1)
                let bit = 2.0f64.powi(((self.ram[0x24] >> 3) & 7) as i32 + 1);
                return 8.0 * bit * div as f64 * 1e9 / self.machine_hz();
            }
            10.0 * per_bit * div as f64 * 1e9 / self.machine_hz()
        } else {
            1e6
        }
    }

    fn uart_send(&mut self, n: usize, v: u8) {
        let (st, tdre) = if n == 0 { (0x21, 0x10) } else { (0x27, 0x08) };
        self.ram[st] &= !tdre;
        let start = self.uart[n].tx_free_at.max(self.time_ns);
        self.uart[n].tx_free_at = start + self.byte_ns(n);
        self.uart_tx[n].push(v);
    }

    /// Queue bytes for a UART's receiver (0 or 1). They arrive one per frame
    /// time; a byte that finds RDRF still set is lost and sets ORE.
    pub fn uart_rx(&mut self, n: usize, bytes: &[u8]) {
        self.uart[n].rx.extend(bytes);
    }

    /// Bytes queued for a UART's receiver that haven't arrived yet.
    pub fn uart_rx_pending(&self, n: usize) -> usize {
        self.uart[n].rx.len()
    }

    /// Drive an input pin. Edges and levels on P90-P93 and P51-P54 reach
    /// the external interrupts INT0-INT7 as ELVR selects.
    pub fn drive_pin(&mut self, port: usize, bit: u8, high: bool) {
        let m = 1u8 << bit;
        let was = self.pins[port] & m != 0;
        if high { self.pins[port] |= m } else { self.pins[port] &= !m }
        if was != high {
            if let Some(ch) = Self::int_channel(port, bit) {
                let sel = self.elvr(ch);
                if (sel == 2 && high) || (sel == 3 && !high) {
                    self.ram[0x31] |= 1 << ch;
                }
            }
        }
    }

    fn int_channel(port: usize, bit: u8) -> Option<u8> {
        match (port, bit) {
            (9, b) if b < 4 => Some(b),
            (5, b) if (1..=4).contains(&b) => Some(b + 3),
            _ => None,
        }
    }

    /// ELVR detection mode of a channel: 0 low, 1 high, 2 rising, 3 falling.
    fn elvr(&self, ch: u8) -> u8 {
        self.ram[0x32 + (ch / 4) as usize] >> (2 * (ch % 4)) & 3
    }

    /// Level-sensitive external interrupts request for as long as the pin
    /// stays at the level.
    fn int_levels(&mut self) {
        if self.ram[0x30] == 0 {
            return; // no external interrupt enabled
        }
        for (port, bit) in [(9, 0), (9, 1), (9, 2), (9, 3), (5, 1), (5, 2), (5, 3), (5, 4)] {
            let ch = Self::int_channel(port, bit).unwrap();
            let high = self.pins[port] & (1 << bit) != 0;
            match self.elvr(ch) {
                0 if !high => self.ram[0x31] |= 1 << ch,
                1 if high => self.ram[0x31] |= 1 << ch,
                _ => {}
            }
        }
    }

    /// Advance the peripherals by `cycles` machine cycles.
    pub fn tick(&mut self, cycles: u64) {
        let hz = self.machine_hz();
        let dt = cycles as f64 / hz; // seconds
        self.now += cycles;
        self.time_ns += dt * 1e9;
        let t = self.time_ns;
        self.int_levels();

        // What runs (manual, 6.1): in subclock mode the main oscillator and
        // PLL stop; in timer mode only the watch timer runs; in stop mode
        // nothing does.
        let parked = self.sleeping && self.lp_kind >= 2;
        let main_osc = self.ram[0xA1] & 0x08 != 0 && !parked;
        if self.sleeping && self.lp_kind == 3 {
            return;
        }

        // watch timer: 2^11 subclocks (62.5 ms) * 2^WTC
        self.wt_acc += dt * self.sub_hz;
        let wt = (2048u64 << (self.ram[0xAA] & 7).min(6)) as f64;
        while self.wt_acc >= wt {
            self.wt_acc -= wt;
            self.ram[0xAA] |= 0x10;
        }
        if parked {
            return;
        }

        // timebase timer: interval 2^12/14/16/19 main oscillator clocks
        if main_osc {
            self.tb_acc += dt * self.osc_hz;
        }
        let tb = [4096.0, 16384.0, 65536.0, 524288.0][(self.ram[0xA9] & 3) as usize];
        while self.tb_acc >= tb {
            self.tb_acc -= tb;
            self.ram[0xA9] |= 0x08;
        }

        self.ppg_tick(cycles, hz);

        // 16-bit free-running timer and output compare
        if self.ram[0x6E] & 0x10 == 0 {
            let div = [4u64, 16, 64, 256][(self.ram[0x6E] & 3) as usize];
            self.frt_acc += cycles;
            let ticks = self.frt_acc / div;
            self.frt_acc %= div;
            if ticks > 0 {
                let t = (self.ram[0x6D] as u64) << 8 | self.ram[0x6C] as u64;
                let occp0 = (self.ram[0x3929] as u64) << 8 | self.ram[0x3928] as u64;
                let occp1 = (self.ram[0x392B] as u64) << 8 | self.ram[0x392A] as u64;
                let mut n = t + ticks;
                let cst = self.ram[0x58];
                let crosses = |c: u64| t < c + 1 && n >= c + 1 || (n > 0xFFFF && (n & 0xFFFF) >= c + 1);
                if cst & 1 != 0 && crosses(occp0) {
                    self.ram[0x58] |= 0x40;
                }
                if cst & 2 != 0 && crosses(occp1) {
                    self.ram[0x58] |= 0x80;
                }
                if self.ram[0x6E] & 0x08 != 0 && n > occp0 && t <= occp0 {
                    n = (n - occp0 - 1) % (occp0 + 1);
                    self.ram[0x6E] |= 0x40;
                } else if n > 0xFFFF {
                    self.ram[0x6E] |= 0x40;
                }
                let n = n & 0xFFFF;
                self.ram[0x6C] = n as u8;
                self.ram[0x6D] = (n >> 8) as u8;
            }
        }

        // UART transmitters and receivers
        for n in 0..2 {
            let (st, tdre, rdrf, ore) = if n == 0 { (0x21, 0x10, 0x80, 0x40) } else { (0x27, 0x08, 0x10, 0x40) };
            // TDRE comes back once the byte has moved to the shift register;
            // as a simplification, when it has gone out.
            if self.ram[st] & tdre == 0 && t >= self.uart[n].tx_free_at {
                self.ram[st] |= tdre;
            }
            if !self.uart[n].rx.is_empty() && t >= self.uart[n].rx_next_at {
                let b = self.uart[n].rx.pop_front().unwrap();
                if self.uart[n].rdrf {
                    self.ram[st] |= ore; // overrun: the byte is lost
                    self.uart_overruns[n] += 1;
                } else {
                    self.uart[n].rx_data = b;
                    self.uart[n].rdrf = true;
                    self.ram[st] |= rdrf;
                }
                self.uart[n].rx_next_at = t + self.byte_ns(n);
            }
        }

        // serial I/O: byte done
        if let Some(d) = self.sio_done_at {
            if t >= d {
                self.sio_done_at = None;
                self.ram[0x2D] = (self.ram[0x2D] & !0x04) | 0x08 | 0x02; // !BUSY, SIR, STOP
                self.ram[0x2E] = 0xFF;
            }
        }

        // A/D conversion done
        if let Some(d) = self.adc_done_at {
            if t >= d {
                self.adc_done_at = None;
                let ch = (self.ram[0x34] & 7) as usize;
                let v = self.adc_in[ch];
                if self.ram[0x37] & 0x80 != 0 {
                    // S10 = 1: 8-bit resolution, the result in ADCR's low byte
                    self.ram[0x36] = (v >> 2) as u8;
                } else {
                    self.ram[0x36] = v as u8;
                    self.ram[0x37] = (self.ram[0x37] & 0xFC) | ((v >> 8) as u8 & 3);
                }
                self.ram[0x35] = (self.ram[0x35] & !0x80) | 0x40;
            }
        }
    }

    /// PPG units. Each counter reloads from its "L" and "H" widths in turn
    /// and every borrow sets PUF (MB90540 manual, 14.4 and 14.7), so a unit
    /// interrupts twice per output cycle. In 16-bit mode ch(2u+1):ch(2u)
    /// count as one, clocked by PCM (bits 2-4), and a borrow sets both PUF0
    /// and PUF1; in 8-bit mode ch0 uses PCM and ch1 PCS (bits 5-7), and in
    /// prescaler mode (01) ch1 counts ch0's borrows.
    fn ppg_tick(&mut self, cycles: u64, hz: f64) {
        let hclk512 = (512.0 * hz / self.osc_hz).round().max(1.0) as u64;
        for u in 0..4 {
            let base = 0x38 + 4 * u;
            let (c0, c1, clk) = (self.ram[base], self.ram[base + 1], self.ram[base + 2]);
            if c0 & 0x80 == 0 && c1 & 0x80 == 0 {
                continue;
            }
            let div = |sel: u8| -> u64 {
                match sel & 7 {
                    0 => 1,
                    1 => 2,
                    2 => 4,
                    3 => 8,
                    4 => 16,
                    _ => hclk512,
                }
            };
            let r = 0x3900 + 4 * u;
            let rl = |i: usize| self.ram[r + i] as u64;
            let mode = (c1 >> 1) & 3;
            let w16 = [(rl(2) << 8 | rl(0)) + 1, (rl(3) << 8 | rl(1)) + 1];
            let w0 = [rl(0) + 1, rl(1) + 1];
            let w1 = [rl(2) + 1, rl(3) + 1];
            let p = &mut self.ppg[u];
            let mut borrows = [0u32; 2];
            if mode == 3 {
                let d = div(clk >> 2);
                p.acc[0] += cycles;
                loop {
                    let half = (w16[p.high[0] as usize] * d).max(8);
                    if p.acc[0] < half {
                        break;
                    }
                    p.acc[0] -= half;
                    p.high[0] = !p.high[0];
                    borrows[0] += 1;
                }
                borrows[1] = borrows[0];
            } else {
                let d0 = div(clk >> 2);
                if c0 & 0x80 != 0 || mode == 1 {
                    p.acc[0] += cycles;
                    loop {
                        let half = (w0[p.high[0] as usize] * d0).max(8);
                        if p.acc[0] < half {
                            break;
                        }
                        p.acc[0] -= half;
                        p.high[0] = !p.high[0];
                        borrows[0] += 1;
                    }
                }
                if c1 & 0x80 != 0 {
                    let (add, d1) = if mode == 1 { (borrows[0] as u64, 1) } else { (cycles, div(clk >> 5)) };
                    p.acc[1] += add;
                    loop {
                        let half = (w1[p.high[1] as usize] * d1).max(if mode == 1 { 1 } else { 8 });
                        if p.acc[1] < half {
                            break;
                        }
                        p.acc[1] -= half;
                        p.high[1] = !p.high[1];
                        borrows[1] += 1;
                    }
                }
            }
            if borrows[0] > 0 && (c0 & 0x80 != 0 || mode == 3) {
                let lost = borrows[0] as u64 - if self.ram[base] & 0x08 == 0 { 1 } else { 0 };
                self.ppg_lost[u] += lost;
                self.ram[base] |= 0x08;
            }
            if borrows[1] > 0 && c1 & 0x80 != 0 {
                self.ram[base + 1] |= 0x08;
            }
        }
    }

    // ---- interrupts -----------------------------------------------------------------

    /// Calls `f` with the vector of every interrupt being requested.
    fn requests(&self, mut f: impl FnMut(u8)) {
        let r = &self.ram;
        let eirr = r[0x31] & r[0x30];
        if eirr != 0 {
            for (i, vec) in [15u8, 20, 24, 27].iter().enumerate() {
                if eirr & (3 << (2 * i)) != 0 {
                    f(*vec);
                }
            }
        }
        if r[0xA9] & 0x18 == 0x18 {
            f(16);
        }
        if r[0x35] & 0x60 == 0x60 {
            f(18);
        }
        if r[0x6E] & 0x60 == 0x60 {
            f(19);
        }
        if r[0x2D] & 0x18 == 0x18 {
            f(21);
        }
        for (u, vec) in [22u8, 26, 29, 31].iter().enumerate() {
            let (c0, c1) = (r[0x38 + 4 * u], r[0x39 + 4 * u]);
            if c0 & 0x18 == 0x18 || c1 & 0x18 == 0x18 {
                f(*vec);
            }
        }
        if r[0xAA] & 0x30 == 0x30 {
            f(28);
        }
        if r[0x58] & 0x50 == 0x50 {
            f(32);
        }
        if r[0x58] & 0xA0 == 0xA0 {
            f(33);
        }
        if r[0x21] & 0x88 == 0x88 {
            f(37);
        }
        if r[0x21] & 0x14 == 0x14 {
            f(38);
        }
        if r[0x27] & 0x12 == 0x12 {
            f(39);
        }
        if r[0x27] & 0x09 == 0x09 {
            f(40);
        }
    }

    /// Any enabled request wakes the CPU from a low-power mode, whatever ILM
    /// says.
    pub fn wake_request(&self) -> bool {
        self.irq().is_some()
    }
}

impl Mcu {
    /// A CPU read: `None` if nothing on the chip answers at `a` (a board
    /// may, see `Board::ext_read`).
    pub fn read(&mut self, a: u32) -> Option<u8> {
        if a >= self.rom_base {
            return Some(self.rom_read(a));
        }
        if a >> 16 == 0 {
            let o = a as usize;
            if o < 0x100 {
                if self.watch_reads && o <= 0x0A {
                    self.note_pin_read(o);
                }
                return Some(self.io_read(o));
            }
            if o >= 0x4000 && self.ram[0x6F] & 1 != 0 && self.rom_base <= 0xFF0000 {
                return Some(self.rom_read(0xFF0000 | a));
            }
            if self.is_ram(o) {
                return Some(self.ram[o]);
            }
        }
        self.ext_read(a)
    }

    /// A CPU write: `false` if nothing on the chip takes it.
    pub fn write(&mut self, a: u32, v: u8) -> bool {
        if a >= self.rom_base {
            if self.flash.is_some() {
                let fmcs = self.ram[0xAE];
                let fa = Flash::map(a, fmcs);
                let now = self.time_ns as u64;
                self.flash.as_mut().unwrap().write(&mut self.rom, fa, v, fmcs, now);
                self.flash_notes();
            } else {
                self.unknown.insert(format!("write {:06X} (ROM)", a));
            }
            return true;
        }
        if a >> 16 == 0 {
            let o = a as usize;
            if !self.watch.is_empty() && self.watch.contains(&a) && self.ram[o] != v {
                self.notes.push(format!("write {:04X} = {:02X} (was {:02X}) at {:06X}, {:.6} s",
                    o, v, self.ram[o], self.cur_pc, self.time_ns / 1e9));
            }
            if o < 0x100 {
                self.io_write(o, v);
                return true;
            }
            if self.is_ram(o) {
                self.ram[o] = v;
                return true;
            }
        }
        if let Some(r) = self.ext.iter_mut().find(|r| a >= r.base && ((a - r.base) as usize) < r.data.len()) {
            if r.writable {
                r.data[(a - r.base) as usize] = v;
                return true;
            }
        }
        false
    }

    /// `--pin-reads`-style note: the first read of input bits on a port
    /// from each instruction.
    fn note_pin_read(&mut self, p: usize) {
        let inputs = !self.ram[0x10 + p];
        if inputs != 0 {
            let key = format!("pin read P{:X} mask {:02X} at {:06X}", p, inputs, self.cur_pc);
            if self.unknown.insert(key.clone()) {
                self.notes.push(key);
            }
        }
    }

    /// The highest-priority interrupt request, as (vector, level).
    pub fn irq(&self) -> Option<(u8, u8)> {
        let mut best: Option<(u8, u8)> = None;
        self.requests(|vec| {
            let lvl = self.ram[0xB0 + ((vec as usize - 11) / 2)] & 7;
            if lvl < 7 && best.map_or(true, |(bv, bl)| (lvl, vec) < (bl, bv)) {
                best = Some((vec, lvl));
            }
        });
        best
    }
}
