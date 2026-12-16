//! Fujitsu F2MC-16LX CPU core, decoding instructions straight from memory.
//!
//! Instruction semantics follow MAME's F2MC-16 core and disassembler
//! (src/devices/cpu/f2mc16, BSD-3-Clause, copyright R. Belmont and MAME
//! contributors), restructured around a common effective-address decoder.
//! Instructions MAME leaves unimplemented were added from the Fujitsu
//! F2MC-16LX programming manual.

use crate::bus::Bus;

pub const F_I: u16 = 0x40;
pub const F_S: u16 = 0x20;
pub const F_T: u16 = 0x10;
pub const F_N: u16 = 0x08;
pub const F_Z: u16 = 0x04;
pub const F_V: u16 = 0x02;
pub const F_C: u16 = 0x01;

#[derive(Clone, Copy, Debug)]
enum Ea {
    Reg(u8),
    Mem(u32),
}

pub struct Cpu<B: Bus> {
    pub pc: u16,
    pub pcb: u8,
    pub dtb: u8,
    pub adb: u8,
    pub usb: u8,
    pub ssb: u8,
    pub dpr: u8,
    pub usp: u16,
    pub ssp: u16,
    pub ps: u16,
    pub acc: u32,
    /// Bank prefix in force for the current instruction.
    pfx: Option<u8>,
    pending_pfx: Option<u8>,
    ncc_pending: bool,
    /// Address of the instruction being executed (24-bit).
    pub op_pc: u32,
    pub cycles: u64,
    pub instructions: u64,
    pub bus: B,
    /// Set when the CPU meets something it can't execute.
    pub fault: Option<String>,
}

impl<B: Bus> Cpu<B> {
    /// A CPU after reset: PC and PCB come from the reset vector at FFFFDC.
    pub fn new(bus: B) -> Cpu<B> {
        let mut c = Cpu {
            pc: 0,
            pcb: 0,
            dtb: 0,
            adb: 0,
            usb: 0,
            ssb: 0,
            dpr: 1,
            usp: 0,
            ssp: 0,
            ps: F_S | 0xE000, // ILM 7, register bank 0, interrupts disabled
            acc: 0,
            pfx: None,
            pending_pfx: None,
            ncc_pending: false,
            op_pc: 0,
            cycles: 0,
            instructions: 0,
            bus,
            fault: None,
        };
        c.pc = c.r16(0xFFFFDC);
        c.pcb = c.r8(0xFFFFDE);
        c
    }

    // ---- memory -------------------------------------------------------------------
    #[inline]
    pub fn r8(&mut self, a: u32) -> u8 {
        self.bus.r8(a & 0xFF_FFFF)
    }
    #[inline]
    pub fn w8(&mut self, a: u32, v: u8) {
        self.bus.w8(a & 0xFF_FFFF, v)
    }
    pub fn r16(&mut self, a: u32) -> u16 {
        self.r8(a) as u16 | (self.r8(a.wrapping_add(1)) as u16) << 8
    }
    pub fn w16(&mut self, a: u32, v: u16) {
        self.w8(a, v as u8);
        self.w8(a.wrapping_add(1), (v >> 8) as u8);
    }
    pub fn r32(&mut self, a: u32) -> u32 {
        self.r16(a) as u32 | (self.r16(a.wrapping_add(2)) as u32) << 16
    }
    pub fn w32(&mut self, a: u32, v: u32) {
        self.w16(a, v as u16);
        self.w16(a.wrapping_add(2), (v >> 16) as u16);
    }

    // ---- registers (in RAM at 0x180 + 16 * RP) ------------------------------------
    #[inline]
    fn rbase(&self) -> u32 {
        0x180 + ((self.ps as u32 >> 8) & 0x1F) * 0x10
    }
    pub fn r(&mut self, n: u8) -> u8 {
        let a = self.rbase() + 8 + (n & 7) as u32;
        self.r8(a)
    }
    pub fn set_r(&mut self, n: u8, v: u8) {
        let a = self.rbase() + 8 + (n & 7) as u32;
        self.w8(a, v)
    }
    pub fn rw(&mut self, n: u8) -> u16 {
        let a = self.rbase() + 2 * (n & 7) as u32;
        self.r16(a)
    }
    pub fn set_rw(&mut self, n: u8, v: u16) {
        let a = self.rbase() + 2 * (n & 7) as u32;
        self.w16(a, v)
    }
    pub fn rl(&mut self, n: u8) -> u32 {
        let a = self.rbase() + 4 * (n & 3) as u32;
        self.r32(a)
    }
    pub fn set_rl(&mut self, n: u8, v: u32) {
        let a = self.rbase() + 4 * (n & 3) as u32;
        self.w32(a, v)
    }
    #[inline]
    fn al(&self) -> u16 {
        self.acc as u16
    }
    #[inline]
    fn ah(&self) -> u16 {
        (self.acc >> 16) as u16
    }
    #[inline]
    fn set_al(&mut self, v: u16) {
        self.acc = (self.acc & 0xFFFF_0000) | v as u32;
    }
    /// Load into A: the old AL moves to AH first.
    #[inline]
    fn load_a(&mut self, v: u16) {
        self.acc = (self.acc << 16) | v as u32;
    }
    pub fn sp(&self) -> u16 {
        if self.ps & F_S != 0 { self.ssp } else { self.usp }
    }
    fn set_sp(&mut self, v: u16) {
        if self.ps & F_S != 0 { self.ssp = v } else { self.usp = v }
    }
    fn spb(&self) -> u8 {
        if self.ps & F_S != 0 { self.ssb } else { self.usb }
    }
    pub fn ilm(&self) -> u8 {
        (self.ps >> 13) as u8
    }

    // ---- instruction stream ---------------------------------------------------------
    #[inline]
    fn f8(&mut self) -> u8 {
        let v = self.r8((self.pcb as u32) << 16 | self.pc as u32);
        self.pc = self.pc.wrapping_add(1);
        v
    }
    fn f16(&mut self) -> u16 {
        self.f8() as u16 | (self.f8() as u16) << 8
    }
    fn f32(&mut self) -> u32 {
        self.f16() as u32 | (self.f16() as u32) << 16
    }
    fn rel(&mut self) -> u16 {
        let d = self.f8() as i8;
        self.pc.wrapping_add(d as u16)
    }

    // ---- stack ----------------------------------------------------------------------
    fn push16(&mut self, v: u16) {
        let sp = self.sp().wrapping_sub(2);
        self.set_sp(sp);
        let a = (self.spb() as u32) << 16 | sp as u32;
        self.w16(a, v);
    }
    fn pop16(&mut self) -> u16 {
        let sp = self.sp();
        let a = (self.spb() as u32) << 16 | sp as u32;
        let v = self.r16(a);
        self.set_sp(sp.wrapping_add(2));
        v
    }
    fn push16_ssp(&mut self, v: u16) {
        self.ssp = self.ssp.wrapping_sub(2);
        let a = (self.ssb as u32) << 16 | self.ssp as u32;
        self.w16(a, v);
    }
    fn pop16_ssp(&mut self) -> u16 {
        let a = (self.ssb as u32) << 16 | self.ssp as u32;
        self.ssp = self.ssp.wrapping_add(2);
        self.r16(a)
    }

    // ---- banks and effective addresses -------------------------------------------
    fn seg(&self, code: u8) -> u8 {
        match code & 3 {
            0 => self.pcb,
            1 => self.dtb,
            2 => self.adb,
            _ => self.spb(),
        }
    }
    fn rwbank(&self, reg: u8) -> u8 {
        if let Some(p) = self.pfx {
            return p;
        }
        match reg & 7 {
            0 | 1 | 4 | 5 => self.dtb,
            2 | 6 => self.adb,
            _ => self.spb(),
        }
    }
    fn dir(&self, d: u8) -> u32 {
        (self.pfx.unwrap_or(self.dtb) as u32) << 16 | (self.dpr as u32) << 8 | d as u32
    }
    fn abs(&self, a: u16) -> u32 {
        (self.pfx.unwrap_or(self.dtb) as u32) << 16 | a as u32
    }
    /// Decode the low 5 bits of an ea byte; `size` is the operand size in
    /// bytes (used by the auto-increment modes).
    fn ea(&mut self, mode: u8, size: u16) -> Ea {
        let m = mode & 0x1F;
        match m {
            0..=7 => Ea::Reg(m),
            8..=0x0B => {
                let r = m & 3;
                let a = self.rw(r);
                Ea::Mem((self.rwbank(r) as u32) << 16 | a as u32)
            }
            0x0C..=0x0F => {
                let r = m & 3;
                let a = self.rw(r);
                self.set_rw(r, a.wrapping_add(size));
                Ea::Mem((self.rwbank(r) as u32) << 16 | a as u32)
            }
            0x10..=0x17 => {
                let d = self.f8() as i8 as u16;
                let r = m & 7;
                let a = self.rw(r).wrapping_add(d);
                Ea::Mem((self.rwbank(r) as u32) << 16 | a as u32)
            }
            0x18..=0x1B => {
                let d = self.f16();
                let r = m & 3;
                let a = self.rw(r).wrapping_add(d);
                Ea::Mem((self.rwbank(r) as u32) << 16 | a as u32)
            }
            0x1C | 0x1D => {
                let r = m & 1;
                let a = self.rw(r).wrapping_add(self.rw(7));
                Ea::Mem((self.rwbank(r) as u32) << 16 | a as u32)
            }
            0x1E => {
                let d = self.f16();
                let a = self.pc.wrapping_add(d);
                Ea::Mem((self.pcb as u32) << 16 | a as u32)
            }
            _ => {
                let a = self.f16();
                Ea::Mem(self.abs(a))
            }
        }
    }
    fn ld8(&mut self, e: Ea) -> u8 {
        match e {
            Ea::Reg(n) => self.r(n),
            Ea::Mem(a) => self.r8(a),
        }
    }
    fn st8(&mut self, e: Ea, v: u8) {
        match e {
            Ea::Reg(n) => self.set_r(n, v),
            Ea::Mem(a) => self.w8(a, v),
        }
    }
    fn ld16(&mut self, e: Ea) -> u16 {
        match e {
            Ea::Reg(n) => self.rw(n),
            Ea::Mem(a) => self.r16(a),
        }
    }
    fn st16(&mut self, e: Ea, v: u16) {
        match e {
            Ea::Reg(n) => self.set_rw(n, v),
            Ea::Mem(a) => self.w16(a, v),
        }
    }
    fn ld32(&mut self, e: Ea) -> u32 {
        match e {
            Ea::Reg(n) => self.rl(n >> 1),
            Ea::Mem(a) => self.r32(a),
        }
    }
    fn st32(&mut self, e: Ea, v: u32) {
        match e {
            Ea::Reg(n) => self.set_rl(n >> 1, v),
            Ea::Mem(a) => self.w32(a, v),
        }
    }
    /// Effective address offset (MOVEA).
    fn ea_offset(e: Ea) -> u16 {
        match e {
            Ea::Mem(a) => a as u16,
            Ea::Reg(_) => 0,
        }
    }

    // ---- flags --------------------------------------------------------------------
    fn flag(&mut self, f: u16, on: bool) {
        if on { self.ps |= f } else { self.ps &= !f }
    }
    fn nz8(&mut self, v: u8) {
        self.flag(F_N, v & 0x80 != 0);
        self.flag(F_Z, v == 0);
    }
    fn nz16(&mut self, v: u16) {
        self.flag(F_N, v & 0x8000 != 0);
        self.flag(F_Z, v == 0);
    }
    fn nz32(&mut self, v: u32) {
        self.flag(F_N, v & 0x8000_0000 != 0);
        self.flag(F_Z, v == 0);
    }
    fn logic8(&mut self, v: u8) {
        self.nz8(v);
        self.ps &= !F_V;
    }
    fn logic16(&mut self, v: u16) {
        self.nz16(v);
        self.ps &= !F_V;
    }
    fn logic32(&mut self, v: u32) {
        self.nz32(v);
        self.ps &= !F_V;
    }
    fn carry(&self) -> u64 {
        (self.ps & F_C) as u64
    }
    /// Add or subtract with flags, at `bits` width. `c` is the carry in.
    fn arith(&mut self, a: u32, b: u32, c: u64, sub: bool, bits: u32) -> u32 {
        let m: u64 = (1u64 << bits) - 1;
        let sign = 1u64 << (bits - 1);
        let (a, b) = (a as u64 & m, b as u64 & m);
        let r = if sub { a.wrapping_sub(b).wrapping_sub(c) } else { a + b + c };
        let res = r & m;
        let v = if sub { (a ^ b) & (a ^ res) & sign != 0 } else { (res ^ a) & (res ^ b) & sign != 0 };
        self.flag(F_C, r & (m + 1) != 0 || (sub && r > m));
        self.flag(F_V, v);
        self.flag(F_N, res & sign != 0);
        self.flag(F_Z, res == 0);
        res as u32
    }
    fn add8(&mut self, a: u8, b: u8) -> u8 {
        self.arith(a as u32, b as u32, 0, false, 8) as u8
    }
    fn sub8(&mut self, a: u8, b: u8) -> u8 {
        self.arith(a as u32, b as u32, 0, true, 8) as u8
    }
    fn add16(&mut self, a: u16, b: u16) -> u16 {
        self.arith(a as u32, b as u32, 0, false, 16) as u16
    }
    fn sub16(&mut self, a: u16, b: u16) -> u16 {
        self.arith(a as u32, b as u32, 0, true, 16) as u16
    }
    fn add32(&mut self, a: u32, b: u32) -> u32 {
        self.arith(a, b, 0, false, 32)
    }
    fn sub32(&mut self, a: u32, b: u32) -> u32 {
        self.arith(a, b, 0, true, 32)
    }
    fn inc(&mut self, v: u32, bits: u32) -> u32 {
        let m = ((1u64 << bits) - 1) as u32;
        let r = v.wrapping_add(1) & m;
        let sign = 1u32 << (bits - 1);
        self.flag(F_N, r & sign != 0);
        self.flag(F_Z, r == 0);
        self.flag(F_V, r == sign);
        r
    }
    fn dec(&mut self, v: u32, bits: u32) -> u32 {
        let m = ((1u64 << bits) - 1) as u32;
        let r = v.wrapping_sub(1) & m;
        let sign = 1u32 << (bits - 1);
        self.flag(F_N, r & sign != 0);
        self.flag(F_Z, r == 0);
        self.flag(F_V, r == sign - 1);
        r
    }

    /// Shift `v` (width `bits`) by `n`: kind 0 = logical left, 2 = arithmetic
    /// right, 3 = logical right. C is the last bit out; T is set if any bit
    /// shifted out before it was 1 (right shifts).
    fn shift(&mut self, v: u32, n: u32, bits: u32, kind: u8) -> u32 {
        let m = ((1u64 << bits) - 1) as u32;
        let sign = 1u32 << (bits - 1);
        let mut v = v & m;
        if n > 0 {
            let mut t = false;
            let mut c = false;
            for _ in 0..n.min(bits + 1) {
                match kind {
                    0 => {
                        c = v & sign != 0;
                        v = (v << 1) & m;
                    }
                    _ => {
                        t |= c;
                        c = v & 1 != 0;
                        v = if kind == 2 { (v >> 1) | (v & sign) } else { v >> 1 };
                    }
                }
            }
            if n > bits + 1 && kind != 0 {
                t |= c;
                c = kind == 2 && v & sign != 0;
            }
            self.flag(F_C, c);
            if kind != 0 {
                self.flag(F_T, t);
            }
        }
        self.flag(F_N, v & sign != 0);
        self.flag(F_Z, v == 0);
        v
    }

    // ---- interrupts -----------------------------------------------------------------
    fn push_frame(&mut self) {
        let (ah, al) = (self.ah(), self.al());
        self.push16_ssp(ah);
        self.push16_ssp(al);
        let v = (self.dpr as u16) << 8 | self.adb as u16;
        self.push16_ssp(v);
        let v = (self.dtb as u16) << 8 | self.pcb as u16;
        self.push16_ssp(v);
        let pc = self.pc;
        self.push16_ssp(pc);
        let ps = self.ps;
        self.push16_ssp(ps);
        self.ps |= F_S;
    }
    fn enter_interrupt(&mut self, vector: u8) {
        self.push_frame();
        let va = 0xFFFFFC - 4 * vector as u32;
        self.pc = self.r16(va);
        self.pcb = self.r8(va + 2);
    }
    fn soft_int(&mut self, vector: u8) {
        self.enter_interrupt(vector);
        self.ps &= !F_I;
    }

    /// Execute one instruction (or take one interrupt). Returns cycles used.
    pub fn step(&mut self) -> u32 {
        if self.pending_pfx.is_none() && !self.ncc_pending && self.ps & F_I != 0 {
            if let Some((vector, level)) = self.bus.pending_irq() {
                if (level as u16) < (self.ps >> 13) {
                    self.enter_interrupt(vector);
                    self.ps = (self.ps & 0x1FFF) | (level as u16) << 13;
                    self.bus.irq_taken(vector);
                    return 24;
                }
            }
        }
        self.pfx = self.pending_pfx.take();
        let ncc = std::mem::take(&mut self.ncc_pending);
        let saved = self.ps;
        self.op_pc = (self.pcb as u32) << 16 | self.pc as u32;
        let op = self.f8();
        let cyc = self.exec(op);
        if ncc {
            let f = F_T | F_N | F_Z | F_V | F_C;
            self.ps = (self.ps & !f) | (saved & f);
        }
        self.instructions += 1;
        cyc
    }

    fn bad(&mut self, what: &str) -> u32 {
        if self.fault.is_none() {
            self.fault = Some(format!("{} at {:06X}", what, self.op_pc));
        }
        self.pc = self.op_pc as u16; // stay put
        1
    }

    fn exec(&mut self, op: u8) -> u32 {
        match op {
            0x00 => {}
            0x01 => self.soft_int(9),
            0x02 => {
                // ADDDC A: AL = AH + AL + C, decimal (bytes)
                let (a, b) = (self.ah() as u8, self.al() as u8);
                let mut lo = (a & 0x0F) + (b & 0x0F) + self.carry() as u8;
                let mut c = 0;
                if lo > 9 {
                    lo += 6;
                }
                let mut hi = (a >> 4) + (b >> 4) + (lo >> 4);
                if hi > 9 {
                    hi += 6;
                    c = 1;
                }
                let r = (hi << 4) | (lo & 0x0F);
                self.set_al(r as u16);
                self.flag(F_C, c == 1);
                self.nz8(r);
            }
            0x03 => {
                let v = self.sub8(0, self.al() as u8);
                self.set_al(if v & 0x80 != 0 { 0xFF00 | v as u16 } else { v as u16 });
            }
            0x04..=0x07 => {
                self.pending_pfx = Some(self.seg(op & 3));
            }
            0x08 => {
                let n = self.f8();
                let rw3 = self.rw(3);
                self.push16(rw3);
                let sp = self.sp();
                self.set_rw(3, sp);
                self.set_sp(sp.wrapping_sub(n as u16));
            }
            0x09 => {
                let rw3 = self.rw(3);
                self.set_sp(rw3);
                let v = self.pop16();
                self.set_rw(3, v);
            }
            0x0A => {
                let rp = self.f8() & 0x1F;
                self.ps = (self.ps & 0xE0FF) | (rp as u16) << 8;
            }
            0x0B => {
                let v = self.sub16(0, self.al());
                self.set_al(v);
            }
            0x0C => {
                let v = self.shift(self.al() as u32, 1, 16, 0);
                self.set_al(v as u16);
            }
            0x0E | 0x0F => {
                let v = self.shift(self.al() as u32, 1, 16, if op == 0x0E { 2 } else { 3 });
                self.set_al(v as u16);
            }
            0x0D => return self.bad("opcode 0D"),
            0x10 => {
                // CMR (common register bank prefix): not implemented
                return self.bad("CMR prefix");
            }
            0x11 => {
                self.ncc_pending = true;
            }
            0x12 => {
                // SUBDC A: AL = AH - AL - C, decimal
                let (a, b) = (self.ah() as u8, self.al() as u8);
                let c = self.carry() as i16;
                let mut lo = (a & 0x0F) as i16 - (b & 0x0F) as i16 - c;
                let mut borrow = 0;
                if lo < 0 {
                    lo += 10;
                    borrow = 1;
                }
                let mut hi = (a >> 4) as i16 - (b >> 4) as i16 - borrow;
                let mut cy = false;
                if hi < 0 {
                    hi += 10;
                    cy = true;
                }
                let r = ((hi as u8) << 4) | lo as u8;
                self.set_al(r as u16);
                self.flag(F_C, cy);
                self.nz8(r);
            }
            0x13 => return self.bad("JCTX"),
            0x14 => {
                let v = self.al() as u8;
                self.set_al(v as i8 as i16 as u16);
                self.nz8(v);
            }
            0x15 => {
                let v = self.al() as u8;
                self.set_al(v as u16);
                self.flag(F_N, false);
                self.flag(F_Z, v == 0);
            }
            0x16 => {
                let v = self.al().swap_bytes();
                self.set_al(v);
            }
            0x17 => {
                let d = self.f8() as i8 as u16;
                let sp = self.sp().wrapping_add(d);
                self.set_sp(sp);
            }
            0x18 => {
                let v = self.f32();
                self.acc = self.add32(self.acc, v);
            }
            0x19 => {
                let v = self.f32();
                self.acc = self.sub32(self.acc, v);
            }
            0x1A => {
                let v = self.f8() & 7;
                self.ps = (self.ps & 0x1FFF) | (v as u16) << 13;
            }
            0x1B => {
                let v = self.f32();
                self.sub32(self.acc, v);
            }
            0x1C => {
                let v = self.al();
                self.acc = v as i16 as i32 as u32;
                self.nz16(v);
            }
            0x1D => {
                let v = self.al();
                self.acc = v as u32;
                self.flag(F_N, false);
                self.flag(F_Z, v == 0);
            }
            0x1E => {
                self.acc = self.acc.rotate_left(16);
            }
            0x1F => {
                let d = self.f16();
                let sp = self.sp().wrapping_add(d);
                self.set_sp(sp);
            }
            0x20 | 0x21 => {
                let d = self.f8();
                let a = self.dir(d);
                let v = self.r8(a);
                let al = self.al() as u8;
                let r = if op == 0x20 { self.add8(al, v) } else { self.sub8(al, v) };
                self.set_al(r as u16);
            }
            0x22 => {
                let r = self.arith(self.ah() as u8 as u32, self.al() as u8 as u32, self.carry(), false, 8);
                self.set_al(r as u16);
            }
            0x23 => {
                self.sub8(self.ah() as u8, self.al() as u8);
            }
            0x24 => {
                let v = self.f8() as u16 | 0xFF80;
                self.ps &= v;
            }
            0x25 => {
                let v = self.f8() as u16 & 0x7F;
                self.ps |= v;
            }
            0x26 => {
                // DIVU A: AH / AL (byte) -> quotient AL, remainder AH
                let d = self.al() as u8 as u16;
                self.flag(F_C, false);
                self.flag(F_V, false);
                if d == 0 {
                    self.flag(F_V, true);
                    self.flag(F_C, true);
                } else {
                    let (q, r) = (self.ah() / d, self.ah() % d);
                    if q > 0xFF {
                        self.flag(F_V, true);
                    } else {
                        self.acc = (r as u32) << 16 | q as u32;
                    }
                }
            }
            0x27 => {
                let v = (self.ah() as u8 as u16) * (self.al() as u8 as u16);
                self.set_al(v);
            }
            0x28 => {
                let v = self.add16(self.ah(), self.al());
                self.set_al(v);
            }
            0x29 => {
                let v = self.sub16(self.ah(), self.al());
                self.set_al(v);
            }
            0x2A => {
                let imm = self.f8();
                let t = self.rel();
                self.sub8(self.al() as u8, imm);
                if self.ps & F_Z == 0 {
                    self.pc = t;
                }
            }
            0x2B => {
                self.sub16(self.ah(), self.al());
            }
            0x2C..=0x2E => {
                let (a, b) = (self.ah(), self.al());
                let v = match op {
                    0x2C => a & b,
                    0x2D => a | b,
                    _ => a ^ b,
                };
                self.set_al(v);
                self.logic16(v);
            }
            0x2F => {
                self.acc = self.ah() as u32 * self.al() as u32;
            }
            0x30 | 0x31 => {
                let v = self.f8();
                let al = self.al() as u8;
                let r = if op == 0x30 { self.add8(al, v) } else { self.sub8(al, v) };
                self.set_al(r as u16);
            }
            0x32 => {
                let r = self.arith(self.ah() as u8 as u32, self.al() as u8 as u32, self.carry(), true, 8);
                self.set_al(r as u16);
            }
            0x33 => {
                let v = self.f8();
                self.sub8(self.al() as u8, v);
            }
            0x34..=0x36 => {
                let v = self.f8() as u32;
                match op {
                    0x34 => self.acc &= v | 0xFFFF_FF00,
                    0x35 => self.acc |= v,
                    _ => self.acc ^= v,
                }
                self.logic8(self.acc as u8);
            }
            0x37 => {
                self.acc ^= 0xFF;
                self.logic8(self.acc as u8);
            }
            0x38 | 0x39 => {
                let v = self.f16();
                let r = if op == 0x38 { self.add16(self.al(), v) } else { self.sub16(self.al(), v) };
                self.set_al(r);
            }
            0x3A => {
                let imm = self.f16();
                let t = self.rel();
                self.sub16(self.al(), imm);
                if self.ps & F_Z == 0 {
                    self.pc = t;
                }
            }
            0x3B => {
                let v = self.f16();
                self.sub16(self.al(), v);
            }
            0x3C..=0x3E => {
                let v = self.f16() as u32;
                match op {
                    0x3C => self.acc &= v | 0xFFFF_0000,
                    0x3D => self.acc |= v,
                    _ => self.acc ^= v,
                }
                self.logic16(self.acc as u16);
            }
            0x3F => {
                self.acc ^= 0xFFFF;
                self.logic16(self.acc as u16);
            }
            0x40 | 0x50 | 0x52 => {
                let a = self.addr_for(op);
                let v = self.r8(a);
                self.load_a(v as u16);
                self.nz8(v);
            }
            0x41 | 0x51 | 0x53 => {
                let a = self.addr_for(op);
                let v = self.al() as u8;
                self.w8(a, v);
                self.nz8(v);
            }
            0x42 => {
                let v = self.f8();
                self.load_a(v as u16);
                self.nz8(v);
            }
            0x43 => {
                let v = self.f8();
                self.load_a(v as i8 as u16);
                self.nz8(v);
            }
            0x44 | 0x54 => {
                let a = self.addr_for(op);
                let v = self.f8();
                self.w8(a, v);
            }
            0x45 | 0x55 | 0x57 => {
                let a = self.addr_for(op);
                let v = self.r8(a) as i8 as u16;
                self.load_a(v);
                self.nz16(v);
            }
            0x46 => {
                let sp = self.sp();
                self.load_a(sp);
            }
            0x47 => {
                let v = self.al();
                self.set_sp(v);
            }
            0x48 | 0x58 | 0x5A => {
                let a = self.addr_for(op);
                let v = self.r16(a);
                self.load_a(v);
                self.nz16(v);
            }
            0x49 | 0x59 | 0x5B => {
                let a = self.addr_for(op);
                let v = self.al();
                self.w16(a, v);
                self.nz16(v);
            }
            0x4A => {
                let v = self.f16();
                self.load_a(v);
                self.nz16(v);
            }
            0x4B => {
                let v = self.f32();
                self.acc = v;
                self.nz32(v);
            }
            0x4C => {
                let v = self.al();
                self.push16(v);
            }
            0x4D => {
                let v = self.ah();
                self.push16(v);
            }
            0x4E => {
                let v = self.ps;
                self.push16(v);
            }
            0x4F => {
                let l = self.f8();
                for i in 0..8 {
                    if l & (1 << i) != 0 {
                        let v = self.rw(i);
                        self.push16(v);
                    }
                }
            }
            0x56 => {
                let a = self.f8() as u32;
                let v = self.f16();
                self.w16(a, v);
            }
            0x5C => {
                let v = self.pop16();
                self.load_a(v);
            }
            0x5D => {
                let v = self.pop16();
                self.acc = (self.acc & 0xFFFF) | (v as u32) << 16;
            }
            0x5E => {
                self.ps = self.pop16();
            }
            0x5F => {
                let l = self.f8();
                for i in (0..8).rev() {
                    if l & (1 << i) != 0 {
                        let v = self.pop16();
                        self.set_rw(i, v);
                    }
                }
            }
            0x60 => {
                self.pc = self.rel();
            }
            0x61 => {
                self.pc = self.al();
            }
            0x62 => {
                self.pc = self.f16();
            }
            0x63 => {
                let a = self.f16();
                let b = self.f8();
                self.pc = a;
                self.pcb = b;
            }
            0x64 => {
                let a = self.f16();
                let ret = self.pc;
                self.push16(ret);
                self.pc = a;
            }
            0x65 => {
                let a = self.f16();
                let b = self.f8();
                let (pcb, ret) = (self.pcb as u16, self.pc);
                self.push16(pcb);
                self.push16(ret);
                self.pc = a;
                self.pcb = b;
            }
            0x66 => {
                self.pc = self.pop16();
                self.pcb = self.pop16() as u8;
            }
            0x67 => {
                self.pc = self.pop16();
            }
            0x68 => {
                let v = self.f8();
                self.soft_int(v);
            }
            0x69 | 0x6A => {
                let a = self.f16();
                let b = if op == 0x6A { Some(self.f8()) } else { None };
                self.push_frame();
                self.ps &= !F_I;
                self.pc = a;
                if let Some(b) = b {
                    self.pcb = b;
                }
            }
            0x6B => {
                self.ps = self.pop16_ssp();
                self.pc = self.pop16_ssp();
                let v = self.pop16_ssp();
                self.pcb = v as u8;
                self.dtb = (v >> 8) as u8;
                let v = self.pop16_ssp();
                self.adb = v as u8;
                self.dpr = (v >> 8) as u8;
                let lo = self.pop16_ssp() as u32;
                let hi = self.pop16_ssp() as u32;
                self.acc = hi << 16 | lo;
            }
            0x6C => return self.bitop(),
            0x6D => return self.bad("MOVM (6D)"),
            0x6E => return self.strop(),
            0x6F => return self.op6f(),
            0x70..=0x78 => return self.eainst(op),
            0x79 => {
                let op2 = self.f8();
                let e = self.ea(op2, 2);
                self.set_rw(op2 >> 5, Self::ea_offset(e));
            }
            0x7A | 0x7E => {
                let op2 = self.f8();
                let e = self.ea(op2, 1);
                let v = self.ld8(e);
                let i = op2 >> 5;
                if op == 0x7E {
                    let r = self.r(i);
                    self.st8(e, r);
                } else {
                    self.nz8(v);
                }
                self.set_r(i, v);
            }
            0x7B | 0x7F => {
                let op2 = self.f8();
                let e = self.ea(op2, 2);
                let v = self.ld16(e);
                let i = op2 >> 5;
                if op == 0x7F {
                    let r = self.rw(i);
                    self.st16(e, r);
                } else {
                    self.nz16(v);
                }
                self.set_rw(i, v);
            }
            0x7C => {
                let op2 = self.f8();
                let e = self.ea(op2, 1);
                let v = self.r(op2 >> 5);
                self.st8(e, v);
                self.nz8(v);
            }
            0x7D => {
                let op2 = self.f8();
                let e = self.ea(op2, 2);
                let v = self.rw(op2 >> 5);
                self.st16(e, v);
                self.nz16(v);
            }
            0x80..=0x87 => {
                let v = self.r(op & 7);
                self.load_a(v as u16);
                self.nz8(v);
            }
            0x88..=0x8F => {
                let v = self.rw(op & 7);
                self.load_a(v);
                self.nz16(v);
            }
            0x90..=0x97 => {
                let v = self.al() as u8;
                self.set_r(op & 7, v);
                self.nz8(v);
            }
            0x98..=0x9F => {
                let v = self.al();
                self.set_rw(op & 7, v);
                self.nz16(v);
            }
            0xA0..=0xA7 => {
                let v = self.f8();
                self.set_r(op & 7, v);
                self.nz8(v);
            }
            0xA8..=0xAF => {
                let v = self.f16();
                self.set_rw(op & 7, v);
                self.nz16(v);
            }
            0xB0..=0xB7 => {
                let v = self.r(op & 7);
                self.load_a(v as i8 as u16);
                self.nz8(v);
            }
            0xB8..=0xCF => {
                let r = op & 7;
                let d = self.f8() as i8 as u16;
                let off = self.rw(r).wrapping_add(d);
                let a = (self.rwbank(r) as u32) << 16 | off as u32;
                match op {
                    0xB8..=0xBF => {
                        let v = self.r16(a);
                        self.load_a(v);
                        self.nz16(v);
                    }
                    0xC0..=0xC7 => {
                        let v = self.r8(a) as i8 as u16;
                        self.load_a(v);
                        self.nz16(v);
                    }
                    _ => {
                        let v = self.al();
                        self.w16(a, v);
                        self.nz16(v);
                    }
                }
            }
            0xD0..=0xDF => {
                self.load_a((op & 0x0F) as u16);
                self.flag(F_N, false);
                self.flag(F_Z, op & 0x0F == 0);
            }
            0xE0..=0xEF => {
                // CALLV #n: vector at PCB:FFFE - 2n
                let n = (op & 0x0F) as u32;
                let va = (self.pcb as u32) << 16 | (0xFFFE - 2 * n);
                let t = self.r16(va);
                let ret = self.pc;
                self.push16(ret);
                self.pc = t;
            }
            0xF0..=0xFF => {
                let t = self.rel();
                if self.cond(op & 0x0F) {
                    self.pc = t;
                    return 4;
                }
            }
        }
        3
    }

    fn cond(&self, c: u8) -> bool {
        let f = |b: u16| self.ps & b != 0;
        let (n, v, z, cy) = (f(F_N), f(F_V), f(F_Z), f(F_C));
        match c {
            0 => z,
            1 => !z,
            2 => cy,
            3 => !cy,
            4 => n,
            5 => !n,
            6 => v,
            7 => !v,
            8 => f(F_T),
            9 => !f(F_T),
            10 => n ^ v,
            11 => !(n ^ v),
            12 => (n ^ v) || z,
            13 => !(n ^ v) && !z,
            14 => cy || z,
            _ => !cy && !z,
        }
    }

    /// Operand address for the dir / io / addr16 forms of 0x40-0x5B.
    fn addr_for(&mut self, op: u8) -> u32 {
        match op {
            0x52 | 0x53 | 0x57 | 0x5A | 0x5B => {
                let a = self.f16();
                self.abs(a)
            }
            _ if op & 0x10 != 0 => self.f8() as u32, // io: bank 0, 00-FF
            _ => {
                let d = self.f8();
                self.dir(d)
            }
        }
    }

    fn bitop(&mut self) -> u32 {
        let op2 = self.f8();
        let bit = 1u8 << (op2 & 7);
        if op2 >= 0xF8 {
            // SBBS addr16:bp, rel
            let a = self.f16();
            let a = self.abs(a);
            let t = self.rel();
            let v = self.r8(a);
            self.w8(a, v | bit);
            self.flag(F_Z, v & bit == 0);
            if v & bit != 0 {
                self.pc = t;
            }
            return 6;
        }
        let a = match (op2 >> 3) & 3 {
            0 => self.f8() as u32,
            1 => {
                let d = self.f8();
                self.dir(d)
            }
            3 => {
                let a = self.f16();
                self.abs(a)
            }
            _ => return self.bad("bit operation"),
        };
        match op2 >> 5 {
            0 => {
                let v = self.r8(a);
                self.acc &= 0xFFFF_0000;
                if v & bit != 0 {
                    self.acc |= 0xFF;
                }
                self.nz8(self.acc as u8);
            }
            1 => {
                let v = self.r8(a);
                let set = self.acc & 0xFF != 0;
                self.w8(a, if set { v | bit } else { v & !bit });
                self.nz8(self.acc as u8);
            }
            2 => {
                let v = self.r8(a);
                self.w8(a, v & !bit);
            }
            3 => {
                let v = self.r8(a);
                self.w8(a, v | bit);
            }
            4 | 5 => {
                let t = self.rel();
                let v = self.r8(a) & bit != 0;
                self.flag(F_Z, !v);
                if v == (op2 >> 5 == 5) {
                    self.pc = t;
                }
            }
            _ => {
                // WBTS / WBTC: wait until the bit is set / clear
                let v = self.r8(a) & bit != 0;
                if v != (op2 >> 5 == 6) {
                    self.pending_pfx = self.pfx;
                    self.pc = self.op_pc as u16;
                }
            }
        }
        4
    }

    fn strop(&mut self) -> u32 {
        let op2 = self.f8();
        let mut n = 0u32;
        match op2 {
            0x00..=0x3F => {
                let dst = self.seg(op2 >> 2);
                let src = self.seg(op2);
                let (word, dec) = ((op2 >> 5) & 1 == 1, (op2 >> 4) & 1 == 1);
                let step: u16 = if word { 2 } else { 1 };
                loop {
                    let cnt = self.rw(0);
                    if cnt == 0 {
                        break;
                    }
                    let (mut d, mut s) = (self.ah(), self.al());
                    let sa = (src as u32) << 16 | s as u32;
                    let da = (dst as u32) << 16 | d as u32;
                    if word {
                        let v = self.r16(sa);
                        self.w16(da, v);
                    } else {
                        let v = self.r8(sa);
                        self.w8(da, v);
                    }
                    if dec {
                        d = d.wrapping_sub(step);
                        s = s.wrapping_sub(step);
                    } else {
                        d = d.wrapping_add(step);
                        s = s.wrapping_add(step);
                    }
                    self.acc = (d as u32) << 16 | s as u32;
                    self.set_rw(0, cnt - 1);
                    n += 1;
                }
            }
            0xC0..=0xC3 | 0xE0..=0xE3 => {
                let dst = self.seg(op2);
                let word = op2 >= 0xE0;
                loop {
                    let cnt = self.rw(0);
                    if cnt == 0 {
                        break;
                    }
                    let d = self.ah();
                    let da = (dst as u32) << 16 | d as u32;
                    if word {
                        let v = self.al();
                        self.w16(da, v);
                    } else {
                        let v = self.al() as u8;
                        self.w8(da, v);
                    }
                    let d = d.wrapping_add(if word { 2 } else { 1 });
                    self.acc = (d as u32) << 16 | self.al() as u32;
                    self.set_rw(0, cnt - 1);
                    n += 1;
                }
                if word { self.nz16(self.al()) } else { self.nz8(self.al() as u8) }
            }
            _ => return self.bad("string operation"),
        }
        6 + 8 * n
    }

    fn op6f(&mut self) -> u32 {
        let op2 = self.f8();
        match op2 {
            0x00..=0x04 => {
                let v = match op2 {
                    0 => self.dtb,
                    1 => self.adb,
                    2 => self.ssb,
                    3 => self.usb,
                    _ => self.dpr,
                };
                self.load_a(v as u16);
                self.nz8(v);
            }
            0x05 | 0x0D => {
                let a = self.abs(self.al());
                if op2 == 0x05 {
                    let v = self.r8(a);
                    self.set_al(v as u16);
                    self.nz8(v);
                } else {
                    let v = self.r16(a);
                    self.set_al(v);
                    self.nz16(v);
                }
            }
            0x06 => {
                let v = self.pcb;
                self.load_a(v as u16);
                self.nz8(v);
            }
            0x07 | 0x17 => {
                // ROLC A / RORC A (byte, through carry)
                let v = self.al() as u8;
                let c = self.ps & F_C != 0;
                let (r, out) = if op2 == 0x07 {
                    ((v << 1) | c as u8, v & 0x80 != 0)
                } else {
                    ((v >> 1) | (c as u8) << 7, v & 1 != 0)
                };
                self.set_al((self.al() & 0xFF00) | r as u16);
                self.flag(F_C, out);
                self.nz8(r);
            }
            0x0C | 0x0E | 0x0F | 0x1C | 0x1E | 0x1F | 0x2C | 0x2E | 0x2F => {
                let n = self.r(0) as u32;
                let kind = op2 & 3;
                match op2 >> 4 {
                    0 => {
                        let v = self.shift(self.al() as u32, n, 16, kind);
                        self.set_al(v as u16);
                    }
                    1 => {
                        self.acc = self.shift(self.acc, n, 32, kind);
                    }
                    _ => {
                        let v = self.shift(self.al() as u8 as u32, n, 8, kind);
                        self.set_al((self.al() & 0xFF00) | v as u16);
                    }
                }
                return 4 + n;
            }
            0x2D => {
                // NRML A, R0: normalise A, shift count to R0
                if self.acc == 0 {
                    self.set_r(0, 0);
                    self.flag(F_Z, true);
                } else {
                    let n = self.acc.leading_zeros();
                    self.acc <<= n;
                    self.set_r(0, n as u8);
                    self.flag(F_Z, false);
                }
            }
            0x10..=0x14 => {
                let v = self.al() as u8;
                match op2 {
                    0x10 => self.dtb = v,
                    0x11 => self.adb = v,
                    0x12 => self.ssb = v,
                    0x13 => self.usb = v,
                    _ => self.dpr = v,
                }
            }
            0x15 | 0x1D => {
                let a = self.abs(self.al());
                if op2 == 0x15 {
                    let v = self.ah() as u8;
                    self.w8(a, v);
                    self.nz8(v);
                } else {
                    let v = self.ah();
                    self.w16(a, v);
                    self.nz16(v);
                }
            }
            0x16 => {
                let a = self.abs(self.al());
                let v = self.r8(a) as i8 as u16;
                self.set_al(v);
                self.nz16(v);
            }
            0x20..=0x4F => {
                // @RLi + disp8 forms
                let i = (op2 >> 1) & 3;
                let d = self.f8() as i8 as u32;
                let a = self.rl(i).wrapping_add(d) & 0xFF_FFFF;
                match op2 {
                    0x20..=0x27 => {
                        let v = self.r8(a) as i8 as u16;
                        self.load_a(v);
                        self.nz16(v);
                    }
                    0x28..=0x2F => return self.bad("6F 28-2F"),
                    0x30..=0x37 => {
                        let v = self.al() as u8;
                        self.w8(a, v);
                        self.nz8(v);
                    }
                    0x38..=0x3F => {
                        let v = self.al();
                        self.w16(a, v);
                        self.nz16(v);
                    }
                    0x40..=0x47 => {
                        let v = self.r8(a);
                        self.load_a(v as u16);
                        self.nz8(v);
                    }
                    _ => {
                        let v = self.r16(a);
                        self.load_a(v);
                        self.nz16(v);
                    }
                }
            }
            _ => return self.bad("6F instruction"),
        }
        3
    }

    fn eainst(&mut self, op1: u8) -> u32 {
        let op2 = self.f8();
        let k = (op1 & 0x0F) | (op2 & 0xE0);
        // operand size for the ea, by instruction
        let size: u16 = match op1 {
            0x70 => match op2 >> 5 {
                2 => 2,
                7 => 1,
                _ => 4,
            },
            0x71 => match op2 >> 5 {
                0..=5 => 4,
                6 => 1,
                _ => 2,
            },
            0x72 | 0x74 | 0x75 => 1,
            0x73 | 0x76 | 0x77 => 2,
            _ => {
                if (op2 >> 5) & 1 == 1 { 2 } else { 1 }
            }
        };
        let e = self.ea(op2, size);
        match k {
            0x00 | 0x20 | 0x60 | 0x80 | 0xA0 | 0xC0 => {
                let v = self.ld32(e);
                let a = self.acc;
                match k {
                    0x00 => self.acc = self.add32(a, v),
                    0x20 => self.acc = self.sub32(a, v),
                    0x60 => {
                        self.sub32(a, v);
                    }
                    0x80 => {
                        self.acc = a & v;
                        self.logic32(self.acc);
                    }
                    0xA0 => {
                        self.acc = a | v;
                        self.logic32(self.acc);
                    }
                    _ => {
                        self.acc = a ^ v;
                        self.logic32(self.acc);
                    }
                }
            }
            0x40 => {
                let v = self.ld16(e);
                let imm = self.f16();
                let t = self.rel();
                self.sub16(v, imm);
                if self.ps & F_Z == 0 {
                    self.pc = t;
                }
            }
            0xE0 => {
                let v = self.ld8(e);
                let imm = self.f8();
                let t = self.rel();
                self.sub8(v, imm);
                if self.ps & F_Z == 0 {
                    self.pc = t;
                }
            }
            0x01 | 0x21 => {
                let v = self.ld32(e);
                if k == 0x21 {
                    let (pcb, ret) = (self.pcb as u16, self.pc);
                    self.push16(pcb);
                    self.push16(ret);
                }
                self.pc = v as u16;
                self.pcb = (v >> 16) as u8;
            }
            0x41 | 0x61 => {
                let v = self.ld32(e);
                let r = if k == 0x41 { self.inc(v, 32) } else { self.dec(v, 32) };
                self.st32(e, r);
            }
            0x81 => {
                let v = self.ld32(e);
                self.acc = v;
                self.nz32(v);
            }
            0xA1 => {
                let v = self.acc;
                self.st32(e, v);
                self.nz32(v);
            }
            0xC1 => {
                let v = self.f8();
                self.st8(e, v);
            }
            0xE1 => {
                self.load_a(Self::ea_offset(e));
            }
            0x02 | 0x22 => {
                let v = self.ld8(e);
                let c = self.ps & F_C != 0;
                let (r, out) = if k == 0x02 {
                    ((v << 1) | c as u8, v & 0x80 != 0)
                } else {
                    ((v >> 1) | (c as u8) << 7, v & 1 != 0)
                };
                self.st8(e, r);
                self.flag(F_C, out);
                self.nz8(r);
            }
            0x42 | 0x62 => {
                let v = self.ld8(e) as u32;
                let r = if k == 0x42 { self.inc(v, 8) } else { self.dec(v, 8) };
                self.st8(e, r as u8);
            }
            0x82 => {
                let v = self.ld8(e);
                self.load_a(v as u16);
                self.nz8(v);
            }
            0xA2 => {
                let v = self.al() as u8;
                self.st8(e, v);
                self.nz8(v);
            }
            0xC2 => {
                let v = self.ld8(e);
                self.load_a(v as i8 as u16);
                self.nz8(v);
            }
            0xE2 => {
                let v = self.ld8(e);
                let a = self.al() as u8;
                self.st8(e, a);
                self.set_al(v as u16);
            }
            0x03 => {
                self.pc = self.ld16(e);
            }
            0x23 => {
                let t = self.ld16(e);
                let ret = self.pc;
                self.push16(ret);
                self.pc = t;
            }
            0x43 | 0x63 => {
                let v = self.ld16(e) as u32;
                let r = if k == 0x43 { self.inc(v, 16) } else { self.dec(v, 16) };
                self.st16(e, r as u16);
            }
            0x83 => {
                let v = self.ld16(e);
                self.load_a(v);
                self.nz16(v);
            }
            0xA3 => {
                let v = self.al();
                self.st16(e, v);
                self.nz16(v);
            }
            0xC3 => {
                let v = self.f16();
                self.st16(e, v);
            }
            0xE3 => {
                let v = self.ld16(e);
                let a = self.al();
                self.st16(e, a);
                self.set_al(v);
            }
            // 8-bit arithmetic with A
            0x04 | 0x24 | 0x44 | 0x64 | 0x84 | 0xA4 | 0xC4 => {
                let v = self.ld8(e);
                let a = self.al() as u8;
                match k {
                    0x04 => {
                        let r = self.add8(a, v);
                        self.set_al(r as u16)
                    }
                    0x24 => {
                        let r = self.sub8(a, v);
                        self.set_al(r as u16)
                    }
                    0x44 => {
                        let r = self.arith(a as u32, v as u32, self.carry(), false, 8);
                        self.set_al(r as u16)
                    }
                    0x64 => {
                        self.sub8(a, v);
                    }
                    0x84 => {
                        self.acc &= v as u32 | 0xFFFF_FF00;
                        self.logic8(self.acc as u8)
                    }
                    0xA4 => {
                        self.acc |= v as u32;
                        self.logic8(self.acc as u8)
                    }
                    _ => {
                        self.acc ^= v as u32;
                        self.logic8(self.acc as u8)
                    }
                }
            }
            0xE4 => {
                let t = self.rel();
                let v = self.ld8(e) as u32;
                let r = self.dec(v, 8);
                self.st8(e, r as u8);
                if r != 0 {
                    self.pc = t;
                }
            }
            0x05 | 0x25 | 0x85 | 0xA5 | 0xC5 => {
                let v = self.ld8(e);
                let a = self.al() as u8;
                let r = match k {
                    0x05 => self.add8(v, a),
                    0x25 => self.sub8(v, a),
                    0x85 => {
                        let r = v & a;
                        self.logic8(r);
                        r
                    }
                    0xA5 => {
                        let r = v | a;
                        self.logic8(r);
                        r
                    }
                    _ => {
                        let r = v ^ a;
                        self.logic8(r);
                        r
                    }
                };
                self.st8(e, r);
            }
            0x45 => {
                let v = self.ld8(e);
                let r = self.arith(self.al() as u8 as u32, v as u32, self.carry(), true, 8);
                self.set_al(r as u16);
            }
            0x65 => {
                let v = self.ld8(e);
                let r = self.sub8(0, v);
                self.st8(e, r);
            }
            0xE5 => {
                let r = !self.ld8(e);
                self.st8(e, r);
                self.logic8(r);
            }
            // 16-bit arithmetic with A
            0x06 | 0x26 | 0x46 | 0x66 | 0x86 | 0xA6 | 0xC6 => {
                let v = self.ld16(e);
                let a = self.al();
                match k {
                    0x06 => {
                        let r = self.add16(a, v);
                        self.set_al(r)
                    }
                    0x26 => {
                        let r = self.sub16(a, v);
                        self.set_al(r)
                    }
                    0x46 => {
                        let r = self.arith(a as u32, v as u32, self.carry(), false, 16);
                        self.set_al(r as u16)
                    }
                    0x66 => {
                        self.sub16(a, v);
                    }
                    0x86 => {
                        self.set_al(a & v);
                        self.logic16(a & v)
                    }
                    0xA6 => {
                        self.set_al(a | v);
                        self.logic16(a | v)
                    }
                    _ => {
                        self.set_al(a ^ v);
                        self.logic16(a ^ v)
                    }
                }
            }
            0xE6 => {
                let t = self.rel();
                let v = self.ld16(e) as u32;
                let r = self.dec(v, 16);
                self.st16(e, r as u16);
                if r != 0 {
                    self.pc = t;
                }
            }
            0x07 | 0x27 | 0x87 | 0xA7 | 0xC7 => {
                let v = self.ld16(e);
                let a = self.al();
                let r = match k {
                    0x07 => self.add16(v, a),
                    0x27 => self.sub16(v, a),
                    0x87 => {
                        self.logic16(v & a);
                        v & a
                    }
                    0xA7 => {
                        self.logic16(v | a);
                        v | a
                    }
                    _ => {
                        self.logic16(v ^ a);
                        v ^ a
                    }
                };
                self.st16(e, r);
            }
            0x47 => {
                let v = self.ld16(e);
                let r = self.arith(self.al() as u32, v as u32, self.carry(), true, 16);
                self.set_al(r as u16);
            }
            0x67 => {
                let v = self.ld16(e);
                let r = self.sub16(0, v);
                self.st16(e, r);
            }
            0xE7 => {
                let r = !self.ld16(e);
                self.st16(e, r);
                self.logic16(r);
            }
            // multiply / divide
            0x08 => {
                let v = self.ld8(e) as u16;
                let r = v * (self.al() as u8 as u16);
                self.set_al(r);
            }
            0x28 => {
                let v = self.ld16(e) as u32;
                self.acc = v * self.al() as u32;
            }
            0x88 => {
                let d = self.ld8(e) as u16;
                self.flag(F_C, false);
                self.flag(F_V, false);
                if d == 0 {
                    self.flag(F_C, true);
                    self.flag(F_V, true);
                } else {
                    let (q, r) = (self.al() / d, self.al() % d);
                    if q > 0xFF {
                        self.flag(F_V, true);
                    } else {
                        self.set_al(q);
                        self.st8(e, r as u8);
                    }
                }
                return 20;
            }
            0xA8 => {
                let d = self.ld16(e) as u32;
                self.flag(F_C, false);
                self.flag(F_V, false);
                if d == 0 {
                    self.flag(F_C, true);
                    self.flag(F_V, true);
                } else {
                    let (q, r) = (self.acc / d, self.acc % d);
                    if q > 0xFFFF {
                        self.flag(F_V, true);
                    } else {
                        self.set_al(q as u16);
                        self.st16(e, r as u16);
                    }
                }
                return 24;
            }
            _ => return self.bad("ea instruction"),
        }
        4
    }
}
