//! RDS as the radio receives it: the tuner's RDS demodulator (an LC72723
//! on this board) gives the MCU a bit clock on P92 (INT2, falling edge,
//! ELVR = 0xFFFF) and the data on P31. The firmware does everything else
//! in software: block sync from the syndromes, then groups 0A/0B (PS name,
//! TP/TA, PTY, AF lists), 14A (EON) and 15B (rds_bit_in, 0xFE6799, and the
//! af module). This module builds that bit stream for the station the
//! tuner is on, at 1187.5 bit/s: 104-bit groups of four 26-bit blocks, each
//! 16 data bits and a 10-bit check word plus the block's offset word.

/// What a station broadcasts over RDS.
#[derive(Clone, Debug)]
pub struct Station {
    pub pi: u16,
    pub ps: [u8; 8],
    /// programme type, 0-31 (European list: 1 News, 4 Sport, 10 Pop M, ...)
    pub pty: u8,
    /// traffic programme: the station carries traffic announcements
    pub tp: bool,
    /// traffic announcement on air now
    pub ta: bool,
    /// alternative frequencies, FM in 10 kHz units (9760 = 97.60 MHz)
    pub af: Vec<u32>,
    /// other networks this station carries EON information for, by PI
    pub eon: Vec<u16>,
    /// bit errors per 10000 bits, for a weak signal (0: clean)
    pub ber: u32,
}

impl Station {
    /// Parse `PI:PS[:PTY][:tp][:ta][:af=F/F/...][:eon=PI/PI][:ber=N]`, e.g.
    /// `C201:SIM FM:10:tp:af=88.1/97.6`; `ber=N` flips N bits in 10000 at
    /// random, as on a weak signal.
    pub fn parse(s: &str) -> Result<Station, String> {
        let mut it = s.split(':');
        let pi = u16::from_str_radix(it.next().unwrap_or(""), 16).map_err(|_| format!("bad PI in {s:?}"))?;
        let name = it.next().ok_or_else(|| format!("no PS name in {s:?}"))?;
        let mut st = Station { pi, ps: ps8(name), pty: 0, tp: false, ta: false, af: vec![], eon: vec![], ber: 0 };
        for f in it {
            match f {
                "tp" => st.tp = true,
                "ta" => st.ta = true,
                _ if f.starts_with("af=") => {
                    for x in f[3..].split('/') {
                        st.af.push(parse_fm(x).ok_or_else(|| format!("bad AF {x:?}"))?);
                    }
                }
                _ if f.starts_with("ber=") => {
                    st.ber = f[4..].parse().map_err(|_| format!("bad ber in {s:?}"))?;
                }
                _ if f.starts_with("eon=") => {
                    for x in f[4..].split('/') {
                        st.eon.push(u16::from_str_radix(x, 16).map_err(|_| format!("bad EON PI {x:?}"))?);
                    }
                }
                _ => st.pty = f.parse().map_err(|_| format!("bad field {f:?} in {s:?}"))?,
            }
        }
        Ok(st)
    }
}

/// A frequency given as MHz on FM (98.1) or kHz on MW (909), in the
/// simulator's units: FM in 10 kHz, MW in kHz.
pub fn parse_freq(x: &str) -> Option<u32> {
    let f: f64 = x.trim().parse().ok()?;
    Some(if f < 200.0 { (f * 100.0).round() as u32 } else { f as u32 })
}

fn parse_fm(x: &str) -> Option<u32> {
    parse_freq(x).filter(|&f| (8750..=10800).contains(&f))
}

/// An 8-character PS name, padded with spaces.
pub fn ps8(name: &str) -> [u8; 8] {
    let mut ps = [b' '; 8];
    for (d, c) in ps.iter_mut().zip(name.bytes()) {
        *d = c;
    }
    ps
}

/// The AF code of an FM frequency: 1 = 87.6 MHz ... 204 = 107.9 MHz.
fn af_code(f: u32) -> u16 {
    ((f.saturating_sub(8750)) / 10).clamp(1, 204) as u16
}

const OFFSET_A: u16 = 0x0FC;
const OFFSET_B: u16 = 0x198;
const OFFSET_C: u16 = 0x168;
const OFFSET_C2: u16 = 0x350; // C', block 3 of a B-version group
const OFFSET_D: u16 = 0x1B4;

/// The 10-bit check word of a 16-bit block: the remainder of m(x)·x^10 by
/// g(x) = x^10 + x^8 + x^7 + x^5 + x^4 + x^3 + 1.
fn crc(m: u16) -> u16 {
    let mut r: u32 = (m as u32) << 10;
    for i in (10..26).rev() {
        if r & (1 << i) != 0 {
            r ^= 0x5B9 << (i - 10);
        }
    }
    r as u16
}

fn block(data: u16, offset: u16) -> u32 {
    (data as u32) << 10 | (crc(data) ^ offset) as u32
}

/// Builds groups and hands out their bits one by one.
pub struct Encoder {
    bits: u128,
    left: u8,
    seg: u8,
    af_pos: usize,
    noise: u32,
    groups: u32,
    eon_pos: usize,
}

impl Default for Encoder {
    fn default() -> Self {
        Encoder { bits: 0, left: 0, seg: 0, af_pos: 0, noise: 0x1234_5678, groups: 0, eon_pos: 0 }
    }
}

impl Encoder {
    /// Whether the next bit starts a new group (the caller then passes
    /// the networks the station's EON refers to).
    pub fn group_start(&self) -> bool {
        self.left == 0
    }

    /// The next bit for the station being received (`None`: no RDS, so the
    /// demodulator puts out noise). `others` are the stations of the
    /// networks in its EON list, each with all its frequencies as AFs; it
    /// is only looked at when a group starts.
    pub fn next_bit(&mut self, st: Option<&Station>, others: &[Station]) -> bool {
        if self.left == 0 {
            match st {
                Some(s) => {
                    self.groups = self.groups.wrapping_add(1);
                    let on_ta = others.iter().find(|o| o.ta);
                    self.bits = if let (Some(o), true) = (on_ta, self.groups % 2 == 0) {
                        // an announcement on another network: 14B, often
                        self.group_14b(s, o)
                    } else if !others.is_empty() && self.groups % 5 == 0 {
                        let o = &others[self.eon_pos / 5 % others.len()];
                        let v = (self.eon_pos % 5) as u16;
                        self.eon_pos += 1;
                        self.group_14a(s, o, v)
                    } else {
                        self.group_0a(s)
                    };
                    self.left = 104;
                }
                None => {
                    self.noise ^= self.noise << 13;
                    self.noise ^= self.noise >> 17;
                    self.noise ^= self.noise << 5;
                    return self.noise & 1 != 0;
                }
            }
        }
        self.left -= 1;
        let bit = self.bits >> self.left & 1 != 0;
        match st {
            Some(s) if s.ber > 0 => {
                self.noise ^= self.noise << 13;
                self.noise ^= self.noise >> 17;
                self.noise ^= self.noise << 5;
                bit ^ (self.noise % 10000 < s.ber)
            }
            _ => bit,
        }
    }

    /// Start a fresh group (after a retune the decoder resyncs anyway).
    pub fn reset(&mut self) {
        self.left = 0;
    }

    /// Group 14A (EON) for another network `o`: variants 0-3 carry its PS
    /// name, variant 4 its AF list (method A, count first).
    fn group_14a(&mut self, s: &Station, o: &Station, v: u16) -> u128 {
        let b = 14 << 12 | (s.tp as u16) << 10 | (s.pty as u16 & 31) << 5 | (o.tp as u16) << 4 | v;
        let c = if v < 4 {
            (o.ps[2 * v as usize] as u16) << 8 | o.ps[2 * v as usize + 1] as u16
        } else {
            let code = |i: usize| o.af.get(i).map_or(205, |&f| af_code(f));
            (224 + o.af.len().min(25) as u16) << 8 | code(0)
        };
        Self::pack(s.pi, b, c, OFFSET_C, o.pi)
    }

    /// Group 14B: the other network's TP and TA, sent while it has an
    /// announcement on air.
    fn group_14b(&mut self, s: &Station, o: &Station) -> u128 {
        let b = 14 << 12 | 1 << 11 | (s.tp as u16) << 10 | (s.pty as u16 & 31) << 5 | (o.tp as u16) << 4 | (o.ta as u16) << 3;
        Self::pack(s.pi, b, s.pi, OFFSET_C2, o.pi)
    }

    fn pack(a: u16, b: u16, c: u16, c_off: u16, d: u16) -> u128 {
        (block(a, OFFSET_A) as u128) << 78
            | (block(b, OFFSET_B) as u128) << 52
            | (block(c, c_off) as u128) << 26
            | block(d, OFFSET_D) as u128
    }

    /// Group 0A: PI; type 0, TP, PTY, TA, music, DI bit, segment; an AF
    /// pair; two PS characters. The AF list goes out as method A: the
    /// count (224 + n) with the first AF, then the rest in pairs.
    fn group_0a(&mut self, s: &Station) -> u128 {
        let seg = self.seg as u16;
        self.seg = (self.seg + 1) % 4;
        let b = (s.tp as u16) << 10 | (s.pty as u16 & 31) << 5 | (s.ta as u16) << 4 | 1 << 3 | seg;
        let c = if s.af.is_empty() {
            0xE0CD // no AFs: count 0, filler
        } else {
            let n = s.af.len();
            let pairs = 1 + (n - 1).div_ceil(2);
            let p = self.af_pos % pairs;
            if seg == 3 {
                self.af_pos += 1;
            }
            let code = |i: usize| s.af.get(i).map_or(205, |&f| af_code(f)); // 205 = filler
            if p == 0 {
                (224 + n as u16) << 8 | code(0)
            } else {
                code(2 * p - 1) << 8 | code(2 * p)
            }
        };
        let d = (s.ps[2 * seg as usize] as u16) << 8 | s.ps[2 * seg as usize + 1] as u16;
        Self::pack(s.pi, b, c, OFFSET_C, d)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn check_words() {
        assert_eq!(crc(0), 0);
        // a valid block with its offset removed divides by g(x)
        let v = block(0xC201, OFFSET_A) ^ OFFSET_A as u32;
        let mut r = v;
        for i in (10..26).rev() {
            if r & (1 << i) != 0 {
                r ^= 0x5B9 << (i - 10);
            }
        }
        assert_eq!(r & 0x3FF, 0);
    }

    #[test]
    fn parse_station() {
        let s = Station::parse("C201:SIM FM:10:tp:af=88.1/97.6").unwrap();
        assert_eq!(s.pi, 0xC201);
        assert_eq!(&s.ps, b"SIM FM  ");
        assert_eq!((s.pty, s.tp, s.ta), (10, true, false));
        assert_eq!(s.af, vec![8810, 9760]);
        assert_eq!(af_code(8810), 6);
    }
}
