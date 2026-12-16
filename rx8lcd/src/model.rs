//! The information display's JRC NJU6623 controller, as far as the radio uses
//! it.
//!
//! - DDRAM 0x80-0x8B: the 12 visible characters. 0x8C / 0x8D are hidden; the
//!   custom characters placed there drive the clock-hour and temperature digits.
//! - Icon RAM 0x90-0x9D: 5 bits each, one per icon or segment (ICONS below).
//! - CGRAM: 32 custom characters of 7 rows x 5 columns, addressed with AC high
//!   (the radio's G byte; row = (G >> 3) * 7). Codes 0x00-0x1F show them.

/// (address, bit, name), from the project wiki's icon table and photos.
pub const ICONS: &[(u8, u8, &str)] = &[
    (0x90, 0x01, "mM c"), (0x90, 0x02, "mM d"), (0x90, 0x04, "min point"), (0x90, 0x08, "Mm c"), (0x90, 0x10, "Mm d"),
    (0x91, 0x01, "mM f"), (0x91, 0x02, "mM a"), (0x91, 0x04, "mM b"), (0x91, 0x08, "mM g"), (0x91, 0x10, "L divider"),
    (0x92, 0x01, "Mm f"), (0x92, 0x02, "Mm a"), (0x92, 0x04, "Mm b"), (0x92, 0x08, "Mm g"), (0x92, 0x10, "mM e"),
    (0x93, 0x04, "clock colon"), (0x93, 0x08, "Mm e"), (0x93, 0x10, "CD IN"),
    (0x94, 0x10, "MD IN"),
    (0x95, 0x01, "DOLBY"), (0x95, 0x10, "ST"),
    (0x96, 0x01, "AF"), (0x96, 0x02, "AMB"), (0x96, 0x04, "thermo"), (0x96, 0x08, "degF"), (0x96, 0x10, "degC"),
    (0x97, 0x01, "car"), (0x97, 0x02, "PTY"), (0x97, 0x04, "fresh"), (0x97, 0x08, "recirc"), (0x97, 0x10, "AUTO"),
    (0x98, 0x01, "fan4"), (0x98, 0x02, "RPT"), (0x98, 0x04, "fan5"), (0x98, 0x08, "A/C"), (0x98, 0x10, "ECO"),
    (0x99, 0x02, "fan base"), (0x99, 0x04, "fan1"), (0x99, 0x08, "fan2"), (0x99, 0x10, "fan3"),
    (0x9A, 0x01, "AUTO-M"), (0x9A, 0x02, "TP"), (0x9A, 0x04, "TA"), (0x9A, 0x08, "RDM"), (0x9A, 0x10, "point 10-11"),
    (0x9B, 0x02, "fan7"), (0x9B, 0x04, "primes"), (0x9B, 0x08, "R divider"), (0x9B, 0x10, "point 11-12"),
    (0x9C, 0x01, "seated man"), (0x9C, 0x02, "front demist"), (0x9C, 0x04, "feet"), (0x9D, 0x02, "temp point"),
    (0x9D, 0x04, "face"), (0x9D, 0x08, "fan6"), (0x9D, 0x10, "text colon"),
];

/// 7-segment digits driven by a custom character: (name, DDRAM address, column mask).
const DIGIT_COLS: &[(&str, u8, u8)] =
    &[("H1", 0x8C, 0x10), ("H2", 0x8C, 0x08), ("T1", 0x8C, 0x01), ("T2", 0x8D, 0x04), ("T3", 0x8D, 0x02)];
/// CGRAM row 0..6 -> segment letter.
const SEG_ROWS: &[u8; 7] = b"afbgecd";

/// Lit segments of a 7-segment digit, bit n = segment b'a' + n.
#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub struct Segs(pub u8);

impl Segs {
    pub fn has(self, s: u8) -> bool {
        self.0 >> (s - b'a') & 1 != 0
    }
}

#[derive(Clone, PartialEq, Eq)]
pub struct Nju6623 {
    pub ddram: [u8; 16],
    pub icons: [u8; 16],
    pub cgram: [[u8; 7]; 32],
    pub addr: u8,
    /// CGRAM row pointer while writing custom characters
    pub cg: Option<usize>,
    pub on: bool,
    pub contrast: u8,
}

impl Default for Nju6623 {
    fn default() -> Self {
        Nju6623 { ddram: [0x20; 16], icons: [0; 16], cgram: [[0; 7]; 32], addr: 0x80, cg: None, on: true, contrast: 0 }
    }
}

impl Nju6623 {
    /// One byte from the link: kind 'C' command (RS low), 'D' data (RS high),
    /// 'G' CGRAM address (AC high).
    pub fn feed(&mut self, kind: char, b: u8) {
        match kind {
            'G' => self.cg = Some((b as usize >> 3) * 7),
            'C' => {
                if b & 0x80 != 0 {
                    self.addr = b;
                    self.cg = None;
                } else if b == 0x01 {
                    self.ddram = [0x20; 16];
                    self.addr = 0x80;
                    self.cg = None;
                } else if b == 0x02 {
                    self.addr = 0x80;
                } else if b & 0xF8 == 0x08 {
                    self.on = b & 0x04 != 0;
                } else if b & 0xF0 == 0x40 {
                    self.contrast = b & 0x0F;
                }
            }
            _ => {
                if let Some(cg) = self.cg.as_mut() {
                    if *cg < 32 * 7 {
                        self.cgram[*cg / 7][*cg % 7] = b & 0x1F;
                    }
                    *cg += 1;
                } else {
                    match self.addr {
                        0x80..=0x8F => self.ddram[(self.addr - 0x80) as usize] = b,
                        0x90..=0x9F => self.icons[(self.addr - 0x90) as usize] = b & 0x1F,
                        _ => {}
                    }
                    self.addr = self.addr.wrapping_add(1);
                }
            }
        }
    }

    /// Feed a sniffer line (`... LCD| C80 D20 G08 ...`). Returns false if the
    /// line has no display bytes.
    pub fn feed_line(&mut self, line: &str) -> bool {
        let Some((_, rest)) = line.split_once("LCD|") else { return false };
        for tok in rest.split_whitespace() {
            let b = tok.as_bytes();
            if b.len() == 3 && matches!(b[0], b'C' | b'D' | b'G') {
                if let Ok(v) = u8::from_str_radix(&tok[1..], 16) {
                    self.feed(b[0] as char, v);
                }
            }
        }
        true
    }

    pub fn icon(&self, name: &str) -> bool {
        ICONS
            .iter()
            .find(|i| i.2 == name)
            .map(|&(a, bit, _)| self.icons[(a - 0x90) as usize] & bit != 0)
            .unwrap_or_else(|| panic!("unknown icon {name}"))
    }

    pub fn text(&self) -> String {
        self.ddram[..12].iter().map(|&c| if (0x20..0x7F).contains(&c) { c as char } else { '?' }).collect()
    }

    /// A digit drawn from a custom character ("H1", "H2", "T1"-"T3").
    pub fn digit(&self, key: &str) -> Segs {
        let &(_, a, col) = DIGIT_COLS.iter().find(|d| d.0 == key).expect("digit");
        let rows = self.cgram[(self.ddram[(a - 0x80) as usize] & 0x1F) as usize];
        let mut s = 0;
        for (r, &seg) in SEG_ROWS.iter().enumerate() {
            if rows[r] & col != 0 {
                s |= 1 << (seg - b'a');
            }
        }
        Segs(s)
    }

    /// A minute digit drawn from icon bits ("Mm" tens, "mM" units).
    pub fn minute_digit(&self, which: &str) -> Segs {
        let mut s = 0;
        for seg in b'a'..=b'g' {
            let name = format!("{} {}", which, seg as char);
            if ICONS.iter().any(|i| i.2 == name) && self.icon(&name) {
                s |= 1 << (seg - b'a');
            }
        }
        Segs(s)
    }

    /// Whether two states look the same on the glass (ignores the write
    /// pointers, which move while a refresh streams in).
    pub fn same_screen(&self, o: &Self) -> bool {
        self.on == o.on && self.ddram == o.ddram && self.icons == o.icons && self.cgram == o.cgram
    }

    pub fn icon_hex(&self) -> String {
        self.icons[..14].iter().map(|b| format!("{:02X}", b)).collect::<Vec<_>>().join(" ")
    }
}

/// 5 x 7 character font, codes 0x20-0x7E: 5 column bytes each, bit 0 = top
/// row (the usual HD44780-style dot font; the NJU6623's own ROM may differ).
const FONT5X7: &str = concat!(
    "0000000000 00005f0000 0007000700 147f147f14 242a7f2a12 2313086462 3649552250 0005030000",
    "001c224100 0041221c00 082a1c2a08 08083e0808 0050300000 0808080808 0060600000 2010080402",
    "3e5149453e 00427f4000 4261514946 2141454b31 1814127f10 2745454539 3c4a494930 0171090503",
    "3649494936 064949291e 0036360000 0056360000 0814224100 1414141414 0041221408 0201510906",
    "324979413e 7e1111117e 7f49494936 3e41414122 7f4141221c 7f49494941 7f09090101 3e4149497a",
    "7f0808087f 00417f4100 2040413f01 7f08142241 7f40404040 7f020c027f 7f0408107f 3e4141413e",
    "7f09090906 3e4151215e 7f09192946 4649494931 01017f0101 3f4040403f 1f2040201f 3f4038403f",
    "6314081463 0708700807 6151494543 007f414100 0204081020 0041417f00 0402010204 4040404040",
    "0001020400 2054545478 7f48444438 3844444420 384444487f 3854545418 087e090102 0c5252523e",
    "7f08040478 00447d4000 2040443d00 7f10284400 00417f4000 7c04180478 7c08040478 3844444438",
    "7c14141408 081414187c 7c08040408 4854545420 043f444020 3c4040207c 1c2040201c 3c4030403c",
    "4428102844 0c5050503c 4464544c44 0008364100 00007f0000 0041360800 08082a1c08",
);

/// 7 row bitmaps (bit 4 = left column) of a ROM character.
pub fn glyph_rows(code: u8) -> [u8; 7] {
    let code = if (0x20..=0x7E).contains(&code) { code } else { b'?' };
    let hex: Vec<u8> = FONT5X7.bytes().filter(|c| !c.is_ascii_whitespace()).collect();
    let i = (code - 0x20) as usize * 10;
    let cols: Vec<u8> =
        (0..5).map(|c| u8::from_str_radix(std::str::from_utf8(&hex[i + 2 * c..i + 2 * c + 2]).unwrap(), 16).unwrap()).collect();
    let mut rows = [0u8; 7];
    for (r, row) in rows.iter_mut().enumerate() {
        for (c, col) in cols.iter().enumerate() {
            if col >> r & 1 != 0 {
                *row |= 0x10 >> c;
            }
        }
    }
    rows
}
