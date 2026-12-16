//! The display link as log lines: raw bytes grouped as the relay Nano's
//! sniffer prints them (`LCD| C80 D20 ...`), and the 12-character text
//! line when it changes (`LCD "  TAPE PLAY "`).

use crate::board::MHZ;

pub struct LcdLog {
    tokens: Vec<String>,
    last_byte: u64,
    text: [u8; 12],
    shown: [u8; 12],
    addr: u8,
    cgram: bool,
    /// when the text last changed (it is printed once it has held 100 ms,
    /// as the firmware keeps the link busy redrawing the custom glyphs)
    changed_at: u64,
    pending: [u8; 12],
}

impl Default for LcdLog {
    fn default() -> Self {
        Self::new()
    }
}

impl LcdLog {
    pub fn new() -> LcdLog {
        LcdLog { tokens: vec![], last_byte: 0, text: [b' '; 12], shown: [b' '; 12], addr: 0x80, cgram: false, changed_at: 0, pending: [b' '; 12] }
    }

    /// A byte on the link at `now` (16 MHz units): RS, and AC for a
    /// custom-glyph address.
    pub fn byte(&mut self, b: u8, rs: bool, ac: bool, now: u64) {
        self.tokens.push(format!("{}{:02X}", if ac { 'G' } else if rs { 'D' } else { 'C' }, b));
        self.last_byte = now;
        if ac {
            self.cgram = true;
        } else if !rs {
            if b == 0x01 {
                self.text = [b' '; 12];
            }
            if b & 0x80 != 0 {
                self.addr = b;
                self.cgram = false;
            }
        } else if !self.cgram {
            if (0x80..0x8C).contains(&self.addr) {
                self.text[(self.addr - 0x80) as usize] = if (0x20..0x7F).contains(&b) { b } else { b'?' };
            }
            self.addr = self.addr.wrapping_add(1);
        }
    }

    /// The text line, once it has changed and settled (or `force`).
    pub fn text_line(&mut self, now: u64, force: bool) -> Option<String> {
        let quiet = now - self.last_byte >= 30_000 * MHZ;
        if self.text != self.pending {
            self.pending = self.text;
            self.changed_at = now;
        }
        let held = now - self.changed_at >= 100_000 * MHZ;
        if self.text != self.shown && (quiet || force || held) {
            self.shown = self.text;
            return Some(format!("LCD \"{}\"", String::from_utf8_lossy(&self.text)));
        }
        None
    }

    /// Lines due at `now`: grouped raw bytes, then the text if it changed.
    pub fn flush(&mut self, now: u64, force: bool) -> Vec<String> {
        let mut v = Vec::new();
        let quiet = now - self.last_byte >= 30_000 * MHZ;
        if !self.tokens.is_empty() && (quiet || force || self.tokens.len() >= 24) {
            v.push(format!("LCD| {}", self.tokens.join(" ")));
            self.tokens.clear();
        }
        v.extend(self.text_line(now, force));
        v
    }
}
