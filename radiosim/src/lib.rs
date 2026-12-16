//! radiosim: a simulator for the RX-8 head unit: its MB90F549G (from
//! f2mc16_emulator) and the parts around it (control panel, information display link, MD deck on the bus).

pub mod board;
pub mod cli;
#[cfg(feature = "gui")]
pub mod gui;
pub mod lcdlog;
pub use f2mc16_emulator::{cpu, flash};
pub mod climate;
pub mod deck;
pub mod i2c;
pub mod rds;

/// Panel key bits (the firmware's logical key mask), with the names found
/// by pressing them in the simulator and on the bench and from the
/// firmware's key tables (tun_key_actions: 16 TA, 17 auto-memory, 18 AF,
/// 19 PTY; src_key_tab: 10 selects the CD source). 18 and 19 are only on
/// the RDS unit's panel (variant 4).
pub const KEYS: &[(u32, &str)] = &[
    (0, "POWER"), (1, "AUDIO"), (2, "1"), (3, "2"), (4, "3"), (5, "4"), (6, "5"), (7, "6"),
    (8, "FM"), (9, "AM"), (10, "CD src"), (11, "MD/TAPE"), (12, "CD"), (13, "SEEK \u{25b2}"), (14, "SEEK \u{25bc}"),
    (15, "SCAN"), (16, "TA"), (17, "AUTO-M"), (18, "AF"), (19, "PTY"), (20, "CLK"), (21, "SET"),
    (22, "DISP"), (23, "key 23"),
];

/// Panel knobs: the frame nibble each one's movement goes in (see Board::turn).
pub const KNOB_CLIMATE1: usize = 0;
pub const KNOB_CLIMATE2: usize = 1;
pub const KNOB_AUDIO: usize = 2;
pub const KNOB_VOLUME: usize = 3;
