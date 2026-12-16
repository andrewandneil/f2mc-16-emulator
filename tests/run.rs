// A small test program: sends 32 x 0x55, then FC0000-FFFFFF in 256-byte
// blocks ('B', bank, address bits 15-8, data, 16-bit sum) out of UART1 at
// 15625 baud (from f2mc-16-dumper's assembly version). Position-independent
// within a bank: branches are relative and CALLs are 16-bit.
use f2mc16_emulator::{Emulator, Mcu};

const PROGRAM: [u8; 114] = [
    0x4a, 0x00, 0x09, 0x47, 0x6c, 0x40, 0x04, 0x6c, 0x60, 0x14, 0x54, 0x28, 0x8e, 0x54, 0x24, 0x21,
    0x54, 0x25, 0x15, 0xa3, 0x20, 0x42, 0x55, 0x64, 0x6b, 0x00, 0x74, 0xe3, 0xf8, 0xa2, 0x02, 0xa1,
    0xfc, 0x81, 0x6f, 0x10, 0xa8, 0x00, 0x00, 0x50, 0x04, 0x36, 0x01, 0x51, 0x04, 0x42, 0x42, 0x64,
    0x6b, 0x00, 0x81, 0x64, 0x6b, 0x00, 0x88, 0x16, 0x64, 0x6b, 0x00, 0xa9, 0x00, 0x00, 0xa0, 0x00,
    0x72, 0x8c, 0x64, 0x6b, 0x00, 0x77, 0x01, 0x74, 0xe0, 0xf6, 0x89, 0x64, 0x6b, 0x00, 0x16, 0x64,
    0x6b, 0x00, 0x88, 0x3b, 0x00, 0x00, 0xf1, 0xcf, 0x81, 0x30, 0x01, 0x91, 0xf1, 0xc3, 0x74, 0xe2,
    0xbe, 0x42, 0x45, 0x64, 0x6b, 0x00, 0x6c, 0x60, 0x04, 0x60, 0xfe, 0x6c, 0x83, 0x27, 0xfc, 0x51,
    0x26, 0x67,
];

fn random_rom() -> Vec<u8> {
    let mut x: u32 = 0x1234_5678;
    (0..0x40000).map(|_| { x ^= x << 13; x ^= x >> 17; x ^= x << 5; x as u8 }).collect()
}

fn check_blocks(out: &[u8], rom: &[u8], blocks: usize) {
    assert!(out[..32].iter().all(|&b| b == 0x55), "preamble");
    let mut i = 32;
    for n in 0..blocks {
        assert_eq!(&out[i..i + 3], &[b'B', 0xFC + (n >> 8) as u8, n as u8], "header of block {}", n);
        let d = &out[i + 3..i + 259];
        assert_eq!(d, &rom[n * 256..n * 256 + 256], "data of block {}", n);
        let sum = d.iter().fold(0u16, |s, &b| s.wrapping_add(b as u16));
        assert_eq!(out[i + 259] as u16 | (out[i + 260] as u16) << 8, sum, "sum of block {}", n);
        i += 261;
    }
}

/// Run from external memory at 800000, as external vector mode would.
#[test]
fn external_program_reads_internal_rom() {
    let rom = random_rom();
    let mut emu = Emulator::new(Mcu::new(rom.clone()).with_region(0x800000, PROGRAM.to_vec(), false));
    emu.set_pc(0x800000);
    emu.run_for(0.6);
    let b = &emu.cpu.bus;
    assert!(emu.cpu.fault.is_none(), "{:?}", emu.cpu.fault);
    assert_eq!(b.machine_hz(), 2e6, "reset clock: 4 MHz oscillator / 2");
    // 15625 baud, 10 bits a byte: about 937 bytes in 0.6 s
    let n = b.uart_tx[1].len();
    assert!((930..=940).contains(&n), "{} bytes", n);
    check_blocks(&b.uart_tx[1], &rom, 3);
    assert!(b.unknown.is_empty(), "{:?}", b.unknown);
}

/// Start from the reset vector, with the program in the internal ROM.
#[test]
fn reset_vector_in_rom() {
    let mut rom = random_rom();
    rom[0x30000..0x30000 + PROGRAM.len()].copy_from_slice(&PROGRAM); // FF0000
    rom[0x3FFDC..0x3FFE0].copy_from_slice(&[0x00, 0x00, 0xFF, 0x00]); // vector FF0000, single-chip
    let mut emu = Emulator::new(Mcu::new(rom.clone()));
    assert_eq!(emu.pc(), 0xFF0000);
    emu.run_for(0.4);
    assert!(emu.cpu.fault.is_none(), "{:?}", emu.cpu.fault);
    check_blocks(&emu.cpu.bus.uart_tx[1], &rom, 2);
}

/// ROMM mirrors bank FF at 004000-00FFFF.
#[test]
fn rom_mirror() {
    use f2mc16_emulator::Bus;
    let rom = random_rom();
    let mut m = Mcu::new(rom.clone());
    assert_eq!(m.r8(0x004000), rom[0x34000]);
    assert_eq!(m.r8(0x00FFFF), rom[0x3FFFF]);
    m.w8(0x6F, 0); // MI off
    assert_eq!(m.r8(0x004000), 0xFF);
}
