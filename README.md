# f2mc-16-emulator

An emulator for Fujitsu **F²MC-16LX** microcontrollers of the
**MB90540/545 series** (MB90F549G, MB90549G, MB90F543, MB90543G, ...),
written in Rust: the CPU core, the on-chip peripherals and the flash
command interface, as a library with no dependencies. What is wired to
the chip's pins is a *board*, an extension that implements the `Board`
trait; the runner, `f2emu`, runs the bare chip or any board compiled in.

| Crate | |
|---|---|
| `f2mc16-emulator` (this folder) | the MCU library and the `Board` trait |
| [`f2emu`](f2emu/) | the command-line runner (`--board` picks a board) |
| [`radiosim`](radiosim/) | board: the Mazda RX-8 head unit (MB90F549G): display, panel, MD/CD/tape deck, tuner, RDS, climate, I²C; plus its own front ends `radiosim` and `radiosim-gui` |
| [`rx8lcd`](rx8lcd/) | the RX-8 information display: NJU6623 model, renderer and live viewer |

No firmware images are included.

> **Status: young.** The CPU core has run large real-world firmware
> images; the peripheral models cover what that firmware used and are
> simplified in places (see below). Expect gaps.

## Building

    cargo build --release --workspace
    cargo test --release --workspace

Building only the library or `f2emu` needs no GUI dependencies; the
`rx8lcd` viewer and `radiosim-gui` use egui.

## f2emu

    target/release/f2emu ROM.bin [options]
    target/release/f2emu --boards

The image is the internal ROM (64-256 KB), mapped at the top of memory
(256 KB: FC0000-FFFFFF). The CPU starts at the reset vector (FFFFDC)
unless `--start` says otherwise. UART output goes to stdout; board and
MCU messages go to stderr as they happen, time-stamped, then a summary.

| Option | |
|---|---|
| `--board NAME[:OPT...]` | what the MCU sits on (default: nothing), e.g. `rx8:md:power=ign` |
| `--seconds S` | emulated time to run (default 1) |
| `--osc MHZ` | oscillator frequency (default 4) |
| `--flash` | model the MB90F549G's flash command interface |
| `--ext FILE@ADDR` | external memory, read-only (repeatable) |
| `--ext-ram SIZE@ADDR` | external RAM (repeatable) |
| `--start ADDR` | start at ADDR instead of the reset vector |
| `--uart N` | UART whose output goes to stdout: 0 or 1 (default 1) |
| `--hex` | write that output as hex |
| `--stdin N` | feed stdin to UART N's receiver |
| `--pin PXY=L[@T]` | drive input pin PXY (e.g. `P91`) to L (0 or 1), at T seconds |
| `--trace ADDR[:N]` | trace N instructions (default 100) from ADDR, to stderr |
| `--watch ADDR` | note writes to a bank-00 address (repeatable) |
| `--load` | print the time per clock mode (run, sleep, timer, stop) every second |

For example, running a program from external memory at 800000 against a
ROM image, as external vector mode would:

    f2emu rom.bin --ext prog.bin@800000 --start 800000 --seconds 5 --hex

## Boards

A board owns its `Mcu` and adds the outside world through hooks: I/O
register writes (pins changing), `ticked` after every step, the external
bus for addresses the chip doesn't answer, and `messages` for the log.
Every `Board` is a `Bus` for the CPU, so `Emulator<MyBoard>` runs it; the
`Mcu` on its own is the empty board.

```rust
use f2mc16_emulator::{Board, Emulator, Mcu};

struct Led { mcu: Mcu, lit: bool, log: Vec<String> }

impl Board for Led {
    fn mcu(&self) -> &Mcu { &self.mcu }
    fn mcu_mut(&mut self) -> &mut Mcu { &mut self.mcu }
    fn io_written(&mut self, addr: u32, _v: u8) {
        if addr == 0x00 || addr == 0x10 {          // PDR0, DDR0
            let lit = self.mcu.port(0) & 1 != 0;   // P00
            if lit != self.lit {
                self.lit = lit;
                self.log.push(format!("LED {}", if lit { "on" } else { "off" }));
            }
        }
    }
    fn messages(&mut self, out: &mut Vec<String>) {
        out.append(&mut self.log);
    }
}
```

To add one to `f2emu`, put it in its own crate, add it to `f2emu/Cargo.toml`
as an optional dependency behind a feature, and add a line to `BOARDS` and
the `match` in `f2emu/src/main.rs` (see `rx8`). Rust has no stable plug-in
ABI, so boards are compiled in rather than loaded at run time.

## Library

```rust
use f2mc16_emulator::{Emulator, Mcu};

let rom = std::fs::read("rom.bin")?;
let mut emu = Emulator::new(Mcu::new(rom).with_flash());
emu.mcu_mut().uart_rx(1, b"hello");
emu.run_for(1.0);
println!("{:?}", emu.mcu().uart_tx[1]);
println!("asleep {:.1} ms", emu.load.asleep_ns() / 1e6);
```

`Cpu<B: Bus>` is the CPU core on its own; implement `Bus` (byte reads and
writes, interrupt requests) to put it in another system. `Mcu` is the
MB90540/545 around it, a `Board` adds what is outside, and `Emulator`
steps them together: low-power modes and wake-up, the board's hooks, the
time spent per clock mode (`load`), messages and trace lines.

## What is modelled

- **CPU:** the F²MC-16LX instruction set, with interrupts, register banks
  and the bank/prefix rules. Semantics follow MAME's `f2mc16` core,
  restructured around a common effective-address decoder; instructions
  MAME leaves unimplemented were added from Fujitsu's F²MC-16LX
  programming manual. Not implemented: the CMR prefix. Cycle counts are
  approximate.
- **Clocks:** main clock (oscillator / 2, the reset state), PLL x1-x4 and
  subclock (/ 4) from CKSCR. Peripherals run from the right clock, so
  timing follows clock switches. The main oscillator stops in subclock
  mode (MCS cleared), which stops and clears the timebase timer; in timer
  mode only the watch timer runs, and in stop mode nothing does.
- **Debugging:** `Mcu::watch` notes writes to chosen addresses,
  `watch_reads` notes which instructions read input pins.
- **Memory:** I/O registers, internal RAM (6 KB by default, `ram_size`),
  extended I/O at 3900-3FFF, ROM at the top of memory, the ROM mirror
  (ROMM) at 004000-00FFFF, and external regions.
- **Peripherals:** I/O ports with input pins, external interrupts
  INT0-INT7 (P90-P93, P51-P54) with ELVR edge/level detection, timebase
  timer, watch timer, PPG (8-bit, 16-bit and prescaler modes), 16-bit
  free-running timer with output compare, UART0, UART1, serial I/O, A/D
  converter, low-power modes (sleep, timer, stop: the CPU waits for an
  interrupt request) and the interrupt control registers.
- **Flash (`--flash`):** the MB90F549G's command sequences, data
  polling, toggle and sector erase timer flags, and FMCS RDY.

### Simplifications

- UART1's frame time follows CDCR and SMR1's baud generator; UART0, and
  UART1 on the reload timer or an external clock, take 1 ms a byte.
  TDRE comes back when a byte has gone out, not when it reaches the
  shift register.
- Serial I/O takes 128 µs a byte; its external clock mode isn't driven.
- A/D conversions take 26.3 µs a channel and return `adc_in`.
- Not modelled: the watchdog (it never resets), CAN, EI²OS, the 16-bit
  reload timers, input capture, and the external bus's timing (external
  regions are plain memory).

## Licence

BSD-3-Clause; see `LICENSE`. The CPU core is derived from MAME's F²MC-16
core (BSD-3-Clause, copyright R. Belmont and MAME contributors).
