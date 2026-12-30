# radiosim

A simulator for the RX-8 head unit's main MCU (Fujitsu MB90F549G), written
in Rust on the `f2mc16-emulator` crate (CPU and MB90540-series peripherals);
this crate is the board (it implements `f2mc16_emulator::Board`): display,
control panel, MD deck, tuner, RDS, climate module, I²C and the module
bus. It runs a dump of the radio's own firmware, which is not in this
repository. `f2emu --board rx8[:md][:power=ign][:variant=N]` runs the same
board from the generic runner (display text, beeps and notes on stderr);
`radiosim` and `radiosim-gui` add the RX-8 controls (keys, knobs, tuner,
power, kernels). The `gui` feature (on by default) builds the window;
without it the crate has no GUI dependencies.

```
cargo build --release                  # builds f2emu, radiosim, radiosim-gui and rx8lcd
target/release/radiosim-gui [IMAGE]    # the radio in a window, with its panel
```

`radiosim-gui` looks for `dumps/mb90f549g.bin` in the current directory
when no image is given. Both programs are also library entry points
(`radiosim::cli::main`, `radiosim::gui::main`) for other workspaces.

`radiosim-gui` runs the firmware in real time with the information display
on top and the control panel below: hold a button with the mouse (or the
keyboard: P power, K CLK, S SET, 1-6, F FM, A AM, M MD, C CD, D DISP, arrows seek, +/-
volume, [ ] audio knob). Scroll over a knob's middle button to turn it.
The log shows the module bus traffic and the deck's actions. Options:
`--no-md`, `--fast`, `--variant N` (4 is the RDS unit: its panel has the AF
and PTY keys; also a box in the window), and for testing
`--press KEY@T[:HOLD]`, `--poke HEX=VAL@T` (writes one RAM byte at time T) and
`--screenshot OUT.png@T`. "traffic news" starts
or ends a traffic announcement on the network being received.

The command-line version prints everything instead:

```
target/release/radiosim mb90f549g.bin --seconds 16 \
    --md --press 0@3.5 --press 11@8 --turn vol:3@12 > sim.log
target/release/rx8lcd --replay sim.log --png sim.png
```

That boots the radio, switches it on (key 0), selects MD (key 11), turns
the volume up three clicks and renders the information display as the
radio drew it.

## What is modelled

- **CPU**: the F2MC-16LX instruction set, as far as the firmware uses it
  (all of it, so far), with interrupts, register banks and the
  bank/prefix rules. Semantics follow the Fujitsu manuals, with MAME's
  `f2mc16` core as a cross-check.
- **On-chip peripherals**: timebase, watch timer, PPG, free-running timer
  and output compare, UARTs, serial I/O, A/D, external interrupts, low-power
  modes, ROM mirror. Machine clock 16 MHz (4 MHz crystal, PLL x4).
- **Information display**: the bit-banged link (P70-P73, P56) is decoded
  into `LCD|` lines in the relay Nano's sniffer format, so `rx8lcd`
  shows them.
- **Control panel**: P74-P77 exchange, built from the firmware's own key
  table (FFCF7E in the 10.01; `--key-table HEX` for another version, such
  as FFCFAE in the 9.55). `--press KEY@T[:HOLD]` holds a key (see the list in
  `src/cli.rs`); `--turn vol|audio|climate1|climate2:CLICKS@T`
  turns a knob (signed 4-bit deltas in frame bytes 5-7).
- **MD deck** (`--md`, `--md-tracks N`): the module bus on P20/P51 (INT4)
  and the title port (SIO2, external clock), with the bus side of the
  ESP32 emulator's MD deck ported to Rust. The radio finds it, wakes it,
  plays, skips tracks and fetches the disc and track titles.
- **CD player and tape deck** (`--cd`, `--tape`): the same deck model at
  bus address 3 or 0 instead of 7 (the radio's CD and tape drivers come
  from the same source as the MD driver and use the same frames). Replies
  start with the address plus 8 (B, 8) instead of F, and the tape reports
  a cassette in its hardware status. Enough for the radio to find them,
  play, seek and change modes; the replies are the MD's, so details such
  as the tape's FF state aren't modelled. One deck at a time.
- **External CD changer** (`--xcd`): a six-disc changer at bus address 5
  (replies start with D), in the frames the radio's changer driver uses:
  answers the poll and the wake with hardware status (`DB`), the disc
  list (`DD`, all six slots full) and disc info (`DC`), plays, goes to a
  track or disc, takes play modes, and sends play status (`D9`) every
  second while playing. Only firmware with the changer driver plays it;
  the RX-8's 10.01 has it compiled out.
- **I²C**: the radio's own bus (P24/P25: settings EEPROM at A2, TDA7437N
  at 8A) and the tuner's bus (P36/P37/P35: the tuner chip at B6, a second
  chip at 32, alignment EEPROM at A0). `--eeprom FILE` loads the A2 EEPROM and saves it back if
  the firmware writes it; `--i2c` logs every transaction.
- **Key switch** (`--power off|acc|ign[@T]`, OFF/ACC/IGN in the GUI; it
  starts in ACC): ACC drives P90 (INT0) and P91 (INT1). Off, the firmware
  powers down into timer mode and the clock keeps time; back on ACC it
  shows the logo and returns with the radio off, showing just the clock.
  The audio unit has no ignition terminal: IGN differs only in waking the
  climate side (the panel reports it present, and the A/C amplifier
  answers on UART1). `--pin P91=0@6` drives any input at a given time.
- **Climate control** (`src/climate.rs`, with IGN): the radio relays the
  A/C switches (keys 24-31) and the fan (`climate1`) and temperature
  (`climate2`) dials to a modelled A/C amplifier, which answers with what
  the right half of the display shows (set or outside temperature, fan,
  airflow, intake, AUTO, A/C, ECO) and which panel indicators light. The
  amplifier's behaviour and which key is which switch are guesses; the
  packet layout is from the firmware. `--ambient C` sets the outside
  temperature, `--ac H,D1,D2,D3,D4` sends a fixed raw status (hex), and
  `--ac-loopback` models the manual's 1P-1R check (all indicators light).
- **Beeper**: PPG unit 3 on P83. The command line prints `BEEP 2976 Hz`
  and `BEEP off (206 ms)`; the GUI plays it through `aplay` (the "sound"
  box or `--mute` turns it off).
- **Tuner**: the tuner chip at B6 is modelled as the firmware drives it
  (the decompilation's iic module): register 0x0F selects FM or AM,
  0x10/0x11 hold the PLL word (FM: (f + 10.7 MHz) / 50 kHz; AM: f = |word
  × 0.9 kHz − 10.8 MHz|), and its status byte's bit 0 says a station is
  there. So the simulator follows the frequency the chip is really on,
  including the moments the firmware jumps it to an AF and back. A station
  list (`--stations 88.1,98.1@600,909`, MHz on FM, kHz on MW, `@` an
  optional level, or `none` to drive the pins by hand) sets the status
  bit, station detect (P46), stereo (P44, FM only, lights ST) and the
  levels on AN0-AN2 (AN2 is the noise reading). Seek stops on listed
  stations. `--levels ON,OFF`, `--adc CH=VALUE[@T]` (10-bit; with `@T` it changes at T seconds, e.g. `--adc 4=152@20 --adc 4=972@21` presses and releases the steering switch's VOL−, channel 4), `--drop F@T` and
  `--restore F@T` take a station off the air and back.
- **RDS** (`src/rds.rs`): the demodulator's bit clock on P92 (INT2) and
  data on P31 at 1187.5 bit/s. The firmware does the rest itself. FM
  stations with RDS send group 0A (PI, PS name, PTY, TP/TA, AF list,
  method A), 14A (EON: another network's PS name and AFs) and, while that
  network has an announcement, 14B; elsewhere the data line is noise. By
  default two networks are on two frequencies each (SIM FM on 88.1/97.6,
  SIM NEWS on 89.9/98.1), and two single stations (CLASSIC on 91.3, which
  carries EON for SIM FM, and SPORTS on 93.5); the names and PI codes are
  made up. `--rds F=PI:PS[:PTY][:tp][:ta][:af=F/F][:eon=PI/PI][:ber=N]` defines a
  station (the first `--rds` replaces the defaults; `--rds none` clears
  them). `--ta F@T[:DUR]` puts a traffic announcement on that station's
  network. Seen working: PS names, PTY display and PTY seek, TA standby and
  "Traffic Info", AF switching when a station drops out, and EON switching
  for another network's announcement. `ber=N` flips N bits in 10000 at random, as on a weak signal (200, 2%, is about where names start to take a while).

## Flash and RAM kernels

The flash's command interface is modelled (`f2mc16_emulator::flash`, from the
MB90540/545 hardware manual, chapter 24): the unlock cycles, program
(a word, bits can only be cleared), sector erase (`--erase-ms`, default
500), auto-select, read/reset, the DQ7/DQ6/DQ5/DQ3 status flags and FMCS
RDY. Commands only count while FMCS WE is set; chip erase is refused and
logged. With FMCS bit 3 set, bank FE shows bank FF, as the boot ROM uses
it to read bank FF; that this also holds for writes is an assumption until
the bench shows it.

    radiosim mb90f549g.bin --kernel kernel.bin [--pin7-low] \
        [--erase-ms N] [--save-flash after.bin]

`--kernel FILE[@ADDR]` loads a RAM program (default at 0990, where the
boot ROM's run command jumps) and starts there with interrupts off and
FMCS WE set, as after the boot ROM's run command. UART1 output is printed
as usual. The board's external watchdog is modelled for kernels: without
`--pin7-low`, 2.83 s with no PA0 edge stops the run with a note.
`--save-flash` writes the flash image at the end. `--uart1-stdio` connects
UART1 to a host program: stdin feeds the receiver at 19200-baud timing
(a byte that arrives before the last one was read is lost and sets ORE),
the transmitter goes raw to stdout, and the log moves to stderr
(for a host-side flashing tool). Kernels start with the boot ROM's SP
(0170) and PS (00A0), as measured on the bench. The simulator runs within
about 10% of the boot ROM's speed (measured against a bench radio).

The boot ROM itself is not modelled: in programming mode it covers bank FF
for reads on the real chip, which here shows the flash.

## Output

Every line starts with the simulated time. `LCD|` raw display bytes,
`LCD "..."` the 12-character text when it changes, `KEY` presses,
`UART0|`/`UART1|`/`SIO|` transmitted bytes, `NOTE` simulator and deck
messages (`bus>` radio to deck, `bus<` deck to radio).

Debugging: `--watch ADDR` (report writes to a RAM address), `--pin-reads`,
`--pin P54=0`, `--trace-at PC`, `--hot`, `--stats`, `--panel-debug`,
`--realtime`, `--dump-ram FILE` (RAM 0x0000-0x20FF at the end).

CPU load: the end summary gives the share of time the CPU was awake, and
`--load` prints it every second, split into running on the main clock or
the subclock, sleep mode on either, timer mode and stop mode (the CPU stops
in all three low-power modes, but the chip's current differs a lot). After
key-off the original runs on the subclock all the time. The firmware never sleeps while the radio
runs (its main loop spins), so this only means something for an image
whose main loop sleeps (LPMCR) when the message queue is empty. In such a
build the PPG 0/1 interrupt wakes it about 10,000 times a second. `--profile FILE` writes the
machine cycles spent at every instruction address ("ADDRESS CYCLES"), and
the time asleep, for matching against a linker map.

## Not modelled yet

The second tuner chip at 32 (written, not interpreted), radio text and
clock time over RDS (the firmware decodes neither), signal levels that vary
continuously (a station is either on the air at its level or not), the
real A/C amplifier's logic and switch names, and a real EEPROM image (the
simulated one starts blank). Patched images can be
run as they are, which is the point: test a patch here before it goes near
a real radio.

PPG timers (fixed 9 December 2026): each counter reloads from its "L" and
"H" widths in turn and every borrow raises PUF, so a free-running unit
interrupts twice per output cycle; a unit the firmware stops and restarts
(the tick, PPG unit 1) only ever counts its "L" width. Before this fix the
model raised PUF once per full cycle, which ran the tick at about 2 ms.
The end-of-run notes include how many borrows came while PUF was still
set (none for the tick; `--stats` lists where any tick borrows were lost).
