# rx8lcd

The RX-8 information display, in Rust: a model of its JRC NJU6623
controller, a renderer that draws every segment as the radio lights it
(red on dark, 175 x 20 mm, layout measured from photos of the real
display), and a live viewer.

```
cargo build --release -p rx8lcd
target/release/rx8lcd                         # real radio: sniffer on /dev/ttyUSB0
target/release/rx8lcd --port /dev/ttyUSB1
target/release/rx8lcd --replay sim.log        # a saved sniffer log or radiosim output
target/release/rx8lcd --replay LOG --png out.png
```

The live input is a serial sniffer on the radio-to-display link (an
Arduino Nano in our set-up) that prints each byte as `LCD| C80 D20 D54 ...`
(`C` command, `D` data, hex). Live, it opens the Nano's port at 115200 baud, waits for the Nano to reset
and sends `LCDRAW 1`, then draws each `LCD|` line. The text box under the
display sends a line to the Nano (`ON`, `OFF`, `STATUS`, ...). One second
without display data counts as the display being off. It keeps
`logs/lcd-live.log` (screen changes and the Nano's other lines) and
`logs/lcd-live.png`, under the current directory, up to date unless
`--no-share` is given. The viewer is also a library entry point
(`rx8lcd::cli::main(logs_dir)`).

The same library draws the display in `radiosim-gui`.
