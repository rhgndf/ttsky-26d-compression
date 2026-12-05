<!---

This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.

You can also include images in this folder and reference them in the markdown. Each image must be less than
512 kb in size, and the combined size of all images must be less than 1 MB.
-->

## How it works

A streaming LZ4 *block* compressor and decompressor. The host sends bytes over
SPI and reads back the result, one byte per SPI transaction. The output is a
standard LZ4 block (no frame header), so `lz4.block.decompress()` or
`LZ4_decompress_safe()` can decode it, and the decompressor accepts blocks
produced by any LZ4 encoder. A block is at most 65,535 bytes.

The history buffer and a 64K-entry hash table live in an external quad-SPI
PSRAM (RAM A on the [QSPI Pmod](https://github.com/mole99/qspi-pmod),
APS6404L) on the bidirectional pins. The PSRAM stays in its power-up SPI mode
and is accessed with the 1-4-4 quad read (0xEB) and quad write (0x38)
commands at SCK = clk/3, so it needs no initialization.

To fit a 1x1 tile the codec is nibble-serial. All 16-bit pointers are
registers that rotate by one nibble every clock and share a single 4-bit
adder. The compressor is greedy
with one hash probe per position. It reads the 4-byte window at the current
position, hashes it, swaps the hash-table entry for the current position, and
compares the candidate byte by byte. On a match it extends it four bytes at a
time and emits the token, literals, offset and length bytes. The decompressor
copies literals and matches through the PSRAM, so any offset (including
overlapping offsets 1-3) works.

## How to test

Connect the QSPI Pmod to the bidirectional Pmod port. Wait at least 150 us
after power-up before starting the first block (PSRAM power-up delay).

Host SPI is mode 0, MSB first, SCK at most clk/8. Keep CS_n high at least four
clocks between transactions, and wait at least four clocks after CS_n falls
before the first SCK edge. Every transaction is exactly 16 SCK cycles: MOSI
sends `[cmd, data]` and MISO returns `[status, out]`.

| cmd bit | meaning |
|---|---|
| 7 | START a new block; bit 6 = 0 compress, 1 decompress |
| 0 | PUSH `data` (accepted only if `in_ready` was set in this transaction's status) |
| 1 | POP: `out` was a valid output byte (only if `out_valid` was set) |
| 2 | END of input (may be combined with PUSH) |

`status = {4'b1010, error, done, out_valid, in_ready}`; the same four flags
are on `uo[4:1]`. A host loop is: START, then repeat (poll status; POP if
`out_valid`, else PUSH the next byte if `in_ready`, adding END on the last
byte) until `done`. An empty input is START followed by END. `error` (bad
offset, truncated input, or more than 65,535 output bytes) also ends the
block with `done`.

`test/test.py` contains a complete cocotb host, and `test/golden.py` is a
bit-exact Python model of the compressor.

## External hardware

[QSPI Pmod](https://github.com/mole99/qspi-pmod) on the bidirectional port:
uses RAM A (CS1 on `uio[6]`); the flash (`uio[0]`) and RAM B (`uio[7]`)
chip selects are held high.
