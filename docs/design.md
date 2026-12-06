# LZ4 compressor/decompressor — Tiny Tapeout GF180, 1×1, 50 MHz

The design is a streaming LZ4 *block* codec. Compression output is byte-identical to
`test/golden.py`; decompression accepts any standard LZ4 block. Each START begins a new independent
block of at most 65,535 bytes. History and the hash table live in an external PSRAM, so the chip
itself only holds pointers, a 4-byte window and control state.

```
host SPI ──► spi_slave ──► lz4_engine ──► psram_quad ──► PSRAM (QSPI Pmod, RAM A)
            (status/data)   (codec FSM,     (QPI 4-4-4,
                             nibble ALU)     clk/3)
```

## Pins

| pin | dir | function |
|---|---|---|
| ui0 | in | host SPI SCK (mode 0) |
| ui1 | in | host SPI MOSI |
| ui2 | in | host SPI CS_n |
| ui7:3 | in | unused |
| uo0 | out | host SPI MISO |
| uo1 | out | in_ready (status bit 0) |
| uo2 | out | out_valid (status bit 1) |
| uo3 | out | done (status bit 2) |
| uo4 | out | error (status bit 3) |
| uo7:5 | out | 0 |
| uio0 | out | flash CS0_n, constant 1 |
| uio1,2,4,5 | io | PSRAM SD0, SD1, SD2, SD3 |
| uio3 | out | PSRAM SCK |
| uio6 | out | PSRAM CS_n (RAM A on the QSPI Pmod) |
| uio7 | out | RAM B CS2_n, constant 1 |

## Host SPI slave (`spi_slave.v`)

The protocol is in [host-protocol.md](host-protocol.md). SCK and CS_n pass through two-flop
synchronizers, and SCK through an edge detector. MOSI is sampled directly at the detected SCK rise, two to three
clocks after the real edge; a mode-0 host holds it stable for the whole SCK high time (SCK is at
most clk/8).

A 5-bit counter counts rises; it is cleared while CS_n is high and stops at 16. Only the command
bits that are used are kept: START and MODE are captured on rises 1–2, END, POP and PUSH on rises
6–8. START takes effect one clock after the 8th rise, the others on the 16th, gated by `in_ready` /
`out_valid` as sampled when CS_n fell (the snapshot follows the flags while CS_n is high and holds
while it is low). The data bits of an accepted PUSH shift straight into the engine's input byte
register. MISO returns the status byte, then the output byte (or zero if `out_valid` was not set).
None of these flops needs a reset.

## PSRAM controller (`psram_quad.v`)

The APS6404L runs in QPI mode: command, address and data all use SD[3:0]. The first START after
reset switches it over by sending `0xF5` in QPI form (leave QPI mode; a chip still in SPI mode sees
an incomplete command and ignores it), then `0x35` on SD0 in SPI form (enter QPI mode). This works
whatever mode an earlier run left the chip in, and since START is only allowed 150 µs after
power-up, the chip is ready for it. Every transfer after that is one QPI command:

| SCK cycles | content |
|---|---|
| 0–1 | command: `0xEB` quad read or `0x38` quad write |
| 2–7 | 24-bit address, most significant nibble first |
| 8–13 | wait cycles (reads only) |
| then | 2 data nibbles (history byte) or 4 (hash-table entry) |

A history-byte read takes 16 SCK cycles, six fewer than the same read in SPI mode (1-4-4), whose
command takes eight cycles on SD0.

SCK is clk/3: one clock low, two clocks high. Outgoing nibbles are registered at the falling edge;
read data is sampled one clock after the rising edge, in the middle of its valid window, so no
sampling option is needed. After the last cycle, CS_n stays low for one clock, then stays high
for four clocks before the next transfer.

Address map (byte addresses in the PSRAM):

- history byte `a`: `0x00_aaaa`;
- hash-table entry `h`: two bytes at `0x1_hhhh_0`. The 16-byte stride keeps an entry inside one
  1 KiB page.

Each byte is sent low nibble first, so bytes are stored nibble-swapped; table entries are stored
with nibble order 2, 1, 0, 3. Only the testbench's table mirror depends on this.

## Engine (`lz4_engine.v`)

### Datapath

Six 16-bit registers (W, P, Q, E, A, T) rotate right by one nibble on **every** clock, so they are
plain flip-flops with no enable. A free-running 2-bit phase counter `nc` tells which nibble is at
the bottom. All arithmetic uses one 4-bit adder:

```text
res = a_nibble + (b_nibble ^ {4{sub}}) + carry_in
```

An ALU op starts at `nc == 0` and takes one nibble per clock for one rotation (four clocks). It has
two stages: stage 1 registers the selected operand nibbles from the bottom of the rings, and stage
2 adds them one clock later, when that nibble has moved to the top of its ring, and writes the sum
into the destination register at bits 11:8, where the nibble goes next. So the operand select logic
and the adder each get a full clock, and an op's last nibble lands on the first clock of the next
state, before anything reads it. Operand B can also be a small constant (1, 4, 9, 12, 15, 19, 255)
or the input byte.

The PSRAM controller takes one nibble every three clocks. Because 3 and 4 are coprime, sampling a
rotating register once per SCK cycle walks through its nibbles from most to least significant. The
engine requests history transfers on one fixed phase and table transfers on another, so the T
register supplies the address and P the table write data directly. Table read data is written into
the top of E as each nibble arrives.

`cur` (32 bits, enable flops) holds the 4-byte window at P. It also serves as the compare
reference, and its top byte is the output byte register, because window loads, compares and the
hash only run while no output byte is pending. The hash
`(x ^ x>>7 ^ x>>13 ^ x>>21) & 0xffff` of the little-endian window is computed one nibble per clock
from taps on `cur` while it rotates.

The sequencer is one-hot (57 states) with "next state = state + 1" as the default and explicit
branches. Each state ends on the condition of its class: ALU states on the last clock of their op
(a registered `op_end`), transfer states on `ps_done`, DT and DA when a byte or EOF is there. So
the next-state logic is a short AND-OR per state bit, with no single "step" signal fanning out to
all of them. Whether a state branches depends on the state alone; the ALU flags only choose between
its targets, and they are ready early: nibble 3's operands are picked from bits 11:8 two clocks
before the op ends and summed one clock before, and on the last clock nibble 2's stage-2 operands
are summed without carry in, so the carry from nibbles 0–1 only enters at the end (carry
lookahead). The per-state control signals (operand and destination selects, transfer type, waits)
are ORs of state bits. States that produce an output byte wait while `out_valid` is set; states
that consume an input byte wait for `in_full`. An error sets `error`, and DONE follows one clock
later.

### Compression

Register roles: W = bytes received (history positions 0..W−1), P = current position, A = anchor
(first pending literal), Q = end of the loaded window or of the match being extended, E = table
candidate and then match offset, T = scratch and PSRAM address.

1. **Input** (CHK1, WIN1–3): whenever an input byte is pending, write it to history at W and
   increment W. The 65,536th byte is an error.
2. **Lookahead check** (CHK2): search continues only while `W − Q ≥ 12` (new window) or `≥ 9`
   (sliding or extending), which keeps the LZ4 end-of-block rules. At EOF, emit.
3. **Load** (SETPT, RD1/RD2): read four bytes at P into `cur`; Q = P + 4. **Slide**: P += 1, read
   one byte at Q into `cur`, Q += 1.
4. **Probe** (HASH, TRD, TWR, CC1): hash `cur`, read the table entry into E, write P into it. If
   E ≥ P (an entry from an earlier block or uninitialized memory) slide.
5. **Verify** (CMP1/CMP2): compare the four bytes at E with `cur`, one nibble per strobe. A miss
   slides; a full match sets E = P − E (offset) and starts extension.
6. **Extend**: read four reference bytes at Q − E into `cur`, compare the bytes at Q against them,
   and advance Q per matching byte. Repeat while all four match and the lookahead allows.
7. **Emit** (E1–E6, X1–X3, L0–L3, O1/O2, M1/M2): token `{min(ll,15), min(ml−4,15)}` with
   ll = P − A and ml = Q − P, literal-length extension bytes, the literals (read back from PSRAM),
   the offset, and match-length extension bytes. Then P = A = Q and the search restarts.
8. **End**: at EOF, P = W and a final literal-only sequence is emitted. Empty input gives `0x00`.

### Decompression

Register roles: W = output position, P = literal or match byte count, A = token match nibble,
E = offset.

1. **Token** (DT, DT1, DT2): EOF here ends the block. A = low nibble, P = high nibble; add
   literal-length extension bytes (DLX) while the nibble is 15.
2. **Literals** (DL, WIN1–4): each input byte is returned as an output byte, written to
   history at W, and W is incremented.
3. **Offset** (DA–DA3): EOF here ends the block. Read the little-endian offset; zero or greater than
   W is an error.
4. **Match** (DM, DMX, DC, L2, WIN1–4): P = nibble + 4 plus extension bytes. Each match byte is
   read from W − E, returned as output and written at W. Re-reading every byte makes overlapping
   offsets (1–3) work.

Errors: EOF inside a length, literal run, offset or match; offset 0 or beyond the output; a length
or output position past 65,535. On error the engine raises `error` and `done` and stops accepting
input.

## Verification

`test/test.py` (cocotb, Icarus) drives the SPI host protocol against `test/ly68l6400_model.v`, a
vendored PSRAM model adapted to the SPI/QPI mode switch and the QPI commands. The model stops the
simulation on any other command and on an access within 150 µs of power-up. The tests reset the
design between test cases but not the model, so the QPI setup runs from both modes. It checks:

- compression of 26 inputs (empty, runs, zeros, random, repeats, text, long matches) byte-for-byte
  against `test/golden.py`, plus round-trips through the `lz4` library;
- decompression of `lz4` library output (default and high compression) and of the hardware's own
  output, overlapping offsets 1–3, and two malformed blocks;
- interleaved input and output with status polling via the `uo` pins;
- `random_vectors_test`: a new random seed every run (logged, repeatable with
  `LZ4_RANDOM_SEED`). Vectors rotate through four compressibility levels: high, medium, low and
  incompressible. Each case compresses a vector in hardware (bit-exact with the model, valid LZ4,
  sometimes decompressed in hardware again), and decompresses a block the `lz4` library made in a
  random fast or high-compression level.

The PSRAM model's read-data delay is set for each job: `codec_test` compresses with 18 ns and
decompresses with 3 ns, `random_vectors_test` picks one of the two per case. The gate-level run
uses the same tests with fixed vectors of at most 256 bytes and fewer, shorter random cases.

## Area

On gf180mcuD (`gf180mcu_fd_sc_mcu7t5v0`, 3.3 V) synthesis gives about 33.9k µm² (282 flip-flops),
65% of the 52k µm² 1×1 core. Placement and timing repair bring it to about 42.0k µm² (81%); the
design routes without congestion. The main savings come from the nibble-serial datapath (one 4-bit
adder), free-running registers without enables, and keeping all bulk state in the PSRAM. The
one-hot sequencer, the two ALU stages and a few registered copies of busy signals (`op_end` /
`op_stay`, `nc2` / `nc3`, `cur_rot`, the PSRAM's `fin` and `oe`) add flip-flops but keep the logic
between them short.

Timing at 50 MHz: about +7 ns setup slack at the typical corner, no hold buffers needed. The slow
corner (125 °C, 3.0 V) misses by about 2.3 ns (1.8 ns with nominal parasitics), i.e. about 45 MHz
worst case. Most of that is the resizer using `dlyb_1` delay cells as fanout and input buffers,
which cost 3.5–7 ns each at that corner; with them excluded from placement and routing
(`EXTRA_EXCLUDED_CELLS`), all corners pass with at least +1.2 ns.

Speed is limited by the host: the engine needs about 85–105 clocks per input byte when compressing
(text to random data) and about 30 per compressed byte when decompressing, while one SPI
transaction at clk/8 takes over 128 clocks.
