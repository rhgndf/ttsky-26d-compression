# Sample testbench for a Tiny Tapeout project

This is a sample testbench for a Tiny Tapeout project. It uses [cocotb](https://docs.cocotb.org/en/stable/) to drive the DUT and check the outputs.
See below to get started or for more information, check the [website](https://tinytapeout.com/hdl/testing/).

## Setting up

1. Edit [Makefile](Makefile) and modify `PROJECT_SOURCES` to point to your Verilog files.
2. Edit [tb.v](tb.v) and replace `tt_um_example` with your module name.

## How to run

To run the RTL simulation:

```sh
make -B
```

To run gatelevel simulation, first harden your project and copy `../runs/wokwi/results/final/verilog/gl/{your_module_name}.v` to `gate_level_netlist.v`.

Then run:

```sh
make -B GATES=yes
```

If you wish to save the waveform in VCD format instead of FST format, edit tb.v to use `$dumpfile("tb.vcd");` and then run:

```sh
make -B FST=
```

This will generate `tb.vcd` instead of `tb.fst`.

## LZ4 tests

`make` runs three tests:

- `quick_smoke_test`: one short block each way.
- `codec_test`: fixed vectors, compared byte-for-byte with `golden.py` and
  round-tripped through the `lz4` library, plus decompression of library
  output, overlapping offsets and malformed blocks.
- `random_vectors_test`: new random vectors on every run, at four
  compressibility levels (high, medium, low, incompressible). Hardware
  compression must match `golden.py` and decompress with `lz4`; blocks made by
  the `lz4` library in a random mode and level must decompress in hardware.

The random test logs its seed. To repeat or extend a run:

```sh
make COCOTB_TEST_FILTER=random_vectors_test LZ4_RANDOM_SEED=1234
make COCOTB_TEST_FILTER=random_vectors_test LZ4_RANDOM_CASES=20 LZ4_RANDOM_MAX_LEN=4000
```

The PSRAM model's read-data delay is set for each job (`run_job`,
`read_delay_ns`): `codec_test` compresses with 18 ns and decompresses with
3 ns, `random_vectors_test` picks one of the two per case.  A job fails if no
command takes effect for `JOB_STALL_CLOCKS` clocks (default 50000).

## How to view the waveform file

Using GTKWave

```sh
gtkwave tb.fst tb.gtkw
```

Using Surfer

```sh
surfer tb.fst
```
