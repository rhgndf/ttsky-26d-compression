import os
import random
from pathlib import Path

import cocotb
import lz4.block
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, Timer
from cocotb.utils import get_sim_time

import golden


GATES = os.environ.get("GATES") == "yes"
CLOCK_PERIOD_NS = 20
POWERUP_CLOCKS = 150_000 // CLOCK_PERIOD_NS  # PSRAM needs 150 us
HASH_BASE = 0x100000
HASH_STRIDE = 16
# a job fails if no command takes effect for this many clocks
JOB_STALL_CLOCKS = int(os.environ.get("JOB_STALL_CLOCKS", "50000"))
# fixed vectors longer than this are shortened or skipped at gate level
MAX_LEN = 256 if GATES else 65535

# ui_in: host SPI pins
SPI_SCK, SPI_MOSI, SPI_CS_N = 0x01, 0x02, 0x04
# uio_out: flash CS_n and RAM B CS_n on the Pmod, held high
UNUSED_CS_N = 0x81
# MISO status byte: ID in the top nibble, flags (also on uo[4:1]) below
STATUS_ID = 0xA0
IN_READY, OUT_VALID, DONE, ERROR = 0x01, 0x02, 0x04, 0x08
# command byte
START, DECOMPRESS = 0x80, 0x40
PUSH, POP, END = 0x01, 0x02, 0x04


def load_hash_table_from_model(dut):
    memory = dut.psram_model.mem
    table = [0] * 65536
    for index in range(65536):
        address = HASH_BASE + HASH_STRIDE * index
        byte0 = int(memory[address].value)
        byte1 = int(memory[address + 1].value)
        # entry nibbles are stored in the order 2, 1, 0, 3
        n2 = (byte0 >> 4) & 0xF
        n1 = byte0 & 0xF
        n0 = (byte1 >> 4) & 0xF
        n3 = byte1 & 0xF
        table[index] = (n3 << 12) | (n2 << 8) | (n1 << 4) | n0
    return table


def gpio_status(dut):
    return STATUS_ID | ((int(dut.uo_out.value) >> 1) & 0xF)


async def setup(dut):
    """Start the clock, reset after the PSRAM power-up time; return the
    mirror of the PSRAM hash table."""
    Clock(dut.clk, CLOCK_PERIOD_NS, unit="ns", impl="gpi").start()
    await Timer(1, unit="ns")
    dut.ui_in.value = SPI_CS_N
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, POWERUP_CLOCKS)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 40)
    assert (int(dut.uio_out.value) & UNUSED_CS_N) == UNUSED_CS_N
    return load_hash_table_from_model(dut)


def engine_debug(dut):
    """Internal state for failure messages; RTL only (the GL netlist is flat)."""
    if GATES:
        return ""
    top = dut.user_project
    engine = top.engine
    names = ("W", "P", "Q", "E", "A", "T")
    regs = ", ".join(f"{name}=0x{int(getattr(engine, name).value):04x}" for name in names)
    return (
        f", engine_state={int(engine.st.value).bit_length() - 1}, {regs}, "
        f"cur=0x{int(engine.cur.value):08x}, "
        f"in_full={int(engine.in_full.value)}, "
        f"end_flag={int(engine.end_flag.value)}, "
        f"ps_busy={int(top.ps_busy.value)}, "
        f"psram_cs_n={int(top.psram_cs_n.value)}, "
        f"spi_snapshot={int(top.spi.st_in_ready.value)}"
    )


async def spi_transaction(dut, command=0, data=0):
    dut.ui_in.value = SPI_CS_N
    await ClockCycles(dut.clk, 4)
    dut.ui_in.value = 0
    await ClockCycles(dut.clk, 4)

    received = []
    for outgoing in (command, data):
        incoming = 0
        for bit in range(7, -1, -1):
            mosi = SPI_MOSI if (outgoing >> bit) & 1 else 0
            dut.ui_in.value = mosi
            await ClockCycles(dut.clk, 1)
            incoming = (incoming << 1) | (int(dut.uo_out.value) & 1)
            dut.ui_in.value = SPI_SCK | mosi
            await ClockCycles(dut.clk, 4)
            dut.ui_in.value = mosi
            await ClockCycles(dut.clk, 4)
        received.append(incoming)

    dut.ui_in.value = SPI_CS_N
    await ClockCycles(dut.clk, 4)
    assert (received[0] & 0xF0) == STATUS_ID
    return received[0], received[1]


async def run_job(dut, payload, decompress, where="", spi_status=True,
                  read_delay_ns=18, expect_error=False, measure=False):
    """Run one block and return its output.

    spi_status=True reads the status only over SPI.  Each transaction
    returns the status snapshot that gated its own command, so the host
    picks the next command from the last snapshot and learns from the reply
    whether it took effect; no separate poll is needed.  With
    spi_status=False the host watches the uo[4:1] status pins.
    read_delay_ns sets the PSRAM read-data delay (pad + board) for the job.
    measure logs the clocks in which the engine blocked the host.
    """
    payload = bytes(payload)
    output = bytearray()
    index = 0
    ended = False
    error_seen = False

    dut.psram_read_delay_ns.value = read_delay_ns
    await spi_transaction(dut, START | (DECOMPRESS if decompress else 0))
    blocked_start = int(dut.blocked_cycles.value)

    status = 0
    progress_ns = get_sim_time("ns")
    while True:
        error_seen |= bool(status & ERROR)
        if status & OUT_VALID:
            command, gate = POP, OUT_VALID
        elif index < len(payload) and status & IN_READY:
            command, gate = PUSH, IN_READY
            if index == len(payload) - 1:
                command |= END
        elif index == len(payload) and not ended and status & IN_READY:
            command, gate = END, IN_READY
        elif status & DONE:
            break
        else:
            command, gate = 0, 0

        if get_sim_time("ns") - progress_ns > JOB_STALL_CLOCKS * CLOCK_PERIOD_NS:
            raise AssertionError(
                f"LZ4 job stalled {where}: input={index}/{len(payload)}, "
                f"output={len(output)}, status=0x{status:02x}"
                + engine_debug(dut))
        if command == 0 and not spi_status:
            await ClockCycles(dut.clk, 1)
            status = gpio_status(dut)
            continue
        data = payload[index] if command & PUSH else 0
        snapshot, result_byte = await spi_transaction(dut, command, data)
        if snapshot & gate:  # the command took effect
            progress_ns = get_sim_time("ns")
            if command & POP:
                output.append(result_byte)
            if command & PUSH:
                index += 1
            if command & END:
                ended = True
        status = snapshot if spi_status else gpio_status(dut)

    assert error_seen == expect_error, (
        f"unexpected error={error_seen} {where}, "
        f"input={index}/{len(payload)}, output={len(output)}"
        + engine_debug(dut)
    )
    assert (int(dut.uio_out.value) & UNUSED_CS_N) == UNUSED_CS_N
    if measure:
        blocked = int(dut.blocked_cycles.value) - blocked_start
        dut._log.info("%s %s: engine-blocked clocks per input byte %.2f",
                      "decompress" if decompress else "compress", where,
                      blocked / max(1, len(payload)))
    return bytes(output)


def lz4_block(data, mode="default", level=0):
    """Raw LZ4 block from the lz4 library (mode: default, fast or hc)."""
    if mode == "fast":
        return lz4.block.compress(
            data, mode="fast", acceleration=level, store_size=False)
    if mode == "hc":
        return lz4.block.compress(
            data, mode="high_compression", compression=level, store_size=False)
    return lz4.block.compress(data, store_size=False)


async def check_compress(dut, data, table, where="", **job):
    """Compress in hardware: bit-exact with golden.py, valid LZ4.

    golden.compress updates `table` the way the hardware updates the PSRAM
    hash table, so the mirror stays in step across jobs."""
    expected = golden.compress(data, table)
    actual = await run_job(dut, data, decompress=False, where=where, **job)
    assert actual == expected, (
        f"compress mismatch {where}: len={len(data)} "
        f"input={data[:32].hex()} got={actual[:32].hex()} "
        f"want={expected[:32].hex()}")
    assert lz4.block.decompress(
        actual, uncompressed_size=len(data)) == data, where
    return actual


async def check_decompress(dut, block, data, where="", **job):
    """Decompress `block` in hardware and compare with `data`."""
    actual = await run_job(dut, block, decompress=True, where=where, **job)
    assert actual == data, (
        f"decompress mismatch {where}: block={block[:32].hex()} "
        f"got {len(actual)} bytes {actual[:32].hex()}, want {len(data)}")


def overlapping_block(offset, seed, match_length):
    """One literal run plus a long match with a short (overlapping) offset."""
    encoded = bytearray([(len(seed) << 4) | 0x0F])
    encoded.extend(seed)
    encoded.extend((offset, 0))
    golden.lenext(encoded, match_length - golden.MINMATCH - 15)
    encoded.append(0x50)
    encoded.extend(b"12345")
    expected = lz4.block.decompress(
        bytes(encoded), uncompressed_size=len(seed) + match_length + 5)
    return bytes(encoded), expected


@cocotb.test()
async def codec_test(dut):
    """Fixed vectors; gate-level runs keep the ones up to MAX_LEN bytes."""
    hash_table = await setup(dut)

    rng = random.Random(0x4C5A34)
    license_path = Path(__file__).resolve().parents[1] / "LICENSE"
    license_text = license_path.read_bytes() if license_path.exists() else (
        b"Copyright 2026. This implementation is licensed under Apache-2.0. "
    )
    text_data = (license_text * 2)[:2048]
    random_data = bytes(rng.randrange(256) for _ in range(600))
    long_prefix = bytes(rng.randrange(256) for _ in range(320))
    vectors = {"empty": b""}
    vectors.update((f"run{value}", bytes([value]) * value)
                   for value in range(1, 21))
    vectors.update(
        zeros=bytes(256),
        random=random_data,
        repeat=b"ab" * 512,
        text=text_data,
        long=long_prefix + b"XYZ" * 220,
    )
    vectors = {name: data for name, data in vectors.items()
               if len(data) <= MAX_LEN}

    blocks = {}
    for name, data in vectors.items():
        blocks[name] = await check_compress(
            dut, data, hash_table, where=name,
            measure=name in ("text", "random"))

    # decompression, with the PSRAM read delay at its fast corner
    largest = max(vectors, key=lambda name: len(vectors[name]))
    text_part = text_data[:min(512, MAX_LEN)]
    random_part = random_data[:256]
    decompress_cases = (
        ("lz4 default", lz4_block(text_part), text_part),
        ("lz4 hc/12", lz4_block(random_part, "hc", 12), random_part),
        (f"hardware {largest}", blocks[largest], vectors[largest]),
    )
    for index, (label, block, data) in enumerate(decompress_cases):
        await check_decompress(dut, block, data, where=label,
                               read_delay_ns=3, measure=index == 0)

    for offset, seed in ((1, b"A"), (2, b"AB"), (3, b"ABC")):
        encoded, expected = overlapping_block(offset, seed, min(300, MAX_LEN))
        await check_decompress(dut, encoded, expected, where=f"offset {offset}",
                               spi_status=False, read_delay_ns=3)

    for malformed in (b"\x10A\x00\x00", b"\x10A\x02\x00"):
        await check_decompress(dut, malformed, b"A", where=malformed.hex(),
                               spi_status=False, expect_error=True)

    interleave_data = (b"interleave-" * 64)[:MAX_LEN]
    await check_compress(dut, interleave_data, hash_table,
                         where="interleave", spi_status=False)


@cocotb.test()
async def quick_smoke_test(dut):
    hash_table = await setup(dut)
    payload = b"single-register SPI smoke test"
    await check_compress(dut, payload, hash_table, where="smoke")
    await check_decompress(dut, lz4_block(payload), payload, where="smoke")


# ---------------------------------------------------------------------------
# Randomized vectors.  Every run draws a new seed (logged; set LZ4_RANDOM_SEED
# to repeat a run).  LZ4_RANDOM_CASES and LZ4_RANDOM_MAX_LEN set the size.
# Each case compresses one vector in hardware (checked bit-exact against the
# golden model and with lz4.block.decompress), sometimes decompresses that
# block in hardware again, and decompresses a second vector that the lz4
# library compressed in a random mode and level.  Vectors rotate through
# four compressibility levels: high (~5% LZ4 ratio), medium (~60%),
# low (~90%) and none (random data).

WORDS = (
    b"the", b"lz4", b"block", b"tiny", b"tapeout", b"match", b"offset",
    b"literal", b"token", b"psram", b"nibble", b"window", b"hash", b"of",
    b"and", b"a", b"to", b"compress", b"decompress", b"sky130",
)


LEVELS = ("high", "medium", "low", "none")


def lz_stream(rng, length, p_copy, copy_len, literal):
    """Literal runs and back-references (including overlapping offsets)."""
    out = bytearray()
    while len(out) < length:
        if out and rng.random() < p_copy:
            offset = min(len(out), rng.choice(
                (rng.randint(1, 4), rng.randint(1, 64),
                 rng.randint(1, len(out)))))
            for _ in range(copy_len()):
                out.append(out[-offset])
        else:
            out += literal()
    return bytes(out[:length])


def text_words(rng, count):
    return b"".join(
        rng.choice(WORDS) + rng.choice((b" ", b" ", b" ", b", ", b".\n"))
        for _ in range(count))


def random_vector(rng, max_len, level):
    """Return (kind, data) at the given compressibility level."""
    length = rng.randint(0, max_len)
    if level == "high":
        kind = rng.choice(("runs", "period", "lz"))
        if kind == "runs":
            out = bytearray()
            while len(out) < length:
                out += bytes([rng.randrange(256)]) * rng.randint(20, 400)
            return kind, bytes(out[:length])
        if kind == "period":
            unit = rng.randbytes(rng.randint(1, 40))
            return kind, (unit * (length // len(unit) + 1))[:length]
        return kind, lz_stream(
            rng, length, rng.uniform(0.9, 0.98),
            lambda: rng.randint(19, 700),
            lambda: rng.randbytes(rng.randint(1, 20)))
    if level == "medium":
        kind = rng.choice(("text", "alphabet", "lz"))
        if kind == "text":
            return kind, text_words(rng, length)[:length]
        if kind == "alphabet":
            symbols = rng.randbytes(rng.randint(2, 4))
            return kind, bytes(rng.choice(symbols) for _ in range(length))
        return kind, lz_stream(
            rng, length, rng.uniform(0.4, 0.7),
            lambda: rng.randint(4, 40),
            lambda: rng.randbytes(rng.randint(1, 30)))
    if level == "low":
        return "lz", lz_stream(
            rng, length, rng.uniform(0.3, 0.5),
            lambda: rng.randint(4, 12),
            lambda: rng.randbytes(rng.randint(4, 40)))
    return "random", rng.randbytes(length)


def ratio(data):
    return len(lz4_block(data)) / max(1, len(data))


def library_compress(rng, data):
    """Compress with the lz4 library in a random mode; return (label, block)."""
    mode = rng.choice(("default", "fast", "hc"))
    if mode == "default":
        return mode, lz4_block(data)
    level = rng.randint(1, 64) if mode == "fast" else rng.randint(1, 12)
    return f"{mode}/{level}", lz4_block(data, mode, level)


@cocotb.test()
async def random_vectors_test(dut):
    hash_table = await setup(dut)

    seed = int(os.environ.get("LZ4_RANDOM_SEED", random.randrange(1 << 32)))
    cases = int(os.environ.get("LZ4_RANDOM_CASES", "2" if GATES else "4"))
    max_len = int(os.environ.get("LZ4_RANDOM_MAX_LEN", min(1200, MAX_LEN // 4)))
    dut._log.info(
        "random vectors: LZ4_RANDOM_SEED=%d LZ4_RANDOM_CASES=%d "
        "LZ4_RANDOM_MAX_LEN=%d", seed, cases, max_len)
    rng = random.Random(seed)

    for case in range(cases):
        job = dict(spi_status=rng.random() < 0.5,
                   read_delay_ns=rng.choice((3, 18)))

        # hardware compression: bit-exact with the model, valid LZ4
        level = LEVELS[case % len(LEVELS)]
        kind, data = random_vector(rng, max_len, level)
        where = f"(LZ4_RANDOM_SEED={seed}, case {case}, {level}/{kind})"
        block = await check_compress(dut, data, hash_table, where=where, **job)
        dut._log.info(
            "case %d: compress %s/%s, %d -> %d bytes (lz4 ratio %.0f%%)",
            case, level, kind, len(data), len(block), 100 * ratio(data))

        # hardware decompression of the hardware's own block
        if rng.random() < 0.5:
            await check_decompress(dut, block, data, where=f"round trip {where}",
                                   **job)

        # hardware decompression of an lz4-library block
        level = LEVELS[(case + 2) % len(LEVELS)]
        kind, data = random_vector(rng, max_len, level)
        label, block = library_compress(rng, data)
        where = f"(LZ4_RANDOM_SEED={seed}, case {case}, {level}/{kind}, lz4 {label})"
        await check_decompress(dut, block, data, where=where, **job)
        dut._log.info(
            "case %d: decompress %s/%s (lz4 %s), %d -> %d bytes",
            case, level, kind, label, len(block), len(data))
