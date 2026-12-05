import os
import random
from pathlib import Path

import cocotb
import lz4.block
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, ReadOnly, RisingEdge, Timer

import golden


GATES = os.environ.get("GATES") == "yes"
CLOCK_PERIOD_NS = 20
HASH_BASE = 0x100000
HASH_STRIDE = 16


def initial_byte(address):
    return address & 0xFF


def load_hash_table_from_model(dut, check_initial=True):
    memory = dut.psram_model.mem
    table = [0] * 65536
    for index in range(65536):
        address = HASH_BASE + HASH_STRIDE * index
        byte0 = int(memory[address].value)
        byte1 = int(memory[address + 1].value)
        if check_initial:
            assert byte0 == initial_byte(address)
            assert byte1 == initial_byte(address + 1)
        # entry nibbles are stored in the order 2, 1, 0, 3
        n2 = (byte0 >> 4) & 0xF
        n1 = byte0 & 0xF
        n0 = (byte1 >> 4) & 0xF
        n3 = byte1 & 0xF
        table[index] = (n3 << 12) | (n2 << 8) | (n1 << 4) | n0
    return table


def gpio_status(dut):
    pins = int(dut.uo_out.value)
    return (
        0xA0
        | (((pins >> 4) & 1) << 3)
        | (((pins >> 3) & 1) << 2)
        | (((pins >> 2) & 1) << 1)
        | ((pins >> 1) & 1)
    )


async def reset_design(dut, delay_ns, powerup_delay=False):
    dut.ui_in.value = 0x04
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    if powerup_delay:
        await ClockCycles(dut.clk, 7490)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 40)
    assert (int(dut.uio_out.value) & 0x81) == 0x81


async def count_engine_blocked_cycles(dut, cycles):
    while True:
        await RisingEdge(dut.clk)
        await ReadOnly()
        flags = tuple(
            str(dut.uo_out[index].value) for index in (1, 2, 3, 4)
        )
        if any(flag not in ("0", "1") for flag in flags):
            continue
        in_ready, out_valid, done, error = (int(flag) for flag in flags)
        if (
            int(dut.user_project.engine.state.value) != 0
            and not in_ready
            and not out_valid
            and not done
            and not error
        ):
            cycles[0] += 1


async def spi_transaction(dut, command=0, data=0):
    ui_base = 0
    dut.ui_in.value = ui_base | 0x04
    await ClockCycles(dut.clk, 4)
    dut.ui_in.value = ui_base
    await ClockCycles(dut.clk, 4)

    received = []
    for outgoing in (command, data):
        incoming = 0
        for bit in range(7, -1, -1):
            value = (outgoing >> bit) & 1
            dut.ui_in.value = ui_base | (value << 1)
            await ClockCycles(dut.clk, 1)
            incoming = (incoming << 1) | (int(dut.uo_out.value) & 1)
            dut.ui_in.value = ui_base | 0x01 | (value << 1)
            await ClockCycles(dut.clk, 4)
            dut.ui_in.value = ui_base | (value << 1)
            await ClockCycles(dut.clk, 4)
        received.append(incoming)

    dut.ui_in.value = ui_base | 0x04
    await ClockCycles(dut.clk, 4)
    assert (received[0] & 0xF0) == 0xA0
    return received[0], received[1]


async def run_job(dut, payload, mode, poll_status=True, expect_error=False):
    payload = bytes(payload)
    output = bytearray()
    index = 0
    ended = False
    error_seen = False
    engine_blocked_cycles = [0]
    monitor = cocotb.start_soon(
        count_engine_blocked_cycles(dut, engine_blocked_cycles)
    )

    await spi_transaction(dut, 0x80 | (mode << 6), 0)
    rounds = 0
    while rounds < int(os.environ.get("JOB_ROUND_LIMIT", "200000")):
        rounds += 1
        if poll_status:
            status, _ = await spi_transaction(dut, 0, 0)
        else:
            await ClockCycles(dut.clk, 1)
            status = gpio_status(dut)

        if status & 0x08:
            error_seen = True

        if status & 0x02:
            _, result_byte = await spi_transaction(dut, 0x02, 0)
            output.append(result_byte)
        elif index < len(payload) and (status & 0x01):
            command = 0x01
            if index == len(payload) - 1:
                command |= 0x04
                ended = True
            await spi_transaction(dut, command, payload[index])
            index += 1
        elif index == len(payload) and not ended and (status & 0x01):
            await spi_transaction(dut, 0x04, 0)
            ended = True
        elif status & 0x04:
            break
        else:
            await ClockCycles(dut.clk, 1)
    else:
        raise AssertionError(
            f"LZ4 job timed out: input={index}/{len(payload)}, "
            f"output={len(output)}, status=0x{status:02x}, "
            f"engine_state={int(dut.user_project.engine.state.value)}, "
            f"ps_busy={int(dut.user_project.ps_busy.value)}, "
            f"psram_cs_n={int(dut.user_project.psram_cs_n.value)}, "
            f"W={int(dut.user_project.engine.W.value)}, "
            f"P={int(dut.user_project.engine.P.value)}, "
            f"Q={int(dut.user_project.engine.Q.value)}, "
            f"E={int(dut.user_project.engine.E.value)}, "
            f"A={int(dut.user_project.engine.A.value)}, "
            f"T={int(dut.user_project.engine.T.value)}, "
            f"cur=0x{int(dut.user_project.engine.cur.value):08x}, "
            f"in_full={int(dut.user_project.engine.in_full.value)}, "
            f"end_flag={int(dut.user_project.engine.end_flag.value)}, "
            f"error={int(dut.user_project.engine.error.value)}, "
            f"in_ready={int(dut.user_project.in_ready.value)}, "
            f"spi_snapshot={int(dut.user_project.spi.st_in_ready.value)}"
        )

    monitor.cancel()
    assert error_seen == expect_error, (
        f"unexpected error={error_seen}, state={int(dut.user_project.engine.state.value)}, "
        f"P={int(dut.user_project.engine.P.value)}, "
        f"Q={int(dut.user_project.engine.Q.value)}, "
        f"E=0x{int(dut.user_project.engine.E.value):04x}, "
        f"cur=0x{int(dut.user_project.engine.cur.value):08x}, "
        f"input={index}/{len(payload)}, output={len(output)}"
    )
    assert (int(dut.uio_out.value) & 0x81) == 0x81
    return bytes(output), engine_blocked_cycles[0]


def overlapping_block(offset, seed, match_length=300):
    encoded = bytearray([(len(seed) << 4) | 0x0F])
    encoded.extend(seed)
    encoded.extend((offset, 0))
    remaining = match_length - 19
    while remaining >= 255:
        encoded.append(255)
        remaining -= 255
    encoded.append(remaining)
    encoded.append(0x50)
    encoded.extend(b"12345")
    expected = bytearray(seed)
    for _ in range(match_length):
        expected.append(expected[-offset])
    expected.extend(b"12345")
    return bytes(encoded), bytes(expected)


@cocotb.test()
async def codec_test(dut):
    cocotb.start_soon(Clock(dut.clk, CLOCK_PERIOD_NS, unit="ns").start())
    await Timer(1, unit="ns")

    await reset_design(dut, delay_ns=18, powerup_delay=True)
    hash_table = load_hash_table_from_model(dut)

    rng = random.Random(0x4C5A34)
    license_path = Path(__file__).resolve().parents[1] / "LICENSE"
    license_text = license_path.read_bytes() if license_path.exists() else (
        b"Copyright 2026. This implementation is licensed under Apache-2.0. "
    )
    text_data = (license_text * 2)[:2048]
    random_data = bytes(rng.randrange(256) for _ in range(2300))
    long_prefix = bytes(rng.randrange(256) for _ in range(320))
    long_data = long_prefix + (b"XYZ" * 220)
    repeat_data = b"ab" * 512

    if GATES:
        compress_cases = [b"", b"gate-level LZ4 test " * 8]
    else:
        compress_cases = (
            [b""] + [bytes([value]) * value for value in range(1, 21)]
            + [bytes(256), random_data, repeat_data, text_data, long_data]
        )

    compressed_outputs = []
    engine_cycles_per_byte = {}
    for data in compress_cases:
        expected = golden.compress(data, hash_table)
        actual, blocked_cycles = await run_job(
            dut, data, mode=0, poll_status=True
        )
        assert actual == expected, (
            f"compress mismatch for {len(data)} input bytes: "
            f"{actual[:32].hex()} != {expected[:32].hex()}"
        )
        assert lz4.block.decompress(
            actual, uncompressed_size=len(data)
        ) == data
        compressed_outputs.append((data, actual))
        if data is text_data or data is random_data:
            engine_cycles_per_byte[
                "text" if data is text_data else "random"
            ] = (
                blocked_cycles / len(data)
            )

    if "text" in engine_cycles_per_byte:
        dut._log.info(
            "compress engine-blocked cycles/input byte: text %.2f",
            engine_cycles_per_byte["text"],
        )
    if "random" in engine_cycles_per_byte:
        dut._log.info(
            "compress engine-blocked cycles/input byte: random %.2f",
            engine_cycles_per_byte["random"],
        )

    await reset_design(dut, delay_ns=3)
    if GATES:
        decompress_cases = [
            (b"small gate decompress " * 8, "default"),
            (compress_cases[-1], "hardware"),
        ]
    else:
        decompress_cases = [
            (text_data[:512], "default"),
            (random_data[:256], "high"),
            (compressed_outputs[-2][0], "hardware"),
        ]

    decompress_engine_cycles_per_byte = None
    for data, source in decompress_cases:
        if source == "hardware":
            compressed = next(
                encoded for original, encoded in compressed_outputs
                if original == data
            )
        elif source == "high":
            compressed = lz4.block.compress(
                data,
                mode="high_compression",
                compression=12,
                store_size=False,
            )
        else:
            compressed = lz4.block.compress(data, store_size=False)
        actual, blocked_cycles = await run_job(
            dut, compressed, mode=1, poll_status=True
        )
        assert actual == data
        if decompress_engine_cycles_per_byte is None:
            decompress_engine_cycles_per_byte = blocked_cycles / len(compressed)

    dut._log.info(
        "decompress engine-blocked cycles/input byte: %.2f",
        decompress_engine_cycles_per_byte or 0.0,
    )

    if not GATES:
        for offset, seed in ((1, b"A"), (2, b"AB"), (3, b"ABC")):
            encoded, expected = overlapping_block(offset, seed)
            actual, _ = await run_job(
                dut, encoded, mode=1, poll_status=False
            )
            assert actual == expected

        for malformed in (b"\x10A\x00\x00", b"\x10A\x02\x00"):
            actual, _ = await run_job(
                dut,
                malformed,
                mode=1,
                poll_status=False,
                expect_error=True,
            )
            assert actual == b"A"

        interleave_data = b"interleave-" * 64
        expected = golden.compress(interleave_data, hash_table)
        actual, _ = await run_job(
            dut, interleave_data, mode=0, poll_status=False
        )
        assert actual == expected


@cocotb.test()
async def quick_smoke_test(dut):
    cocotb.start_soon(Clock(dut.clk, CLOCK_PERIOD_NS, unit="ns").start())
    await Timer(1, unit="ns")
    await reset_design(dut, delay_ns=18, powerup_delay=True)
    hash_table = load_hash_table_from_model(dut, check_initial=False)

    payload = b"single-register SPI smoke test"
    expected = golden.compress(payload, hash_table)
    actual, _ = await run_job(dut, payload, mode=0)
    assert actual == expected

    encoded = lz4.block.compress(payload, store_size=False)
    actual, _ = await run_job(dut, encoded, mode=1)
    assert actual == payload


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
            unit = rng.randbytes(rng.randint(1, 40)) or b"x"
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
    return len(lz4.block.compress(data, store_size=False)) / max(1, len(data))


def library_compress(rng, data):
    """Compress with the lz4 library in a random mode; return (label, block)."""
    mode = rng.choice(("default", "fast", "hc"))
    if mode == "default":
        return mode, lz4.block.compress(data, store_size=False)
    if mode == "fast":
        level = rng.randint(1, 64)
        return f"fast/{level}", lz4.block.compress(
            data, mode="fast", acceleration=level, store_size=False)
    level = rng.randint(1, 12)
    return f"hc/{level}", lz4.block.compress(
        data, mode="high_compression", compression=level, store_size=False)


@cocotb.test()
async def random_vectors_test(dut):
    cocotb.start_soon(Clock(dut.clk, CLOCK_PERIOD_NS, unit="ns").start())
    await Timer(1, unit="ns")
    await reset_design(dut, delay_ns=18, powerup_delay=True)
    hash_table = load_hash_table_from_model(dut, check_initial=False)

    seed = int(os.environ.get("LZ4_RANDOM_SEED", random.randrange(1 << 32)))
    cases = int(os.environ.get("LZ4_RANDOM_CASES", "2" if GATES else "4"))
    max_len = int(os.environ.get("LZ4_RANDOM_MAX_LEN",
                                 "64" if GATES else "1200"))
    dut._log.info(
        "random vectors: LZ4_RANDOM_SEED=%d LZ4_RANDOM_CASES=%d "
        "LZ4_RANDOM_MAX_LEN=%d", seed, cases, max_len)
    rng = random.Random(seed)

    for case in range(cases):
        where = f"(LZ4_RANDOM_SEED={seed}, case {case})"
        poll = rng.random() < 0.5

        # hardware compression: bit-exact with the model, valid LZ4
        level = LEVELS[case % len(LEVELS)]
        kind, data = random_vector(rng, max_len, level)
        expected = golden.compress(data, hash_table)
        actual, _ = await run_job(dut, data, mode=0, poll_status=poll)
        dut._log.info(
            "case %d: compress %s/%s, %d -> %d bytes (lz4 ratio %.0f%%)",
            case, level, kind, len(data), len(actual), 100 * ratio(data))
        assert actual == expected, (
            f"compress mismatch {where}: {level}/{kind} len={len(data)} "
            f"input={data[:32].hex()} got={actual[:32].hex()} "
            f"want={expected[:32].hex()}")
        assert lz4.block.decompress(
            actual, uncompressed_size=len(data)) == data, where

        # hardware decompression of the hardware's own block
        if rng.random() < 0.5:
            roundtrip, _ = await run_job(dut, actual, mode=1,
                                         poll_status=poll)
            assert roundtrip == data, f"hardware round trip failed {where}"

        # hardware decompression of an lz4-library block
        level = LEVELS[(case + 2) % len(LEVELS)]
        kind, data = random_vector(rng, max_len, level)
        label, block = library_compress(rng, data)
        actual, _ = await run_job(dut, block, mode=1, poll_status=poll)
        dut._log.info(
            "case %d: decompress %s/%s (lz4 %s), %d -> %d bytes",
            case, level, kind, label, len(block), len(data))
        assert actual == data, (
            f"decompress mismatch {where}: {level}/{kind} lz4={label} "
            f"block={block[:32].hex()} got {len(actual)} bytes, "
            f"want {len(data)}")
