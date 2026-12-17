#!/usr/bin/env python3
"""Convert real-world Modbus RTU captures (CSV or live COM port) to TRACE.BIN.

TRACE.BIN uses the same 4-byte little-endian record format as src/modbus.asm:
  <B direction (0=master, 1=slave, 0FFh=end), B byte, H gap_ticks>
where 1 tick = half a character time (~0.573 ms at 9600 baud 8E1).

Usage:
  python tools/import_trace.py csv tests/real_industrial_capture.csv -o tests/out/TRACE.BIN
  python tools/import_trace.py sigrok tests/brainchild-io-16do.sr -o capture.csv --functions 3,6
  python tools/import_trace.py capture --port COM3 --baud 9600 --seconds 5 -o tests/out/TRACE.BIN
"""
import argparse
import csv
import os
import re
import struct
import sys
import time
import zipfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import reference as ref

TICK_MS = 0.573  # 11 bits / 9600 baud / 2 * 1000 ms
MAX_RECORDS = 1023  # file_buf in modbus.asm is 4096 bytes (1023 * 4 + 4-byte sentinel)


def ms_to_ticks(ms, tick_ms=TICK_MS):
    return max(0, min(65535, int(round(ms / tick_ms))))


def tick_ms_for(baud):
    """Half a character time (11 bits) in ms."""
    return TICK_MS if baud == 9600 else 11.0 / baud * 1000.0 / 2.0


def parse_dir(val):
    s = val.strip().upper()
    if s in ("0", "M", "MASTER", "TX"):
        return ref.MASTER
    if s in ("1", "S", "SLAVE", "RX"):
        return ref.SLAVE
    raise ValueError("Invalid direction %r (expected M/0 or S/1)" % val)


def load_csv(path):
    records = []
    with open(path, "r", encoding="utf-8", newline="") as f:
        text = f.read()
    # optional comment line "# baud: 19200"; without it 9600 is assumed
    m = re.search(r"^#\s*baud:\s*(\d+)", text, re.M)
    tick_ms = tick_ms_for(int(m.group(1)) if m else 9600)
    lines = [line for line in text.splitlines() if line.strip() and not line.lstrip().startswith("#")]
    reader = csv.DictReader(lines)
    for row in reader:
        direction = parse_dir(row["dir"])
        first_gap = ms_to_ticks(float(row["gap_ms"]), tick_ms)
        raw_bytes = [int(tok, 16) for tok in row["hex_bytes"].replace(",", " ").split()]
        for idx, b in enumerate(raw_bytes):
            records.append((direction, b, first_gap if idx == 0 else 0))
    return records


def sigrok_frames(path, baud):
    """Decode a 1 MHz sigrok capture (probe 0 = RX, 1 = TX, RS-232 levels, 8E1).

    Returns [(direction, silence before the frame in ms, bytes)]; TX = master.
    """
    with zipfile.ZipFile(path) as z:
        meta = z.read("metadata").decode()
        if "samplerate=1 MHz" not in meta or "unitsize=2" not in meta:
            sys.exit("Only 1 MHz sigrok captures with unitsize=2 are supported")
        names = [n for n in z.namelist() if re.fullmatch(r"logic-1-\d+", n)]
        names.sort(key=lambda n: int(n.split("-")[-1]))
        samples = b"".join(z.read(n) for n in names)[::2]     # low byte has both probes
    bit = 1e6 / baud                                          # samples per bit
    found = []
    for probe, direction in ((0, ref.SLAVE), (1, ref.MASTER)):
        line = [1 - (s >> probe & 1) for s in samples]        # RS-232 is inverted
        i = 1
        while i < len(line) - int(11 * bit):
            if not (line[i - 1] == 1 and line[i] == 0):       # wait for a start bit
                i += 1
                continue
            bits = [line[int(i + (k + 0.5) * bit)] for k in range(11)]
            if bits[0] != 0 or bits[10] != 1 or sum(bits[1:10]) % 2:
                sys.exit("Framing or parity error at sample %d (wrong --baud?)" % i)
            found.append((i, direction, sum(bits[1 + k] << k for k in range(8))))
            i = int(i + 10.5 * bit)
    found.sort()
    frames, prev_end = [], None
    for start, direction, value in found:
        gap = 0.0 if prev_end is None else max(0.0, (start - prev_end) / 1000.0)
        if frames and frames[-1][0] == direction and ms_to_ticks(gap, tick_ms_for(baud)) <= 3:
            frames[-1][2].append(value)
        else:
            frames.append((direction, gap, [value]))
        prev_end = start + 11 * bit
    return frames


def write_capture_csv(frames, baud, source, out_path, functions=None):
    """Write decoded frames; each gap is the silence measured before that frame."""
    kept = [f for f in frames if functions is None or (f[2][1] & 0x7F) in functions]
    with open(out_path, "w", encoding="utf-8", newline="\n") as f:
        f.write("# Decoded by tools/import_trace.py from %s\n" % os.path.basename(source))
        f.write("# Real device: Brainchild IO-16DO module, public-domain capture from sigrok-dumps\n")
        f.write("# https://github.com/sigrokproject/sigrok-dumps/tree/master/uart/modbus_rtu/brainchild_io_16do\n")
        f.write("# Kept %d of %d frames%s\n" % (len(kept), len(frames), "" if functions is None else
                " (functions %s only)" % ", ".join("%02Xh" % x for x in sorted(functions))))
        f.write("# baud: %d\ngap_ms,dir,hex_bytes,note\n" % baud)
        for d, gap, data in kept:
            f.write("%.3f,%s,%s,function %02Xh %s\n" % (gap, "M" if d == ref.MASTER else "S",
                    " ".join("%02X" % b for b in data), data[1], "request" if d == ref.MASTER else "reply"))
    print("Wrote %s (%d of %d frames)" % (out_path, len(kept), len(frames)))


def capture_serial(port, baud, seconds):
    try:
        import serial
    except ImportError:
        sys.exit("pyserial is required for live COM capture: pip install pyserial")

    records = []
    tick_ms = (11.0 / baud) * 1000.0 / 2.0
    print(f"Listening on {port} at {baud} baud for {seconds}s (Ctrl+C to stop early)...")
    with serial.Serial(port, baudrate=baud, bytesize=8, parity="E", stopbits=1, timeout=0.05) as ser:
        deadline = time.perf_counter() + seconds
        last_ts = None
        while time.perf_counter() < deadline and len(records) < MAX_RECORDS:
            chunk = ser.read(64)
            if not chunk:
                continue
            now = time.perf_counter()
            for idx, b in enumerate(chunk):
                if last_ts is None:
                    gap_ticks = 20
                elif idx == 0:
                    gap_ms = (now - last_ts) * 1000.0
                    gap_ticks = max(0, min(65535, int(round(gap_ms / tick_ms))))
                else:
                    gap_ticks = 0
                # Passive RS-485 sniffers see one bus; mark 0=master, 1=slave heuristic
                direction = ref.MASTER if gap_ticks >= 7 and (b == 0x01 or len(records) == 0) else ref.SLAVE
                if records and gap_ticks < 7:
                    direction = records[-1][0]
                records.append((direction, b, gap_ticks))
                last_ts = now
    return records


def write_trace_bin(records, out_path):
    if len(records) > MAX_RECORDS:
        print(f"Warning: truncating {len(records)} records to {MAX_RECORDS} (4096-byte buffer limit)")
        records = records[:MAX_RECORDS]
    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    with open(out_path, "wb") as f:
        for d, b, gap in records:
            f.write(struct.pack("<BBH", d, b, gap))
        f.write(struct.pack("<BBH", ref.END, 0, 0))
    return records


def print_preview(records):
    lines, counts = ref.analyze(records)
    print(f"Records written: {len(records)} ({len(records) * 4 + 4} bytes)")
    print("Expected analyzer output:")
    for no, d, cls in lines:
        print(f"  Frame {no} ({'M' if d == ref.MASTER else 'S'}): {ref.CLASS_TEXT[cls]}")
    print(f"  Total frames: {sum(counts)}")


def main():
    ap = argparse.ArgumentParser(description="Import or capture real Modbus RTU traffic into TRACE.BIN")
    sub = ap.add_subparsers(dest="mode", required=True)

    p_csv = sub.add_parser("csv", help="Convert a CSV capture file into TRACE.BIN")
    p_csv.add_argument("input", help="Path to CSV file (gap_ms,dir,hex_bytes)")
    p_csv.add_argument("-o", "--output", default="tests/out/TRACE.BIN", help="Output TRACE.BIN path")

    p_cap = sub.add_parser("capture", help="Capture live RS-485 traffic from a COM port via pyserial")
    p_cap.add_argument("--port", required=True, help="Serial port (e.g. COM3 or /dev/ttyUSB0)")
    p_cap.add_argument("--baud", type=int, default=9600, help="Baud rate (default 9600)")
    p_cap.add_argument("--seconds", type=float, default=5.0, help="Capture duration in seconds")
    p_cap.add_argument("-o", "--output", default="tests/out/TRACE.BIN", help="Output TRACE.BIN path")

    p_sig = sub.add_parser("sigrok", help="Decode a sigrok .sr logic-analyzer capture into a CSV")
    p_sig.add_argument("input", help="Path to the .sr file (1 MHz, probe 0 = RX, probe 1 = TX)")
    p_sig.add_argument("--baud", type=int, default=19200, help="Baud rate (default 19200)")
    p_sig.add_argument("--functions", help="Keep only these function codes (hex), e.g. 3,6")
    p_sig.add_argument("-o", "--output", required=True, help="Output CSV path")

    args = ap.parse_args()
    if args.mode == "sigrok":
        functions = {int(x, 16) for x in args.functions.split(",")} if args.functions else None
        write_capture_csv(sigrok_frames(args.input, args.baud), args.baud, args.input, args.output, functions)
        return
    if args.mode == "csv":
        records = load_csv(args.input)
    else:
        records = capture_serial(args.port, args.baud, args.seconds)

    records = write_trace_bin(records, args.output)
    print(f"Wrote {args.output}")
    print_preview(records)


if __name__ == "__main__":
    main()
