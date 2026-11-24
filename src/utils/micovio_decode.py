#!/usr/bin/env python3
"""Export a Betaflight MicoVIO telemetry log to one CSV per MAVLink message type."""

import argparse
from collections import Counter
from contextlib import ExitStack
import csv
from pathlib import Path
import re
import struct
import sys


# Fields in MAVLink wire order. Arrays are expanded into numbered CSV columns.
MESSAGES = {
    132: (
        "DISTANCE_SENSOR", 85, struct.Struct("<I3H4B6fB"),
        ["time_boot_ms", "min_distance", "max_distance", "current_distance",
         "type", "id", "orientation", "covariance", "horizontal_fov", "vertical_fov",
         *[f"quaternion[{i}]" for i in range(4)], "signal_quality"],
    ),
    331: (
        "ODOMETRY", 91, struct.Struct("<Q55f4Bb"),
        ["time_usec", "x", "y", "z", *[f"q[{i}]" for i in range(4)],
         "vx", "vy", "vz", "rollspeed", "pitchspeed", "yawspeed",
         *[f"pose_covariance[{i}]" for i in range(21)],
         *[f"velocity_covariance[{i}]" for i in range(21)],
         "frame_id", "child_frame_id", "reset_counter", "estimator_type", "quality"],
    ),
}


def checksum(data, extra):
    crc = 0xffff
    for byte in data + bytes([extra]):
        tmp = byte ^ (crc & 0xff)
        tmp ^= (tmp << 4) & 0xff
        crc = (crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)
    return crc


def packets(stream):
    while True:
        offset = stream.tell()
        prefix = stream.read(9)  # big-endian FC timestamp and MAVLink start byte
        if not prefix:
            return
        if len(prefix) < 9:
            raise ValueError(f"truncated record header at byte {offset}")
        stamp = int.from_bytes(prefix[:8], "big")
        magic = prefix[8]
        if magic not in (0xfd, 0xfe):
            raise ValueError(f"unsupported MAVLink frame at byte {offset}")
        version2 = magic == 0xfd
        header_size = 9 if version2 else 5
        header = stream.read(header_size)
        if len(header) != header_size:
            raise ValueError(f"truncated MAVLink header at byte {offset}")
        if version2 and header[1] & ~1:
            raise ValueError(f"unsupported MAVLink incompatibility flags at byte {offset}")
        length = header[0]
        trailer_size = 2 + (13 if version2 and header[1] & 1 else 0)
        body = stream.read(length + trailer_size)
        if len(body) < length + trailer_size:
            raise ValueError(f"truncated record body at byte {offset}")
        yield offset, stamp, header, body[:length], body[length:]


def parse_summary(payload):
    # STATUSTEXT has a one-byte severity followed by a 50-byte text field.
    text = payload[1:51].rstrip(b"\0")
    for kind, pattern in (("RX", rb"MVIO1 RX (\d+) DROP (\d+)"),
                          ("END", rb"MVIO1 END ERR (\d+) GAP (\d+)")):
        match = re.fullmatch(pattern, text)
        if match:
            return kind, tuple(map(int, match.groups()))
    return None


def report_summary(summary, decoded_count):
    matches = True
    if "RX" in summary:
        _, (received, dropped) = summary["RX"]
        print(f"FC received={received} dropped={dropped}", file=sys.stderr)
        if decoded_count != received - dropped:
            print(f"Count mismatch: FC received minus dropped is {received - dropped}, "
                  f"decoded {decoded_count}.", file=sys.stderr)
            matches = False
    if "END" in summary:
        _, (frame_errors, sequence_gaps) = summary["END"]
        print(f"FC frame_errors={frame_errors} sequence_gaps={sequence_gaps}", file=sys.stderr)
    if list(summary) != ["RX", "END"]:
        state = "absent" if not summary else "incomplete or out of order"
        print(f"End-of-session summary {state}; complete records were exported.", file=sys.stderr)
        return False
    if summary["RX"][0] != summary["END"][0]:
        print("End-of-session timestamps differ.", file=sys.stderr)
        return False
    return matches


def convert(input_path, output_dir):
    counts = Counter()
    previous_seq = {}
    discontinuities = Counter()
    errors = 0
    skipped = Counter()
    summary = {}

    with ExitStack() as files:
        stream = files.enter_context(input_path.open("rb"))
        output_dir.mkdir(parents=True, exist_ok=True)
        writers = {}
        for msgid, (name, _, _, fields) in MESSAGES.items():
            path = output_dir / f"{input_path.stem}.{name}.csv"
            if path.resolve() == input_path.resolve():
                raise ValueError("output would overwrite input")
            out = files.enter_context(path.open("w", newline="", encoding="utf-8"))
            writers[msgid] = csv.writer(out)
            writers[msgid].writerow(["fc_time_us", "sysid", "compid", "seq", *fields])

        try:
            for offset, stamp, header, payload, trailer in packets(stream):
                version2 = len(header) == 9
                msgid = int.from_bytes(header[6:9], "little") if version2 else header[4]
                seq, sysid, compid = header[3:6] if version2 else header[1:4]
                is_status = version2 and (msgid, sysid, compid) == (253, 1, 155)
                if not is_status and msgid not in MESSAGES:
                    skipped[msgid] += 1
                    continue
                if not payload or (not version2 and len(payload) != 14):
                    errors += 1
                    print(f"invalid payload length at byte {offset}", file=sys.stderr)
                    continue
                extra = 83 if is_status else MESSAGES[msgid][1]
                if checksum(header + payload, extra) != int.from_bytes(trailer[:2], "little"):
                    errors += 1
                    if errors == 1:
                        print(f"CRC mismatch, first at byte {offset}", file=sys.stderr)
                    continue

                if is_status:
                    part = parse_summary(payload)
                    if part is None:
                        skipped[msgid] += 1
                    else:
                        kind, totals = part
                        if kind in summary:
                            print(f"Repeated {kind} summary at byte {offset}", file=sys.stderr)
                            errors += 1
                        summary[kind] = (stamp, totals)
                    continue

                # MAVLink 2 may truncate any trailing zero bytes, including base fields.
                layout = MESSAGES[msgid][2]
                values = layout.unpack(payload[:layout.size].ljust(layout.size, b"\0"))
                source = (sysid, compid)
                if source in previous_seq and seq != (previous_seq[source] + 1) % 256:
                    discontinuities[source] += 1
                previous_seq[source] = seq
                writers[msgid].writerow([stamp, sysid, compid, seq, *values])
                counts[msgid] += 1
        except ValueError as exc:
            print(exc, file=sys.stderr)
            errors += 1

    for msgid, (name, _, _, _) in MESSAGES.items():
        print(f"{name} ({msgid}): {counts[msgid]} records", file=sys.stderr)
    for (sysid, compid) in sorted(previous_seq):
        print(f"sysid={sysid} compid={compid}: "
              f"{discontinuities[sysid, compid]} sequence discontinuities", file=sys.stderr)
    if any(discontinuities.values()):
        print("Sequence changes can include omitted message types, repeats or source restarts.",
              file=sys.stderr)
    if skipped:
        print(f"Skipped other message IDs (counts): {dict(skipped)}", file=sys.stderr)
    if errors:
        print(f"{errors} record errors; CSVs contain complete CRC-valid records.", file=sys.stderr)
    complete = report_summary(summary, sum(counts.values()))
    if not counts:
        print("No sensor packets decoded.", file=sys.stderr)
    return errors == 0 and complete and bool(counts)


def main():
    parser = argparse.ArgumentParser(description=__doc__, epilog=(
        "fc_time_us is the flight controller receive timestamp. Message field names and units "
        "follow MAVLink common.xml. The original sensor timestamps are included in each CSV. "
        "An incomplete file exports valid records and returns a nonzero exit status."))
    parser.add_argument("tlog", type=Path, help="SD card telemetry log, e.g. LOG00001.TLM")
    parser.add_argument("-o", "--output-dir", type=Path,
                        help="CSV directory (default: next to the input file)")
    args = parser.parse_args()
    try:
        success = convert(args.tlog, args.output_dir or args.tlog.parent)
    except (OSError, ValueError) as exc:
        parser.exit(1, f"{exc}\n")
    return 0 if success else 1


if __name__ == "__main__":
    sys.exit(main())
