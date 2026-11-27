"""Reassemble L4 Serial chunks; print complete L4 records and report missing chunks.

Usage: python tests/decode_location_l4_trace.py [serial-log.txt]
With no file argument, reads stdin. Does not write files or access a device.
"""
import argparse
import re
import sys

CHUNK = re.compile(r"\[RID LOCATION L4 (?:GUARD|BLE|GAP)\] @(\d+):(\d+)/(\d+) (.*)$")

def decode(stream):
    pending, rejected = {}, set()
    errors = 0
    maximum_record = None
    for raw in stream:
        line = raw.rstrip("\r\n")
        match = CHUNK.search(line)
        if not match:
            if line.startswith("[RID LOCATION L4 ") and " @" not in line:
                print(line)
            continue
        record, offset, total = map(int, match.group(1, 2, 3))
        if record in rejected:
            continue
        if record not in pending:
            expected = 1 if maximum_record is None else maximum_record + 1
            if record != expected:
                print(f"INCOMPLETE L4 output: expected record {expected}, received {record}", file=sys.stderr)
                errors += 1
            maximum_record = record if maximum_record is None else max(maximum_record, record)
        text = match.group(4)
        old = pending.get(record, (total, ""))
        if total > 767 or old[0] != total or offset != len(old[1]) or offset + len(text) > total:
            print(f"INCOMPLETE L4 record {record}: missing/conflicting chunk at offset {offset}", file=sys.stderr)
            errors += 1
            rejected.add(record)
            pending.pop(record, None)
            continue
        value = old[1] + text
        if len(value) == total:
            print(value)
            pending.pop(record, None)
        else:
            pending[record] = (total, value)
    for record in pending:
        print(f"INCOMPLETE L4 record {record}: final chunk missing", file=sys.stderr)
        errors += 1
    return 1 if errors else 0

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", nargs="?")
    args = parser.parse_args()
    if args.log:
        with open(args.log, encoding="utf-8", errors="replace") as stream:
            return decode(stream)
    return decode(sys.stdin)

if __name__ == "__main__":
    sys.exit(main())
