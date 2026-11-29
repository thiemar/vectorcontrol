#!/usr/bin/env python3
"""Fail if an ARM ELF or object file uses double-precision floating-point arithmetic."""

import argparse
import re
import subprocess
import sys

DOUBLE_INSN = re.compile(
    r"\b(?:v\w+\.f64\b|__aeabi_d(?:add|sub|mul|div|cmpeq|cmplt|cmple|cmpge|cmpgt|"
    r"cdcmpeq|cdcmple|cdrcmple|2iz|2uiz|2lz|2ulz|2f|f2d|i2d|ui2d|l2d|ul2d)\b)"
)
FUNC_HEADER = re.compile(r"^[0-9a-f]+\s+<([^>]+)>:")


def check_file(objdump: str, path: str) -> list[tuple[str, str]]:
    out = subprocess.check_output([objdump, "-d", "-C", path], text=True)
    hits: list[tuple[str, str]] = []
    func = "<unknown>"
    for line in out.splitlines():
        m = FUNC_HEADER.match(line)
        if m:
            func = m.group(1)
            continue
        if DOUBLE_INSN.search(line):
            hits.append((func, line.strip()))
    return hits


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--objdump", default="arm-none-eabi-objdump")
    ap.add_argument("files", nargs="+")
    args = ap.parse_args()

    failed = False
    for f in args.files:
        hits = check_file(args.objdump, f)
        if hits:
            failed = True
            print(f"ERROR: double-precision arithmetic found in {f}:", file=sys.stderr)
            for func, line in hits[:40]:
                print(f"  [{func}] {line}", file=sys.stderr)
            if len(hits) > 40:
                print(f"  ... and {len(hits) - 40} more", file=sys.stderr)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
