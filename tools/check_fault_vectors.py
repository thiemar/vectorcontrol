#!/usr/bin/env python3
"""Fail if a fault or unused vector in the application's vector table does not stop the bridge.

Every entry of the app_vectors table (the start of .text) from NMI onwards must point either at
app_unhandled_vector (which clears TIM1 MOE and drops the gate drive) or at a
handler the firmware defines on purpose. The core fault vectors (NMI,
HardFault, MemManage, BusFault, UsageFault) must be app_unhandled_vector, and
no vector may point at an instruction that branches to itself.
"""

import argparse
import re
import subprocess
import sys

FAULT_VECTORS = {2: "NMI", 3: "HardFault", 4: "MemManage", 5: "BusFault", 6: "UsageFault"}
HANDLER = "app_unhandled_vector"


def symbols(nm, elf):
    out = subprocess.check_output([nm, "-n", "-S", elf], text=True)
    by_name, by_addr, sizes = {}, {}, {}
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 4:
            addr = int(parts[0], 16)
            by_name[parts[3]] = addr
            sizes[parts[3]] = int(parts[1], 16)
            by_addr.setdefault(addr, parts[3])
        elif len(parts) == 3:
            addr = int(parts[0], 16)
            by_name[parts[2]] = addr
            by_addr.setdefault(addr, parts[2])
    return by_name, by_addr, sizes


def vector_table(objdump, elf, start, size):
    out = subprocess.check_output(
        [objdump, "-s", "-j", ".text", f"--start-address=0x{start:x}",
         f"--stop-address=0x{start + size:x}", elf], text=True)
    data = bytearray()
    for line in out.splitlines():
        m = re.match(r"^\s*[0-9a-f]+((?: [0-9a-f]{2,8}){1,4})  ", line)
        if m:
            for word in m.group(1).split():
                data += bytes.fromhex(word)
    return [int.from_bytes(data[i:i + 4], "little") for i in range(0, len(data) - 3, 4)]


def self_loops(objdump, elf):
    """Addresses of instructions that branch to themselves (b . / b.n . / b.w .)."""
    out = subprocess.check_output([objdump, "-d", elf], text=True)
    loops = set()
    for line in out.splitlines():
        m = re.match(r"^\s*([0-9a-f]+):\s+(?:[0-9a-f]{4}\s+){1,2}\s*b(?:\.n|\.w)?\s+([0-9a-f]+)\b", line)
        if m and int(m.group(1), 16) == int(m.group(2), 16):
            loops.add(int(m.group(1), 16))
    return loops


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--objdump", default="arm-none-eabi-objdump")
    ap.add_argument("--nm", default="arm-none-eabi-nm")
    ap.add_argument("elf")
    args = ap.parse_args()

    by_name, by_addr, sizes = symbols(args.nm, args.elf)
    for required in (HANDLER, "app_vectors"):
        if required not in by_name:
            print(f"ERROR: {required} is not in {args.elf}", file=sys.stderr)
            return 1
    handler = by_name[HANDLER]
    vectors = vector_table(args.objdump, args.elf, by_name["app_vectors"], sizes["app_vectors"])
    loops = self_loops(args.objdump, args.elf)
    if len(vectors) < 16:
        print(f"ERROR: .app_vectors in {args.elf} has only {len(vectors)} entries", file=sys.stderr)
        return 1

    errors = []
    for index, entry in enumerate(vectors[2:], start=2):
        target = entry & ~1
        name = by_addr.get(target, f"0x{target:08x}")
        if index in FAULT_VECTORS and target != handler:
            errors.append(f"vector {index} ({FAULT_VECTORS[index]}) -> {name}, expected {HANDLER}")
        elif target in loops:
            errors.append(f"vector {index} -> {name}, which branches to itself")

    if errors:
        print(f"ERROR: fault vectors in {args.elf} do not stop the bridge:", file=sys.stderr)
        for e in errors:
            print("  " + e, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
