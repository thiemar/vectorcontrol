#!/usr/bin/env python3
"""The image tool's descriptor must pass the bootloader's own CRC check.

Builds synthetic application images (a descriptor as the linker script and
configuration.cpp lay it out, at an 8-byte boundary, with lengths that need
padding and that do not), stamps them with tools/make_can_boot_descriptor.py,
and checks each with boot_descriptor_check, which runs the bootloader's
crc64_add_word the way is_app_valid does.
"""

import argparse
import os
import random
import struct
import subprocess
import sys


def make_image(length, descriptor_offset, seed):
    rng = random.Random(seed)
    body = bytearray(rng.getrandbits(8) for _ in range(length))
    descriptor = struct.pack("<8sQLLBB6s", b"APDesc00", 0, 0, 0, 0, 1, b"\xff" * 6)
    body[descriptor_offset:descriptor_offset + len(descriptor)] = descriptor
    return bytes(body)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tool", required=True)
    ap.add_argument("--checker", required=True)
    ap.add_argument("--workdir", required=True)
    args = ap.parse_args()

    failures = 0
    cases = [(4096, 0x188), (4097, 0x188), (4098, 0x200), (4099, 0x200), (17676, 0x188)]
    for n, (length, offset) in enumerate(cases):
        src = os.path.join(args.workdir, f"descriptor_case_{n}.bin")
        dst = os.path.join(args.workdir, f"descriptor_case_{n}.out.bin")
        with open(src, "wb") as f:
            f.write(make_image(length, offset, n))
        subprocess.check_call([sys.executable, args.tool, "--vcs-commit", "6bc7bcfd", src, dst])
        with open(dst, "rb") as f:
            out = f.read()
        if len(out) % 4:
            print(f"FAIL case {n}: output length {len(out)} is not word aligned")
            failures += 1
        vcs_commit = struct.unpack_from("<L", out, offset + 20)[0]
        if vcs_commit != 0x6bc7bcfd:
            print(f"FAIL case {n}: vcs_commit 0x{vcs_commit:08x}")
            failures += 1
        r = subprocess.run([args.checker, dst], capture_output=True, text=True)
        if r.returncode != 0:
            print(f"FAIL case {n} (length {length}): bootloader CRC check failed: "
                  f"{r.stdout.strip()} {r.stderr.strip()}")
            failures += 1
        else:
            print(f"ok case {n} (length {length}): {r.stdout.strip()}")

    print(f"test_boot_descriptor: {len(cases)} cases, {failures} failures")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
