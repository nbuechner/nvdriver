#!/usr/bin/env python3
"""Independent oracle for src/nvidia/src/gpu/gsp_nvkv.rs, written straight from the macro definitions in
open-gpu-kernel-modules 620.73.04 src/nvidia/inc/libraries/nvkv/nvkv.h (NVKV_KEY_COUNT / NVKV_KEY_IMM32 and the
nvkvSet* helpers). Prints the expected 64-bit words used by the `instruction_words_match_the_reference_macros` test."""


def head(op, idx, key, count):
    return (count << 32) | (op << 28) | ((idx & 0xFFF) << 16) | (key & 0xFFFF)


def words():
    w = [head(0, 0, 0x0102, 0xDEADBEEF)]
    w += [head(1, 0, 0x10, 3), 1 | (2 << 32), 3]
    w += [head(2, 5, 0x20, 2), 0x1122334455667788, 9]
    w += [head(4, 0, 0x30, 3), 7 | (8 << 32), 9]
    w += [head(3, 0, 0x40, 9), 0x0807060504030201, 9]
    s = b"NVRM\0"
    w += [head(3, 0, 0x50, len(s)), int.from_bytes(s.ljust(8, b"\0"), "little")]
    return w


if __name__ == "__main__":
    for x in words():
        print(f"0x{x:016x},")
