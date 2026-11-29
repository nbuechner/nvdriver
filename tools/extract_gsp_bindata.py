#!/usr/bin/env python3
"""Extract the GSP boot ucodes (Booter Load/Unload, GspRmBoot) from the generated bindata C
files of an NVIDIA open-gpu-kernel-modules checkout into one firmware container per chip.

These blobs are compiled into the stock kernel module; the Rust driver loads the container with
request_firmware instead of embedding NVIDIA binaries in this repository. Nothing is written
into the repository tree: pass --out a directory such as /lib/firmware/nvidia-rs/620.73.04.

    python3 tools/extract_gsp_bindata.py --src <open-gpu-kernel-modules-620.73.04> \
        --chip AD102 --out target/firmware/nvidia-rs/620.73.04

Container (little-endian), parsed by src/nvidia/src/gpu/gsp_bindata.rs:
    magic  "NVRSBND1"
    u32    version (1)
    u32    entry count N
    N x    { char name[48] (NUL padded, "<Archive>/<LABEL>"), u32 offset, u32 size }
    data   entries at their offsets (from file start), each 8-byte aligned
"""
import argparse
import os
import re
import struct
import sys
import zlib

ARCHIVES = ("BooterLoadUcode", "BooterUnloadUcode", "GspRmBoot")
MAGIC = b"NVRSBND1"
NAME_BYTES = 48


def parse_file(path, archive, chip):
    text = open(path).read()
    entries = []
    for block in text.split("// FUNCTION: ")[1:]:
        m = re.match(r'kgspGetBinArchive(\w+?)_(\w+)\("BINDATA_LABEL_(\w+)"\)', block)
        if not m or m.group(1) != archive or m.group(2) != chip:
            continue
        label = m.group(3)
        compressed = re.search(r"// COMPRESSION: (YES|NO)", block).group(1) == "YES"
        size = int(re.search(r"// DATA SIZE \(bytes\): (\d+)", block).group(1))
        csize = size
        if compressed:
            csize = int(re.search(r"// COMPRESSED SIZE \(bytes\): (\d+)", block).group(1))
        body = re.search(r"_data\[\] = \s*\{(.*?)\};", block, re.S).group(1)
        words = [int(w, 16) for w in re.findall(r"0x([0-9a-fA-F]+)ULL", body)]
        raw = b"".join(struct.pack("<Q", w) for w in words)[:csize]
        if len(raw) != csize:
            raise SystemExit(f"{path}: {label}: expected {csize} stored bytes, found {len(raw)}")
        if compressed:
            d = zlib.decompressobj(-15)  # raw deflate
            raw = d.decompress(raw) + d.flush()
        if len(raw) != size:
            raise SystemExit(f"{path}: {label}: inflated to {len(raw)} bytes, expected {size}")
        entries.append((f"{archive}/{label}", raw))
    return entries


def build_container(entries):
    header = len(MAGIC) + 8 + len(entries) * (NAME_BYTES + 8)
    off = (header + 7) & ~7
    table, blobs = b"", b""
    for name, data in entries:
        n = name.encode()
        if len(n) >= NAME_BYTES:
            raise SystemExit(f"name too long: {name}")
        table += n.ljust(NAME_BYTES, b"\0") + struct.pack("<II", off + len(blobs), len(data))
        blobs += data + b"\0" * (-len(data) % 8)
    out = MAGIC + struct.pack("<II", 1, len(entries)) + table
    out += b"\0" * (off - len(out)) + blobs
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--src", required=True, help="open-gpu-kernel-modules checkout")
    ap.add_argument("--chip", required=True, help="e.g. AD102, GA102, TU102, TU116, GA100")
    ap.add_argument("--out", required=True, help="output directory")
    a = ap.parse_args()
    gen = os.path.join(a.src, "src", "nvidia", "generated")
    entries = []
    for arc in ARCHIVES:
        path = os.path.join(gen, f"g_bindata_kgspGetBinArchive{arc}_{a.chip}.c")
        if not os.path.exists(path):
            print(f"skip {arc}: no {os.path.basename(path)}", file=sys.stderr)
            continue
        entries += parse_file(path, arc, a.chip)
    if not entries:
        raise SystemExit("no entries found")
    os.makedirs(a.out, exist_ok=True)
    dest = os.path.join(a.out, f"gsp_boot_{a.chip.lower()}.bin")
    open(dest, "wb").write(build_container(entries))
    for name, data in entries:
        print(f"{name:48s} {len(data):8d} bytes")
    print(f"wrote {dest}")


if __name__ == "__main__":
    main()
