#!/usr/bin/env python3
"""Independent Python implementation of s_allocateUcodeFromBinArchive / s_patchBooterUcodeSignature
(open-gpu-kernel-modules 620.73.04, kernel_gsp_booter.c, direct-boot path). Reads a container from
tools/extract_gsp_bindata.py and writes the patched Booter images for every (kind, DBG/PROD, fuse
version) to --out; the ignored Rust test real_container_prepares_booter_images compares against them:

    python3 tools/oracle_gsp_booter.py --bin gsp_boot_ad102.bin --out /tmp/booter-expect
    NV_GSP_BOOT_BIN=gsp_boot_ad102.bin NV_GSP_BOOTER_EXPECT_DIR=/tmp/booter-expect \
        cargo test -p nv-rs-core --lib real_container -- --ignored
"""
import argparse, os, struct


def load(path):
    d = open(path, "rb").read()
    assert d[:8] == b"NVRSBND1"
    n = struct.unpack_from("<I", d, 12)[0]
    ent = {}
    for i in range(n):
        o = 16 + i * 56
        name = d[o:o + 48].split(b"\0")[0].decode()
        off, sz = struct.unpack_from("<II", d, o + 48)
        ent[name] = d[off:off + sz]
    return ent


def prepare(ent, arc, debug, fuse):
    v = "DBG" if debug else "PROD"
    image = bytearray(ent[f"{arc}/IMAGE_{v}"])
    header = struct.unpack("<9I", ent[f"{arc}/HEADER_{v}"])
    sigs = ent[f"{arc}/SIG_{v}"]
    patch_loc, = struct.unpack("<I", ent[f"{arc}/PATCH_LOC"])
    patch_sig, = struct.unpack("<I", ent[f"{arc}/PATCH_SIG"])
    num_sigs, = struct.unpack("<I", ent[f"{arc}/NUM_SIGS"])
    assert header[4] == 1 and patch_sig == 0 and num_sigs > 0 and len(sigs) % num_sigs == 0
    sig_size = len(sigs) // num_sigs
    idx = 0
    if num_sigs > 1:
        assert fuse <= num_sigs - 1
        idx = num_sigs - 1 - fuse
    image[patch_loc:patch_loc + sig_size] = sigs[idx * sig_size:(idx + 1) * sig_size]
    return bytes(image)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bin", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    ent = load(a.bin)
    os.makedirs(a.out, exist_ok=True)
    for arc in ("BooterLoadUcode", "BooterUnloadUcode"):
        for debug in (False, True):
            for fuse in (0, 1):
                name = f"{arc}_{'dbg' if debug else 'prod'}_fuse{fuse}.bin"
                open(os.path.join(a.out, name), "wb").write(prepare(ent, arc, debug, fuse))
    print("wrote 8 images to", a.out)


main()
