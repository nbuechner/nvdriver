#!/usr/bin/env python3
"""Independent Python implementation of FWSEC discovery in a VBIOS PROM dump, written from
open-gpu-kernel-modules 620.73.04 (kern_vbios_tu102.c s_locateExpansionRoms, kern_vbios.c
s_vbiosFindBitHeader / s_vbiosParseFwsecUcodeDescFromBit / s_vbiosFillFlcnUcodeFromDescV3).

    python3 tools/oracle_gsp_vbios.py --rom vbios_prom.bin --out expect.txt
    NV_VBIOS_ROM=vbios_prom.bin NV_VBIOS_EXPECT=expect.txt \
        cargo test -p nv-rs-core --lib real_rom_fwsec -- --ignored
The ROM is the bytes the PROM window (BAR0 + 0x300000) returns; it is device data and is not
committed to the repository.
"""
import argparse, struct, sys

ROMSIG = {0xaa55, 0x4e56, 0xbb77}
DATASIG = {0x52494350, 0x5344504e, 0x53494752}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rom", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--debug", action="store_true")
    a = ap.parse_args()
    d = open(a.rom, "rb").read()
    u8 = lambda o: d[o]
    u16 = lambda o: struct.unpack_from("<H", d, o)[0]
    u32 = lambda o: struct.unpack_from("<I", d, o)[0]
    cur = base = ext = images = 0
    while True:
        assert u16(cur) in ROMSIG, hex(cur)
        p = cur + u16(cur + 0x18)
        assert u32(p) in DATASIG
        last = bool(u8(p + 0x15) & 0x80)
        imglen = u16(p + 0x10); sub = imglen
        npde = (p + u16(p + 0xa) + 0xf) & ~0xf
        if u32(npde) == 0x4544504E and u16(npde + 4) in (0x100, 0x101):
            nlen = u16(npde + 6); sub = u16(npde + 8)
            if nlen >= 11:
                last = bool(u8(npde + 0xa) & 0x80)
            elif sub < imglen:
                last = False
        typ = u8(p + 0x14); blk = sub * 512
        if ext == 0 and typ == 0xE0:
            ext = cur
        elif base == 0 and typ == 0x00:
            base = blk
        images += 1
        end = cur + blk
        if last:
            break
        cur += blk
    bios = end
    adjust = ext - base if ext and base else 0
    img = d[:bios]
    bit = next(o for o in range(len(img) - 3)
               if img[o:o + 2] == b"\xff\xb8" and img[o + 2:o + 6] == b"BIT\0" and sum(img[o:o + img[o + 8]]) & 0xff == 0)
    hs, ts, n = img[bit + 8], img[bit + 9], img[bit + 10]
    res = None
    for t in range(n):
        o = bit + hs + t * ts
        tid, ver = img[o], img[o + 1]
        size = struct.unpack_from("<H", img, o + 2)[0]
        ptr = struct.unpack_from("<I", img, o + 4)[0] if ts >= 8 else struct.unpack_from("<H", img, o + 4)[0]
        if tid != 0x70 or ver != 2 or size < 4:
            continue
        table = adjust + struct.unpack_from("<I", img, ptr)[0]
        tver, thdr, tent, tcnt = img[table:table + 4]
        if tver != 1 or thdr < 6 or tent < 6:
            continue
        want = 0x45 if a.debug else 0x85
        for e in range(tcnt):
            eo = table + thdr + e * tent
            app = img[eo]; dptr = struct.unpack_from("<I", img, eo + 2)[0]
            if app != 0x05 and app != want:
                continue
            doff = adjust + dptr
            v = struct.unpack_from("<I", img, doff)[0]
            if not v & 1:
                continue
            ver_d, dsz = (v >> 8) & 0xff, v >> 16
            assert ver_d == 3 and dsz >= 44, "only V3 is checked here"
            f = struct.unpack_from("<9I", img, doff)
            eng, uid, sc, sv = struct.unpack_from("<HBBH", img, doff + 36)
            res = (doff, dsz, f, eng, uid, sc, sv)
            break
        if res:
            break
    doff, dsz, f, eng, uid, sc, sv = res
    stored, pkc, iface, imem_pa, imem_load, imem_va, dmem_pa, dmem_load = f[1:9]
    size = (stored + 255) & ~255
    image_off = doff + dsz
    assert image_off < bios and image_off + size <= bios
    assert imem_load <= size and imem_load < size and imem_load + dmem_load <= size
    assert imem_load + pkc < size and imem_load + pkc + 384 <= size
    out = {
        "bios_size": bios, "expansion_rom_offset": adjust, "images": images, "size": size,
        "image_offset": image_off, "imem_size": imem_load, "imem_pa": imem_pa, "imem_va": imem_va,
        "data_offset": imem_load, "dmem_size": dmem_load, "dmem_pa": dmem_pa, "hs_sig_dmem_addr": pkc,
        "ucode_id": uid, "engine_id_mask": eng, "sig_count": sc, "vbios_sig_versions": sv,
        "interface_offset": iface, "signatures_offset": doff + 44, "signatures_total_size": dsz - 44,
    }
    open(a.out, "w").write("".join(f"{k} {v:#x}\n" for k, v in out.items()))
    for k, v in out.items():
        print(f"{k:24s} {v:#x}")


main()
