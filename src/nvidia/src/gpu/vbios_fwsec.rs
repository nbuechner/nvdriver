//! Locating the FWSEC ucode inside a VBIOS ROM dump (pure parsing; no hardware access).
//!
//! Ported from open-gpu-kernel-modules 620.73.04:
//! - `s_locateExpansionRoms` and the bounds of `kvbiosExtractVbiosFromRom_TU102` (`kern_vbios_tu102.c`)
//! - `s_vbiosFindBitHeader`, `s_vbiosParseFwsecUcodeDescFromBit`, `s_vbiosFillFlcnUcodeFromDescV3`
//!   (`kern_vbios.c`)
//!
//! The ROM is the bytes the PROM window returns (BAR0 + `0x300000`) starting at the first PCI image.
//! ROMs that begin with an IFR header instead of a PCI image are not handled yet
//! ([`NvStatus::NOT_SUPPORTED`]). Only the V3 descriptor (Ampere GA10x and later, including Ada) is turned
//! into a ucode description; the V2 descriptor (Turing/GA100) is parsed but reported as unsupported.
use nv_rs_abi::NvStatus;

/// `kvbiosGetBaseBiosMaxSize` for TU10x, GA10x/GA100 and AD10x.
pub const BASE_BIOS_MAX_SIZE: u32 = 1_048_576;

const INVALID_DATA: NvStatus = NvStatus(0x25);
const INVALID_OFFSET: NvStatus = NvStatus(0x37);
const INVALID_STATE: NvStatus = NvStatus(0x40);
const GENERIC: NvStatus = NvStatus(0xffff);

// pci_exp_table.h
const ROM_SIG_PCI: u16 = 0xaa55;
const ROM_SIG_NV: u16 = 0x4e56;
const ROM_SIG_NV2: u16 = 0xbb77;
const DATA_SIG_PCIR: u32 = 0x5249_4350;
const DATA_SIG_NPDS: u32 = 0x5344_504e;
const DATA_SIG_RGIS: u32 = 0x5349_4752;
const NPDE_SIG: u32 = 0x4544_504e;
const PCI_LAST_IMAGE: u8 = 0x80;
const BLOCK: u32 = 512;
const CODE_TYPE_VBIOS_BASE: u8 = 0x00;
const CODE_TYPE_VBIOS_EXT: u8 = 0xe0;

// kern_vbios.c
const BIT_HEADER_ID: u16 = 0xb8ff;
const BIT_HEADER_SIGNATURE: u32 = 0x0054_4942;
const BIT_HEADER_SIZE_OFFSET: u32 = 8;
const BIT_TOKEN_FALCON_DATA: u8 = 0x70;
const UCODE_TABLE_HDR_BYTES: u32 = 6;
const UCODE_TABLE_ENTRY_BYTES: u32 = 6;
pub const APPID_FIRMWARE_SEC_LIC: u8 = 0x05;
pub const APPID_FWSEC_DBG: u8 = 0x45;
pub const APPID_FWSEC_PROD: u8 = 0x85;
pub const DESC_V2_BYTES: u32 = 60;
pub const DESC_V3_BYTES: u32 = 44;
/// `BCRT30_RSA3K_SIG_SIZE`.
pub const RSA3K_SIG_BYTES: u32 = 384;

fn rd8(d: &[u8], o: u32) -> Option<u8> {
    d.get(o as usize).copied()
}

fn rd16(d: &[u8], o: u32) -> Option<u16> {
    let s = d.get(o as usize..(o as usize).checked_add(2)?)?;
    Some(u16::from_le_bytes([s[0], s[1]]))
}

fn rd32(d: &[u8], o: u32) -> Option<u32> {
    let s = d.get(o as usize..(o as usize).checked_add(4)?)?;
    Some(u32::from_le_bytes([s[0], s[1], s[2], s[3]]))
}

const fn valid_rom_sig(s: u16) -> bool {
    s == ROM_SIG_PCI || s == ROM_SIG_NV || s == ROM_SIG_NV2
}

const fn valid_data_sig(s: u32) -> bool {
    s == DATA_SIG_PCIR || s == DATA_SIG_NPDS || s == DATA_SIG_RGIS
}

/// Result of walking the ROM image chain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RomChain {
    /// `biosSize`: end of the last image (the bytes the reference copies out of the PROM).
    pub bios_size: u32,
    /// `expansionRomOffset`: first `VBIOS_EXT` image offset minus the first base image size, or 0.
    pub expansion_rom_offset: u32,
    pub images: u32,
}

/// `s_locateExpansionRoms` for a ROM whose first image is at offset 0, plus the size checks of
/// `kvbiosExtractVbiosFromRom_TU102`.
pub fn locate_expansion_roms(rom: &[u8], max_bios_size: u32) -> Result<RomChain, NvStatus> {
    let first = rd16(rom, 0).ok_or(INVALID_DATA)?;
    if !valid_rom_sig(first) {
        // The reference would look for an IFR header here (`kvbiosRomImgFindPciHeader`).
        return Err(NvStatus::NOT_SUPPORTED);
    }
    let mut cur = 0u32;
    let mut ext_rom_offset = 0u32;
    let mut base_rom_size = 0u32;
    let mut images = 0u32;
    let bios_size = loop {
        // A read past the source reads as 0 in the reference, which then fails the signature test.
        let pcir_ptr =
            rd16(rom, cur.checked_add(0x18).ok_or(INVALID_DATA)?).ok_or(INVALID_DATA)? as u32;
        let pcir = cur.checked_add(pcir_ptr).ok_or(INVALID_DATA)?;
        if !valid_data_sig(rd32(rom, pcir).ok_or(INVALID_DATA)?) {
            return Err(INVALID_DATA);
        }
        let mut last = rd8(rom, pcir + 0x15).ok_or(INVALID_DATA)? & PCI_LAST_IMAGE != 0;
        let img_len = rd16(rom, pcir + 0x10).ok_or(INVALID_DATA)? as u32;
        let mut sub_img_len = img_len;
        let pcir_len = rd16(rom, pcir + 0xa).ok_or(INVALID_DATA)? as u32;
        let npde = (pcir + pcir_len + 0xf) & !0xf;
        if rd32(rom, npde) == Some(NPDE_SIG) {
            let rev = rd16(rom, npde + 4).ok_or(INVALID_DATA)?;
            if rev == 0x100 || rev == 0x101 {
                let len = rd16(rom, npde + 6).ok_or(INVALID_DATA)? as u32;
                sub_img_len = rd16(rom, npde + 8).ok_or(INVALID_DATA)? as u32;
                if len > 0xa {
                    last = rd8(rom, npde + 0xa).ok_or(INVALID_DATA)? & PCI_LAST_IMAGE != 0;
                } else if sub_img_len < img_len {
                    last = false;
                }
            }
        }
        let code_type = rd8(rom, pcir + 0x14).ok_or(INVALID_DATA)?;
        let block_offset = cur;
        let block_size = sub_img_len.checked_mul(BLOCK).ok_or(INVALID_DATA)?;
        if ext_rom_offset == 0 && code_type == CODE_TYPE_VBIOS_EXT {
            ext_rom_offset = block_offset;
        } else if base_rom_size == 0 && code_type == CODE_TYPE_VBIOS_BASE {
            base_rom_size = block_size;
        }
        // "Pick up last ROM found for total size": `*pBiosSize = blockOffset + blockSize`.
        let end = block_offset.checked_add(block_size).ok_or(INVALID_DATA)?;
        images += 1;
        if last {
            break end;
        }
        cur = cur.checked_add(block_size).ok_or(INVALID_DATA)?;
        if block_size == 0 || images > 64 {
            // Bound the walk; a zero-length image would never advance.
            return Err(INVALID_DATA);
        }
    };
    if bios_size > max_bios_size || bios_size as usize > rom.len() {
        return Err(INVALID_DATA);
    }
    let expansion_rom_offset = if ext_rom_offset > 0 && base_rom_size > 0 {
        ext_rom_offset.wrapping_sub(base_rom_size)
    } else {
        0
    };
    Ok(RomChain {
        bios_size,
        expansion_rom_offset,
        images,
    })
}

/// `s_vbiosFindBitHeader`: first `0xB8FF "BIT\0"` header whose `HeaderSize` bytes sum to 0.
pub fn find_bit_header(img: &[u8]) -> Result<u32, NvStatus> {
    let size = img.len() as u32;
    if size < 4 {
        return Err(GENERIC);
    }
    let mut addr = 0u32;
    while addr < size - 3 {
        if rd16(img, addr) == Some(BIT_HEADER_ID)
            && rd32(img, addr + 2) == Some(BIT_HEADER_SIGNATURE)
        {
            let header_size = rd8(img, addr + BIT_HEADER_SIZE_OFFSET).ok_or(INVALID_OFFSET)? as u32;
            let mut sum = 0u32;
            let mut j = 0;
            while j < header_size {
                sum += rd8(img, addr + j).ok_or(INVALID_OFFSET)? as u32;
                j += 1;
            }
            if sum & 0xff == 0 {
                return Ok(addr);
            }
        }
        addr += 1;
    }
    Err(GENERIC)
}

/// `FALCON_UCODE_DESC_V3` (44 bytes).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DescV3 {
    pub vdesc: u32,
    pub stored_size: u32,
    pub pkc_data_offset: u32,
    pub interface_offset: u32,
    pub imem_phys_base: u32,
    pub imem_load_size: u32,
    pub imem_virt_base: u32,
    pub dmem_phys_base: u32,
    pub dmem_load_size: u32,
    pub engine_id_mask: u16,
    pub ucode_id: u8,
    pub signature_count: u8,
    pub signature_versions: u16,
}

/// Descriptor found through the BIT falcon-ucode table (`FlcnUcodeDescFromBit`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FwsecDesc {
    /// 60-byte V2 descriptor (Turing / GA100): not turned into a ucode description yet.
    V2 { offset: u32, size: u32 },
    V3 {
        offset: u32,
        size: u32,
        desc: DescV3,
    },
}

fn read_desc_v3(img: &[u8], off: u32) -> Option<DescV3> {
    Some(DescV3 {
        vdesc: rd32(img, off)?,
        stored_size: rd32(img, off + 4)?,
        pkc_data_offset: rd32(img, off + 8)?,
        interface_offset: rd32(img, off + 12)?,
        imem_phys_base: rd32(img, off + 16)?,
        imem_load_size: rd32(img, off + 20)?,
        imem_virt_base: rd32(img, off + 24)?,
        dmem_phys_base: rd32(img, off + 28)?,
        dmem_load_size: rd32(img, off + 32)?,
        engine_id_mask: rd16(img, off + 36)?,
        ucode_id: rd8(img, off + 38)?,
        signature_count: rd8(img, off + 39)?,
        signature_versions: rd16(img, off + 40)?,
    })
}

/// `s_vbiosParseFwsecUcodeDescFromBit`. Unreadable tokens/entries are skipped, as in the reference;
/// `INVALID_DATA` means no usable FWSEC descriptor was found.
pub fn parse_fwsec_desc(
    img: &[u8],
    bit_addr: u32,
    expansion_rom_offset: u32,
    use_debug_fwsec: bool,
) -> Result<FwsecDesc, NvStatus> {
    // BIT header "1w1d1w4b": id, signature, BCD, HeaderSize, TokenSize, TokenEntries, checksum.
    let header_size =
        rd8(img, bit_addr.checked_add(8).ok_or(INVALID_OFFSET)?).ok_or(INVALID_OFFSET)? as u32;
    let token_size = rd8(img, bit_addr + 9).ok_or(INVALID_OFFSET)? as u32;
    let token_entries = rd8(img, bit_addr + 10).ok_or(INVALID_OFFSET)? as u32;
    // Reading the whole 12-byte header must succeed.
    rd32(img, bit_addr + 8).ok_or(INVALID_OFFSET)?;
    if token_size < 6 {
        return Err(INVALID_STATE);
    }
    let mut tok = 0u32;
    while tok < token_entries {
        let t = bit_addr + header_size + tok * token_size;
        tok += 1;
        let (Some(id), Some(ver), Some(data_size)) =
            (rd8(img, t), rd8(img, t + 1), rd16(img, t + 2))
        else {
            continue;
        };
        let data_ptr = if token_size >= 8 {
            rd32(img, t + 4)
        } else {
            rd16(img, t + 4).map(u32::from)
        };
        let Some(data_ptr) = data_ptr else { continue };
        if id != BIT_TOKEN_FALCON_DATA || ver != 2 || data_size < 4 {
            continue;
        }
        let Some(table_ptr) = rd32(img, data_ptr) else {
            continue;
        };
        let table = expansion_rom_offset.wrapping_add(table_ptr);
        let (Some(tver), Some(thdr), Some(tentry), Some(tcount)) = (
            rd8(img, table),
            rd8(img, table.wrapping_add(1)),
            rd8(img, table.wrapping_add(2)),
            rd8(img, table.wrapping_add(3)),
        ) else {
            continue;
        };
        // The 6-byte header must be readable as a whole.
        if rd32(img, table.wrapping_add(2)).is_none() || rd16(img, table.wrapping_add(4)).is_none()
        {
            continue;
        }
        if tver != 1
            || (thdr as u32) < UCODE_TABLE_HDR_BYTES
            || (tentry as u32) < UCODE_TABLE_ENTRY_BYTES
        {
            continue;
        }
        let mut e = 0u32;
        while e < tcount as u32 {
            let entry = table
                .wrapping_add(thdr as u32)
                .wrapping_add(e * tentry as u32);
            e += 1;
            let (Some(app), Some(desc_ptr)) = (rd8(img, entry), rd32(img, entry.wrapping_add(2)))
            else {
                continue;
            };
            if rd8(img, entry + 1).is_none() {
                continue;
            }
            let wanted = if use_debug_fwsec {
                APPID_FWSEC_DBG
            } else {
                APPID_FWSEC_PROD
            };
            if app != APPID_FIRMWARE_SEC_LIC && app != wanted {
                continue;
            }
            let desc_off = expansion_rom_offset.wrapping_add(desc_ptr);
            let Some(vdesc) = rd32(img, desc_off) else {
                continue;
            };
            if vdesc & 1 == 0 {
                continue; // `_VDESC_FLAGS_VERSION_UNAVAILABLE`
            }
            let ver = ((vdesc >> 8) & 0xff) as u8;
            let size = vdesc >> 16;
            if ver == 2 && size >= DESC_V2_BYTES {
                if desc_off
                    .checked_add(DESC_V2_BYTES)
                    .map(|e| e as usize)
                    .filter(|&e| e <= img.len())
                    .is_none()
                {
                    continue;
                }
                return Ok(FwsecDesc::V2 {
                    offset: desc_off,
                    size,
                });
            } else if ver == 3 && size >= DESC_V3_BYTES {
                let Some(desc) = read_desc_v3(img, desc_off) else {
                    continue;
                };
                return Ok(FwsecDesc::V3 {
                    offset: desc_off,
                    size,
                    desc,
                });
            }
        }
    }
    Err(INVALID_DATA)
}

/// `KernelGspFlcnUcodeBootFromHs` for a V3 descriptor, as offsets into the ROM image.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FwsecUcodeV3 {
    /// `size = RM_ALIGN_UP(StoredSize, 256)`.
    pub size: u32,
    /// ROM offset of the ucode image (`descOffset + descSize`), `size` bytes.
    pub image_offset: u32,
    pub code_offset: u32,
    pub imem_size: u32,
    pub imem_pa: u32,
    pub imem_va: u32,
    /// `dataOffset = imemSize`.
    pub data_offset: u32,
    pub dmem_size: u32,
    pub dmem_pa: u32,
    /// `hsSigDmemAddr = PKCDataOffset`.
    pub hs_sig_dmem_addr: u32,
    pub ucode_id: u32,
    pub engine_id_mask: u32,
    pub sig_size: u32,
    pub sig_count: u32,
    pub vbios_sig_versions: u32,
    pub interface_offset: u32,
    /// ROM offset and length of the signatures that follow the descriptor.
    pub signatures_offset: u32,
    pub signatures_total_size: u32,
}

impl FwsecUcodeV3 {
    /// The boot-from-HS geometry used to launch FWSEC (`hs_falcon::launch_ops`).
    pub const fn boot_from_hs(&self) -> super::gsp_bindata::BootFromHs {
        super::gsp_bindata::BootFromHs {
            size: self.size,
            code_offset: self.code_offset,
            imem_size: self.imem_size,
            imem_pa: self.imem_pa,
            imem_va: self.imem_va,
            data_offset: self.data_offset,
            dmem_size: self.dmem_size,
            dmem_pa: self.dmem_pa,
            dmem_va: super::gsp_bindata::FLCN_DMEM_VA_INVALID,
            hs_sig_dmem_addr: self.hs_sig_dmem_addr,
            ucode_id: self.ucode_id,
            engine_id_mask: self.engine_id_mask,
        }
    }
}

/// `s_vbiosFillFlcnUcodeFromDescV3` (geometry and bounds checks; the caller slices the ROM).
pub fn fill_ucode_from_desc_v3(
    bios_size: u32,
    desc_offset: u32,
    desc_size: u32,
    d: &DescV3,
) -> Result<FwsecUcodeV3, NvStatus> {
    let size = d
        .stored_size
        .checked_add(255)
        .map(|v| v & !255)
        .ok_or(INVALID_OFFSET)?;
    let imem_size = d.imem_load_size;
    let data_offset = imem_size;
    let dmem_size = d.dmem_load_size;
    let hs_sig = d.pkc_data_offset;
    let image_offset = desc_offset.checked_add(desc_size).ok_or(INVALID_OFFSET)?;
    if image_offset >= bios_size {
        return Err(INVALID_OFFSET);
    }
    match image_offset.checked_add(size) {
        Some(max) if max <= bios_size => {}
        _ => return Err(INVALID_OFFSET),
    }
    if imem_size > size || data_offset >= size {
        return Err(INVALID_OFFSET);
    }
    match data_offset.checked_add(dmem_size) {
        Some(max) if max <= size => {}
        _ => return Err(INVALID_OFFSET),
    }
    let sig_data = data_offset.checked_add(hs_sig).ok_or(INVALID_OFFSET)?;
    if sig_data >= size {
        return Err(INVALID_OFFSET);
    }
    match sig_data.checked_add(RSA3K_SIG_BYTES) {
        Some(max) if max <= size => {}
        _ => return Err(INVALID_OFFSET),
    }
    if desc_size < DESC_V3_BYTES {
        return Err(INVALID_STATE);
    }
    Ok(FwsecUcodeV3 {
        size,
        image_offset,
        code_offset: 0,
        imem_size,
        imem_pa: d.imem_phys_base,
        imem_va: d.imem_virt_base,
        data_offset,
        dmem_size,
        dmem_pa: d.dmem_phys_base,
        hs_sig_dmem_addr: hs_sig,
        ucode_id: d.ucode_id as u32,
        engine_id_mask: d.engine_id_mask as u32,
        sig_size: RSA3K_SIG_BYTES,
        sig_count: d.signature_count as u32,
        vbios_sig_versions: d.signature_versions as u32,
        interface_offset: d.interface_offset,
        signatures_offset: desc_offset + DESC_V3_BYTES,
        signatures_total_size: desc_size - DESC_V3_BYTES,
    })
}

/// Everything `kvbiosParseFwsecUcodeFromVbiosImg` does, for a PROM dump: chain walk, BIT search,
/// descriptor lookup and V3 ucode geometry. Returns the chain too, so callers can slice the image.
pub fn parse_fwsec_from_rom(
    rom: &[u8],
    use_debug_fwsec: bool,
) -> Result<(RomChain, FwsecUcodeV3), NvStatus> {
    let chain = locate_expansion_roms(rom, BASE_BIOS_MAX_SIZE)?;
    let img = &rom[..chain.bios_size as usize];
    let bit = find_bit_header(img)?;
    match parse_fwsec_desc(img, bit, chain.expansion_rom_offset, use_debug_fwsec)? {
        FwsecDesc::V3 { offset, size, desc } => {
            let ucode = fill_ucode_from_desc_v3(chain.bios_size, offset, size, &desc)?;
            Ok((chain, ucode))
        }
        FwsecDesc::V2 { .. } => Err(NvStatus::NOT_SUPPORTED),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    extern crate std;
    use std::vec::Vec;

    fn put16(b: &mut [u8], at: usize, v: u16) {
        b[at..at + 2].copy_from_slice(&v.to_le_bytes());
    }
    fn put32(b: &mut [u8], at: usize, v: u32) {
        b[at..at + 4].copy_from_slice(&v.to_le_bytes());
    }

    /// Appends one PCI image of `blocks` * 512 bytes with a PCIR and an NPDE structure.
    fn image(rom: &mut Vec<u8>, sig: u16, typ: u8, blocks: u16, last: bool) {
        let start = rom.len();
        rom.resize(start + blocks as usize * 512, 0);
        let b = &mut rom[start..];
        put16(b, 0, sig);
        put16(b, 0x18, 0x40);
        put32(b, 0x40, DATA_SIG_PCIR);
        put16(b, 0x40 + 0xa, 0x18);
        put16(b, 0x40 + 0x10, blocks);
        b[0x40 + 0x14] = typ;
        // The standard "last image" bit stays clear; the NPDE below is authoritative (as on the
        // real ROM, where the chain is described by the NVIDIA extension).
        let npde = 0x60;
        put32(b, npde, NPDE_SIG);
        put16(b, npde + 4, 0x101);
        put16(b, npde + 6, 20);
        put16(b, npde + 8, blocks);
        b[npde + 0xa] = if last { 0x80 } else { 0 };
    }

    const EXP: usize = 0x400; // expansionRomOffset of the fake ROM
    const BIT: usize = 0x100;
    const TABLE: usize = 0xc80;
    const DESC_DBG: usize = 0xd00;
    const DESC_PROD: usize = 0xe00;

    fn desc_v3(rom: &mut [u8], at: usize, stored: u32) {
        let size = 44 + 2 * 384u32;
        put32(rom, at, 1 | (3 << 8) | (size << 16));
        put32(rom, at + 4, stored);
        put32(rom, at + 8, 0x20); // PKC
        put32(rom, at + 12, 0x10); // interface
        put32(rom, at + 16, 0); // imem phys
        put32(rom, at + 20, 0x200); // imem load
        put32(rom, at + 24, 0); // imem virt
        put32(rom, at + 28, 0); // dmem phys
        put32(rom, at + 32, 0x100); // dmem load
        put16(rom, at + 36, 0x400); // engine mask
        rom[at + 38] = 9; // ucode id
        rom[at + 39] = 2; // signatures
        put16(rom, at + 40, 0x3); // versions
        for i in 0..768 {
            rom[at + 44 + i] = (i % 251) as u8;
        }
    }

    fn fake_rom() -> Vec<u8> {
        let mut rom = Vec::new();
        image(&mut rom, 0xaa55, 0x00, 4, false); // 0x000..0x800 base
        image(&mut rom, 0xaa55, 0x03, 2, false); // 0x800..0xc00 EFI
        image(&mut rom, 0x4e56, 0xe0, 12, true); // 0xc00..0x2400 VBIOS_EXT
                                                 // BIT header: id, "BIT\0", BCD, HeaderSize 12, TokenSize 6, entries 2, checksum.
        rom[BIT..BIT + 2].copy_from_slice(&0xb8ffu16.to_le_bytes());
        rom[BIT + 2..BIT + 6].copy_from_slice(b"BIT\0");
        put16(&mut rom, BIT + 6, 0x0100);
        rom[BIT + 8] = 12;
        rom[BIT + 9] = 6;
        rom[BIT + 10] = 2;
        let sum: u32 = rom[BIT..BIT + 11].iter().map(|&b| b as u32).sum();
        rom[BIT + 11] = (0u32.wrapping_sub(sum) & 0xff) as u8;
        // token 0: BIOSDATA (ignored); token 1: falcon data, version 2, size 4, ptr 0x180 (2b2w).
        rom[BIT + 12] = 0x42;
        rom[BIT + 13] = 1;
        put16(&mut rom, BIT + 14, 4);
        put16(&mut rom, BIT + 16, 0);
        rom[BIT + 18] = 0x70;
        rom[BIT + 19] = 2;
        put16(&mut rom, BIT + 20, 4);
        put16(&mut rom, BIT + 22, 0x180);
        put32(&mut rom, 0x180, (TABLE - EXP) as u32); // FalconUcodeTablePtr
                                                      // ucode table: version 1, header 6, entry 6, 3 entries, desc version 1, desc size 48.
        rom[TABLE..TABLE + 6].copy_from_slice(&[1, 6, 6, 3, 1, 48]);
        for (i, (app, off)) in [(0x01u8, 0xd80usize), (0x45, DESC_DBG), (0x85, DESC_PROD)]
            .iter()
            .enumerate()
        {
            let e = TABLE + 6 + i * 6;
            rom[e] = *app;
            rom[e + 1] = 7;
            put32(&mut rom, e + 2, (*off - EXP) as u32);
        }
        desc_v3(&mut rom, DESC_DBG, 0x400);
        desc_v3(&mut rom, DESC_PROD, 0x400);
        rom
    }

    #[test]
    fn chain_walk_finds_the_expansion_offset() {
        let rom = fake_rom();
        let c = locate_expansion_roms(&rom, BASE_BIOS_MAX_SIZE).unwrap();
        assert_eq!(
            c,
            RomChain {
                bios_size: 0x2400,
                expansion_rom_offset: 0x400,
                images: 3
            }
        );
        // Larger than the platform maximum, or longer than the data: rejected.
        assert_eq!(locate_expansion_roms(&rom, 0x2000), Err(INVALID_DATA));
        assert_eq!(
            locate_expansion_roms(&rom[..0x2000], BASE_BIOS_MAX_SIZE),
            Err(INVALID_DATA)
        );
        // An IFR-prefixed ROM is not handled yet.
        let mut ifr = rom.clone();
        ifr[0] = 0x4e;
        ifr[1] = 0x47;
        assert_eq!(
            locate_expansion_roms(&ifr, BASE_BIOS_MAX_SIZE),
            Err(NvStatus::NOT_SUPPORTED)
        );
    }

    #[test]
    fn chain_without_extension_image_has_zero_expansion_offset() {
        let mut rom = Vec::new();
        image(&mut rom, 0xaa55, 0x00, 4, false);
        image(&mut rom, 0xbb77, 0x03, 2, true);
        let c = locate_expansion_roms(&rom, BASE_BIOS_MAX_SIZE).unwrap();
        assert_eq!(c.expansion_rom_offset, 0);
        assert_eq!(c.bios_size, 0xc00);
    }

    #[test]
    fn bit_header_requires_a_valid_checksum() {
        let mut rom = fake_rom();
        assert_eq!(find_bit_header(&rom), Ok(BIT as u32));
        rom[BIT + 11] ^= 1;
        assert_eq!(find_bit_header(&rom), Err(GENERIC));
    }

    #[test]
    fn fwsec_is_found_for_prod_and_debug() {
        let rom = fake_rom();
        let (chain, u) = parse_fwsec_from_rom(&rom, false).unwrap();
        assert_eq!(chain.expansion_rom_offset, 0x400);
        assert_eq!(
            u,
            FwsecUcodeV3 {
                size: 0x400,
                image_offset: (DESC_PROD + 812) as u32,
                code_offset: 0,
                imem_size: 0x200,
                imem_pa: 0,
                imem_va: 0,
                data_offset: 0x200,
                dmem_size: 0x100,
                dmem_pa: 0,
                hs_sig_dmem_addr: 0x20,
                ucode_id: 9,
                engine_id_mask: 0x400,
                sig_size: 384,
                sig_count: 2,
                vbios_sig_versions: 3,
                interface_offset: 0x10,
                signatures_offset: (DESC_PROD + 44) as u32,
                signatures_total_size: 768,
            }
        );
        let (_, d) = parse_fwsec_from_rom(&rom, true).unwrap();
        assert_eq!(d.image_offset, (DESC_DBG + 812) as u32);
        assert_eq!(d.signatures_offset, (DESC_DBG + 44) as u32);
    }

    #[test]
    fn missing_or_unusable_descriptors_are_reported() {
        // Entry points at a descriptor that is "unavailable" (flag bit clear): skipped -> INVALID_DATA.
        let mut rom = fake_rom();
        put32(&mut rom, DESC_PROD, 3 << 8 | (812 << 16)); // bit 0 clear
        assert_eq!(parse_fwsec_from_rom(&rom, false), Err(INVALID_DATA));
        // No falcon-data token.
        let mut rom = fake_rom();
        rom[BIT + 18] = 0x71;
        let sum: u32 = rom[BIT..BIT + 11].iter().map(|&b| b as u32).sum();
        rom[BIT + 11] = (0u32.wrapping_sub(sum) & 0xff) as u8;
        assert_eq!(parse_fwsec_from_rom(&rom, false), Err(INVALID_DATA));
        // A V2 descriptor is recognised but not supported yet.
        let mut rom = fake_rom();
        put32(&mut rom, DESC_PROD, 1 | (2 << 8) | (60 << 16));
        assert_eq!(
            parse_fwsec_from_rom(&rom, false),
            Err(NvStatus::NOT_SUPPORTED)
        );
    }

    #[test]
    fn v3_bounds_checks_follow_the_reference() {
        let d = DescV3 {
            vdesc: 0,
            stored_size: 0x400,
            pkc_data_offset: 0x20,
            interface_offset: 0x10,
            imem_phys_base: 0,
            imem_load_size: 0x200,
            imem_virt_base: 0,
            dmem_phys_base: 0,
            dmem_load_size: 0x100,
            engine_id_mask: 0x400,
            ucode_id: 9,
            signature_count: 2,
            signature_versions: 3,
        };
        let ok = fill_ucode_from_desc_v3(0x2000, 0x100, 812, &d).unwrap();
        assert_eq!(ok.image_offset, 0x100 + 812);
        // Image would run past the ROM.
        assert_eq!(
            fill_ucode_from_desc_v3(0x100 + 812 + 0x3ff, 0x100, 812, &d),
            Err(INVALID_OFFSET)
        );
        assert_eq!(
            fill_ucode_from_desc_v3(0x100 + 812, 0x100, 812, &d),
            Err(INVALID_OFFSET)
        );
        // IMEM larger than the image, data offset at/after the end, DMEM beyond the end.
        for bad in [
            DescV3 {
                imem_load_size: 0x500,
                ..d
            },
            DescV3 {
                imem_load_size: 0x400,
                ..d
            },
            DescV3 {
                dmem_load_size: 0x300,
                ..d
            },
            DescV3 {
                pkc_data_offset: 0x200,
                ..d
            },
            DescV3 {
                pkc_data_offset: 0x1f0,
                ..d
            }, // signature (384 B) would not fit
        ] {
            assert_eq!(
                fill_ucode_from_desc_v3(0x2000, 0x100, 812, &bad),
                Err(INVALID_OFFSET)
            );
        }
        // Descriptor too small to carry the 44-byte header.
        assert_eq!(
            fill_ucode_from_desc_v3(0x2000, 0x100, 40, &d),
            Err(INVALID_STATE)
        );
        // Stored size rounding overflow.
        assert_eq!(
            fill_ucode_from_desc_v3(
                0x2000,
                0x100,
                812,
                &DescV3 {
                    stored_size: u32::MAX,
                    ..d
                }
            ),
            Err(INVALID_OFFSET)
        );
    }

    /// Parses the real PROM dump in `NV_VBIOS_ROM` and, when `NV_VBIOS_EXPECT` names the file written
    /// by `tools/oracle_gsp_vbios.py`, compares every field with that independent implementation.
    #[test]
    #[ignore]
    fn real_rom_fwsec_matches_the_oracle() {
        let rom = std::fs::read(std::env::var("NV_VBIOS_ROM").expect("NV_VBIOS_ROM")).unwrap();
        let (chain, u) = parse_fwsec_from_rom(&rom, false).unwrap();
        let got: std::collections::BTreeMap<&str, u64> = [
            ("bios_size", chain.bios_size as u64),
            ("expansion_rom_offset", chain.expansion_rom_offset as u64),
            ("images", chain.images as u64),
            ("size", u.size as u64),
            ("image_offset", u.image_offset as u64),
            ("imem_size", u.imem_size as u64),
            ("imem_pa", u.imem_pa as u64),
            ("imem_va", u.imem_va as u64),
            ("data_offset", u.data_offset as u64),
            ("dmem_size", u.dmem_size as u64),
            ("dmem_pa", u.dmem_pa as u64),
            ("hs_sig_dmem_addr", u.hs_sig_dmem_addr as u64),
            ("ucode_id", u.ucode_id as u64),
            ("engine_id_mask", u.engine_id_mask as u64),
            ("sig_count", u.sig_count as u64),
            ("vbios_sig_versions", u.vbios_sig_versions as u64),
            ("interface_offset", u.interface_offset as u64),
            ("signatures_offset", u.signatures_offset as u64),
            ("signatures_total_size", u.signatures_total_size as u64),
        ]
        .into_iter()
        .collect();
        std::println!("{got:#x?}");
        let want =
            std::fs::read_to_string(std::env::var("NV_VBIOS_EXPECT").expect("NV_VBIOS_EXPECT"))
                .unwrap();
        for line in want.lines() {
            let (k, v) = line.split_once(' ').unwrap();
            let v = u64::from_str_radix(v.trim_start_matches("0x"), 16).unwrap();
            assert_eq!(got.get(k).copied(), Some(v), "{k}");
        }
    }
}
