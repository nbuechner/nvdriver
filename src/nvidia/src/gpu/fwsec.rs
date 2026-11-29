//! FWSEC command preparation and result checks (pure logic).
//!
//! Ported from open-gpu-kernel-modules 620.73.04 `kern_vbios_tu102.c`:
//! `kvbiosPrepareFwsecCmd_TU102`, `s_vbiosPatchInterfaceData`, `kvbiosExecuteFwsecCmd_TU102`.
//! FWSEC is the VBIOS-resident ucode that runs on the GSP falcon in heavy-secure mode; the FRTS
//! command makes it create the WPR2 region. Nothing here touches hardware: it builds the command,
//! patches it into the ucode's DMEM image, picks the signature for the fuse version, and checks the
//! registers the reference reads afterwards. Layouts are checked against the real C structs by
//! `tools/oracle_gsp_fwsec.py`.
use nv_rs_abi::NvStatus;

pub const CMD_FRTS: u32 = 0x15;
pub const CMD_SB: u32 = 0x19;
pub const ENTRY_ID_DMEMMAPPER: u32 = 0x4;

/// `sizeof(FWSECLIC_READ_VBIOS_DESC)`.
pub const READ_VBIOS_DESC_BYTES: usize = 24;
/// `sizeof(FWSECLIC_FRTS_REGION_DESC)`.
pub const FRTS_REGION_DESC_BYTES: usize = 20;
/// `sizeof(FWSECLIC_FRTS_CMD)`: 24 + 20, padded to the 8-byte alignment of the embedded `NvU64`.
pub const FRTS_CMD_BYTES: usize = 48;
const FWSECLIC_READ_VBIOS_STRUCT_FLAGS: u32 = 2;
const FWSECLIC_FRTS_REGION_MEDIA_FB: u32 = 2;
/// `..._WPR_SIZE_1MB_IN_4K`.
pub const FRTS_REGION_SIZE_1MB_IN_4K: u32 = 0x100;

/// `sizeof(FALCON_APPLICATION_INTERFACE_DMEM_MAPPER_V3)`.
const MAPPER_BYTES: u32 = 64;
const MAPPER_CMD_IN_OFFSET: usize = 8;
const MAPPER_CMD_IN_SIZE: usize = 12;
const MAPPER_INIT_CMD: usize = 44;
const INTERFACE_HEADER_BYTES: u32 = 4;
const INTERFACE_ENTRY_BYTES: u32 = 8;

/// `NV_PBUS_VBIOS_SCRATCH(i)`.
pub const fn vbios_scratch(i: u32) -> u32 {
    0x1400 + i * 4
}
pub const VBIOS_SCRATCH_FRTS_ERR: u32 = vbios_scratch(0x0e);
pub const VBIOS_SCRATCH_SB_ERR: u32 = vbios_scratch(0x15);
/// `NV_PFB_PRI_MMU_WPR2_ADDR_LO` / `_HI` (`VAL` is bits 31:4; alignment shift 12).
pub const PFB_PRI_MMU_WPR2_ADDR_LO: u32 = 0x001f_a824;
pub const PFB_PRI_MMU_WPR2_ADDR_HI: u32 = 0x001f_a828;
pub const PFB_PRI_MMU_WPR2_ADDR_ALIGNMENT: u32 = 12;

const INVALID_DATA: NvStatus = NvStatus(0x25);
const INVALID_OFFSET: NvStatus = NvStatus(0x37);
const GENERIC: NvStatus = NvStatus(0xffff);

fn put32(b: &mut [u8], at: usize, v: u32) {
    b[at..at + 4].copy_from_slice(&v.to_le_bytes());
}

fn put64(b: &mut [u8], at: usize, v: u64) {
    b[at..at + 8].copy_from_slice(&v.to_le_bytes());
}

fn get32(b: &[u8], at: usize) -> Option<u32> {
    let s = b.get(at..at + 4)?;
    Some(u32::from_le_bytes([s[0], s[1], s[2], s[3]]))
}

/// `FWSECLIC_READ_VBIOS_DESC` for the `SB` command (and the first half of the FRTS command):
/// version 1, `gfwImageOffset`/`gfwImageSize` 0, flags 2.
pub fn encode_read_vbios_desc(out: &mut [u8; READ_VBIOS_DESC_BYTES]) {
    super::nomem::zero(out);
    put32(out, 0, 1);
    put32(out, 4, READ_VBIOS_DESC_BYTES as u32);
    put64(out, 8, 0);
    put32(out, 16, 0);
    put32(out, 20, FWSECLIC_READ_VBIOS_STRUCT_FLAGS);
}

/// `FWSECLIC_FRTS_CMD` for `frts_offset` (bytes). The reference passes `sizeof` = 48 bytes; the
/// last four are structure padding (indeterminate in C) and are zero here.
pub fn encode_frts_cmd(frts_offset: u64, out: &mut [u8; FRTS_CMD_BYTES]) {
    super::nomem::zero(out);
    let mut desc = [0u8; READ_VBIOS_DESC_BYTES];
    encode_read_vbios_desc(&mut desc);
    super::nomem::copy(&mut out[..READ_VBIOS_DESC_BYTES], &desc);
    let r = READ_VBIOS_DESC_BYTES;
    put32(out, r, 1);
    put32(out, r + 4, FRTS_REGION_DESC_BYTES as u32);
    put32(out, r + 8, (frts_offset >> 12) as u32);
    put32(out, r + 12, FRTS_REGION_SIZE_1MB_IN_4K);
    put32(out, r + 16, FWSECLIC_FRTS_REGION_MEDIA_FB);
}

/// `s_vbiosPatchInterfaceData`: finds the DMEM mapper in the ucode's application-interface table
/// (`interface_offset` into `dmem`), sets its `init_cmd` and copies `cmd_buf` to its command-input
/// buffer.
///
/// The bounds checks, including the reference's use of the *last* interface entry's `dmemOffset`
/// in the final size check, are kept as they are. One deliberate difference: the reference copies
/// without checking that `cmd_in_buffer_offset + len` fits; this returns `INVALID_OFFSET` instead
/// of writing out of bounds.
pub fn patch_interface_data(
    dmem: &mut [u8],
    cmd: u32,
    cmd_buf: &[u8],
    interface_offset: u32,
) -> Result<(), NvStatus> {
    let size = dmem.len() as u32;
    if interface_offset >= size {
        return Err(INVALID_OFFSET);
    }
    let mut next = interface_offset
        .checked_add(INTERFACE_HEADER_BYTES)
        .ok_or(INVALID_OFFSET)?;
    if next > size {
        return Err(INVALID_OFFSET);
    }
    let entry_count = dmem[interface_offset as usize + 3];
    if entry_count < 2 {
        return Err(INVALID_DATA);
    }
    let mut cur = next;
    let mut mapper: Option<u32> = None;
    let mut last_entry_dmem_offset = 0u32;
    let mut i = 0;
    while i < entry_count {
        if cur >= size {
            return Err(INVALID_OFFSET);
        }
        next = cur
            .checked_add(INTERFACE_ENTRY_BYTES)
            .ok_or(INVALID_OFFSET)?;
        if next > size {
            return Err(INVALID_OFFSET);
        }
        let id = get32(dmem, cur as usize).ok_or(INVALID_OFFSET)?;
        let dmem_offset = get32(dmem, cur as usize + 4).ok_or(INVALID_OFFSET)?;
        last_entry_dmem_offset = dmem_offset;
        cur = next;
        if id == ENTRY_ID_DMEMMAPPER {
            if dmem_offset >= size {
                return Err(INVALID_OFFSET);
            }
            let max = dmem_offset
                .checked_add(MAPPER_BYTES)
                .ok_or(INVALID_OFFSET)?;
            if max > size {
                return Err(INVALID_OFFSET);
            }
            mapper = Some(dmem_offset);
        }
        i += 1;
    }
    let mapper = mapper.ok_or(INVALID_DATA)? as usize;
    put32(dmem, mapper + MAPPER_INIT_CMD, cmd);
    // `cmd_in_buffer_size < len` is only logged by the reference.
    let _undersized =
        get32(dmem, mapper + MAPPER_CMD_IN_SIZE).ok_or(INVALID_OFFSET)? < cmd_buf.len() as u32;
    let cmd_in = get32(dmem, mapper + MAPPER_CMD_IN_OFFSET).ok_or(INVALID_OFFSET)?;
    if cmd_in >= size {
        return Err(INVALID_OFFSET);
    }
    let guard = last_entry_dmem_offset
        .checked_add(cmd_buf.len() as u32)
        .ok_or(INVALID_OFFSET)?;
    if guard > size {
        return Err(INVALID_OFFSET);
    }
    let end = (cmd_in as usize)
        .checked_add(cmd_buf.len())
        .filter(|&e| e <= dmem.len())
        .ok_or(INVALID_OFFSET)?;
    super::nomem::copy(&mut dmem[cmd_in as usize..end], cmd_buf);
    Ok(())
}

/// Signature selection of `kvbiosPrepareFwsecCmd_TU102` (boot-from-HS ucode): the bit of the SEC
/// fuse version must be set in `vbios_sig_versions`; the signature offset is the number of set bits
/// below it times `sig_size`.
pub fn select_hs_signature_offset(
    fuse_version: u32,
    vbios_sig_versions: u32,
    sig_size: u32,
    signatures_total_size: u32,
) -> Result<u32, NvStatus> {
    if fuse_version >= 32 {
        return Err(NvStatus::NOT_SUPPORTED);
    }
    let mut version = 1u32 << fuse_version;
    let mut versions = vbios_sig_versions;
    if (version & versions) == 0 {
        return Err(NvStatus::NOT_SUPPORTED);
    }
    let mut sig_offset = 0u32;
    while (version & versions & 1) == 0 {
        sig_offset = sig_offset.wrapping_add((versions & 1) * sig_size);
        versions >>= 1;
        version >>= 1;
    }
    if sig_offset >= signatures_total_size {
        return Err(INVALID_OFFSET);
    }
    match sig_offset.checked_add(sig_size) {
        Some(max) if max <= signatures_total_size => Ok(sig_offset),
        _ => Err(INVALID_OFFSET),
    }
}

/// Why an FRTS run is judged to have failed (`kvbiosExecuteFwsecCmd_TU102`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FrtsFailure {
    /// `NV_PBUS_VBIOS_SCRATCH(0x0e)` bits 31:16 are non-zero.
    ErrorCode(u32),
    /// `WPR2_ADDR_HI.VAL == 0`: no WPR2 was created.
    NoWpr2,
    /// `WPR2_ADDR_LO.VAL != frts_offset >> 12`.
    Wpr2Misplaced { found: u32, expected: u32 },
}

impl FrtsFailure {
    pub const fn status(self) -> NvStatus {
        GENERIC
    }
}

/// Checks the registers read after an FRTS run: the scratch error code, that WPR2 exists, and that
/// it starts where FRTS was asked to put it.
pub fn check_frts_result(
    scratch_0e: u32,
    wpr2_hi: u32,
    wpr2_lo: u32,
    frts_offset: u64,
) -> Result<(), FrtsFailure> {
    let err = scratch_0e >> 16;
    if err != 0 {
        return Err(FrtsFailure::ErrorCode(err));
    }
    if (wpr2_hi >> 4) == 0 {
        return Err(FrtsFailure::NoWpr2);
    }
    let found = wpr2_lo >> 4;
    let expected = (frts_offset >> PFB_PRI_MMU_WPR2_ADDR_ALIGNMENT) as u32;
    if found != expected {
        return Err(FrtsFailure::Wpr2Misplaced { found, expected });
    }
    Ok(())
}

/// SB command result: `NV_PBUS_VBIOS_SCRATCH(0x15)` bits 15:0 must be zero.
pub const fn sb_error_code(scratch_15: u32) -> u32 {
    scratch_15 & 0xffff
}

#[cfg(test)]
mod tests {
    use super::*;
    extern crate std;
    use std::string::String;
    use std::vec::Vec;

    // Produced by `tools/oracle_gsp_fwsec.py` from the real 620.73.04 C structs and a line-by-line
    // transliteration of the reference functions; the script re-derives and compares them.
    #[rustfmt::skip]
    const GOLDEN_FRTS_CMD: &str = "010000001800000000000000000000000000000002000000010000001400000000aeff030001000002000000";
    #[rustfmt::skip]
    const GOLDEN_SB_CMD: &str = "010000001800000000000000000000000000000002000000";
    #[rustfmt::skip]
    const GOLDEN_PATCH_A: &str = "0:030a11181f262d343b424950575e656c737a81888f969da4abb2b9c0c7ced5dce3eaf1f8ff060d141b222930373e454c535a61686f767d848b9299a0a7aeb5bcc3cad1d8dfe6edf4fb020910171e252c333a41484f565d646b727980878e959ca3aab1b8bfc6cdd4dbe2e9f0f7fe050c131a21282f363d444b525960676e757c838a91989fa6adb4bbc2c9d0d7dee5ecf3fa01080f161d242b323940474e555c636a71787f868d949ba2a9b0b7bec5ccd3dae1e8eff6fd040b121920272e353c434a51585f666d747b828990979ea5acb3bac1c8cfd6dde4ebf2f900070e151c232a31383f464d545b626970777e858c939aa1a8afb6bdc4cbd2d9e0e7eef5fc01040803010000000002000004000000000300000200000010020000c7ced5dce3eaf1f8ff060d141b222930373e454c535a61686f767d848b9299a0a7aeb5bcc3cad1d8dfe6edf4fb020910171e252c333a41484f565d646b727980878e959ca3aab1b8bfc6cdd4dbe2e9f0f7fe050c131a21282f363d444b525960676e757c838a91989fa6adb4bbc2c9d0d7dee5ecf3fa01080f161d242b323940474e555c636a71787f868d949ba2a9b0b7bec5ccd3dae1e8eff6fd040b121920272e353c434a51585f666d747b828990979ea5acb3bac1c8cfd6dde4ebf2f900070e151c232a31383f464d545b626970777e858c939aa1a8afb6bdc4cbd2d9e0e7eef5fc030a11181f262d343b424950575e656c737a81888f969da4abb2b9c0c7ced5dce3eaf1f8ff060d141b222930373e454c535a61686f767d848b9299a0a7aeb5bcc3cad1d8dfe6edf4fb020910171e252c333a41484f565d646b727980878e959ca3aab1b8bfc6cdd4dbe2e9f0f7fe050c131a21282f363d444b525960676e757c838a91989fa6adb4bbc2c9d0d7dee5ecf3fa01080f161d242b323940474e555c636a71787f868d949ba2a9b0b7bec5ccd3dae1e8eff6fd040b121920272e353c434a51585f666d747b828990979ea5acb3bac1c8cfd6dde4ebf2f900070e151c232a31383f464d545b626970777e858c939aa1a8afb6bdc4cbd2d9e0e7eef5fc444d4150030040005003000030000000000000000000000000000000000000000000000000000000000000001500000000000000000000000000000000000000c3cad1d8dfe6edf4fb020910171e252c010000001800000000000000000000000000000002000000010000001400000000aeff03000100000200000000000000838a91989fa6adb4bbc2c9d0d7dee5ecf3fa01080f161d242b323940474e555c636a71787f868d949ba2a9b0b7bec5ccd3dae1e8eff6fd040b121920272e353c434a51585f666d747b828990979ea5acb3bac1c8cfd6dde4ebf2f900070e151c232a31383f464d545b626970777e858c939aa1a8afb6bdc4cbd2d9e0e7eef5fc";
    #[rustfmt::skip]
    const GOLDEN_PATCH_B: &str = "0:030a11181f262d343b424950575e656c737a81888f969da4abb2b9c0c7ced5dce3eaf1f8ff060d141b222930373e454c535a61686f767d848b9299a0a7aeb5bcc3cad1d8dfe6edf4fb020910171e252c333a41484f565d646b727980878e959ca3aab1b8bfc6cdd4dbe2e9f0f7fe050c131a21282f363d444b525960676e757c838a91989fa6adb4bbc2c9d0d7dee5ecf3fa01080f161d242b323940474e555c636a71787f868d949ba2a9b0b7bec5ccd3dae1e8eff6fd040b121920272e353c434a51585f666d747b828990979ea5acb3bac1c8cfd6dde4ebf2f900070e151c232a31383f464d545b626970777e858c939aa1a8afb6bdc4cbd2d9e0e7eef5fc01040803010000000002000004000000000300000200000010020000c7ced5dce3eaf1f8ff060d141b222930373e454c535a61686f767d848b9299a0a7aeb5bcc3cad1d8dfe6edf4fb020910171e252c333a41484f565d646b727980878e959ca3aab1b8bfc6cdd4dbe2e9f0f7fe050c131a21282f363d444b525960676e757c838a91989fa6adb4bbc2c9d0d7dee5ecf3fa01080f161d242b323940474e555c636a71787f868d949ba2a9b0b7bec5ccd3dae1e8eff6fd040b121920272e353c434a51585f666d747b828990979ea5acb3bac1c8cfd6dde4ebf2f900070e151c232a31383f464d545b626970777e858c939aa1a8afb6bdc4cbd2d9e0e7eef5fc030a11181f262d343b424950575e656c737a81888f969da4abb2b9c0c7ced5dce3eaf1f8ff060d141b222930373e454c535a61686f767d848b9299a0a7aeb5bcc3cad1d8dfe6edf4fb020910171e252c333a41484f565d646b727980878e959ca3aab1b8bfc6cdd4dbe2e9f0f7fe050c131a21282f363d444b525960676e757c838a91989fa6adb4bbc2c9d0d7dee5ecf3fa01080f161d242b323940474e555c636a71787f868d949ba2a9b0b7bec5ccd3dae1e8eff6fd040b121920272e353c434a51585f666d747b828990979ea5acb3bac1c8cfd6dde4ebf2f900070e151c232a31383f464d545b626970777e858c939aa1a8afb6bdc4cbd2d9e0e7eef5fc444d4150030040005003000030000000000000000000000000000000000000000000000000000000000000001900000000000000000000000000000000000000c3cad1d8dfe6edf4fb020910171e252c010000001800000000000000000000000000000002000000dbe2e9f0f7fe050c131a21282f363d444b525960676e757c838a91989fa6adb4bbc2c9d0d7dee5ecf3fa01080f161d242b323940474e555c636a71787f868d949ba2a9b0b7bec5ccd3dae1e8eff6fd040b121920272e353c434a51585f666d747b828990979ea5acb3bac1c8cfd6dde4ebf2f900070e151c232a31383f464d545b626970777e858c939aa1a8afb6bdc4cbd2d9e0e7eef5fc";
    #[rustfmt::skip]
    const GOLDEN_PATCH_C: &str = "25:030a11181f262d343b424950575e656c737a81888f969da4abb2b9c0c7ced5dce3eaf1f8ff060d141b222930373e454c535a61686f767d848b9299a0a7aeb5bcc3cad1d8dfe6edf4fb020910171e252c333a41484f565d646b727980878e959ca3aab1b8bfc6cdd4dbe2e9f0f7fe050c131a21282f363d444b525960676e757c838a91989fa6adb4bbc2c9d0d7dee5ecf3fa01080f161d242b323940474e555c636a71787f868d949ba2a9b0b7bec5ccd3dae1e8eff6fd040b121920272e353c434a51585f666d747b828990979ea5acb3bac1c8cfd6dde4ebf2f900070e151c232a31383f464d545b626970777e858c939aa1a8afb6bdc4cbd2d9e0e7eef5fc01040801040000000003000000000000000000000000000000000000c7ced5dce3eaf1f8ff060d141b222930373e454c535a61686f767d848b9299a0a7aeb5bcc3cad1d8dfe6edf4fb020910171e252c333a41484f565d646b727980878e959ca3aab1b8bfc6cdd4dbe2e9f0f7fe050c131a21282f363d444b525960676e757c838a91989fa6adb4bbc2c9d0d7dee5ecf3fa01080f161d242b323940474e555c636a71787f868d949ba2a9b0b7bec5ccd3dae1e8eff6fd040b121920272e353c434a51585f666d747b828990979ea5acb3bac1c8cfd6dde4ebf2f900070e151c232a31383f464d545b626970777e858c939aa1a8afb6bdc4cbd2d9e0e7eef5fc030a11181f262d343b424950575e656c737a81888f969da4abb2b9c0c7ced5dce3eaf1f8ff060d141b222930373e454c535a61686f767d848b9299a0a7aeb5bcc3cad1d8dfe6edf4fb020910171e252c333a41484f565d646b727980878e959ca3aab1b8bfc6cdd4dbe2e9f0f7fe050c131a21282f363d444b525960676e757c838a91989fa6adb4bbc2c9d0d7dee5ecf3fa01080f161d242b323940474e555c636a71787f868d949ba2a9b0b7bec5ccd3dae1e8eff6fd040b121920272e353c434a51585f666d747b828990979ea5acb3bac1c8cfd6dde4ebf2f900070e151c232a31383f464d545b626970777e858c939aa1a8afb6bdc4cbd2d9e0e7eef5fc444d4150030040005003000030000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000c3cad1d8dfe6edf4fb020910171e252c333a41484f565d646b727980878e959ca3aab1b8bfc6cdd4dbe2e9f0f7fe050c131a21282f363d444b525960676e757c838a91989fa6adb4bbc2c9d0d7dee5ecf3fa01080f161d242b323940474e555c636a71787f868d949ba2a9b0b7bec5ccd3dae1e8eff6fd040b121920272e353c434a51585f666d747b828990979ea5acb3bac1c8cfd6dde4ebf2f900070e151c232a31383f464d545b626970777e858c939aa1a8afb6bdc4cbd2d9e0e7eef5fc";
    #[rustfmt::skip]
    const GOLDEN_PATCH_D: &str = "25:030a11181f262d343b424950575e656c737a81888f969da4abb2b9c0c7ced5dce3eaf1f8ff060d141b222930373e454c535a61686f767d848b9299a0a7aeb5bcc3cad1d8dfe6edf4fb020910171e252c333a41484f565d646b727980878e959ca3aab1b8bfc6cdd4dbe2e9f0f7fe050c131a21282f363d444b525960676e757c838a91989fa6adb4bbc2c9d0d7dee5ecf3fa01080f161d242b323940474e555c636a71787f868d949ba2a9b0b7bec5ccd3dae1e8eff6fd040b121920272e353c434a51585f666d747b828990979ea5acb3bac1c8cfd6dde4ebf2f900070e151c232a31383f464d545b626970777e858c939aa1a8afb6bdc4cbd2d9e0e7eef5fc01040803010000000002000002000000100200000300000020020000c7ced5dce3eaf1f8ff060d141b222930373e454c535a61686f767d848b9299a0a7aeb5bcc3cad1d8dfe6edf4fb020910171e252c333a41484f565d646b727980878e959ca3aab1b8bfc6cdd4dbe2e9f0f7fe050c131a21282f363d444b525960676e757c838a91989fa6adb4bbc2c9d0d7dee5ecf3fa01080f161d242b323940474e555c636a71787f868d949ba2a9b0b7bec5ccd3dae1e8eff6fd040b121920272e353c434a51585f666d747b828990979ea5acb3bac1c8cfd6dde4ebf2f900070e151c232a31383f464d545b626970777e858c939aa1a8afb6bdc4cbd2d9e0e7eef5fc030a11181f262d343b424950575e656c737a81888f969da4abb2b9c0c7ced5dce3eaf1f8ff060d141b222930373e454c535a61686f767d848b9299a0a7aeb5bcc3cad1d8dfe6edf4fb020910171e252c333a41484f565d646b727980878e959ca3aab1b8bfc6cdd4dbe2e9f0f7fe050c131a21282f363d444b525960676e757c838a91989fa6adb4bbc2c9d0d7dee5ecf3fa01080f161d242b323940474e555c636a71787f868d949ba2a9b0b7bec5ccd3dae1e8eff6fd040b121920272e353c434a51585f666d747b828990979ea5acb3bac1c8cfd6dde4ebf2f900070e151c232a31383f464d545b626970777e858c939aa1a8afb6bdc4cbd2d9e0e7eef5fc444d4150030040005003000030000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000c3cad1d8dfe6edf4fb020910171e252c333a41484f565d646b727980878e959ca3aab1b8bfc6cdd4dbe2e9f0f7fe050c131a21282f363d444b525960676e757c838a91989fa6adb4bbc2c9d0d7dee5ecf3fa01080f161d242b323940474e555c636a71787f868d949ba2a9b0b7bec5ccd3dae1e8eff6fd040b121920272e353c434a51585f666d747b828990979ea5acb3bac1c8cfd6dde4ebf2f900070e151c232a31383f464d545b626970777e858c939aa1a8afb6bdc4cbd2d9e0e7eef5fc";
    #[rustfmt::skip]
    const GOLDEN_PATCH_E: &str = "37:030a11181f262d343b424950575e656c737a81888f969da4abb2b9c0c7ced5dce3eaf1f8ff060d141b222930373e454c535a61686f767d848b9299a0a7aeb5bcc3cad1d8dfe6edf4fb020910171e252c333a41484f565d646b727980878e959ca3aab1b8bfc6cdd4dbe2e9f0f7fe050c131a21282f363d444b525960676e757c838a91989fa6adb4bbc2c9d0d7dee5ecf3fa01080f161d242b323940474e555c636a71787f868d949ba2a9b0b7bec5ccd3dae1e8eff6fd040b121920272e353c434a51585f666d747b828990979ea5acb3bac1c8cfd6dde4ebf2f900070e151c232a31383f464d545b626970777e858c939aa1a8afb6bdc4cbd2d9e0e7eef5fc01040803010000000002000004000000000300000200000010020000c7ced5dce3eaf1f8ff060d141b222930373e454c535a61686f767d848b9299a0a7aeb5bcc3cad1d8dfe6edf4fb020910171e252c333a41484f565d646b727980878e959ca3aab1b8bfc6cdd4dbe2e9f0f7fe050c131a21282f363d444b525960676e757c838a91989fa6adb4bbc2c9d0d7dee5ecf3fa01080f161d242b323940474e555c636a71787f868d949ba2a9b0b7bec5ccd3dae1e8eff6fd040b121920272e353c434a51585f666d747b828990979ea5acb3bac1c8cfd6dde4ebf2f900070e151c232a31383f464d545b626970777e858c939aa1a8afb6bdc4cbd2d9e0e7eef5fc030a11181f262d343b424950575e656c737a81888f969da4abb2b9c0c7ced5dce3eaf1f8ff060d141b222930373e454c535a61686f767d848b9299a0a7aeb5bcc3cad1d8dfe6edf4fb020910171e252c333a41484f565d646b727980878e959ca3aab1b8bfc6cdd4dbe2e9f0f7fe050c131a21282f363d444b525960676e757c838a91989fa6adb4bbc2c9d0d7dee5ecf3fa01080f161d242b323940474e555c636a71787f868d949ba2a9b0b7bec5ccd3dae1e8eff6fd040b121920272e353c434a51585f666d747b828990979ea5acb3bac1c8cfd6dde4ebf2f900070e151c232a31383f464d545b626970777e858c939aa1a8afb6bdc4cbd2d9e0e7eef5fc444d4150030040000004000030000000000000000000000000000000000000000000000000000000000000001500000000000000000000000000000000000000c3cad1d8dfe6edf4fb020910171e252c333a41484f565d646b727980878e959ca3aab1b8bfc6cdd4dbe2e9f0f7fe050c131a21282f363d444b525960676e757c838a91989fa6adb4bbc2c9d0d7dee5ecf3fa01080f161d242b323940474e555c636a71787f868d949ba2a9b0b7bec5ccd3dae1e8eff6fd040b121920272e353c434a51585f666d747b828990979ea5acb3bac1c8cfd6dde4ebf2f900070e151c232a31383f464d545b626970777e858c939aa1a8afb6bdc4cbd2d9e0e7eef5fc";
    #[rustfmt::skip]
    const GOLDEN_PATCH_F: &str = "37:030a11181f262d343b424950575e656c737a81888f969da4abb2b9c0c7ced5dce3eaf1f8ff060d141b222930373e454c535a61686f767d848b9299a0a7aeb5bcc3cad1d8dfe6edf4fb020910171e252c333a41484f565d646b727980878e959ca3aab1b8bfc6cdd4dbe2e9f0f7fe050c131a21282f363d444b525960676e757c838a91989fa6adb4bbc2c9d0d7dee5ecf3fa01080f161d242b323940474e555c636a71787f868d949ba2a9b0b7bec5ccd3dae1e8eff6fd040b121920272e353c434a51585f666d747b828990979ea5acb3bac1c8cfd6dde4ebf2f900070e151c232a31383f464d545b626970777e858c939aa1a8afb6bdc4cbd2d9e0e7eef5fc010408030100000000020000040000000003000002000000f0030000c7ced5dce3eaf1f8ff060d141b222930373e454c535a61686f767d848b9299a0a7aeb5bcc3cad1d8dfe6edf4fb020910171e252c333a41484f565d646b727980878e959ca3aab1b8bfc6cdd4dbe2e9f0f7fe050c131a21282f363d444b525960676e757c838a91989fa6adb4bbc2c9d0d7dee5ecf3fa01080f161d242b323940474e555c636a71787f868d949ba2a9b0b7bec5ccd3dae1e8eff6fd040b121920272e353c434a51585f666d747b828990979ea5acb3bac1c8cfd6dde4ebf2f900070e151c232a31383f464d545b626970777e858c939aa1a8afb6bdc4cbd2d9e0e7eef5fc030a11181f262d343b424950575e656c737a81888f969da4abb2b9c0c7ced5dce3eaf1f8ff060d141b222930373e454c535a61686f767d848b9299a0a7aeb5bcc3cad1d8dfe6edf4fb020910171e252c333a41484f565d646b727980878e959ca3aab1b8bfc6cdd4dbe2e9f0f7fe050c131a21282f363d444b525960676e757c838a91989fa6adb4bbc2c9d0d7dee5ecf3fa01080f161d242b323940474e555c636a71787f868d949ba2a9b0b7bec5ccd3dae1e8eff6fd040b121920272e353c434a51585f666d747b828990979ea5acb3bac1c8cfd6dde4ebf2f900070e151c232a31383f464d545b626970777e858c939aa1a8afb6bdc4cbd2d9e0e7eef5fc444d4150030040005003000030000000000000000000000000000000000000000000000000000000000000001500000000000000000000000000000000000000c3cad1d8dfe6edf4fb020910171e252c333a41484f565d646b727980878e959ca3aab1b8bfc6cdd4dbe2e9f0f7fe050c131a21282f363d444b525960676e757c838a91989fa6adb4bbc2c9d0d7dee5ecf3fa01080f161d242b323940474e555c636a71787f868d949ba2a9b0b7bec5ccd3dae1e8eff6fd040b121920272e353c434a51585f666d747b828990979ea5acb3bac1c8cfd6dde4ebf2f900070e151c232a31383f464d545b626970777e858c939aa1a8afb6bdc4cbd2d9e0e7eef5fc";
    #[rustfmt::skip]
    const GOLDEN_SEL: &str = "0:0;0:60;0:60;56:0;0:120;0:0;37:0;56:0;";

    fn hex(b: &[u8]) -> String {
        use std::fmt::Write;
        let mut s = String::new();
        for x in b {
            write!(s, "{x:02x}").unwrap();
        }
        s
    }

    const SZ: usize = 0x400;

    /// Same deterministic image as the oracle: pattern fill, interface table at 0x100, mapper at 0x300.
    fn build(count: u8, entries: [(u32, u32); 3], cmd_in_off: u32) -> Vec<u8> {
        let mut b: Vec<u8> = (0..SZ).map(|i| ((i * 7 + 3) & 0xff) as u8).collect();
        b[0x100] = 1;
        b[0x101] = 4;
        b[0x102] = 8;
        b[0x103] = count;
        for (i, (id, off)) in entries.iter().enumerate() {
            put32(&mut b, 0x104 + i * 8, *id);
            put32(&mut b, 0x108 + i * 8, *off);
        }
        for x in &mut b[0x300..0x340] {
            *x = 0;
        }
        put32(&mut b, 0x300, 0x5041_4d44);
        b[0x304..0x306].copy_from_slice(&3u16.to_le_bytes());
        b[0x306..0x308].copy_from_slice(&64u16.to_le_bytes());
        put32(&mut b, 0x300 + MAPPER_CMD_IN_OFFSET, cmd_in_off);
        put32(&mut b, 0x300 + MAPPER_CMD_IN_SIZE, 0x30);
        b
    }

    fn run(mut b: Vec<u8>, cmd: u32, cmd_buf: &[u8]) -> String {
        let st = match patch_interface_data(&mut b, cmd, cmd_buf, 0x100) {
            Ok(()) => 0,
            Err(e) => e.0,
        };
        std::format!("{st:x}:{}", hex(&b))
    }

    fn frts() -> [u8; FRTS_CMD_BYTES] {
        let mut c = [0u8; FRTS_CMD_BYTES];
        encode_frts_cmd(0x3f_fae0_0000, &mut c);
        c
    }

    fn sb() -> [u8; READ_VBIOS_DESC_BYTES] {
        let mut c = [0u8; READ_VBIOS_DESC_BYTES];
        encode_read_vbios_desc(&mut c);
        c
    }

    #[test]
    fn command_encodings_match_the_c_structs() {
        assert_eq!(hex(&frts()[..44]), GOLDEN_FRTS_CMD);
        assert_eq!(&frts()[44..], &[0u8; 4]);
        assert_eq!(hex(&sb()), GOLDEN_SB_CMD);
        assert_eq!(&frts()[..24], &sb());
    }

    #[test]
    fn patch_interface_data_matches_the_reference_on_all_cases() {
        let f = frts();
        let s = sb();
        let ok = [(1, 0x200), (4, 0x300), (2, 0x210)];
        assert_eq!(run(build(3, ok, 0x350), CMD_FRTS, &f), GOLDEN_PATCH_A);
        assert_eq!(run(build(3, ok, 0x350), CMD_SB, &s), GOLDEN_PATCH_B);
        assert_eq!(
            run(build(1, [(4, 0x300), (0, 0), (0, 0)], 0x350), CMD_FRTS, &f),
            GOLDEN_PATCH_C
        );
        assert_eq!(
            run(
                build(3, [(1, 0x200), (2, 0x210), (3, 0x220)], 0x350),
                CMD_FRTS,
                &f
            ),
            GOLDEN_PATCH_D
        );
        assert_eq!(run(build(3, ok, 0x400), CMD_FRTS, &f), GOLDEN_PATCH_E);
        // The reference's size check uses the last entry's dmemOffset (0x3f0 + 48 > 0x400).
        assert_eq!(
            run(
                build(3, [(1, 0x200), (4, 0x300), (2, 0x3f0)], 0x350),
                CMD_FRTS,
                &f
            ),
            GOLDEN_PATCH_F
        );
    }

    #[test]
    fn patch_sets_init_cmd_and_copies_the_command() {
        let mut b = build(3, [(1, 0x200), (4, 0x300), (2, 0x210)], 0x350);
        patch_interface_data(&mut b, CMD_FRTS, &frts(), 0x100).unwrap();
        assert_eq!(get32(&b, 0x300 + MAPPER_INIT_CMD), Some(CMD_FRTS));
        assert_eq!(&b[0x350..0x350 + 44], &frts()[..44]);
    }

    #[test]
    fn patch_never_writes_out_of_bounds() {
        // cmd_in_buffer_offset is inside the image but the command does not fit: the reference
        // would copy past the end; this refuses.
        let mut b = build(3, [(1, 0x200), (4, 0x300), (2, 0x210)], 0x3e0);
        assert_eq!(
            patch_interface_data(&mut b, CMD_FRTS, &frts(), 0x100),
            Err(INVALID_OFFSET)
        );
        assert_eq!(
            patch_interface_data(&mut b, CMD_FRTS, &frts(), SZ as u32),
            Err(INVALID_OFFSET)
        );
    }

    #[test]
    fn signature_offset_selection_matches_the_reference() {
        let cases: [(u32, u32, u32, u32); 8] = [
            (0, 1, 96, 96),
            (1, 3, 96, 192),
            (2, 5, 96, 192),
            (1, 5, 96, 192),
            (3, 0xff, 96, 768),
            (0, 3, 96, 96),
            (2, 7, 96, 192),
            (1, 0, 96, 192),
        ];
        let mut s = String::new();
        for (f, v, sig, total) in cases {
            match select_hs_signature_offset(f, v, sig, total) {
                Ok(o) => s.push_str(&std::format!("0:{o:x};")),
                Err(e) => s.push_str(&std::format!("{:x}:0;", e.0)),
            }
        }
        assert_eq!(s, GOLDEN_SEL);
        assert_eq!(
            select_hs_signature_offset(32, 1, 96, 96),
            Err(NvStatus::NOT_SUPPORTED)
        );
    }

    #[test]
    fn frts_result_checks_follow_the_reference() {
        let off = 0x3f_fae0_0000u64;
        let lo = (((off >> 12) as u32) << 4) | 0x1;
        let hi = 0x03ff_bc00 << 4;
        assert_eq!(check_frts_result(0, hi, lo, off), Ok(()));
        assert_eq!(
            check_frts_result(0x0003_0000, hi, lo, off),
            Err(FrtsFailure::ErrorCode(3))
        );
        assert_eq!(
            check_frts_result(0, 0x0000_000f, lo, off),
            Err(FrtsFailure::NoWpr2)
        );
        assert_eq!(
            check_frts_result(0, hi, lo + 0x10, off),
            Err(FrtsFailure::Wpr2Misplaced {
                found: (off >> 12) as u32 + 1,
                expected: (off >> 12) as u32
            })
        );
        assert_eq!(FrtsFailure::NoWpr2.status(), NvStatus(0xffff));
        assert_eq!(sb_error_code(0xabcd_0000), 0);
        assert_eq!(sb_error_code(0xabcd_0007), 7);
        assert_eq!(VBIOS_SCRATCH_FRTS_ERR, 0x1438);
        assert_eq!(VBIOS_SCRATCH_SB_ERR, 0x1454);
    }
}
