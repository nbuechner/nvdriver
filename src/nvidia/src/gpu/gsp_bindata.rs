//! GSP boot ucode container and Booter image preparation.
//!
//! The Booter Load/Unload and GspRmBoot ucodes are compiled into NVIDIA's kernel module as
//! compressed "bindata". `tools/extract_gsp_bindata.py` inflates them from the open-gpu-kernel-modules
//! sources into one container per chip (`gsp_boot_<chip>.bin`), which the driver loads with
//! `request_firmware`; no NVIDIA binary is embedded in this repository.
//!
//! [`prepare_booter_ucode`] follows `s_allocateUcodeFromBinArchive` and
//! `s_patchBooterUcodeSignature` (open-gpu-kernel-modules 620.73.04, `kernel_gsp_booter.c`).
//! The image, descriptor fields and signature patch are shared by both boot types; they differ only in
//! how the fields are used. Turing and GA100 (`bBootFromHs == false`) use the *direct* fields of
//! [`BooterUcodeInfo`]; GA102 and newer, **including Ada** (`bBootFromHs == true` in
//! `kernel_gsp_ga102.c` / `kernel_sec2_ga102.c`), use [`BooterUcodeInfo::boot_from_hs`].
use nv_rs_abi::NvStatus;

/// Container magic.
pub const MAGIC: &[u8; 8] = b"NVRSBND1";
pub const VERSION: u32 = 1;
const NAME_BYTES: usize = 48;
const ENTRY_BYTES: usize = NAME_BYTES + 8;
const HEADER_BYTES: usize = 8 + 4 + 4;

const INVALID_DATA: NvStatus = NvStatus(0x25);
const INVALID_STATE: NvStatus = NvStatus(0x40);
const OUT_OF_RANGE: NvStatus = NvStatus(0x5b);

fn le32(b: &[u8], at: usize) -> Option<u32> {
    let s = b.get(at..at + 4)?;
    Some(u32::from_le_bytes([s[0], s[1], s[2], s[3]]))
}

/// Parsed view of a `gsp_boot_<chip>.bin` container.
#[derive(Clone, Copy, Debug)]
pub struct BootBinContainer<'a> {
    data: &'a [u8],
    count: usize,
}

impl<'a> BootBinContainer<'a> {
    pub fn parse(data: &'a [u8]) -> Result<Self, NvStatus> {
        if data.len() < HEADER_BYTES || &data[..8] != MAGIC || le32(data, 8) != Some(VERSION) {
            return Err(INVALID_DATA);
        }
        let count = le32(data, 12).ok_or(INVALID_DATA)? as usize;
        let table_end = count
            .checked_mul(ENTRY_BYTES)
            .and_then(|t| t.checked_add(HEADER_BYTES))
            .ok_or(INVALID_DATA)?;
        if table_end > data.len() {
            return Err(INVALID_DATA);
        }
        let c = Self { data, count };
        // Every entry must lie inside the file.
        let mut i = 0;
        while i < count {
            c.entry(i).ok_or(INVALID_DATA)?;
            i += 1;
        }
        Ok(c)
    }

    pub const fn len(&self) -> usize {
        self.count
    }

    pub const fn is_empty(&self) -> bool {
        self.count == 0
    }

    fn entry(&self, i: usize) -> Option<(&'a [u8], &'a [u8])> {
        let at = HEADER_BYTES + i * ENTRY_BYTES;
        let raw = self.data.get(at..at + NAME_BYTES)?;
        let end = raw.iter().position(|&b| b == 0).unwrap_or(NAME_BYTES);
        let off = le32(self.data, at + NAME_BYTES)? as usize;
        let size = le32(self.data, at + NAME_BYTES + 4)? as usize;
        let blob = self.data.get(off..off.checked_add(size)?)?;
        Some((&raw[..end], blob))
    }

    /// Blob whose name is the concatenation of `parts` (compared without building the string).
    pub fn get_parts(&self, parts: &[&[u8]]) -> Option<&'a [u8]> {
        let total: usize = parts.iter().map(|p| p.len()).sum();
        let mut i = 0;
        while i < self.count {
            if let Some((n, blob)) = self.entry(i) {
                if n.len() == total {
                    let mut at = 0;
                    let mut ok = true;
                    for p in parts {
                        // Byte loop with `black_box` so it cannot become a `memcmp` call.
                        let mut k = 0;
                        while k < p.len() {
                            if core::hint::black_box(n[at + k]) != p[k] {
                                ok = false;
                                break;
                            }
                            k += 1;
                        }
                        if !ok {
                            break;
                        }
                        at += p.len();
                    }
                    if ok {
                        return Some(blob);
                    }
                }
            }
            i += 1;
        }
        None
    }

    /// Blob named `"<Archive>/<LABEL>"`, e.g. `"BooterLoadUcode/IMAGE_PROD"`.
    pub fn get(&self, name: &str) -> Option<&'a [u8]> {
        let mut i = 0;
        while i < self.count {
            if let Some((n, blob)) = self.entry(i) {
                if n == name.as_bytes() {
                    return Some(blob);
                }
            }
            i += 1;
        }
        None
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BooterKind {
    Load,
    Unload,
}

impl BooterKind {
    pub const fn archive(self) -> &'static str {
        match self {
            Self::Load => "BooterLoadUcode",
            Self::Unload => "BooterUnloadUcode",
        }
    }
}

/// Fields of the `header` struct read from `HEADER_*` (9 little-endian `u32`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FlcnUcodeHeader {
    pub os_code_offset: u32,
    pub os_code_size: u32,
    pub os_data_offset: u32,
    pub os_data_size: u32,
    pub num_apps: u32,
    pub app_code_offset: u32,
    pub app_code_size: u32,
    pub app_data_offset: u32,
    pub app_data_size: u32,
}

impl FlcnUcodeHeader {
    pub const BYTES: usize = 36;

    pub fn parse(b: &[u8]) -> Result<Self, NvStatus> {
        if b.len() != Self::BYTES {
            return Err(INVALID_DATA);
        }
        let f = |i: usize| le32(b, i * 4).ok_or(INVALID_DATA);
        Ok(Self {
            os_code_offset: f(0)?,
            os_code_size: f(1)?,
            os_data_offset: f(2)?,
            os_data_size: f(3)?,
            num_apps: f(4)?,
            app_code_offset: f(5)?,
            app_code_size: f(6)?,
            app_data_offset: f(7)?,
            app_data_size: f(8)?,
        })
    }
}

/// `KernelGspFlcnUcodeBootDirect` plus the signature patch location and ids.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BooterUcodeInfo {
    /// `size`: bytes of the (patched) image.
    pub size: u32,
    pub imem_ns_pa: u32,
    pub imem_ns_size: u32,
    pub imem_sec_pa: u32,
    pub imem_sec_size: u32,
    pub data_offset: u32,
    pub dmem_pa: u32,
    pub dmem_size: u32,
    /// `patchLoc`: byte offset in the image where the signature was written.
    pub patch_loc: u32,
    /// `hsSigDmemAddr = patchLoc - dataOffset`.
    pub hs_sig_dmem_addr: u32,
    pub ucode_id: u32,
    pub engine_id_mask: u32,
    pub sig_index: u32,
}

/// `RM_RISCV_UCODE_DESC` (`rmRiscvUcode.h`) of the GSP-RM boot ucode, as stored in the `GspRmBoot`
/// bindata. Version 5 descriptors are 84 bytes: the SMP/PLIC and debug-buffer fields of the C struct
/// are not present in them and are not read.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RiscvUcodeDesc {
    pub version: u32,
    pub bootloader_offset: u32,
    pub bootloader_size: u32,
    pub bootloader_param_offset: u32,
    pub bootloader_param_size: u32,
    pub riscv_elf_offset: u32,
    pub riscv_elf_size: u32,
    /// `appVersion`, written to `FALCON_OS` after Booter Load.
    pub app_version: u32,
    pub manifest_offset: u32,
    pub manifest_size: u32,
    pub monitor_data_offset: u32,
    pub monitor_data_size: u32,
    pub monitor_code_offset: u32,
    pub monitor_code_size: u32,
    pub is_monitor_enabled: u32,
    pub fb_reserved_size: u32,
    pub signed_as_code: u32,
}

impl RiscvUcodeDesc {
    pub const BYTES: usize = 84;

    pub fn parse(b: &[u8]) -> Result<Self, NvStatus> {
        if b.len() < Self::BYTES {
            return Err(INVALID_DATA);
        }
        let f = |i: usize| le32(b, i * 4).ok_or(INVALID_DATA);
        Ok(Self {
            version: f(0)?,
            bootloader_offset: f(1)?,
            bootloader_size: f(2)?,
            bootloader_param_offset: f(3)?,
            bootloader_param_size: f(4)?,
            riscv_elf_offset: f(5)?,
            riscv_elf_size: f(6)?,
            app_version: f(7)?,
            manifest_offset: f(8)?,
            manifest_size: f(9)?,
            monitor_data_offset: f(10)?,
            monitor_data_size: f(11)?,
            monitor_code_offset: f(12)?,
            monitor_code_size: f(13)?,
            is_monitor_enabled: f(14)?,
            // 15..=18 are the swbrom code/data offset+size pairs.
            fb_reserved_size: f(19)?,
            signed_as_code: f(20)?,
        })
    }

    /// Every region must lie inside `image_len` bytes.
    pub fn fits(&self, image_len: usize) -> bool {
        let ok = |off: u32, size: u32| (off as u64 + size as u64) <= image_len as u64;
        ok(self.bootloader_offset, self.bootloader_size)
            && ok(self.bootloader_param_offset, self.bootloader_param_size)
            && ok(self.manifest_offset, self.manifest_size)
            && ok(self.monitor_data_offset, self.monitor_data_size)
            && ok(self.monitor_code_offset, self.monitor_code_size)
    }
}

/// The GSP-RM boot ucode image and descriptor (`kgspGetGspRmBootUcodeStorage_GA102`): the PROD
/// entries unless `debug`. `sizeOfBootloader` in the WPR metadata is the image length.
pub fn gsp_rm_boot_ucode<'a>(
    bin: &BootBinContainer<'a>,
    debug: bool,
) -> Result<(&'a [u8], RiscvUcodeDesc), NvStatus> {
    let v = Some(if debug { "DBG" } else { "PROD" });
    let image = lookup(bin, "GspRmBoot", "UCODE_IMAGE", v)?;
    let desc = RiscvUcodeDesc::parse(lookup(bin, "GspRmBoot", "UCODE_DESC", v)?)?;
    if !desc.fits(image.len()) {
        return Err(INVALID_DATA);
    }
    Ok((image, desc))
}

/// `FLCN_DMEM_VA_INVALID`.
pub const FLCN_DMEM_VA_INVALID: u32 = 0xffff_ffff;

/// `KernelGspFlcnUcodeBootFromHs` as filled by `s_allocateUcodeFromBinArchive` when the GSP falcon
/// has `bBootFromHs` (GA102 and newer).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BootFromHs {
    pub size: u32,
    pub code_offset: u32,
    pub imem_size: u32,
    pub imem_pa: u32,
    pub imem_va: u32,
    pub data_offset: u32,
    pub dmem_size: u32,
    pub dmem_pa: u32,
    pub dmem_va: u32,
    pub hs_sig_dmem_addr: u32,
    pub ucode_id: u32,
    pub engine_id_mask: u32,
}

impl BootFromHs {
    /// All-zero placeholder (never valid for a launch: `size == 0`).
    pub const EMPTY: Self = Self {
        size: 0,
        code_offset: 0,
        imem_size: 0,
        imem_pa: 0,
        imem_va: 0,
        data_offset: 0,
        dmem_size: 0,
        dmem_pa: 0,
        dmem_va: FLCN_DMEM_VA_INVALID,
        hs_sig_dmem_addr: 0,
        ucode_id: 0,
        engine_id_mask: 0,
    };
}

impl BooterUcodeInfo {
    /// The boot-from-HS view: `codeOffset = imemVa = appCodeOffset`, `imemSize = appCodeSize`,
    /// `dataOffset = osDataOffset`, `dmemSize = osDataSize`, `hsSigDmemAddr = patchLoc - dataOffset`,
    /// `imemPa = dmemPa = 0`, `dmemVa` invalid.
    pub const fn boot_from_hs(&self) -> BootFromHs {
        BootFromHs {
            size: self.size,
            code_offset: self.imem_sec_pa,
            imem_size: self.imem_sec_size,
            imem_pa: 0,
            imem_va: self.imem_sec_pa,
            data_offset: self.data_offset,
            dmem_size: self.dmem_size,
            dmem_pa: 0,
            dmem_va: FLCN_DMEM_VA_INVALID,
            hs_sig_dmem_addr: self.hs_sig_dmem_addr,
            ucode_id: self.ucode_id,
            engine_id_mask: self.engine_id_mask,
        }
    }
}

/// `s_patchBooterUcodeSignature`: picks signature `numSigs - 1 - fuseVer` (or 0 when there is a
/// single one) and copies it to `image[sig_dest..]`.
fn patch_signature(
    image: &mut [u8],
    sig_dest: u32,
    signatures: &[u8],
    num_sigs: u32,
    fuse_version: u32,
) -> Result<u32, NvStatus> {
    let image_size = image.len() as u64;
    let sig_dest = sig_dest as u64;
    if num_sigs == 0 || signatures.is_empty() {
        return Err(INVALID_DATA);
    }
    let sig_size = (signatures.len() as u64) / num_sigs as u64;
    if image_size <= sig_dest || image_size - sig_dest <= sig_size {
        return Err(INVALID_DATA);
    }
    let mut sig_index = 0u32;
    if num_sigs > 1 {
        if fuse_version > num_sigs - 1 {
            return Err(OUT_OF_RANGE);
        }
        sig_index = num_sigs - 1 - fuse_version;
    }
    let src = (sig_index as u64 * sig_size) as usize;
    let dst = sig_dest as usize;
    let n = sig_size as usize;
    super::nomem::copy(&mut image[dst..dst + n], &signatures[src..src + n]);
    Ok(sig_index)
}

/// Looks up `"<archive>/<label>[_<variant>]"` by comparing the entry names piecewise, so no name
/// buffer (and no `memcpy`) is needed.
fn lookup<'a>(
    bin: &BootBinContainer<'a>,
    archive: &str,
    label: &str,
    variant: Option<&str>,
) -> Result<&'a [u8], NvStatus> {
    let sep: &[u8] = if variant.is_some() { b"_" } else { b"" };
    let var: &[u8] = variant.map_or(b"", |v| v.as_bytes());
    let parts: [&[u8]; 5] = [archive.as_bytes(), b"/", label.as_bytes(), sep, var];
    bin.get_parts(&parts).ok_or(NvStatus::NOT_SUPPORTED)
}

fn word(b: &[u8]) -> Result<u32, NvStatus> {
    if b.len() != 4 {
        return Err(INVALID_DATA);
    }
    le32(b, 0).ok_or(INVALID_DATA)
}

/// `(ucodeId, image length)` of a Booter, needed before [`prepare_booter_ucode`] (the SEC2 fuse
/// version that selects the signature is read for this ucode id, and the output buffer needs the
/// image length).
pub fn booter_params(
    bin: &BootBinContainer<'_>,
    kind: BooterKind,
    debug_mode: bool,
) -> Result<(u32, usize), NvStatus> {
    let arc = kind.archive();
    let variant = Some(if debug_mode { "DBG" } else { "PROD" });
    let image = lookup(bin, arc, "IMAGE", variant)?;
    let meta = lookup(bin, arc, "PATCH_META", None)?;
    if meta.len() != 12 {
        return Err(INVALID_DATA);
    }
    // patchMeta { fuseVer, engineId, ucodeId }
    Ok((le32(meta, 8).ok_or(INVALID_DATA)?, image.len()))
}

/// Prepares the Booter image for the direct-boot path: selects the DBG or PROD variant, validates
/// the descriptors, writes the image into `out[..size]` and patches the signature chosen by the
/// SEC2 ucode fuse version. `out` must hold the whole image.
pub fn prepare_booter_ucode(
    bin: &BootBinContainer<'_>,
    kind: BooterKind,
    debug_mode: bool,
    fuse_version: u32,
    out: &mut [u8],
) -> Result<BooterUcodeInfo, NvStatus> {
    let arc = kind.archive();
    let variant = Some(if debug_mode { "DBG" } else { "PROD" });
    let image = lookup(bin, arc, "IMAGE", variant)?;
    let header = FlcnUcodeHeader::parse(lookup(bin, arc, "HEADER", variant)?)?;
    let sigs = lookup(bin, arc, "SIG", variant)?;
    let patch_sig = lookup(bin, arc, "PATCH_SIG", None)?;
    let patch_loc = lookup(bin, arc, "PATCH_LOC", None)?;
    let patch_meta = lookup(bin, arc, "PATCH_META", None)?;
    let num_sigs = lookup(bin, arc, "NUM_SIGS", None)?;
    if header.num_apps != 1 {
        return Err(INVALID_DATA);
    }
    let patch_loc = word(patch_loc)?;
    if word(patch_sig)? != 0 {
        return Err(INVALID_DATA);
    }
    if patch_meta.len() != 12 {
        return Err(INVALID_DATA);
    }
    // patchMeta { fuseVer, engineId, ucodeId }
    let engine_id = le32(patch_meta, 4).ok_or(INVALID_DATA)?;
    let ucode_id = le32(patch_meta, 8).ok_or(INVALID_DATA)?;
    let num_sigs = word(num_sigs)?;
    if num_sigs == 0 || sigs.is_empty() || sigs.len() % num_sigs as usize != 0 {
        return Err(INVALID_DATA);
    }
    if out.len() < image.len() {
        return Err(INVALID_STATE);
    }
    let size = image.len();
    super::nomem::copy(&mut out[..size], image);
    let sig_index = patch_signature(&mut out[..size], patch_loc, sigs, num_sigs, fuse_version)?;
    Ok(BooterUcodeInfo {
        size: size as u32,
        imem_ns_pa: header.os_code_offset,
        imem_ns_size: header.os_code_size,
        imem_sec_pa: header.app_code_offset,
        imem_sec_size: header.app_code_size,
        data_offset: header.os_data_offset,
        dmem_pa: 0,
        dmem_size: header.os_data_size,
        patch_loc,
        hs_sig_dmem_addr: patch_loc.wrapping_sub(header.os_data_offset),
        ucode_id,
        engine_id_mask: engine_id,
        sig_index,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    extern crate std;
    use std::vec::Vec;

    fn container(entries: &[(&str, Vec<u8>)]) -> Vec<u8> {
        let mut out = Vec::new();
        out.extend_from_slice(MAGIC);
        out.extend_from_slice(&VERSION.to_le_bytes());
        out.extend_from_slice(&(entries.len() as u32).to_le_bytes());
        let off = (HEADER_BYTES + entries.len() * ENTRY_BYTES + 7) & !7;
        let mut blobs = Vec::new();
        for (name, data) in entries {
            let mut n = [0u8; NAME_BYTES];
            n[..name.len()].copy_from_slice(name.as_bytes());
            out.extend_from_slice(&n);
            out.extend_from_slice(&((off + blobs.len()) as u32).to_le_bytes());
            out.extend_from_slice(&(data.len() as u32).to_le_bytes());
            blobs.extend_from_slice(data);
            while blobs.len() % 8 != 0 {
                blobs.push(0);
            }
        }
        out.resize(off, 0);
        out.extend_from_slice(&blobs);
        out
    }

    fn u32s(v: &[u32]) -> Vec<u8> {
        v.iter().flat_map(|x| x.to_le_bytes()).collect()
    }

    /// A 1 KiB fake Booter with `num_sigs` 16-byte signatures; signature slot at byte 64.
    fn fake(num_sigs: u32) -> Vec<u8> {
        let image: Vec<u8> = (0..1024u32).map(|i| (i % 251) as u8).collect();
        let sigs: Vec<u8> = (0..num_sigs)
            .flat_map(|s| std::vec![0xA0 + s as u8; 16])
            .collect();
        let header = u32s(&[0, 256, 512, 256, 1, 256, 256, 256, 0]);
        let mut e: Vec<(&str, Vec<u8>)> = Vec::new();
        let mut dbg = image.clone();
        dbg[0] = 0xD0;
        let mut prod = image.clone();
        prod[0] = 0xF0;
        e.push(("BooterLoadUcode/IMAGE_DBG", dbg));
        e.push(("BooterLoadUcode/HEADER_DBG", header.clone()));
        e.push(("BooterLoadUcode/SIG_DBG", sigs.clone()));
        e.push(("BooterLoadUcode/IMAGE_PROD", prod));
        e.push(("BooterLoadUcode/HEADER_PROD", header));
        e.push(("BooterLoadUcode/SIG_PROD", sigs));
        e.push(("BooterLoadUcode/PATCH_LOC", u32s(&[64])));
        e.push(("BooterLoadUcode/PATCH_SIG", u32s(&[0])));
        e.push(("BooterLoadUcode/PATCH_META", u32s(&[1, 1, 3])));
        e.push(("BooterLoadUcode/NUM_SIGS", u32s(&[num_sigs])));
        container(&e)
    }

    #[test]
    fn container_parses_and_finds_entries() {
        let bytes = fake(2);
        let c = BootBinContainer::parse(&bytes).unwrap();
        assert_eq!(c.len(), 10);
        assert_eq!(c.get("BooterLoadUcode/NUM_SIGS"), Some(&u32s(&[2])[..]));
        assert!(c.get("BooterLoadUcode/NOPE").is_none());
        assert!(BootBinContainer::parse(&bytes[..20]).is_err());
        let mut bad = bytes.clone();
        bad[0] = b'X';
        assert!(BootBinContainer::parse(&bad).is_err());
    }

    #[test]
    fn signature_index_follows_fuse_version() {
        let bytes = fake(2);
        let c = BootBinContainer::parse(&bytes).unwrap();
        let mut out = std::vec![0u8; 1024];
        // fuse 0 -> last signature (index 1, 0xA1), fuse 1 -> index 0 (0xA0).
        let i0 = prepare_booter_ucode(&c, BooterKind::Load, false, 0, &mut out).unwrap();
        assert_eq!(i0.sig_index, 1);
        assert!(out[64..80].iter().all(|&b| b == 0xA1));
        assert_eq!(out[0], 0xF0, "PROD image selected");
        let i1 = prepare_booter_ucode(&c, BooterKind::Load, false, 1, &mut out).unwrap();
        assert_eq!(i1.sig_index, 0);
        assert!(out[64..80].iter().all(|&b| b == 0xA0));
        // bytes outside the signature slot are untouched
        assert_eq!(out[80], 80u8);
        assert_eq!(
            prepare_booter_ucode(&c, BooterKind::Load, false, 2, &mut out),
            Err(OUT_OF_RANGE)
        );
    }

    #[test]
    fn debug_mode_selects_dbg_variant_and_fields_map_to_descriptor() {
        let bytes = fake(2);
        let c = BootBinContainer::parse(&bytes).unwrap();
        let mut out = std::vec![0u8; 1024];
        let i = prepare_booter_ucode(&c, BooterKind::Load, true, 0, &mut out).unwrap();
        assert_eq!(out[0], 0xD0);
        assert_eq!(
            i,
            BooterUcodeInfo {
                size: 1024,
                imem_ns_pa: 0,
                imem_ns_size: 256,
                imem_sec_pa: 256,
                imem_sec_size: 256,
                data_offset: 512,
                dmem_pa: 0,
                dmem_size: 256,
                patch_loc: 64,
                hs_sig_dmem_addr: 64u32.wrapping_sub(512),
                ucode_id: 3,
                engine_id_mask: 1,
                sig_index: 1,
            }
        );
    }

    #[test]
    fn gsp_rm_boot_descriptor_parses_the_real_ad102_values() {
        // The 84-byte descriptor of the 620.73.04 AD102 PROD GspRmBoot ucode, as decoded from the
        // extracted container (offsets only; no firmware bytes).
        let words = [
            5u32, 32768, 2176, 34944, 16, 0, 0, 0, 0, 2048, 2048, 16384, 18432, 10496, 1, 0, 0, 0,
            0, 36864, 0,
        ];
        let d = RiscvUcodeDesc::parse(&u32s(&words)).unwrap();
        assert_eq!(d.version, 5);
        assert_eq!((d.manifest_offset, d.manifest_size), (0, 2048));
        assert_eq!((d.monitor_data_offset, d.monitor_data_size), (2048, 16384));
        assert_eq!((d.monitor_code_offset, d.monitor_code_size), (18432, 10496));
        assert_eq!((d.bootloader_offset, d.bootloader_size), (32768, 2176));
        assert_eq!(d.app_version, 0);
        assert_eq!(d.fb_reserved_size, 36864);
        assert!(d.fits(36864));
        assert!(d.fits(34960));
        assert!(!d.fits(34959)); // the bootloader parameters end at 34960
        assert!(RiscvUcodeDesc::parse(&u32s(&words)[..83]).is_err());
    }

    #[test]
    fn gsp_rm_boot_lookup_selects_prod_or_debug_and_checks_bounds() {
        let words = [
            5u32, 32768, 2176, 34944, 16, 0, 0, 7, 0, 2048, 2048, 16384, 18432, 10496, 1, 0, 0, 0,
            0, 36864, 0,
        ];
        let img = std::vec![0xAAu8; 36864];
        let dbg_img = std::vec![0xDDu8; 36864];
        let e = [
            ("GspRmBoot/UCODE_IMAGE_PROD", img.clone()),
            ("GspRmBoot/UCODE_DESC_PROD", u32s(&words)),
            ("GspRmBoot/UCODE_IMAGE_DBG", dbg_img),
            ("GspRmBoot/UCODE_DESC_DBG", u32s(&words)),
        ];
        let b = container(&e);
        let c = BootBinContainer::parse(&b).unwrap();
        let (i, d) = gsp_rm_boot_ucode(&c, false).unwrap();
        assert_eq!((i[0], d.app_version), (0xAA, 7));
        assert_eq!(gsp_rm_boot_ucode(&c, true).unwrap().0[0], 0xDD);
        // A descriptor pointing outside the image is rejected.
        let short = [
            ("GspRmBoot/UCODE_IMAGE_PROD", std::vec![0u8; 1000]),
            ("GspRmBoot/UCODE_DESC_PROD", u32s(&words)),
        ];
        let b = container(&short);
        let c = BootBinContainer::parse(&b).unwrap();
        assert_eq!(gsp_rm_boot_ucode(&c, false), Err(INVALID_DATA));
        assert_eq!(
            gsp_rm_boot_ucode(&BootBinContainer::parse(&container(&[])).unwrap(), false),
            Err(NvStatus::NOT_SUPPORTED)
        );
    }

    #[test]
    fn booter_params_report_ucode_id_and_image_length() {
        let bytes = fake(2);
        let c = BootBinContainer::parse(&bytes).unwrap();
        assert_eq!(booter_params(&c, BooterKind::Load, false), Ok((3, 1024)));
        assert_eq!(booter_params(&c, BooterKind::Load, true), Ok((3, 1024)));
        assert_eq!(
            booter_params(&c, BooterKind::Unload, false),
            Err(NvStatus::NOT_SUPPORTED)
        );
    }

    #[test]
    fn boot_from_hs_view_matches_the_reference_assignments() {
        let bytes = fake(2);
        let c = BootBinContainer::parse(&bytes).unwrap();
        let mut out = std::vec![0u8; 1024];
        let i = prepare_booter_ucode(&c, BooterKind::Load, false, 0, &mut out).unwrap();
        // header = { osCode 0/256, osData 512/256, numApps 1, appCode 256/256, appData 256/0 }
        assert_eq!(
            i.boot_from_hs(),
            BootFromHs {
                size: 1024,
                code_offset: 256, // appCodeOffset
                imem_size: 256,   // appCodeSize
                imem_pa: 0,
                imem_va: 256,     // appCodeOffset
                data_offset: 512, // osDataOffset
                dmem_size: 256,   // osDataSize
                dmem_pa: 0,
                dmem_va: FLCN_DMEM_VA_INVALID,
                hs_sig_dmem_addr: 64u32.wrapping_sub(512), // patchLoc - dataOffset
                ucode_id: 3,
                engine_id_mask: 1,
            }
        );
    }

    #[test]
    fn single_signature_ignores_fuse_version() {
        let bytes = fake(1);
        let c = BootBinContainer::parse(&bytes).unwrap();
        let mut out = std::vec![0u8; 1024];
        let i = prepare_booter_ucode(&c, BooterKind::Load, false, 7, &mut out).unwrap();
        assert_eq!(i.sig_index, 0);
        assert!(out[64..80].iter().all(|&b| b == 0xA0));
    }

    #[test]
    fn rejects_bad_descriptors_and_buffers() {
        let bytes = fake(2);
        let c = BootBinContainer::parse(&bytes).unwrap();
        let mut small = std::vec![0u8; 1023];
        assert_eq!(
            prepare_booter_ucode(&c, BooterKind::Load, false, 0, &mut small),
            Err(INVALID_STATE)
        );
        let mut out = std::vec![0u8; 1024];
        // The Unload archive is absent from this fake container.
        assert_eq!(
            prepare_booter_ucode(&c, BooterKind::Unload, false, 0, &mut out),
            Err(NvStatus::NOT_SUPPORTED)
        );
        // Signature slot too close to the end of the image.
        let mut e = std::vec![
            ("BooterLoadUcode/IMAGE_PROD", std::vec![0u8; 100]),
            (
                "BooterLoadUcode/HEADER_PROD",
                u32s(&[0, 0, 0, 0, 1, 0, 0, 0, 0])
            ),
            ("BooterLoadUcode/SIG_PROD", std::vec![1u8; 32]),
            ("BooterLoadUcode/PATCH_LOC", u32s(&[90])),
            ("BooterLoadUcode/PATCH_SIG", u32s(&[0])),
            ("BooterLoadUcode/PATCH_META", u32s(&[1, 1, 3])),
            ("BooterLoadUcode/NUM_SIGS", u32s(&[2])),
        ];
        let b = container(&e);
        let c = BootBinContainer::parse(&b).unwrap();
        assert_eq!(
            prepare_booter_ucode(&c, BooterKind::Load, false, 0, &mut out),
            Err(INVALID_DATA)
        );
        // numApps != 1
        e[1].1 = u32s(&[0, 0, 0, 0, 2, 0, 0, 0, 0]);
        e[3].1 = u32s(&[10]);
        let b = container(&e);
        let c = BootBinContainer::parse(&b).unwrap();
        assert_eq!(
            prepare_booter_ucode(&c, BooterKind::Load, false, 0, &mut out),
            Err(INVALID_DATA)
        );
    }

    /// Runs the real AD102 container (`NV_GSP_BOOT_BIN`) and, when `NV_GSP_BOOTER_EXPECT_DIR` is
    /// set, compares the patched images with those written by `tools/oracle_gsp_booter.py`.
    #[test]
    #[ignore]
    fn real_container_prepares_booter_images() {
        let bin =
            std::fs::read(std::env::var("NV_GSP_BOOT_BIN").expect("NV_GSP_BOOT_BIN")).unwrap();
        let c = BootBinContainer::parse(&bin).unwrap();
        assert_eq!(c.len(), 24);
        for kind in [BooterKind::Load, BooterKind::Unload] {
            for (debug, fuse) in [(false, 0u32), (false, 1), (true, 0), (true, 1)] {
                let mut out = std::vec![0u8; 64 * 1024];
                let info = prepare_booter_ucode(&c, kind, debug, fuse, &mut out).unwrap();
                assert_eq!(info.imem_ns_size, 256);
                assert_eq!(info.ucode_id, 3);
                if let Ok(dir) = std::env::var("NV_GSP_BOOTER_EXPECT_DIR") {
                    let name = std::format!(
                        "{}_{}_fuse{}.bin",
                        kind.archive(),
                        if debug { "dbg" } else { "prod" },
                        fuse
                    );
                    let want = std::fs::read(std::path::Path::new(&dir).join(&name)).unwrap();
                    assert_eq!(&out[..info.size as usize], &want[..], "{name}");
                }
            }
        }
    }
}
