//! Live-ready Turing–Blackwell GSP-RM firmware loader, boot handshake driver,
//! and persistent RPC forwarding bridge (`GspRpcSession`).
//!
//! Pre-GSP architectures (Maxwell, Pascal, Volta) remain on the pre-GSP first-open
//! path in `adapter_start.rs`. Turing (`TU10x`/`TU11x`), Ampere (`GA10x`),
//! Ada (`AD10x`), Hopper (`GH100`), and Blackwell (`GB10x`/`GB20x`) route here via
//! `BootId::from_pmc_boot(pmc_boot_0, pmc_boot_42)`.
//!
//! REA symbols wired from `nv-kernel.o_binary` (580.178.04):
//! - `_nv054965rm` / `_nv054967rm`: `rpc_message_header_v` init
//! - `_nv000343rm` / `_nv000342rm`: `GspMsgQueueSendCommand` / `ReceiveStatusMessage`
//! - `_nv013893rm`: `CONTINUATION_RECORD` (`0x47`) fragmentation & reassembly
//! - `_nv041450rm`: `kgspWaitForRmInitDone` (`GSP_INIT_DONE` `0x1001`, `GSP_RUN_CPU_SEQUENCER` `0x1002`, `GSP_POST_NOCAT_RECORD` `0x1020`)
//! - `_nv054434rm`: `ALLOC_ROOT` (`0x02`)
//! - `_nv054866rm`: `rpcRmApiAlloc` (`GSP_RM_ALLOC` `0x67`)
//! - `_nv054869rm`: `rpcRmApiControl` (`GSP_RM_CONTROL` `0x4c`)
//! - `_nv054889rm`: `rpcRmApiFree` (`FREE` `0x0a`)
//! - `_nv054887rm`: `rpcRmApiDupObject` (`DUP_OBJECT` `0x15`)
//! - `_nv054844rm`: `rpcMapMemoryDma` (`MAP_MEMORY_DMA` `0x0e`)
//! - `_nv054924rm`: `UNLOADING_GUEST_DRIVER` v1 (`0x2f`)
use crate::{
    dma::LinuxDma,
    gpu::{GpuLease, LockedGpuRegisters},
};
use core::{ffi::c_void, mem, ptr, ptr::NonNull};
use nv_rs_abi::NvStatus;
use nv_rs_core::{
    dma::{Backend, Backing, DeviceMapping},
    gpu::{
        chip_arch::{ArchFamily, BootId},
        booter_run::{bootstrap_normal, teardown, BooterError, BootstrapError, BootstrapPlan, UnloadOutcome},
        falcon_prims::{read_ucode_fuse_version, FalconHost, FuseEngine, DEFAULT_TIMEOUT_US},
        fwsec::{
            encode_frts_cmd, patch_interface_data, select_hs_signature_offset, CMD_FRTS,
            FRTS_CMD_BYTES, PFB_PRI_MMU_WPR2_ADDR_HI,
        },
        fwsec_run::{run_fwsec_frts_traced, wpr2_up, FwsecRunError, FwsecTrace},
        gsp_bindata::{
            booter_params, gsp_rm_boot_ucode, prepare_booter_ucode, BootBinContainer, BootFromHs,
            BooterKind,
        },
        gsp_boot::{
            GspFirmwareChipFamily, GspFwWprMeta, GspRadix3Layout, LibosMemoryRegionKind,
            LibosMemoryRegionLoc,
        },
        gsp_image,
        hs_falcon::{launch_ops, GSP as GSP_FALCON},
        nomem,
        gsp_init_args::{
            init_log_buffer, log_regions_for, rmargs_index, write_libos_region, GspArgumentsCached,
            OOM_REPORT_BYTES, OOM_REPORT_ID, RM_STATE_MONITOR_BYTES,
            SharedQueueLayout, GSP_ARGUMENTS_CACHED_BYTES,
        },
        gsp_rpc::{
            NV_PGSP_QUEUE_HEAD_0,
            event, func, ContinuationAssembler, DupObjectPayload, FreePayload, GspAbiVersion,
            GspPostNocatRecord, MapMemoryDmaPayload, RmAllocHeader, RmControlHeader,
            UnloadingGuestDriverPayload, ALLOC_ROOT_PAYLOAD_BYTES, DEFAULT_GSP_ABI,
            DUP_OBJECT_PAYLOAD_BYTES, FREE_PAYLOAD_BYTES, MAP_MEMORY_DMA_PAYLOAD_BYTES,
            MSG_ELEM_HEADER_BYTES, MSG_ELEM_HDR_620_NO_ENC, MSG_PAGE_BYTES, RM_ALLOC_HEADER_BYTES,
            RM_CONTROL_HEADER_BYTES, RPC_HEADER_BYTES, UNLOADING_GUEST_DRIVER_V1_BYTES,
        },
        gsp_gmcapi::{
            encode_system_info, finish_request, parse_message, SystemInfo, GMCAPI_CMD_GSP_INIT,
            GMCAPI_HEADER_BYTES, PCI_CONFIG_MIRROR_BASE, PLATFORM_FLAGS_IS_PRIMARY,
        },
        gsp_msgq::{MsgqError, QueueMem, RxQueue, TxHeader, TxQueue, TX_HEADER_BYTES},
        gsp_nvkv::Nvkv,
        gsp_sequencer::SequencerHost,
        gsp_transport::{self, GspBootConfig, RingIndices, PRIMARY_QUEUE_ID},
        vbios_fwsec::{parse_fwsec_from_rom, BASE_BIOS_MAX_SIZE},
        registers::RegisterIo,
    },
};

const GSP_RING_PAGES: u32 = 4;
const GSP_RING_BYTES: usize = (GSP_RING_PAGES as usize) * MSG_PAGE_BYTES;
const GSP_SCRATCH_BYTES: usize = 2 * MSG_PAGE_BYTES;
/// Maximum payload bytes buffered in the heap-allocated `GspWorkspace` per RPC call.
pub const GSP_MAX_RPC_PAYLOAD: usize = 4 * MSG_PAGE_BYTES;
/// Per-packet RPC chunk cap (`MSG_PAGE_BYTES - MSG_ELEM_HEADER_BYTES = 0xfd0`) so
/// every packet fits in one 4 KiB ring slot and larger payloads exercise `CONTINUATION_RECORD`.
pub const GSP_PACKET_MAX_RPC_BYTES: usize = MSG_PAGE_BYTES - MSG_ELEM_HEADER_BYTES;
const GSP_WPR_META_DMA_BYTES: u64 = 0x1000;
const GSP_DEFAULT_FB_SIZE: u64 = 16u64 << 30;
const GSP_BOOT_POLL_ITERS: u32 = 100_000;
const GSP_RPC_POLL_ITERS: u32 = 100_000;
/// `NV_USABLE_FB_SIZE_IN_MB` (`NV_PGC6_AON_SECURE_SCRATCH_GROUP_42`): the usable FB size in MiB that
/// VBIOS devinit publishes on GA102 and later (`kmemsysReadUsableFbSize_GA102`). The old PFB_CSTATUS
/// (0x100ce0) is not the FB size here: it read 0x209 on the AD106 and put WPR2 at ~520 MiB of a 16 GiB card.
const REG_USABLE_FB_SIZE_MB: u32 = 0x0011_83a4;
const MAX_GSP_SESSIONS: usize = 8;

const NOTE_GSP_STAGE: u32 = 0x4753_0001;
const NOTE_GSP_FAMILY: u32 = 0x4753_0002;
const NOTE_GSP_FW_STATUS: u32 = 0x4753_0003;
const NOTE_GSP_SEQ_CMDS: u32 = 0x4753_0004;
const NOTE_GSP_UNLOAD: u32 = 0x4753_0005;
/// Boot memory prepared: `(radix3 data chunks << 16) | radix3 page-table bytes / 4096`.
const NOTE_GSP_BOOTMEM: u32 = 0x4753_0006;
/// `ucodes_*.bin` bindata radix3: `(chunks << 16) | pt_pages`, or `0x8000_0000 | errno`.
const NOTE_GSP_BINDATA: u32 = 0x4753_0007;
/// FWSEC prepared (never executed here): number of planned falcon operations, or
/// `0x8000_0000 | errno`.
const NOTE_GSP_FWSEC: u32 = 0x4753_0008;
/// Stage A (`fwsec_stage=1`) results; see [`run_stage_a`].
const NOTE_GSP_STAGEA_FWSEC: u32 = 0x4753_000a;
const NOTE_GSP_STAGEA_WPR2_UP: u32 = 0x4753_000b;
const NOTE_GSP_STAGEA_TEARDOWN: u32 = 0x4753_000c;
const NOTE_GSP_STAGEA_WPR2_DOWN: u32 = 0x4753_000d;
/// Where FWSEC got to: `(phase << 24) | ops_done` (phases in `FwsecTrace`).
/// Usable FB size in MiB as read from `NV_USABLE_FB_SIZE_IN_MB`.
const NOTE_GSP_FBSIZE: u32 = 0x4753_0040;
/// Stage B observation of the running GSP-RM (read-only DMA reads): 50 = non-zero dwords in the
/// first 256 bytes of LOGINIT, 51..58 = LOGINIT dwords 0..7 at the end, 60..67 = the first 8 dwords
/// of the command queue, 68..6f = the first 8 dwords of the status queue (the `msgq` TX headers).
const NOTE_GSP_OBS_LOG_NZ: u32 = 0x4753_0050;
const NOTE_GSP_OBS_LOG: u32 = 0x4753_0051;
const NOTE_GSP_OBS_CMDQ: u32 = 0x4753_0060;
const NOTE_GSP_OBS_STATQ: u32 = 0x4753_0068;
/// `msgqRxLink` check of the status-queue header: 0 = valid, else the reference's negative code.
/// Per log buffer (LOGINIT, LOGINTR, LOGRM, LOGMNOC, LOGDBG, LOGROOT, LOGRMON, LOGKRNL): non-zero dwords in the first 256 bytes.
const NOTE_GSP_OBS_ALLLOGS: u32 = 0x4753_0080;
const NOTE_GSP_OBS_STATQ_LINK: u32 = 0x4753_0070;
/// Stage C handshake (`fwsec_stage=4`): 90 status-queue link (0 = linked, else the `msgqRxLink` code, or
/// `0x7fffffff` on timeout), 91 request send result (0 ok), 92 response `(tries << 16) | command` or
/// `0xffffffff` (none), 93 response status, 94 response data size, 95..98 first four response dwords.
const NOTE_GSP_HS_LINK: u32 = 0x4753_0090;
/// Ada scrubber handoff register `NV_PGC6_BSI_SECURE_SCRATCH_15` (0x1180fc) before the boot; bits 31:29 >= 3 = done.
/// `WPR2_ADDR_LO` after the boot attempt: it should have dropped from the FRTS region to the full GSP WPR start (0x03f3f000 for stock).
const NOTE_GSP_WPR2_LO: u32 = 0x4753_0042;
/// Value written to `NV_PFB_NISO_FLUSH_SYSMEM_ADDR` (flush buffer address >> 8).
const NOTE_GSP_FLUSH_ADDR: u32 = 0x4753_0043;
const NOTE_GSP_SCRUBBER: u32 = 0x4753_0041;
/// GSP mailbox0/1 sampled every 100 ms for 3 s after the start: `(changes << 16) | tries`, then the last mailbox0 and 1.
const NOTE_GSP_MBOX_SAMPLE: u32 = 0x4753_00a0;
/// CrashCat channel (the stock driver polls `FALCON_DEBUGINFO` = falcon+0x94 while linking the status queue and reads
/// the crash-report buffer passed in the WPR meta): a3 = last DEBUGINFO, a4 = `(distinct values << 16) | non-zero
/// dwords in the first 256 bytes of the crash-report buffer`, a5..ac = its first eight dwords.
const NOTE_GSP_CRASHCAT: u32 = 0x4753_00a3;
const NOTE_GSP_STAGEA_TRACE: u32 = 0x4753_0016;
/// Stage B: `bootstrap_normal` result (ffffffff = about to run; 0 ok; `0x1000_0000|fwsec code`,
/// `0x2000_0000|status` falcon, `0x3000_0000|booter code`, `0x4000_0000` RISC-V not ready).
const NOTE_GSP_STAGEB_BOOT: u32 = 0x4753_0030;
/// Stage B state after the boot attempt: 31 GSP mailbox0, 32 GSP mailbox1, 33 SEC2 mailbox0,
/// 34 SEC2 mailbox1, 35 GSP RISC-V CPUCTL (falcon2 block), 36 GSP FALCON_OS, 37 WPR2_HI,
/// 38 RISC-V PRIV_ERR_STAT, 39 RISC-V TRACE_WTIDX, 3a falcon CPUCTL.
const NOTE_GSP_STAGEB_STATE: u32 = 0x4753_0031;
/// Falcon state at a FWSEC failure (read-only): DMATRFCMD, IRQSTAT, FBIF_CTL, TRANSCFG(0), DMACTL,
/// CPUCTL, HWCFG2, and DMATRFCMD again after 20 ms.
const NOTE_DIAG_BASE: u32 = 0x4753_0017;
/// Boot ucode container: `(bootloader bytes)` or `0x8000_0000 | errno`.
const NOTE_GSP_BOOTBIN: u32 = 0x4753_000e;
/// Booter Load/Unload prepared: 1, or `0x8000_0000 | errno`.
const NOTE_GSP_BOOTERS: u32 = 0x4753_000f;
/// `fwsec_stage=2` read-only probe of the stage-A preconditions: GSP CPUCTL, GFW PLM, GFW_BOOT,
/// WPR2 HI/LO, and the GSP / SEC2 fuse versions of FWSEC (id 9) and Booter (id 3).
const NOTE_PROBE_GSP_CPUCTL: u32 = 0x4753_0010;
const NOTE_PROBE_GFW_PLM: u32 = 0x4753_0011;
const NOTE_PROBE_GFW_BOOT: u32 = 0x4753_0012;
const NOTE_PROBE_WPR2_HI: u32 = 0x4753_0013;
const NOTE_PROBE_WPR2_LO: u32 = 0x4753_0014;
const NOTE_PROBE_FUSES: u32 = 0x4753_0015;
/// `NV_PROM_DATA`: the VBIOS window in BAR0.
const PROM_DATA: u32 = 0x0030_0000;

static mut GSP_ABI: GspAbiVersion = DEFAULT_GSP_ABI;

/// Sets the active GSP-RM wire protocol ABI (`620` -> `R620` MCTP+NVDM, `580` -> `R580` legacy).
pub fn set_gsp_abi(abi: GspAbiVersion) {
    unsafe {
        *ptr::addr_of_mut!(GSP_ABI) = abi;
    }
}

/// Returns the active GSP-RM wire protocol ABI (default: `GspAbiVersion::R620` = `620.70.06`).
pub fn gsp_abi() -> GspAbiVersion {
    unsafe { *ptr::addr_of!(GSP_ABI) }
}

extern "C" {
    fn nv_rs_firmware_request(
        pci: *mut c_void,
        name: *const u8,
        data: *mut *const u8,
        size: *mut usize,
        handle: *mut *mut c_void,
    ) -> i32;
    fn nv_rs_firmware_release(handle: *mut c_void);
    fn nv_rs_clock_store_alloc(bytes: usize) -> *mut c_void;
    fn nv_rs_clock_store_free(pointer: *mut c_void) -> i32;
    fn nv_rs_bringup_note(pci: *mut c_void, code: u32, value: u32);
    fn nv_rs_os_busy_us(microseconds: u32);
    fn nv_rs_pci_gpu_id(pci: *mut c_void) -> u32;
    fn nv_rs_clock_system_time(seconds: *mut u32, microseconds: *mut u32);
    fn nv_rs_pci_bar0_info(pci: *mut c_void, mapped: *mut u64, physical: *mut u64, bytes: *mut u64) -> i32;
    fn nv_rs_pci_read32(pci: *mut c_void, offset: u64, value: *mut u32) -> i32;
    fn nv_rs_pci_write32(pci: *mut c_void, offset: u64, value: u32) -> i32;
    fn nv_rs_unlock_ada_tensor() -> bool;
    fn nv_rs_fwsec_stage() -> u32;
    fn nv_rs_pci_bus_master(pci: *mut c_void, enabled: bool) -> i32;
    fn nv_rs_ada_tensor_unlock_log(gpu_id: u32, status: u8, plm: u32, ss0: u32, ss1: u32);
    fn nv_rs_dyn_bar1_p2p() -> bool;
    fn nv_rs_unpriv_profiling() -> bool;
    fn nv_rs_disable_ecc() -> bool;
}

#[inline]
fn zero_bytes_novec(dst: &mut [u8]) {
    let mut i = 0usize;
    while i < dst.len() {
        dst[i] = core::hint::black_box(0);
        i += 1;
    }
}

#[inline]
fn copy_bytes_novec(dst: &mut [u8], src: &[u8]) {
    let n = dst.len().min(src.len());
    let mut i = 0usize;
    while i < n {
        dst[i] = core::hint::black_box(src[i]);
        i += 1;
    }
}

#[inline]
fn rd_u32_le(buf: &[u8], off: usize) -> u32 {
    u32::from_le_bytes([buf[off], buf[off + 1], buf[off + 2], buf[off + 3]])
}

#[inline]
fn rd_u64_le(buf: &[u8], off: usize) -> u64 {
    u64::from_le_bytes([
        buf[off],
        buf[off + 1],
        buf[off + 2],
        buf[off + 3],
        buf[off + 4],
        buf[off + 5],
        buf[off + 6],
        buf[off + 7],
    ])
}

#[inline]
fn wr_u32_le(buf: &mut [u8], off: usize, val: u32) {
    let b = val.to_le_bytes();
    buf[off] = b[0];
    buf[off + 1] = b[1];
    buf[off + 2] = b[2];
    buf[off + 3] = b[3];
}

#[inline]
fn wr_u64_le(buf: &mut [u8], off: usize, val: u64) {
    let b = val.to_le_bytes();
    let mut i = 0usize;
    while i < 8 {
        buf[off + i] = b[i];
        i += 1;
    }
}

struct LoadedGspFirmware {
    handle: NonNull<c_void>,
    data: NonNull<u8>,
    size: usize,
}

impl LoadedGspFirmware {
    unsafe fn request(pci: *mut c_void, family: GspFirmwareChipFamily) -> Result<Self, i32> {
        let name = gsp_image::firmware_filename_cstr_for_abi(family, gsp_abi()).ok_or(-95)?;
        Self::request_named(pci, name)
    }

    /// The locally generated boot-ucode container (`tools/extract_gsp_bindata.py`), if this family
    /// has one for the active ABI.
    unsafe fn request_boot_bin(
        pci: *mut c_void,
        family: GspFirmwareChipFamily,
    ) -> Result<Option<Self>, i32> {
        match gsp_image::boot_bin_filename_cstr_for_abi(family, gsp_abi()) {
            Some(name) => Self::request_named(pci, name).map(Some),
            None => Ok(None),
        }
    }

    /// `ucodes_*.bin`: only the 620 ABI has one (`Ok(None)` otherwise).
    unsafe fn request_ucodes(
        pci: *mut c_void,
        family: GspFirmwareChipFamily,
    ) -> Result<Option<Self>, i32> {
        match gsp_image::ucodes_filename_cstr_for_abi(family, gsp_abi()) {
            Some(name) => Self::request_named(pci, name).map(Some),
            None => Ok(None),
        }
    }

    unsafe fn request_named(pci: *mut c_void, name: &'static [u8]) -> Result<Self, i32> {
        let mut data = ptr::null();
        let mut size = 0usize;
        let mut handle = ptr::null_mut();
        let err = nv_rs_firmware_request(pci, name.as_ptr(), &mut data, &mut size, &mut handle);
        if err != 0 {
            return Err(err);
        }
        let (Some(handle), Some(data)) = (NonNull::new(handle), NonNull::new(data.cast_mut()))
        else {
            if !handle.is_null() {
                nv_rs_firmware_release(handle);
            }
            return Err(-5);
        };
        Ok(Self { handle, data, size })
    }

    fn bytes(&self) -> &[u8] {
        unsafe { core::slice::from_raw_parts(self.data.as_ptr(), self.size) }
    }
}

impl Drop for LoadedGspFirmware {
    fn drop(&mut self) {
        unsafe { nv_rs_firmware_release(self.handle.as_ptr()) };
    }
}

/// Heap-allocated workspace keeping kernel stack frames well below 1,024 bytes.
pub(crate) struct GspWorkspace {
    wpr_meta: GspFwWprMeta,
    wpr_bytes: [u8; 256],
    cmdq: [u8; GSP_RING_BYTES],
    msgq: [u8; GSP_RING_BYTES],
    scratch: [u8; GSP_SCRATCH_BYTES],
    tx_payload: [u8; GSP_MAX_RPC_PAYLOAD],
    rx_payload: [u8; GSP_MAX_RPC_PAYLOAD],
}

struct HeapWorkspace(NonNull<GspWorkspace>);

impl HeapWorkspace {
    fn allocate() -> Result<Self, i32> {
        let raw = unsafe { nv_rs_clock_store_alloc(mem::size_of::<GspWorkspace>()) }
            .cast::<GspWorkspace>();
        NonNull::new(raw).map(Self).ok_or(-12)
    }

    fn as_mut(&mut self) -> &mut GspWorkspace {
        unsafe { self.0.as_mut() }
    }

    fn into_raw(self) -> *mut GspWorkspace {
        let ptr = self.0.as_ptr();
        mem::forget(self);
        ptr
    }
}

impl Drop for HeapWorkspace {
    fn drop(&mut self) {
        let _ = unsafe { nv_rs_clock_store_free(self.0.as_ptr().cast()) };
    }
}

struct DmaBuffer {
    backing: Backing,
    mapping: DeviceMapping,
}

impl DmaBuffer {
    fn allocate(dma: &mut LinuxDma, bytes: u64) -> Result<Self, i32> {
        let backing = dma.allocate(bytes, 0x1000).map_err(|e| e.0)?;
        let mapping = match dma.map(&backing) {
            Ok(m) => m,
            Err(e) => {
                let _ = dma.release(&backing);
                return Err(e.0);
            }
        };
        Ok(Self { backing, mapping })
    }

    fn release(self, dma: &mut LinuxDma) {
        let _ = dma.unmap(&self.backing, &self.mapping);
        let _ = dma.release(&self.backing);
    }
}

// ---------------------------------------------------------------------------------------------
// Boot memory: everything the GSP is pointed at before it starts (open-gpu-kernel-modules
// 620.73.04 `kgspCreateRadix3`, `GspMsgQueuesInit`, `kgspPopulateGspRmInitArgs`,
// `kgspSetupLibosInitArgs`, `_kgspCreateSignatureMemdesc`).
// ---------------------------------------------------------------------------------------------

const BM_QUEUE: usize = 0;
const BM_ARGS: usize = 1;
const BM_LIBOS_ARGS: usize = 2;
const BM_RADIX_PT: usize = 3;
const BM_SIGNATURE: usize = 4;
const BM_CRASH: usize = 5;
const BM_BOOTLOADER: usize = 6;
const BM_LOGS: usize = 7;
const BM_MAX_LOGS: usize = 8;
const BM_BINDATA_PT: usize = BM_LOGS + BM_MAX_LOGS;
const BM_FWSEC: usize = BM_BINDATA_PT + 1;
const BM_BOOTER_LOAD: usize = BM_FWSEC + 1;
const BM_BOOTER_UNLOAD: usize = BM_BOOTER_LOAD + 1;
/// The FB flush sysmem buffer (`pKernelMemorySystem->sysmemFlushBuffer`): one zeroed page whose address goes to
/// `NV_PFB_NISO_FLUSH_SYSMEM_ADDR`. GSP-RM asserts it is non-zero (`kmemsysAssertSysmemFlushBufferValid`).
const BM_FLUSH: usize = BM_BOOTER_UNLOAD + 1;
/// `kgspAllocRmStateMonitorBuffer` (4 KiB, reported in `GSP_ARGUMENTS_CACHED`) and the 16 KiB OOM report buffer
/// (a `OOMRPT` LibOS init argument after `RMARGS`); both always allocated by `kgspInitRm` / `kgspAllocBootArgsCommon`.
const BM_RMSTATE: usize = BM_FLUSH + 1;
const BM_OOM: usize = BM_RMSTATE + 1;
const BM_CHUNKS: usize = BM_OOM + 1;
/// The image is split into 2 MiB coherent allocations (page-table entries map each 4 KiB page),
/// so no single allocation exceeds the kernel's maximum order. 48 chunks cover 96 MiB in total for
/// the GSP-RM image and the `ucodes_*.bin` image (9 + 27 chunks for 620.73.04 Ada).
const BM_MAX_CHUNKS: usize = 48;
const BM_COUNT: usize = BM_CHUNKS + BM_MAX_CHUNKS;
const RADIX_PAGES_PER_CHUNK: u64 = 512;
const RADIX_CHUNK_BYTES: u64 = RADIX_PAGES_PER_CHUNK * 0x1000;
const CRASH_REPORT_BYTES: u64 = 0x1000;

/// Whether the reference allocates a CrashCat sysmem queue for this chip family (`kgspGetCrashcatSysmemBufferSize_3eaa85`
/// = 4096 for GB20x/GR10x; `_b2b553` = 0 for all others, including Ada).
const fn crashcat_queue(family: GspFirmwareChipFamily) -> bool {
    matches!(family, GspFirmwareChipFamily::Gb20x | GspFirmwareChipFamily::Gb20y)
}
/// TODO(step 3): the GSP bootloader/Booter ucode from `ucodes_*.bin` is not loaded yet; this
/// zeroed buffer only keeps `GspFwWprMeta` pointing at memory that is not aliased to a queue.
const BOOTLOADER_PLACEHOLDER_BYTES: u64 = 0x1_0000;
static ZERO_PAGE: [u8; 0x1000] = [0; 0x1000];

/// Plain-old-data (all-zero means unused) so a zeroed heap block is a valid empty table.
#[derive(Clone, Copy)]
struct BootBuf {
    used: bool,
    backing: Backing,
    mapping: DeviceMapping,
}

struct BootMem {
    bufs: [BootBuf; BM_COUNT],
    /// FWSEC and Booter geometries prepared for launch (plain numbers; zeroed = not prepared).
    fwsec: BootFromHs,
    fwsec_pa: u64,
    booter_load: BootFromHs,
    booter_load_pa: u64,
    booter_unload: BootFromHs,
    booter_unload_pa: u64,
    /// Addresses and sizes handed to the boot config (zeroed until prepared).
    addrs: BootAddrs,
}

impl BootMem {
    fn alloc_at(&mut self, dma: &mut LinuxDma, idx: usize, bytes: u64) -> Result<u64, i32> {
        let b = DmaBuffer::allocate(dma, bytes)?;
        let address = b.mapping.address;
        self.bufs[idx] = BootBuf {
            used: true,
            backing: b.backing,
            mapping: b.mapping,
        };
        Ok(address)
    }

    fn addr(&self, idx: usize) -> u64 {
        self.bufs[idx].mapping.address
    }

    /// # Safety
    /// The GSP is not running, so nothing else reads or writes the buffer.
    unsafe fn write(
        &self,
        dma: &mut LinuxDma,
        idx: usize,
        offset: u64,
        data: &[u8],
    ) -> Result<(), i32> {
        if !self.bufs[idx].used {
            return Err(-22);
        }
        dma.write_backing(&self.bufs[idx].backing, offset, data)
            .map_err(|e| e.0)
    }

    fn flush_all(&self, dma: &mut LinuxDma) {
        for b in self.bufs.iter().filter(|b| b.used) {
            let _ = dma.flush_backing(&b.backing);
        }
    }

    #[inline(never)]
    fn release_all(&mut self, dma: &mut LinuxDma) {
        for b in self.bufs.iter_mut() {
            if b.used {
                DmaBuffer {
                    backing: b.backing,
                    mapping: b.mapping,
                }
                .release(dma);
                b.used = false;
            }
        }
    }
}

/// Heap block holding a [`BootMem`] (too large for the 1 KiB kernel stack budget).
struct BootMemBox(NonNull<BootMem>);

impl BootMemBox {
    fn new() -> Result<Self, i32> {
        let raw = unsafe { nv_rs_clock_store_alloc(mem::size_of::<BootMem>()) }.cast::<BootMem>();
        NonNull::new(raw).map(Self).ok_or(-12)
    }
    fn get(&mut self) -> &mut BootMem {
        unsafe { self.0.as_mut() }
    }
}

impl Drop for BootMemBox {
    fn drop(&mut self) {
        let _ = unsafe { nv_rs_clock_store_free(self.0.as_ptr().cast()) };
    }
}

/// Zeroed scratch heap block.
struct HeapBytes {
    ptr: NonNull<u8>,
    len: usize,
}

impl HeapBytes {
    fn new(len: usize) -> Result<Self, i32> {
        let raw = unsafe { nv_rs_clock_store_alloc(len) }.cast::<u8>();
        NonNull::new(raw).map(|ptr| Self { ptr, len }).ok_or(-12)
    }
    fn as_mut_slice(&mut self) -> &mut [u8] {
        unsafe { core::slice::from_raw_parts_mut(self.ptr.as_ptr(), self.len) }
    }
}

impl Drop for HeapBytes {
    fn drop(&mut self) {
        let _ = unsafe { nv_rs_clock_store_free(self.ptr.as_ptr().cast()) };
    }
}

#[derive(Clone, Copy)]
struct BootAddrs {
    flush_buffer: u64,
    radix3_root: u64,
    signature: u64,
    libos_args: u64,
    crash_report: u64,
    bootloader: u64,
    radix3_chunks: u32,
    radix3_pt_pages: u32,
    bindata_chunks: u32,
    bindata_pt_pages: u32,
    /// From the GSP-RM boot ucode descriptor (placeholders when there is no container).
    bootloader_size: u32,
    bootloader_code_offset: u32,
    bootloader_data_offset: u32,
    bootloader_manifest_offset: u32,
    app_version: u32,
}

/// Locates the GSP-RM image and the chip's signature inside the firmware container and returns
/// `(image_offset, image_len, signature_offset, signature_len)` relative to `fw_bytes`.
#[inline(never)]
fn locate_image_and_signature(
    fw_bytes: &[u8],
    boot_id: BootId,
) -> Result<(usize, usize, usize, usize), i32> {
    let profile = boot_id.profile().ok_or(-95)?;
    let fw = gsp_image::GspFirmware::parse(fw_bytes).map_err(|_| -22)?;
    let image = fw.fwimage().ok_or(-22)?;
    let sig = fw.signature_for(&profile, false).ok_or(-22)?;
    let base = fw_bytes.as_ptr() as usize;
    Ok((
        (image.as_ptr() as usize) - base,
        image.len(),
        (sig.as_ptr() as usize) - base,
        sig.len(),
    ))
}

/// `kgspCreateRadix3` for the GSP-RM image: tables in one allocation, image in 2 MiB chunks.
/// Returns `(root bus address, chunk count, page-table pages)`.
///
/// # Safety
/// The GSP is not running.
#[inline(never)]
unsafe fn build_radix3_memory(
    dma: &mut LinuxDma,
    bm: &mut BootMem,
    image: &[u8],
    pt_idx: usize,
    first_chunk: usize,
) -> Result<(u64, u32, u32), i32> {
    let layout = GspRadix3Layout::compute(image.len() as u64).ok_or(-22)?;
    let n_chunks = layout.num_pages.div_ceil(RADIX_PAGES_PER_CHUNK);
    if first_chunk as u64 + n_chunks > BM_MAX_CHUNKS as u64 {
        return Err(-27);
    }
    let pt_pages = layout.pt_bytes / 0x1000;
    let root = bm.alloc_at(dma, pt_idx, layout.pt_bytes)?;
    let mut c = 0u64;
    while c < n_chunks {
        let pages = (layout.num_pages - c * RADIX_PAGES_PER_CHUNK).min(RADIX_PAGES_PER_CHUNK);
        let idx = BM_CHUNKS + first_chunk + c as usize;
        bm.alloc_at(dma, idx, pages * 0x1000)?;
        let start = (c * RADIX_CHUNK_BYTES) as usize;
        let end = (start + (pages * 0x1000) as usize).min(image.len());
        bm.write(dma, idx, 0, &image[start..end])?;
        let tail = (pages * 0x1000) as usize - (end - start);
        if tail != 0 {
            bm.write(dma, idx, (end - start) as u64, &ZERO_PAGE[..tail])?;
        }
        c += 1;
    }
    let mut tables = HeapBytes::new(layout.pt_bytes as usize)?;
    {
        let bufs = &bm.bufs;
        layout.build_tables(tables.as_mut_slice(), |n| {
            if n < pt_pages {
                Some(root + n * 0x1000)
            } else {
                let d = n - pt_pages;
                let chunk = (d / RADIX_PAGES_PER_CHUNK) as usize;
                if chunk >= n_chunks as usize {
                    return None;
                }
                Some(
                    bufs[BM_CHUNKS + first_chunk + chunk].mapping.address
                        + (d % RADIX_PAGES_PER_CHUNK) * 0x1000,
                )
            }
        })
        .map_err(|e| e.0 as i32)?;
    }
    bm.write(dma, pt_idx, 0, tables.as_mut_slice())?;
    Ok((root, n_chunks as u32, pt_pages as u32))
}

/// Shared RPC queue memory, `GSP_ARGUMENTS_CACHED`, log buffers and LibOS init arguments.
/// Returns the bus address of the LibOS init-argument array.
///
/// # Safety
/// The GSP is not running.
#[inline(never)]
unsafe fn build_queue_args_and_logs(
    dma: &mut LinuxDma,
    ws: &mut GspWorkspace,
    bm: &mut BootMem,
    family: GspFirmwareChipFamily,
    bindata: (u64, u64),
) -> Result<u64, i32> {
    let layout = SharedQueueLayout::default_silicon(false);
    let pt_len = layout.page_table_bytes as usize;
    if pt_len > ws.tx_payload.len() {
        return Err(-22);
    }
    let queue = bm.alloc_at(dma, BM_QUEUE, layout.total_bytes())?;
    let shared_pa = layout
        .build_page_table(&mut ws.tx_payload[..pt_len], |i| Some(queue + i * 0x1000))
        .ok_or(-22)?;
    bm.write(dma, BM_QUEUE, 0, &ws.tx_payload[..pt_len])?;

    // `msgqTxCreate` for the command queue: the CPU is its sender and writes the header before the
    // GSP boots (the status queue header is written by the GSP).
    let cmd_hdr = TxHeader::create(
        layout.command_queue_bytes as u32,
        0x1000, // queueElementSizeMin = RM_PAGE_SIZE
        2,      // queueHeaderAlign
        12,     // queueElementAlign = RM_PAGE_SHIFT
    )
    .map_err(|_| -22)?;
    {
        let raw = <&mut [u8; TX_HEADER_BYTES]>::try_from(&mut ws.scratch[..TX_HEADER_BYTES])
            .map_err(|_| -22)?;
        cmd_hdr.write_le(raw);
    }
    bm.write(
        dma,
        BM_QUEUE,
        layout.command_queue_offset(),
        &ws.scratch[..TX_HEADER_BYTES],
    )?;

    let args_pa = bm.alloc_at(dma, BM_ARGS, 0x1000)?;
    let rmstate_pa = bm.alloc_at(dma, BM_RMSTATE, RM_STATE_MONITOR_BYTES)?;
    bm.write(dma, BM_RMSTATE, 0, &ZERO_PAGE)?;
    let oom_pa = bm.alloc_at(dma, BM_OOM, OOM_REPORT_BYTES)?;
    let mut z = 0u64;
    while z < OOM_REPORT_BYTES {
        bm.write(dma, BM_OOM, z, &ZERO_PAGE)?;
        z += 0x1000;
    }
    let mut args = GspArgumentsCached::normal_boot(layout.init_arguments(shared_pa), 0);
    args.rm_state_monitor_pa = rmstate_pa;
    args.rm_state_monitor_size = RM_STATE_MONITOR_BYTES;
    args.bindata_radix3 = bindata.0;
    args.bindata_size = bindata.1;
    {
        let raw = <&mut [u8; GSP_ARGUMENTS_CACHED_BYTES]>::try_from(
            &mut ws.scratch[..GSP_ARGUMENTS_CACHED_BYTES],
        )
        .map_err(|_| -22)?;
        args.write_le(raw);
    }
    bm.write(dma, BM_ARGS, 0, &ws.scratch[..GSP_ARGUMENTS_CACHED_BYTES])?;

    // Log buffers; each entry of the LibOS init-argument array is written straight into the
    // (zeroed) page-sized staging area as its buffer is allocated.
    let regions = log_regions_for(family);
    if regions.len() > BM_MAX_LOGS {
        return Err(-22);
    }
    nomem::zero(&mut ws.tx_payload[..0x1000]);
    let mut i = 0;
    while i < regions.len() {
        let pa = bm.alloc_at(dma, BM_LOGS + i, regions[i].bytes as u64)?;
        nomem::zero(&mut ws.rx_payload[..16]);
        init_log_buffer(&mut ws.rx_payload[..16], pa);
        bm.write(dma, BM_LOGS + i, 0, &ws.rx_payload[..16])?;
        write_libos_region(
            &mut ws.tx_payload[i * 32..],
            regions[i].id,
            pa,
            regions[i].bytes as u64,
            LibosMemoryRegionKind::Contiguous,
            LibosMemoryRegionLoc::Sysmem,
        );
        i += 1;
    }
    write_libos_region(
        &mut ws.tx_payload[rmargs_index(family) * 32..],
        b"RMARGS",
        args_pa,
        GSP_ARGUMENTS_CACHED_BYTES as u64,
        LibosMemoryRegionKind::Contiguous,
        LibosMemoryRegionLoc::Sysmem,
    );
    // `GSP_OOM_REPORT_INIT_ARG_ID` right after `RMARGS`.
    write_libos_region(
        &mut ws.tx_payload[(rmargs_index(family) + 1) * 32..],
        OOM_REPORT_ID,
        oom_pa,
        OOM_REPORT_BYTES,
        LibosMemoryRegionKind::Contiguous,
        LibosMemoryRegionLoc::Sysmem,
    );
    let libos_pa = bm.alloc_at(dma, BM_LIBOS_ARGS, 0x1000)?;
    bm.write(
        dma,
        BM_LIBOS_ARGS,
        0,
        &ws.tx_payload[..(rmargs_index(family) + 2) * 32],
    )?;
    Ok(libos_pa)
}

/// Builds all memory the GSP boot refers to. On error the caller releases `bm` with
/// [`BootMem::release_all`].
///
/// # Safety
/// The GSP is not running.
#[inline(never)]
unsafe fn prepare_boot_memory(
    dma: &mut LinuxDma,
    ws: &mut GspWorkspace,
    bm: &mut BootMem,
    fw_bytes: &[u8],
    ucodes: Option<&[u8]>,
    boot_bin: Option<&[u8]>,
    boot_id: BootId,
    family: GspFirmwareChipFamily,
) -> Result<(), i32> {
    let (img_off, img_len, sig_off, sig_len) = locate_image_and_signature(fw_bytes, boot_id)?;
    let (radix3_root, radix3_chunks, radix3_pt_pages) = build_radix3_memory(
        dma,
        bm,
        &fw_bytes[img_off..img_off + img_len],
        BM_RADIX_PT,
        0,
    )?;
    // `ucodes_*.bin` (620 branch): a second radix3 over the whole file, reported to the GSP in
    // `bindataArgs` (`kgspCreateRadix3(pUcodesBin)`); the kernel does not parse it.
    let mut bindata = (0u64, 0u64);
    let mut bindata_chunks = 0u32;
    let mut bindata_pt_pages = 0u32;
    if let Some(u) = ucodes {
        let (root, chunks, pt_pages) =
            build_radix3_memory(dma, bm, u, BM_BINDATA_PT, radix3_chunks as usize)?;
        bindata = (root, u.len() as u64);
        bindata_chunks = chunks;
        bindata_pt_pages = pt_pages;
    }

    let signature = bm.alloc_at(dma, BM_SIGNATURE, (sig_len as u64).div_ceil(0x1000) * 0x1000)?;
    bm.write(dma, BM_SIGNATURE, 0, &fw_bytes[sig_off..sig_off + sig_len])?;
    let crash_report = bm.alloc_at(dma, BM_CRASH, CRASH_REPORT_BYTES)?;
    // The GSP-RM boot ucode (`pGspRmBootUcodeImage`) when the container is available; otherwise the
    // zeroed placeholder, which cannot boot.
    let mut bl = (BOOTLOADER_PLACEHOLDER_BYTES as u32, 0u32, 0u32, 0u32, 0u32);
    let bootloader = match boot_bin {
        Some(bin) => {
            let c = BootBinContainer::parse(bin).map_err(status_errno)?;
            let (image, d) = gsp_rm_boot_ucode(&c, false).map_err(status_errno)?;
            let pa = bm.alloc_at(dma, BM_BOOTLOADER, (image.len() as u64).div_ceil(0x1000) * 0x1000)?;
            bm.write(dma, BM_BOOTLOADER, 0, image)?;
            bl = (
                image.len() as u32,
                d.monitor_code_offset,
                d.monitor_data_offset,
                d.manifest_offset,
                d.app_version,
            );
            pa
        }
        None => bm.alloc_at(dma, BM_BOOTLOADER, BOOTLOADER_PLACEHOLDER_BYTES)?,
    };
    let libos_args = build_queue_args_and_logs(dma, ws, bm, family, bindata)?;
    bm.flush_all(dma);
    let flush_buffer = bm.alloc_at(dma, BM_FLUSH, 0x1000)?;
    bm.write(dma, BM_FLUSH, 0, &ZERO_PAGE)?;
    bm.flush_all(dma);
    bm.addrs = BootAddrs {
        flush_buffer,
        radix3_root,
        signature,
        libos_args,
        crash_report,
        bootloader,
        radix3_chunks,
        radix3_pt_pages,
        bindata_chunks,
        bindata_pt_pages,
        bootloader_size: bl.0,
        bootloader_code_offset: bl.1,
        bootloader_data_offset: bl.2,
        bootloader_manifest_offset: bl.3,
        app_version: bl.4,
    };
    Ok(())
}

/// Reads the VBIOS from the PROM window, finds FWSEC, patches the FRTS command and the signature for
/// this part's fuse version into a copy of the ucode, and stores it in DMA memory. The launch plan
/// is generated (and counted) but not run.
///
/// # Safety
/// `host` must hold the GPU register lock; the GSP is not running.
#[inline(never)]
unsafe fn prepare_fwsec(
    host: &mut KernelSequencerHost<'_>,
    dma: &mut LinuxDma,
    bm: &mut BootMem,
    frts_offset: u64,
) -> Result<u32, i32> {
    // `kvbiosPrepareFwsecCmd`: an FRTS command needs a non-zero offset.
    if frts_offset == 0 {
        return Err(-22);
    }
    // 1. The whole PROM window (the reference reads only up to `biosSize`; these are plain reads).
    let mut rom = HeapBytes::new(BASE_BIOS_MAX_SIZE as usize)?;
    {
        let buf = rom.as_mut_slice();
        let mut i = 0usize;
        while i < buf.len() {
            let w = host.read32(PROM_DATA + i as u32).map_err(status_errno)?;
            buf[i..i + 4].copy_from_slice(&w.to_le_bytes());
            i += 4;
        }
    }
    // 2. FWSEC (production variant) from the ROM.
    let (_chain, uc) = parse_fwsec_from_rom(rom.as_mut_slice(), false).map_err(status_errno)?;
    // 3. Signature for this part's fuse version.
    let fuse = read_ucode_fuse_version(host, FuseEngine::Gsp, uc.ucode_id).map_err(status_errno)?;
    let sig_off = select_hs_signature_offset(
        fuse,
        uc.vbios_sig_versions,
        uc.sig_size,
        uc.signatures_total_size,
    )
    .map_err(status_errno)?;
    // 4. Patched copy of the ucode image.
    let mut img = HeapBytes::new(uc.size as usize)?;
    {
        let r = rom.as_mut_slice();
        let image = &r[uc.image_offset as usize..(uc.image_offset + uc.size) as usize];
        nomem::copy(img.as_mut_slice(), image);
        let data = uc.data_offset as usize;
        let mut cmd = [0u8; FRTS_CMD_BYTES];
        encode_frts_cmd(frts_offset, &mut cmd);
        // `pUcode->dmemSize` is the mapped-data size the reference passes.
        let dmem = &mut img.as_mut_slice()[data..data + uc.dmem_size as usize];
        patch_interface_data(dmem, CMD_FRTS, &cmd, uc.interface_offset).map_err(status_errno)?;
        let sig_src = (uc.signatures_offset + sig_off) as usize;
        let sig_dst = data + uc.hs_sig_dmem_addr as usize;
        nomem::copy(
            &mut img.as_mut_slice()[sig_dst..sig_dst + uc.sig_size as usize],
            &r[sig_src..sig_src + uc.sig_size as usize],
        );
    }
    // 5. Into DMA memory (the GSP falcon would read it from here).
    let image_pa = bm.alloc_at(dma, BM_FWSEC, uc.size as u64)?;
    bm.write(dma, BM_FWSEC, 0, img.as_mut_slice())?;
    // 6. The launch plan, counted only.
    let mut op_count = 0u32;
    launch_ops(&uc.boot_from_hs(), &GSP_FALCON, image_pa, None, None, &mut |_| {
        op_count += 1
    })
    .map_err(status_errno)?;
    bm.fwsec = uc.boot_from_hs();
    bm.fwsec_pa = image_pa;
    Ok(op_count)
}

/// One Booter (`s_allocateUcodeFromBinArchive`, boot-from-HS): the image in DMA with the signature for
/// this part's SEC2 fuse version patched in. Returns the geometry and the image's bus address.
///
/// # Safety
/// `host` must hold the GPU register lock; the GSP is not running.
#[inline(never)]
unsafe fn prepare_one_booter(
    host: &mut KernelSequencerHost<'_>,
    dma: &mut LinuxDma,
    bm: &mut BootMem,
    bin: &BootBinContainer<'_>,
    kind: BooterKind,
    slot: usize,
) -> Result<(BootFromHs, u64), i32> {
    let (ucode_id, len) = booter_params(bin, kind, false).map_err(status_errno)?;
    let fuse = read_ucode_fuse_version(host, FuseEngine::Sec2, ucode_id).map_err(status_errno)?;
    let mut img = HeapBytes::new(len)?;
    let info =
        prepare_booter_ucode(bin, kind, false, fuse, img.as_mut_slice()).map_err(status_errno)?;
    let pa = bm.alloc_at(dma, slot, (info.size as u64).div_ceil(0x1000) * 0x1000)?;
    bm.write(dma, slot, 0, &img.as_mut_slice()[..info.size as usize])?;
    Ok((info.boot_from_hs(), pa))
}

/// Booter Load and Unload for SEC2, stored in `bm`. Nothing has been executed.
///
/// # Safety
/// `host` must hold the GPU register lock; the GSP is not running.
#[inline(never)]
unsafe fn prepare_booters(
    host: &mut KernelSequencerHost<'_>,
    dma: &mut LinuxDma,
    bm: &mut BootMem,
    boot_bin: &[u8],
) -> Result<(), i32> {
    let bin = BootBinContainer::parse(boot_bin).map_err(status_errno)?;
    let (g, pa) = prepare_one_booter(host, dma, bm, &bin, BooterKind::Load, BM_BOOTER_LOAD)?;
    bm.booter_load = g;
    bm.booter_load_pa = pa;
    let (g, pa) = prepare_one_booter(host, dma, bm, &bin, BooterKind::Unload, BM_BOOTER_UNLOAD)?;
    bm.booter_unload = g;
    bm.booter_unload_pa = pa;
    Ok(())
}

/// A compact code for [`FwsecRunError`] in a bring-up note.
fn fwsec_error_code(e: FwsecRunError) -> u32 {
    match e {
        FwsecRunError::GfwDidNotHalt(_) => 0x1_0000,
        FwsecRunError::GfwNotCompleted { .. } => 0x2_0000,
        FwsecRunError::Wpr2AlreadyUp { .. } => 0x3_0000,
        FwsecRunError::Falcon(s) => 0x4_0000 | (s.0 & 0xffff),
        FwsecRunError::Frts(_) => 0x5_0000,
    }
}

fn booter_error_code(e: BooterError) -> u32 {
    match e {
        BooterError::Falcon(s) => 0x1_0000 | (s.0 & 0xffff),
        BooterError::Failed { mailbox0, .. } => 0x2_0000 | (mailbox0 & 0xffff),
        BooterError::Wpr2StillUp => 0x3_0000,
    }
}

/// Read-only snapshot of the GSP falcon after a failed FWSEC run.
///
/// # Safety
/// `host` holds the GPU register lock.
#[inline(never)]
unsafe fn post_falcon_diagnostics(pci: *mut c_void, host: &mut KernelSequencerHost<'_>) {
    let bad = 0xdead_dead;
    let b = GSP_FALCON.base;
    let regs = [
        b + 0x118,                 // DMATRFCMD
        b + 0x008,                 // IRQSTAT
        GSP_FALCON.fbif_base + 0x24, // FBIF_CTL
        GSP_FALCON.fbif_base,      // FBIF_TRANSCFG(0)
        b + 0x10c,                 // DMACTL
        b + 0x100,                 // CPUCTL
        b + 0xf4,                  // HWCFG2
    ];
    let mut i = 0;
    while i < regs.len() {
        nv_rs_bringup_note(
            pci,
            NOTE_DIAG_BASE + i as u32,
            host.read32(regs[i]).unwrap_or(bad),
        );
        i += 1;
    }
    nv_rs_os_busy_us(20_000);
    nv_rs_bringup_note(
        pci,
        NOTE_DIAG_BASE + regs.len() as u32,
        host.read32(b + 0x118).unwrap_or(bad),
    );
}

/// Stage A of the staged bring-up (`fwsec_stage=1`): FWSEC-FRTS, record the WPR2 state, then the
/// reference teardown (GSP reset + Booter Unload) and record the WPR2 state again. The first open then
/// fails with `-ECANCELED`: this is an experiment, not a boot. Each step posts a note, so a hang or
/// crash still shows how far it got in the streamed `dmesg`.
///
/// # Safety
/// `host` holds the GPU register lock and `bm` was prepared by [`prepare_fwsec`] and
/// [`prepare_booters`]; WPR2 must be down on entry (checked by `run_fwsec_frts`).
#[inline(never)]
unsafe fn run_stage_a(
    pci: *mut c_void,
    host: &mut KernelSequencerHost<'_>,
    bm: &BootMem,
    frts_offset: u64,
    chip_id0: u32,
) -> Result<(), i32> {
    nv_rs_bringup_note(pci, NOTE_GSP_STAGEA_FWSEC, 0xffff_ffff); // about to run
    let mut trace = FwsecTrace::default();
    let fw = run_fwsec_frts_traced(
        host,
        &bm.fwsec,
        bm.fwsec_pa,
        frts_offset,
        chip_id0,
        DEFAULT_TIMEOUT_US,
        &mut trace,
    );
    nv_rs_bringup_note(
        pci,
        NOTE_GSP_STAGEA_TRACE,
        (trace.phase << 24) | (trace.ops_done & 0x00ff_ffff),
    );
    if fw.is_err() {
        post_falcon_diagnostics(pci, host);
    }
    nv_rs_bringup_note(
        pci,
        NOTE_GSP_STAGEA_FWSEC,
        match fw {
            Ok(()) => 0,
            Err(e) => fwsec_error_code(e),
        },
    );
    let hi = host.read32(PFB_PRI_MMU_WPR2_ADDR_HI).unwrap_or(0xdead_dead);
    nv_rs_bringup_note(pci, NOTE_GSP_STAGEA_WPR2_UP, hi);
    stage_teardown(pci, host, bm, chip_id0);
    Err(-125) // ECANCELED: an experiment, not a boot
}

/// The reference way back after a stage: GSP reset + Booter Unload when WPR2 is up, with a note before
/// and after each step.
///
/// # Safety
/// `host` holds the GPU register lock.
#[inline(never)]
unsafe fn stage_teardown(
    pci: *mut c_void,
    host: &mut KernelSequencerHost<'_>,
    bm: &BootMem,
    chip_id0: u32,
) {
    nv_rs_bringup_note(pci, NOTE_GSP_STAGEA_TEARDOWN, 0xffff_ffff);
    let td = teardown(
        host,
        &bm.booter_unload,
        bm.booter_unload_pa,
        chip_id0,
        DEFAULT_TIMEOUT_US,
    );
    nv_rs_bringup_note(
        pci,
        NOTE_GSP_STAGEA_TEARDOWN,
        match td {
            Ok(UnloadOutcome::Skipped) => 1,
            Ok(UnloadOutcome::Done) => 0,
            Err(e) => booter_error_code(e),
        },
    );
    let hi = host.read32(PFB_PRI_MMU_WPR2_ADDR_HI).unwrap_or(0xdead_dead);
    nv_rs_bringup_note(pci, NOTE_GSP_STAGEA_WPR2_DOWN, hi);
    let _ = wpr2_up(hi);
}

fn bootstrap_error_code(e: BootstrapError) -> u32 {
    match e {
        BootstrapError::Fwsec(f) => 0x1000_0000 | fwsec_error_code(f),
        BootstrapError::Falcon(s) => 0x2000_0000 | (s.0 & 0xffff),
        BootstrapError::Booter(b) => 0x3000_0000 | booter_error_code(b),
        BootstrapError::NotReady => 0x4000_0000,
    }
}

/// Counts the non-zero dwords of a 256-byte window and stores the first eight in `first`.
#[inline(never)]
fn nz_dwords(buf: &[u8; 256], first: &mut [u32; 8]) -> u32 {
    let mut nz = 0;
    let mut i = 0;
    while i < 64 {
        let v = rd_u32_le(buf, i * 4);
        if v != 0 {
            nz += 1;
        }
        if i < 8 {
            first[i] = v;
        }
        i += 1;
    }
    nz
}

/// Waits up to ~3 s for GSP-RM to write into its LOGINIT buffer (the first sign of life), then posts
/// what the GSP left in LOGINIT and in the two queue headers. Only reads DMA memory.
///
/// # Safety
/// The GSP may be writing the buffers; the reads are racy but harmless.
#[inline(never)]
unsafe fn observe_gsp(pci: *mut c_void, dma: &mut LinuxDma, bm: &BootMem) {
    const CMDQ_OFF: u64 = SharedQueueLayout::default_silicon(false).command_queue_offset();
    const STATQ_OFF: u64 = SharedQueueLayout::default_silicon(false).status_queue_offset();
    let mut raw = core::mem::MaybeUninit::<[u8; 256]>::uninit();
    // SAFETY: `zero` initialises every byte before `assume_init_mut`.
    let buf: &mut [u8; 256] = {
        nomem::zero(core::slice::from_raw_parts_mut(raw.as_mut_ptr().cast::<u8>(), 256));
        raw.assume_init_mut()
    };
    let mut first = [0u32; 8];
    let mut tries = 0;
    let mut nz = 0;
    while tries < 30 {
        nv_rs_os_busy_us(100_000);
        tries += 1;
        if dma
            .read_backing(&bm.bufs[BM_LOGS].backing, 0, buf)
            .is_err()
        {
            return;
        }
        let n = nz_dwords(buf, &mut first);
        nz = n;
        // Dword 2/3 hold the buffer's own address from the start; anything beyond is GSP output.
        if n > 2 {
            break;
        }
    }
    nv_rs_bringup_note(pci, NOTE_GSP_OBS_LOG_NZ, (tries << 16) | nz);
    let mut i = 0;
    while i < 8 {
        nv_rs_bringup_note(pci, NOTE_GSP_OBS_LOG + i as u32, first[i]);
        i += 1;
    }
    // Every LibOS log buffer: non-zero dwords in its first 256 bytes (the self-address word counts as one).
    let mut l = 0;
    while l < BM_MAX_LOGS {
        if bm.bufs[BM_LOGS + l].used
            && dma
                .read_backing(&bm.bufs[BM_LOGS + l].backing, 0, buf)
                .is_ok()
        {
            let n = nz_dwords(buf, &mut first);
            nv_rs_bringup_note(pci, NOTE_GSP_OBS_ALLLOGS + l as u32, n);
        }
        l += 1;
    }
    let offs = [CMDQ_OFF, STATQ_OFF];
    let ids = [NOTE_GSP_OBS_CMDQ, NOTE_GSP_OBS_STATQ];
    let mut q = 0;
    while q < 2 {
        if dma
            .read_backing(&bm.bufs[BM_QUEUE].backing, offs[q], buf)
            .is_ok()
        {
            if q == 1 {
                // `msgqRxLink` validation of the GSP's status-queue header (0 = would link).
                let hdr = TxHeader::read_le(
                    <&[u8; TX_HEADER_BYTES]>::try_from(&buf[..TX_HEADER_BYTES]).unwrap_or(&[0; TX_HEADER_BYTES]),
                );
                let code = match hdr.check_link(0x8_0000, 0x1000) {
                    Ok(()) => 0,
                    Err(MsgqError::Invalid(c)) => c as u32,
                };
                nv_rs_bringup_note(pci, NOTE_GSP_OBS_STATQ_LINK, code);
            }
            let _ = nz_dwords(buf, &mut first);
            let mut i = 0;
            while i < 8 {
                nv_rs_bringup_note(pci, ids[q] + i as u32, first[i]);
                i += 1;
            }
        }
        q += 1;
    }
}

/// `QueueMem` over a window of a boot-memory DMA buffer (the shared queue allocation).
struct DmaQueueMem<'a> {
    dma: &'a mut LinuxDma,
    backing: Backing,
    base: u64,
}

impl QueueMem for DmaQueueMem<'_> {
    fn write(&mut self, offset: usize, data: &[u8]) -> Result<(), NvStatus> {
        unsafe { self.dma.write_backing(&self.backing, self.base + offset as u64, data) }
            .map_err(|_| nv_rs_core::gpu::gsp_msgq::ERR_STATE)?;
        self.dma
            .flush_backing(&self.backing)
            .map_err(|_| nv_rs_core::gpu::gsp_msgq::ERR_STATE)
    }
    fn read(&mut self, offset: usize, out: &mut [u8]) -> Result<(), NvStatus> {
        unsafe { self.dma.read_backing(&self.backing, self.base + offset as u64, out) }
            .map_err(|_| nv_rs_core::gpu::gsp_msgq::ERR_STATE)
    }
}

/// Gathers what `_kgspEncodeSystemInfo` needs from the PCI config mirror in BAR0 and the PCI owner.
///
/// # Safety
/// `host` holds the GPU register lock.
#[inline(never)]
unsafe fn gather_system_info(
    pci: *mut c_void,
    host: &mut KernelSequencerHost<'_>,
    out: &mut SystemInfo,
) {
    let mirror = PCI_CONFIG_MIRROR_BASE;
    let rd = |h: &mut KernelSequencerHost<'_>, o: u32| h.read32(mirror + o).unwrap_or(0);
    out.pci_device_id = rd(host, 0x00);
    out.pci_revision_id = rd(host, 0x08) & 0xff;
    out.pci_sub_device_id = rd(host, 0x2c);
    let bar1 = u64::from(rd(host, 0x14) & !0xf) | (u64::from(rd(host, 0x18)) << 32);
    let bar3 = u64::from(rd(host, 0x1c) & !0xf) | (u64::from(rd(host, 0x20)) << 32);
    let (mut mapped, mut phys, mut bytes) = (0u64, 0u64, 0u64);
    let _ = nv_rs_pci_bar0_info(pci, &mut mapped, &mut phys, &mut bytes);
    out.gpu_phys_addr = phys;
    out.gpu_phys_fb_addr = bar1;
    out.gpu_phys_inst_addr = bar3;
    out.domain_bus_device_func = u64::from(nv_rs_pci_gpu_id(pci));
    out.host_page_size = 4096;
    out.max_user_va = 0x7fff_ffff_f000;
    out.platform_flags = PLATFORM_FLAGS_IS_PRIMARY;
}

/// Stage C (`fwsec_stage=4`): after the GSP started, link its status queue, send
/// `GMCAPI_CMD_GSP_INIT` with the system information and wait for the response, posting each step.
///
/// # Safety
/// `host` holds the GPU register lock; the GSP is running and uses the shared queue memory.
#[inline(never)]
unsafe fn run_handshake(
    pci: *mut c_void,
    host: &mut KernelSequencerHost<'_>,
    dma: &mut LinuxDma,
    bm: &BootMem,
) {
    const CMD_Q: u32 = 0x4_0000;
    const STAT_Q: u32 = 0x8_0000;
    const ELEM: u32 = 0x1000;
    const CMDQ_OFF: u64 = SharedQueueLayout::default_silicon(false).command_queue_offset();
    const STATQ_OFF: u64 = SharedQueueLayout::default_silicon(false).status_queue_offset();
    // `gpuGetGspMsgQueueRegisters_TU102(queue 0)`: NV_PGSP_QUEUE_HEAD/TAIL(0), NV_PGSP_MSGQ_HEAD/TAIL(0).
    const REG_CMDQ_HEAD: u32 = 0x0011_0c00;
    const REG_CMDQ_TAIL: u32 = 0x0011_0c04;
    const REG_MSGQ_HEAD: u32 = 0x0011_0c80;
    const REG_MSGQ_TAIL: u32 = 0x0011_0c84;
    const REQ_BYTES: usize = 0x2000;
    const RESP_BYTES: usize = 0x10000;
    let backing = bm.bufs[BM_QUEUE].backing;

    let (Ok(mut req), Ok(mut resp)) = (HeapBytes::new(REQ_BYTES), HeapBytes::new(RESP_BYTES))
    else {
        nv_rs_bringup_note(pci, NOTE_GSP_HS_LINK, 0x8000_000c);
        return;
    };

    // Link the status queue (the GSP creates its header when GSP-RM starts).
    let mut rx = None;
    let mut tries = 0u32;
    while tries < 40 {
        let mut smem = DmaQueueMem {
            dma: &mut *dma,
            backing,
            base: STATQ_OFF,
        };
        if let Ok(q) = RxQueue::link(&mut smem, host, STAT_Q, ELEM, REG_MSGQ_HEAD, REG_MSGQ_TAIL) {
            rx = Some(q);
            break;
        }
        nv_rs_os_busy_us(100_000);
        tries += 1;
    }
    let Some(mut rx) = rx else {
        nv_rs_bringup_note(pci, NOTE_GSP_HS_LINK, 0x7fff_ffff);
        return;
    };
    nv_rs_bringup_note(pci, NOTE_GSP_HS_LINK, 0);

    // Build and send the request.
    let mut info = SystemInfo::default();
    gather_system_info(pci, host, &mut info);
    let frame = req.as_mut_slice();
    nomem::zero(frame);
    let base = MSG_ELEM_HDR_620_NO_ENC + GMCAPI_HEADER_BYTES;
    let words = {
        let mut k = Nvkv::begin(&mut frame[base..]);
        encode_system_info(&mut k, &info);
        let over = k.overflowed();
        let n = k.end();
        if over {
            0
        } else {
            n
        }
    };
    if words == 0 {
        nv_rs_bringup_note(pci, NOTE_GSP_HS_LINK + 1, 0x8000_0007);
        return;
    }
    let total = match finish_request(frame, GMCAPI_CMD_GSP_INIT, 0, words as usize * 8, 48 * 1024) {
        Ok(t) => t,
        Err(_) => {
            nv_rs_bringup_note(pci, NOTE_GSP_HS_LINK + 1, 0x8000_0016);
            return;
        }
    };
    let mut tx = match TxQueue::adopt(CMD_Q, ELEM, 12, REG_CMDQ_HEAD, REG_CMDQ_TAIL) {
        Ok(t) => t,
        Err(_) => {
            nv_rs_bringup_note(pci, NOTE_GSP_HS_LINK + 1, 0x8000_0016);
            return;
        }
    };
    let sent = {
        let mut cmem = DmaQueueMem {
            dma: &mut *dma,
            backing,
            base: CMDQ_OFF,
        };
        tx.send(&mut cmem, host, &frame[..total])
    };
    nv_rs_bringup_note(
        pci,
        NOTE_GSP_HS_LINK + 1,
        match sent {
            Ok(()) => 0,
            Err(e) => 0x8000_0000 | (e.0 & 0xffff),
        },
    );
    if sent.is_err() {
        return;
    }

    // Wait for the response.
    let out = resp.as_mut_slice();
    let mut waited = 0u32;
    while waited < 100 {
        let got = {
            let mut smem = DmaQueueMem {
                dma: &mut *dma,
                backing,
                base: STATQ_OFF,
            };
            rx.receive(&mut smem, host, out)
        };
        match got {
            Ok(Some(_)) => {
                match parse_message(out) {
                    Ok(m) => {
                        nv_rs_bringup_note(pci, NOTE_GSP_HS_LINK + 2, (waited << 16) | (m.command & 0xffff));
                        nv_rs_bringup_note(pci, NOTE_GSP_HS_LINK + 3, m.status);
                        nv_rs_bringup_note(pci, NOTE_GSP_HS_LINK + 4, m.size);
                        let mut i = 0;
                        while i < 4 && m.data_offset + i * 4 + 4 <= out.len() {
                            nv_rs_bringup_note(
                                pci,
                                NOTE_GSP_HS_LINK + 5 + i as u32,
                                rd_u32_le(out, m.data_offset + i * 4),
                            );
                            i += 1;
                        }
                    }
                    Err(_) => {
                        // Not GMCAPI: report the element header words to see what it was.
                        nv_rs_bringup_note(pci, NOTE_GSP_HS_LINK + 2, 0xbad0_0000 | rd_u32_le(out, 12) >> 24);
                        nv_rs_bringup_note(pci, NOTE_GSP_HS_LINK + 3, rd_u32_le(out, 24));
                        nv_rs_bringup_note(pci, NOTE_GSP_HS_LINK + 4, rd_u32_le(out, 28));
                    }
                }
                return;
            }
            Ok(None) => {}
            Err(e) => {
                nv_rs_bringup_note(pci, NOTE_GSP_HS_LINK + 2, 0xe000_0000 | (e.0 & 0xffff));
                return;
            }
        }
        nv_rs_os_busy_us(100_000);
        waited += 1;
    }
    nv_rs_bringup_note(pci, NOTE_GSP_HS_LINK + 2, 0xffff_ffff);
}

/// Reads the crash-report buffer given to the GSP in the WPR metadata (`sysmemAddrOfCrashReportQueue`) and posts how much
/// of it the GSP wrote plus its first dwords (note `a4` packs the DEBUGINFO change count above the non-zero count).
///
/// # Safety
/// The GSP may be writing the buffer; the read is racy but harmless.
#[inline(never)]
unsafe fn observe_crash_buffer(pci: *mut c_void, dma: &mut LinuxDma, bm: &BootMem, dbg_changes: u32) {
    let mut raw = core::mem::MaybeUninit::<[u8; 256]>::uninit();
    // SAFETY: `zero` initialises every byte before `assume_init_mut`.
    let buf: &mut [u8; 256] = {
        nomem::zero(core::slice::from_raw_parts_mut(raw.as_mut_ptr().cast::<u8>(), 256));
        raw.assume_init_mut()
    };
    let mut first = [0u32; 8];
    let mut nz = 0xffff;
    if dma.read_backing(&bm.bufs[BM_CRASH].backing, 0, buf).is_ok() {
        nz = nz_dwords(buf, &mut first);
    }
    nv_rs_bringup_note(pci, NOTE_GSP_CRASHCAT + 1, (dbg_changes << 16) | nz);
    let mut i = 0;
    while i < 8 {
        nv_rs_bringup_note(pci, NOTE_GSP_CRASHCAT + 2 + i as u32, first[i]);
        i += 1;
    }
}

/// Stage B (`fwsec_stage=3`): the real normal-boot front half (`bootstrap_normal`: FWSEC-FRTS, reset
/// into RISC-V, LibOS args, Booter Load, FALCON_OS, RISC-V check), a state snapshot, then the reference
/// teardown. No RPCs are exchanged, so the GSP-RM it starts has nothing to talk to; the teardown resets
/// it. Ends with `-ECANCELED`.
///
/// # Safety
/// `host` holds the GPU register lock; WPR2 is down on entry; `bm` is fully prepared.
#[inline(never)]
unsafe fn run_stage_b(
    pci: *mut c_void,
    host: &mut KernelSequencerHost<'_>,
    dma: &mut LinuxDma,
    bm: &BootMem,
    frts_offset: u64,
    wpr_meta_pa: u64,
    chip_id0: u32,
) -> Result<(), i32> {
    use nv_rs_core::gpu::falcon_prims::{REG2_RISCV_CPUCTL, REG_FALCON_OS, REG_MAILBOX0, REG_MAILBOX1};
    use nv_rs_core::gpu::hs_falcon::SEC2 as SEC2_FALCON;
    let plan = BootstrapPlan {
        fwsec: &bm.fwsec,
        fwsec_pa: bm.fwsec_pa,
        frts_offset,
        booter_load: &bm.booter_load,
        booter_load_pa: bm.booter_load_pa,
        wpr_meta_pa,
        libos_args_pa: bm.addrs.libos_args,
        app_version: bm.addrs.app_version,
        chip_id0,
        timeout_us: DEFAULT_TIMEOUT_US,
    };
    nv_rs_bringup_note(
        pci,
        NOTE_GSP_SCRUBBER,
        host.read32(0x0011_80fc).unwrap_or(0xdead_dead),
    );
    // `kmemsysProgramSysmemFlushBuffer_GA100`: the stock driver writes NV_PFB_NISO_FLUSH_SYSMEM_ADDR_HI (0x100c40),
    // then NV_PFB_NISO_FLUSH_SYSMEM_ADDR (0x100c10) with `addr >> 8`, long before the GSP boot (mmiotrace of the stock
    // driver on this card: 0x100c40 = 0, 0x100c10 = 0x00fed340). An FLR leaves both at 0.
    {
        let a = bm.addrs.flush_buffer >> 8;
        let _ = host.write32(0x0010_0c40, ((a >> 32) as u32) & 0x00ff_ffff);
        let _ = host.write32(0x0010_0c10, a as u32);
        nv_rs_bringup_note(pci, NOTE_GSP_FLUSH_ADDR, a as u32);
        // PCIe device control via the config mirror: the stock driver writes 0x293f here (0x88080) before the boot.
        nv_rs_bringup_note(pci, NOTE_GSP_FLUSH_ADDR + 0x10, host.read32(0x0008_8080).unwrap_or(0xdead_dead));
    }
    // `tmrSetCurrentTime`: the stock driver sets PTIMER to the host's wall-clock nanoseconds (TIME_1 = 0x9410 first,
    // then TIME_0 = 0x9400) before the GSP boot (mmiotrace: 0x9410 = 0x18eca219, 0x9400 = 0x894fba38).
    {
        let (mut sec, mut usec) = (0u32, 0u32);
        nv_rs_clock_system_time(&mut sec, &mut usec);
        let ns = (u64::from(sec) * 1_000_000 + u64::from(usec)) * 1000;
        let _ = host.write32(0x0000_9410, (ns >> 32) as u32);
        let _ = host.write32(0x0000_9400, ns as u32);
        nv_rs_bringup_note(pci, NOTE_GSP_FLUSH_ADDR + 1, (ns >> 32) as u32);
    }
    // `msgqTxCreate` ends by zeroing the command queue head register.
    let _ = host.write32(NV_PGSP_QUEUE_HEAD_0, 0);
    nv_rs_bringup_note(pci, NOTE_GSP_STAGEB_BOOT, 0xffff_ffff);
    let r = bootstrap_normal(host, &plan);
    nv_rs_bringup_note(
        pci,
        NOTE_GSP_STAGEB_BOOT,
        match r {
            Ok(()) => 0,
            Err(e) => bootstrap_error_code(e),
        },
    );
    nv_rs_bringup_note(
        pci,
        NOTE_GSP_WPR2_LO,
        host.read32(0x001f_a824).unwrap_or(0xdead_dead),
    );
    if r.is_ok() {
        let (mut last0, mut last1, mut changes, mut n) = (u32::MAX, u32::MAX, 0u32, 0u32);
        let (mut last_dbg, mut dbg_changes) = (u32::MAX, 0u32);
        while n < 30 {
            let dbg = host.read32(GSP_FALCON.base + 0x94).unwrap_or(0xdead_dead);
            if dbg != last_dbg {
                dbg_changes += 1;
                last_dbg = dbg;
            }
            let m0 = host.read32(GSP_FALCON.base + REG_MAILBOX0).unwrap_or(0xdead_dead);
            let m1 = host.read32(GSP_FALCON.base + REG_MAILBOX1).unwrap_or(0xdead_dead);
            if m0 != last0 || m1 != last1 {
                changes += 1;
                last0 = m0;
                last1 = m1;
            }
            nv_rs_os_busy_us(100_000);
            n += 1;
        }
        nv_rs_bringup_note(pci, NOTE_GSP_MBOX_SAMPLE, (changes << 16) | n);
        nv_rs_bringup_note(pci, NOTE_GSP_MBOX_SAMPLE + 1, last0);
        nv_rs_bringup_note(pci, NOTE_GSP_MBOX_SAMPLE + 2, last1);
        nv_rs_bringup_note(pci, NOTE_GSP_CRASHCAT, last_dbg);
        observe_crash_buffer(pci, dma, bm, dbg_changes);
    }
    if r.is_ok() && nv_rs_fwsec_stage() == 4 {
        run_handshake(pci, host, dma, bm);
    }
    if r.is_ok() {
        observe_gsp(pci, dma, bm);
    }
    let bad = 0xdead_dead;
    let state = [
        GSP_FALCON.base + REG_MAILBOX0,
        GSP_FALCON.base + REG_MAILBOX1,
        SEC2_FALCON.base + REG_MAILBOX0,
        SEC2_FALCON.base + REG_MAILBOX1,
        GSP_FALCON.falcon2_base + REG2_RISCV_CPUCTL,
        GSP_FALCON.base + REG_FALCON_OS,
        PFB_PRI_MMU_WPR2_ADDR_HI,
        GSP_FALCON.falcon2_base + 0x500, // RISCV_PRIV_ERR_STAT
        GSP_FALCON.falcon2_base + 0x408, // RISCV_TRACE_WTIDX
        GSP_FALCON.base + 0x100,         // FALCON_CPUCTL
    ];
    let mut i = 0;
    while i < state.len() {
        nv_rs_bringup_note(
            pci,
            NOTE_GSP_STAGEB_STATE + i as u32,
            host.read32(state[i]).unwrap_or(bad),
        );
        i += 1;
    }
    if r.is_err() {
        post_falcon_diagnostics(pci, host);
    }
    stage_teardown(pci, host, bm, chip_id0);
    Err(-125)
}

/// `fwsec_stage=2`: reads the registers stage A depends on and posts them. **Writes nothing.**
///
/// # Safety
/// `host` holds the GPU register lock.
#[inline(never)]
unsafe fn probe_stage_a_preconditions(pci: *mut c_void, host: &mut KernelSequencerHost<'_>) {
    let bad = 0xdead_dead;
    nv_rs_bringup_note(
        pci,
        NOTE_PROBE_GSP_CPUCTL,
        host.read32(GSP_FALCON.base + 0x100).unwrap_or(bad),
    );
    nv_rs_bringup_note(
        pci,
        NOTE_PROBE_GFW_PLM,
        host.read32(0x0011_8128).unwrap_or(bad),
    );
    nv_rs_bringup_note(
        pci,
        NOTE_PROBE_GFW_BOOT,
        host.read32(0x0011_8234).unwrap_or(bad),
    );
    nv_rs_bringup_note(
        pci,
        NOTE_PROBE_WPR2_HI,
        host.read32(PFB_PRI_MMU_WPR2_ADDR_HI).unwrap_or(bad),
    );
    nv_rs_bringup_note(
        pci,
        NOTE_PROBE_WPR2_LO,
        host.read32(0x001f_a824).unwrap_or(bad),
    );
    let gsp = read_ucode_fuse_version(host, FuseEngine::Gsp, 9).unwrap_or(0xff);
    let sec2 = read_ucode_fuse_version(host, FuseEngine::Sec2, 3).unwrap_or(0xff);
    nv_rs_bringup_note(pci, NOTE_PROBE_FUSES, (gsp << 8) | (sec2 & 0xff));
}

/// FWSEC and Booter preparation, plus the opt-in stage-A experiment. `Ok(())` means "carry on with the
/// normal path"; `Err` ends the open (a requested stage ran or was refused).
///
/// # Safety
/// `regs` holds the GPU register lock; the GSP is not running.
#[inline(never)]
unsafe fn fwsec_and_booters(
    pci: *mut c_void,
    regs: &mut LockedGpuRegisters,
    dma: &mut LinuxDma,
    bm: &mut BootMem,
    boot_bin: Option<&[u8]>,
    family: GspFirmwareChipFamily,
    frts_offset: u64,
    wpr_meta_pa: u64,
    chip_id0: u32,
) -> Result<(), i32> {
    let mut host = KernelSequencerHost {
        regs,
        reg_save_area: [0; 8],
    };
    let fwsec = prepare_fwsec(&mut host, dma, bm, frts_offset);
    nv_rs_bringup_note(
        pci,
        NOTE_GSP_FWSEC,
        match fwsec {
            Ok(n) => n,
            Err(e) => 0x8000_0000 | (e as u32 & 0xffff),
        },
    );
    let mut booters_ok = false;
    if let Some(b) = boot_bin {
        match prepare_booters(&mut host, dma, bm, b) {
            Ok(()) => {
                booters_ok = true;
                nv_rs_bringup_note(pci, NOTE_GSP_BOOTERS, 1);
            }
            Err(e) => nv_rs_bringup_note(pci, NOTE_GSP_BOOTERS, 0x8000_0000 | (e as u32 & 0xffff)),
        }
    }
    if nv_rs_fwsec_stage() == 2 {
        probe_stage_a_preconditions(pci, &mut host);
    }
    if nv_rs_fwsec_stage() == 1 {
        if fwsec.is_ok() && booters_ok && family == GspFirmwareChipFamily::Ad10x {
            return run_stage_a(pci, &mut host, bm, frts_offset, chip_id0);
        }
        // Stage A requested but not everything is prepared: refuse, touching nothing.
        return Err(-22);
    }
    if nv_rs_fwsec_stage() == 3 || nv_rs_fwsec_stage() == 4 {
        if fwsec.is_ok() && booters_ok && family == GspFirmwareChipFamily::Ad10x {
            return run_stage_b(pci, &mut host, dma, bm, frts_offset, wpr_meta_pa, chip_id0);
        }
        return Err(-22);
    }
    Ok(())
}

struct KernelSequencerHost<'a> {
    regs: &'a mut LockedGpuRegisters,
    reg_save_area: [u32; 8],
}

impl RegisterIo for KernelSequencerHost<'_> {
    fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
        self.regs.read32(offset)
    }
    fn write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
        self.regs.write32(offset, value)
    }
}

impl SequencerHost for KernelSequencerHost<'_> {
    fn delay_us(&mut self, us: u32) {
        unsafe { nv_rs_os_busy_us(us) };
    }
    fn store_reg(&mut self, index: u32, value: u32) -> Result<(), NvStatus> {
        let slot = self
            .reg_save_area
            .get_mut(index as usize)
            .ok_or(NvStatus::INVALID_ARGUMENT)?;
        *slot = value;
        Ok(())
    }
    fn core_op(&mut self, _op: u32) -> Result<(), NvStatus> {
        Ok(())
    }
}

impl FalconHost for KernelSequencerHost<'_> {
    fn delay_us(&mut self, us: u32) {
        unsafe { nv_rs_os_busy_us(us) };
    }
}

/// Live PCI BAR0 + sequencer host used by `GspRpcSession` under `nv_rs_rmapi_lock`.
struct GspPciHost {
    pci: *mut c_void,
    reg_save_area: [u32; 8],
}

impl RegisterIo for GspPciHost {
    fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
        if self.pci.is_null() {
            return Err(NvStatus(0x40));
        }
        let mut val = 0u32;
        let rc = unsafe { nv_rs_pci_read32(self.pci, u64::from(offset), &mut val) };
        if rc == 0 {
            Ok(val)
        } else {
            Err(NvStatus(0x40))
        }
    }

    fn write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
        if self.pci.is_null() {
            return Err(NvStatus(0x40));
        }
        let rc = unsafe { nv_rs_pci_write32(self.pci, u64::from(offset), value) };
        if rc == 0 {
            Ok(())
        } else {
            Err(NvStatus(0x40))
        }
    }
}

impl SequencerHost for GspPciHost {
    fn delay_us(&mut self, us: u32) {
        unsafe { nv_rs_os_busy_us(us) };
    }

    fn store_reg(&mut self, index: u32, value: u32) -> Result<(), NvStatus> {
        let slot = self
            .reg_save_area
            .get_mut(index as usize)
            .ok_or(NvStatus::INVALID_ARGUMENT)?;
        *slot = value;
        Ok(())
    }

    fn core_op(&mut self, _op: u32) -> Result<(), NvStatus> {
        Ok(())
    }
}

/// Pure, transport-agnostic GSP-RM RPC client engine operating on any `SequencerHost`
/// (`GspPciHost` in live kernel mode, or a synthetic GSP-RM responder in unit tests).
///
/// Mirrors the exact 580.178.04 RPC dispatch sequence (`_nv013008rm` / `_nv013890rm` /
/// `_nv013893rm` `CONTINUATION_RECORD` fragmentation & reassembly) and handles async
/// `GSP_RUN_CPU_SEQUENCER` (`0x1002`) and `GSP_POST_NOCAT_RECORD` (`0x1020`) events
/// arriving on the status queue while waiting for a synchronous RPC reply.
pub struct GspRpcEngine {
    pub indices: RingIndices,
    pub max_poll_iters: u32,
    pub sequencer_cmds_executed: u32,
    pub nocat_records_seen: u32,
    pub last_nocat: Option<GspPostNocatRecord>,
}

impl GspRpcEngine {
    pub const fn new(indices: RingIndices, max_poll_iters: u32) -> Self {
        Self {
            indices,
            max_poll_iters,
            sequencer_cmds_executed: 0,
            nocat_records_seen: 0,
            last_nocat: None,
        }
    }

    /// Sends `(function, tx_payload)` with automatic `CONTINUATION_RECORD` (`0x47`)
    /// fragmentation and waits for the matching response (reassembling any response
    /// `CONTINUATION_RECORD`s into `rx_out`), while servicing intervening async events
    /// (`GSP_RUN_CPU_SEQUENCER`, `GSP_POST_NOCAT_RECORD`).
    #[inline(never)]
    #[allow(clippy::too_many_arguments)]
    pub fn rpc_call<H: SequencerHost>(
        &mut self,
        host: &mut H,
        cmdq: &mut [u8],
        msgq: &[u8],
        scratch: &mut [u8],
        function: u32,
        tx_payload: &[u8],
        rx_out: &mut [u8],
        expected_rx_len: usize,
    ) -> Result<(NvStatus, usize), NvStatus> {
        self.rpc_call_with_abi(
            host,
            cmdq,
            msgq,
            scratch,
            function,
            tx_payload,
            rx_out,
            expected_rx_len,
            GspAbiVersion::R580,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn rpc_call_with_abi<H: SequencerHost>(
        &mut self,
        host: &mut H,
        cmdq: &mut [u8],
        msgq: &[u8],
        scratch: &mut [u8],
        function: u32,
        tx_payload: &[u8],
        rx_out: &mut [u8],
        expected_rx_len: usize,
        abi: GspAbiVersion,
    ) -> Result<(NvStatus, usize), NvStatus> {
        let (start_seq, _packets) = match abi {
            GspAbiVersion::R620 => gsp_transport::send_rpc_fragmented_620(
                host,
                &mut self.indices,
                PRIMARY_QUEUE_ID,
                cmdq,
                scratch,
                function,
                tx_payload,
                0,
                MSG_PAGE_BYTES - MSG_ELEM_HDR_620_NO_ENC,
            )?,
            GspAbiVersion::R580 => gsp_transport::send_rpc_fragmented(
                host,
                &mut self.indices,
                PRIMARY_QUEUE_ID,
                cmdq,
                scratch,
                function,
                tx_payload,
                0,
                GSP_PACKET_MAX_RPC_BYTES,
            )?,
        };
        let cap = expected_rx_len.min(rx_out.len());
        let mut asm = ContinuationAssembler::new(function, start_seq, cap);
        let polls = self.max_poll_iters.max(1);
        let pstart = match abi {
            GspAbiVersion::R620 => MSG_ELEM_HDR_620_NO_ENC + RPC_HEADER_BYTES,
            GspAbiVersion::R580 => MSG_ELEM_HEADER_BYTES + RPC_HEADER_BYTES,
        };
        for _ in 0..polls {
            let received = match abi {
                GspAbiVersion::R620 => gsp_transport::recv_rpc_620(
                    host,
                    &mut self.indices,
                    PRIMARY_QUEUE_ID,
                    msgq,
                    scratch,
                )?
                .map(|(_, rpc, plen)| (rpc, plen)),
                GspAbiVersion::R580 => gsp_transport::recv_rpc(
                    host,
                    &mut self.indices,
                    PRIMARY_QUEUE_ID,
                    msgq,
                    scratch,
                )?
                .map(|(_, rpc, plen)| (rpc, plen)),
            };
            match received {
                Some((rpc, plen)) => {
                    if rpc.function == event::GSP_RUN_CPU_SEQUENCER {
                        let ran = gsp_transport::dispatch_sequencer_event(
                            host,
                            &rpc,
                            &scratch[pstart..pstart + plen],
                        )?;
                        self.sequencer_cmds_executed =
                            self.sequencer_cmds_executed.saturating_add(ran);
                        continue;
                    }
                    if rpc.function == event::GSP_POST_NOCAT_RECORD {
                        if let Ok(rec) =
                            GspPostNocatRecord::decode(&scratch[pstart..pstart + plen])
                        {
                            self.last_nocat = Some(rec);
                        }
                        self.nocat_records_seen = self.nocat_records_seen.saturating_add(1);
                        continue;
                    }
                    if rpc.function >= event::FIRST_EVENT {
                        // Other async GSP notification events (e.g. POST_EVENT, UCODE_LIBOS_PRINT)
                        continue;
                    }
                    let done = asm
                        .push(&rpc, &scratch[pstart..pstart + plen], &mut rx_out[..cap])
                        .map_err(|_| NvStatus(0x25))?;
                    if done {
                        return Ok((asm.primary_status(), asm.received_bytes()));
                    }
                }
                None => host.delay_us(10),
            }
        }
        Err(NvStatus(0x65)) // NV_ERR_TIMEOUT
    }

    /// `_nv054434rm`: `ALLOC_ROOT` (`0x02`, 108-byte payload).
    #[inline(never)]
    #[allow(clippy::too_many_arguments)]
    pub fn alloc_root<H: SequencerHost>(
        &mut self,
        host: &mut H,
        cmdq: &mut [u8],
        msgq: &[u8],
        scratch: &mut [u8],
        tx_buf: &mut [u8],
        rx_buf: &mut [u8],
        client: u32,
        process_id: u32,
        name: &[u8],
    ) -> Result<NvStatus, NvStatus> {
        if tx_buf.len() < ALLOC_ROOT_PAYLOAD_BYTES {
            return Err(NvStatus::INVALID_ARGUMENT);
        }
        zero_bytes_novec(&mut tx_buf[..ALLOC_ROOT_PAYLOAD_BYTES]);
        wr_u32_le(tx_buf, 0x00, client);
        wr_u32_le(tx_buf, 0x04, process_id);
        let copy_len = name.len().min(99);
        copy_bytes_novec(&mut tx_buf[0x08..0x08 + copy_len], &name[..copy_len]);
        let (st, _) = self.rpc_call(
            host,
            cmdq,
            msgq,
            scratch,
            func::ALLOC_ROOT,
            &tx_buf[..ALLOC_ROOT_PAYLOAD_BYTES],
            rx_buf,
            ALLOC_ROOT_PAYLOAD_BYTES,
        )?;
        Ok(st)
    }

    /// `_nv054869rm`: `rpcRmApiControl` (`GSP_RM_CONTROL` `0x4c`).
    #[inline(never)]
    #[allow(clippy::too_many_arguments)]
    pub fn rm_control<H: SequencerHost>(
        &mut self,
        host: &mut H,
        cmdq: &mut [u8],
        msgq: &[u8],
        scratch: &mut [u8],
        tx_buf: &mut [u8],
        rx_buf: &mut [u8],
        client: u32,
        object: u32,
        cmd: u32,
        params: &mut [u8],
    ) -> Result<NvStatus, NvStatus> {
        let total = RM_CONTROL_HEADER_BYTES
            .checked_add(params.len())
            .ok_or(NvStatus::INVALID_ARGUMENT)?;
        if total > tx_buf.len() || total > rx_buf.len() {
            return Err(NvStatus::INVALID_ARGUMENT);
        }
        zero_bytes_novec(&mut tx_buf[..RM_CONTROL_HEADER_BYTES]);
        wr_u32_le(tx_buf, 0x00, client);
        wr_u32_le(tx_buf, 0x04, object);
        wr_u32_le(tx_buf, 0x08, cmd);
        wr_u32_le(tx_buf, 0x0c, 0);
        wr_u32_le(tx_buf, 0x10, params.len() as u32);
        copy_bytes_novec(&mut tx_buf[RM_CONTROL_HEADER_BYTES..total], params);
        let (st, rx_len) = self.rpc_call(
            host,
            cmdq,
            msgq,
            scratch,
            func::GSP_RM_CONTROL,
            &tx_buf[..total],
            rx_buf,
            total,
        )?;
        if rx_len >= RM_CONTROL_HEADER_BYTES {
            if let Ok((_out_hdr, out_params)) = RmControlHeader::decode(&rx_buf[..rx_len]) {
                copy_bytes_novec(params, out_params);
            }
        }
        Ok(st)
    }

    /// `_nv054866rm`: `rpcRmApiAlloc` (`GSP_RM_ALLOC` `0x67`).
    #[inline(never)]
    #[allow(clippy::too_many_arguments)]
    pub fn rm_alloc<H: SequencerHost>(
        &mut self,
        host: &mut H,
        cmdq: &mut [u8],
        msgq: &[u8],
        scratch: &mut [u8],
        tx_buf: &mut [u8],
        rx_buf: &mut [u8],
        client: u32,
        parent: u32,
        object: u32,
        class: u32,
        params: &mut [u8],
    ) -> Result<NvStatus, NvStatus> {
        let total = RM_ALLOC_HEADER_BYTES
            .checked_add(params.len())
            .ok_or(NvStatus::INVALID_ARGUMENT)?;
        if total > tx_buf.len() || total > rx_buf.len() {
            return Err(NvStatus::INVALID_ARGUMENT);
        }
        zero_bytes_novec(&mut tx_buf[..RM_ALLOC_HEADER_BYTES]);
        wr_u32_le(tx_buf, 0x00, client);
        wr_u32_le(tx_buf, 0x04, parent);
        wr_u32_le(tx_buf, 0x08, object);
        wr_u32_le(tx_buf, 0x0c, class);
        wr_u32_le(tx_buf, 0x10, 0);
        wr_u32_le(tx_buf, 0x14, params.len() as u32);
        copy_bytes_novec(&mut tx_buf[RM_ALLOC_HEADER_BYTES..total], params);
        let (st, rx_len) = self.rpc_call(
            host,
            cmdq,
            msgq,
            scratch,
            func::GSP_RM_ALLOC,
            &tx_buf[..total],
            rx_buf,
            total,
        )?;
        if rx_len >= RM_ALLOC_HEADER_BYTES {
            if let Ok((_out_hdr, out_params)) = RmAllocHeader::decode(&rx_buf[..rx_len]) {
                copy_bytes_novec(params, out_params);
            }
        }
        Ok(st)
    }

    /// `_nv054889rm`: `rpcRmApiFree` (`FREE` `0x0a`).
    #[inline(never)]
    #[allow(clippy::too_many_arguments)]
    pub fn rm_free<H: SequencerHost>(
        &mut self,
        host: &mut H,
        cmdq: &mut [u8],
        msgq: &[u8],
        scratch: &mut [u8],
        tx_buf: &mut [u8],
        rx_buf: &mut [u8],
        client: u32,
        object: u32,
    ) -> Result<NvStatus, NvStatus> {
        let payload = FreePayload {
            client,
            parent: 0,
            object,
            status: 0,
        };
        let n = payload
            .encode(tx_buf)
            .map_err(|_| NvStatus::INVALID_ARGUMENT)?;
        let (st, _) = self.rpc_call(
            host,
            cmdq,
            msgq,
            scratch,
            func::FREE,
            &tx_buf[..n],
            rx_buf,
            FREE_PAYLOAD_BYTES,
        )?;
        Ok(st)
    }

    /// `_nv054887rm`: `rpcRmApiDupObject` (`DUP_OBJECT` `0x15`).
    #[inline(never)]
    #[allow(clippy::too_many_arguments)]
    pub fn rm_dup_object<H: SequencerHost>(
        &mut self,
        host: &mut H,
        cmdq: &mut [u8],
        msgq: &[u8],
        scratch: &mut [u8],
        tx_buf: &mut [u8],
        rx_buf: &mut [u8],
        payload: DupObjectPayload,
    ) -> Result<NvStatus, NvStatus> {
        let n = payload
            .encode(tx_buf)
            .map_err(|_| NvStatus::INVALID_ARGUMENT)?;
        let (st, _) = self.rpc_call(
            host,
            cmdq,
            msgq,
            scratch,
            func::DUP_OBJECT,
            &tx_buf[..n],
            rx_buf,
            DUP_OBJECT_PAYLOAD_BYTES,
        )?;
        Ok(st)
    }

    /// `_nv054844rm`: `rpcMapMemoryDma` (`MAP_MEMORY_DMA` `0x0e`).
    #[inline(never)]
    #[allow(clippy::too_many_arguments)]
    pub fn map_memory_dma<H: SequencerHost>(
        &mut self,
        host: &mut H,
        cmdq: &mut [u8],
        msgq: &[u8],
        scratch: &mut [u8],
        tx_buf: &mut [u8],
        rx_buf: &mut [u8],
        payload: &mut MapMemoryDmaPayload,
    ) -> Result<NvStatus, NvStatus> {
        let n = payload
            .encode(tx_buf)
            .map_err(|_| NvStatus::INVALID_ARGUMENT)?;
        let (st, rx_len) = self.rpc_call(
            host,
            cmdq,
            msgq,
            scratch,
            func::MAP_MEMORY_DMA,
            &tx_buf[..n],
            rx_buf,
            MAP_MEMORY_DMA_PAYLOAD_BYTES,
        )?;
        if st == NvStatus::OK && rx_len >= MAP_MEMORY_DMA_PAYLOAD_BYTES {
            if let Ok(decoded) = MapMemoryDmaPayload::decode(&rx_buf[..rx_len]) {
                payload.dma_offset = decoded.dma_offset;
            }
        }
        Ok(st)
    }

    /// `_nv054924rm`: `UNLOADING_GUEST_DRIVER` v1 (`0x2f`, 8-byte payload).
    #[inline(never)]
    #[allow(clippy::too_many_arguments)]
    pub fn unloading_guest_driver<H: SequencerHost>(
        &mut self,
        host: &mut H,
        cmdq: &mut [u8],
        msgq: &[u8],
        scratch: &mut [u8],
        tx_buf: &mut [u8],
        rx_buf: &mut [u8],
        in_pm_transition: bool,
        gc6_entering: bool,
        new_level: u32,
    ) -> Result<NvStatus, NvStatus> {
        let payload = UnloadingGuestDriverPayload {
            in_pm_transition,
            gc6_entering,
            new_level,
        };
        let n = payload
            .encode_v1(tx_buf)
            .map_err(|_| NvStatus::INVALID_ARGUMENT)?;
        let (st, _) = self.rpc_call(
            host,
            cmdq,
            msgq,
            scratch,
            func::UNLOADING_GUEST_DRIVER,
            &tx_buf[..n],
            rx_buf,
            UNLOADING_GUEST_DRIVER_V1_BYTES,
        )?;
        Ok(st)
    }
}

/// Persistent live GSP-RM RPC session for one Turing–Blackwell GPU.
struct LiveGspSession {
    active: bool,
    gpu_id: u32,
    pci: *mut c_void,
    family: ArchFamily,
    engine: GspRpcEngine,
    workspace: *mut GspWorkspace,
    dma: Option<LinuxDma>,
    wpr_dma: Option<DmaBuffer>,
    cmdq_dma: Option<DmaBuffer>,
    msgq_dma: Option<DmaBuffer>,
    boot_mem: Option<BootMemBox>,
}

impl LiveGspSession {
    const fn empty() -> Self {
        Self {
            active: false,
            gpu_id: 0,
            pci: ptr::null_mut(),
            family: ArchFamily::Turing,
            engine: GspRpcEngine::new(RingIndices::new(GSP_RING_PAGES), GSP_RPC_POLL_ITERS),
            workspace: ptr::null_mut(),
            dma: None,
            wpr_dma: None,
            cmdq_dma: None,
            msgq_dma: None,
            boot_mem: None,
        }
    }

    #[inline(never)]
    fn sync_cmdq_to_dma(&mut self) {
        if let (Some(dma), Some(cmdq_dma)) = (self.dma.as_mut(), self.cmdq_dma.as_ref()) {
            if !self.workspace.is_null() {
                let ws = unsafe { &*self.workspace };
                let _ = unsafe { dma.write_backing(&cmdq_dma.backing, 0, &ws.cmdq) };
                let _ = dma.flush_backing(&cmdq_dma.backing);
            }
        }
    }

    #[inline(never)]
    fn teardown(&mut self) {
        if self.active && !self.pci.is_null() && !self.workspace.is_null() {
            let mut host = GspPciHost {
                pci: self.pci,
                reg_save_area: [0; 8],
            };
            let ws = unsafe { &mut *self.workspace };
            let st = self.engine.unloading_guest_driver(
                &mut host,
                &mut ws.cmdq,
                &ws.msgq,
                &mut ws.scratch,
                &mut ws.tx_payload,
                &mut ws.rx_payload,
                false,
                false,
                0,
            );
            self.sync_cmdq_to_dma();
            let note_val = match st {
                Ok(s) => s.0,
                Err(s) => 0x8000_0000 | s.0,
            };
            unsafe { nv_rs_bringup_note(self.pci, NOTE_GSP_UNLOAD, note_val) };
        }
        if let Some(mut dma) = self.dma.take() {
            if let Some(mut bm) = self.boot_mem.take() {
                bm.get().release_all(&mut dma);
            }
            if let Some(b) = self.msgq_dma.take() {
                b.release(&mut dma);
            }
            if let Some(b) = self.cmdq_dma.take() {
                b.release(&mut dma);
            }
            if let Some(b) = self.wpr_dma.take() {
                b.release(&mut dma);
            }
            let _ = dma.close_in_place();
        }
        if !self.workspace.is_null() {
            let raw = self.workspace;
            self.workspace = ptr::null_mut();
            let _ = unsafe { nv_rs_clock_store_free(raw.cast()) };
        }
        self.active = false;
        self.gpu_id = 0;
        self.pci = ptr::null_mut();
    }
}

struct GspSessionPool {
    sessions: [LiveGspSession; MAX_GSP_SESSIONS],
}

impl GspSessionPool {
    const fn new() -> Self {
        Self {
            sessions: [const { LiveGspSession::empty() }; MAX_GSP_SESSIONS],
        }
    }

    fn by_gpu_mut(&mut self, gpu_id: u32) -> Option<&mut LiveGspSession> {
        if gpu_id == 0 {
            self.sessions.iter_mut().find(|s| s.active)
        } else {
            self.sessions
                .iter_mut()
                .find(|s| s.active && s.gpu_id == gpu_id)
        }
    }

    fn any_active(&self) -> bool {
        self.sessions.iter().any(|s| s.active)
    }

    fn has_active(&self, gpu_id: u32) -> bool {
        self.sessions
            .iter()
            .any(|s| s.active && (gpu_id == 0 || s.gpu_id == gpu_id))
    }

    #[inline(never)]
    #[allow(clippy::too_many_arguments)]
    fn install(
        &mut self,
        gpu_id: u32,
        pci: *mut c_void,
        family: ArchFamily,
        indices: RingIndices,
        workspace: HeapWorkspace,
        dma: LinuxDma,
        wpr_dma: DmaBuffer,
        cmdq_dma: DmaBuffer,
        msgq_dma: DmaBuffer,
        boot_mem: BootMemBox,
    ) -> Result<(), i32> {
        if let Some(existing) = self
            .sessions
            .iter_mut()
            .find(|s| s.active && s.gpu_id == gpu_id)
        {
            existing.teardown();
        }
        let Some(slot) = self.sessions.iter_mut().find(|s| !s.active) else {
            return Err(-12);
        };
        slot.active = true;
        slot.gpu_id = gpu_id;
        slot.pci = pci;
        slot.family = family;
        slot.engine = GspRpcEngine::new(indices, GSP_RPC_POLL_ITERS);
        slot.workspace = workspace.into_raw();
        slot.dma = Some(dma);
        slot.wpr_dma = Some(wpr_dma);
        slot.cmdq_dma = Some(cmdq_dma);
        slot.msgq_dma = Some(msgq_dma);
        slot.boot_mem = Some(boot_mem);
        Ok(())
    }
}

static mut GSP_SESSIONS: GspSessionPool = GspSessionPool::new();

/// Returns `true` if `gpu_id` (or any GPU when `gpu_id == 0`) has an active live GSP-RM RPC session.
pub fn has_active_session(gpu_id: u32) -> bool {
    unsafe { (*ptr::addr_of!(GSP_SESSIONS)).has_active(gpu_id) }
}

/// Returns `true` if any Turing–Blackwell GPU has an active live GSP-RM RPC session.
pub fn any_active_session() -> bool {
    unsafe { (*ptr::addr_of!(GSP_SESSIONS)).any_active() }
}

/// Sends `UNLOADING_GUEST_DRIVER` (`0x2f`) and tears down the live GSP-RM session for `gpu_id`.
#[inline(never)]
pub fn teardown_gsp_rm(gpu_id: u32) {
    let pool = unsafe { &mut *ptr::addr_of_mut!(GSP_SESSIONS) };
    if let Some(session) = pool.by_gpu_mut(gpu_id) {
        session.teardown();
    }
}

/// Tears down all live GSP-RM sessions (sending `UNLOADING_GUEST_DRIVER` on each) during shutdown.
#[inline(never)]
pub fn teardown_all_gsp_sessions() {
    let pool = unsafe { &mut *ptr::addr_of_mut!(GSP_SESSIONS) };
    for session in pool.sessions.iter_mut() {
        if session.active {
            session.teardown();
        }
    }
}

/// Forwards an RM ioctl escape (`ALLOC` `0x2b`, `CONTROL` `0x2a`, `FREE` `0x29`,
/// `DUP_OBJECT` `0x34`, `MAP_MEMORY_DMA` `0x57`) over the live GSP-RM RPC command queue
/// for `gpu_id`.
///
/// Returns `Some(status)` when forwarded to GSP-RM (with `top` status word and `params`
/// updated in-place), or `None` when no GSP-RM session owns `gpu_id` or the escape is
/// handled locally.
#[inline(never)]
pub fn forward_escape(
    gpu_id: u32,
    escape: u32,
    top: &mut [u8],
    params: &mut [u8],
) -> Option<NvStatus> {
    let pool = unsafe { &mut *ptr::addr_of_mut!(GSP_SESSIONS) };
    let session = pool.by_gpu_mut(gpu_id)?;
    if !session.active || session.pci.is_null() || session.workspace.is_null() {
        return None;
    }
    let mut host = GspPciHost {
        pci: session.pci,
        reg_save_area: [0; 8],
    };
    let ws = unsafe { &mut *session.workspace };
    let status = match escape {
        // NV_ESC_RM_FREE (0x29, 0x10 bytes: hRoot, hObjectParent, hObjectOld, status)
        0x29 if top.len() >= 0x10 => {
            let client = rd_u32_le(top, 0);
            let object = rd_u32_le(top, 8);
            let st = session
                .engine
                .rm_free(
                    &mut host,
                    &mut ws.cmdq,
                    &ws.msgq,
                    &mut ws.scratch,
                    &mut ws.tx_payload,
                    &mut ws.rx_payload,
                    client,
                    object,
                )
                .unwrap_or_else(|e| e);
            wr_u32_le(top, 12, st.0);
            Some(st)
        }
        // NV_ESC_RM_CONTROL (0x2a, 0x20 bytes: hClient, hObject, cmd, flags, params_ptr, params_size, status)
        0x2a if top.len() >= 0x20 => {
            let client = rd_u32_le(top, 0);
            let object = rd_u32_le(top, 4);
            let cmd = rd_u32_le(top, 8);
            let st = session
                .engine
                .rm_control(
                    &mut host,
                    &mut ws.cmdq,
                    &ws.msgq,
                    &mut ws.scratch,
                    &mut ws.tx_payload,
                    &mut ws.rx_payload,
                    client,
                    object,
                    cmd,
                    params,
                )
                .unwrap_or_else(|e| e);
            wr_u32_le(top, 28, st.0);
            Some(st)
        }
        // NV_ESC_RM_ALLOC (0x2b, 0x20 or 0x30 bytes: hRoot, hObjectParent, hObjectNew, hClass, ...)
        0x2b if top.len() >= 0x20 => {
            let client = rd_u32_le(top, 0);
            let parent = rd_u32_le(top, 4);
            let object = rd_u32_le(top, 8);
            let class = rd_u32_le(top, 12);
            let status_off = if top.len() >= 0x30 { 40 } else { 28 };
            let st = if class == 0x0000 || class == 0x0041 {
                session
                    .engine
                    .alloc_root(
                        &mut host,
                        &mut ws.cmdq,
                        &ws.msgq,
                        &mut ws.scratch,
                        &mut ws.tx_payload,
                        &mut ws.rx_payload,
                        client,
                        0,
                        b"nvidia-rs",
                    )
                    .unwrap_or_else(|e| e)
            } else {
                session
                    .engine
                    .rm_alloc(
                        &mut host,
                        &mut ws.cmdq,
                        &ws.msgq,
                        &mut ws.scratch,
                        &mut ws.tx_payload,
                        &mut ws.rx_payload,
                        client,
                        parent,
                        object,
                        class,
                        params,
                    )
                    .unwrap_or_else(|e| e)
            };
            wr_u32_le(top, status_off, st.0);
            Some(st)
        }
        // NV_ESC_RM_DUP_OBJECT (0x34, 0x1c bytes)
        0x34 if top.len() >= 0x1c => {
            let payload = DupObjectPayload {
                client: rd_u32_le(top, 0),
                parent: rd_u32_le(top, 4),
                object: rd_u32_le(top, 8),
                client_src: rd_u32_le(top, 12),
                object_src: rd_u32_le(top, 16),
                flags: rd_u32_le(top, 20),
                status: 0,
            };
            let st = session
                .engine
                .rm_dup_object(
                    &mut host,
                    &mut ws.cmdq,
                    &ws.msgq,
                    &mut ws.scratch,
                    &mut ws.tx_payload,
                    &mut ws.rx_payload,
                    payload,
                )
                .unwrap_or_else(|e| e);
            wr_u32_le(top, 24, st.0);
            Some(st)
        }
        // NV_ESC_RM_MAP_MEMORY_DMA (0x57, 0x40 bytes: hClient, hDevice, hDma, hMemory, offset, length, flags, dmaOffset, status)
        0x57 if top.len() >= 0x40 => {
            let mut payload = MapMemoryDmaPayload {
                client: rd_u32_le(top, 0x00),
                device: rd_u32_le(top, 0x04),
                dma: rd_u32_le(top, 0x08),
                memory: rd_u32_le(top, 0x0c),
                offset: rd_u64_le(top, 0x10),
                length: rd_u64_le(top, 0x18),
                flags: rd_u32_le(top, 0x20),
                dma_offset: rd_u64_le(top, 0x28),
            };
            let st = session
                .engine
                .map_memory_dma(
                    &mut host,
                    &mut ws.cmdq,
                    &ws.msgq,
                    &mut ws.scratch,
                    &mut ws.tx_payload,
                    &mut ws.rx_payload,
                    &mut payload,
                )
                .unwrap_or_else(|e| e);
            if st == NvStatus::OK {
                wr_u64_le(top, 0x28, payload.dma_offset);
            }
            wr_u32_le(top, 0x38, st.0);
            Some(st)
        }
        _ => None,
    };
    if status.is_some() {
        session.sync_cmdq_to_dma();
    }
    status
}

fn status_errno(status: NvStatus) -> i32 {
    match status {
        NvStatus::OK => 0,
        NvStatus::NOT_SUPPORTED => -95,
        NvStatus::INVALID_ARGUMENT => -22,
        NvStatus(0x65) => -110, // ETIMEDOUT
        _ => -5,
    }
}

/// Returns `true` when `boot_id` identifies a Turing–Blackwell GSP-RM architecture.
pub const fn is_gsp_rm_arch(boot_id: &BootId) -> bool {
    match boot_id.arch_family() {
        Some(family) => family.uses_gsp_rm(),
        None => false,
    }
}

/// Executes the Turing–Blackwell GSP-RM firmware loader and boot handshake pipeline:
/// 1. Resolves architecture family & firmware filename (`gsp_tu10x.bin` / `gsp_ga10x.bin`).
/// 2. Requests firmware via the Linux `request_firmware` C bridge (outside the register lock).
/// 3. Validates ELF64 sections & `"580.178.04"` `.fwversion`, computes `GspRadix3Layout`,
///    and builds architecture-exact 256-byte `GspFwWprMeta`.
/// 4. Allocates DMA-coherent WPR2 metadata and `cmdq`/`msgq` page rings.
/// 5. Writes `NV_PGSP_QUEUE_HEAD/TAIL` + `NV_PGSP_FALCON_MAILBOX0/1` and runs the
///    `GSP_RUN_CPU_SEQUENCER` (`0x1002`) + `GSP_INIT_DONE` (`0x1001`) RPC handshake loop.
/// 6. When `level >= 9` (runtime mode), installs a persistent live `GspRpcSession` so
///    RM ioctls forward over the GSP command queue until teardown sends `UNLOADING_GUEST_DRIVER`.
#[inline(never)]
pub fn boot_gsp_rm(
    lease: &GpuLease,
    boot_id: BootId,
    level: u32,
    chip_id0: u32,
) -> Result<(), i32> {
    let family = boot_id.arch_family().ok_or(-95)?;
    if !family.uses_gsp_rm() {
        return Err(-95);
    }
    let fw_family = GspFirmwareChipFamily::from_boot_id(&boot_id);
    if fw_family == GspFirmwareChipFamily::Null {
        return Err(-95);
    }
    let pci = lease.pci_token();
    unsafe {
        nv_rs_bringup_note(pci, NOTE_GSP_FAMILY, fw_family as u32);
        nv_rs_bringup_note(pci, NOTE_GSP_STAGE, 1);
    }
    // Preserve software-only no-write gate when bringup=0.
    if level == 0 {
        return Err(-95);
    }

    // Request firmware in sleepable process context before locking registers.
    let loaded = match unsafe { LoadedGspFirmware::request(pci, fw_family) } {
        Ok(fw) => {
            unsafe { nv_rs_bringup_note(pci, NOTE_GSP_FW_STATUS, fw.size as u32) };
            fw
        }
        Err(err) => {
            unsafe { nv_rs_bringup_note(pci, NOTE_GSP_FW_STATUS, err as u32) };
            return Err(err);
        }
    };
    // 620 branch: `ucodes_*.bin` is mapped for the GSP (`bindataArgs`); a missing file is fatal,
    // as in `osinit.c` (`bFirmwareLoadSuccessful &= ucodes != NULL`).
    let ucodes = match unsafe { LoadedGspFirmware::request_ucodes(pci, fw_family) } {
        Ok(u) => u,
        Err(err) => {
            unsafe { nv_rs_bringup_note(pci, NOTE_GSP_BINDATA, 0x8000_0000 | (err as u32 & 0xffff)) };
            return Err(err);
        }
    };

    // The locally generated boot-ucode container. Missing is not fatal yet (the placeholder bootloader
    // keeps earlier bring-up runs working); the note says which it was.
    let boot_bin = match unsafe { LoadedGspFirmware::request_boot_bin(pci, fw_family) } {
        Ok(b) => b,
        Err(err) => {
            unsafe { nv_rs_bringup_note(pci, NOTE_GSP_BOOTBIN, 0x8000_0000 | (err as u32 & 0xffff)) };
            None
        }
    };

    let mut ws = HeapWorkspace::allocate()?;
    let mut dma = unsafe { LinuxDma::from_owned_pci(pci, 32) }.map_err(|e| e.0)?;
    // Falcon DMA (FWSEC, Booter, the GSP itself) is a bus-master read/write by the GPU. After the previous
    // driver unbound, bus mastering is off and the first falcon DMA read would hang. The V100 bring-up
    // paths enable it too; the GSP path did not (a stage A run stalled on its first DMA block).
    if unsafe { nv_rs_pci_bus_master(pci, true) } != 0 {
        let _ = dma.close_in_place();
        return Err(-19);
    }
    let wpr_dma = DmaBuffer::allocate(&mut dma, GSP_WPR_META_DMA_BYTES)?;
    let cmdq_dma = match DmaBuffer::allocate(&mut dma, GSP_RING_BYTES as u64) {
        Ok(b) => b,
        Err(e) => {
            wpr_dma.release(&mut dma);
            let _ = dma.close_in_place();
            return Err(e);
        }
    };
    let msgq_dma = match DmaBuffer::allocate(&mut dma, GSP_RING_BYTES as u64) {
        Ok(b) => b,
        Err(e) => {
            cmdq_dma.release(&mut dma);
            wpr_dma.release(&mut dma);
            let _ = dma.close_in_place();
            return Err(e);
        }
    };

    // Everything the GSP will be pointed at: radix3 image tables, signature, shared queue,
    // arguments, logs and LibOS init args (process context, before registers are locked).
    let mut boot_mem = match BootMemBox::new() {
        Ok(b) => b,
        Err(e) => {
            msgq_dma.release(&mut dma);
            cmdq_dma.release(&mut dma);
            wpr_dma.release(&mut dma);
            let _ = dma.close_in_place();
            return Err(e);
        }
    };
    if let Err(e) = unsafe {
        prepare_boot_memory(
            &mut dma,
            ws.as_mut(),
            boot_mem.get(),
            loaded.bytes(),
            ucodes.as_ref().map(|u| u.bytes()),
            boot_bin.as_ref().map(|b| b.bytes()),
            boot_id,
            fw_family,
        )
    } {
        unsafe { nv_rs_bringup_note(pci, NOTE_GSP_BOOTMEM, 0x8000_0000 | (e as u32 & 0xffff)) };
        boot_mem.get().release_all(&mut dma);
        msgq_dma.release(&mut dma);
        cmdq_dma.release(&mut dma);
        wpr_dma.release(&mut dma);
        let _ = dma.close_in_place();
        return Err(e);
    }
    unsafe { nv_rs_bringup_note(pci, NOTE_GSP_BOOTBIN, boot_mem.get().addrs.bootloader_size) };
    unsafe {
        nv_rs_bringup_note(
            pci,
            NOTE_GSP_BOOTMEM,
            (boot_mem.get().addrs.radix3_chunks << 16) | boot_mem.get().addrs.radix3_pt_pages,
        );
        nv_rs_bringup_note(
            pci,
            NOTE_GSP_BINDATA,
            (boot_mem.get().addrs.bindata_chunks << 16) | boot_mem.get().addrs.bindata_pt_pages,
        );
    };

    let outcome_res = (|| {
        let mut guard = unsafe { lease.lock_register_io() }?;
        if unsafe { nv_rs_unlock_ada_tensor() } {
            use nv_rs_core::gpu::ada_tensor_unlock::{try_unlock_ada_tensor, AdaUnlockStatus};
            let gpu_id = unsafe { nv_rs_pci_gpu_id(pci) };
            match try_unlock_ada_tensor(&mut guard) {
                AdaUnlockStatus::Unlocked {
                    ss0_after,
                    ss1_after,
                    ..
                } => unsafe {
                    nv_rs_ada_tensor_unlock_log(gpu_id, 1, 0, ss0_after, ss1_after);
                },
                AdaUnlockStatus::AlreadyUnlocked => unsafe {
                    nv_rs_ada_tensor_unlock_log(gpu_id, 2, 0, 0, 0);
                },
                AdaUnlockStatus::PlmLocked { plm, ss0, ss1 } => unsafe {
                    nv_rs_ada_tensor_unlock_log(gpu_id, 3, plm, ss0, ss1);
                },
                AdaUnlockStatus::UnsupportedArch { arch } => unsafe {
                    nv_rs_ada_tensor_unlock_log(gpu_id, 4, arch, 0, 0);
                },
                AdaUnlockStatus::BusError => unsafe {
                    nv_rs_ada_tensor_unlock_log(gpu_id, 5, 0, 0, 0);
                },
            }
        }
        let fb_mb = guard.read(REG_USABLE_FB_SIZE_MB).unwrap_or(0);
        let fb_size = if fb_mb >= 64 {
            u64::from(fb_mb) << 20
        } else {
            GSP_DEFAULT_FB_SIZE
        };
        unsafe { nv_rs_bringup_note(pci, NOTE_GSP_FBSIZE, fb_mb) };
        let cfg = GspBootConfig {
            boot_id,
            fb_size,
            wpr_meta_dma: wpr_dma.mapping.address,
            libos_args_dma: boot_mem.get().addrs.libos_args,
            radix3_elf_dma: boot_mem.get().addrs.radix3_root,
            bootloader_dma: boot_mem.get().addrs.bootloader,
            bootloader_size: boot_mem.get().addrs.bootloader_size as u64,
            bootloader_code_offset: boot_mem.get().addrs.bootloader_code_offset,
            bootloader_data_offset: boot_mem.get().addrs.bootloader_data_offset,
            bootloader_manifest_offset: boot_mem.get().addrs.bootloader_manifest_offset,
            signature_dma: boot_mem.get().addrs.signature,
            // `kgspGetCrashcatSysmemBufferSize` is 4096 only for GB20x/GR10x and 0 for every other chip, so on Ada
            // `kcrashcatEngineConfigure` allocates no queue and `kgspPopulateWprMeta` leaves
            // `sysmemAddrOfCrashReportQueue` / `sizeOfCrashReportQueue` at 0.
            crash_report_dma: if crashcat_queue(fw_family) {
                boot_mem.get().addrs.crash_report
            } else {
                0
            },
            crash_report_size: if crashcat_queue(fw_family) {
                CRASH_REPORT_BYTES as u32
            } else {
                0
            },
            ring_pages: GSP_RING_PAGES,
            max_poll_iters: GSP_BOOT_POLL_ITERS,
            confidential_compute: false,
        };
        let state = ws.as_mut();
        let plan = gsp_transport::prepare_gsp_boot(loaded.bytes(), &cfg, &mut state.wpr_meta)
            .map_err(status_errno)?;
        state
            .wpr_meta
            .write_le_bytes(&mut state.wpr_bytes)
            .ok_or(-22)?;
        unsafe {
            dma.write_backing(&wpr_dma.backing, 0, &state.wpr_bytes)
                .map_err(|e| e.0)?;
        }
        dma.flush_backing(&wpr_dma.backing).map_err(|e| e.0)?;
        unsafe { nv_rs_bringup_note(pci, NOTE_GSP_STAGE, 2) };

        // FWSEC and Booter preparation (informational) and the opt-in stage-A experiment.
        unsafe {
            fwsec_and_booters(
                pci,
                &mut guard,
                &mut dma,
                boot_mem.get(),
                boot_bin.as_ref().map(|b| b.bytes()),
                fw_family,
                state.wpr_meta.frts_offset,
                wpr_dma.mapping.address,
                chip_id0,
            )
        }?;

        let mut host = KernelSequencerHost {
            regs: &mut guard,
            reg_save_area: [0; 8],
        };
        let outcome = gsp_transport::execute_gsp_boot(
            &mut host,
            plan,
            &cfg,
            &mut state.cmdq,
            &mut state.msgq,
            &mut state.scratch,
        )
        .map_err(status_errno)?;
        unsafe {
            dma.write_backing(&cmdq_dma.backing, 0, &state.cmdq)
                .map_err(|e| e.0)?;
        }
        let _ = dma.flush_backing(&cmdq_dma.backing);
        unsafe {
            nv_rs_bringup_note(pci, NOTE_GSP_SEQ_CMDS, outcome.sequencer_cmds_executed);
            nv_rs_bringup_note(pci, NOTE_GSP_STAGE, 3);
        }
        Ok(outcome)
    })();

    match outcome_res {
        Ok(outcome) if level >= 9 => {
            let gpu_id = unsafe { nv_rs_pci_gpu_id(pci) };
            let pool = unsafe { &mut *ptr::addr_of_mut!(GSP_SESSIONS) };
            if let Err(e) = pool.install(
                gpu_id,
                pci,
                family,
                outcome.indices,
                ws,
                dma,
                wpr_dma,
                cmdq_dma,
                msgq_dma,
                boot_mem,
            ) {
                return Err(e);
            }
            // Push Dynamic BAR1 P2P + unprivileged profiling + optional ECC disable registry table.
            if let Some(session) = pool
                .sessions
                .iter_mut()
                .find(|s| s.active && s.gpu_id == gpu_id)
            {
                if !session.workspace.is_null() {
                    let ws = unsafe { &mut *session.workspace };
                    let reg_cfg = nv_rs_core::gpu::gsp_rpc::GspUnlockRegistryConfig {
                        enable_resizable_bar: true,
                        enable_dyn_bar1_p2p: unsafe { nv_rs_dyn_bar1_p2p() },
                        unpriv_profiling: unsafe { nv_rs_unpriv_profiling() },
                        disable_ecc: unsafe { nv_rs_disable_ecc() },
                    };
                    if let Ok(reg_len) = nv_rs_core::gpu::gsp_rpc::pack_unlock_registry(
                        reg_cfg,
                        &mut ws.tx_payload,
                    ) {
                        let mut host = GspPciHost {
                            pci: session.pci,
                            reg_save_area: [0; 8],
                        };
                        let _ = session.engine.rpc_call(
                            &mut host,
                            &mut ws.cmdq,
                            &ws.msgq,
                            &mut ws.scratch,
                            func::SET_REGISTRY,
                            &ws.tx_payload[..reg_len],
                            &mut ws.rx_payload,
                            0,
                        );
                        session.sync_cmdq_to_dma();
                    }
                }
            }
            Ok(())
        }
        res => {
            boot_mem.get().release_all(&mut dma);
            let _ = unsafe { nv_rs_pci_bus_master(pci, false) };
            msgq_dma.release(&mut dma);
            cmdq_dma.release(&mut dma);
            wpr_dma.release(&mut dma);
            let _ = dma.close_in_place();
            res.map(|_| ())
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nv_rs_core::gpu::gsp_rpc::{
        cmdq_head_reg, msgq_head_reg, pack_message, unpack_message, AllocRootPayload,
        ContinuationSplitter, NV_PGSP_CMDQ_TAIL_0, NV_PGSP_MSGQ_TAIL_0,
    };

    /// Pure mock BAR0 + sequencer host for unit-testing `GspRpcEngine` round-trips.
    struct MockGspHost {
        regs: [u32; 64],
    }

    impl MockGspHost {
        fn new() -> Self {
            Self { regs: [0; 64] }
        }

        fn idx(offset: u32) -> usize {
            ((offset >> 2) & 63) as usize
        }

        fn set_reg(&mut self, offset: u32, val: u32) {
            self.regs[Self::idx(offset)] = val;
        }
    }

    impl RegisterIo for MockGspHost {
        fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
            Ok(self.regs[Self::idx(offset)])
        }

        fn write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
            self.regs[Self::idx(offset)] = value;
            Ok(())
        }
    }

    impl SequencerHost for MockGspHost {
        fn delay_us(&mut self, _us: u32) {}
        fn store_reg(&mut self, _index: u32, _value: u32) -> Result<(), NvStatus> {
            Ok(())
        }
        fn core_op(&mut self, _op: u32) -> Result<(), NvStatus> {
            Ok(())
        }
    }

    fn push_gsp_reply(
        host: &mut MockGspHost,
        msgq: &mut [u8],
        msgq_head: &mut u32,
        func_id: u32,
        start_seq: u32,
        status: u32,
        payload: &[u8],
    ) {
        let mut split = ContinuationSplitter::new(
            func_id,
            payload,
            start_seq,
            0,
            GSP_PACKET_MAX_RPC_BYTES,
        )
        .unwrap();
        let mut frame = [0u8; MSG_PAGE_BYTES];
        let mut first = true;
        while let Some((mut hdr, chunk)) = split.next_chunk() {
            hdr.rpc_result = if first { status } else { 0 };
            hdr.rpc_result_private = 0;
            first = false;
            let (len, _) = pack_message(&mut frame, hdr.sequence, &hdr, chunk).unwrap();
            *msgq_head = gsp_transport::write_ring_pages(
                msgq,
                GSP_RING_PAGES,
                *msgq_head,
                &frame[..len],
            )
            .unwrap();
            host.set_reg(msgq_head_reg(0).unwrap(), *msgq_head);
        }
    }

    #[test]
    fn gsp_rpc_engine_end_to_end_and_continuation_roundtrip() {
        let mut host = MockGspHost::new();
        let mut eng = GspRpcEngine::new(RingIndices::new(GSP_RING_PAGES), 16);
        let mut cmdq = [0u8; GSP_RING_BYTES];
        let mut msgq = [0u8; GSP_RING_BYTES];
        let mut scratch = [0u8; GSP_SCRATCH_BYTES];
        let mut tx_buf = [0u8; GSP_MAX_RPC_PAYLOAD];
        let mut rx_buf = [0u8; GSP_MAX_RPC_PAYLOAD];
        let mut msgq_head = 0u32;

        // 1. ALLOC_ROOT (0x02): pre-queue synthetic GSP reply at seq 0
        let root_reply = [0u8; ALLOC_ROOT_PAYLOAD_BYTES];
        push_gsp_reply(
            &mut host,
            &mut msgq,
            &mut msgq_head,
            func::ALLOC_ROOT,
            0,
            0,
            &root_reply,
        );
        let st = eng
            .alloc_root(
                &mut host,
                &mut cmdq,
                &msgq,
                &mut scratch,
                &mut tx_buf,
                &mut rx_buf,
                0xc1d0_0001,
                4242,
                b"cuda",
            )
            .unwrap();
        assert_eq!(st, NvStatus::OK);
        assert_eq!(host.regs[MockGspHost::idx(cmdq_head_reg(0).unwrap())], 1);
        host.set_reg(NV_PGSP_CMDQ_TAIL_0, 1);

        // Verify TX frame in cmdq[0..MSG_PAGE_BYTES]
        let (_seq, tx_rpc, tx_body) = unpack_message(&cmdq[..MSG_PAGE_BYTES]).unwrap();
        assert_eq!(tx_rpc.function, func::ALLOC_ROOT);
        assert_eq!(AllocRootPayload::decode(tx_body).unwrap().client, 0xc1d0_0001);

        // 2. MAP_MEMORY_DMA (0x0e): synthetic GSP assigns GPU VA 0x7f00_1000_0000
        let mut mdma = MapMemoryDmaPayload {
            client: 0xc1d0_0001,
            device: 0x0001_0001,
            dma: 0x0002_0001,
            memory: 0x0003_0001,
            offset: 0,
            length: 0x10000,
            flags: 0,
            dma_offset: 0,
        };
        let mut mdma_reply = [0u8; MAP_MEMORY_DMA_PAYLOAD_BYTES];
        let mut mdma_out = mdma;
        mdma_out.dma_offset = 0x0000_7f00_1000_0000;
        mdma_out.encode(&mut mdma_reply).unwrap();
        push_gsp_reply(
            &mut host,
            &mut msgq,
            &mut msgq_head,
            func::MAP_MEMORY_DMA,
            1,
            0,
            &mdma_reply,
        );
        let st = eng
            .map_memory_dma(
                &mut host,
                &mut cmdq,
                &msgq,
                &mut scratch,
                &mut tx_buf,
                &mut rx_buf,
                &mut mdma,
            )
            .unwrap();
        assert_eq!(st, NvStatus::OK);
        assert_eq!(mdma.dma_offset, 0x0000_7f00_1000_0000);
        host.set_reg(NV_PGSP_CMDQ_TAIL_0, 2);

        // 3. Multi-page CONTINUATION_RECORD (0x47) GSP_RM_CONTROL (0x4c) round-trip (6000B payload)
        let mut big_params = [0u8; 6000];
        for (i, b) in big_params.iter_mut().enumerate() {
            *b = (i as u8).wrapping_mul(13).wrapping_add(5);
        }
        let mut reply_params = big_params;
        reply_params[0] ^= 0xff;
        let hdr = RmControlHeader {
            client: 0xc1d0_0001,
            object: 0x0002_0001,
            cmd: 0x2080_0102,
            status: 0,
            params_size: big_params.len() as u32,
        };
        let mut ctrl_reply = [0u8; RM_CONTROL_HEADER_BYTES + 6000];
        let total = hdr.encode(&reply_params, &mut ctrl_reply).unwrap();
        push_gsp_reply(
            &mut host,
            &mut msgq,
            &mut msgq_head,
            func::GSP_RM_CONTROL,
            2,
            0,
            &ctrl_reply[..total],
        );
        let st = eng
            .rm_control(
                &mut host,
                &mut cmdq,
                &msgq,
                &mut scratch,
                &mut tx_buf,
                &mut rx_buf,
                0xc1d0_0001,
                0x0002_0001,
                0x2080_0102,
                &mut big_params,
            )
            .unwrap();
        assert_eq!(st, NvStatus::OK);
        assert_eq!(big_params, reply_params);
        host.set_reg(NV_PGSP_CMDQ_TAIL_0, eng.indices.tx_head);

        // 4. UNLOADING_GUEST_DRIVER v1 (0x2f)
        let unload_reply = [0u8; UNLOADING_GUEST_DRIVER_V1_BYTES];
        let unload_seq = eng.indices.next_seq;
        push_gsp_reply(
            &mut host,
            &mut msgq,
            &mut msgq_head,
            func::UNLOADING_GUEST_DRIVER,
            unload_seq,
            0,
            &unload_reply,
        );
        let st = eng
            .unloading_guest_driver(
                &mut host,
                &mut cmdq,
                &msgq,
                &mut scratch,
                &mut tx_buf,
                &mut rx_buf,
                false,
                false,
                0,
            )
            .unwrap();
        assert_eq!(st, NvStatus::OK);
        let _ = NV_PGSP_MSGQ_TAIL_0;
    }
}
