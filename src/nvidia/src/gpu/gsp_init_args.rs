//! GSP-RM boot arguments: shared message-queue layout, `GSP_ARGUMENTS_CACHED`, and the LibOS
//! init-argument array (log regions + `RMARGS`).
//!
//! Ported from open-gpu-kernel-modules 620.73.04: `_getMsgQueueParams` / `GspMsgQueuesInit`
//! (`message_queue_cpu.c`), `kgspPopulateGspRmInitArgs` and `kgspSetupLibosInitArgs`
//! (`kernel_gsp.c`), `gsp_init_args.h`, `libos_init_args.h`. Struct offsets are checked against the
//! C headers by `tools/oracle_gsp_init_args.py`. Release-build defaults are used.
use super::gsp_boot::{
    encode_libos_id8, GspFirmwareChipFamily, LibosMemoryRegionInitArgument, LibosMemoryRegionKind,
    LibosMemoryRegionLoc,
};

/// `GSP_ARGUMENTS_MAGIC_VALUE` (`' ' << 24 | 'P' << 16 | 'S' << 8 | 'G'`).
pub const GSP_ARGUMENTS_MAGIC: u32 = 0x2050_5347;
/// `sizeof(MESSAGE_QUEUE_INIT_ARGUMENTS)`.
pub const MQ_INIT_ARGS_BYTES: usize = 64;
/// `sizeof(GSP_ARGUMENTS_CACHED)` (620.73.04; the header asserts `<= 4096`).
pub const GSP_ARGUMENTS_CACHED_BYTES: usize = 200;
pub const MESSAGE_QUEUE_INIT_FLAG_ENCRYPTION: u64 = 0x01;
pub const GSP_ARGUMENTS_FLAG_IN_PM_TRANSITION: u64 = 0x01;
pub const GSP_ARGUMENTS_FLAG_STACK_IN_DMEM: u64 = 0x02;

const PAGE: u64 = 0x1000;
/// Default RM command / status queue sizes on silicon (`_getMsgQueueParams`).
pub const DEFAULT_COMMAND_QUEUE_BYTES: u64 = 0x40000;
pub const DEFAULT_STATUS_QUEUE_BYTES: u64 = 0x80000;
/// `GSP_MSG_QUEUE_ELEMENT_SIZE_NO_ENCRYPTION` / `_WITH_ENCRYPTION`.
pub const QUEUE_ELEMENT_HDR_NO_ENCRYPTION: u32 = 24;
pub const QUEUE_ELEMENT_HDR_WITH_ENCRYPTION: u32 = 40;

/// Layout of the single shared allocation backing the RM command and status queues:
/// `[page table][command queue][status queue]`, every part page aligned.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SharedQueueLayout {
    pub encryption: bool,
    pub command_queue_bytes: u64,
    pub status_queue_bytes: u64,
    /// `pageTableEntryCount`: entries needed to map the queues plus the page-table pages.
    pub page_table_entries: u32,
    /// `pageTableSize`: bytes before the command queue (also `cmdQueueOffset`).
    pub page_table_bytes: u64,
}

impl SharedQueueLayout {
    /// `_getMsgQueueParams`. `None` if a size is zero or not page aligned.
    pub const fn compute(command: u64, status: u64, encryption: bool) -> Option<Self> {
        if command == 0
            || status == 0
            || !command.is_multiple_of(PAGE)
            || !status.is_multiple_of(PAGE)
        {
            return None;
        }
        let mut ptes = (command + status) / PAGE;
        ptes += (ptes * 8).div_ceil(PAGE);
        if ptes > u32::MAX as u64 {
            return None;
        }
        Some(Self {
            encryption,
            command_queue_bytes: command,
            status_queue_bytes: status,
            page_table_entries: ptes as u32,
            page_table_bytes: (ptes * 8).div_ceil(PAGE) * PAGE,
        })
    }

    pub const fn default_silicon(encryption: bool) -> Self {
        match Self::compute(
            DEFAULT_COMMAND_QUEUE_BYTES,
            DEFAULT_STATUS_QUEUE_BYTES,
            encryption,
        ) {
            Some(l) => l,
            None => panic!("default queue sizes are valid"),
        }
    }

    /// `sharedBufSize`.
    pub const fn total_bytes(&self) -> u64 {
        self.page_table_bytes + self.command_queue_bytes + self.status_queue_bytes
    }
    pub const fn command_queue_offset(&self) -> u64 {
        self.page_table_bytes
    }
    pub const fn status_queue_offset(&self) -> u64 {
        self.page_table_bytes + self.command_queue_bytes
    }
    pub const fn element_header_bytes(&self) -> u32 {
        if self.encryption {
            QUEUE_ELEMENT_HDR_WITH_ENCRYPTION
        } else {
            QUEUE_ELEMENT_HDR_NO_ENCRYPTION
        }
    }

    /// Fills the page table at the start of the shared buffer with the bus address of each of its
    /// first `page_table_entries` 4 KiB pages (`memdescGetPhysAddrs`, stride `RM_PAGE_SIZE`).
    /// Returns `sharedMemPA` (entry 0). `pt` is the first `page_table_bytes` of the buffer.
    pub fn build_page_table(
        &self,
        pt: &mut [u8],
        mut page_addr: impl FnMut(u64) -> Option<u64>,
    ) -> Option<u64> {
        if pt.len() as u64 != self.page_table_bytes {
            return None;
        }
        super::nomem::zero(pt);
        let mut first = 0;
        let mut i = 0u64;
        while i < self.page_table_entries as u64 {
            let a = page_addr(i)?;
            if i == 0 {
                first = a;
            }
            let at = (i * 8) as usize;
            pt[at..at + 8].copy_from_slice(&a.to_le_bytes());
            i += 1;
        }
        Some(first)
    }

    /// `MESSAGE_QUEUE_INIT_ARGUMENTS` for this layout (`kgspPopulateGspRmInitArgs`).
    pub const fn init_arguments(&self, shared_mem_pa: u64) -> MessageQueueInitArguments {
        MessageQueueInitArguments {
            flags: if self.encryption {
                MESSAGE_QUEUE_INIT_FLAG_ENCRYPTION
            } else {
                0
            },
            shared_mem_phys_addr: shared_mem_pa,
            cmd_queue_offset: self.command_queue_offset(),
            stat_queue_offset: self.status_queue_offset(),
            queue_element_hdr_size: self.element_header_bytes(),
            queue_element_size_min: PAGE as u32,
            queue_element_size_max: (PAGE * 16) as u32,
            queue_header_align: 4,
            queue_element_align: 12, // RM_PAGE_SHIFT
            page_table_entry_count: self.page_table_entries,
        }
    }
}

/// `MESSAGE_QUEUE_INIT_ARGUMENTS`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MessageQueueInitArguments {
    pub flags: u64,
    pub shared_mem_phys_addr: u64,
    pub cmd_queue_offset: u64,
    pub stat_queue_offset: u64,
    pub queue_element_hdr_size: u32,
    pub queue_element_size_min: u32,
    pub queue_element_size_max: u32,
    pub queue_header_align: u32,
    pub queue_element_align: u32,
    pub page_table_entry_count: u32,
}

impl MessageQueueInitArguments {
    pub fn write_le(&self, out: &mut [u8; MQ_INIT_ARGS_BYTES]) {
        super::nomem::zero(out);
        out[0..8].copy_from_slice(&self.flags.to_le_bytes());
        out[8..16].copy_from_slice(&self.shared_mem_phys_addr.to_le_bytes());
        out[16..24].copy_from_slice(&self.cmd_queue_offset.to_le_bytes());
        out[24..32].copy_from_slice(&self.stat_queue_offset.to_le_bytes());
        out[32..36].copy_from_slice(&self.queue_element_hdr_size.to_le_bytes());
        out[36..40].copy_from_slice(&self.queue_element_size_min.to_le_bytes());
        out[40..44].copy_from_slice(&self.queue_element_size_max.to_le_bytes());
        out[44..48].copy_from_slice(&self.queue_header_align.to_le_bytes());
        out[48..52].copy_from_slice(&self.queue_element_align.to_le_bytes());
        out[52..56].copy_from_slice(&self.page_table_entry_count.to_le_bytes());
    }
}

/// Fields of `GSP_ARGUMENTS_CACHED` that `kgspPopulateGspRmInitArgs` sets on a normal boot.
/// The SR (suspend/resume) arguments, profiler, sysmem heap, RM state monitor, vBIOS override and
/// ctxsw dump regions stay zero, as in the reference when those features are absent.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct GspArgumentsCached {
    pub flags: u64,
    pub message_queue: MessageQueueInitArguments,
    pub gpu_instance: u32,
    /// `bindataArgs` (`pExternalBindata` radix3 root + size); zero when no `ucodes_*.bin`.
    pub bindata_radix3: u64,
    pub bindata_size: u64,
    /// `rmStateMonitorBufferArgs` (the 4 KiB RM state monitor page `kgspAllocRmStateMonitorBuffer` always allocates).
    pub rm_state_monitor_pa: u64,
    pub rm_state_monitor_size: u64,
}

impl GspArgumentsCached {
    /// Normal (non-suspend) boot: `STACK_IN_DMEM` is set for the default stack placement.
    pub const fn normal_boot(message_queue: MessageQueueInitArguments, gpu_instance: u32) -> Self {
        Self {
            flags: GSP_ARGUMENTS_FLAG_STACK_IN_DMEM,
            message_queue,
            gpu_instance,
            bindata_radix3: 0,
            bindata_size: 0,
            rm_state_monitor_pa: 0,
            rm_state_monitor_size: 0,
        }
    }

    pub fn write_le(&self, out: &mut [u8; GSP_ARGUMENTS_CACHED_BYTES]) {
        super::nomem::zero(out);
        out[0..4].copy_from_slice(&GSP_ARGUMENTS_MAGIC.to_le_bytes());
        out[4..6].copy_from_slice(&(GSP_ARGUMENTS_CACHED_BYTES as u16).to_le_bytes());
        out[8..16].copy_from_slice(&self.flags.to_le_bytes());
        let mut mq = [0u8; MQ_INIT_ARGS_BYTES];
        self.message_queue.write_le(&mut mq);
        super::nomem::copy(&mut out[16..16 + MQ_INIT_ARGS_BYTES], &mq);
        // srInitArguments at 80 (oldLevel/flags = 0 on a normal boot).
        out[100..104].copy_from_slice(&self.gpu_instance.to_le_bytes());
        out[136..144].copy_from_slice(&self.rm_state_monitor_pa.to_le_bytes());
        out[144..152].copy_from_slice(&self.rm_state_monitor_size.to_le_bytes());
        out[152..160].copy_from_slice(&self.bindata_radix3.to_le_bytes());
        out[160..168].copy_from_slice(&self.bindata_size.to_le_bytes());
    }
}

/// One LibOS log region: its init-argument tag and size in bytes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LogRegionSpec {
    pub id: &'static [u8],
    pub bytes: u32,
}

/// Log regions registered by `_kgspInitLibosLoggingStructures`, in order, for LibOS 2
/// (Turing, GA100): `LOGINIT`, `LOGRM`.
pub const LIBOS2_LOG_REGIONS: [LogRegionSpec; 2] = [
    LogRegionSpec {
        id: b"LOGINIT",
        bytes: 0x10000,
    },
    LogRegionSpec {
        id: b"LOGRM",
        bytes: 0x10000,
    },
];

/// Same for LibOS 3 (GA102+, Ada, Hopper, Blackwell, Rubin).
pub const LIBOS3_LOG_REGIONS: [LogRegionSpec; 8] = [
    LogRegionSpec {
        id: b"LOGINIT",
        bytes: 0x10000,
    },
    LogRegionSpec {
        id: b"LOGINTR",
        bytes: 0x10000,
    },
    LogRegionSpec {
        id: b"LOGRM",
        bytes: 0x10000,
    },
    LogRegionSpec {
        id: b"LOGMNOC",
        bytes: 0x10000,
    },
    LogRegionSpec {
        id: b"LOGDBG",
        bytes: 0x10000,
    },
    LogRegionSpec {
        id: b"LOGROOT",
        bytes: 0x1000,
    },
    LogRegionSpec {
        id: b"LOGRMON",
        bytes: 0x1000,
    },
    // `kgspHasLibosKernelLogging` is TRUE for GA102 and later: `_kgspInitLibosLoggingStructures`
    // appends the LibOS kernel log (`NV_FIRMWARE_KERNEL_LOG_MEMORY_ID`, 64 KiB) after the tasks.
    LogRegionSpec {
        id: b"LOGKRNL",
        bytes: 0x10000,
    },
];

/// `kgspGetLibosVersion` is 2 for TU10x/TU11x/GA100 and 3 for GA102 and everything newer.
pub const fn log_regions_for(family: GspFirmwareChipFamily) -> &'static [LogRegionSpec] {
    match family {
        GspFirmwareChipFamily::Null => &[],
        GspFirmwareChipFamily::Tu10x
        | GspFirmwareChipFamily::Tu11x
        | GspFirmwareChipFamily::Ga100 => &LIBOS2_LOG_REGIONS,
        _ => &LIBOS3_LOG_REGIONS,
    }
}

/// Writes one 32-byte `LibosMemoryRegionInitArgument` (`id8`, `pa`, `size`, `kind` at 24, `loc`
/// at 25, rest zero) into `out[..32]`. The tag is encoded like `_kgspGenerateInitArgId`.
pub fn write_libos_region(
    out: &mut [u8],
    id: &[u8],
    pa: u64,
    size: u64,
    kind: LibosMemoryRegionKind,
    loc: LibosMemoryRegionLoc,
) {
    let o = &mut out[..32];
    o[0..8].copy_from_slice(&encode_libos_id8(id).to_le_bytes());
    o[8..16].copy_from_slice(&pa.to_le_bytes());
    o[16..24].copy_from_slice(&size.to_le_bytes());
    o[24] = kind as u8;
    o[25] = loc as u8;
    super::nomem::zero(&mut o[26..32]);
}

/// Index of the `RMARGS` entry, i.e. the number of log regions that precede it.
pub const fn rmargs_index(family: GspFirmwareChipFamily) -> usize {
    log_regions_for(family).len()
}

/// Serialises LibOS init arguments little-endian, 32 bytes each (`sizeof(LibosMemoryRegionInitArgument)`).
/// Returns the number of bytes written, or `None` if `out` is too small.
pub fn encode_libos_init_args(
    args: &[LibosMemoryRegionInitArgument],
    out: &mut [u8],
) -> Option<usize> {
    let total = args.len() * 32;
    if out.len() < total {
        return None;
    }
    let mut i = 0;
    while i < args.len() {
        let a = &args[i];
        let o = &mut out[i * 32..(i + 1) * 32];
        o[0..8].copy_from_slice(&a.id8.to_le_bytes());
        o[8..16].copy_from_slice(&a.pa.to_le_bytes());
        o[16..24].copy_from_slice(&a.size.to_le_bytes());
        o[24] = a.kind;
        o[25] = a.loc;
        super::nomem::zero(&mut o[26..32]);
        i += 1;
    }
    Some(total)
}

/// Initial content of a log buffer (`_setupLogBufferBaremetal`): zeroed except that the u64 at
/// byte 8 holds the buffer's own bus address, which is also what the init argument reports.
pub fn init_log_buffer(buf: &mut [u8], bus_addr: u64) {
    super::nomem::zero(buf);
    if buf.len() >= 16 {
        buf[8..16].copy_from_slice(&bus_addr.to_le_bytes());
    }
}

/// Maximum entries of the LibOS init-argument array: all logs, `RMARGS`, and the optional OOM
/// report region (`LIBOS_MEMORY_REGION_INIT_ARGUMENTS_MAX` is 4 KiB / 32 B = 128 in the reference).
pub const MAX_LIBOS_INIT_ARGS: usize = 10;

/// `kgspSetupLibosInitArgs`: logs first (`LOGINIT` must be first), then `RMARGS`.
/// `log_pa[i]` is the bus address of log region `i` of [`log_regions_for`]. Returns the number of
/// entries written, or `None` if `out` or `log_pa` is too short. With `logging_enabled == false`
/// the log sizes are reported as zero, as in the reference.
pub fn build_libos_init_args(
    family: GspFirmwareChipFamily,
    log_pa: &[u64],
    logging_enabled: bool,
    rmargs_pa: u64,
    oom_report: Option<(u64, u64)>,
    out: &mut [LibosMemoryRegionInitArgument],
) -> Option<usize> {
    let regions = log_regions_for(family);
    if log_pa.len() < regions.len() || out.len() < regions.len() + 1 + oom_report.is_some() as usize
    {
        return None;
    }
    let mut idx = 0;
    while idx < regions.len() {
        out[idx] = LibosMemoryRegionInitArgument {
            id8: encode_libos_id8(regions[idx].id),
            pa: log_pa[idx],
            size: if logging_enabled {
                regions[idx].bytes as u64
            } else {
                0
            },
            kind: LibosMemoryRegionKind::Contiguous as u8,
            loc: LibosMemoryRegionLoc::Sysmem as u8,
            reserved: [0; 6],
        };
        idx += 1;
    }
    out[idx] = LibosMemoryRegionInitArgument {
        id8: encode_libos_id8(b"RMARGS"),
        pa: rmargs_pa,
        size: GSP_ARGUMENTS_CACHED_BYTES as u64,
        kind: LibosMemoryRegionKind::Contiguous as u8,
        loc: LibosMemoryRegionLoc::Sysmem as u8,
        reserved: [0; 6],
    };
    idx += 1;
    // `GSP_OOM_REPORT_INIT_ARG_ID`: the 16 KiB OOM report buffer, listed after `RMARGS` when it was allocated.
    if let Some((pa, size)) = oom_report {
        out[idx] = LibosMemoryRegionInitArgument {
            id8: encode_libos_id8(OOM_REPORT_ID),
            pa,
            size,
            kind: LibosMemoryRegionKind::Contiguous as u8,
            loc: LibosMemoryRegionLoc::Sysmem as u8,
            reserved: [0; 6],
        };
        idx += 1;
    }
    Some(idx)
}

/// `GSP_OOM_REPORT_INIT_ARG_ID` and `GSP_OOM_REPORT_BUFFER_SIZE` (`gsp_oom_report.h`).
pub const OOM_REPORT_ID: &[u8] = b"OOMRPT";
pub const OOM_REPORT_BYTES: u64 = 16 * 1024;
/// `kgspAllocRmStateMonitorBuffer`: one page.
pub const RM_STATE_MONITOR_BYTES: u64 = 0x1000;

#[cfg(test)]
mod tests {
    use super::*;
    extern crate std;

    // Bytes produced by `tools/oracle_gsp_init_args.py` from the real 620.73.04 C structs
    // (kgspPopulateGspRmInitArgs / kgspSetupLibosInitArgs); the script re-derives and compares them.
    #[rustfmt::skip]
    const GOLDEN_ARGS_HEX: &str = "47535020c800000002000000000000000000000000000000000045230100000000100000000000000010040000000000180000000010000000000100040000000c000000c10000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000";
    #[rustfmt::skip]
    const GOLDEN_ARGS_RMSTATE_HEX: &str = "47535020c800000002000000000000000000000000000000000045230100000000100000000000000010040000000000180000000010000000000100040000000c000000c10000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000040000000000010000000000000000000800100000000745803000000000000000000000000000000000000000000000000000000000000000000000000";
    const GOLDEN_ARGS_BINDATA_HEX: &str = "47535020c800000002000000000000000000000000000000000045230100000000100000000000000010040000000000180000000010000000000100040000000c000000c10000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000800100000000745803000000000000000000000000000000000000000000000000000000000000000000000000";
    #[rustfmt::skip]
    const GOLDEN_LIBOS3_HEX: &str = "54494e49474f4c0000000010000000000000010000000000010100000000000052544e49474f4c000000002000000000000001000000000001010000000000004d52474f4c000000000000300000000000000100000000000101000000000000434f4e4d474f4c00000000400000000000000100000000000101000000000000474244474f4c0000000000500000000000000100000000000101000000000000544f4f52474f4c000000006000000000001000000000000001010000000000004e4f4d52474f4c000000007000000000001000000000000001010000000000004c4e524b474f4c00000000800000000000000100000000000101000000000000534752414d5200000000002000000000c80000000000000001010000000000005450524d4f4f0000000000300000000000400000000000000101000000000000";

    fn hex(bytes: &[u8]) -> std::string::String {
        use std::fmt::Write;
        let mut s = std::string::String::new();
        for b in bytes {
            write!(s, "{b:02x}").unwrap();
        }
        s
    }

    #[test]
    fn default_shared_queue_layout_matches_reference() {
        let l = SharedQueueLayout::default_silicon(false);
        assert_eq!(l.page_table_entries, 193);
        assert_eq!(l.page_table_bytes, 4096);
        assert_eq!(l.command_queue_offset(), 4096);
        assert_eq!(l.status_queue_offset(), 4096 + 0x40000);
        assert_eq!(l.total_bytes(), 0xC1000);
        assert_eq!(l.total_bytes() / 4096, 193);
        assert_eq!(l.element_header_bytes(), 24);
        assert!(SharedQueueLayout::compute(0x40000, 0x80001, false).is_none());
        assert!(SharedQueueLayout::compute(0, 0x80000, false).is_none());
        // Bigger queues need a bigger page table: 512 KiB + 512 KiB = 256 pages + 1 PT page.
        let big = SharedQueueLayout::compute(0x80000, 0x80000, true).unwrap();
        assert_eq!(big.page_table_entries, 257);
        assert_eq!(big.page_table_bytes, 4096);
        assert_eq!(big.element_header_bytes(), 40);
    }

    #[test]
    fn page_table_lists_every_page_of_the_shared_buffer() {
        let l = SharedQueueLayout::default_silicon(false);
        let mut pt = std::vec![0xFFu8; l.page_table_bytes as usize];
        let pa = l
            .build_page_table(&mut pt, |n| Some(0x1_2345_0000 + n * 0x1000))
            .unwrap();
        assert_eq!(pa, 0x1_2345_0000);
        for i in 0..193u64 {
            let at = (i * 8) as usize;
            let v = u64::from_le_bytes(pt[at..at + 8].try_into().unwrap());
            assert_eq!(v, 0x1_2345_0000 + i * 0x1000);
        }
        assert!(pt[193 * 8..].iter().all(|&b| b == 0));
        assert!(l.build_page_table(&mut pt[1..], Some).is_none());
        assert!(l.build_page_table(&mut pt, |_| None).is_none());
    }

    #[test]
    fn arguments_cached_matches_c_struct_bytes() {
        let l = SharedQueueLayout::default_silicon(false);
        let args = GspArgumentsCached::normal_boot(l.init_arguments(0x1_2345_0000), 0);
        let mut out = [0u8; GSP_ARGUMENTS_CACHED_BYTES];
        args.write_le(&mut out);
        assert_eq!(hex(&out), GOLDEN_ARGS_HEX);
    }

    #[test]
    fn bindata_args_match_c_struct_bytes() {
        let l = SharedQueueLayout::default_silicon(false);
        let mut args = GspArgumentsCached::normal_boot(l.init_arguments(0x1_2345_0000), 0);
        args.bindata_radix3 = 0x1_8000_0000;
        args.bindata_size = 56_128_512;
        let mut out = [0u8; GSP_ARGUMENTS_CACHED_BYTES];
        args.write_le(&mut out);
        assert_eq!(hex(&out), GOLDEN_ARGS_BINDATA_HEX);
    }

    #[test]
    fn rm_state_monitor_args_match_c_struct_bytes() {
        let l = SharedQueueLayout::default_silicon(false);
        let mut args = GspArgumentsCached::normal_boot(l.init_arguments(0x1_2345_0000), 0);
        args.bindata_radix3 = 0x1_8000_0000;
        args.bindata_size = 56_128_512;
        args.rm_state_monitor_pa = 0x4000_0000;
        args.rm_state_monitor_size = RM_STATE_MONITOR_BYTES;
        let mut out = [0u8; GSP_ARGUMENTS_CACHED_BYTES];
        args.write_le(&mut out);
        assert_eq!(hex(&out), GOLDEN_ARGS_RMSTATE_HEX);
    }

    #[test]
    fn libos3_init_args_match_c_struct_bytes() {
        let pas: std::vec::Vec<u64> = (1..=8u64).map(|i| 0x1000_0000 * i).collect();
        let mut out = [LibosMemoryRegionInitArgument {
            id8: 0,
            pa: 0,
            size: 0,
            kind: 0,
            loc: 0,
            reserved: [0; 6],
        }; MAX_LIBOS_INIT_ARGS];
        let n = build_libos_init_args(
            GspFirmwareChipFamily::Ad10x,
            &pas,
            true,
            0x2000_0000,
            Some((0x3000_0000, 0x4000)),
            &mut out,
        )
        .unwrap();
        assert_eq!(n, 10);
        let mut bytes = std::vec![0u8; n * 32];
        assert_eq!(encode_libos_init_args(&out[..n], &mut bytes), Some(n * 32));
        assert!(encode_libos_init_args(&out[..n], &mut bytes[..n * 32 - 1]).is_none());
        assert_eq!(hex(&bytes), GOLDEN_LIBOS3_HEX);
    }

    #[test]
    fn write_libos_region_reproduces_the_golden_array() {
        let mut bytes = std::vec![0xEEu8; 10 * 32];
        let regions = log_regions_for(GspFirmwareChipFamily::Ad10x);
        for (i, r) in regions.iter().enumerate() {
            write_libos_region(
                &mut bytes[i * 32..],
                r.id,
                0x1000_0000 * (i as u64 + 1),
                r.bytes as u64,
                LibosMemoryRegionKind::Contiguous,
                LibosMemoryRegionLoc::Sysmem,
            );
        }
        let at = rmargs_index(GspFirmwareChipFamily::Ad10x);
        write_libos_region(
            &mut bytes[at * 32..],
            b"RMARGS",
            0x2000_0000,
            GSP_ARGUMENTS_CACHED_BYTES as u64,
            LibosMemoryRegionKind::Contiguous,
            LibosMemoryRegionLoc::Sysmem,
        );
        write_libos_region(
            &mut bytes[(at + 1) * 32..],
            OOM_REPORT_ID,
            0x3000_0000,
            OOM_REPORT_BYTES,
            LibosMemoryRegionKind::Contiguous,
            LibosMemoryRegionLoc::Sysmem,
        );
        assert_eq!(hex(&bytes), GOLDEN_LIBOS3_HEX);
    }

    #[test]
    fn libos_version_selects_log_set_and_logging_off_zeroes_sizes() {
        assert_eq!(log_regions_for(GspFirmwareChipFamily::Tu10x).len(), 2);
        assert_eq!(log_regions_for(GspFirmwareChipFamily::Ga100).len(), 2);
        assert_eq!(log_regions_for(GspFirmwareChipFamily::Ga10x).len(), 8);
        assert_eq!(log_regions_for(GspFirmwareChipFamily::Ad10x).len(), 8);
        assert!(log_regions_for(GspFirmwareChipFamily::Null).is_empty());
        let mut out = [LibosMemoryRegionInitArgument {
            id8: 0,
            pa: 0,
            size: 9,
            kind: 0,
            loc: 0,
            reserved: [0; 6],
        }; MAX_LIBOS_INIT_ARGS];
        let n = build_libos_init_args(
            GspFirmwareChipFamily::Tu10x,
            &[0x1000, 0x2000],
            false,
            0x3000,
            None,
            &mut out,
        )
        .unwrap();
        assert_eq!(n, 3);
        assert_eq!(out[0].size, 0);
        assert_eq!(out[1].size, 0);
        assert_eq!(out[2].size, GSP_ARGUMENTS_CACHED_BYTES as u64);
        assert!(build_libos_init_args(
            GspFirmwareChipFamily::Tu10x,
            &[0x1000],
            true,
            0,
            None,
            &mut out
        )
        .is_none());
    }

    #[test]
    fn log_buffer_carries_its_own_bus_address_at_offset_8() {
        let mut b = std::vec![0xAAu8; 64];
        init_log_buffer(&mut b, 0xDEAD_B000);
        assert!(b[..8].iter().all(|&x| x == 0));
        assert_eq!(
            u64::from_le_bytes(b[8..16].try_into().unwrap()),
            0xDEAD_B000
        );
        assert!(b[16..].iter().all(|&x| x == 0));
    }
}
