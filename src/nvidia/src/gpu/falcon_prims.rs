//! Falcon primitives for GA102-and-newer falcons (GSP, SEC2): reset, context-request disable, CPU
//! start, halt wait, and the ucode fuse-version read; plus an executor for [`HsOp`] plans.
//!
//! Ported from open-gpu-kernel-modules 620.73.04: `kflcnReset_TU102` with the GA102 variants
//! `kflcnPreResetWait`, `kflcnWaitForResetToFinish`, `kflcnSwitchToFalcon` (`kernel_falcon_ga102.c`),
//! `kgspResetHw_TU102` / `ksec2ResetHw_TU102`, `kflcnStartCpu_TU102`, `kflcnDisableCtxReq_TU102`,
//! `kflcnWaitForHalt_TU102`, and `kgspReadUcodeFuseVersion_GA100` / `ksec2ReadUcodeFuseVersion_GA100`.
//! Everything goes through [`FalconHost`], so it is exercised here against a model falcon and writes
//! nothing to hardware by itself. Register values are checked against the real headers by
//! `tools/oracle_gsp_hsfalcon.py`.
use super::hs_falcon::{HsEngine, HsOp, DMATRFCMD_FULL_MASK, DMATRFCMD_IDLE_MASK, REG_DMATRFCMD};
use super::registers::RegisterIo;
use nv_rs_abi::NvStatus;

/// `NV_ERR_TIMEOUT`.
pub const TIMEOUT: NvStatus = NvStatus(0x65);
/// `NV_GPU_DEFAULT_TIMEOUT_US_GRAPHICS_MODE` (`GPU_TIMEOUT_DEFAULT`).
pub const DEFAULT_TIMEOUT_US: u32 = 4_000_000;
/// `PRE_RESET_TIMEOUT_US` (silicon).
pub const PRE_RESET_TIMEOUT_US: u32 = 150;
/// `FLCN_RESET_PROPAGATION_DELAY_COUNT`.
pub const RESET_PROPAGATION_READS: u32 = 10;

// Offsets relative to `HsEngine::base`.
pub const REG_FALCON_RM: u32 = 0x84;
pub const REG_FALCON_OS: u32 = 0x80;
pub const REG_MAILBOX0: u32 = 0x40;
pub const REG_MAILBOX1: u32 = 0x44;
pub const REG_CPUCTL: u32 = 0x100;
pub const REG_DMACTL: u32 = 0x10c;
pub const REG_HWCFG2: u32 = 0xf4;
pub const REG_CPUCTL_ALIAS: u32 = 0x130;
pub const REG_ENGINE: u32 = 0x3c0;
// Relative to `HsEngine::fbif_base` and `HsEngine::falcon2_base`.
pub const REG_FBIF_CTL: u32 = 0x24;
pub const REG2_BCR_CTRL: u32 = 0x668;
pub const REG2_RISCV_CPUCTL: u32 = 0x388;
// Fields.
pub const CPUCTL_STARTCPU: u32 = 1 << 1;
pub const CPUCTL_HALTED: u32 = 1 << 4;
pub const CPUCTL_ALIAS_EN: u32 = 1 << 6;
pub const CPUCTL_ALIAS_STARTCPU: u32 = 1 << 1;
pub const HWCFG2_RISCV: u32 = 1 << 10;
pub const HWCFG2_MEM_SCRUBBING: u32 = 1 << 12;
pub const HWCFG2_RESET_READY: u32 = 1 << 31;
pub const ENGINE_RESET: u32 = 1;
pub const FBIF_CTL_ALLOW_PHYS_NO_CTX: u32 = 1 << 7;
pub const BCR_CTRL_VALID: u32 = 1;
pub const BCR_CTRL_CORE_SELECT_RISCV: u32 = 1 << 4;
pub const BCR_CTRL_BRFETCH: u32 = 1 << 8;
/// `PRISCV_RISCV_CPUCTL.ACTIVE_STAT` (bit 7).
pub const RISCV_CPUCTL_ACTIVE_STAT: u32 = 1 << 7;
/// `INTERRUPT_PROCESSOR_SUSPENDED_VALUE` in the GSP mailbox0 (`kernel_gsp_tu102.c`).
pub const INTERRUPT_PROCESSOR_SUSPENDED: u32 = 0x8000_0000;
/// `NV_FUSE_OPT_FPF_{SEC2,GSP}_UCODE1_VERSION`.
pub const FUSE_SEC2_UCODE1_VERSION: u32 = 0x0082_4140;
pub const FUSE_GSP_UCODE1_VERSION: u32 = 0x0082_41c0;

/// Register access plus time, as the reference's spin loops need.
pub trait FalconHost: RegisterIo {
    /// Busy-wait about `us` microseconds.
    fn delay_us(&mut self, us: u32);
}

fn rmw<H: FalconHost>(h: &mut H, reg: u32, mask: u32, value: u32) -> Result<(), NvStatus> {
    let v = h.read32(reg)?;
    h.write32(reg, (v & !mask) | (value & mask))
}

/// Delay between register reads of the long waits (DMA queue, halt, scrubbing, BCR): `gpu_unlock`
/// sleeps 50-100 us between polls, and a first live run that polled back to back stalled the falcon's
/// DMA after 32 blocks. Short waits (the 150 us pre-reset wait) keep 1 us steps.
pub const POLL_STEP_US: u32 = 50;

/// Polls `reg` until `(value & mask) == want`, `step_us` apart; `Err(TIMEOUT)` once `timeout_us` of
/// delay has been spent.
fn poll_step<H: FalconHost>(
    h: &mut H,
    reg: u32,
    mask: u32,
    want: u32,
    timeout_us: u32,
    step_us: u32,
) -> Result<(), NvStatus> {
    let mut waited = 0u32;
    loop {
        if h.read32(reg)? & mask == want {
            return Ok(());
        }
        if waited >= timeout_us {
            return Err(TIMEOUT);
        }
        h.delay_us(step_us);
        waited += step_us;
    }
}

fn poll<H: FalconHost>(
    h: &mut H,
    reg: u32,
    mask: u32,
    want: u32,
    timeout_us: u32,
) -> Result<(), NvStatus> {
    poll_step(h, reg, mask, want, timeout_us, POLL_STEP_US)
}

/// `kflcnPreResetWait_GA102`: wait up to 150 µs for `HWCFG2.RESET_READY`; a timeout is not an error.
pub fn pre_reset_wait<H: FalconHost>(h: &mut H, e: &HsEngine) -> Result<(), NvStatus> {
    match poll_step(
        h,
        e.base + REG_HWCFG2,
        HWCFG2_RESET_READY,
        HWCFG2_RESET_READY,
        PRE_RESET_TIMEOUT_US,
        1,
    ) {
        Err(t) if t == TIMEOUT => Ok(()),
        other => other,
    }
}

/// `kgspResetHw_TU102` / `ksec2ResetHw_TU102`: pulse `FALCON_ENGINE.RESET`, with 10 read cycles for
/// signal propagation after each edge.
pub fn reset_hw<H: FalconHost>(h: &mut H, e: &HsEngine) -> Result<(), NvStatus> {
    let reg = e.base + REG_ENGINE;
    rmw(h, reg, ENGINE_RESET, ENGINE_RESET)?;
    for _ in 0..RESET_PROPAGATION_READS {
        h.read32(reg)?;
    }
    rmw(h, reg, ENGINE_RESET, 0)?;
    for _ in 0..RESET_PROPAGATION_READS {
        h.read32(reg)?;
    }
    Ok(())
}

/// `kflcnWaitForResetToFinish_GA102`: wait for `HWCFG2.MEM_SCRUBBING == DONE` (0).
pub fn wait_reset_finished<H: FalconHost>(
    h: &mut H,
    e: &HsEngine,
    timeout_us: u32,
) -> Result<(), NvStatus> {
    poll(h, e.base + REG_HWCFG2, HWCFG2_MEM_SCRUBBING, 0, timeout_us)
}

/// `kflcnSwitchToFalcon_GA102`: if the falcon has a RISC-V core and it is selected, select the falcon
/// core again and wait for the BCR to become valid.
pub fn switch_to_falcon<H: FalconHost>(
    h: &mut H,
    e: &HsEngine,
    timeout_us: u32,
) -> Result<(), NvStatus> {
    if h.read32(e.base + REG_HWCFG2)? & HWCFG2_RISCV == 0 {
        return Ok(());
    }
    let bcr = e.falcon2_base + REG2_BCR_CTRL;
    if h.read32(bcr)? & BCR_CTRL_CORE_SELECT_RISCV == 0 {
        return Ok(());
    }
    h.write32(bcr, 0)?; // CORE_SELECT_FALCON
    poll(h, bcr, BCR_CTRL_VALID, BCR_CTRL_VALID, timeout_us)
}

/// `kflcnReset_TU102` on a GA102-class falcon. `chip_id0` is `pGpu->chipId0` (`NV_PMC_BOOT_0`),
/// written to `FALCON_RM` at the end.
pub fn reset<H: FalconHost>(
    h: &mut H,
    e: &HsEngine,
    chip_id0: u32,
    timeout_us: u32,
) -> Result<(), NvStatus> {
    pre_reset_wait(h, e)?;
    reset_hw(h, e)?;
    wait_reset_finished(h, e, timeout_us)?;
    switch_to_falcon(h, e, timeout_us)?;
    h.write32(e.base + REG_FALCON_RM, chip_id0)
}

/// `kflcnRiscvProgramBcr_GA102(bBRFetch)`: `CORE_SELECT_RISCV | VALID | BRFETCH`.
pub fn riscv_program_bcr<H: FalconHost>(
    h: &mut H,
    e: &HsEngine,
    br_fetch: bool,
) -> Result<(), NvStatus> {
    let mut bcr = BCR_CTRL_CORE_SELECT_RISCV | BCR_CTRL_VALID;
    if br_fetch {
        bcr |= BCR_CTRL_BRFETCH;
    }
    h.write32(e.falcon2_base + REG2_BCR_CTRL, bcr)
}

/// `kflcnResetIntoRiscv_GA102`: reset, then select the RISC-V core with the BCR programmed for a
/// boot-ROM fetch.
pub fn reset_into_riscv<H: FalconHost>(
    h: &mut H,
    e: &HsEngine,
    timeout_us: u32,
) -> Result<(), NvStatus> {
    pre_reset_wait(h, e)?;
    reset_hw(h, e)?;
    wait_reset_finished(h, e, timeout_us)?;
    riscv_program_bcr(h, e, true)
}

/// `kflcnIsRiscvActive_GA102`.
pub fn riscv_active<H: FalconHost>(h: &mut H, e: &HsEngine) -> Result<bool, NvStatus> {
    Ok(h.read32(e.falcon2_base + REG2_RISCV_CPUCTL)? & RISCV_CPUCTL_ACTIVE_STAT != 0)
}

/// `_kgspIsProcessorSuspended`: `LIBOS_INTERRUPT_PROCESSOR_SUSPENDED` in the GSP mailbox0.
pub fn processor_suspended<H: FalconHost>(h: &mut H, e: &HsEngine) -> Result<bool, NvStatus> {
    Ok(h.read32(e.base + REG_MAILBOX0)? & INTERRUPT_PROCESSOR_SUSPENDED != 0)
}

/// `kgspProgramLibosBootArgsAddr_TU102`: the LibOS init-argument array address goes to the GSP
/// mailboxes.
pub fn program_libos_boot_args_addr<H: FalconHost>(
    h: &mut H,
    e: &HsEngine,
    addr: u64,
) -> Result<(), NvStatus> {
    h.write32(e.base + REG_MAILBOX0, addr as u32)?;
    h.write32(e.base + REG_MAILBOX1, (addr >> 32) as u32)
}

/// `kflcnRegWrite(NV_PFALCON_FALCON_OS, pRiscvDesc->appVersion)`.
pub fn program_falcon_os<H: FalconHost>(
    h: &mut H,
    e: &HsEngine,
    app_version: u32,
) -> Result<(), NvStatus> {
    h.write32(e.base + REG_FALCON_OS, app_version)
}

/// `kflcnDisableCtxReq_TU102`.
pub fn disable_ctx_req<H: FalconHost>(h: &mut H, e: &HsEngine) -> Result<(), NvStatus> {
    rmw(
        h,
        e.fbif_base + REG_FBIF_CTL,
        FBIF_CTL_ALLOW_PHYS_NO_CTX,
        FBIF_CTL_ALLOW_PHYS_NO_CTX,
    )?;
    h.write32(e.base + REG_DMACTL, 0)
}

/// `kflcnStartCpu_TU102`: through `CPUCTL_ALIAS` when `ALIAS_EN` is set.
pub fn start_cpu<H: FalconHost>(h: &mut H, e: &HsEngine) -> Result<(), NvStatus> {
    if h.read32(e.base + REG_CPUCTL)? & CPUCTL_ALIAS_EN != 0 {
        h.write32(e.base + REG_CPUCTL_ALIAS, CPUCTL_ALIAS_STARTCPU)
    } else {
        h.write32(e.base + REG_CPUCTL, CPUCTL_STARTCPU)
    }
}

/// `kflcnWaitForHalt_TU102` (`GPU_TIMEOUT_DEFAULT`).
pub fn wait_for_halt<H: FalconHost>(
    h: &mut H,
    e: &HsEngine,
    timeout_us: u32,
) -> Result<(), NvStatus> {
    poll(
        h,
        e.base + REG_CPUCTL,
        CPUCTL_HALTED,
        CPUCTL_HALTED,
        timeout_us,
    )
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FuseEngine {
    Gsp,
    Sec2,
}

/// `kgspReadUcodeFuseVersion_GA100` / `ksec2ReadUcodeFuseVersion_GA100`: the FPF register of
/// `ucode_id` (1-based) holds one bit per fused version; the result is the highest set bit index plus
/// one, or 0 if none (or if `ucode_id` is out of range).
pub fn read_ucode_fuse_version<H: FalconHost>(
    h: &mut H,
    engine: FuseEngine,
    ucode_id: u32,
) -> Result<u32, NvStatus> {
    let index = ucode_id.wrapping_sub(1);
    if index >= 16 {
        return Ok(0);
    }
    let base = match engine {
        FuseEngine::Gsp => FUSE_GSP_UCODE1_VERSION,
        FuseEngine::Sec2 => FUSE_SEC2_UCODE1_VERSION,
    };
    let v = h.read32(base + 4 * index)?;
    Ok(if v == 0 {
        0
    } else {
        31 - v.leading_zeros() + 1
    })
}

/// Executes one launch-plan step. `DMA` polls read `DMATRFCMD` (`FULL` must clear / `IDLE` must set).
pub fn exec_op<H: FalconHost>(
    h: &mut H,
    e: &HsEngine,
    op: HsOp,
    timeout_us: u32,
) -> Result<(), NvStatus> {
    match op {
        HsOp::DisableCtxReq => disable_ctx_req(h, e),
        HsOp::ReadModifyWrite { reg, mask, value } => rmw(h, reg, mask, value),
        HsOp::Write { reg, value } => h.write32(reg, value),
        HsOp::PollDmaQueueNotFull => poll(
            h,
            e.base + REG_DMATRFCMD,
            DMATRFCMD_FULL_MASK,
            0,
            timeout_us,
        ),
        HsOp::PollDmaIdle => poll(
            h,
            e.base + REG_DMATRFCMD,
            DMATRFCMD_IDLE_MASK,
            DMATRFCMD_IDLE_MASK,
            timeout_us,
        ),
        HsOp::StartCpu => start_cpu(h, e),
        HsOp::WaitForHalt => wait_for_halt(h, e, timeout_us),
    }
}

/// Runs a launch plan.
pub fn run_ops<H: FalconHost>(
    h: &mut H,
    e: &HsEngine,
    ops: &[HsOp],
    timeout_us: u32,
) -> Result<(), NvStatus> {
    for op in ops {
        exec_op(h, e, *op, timeout_us)?;
    }
    Ok(())
}

/// Generates and executes a launch plan step by step (no buffer for the plan): the first failing
/// step stops the sequence and later steps are not executed.
pub fn run_launch<H: FalconHost>(
    h: &mut H,
    g: &super::gsp_bindata::BootFromHs,
    e: &HsEngine,
    image_pa: u64,
    mailbox0: Option<u32>,
    mailbox1: Option<u32>,
    timeout_us: u32,
) -> Result<(), NvStatus> {
    let mut done = 0u32;
    run_launch_counted(h, g, e, image_pa, mailbox0, mailbox1, timeout_us, &mut done)
}

/// [`run_launch`] that counts the steps completed successfully in `done`, so a failure shows how far
/// the plan got (index of the failing step = `done`).
#[allow(clippy::too_many_arguments)]
pub fn run_launch_counted<H: FalconHost>(
    h: &mut H,
    g: &super::gsp_bindata::BootFromHs,
    e: &HsEngine,
    image_pa: u64,
    mailbox0: Option<u32>,
    mailbox1: Option<u32>,
    timeout_us: u32,
    done: &mut u32,
) -> Result<(), NvStatus> {
    let mut failed: Option<NvStatus> = None;
    super::hs_falcon::launch_ops(g, e, image_pa, mailbox0, mailbox1, &mut |op| {
        if failed.is_none() {
            match exec_op(h, e, op, timeout_us) {
                Ok(()) => *done += 1,
                Err(err) => failed = Some(err),
            }
        }
    })?;
    failed.map_or(Ok(()), Err)
}

#[cfg(test)]
mod tests {
    use super::super::gsp_bindata::{BootFromHs, FLCN_DMEM_VA_INVALID};
    use super::super::hs_falcon::{launch_ops, GSP, SEC2};
    use super::*;
    extern crate std;
    use std::collections::BTreeMap;
    use std::vec::Vec;

    // From `tools/oracle_gsp_hsfalcon.py` (real GA102/GA100 headers, the reference's DRF macros).
    const GOLDEN_REG_FALCON_RM: u32 = 0x84;
    const GOLDEN_REG_FALCON_OS: u32 = 0x80;
    const GOLDEN_REG2_RISCV_CPUCTL: u32 = 0x388;
    const GOLDEN_RISCV_ACTIVE_STAT: u32 = 0x80;
    const GOLDEN_BCR_CTRL_BRFETCH: u32 = 0x100;
    const GOLDEN_BCR_PROGRAMMED: u32 = 0x111;
    const GOLDEN_REG_CPUCTL: u32 = 0x100;
    const GOLDEN_REG_DMACTL: u32 = 0x10c;
    const GOLDEN_REG_HWCFG2: u32 = 0xf4;
    const GOLDEN_REG_CPUCTL_ALIAS: u32 = 0x130;
    const GOLDEN_REG_ENGINE_GSP: u32 = 0x3c0;
    const GOLDEN_REG_ENGINE_SEC: u32 = 0x3c0;
    const GOLDEN_CPUCTL_STARTCPU: u32 = 0x2;
    const GOLDEN_CPUCTL_HALTED: u32 = 0x10;
    const GOLDEN_CPUCTL_ALIAS_EN: u32 = 0x40;
    const GOLDEN_CPUCTL_ALIAS_STARTCPU: u32 = 0x2;
    const GOLDEN_HWCFG2_RISCV: u32 = 0x400;
    const GOLDEN_HWCFG2_MEM_SCRUBBING: u32 = 0x1000;
    const GOLDEN_HWCFG2_RESET_READY: u32 = 0x8000_0000;
    const GOLDEN_ENGINE_RESET: u32 = 0x1;
    const GOLDEN_ENGINE_RESET_SEC: u32 = 0x1;
    const GOLDEN_REG_FBIF_CTL: u32 = 0x24;
    const GOLDEN_FBIF_CTL_ALLOW: u32 = 0x80;
    const GOLDEN_REG2_BCR_CTRL: u32 = 0x668;
    const GOLDEN_BCR_CTRL_VALID: u32 = 0x1;
    const GOLDEN_BCR_CTRL_CORE_SELECT: u32 = 0x10;
    const GOLDEN_FUSE_GSP_UCODE1: u32 = 0x8241c0;
    const GOLDEN_FUSE_SEC2_UCODE1: u32 = 0x824140;

    #[test]
    fn constants_match_the_headers() {
        assert_eq!(REG_FALCON_RM, GOLDEN_REG_FALCON_RM);
        assert_eq!(REG_FALCON_OS, GOLDEN_REG_FALCON_OS);
        assert_eq!(REG2_RISCV_CPUCTL, GOLDEN_REG2_RISCV_CPUCTL);
        assert_eq!(RISCV_CPUCTL_ACTIVE_STAT, GOLDEN_RISCV_ACTIVE_STAT);
        assert_eq!(BCR_CTRL_BRFETCH, GOLDEN_BCR_CTRL_BRFETCH);
        assert_eq!(
            BCR_CTRL_CORE_SELECT_RISCV | BCR_CTRL_VALID | BCR_CTRL_BRFETCH,
            GOLDEN_BCR_PROGRAMMED
        );
        assert_eq!(REG_CPUCTL, GOLDEN_REG_CPUCTL);
        assert_eq!(REG_DMACTL, GOLDEN_REG_DMACTL);
        assert_eq!(REG_HWCFG2, GOLDEN_REG_HWCFG2);
        assert_eq!(REG_CPUCTL_ALIAS, GOLDEN_REG_CPUCTL_ALIAS);
        assert_eq!(REG_ENGINE, GOLDEN_REG_ENGINE_GSP);
        assert_eq!(REG_ENGINE, GOLDEN_REG_ENGINE_SEC);
        assert_eq!(CPUCTL_STARTCPU, GOLDEN_CPUCTL_STARTCPU);
        assert_eq!(CPUCTL_HALTED, GOLDEN_CPUCTL_HALTED);
        assert_eq!(CPUCTL_ALIAS_EN, GOLDEN_CPUCTL_ALIAS_EN);
        assert_eq!(CPUCTL_ALIAS_STARTCPU, GOLDEN_CPUCTL_ALIAS_STARTCPU);
        assert_eq!(HWCFG2_RISCV, GOLDEN_HWCFG2_RISCV);
        assert_eq!(HWCFG2_MEM_SCRUBBING, GOLDEN_HWCFG2_MEM_SCRUBBING);
        assert_eq!(HWCFG2_RESET_READY, GOLDEN_HWCFG2_RESET_READY);
        assert_eq!(ENGINE_RESET, GOLDEN_ENGINE_RESET);
        assert_eq!(ENGINE_RESET, GOLDEN_ENGINE_RESET_SEC);
        assert_eq!(REG_FBIF_CTL, GOLDEN_REG_FBIF_CTL);
        assert_eq!(FBIF_CTL_ALLOW_PHYS_NO_CTX, GOLDEN_FBIF_CTL_ALLOW);
        assert_eq!(REG2_BCR_CTRL, GOLDEN_REG2_BCR_CTRL);
        assert_eq!(BCR_CTRL_VALID, GOLDEN_BCR_CTRL_VALID);
        assert_eq!(BCR_CTRL_CORE_SELECT_RISCV, GOLDEN_BCR_CTRL_CORE_SELECT);
        assert_eq!(FUSE_GSP_UCODE1_VERSION, GOLDEN_FUSE_GSP_UCODE1);
        assert_eq!(FUSE_SEC2_UCODE1_VERSION, GOLDEN_FUSE_SEC2_UCODE1);
    }

    /// A small falcon model: registers, a log of accesses, and a few state machines.
    struct Model {
        regs: BTreeMap<u32, u32>,
        writes: Vec<(u32, u32)>,
        reads: Vec<u32>,
        delays: u32,
        base: u32,
        /// `HWCFG2` reads before `RESET_READY` shows (None: never).
        reset_ready_after: Option<u32>,
        /// `HWCFG2` reads after the reset pulse before scrubbing is done (None: never).
        scrub_after: Option<u32>,
        in_reset: bool,
        was_reset: bool,
        hwcfg2_reads: u32,
        scrub_reads: u32,
        riscv: bool,
        halt_after_start: Option<u32>,
        started: bool,
        cpuctl_reads_since_start: u32,
        dma_full: bool,
        dma_idle: bool,
    }

    impl Model {
        fn new(base: u32) -> Self {
            Self {
                regs: BTreeMap::new(),
                writes: Vec::new(),
                reads: Vec::new(),
                delays: 0,
                base,
                reset_ready_after: Some(0),
                scrub_after: Some(0),
                in_reset: false,
                was_reset: false,
                hwcfg2_reads: 0,
                scrub_reads: 0,
                riscv: false,
                halt_after_start: Some(0),
                started: false,
                cpuctl_reads_since_start: 0,
                dma_full: false,
                dma_idle: true,
            }
        }
    }

    impl RegisterIo for Model {
        fn read32(&mut self, off: u32) -> Result<u32, NvStatus> {
            self.reads.push(off);
            let rel = off.wrapping_sub(self.base);
            if rel == REG_HWCFG2 {
                self.hwcfg2_reads += 1;
                let mut v = 0;
                if self.riscv {
                    v |= HWCFG2_RISCV;
                }
                if let Some(n) = self.reset_ready_after {
                    if self.hwcfg2_reads > n {
                        v |= HWCFG2_RESET_READY;
                    }
                }
                if self.was_reset {
                    self.scrub_reads += 1;
                    match self.scrub_after {
                        Some(n) if self.scrub_reads > n => {}
                        _ => v |= HWCFG2_MEM_SCRUBBING,
                    }
                }
                return Ok(v);
            }
            if rel == REG_CPUCTL {
                let mut v = *self.regs.get(&off).unwrap_or(&0);
                if self.started {
                    self.cpuctl_reads_since_start += 1;
                    if let Some(n) = self.halt_after_start {
                        if self.cpuctl_reads_since_start > n {
                            v |= CPUCTL_HALTED;
                        }
                    }
                }
                return Ok(v);
            }
            if rel == REG_DMATRFCMD {
                let mut v = 0;
                if self.dma_full {
                    v |= 1;
                }
                if self.dma_idle {
                    v |= 2;
                }
                return Ok(v);
            }
            Ok(*self.regs.get(&off).unwrap_or(&0))
        }

        fn write32(&mut self, off: u32, v: u32) -> Result<(), NvStatus> {
            self.writes.push((off, v));
            let rel = off.wrapping_sub(self.base);
            if rel == REG_ENGINE {
                self.in_reset = v & ENGINE_RESET != 0;
                if self.in_reset {
                    self.was_reset = true;
                    self.scrub_reads = 0;
                }
            }
            if (rel == REG_CPUCTL && v & CPUCTL_STARTCPU != 0)
                || (rel == REG_CPUCTL_ALIAS && v & CPUCTL_ALIAS_STARTCPU != 0)
            {
                self.started = true;
            }
            // Hardware sets BCR_CTRL.VALID once a core selection has been programmed.
            let v = if off & 0xfff == REG2_BCR_CTRL {
                v | BCR_CTRL_VALID
            } else {
                v
            };
            self.regs.insert(off, v);
            Ok(())
        }
    }

    impl FalconHost for Model {
        fn delay_us(&mut self, us: u32) {
            self.delays += us;
        }
    }

    #[test]
    fn reset_follows_the_reference_sequence() {
        let mut m = Model::new(GSP.base);
        m.reset_ready_after = Some(3);
        m.scrub_after = Some(2);
        reset(&mut m, &GSP, 0x196_00a1, DEFAULT_TIMEOUT_US).unwrap();
        // Engine reset pulsed high then low, in that order, then FALCON_RM = chip id.
        let engine = GSP.base + REG_ENGINE;
        let engine_writes: Vec<u32> = m
            .writes
            .iter()
            .filter(|(r, _)| *r == engine)
            .map(|(_, v)| *v)
            .collect();
        assert_eq!(engine_writes, [ENGINE_RESET, 0]);
        assert_eq!(
            m.writes.last(),
            Some(&(GSP.base + REG_FALCON_RM, 0x196_00a1))
        );
        // 10 propagation reads after each edge (plus the 2 read-modify-write reads).
        assert_eq!(m.reads.iter().filter(|&&r| r == engine).count(), 22);
        // The pre-reset wait polled until RESET_READY (reads 1..=3 not ready).
        assert!(m.hwcfg2_reads >= 4);
        // No RISC-V core: the BCR is never touched.
        assert!(!m.reads.contains(&(GSP.falcon2_base + REG2_BCR_CTRL)));
    }

    #[test]
    fn reset_selects_the_falcon_core_when_riscv_is_selected() {
        let mut m = Model::new(SEC2.base);
        m.riscv = true;
        m.regs.insert(
            SEC2.falcon2_base + REG2_BCR_CTRL,
            BCR_CTRL_CORE_SELECT_RISCV | BCR_CTRL_VALID,
        );
        reset(&mut m, &SEC2, 0x1234, DEFAULT_TIMEOUT_US).unwrap();
        assert!(m.writes.contains(&(SEC2.falcon2_base + REG2_BCR_CTRL, 0)));
        // FALCON_RM comes after the core switch.
        let bcr_at = m
            .writes
            .iter()
            .position(|w| *w == (SEC2.falcon2_base + REG2_BCR_CTRL, 0))
            .unwrap();
        let rm_at = m
            .writes
            .iter()
            .position(|w| w.0 == SEC2.base + REG_FALCON_RM)
            .unwrap();
        assert!(bcr_at < rm_at);
    }

    #[test]
    fn reset_times_out_when_scrubbing_never_finishes_but_pre_reset_wait_does_not() {
        let mut m = Model::new(GSP.base);
        m.reset_ready_after = None; // RESET_READY never shows: tolerated
        m.scrub_after = None;
        assert_eq!(reset(&mut m, &GSP, 1, 200), Err(TIMEOUT));
        assert!(m.delays >= 200 + PRE_RESET_TIMEOUT_US);
        assert!(!m.writes.iter().any(|w| w.0 == GSP.base + REG_FALCON_RM));
        let mut m = Model::new(GSP.base);
        m.reset_ready_after = None;
        assert_eq!(pre_reset_wait(&mut m, &GSP), Ok(()));
        assert_eq!(m.delays, PRE_RESET_TIMEOUT_US);
    }

    #[test]
    fn start_cpu_uses_the_alias_register_when_enabled() {
        let mut m = Model::new(GSP.base);
        start_cpu(&mut m, &GSP).unwrap();
        assert_eq!(m.writes, [(GSP.base + REG_CPUCTL, CPUCTL_STARTCPU)]);
        let mut m = Model::new(GSP.base);
        m.regs.insert(GSP.base + REG_CPUCTL, CPUCTL_ALIAS_EN);
        start_cpu(&mut m, &GSP).unwrap();
        assert_eq!(
            m.writes,
            [(GSP.base + REG_CPUCTL_ALIAS, CPUCTL_ALIAS_STARTCPU)]
        );
    }

    #[test]
    fn wait_for_halt_succeeds_after_start_and_times_out_otherwise() {
        let mut m = Model::new(GSP.base);
        m.halt_after_start = Some(5);
        start_cpu(&mut m, &GSP).unwrap();
        wait_for_halt(&mut m, &GSP, 1000).unwrap();
        assert!(m.delays >= 5);
        let mut m = Model::new(GSP.base);
        m.halt_after_start = None;
        start_cpu(&mut m, &GSP).unwrap();
        assert_eq!(wait_for_halt(&mut m, &GSP, 50), Err(TIMEOUT));
    }

    #[test]
    fn disable_ctx_req_sets_the_fbif_bit_and_clears_dmactl() {
        let mut m = Model::new(GSP.base);
        m.regs.insert(GSP.fbif_base + REG_FBIF_CTL, 0x1);
        disable_ctx_req(&mut m, &GSP).unwrap();
        assert_eq!(
            m.writes,
            [
                (
                    GSP.fbif_base + REG_FBIF_CTL,
                    0x1 | FBIF_CTL_ALLOW_PHYS_NO_CTX
                ),
                (GSP.base + REG_DMACTL, 0)
            ]
        );
    }

    #[test]
    fn fuse_version_is_the_highest_set_bit_plus_one() {
        let mut m = Model::new(0);
        // ucode id 9 (FWSEC) -> GSP register index 8.
        m.regs.insert(FUSE_GSP_UCODE1_VERSION + 4 * 8, 0b1);
        assert_eq!(read_ucode_fuse_version(&mut m, FuseEngine::Gsp, 9), Ok(1));
        m.regs.insert(FUSE_GSP_UCODE1_VERSION + 4 * 8, 0b11);
        assert_eq!(read_ucode_fuse_version(&mut m, FuseEngine::Gsp, 9), Ok(2));
        m.regs.insert(FUSE_GSP_UCODE1_VERSION + 4 * 8, 0x8);
        assert_eq!(read_ucode_fuse_version(&mut m, FuseEngine::Gsp, 9), Ok(4));
        m.regs.insert(FUSE_GSP_UCODE1_VERSION + 4 * 8, 0);
        assert_eq!(read_ucode_fuse_version(&mut m, FuseEngine::Gsp, 9), Ok(0));
        // SEC2 Booter (ucode id 3) -> SEC2 register index 2.
        m.regs.insert(FUSE_SEC2_UCODE1_VERSION + 8, 0b1);
        assert_eq!(read_ucode_fuse_version(&mut m, FuseEngine::Sec2, 3), Ok(1));
        // Out-of-range ids read nothing and report 0.
        let before = m.reads.len();
        assert_eq!(read_ucode_fuse_version(&mut m, FuseEngine::Gsp, 0), Ok(0));
        assert_eq!(read_ucode_fuse_version(&mut m, FuseEngine::Gsp, 17), Ok(0));
        assert_eq!(m.reads.len(), before);
        // The value gpu_unlock logs for this card (fuse=0x1) selects the second FWSEC signature.
        assert_eq!(
            super::super::fwsec::select_hs_signature_offset(1, 0x3, 384, 768),
            Ok(384)
        );
    }

    fn fwsec_geometry() -> BootFromHs {
        BootFromHs {
            size: 0x10500,
            code_offset: 0,
            imem_size: 0xf700,
            imem_pa: 0,
            imem_va: 0,
            data_offset: 0xf700,
            dmem_size: 0xd80,
            dmem_pa: 0,
            dmem_va: FLCN_DMEM_VA_INVALID,
            hs_sig_dmem_addr: 0xb24,
            ucode_id: 9,
            engine_id_mask: 0x400,
        }
    }

    #[test]
    fn executing_the_fwsec_plan_against_the_model_completes() {
        let mut ops = Vec::new();
        launch_ops(
            &fwsec_geometry(),
            &GSP,
            0x1_0000_0000,
            Some(0),
            None,
            &mut |o| ops.push(o),
        )
        .unwrap();
        let mut m = Model::new(GSP.base);
        m.halt_after_start = Some(3);
        run_ops(&mut m, &GSP, &ops, DEFAULT_TIMEOUT_US).unwrap();
        // Everything the plan wrote reached the model, then the CPU was started and halted.
        assert!(m.started);
        assert_eq!(*m.regs.get(&(GSP.base + 0x104)).unwrap(), 0); // BOOTVEC
        assert_eq!(*m.regs.get(&(GSP.falcon2_base + 0x198)).unwrap(), 9); // ucode id
        assert_eq!(*m.regs.get(&(GSP.fbif_base)).unwrap() & 0x7, 0x5);
        let cmd_writes = m
            .writes
            .iter()
            .filter(|w| w.0 == GSP.base + REG_DMATRFCMD)
            .count();
        assert_eq!(cmd_writes, 247 + 14);
    }

    #[test]
    fn a_stuck_dma_queue_or_engine_times_out() {
        let mut ops = Vec::new();
        launch_ops(
            &fwsec_geometry(),
            &GSP,
            0x1_0000_0000,
            None,
            None,
            &mut |o| ops.push(o),
        )
        .unwrap();
        let mut m = Model::new(GSP.base);
        m.dma_full = true;
        assert_eq!(run_ops(&mut m, &GSP, &ops, 100), Err(TIMEOUT));
        let mut m = Model::new(GSP.base);
        m.dma_idle = false;
        assert_eq!(run_ops(&mut m, &GSP, &ops, 100), Err(TIMEOUT));
        // Nothing past the failed poll was written: no PKC parameters, no start.
        assert!(!m.started);
        assert!(!m.writes.iter().any(|w| w.0 == GSP.falcon2_base + 0x210));
    }
    #[test]
    fn reset_into_riscv_programs_the_bcr_after_the_reset() {
        let mut m = Model::new(GSP.base);
        reset_into_riscv(&mut m, &GSP, DEFAULT_TIMEOUT_US).unwrap();
        let engine = GSP.base + REG_ENGINE;
        let first_engine = m.writes.iter().position(|w| w.0 == engine).unwrap();
        let bcr = m
            .writes
            .iter()
            .position(|w| w.0 == GSP.falcon2_base + REG2_BCR_CTRL)
            .unwrap();
        assert!(first_engine < bcr);
        // The BCR is the last write and selects RISC-V with BRFETCH; no FALCON_RM write.
        assert_eq!(m.writes[bcr].1, 0x111);
        assert_eq!(bcr, m.writes.len() - 1);
        assert!(!m.writes.iter().any(|w| w.0 == GSP.base + REG_FALCON_RM));
        riscv_program_bcr(&mut m, &GSP, false).unwrap();
        assert_eq!(m.writes.last().unwrap().1, 0x11);
    }

    #[test]
    fn riscv_state_and_boot_argument_registers() {
        let mut m = Model::new(GSP.base);
        assert_eq!(riscv_active(&mut m, &GSP), Ok(false));
        m.regs.insert(
            GSP.falcon2_base + REG2_RISCV_CPUCTL,
            RISCV_CPUCTL_ACTIVE_STAT,
        );
        assert_eq!(riscv_active(&mut m, &GSP), Ok(true));
        assert_eq!(processor_suspended(&mut m, &GSP), Ok(false));
        m.regs
            .insert(GSP.base + REG_MAILBOX0, INTERRUPT_PROCESSOR_SUSPENDED | 5);
        assert_eq!(processor_suspended(&mut m, &GSP), Ok(true));
        let mut m = Model::new(GSP.base);
        program_libos_boot_args_addr(&mut m, &GSP, 0x7_1234_5000).unwrap();
        program_falcon_os(&mut m, &GSP, 42).unwrap();
        assert_eq!(
            m.writes,
            [
                (GSP.base + REG_MAILBOX0, 0x1234_5000),
                (GSP.base + REG_MAILBOX1, 7),
                (GSP.base + REG_FALCON_OS, 42)
            ]
        );
    }
}
