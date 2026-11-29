//! The complete FWSEC-FRTS sequence on the GSP falcon, in the order of `kgspBootstrap_TU102`
//! (open-gpu-kernel-modules 620.73.04) for GA102-class parts such as Ada.
//!
//! Preconditions (`kgspWaitForGfwBootOk_TU102` / `gpuWaitForGfwBootComplete_TU102`,
//! `_kgspBootGspRm`): the GSP falcon halts and `GFW_BOOT` reports completed with the scratch PLM
//! lowered, and WPR2 is not already up. Then `kflcnReset`, the FWSEC launch, and the post-run
//! checks of `kvbiosExecuteFwsecCmd_TU102`.
//!
//! **Running this leaves WPR2 up** (that is its purpose). A stock driver that binds afterwards finds
//! "unexpected WPR2 already up" and refuses to boot, so a caller must either complete the boot
//! (Booter Load etc.) or reset the function (as `gpu_unlock` does with an FLR) afterwards.
//! This module only sequences register accesses through [`FalconHost`]; it is not called from the
//! driver's boot path.
use super::falcon_prims::{
    pre_reset_wait, reset_hw, run_launch_counted, switch_to_falcon, wait_for_halt,
    wait_reset_finished, FalconHost, REG_FALCON_RM,
};
use super::fwsec::{
    check_frts_result, FrtsFailure, PFB_PRI_MMU_WPR2_ADDR_HI, PFB_PRI_MMU_WPR2_ADDR_LO,
    VBIOS_SCRATCH_FRTS_ERR,
};
use super::gsp_bindata::BootFromHs;
use super::hs_falcon::GSP;
use nv_rs_abi::NvStatus;

/// `NV_PGC6_AON_SECURE_SCRATCH_GROUP_05_PRIV_LEVEL_MASK` and `..._05(0)` (`GFW_BOOT`).
pub const REG_GFW_PLM: u32 = 0x0011_8128;
pub const REG_GFW_BOOT: u32 = 0x0011_8234;
/// `READ_PROTECTION_LEVEL0` (bit 0) must be enabled for the scratch to be readable.
pub const GFW_PLM_READ_LEVEL0: u32 = 1;
/// `GFW_BOOT.PROGRESS` is bits 7:0; `0xff` is completed.
pub const GFW_BOOT_PROGRESS_MASK: u32 = 0xff;
pub const GFW_BOOT_PROGRESS_COMPLETED: u32 = 0xff;
/// `GPU_GFW_BOOT_COMPLETION_TIMEOUT_US` = `FWSECLIC_PROG_START_TIMEOUT` (50 ms) +
/// `FWSECLIC_PROG_COMPLETE_TIMEOUT` (2 s).
pub const GFW_BOOT_COMPLETION_TIMEOUT_US: u32 = 50_000 + 2_000_000;

/// `_gpuIsGfwBootCompleted_TU102` on the two register values.
pub const fn gfw_boot_completed(plm: u32, gfw_boot: u32) -> bool {
    plm & GFW_PLM_READ_LEVEL0 != 0
        && gfw_boot & GFW_BOOT_PROGRESS_MASK == GFW_BOOT_PROGRESS_COMPLETED
}

/// `kgspIsWpr2Up_TU102`: `WPR2_ADDR_HI.VAL` (bits 31:4) non-zero.
pub const fn wpr2_up(addr_hi: u32) -> bool {
    addr_hi >> 4 != 0
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FwsecRunError {
    /// The GSP falcon did not halt after GFW boot within the timeout.
    GfwDidNotHalt(NvStatus),
    /// `GFW_BOOT` is not completed (or its PLM is not lowered).
    GfwNotCompleted { plm: u32, gfw_boot: u32 },
    /// WPR2 is already up; the reference refuses to boot ("the GPU is likely in a bad state").
    Wpr2AlreadyUp { hi: u32, lo: u32 },
    /// Register access, falcon reset or launch failed.
    Falcon(NvStatus),
    /// FWSEC ran but its result is wrong.
    Frts(FrtsFailure),
}

/// Where [`run_fwsec_frts_traced`] got to (the phase being executed, or the one that failed).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct FwsecTrace {
    /// 1 halt wait, 2 GFW/WPR2 reads, 3 pre-reset wait, 4 engine reset, 5 scrubbing wait,
    /// 6 core switch, 7 `FALCON_RM`, 8 launch plan, 9 result checks.
    pub phase: u32,
    /// Launch-plan steps completed (phase 8); the failing step's index when it fails there.
    pub ops_done: u32,
}

/// Runs FWSEC with the FRTS command already patched into the image at `image_pa`.
///
/// Nothing is written to the device before the preconditions pass.
pub fn run_fwsec_frts<H: FalconHost>(
    h: &mut H,
    fwsec: &BootFromHs,
    image_pa: u64,
    frts_offset: u64,
    chip_id0: u32,
    timeout_us: u32,
) -> Result<(), FwsecRunError> {
    let mut trace = FwsecTrace::default();
    run_fwsec_frts_traced(
        h,
        fwsec,
        image_pa,
        frts_offset,
        chip_id0,
        timeout_us,
        &mut trace,
    )
}

/// [`run_fwsec_frts`] that records its progress in `trace`. The reset is the steps of
/// [`super::falcon_prims::reset`] done one at a time so a timeout names the step.
#[allow(clippy::too_many_arguments)]
pub fn run_fwsec_frts_traced<H: FalconHost>(
    h: &mut H,
    fwsec: &BootFromHs,
    image_pa: u64,
    frts_offset: u64,
    chip_id0: u32,
    timeout_us: u32,
    trace: &mut FwsecTrace,
) -> Result<(), FwsecRunError> {
    let f = FwsecRunError::Falcon;
    trace.phase = 1;
    wait_for_halt(h, &GSP, GFW_BOOT_COMPLETION_TIMEOUT_US).map_err(FwsecRunError::GfwDidNotHalt)?;
    trace.phase = 2;
    let plm = h.read32(REG_GFW_PLM).map_err(f)?;
    let gfw_boot = h.read32(REG_GFW_BOOT).map_err(f)?;
    if !gfw_boot_completed(plm, gfw_boot) {
        return Err(FwsecRunError::GfwNotCompleted { plm, gfw_boot });
    }
    let hi = h.read32(PFB_PRI_MMU_WPR2_ADDR_HI).map_err(f)?;
    if wpr2_up(hi) {
        let lo = h.read32(PFB_PRI_MMU_WPR2_ADDR_LO).map_err(f)?;
        return Err(FwsecRunError::Wpr2AlreadyUp { hi, lo });
    }
    trace.phase = 3;
    pre_reset_wait(h, &GSP).map_err(f)?;
    trace.phase = 4;
    reset_hw(h, &GSP).map_err(f)?;
    trace.phase = 5;
    wait_reset_finished(h, &GSP, timeout_us).map_err(f)?;
    trace.phase = 6;
    switch_to_falcon(h, &GSP, timeout_us).map_err(f)?;
    trace.phase = 7;
    h.write32(GSP.base + REG_FALCON_RM, chip_id0).map_err(f)?;
    trace.phase = 8;
    run_launch_counted(
        h,
        fwsec,
        &GSP,
        image_pa,
        None,
        None,
        timeout_us,
        &mut trace.ops_done,
    )
    .map_err(f)?;
    trace.phase = 9;
    let scratch = h.read32(VBIOS_SCRATCH_FRTS_ERR).map_err(f)?;
    let hi = h.read32(PFB_PRI_MMU_WPR2_ADDR_HI).map_err(f)?;
    let lo = h.read32(PFB_PRI_MMU_WPR2_ADDR_LO).map_err(f)?;
    check_frts_result(scratch, hi, lo, frts_offset).map_err(FwsecRunError::Frts)
}

#[cfg(test)]
mod tests {
    use super::super::falcon_prims::{
        FalconHost, CPUCTL_HALTED, CPUCTL_STARTCPU, DEFAULT_TIMEOUT_US, ENGINE_RESET,
        HWCFG2_RESET_READY, REG_CPUCTL, REG_ENGINE, REG_FALCON_RM, REG_HWCFG2,
    };
    use super::super::gsp_bindata::FLCN_DMEM_VA_INVALID;
    use super::super::hs_falcon::REG_DMATRFCMD;
    use super::super::registers::RegisterIo;
    use super::*;
    extern crate std;
    use std::collections::BTreeMap;
    use std::vec::Vec;

    // From `tools/oracle_gsp_hsfalcon.py` (real TU102 headers).
    const GOLDEN_REG_GFW_PLM: u32 = 0x118128;
    const GOLDEN_REG_GFW_BOOT: u32 = 0x118234;
    const GOLDEN_GFW_PLM_READ_LEVEL0: u32 = 0x1;
    const GOLDEN_GFW_BOOT_PROGRESS_MASK: u32 = 0xff;
    const GOLDEN_GFW_BOOT_COMPLETED: u32 = 0xff;
    const GOLDEN_REG_WPR2_LO: u32 = 0x1fa824;
    const GOLDEN_REG_WPR2_HI: u32 = 0x1fa828;
    const GOLDEN_REG_VBIOS_SCRATCH_0E: u32 = 0x1438;

    #[test]
    fn constants_match_the_headers() {
        assert_eq!(REG_GFW_PLM, GOLDEN_REG_GFW_PLM);
        assert_eq!(REG_GFW_BOOT, GOLDEN_REG_GFW_BOOT);
        assert_eq!(GFW_PLM_READ_LEVEL0, GOLDEN_GFW_PLM_READ_LEVEL0);
        assert_eq!(GFW_BOOT_PROGRESS_MASK, GOLDEN_GFW_BOOT_PROGRESS_MASK);
        assert_eq!(GFW_BOOT_PROGRESS_COMPLETED, GOLDEN_GFW_BOOT_COMPLETED);
        assert_eq!(PFB_PRI_MMU_WPR2_ADDR_LO, GOLDEN_REG_WPR2_LO);
        assert_eq!(PFB_PRI_MMU_WPR2_ADDR_HI, GOLDEN_REG_WPR2_HI);
        assert_eq!(VBIOS_SCRATCH_FRTS_ERR, GOLDEN_REG_VBIOS_SCRATCH_0E);
    }

    #[test]
    fn gfw_and_wpr2_predicates() {
        assert!(gfw_boot_completed(0xffff_ff8f, 0x0000_00ff)); // the gpu_unlock log's GFW PLM
        assert!(gfw_boot_completed(0x1, 0xabcd_12ff));
        assert!(!gfw_boot_completed(0xffff_ff8e, 0xff)); // PLM level 0 not lowered
        assert!(!gfw_boot_completed(0x1, 0xfe));
        assert!(!wpr2_up(0));
        assert!(!wpr2_up(0xf)); // only bits below the VAL field
        assert!(wpr2_up(0x3ffb_c000));
    }

    const FRTS: u64 = 0x3f_fae0_0000;

    /// The GSP falcon and the registers around FWSEC-FRTS.
    struct Soc {
        regs: BTreeMap<u32, u32>,
        writes: Vec<(u32, u32)>,
        halted_before: bool,
        wpr2_after_launch: Option<(u32, u32)>,
        scratch_after_launch: u32,
        started: bool,
        delays: u64,
        dma_stuck: bool,
    }

    impl Soc {
        fn healthy() -> Self {
            let mut regs = BTreeMap::new();
            regs.insert(REG_GFW_PLM, 0xffff_ff8f);
            regs.insert(REG_GFW_BOOT, 0xff);
            Self {
                regs,
                writes: Vec::new(),
                halted_before: true,
                wpr2_after_launch: Some(((((FRTS >> 12) as u32) << 4) | 1, 0x03ff_bc00 << 4)),
                scratch_after_launch: 0,
                started: false,
                delays: 0,
                dma_stuck: false,
            }
        }
    }

    impl RegisterIo for Soc {
        fn read32(&mut self, off: u32) -> Result<u32, NvStatus> {
            if off == GSP.base + REG_CPUCTL {
                let halted = if self.started {
                    true
                } else {
                    self.halted_before
                };
                return Ok(if halted { CPUCTL_HALTED } else { 0 });
            }
            if off == GSP.base + REG_HWCFG2 {
                return Ok(HWCFG2_RESET_READY); // ready, scrubbing done, no RISC-V
            }
            if off == GSP.base + REG_DMATRFCMD {
                return Ok(if self.dma_stuck { 1 } else { 2 });
            }
            Ok(*self.regs.get(&off).unwrap_or(&0))
        }

        fn write32(&mut self, off: u32, v: u32) -> Result<(), NvStatus> {
            self.writes.push((off, v));
            if off == GSP.base + REG_CPUCTL && v & CPUCTL_STARTCPU != 0 {
                self.started = true;
                if let Some((lo, hi)) = self.wpr2_after_launch {
                    self.regs.insert(PFB_PRI_MMU_WPR2_ADDR_LO, lo);
                    self.regs.insert(PFB_PRI_MMU_WPR2_ADDR_HI, hi);
                }
                self.regs
                    .insert(VBIOS_SCRATCH_FRTS_ERR, self.scratch_after_launch);
            }
            self.regs.insert(off, v);
            Ok(())
        }
    }

    impl FalconHost for Soc {
        fn delay_us(&mut self, us: u32) {
            self.delays += us as u64;
        }
    }

    fn fwsec() -> BootFromHs {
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

    fn run(s: &mut Soc) -> Result<(), FwsecRunError> {
        run_fwsec_frts(
            s,
            &fwsec(),
            0x1_0000_0000,
            FRTS,
            0x196_00a1,
            DEFAULT_TIMEOUT_US,
        )
    }

    #[test]
    fn healthy_run_resets_launches_and_validates_wpr2() {
        let mut s = Soc::healthy();
        run(&mut s).unwrap();
        assert!(s.started);
        // First device write is the engine reset (after the read-only preconditions).
        assert_eq!(s.writes[0], (GSP.base + REG_ENGINE, ENGINE_RESET));
        assert!(s.writes.contains(&(GSP.base + REG_FALCON_RM, 0x196_00a1)));
        // 247 + 14 DMA blocks were issued.
        assert_eq!(
            s.writes
                .iter()
                .filter(|w| w.0 == GSP.base + REG_DMATRFCMD)
                .count(),
            261
        );
        // The start comes last among the writes.
        assert_eq!(
            *s.writes.last().unwrap(),
            (GSP.base + REG_CPUCTL, CPUCTL_STARTCPU)
        );
    }

    #[test]
    fn preconditions_fail_before_any_write() {
        // GFW boot not completed.
        let mut s = Soc::healthy();
        s.regs.insert(REG_GFW_BOOT, 0x7f);
        assert_eq!(
            run(&mut s),
            Err(FwsecRunError::GfwNotCompleted {
                plm: 0xffff_ff8f,
                gfw_boot: 0x7f
            })
        );
        assert!(s.writes.is_empty());
        // PLM not lowered.
        let mut s = Soc::healthy();
        s.regs.insert(REG_GFW_PLM, 0x8e);
        assert!(matches!(
            run(&mut s),
            Err(FwsecRunError::GfwNotCompleted { .. })
        ));
        assert!(s.writes.is_empty());
        // GSP never halts.
        let mut s = Soc::healthy();
        s.halted_before = false;
        assert_eq!(
            run(&mut s),
            Err(FwsecRunError::GfwDidNotHalt(
                super::super::falcon_prims::TIMEOUT
            ))
        );
        assert!(s.writes.is_empty());
        assert!(s.delays >= GFW_BOOT_COMPLETION_TIMEOUT_US as u64);
        // WPR2 already up: refuse (the stock/reference behaviour), nothing written.
        let mut s = Soc::healthy();
        s.regs.insert(PFB_PRI_MMU_WPR2_ADDR_HI, 0x03ff_bc00 << 4);
        s.regs.insert(PFB_PRI_MMU_WPR2_ADDR_LO, 0x1234_5670);
        assert_eq!(
            run(&mut s),
            Err(FwsecRunError::Wpr2AlreadyUp {
                hi: 0x03ff_bc00 << 4,
                lo: 0x1234_5670
            })
        );
        assert!(s.writes.is_empty());
    }

    #[test]
    fn bad_results_are_reported_after_the_launch() {
        let mut s = Soc::healthy();
        s.scratch_after_launch = 0x0007_0000;
        assert_eq!(
            run(&mut s),
            Err(FwsecRunError::Frts(FrtsFailure::ErrorCode(7)))
        );
        let mut s = Soc::healthy();
        s.wpr2_after_launch = None; // FWSEC "ran" but created no WPR2
        assert_eq!(run(&mut s), Err(FwsecRunError::Frts(FrtsFailure::NoWpr2)));
        let mut s = Soc::healthy();
        s.wpr2_after_launch = Some((0x1234_5670, 0x03ff_bc00 << 4)); // wrong place
        assert!(matches!(
            run(&mut s),
            Err(FwsecRunError::Frts(FrtsFailure::Wpr2Misplaced { .. }))
        ));
    }

    #[test]
    fn a_stuck_dma_stops_the_launch_before_the_cpu_starts() {
        let mut s = Soc::healthy();
        s.dma_stuck = true;
        assert_eq!(
            run(&mut s),
            Err(FwsecRunError::Falcon(super::super::falcon_prims::TIMEOUT))
        );
        assert!(!s.started);
        assert!(!s.writes.iter().any(|w| w.0 == GSP.falcon2_base + 0x210));
    }

    #[test]
    fn the_trace_names_the_phase_and_step_that_timed_out() {
        // A stuck DMA queue fails at plan step 2 (after DisableCtxReq and the TRANSCFG RMW).
        let mut s = Soc::healthy();
        s.dma_stuck = true;
        let mut t = FwsecTrace::default();
        let r = run_fwsec_frts_traced(
            &mut s,
            &fwsec(),
            0x1_0000_0000,
            FRTS,
            1,
            DEFAULT_TIMEOUT_US,
            &mut t,
        );
        assert!(matches!(r, Err(FwsecRunError::Falcon(_))));
        assert_eq!(
            t,
            FwsecTrace {
                phase: 8,
                ops_done: 2
            }
        );
        // A healthy run ends in phase 9 having completed the whole plan.
        let mut s = Soc::healthy();
        let mut t = FwsecTrace::default();
        run_fwsec_frts_traced(
            &mut s,
            &fwsec(),
            0x1_0000_0000,
            FRTS,
            1,
            DEFAULT_TIMEOUT_US,
            &mut t,
        )
        .unwrap();
        assert_eq!(t.phase, 9);
        assert_eq!(t.ops_done, 1061);
        // A GSP that never halts stops in phase 1, before anything is written.
        let mut s = Soc::healthy();
        s.halted_before = false;
        let mut t = FwsecTrace::default();
        assert!(
            run_fwsec_frts_traced(&mut s, &fwsec(), 0, FRTS, 1, DEFAULT_TIMEOUT_US, &mut t)
                .is_err()
        );
        assert_eq!(t.phase, 1);
        assert!(s.writes.is_empty());
    }
}
