//! Booter Load / Booter Unload on SEC2, and the complete normal-boot and teardown sequences built on
//! them (`kgspBootstrap_TU102`, `kgspExecuteBooterLoad_TU102`, `kgspExecuteBooterUnloadIfNeeded_TU102`,
//! `kgspTeardown_TU102` of open-gpu-kernel-modules 620.73.04), for GA102-class parts such as Ada.
//!
//! Everything goes through [`FalconHost`]. Nothing here is called from the driver's boot path yet.
//! After a failed or partial boot, [`teardown`] (Booter Unload) is the reference's way to take WPR2
//! down again, so the stock driver can bind afterwards without a PCI reset.
use super::falcon_prims::{
    processor_suspended, program_falcon_os, program_libos_boot_args_addr, reset, reset_into_riscv,
    riscv_active, run_launch, FalconHost, REG_MAILBOX0, REG_MAILBOX1,
};
use super::fwsec::PFB_PRI_MMU_WPR2_ADDR_HI;
use super::fwsec_run::{run_fwsec_frts, wpr2_up, FwsecRunError};
use super::gsp_bindata::BootFromHs;
use super::hs_falcon::{GSP, SEC2};
use nv_rs_abi::NvStatus;

/// `mailbox0 = mailbox1 = 0xFF`: the reference's initial Booter Unload arguments.
pub const UNLOAD_DEFAULT_MAILBOX: u32 = 0xff;
/// `NV_ERR_GENERIC`, returned when Booter leaves a non-zero error code in mailbox0.
const GENERIC: NvStatus = NvStatus(0xffff);
const NOT_READY: NvStatus = NvStatus(0x51);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BooterError {
    /// Register access, reset or launch failed.
    Falcon(NvStatus),
    /// Booter halted but reported an error in `mailbox0`.
    Failed { mailbox0: u32, mailbox1: u32 },
    /// Booter Unload finished with WPR2 still up (`kgspExecuteBooterUnloadIfNeeded`).
    Wpr2StillUp,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum UnloadOutcome {
    /// WPR2 was not up: nothing to do (`skipping executing Booter Unload as WPR2 is not up`).
    Skipped,
    Done,
}

fn split(addr: u64) -> (u32, u32) {
    (addr as u32, (addr >> 32) as u32)
}

/// `s_executeBooterUcode_TU102` after `kflcnReset(SEC2)`: launch with the mailbox arguments, read the
/// mailboxes back after the halt, and treat a non-zero `mailbox0` as failure.
fn execute_booter<H: FalconHost>(
    h: &mut H,
    booter: &BootFromHs,
    image_pa: u64,
    mailbox0: u32,
    mailbox1: u32,
    chip_id0: u32,
    timeout_us: u32,
) -> Result<(), BooterError> {
    reset(h, &SEC2, chip_id0, timeout_us).map_err(BooterError::Falcon)?;
    run_launch(
        h,
        booter,
        &SEC2,
        image_pa,
        Some(mailbox0),
        Some(mailbox1),
        timeout_us,
    )
    .map_err(BooterError::Falcon)?;
    let mb0 = h
        .read32(SEC2.base + REG_MAILBOX0)
        .map_err(BooterError::Falcon)?;
    let mb1 = h
        .read32(SEC2.base + REG_MAILBOX1)
        .map_err(BooterError::Falcon)?;
    if mb0 != 0 {
        return Err(BooterError::Failed {
            mailbox0: mb0,
            mailbox1: mb1,
        });
    }
    Ok(())
}

/// `kgspExecuteBooterLoad_TU102`: `sysmem_addr_of_data` (the WPR metadata for a normal boot) goes
/// to the mailboxes when non-zero.
pub fn run_booter_load<H: FalconHost>(
    h: &mut H,
    booter: &BootFromHs,
    image_pa: u64,
    sysmem_addr_of_data: u64,
    chip_id0: u32,
    timeout_us: u32,
) -> Result<(), BooterError> {
    let (mb0, mb1) = if sysmem_addr_of_data != 0 {
        split(sysmem_addr_of_data)
    } else {
        (0, 0)
    };
    execute_booter(h, booter, image_pa, mb0, mb1, chip_id0, timeout_us)
}

/// `kgspExecuteBooterUnloadIfNeeded_TU102` (normal unload): skipped when WPR2 is down; otherwise
/// Booter Unload runs with mailboxes `0xFF` (or the suspend/resume data address) and WPR2 must be
/// down afterwards.
pub fn run_booter_unload<H: FalconHost>(
    h: &mut H,
    booter: &BootFromHs,
    image_pa: u64,
    sysmem_addr_of_sr_data: u64,
    chip_id0: u32,
    timeout_us: u32,
) -> Result<UnloadOutcome, BooterError> {
    let hi = h
        .read32(PFB_PRI_MMU_WPR2_ADDR_HI)
        .map_err(BooterError::Falcon)?;
    if !wpr2_up(hi) {
        return Ok(UnloadOutcome::Skipped);
    }
    let (mb0, mb1) = if sysmem_addr_of_sr_data != 0 {
        split(sysmem_addr_of_sr_data)
    } else {
        (UNLOAD_DEFAULT_MAILBOX, UNLOAD_DEFAULT_MAILBOX)
    };
    execute_booter(h, booter, image_pa, mb0, mb1, chip_id0, timeout_us)?;
    let hi = h
        .read32(PFB_PRI_MMU_WPR2_ADDR_HI)
        .map_err(BooterError::Falcon)?;
    if wpr2_up(hi) {
        return Err(BooterError::Wpr2StillUp);
    }
    Ok(UnloadOutcome::Done)
}

/// Everything `kgspBootstrap_TU102` needs for a normal boot.
#[derive(Clone, Copy, Debug)]
pub struct BootstrapPlan<'a> {
    pub fwsec: &'a BootFromHs,
    pub fwsec_pa: u64,
    /// `pWprMetaV1->frtsOffset`; 0 means no FRTS region (FWSEC is skipped).
    pub frts_offset: u64,
    pub booter_load: &'a BootFromHs,
    pub booter_load_pa: u64,
    pub wpr_meta_pa: u64,
    pub libos_args_pa: u64,
    /// `pRiscvDesc->appVersion`.
    pub app_version: u32,
    pub chip_id0: u32,
    pub timeout_us: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BootstrapError {
    Fwsec(FwsecRunError),
    Falcon(NvStatus),
    Booter(BooterError),
    /// "Failed to boot GSP": RISC-V is neither active nor suspended after Booter Load.
    NotReady,
}

/// `kgspBootstrap_TU102` for `KGSP_BOOT_MODE_NORMAL`, up to and including the RISC-V start check:
/// FWSEC-FRTS (when there is a FRTS region), reset into RISC-V, LibOS argument mailboxes, Booter
/// Load, `FALCON_OS`, then "RISC-V active or suspended". The status-queue link and the init RPCs
/// follow in the caller.
pub fn bootstrap_normal<H: FalconHost>(
    h: &mut H,
    p: &BootstrapPlan<'_>,
) -> Result<(), BootstrapError> {
    if p.frts_offset != 0 {
        run_fwsec_frts(
            h,
            p.fwsec,
            p.fwsec_pa,
            p.frts_offset,
            p.chip_id0,
            p.timeout_us,
        )
        .map_err(BootstrapError::Fwsec)?;
    }
    reset_into_riscv(h, &GSP, p.timeout_us).map_err(BootstrapError::Falcon)?;
    program_libos_boot_args_addr(h, &GSP, p.libos_args_pa).map_err(BootstrapError::Falcon)?;
    run_booter_load(
        h,
        p.booter_load,
        p.booter_load_pa,
        p.wpr_meta_pa,
        p.chip_id0,
        p.timeout_us,
    )
    .map_err(BootstrapError::Booter)?;
    program_falcon_os(h, &GSP, p.app_version).map_err(BootstrapError::Falcon)?;
    let active = riscv_active(h, &GSP).map_err(BootstrapError::Falcon)?;
    if !active && !processor_suspended(h, &GSP).map_err(BootstrapError::Falcon)? {
        return Err(BootstrapError::NotReady);
    }
    Ok(())
}

/// `kgspTeardown_TU102` without the RPC part: reset the GSP falcon, then Booter Unload if WPR2 is
/// up. (The reference also runs FWSEC-SB to restore the pre-OS apps; that command is not wired
/// here yet.) This is the way back to a state a stock driver accepts.
pub fn teardown<H: FalconHost>(
    h: &mut H,
    booter_unload: &BootFromHs,
    booter_unload_pa: u64,
    chip_id0: u32,
    timeout_us: u32,
) -> Result<UnloadOutcome, BooterError> {
    reset(h, &GSP, chip_id0, timeout_us).map_err(BooterError::Falcon)?;
    run_booter_unload(h, booter_unload, booter_unload_pa, 0, chip_id0, timeout_us)
}

impl From<BooterError> for NvStatus {
    fn from(e: BooterError) -> Self {
        match e {
            BooterError::Falcon(s) => s,
            BooterError::Failed { .. } => GENERIC,
            BooterError::Wpr2StillUp => GENERIC,
        }
    }
}

impl From<BootstrapError> for NvStatus {
    fn from(e: BootstrapError) -> Self {
        match e {
            BootstrapError::Fwsec(_) => GENERIC,
            BootstrapError::Falcon(s) => s,
            BootstrapError::Booter(b) => b.into(),
            BootstrapError::NotReady => NOT_READY,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::falcon_prims::{
        CPUCTL_HALTED, CPUCTL_STARTCPU, DEFAULT_TIMEOUT_US, HWCFG2_RESET_READY, REG2_BCR_CTRL,
        REG2_RISCV_CPUCTL, REG_CPUCTL, REG_ENGINE, REG_FALCON_OS, REG_HWCFG2,
        RISCV_CPUCTL_ACTIVE_STAT,
    };
    use super::super::fwsec::{PFB_PRI_MMU_WPR2_ADDR_LO, VBIOS_SCRATCH_FRTS_ERR};
    use super::super::fwsec_run::{REG_GFW_BOOT, REG_GFW_PLM};
    use super::super::gsp_bindata::FLCN_DMEM_VA_INVALID;
    use super::super::hs_falcon::REG_DMATRFCMD;
    use super::super::registers::RegisterIo;
    use super::*;
    extern crate std;
    use std::collections::BTreeMap;
    use std::vec::Vec;

    const FRTS: u64 = 0x3f_fae0_0000;
    const WPR2_HI: u32 = 0x03ff_bc00 << 4;
    const WPR2_LO: u32 = (((FRTS >> 12) as u32) << 4) | 1;

    #[derive(Clone, Copy, PartialEq, Eq, Debug)]
    enum Which {
        Gsp,
        Sec2,
    }

    /// The GSP and SEC2 falcons with the registers the boot sequence touches.
    struct Soc {
        regs: BTreeMap<u32, u32>,
        writes: Vec<(u32, u32)>,
        started: Vec<Which>,
        /// What Booter Load / Unload leave in SEC2 `mailbox0` (0 = success).
        load_status: u32,
        unload_status: u32,
        /// Does Booter Unload really take WPR2 down?
        unload_clears_wpr2: bool,
        /// Does Booter Load bring RISC-V up?
        load_starts_riscv: bool,
        wpr2_down_initially: bool,
    }

    impl Soc {
        fn new() -> Self {
            let mut regs = BTreeMap::new();
            regs.insert(REG_GFW_PLM, 0xffff_ff8f);
            regs.insert(REG_GFW_BOOT, 0xff);
            Self {
                regs,
                writes: Vec::new(),
                started: Vec::new(),
                load_status: 0,
                unload_status: 0,
                unload_clears_wpr2: true,
                load_starts_riscv: true,
                wpr2_down_initially: true,
            }
        }
        fn which(&self, off: u32) -> Option<(Which, u32)> {
            if (GSP.base..GSP.base + 0x1000).contains(&off) {
                Some((Which::Gsp, off - GSP.base))
            } else if (SEC2.base..SEC2.base + 0x1000).contains(&off) {
                Some((Which::Sec2, off - SEC2.base))
            } else {
                None
            }
        }
        fn mailbox_args(&self) -> (u32, u32) {
            (
                *self.regs.get(&(SEC2.base + REG_MAILBOX0)).unwrap_or(&0),
                *self.regs.get(&(SEC2.base + REG_MAILBOX1)).unwrap_or(&0),
            )
        }
    }

    impl RegisterIo for Soc {
        fn read32(&mut self, off: u32) -> Result<u32, NvStatus> {
            if let Some((_, rel)) = self.which(off) {
                match rel {
                    REG_HWCFG2 => return Ok(HWCFG2_RESET_READY),
                    REG_CPUCTL => return Ok(CPUCTL_HALTED),
                    REG_DMATRFCMD => return Ok(2),
                    _ => {}
                }
            }
            if off == PFB_PRI_MMU_WPR2_ADDR_HI
                && self.wpr2_down_initially
                && !self.regs.contains_key(&off)
            {
                return Ok(0);
            }
            Ok(*self.regs.get(&off).unwrap_or(&0))
        }

        fn write32(&mut self, off: u32, v: u32) -> Result<(), NvStatus> {
            self.writes.push((off, v));
            if let Some((w, rel)) = self.which(off) {
                if rel == REG_CPUCTL && v & CPUCTL_STARTCPU != 0 {
                    self.started.push(w);
                    match w {
                        Which::Gsp => {
                            // FWSEC-FRTS creates WPR2.
                            self.regs.insert(PFB_PRI_MMU_WPR2_ADDR_LO, WPR2_LO);
                            self.regs.insert(PFB_PRI_MMU_WPR2_ADDR_HI, WPR2_HI);
                            self.regs.insert(VBIOS_SCRATCH_FRTS_ERR, 0);
                        }
                        Which::Sec2 => {
                            let (a, _) = self.mailbox_args();
                            if a == UNLOAD_DEFAULT_MAILBOX {
                                self.regs
                                    .insert(SEC2.base + REG_MAILBOX0, self.unload_status);
                                if self.unload_clears_wpr2 {
                                    self.regs.insert(PFB_PRI_MMU_WPR2_ADDR_HI, 0);
                                }
                            } else {
                                self.regs.insert(SEC2.base + REG_MAILBOX0, self.load_status);
                                if self.load_starts_riscv {
                                    self.regs.insert(
                                        GSP.falcon2_base + REG2_RISCV_CPUCTL,
                                        RISCV_CPUCTL_ACTIVE_STAT,
                                    );
                                }
                            }
                        }
                    }
                }
            }
            self.regs.insert(off, v);
            Ok(())
        }
    }

    impl FalconHost for Soc {
        fn delay_us(&mut self, _us: u32) {}
    }

    fn geom(ucode_id: u32) -> BootFromHs {
        BootFromHs {
            size: 0x10500,
            code_offset: 0,
            imem_size: 0x800,
            imem_pa: 0,
            imem_va: 0,
            data_offset: 0x800,
            dmem_size: 0x400,
            dmem_pa: 0,
            dmem_va: FLCN_DMEM_VA_INVALID,
            hs_sig_dmem_addr: 0x20,
            ucode_id,
            engine_id_mask: 0x400,
        }
    }

    fn plan<'a>(fwsec: &'a BootFromHs, booter: &'a BootFromHs) -> BootstrapPlan<'a> {
        BootstrapPlan {
            fwsec,
            fwsec_pa: 0x1_0000_0000,
            frts_offset: FRTS,
            booter_load: booter,
            booter_load_pa: 0x2_0000_0000,
            wpr_meta_pa: 0x7_1234_5000,
            libos_args_pa: 0x3_0000_1000,
            app_version: 0x55,
            chip_id0: 0x196_00a1,
            timeout_us: DEFAULT_TIMEOUT_US,
        }
    }

    fn pos(w: &[(u32, u32)], t: (u32, u32)) -> usize {
        w.iter()
            .position(|x| *x == t)
            .unwrap_or_else(|| panic!("missing write {t:x?}"))
    }

    #[test]
    fn normal_bootstrap_follows_the_reference_order() {
        let (fw, bo) = (geom(9), geom(3));
        let mut s = Soc::new();
        bootstrap_normal(&mut s, &plan(&fw, &bo)).unwrap();
        // Both falcons were started, FWSEC (GSP) first, then Booter Load (SEC2).
        assert_eq!(s.started, [Which::Gsp, Which::Sec2]);
        let w = &s.writes;
        let gsp_engine = GSP.base + REG_ENGINE;
        let first_gsp_start = w
            .iter()
            .position(|x| *x == (GSP.base + REG_CPUCTL, CPUCTL_STARTCPU))
            .unwrap();
        let bcr = pos(w, (GSP.falcon2_base + REG2_BCR_CTRL, 0x111));
        let args0 = pos(w, (GSP.base + REG_MAILBOX0, 0x3_0000_1000u64 as u32));
        let sec2_reset = w
            .iter()
            .position(|x| x.0 == SEC2.base + REG_ENGINE)
            .unwrap();
        let booter_mb0 = pos(w, (SEC2.base + REG_MAILBOX0, 0x1234_5000));
        let os = pos(w, (GSP.base + REG_FALCON_OS, 0x55));
        // FWSEC start < reset into RISC-V (BCR) < LibOS args < SEC2 reset < Booter mailboxes < FALCON_OS.
        assert!(
            first_gsp_start < bcr
                && bcr < args0
                && args0 < sec2_reset
                && sec2_reset < booter_mb0
                && booter_mb0 < os
        );
        // The GSP falcon was reset before FWSEC and again (into RISC-V) afterwards.
        assert_eq!(w.iter().filter(|x| x.0 == gsp_engine).count(), 4);
        // Booter got the WPR meta address in its mailboxes.
        assert!(w.contains(&(SEC2.base + REG_MAILBOX1, 7)));
    }

    #[test]
    fn bootstrap_failure_modes() {
        let (fw, bo) = (geom(9), geom(3));
        // Booter reports an error code.
        let mut s = Soc::new();
        s.load_status = 0x4005;
        assert_eq!(
            bootstrap_normal(&mut s, &plan(&fw, &bo)),
            Err(BootstrapError::Booter(BooterError::Failed {
                mailbox0: 0x4005,
                mailbox1: 7
            }))
        );
        assert!(!s.writes.iter().any(|x| x.0 == GSP.base + REG_FALCON_OS));
        // RISC-V never comes up and is not suspended.
        let mut s = Soc::new();
        s.load_starts_riscv = false;
        assert_eq!(
            bootstrap_normal(&mut s, &plan(&fw, &bo)),
            Err(BootstrapError::NotReady)
        );
        // ... but a suspended processor counts as started.
        let mut s = Soc::new();
        s.load_starts_riscv = false;
        s.regs.insert(GSP.base + REG_MAILBOX0, 0x8000_0000);
        // (the LibOS args write overwrites mailbox0, so model the suspension after it)
        let mut p = plan(&fw, &bo);
        p.libos_args_pa = 0x8000_0000;
        assert_eq!(bootstrap_normal(&mut s, &p), Ok(()));
        // FWSEC precondition failure stops everything before any write.
        let mut s = Soc::new();
        s.regs.insert(REG_GFW_BOOT, 0x10);
        assert!(matches!(
            bootstrap_normal(&mut s, &plan(&fw, &bo)),
            Err(BootstrapError::Fwsec(FwsecRunError::GfwNotCompleted { .. }))
        ));
        assert!(s.writes.is_empty());
        // No FRTS region: FWSEC is skipped and the GSP is started only through Booter.
        let mut s = Soc::new();
        let mut p = plan(&fw, &bo);
        p.frts_offset = 0;
        bootstrap_normal(&mut s, &p).unwrap();
        assert_eq!(s.started, [Which::Sec2]);
    }

    #[test]
    fn booter_unload_is_skipped_without_wpr2_and_clears_it_otherwise() {
        let bo = geom(3);
        let mut s = Soc::new();
        assert_eq!(
            run_booter_unload(&mut s, &bo, 0x2_0000_0000, 0, 1, DEFAULT_TIMEOUT_US),
            Ok(UnloadOutcome::Skipped)
        );
        assert!(s.writes.is_empty());
        let mut s = Soc::new();
        s.regs.insert(PFB_PRI_MMU_WPR2_ADDR_HI, WPR2_HI);
        assert_eq!(
            run_booter_unload(&mut s, &bo, 0x2_0000_0000, 0, 1, DEFAULT_TIMEOUT_US),
            Ok(UnloadOutcome::Done)
        );
        // Mailbox arguments are the reference's 0xFF pair.
        assert!(s.writes.contains(&(SEC2.base + REG_MAILBOX0, 0xff)));
        assert!(s.writes.contains(&(SEC2.base + REG_MAILBOX1, 0xff)));
        assert_eq!(s.regs.get(&PFB_PRI_MMU_WPR2_ADDR_HI), Some(&0));
        // WPR2 still up afterwards, or an error code from Booter.
        let mut s = Soc::new();
        s.regs.insert(PFB_PRI_MMU_WPR2_ADDR_HI, WPR2_HI);
        s.unload_clears_wpr2 = false;
        assert_eq!(
            run_booter_unload(&mut s, &bo, 0x2_0000_0000, 0, 1, DEFAULT_TIMEOUT_US),
            Err(BooterError::Wpr2StillUp)
        );
        let mut s = Soc::new();
        s.regs.insert(PFB_PRI_MMU_WPR2_ADDR_HI, WPR2_HI);
        s.unload_status = 9;
        assert!(matches!(
            run_booter_unload(&mut s, &bo, 0x2_0000_0000, 0, 1, DEFAULT_TIMEOUT_US),
            Err(BooterError::Failed { mailbox0: 9, .. })
        ));
        // A suspend/resume data address replaces the 0xFF defaults.
        let mut s = Soc::new();
        s.regs.insert(PFB_PRI_MMU_WPR2_ADDR_HI, WPR2_HI);
        let _ = run_booter_unload(
            &mut s,
            &bo,
            0x2_0000_0000,
            0x9_0000_2000,
            1,
            DEFAULT_TIMEOUT_US,
        );
        assert!(s.writes.contains(&(SEC2.base + REG_MAILBOX0, 0x0000_2000)));
        assert!(s.writes.contains(&(SEC2.base + REG_MAILBOX1, 9)));
    }

    #[test]
    fn fwsec_only_experiment_can_be_undone_with_booter_unload() {
        // FWSEC-FRTS alone leaves WPR2 up; teardown (GSP reset + Booter Unload) takes it down again.
        let (fw, bo) = (geom(9), geom(3));
        let mut s = Soc::new();
        run_fwsec_frts(&mut s, &fw, 0x1_0000_0000, FRTS, 1, DEFAULT_TIMEOUT_US).unwrap();
        assert_eq!(s.regs.get(&PFB_PRI_MMU_WPR2_ADDR_HI), Some(&WPR2_HI));
        assert_eq!(
            teardown(&mut s, &bo, 0x2_0000_0000, 1, DEFAULT_TIMEOUT_US),
            Ok(UnloadOutcome::Done)
        );
        assert_eq!(s.regs.get(&PFB_PRI_MMU_WPR2_ADDR_HI), Some(&0));
        assert_eq!(s.started, [Which::Gsp, Which::Sec2]);
    }

    #[test]
    fn error_conversions_to_nv_status() {
        assert_eq!(
            NvStatus::from(BooterError::Falcon(NvStatus(0x65))),
            NvStatus(0x65)
        );
        assert_eq!(NvStatus::from(BooterError::Wpr2StillUp), NvStatus(0xffff));
        assert_eq!(NvStatus::from(BootstrapError::NotReady), NvStatus(0x51));
    }
}
