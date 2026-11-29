//! Ada Lovelace (`AD102`–`AD107`, arch `0x19`) pre-GSP SM Speed-Select Tensor Core unlock.
//!
//! NVIDIA artificially halves FP16/BF16-to-FP32 accumulate Tensor Core issue rates on consumer
//! GeForce RTX 40-series GPUs relative to RTX 6000 Ada / L40S via SM Speed-Select registers
//! (`SS0` / `SS1`). Community research (`Zagitta/gpu-unlock`, `JustAResearcher/gpu-unlock-ada`,
//! `miounet11/gpuunlock`) showed that writing full-rate speed selectors before GSP locks
//! `FEAT PLM` restores full FP32-accumulate Tensor Core & `IMLA4` throughput.
//!
//! This module implements a strictly opt-in (`unlock_ada_tensor=1`), PLM-guarded pre-GSP
//! override that:
//! 1. Verifies the target silicon is Ada Lovelace (`NV_PMC_BOOT_42` arch `0x19`).
//! 2. Checks that the feature PLM register permits CPU Level-0 writes before touching `SS0`/`SS1`.
//! 3. Writes `SS0 = 0x8888_8888` and `SS1 = 0x0000_0008` and verifies readback.
//! 4. Never touches non-Ada GPUs or cards where PLM is already locked.
use crate::gpu::registers::RegisterIo;

/// `NV_PMC_BOOT_42` (`0x0000_0a00`) architecture field for Ada Lovelace (`AD10x`).
pub const PMC_BOOT_42: u32 = 0x0000_0a00;
pub const ARCH_ADA_LOVELACE: u32 = 0x19;

/// Ada Lovelace SM Speed-Select (`SS0` / `SS1`) and Feature PLM registers.
///
/// Offsets are those the `gpu_unlock` module uses for AD10x (`GU_FEAT_PLM_OFFSET`,
/// `GU_FEAT_SS0_OFFSET`, `GU_FEAT_SS1_OFFSET`); it logs `ss0=0x88888888 ss1=0x8` read back from
/// them on an unlocked RTX 4060 Ti. Earlier values here (`0x419a00`, `0x419a04`, `0x118040`) did
/// not match and read an unrelated register.
pub const ADA_SM_SPEED_SELECT_0: u32 = 0x0082_381c;
pub const ADA_SM_SPEED_SELECT_1: u32 = 0x0082_3820;
pub const ADA_FEAT_PLM: u32 = 0x0082_3804;

/// Level-0 CPU write-enable bit in NVIDIA Priv Level Mask registers (`WRITE_PROTECTION_LEVEL0`).
pub const PLM_WRITE_LEVEL0_ENABLE: u32 = 1 << 4;

/// Full-rate speed selector values (`Zagitta/gpu-unlock`, `gpu-unlock-ada`):
/// - `SS0 = 0x8888_8888`: full-rate FP16/BF16-to-FP32 Tensor Core issue
/// - `SS1 = 0x0000_0008`: full-rate `IMLA4` issue
pub const SS0_FULL_RATE: u32 = 0x8888_8888;
pub const SS1_FULL_RATE: u32 = 0x0000_0008;

/// Outcome of the pre-GSP Ada Lovelace Tensor Core speed-select unlock attempt.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AdaUnlockStatus {
    /// Successfully wrote and verified full-rate `SS0`/`SS1`.
    Unlocked {
        ss0_before: u32,
        ss0_after: u32,
        ss1_before: u32,
        ss1_after: u32,
    },
    /// Speed selectors were already at full-rate values.
    AlreadyUnlocked,
    /// Feature PLM blocks Level-0 writes and the speed selectors are not at full rate. Carries the
    /// values that were read (nothing was written).
    PlmLocked { plm: u32, ss0: u32, ss1: u32 },
    /// GPU is not Ada Lovelace (`arch != 0x19`).
    UnsupportedArch { arch: u32 },
    /// MMIO read/write failed or returned a PRI bus fault (`0xbadfxxxx` / `0xffffffff`).
    BusError,
}

#[inline]
const fn is_bad_read(v: u32) -> bool {
    v == u32::MAX || (v & 0xfff0_0000) == 0xbad0_0000
}

/// Returns `true` when `boot42` identifies Ada Lovelace (`AD102`–`AD107`, arch `0x19`).
#[inline]
pub const fn is_ada_lovelace(boot42: u32) -> bool {
    ((boot42 >> 24) & 0x3f) == ARCH_ADA_LOVELACE
}

/// Attempts the pre-GSP Ada Lovelace SM Speed-Select unlock on `regs`.
///
/// Safe to call unconditionally during early PCI probe when `unlock_ada_tensor=1`:
/// non-Ada GPUs return `UnsupportedArch` with zero register writes, and locked GPUs
/// return `PlmLocked` with zero writes.
pub fn try_unlock_ada_tensor<R: RegisterIo>(regs: &mut R) -> AdaUnlockStatus {
    let Ok(boot42) = regs.read32(PMC_BOOT_42) else {
        return AdaUnlockStatus::BusError;
    };
    if is_bad_read(boot42) {
        return AdaUnlockStatus::BusError;
    }
    let arch = (boot42 >> 24) & 0x3f;
    if arch != ARCH_ADA_LOVELACE {
        return AdaUnlockStatus::UnsupportedArch { arch };
    }

    let Ok(plm) = regs.read32(ADA_FEAT_PLM) else {
        return AdaUnlockStatus::BusError;
    };
    if is_bad_read(plm) {
        return AdaUnlockStatus::BusError;
    }
    let (Ok(ss0_before), Ok(ss1_before)) = (
        regs.read32(ADA_SM_SPEED_SELECT_0),
        regs.read32(ADA_SM_SPEED_SELECT_1),
    ) else {
        return AdaUnlockStatus::BusError;
    };
    if is_bad_read(ss0_before) || is_bad_read(ss1_before) {
        return AdaUnlockStatus::BusError;
    }
    // Full rate already (e.g. applied by `gpu_unlock` before any driver loaded): done, regardless
    // of the PLM, which the GSP may have locked again since.
    if ss0_before == SS0_FULL_RATE && ss1_before == SS1_FULL_RATE {
        return AdaUnlockStatus::AlreadyUnlocked;
    }
    if (plm & PLM_WRITE_LEVEL0_ENABLE) == 0 {
        return AdaUnlockStatus::PlmLocked {
            plm,
            ss0: ss0_before,
            ss1: ss1_before,
        };
    }

    if regs.write32(ADA_SM_SPEED_SELECT_0, SS0_FULL_RATE).is_err()
        || regs.write32(ADA_SM_SPEED_SELECT_1, SS1_FULL_RATE).is_err()
    {
        return AdaUnlockStatus::BusError;
    }

    let (Ok(ss0_after), Ok(ss1_after)) = (
        regs.read32(ADA_SM_SPEED_SELECT_0),
        regs.read32(ADA_SM_SPEED_SELECT_1),
    ) else {
        return AdaUnlockStatus::BusError;
    };
    if ss0_after != SS0_FULL_RATE || ss1_after != SS1_FULL_RATE {
        return AdaUnlockStatus::PlmLocked {
            plm,
            ss0: ss0_after,
            ss1: ss1_after,
        };
    }

    AdaUnlockStatus::Unlocked {
        ss0_before,
        ss0_after,
        ss1_before,
        ss1_after,
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use nv_rs_abi::NvStatus;
    use std::collections::BTreeMap;

    struct MockRegs {
        map: BTreeMap<u32, u32>,
        writes: usize,
    }

    impl RegisterIo for MockRegs {
        fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
            Ok(*self.map.get(&offset).unwrap_or(&0))
        }
        fn write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
            self.writes += 1;
            self.map.insert(offset, value);
            Ok(())
        }
    }

    #[test]
    fn skips_non_ada_with_zero_writes() {
        let mut regs = MockRegs {
            map: BTreeMap::new(),
            writes: 0,
        };
        regs.map.insert(PMC_BOOT_42, 0x1400_00a1); // GV100
        assert_eq!(
            try_unlock_ada_tensor(&mut regs),
            AdaUnlockStatus::UnsupportedArch { arch: 0x14 }
        );
        assert_eq!(regs.writes, 0);
    }

    #[test]
    fn respects_plm_lock_with_zero_writes() {
        let mut regs = MockRegs {
            map: BTreeMap::new(),
            writes: 0,
        };
        regs.map.insert(PMC_BOOT_42, 0x1920_00a1); // AD102
        regs.map.insert(ADA_FEAT_PLM, 0x0000_008f); // Level-3 only (bit 4 clear)
        assert_eq!(
            try_unlock_ada_tensor(&mut regs),
            AdaUnlockStatus::PlmLocked {
                plm: 0x8f,
                ss0: 0,
                ss1: 0
            }
        );
        assert_eq!(regs.writes, 0);
    }

    #[test]
    fn detects_existing_unlock_even_when_plm_is_locked() {
        // gpu_unlock leaves SS0/SS1 at full rate; the GSP may have locked the PLM again since.
        let mut regs = MockRegs {
            map: BTreeMap::new(),
            writes: 0,
        };
        regs.map.insert(PMC_BOOT_42, 0x1960_00a1); // AD106
        regs.map.insert(ADA_FEAT_PLM, 0xffff_ff8f); // bit 4 clear
        regs.map.insert(ADA_SM_SPEED_SELECT_0, 0x8888_8888);
        regs.map.insert(ADA_SM_SPEED_SELECT_1, 0x0000_0008);
        assert_eq!(
            try_unlock_ada_tensor(&mut regs),
            AdaUnlockStatus::AlreadyUnlocked
        );
        assert_eq!(regs.writes, 0);
    }

    #[test]
    fn locked_report_carries_the_capped_values() {
        // SS0/SS1 are what gpu_unlock logs for an RTX 4060 Ti before its unlock; the PLM value is
        // synthetic (gpu_unlock's `plm=0xffffff8f` is the GFW PLM, a different register).
        let mut regs = MockRegs {
            map: BTreeMap::new(),
            writes: 0,
        };
        regs.map.insert(PMC_BOOT_42, 0x1960_00a1);
        regs.map.insert(ADA_FEAT_PLM, 0xffff_ff8f);
        regs.map.insert(ADA_SM_SPEED_SELECT_0, 0x2351_5046);
        regs.map.insert(ADA_SM_SPEED_SELECT_1, 0x6);
        assert_eq!(
            try_unlock_ada_tensor(&mut regs),
            AdaUnlockStatus::PlmLocked {
                plm: 0xffff_ff8f,
                ss0: 0x2351_5046,
                ss1: 6
            }
        );
        assert_eq!(regs.writes, 0);
    }

    #[test]
    fn unlocks_ad102_when_level0_writable() {
        let mut regs = MockRegs {
            map: BTreeMap::new(),
            writes: 0,
        };
        regs.map.insert(PMC_BOOT_42, 0x1920_00a1); // AD102
        regs.map.insert(ADA_FEAT_PLM, 0x0000_00ff); // Level-0 writable
        regs.map.insert(ADA_SM_SPEED_SELECT_0, 0x4444_4444);
        regs.map.insert(ADA_SM_SPEED_SELECT_1, 0x0000_0004);
        assert_eq!(
            try_unlock_ada_tensor(&mut regs),
            AdaUnlockStatus::Unlocked {
                ss0_before: 0x4444_4444,
                ss0_after: SS0_FULL_RATE,
                ss1_before: 0x0000_0004,
                ss1_after: SS1_FULL_RATE,
            }
        );
        assert_eq!(
            try_unlock_ada_tensor(&mut regs),
            AdaUnlockStatus::AlreadyUnlocked
        );
    }
}
