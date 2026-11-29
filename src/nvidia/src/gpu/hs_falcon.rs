//! Launch plan for a boot-from-HS falcon ucode (FWSEC on the GSP falcon, Booter on SEC2).
//!
//! Ported from `kgspExecuteHsFalcon_GA102` and `s_dmaTransfer_GA102`
//! (open-gpu-kernel-modules 620.73.04, `kernel_gsp_falcon_ga102.c`): it applies to GA102 and newer
//! including Ada, where the falcons have `bBootFromHs`. [`launch_ops`] only *describes* the sequence
//! as [`HsOp`]s; nothing here touches hardware. Primitives the reference implements elsewhere
//! (`kflcnReset`, `kflcnDisableCtxReq`, `kflcnStartCpu`, `kflcnWaitForHalt`) appear as symbolic ops
//! and still have to be ported before this can run. Register values are checked against the real
//! GA102 headers by `tools/oracle_gsp_hsfalcon.py`.
use super::gsp_bindata::{BootFromHs, FLCN_DMEM_VA_INVALID};
use nv_rs_abi::NvStatus;

/// `FLCN_BLK_ALIGNMENT` and the `DMATRFCMD.SIZE_256B` transfer size.
pub const BLK: u32 = 256;

/// Falcon engine register bases (absolute BAR0 offsets).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct HsEngine {
    /// `NV_PGSP` / `NV_PSEC` falcon base.
    pub base: u32,
    /// `NV_PGSP_FBIF_BASE` and friends.
    pub fbif_base: u32,
    /// Second PRI block (`NV_FALCON2_*_BASE`): BROM / PKC registers.
    pub falcon2_base: u32,
}

pub const GSP: HsEngine = HsEngine {
    base: 0x0011_0000,
    fbif_base: 0x0011_0600,
    falcon2_base: 0x0011_1000,
};
pub const SEC2: HsEngine = HsEngine {
    base: 0x0084_0000,
    fbif_base: 0x0084_0600,
    falcon2_base: 0x0084_1000,
};

// Offsets relative to `HsEngine::base`.
pub const REG_MAILBOX0: u32 = 0x40;
pub const REG_MAILBOX1: u32 = 0x44;
pub const REG_BOOTVEC: u32 = 0x104;
pub const REG_DMATRFBASE: u32 = 0x110;
pub const REG_DMATRFMOFFS: u32 = 0x114;
pub const REG_DMATRFCMD: u32 = 0x118;
pub const REG_DMATRFFBOFFS: u32 = 0x11c;
pub const REG_DMATRFBASE1: u32 = 0x128;
// Offsets relative to `HsEngine::falcon2_base`.
pub const REG2_MOD_SEL: u32 = 0x180;
pub const REG2_BROM_UCODE_ID: u32 = 0x198;
pub const REG2_BROM_ENGIDMASK: u32 = 0x19c;
pub const REG2_BROM_PARAADDR0: u32 = 0x210;
/// `NV_PFALCON2_FALCON_MOD_SEL_ALGO_RSA3K`.
pub const MOD_SEL_ALGO_RSA3K: u32 = 1;

/// `DMATRFCMD` fields: `SEC` 3:2, `IMEM` 4, `WRITE` 5, `SIZE` 10:8 (`256B` = 6), `CTXDMA` 14:12,
/// `SET_DMTAG` 16.
pub const fn dma_cmd(imem: bool, sec: u32, set_dmtag: bool) -> u32 {
    ((sec & 3) << 2) | ((imem as u32) << 4) | (6 << 8) | ((set_dmtag as u32) << 16)
}
pub const DMATRFCMD_FULL_MASK: u32 = 0x1;
pub const DMATRFCMD_IDLE_MASK: u32 = 0x2;
/// `DMATRFMOFFS.OFFS` is 23:0; `DMATRFBASE1.BASE` is 8:0.
pub const DMATRFMOFFS_MASK: u32 = 0x00ff_ffff;
pub const DMATRFBASE1_MASK: u32 = 0x1ff;
/// `FBIF_TRANSCFG`: `TARGET` 1:0 = `COHERENT_SYSMEM` (1), `MEM_TYPE` 2 = `PHYSICAL`.
pub const TRANSCFG_MASK: u32 = 0x7;
pub const TRANSCFG_COHERENT_SYSMEM_PHYSICAL: u32 = 0x5;

/// One step of the launch. Register offsets are absolute BAR0 offsets.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HsOp {
    /// `kflcnDisableCtxReq_HAL`.
    DisableCtxReq,
    /// `reg = (reg & !mask) | value`.
    ReadModifyWrite {
        reg: u32,
        mask: u32,
        value: u32,
    },
    Write {
        reg: u32,
        value: u32,
    },
    /// Wait until `DMATRFCMD.FULL == 0`.
    PollDmaQueueNotFull,
    /// Wait until `DMATRFCMD.IDLE == 1`.
    PollDmaIdle,
    /// `kflcnStartCpu_HAL`.
    StartCpu,
    /// `kflcnWaitForHalt_HAL(GPU_TIMEOUT_DEFAULT)`.
    WaitForHalt,
}

/// `s_dmaTransfer_GA102`.
fn dma_transfer(
    e: &HsEngine,
    dest: u32,
    mem_off: u32,
    src_pa: u64,
    size: u32,
    cmd: u32,
    sink: &mut dyn FnMut(HsOp),
) {
    sink(HsOp::PollDmaQueueNotFull);
    let base = src_pa >> 8;
    sink(HsOp::Write {
        reg: e.base + REG_DMATRFBASE,
        value: base as u32,
    });
    sink(HsOp::Write {
        reg: e.base + REG_DMATRFBASE1,
        value: ((base >> 32) as u32) & DMATRFBASE1_MASK,
    });
    let (mut dest, mut mem_off, mut done) = (dest, mem_off, 0u32);
    while done < size {
        sink(HsOp::PollDmaQueueNotFull);
        sink(HsOp::Write {
            reg: e.base + REG_DMATRFMOFFS,
            value: dest & DMATRFMOFFS_MASK,
        });
        sink(HsOp::Write {
            reg: e.base + REG_DMATRFFBOFFS,
            value: mem_off,
        });
        sink(HsOp::Write {
            reg: e.base + REG_DMATRFCMD,
            value: cmd,
        });
        done = done.wrapping_add(BLK);
        dest = dest.wrapping_add(BLK);
        mem_off = mem_off.wrapping_add(BLK);
        if done == 0 {
            break; // size would have wrapped; refuse an endless loop
        }
    }
    sink(HsOp::PollDmaIdle);
}

/// `kgspExecuteHsFalcon_GA102` for a ucode image that sits in system memory at `image_pa`.
/// `mailbox0` / `mailbox1` are written before the start when given.
pub fn launch_ops(
    g: &BootFromHs,
    e: &HsEngine,
    image_pa: u64,
    mailbox0: Option<u32>,
    mailbox1: Option<u32>,
    sink: &mut dyn FnMut(HsOp),
) -> Result<(), NvStatus> {
    if g.size == 0 || g.imem_size == 0 || g.dmem_size == 0 {
        return Err(NvStatus::INVALID_ARGUMENT);
    }
    sink(HsOp::DisableCtxReq);
    sink(HsOp::ReadModifyWrite {
        reg: e.fbif_base, // NV_PFALCON_FBIF_TRANSCFG(0)
        mask: TRANSCFG_MASK,
        value: TRANSCFG_COHERENT_SYSMEM_PHYSICAL,
    });
    // IMEM (secure) transfer.
    let src = image_pa
        .wrapping_add(g.code_offset as u64)
        .wrapping_sub(g.imem_va as u64);
    dma_transfer(
        e,
        g.imem_pa,
        g.imem_va,
        src,
        g.imem_size,
        dma_cmd(true, 1, false),
        sink,
    );
    // DMEM transfer; with a valid `dmem_va` the data is tagged and the source is rebased.
    let tagged = g.dmem_va != FLCN_DMEM_VA_INVALID;
    let mut src = image_pa.wrapping_add(g.data_offset as u64);
    let mut mem_off = 0;
    if tagged {
        src = src.wrapping_sub(g.dmem_va as u64);
        mem_off = g.dmem_va;
    }
    dma_transfer(
        e,
        g.dmem_pa,
        mem_off,
        src,
        g.dmem_size,
        dma_cmd(false, 0, tagged),
        sink,
    );
    // `_kgspSetupPkcParams`.
    sink(HsOp::Write {
        reg: e.falcon2_base + REG2_BROM_PARAADDR0,
        value: g.hs_sig_dmem_addr,
    });
    sink(HsOp::Write {
        reg: e.falcon2_base + REG2_BROM_ENGIDMASK,
        value: g.engine_id_mask,
    });
    sink(HsOp::Write {
        reg: e.falcon2_base + REG2_BROM_UCODE_ID,
        value: g.ucode_id & 0xff,
    });
    sink(HsOp::Write {
        reg: e.falcon2_base + REG2_MOD_SEL,
        value: MOD_SEL_ALGO_RSA3K,
    });
    sink(HsOp::Write {
        reg: e.base + REG_BOOTVEC,
        value: g.imem_va,
    });
    if let Some(v) = mailbox0 {
        sink(HsOp::Write {
            reg: e.base + REG_MAILBOX0,
            value: v,
        });
    }
    if let Some(v) = mailbox1 {
        sink(HsOp::Write {
            reg: e.base + REG_MAILBOX1,
            value: v,
        });
    }
    sink(HsOp::StartCpu);
    sink(HsOp::WaitForHalt);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    extern crate std;
    use std::vec::Vec;

    // From `tools/oracle_gsp_hsfalcon.py` (real GA102 headers, the reference's DRF macros).
    const GOLDEN_IMEM_CMD: u32 = 0x614;
    const GOLDEN_DMEM_CMD: u32 = 0x600;
    const GOLDEN_DMEM_CMD_TAGGED: u32 = 0x10600;
    const GOLDEN_TRANSCFG_VALUE: u32 = 0x5;
    const GOLDEN_TRANSCFG_MASK: u32 = 0x7;
    const GOLDEN_DMATRFMOFFS_MASK: u32 = 0xffffff;
    const GOLDEN_DMATRFBASE1_MASK: u32 = 0x1ff;
    const GOLDEN_DMATRFCMD_FULL_MASK: u32 = 0x1;
    const GOLDEN_DMATRFCMD_IDLE_MASK: u32 = 0x2;
    const GOLDEN_REG_DMATRFBASE: u32 = 0x110;
    const GOLDEN_REG_DMATRFMOFFS: u32 = 0x114;
    const GOLDEN_REG_DMATRFCMD: u32 = 0x118;
    const GOLDEN_REG_DMATRFFBOFFS: u32 = 0x11c;
    const GOLDEN_REG_DMATRFBASE1: u32 = 0x128;
    const GOLDEN_REG_BOOTVEC: u32 = 0x104;
    const GOLDEN_REG_MAILBOX0: u32 = 0x40;
    const GOLDEN_REG_MAILBOX1: u32 = 0x44;
    const GOLDEN_REG_BROM_PARAADDR0: u32 = 0x210;
    const GOLDEN_REG_BROM_ENGIDMASK: u32 = 0x19c;
    const GOLDEN_REG_BROM_UCODE_ID: u32 = 0x198;
    const GOLDEN_REG_MOD_SEL: u32 = 0x180;
    const GOLDEN_MOD_SEL_RSA3K: u32 = 0x1;
    const GOLDEN_GSP_FALCON2_BASE: u32 = 0x111000;
    const GOLDEN_SEC_FALCON2_BASE: u32 = 0x841000;

    #[test]
    fn constants_match_the_ga102_headers() {
        assert_eq!(dma_cmd(true, 1, false), GOLDEN_IMEM_CMD);
        assert_eq!(dma_cmd(false, 0, false), GOLDEN_DMEM_CMD);
        assert_eq!(dma_cmd(false, 0, true), GOLDEN_DMEM_CMD_TAGGED);
        assert_eq!(TRANSCFG_COHERENT_SYSMEM_PHYSICAL, GOLDEN_TRANSCFG_VALUE);
        assert_eq!(TRANSCFG_MASK, GOLDEN_TRANSCFG_MASK);
        assert_eq!(DMATRFMOFFS_MASK, GOLDEN_DMATRFMOFFS_MASK);
        assert_eq!(DMATRFBASE1_MASK, GOLDEN_DMATRFBASE1_MASK);
        assert_eq!(DMATRFCMD_FULL_MASK, GOLDEN_DMATRFCMD_FULL_MASK);
        assert_eq!(DMATRFCMD_IDLE_MASK, GOLDEN_DMATRFCMD_IDLE_MASK);
        assert_eq!(REG_DMATRFBASE, GOLDEN_REG_DMATRFBASE);
        assert_eq!(REG_DMATRFMOFFS, GOLDEN_REG_DMATRFMOFFS);
        assert_eq!(REG_DMATRFCMD, GOLDEN_REG_DMATRFCMD);
        assert_eq!(REG_DMATRFFBOFFS, GOLDEN_REG_DMATRFFBOFFS);
        assert_eq!(REG_DMATRFBASE1, GOLDEN_REG_DMATRFBASE1);
        assert_eq!(REG_BOOTVEC, GOLDEN_REG_BOOTVEC);
        assert_eq!(REG_MAILBOX0, GOLDEN_REG_MAILBOX0);
        assert_eq!(REG_MAILBOX1, GOLDEN_REG_MAILBOX1);
        assert_eq!(REG2_BROM_PARAADDR0, GOLDEN_REG_BROM_PARAADDR0);
        assert_eq!(REG2_BROM_ENGIDMASK, GOLDEN_REG_BROM_ENGIDMASK);
        assert_eq!(REG2_BROM_UCODE_ID, GOLDEN_REG_BROM_UCODE_ID);
        assert_eq!(REG2_MOD_SEL, GOLDEN_REG_MOD_SEL);
        assert_eq!(MOD_SEL_ALGO_RSA3K, GOLDEN_MOD_SEL_RSA3K);
        assert_eq!(GSP.falcon2_base, GOLDEN_GSP_FALCON2_BASE);
        assert_eq!(SEC2.falcon2_base, GOLDEN_SEC_FALCON2_BASE);
    }

    fn collect(
        g: &BootFromHs,
        e: &HsEngine,
        pa: u64,
        m0: Option<u32>,
        m1: Option<u32>,
    ) -> Vec<HsOp> {
        let mut v = Vec::new();
        launch_ops(g, e, pa, m0, m1, &mut |o| v.push(o)).unwrap();
        v
    }

    /// FWSEC of the RTX 4060 Ti's VBIOS (measured: imem 0xf700, dmem 0xd80, PKC 0xb24, id 9).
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

    #[test]
    fn fwsec_launch_sequence_has_the_reference_shape() {
        let pa = 0x1_2345_6700u64;
        let ops = collect(&fwsec(), &GSP, pa, None, None);
        assert_eq!(ops[0], HsOp::DisableCtxReq);
        assert_eq!(
            ops[1],
            HsOp::ReadModifyWrite {
                reg: 0x110600,
                mask: 7,
                value: 5
            }
        );
        // IMEM: 0xf700 / 256 = 247 blocks, then DMEM: 0xd80 rounds up to 14 blocks.
        let cmds: Vec<u32> = ops
            .iter()
            .filter_map(|o| match o {
                HsOp::Write { reg, value } if *reg == 0x110000 + REG_DMATRFCMD => Some(*value),
                _ => None,
            })
            .collect();
        assert_eq!(cmds.len(), 247 + 14);
        assert!(cmds[..247].iter().all(|&c| c == 0x614));
        assert!(cmds[247..].iter().all(|&c| c == 0x600));
        // First transfer: base = pa >> 8, block 0 -> imem offset 0.
        assert!(ops.contains(&HsOp::Write {
            reg: 0x110000 + REG_DMATRFBASE,
            value: (pa >> 8) as u32
        }));
        // DMEM source is image + data_offset.
        assert!(ops.contains(&HsOp::Write {
            reg: 0x110000 + REG_DMATRFBASE,
            value: ((pa + 0xf700) >> 8) as u32
        }));
        // Each transfer ends with an idle poll; the last ops are the launch.
        assert_eq!(ops.iter().filter(|o| **o == HsOp::PollDmaIdle).count(), 2);
        let n = ops.len();
        assert_eq!(ops[n - 2], HsOp::StartCpu);
        assert_eq!(ops[n - 1], HsOp::WaitForHalt);
        // PKC parameters and boot vector, in order, right before the (absent) mailboxes.
        assert_eq!(
            &ops[n - 7..n - 2],
            &[
                HsOp::Write {
                    reg: 0x111210,
                    value: 0xb24
                },
                HsOp::Write {
                    reg: 0x11119c,
                    value: 0x400
                },
                HsOp::Write {
                    reg: 0x111198,
                    value: 9
                },
                HsOp::Write {
                    reg: 0x111180,
                    value: 1
                },
                HsOp::Write {
                    reg: 0x110104,
                    value: 0
                },
            ]
        );
    }

    #[test]
    fn block_addresses_advance_by_256_and_offsets_are_masked() {
        let g = BootFromHs {
            imem_size: 600, // 3 blocks (rounded up)
            imem_pa: 0x0100_0100,
            imem_va: 0x200,
            dmem_size: 256,
            ..fwsec()
        };
        let ops = collect(&g, &SEC2, 0x10_0000_0000, Some(0xdead), Some(0xbeef));
        let moffs: Vec<u32> = ops
            .iter()
            .filter_map(|o| match o {
                HsOp::Write { reg, value } if *reg == 0x840000 + REG_DMATRFMOFFS => Some(*value),
                _ => None,
            })
            .collect();
        // dest is masked to 24 bits: 0x0100_0100 -> 0x000100, then +256 each.
        assert_eq!(&moffs[..3], &[0x100, 0x200, 0x300]);
        let fboffs: Vec<u32> = ops
            .iter()
            .filter_map(|o| match o {
                HsOp::Write { reg, value } if *reg == 0x840000 + REG_DMATRFFBOFFS => Some(*value),
                _ => None,
            })
            .collect();
        assert_eq!(&fboffs[..3], &[0x200, 0x300, 0x400]);
        // High address bits: (0x10_0000_0000 >> 8) >> 32 = 0, but with bit 40+ they are masked to 9 bits.
        let hi = collect(&fwsec(), &GSP, 0xff_ffff_ff00_0000, None, None);
        assert!(hi.iter().any(|o| matches!(o, HsOp::Write { reg, value } if *reg == 0x110000 + REG_DMATRFBASE1 && *value <= 0x1ff)));
        // Mailboxes are written when given, in order, before the start.
        let n = ops.len();
        assert_eq!(
            ops[n - 4],
            HsOp::Write {
                reg: 0x840000 + REG_MAILBOX0,
                value: 0xdead
            }
        );
        assert_eq!(
            ops[n - 3],
            HsOp::Write {
                reg: 0x840000 + REG_MAILBOX1,
                value: 0xbeef
            }
        );
    }

    #[test]
    fn tagged_dmem_rebases_the_source_and_sets_dmtag() {
        let g = BootFromHs {
            dmem_va: 0x400,
            ..fwsec()
        };
        let pa = 0x1000_0000u64;
        let ops = collect(&g, &GSP, pa, None, None);
        let last_cmd = ops
            .iter()
            .rev()
            .find_map(|o| match o {
                HsOp::Write { reg, value } if *reg == 0x110000 + REG_DMATRFCMD => Some(*value),
                _ => None,
            })
            .unwrap();
        assert_eq!(last_cmd, 0x10600);
        assert!(ops.contains(&HsOp::Write {
            reg: 0x110000 + REG_DMATRFBASE,
            value: ((pa + 0xf700 - 0x400) >> 8) as u32
        }));
    }

    #[test]
    fn empty_geometry_is_rejected() {
        let mut v = Vec::new();
        let g = BootFromHs {
            dmem_size: 0,
            ..fwsec()
        };
        assert_eq!(
            launch_ops(&g, &GSP, 0, None, None, &mut |o| v.push(o)),
            Err(NvStatus::INVALID_ARGUMENT)
        );
        assert!(v.is_empty());
    }
}
