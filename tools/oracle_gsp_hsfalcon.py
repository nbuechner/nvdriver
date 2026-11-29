#!/usr/bin/env python3
"""Compiler-exact oracle for src/nvidia/src/gpu/hs_falcon.rs.

Computes the DMATRFCMD words, FBIF TRANSCFG field values and falcon / PKC register offsets used by
kgspExecuteHsFalcon_GA102 (open-gpu-kernel-modules 620.73.04) with the reference's own DRF macros and
the real GA102 register headers, then compares with the GOLDEN_* constants in the Rust tests.
    OPEN_GPU_ROOT=<open-gpu-kernel-modules-620.73.04> python3 tools/oracle_gsp_hsfalcon.py [--print]
"""
import json, os, re, subprocess, sys, tempfile

ROOT = os.environ.get("OPEN_GPU_ROOT", "/home/geodd/open-gpu-kernel-modules")
HERE = os.path.dirname(os.path.abspath(__file__))
RS = [os.path.join(HERE, "..", "src", "nvidia", "src", "gpu", f) for f in ("hs_falcon.rs", "falcon_prims.rs", "fwsec_run.rs")]

C = r'''
#include <stdio.h>
#include <stdint.h>
#include "nvtypes.h"
#include "nvmisc.h"
#include "published/ampere/ga102/dev_falcon_v4.h"
#include "published/ampere/ga102/dev_falcon_second_pri.h"
#include "published/ampere/ga102/dev_fbif_v4.h"
#include "published/ampere/ga102/dev_gsp.h"
#include "published/ampere/ga102/dev_sec_pri.h"
#include "published/ampere/ga102/dev_riscv_pri.h"
#include "published/ampere/ga102/dev_falcon_v4_addendum.h"
#include "published/ampere/ga100/dev_fuse.h"
#include "published/turing/tu102/dev_gc6_island.h"
#include "published/turing/tu102/dev_gc6_island_addendum.h"
#include "published/turing/tu102/dev_fb.h"
#include "published/turing/tu102/dev_bus.h"
#define P(k,v) printf("%s %x\n",k,(unsigned)(v))
int main(void){
  NvU32 dmaCmd = 0;
  dmaCmd = FLD_SET_DRF(_PFALCON, _FALCON_DMATRFCMD, _WRITE, _FALSE, dmaCmd);
  dmaCmd = FLD_SET_DRF(_PFALCON, _FALCON_DMATRFCMD, _SIZE, _256B, dmaCmd);
  dmaCmd = FLD_SET_DRF_NUM(_PFALCON, _FALCON_DMATRFCMD, _CTXDMA, 0, dmaCmd);
  dmaCmd = FLD_SET_DRF(_PFALCON, _FALCON_DMATRFCMD, _IMEM, _TRUE, dmaCmd);
  dmaCmd = FLD_SET_DRF_NUM(_PFALCON, _FALCON_DMATRFCMD, _SEC, 0x1, dmaCmd);
  P("IMEM_CMD", dmaCmd);
  dmaCmd = FLD_SET_DRF(_PFALCON, _FALCON_DMATRFCMD, _IMEM, _FALSE, dmaCmd);
  dmaCmd = FLD_SET_DRF_NUM(_PFALCON, _FALCON_DMATRFCMD, _SEC, 0x0, dmaCmd);
  P("DMEM_CMD", dmaCmd);
  dmaCmd = FLD_SET_DRF(_PFALCON, _FALCON_DMATRFCMD, _SET_DMTAG, _TRUE, dmaCmd);
  P("DMEM_CMD_TAGGED", dmaCmd);
  NvU32 d = 0;
  d = FLD_SET_DRF(_PFALCON, _FBIF_TRANSCFG, _TARGET, _COHERENT_SYSMEM, d);
  d = FLD_SET_DRF(_PFALCON, _FBIF_TRANSCFG, _MEM_TYPE, _PHYSICAL, d);
  P("TRANSCFG_VALUE", d);
  P("TRANSCFG_MASK", DRF_SHIFTMASK(NV_PFALCON_FBIF_TRANSCFG_TARGET) | DRF_SHIFTMASK(NV_PFALCON_FBIF_TRANSCFG_MEM_TYPE));
  P("DMATRFMOFFS_MASK", DRF_SHIFTMASK(NV_PFALCON_FALCON_DMATRFMOFFS_OFFS));
  P("DMATRFBASE1_MASK", DRF_MASK(NV_PFALCON_FALCON_DMATRFBASE1_BASE));
  P("DMATRFCMD_FULL_MASK", DRF_SHIFTMASK(NV_PFALCON_FALCON_DMATRFCMD_FULL));
  P("DMATRFCMD_IDLE_MASK", DRF_SHIFTMASK(NV_PFALCON_FALCON_DMATRFCMD_IDLE));
  P("REG_DMATRFBASE", NV_PFALCON_FALCON_DMATRFBASE); P("REG_DMATRFMOFFS", NV_PFALCON_FALCON_DMATRFMOFFS);
  P("REG_DMATRFCMD", NV_PFALCON_FALCON_DMATRFCMD); P("REG_DMATRFFBOFFS", NV_PFALCON_FALCON_DMATRFFBOFFS);
  P("REG_DMATRFBASE1", NV_PFALCON_FALCON_DMATRFBASE1); P("REG_BOOTVEC", NV_PFALCON_FALCON_BOOTVEC);
  P("REG_MAILBOX0", NV_PFALCON_FALCON_MAILBOX0); P("REG_MAILBOX1", NV_PFALCON_FALCON_MAILBOX1);
  P("REG_BROM_PARAADDR0", NV_PFALCON2_FALCON_BROM_PARAADDR(0)); P("REG_BROM_ENGIDMASK", NV_PFALCON2_FALCON_BROM_ENGIDMASK);
  P("REG_BROM_UCODE_ID", NV_PFALCON2_FALCON_BROM_CURR_UCODE_ID); P("REG_MOD_SEL", NV_PFALCON2_FALCON_MOD_SEL);
  P("MOD_SEL_RSA3K", NV_PFALCON2_FALCON_MOD_SEL_ALGO_RSA3K);
  P("GSP_FALCON2_BASE", NV_FALCON2_GSP_BASE); P("SEC_FALCON2_BASE", NV_FALCON2_SEC_BASE);
  P("REG_FALCON_OS", NV_PFALCON_FALCON_OS); P("REG2_RISCV_CPUCTL", NV_PRISCV_RISCV_CPUCTL);
  P("RISCV_ACTIVE_STAT", DRF_SHIFTMASK(NV_PRISCV_RISCV_CPUCTL_ACTIVE_STAT)); P("BCR_CTRL_BRFETCH", DRF_SHIFTMASK(NV_PRISCV_RISCV_BCR_CTRL_BRFETCH));
  P("BCR_PROGRAMMED", DRF_DEF(_PRISCV_RISCV, _BCR_CTRL, _CORE_SELECT, _RISCV) | DRF_DEF(_PRISCV_RISCV, _BCR_CTRL, _VALID, _TRUE) | DRF_NUM(_PRISCV_RISCV, _BCR_CTRL, _BRFETCH, 1));
  P("REG_FALCON_RM", NV_PFALCON_FALCON_RM); P("REG_CPUCTL", NV_PFALCON_FALCON_CPUCTL); P("REG_DMACTL", NV_PFALCON_FALCON_DMACTL);
  P("REG_HWCFG2", NV_PFALCON_FALCON_HWCFG2); P("REG_CPUCTL_ALIAS", NV_PFALCON_FALCON_CPUCTL_ALIAS);
  P("REG_ENGINE_GSP", NV_PGSP_FALCON_ENGINE - 0x110000u); P("REG_ENGINE_SEC", NV_PSEC_FALCON_ENGINE - 0x840000u);
  P("CPUCTL_STARTCPU", DRF_SHIFTMASK(NV_PFALCON_FALCON_CPUCTL_STARTCPU)); P("CPUCTL_HALTED", DRF_SHIFTMASK(NV_PFALCON_FALCON_CPUCTL_HALTED));
  P("CPUCTL_ALIAS_EN", DRF_SHIFTMASK(NV_PFALCON_FALCON_CPUCTL_ALIAS_EN)); P("CPUCTL_ALIAS_STARTCPU", DRF_SHIFTMASK(NV_PFALCON_FALCON_CPUCTL_ALIAS_STARTCPU));
  P("HWCFG2_RISCV", DRF_SHIFTMASK(NV_PFALCON_FALCON_HWCFG2_RISCV)); P("HWCFG2_MEM_SCRUBBING", DRF_SHIFTMASK(NV_PFALCON_FALCON_HWCFG2_MEM_SCRUBBING));
  P("HWCFG2_RESET_READY", DRF_SHIFTMASK(NV_PFALCON_FALCON_HWCFG2_RESET_READY));
  P("ENGINE_RESET", DRF_SHIFTMASK(NV_PGSP_FALCON_ENGINE_RESET)); P("ENGINE_RESET_SEC", DRF_SHIFTMASK(NV_PSEC_FALCON_ENGINE_RESET));
  P("REG_FBIF_CTL", NV_PFALCON_FBIF_CTL); P("FBIF_CTL_ALLOW", DRF_SHIFTMASK(NV_PFALCON_FBIF_CTL_ALLOW_PHYS_NO_CTX));
  P("REG2_BCR_CTRL", NV_PRISCV_RISCV_BCR_CTRL); P("BCR_CTRL_VALID", DRF_SHIFTMASK(NV_PRISCV_RISCV_BCR_CTRL_VALID));
  P("BCR_CTRL_CORE_SELECT", DRF_SHIFTMASK(NV_PRISCV_RISCV_BCR_CTRL_CORE_SELECT));
  P("FUSE_GSP_UCODE1", NV_FUSE_OPT_FPF_GSP_UCODE1_VERSION); P("FUSE_SEC2_UCODE1", NV_FUSE_OPT_FPF_SEC2_UCODE1_VERSION);
  P("REG_GFW_PLM", NV_PGC6_AON_SECURE_SCRATCH_GROUP_05_PRIV_LEVEL_MASK); P("REG_GFW_BOOT", NV_PGC6_AON_SECURE_SCRATCH_GROUP_05_0_GFW_BOOT);
  P("GFW_PLM_READ_LEVEL0", DRF_SHIFTMASK(NV_PGC6_AON_SECURE_SCRATCH_GROUP_05_PRIV_LEVEL_MASK_READ_PROTECTION_LEVEL0));
  P("GFW_BOOT_PROGRESS_MASK", DRF_SHIFTMASK(NV_PGC6_AON_SECURE_SCRATCH_GROUP_05_0_GFW_BOOT_PROGRESS));
  P("GFW_BOOT_COMPLETED", NV_PGC6_AON_SECURE_SCRATCH_GROUP_05_0_GFW_BOOT_PROGRESS_COMPLETED);
  P("REG_WPR2_LO", NV_PFB_PRI_MMU_WPR2_ADDR_LO); P("REG_WPR2_HI", NV_PFB_PRI_MMU_WPR2_ADDR_HI);
  P("REG_VBIOS_SCRATCH_0E", NV_PBUS_VBIOS_SCRATCH(0x0e));
  return 0;}
'''

def main():
    inc = ["src/common/inc", "src/nvidia/inc/kernel", "src/nvidia/inc", "src/common/inc/swref",
           "src/common/inc/swref/published", "src/common/sdk/nvidia/inc", "src/nvidia/generated"]
    with tempfile.TemporaryDirectory() as d:
        src = os.path.join(d, "p.c"); exe = os.path.join(d, "p")
        open(src, "w").write(C)
        subprocess.run(["gcc", "-w"] + ["-I" + os.path.join(ROOT, i) for i in inc] + ["-o", exe, src], check=True)
        out = subprocess.run([exe], check=True, capture_output=True, text=True).stdout
    c = dict(l.split(" ") for l in out.splitlines())
    if "--print" in sys.argv:
        for k, v in c.items():
            print(k, v)
        return
    golden = dict(re.findall(r'const GOLDEN_(\w+): u32 = (0x[0-9a-f_]+);', "".join(open(f).read() for f in RS)))
    golden = {k: format(int(v.replace("_", ""), 16), "x") for k, v in golden.items()}
    diffs = [{"case": k, "rust": golden.get(k), "c": v} for k, v in c.items() if golden.get(k) != v]
    print(json.dumps({"name": "gsp_hsfalcon_c_parity", "passed": not diffs, "checked": len(c), "diffs": diffs}, indent=2))
    sys.exit(1 if diffs else 0)

main()
