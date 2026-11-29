# AD106 (RTX 4060 Ti) GSP-RM boot: live result and gap analysis

Host: kernel 7.3.6, GPU 0000:0b:00.0, firmware `/lib/firmware/nvidia/620.73.04/gsp_ga10x.bin`.
Reference: NVIDIA/open-gpu-kernel-modules tag `620.73.04` (`kernel_gsp.c`,
`arch/turing/kernel_gsp_tu102.c`, shared by GA10x/AD10x). Static comparison only; no REA of the
closed driver was possible in this session.

## Live result (bringup=1, first open)

| Note | Value | Meaning |
|---|---|---|
| `47530002` | 5 | Ad10x firmware family selected |
| `47530001` | 1 | stage 1 entered |
| `47530003` | `0x0116e898` | firmware loaded, 18,278,552 bytes = file size |
| `47530001` | 2 | `prepare_gsp_boot` OK, `GspFwWprMeta` written |
| (none) | | stage 3 never reached: `open()` returned `ETIMEDOUT` |

The stock driver rebound cleanly afterwards (`nvidia-smi` healthy); no oops, no hung tasks.

## What changed to get this far

`nvidia/620.73.04/` firmware path, `.fwversion` check accepting 620.73.04
(it previously compared against 580.178.04 even under the 620 ABI). `tools/oracle_gsp_620.py`
passes 19/19 against the 620.73.04 headers.

## Why the boot times out (expected, not a tuning problem)

Reference sequence (`kgspBootstrap_TU102`), and what `execute_gsp_boot` /
`boot_gsp_rm` (`src/nvidia/kernel/gsp_bringup.rs`) do today:

| Reference step | Repo |
|---|---|
| `kgspCreateRadix3`: copy GSP-RM image into sysmem, build 3-level radix tables | **missing** (layout size only; image never written to DMA) |
| signature copied to sysmem | **missing** (`signature_dma` aliases the msgq buffer) |
| `kvbiosExecuteFwsecFrts`: run VBIOS FWSEC on the GSP falcon to create WPR2/FRTS | **missing** |
| `kflcnResetIntoRiscv` | **missing** |
| `kgspProgramLibosBootArgsAddr` with a real `LibosMemoryRegionInitArgument` array | partial: address register is written but points at the WPR meta, not LibOS args |
| `kgspExecuteBooterLoad`: SEC2 Booter ucode (`ucodes_ga10x.bin`) loads GSP-RM into WPR2 and starts RISC-V | **missing** (`ucodes_*.bin` is not read anywhere) |
| write `NV_PFALCON_FALCON_OS`, check RISC-V active | written, never checked |
| `kgspSendInitRpcs`: real `GSP_SET_SYSTEM_INFO` + `SET_REGISTRY` payloads over a shared message queue | 16/8 zero bytes; queue memory not handed to GSP |

`radix3_elf_dma`, `bootloader_dma`, `signature_dma` and `crash_report_dma` in the kernel boot config
all alias the cmdq/msgq buffers. The existing "Boot-to-CUDA" tests run against a mock BAR0 that
answers the poll loop, so they cannot catch this. The GSP is never started, so the timeout is the
correct outcome.

## Port progress (offline-verified building blocks, not yet wired into `boot_gsp_rm`)

| Step | Status | Evidence |
|---|---|---|
| 1. radix3 page tables (`GspRadix3Layout::build_tables/build`) | done | byte-exact vs transliteration of `kgspCreateRadix3`, table walk, chunked allocation |
| 4. shared queue layout, `GSP_ARGUMENTS_CACHED`, LibOS init args, log regions (`gsp_init_args.rs`) | done | bytes match the real 620.73.04 C structs (`tools/oracle_gsp_init_args.py`, 2/2) |
| wiring into `boot_gsp_rm` (2 MiB DMA chunks for the image, tables, signature, shared queue, args, logs, LibOS args; un-aliased the boot config) | done; **live-verified on AD106** (all ~19 MB of coherent DMA allocated, tables written, boot reached stage 2, then `ETIMEDOUT` as expected) | builds; `check_kernel_module.py` passes (largest stack 1000, no GOT); note `47530006` = `(chunks << 16) \| pt_pages` read `0x0009000b` live (9 chunks, 11 table pages), matching the offline layout |
| 2. FWSEC-FRTS, 3. SEC2 Booter Load, 5. real RPC payloads | open | hardware-dependent |

## Work needed for a real Ada boot

1. Radix3 build + image/signature copy into sysmem DMA.
2. FWSEC-FRTS from the VBIOS (needs a VBIOS image reader and falcon DMA loader).
3. SEC2 Booter Load from `ucodes_ga10x.bin` (bindata parsing, SEC2 falcon DMA load, mailbox args).
4. LibOS init args, log buffers, shared message queue memory layout.
5. Real system-info and registry RPC payloads.
6. Only then, tune polling and handle crash/hang dumps.

Each item should go through the AGENTS.md REA-first loop against the closed driver before more live attempts.

## Corrections and findings (later session)

- **Booter does not come from `ucodes_ga10x.bin`.** The Booter Load/Unload and `GspRmBoot` ucodes are
  compiled into NVIDIA's kernel module as compressed bindata (`g_bindata_kgspGetBinArchive*_AD102.c`).
  `ucodes_*.bin` is opaque to the kernel RM: it is mapped with a second radix3 and passed to the GSP in
  `GSP_ARGUMENTS_CACHED.bindataArgs` (still to do; needs the `nvidia/620.73.04/ucodes_ga10x.bin` file).
- `tools/extract_gsp_bindata.py` inflates those blobs from the open sources into
  `gsp_boot_<chip>.bin` (24 entries for AD102, sizes verified); `gsp_bindata.rs` parses it and
  implements `s_allocateUcodeFromBinArchive` / `s_patchBooterUcodeSignature` for the direct-boot path
  (DBG/PROD selection, fuse-version signature choice, descriptor fields).
  `tools/oracle_gsp_booter.py` (independent Python) matches all 16 (kind, DBG/PROD, fuse) images.
- **gpu_unlock** (the owner's DKMS module, `gpu_unlock.targets=all`) is loaded on this host. It runs at
  boot while no driver is bound, performs GFW wait, FWSEC-FRTS and a Booter run on this exact AD106,
  then an FLR, leaving WPR2 down, so `nvidia_rs` starts from the same clean state the reference
  driver expects. It is not needed to boot `nvidia_rs`. After suspend it re-unlocks only when the bound
  driver is named `nvidia`.
- **bindataArgs wired (offline-verified, not yet run live):** `boot_gsp_rm` also loads
  `nvidia/620.73.04/ucodes_ga10x.bin` (53.5 MiB), maps it with a second radix3 (27 chunks, shared
  48-chunk budget) and reports it in `GSP_ARGUMENTS_CACHED.bindataArgs`; a missing file is fatal, as in
  `osinit.c`. New note `47530007` = `(chunks << 16) | pt_pages` (expect `0x001b001d`: 27 chunks, 29 table pages).
  **Live-verified on AD106:** note `47530007` read `0x001b001d` (27 chunks, 29 table pages); the ~75 MB of 32-bit-mask coherent DMA was allocated; the boot still reaches stage 2 and times out as expected.
- `tools/live_ad106_bringup0.sh` accepts `UNLOCK_CHECK=1` (insmod with `unlock_ada_tensor=1`), so the
  next live run also logs whether the `gpu_unlock` unlock survived.
- **`unlock_ada_tensor` used wrong register addresses** (pre-existing in c69af41). It read `0x118040` /
  `0x419a00` / `0x419a04`; `gpu_unlock`'s AD10x recipe uses FEAT_PLM `0x823804`, SS0 `0x82381c`,
  SS1 `0x823820` (it logs `ss0=0x23515046 ss1=0x6` capped and `0x88888888`/`0x8` unlocked on this
  4060 Ti). The first live check (`status=3 plm=0x8`) therefore said nothing about the unlock.
  Fixed; the check now reads first and reports `AlreadyUnlocked` from the SS values even if the PLM
  was locked again, and `PlmLocked` carries the values read. No write happens unless the corrected PLM
  register permits Level-0 writes.
- **FWSEC command logic ported (offline-verified; the VBIOS parsing is not done yet):** `fwsec.rs` has
  the FRTS/SB command encoders (48-byte `FWSECLIC_FRTS_CMD`), `s_vbiosPatchInterfaceData` (faithful,
  including the last-entry bounds quirk; it refuses one out-of-bounds copy the reference would make),
  the fuse-version signature offset selection, and the post-run checks (`VBIOS_SCRATCH(0x0e)` error code,
  WPR2 HI non-zero, WPR2 LO == `frtsOffset >> 12`). `tools/oracle_gsp_fwsec.py` compiles the real C
  structs plus transliterations of the reference functions: 9/9 cases match. Still to do for FWSEC:
  read the VBIOS image, find the FWSEC ucode through the BIT falcon-ucode table and parse its descriptor
  (`pFwsecUcode`), then load/run it on the GSP falcon (hardware step).
- **FWSEC discovery in the VBIOS ported and verified on this card's ROM:** `vbios_fwsec.rs` walks the ROM
  image chain (`s_locateExpansionRoms`, incl. the `VN`/`NPDS` signatures and the NPDE last-image override),
  finds the BIT header, follows the falcon-data token to the ucode table, selects the FWSEC entry
  (`0x85` prod / `0x45` debug), parses the V3 descriptor and applies the reference's bounds checks. V2
  (Turing/GA100) is parsed but reported unsupported; IFR-prefixed ROMs return NOT_SUPPORTED.
  On the 4060 Ti's PROM dump (4 images, `expansionRomOffset 0x16200`, 0x9b200 bytes) the FWSEC image is at
  ROM offset `0x46c58`, 0x10500 bytes, IMEM 0xf700 / DMEM 0xd80, PKC 0xb24, interface 0x1c, ucode id 9,
  2 signatures (versions 0x3). All 19 fields match `tools/oracle_gsp_vbios.py` (independent Python), and
  agree with gpu_unlock's `version=3`. The ROM is read from the PROM window (BAR0+0x300000), not
  sysfs: sysfs returns only the first image. ROM dumps are device data and are not committed.
- **Correction (Booter boot type):** earlier text said the Booter *direct* boot path covers "Turing through
  Ada". It does not: `bBootFromHs` is TRUE for the GSP and SEC2 falcons on GA102 and newer
  (`kernel_gsp_ga102.c:79`, `kernel_sec2_ga102.c:49`), so Ada uses the boot-from-HS fields, like FWSEC.
  `BooterUcodeInfo::boot_from_hs()` provides them (`codeOffset = imemVa = appCodeOffset`,
  `imemSize = appCodeSize`, `dmemVa` invalid, `hsSigDmemAddr = patchLoc - dataOffset`).
- **HS falcon launch plan ported (offline-verified):** `hs_falcon.rs` follows `kgspExecuteHsFalcon_GA102` /
  `s_dmaTransfer_GA102`: FBIF TRANSCFG(0) coherent-sysmem/physical, secure IMEM DMA (`0x614`), DMEM DMA
  (`0x600`, tagged `0x10600`), 256-byte blocks, PKC/BROM parameters (RSA3K), BOOTVEC, mailboxes, start,
  wait for halt. It emits symbolic ops; the primitives `kflcnReset`, `kflcnDisableCtxReq`,
  `kflcnStartCpu`, `kflcnWaitForHalt` and the fuse-version read still have to be ported before it can
  run. `tools/oracle_gsp_hsfalcon.py`: 24/24 register/command values match the real GA102 headers.
  For this card FWSEC launches with imem 0xf700 (247 blocks) + dmem 0xd80 (14 blocks).
- **gpu_unlock** on this host was updated to 3.0.0-beta (reboot pending); see the session notes.
- **Falcon primitives ported (model-tested):** `falcon_prims.rs` has `kflcnReset` for GA102-class falcons
  (pre-reset wait on `HWCFG2.RESET_READY` with the 150 us non-fatal timeout, the `FALCON_ENGINE` reset pulse
  with 10 propagation reads per edge, scrubbing wait, switch-to-falcon through `BCR_CTRL`, `FALCON_RM` =
  chip id), `kflcnDisableCtxReq`, `kflcnStartCpu` (alias register when `ALIAS_EN`), `kflcnWaitForHalt`,
  `read_ucode_fuse_version` (highest set bit index + 1 of the FPF register; `gpu_unlock` logs `fuse=0x1`
  for this card, which selects the second FWSEC signature) and `run_ops` for `HsOp` plans. They go
  through a `FalconHost` trait and are tested against a model falcon (10 tests); 47/47 register and field
  constants match the real headers (`tools/oracle_gsp_hsfalcon.py`).
- **FWSEC preparation wired into `boot_gsp_rm` (not executed):** after the WPR metadata is built, the driver
  reads the PROM window (BAR0 + 0x300000, read-only), parses FWSEC, picks the signature from the fuse
  version, patches the FRTS command (offset from `GspFwWprMeta.frts_offset`, refused if 0) and the
  signature into a copy of the image, stores it in DMA memory, and counts the planned launch operations.
  Informational only: new note `47530008` = op count (expected 261 DMA blocks' worth) or
  `0x80000000 | errno`. No falcon register is written by this step.

## FWSEC-FRTS: ready for a go/no-go decision (nothing in the driver executes it)

`fwsec_run::run_fwsec_frts` implements the reference order for a normal boot (`kgspBootstrap_TU102`,
GA102-class): wait for the GSP falcon to halt after GFW boot (<= 2.05 s), require `GFW_BOOT` progress `0xff`
with the scratch PLM read-level-0 enabled, require WPR2 down, `kflcnReset(GSP)`, launch FWSEC (1 secure IMEM
DMA of 247 blocks + 1 DMEM DMA of 14 blocks, PKC/RSA3K parameters, BOOTVEC, start, wait for halt), then
check `VBIOS_SCRATCH(0x0e)[31:16] == 0`, `WPR2_ADDR_HI != 0` and `WPR2_ADDR_LO == frtsOffset >> 12`. The
preconditions fail before any register write. Model-tested (6 tests); constants match the real headers
(55/55). It is **not** called from `boot_gsp_rm`.

What a real run does to the machine, from the reference and from the `gpu_unlock` log on this card:
- A successful FRTS **leaves WPR2 up** (e.g. `0x3ffae00..0x3ffbc00`). The stock driver then logs
  "unexpected WPR2 already up, cannot proceed with booting GSP" and refuses to bind. `gpu_unlock` clears
  this state with a PCI FLR at the end of every boot (`post_wpr2=0x1ffffe00:0x0`), and the reference
  teardown uses Booter Unload (+ FWSEC-SB). We have neither a tested FLR nor Booter Unload wired.
- So a FRTS-only experiment needs a recovery step before the stock driver is restored: an FLR (what
  `gpu_unlock` does; AGENTS.md forbids resets only on geodd03's V100s), or a reboot.
- The new live evidence needed before running anything: note `47530008` and the PROM read from the next
  first-open run (read-only), and `gpu_unlock` 3.0.0's handoff state after the pending reboot.

## Booter and the complete normal-boot / teardown sequences (offline, model-tested)

- `booter_run.rs` ports `kgspExecuteBooterLoad_TU102` (SEC2 reset, HS launch with the WPR-meta address in the
  mailboxes, `mailbox0 != 0` is failure) and `kgspExecuteBooterUnloadIfNeeded_TU102` (skipped when WPR2 is
  down; mailboxes `0xFF`; WPR2 must be down afterwards). `bootstrap_normal` follows `kgspBootstrap_TU102`:
  FWSEC-FRTS (when `frtsOffset != 0`), `kflcnResetIntoRiscv_GA102` (BCR = `0x111`), LibOS-args mailboxes,
  Booter Load, `FALCON_OS = appVersion`, then "RISC-V active or processor suspended". `teardown` = GSP reset +
  Booter Unload. Model tests include **an FWSEC-only run undone by `teardown`, which takes WPR2 down again**
  (no FLR needed in the model; on hardware this is what stage A of the plan relies on).
- The WPR metadata now takes the bootloader code/data/manifest offsets from the GSP-RM boot ucode
  descriptor (`monitorCodeOffset`, `monitorDataOffset`, `manifestOffset`) and `sizeOfBootloader` is the whole
  `GspRmBoot` image (36,864 bytes on AD102). `RiscvUcodeDesc` parses the 84-byte V5 descriptor (real values:
  manifest 0/2048, monitor data 2048/16384, monitor code 18432/10496, `appVersion` 0, `fbReservedSize`
  36864). The kernel still passes zeros and the 64 KiB placeholder until the `gsp_boot_<chip>.bin`
  container is loaded through `request_firmware` (next step).
- Oracle: 60/60 register and field constants match the real headers.

## Boot container in the kernel and the opt-in stage A (built; not run)

- `boot_gsp_rm` loads `nvidia-rs/620.73.04/gsp_boot_<chip>.bin` (written locally by
  `tools/extract_gsp_bindata.py`; installed for AD102 at `/lib/firmware/nvidia-rs/620.73.04/`). With it, the
  bootloader buffer is the real GspRmBoot image (note `4753000e` = its size) and the WPR metadata gets its
  code/data/manifest offsets; Booter Load and Unload are prepared (images in DMA, signature chosen by the
  SEC2 fuse version; note `4753000f` = 1). Without the file, the old placeholder path is kept.
- New module parameter **`fwsec_stage`** (default 0, DANGEROUS): `1` runs stage A on first open - FWSEC-FRTS,
  note the WPR2 state, the reference teardown (GSP reset + Booter Unload), note the WPR2 state again, then
  the open fails with ECANCELED. Notes: `4753000a` FWSEC result (`0xffffffff` = about to run, `0` = ok),
  `4753000b` WPR2_ADDR_HI after FWSEC, `4753000c` teardown result (`0xffffffff` about to run, `0` done,
  `1` skipped), `4753000d` WPR2_ADDR_HI after teardown. It refuses (EINVAL, nothing touched) unless the
  FWSEC image, both Booters and an Ad10x part are all ready.
- Kernel checker passes (largest stack 1000, no GOT). To get there: prepared geometries and the boot
  addresses live in the heap `BootMem`, the stage logic is one `#[inline(never)]` function, and name lookups
  in the container compare byte by byte.

## Live results: first open with the boot container (read-only, `fwsec_stage=0`)

- `4753000e = 0x9000`: the real 36,864-byte GspRmBoot image was loaded as the bootloader.
- `47530008 = 0x425` (1061): FWSEC was prepared on the real card - PROM read, ROM chain/BIT/ucode-table parse, SEC
  fuse-based signature selection, FRTS command patched (so `GspFwWprMeta.frts_offset` is populated). 1061 =
  2 setup + 992 (secure IMEM: 247 blocks) + 60 (DMEM: 14 blocks) + 7 (PKC x4, BOOTVEC, start, halt wait).
- `4753000f = 1`: Booter Load and Unload prepared (images in DMA, signatures patched for the SEC2 fuse version).
- The Ada unlock check returned `status=5` (bus error): the feature registers fault when read from the host in
  this state (right after the stock driver released the card), so the check cannot confirm the unlock here; the
  `gpu_unlock` boot log is the evidence for that.
- New `fwsec_stage=2`: read-only probe of the stage-A preconditions (notes `47530010..15`: GSP CPUCTL, GFW PLM,
  GFW_BOOT, WPR2 HI/LO, fuse versions); writes nothing.

## Live results: precondition probe and stage A (first falcon execution)

- **Probe (`fwsec_stage=2`, zero writes):** GSP CPUCTL `0x10` (halted), GFW PLM `0x8b8f` (level-0 readable),
  GFW_BOOT `0x3ff` (progress `0xff`, completed), WPR2 HI `0`, WPR2 LO `0x1ffffe00` (the value `gpu_unlock`
  logs after its FLR), fuse versions FWSEC 1 / Booter 1. All stage-A preconditions hold on this card.
- **Stage A (`fwsec_stage=1`), first run:** FWSEC-FRTS ended with a falcon-level `TIMEOUT` (note
  `4753000a = 0x00040065`) after ~13.6 s (poll timeouts count iterations of ~3.4 us each, so the nominal 4 s
  is ~13.6 s), no WPR2 was created (`4753000b = 0`), the reference teardown correctly skipped Booter Unload
  because WPR2 was down (`4753000c = 1`), WPR2 stayed down (`4753000d = 0`), and the stock driver and gdm
  were restored without a reboot (no oops, taint unchanged). So: the failure mode is safe and the teardown
  logic behaves as designed, but FWSEC did not complete and the failing step is unknown.
- Added `FwsecTrace` (phase + completed plan steps) and note `47530016` = `(phase << 24) | ops_done` so the
  next run names the step that timed out. Phases: 1 halt wait, 2 GFW/WPR2 reads, 3 pre-reset wait,
  4 engine reset, 5 scrubbing wait, 6 core switch, 7 FALCON_RM, 8 launch plan (ops_done = index of the failing
  step), 9 result checks.

## Stage A, traced rerun: where FWSEC stalls

- Note `47530016 = 0x08000085`: phase 8 (launch plan), 133 steps done. Step 133 is `PollDmaQueueNotFull` before
  block 32 of the secure IMEM transfer, so the falcon accepted 32 DMA commands (8 KiB) and the queue never drained.
  Everything before the DMA (preconditions, reset, scrubbing, core switch, FBIF setup) completed.
- The kernel log has exactly one IOMMU event for the whole run: `AMD-Vi IO_PAGE_FAULT address=0xc6120000`, at the
  moment `nvidia_rs` was unloaded and its DMA buffers freed. That address is block 32 of the FWSEC image buffer:
  the fetch for block 32 was pending, not failing, until the mapping disappeared.
- A comparison with gpu_unlock's HS launch (behavioural cross-check only) found the same register sequence and
  command words, with one difference: it sleeps 50-100 us between polls, while this driver polled back to back.
  Heavy PRI traffic during a falcon DMA is a plausible way to stall it (a hypothesis, not yet tested). The long
  polls (DMA queue, halt wait, scrubbing, BCR) now step 50 us (`POLL_STEP_US`); the 150 us pre-reset wait keeps
  1 us steps. This also makes the nominal timeouts real time (the earlier 4 s poll took ~13.6 s).
- Failures now also post a read-only snapshot (notes `47530017..1e`): DMATRFCMD, IRQSTAT, FBIF_CTL, TRANSCFG(0),
  DMACTL, CPUCTL, HWCFG2, and DMATRFCMD again 20 ms later (does the queue drain slowly?).
- Not yet run on hardware with these two changes.

## Stage A, third run: the 50 us polling was not the cause; PCI bus mastering was never enabled

- With 50 us polling the run stalled identically (`47530016 = 0x08000085`, now after a real 4.2 s). The falcon
  snapshot at the stall: DMATRFCMD `0x615` (FULL set, IDLE clear) and unchanged 20 ms later, IRQSTAT 0, FBIF_CTL
  `0x90`, TRANSCFG(0) `0x115` (coherent sysmem, physical), CPUCTL `0x10` (halted, normal for GA102 GSP).
- Re-reading the IOMMU faults: `0xc6120000` and `0x2b540000` are 128 KiB aligned, i.e. block 0 of the (17 page,
  order-5) image buffer, not block 32. So the *first* DMA read never completed and the other 31 commands queued
  behind it. Both faults appeared when the stock driver loaded afterwards, i.e. when something re-enabled bus
  mastering and the long-pending read finally went out against a freed buffer.
- Cause: `boot_gsp_rm` never enabled PCI bus mastering (the V100 paths call `nv_rs_pci_bus_master(pci, true)`;
  `gpu_unlock` also manages that bit). After the previous driver unbound, `COMMAND.MASTER` is clear, so every
  GPU-initiated DMA is blocked. Fix: enable it right after the DMA context is created, clear it on failure.
- The 50 us polling step stays (it matches gpu_unlock and makes timeouts real time) but was not the fix.

## Stage A, fourth run (bus mastering enabled): FWSEC-FRTS works on the real card

- `47530016 = 0x09000425`: phase 9, all 1061 plan steps done. `4753000a = 0`: every result check passed (no FRTS
  error code, WPR2 created, at the requested FRTS offset). `4753000b = 0x00207e00` = WPR2_ADDR_HI after FWSEC.
  This is the first successful execution of the ported FWSEC sequence (reset, secure IMEM + DMEM DMA, PKC/RSA3K
  parameters, start, halt, checks) on hardware. The only fix needed since the first run was enabling PCI bus
  mastering.
- The reference teardown did **not** recover: Booter Unload ran but returned `mailbox0 = 0x29`
  (`4753000c = 0x00020029`) and WPR2 stayed up (`4753000d = 0x00207e00`). The model had assumed Booter Unload
  clears an FRTS-only WPR2; it does not (the reference runs it only after a Booter Load, which creates the
  full WPR2 layout). The script's guard correctly refused to reload the stock driver (black screen) and a
  reboot was needed.
- Validated recovery: `gpu_unlock` ends every boot with a PCI FLR on this card (`stage=flr
  post_wpr2=0x1ffffe00:0x0`) and the stock driver binds normally afterwards. The live script now has an opt-in
  `FLR_RECOVERY=1` that does the same (rmmod nvidia_rs, `echo 1 > .../reset`) before restoring the stock driver.
- Next: stage B = FWSEC, reset into RISC-V, LibOS args, Booter Load, `FALCON_OS`, RISC-V active check, then
  Booter Unload (now in the state it is designed for), with FLR as the fallback.

## gpu_unlock 3.0.0-beta on this host (first boot)

- It wrote the tensor selectors at the corrected addresses (`0x82381c = 0x88888888`, `0x823820 = 0x8`) and the
  overrides service and VRAM hwmon (`8 VRAM temperatures as hwmon4`) worked, but its new final memory
  configuration step was rejected (`-34`, `unlock_transaction_handover`), so it logged `unlock failed (-34)`
  after its FLR. WPR2 was down and the stock driver bound normally. 2.0.0 logged a clean "unlocked" on the same
  card. Whether the unlock persisted after the failed handover is not known.

## Stage A, fifth run: FLR recovery validated

Same result as run 4 (FWSEC-FRTS ok, Booter Unload `0x29`, WPR2 left up at `0x00207e00`). With `FLR_RECOVERY=1`
the script unloaded `nvidia_rs`, reset the function via sysfs (rc 0), reloaded the stock stack and gdm; the stock
`nvidia` driver bound, nvidia-smi healthy, no reboot or black screen. FLR is the working recovery for a leftover
WPR2. gpu_unlock was rolled back to 2.0.0 before this run (takes effect at next boot).

## Stage B, first run (FWSEC-FRTS + Booter Load + RISC-V start): Booter Load fails with 0x73

- `47530030 = 0x30020073`: `bootstrap_normal` stopped in Booter Load; Booter halted with `mailbox0 = 0x73`
  (SEC2 mailbox0 note `47530033 = 0x73`, mailbox1 `0`). FWSEC-FRTS before it worked (WPR2 up, `0x00207e00`).
- After the failure the GSP falcon registers read `0xbadf5620` (PRI fault: engine not accessible), so the
  GSP-side snapshot (RISC-V CPUCTL, FALCON_OS, falcon diagnostics) is unusable; GSP mailbox0 read back
  `0xcbcb1000` = the LibOS args address we programmed, so the earlier steps landed.
- Teardown: `reset(GSP)` failed (`4753000c = 0x00010065`, a falcon timeout) and WPR2 stayed up
  (`4753000d = 0x00207e00`); the FLR recovery (`FLR_RECOVERY=1`) restored the stock driver, gdm and
  nvidia-smi without a reboot.
- Open: the meaning of Booter error 0x73 (not in the open sources). Suspects, in order: the WPR metadata
  Booter validates (`GspFwWprMeta` fields: sizes/offsets of the radix3 ELF, bootloader, signature, FRTS and
  heap layout), the sysmem address passed in mailbox0/1, and the signature/fuse selection for Booter Load.
  Next step is an offline audit of every `GspFwWprMeta` field against `kgspPopulateWprMeta_TU102` for this
  card's actual FB size and FRTS offset, before another hardware run.

## Root cause of the Booter Load failure (found offline): wrong FB size register

`gsp_bringup.rs` read the FB size from PFB_CSTATUS (0x100ce0), which holds `0x209` on this card, and treated it
as MiB: `fb_size` = 521 MiB on a 16 GiB card. Every WPR2 address (FRTS offset, WPR start, heap, ELF) was therefore
computed near 520 MiB. That also explains why FWSEC-FRTS "worked" with WPR2_HI = `0x00207e00` (about 520 MiB): it
faithfully created WPR2 where it was told, and Booter Load then rejected a layout that does not fit the real FB
(error `0x73`).

The reference reads `NV_USABLE_FB_SIZE_IN_MB` (`NV_PGC6_AON_SECURE_SCRATCH_GROUP_42`, 0x1183a4) on GA102+
(`kmemsysReadUsableFbSize_GA102`); it reads `0x3ffc` (16380 MiB) here. With it the layout gives
`gspFwWprEnd = 0x3_ffb0_0000`, `frtsOffset = 0x3_ffa0_0000`, and the stock driver's own WPR2 on this card
(`WPR2_ADDR_HI = 0x03ffae00`, the last 128 KiB block below that end) agrees; a new unit test pins this.
VGA workspace (`0x625f04 = 1`, not valid) and the MMU lock (`HI < LO`, not valid) on this card match the
defaults already used (`top = fbSize - 1 MiB`), so no other input changes. The fix reads 0x1183a4 and posts it as
note `47530040`. Not yet run on hardware.

## Stage B, second run (correct FB size): Booter Load succeeds, GSP-RM starts

- `47530040 = 0x3ffc` (16380 MiB). `47530030 = 0`: `bootstrap_normal` completed end to end on hardware:
  FWSEC-FRTS (WPR2_HI = `0x03ffae00`, identical to the stock driver's own WPR2 on this card), reset into RISC-V,
  LibOS args, **Booter Load (SEC2 mailbox0 = 0)**, FALCON_OS, and the "RISC-V active or suspended" check passed.
  This confirms the wrong-FB-size diagnosis (previous run: Booter error 0x73).
- GSP registers read `0xbadf57xx` (PRI fault) after the start, as before; the post-start snapshot of the GSP is not
  informative, so liveness is judged by the RISC-V check only.
- Teardown: the GSP was reset and Booter Unload ran but returned `mailbox0 = 0x88` and left WPR2 up
  (`4753000c = 0x00020088`, `4753000d = 0x03ffae00`). The reference unloads only after GSP-RM has been told to
  shut down (`UNLOADING_GUEST_DRIVER` RPC), which this stage deliberately skips since no queues are serviced yet.
  The FLR recovery restored the stock driver and gdm; nvidia-smi healthy, no reboot.
- Next: make the GSP-RM talk: status-queue link, `SET_SYSTEM_INFO`/`SET_REGISTRY` RPCs, wait for the init-done
  message, then a clean unload RPC + Booter Unload. The existing `execute_gsp_boot` path is the place to hook
  `bootstrap_normal`'s real sequence in.

## Stage B, run 4 (hardened script, GSP observation): no GSP-RM output after Booter Load

- Same bootstrap result (`47530030 = 0`), clean unload/FLR cycle, stock driver and gdm restored without a reboot.
  (Run b3 was lost to a script bug: gnome-shell still held `nvidia_drm`, `rmmod` failed, `tee` masked its status
  and the FLR recovery ran against a GPU the stock driver still owned; fixed in `11c17b1`.)
- Observation after 3 s (`47530050 = 0x001e0001`: 30 polls, 1 non-zero dword): LOGINIT holds only the buffer
  address word we wrote (`0xc3fb0000` at dword 2), and the first 8 dwords of both queue headers are zero. GSP-RM
  wrote nothing visible. GSP mailbox0 reads 0 afterwards (it was our LibOS args address before Booter and in
  failed runs), i.e. something consumed/cleared it.
- The earlier RISC-V CPUCTL snapshot (`0xbadf5720`) used the wrong base (falcon block instead of the falcon2/RISC-V
  block); fixed so the next run reports CPUCTL (falcon2+0x388), PRIV_ERR_STAT (+0x500), TRACE_WTIDX (+0x408) and
  the falcon CPUCTL (notes 35, 38, 39, 3a).
- Open: is the RISC-V running, halted or faulted? Candidates if it is not running: bootloader/manifest offsets in
  the WPR meta, the libos args, GSP FBIF/DMA setup for sysmem, or GSP-RM waiting for the host.

## Stage B, run 5: the GSP RISC-V is running, no faults

- GSP RISC-V CPUCTL (falcon2 +0x388) = `0x00000080`: ACTIVE_STAT set, not halted. PRIV_ERR_STAT = 0 and
  TRACE_WTIDX = 0. The falcon-block CPUCTL reads `0xbadf5720` (that block is not host-accessible once the core is
  in RISC-V mode; expected).
- Still no LOGINIT output or queue-header activity after 3 s. So: the core runs without faulting but GSP-RM has
  not produced anything visible. Most likely it is idle or waiting for the host's first RPCs (the reference sends
  `SET_SYSTEM_INFO` / `SET_REGISTRY` through the real msgq right after the start check, then waits for
  `GSP_INIT_DONE`). Less likely: GSP-side sysmem access blocked (IOMMU), which the unchanged zero log buffer
  could also mean; FWSEC/Booter did DMA through the same path fine.
- Consequence for the next stage: the real `msgq` protocol and the real RPC payloads are now the blocker, and the
  clean unload (`UNLOADING_GUEST_DRIVER` RPC then Booter Unload, which returned 0x88 without it) needs them too.

## Stage B, run 6 (command-queue header written): GSP still silent

- The command-queue header is now in shared memory and reads back as written (`47530060..64` = version 2.0, size
  `0x40000`, msgSize `0x1000`, msgCount `0x3f`, entryOff `0x1000`).
- GSP side unchanged: RISC-V CPUCTL `0x80` (active), no priv errors, LOGINIT still only our address word, status queue
  header all zero (`msgqRxLink` check `-12`, i.e. nothing written yet), mailboxes 0.
- So the missing command-queue header was not what kept GSP-RM quiet. Open: whether GSP-side DMA to sysmem works at all
  (FWSEC/Booter/SEC2 DMA does; the GSP's own FBIF/transcfg is set up by GspRmBoot), whether GspRmBoot is stuck before
  starting GSP-RM (e.g. ELF/signature handling), or whether GSP-RM waits for something the host sends first. The next
  observation also counts non-zero dwords in all seven log buffers (notes 47530080..86).

## msgq port: the existing RPC transport does not match the real queue protocol

Reading `libraries/msgq/msgq.c` and `message_queue_cpu.c` (620.73.04) against `gsp_transport.rs`/`gsp_rpc.rs`:

- Real queues: a 32-byte `msgqTxHeader` then entries of `msgSize` = 4 KiB starting at `entryOff` = 0x1000; the command
  queue holds `(0x40000 - 0x1000) / 0x1000` = **63** entries, the status queue 127. Head/tail registers are
  **monotonic counters** taken modulo `msgCount`, free space is `msgCount - (write - read)`.
- The existing `send_rpc`/`recv_rpc` model a page ring starting at byte 0 with `ring_pages` = 4 and pointers reduced
  modulo the ring size: wrong start offset, wrong modulus, wrong counters. `send_rpc` (no `_620`) also frames elements
  with the old 0x30-byte checksum header; only the `_620` variants use the MCTP/NVDM 24-byte header that 620.73.04
  uses (`mctpMagic, mctpPayloadSize, mctpHeader, nvdmHeader, nvdmPayloadSize, reserved`; no checksum, no seq).
- New in `gsp_msgq.rs`: `TxQueue` (`msgqTxCreate/GetFreeSpace/GetWriteBuffer/SubmitBuffers`, including the
  tail-register-reset quirk) and `RxQueue` (`msgqRxLink/GetReadAvailable/GetReadBuffer/MarkConsumed`, `receive` that
  sizes a record from `mctpPayloadSize` and consumes malformed ones), over small `QueueMem`/`RegisterIo` traits, with
  unit tests for wrap-around, full queue, resume quirk, link-retry and bad lengths. Not wired into the kernel yet.
- Remaining before a real boot: use these in place of `send_rpc`/`recv_rpc`, real `SET_SYSTEM_INFO` / `SET_REGISTRY`
  payloads, execution of `GSP_RUN_CPU_SEQUENCER`, `GSP_INIT_DONE`, then `UNLOADING_GUEST_DRIVER` + Booter Unload.

## 620.73.04 does not use SET_SYSTEM_INFO / SET_REGISTRY: the init handshake is GMCAPI + NVKV

Reading `kgspSendInitRpcs_IMPL`, `_kgspPrepareSystemInfo` and `_kgspEncodeSystemInfo` (kernel_gsp.c) in 620.73.04:

- After the RISC-V start check and `GspStatusQueueInit`, the host sends **one** GMCAPI command,
  `GMCAPI_CMD_GSP_INIT`, whose payload is the system information encoded as **NVKV** (a stream of 64-bit words:
  `count/imm[63:32] | opcode[31:28] | index[27:16] | key[15:0]`, SEQ32/SEQ64/ARRAY8/32/64/STRING8 data following),
  and gets the GSP static info back as another NVKV stream (`_kgspDecodeGspStaticInfo`, up to 48 KiB). There are no
  separate `SET_SYSTEM_INFO` / `SET_REGISTRY` RPCs and the `GspSystemInfo` struct is gone. The GSP "keeps polling
  until these messages are sent", which fits the silence we see before it gets them.
- GMCAPI framing (`gmcapi_base.h`): `GMCAPI_HEADER { u32 command; u32 size; u64 sequence; u32 max_response_size /
  status; u32 reserved[5]; data }`, carried as NVDM type 0x26 (`NVDM_TYPE_GMCAPI`) in the MCTP element; commands are
  numbered in `gmcapi_table.h`, system-info keys are `NVGMC_SI_*` in `gmcapi_system_info.h` (117 keys).
- So the existing init flow in `gsp_transport.rs` / `gsp_rpc.rs` (SET_SYSTEM_INFO, SET_REGISTRY, GSP_INIT_DONE,
  GET_GSP_STATIC_INFO, GSP_INIT_POST_OBJGPU) models an older firmware and cannot work against this one.
- Added: `gsp_nvkv.rs`, the NVKV encoder (instruction words pinned to `tools/oracle_gsp_nvkv.py`, which is written
  from the macros in nvkv.h; measuring pass and overflow behaviour as the C encoder).
- Still to do: the `NVGMC_SI_*` key IDs and the ~40 system-info emissions, GMCAPI header + command table ids over the
  new `TxQueue`/`RxQueue`, NVKV decode of the static info, then the rest of RM init (also not the old RPC set) and the
  unload path. This is a multi-session port, not a quick patch.

## Stage C (`fwsec_stage=4`): the GMCAPI_CMD_GSP_INIT handshake (implemented, not yet run)

- `gsp_gmcapi.rs`: `GMCAPI_HEADER` (40 bytes) + MCTP/NVDM element (type 0x26) request framing exactly as
  `GspMsgQueueSendCommand`/`gpuSendGmcRpc_KERNEL` build it, response parsing, `GMCAPI_CMD_GSP_INIT` =
  `GMCAPI_ID(GSP_MGMT, 1)` = `0x10001`, and `encode_system_info`: the `_kgspEncodeSystemInfo` subset this driver can
  supply (PCI ids from the BAR0 PCI-config mirror at 0x88000, BAR0/BAR1/BAR3 physical addresses, domain/bus/device,
  x86_64/Unix host, page size, max user VA, default timeouts, PCIe/platform flags with IS_PRIMARY, driver name
  "NVRM", version "620.73.04", changelist 39357056, unstable-interface opt-in). ACPI, chipset/FHB bus info, VF data,
  console size and registry keys are not sent yet.
- Kernel: after Booter Load and the RISC-V check, stage 4 links the status queue (`RxQueue::link`, retried up to
  4 s), sends the request through `TxQueue` (register map verified against `gpuGetGspMsgQueueRegisters_TU102`:
  head/tail 0x110c00/0x110c04, msgq head/tail 0x110c80/0x110c84) and waits up to 10 s for the response, posting
  notes 47530090..98 (link, send result, response command/status/size/first dwords, or `ffffffff` for none).
  A response of any kind, even an error status, proves GSP-RM is alive and reading the command queue.
- Then the usual observation and teardown run (the unload still lacks the proper GMCAPI/RPC shutdown, so WPR2 stays up
  and the FLR recovery is needed).

## Stage C, first run: status queue never linked, GSP wrote nothing

- Bootstrap OK as before; the handshake stopped at the first step: `47530090 = 0x7fffffff` (status-queue link timed
  out after 4 s: the GSP never wrote a valid `msgqTxHeader` into its status queue). All seven LibOS log buffers still
  hold only the one self-address dword (`47530080..86 = 1`). No IOMMU fault or AER event in the kernel log during the run.
  Clean unload/FLR/restore again (no reboot).
- So GSP-RM (or whatever runs after GspRmBoot) writes nothing to system memory at all, and no fault is raised. The core
  is "active" (RISC-V CPUCTL 0x80, no priv error, trace index 0). Candidates, none yet separable from the host:
  1. GspRmBoot/GSP-RM is blocked waiting on a precondition we do not provide (the GSP cannot be read out via the
     falcon block once in RISC-V mode, so mailbox/PC are invisible),
  2. the WPR meta / radix3 / signature contents differ from what GspRmBoot verifies and it parks before logging,
  3. GSP-side sysmem access differs from SEC2's (FBIF aperture/coherency setup done by Booter/GspRmBoot),
  4. a firmware/bindata mismatch between `gsp_boot_ad102.bin` (AD102 bindata) and the card's GSP-RM image
     (the AD106 signature/boot ucode variant).
- Next experiments worth their risk, in order: (a) sample the GSP mailboxes / RISC-V registers over several seconds to
  see whether anything moves, (b) compare every WPR-meta field and the radix3 root with a capture of what the stock
  driver programs for this card (read-only: the stock driver's WPR2 and the GSP's FB-side state are visible while it
  runs), (c) confirm AD106 uses the AD102 boot ucodes in the reference (`kgspGetBinArchiveGspRmBoot_*` mapping).

## Offline audit after the silent GSP (c, b): two WPR-metadata errors found

(c) Boot ucode variant: the reference maps every AD10x chip (AD102..AD107, incl. AD106) to `kgspGetBinArchiveGspRmBoot_AD102`
and `..BooterLoadUcode_AD102`, so the AD102 bindata in `gsp_boot_ad102.bin` is correct for this card. Ada also runs a
SEC2 *Scrubber* ucode before FWSEC unless `NV_PGC6_BSI_SECURE_SCRATCH_15[31:29] >= 3` ("WAR for Bug 5016200: always run
scrubber from kernel RM for ADA"); that register reads 3 here with the stock driver bound, so the scrubber is not
needed, but stage B now posts it (note 47530041) to confirm at run time.

(b) WPR metadata, field by field against `kgspPopulateWprMeta_TU102` for this card:
- `fbSize` fixed earlier; layout top-down, VGA workspace (invalid VGA reg -> fb - 1 MiB), MMU lock (invalid), FRTS,
  boot binary, ELF, non-WPR heap (1 MiB: `kgspGetNonWprHeapSizePortionForGsp_ed6b8b` = 1 MiB, PMU reserved = 0) all match.
- **GSP-RM heap was 98 MiB instead of 168 MiB.** `calculate_wpr_heap_size` models 580.x (`fbScale + 96 MiB`). 620.73.04's
  `_kgspCalculateFwHeapSize` = OS carveout 7 MiB + base RM 8 MiB + 96 KiB per GB (2 MiB for 16 GB) + client allocations for
  2048 channels 96 MiB + ucode reclaim 55 MiB (AD10x) = **168 MiB**. A 70 MiB-short heap is a plausible reason for GSP-RM to
  stop silently during init, and it also moves `gspFwHeapOffset` / `gspFwWprStart`. Added `fw_heap_size_620` (tested: AD106
  16 GiB = 168 MiB, Turing 8 GiB = 112 MiB, old formula = 98 MiB) and use it in `prepare_gsp_boot`.
- **`GSP_FW_FLAGS_CLOCK_BOOST` was not set.** `bBootGspRmWithBoostClocks` is TRUE for TU10x..AD10x in the reference, so
  `flags` must carry bit 0; fixed.
- Not verifiable from the host: the stock driver's WPR metadata lives in FB behind the WPR2 protections, so there is no
  read-only capture of it to diff against; the audit above is against the source.

(a) Stage B now also samples the GSP mailbox0/1 every 100 ms for 3 s after the start (notes 47530a0..a2: changes, last
mailbox0, last mailbox1), which shows whether anything on the GSP side moves.

## Stage C run 2 (heap 168 MiB, boost flag): GSP still silent, but the layout is now confirmed

- Result unchanged: status queue not linked (`47530090 = 7fffffff`), all log buffers still 1 dword, GSP mailboxes constant 0
  over 3 s (`475300a0 = 0x0001001e`: one initial value, 30 samples), scrubber handoff `0x621021bb` (field = 3, done). Clean
  FLR recovery, no reboot.
- The heap fix is nevertheless confirmed correct: the stock driver's `WPR2_ADDR_LO` on this card is `0x03f3f000`
  (= 0x3_f3f0_0000), and our corrected layout puts `gspFwWprStart` at exactly 0x3_f3f0_0000 (the old 98 MiB heap would have
  started at 0x3_f850_0000). A unit test pins this. So `fbSize`, VGA workspace, FRTS, boot binary, ELF, heap and meta
  guard all agree with the stock driver's WPR2 for this card; the metadata geometry is no longer a suspect.
- Still open: the GSP does not run observably. Next diagnostic: `WPR2_LO` after the boot attempt (note 47530042). If Booter
  Load really created the full WPR2 it must read 0x03f3f000 (stock); if it still holds the FRTS-only value, Booter
  rejected something silently and the GSP never started even though SEC2 reports mailbox 0.

## Stage C run 3: Booter Load fully succeeded (WPR2 identical to the stock driver's), GSP still silent

- `47530042 = 0x03f3f000`: after Booter Load, `WPR2_ADDR_LO` equals the stock driver's value on this card (FRTS-only
  was 0x03ffa000..). So Booter validated our WPR metadata, created the full WPR2 and ran to a clean mailbox 0; WPR2 HI
  `0x03ffae00` also matches. Heap fix confirmed on hardware.
- Therefore SEC2/Booter and the WPR metadata are no longer suspects. What remains is after Booter: `GspRmBoot` on the GSP RISC-V
  (ACTIVE, no priv errors, mailboxes 0) must read the radix3 image + signature from sysmem through the GSP's own DMA,
  verify and start GSP-RM, which must then write its logs and the status-queue header to sysmem. Nothing arrives in sysmem.
- Candidate causes left: (1) GSP-side DMA to sysmem is not working (GSP FBIF aperture/coherence setup, or the GSP's IOMMU
  path: same device, but unlike SEC2/FWSEC the GSP DMA is initiated by GspRmBoot itself), (2) radix3 table/ELF/signature
  content (`kgspCreateRadix3` layout, signature section choice for AD10x) that Booter does not check but GspRmBoot does,
  (3) something GSP-RM waits for in the LibOS init args (`GSP_ARGUMENTS_CACHED`, `RMARGS`, log region list) that differs from
  620.73.04, (4) a required host action before GSP-RM starts that the open-source flow performs and this one does not.
- Not host-observable any further: with the RISC-V core running, the falcon block is locked and there is no PC/trace
  visibility. The next steps are an offline field-by-field audit of the LibOS init args, GSP_ARGUMENTS_CACHED and the
  radix3 tables against 620.73.04 (we have oracles for the first two against 620.70.06 headers, not 620.73.04), then
  tests with deliberately different variants to see whether any gets a reaction.

## Offline audit of the LibOS init args, GSP_ARGUMENTS_CACHED and radix3 (620.73.04): LOGKRNL was missing

- `GSP_ARGUMENTS_CACHED` and `MESSAGE_QUEUE_INIT_ARGUMENTS` (with and without `bindataArgs`) match the 620.73.04 C structs
  byte for byte (`tools/oracle_gsp_init_args.py`, compiled against the 620.73.04 headers).
- **The LibOS init-argument array was missing a region.** `_kgspInitLibosLoggingStructures` registers the seven task logs
  (INIT, INTR, RM, MNOC, DEBUG, ROOT, RM_STATE_MONITOR) and then, when `kgspHasLibosKernelLogging` is TRUE, an eighth,
  `LOGKRNL` (64 KiB, the LibOS kernel log). The HAL is TRUE for GA102 and everything newer (so AD106) and FALSE for
  Turing/GA100. `kgspSetupLibosInitArgs` writes one entry per registered log (`kgspGetLogCount` = 8 for LibOS 3) and then
  `RMARGS`; we sent 7 logs + `RMARGS` and no `LOGKRNL`. A LibOS kernel that looks its kernel-log region up by id at boot
  and does not find it can stop before printing anything, which fits every observation (silent GSP, empty buffers).
  Fixed: `LOGKRNL` added to `LIBOS3_LOG_REGIONS` (8 entries, `RMARGS` now index 8), boot memory allocates 8 log buffers,
  oracle program and golden updated from the C oracle.
- Radix3 (`kgspCreateRadix3`): the level sizes and offsets follow the reference's formulas; for the 18.3 MB image: 4463 data
  pages, 9 level-2 pages, 1 level-1, 1 root = 11 table pages, which is the `0x0009000b` (9 chunks, 11 table pages) our boot
  memory already reports. No discrepancy found there.

## Stage C run 4 (LOGKRNL added, 8 log buffers): GSP still silent

- Same observation: status queue not linked (`47530090 = 7fffffff`), all eight log buffers hold only the self-address
  dword (`47530080..87 = 1`), GSP mailboxes constant 0, `WPR2_LO = 0x03f3f000` (full WPR2, as stock). Clean FLR recovery.
- The LOGKRNL omission was a real divergence from 620.73.04 and is now fixed, but it was not the (only) reason for the
  silence. `_kgspBootGspRm` and `kgspPrepareForBootstrap_TU102` contain no host step we skip (only "RISC-V core enabled").
- What has now been verified against 620.73.04 or the stock driver's own state: FB size and WPR2 geometry (WPR2 LO/HI equal
  to stock), Booter Load result, GSP-RM heap size, WPR meta flags, boot ucode variant, scrubber state,
  `GSP_ARGUMENTS_CACHED` / message-queue args (C oracle), LibOS init args (C oracle, 8 logs + RMARGS), radix3 geometry,
  PCI bus mastering, no IOMMU/AER events. What is not verified: the content of the boot ucode image and descriptor offsets
  we hand to Booter (taken from the AD102 bindata), the signature section chosen for AD10x, and the actual bytes in the
  radix3 pages (only their geometry), none of which the host can read back once the GSP runs.
- Remaining realistic options: (1) byte-level self-check of the radix3 tables and ELF image as GSP would walk them (offline,
  from our own DMA buffers), (2) a diagnostic build that leaves the radix3/ELF/signature pages unmodified and compares them
  with the source after the GSP ran (detects whether the GSP read/wrote them at all, i.e. whether its DMA works),
  (3) comparing the descriptor/manifest offsets given to Booter with `kgspExecuteBooterLoad`'s use of the WPR meta fields.

## mmiotrace of the stock driver's GSP boot on this card (user-approved, `tools/trace_stock_boot.sh`)

The stock 620.73.04 open module was loaded under `mmiotrace` (nvidia-smi rc 0, P0, no oops, taint unchanged). 220k BAR0 accesses
captured (`reports/stock-boot-*.mmiotrace`, 21 MB, git-ignored; `tools/analyze_mmiotrace.py` summarises it). The GPU is
initialised during `modprobe nvidia` (probe), not at first open.

Stock sequence, compared with ours:
- Identical to ours: `msgq` head register zeroed first (`0x110c00 <= 0`), GSP reset (`0x1103c0` 1 then 0), FWSEC DMA load loop
  (`0x110114/11c/118`), result checks, GSP reset again, `BCR 0x111668 <= 0x111`, mailboxes `0x110040/44 <= libos args`, SEC2
  Booter start, poll `0x840100` until halted (0x10), SEC2 mailboxes read (0), `FALCON_OS 0x110080 <= 0`, RISC-V CPUCTL read
  (`0x111388 = 0x80`), then `0x110c84 <= 0` (msgqRxLink) and `0x110c00 <= 1` (first command) 37 ms later, i.e. the GSP
  created its status queue header within ~37 ms of the start. In our runs it never does.
- **Writes in the stock boot before the GSP is touched that we never do:**
  1. `0x100c40 <= 0x0` then `0x100c10 <= 0x00fed340`: `NV_PFB_NISO_FLUSH_SYSMEM_ADDR_HI/ADDR` = the **FB flush sysmem
     buffer** (a zeroed sysmem page at 0xfed34000, `kmemsysProgramSysmemFlushBuffer_GA100`). GSP-RM asserts the register is
     non-zero (`kmemsysAssertSysmemFlushBufferValid`); an FLR leaves it 0. Our driver never programmed it. Implemented
     (note 47530043 = value written): one zeroed 4 KiB DMA page, HI then LO, before FWSEC/Booter.
  2. `0x88080 <= 0x293f` (twice): PCIe device control through the PCI config mirror (relaxed ordering, no-snoop, MPS 256,
     MRRS 512). Our run now reads and posts the current value (note 47530053) to see whether it matters.
  3. `0x9410/0x9400 <= unix time in ns`: PTIMER is set to the host time (and `NVGMC_SI_SYS_TIMER_OFFSET_NS`). Not done yet.

## Stage C run 5 (flush buffer programmed): still silent; two more boot-memory items added

- `47530043 = 0x00cf9620` (flush buffer page programmed), `47530053 = 0x293f` (PCIe device control already as the stock driver
  writes it). Status queue still not linked, logs empty, mailboxes 0, WPR2_LO as stock. Clean FLR recovery.
- The mmiotrace shows no register-level difference after FALCON_OS, so the remaining differences are in memory the GSP
  reads. Two more things `kgspInitRm`/`kgspAllocBootArgsCommon` always provide that we did not:
  1. the 4 KiB **RM state monitor buffer**, reported in `GSP_ARGUMENTS_CACHED.rmStateMonitorBufferArgs` (offset 136/144,
     checked against the C header; golden regenerated from the oracle),
  2. the 16 KiB **OOM report buffer**, listed as an `OOMRPT` LibOS init argument after `RMARGS`
     (`_kgspAllocOomReportMemDesc`; allocation failure is non-fatal in the reference, success is the norm).
  Both are now allocated (zeroed) and passed. Oracle: ARGS_RMSTATE and LIBOS3 (10 entries) match the C structs.

## Stage C run 6 (RM state monitor + OOM buffers): still silent; and the workstation lag was my mmiotrace

- Run 6: flush buffer page programmed (`47530043 = 0x00cfcc40`), status queue still not linked, logs empty, mailboxes 0.
  Clean FLR recovery.
- **Lag since the trace run:** mmiotrace keeps every CPU except CPU 0 offline for as long as it is the current tracer. The
  restore step of `tools/trace_stock_boot.sh` wrote `nop` to `current_tracer` while the `trace_pipe` reader was still being
  stopped and the write failed silently, so the machine stayed on one CPU (`online = 0`, tracer `mmiotrace`) through runs
  c5 and c6 (the stock driver reload after the FLR took ~50 s instead of ~5 s). Turned off by hand
  (`echo nop > current_tracer`; 24 CPUs back). The script now waits for the reader, retries, verifies the tracer and
  prints the online CPUs, and warns loudly if mmiotrace is still on.

## Stage C run 7 (PTIMER set to host time): still silent

- `47530044 = 0x18eca33b` (PTIMER high word written; stock wrote `0x18eca219` ~2 minutes earlier, consistent), flush buffer
  programmed, 10-entry LibOS args, RM state monitor buffer: status queue still not linked, logs empty, mailboxes 0. Clean
  FLR recovery, 24 CPUs online, stock driver reload ~5 s again.
- Every BAR0 write the stock driver makes before and during the GSP boot (6 outside the falcon blocks, all reproduced now;
  the falcon sequence matches by inspection) is now done by our stage B. What remains is a direct comparison of our own
  register sequence with the stock trace, and the contents of memory the GSP reads.

## mmiotrace of our own module vs the stock trace (user-approved): lossy, no new difference found

- `TRACE=1 tools/live_ad106_bringup0.sh` traces our module through stage C (8 MB, `reports/ours-boot-*.mmiotrace`, git-ignored);
  tracer turned off again by the script, 24 CPUs online, clean FLR recovery, GSP still silent.
- **mmiotrace is lossy here**: ~1% of records are truncated by the next record (`W 4 33R 4 3368.874981 ...`), and the
  losses cluster in fast write bursts. Both traces lack the SEC2 start writes (`0x840100/0x840104`), our trace also lacks the
  GSP reset/FBIF burst before FWSEC and the mailbox1 write that the stock trace shows. So "absent in the trace" proves nothing
  and a direct diff of the two captures cannot show a missing write.
- What can be compared reliably (records present in both): the FWSEC GSP sequence (DMA base writes, `0x111210/119c/1198/1180`,
  `0x110104 <= 0`, `0x110100 <= 2`), the post-FWSEC GSP reset, `BCR 0x111668 <= 0x111`, `0x110040 <= libos args`,
  `FALCON_OS 0x110080 <= 0`: identical to the stock trace. Ours additionally resets SEC2 and writes its FBIF/`0x840084`
  before Booter (the reference's `kflcnReset(SEC2)` + `kgspExecuteHsFalcon`); the stock capture shows only the Booter DMA base
  (`0x840110 <= 0xcf3b81`) and its transfer loop, but its SEC2 reset/start records may simply be among the lost ones.
- Conclusion: register-level comparison has hit the limit of what mmiotrace can show. The remaining unknown is the content of
  GSP-visible memory and anything the open driver does that is not an MMIO write (PCI config accesses, memory mappings/IOMMU
  attributes, cache coherence of the DMA pages).

## More divergences found by reading what the stock driver polls and allocates (CrashCat, signature)

- Signature section: reference `_kgspGetSectionNameForPrefix` builds `.fwsignature_` + chip family; Ada = `ad10x`, which is what
  `signature_section_name` selects and what `gsp_ga10x.bin` contains. No discrepancy.
- Register `0x110094`, which the stock driver polled ~4000 times while waiting for the status queue (our code never read it), is
  `NV_PFALCON_FALCON_DEBUGINFO`, the CrashCat doorbell (`kgspHealthCheck_TU102` -> `crashcatEngineGetNextCrashReport`). It reads 0
  throughout in the stock trace. Stage B now samples DEBUGINFO for 3 s and reads the crash-report buffer (notes 475300a3..ac), so a
  crash report written by GspRmBoot/GSP-RM would be visible instead of looking like silence.
- **We passed a crash-report queue the stock driver does not pass on Ada.** `kgspGetCrashcatSysmemBufferSize` is 4096 only for
  GB20x/GR10x; `_b2b553` returns 0 for every other chip, so `kcrashcatEngineConfigure` allocates no queue and
  `kgspPopulateWprMeta_TU102` leaves `sysmemAddrOfCrashReportQueue` and `sizeOfCrashReportQueue` at 0. We sent a 4 KiB queue (address +
  size). GspRmBoot/GSP-RM seeing a queue it should not have is a plausible source of a silent stall. Fixed: both fields are now 0
  except for GB20x (`crashcat_queue`). Not yet run on hardware.
