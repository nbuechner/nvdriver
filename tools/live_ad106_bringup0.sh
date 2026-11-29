#!/bin/bash
# Live takeover test of the RTX 4060 Ti (0000:0b:00.0) by nvidia_rs at BRINGUP=<n>
# (default 0: software-only gate, no register writes; >=1 boots GSP-RM). Must run as root, detached from the
# desktop session: it stops gdm. Always restores the stock driver and gdm.
#   sudo systemd-run --unit=nvrs-live --collect bash tools/live_ad106_bringup0.sh
set -u
ROOT=$(cd "$(dirname "$0")/.." && pwd)
PCI=0000:0b:00.0
BRINGUP=${BRINGUP:-0}
FIRST_OPEN=${FIRST_OPEN:-0}
UNLOCK_CHECK=${UNLOCK_CHECK:-0}   # 1: insmod with unlock_ada_tensor=1 (logs whether gpu_unlock persisted)
EXTRA=""
[ "$UNLOCK_CHECK" = 1 ] && EXTRA="unlock_ada_tensor=1"
# FWSEC_STAGE: 2 = read-only probe; 1 = DANGEROUS stage A (FWSEC-FRTS + Booter Unload); 3 = DANGEROUS stage B (+ Booter Load, RISC-V start).
[ -n "${FWSEC_STAGE:-}" ] && EXTRA="$EXTRA fwsec_stage=$FWSEC_STAGE"
TRACE=${TRACE:-0}   # 1: mmiotrace our own module (AGENTS.md: needs the user's explicit confirmation; granted for this run)
TT=/sys/kernel/tracing
TRACEFILE="$ROOT/reports/ours-boot-$(date -u +%Y%m%dT%H%M%SZ).mmiotrace"
HUNG=0
KEEP=0
NOTBOUND=0
LOG="$ROOT/reports/live-4060ti-$(date -u +%Y%m%dT%H%M%SZ).log"
say() { printf '%s %s\n' "$(date -u +%T)" "$*" | tee -a "$LOG"; sync; }

stop_trace() {
    [ "$TRACE" = 1 ] || return 0
    [ -n "${CATPID:-}" ] && { kill "$CATPID" 2>/dev/null; wait "$CATPID" 2>/dev/null; CATPID=; }
    # mmiotrace holds every CPU but one offline while it is the current tracer: make sure it is really off.
    for i in 1 2 3 4 5; do
        echo nop > $TT/current_tracer 2>>"$LOG"
        [ "$(cat $TT/current_tracer)" = nop ] && break
        sleep 1
    done
    say "tracer $(cat $TT/current_tracer), CPUs online: $(cat /sys/devices/system/cpu/online), trace $TRACEFILE ($(stat -c %s "$TRACEFILE" 2>/dev/null) bytes)"
    if [ "$(cat $TT/current_tracer)" != nop ]; then say "WARNING: mmiotrace still on; run: echo nop | sudo tee $TT/current_tracer"; fi
    TRACE=0
}

restore() {
    stop_trace
    if [ "$KEEP" = 1 ] && [ "${FLR_RECOVERY:-0}" = 1 ] && [ "$HUNG" != 1 ] && [ "$NOTBOUND" != 1 ] &&
        [ "$(basename "$(readlink /sys/bus/pci/devices/$PCI/driver 2>/dev/null)")" = nvidia_rs ]; then
        # gpu_unlock ends every boot with a PCI FLR on this card and the stock driver binds fine after it
        # (post_wpr2 down), so an FLR with no driver bound is the validated way back from "WPR2 left up".
        say "RECOVERY: WPR2 still up; unloading nvidia_rs and doing a PCI function reset (FLR) of $PCI"
        lsmod | grep -q '^nvidia_rs' && timeout 60 rmmod nvidia_rs 2>&1 | tee -a "$LOG"
        echo 1 > "/sys/bus/pci/devices/$PCI/reset" 2>&1 | tee -a "$LOG"
        say "FLR rc=$? ; waiting for the device to settle"
        sleep 3
        KEEP=0
    fi
    if [ "$KEEP" = 1 ]; then
        say "STOPPED: stage A did not end with WPR2 down (or left no result). NOT reloading the stock driver or gdm: it would refuse to bind. Use a TTY/SSH root shell; recovery is a reboot (sudo sh tools/emergency_reboot.sh --confirm), or rerun with FLR_RECOVERY=1 to try a PCI FLR first."
        return
    fi
    if [ "$HUNG" = 1 ]; then
        say "STOPPED: first open timed out; NOT touching modules or gdm. Use a TTY/SSH; see AGENTS.md emergency path."
        return
    fi
    say "RESTORE: unloading nvidia_rs if loaded"
    if lsmod | grep -q '^nvidia_rs'; then timeout 60 rmmod nvidia_rs 2>&1 | tee -a "$LOG"; fi
    say "RESTORE: loading stock stack"
    for m in nvidia nvidia_modeset nvidia_uvm nvidia_drm; do
        timeout 60 modprobe "$m" 2>&1 | tee -a "$LOG"
    done
    say "RESTORE: starting gdm"
    systemctl start gdm 2>&1 | tee -a "$LOG"
    say "driver on $PCI: $(basename "$(readlink /sys/bus/pci/devices/$PCI/driver 2>/dev/null)")"
    say "tainted: $(cat /proc/sys/kernel/tainted)"
    say "done. log: $LOG"
}
trap restore EXIT

say "start; kernel $(uname -r) tainted $(cat /proc/sys/kernel/tainted)"
sysctl -w kernel.panic=30 2>&1 | tee -a "$LOG"

say "stopping gdm"
systemctl stop gdm
for i in $(seq 1 30); do
    users=$(lsof -t /dev/nvidia* 2>/dev/null | sort -u | tr '\n' ' ')
    [ -z "$users" ] && break
    sleep 1
done
if [ -n "${users:-}" ]; then say "ABORT: still using /dev/nvidia*: $users"; exit 1; fi

say "unloading stock stack"
# gnome-shell can still be shutting down (and holding nvidia_drm) after `systemctl stop gdm` returns,
# so retry each rmmod for up to 30 s, and abort (restoring everything) if it still fails.
for m in nvidia_drm nvidia_modeset nvidia_uvm nvidia; do
    ok=0
    for i in $(seq 1 30); do
        if timeout 60 rmmod "$m" >>"$LOG" 2>&1; then ok=1; break; fi
        sleep 1
    done
    if [ "$ok" != 1 ]; then say "ABORT: rmmod $m failed after 30 s; nothing was touched on the GPU"; exit 1; fi
done
lsmod | grep -E '^nvidia' | tee -a "$LOG"

if [ "$TRACE" = 1 ]; then
    echo 65536 > $TT/buffer_size_kb
    echo mmiotrace > $TT/current_tracer || { say "ABORT: cannot enable mmiotrace"; exit 1; }
    cat $TT/trace_pipe > "$TRACEFILE" &
    CATPID=$!
    say "mmiotrace on, writing $TRACEFILE"
    echo "MARK: insmod nvidia_rs" > $TT/trace_marker
fi
dmesg -C
KLOG="${LOG%.log}.dmesg"
dmesg -w > "$KLOG" 2>&1 &
KPID=$!
say "insmod nvidia_rs pci_target=$PCI bringup=$BRINGUP $EXTRA (live dmesg: $KLOG)"
timeout 180 insmod "$ROOT/kernel-open/nvidia_rs.ko" pci_target=$PCI bringup=$BRINGUP $EXTRA 2>&1 | tee -a "$LOG"
say "insmod rc=${PIPESTATUS[0]}"
sleep 5
BOUND=$(basename "$(readlink /sys/bus/pci/devices/$PCI/driver 2>/dev/null)")
if [ "$BOUND" != nvidia_rs ]; then
    say "ABORT: $PCI is bound to '${BOUND:-nothing}', not nvidia_rs; no hardware experiment, no FLR"
    NOTBOUND=1
    FIRST_OPEN=0
    FWSEC_STAGE=0
fi
if [ "$FIRST_OPEN" = 1 ]; then
    NODE=/dev/nvidia-rs-$PCI
    say "first open of $NODE"
    timeout 120 python3 -c 'import os,sys; os.close(os.open(sys.argv[1], os.O_RDWR)); print("open ok")' "$NODE" 2>&1 | tee -a "$LOG"
    rc=${PIPESTATUS[0]}
    say "first open rc=$rc"
    [ "$rc" = 124 ] && HUNG=1
    sleep 3
fi
if [ "${FWSEC_STAGE:-0}" = 1 ] || [ "${FWSEC_STAGE:-0}" = 3 ] || [ "${FWSEC_STAGE:-0}" = 4 ]; then
    sleep 1
    up=$(dmesg | grep 'bringup note 4753000d' | tail -1 | awk '{print $NF}')
    say "stage A: WPR2_ADDR_HI after teardown = ${up:-none}"
    if [ -z "$up" ] || [ "$up" != 00000000 ]; then KEEP=1; fi
fi
stop_trace
say "---- dmesg after load"
dmesg | tee -a "$LOG"
say "---- nodes / driver"
ls -la /dev | grep -i nvidia | tee -a "$LOG"
say "driver on $PCI: $(basename "$(readlink /sys/bus/pci/devices/$PCI/driver 2>/dev/null)")"
cat /proc/driver/nvidia*/gpus/*/information 2>/dev/null | tee -a "$LOG"
say "---- dmesg after settle"
sleep 5
dmesg | tail -20 | tee -a "$LOG"
kill $KPID 2>/dev/null
# trap restores
