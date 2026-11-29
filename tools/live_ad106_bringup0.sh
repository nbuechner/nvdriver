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
# FWSEC_STAGE: 2 = read-only precondition probe; 1 = DANGEROUS stage A (FWSEC-FRTS + Booter Unload teardown).
[ -n "${FWSEC_STAGE:-}" ] && EXTRA="$EXTRA fwsec_stage=$FWSEC_STAGE"
HUNG=0
LOG="$ROOT/reports/live-4060ti-$(date -u +%Y%m%dT%H%M%SZ).log"
say() { printf '%s %s\n' "$(date -u +%T)" "$*" | tee -a "$LOG"; sync; }

restore() {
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
for m in nvidia_drm nvidia_modeset nvidia_uvm nvidia; do
    timeout 60 rmmod "$m" 2>&1 | tee -a "$LOG" || { say "ABORT: rmmod $m failed"; exit 1; }
done
lsmod | grep -E '^nvidia' | tee -a "$LOG"

dmesg -C
KLOG="${LOG%.log}.dmesg"
dmesg -w > "$KLOG" 2>&1 &
KPID=$!
say "insmod nvidia_rs pci_target=$PCI bringup=$BRINGUP $EXTRA (live dmesg: $KLOG)"
timeout 180 insmod "$ROOT/kernel-open/nvidia_rs.ko" pci_target=$PCI bringup=$BRINGUP $EXTRA 2>&1 | tee -a "$LOG"
say "insmod rc=${PIPESTATUS[0]}"
sleep 5
if [ "$FIRST_OPEN" = 1 ]; then
    NODE=/dev/nvidia-rs-$PCI
    say "first open of $NODE"
    timeout 120 python3 -c 'import os,sys; os.close(os.open(sys.argv[1], os.O_RDWR)); print("open ok")' "$NODE" 2>&1 | tee -a "$LOG"
    rc=${PIPESTATUS[0]}
    say "first open rc=$rc"
    [ "$rc" = 124 ] && HUNG=1
    sleep 3
fi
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
