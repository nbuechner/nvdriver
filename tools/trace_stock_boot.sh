#!/bin/bash
# Captures the stock nvidia driver's BAR0 register accesses while it initialises the RTX 4060 Ti (GSP boot) with
# mmiotrace, to compare against this repository's own bring-up. Must run as root, detached from the desktop session:
# it stops gdm and unloads the stock stack, and always tries to restore both.
#   sudo systemd-run --unit=nvrs-trace --collect --property=RuntimeMaxSec=1500 bash tools/trace_stock_boot.sh
# AGENTS.md: mmiotrace of the original driver can oops; this needs the user's explicit confirmation (given for this run).
set -u
ROOT=$(cd "$(dirname "$0")/.." && pwd)
PCI=0000:0b:00.0
STAMP=$(date -u +%Y%m%dT%H%M%SZ)
LOG="$ROOT/reports/stock-boot-$STAMP.log"
TRACE="$ROOT/reports/stock-boot-$STAMP.mmiotrace"
T=/sys/kernel/tracing
HUNG=0
say() { printf '%s %s\n' "$(date -u +%T)" "$*" | tee -a "$LOG"; sync; }

restore() {
    if [ "$HUNG" = 1 ]; then
        say "STOPPED: nvidia-smi timed out under mmiotrace; NOT touching modules, tracer or gdm. Use a TTY/SSH; see AGENTS.md emergency path."
        return
    fi
    [ -n "${CATPID:-}" ] && { kill "$CATPID" 2>/dev/null; wait "$CATPID" 2>/dev/null; }
    # mmiotrace takes every CPU but the boot CPU offline while it is the current tracer, so make sure it is really off
    # (a failed write here once left the machine on one CPU): retry and verify.
    for i in 1 2 3 4 5; do
        echo nop > $T/current_tracer 2>>"$LOG"
        [ "$(cat $T/current_tracer)" = nop ] && break
        sleep 1
    done
    say "RESTORE: tracer $(cat $T/current_tracer), CPUs online: $(cat /sys/devices/system/cpu/online)"
    if [ "$(cat $T/current_tracer)" != nop ]; then say "WARNING: mmiotrace is still on; run: echo nop | sudo tee $T/current_tracer"; fi
    say "loading the rest of the stock stack"
    for m in nvidia nvidia_modeset nvidia_uvm nvidia_drm; do timeout 60 modprobe "$m" 2>&1 | tee -a "$LOG"; done
    say "RESTORE: starting gdm"
    systemctl start gdm 2>&1 | tee -a "$LOG"
    say "driver on $PCI: $(basename "$(readlink /sys/bus/pci/devices/$PCI/driver 2>/dev/null)"); tainted $(cat /proc/sys/kernel/tainted)"
    say "trace: $TRACE ($(stat -c %s "$TRACE" 2>/dev/null) bytes)"
}
trap restore EXIT

say "start; kernel $(uname -r) tainted $(cat /proc/sys/kernel/tainted)"
sysctl -w kernel.panic=30 2>&1 | tee -a "$LOG"
systemctl stop gdm
for i in $(seq 1 30); do users=$(lsof -t /dev/nvidia* 2>/dev/null | sort -u | tr '\n' ' '); [ -z "$users" ] && break; sleep 1; done
[ -n "${users:-}" ] && { say "ABORT: still using /dev/nvidia*: $users"; exit 1; }
for m in nvidia_drm nvidia_modeset nvidia_uvm nvidia; do
    ok=0
    for i in $(seq 1 30); do timeout 60 rmmod "$m" >>"$LOG" 2>&1 && { ok=1; break; }; sleep 1; done
    [ "$ok" = 1 ] || { say "ABORT: rmmod $m failed; nothing traced"; exit 1; }
done
say "stock stack unloaded; GPU driver: $(basename "$(readlink /sys/bus/pci/devices/$PCI/driver 2>/dev/null)")"

echo 65536 > $T/buffer_size_kb
echo mmiotrace > $T/current_tracer || { say "ABORT: cannot enable mmiotrace"; exit 1; }
cat $T/trace_pipe > "$TRACE" &
CATPID=$!
say "mmiotrace on, writing $TRACE"
echo "MARK: modprobe nvidia" > $T/trace_marker
timeout 120 modprobe nvidia 2>&1 | tee -a "$LOG"
echo "MARK: nvidia-smi (first open, GSP boot)" > $T/trace_marker
timeout 300 nvidia-smi --query-gpu=name,pstate --format=csv,noheader 2>&1 | tee -a "$LOG"
rc=${PIPESTATUS[0]}
say "nvidia-smi rc=$rc"
[ "$rc" = 124 ] && HUNG=1
echo "MARK: done" > $T/trace_marker
sleep 2
dmesg | tail -30 | tee -a "$LOG"
