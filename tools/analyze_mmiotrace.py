#!/usr/bin/env python3
"""Summarise an mmiotrace capture of the stock nvidia driver booting the GSP (tools/trace_stock_boot.sh).

    python3 tools/analyze_mmiotrace.py reports/stock-boot-<stamp>.mmiotrace [--bar0 0xfb000000]

Prints (1) every BAR0 write before the first GSP register write, and (2) the GSP/SEC2 falcon writes with the
repetitive DMA-transfer loop registers (DMATRFBASE/MOFFS/CMD) and the timer polls filtered out. BAR0 is the MAP with
the 16 MiB size. Lines interleaved by concurrent CPUs are skipped."""
import re, sys

path = sys.argv[1]
bar0 = int(sys.argv[sys.argv.index("--bar0") + 1], 16) if "--bar0" in sys.argv else 0xFB000000
rx = re.compile(r"^([RW]) (\d) (\d+\.\d+) (\d+) 0x([0-9a-f]+) 0x([0-9a-f]+) 0x([0-9a-f]+) (\d+)\s*$")
big = None
rows = []
for l in open(path):
    if l.startswith("MAP"):
        p = l.split()
        if int(p[5], 16) == 0x1000000 and int(p[3], 16) == bar0:
            big = p[2]
        continue
    m = rx.match(l)
    if m and m.group(4) == big:
        rows.append((m.group(1), float(m.group(3)), int(m.group(5), 16) - bar0, int(m.group(6), 16)))
t0 = rows[0][1]
first_gsp = next(r for r in rows if r[0] == "W" and 0x110000 <= r[2] < 0x112000)
print("== BAR0 writes before the first GSP write")
for r in rows:
    if r[0] == "W" and r[1] < first_gsp[1]:
        print(f"{r[1]-t0:8.4f} W {r[2]:#08x} = {r[3]:#010x}")
skip = {0x110114, 0x11011C, 0x110118, 0x840114, 0x84011C, 0x840118}
print("== GSP / SEC2 falcon writes (DMA loop registers filtered)")
for r in rows:
    if r[0] == "W" and (0x110000 <= r[2] < 0x112000 or 0x840000 <= r[2] < 0x842000) and r[2] not in skip:
        print(f"{r[1]-t0:8.4f} {'GSP ' if r[2] < 0x800000 else 'SEC2'} {r[2]:#08x} <= {r[3]:#010x}")
