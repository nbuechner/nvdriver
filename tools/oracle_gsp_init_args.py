#!/usr/bin/env python3
"""Compiler-exact oracle for src/nvidia/src/gpu/gsp_init_args.rs.

Builds GSP_ARGUMENTS_CACHED and the LibOS init-argument array with the real
open-gpu-kernel-modules 620.73.04 structs, following kgspPopulateGspRmInitArgs /
kgspSetupLibosInitArgs / _getMsgQueueParams, and compares the bytes with the GOLDEN_*
constants embedded in the Rust test module. Usage:
    OPEN_GPU_ROOT=<open-gpu-kernel-modules-620.73.04 checkout> python3 tools/oracle_gsp_init_args.py
"""
import json, os, re, subprocess, sys, tempfile

ROOT = os.environ.get("OPEN_GPU_ROOT", "/home/geodd/open-gpu-kernel-modules")
HERE = os.path.dirname(os.path.abspath(__file__))
RS = os.path.join(HERE, "..", "src", "nvidia", "src", "gpu", "gsp_init_args.rs")

C = r'''
#include <stdio.h>
#include <string.h>
#include <stddef.h>
#include "nvtypes.h"
#include "gpu/gsp/gsp_init_args.h"
#include "libos_init_args.h"
static NvU64 gen_id(const char *name){NvU64 id=0;for(int i=0;i<8;i++){unsigned char c=(unsigned char)*name++;if(!c)break;id=(id<<8)|c;}return id;}
static void hex(const char*tag,const void*p,size_t n){printf("%s ",tag);for(size_t i=0;i<n;i++)printf("%02x",((const unsigned char*)p)[i]);printf("\n");}
int main(void){
  /* _getMsgQueueParams (silicon, no CC) */
  NvU64 cmd=0x40000, stat=0x80000, q=cmd+stat;
  NvU32 numPtes=(NvU32)(q>>12);
  numPtes += (NvU32)((numPtes*8 + 4095)/4096);
  NvU64 ptSize=((NvU64)numPtes*8+4095)&~4095ULL;
  printf("PTES %u PTSIZE %llu\n", numPtes,(unsigned long long)ptSize);
  GSP_ARGUMENTS_CACHED a; memset(&a,0,sizeof a);
  a.magic=GSP_ARGUMENTS_MAGIC_VALUE; a.size=sizeof a;
  MESSAGE_QUEUE_INIT_ARGUMENTS*m=&a.messageQueueInitArguments;
  m->sharedMemPhysAddr=0x123450000ULL; m->pageTableEntryCount=numPtes; m->cmdQueueOffset=ptSize;
  m->statQueueOffset=m->cmdQueueOffset+cmd; m->queueElementHdrSize=24; m->queueElementSizeMin=4096;
  m->queueElementSizeMax=4096*16; m->queueHeaderAlign=4; m->queueElementAlign=12;
  a.flags|=GSP_ARGUMENTS_FLAG_STACK_IN_DMEM; a.gpuInstance=0;
  hex("ARGS",&a,sizeof a);
  a.bindataArgs.radix3=0x180000000ULL; a.bindataArgs.size=56128512;
  hex("ARGS_BINDATA",&a,sizeof a);
  a.rmStateMonitorBufferArgs.pa=0x40000000ULL; a.rmStateMonitorBufferArgs.size=4096;
  hex("ARGS_RMSTATE",&a,sizeof a);
  LibosMemoryRegionInitArgument l[10]; memset(l,0,sizeof l);
  const char*names[]={"LOGINIT","LOGINTR","LOGRM","LOGMNOC","LOGDBG","LOGROOT","LOGRMON","LOGKRNL"};
  NvU64 sizes[]={0x10000,0x10000,0x10000,0x10000,0x10000,0x1000,0x1000,0x10000};
  int idx;
  for(idx=0;idx<8;idx++){l[idx].kind=LIBOS_MEMORY_REGION_CONTIGUOUS;l[idx].loc=LIBOS_MEMORY_REGION_LOC_SYSMEM;
    l[idx].id8=gen_id(names[idx]);l[idx].pa=0x10000000ULL*(idx+1);l[idx].size=sizes[idx];}
  l[idx].kind=LIBOS_MEMORY_REGION_CONTIGUOUS;l[idx].loc=LIBOS_MEMORY_REGION_LOC_SYSMEM;
  l[idx].id8=gen_id("RMARGS");l[idx].pa=0x20000000ULL;l[idx].size=sizeof a;idx++;
  l[idx].kind=LIBOS_MEMORY_REGION_CONTIGUOUS;l[idx].loc=LIBOS_MEMORY_REGION_LOC_SYSMEM;
  l[idx].id8=gen_id("OOMRPT");l[idx].pa=0x30000000ULL;l[idx].size=16384;idx++;
  hex("LIBOS3",l,idx*sizeof l[0]);
  return 0;}
'''

def main():
    inc = ["src/common/inc", "src/nvidia/inc/kernel", "src/nvidia/inc", "src/common/uproc/os/common/include",
           "src/nvidia/arch/nvalloc/common/inc", "src/common/sdk/nvidia/inc", "src/nvidia/inc/libraries",
           "src/nvidia/generated"]
    with tempfile.TemporaryDirectory() as d:
        src = os.path.join(d, "p.c"); exe = os.path.join(d, "p")
        open(src, "w").write(C)
        cmd = ["gcc", "-w"] + ["-I" + os.path.join(ROOT, i) for i in inc] + ["-o", exe, src]
        subprocess.run(cmd, check=True)
        out = subprocess.run([exe], check=True, capture_output=True, text=True).stdout
    c = {}
    for line in out.splitlines():
        k, _, v = line.partition(" ")
        c[k] = v
    text = open(RS).read()
    golden = {k: re.search(r'const GOLDEN_%s_HEX: &str =\s*"([0-9a-f]+)";' % k, text) for k in ("ARGS", "ARGS_BINDATA", "ARGS_RMSTATE", "LIBOS3")}
    diffs = []
    for k in ("ARGS", "ARGS_BINDATA", "ARGS_RMSTATE", "LIBOS3"):
        g = golden[k].group(1) if golden[k] else None
        if g != c[k]:
            diffs.append({"case": k, "rust_golden": g, "c": c[k]})
    print(json.dumps({"name": "gsp_init_args_c_parity", "passed": not diffs, "checked": 4, "diffs": diffs}, indent=2))
    sys.exit(1 if diffs else 0)

main()
