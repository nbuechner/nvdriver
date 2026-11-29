#!/usr/bin/env python3
"""Compiler-exact oracle for src/nvidia/src/gpu/fwsec.rs.

Compiles the FWSEC structures and a line-by-line transliteration of s_vbiosPatchInterfaceData and
the signature-offset loop of kvbiosPrepareFwsecCmd_TU102 (open-gpu-kernel-modules 620.73.04,
kern_vbios_tu102.c) over deterministic synthetic DMEM images, then compares the output with the
GOLDEN_* constants in the Rust test module.
    python3 tools/oracle_gsp_fwsec.py          # check
    python3 tools/oracle_gsp_fwsec.py --print  # show the C values
"""
import json, os, re, subprocess, sys, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
RS = os.path.join(HERE, "..", "src", "nvidia", "src", "gpu", "fwsec.rs")

C = r'''
#include <stdio.h>
#include <string.h>
#include <stddef.h>
#include <stdint.h>
typedef uint8_t NvU8; typedef uint16_t NvU16; typedef uint32_t NvU32; typedef uint64_t NvU64;
#define NV_OK 0
#define NV_ERR_INVALID_DATA 0x25
#define NV_ERR_INVALID_OFFSET 0x37
#define NV_ERR_NOT_SUPPORTED 0x56
typedef struct { NvU8 version, headerSize, entrySize, entryCount; } FALCON_APPLICATION_INTERFACE_HEADER_V1;
typedef struct { NvU32 id, dmemOffset; } FALCON_APPLICATION_INTERFACE_ENTRY_V1;
#define FALCON_APPLICATION_INTERFACE_ENTRY_ID_DMEMMAPPER (0x4)
typedef struct { NvU32 signature; NvU16 version; NvU16 size; NvU32 cmd_in_buffer_offset, cmd_in_buffer_size, cmd_out_buffer_offset, cmd_out_buffer_size, nvf_img_data_buffer_offset, nvf_img_data_buffer_size, printfBufferHdr, ucode_build_time_stamp, ucode_signature, init_cmd, ucode_feature, ucode_cmd_mask0, ucode_cmd_mask1, multiTgtTbl; } FALCON_APPLICATION_INTERFACE_DMEM_MAPPER_V3;
typedef struct { NvU32 version; NvU32 size; NvU64 gfwImageOffset; NvU32 gfwImageSize; NvU32 flags; } FWSECLIC_READ_VBIOS_DESC;
typedef struct { NvU32 version, size, frtsRegionOffset4K, frtsRegionSize, frtsRegionMediaType; } FWSECLIC_FRTS_REGION_DESC;
typedef struct { FWSECLIC_READ_VBIOS_DESC readVbiosDesc; FWSECLIC_FRTS_REGION_DESC frtsRegionDesc; } FWSECLIC_FRTS_CMD;
static int portSafeAddU32(NvU32 a, NvU32 b, NvU32 *r){ NvU64 s=(NvU64)a+b; if(s>0xffffffffULL) return 0; *r=(NvU32)s; return 1; }
#define NvBool int
#define NV_TRUE 1
#define NV_FALSE 0
#define NV_PRINTF(...) do{}while(0)
#define LEVEL_ERROR 0
/* ---- verbatim from kern_vbios_tu102.c (NV_STATUS/NvU8 prefixes adapted) ---- */
static NvU32 s_vbiosPatchInterfaceData(NvU8 *pMappedData, const NvU32 mappedDataSize, const NvU32 cmd,
    const void *pCmdBuffer, const NvU32 cmdBufferSize, const NvU32 interfaceOffset)
{
    FALCON_APPLICATION_INTERFACE_HEADER_V1 *pIntFaceHdr = NULL;
    FALCON_APPLICATION_INTERFACE_ENTRY_V1 *pIntFaceEntry = NULL;
    FALCON_APPLICATION_INTERFACE_DMEM_MAPPER_V3 *pDmemMapper = NULL;
    NvBool bSafe; NvU32 index; NvU32 curOffset; NvU32 nextOffset;
    if (interfaceOffset >= mappedDataSize) return NV_ERR_INVALID_OFFSET;
    bSafe = portSafeAddU32(interfaceOffset, sizeof(*pIntFaceHdr), &nextOffset);
    if (!bSafe || nextOffset > mappedDataSize) return NV_ERR_INVALID_OFFSET;
    pIntFaceHdr = (FALCON_APPLICATION_INTERFACE_HEADER_V1 *) (pMappedData + interfaceOffset);
    if (pIntFaceHdr->entryCount < 2) return NV_ERR_INVALID_DATA;
    curOffset = nextOffset;
    for (index = 0; index < pIntFaceHdr->entryCount; index++)
    {
        if (curOffset >= mappedDataSize) return NV_ERR_INVALID_OFFSET;
        bSafe = portSafeAddU32(curOffset, sizeof(*pIntFaceEntry), &nextOffset);
        if (!bSafe || nextOffset > mappedDataSize) return NV_ERR_INVALID_OFFSET;
        pIntFaceEntry = (FALCON_APPLICATION_INTERFACE_ENTRY_V1 *) (pMappedData + curOffset);
        curOffset = nextOffset;
        if (pIntFaceEntry->id == FALCON_APPLICATION_INTERFACE_ENTRY_ID_DMEMMAPPER)
        {
            NvU32 dmemMapperMaxOffset;
            if (pIntFaceEntry->dmemOffset >= mappedDataSize) return NV_ERR_INVALID_OFFSET;
            bSafe = portSafeAddU32(pIntFaceEntry->dmemOffset, sizeof(*pDmemMapper), &dmemMapperMaxOffset);
            if (!bSafe || dmemMapperMaxOffset > mappedDataSize) return NV_ERR_INVALID_OFFSET;
            pDmemMapper = (FALCON_APPLICATION_INTERFACE_DMEM_MAPPER_V3 *) (pMappedData + pIntFaceEntry->dmemOffset);
        }
    }
    if (!pDmemMapper) return NV_ERR_INVALID_DATA;
    pDmemMapper->init_cmd = cmd;
    if (pDmemMapper->cmd_in_buffer_size < cmdBufferSize) { NV_PRINTF(); }
    if (pDmemMapper->cmd_in_buffer_offset >= mappedDataSize) return NV_ERR_INVALID_OFFSET;
    bSafe = portSafeAddU32(pIntFaceEntry->dmemOffset, cmdBufferSize, &nextOffset);
    if (!bSafe || nextOffset > mappedDataSize) return NV_ERR_INVALID_OFFSET;
    memcpy(pMappedData + pDmemMapper->cmd_in_buffer_offset, pCmdBuffer, cmdBufferSize);
    return NV_OK;
}
/* ---- end verbatim ---- */
static void hex(const char*tag,const void*p,size_t n){printf("%s ",tag);for(size_t i=0;i<n;i++)printf("%02x",((const unsigned char*)p)[i]);printf("\n");}
#define SZ 0x400
static void w32(NvU8*b,int at,NvU32 v){memcpy(b+at,&v,4);}
/* Deterministic image: pattern fill, interface table at 0x100 with `n` entries given. */
static void build(NvU8*b,int count,NvU32 e0id,NvU32 e0off,NvU32 e1id,NvU32 e1off,NvU32 e2id,NvU32 e2off,NvU32 cmd_in_off){
  for(int i=0;i<SZ;i++) b[i]=(NvU8)((i*7+3)&0xff);
  b[0x100]=1;b[0x101]=4;b[0x102]=8;b[0x103]=(NvU8)count;
  w32(b,0x104,e0id);w32(b,0x108,e0off);w32(b,0x10c,e1id);w32(b,0x110,e1off);w32(b,0x114,e2id);w32(b,0x118,e2off);
  FALCON_APPLICATION_INTERFACE_DMEM_MAPPER_V3*m=(void*)(b+0x300);
  memset(m,0,sizeof *m); m->signature=0x50414d44; m->version=3; m->size=sizeof *m;
  m->cmd_in_buffer_offset=cmd_in_off; m->cmd_in_buffer_size=0x30;
}
static void patch(const char*name,NvU8*b,NvU32 cmd,const void*cb,NvU32 n){
  NvU32 st=s_vbiosPatchInterfaceData(b,SZ,cmd,cb,n,0x100); printf("%s %x:",name,st);
  for(int i=0;i<SZ;i++)printf("%02x",b[i]); printf("\n");}
static NvU32 selsig(NvU32 fuse,NvU32 vers,NvU32 sigSize,NvU32 total,NvU32*off){
  NvU32 ucodeVersionVal=1u<<fuse, hsSigVersions=vers, sigOffset, sigMaxOffset;
  if((ucodeVersionVal&hsSigVersions)==0) return NV_ERR_NOT_SUPPORTED;
  sigOffset=0;
  while((ucodeVersionVal&hsSigVersions&1)==0){ sigOffset+=(hsSigVersions&1)*sigSize; hsSigVersions>>=1; ucodeVersionVal>>=1; }
  if(sigOffset>=total) return NV_ERR_INVALID_OFFSET;
  if(!portSafeAddU32(sigOffset,sigSize,&sigMaxOffset)||sigMaxOffset>total) return NV_ERR_INVALID_OFFSET;
  *off=sigOffset; return NV_OK; }
int main(void){
  FWSECLIC_READ_VBIOS_DESC rv; memset(&rv,0,sizeof rv); rv.version=1; rv.size=sizeof rv; rv.flags=2;
  FWSECLIC_FRTS_CMD fc; memset(&fc,0,sizeof fc); fc.frtsRegionDesc.version=1; fc.frtsRegionDesc.size=sizeof fc.frtsRegionDesc;
  fc.frtsRegionDesc.frtsRegionOffset4K=(NvU32)(0x3ffae00000ULL>>12); fc.frtsRegionDesc.frtsRegionSize=0x100; fc.frtsRegionDesc.frtsRegionMediaType=2; fc.readVbiosDesc=rv;
  hex("FRTS_CMD",&fc,44); hex("SB_CMD",&rv,sizeof rv);
  NvU8 b[SZ];
  /* A: FRTS cmd, mapper is entry 1, last entry offset small */
  build(b,3,1,0x200,4,0x300,2,0x210,0x350); patch("PATCH_A",b,0x15,&fc,sizeof fc);
  /* B: SB cmd */
  build(b,3,1,0x200,4,0x300,2,0x210,0x350); patch("PATCH_B",b,0x19,&rv,sizeof rv);
  /* C: fewer than two entries */
  build(b,1,4,0x300,0,0,0,0,0x350); patch("PATCH_C",b,0x15,&fc,sizeof fc);
  /* D: no mapper entry */
  build(b,3,1,0x200,2,0x210,3,0x220,0x350); patch("PATCH_D",b,0x15,&fc,sizeof fc);
  /* E: cmd_in_buffer_offset beyond the image */
  build(b,3,1,0x200,4,0x300,2,0x210,0x400); patch("PATCH_E",b,0x15,&fc,sizeof fc);
  /* F: quirk - last entry's dmemOffset + size > image although the mapper itself is fine */
  build(b,3,1,0x200,4,0x300,2,0x3f0,0x350); patch("PATCH_F",b,0x15,&fc,sizeof fc);
  struct {NvU32 f,v,s,t;} c[]={{0,1,96,96},{1,3,96,192},{2,5,96,192},{1,5,96,192},{3,0xff,96,768},{0,3,96,96},{2,7,96,192},{1,0,96,192}};
  printf("SEL ");
  for(unsigned i=0;i<sizeof c/sizeof c[0];i++){NvU32 off=0xdead; NvU32 st=selsig(c[i].f,c[i].v,c[i].s,c[i].t,&off); printf("%x:%x;",st,st?0:off);}
  printf("\n");
  return 0;}
'''

def run_c():
    with tempfile.TemporaryDirectory() as d:
        src = os.path.join(d, "p.c"); exe = os.path.join(d, "p")
        open(src, "w").write(C)
        subprocess.run(["gcc", "-w", "-o", exe, src], check=True)
        out = subprocess.run([exe], check=True, capture_output=True, text=True).stdout
    vals = {}
    for line in out.splitlines():
        k, _, v = line.partition(" ")
        vals[k] = v
    return vals

def main():
    c = run_c()
    if "--print" in sys.argv:
        for k, v in c.items():
            print(k, v)
        return
    text = open(RS).read()
    golden = dict(re.findall(r'const GOLDEN_(\w+): &str =\s*"([^"]*)";', text))
    diffs = [{"case": k, "rust_golden": golden.get(k), "c": v} for k, v in c.items() if golden.get(k) != v]
    print(json.dumps({"name": "gsp_fwsec_c_parity", "passed": not diffs, "checked": len(c), "diffs": diffs}, indent=2))
    sys.exit(1 if diffs else 0)

main()
