//! GMCAPI framing and the system-information payload of the `GMCAPI_CMD_GSP_INIT` handshake of
//! 620.73.04 (`interface/gmcapi/gmcapi_base.h`, `gmcapi_system_info.h`, `gmcapi_table.h`;
//! `gpuSendGmcRpc_KERNEL`, `kgspSendRpc_IMPL`, `GspMsgQueueSendCommand`, `_kgspEncodeSystemInfo`).
//!
//! A GMCAPI request travels in one queue record: the 24-byte MCTP/NVDM element header (type
//! `NVDM_TYPE_GMCAPI`), then a 40-byte [`GmcapiHeader`], then the payload.
use super::gsp_nvkv::Nvkv;
use super::gsp_rpc::{
    mctp_create_nvdm_header, mctp_create_transport_header, MCTP_MAGIC, MSG_ELEM_HDR_620_NO_ENC,
    NVDM_TYPE_GMCAPI,
};

/// `GMCAPI_ID(GSP_MGMT, 0x0001)`: `(category 0x01 << 16) | 0x0001`.
pub const GMCAPI_CMD_GSP_INIT: u32 = 0x0001_0001;
/// `sizeof(GMCAPI_HEADER)`.
pub const GMCAPI_HEADER_BYTES: usize = 40;
/// `GMCAPI_HEADER_COMMAND_FLAGS_RESPONSE`.
pub const GMCAPI_FLAG_RESPONSE: u32 = 0x0100_0000;
const COMMAND_ID_MASK: u32 = 0x00ff_ffff;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GmcapiError {
    BufferTooSmall,
    BadFrame,
}

/// `GMCAPI_HEADER` of a request.
pub fn encode_header(out: &mut [u8], command: u32, size: u32, sequence: u64, max_response: u32) {
    let mut i = 0;
    while i < GMCAPI_HEADER_BYTES {
        out[i] = core::hint::black_box(0);
        i += 1;
    }
    out[0..4].copy_from_slice(&command.to_le_bytes());
    out[4..8].copy_from_slice(&size.to_le_bytes());
    out[8..16].copy_from_slice(&sequence.to_le_bytes());
    out[16..20].copy_from_slice(&max_response.to_le_bytes());
}

/// Builds the queue record for a GMCAPI request whose payload is already at
/// `frame[MSG_ELEM_HDR_620_NO_ENC + GMCAPI_HEADER_BYTES ..][..payload_len]`: fills the element
/// header and the GMCAPI header. Returns the record length (`mctpPayloadSize`).
pub fn finish_request(
    frame: &mut [u8],
    command: u32,
    sequence: u64,
    payload_len: usize,
    max_response: u32,
) -> Result<usize, GmcapiError> {
    let body = GMCAPI_HEADER_BYTES + payload_len;
    let total = MSG_ELEM_HDR_620_NO_ENC + body;
    if frame.len() < total {
        return Err(GmcapiError::BufferTooSmall);
    }
    // GspMsgQueueSendCommand: SOM = EOM = 1, sequence 0, NVDM type GMCAPI.
    let w = |f: &mut [u8], o: usize, v: u32| f[o..o + 4].copy_from_slice(&v.to_le_bytes());
    w(frame, 0, MCTP_MAGIC);
    w(frame, 4, total as u32);
    w(frame, 8, mctp_create_transport_header(1, 1, 0, 0, 0));
    w(frame, 12, mctp_create_nvdm_header(NVDM_TYPE_GMCAPI));
    w(frame, 16, body as u32); // nvdmPayloadSize
    w(frame, 20, 0); // reserved
    encode_header(
        &mut frame[MSG_ELEM_HDR_620_NO_ENC..],
        command,
        payload_len as u32,
        sequence,
        max_response,
    );
    Ok(total)
}

/// A decoded GMCAPI message (response or event) from the status queue.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct GmcapiMessage {
    pub command: u32,
    pub is_response: bool,
    pub sequence: u64,
    pub size: u32,
    /// `response.status` (for requests this field is `max_response_size`).
    pub status: u32,
    /// Byte offset of the data inside the frame.
    pub data_offset: usize,
}

/// Parses a status-queue record that carries a GMCAPI message.
pub fn parse_message(frame: &[u8]) -> Result<GmcapiMessage, GmcapiError> {
    let hdr = MSG_ELEM_HDR_620_NO_ENC;
    if frame.len() < hdr + GMCAPI_HEADER_BYTES {
        return Err(GmcapiError::BadFrame);
    }
    let r = |o: usize| u32::from_le_bytes([frame[o], frame[o + 1], frame[o + 2], frame[o + 3]]);
    let magic = r(0);
    if magic != MCTP_MAGIC && magic != 0x5345_454e {
        return Err(GmcapiError::BadFrame);
    }
    if r(12) != mctp_create_nvdm_header(NVDM_TYPE_GMCAPI) {
        return Err(GmcapiError::BadFrame);
    }
    let size = r(hdr + 4);
    let data_offset = hdr + GMCAPI_HEADER_BYTES;
    if data_offset + size as usize > frame.len() {
        return Err(GmcapiError::BadFrame);
    }
    let cmd = r(hdr);
    Ok(GmcapiMessage {
        command: cmd & COMMAND_ID_MASK,
        is_response: cmd & GMCAPI_FLAG_RESPONSE != 0,
        sequence: u64::from(r(hdr + 8)) | (u64::from(r(hdr + 12)) << 32),
        size,
        status: r(hdr + 16),
        data_offset,
    })
}

// `NVGMC_SI_*` keys (`gmcapi_system_info.h`).
const K_PCI_DEVICE_ID: u64 = 0x0001; // + SUB_DEVICE_ID, REVISION_ID
const K_PCI_CONFIG_MIRROR_BASE: u64 = 0x0010; // + SIZE
const K_HOST_ARCH: u64 = 0x0070;
const K_HOST_OS_TYPE: u64 = 0x0071;
const K_HOST_PAGE_SIZE: u64 = 0x0078;
const K_DEFAULT_TIMEOUT_US_VGPU: u64 = 0x00a0; // + GRAPHICS_MODE, COMPUTE_MODE
const K_PCIE_FLAGS: u64 = 0x1000; // + PLATFORM_FLAGS, FEATURE_FLAGS, VF_FLAGS
const K_GPU_PHYS_ADDR: u64 = 0x1010; // + FB_ADDR, INST_ADDR, IO_ADDR
const K_NV_DOMAIN_BUS_DEVICE_FUNC: u64 = 0x1020;
const K_CONSOLE_MEM_SIZE: u64 = 0x1031; // + MAX_USER_VA
const K_KERNEL_DRIVER_NAME: u64 = 0x1100;
const K_KERNEL_DRIVER_VERSION_STRING: u64 = 0x1101;
const K_KERNEL_DRIVER_CHANGELIST: u64 = 0x1102;
const K_UNSTABLE_INTERFACE_SUPPORT: u64 = 0x1110;

/// `NV_GPU_DEFAULT_TIMEOUT_US_*` (`g_gpu_nvoc.h`).
pub const TIMEOUT_US_VGPU: u32 = 1_800_000;
pub const TIMEOUT_US_GRAPHICS: u32 = 4_000_000;
pub const TIMEOUT_US_COMPUTE: u32 = 30_000_000;
/// `NV_PCFG` (`0x88000..=0x88fff`): the PCI config space mirror in BAR0.
pub const PCI_CONFIG_MIRROR_BASE: u32 = 0x8_8000;
pub const PCI_CONFIG_MIRROR_SIZE: u32 = 0x1000;
/// `NV_VERSION_STRING` and `NV_BUILD_CHANGELIST_NUM` of 620.73.04 (Linux).
pub const DRIVER_VERSION: &[u8] = b"620.73.04";
pub const DRIVER_CHANGELIST: u32 = 39_357_056;

/// The system information this driver can currently supply. Keys whose source is absent are left
/// out, exactly as the reference does ("emits keys only when the corresponding source is present").
#[derive(Clone, Copy, Debug, Default)]
pub struct SystemInfo {
    pub pci_device_id: u32,
    pub pci_sub_device_id: u32,
    pub pci_revision_id: u32,
    /// `gpuPhysAddr` (BAR0), `gpuPhysFbAddr` (BAR1), `gpuPhysInstAddr` (BAR2/3), `gpuPhysIoAddr`.
    pub gpu_phys_addr: u64,
    pub gpu_phys_fb_addr: u64,
    pub gpu_phys_inst_addr: u64,
    pub gpu_phys_io_addr: u64,
    /// `nvDomainBusDeviceFunc` (`gpuEncodeDomainBusDevice`).
    pub domain_bus_device_func: u64,
    pub host_page_size: u32,
    pub max_user_va: u64,
    pub console_mem_size: u64,
    pub pcie_flags: u64,
    pub platform_flags: u64,
    pub feature_flags: u64,
}

/// `NVGMC_SI_PLATFORM_FLAGS_IS_PRIMARY` (bit 2).
pub const PLATFORM_FLAGS_IS_PRIMARY: u64 = 1 << 2;

/// The `_kgspEncodeSystemInfo` subset above, in the reference's order. Run once with an empty
/// buffer to measure, then again to write.
pub fn encode_system_info(k: &mut Nvkv<'_>, s: &SystemInfo) {
    k.seq32(
        0,
        K_PCI_DEVICE_ID,
        &[s.pci_device_id, s.pci_sub_device_id, s.pci_revision_id],
    );
    k.seq64(
        0,
        K_GPU_PHYS_ADDR,
        &[
            s.gpu_phys_addr,
            s.gpu_phys_fb_addr,
            s.gpu_phys_inst_addr,
            s.gpu_phys_io_addr,
        ],
    );
    k.seq64(0, K_NV_DOMAIN_BUS_DEVICE_FUNC, &[s.domain_bus_device_func]);
    k.imm32(0, K_HOST_ARCH, 1); // NVGMC_SI_HOST_ARCH_X86_64
    k.imm32(0, K_HOST_OS_TYPE, 1); // NVGMC_SI_HOST_OS_TYPE_UNIX
    k.seq32(
        0,
        K_PCI_CONFIG_MIRROR_BASE,
        &[PCI_CONFIG_MIRROR_BASE, PCI_CONFIG_MIRROR_SIZE],
    );
    k.seq64(0, K_CONSOLE_MEM_SIZE, &[s.console_mem_size, s.max_user_va]);
    k.imm32(0, K_HOST_PAGE_SIZE, s.host_page_size);
    k.seq32(
        0,
        K_DEFAULT_TIMEOUT_US_VGPU,
        &[TIMEOUT_US_VGPU, TIMEOUT_US_GRAPHICS, TIMEOUT_US_COMPUTE],
    );
    k.seq64(
        0,
        K_PCIE_FLAGS,
        &[s.pcie_flags, s.platform_flags, s.feature_flags, 0],
    );
    k.string8(0, K_KERNEL_DRIVER_NAME, b"NVRM");
    k.string8(0, K_KERNEL_DRIVER_VERSION_STRING, DRIVER_VERSION);
    k.imm32(0, K_KERNEL_DRIVER_CHANGELIST, DRIVER_CHANGELIST);
    // UNSTABLE_INTERFACE_SUPPORT_RPC (bit 0) | _EVENTS (bit 1).
    k.imm32(0, K_UNSTABLE_INTERFACE_SUPPORT, 0b11);
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use std::vec;

    #[test]
    fn request_record_layout_matches_the_reference_structs() {
        let mut f = vec![0xEEu8; 24 + 40 + 16];
        f[64..80].copy_from_slice(&[1; 16]);
        let n = finish_request(&mut f, GMCAPI_CMD_GSP_INIT, 7, 16, 0xc000).unwrap();
        assert_eq!(n, 24 + 40 + 16);
        let w = |o: usize| u32::from_le_bytes(f[o..o + 4].try_into().unwrap());
        assert_eq!(w(0), 0x4d43_5450); // "MCTP"
        assert_eq!(w(4), 80); // mctpPayloadSize = element header + body
        assert_eq!(w(8), 0xc000_0001); // SOM | EOM | version 1
        assert_eq!(w(12), 0x2610_de7e); // NVDM type 0x26, vendor 0x10de, type 0x7e
        assert_eq!(w(16), 56); // nvdmPayloadSize = GMCAPI header + payload
        assert_eq!(w(20), 0);
        assert_eq!(w(24), 0x0001_0001); // command
        assert_eq!(w(28), 16); // size
        assert_eq!(u64::from_le_bytes(f[32..40].try_into().unwrap()), 7);
        assert_eq!(w(40), 0xc000); // max_response_size
        assert!(f[44..64].iter().all(|&b| b == 0)); // reserved[5]
        assert_eq!(&f[64..80], &[1u8; 16]); // payload untouched
    }

    #[test]
    fn parses_a_response_and_rejects_foreign_frames() {
        let mut f = vec![0u8; 24 + 40 + 8];
        let n = finish_request(&mut f, GMCAPI_CMD_GSP_INIT, 5, 8, 0).unwrap();
        // Turn it into a response: flag in the command, status in the union.
        f[24..28].copy_from_slice(&(GMCAPI_CMD_GSP_INIT | GMCAPI_FLAG_RESPONSE).to_le_bytes());
        f[40..44].copy_from_slice(&0x1234u32.to_le_bytes());
        let m = parse_message(&f[..n]).unwrap();
        assert_eq!(m.command, GMCAPI_CMD_GSP_INIT);
        assert!(m.is_response);
        assert_eq!(m.sequence, 5);
        assert_eq!(m.size, 8);
        assert_eq!(m.status, 0x1234);
        assert_eq!(m.data_offset, 64);
        assert_eq!(parse_message(&f[..30]), Err(GmcapiError::BadFrame));
        let mut rpc = f.clone();
        rpc[12..16].copy_from_slice(&mctp_create_nvdm_header(0x25).to_le_bytes());
        assert_eq!(parse_message(&rpc), Err(GmcapiError::BadFrame));
        f[28..32].copy_from_slice(&1000u32.to_le_bytes()); // size beyond the frame
        assert_eq!(parse_message(&f), Err(GmcapiError::BadFrame));
    }

    #[test]
    fn system_info_stream_has_the_expected_shape() {
        let s = SystemInfo {
            pci_device_id: 0x2803,
            pci_sub_device_id: 0x1234_10de,
            pci_revision_id: 0xa1,
            host_page_size: 4096,
            max_user_va: 0x7fff_ffff_ffff,
            ..SystemInfo::default()
        };
        let mut none = [0u8; 0];
        let mut m = Nvkv::begin(&mut none);
        encode_system_info(&mut m, &s);
        let words = m.end() as usize;
        let mut buf = vec![0u8; words * 8];
        let mut k = Nvkv::begin(&mut buf);
        encode_system_info(&mut k, &s);
        assert!(!k.overflowed());
        assert_eq!(k.end() as usize, words);
        let w = |i: usize| u64::from_le_bytes(buf[i * 8..i * 8 + 8].try_into().unwrap());
        // First instruction: SEQ32 x3 at key 1; data follow packed two per word.
        assert_eq!(w(0), 0x0000_0003_1000_0001);
        assert_eq!(w(1), 0x1234_10de_0000_2803);
        assert_eq!(w(2), 0xa1);
        // Everything is whole words and the stream is not trivially short.
        assert!(words > 30);
    }
}
