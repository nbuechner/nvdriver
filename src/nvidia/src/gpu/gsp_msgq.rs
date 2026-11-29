//! The `msgq` shared-memory queue protocol between the CPU and GSP-RM (version 2.0), ported from
//! open-gpu-kernel-modules 620.73.04 `libraries/msgq/msgq.c` and `msgq_priv.h`.
//!
//! Each direction is a ring of fixed-size entries in shared memory behind a 32-byte
//! [`TxHeader`] that the *sending* side writes. The CPU creates the command queue (it is the
//! sender) **before** the GSP boots, and links the GSP's status queue (it is the receiver) after
//! it. Head and tail counters travel through GSP registers, not shared memory.
//!
//! Only header creation and link validation live here for now; element and RPC framing follow.

/// `MSGQ_VERSION_MAJOR` / `MSGQ_VERSION_MINOR`.
pub const MSGQ_VERSION_MAJOR: u16 = 2;
pub const MSGQ_VERSION_MINOR: u16 = 0;
/// `sizeof(msgqTxHeader)`.
pub const TX_HEADER_BYTES: usize = 32;
/// `MSGQ_MSG_SIZE_MIN`.
pub const MSGQ_MSG_SIZE_MIN: u32 = 16;
/// `MSGQ_META_MIN_ALIGN` / `MSGQ_META_MAX_ALIGN` (log2).
pub const MSGQ_META_MIN_ALIGN: u32 = 2;
pub const MSGQ_META_MAX_ALIGN: u32 = 16;

/// `msgqTxHeader`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TxHeader {
    pub version_major: u16,
    pub version_minor: u16,
    /// Total backing-store size in bytes.
    pub size: u32,
    pub msg_size: u32,
    pub msg_count: u32,
    /// Byte offset of the first entry.
    pub entry_off: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MsgqError {
    /// `msgqTxCreate` / `msgqRxLink` argument check failed (the reference returns -1 .. -12).
    Invalid(i32),
}

impl TxHeader {
    /// `msgqTxCreate`: the header the sender writes at the start of its backing store.
    /// `entry_align` is the log2 entry alignment (`RM_PAGE_SHIFT` for the RM queues).
    pub fn create(
        size: u32,
        msg_size: u32,
        hdr_align: u32,
        entry_align: u32,
    ) -> Result<Self, MsgqError> {
        if msg_size < MSGQ_MSG_SIZE_MIN || msg_size > size {
            return Err(MsgqError::Invalid(-1));
        }
        if !(MSGQ_META_MIN_ALIGN..=MSGQ_META_MAX_ALIGN).contains(&hdr_align)
            || !(MSGQ_META_MIN_ALIGN..=MSGQ_META_MAX_ALIGN).contains(&entry_align)
        {
            return Err(MsgqError::Invalid(-1));
        }
        let a = 1u32 << entry_align;
        let entry_off = (TX_HEADER_BYTES as u32).div_ceil(a) * a;
        if size < entry_off.saturating_add(msg_size) {
            return Err(MsgqError::Invalid(-1));
        }
        Ok(Self {
            version_major: MSGQ_VERSION_MAJOR,
            version_minor: MSGQ_VERSION_MINOR,
            size,
            msg_size,
            msg_count: (size - entry_off) / msg_size,
            entry_off,
        })
    }

    pub fn write_le(&self, out: &mut [u8; TX_HEADER_BYTES]) {
        super::nomem::zero(out);
        out[0..2].copy_from_slice(&self.version_major.to_le_bytes());
        out[2..4].copy_from_slice(&self.version_minor.to_le_bytes());
        out[4..8].copy_from_slice(&self.size.to_le_bytes());
        out[8..12].copy_from_slice(&self.msg_size.to_le_bytes());
        out[12..16].copy_from_slice(&self.msg_count.to_le_bytes());
        out[16..20].copy_from_slice(&self.entry_off.to_le_bytes());
    }

    pub fn read_le(b: &[u8; TX_HEADER_BYTES]) -> Self {
        let u32_at = |o: usize| u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]);
        Self {
            version_major: u16::from_le_bytes([b[0], b[1]]),
            version_minor: u16::from_le_bytes([b[2], b[3]]),
            size: u32_at(4),
            msg_size: u32_at(8),
            msg_count: u32_at(12),
            entry_off: u32_at(16),
        }
    }

    /// `msgqRxLink`'s checks on the other side's header `self` for a queue of `size` bytes with
    /// entries of `msg_size`.
    pub fn check_link(&self, size: u32, msg_size: u32) -> Result<(), MsgqError> {
        if msg_size < MSGQ_MSG_SIZE_MIN {
            return Err(MsgqError::Invalid(-2));
        }
        if msg_size > size {
            return Err(MsgqError::Invalid(-3));
        }
        if (self.entry_off as usize) < TX_HEADER_BYTES {
            return Err(MsgqError::Invalid(-12));
        }
        if self.entry_off > size - msg_size {
            return Err(MsgqError::Invalid(-6));
        }
        if self.size != size {
            return Err(MsgqError::Invalid(-7));
        }
        if self.msg_size != msg_size {
            return Err(MsgqError::Invalid(-8));
        }
        if self.version_major != MSGQ_VERSION_MAJOR {
            return Err(MsgqError::Invalid(-9));
        }
        if self.msg_count != (size - self.entry_off) / msg_size {
            return Err(MsgqError::Invalid(-10));
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rm_command_queue_header_matches_the_reference_arithmetic() {
        // `_getMsgQueueParams`: 256 KiB command queue, 4 KiB elements, entries aligned to a page.
        let h = TxHeader::create(0x4_0000, 0x1000, 2, 12).unwrap();
        assert_eq!(h.entry_off, 0x1000);
        assert_eq!(h.msg_count, 63);
        let mut raw = [0u8; TX_HEADER_BYTES];
        h.write_le(&mut raw);
        assert_eq!(
            raw,
            [
                2, 0, 0, 0, // version 2.0
                0, 0, 4, 0, // size 0x40000
                0, 0x10, 0, 0, // msgSize 0x1000
                63, 0, 0, 0, // msgCount
                0, 0x10, 0, 0, // entryOff 0x1000
                0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 // reserved
            ]
        );
        assert_eq!(TxHeader::read_le(&raw), h);
    }

    #[test]
    fn status_queue_header_from_the_gsp_links() {
        let gsp = TxHeader::create(0x8_0000, 0x1000, 2, 12).unwrap();
        assert_eq!(gsp.msg_count, 127);
        assert!(gsp.check_link(0x8_0000, 0x1000).is_ok());
        assert_eq!(
            gsp.check_link(0x4_0000, 0x1000),
            Err(MsgqError::Invalid(-7))
        );
        assert_eq!(gsp.check_link(0x8_0000, 0x800), Err(MsgqError::Invalid(-8)));
        let mut bad = gsp;
        bad.version_major = 1;
        assert_eq!(
            bad.check_link(0x8_0000, 0x1000),
            Err(MsgqError::Invalid(-9))
        );
        let mut bad = gsp;
        bad.msg_count = 126;
        assert_eq!(
            bad.check_link(0x8_0000, 0x1000),
            Err(MsgqError::Invalid(-10))
        );
        // An all-zero (not yet written) header is rejected, not mistaken for a queue.
        let zero = TxHeader::read_le(&[0; TX_HEADER_BYTES]);
        assert!(zero.check_link(0x8_0000, 0x1000).is_err());
    }

    #[test]
    fn create_rejects_bad_arguments() {
        assert!(TxHeader::create(0x4_0000, 8, 2, 12).is_err()); // below MSGQ_MSG_SIZE_MIN
        assert!(TxHeader::create(0x1000, 0x2000, 2, 12).is_err()); // msgSize > size
        assert!(TxHeader::create(0x4_0000, 0x1000, 1, 12).is_err()); // header align out of range
        assert!(TxHeader::create(0x1800, 0x1000, 2, 12).is_err()); // no room for one entry
    }
}
