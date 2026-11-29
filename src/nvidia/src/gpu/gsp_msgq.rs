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

use super::registers::RegisterIo;
use nv_rs_abi::NvStatus;

/// Shared-memory access for one queue's backing store; offsets are relative to its start (the
/// [`TxHeader`] sits at offset 0). The caller binds it to the command or status queue region.
pub trait QueueMem {
    fn write(&mut self, offset: usize, data: &[u8]) -> Result<(), NvStatus>;
    fn read(&mut self, offset: usize, out: &mut [u8]) -> Result<(), NvStatus>;
}

/// `NV_ERR_BUSY_RETRY`: no room in the command queue.
pub const ERR_BUSY: NvStatus = NvStatus(0x55);
/// `NV_ERR_INVALID_STATE`.
pub const ERR_STATE: NvStatus = NvStatus(0x40);
/// `NV_ERR_INVALID_PARAM_STRUCT`-class framing error on a received record.
pub const ERR_FRAMING: NvStatus = NvStatus(0x2f);

/// The sending side of a queue (`msgqTxCreate` ... `msgqTxSubmitBuffers`): the CPU's command queue.
#[derive(Clone, Copy, Debug)]
pub struct TxQueue {
    hdr: TxHeader,
    reg_head: u32,
    reg_tail: u32,
    write_ptr: u32,
    read_ptr: u32,
    free: u32,
}

impl TxQueue {
    /// Creates the queue: writes the header to `mem` and zeroes the head register, as `msgqTxCreate`.
    pub fn create<M: QueueMem, R: RegisterIo>(
        mem: &mut M,
        io: &mut R,
        size: u32,
        msg_size: u32,
        entry_align: u32,
        reg_head: u32,
        reg_tail: u32,
    ) -> Result<Self, NvStatus> {
        let hdr = TxHeader::create(size, msg_size, 2, entry_align).map_err(|_| ERR_STATE)?;
        let mut raw = [0u8; TX_HEADER_BYTES];
        hdr.write_le(&mut raw);
        mem.write(0, &raw)?;
        io.write32(reg_head, 0)?;
        Ok(Self {
            hdr,
            reg_head,
            reg_tail,
            write_ptr: 0,
            read_ptr: 0,
            free: hdr.msg_count,
        })
    }

    /// Takes over a queue whose header is already in shared memory (written before the GSP booted)
    /// without touching memory or registers. The head register must still hold 0.
    pub fn adopt(
        size: u32,
        msg_size: u32,
        entry_align: u32,
        reg_head: u32,
        reg_tail: u32,
    ) -> Result<Self, NvStatus> {
        let hdr = TxHeader::create(size, msg_size, 2, entry_align).map_err(|_| ERR_STATE)?;
        Ok(Self {
            hdr,
            reg_head,
            reg_tail,
            write_ptr: 0,
            read_ptr: 0,
            free: hdr.msg_count,
        })
    }

    pub fn header(&self) -> TxHeader {
        self.hdr
    }

    /// `msgqTxGetFreeSpace`.
    pub fn free_space<R: RegisterIo>(&mut self, io: &mut R) -> Result<u32, NvStatus> {
        let mut new_read = io.read32(self.reg_tail)?;
        // The register can read back 0 across suspend/resume; keep the cached value unless the
        // queue looked full (then it is really empty).
        if self.write_ptr.wrapping_sub(new_read) > self.hdr.msg_count {
            if new_read == 0 && self.write_ptr.wrapping_sub(self.read_ptr) == self.hdr.msg_count {
                new_read = self.write_ptr;
            } else {
                new_read = self.read_ptr;
            }
        }
        self.read_ptr = new_read;
        self.free = self.hdr.msg_count - self.write_ptr.wrapping_sub(self.read_ptr);
        Ok(self.free)
    }

    /// `msgqTxGetWriteBuffer(n)`: byte offset of the slot `n` entries past the write pointer, or
    /// `None` if the queue has no room for it.
    pub fn write_slot<R: RegisterIo>(
        &mut self,
        n: u32,
        io: &mut R,
    ) -> Result<Option<usize>, NvStatus> {
        if n >= self.free && n >= self.free_space(io)? {
            return Ok(None);
        }
        let slot = self.write_ptr.wrapping_add(n) % self.hdr.msg_count;
        Ok(Some(
            self.hdr.entry_off as usize + slot as usize * self.hdr.msg_size as usize,
        ))
    }

    /// `msgqTxSubmitBuffers(n)`: publishes `n` entries by advancing the head register.
    pub fn submit<R: RegisterIo>(&mut self, n: u32, io: &mut R) -> Result<(), NvStatus> {
        if n > self.free && n > self.free_space(io)? {
            return Err(ERR_STATE);
        }
        self.write_ptr = self.write_ptr.wrapping_add(n);
        io.write32(self.reg_head, self.write_ptr)?;
        self.free -= n;
        Ok(())
    }

    /// Writes one record of `frame.len()` bytes (padded to whole entries by the caller's frame
    /// length: only `ceil(len / msg_size)` entries are used) and submits it.
    pub fn send<M: QueueMem, R: RegisterIo>(
        &mut self,
        mem: &mut M,
        io: &mut R,
        frame: &[u8],
    ) -> Result<(), NvStatus> {
        let ms = self.hdr.msg_size as usize;
        let n = frame.len().div_ceil(ms) as u32;
        let mut i = 0u32;
        while i < n {
            let off = self.write_slot(i, io)?.ok_or(ERR_BUSY)?;
            let from = i as usize * ms;
            let to = core::cmp::min(from + ms, frame.len());
            mem.write(off, &frame[from..to])?;
            i += 1;
        }
        self.submit(n, io)
    }
}

/// The receiving side (`msgqRxLink` ... `msgqRxMarkConsumed`): the GSP's status queue.
#[derive(Clone, Copy, Debug)]
pub struct RxQueue {
    hdr: TxHeader,
    reg_head: u32,
    reg_tail: u32,
    write_ptr: u32,
    read_ptr: u32,
    avail: u32,
}

impl RxQueue {
    /// `msgqRxLink`: reads and validates the GSP's header; `Err(ERR_STATE)` while the GSP has not
    /// written a valid one yet (the caller retries). Zeroes the tail register on success.
    pub fn link<M: QueueMem, R: RegisterIo>(
        mem: &mut M,
        io: &mut R,
        size: u32,
        msg_size: u32,
        reg_head: u32,
        reg_tail: u32,
    ) -> Result<Self, NvStatus> {
        let mut raw = [0u8; TX_HEADER_BYTES];
        mem.read(0, &mut raw)?;
        let hdr = TxHeader::read_le(&raw);
        hdr.check_link(size, msg_size).map_err(|_| ERR_STATE)?;
        io.write32(reg_tail, 0)?;
        Ok(Self {
            hdr,
            reg_head,
            reg_tail,
            write_ptr: 0,
            read_ptr: 0,
            avail: 0,
        })
    }

    /// `msgqRxGetReadAvailable`.
    pub fn available<R: RegisterIo>(&mut self, io: &mut R) -> Result<u32, NvStatus> {
        let mut new_write = io.read32(self.reg_head)?;
        if new_write.wrapping_sub(self.read_ptr) > self.hdr.msg_count {
            if new_write == 0 && self.write_ptr.wrapping_sub(self.read_ptr) == self.hdr.msg_count {
                new_write = self.read_ptr;
            } else {
                new_write = self.write_ptr;
            }
        }
        self.write_ptr = new_write;
        self.avail = self.write_ptr.wrapping_sub(self.read_ptr);
        Ok(self.avail)
    }

    /// `msgqRxGetReadBuffer(n)`: byte offset of the entry `n` past the read pointer, or `None`.
    pub fn read_slot<R: RegisterIo>(
        &mut self,
        n: u32,
        io: &mut R,
    ) -> Result<Option<usize>, NvStatus> {
        if n >= self.avail && n >= self.available(io)? {
            return Ok(None);
        }
        let slot = self.read_ptr.wrapping_add(n) % self.hdr.msg_count;
        Ok(Some(
            self.hdr.entry_off as usize + slot as usize * self.hdr.msg_size as usize,
        ))
    }

    /// `msgqRxMarkConsumed(n)`.
    pub fn consume<R: RegisterIo>(&mut self, n: u32, io: &mut R) -> Result<(), NvStatus> {
        if n > self.avail && n > self.available(io)? {
            return Err(ERR_STATE);
        }
        self.read_ptr = self.read_ptr.wrapping_add(n);
        io.write32(self.reg_tail, self.read_ptr)?;
        self.avail -= n;
        Ok(())
    }

    /// Reads the next record into `out` (which must hold the largest record, i.e. up to
    /// `out.len() / msg_size` entries). The first entry's `mctpPayloadSize` (offset 4) gives the
    /// record length; returns `Some(entries_read)` or `None` when the queue is empty.
    pub fn receive<M: QueueMem, R: RegisterIo>(
        &mut self,
        mem: &mut M,
        io: &mut R,
        out: &mut [u8],
    ) -> Result<Option<u32>, NvStatus> {
        let ms = self.hdr.msg_size as usize;
        if out.len() < ms {
            return Err(ERR_STATE);
        }
        let Some(first) = self.read_slot(0, io)? else {
            return Ok(None);
        };
        mem.read(first, &mut out[..ms])?;
        let payload = u32::from_le_bytes([out[4], out[5], out[6], out[7]]) as usize;
        if payload < 24 || payload > out.len() {
            // Consume the bad record so the queue cannot wedge on it.
            self.consume(1, io)?;
            return Err(ERR_FRAMING);
        }
        let n = payload.div_ceil(ms) as u32;
        let mut i = 1u32;
        while i < n {
            let off = self.read_slot(i, io)?.ok_or(ERR_FRAMING)?;
            mem.read(off, &mut out[i as usize * ms..(i as usize + 1) * ms])?;
            i += 1;
        }
        self.consume(n, io)?;
        Ok(Some(n))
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

    extern crate std;
    use std::collections::BTreeMap;
    use std::vec;
    use std::vec::Vec;

    struct Mem(Vec<u8>);
    impl QueueMem for Mem {
        fn write(&mut self, o: usize, d: &[u8]) -> Result<(), NvStatus> {
            self.0[o..o + d.len()].copy_from_slice(d);
            Ok(())
        }
        fn read(&mut self, o: usize, out: &mut [u8]) -> Result<(), NvStatus> {
            out.copy_from_slice(&self.0[o..o + out.len()]);
            Ok(())
        }
    }
    #[derive(Default)]
    struct Regs(BTreeMap<u32, u32>);
    impl RegisterIo for Regs {
        fn read32(&mut self, o: u32) -> Result<u32, NvStatus> {
            Ok(*self.0.get(&o).unwrap_or(&0))
        }
        fn write32(&mut self, o: u32, v: u32) -> Result<(), NvStatus> {
            self.0.insert(o, v);
            Ok(())
        }
    }
    const HEAD: u32 = 0x110c00;
    const TAIL: u32 = 0x110c04;

    fn record(n_entries: usize, tag: u8) -> Vec<u8> {
        // A record whose mctpPayloadSize (offset 4) spans exactly `n_entries` entries.
        let mut f = vec![tag; n_entries * 0x1000];
        let size = (n_entries * 0x1000) as u32;
        f[4..8].copy_from_slice(&size.to_le_bytes());
        f
    }

    #[test]
    fn tx_creates_header_and_zeroes_head() {
        let mut mem = Mem(vec![0xAA; 0x4_0000]);
        let mut io = Regs::default();
        io.0.insert(HEAD, 99);
        let q = TxQueue::create(&mut mem, &mut io, 0x4_0000, 0x1000, 12, HEAD, TAIL).unwrap();
        assert_eq!(io.0[&HEAD], 0);
        assert_eq!(q.header().msg_count, 63);
        let mut raw = [0u8; TX_HEADER_BYTES];
        mem.read(0, &mut raw).unwrap();
        assert_eq!(TxHeader::read_le(&raw), q.header());
    }

    #[test]
    fn tx_sends_wraps_and_blocks_when_full() {
        let mut mem = Mem(vec![0; 0x4_0000]);
        let mut io = Regs::default();
        let mut q = TxQueue::create(&mut mem, &mut io, 0x4_0000, 0x1000, 12, HEAD, TAIL).unwrap();
        // First record lands at entry 0 = byte 0x1000, header at 0 stays intact.
        q.send(&mut mem, &mut io, &record(1, 1)).unwrap();
        assert_eq!(io.0[&HEAD], 1);
        assert_eq!(mem.0[0x1000], 1);
        assert_eq!(mem.0[0x1000 + 8], 1);
        assert_eq!(mem.0[0], 2); // version major still there
                                 // Fill the queue: 62 more single-entry records, then it is full.
        for i in 0..62 {
            q.send(&mut mem, &mut io, &record(1, 2 + i as u8)).unwrap();
        }
        assert_eq!(io.0[&HEAD], 63);
        assert_eq!(q.send(&mut mem, &mut io, &record(1, 9)), Err(ERR_BUSY));
        // The GSP consumes 3 entries; a 3-entry record now fits and wraps past the end.
        io.0.insert(TAIL, 3);
        q.send(&mut mem, &mut io, &record(3, 0x77)).unwrap();
        assert_eq!(io.0[&HEAD], 66); // monotonic counter, not reduced
                                     // Slots 63, 64, 65 map to entries 0, 1, 2.
        assert_eq!(mem.0[0x1000 + 8], 0x77);
        assert_eq!(mem.0[0x2000 + 8], 0x77);
        assert_eq!(mem.0[0x3000 + 8], 0x77);
    }

    #[test]
    fn tx_recovers_from_a_tail_register_reset() {
        let mut mem = Mem(vec![0; 0x4_0000]);
        let mut io = Regs::default();
        let mut q = TxQueue::create(&mut mem, &mut io, 0x4_0000, 0x1000, 12, HEAD, TAIL).unwrap();
        for _ in 0..63 {
            q.send(&mut mem, &mut io, &record(1, 1)).unwrap();
        }
        io.0.insert(TAIL, 63);
        q.send(&mut mem, &mut io, &record(1, 1)).unwrap(); // write pointer 64
        io.0.insert(TAIL, 64);
        assert_eq!(q.free_space(&mut io).unwrap(), 63);
        // After a resume the register reads 0, which would claim 64 pending entries in a 63-entry
        // queue: the cached read pointer is kept instead.
        io.0.insert(TAIL, 0);
        assert_eq!(q.free_space(&mut io).unwrap(), 63);
    }

    #[test]
    fn rx_links_only_a_valid_gsp_header_then_receives_records() {
        let mut mem = Mem(vec![0; 0x8_0000]);
        let mut io = Regs::default();
        let (rh, rt) = (0x110c80, 0x110c84);
        // GSP has not initialised its queue yet: link must be retryable.
        assert!(RxQueue::link(&mut mem, &mut io, 0x8_0000, 0x1000, rh, rt).is_err());
        // The GSP writes its header and then two records (1 and 2 entries), advancing its head.
        let h = TxHeader::create(0x8_0000, 0x1000, 2, 12).unwrap();
        let mut raw = [0u8; TX_HEADER_BYTES];
        h.write_le(&mut raw);
        mem.write(0, &raw).unwrap();
        let mut rx = RxQueue::link(&mut mem, &mut io, 0x8_0000, 0x1000, rh, rt).unwrap();
        assert_eq!(io.0[&rt], 0);
        assert_eq!(
            rx.receive(&mut mem, &mut io, &mut vec![0; 0x4000]),
            Ok(None)
        );
        mem.write(0x1000, &record(1, 0x11)).unwrap();
        mem.write(0x2000, &record(2, 0x22)).unwrap();
        mem.write(0x3000, &record(2, 0x23)[0x1000..]).unwrap();
        io.0.insert(rh, 3);
        let mut out = vec![0u8; 0x4000];
        assert_eq!(rx.receive(&mut mem, &mut io, &mut out), Ok(Some(1)));
        assert_eq!(out[8], 0x11);
        assert_eq!(io.0[&rt], 1);
        assert_eq!(rx.receive(&mut mem, &mut io, &mut out), Ok(Some(2)));
        assert_eq!(out[8], 0x22);
        assert_eq!(out[0x1008], 0x23);
        assert_eq!(io.0[&rt], 3);
        assert_eq!(rx.receive(&mut mem, &mut io, &mut out), Ok(None));
    }

    #[test]
    fn rx_consumes_a_record_with_a_bad_length_instead_of_wedging() {
        let mut mem = Mem(vec![0; 0x8_0000]);
        let mut io = Regs::default();
        let h = TxHeader::create(0x8_0000, 0x1000, 2, 12).unwrap();
        let mut raw = [0u8; TX_HEADER_BYTES];
        h.write_le(&mut raw);
        mem.write(0, &raw).unwrap();
        let mut rx =
            RxQueue::link(&mut mem, &mut io, 0x8_0000, 0x1000, 0x110c80, 0x110c84).unwrap();
        mem.write(0x1000, &[0u8; 16]).unwrap(); // mctpPayloadSize = 0
        io.0.insert(0x110c80, 1);
        let mut out = vec![0u8; 0x4000];
        assert_eq!(rx.receive(&mut mem, &mut io, &mut out), Err(ERR_FRAMING));
        assert_eq!(io.0[&0x110c84], 1);
    }
}
