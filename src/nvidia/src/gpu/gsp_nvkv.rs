//! NVKV, the compact key/value encoding that 620.73.04 uses to send system information to GSP-RM
//! (`libraries/nvkv/nvkv.h`). Everything is a stream of little-endian 64-bit words.
//!
//! Instruction word: `count_or_imm[63:32] | opcode[31:28] | index[27:16] | key[15:0]`. `SEQ*` and
//! `ARRAY*` instructions are followed by their data, padded with zeros to 8 bytes. Like the C
//! encoder, writing past the limit never writes but still advances the index, so a first pass with
//! a zero limit measures the size.

/// `NVKV_OPCODE_*`.
const OP_IMM32: u64 = 0;
const OP_SEQ32: u64 = 1;
const OP_SEQ64: u64 = 2;
const OP_ARRAY8: u64 = 3;
const OP_ARRAY32: u64 = 4;
const OP_ARRAY64: u64 = 5;

const fn head(op: u64, idx: u64, key: u64, count: u64) -> u64 {
    (count << 32) | (op << 28) | ((idx & 0xfff) << 16) | (key & 0xffff)
}

/// `NVKVContext`: an output buffer of 64-bit words (as bytes) and the running word index.
pub struct Nvkv<'a> {
    out: &'a mut [u8],
    index: u64,
    limit: u64,
}

impl<'a> Nvkv<'a> {
    /// `nvkvBegin`; `out.len() / 8` words are available (pass an empty slice to only measure).
    pub fn begin(out: &'a mut [u8]) -> Self {
        let limit = (out.len() / 8) as u64;
        Self {
            out,
            index: 0,
            limit,
        }
    }

    /// `nvkvEnd`: the number of 64-bit words the stream occupies (also when it overflowed).
    pub fn end(self) -> u64 {
        self.index
    }

    pub fn overflowed(&self) -> bool {
        self.index > self.limit
    }

    fn put(&mut self, word: u64) {
        if self.index < self.limit {
            let o = self.index as usize * 8;
            let b = word.to_le_bytes();
            let mut i = 0;
            while i < 8 {
                self.out[o + i] = b[i];
                i += 1;
            }
        }
        self.index += 1;
    }

    /// `nvkvSetData`: a raw word.
    pub fn data(&mut self, word: u64) {
        self.put(word);
    }

    /// `NVKV_SET_SEQ32_1U` / `nvkvSetImm32`: one key, one 32-bit value in the instruction.
    pub fn imm32(&mut self, idx: u64, key: u64, v: u32) {
        self.put(head(OP_IMM32, idx, key, v as u64));
    }

    /// `NVKV_SET_SEQ32_{2,3,4}U`: consecutive keys starting at `key`, 32-bit values (up to four).
    pub fn seq32(&mut self, idx: u64, key: u64, vals: &[u32]) {
        let n = vals.len() as u64;
        self.put(head(OP_SEQ32, idx, key, n));
        let mut i = 0;
        while i < vals.len() {
            let lo = vals[i] as u64;
            let hi = if i + 1 < vals.len() {
                vals[i + 1] as u64
            } else {
                0
            };
            self.put(lo | (hi << 32));
            i += 2;
        }
    }

    /// `NVKV_SET_SEQ64_{1..4}U`.
    pub fn seq64(&mut self, idx: u64, key: u64, vals: &[u64]) {
        self.put(head(OP_SEQ64, idx, key, vals.len() as u64));
        let mut i = 0;
        while i < vals.len() {
            self.put(vals[i]);
            i += 1;
        }
    }

    /// `nvkvSetArray64`.
    pub fn array64(&mut self, idx: u64, key: u64, vals: &[u64]) {
        self.put(head(OP_ARRAY64, idx, key, vals.len() as u64));
        let mut i = 0;
        while i < vals.len() {
            self.put(vals[i]);
            i += 1;
        }
    }

    /// `nvkvSetArray32`.
    pub fn array32(&mut self, idx: u64, key: u64, vals: &[u32]) {
        self.put(head(OP_ARRAY32, idx, key, vals.len() as u64));
        let mut i = 0;
        while i < vals.len() {
            let lo = vals[i] as u64;
            let hi = if i + 1 < vals.len() {
                vals[i + 1] as u64
            } else {
                0
            };
            self.put(lo | (hi << 32));
            i += 2;
        }
    }

    /// `nvkvSetArray8`.
    pub fn array8(&mut self, idx: u64, key: u64, bytes: &[u8]) {
        self.put(head(OP_ARRAY8, idx, key, bytes.len() as u64));
        self.bytes_padded(bytes, 0);
    }

    /// `nvkvSetString8`: the string plus a NUL, counted as an 8-bit array.
    pub fn string8(&mut self, idx: u64, key: u64, s: &[u8]) {
        self.put(head(OP_ARRAY8, idx, key, s.len() as u64 + 1));
        self.bytes_padded(s, 1);
    }

    /// Writes `bytes` then `extra` zero bytes, rounded up to whole words.
    fn bytes_padded(&mut self, bytes: &[u8], extra: usize) {
        let total = bytes.len() + extra;
        let words = total.div_ceil(8);
        let mut w = 0;
        while w < words {
            let mut word = 0u64;
            let mut b = 0;
            while b < 8 {
                let i = w * 8 + b;
                if i < bytes.len() {
                    word |= (bytes[i] as u64) << (8 * b);
                }
                b += 1;
            }
            self.put(word);
            w += 1;
        }
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use std::vec;

    fn words(buf: &[u8], n: usize) -> std::vec::Vec<u64> {
        (0..n)
            .map(|i| u64::from_le_bytes(buf[i * 8..i * 8 + 8].try_into().unwrap()))
            .collect()
    }

    // Expected words computed independently with tools/oracle_gsp_nvkv.py from the macro definitions.
    #[test]
    fn instruction_words_match_the_reference_macros() {
        let mut buf = vec![0u8; 8 * 32];
        let mut k = Nvkv::begin(&mut buf);
        k.imm32(0, 0x0102, 0xdead_beef); // IMM32
        k.seq32(0, 0x10, &[1, 2, 3]); // SEQ32 x3 (zero padded)
        k.seq64(5, 0x20, &[0x1122_3344_5566_7788, 9]); // SEQ64 x2, index 5
        k.array32(0, 0x30, &[7, 8, 9]); // ARRAY32 x3
        k.array8(0, 0x40, &[1, 2, 3, 4, 5, 6, 7, 8, 9]); // ARRAY8 x9
        k.string8(0, 0x50, b"NVRM"); // "NVRM\0" = 5 bytes
        let n = k.end();
        assert_eq!(n, 15);
        assert_eq!(
            words(&buf, 15),
            [
                0xdeadbeef00000102,
                0x0000000310000010,
                0x0000000200000001,
                0x0000000000000003,
                0x0000000220050020,
                0x1122334455667788,
                0x0000000000000009,
                0x0000000340000030,
                0x0000000800000007,
                0x0000000000000009,
                0x0000000930000040,
                0x0807060504030201,
                0x0000000000000009,
                0x0000000530000050,
                0x000000004d52564e,
            ]
        );
    }

    #[test]
    fn measuring_pass_matches_the_write_pass_and_never_writes_past_the_limit() {
        let run = |k: &mut Nvkv<'_>| {
            k.seq32(0, 1, &[1, 2, 3, 4]);
            k.string8(0, 9, b"abcdefgh"); // 9 bytes -> 2 words
        };
        let mut none = [0u8; 0];
        let mut m = Nvkv::begin(&mut none);
        run(&mut m);
        assert!(m.overflowed());
        let n = m.end();
        assert_eq!(n, 3 + 3);
        let mut small = vec![0xAAu8; 8 * 4];
        let mut s = Nvkv::begin(&mut small);
        run(&mut s);
        assert!(s.overflowed());
        assert_eq!(s.end(), n);
        // The string (words 3..6) did not fit and was not partially written past word 4.
        assert_eq!(&small[..8], &0x0000_0004_1000_0001u64.to_le_bytes());
    }
}
