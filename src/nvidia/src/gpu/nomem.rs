//! Byte zero/copy helpers for kernel-linked code. A plain `slice::fill` or `copy_from_slice`
//! of a runtime length lowers to a `memset`/`memcpy` call, which the kernel module must not
//! contain (`tools/check_kernel_module.py`: no GOT relocations). `black_box` keeps LLVM from
//! turning these loops back into such calls.

/// Zeroes `dst`.
#[inline(never)]
pub fn zero(dst: &mut [u8]) {
    for b in dst.iter_mut() {
        *b = core::hint::black_box(0);
    }
}

/// Copies `src` into `dst[..src.len()]`. Panics if `dst` is shorter than `src`.
#[inline(never)]
pub fn copy(dst: &mut [u8], src: &[u8]) {
    let dst = &mut dst[..src.len()];
    for (d, s) in dst.iter_mut().zip(src.iter()) {
        *d = core::hint::black_box(*s);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn zero_and_copy_behave_like_the_slice_methods() {
        let mut a = [0xAAu8; 9];
        zero(&mut a[2..7]);
        assert_eq!(a, [0xAA, 0xAA, 0, 0, 0, 0, 0, 0xAA, 0xAA]);
        copy(&mut a[1..], &[1, 2, 3]);
        assert_eq!(a, [0xAA, 1, 2, 3, 0, 0, 0, 0xAA, 0xAA]);
    }
}
