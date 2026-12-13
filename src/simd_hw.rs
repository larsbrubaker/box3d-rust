//! The parent gates each backend on the compile-time CPU features.
use super::FloatW;
#[cfg(target_arch = "aarch64")]
use core::arch::aarch64::{
    float32x4_t as Packed, vaddq_f32 as add, vdivq_f32 as div, vmulq_f32 as mul,
    vsqrtq_f32 as sqrt, vsubq_f32 as sub,
};
#[cfg(target_arch = "wasm32")]
use core::arch::wasm32::{
    f32x4_add as add, f32x4_div as div, f32x4_mul as mul, f32x4_sqrt as sqrt, f32x4_sub as sub,
    v128 as Packed,
};
#[cfg(target_arch = "x86_64")]
use core::arch::x86_64::{
    __m128 as Packed, _mm_add_ps as add, _mm_div_ps as div, _mm_mul_ps as mul, _mm_sqrt_ps as sqrt,
    _mm_sub_ps as sub,
};

macro_rules! arithmetic {
    ($name:ident,$op:ident,$($v:ident),+) => {
        #[inline]
        pub(crate) fn $name($($v:FloatW),+) -> FloatW {
            // SAFETY: repr(C) FloatW and Packed are four contiguous f32 lanes.
            // Every bit pattern is valid, and the intrinsics are feature gated.
            unsafe { core::mem::transmute::<Packed,FloatW>($op($(core::mem::transmute::<FloatW,Packed>($v)),+)) }
        }
    };
}
arithmetic!(add_w, add, a, b);
arithmetic!(sub_w, sub, a, b);
arithmetic!(mul_w, mul, a, b);
arithmetic!(div_w, div, a, b);
arithmetic!(sqrt_w, sqrt, a);
