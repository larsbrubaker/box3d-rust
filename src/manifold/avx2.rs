//! Eight-way vertex support search for hull SAT. Use separate multiplies
//! and adds to preserve the scalar path's rounding and index tie-breaks.
use crate::math_functions::Vec3;
use core::arch::x86_64::*;

pub(super) fn support(normal: Vec3, x: &[f32], y: &[f32], z: &[f32], bias: f32) -> (f32, i32) {
    assert_eq!(x.len(), y.len());
    assert_eq!(x.len(), z.len());
    assert!(!x.is_empty() && x.len() % 8 == 0 && x.len() <= 128);
    assert!(std::is_x86_feature_detected!("avx2"));
    // SAFETY: all three padded vertex arrays contain complete blocks and
    // the runtime feature check above gates the entire kernel.
    let i = unsafe { index(normal, x, y, z, bias) };
    (
        normal.x * x[i] + normal.y * y[i] + normal.z * z[i],
        i as i32,
    )
}

#[target_feature(enable = "avx2")]
unsafe fn index(n: Vec3, x: &[f32], y: &[f32], z: &[f32], bias: f32) -> usize {
    let mut winners = _mm256_set1_ps(f32::INFINITY);
    let mask = _mm256_set1_epi32(!127);
    let mut ids = _mm256_setr_epi32(0, 1, 2, 3, 4, 5, 6, 7);
    for i in (0..x.len()).step_by(8) {
        let a = _mm256_mul_ps(_mm256_set1_ps(n.x), _mm256_loadu_ps(x.as_ptr().add(i)));
        let b = _mm256_mul_ps(_mm256_set1_ps(n.y), _mm256_loadu_ps(y.as_ptr().add(i)));
        let c = _mm256_mul_ps(_mm256_set1_ps(n.z), _mm256_loadu_ps(z.as_ptr().add(i)));
        let d = _mm256_add_ps(_mm256_add_ps(a, b), c);
        let v = _mm256_castps_si256(_mm256_sub_ps(_mm256_set1_ps(bias), d));
        let tagged = _mm256_or_si256(_mm256_and_si256(v, mask), ids);
        winners = _mm256_min_ps(winners, _mm256_castsi256_ps(tagged));
        ids = _mm256_add_epi32(ids, _mm256_set1_epi32(8));
    }
    let mut lanes = [0.; 8];
    _mm256_storeu_ps(lanes.as_mut_ptr(), winners);
    (lanes.into_iter().fold(f32::INFINITY, f32::min).to_bits() & 127) as usize
}
