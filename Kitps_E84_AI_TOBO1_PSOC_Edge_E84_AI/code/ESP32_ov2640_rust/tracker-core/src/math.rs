//! Small numeric helpers that are available in both `core` and host tests.

/// Clamp an integer to an inclusive range.
#[inline]
pub const fn clamp_i32(value: i32, min: i32, max: i32) -> i32 {
    if value < min {
        min
    } else if value > max {
        max
    } else {
        value
    }
}

/// Clamp a float to an inclusive range.
#[inline]
pub fn clamp_f32(value: f32, min: f32, max: f32) -> f32 {
    if value < min {
        min
    } else if value > max {
        max
    } else {
        value
    }
}

/// C `lroundf` semantics: round half away from zero.
#[inline]
pub fn round_i32(value: f32) -> i32 {
    if value >= 0.0 {
        (value + 0.5) as i32
    } else {
        (value - 0.5) as i32
    }
}

/// Absolute value without pulling in `libm`.
#[inline]
pub fn abs_f32(value: f32) -> f32 {
    if value < 0.0 { -value } else { value }
}

/// Median of the first `len` values. The slice is sorted in place.
///
/// The C tracker uses `qsort` followed by `values[len / 2]`, i.e. the upper
/// median for an even number of samples. This helper keeps that convention.
pub fn median_i32(values: &mut [i32], len: usize) -> i32 {
    debug_assert!(len > 0 && len <= values.len());
    values[..len].sort_unstable();
    values[len / 2]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rounding_matches_lroundf() {
        assert_eq!(round_i32(1.4), 1);
        assert_eq!(round_i32(1.5), 2);
        assert_eq!(round_i32(-1.5), -2);
        assert_eq!(round_i32(-1.4), -1);
    }

    #[test]
    fn median_is_upper_median() {
        let mut v = [9, 1, 5, 3];
        assert_eq!(median_i32(&mut v, 4), 5);
        let mut v = [9, 1, 5];
        assert_eq!(median_i32(&mut v, 3), 5);
    }
}
