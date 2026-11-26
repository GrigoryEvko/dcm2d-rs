//! The s index of a construction: `DCM2_s_index_data` (16 bytes: a `double` value at +0 and a case at +8).
//!
//! The resolve stage orders the level-1 nodes by their s index (notes section 34.6). Interpretation: the
//! value is the sine of the intersection angle of a construction, and the values of a chain multiply.
//! All functions of this module copy their originals at 0x96e120 to 0x96e3d0 exactly.

use crate::branch;

/// The case of an s index: `DCM2_s_index_case`. The library has no names, thus the names give the role that
/// the code shows.
#[repr(transparent)]
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Debug, Default)]
pub struct SIndexCase(pub i32);

impl SIndexCase {
    /// 0: not resolvable. The value is -1.0.
    pub const NOT_RESOLVABLE: Self = Self(0);
    /// 1: resolvable, with no value. The value is -1.0.
    pub const NO_VALUE: Self = Self(1);
    /// 2: a value near zero: `set_case_from_value` gives it for -0.5 <= value < 1e-8.
    pub const ZERO: Self = Self(2);
    /// 3: a value from 1e-8 to 1.5.
    pub const VALUE: Self = Self(3);
    /// 4: a large value (more than 1.5). The constructor gives 2.0. In `combine`, it gives the other index.
    pub const LARGE: Self = Self(4);
    /// 5: the constructor gives the value 0.0. No other use is known.
    pub const CASE_5: Self = Self(5);

    /// Return `true` for the cases 3 and 4, which hold a value: `DCM2_s_index_data::has_value` (0x96e1d0).
    #[must_use]
    pub const fn has_value(self) -> bool {
        self.0 == 3 || self.0 == 4
    }
}

/// An s index: a value and its case.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct SIndex {
    /// The value (+0)
    pub value: f64,
    /// The case (+8)
    pub case: SIndexCase,
}

/// The threshold of a low s index: `low_s_index` (0x96e250).
pub const LOW_S_INDEX: f64 = 0.01;
/// The threshold of a singular s index in the first-order analysis: `singular` (0x96e1e0).
pub const SINGULAR_FOA: f64 = 1.0e-8;
/// sin 5 degrees: the threshold of `bad_but_allowed_threshold_localised_solve` (0x96e220).
pub const BAD_BUT_ALLOWED: f64 = 0.087_155_742_747_658_17;

impl SIndex {
    /// Make an s index of a case with its default value: the constructor (0x96e120).
    ///
    /// Case 4 gives 2.0, case 3 gives 1.0, the cases 2 and 5 give 0.0, and all other cases give -1.0.
    #[must_use]
    pub fn new(case: SIndexCase) -> Self {
        let value = match case.0 {
            4 => 2.0,
            3 => 1.0,
            2 | 5 => 0.0,
            _ => -1.0,
        };
        Self { value, case }
    }

    /// Set the case and its default value: `set_case_and_value` (0x96e390).
    ///
    /// Unlike [`Self::new`], the cases 0, 1, and the cases other than 2 to 5 keep the old value.
    pub fn set_case_and_value(&mut self, case: SIndexCase) {
        self.case = case;
        match case.0 {
            4 => self.value = 2.0,
            3 => self.value = 1.0,
            2 | 5 => self.value = 0.0,
            _ => {}
        }
    }

    /// Set the value and the case from one `double`: `define_from_single_double` (0x96e190).
    ///
    /// A negative value gives case 0. A value up to 1.5 gives case 3, and a larger value case 4. The two tests
    /// are `0 > v` with `ja` and `v > 1.5` with `setnbe`, thus a NaN gives case 3.
    pub fn define_from_single_double(&mut self, value: f64) {
        self.case = if 0.0 > value {
            SIndexCase(0)
        } else {
            SIndexCase(if value > 1.5 { 4 } else { 3 })
        };
        self.value = value;
    }

    /// Set the case from the value: `set_case_from_value` (0x96e3d0).
    ///
    /// Less than -0.5 gives case 0, less than 1e-8 gives case 2, less than 1.5 gives case 3, and other values
    /// give case 4. The boundary 1.5 differs from [`Self::define_from_single_double`]. The first two tests use
    /// `ja`, and the last one `ucomisd 1.5, v` with `setbe`, thus a NaN gives case 4.
    pub fn set_case_from_value(&mut self) {
        let v = self.value;
        self.case = if -0.5 > v {
            SIndexCase(0)
        } else if SINGULAR_FOA > v {
            SIndexCase(2)
        } else if branch::jbe(1.5, v) {
            SIndexCase(4)
        } else {
            SIndexCase(3)
        };
    }

    /// Return `true` if the case is not 0: `resolvable` (0x96e1c0).
    #[must_use]
    pub fn resolvable(&self) -> bool {
        self.case.0 != 0
    }

    /// Return `true` if a resolvable index is singular: `singular` (0x96e1e0).
    ///
    /// The threshold is 1e-8 for the first-order analysis (`foa`), and the angular resolution otherwise. The
    /// angular resolution is the `double` at +96 of the manager globals.
    #[must_use]
    pub fn singular(&self, angular_resolution: f64, foa: bool) -> bool {
        if self.case.0 == 0 {
            return false;
        }
        if foa {
            self.value < SINGULAR_FOA
        } else {
            angular_resolution > self.value
        }
    }

    /// Return `true` if the value is below sin 5 degrees and the case is not 0:
    /// `bad_but_allowed_threshold_localised_solve` (0x96e220).
    #[must_use]
    pub fn bad_but_allowed(&self) -> bool {
        self.value < BAD_BUT_ALLOWED && self.case.0 != 0
    }

    /// Return `true` if a resolvable index is below 0.01: `low_s_index` (0x96e250).
    #[must_use]
    pub fn low(&self) -> bool {
        self.case.0 != 0 && self.value < LOW_S_INDEX
    }

    /// Combine the s indices of two steps of a construction: `combine` (0x96e270).
    ///
    /// - Two indices without a value: the same case gives the other index, different cases give the lower case.
    /// - Case 4 with a value gives the other index. Case 3 with case 4 gives the first index.
    /// - Two values in case 3: `|a * b|`. But if one value is `-A` or less (A the angular resolution), the
    ///   result is the smaller value.
    /// - A case 0 on either side gives case 0 with the value -1.0.
    #[must_use]
    pub fn combine(&self, angular_resolution: f64, other: &Self) -> Self {
        let (a, b) = (self.case.0, other.case.0);
        let self_has = self.case.has_value();
        let other_has = other.case.has_value();
        if self_has && other_has {
            if a == 4 {
                return Self {
                    value: other.value,
                    case: other.case,
                };
            }
            if b == 4 {
                return Self {
                    value: self.value,
                    case: SIndexCase::VALUE,
                };
            }
            let limit = -angular_resolution;
            let (x, y) = (self.value, other.value);
            let value = if x <= limit || y <= limit {
                if y <= x { y } else { x }
            } else {
                (x * y).abs()
            };
            return Self {
                value,
                case: SIndexCase::VALUE,
            };
        }
        if !self_has && a == b {
            return Self {
                value: other.value,
                case: self.case,
            };
        }
        if a != 0 && b != 0 {
            if a >= b {
                Self {
                    value: other.value,
                    case: other.case,
                }
            } else {
                Self {
                    value: self.value,
                    case: self.case,
                }
            }
        } else {
            Self::new(SIndexCase::NOT_RESOLVABLE)
        }
    }

    /// Return `true` if this index is better than `other`: `better_than` (0x96e360).
    ///
    /// Two indices with values compare their values. Otherwise the higher case is better.
    #[must_use]
    pub fn better_than(&self, other: &Self) -> bool {
        if self.case.has_value() && other.case.has_value() {
            self.value > other.value
        } else {
            self.case.0 > other.case.0
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn index(value: f64, case: i32) -> SIndex {
        SIndex {
            value,
            case: SIndexCase(case),
        }
    }

    #[test]
    fn the_constructor_gives_the_default_values() {
        let values: Vec<f64> = (0..=6).map(|c| SIndex::new(SIndexCase(c)).value).collect();
        assert_eq!(values, [-1.0, -1.0, 0.0, 1.0, 2.0, 0.0, -1.0]);
        assert_eq!(SIndex::new(SIndexCase(-1)).value, -1.0);
    }

    #[test]
    fn set_case_and_value_keeps_the_value_of_the_other_cases() {
        let mut s = index(0.3, 3);
        s.set_case_and_value(SIndexCase(1));
        assert_eq!(s, index(0.3, 1));
        s.set_case_and_value(SIndexCase(5));
        assert_eq!(s, index(0.0, 5));
    }

    #[test]
    fn the_two_case_functions_differ_at_1_5() {
        let mut a = index(1.5, 0);
        a.set_case_from_value();
        assert_eq!(a.case, SIndexCase::LARGE);
        let mut b = index(0.0, 0);
        b.define_from_single_double(1.5);
        assert_eq!(b.case, SIndexCase::VALUE);
    }

    #[test]
    fn set_case_from_value_follows_the_thresholds() {
        let case_of = |v: f64| {
            let mut s = index(v, 9);
            s.set_case_from_value();
            s.case.0
        };
        assert_eq!(case_of(-0.6), 0);
        // The oracle measured case 4 for a NaN.
        assert_eq!(case_of(f64::NAN), 4);
        assert_eq!(case_of(-0.5), 2);
        assert_eq!(case_of(0.0), 2);
        assert_eq!(case_of(1.0e-8), 3);
        assert_eq!(case_of(1.49), 3);
        assert_eq!(case_of(2.0), 4);
    }

    #[test]
    fn define_from_single_double_rejects_only_negative_values() {
        let mut s = index(0.0, 0);
        s.define_from_single_double(-0.0);
        assert_eq!(s.case, SIndexCase::VALUE);
        s.define_from_single_double(-1.0e-300);
        assert_eq!(s.case, SIndexCase::NOT_RESOLVABLE);
        // The oracle measured case 3 for a NaN.
        s.define_from_single_double(f64::NAN);
        assert_eq!(s.case, SIndexCase::VALUE);
    }

    #[test]
    fn the_tests_of_the_thresholds() {
        let a = 1.0e-11;
        assert!(index(1.0e-12, 3).singular(a, false));
        assert!(!index(1.0e-12, 0).singular(a, false));
        assert!(index(1.0e-9, 3).singular(a, true));
        assert!(!index(1.0e-9, 3).singular(a, false));
        assert!(index(0.005, 3).low());
        assert!(!index(0.005, 0).low());
        assert!(index(0.08, 4).bad_but_allowed());
        assert!(!index(0.0872, 3).bad_but_allowed());
    }

    #[test]
    fn combine_follows_the_original() {
        let a = 1.0e-11;
        // Case 4 gives the other index.
        assert_eq!(index(2.0, 4).combine(a, &index(0.5, 3)), index(0.5, 3));
        assert_eq!(index(0.5, 3).combine(a, &index(2.0, 4)), index(0.5, 3));
        // Two values: the product, with the absolute value. -1e-12 is above -A, thus it counts as a value.
        assert_eq!(index(0.5, 3).combine(a, &index(0.25, 3)), index(0.125, 3));
        assert_eq!(index(0.5, 3).combine(a, &index(-1.0e-12, 3)), index(5.0e-13, 3));
        // -0.25 is at or below -A: the smaller value, not the product.
        assert_eq!(index(0.5, 3).combine(a, &index(-0.25, 3)), index(-0.25, 3));
        // A value at or below -A: the smaller value.
        assert_eq!(index(-1.0, 3).combine(a, &index(0.5, 3)), index(-1.0, 3));
        assert_eq!(index(0.5, 3).combine(a, &index(-2.0, 3)), index(-2.0, 3));
        // The same case without a value: the value of the other index.
        assert_eq!(index(7.0, 2).combine(a, &index(9.0, 2)), index(9.0, 2));
        // Different cases: the lower case with its value.
        assert_eq!(index(0.5, 3).combine(a, &index(0.0, 2)), index(0.0, 2));
        assert_eq!(index(0.0, 2).combine(a, &index(0.5, 3)), index(0.0, 2));
        // Case 0 gives case 0 with the value -1.
        assert_eq!(index(0.5, 3).combine(a, &index(3.0, 0)), index(-1.0, 0));
    }

    #[test]
    fn better_than_compares_values_or_cases() {
        assert!(index(0.6, 3).better_than(&index(0.5, 3)));
        assert!(index(0.6, 3).better_than(&index(9.0, 2)));
        assert!(!index(0.6, 3).better_than(&index(2.0, 4)));
        assert!(index(2.0, 4).better_than(&index(0.6, 3)));
    }
}
