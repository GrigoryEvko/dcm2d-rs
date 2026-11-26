//! The resolve bias of a geometry: `DCM2_resolving_bias` (notes section 31.5).
//!
//! The application answers the callback `g_transform_bias` for each geometry. The bias decides which
//! geometry the plan moves when it can move more than one. It does not select a root.

use dcm_types::ffi::DCM_transform_bias;

/// The kind of a resolve bias: `DCM2_res_bias`. A lower kind wins.
#[repr(transparent)]
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Debug)]
pub struct BiasKind(pub i32);

impl BiasKind {
    /// 0: the application wants this geometry to move (`DCM_TRANSFORM_BIAS_CHANGE`).
    pub const CHANGE: Self = Self(0);
    /// 1: no preference (`DCM_TRANSFORM_BIAS_NONE`). This is the default.
    pub const NONE: Self = Self(1);
    /// 2: the application wants this geometry to stay (`DCM_TRANSFORM_BIAS_DONT_CHANGE`).
    pub const DONT_CHANGE: Self = Self(2);

    /// Convert the answer of the application: `DCM2_resolving_bias::bias_converter` (0x8fc3d0).
    ///
    /// `CHANGE` gives 0, `DONT_CHANGE` gives 2, and all other values give 1. The table at 0xb99e48,
    /// `{1, 0, 2}`, gives the same map for the values 0 to 2.
    #[must_use]
    pub fn from_application(bias: DCM_transform_bias) -> Self {
        if bias == DCM_transform_bias::DCM_TRANSFORM_BIAS_CHANGE {
            Self::CHANGE
        } else if bias == DCM_transform_bias::DCM_TRANSFORM_BIAS_DONT_CHANGE {
            Self::DONT_CHANGE
        } else {
            Self::NONE
        }
    }
}

/// A resolve bias: a kind and a weight. The default is kind 1 with weight 0.0.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct ResolveBias {
    /// The kind
    pub kind: BiasKind,
    /// The weight
    pub weight: f64,
}

impl Default for ResolveBias {
    fn default() -> Self {
        Self {
            kind: BiasKind::NONE,
            weight: 0.0,
        }
    }
}

impl ResolveBias {
    /// Return `true` for the default kind: `is_default_res_bias_data` (0x8fc400).
    #[must_use]
    pub fn is_default(&self) -> bool {
        self.kind == BiasKind::NONE
    }

    /// Compare two biases: `DCM2_g_node_util::resolving_bias_compare` (0x607870).
    ///
    /// The result is 1 if `self` is better, -1 if `other` is better, and 0 for a tie:
    ///
    /// - Different kinds: the lower kind is better.
    /// - Kind 0: the larger weight is better, with the tolerance `tol`.
    /// - Kind 2: the smaller weight is better, with the tolerance `tol`.
    /// - Kind 1: a tie.
    /// - Two equal kinds other than 0, 1, and 2: -1.
    ///
    /// The tests are `other.weight - tol <= self.weight` and `self.weight > tol + other.weight`, in this
    /// order of operations.
    #[must_use]
    pub fn compare(&self, other: &Self, tol: f64) -> i32 {
        let (k1, w1, k2, w2) = (self.kind.0, self.weight, other.kind.0, other.weight);
        if k1 != k2 {
            return if k1 < k2 { 1 } else { -1 };
        }
        let near_or_above = w2 - tol <= w1;
        let above = w1 > tol + w2;
        match k1 {
            1 => 0,
            2 if near_or_above => -i32::from(above),
            2 => 1,
            0 if near_or_above => i32::from(above),
            _ => -1,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bias(kind: i32, weight: f64) -> ResolveBias {
        ResolveBias {
            kind: BiasKind(kind),
            weight,
        }
    }

    #[test]
    fn the_application_answers_map_to_kinds() {
        assert_eq!(
            BiasKind::from_application(DCM_transform_bias::DCM_TRANSFORM_BIAS_NONE),
            BiasKind::NONE
        );
        assert_eq!(
            BiasKind::from_application(DCM_transform_bias::DCM_TRANSFORM_BIAS_CHANGE),
            BiasKind::CHANGE
        );
        assert_eq!(
            BiasKind::from_application(DCM_transform_bias::DCM_TRANSFORM_BIAS_DONT_CHANGE),
            BiasKind::DONT_CHANGE
        );
        assert_eq!(BiasKind::from_application(DCM_transform_bias(7)), BiasKind::NONE);
    }

    #[test]
    fn the_lower_kind_is_better() {
        assert_eq!(bias(0, 0.0).compare(&bias(1, 5.0), 0.1), 1);
        assert_eq!(bias(2, 0.0).compare(&bias(1, 5.0), 0.1), -1);
    }

    #[test]
    fn kind_0_prefers_the_larger_weight_and_kind_2_the_smaller() {
        let tol = 0.1;
        assert_eq!(bias(0, 2.0).compare(&bias(0, 1.0), tol), 1);
        assert_eq!(bias(0, 1.0).compare(&bias(0, 2.0), tol), -1);
        assert_eq!(bias(0, 1.05).compare(&bias(0, 1.0), tol), 0);
        assert_eq!(bias(2, 1.0).compare(&bias(2, 2.0), tol), 1);
        assert_eq!(bias(2, 2.0).compare(&bias(2, 1.0), tol), -1);
        assert_eq!(bias(2, 1.0).compare(&bias(2, 1.05), tol), 0);
    }

    #[test]
    fn kind_1_ties_and_other_equal_kinds_give_minus_1() {
        assert_eq!(bias(1, 1.0).compare(&bias(1, 9.0), 0.1), 0);
        assert_eq!(bias(3, 1.0).compare(&bias(3, 1.0), 0.1), -1);
        assert!(ResolveBias::default().is_default());
    }
}
