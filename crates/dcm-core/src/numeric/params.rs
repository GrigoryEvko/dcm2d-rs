//! `DCM2_sub_resolvability_parameters`: the seven bytes that `seek_numerical` (0x648f90) gives to
//! `DCM2_subdiagram::resolvable` (0xaca400).

/// The key of option 10010 (`FANALYSE_UNSOLVED`): `DCM2_idim_sys_manager::analyse_unsolved` (0x68b790) reads it.
pub const ANALYSE_UNSOLVED: i32 = 10_010;

/// The key of option 10020 (`FANALYSE_OVERDEFINED`): `DCM2_idim_sys_manager::analyse_overdefined` (0x68b840)
/// reads it.
pub const ANALYSE_OVERDEFINED: i32 = 10_020;

/// The seven bytes of `DCM2_sub_resolvability_parameters`, from byte 0. The readers in `resolvable` (0xaca400):
///
/// | Byte | Reader |
/// |---|---|
/// | 0 | copied to the subdiagram byte +375, and the first argument of `solve_constraints` |
/// | 1 | `analyse_unsolved`: if it is 0 and the subdiagram has no `always_solve`, `process_for_resolve` does not run |
/// | 2 | `analyse_overdefined`: copied to the subdiagram byte +374 |
/// | 3 | "not `resolve_singular_subsystems`": it starts `start_point_singularity_analysis` |
/// | 4 | the argument of `DCM2_subdiagram_pre_solve` |
/// | 5 | if it is 1, a subdiagram with more rows than unknowns goes to the trial solve only above 5000 columns |
/// | 6 | the argument of `process_for_resolve` |
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct SubResolvabilityParameters(pub [bool; 7]);

impl SubResolvabilityParameters {
    /// `build_for_single_subdiagram()` (0xabbb80): the bytes 00 01 00 00 01 00 01.
    #[must_use]
    pub const fn single() -> Self {
        Self([false, true, false, false, true, false, true])
    }

    /// `build_for_global_subdiagram(a1, a2, a3)` (0xabbb90).
    ///
    /// With `a2` false, the bytes are `[a1, 1, a1, 0, 1, a1, 0]`. With `a2` true, they are
    /// `[0, 1, 0, 0, a3, a1 || !a3, 1]`.
    #[must_use]
    pub const fn global(a1: bool, a2: bool, a3: bool) -> Self {
        if a2 {
            Self([false, true, false, false, a3, a1 || !a3, true])
        } else {
            Self([a1, true, a1, false, true, a1, false])
        }
    }

    /// `apply_user_options(system)` (0xabbb10).
    ///
    /// - Byte 1 gets `analyse_unsolved`.
    /// - If byte 2 is set, byte 2 gets `analyse_overdefined`. Byte 6 stays only if the two are set, else it is 1.
    /// - Byte 3 gets "not `resolve_singular_subsystems`".
    pub const fn apply_user_options(
        &mut self,
        analyse_unsolved: bool,
        analyse_overdefined: bool,
        resolve_singular_subsystems: bool,
    ) {
        self.0[1] = analyse_unsolved;
        let keep_6 = if self.0[2] {
            self.0[2] = analyse_overdefined;
            !analyse_overdefined || self.0[6]
        } else {
            true
        };
        self.0[6] = keep_6;
        self.0[3] = !resolve_singular_subsystems;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_single_parameters_are_the_constant_of_the_original() {
        let bytes = 0x0001_0001_0000_0100_u64.to_le_bytes();
        let expected: [bool; 7] = std::array::from_fn(|i| bytes[i] != 0);
        assert_eq!(SubResolvabilityParameters::single().0, expected);
    }

    #[test]
    fn the_global_parameters_of_resolve_more_and_of_subdiagram_decomposition() {
        // `resolve_more` with byte 237: build_for_global_subdiagram(global, 0, 0).
        assert_eq!(
            SubResolvabilityParameters::global(true, false, false).0,
            [true, true, true, false, true, true, false]
        );
        // `subdiagram_decomposition`: (a1, 1, 1) and (a1, 1, 0).
        assert_eq!(
            SubResolvabilityParameters::global(false, true, true).0,
            [false, true, false, false, true, false, true]
        );
        assert_eq!(
            SubResolvabilityParameters::global(false, true, false).0,
            [false, true, false, false, false, true, true]
        );
    }

    #[test]
    fn apply_user_options_writes_the_bytes_1_2_3_and_6() {
        let mut p = SubResolvabilityParameters::global(true, false, false);
        p.apply_user_options(true, true, true);
        assert_eq!(p.0, [true, true, true, false, true, true, false]);
        let mut p = SubResolvabilityParameters::global(true, false, false);
        p.apply_user_options(false, false, false);
        assert_eq!(p.0, [true, false, false, true, true, true, true]);
        let mut p = SubResolvabilityParameters::single();
        p.apply_user_options(true, true, true);
        assert_eq!(p.0, [false, true, false, false, true, false, true]);
    }
}
