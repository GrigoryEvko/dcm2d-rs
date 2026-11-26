//! The start of `DCM2_subdiagram::solve_constraints(i, flag)` (0x765850): the tolerances of the subdiagram.
//!
//! `solve_constraints` runs one time in the two numeric scenarios, from `full_pre_solve` (0x871240) in
//! `DCM2_subdiagram_pre_solve::execute` (0x871360). Its start (0x76587b) is an inline copy of
//! `initialise_accuracies` (0x75cae0). The Newton solve after it comes with task N.3.

use dcm_frustum::app::Application;

use super::subdiagram::Subdiagram;
use crate::system::System;

/// The parametric geometry types (the mask 0x340070: the types 4, 5, 6, 18, 20, and 21).
const PARAMETRIC_TYPES: u64 = 0x34_0070;

impl<F: Application> System<F> {
    /// The inline accuracies at the start of `solve_constraints` (0x76587b). O(n) in the members.
    ///
    /// 1. a_lin (+272) = 10ε × S_o (+248). If `parameter_size` is more than S_o (`comisd` and `ja`), a_lin =
    ///    `parameter_size` × 10ε.
    /// 2. a_ang (+280) = a_lin.
    /// 3. Let v = A × S/(2π) (+400). If a_lin > v or a_lin > L (`comisd` and `ja`, a NaN gives no change), a_lin = L
    ///    and a_ang = v.
    ///
    /// The original then calls slot 2072 (`single_active_state_caching_on`, 0x5e8270, empty) of each member. A
    /// subdiagram with no row returns 1 before step 1.
    ///
    /// This differs from notes section 62.2: the inline copy reads no "use best code", and it has no `max(v, 10ε)`.
    ///
    /// # Panics
    ///
    /// Before `estimate_size`, and for the panics of [`Self::parameter_size`].
    pub fn initialise_accuracies_inline(&self, s: &mut Subdiagram) {
        if s.rows.is_empty() {
            return;
        }
        let r = &self.globals.resolutions;
        let size_origin = s.size.expect("estimate_size runs before solve_constraints").size_origin;
        s.a_lin = r.relative * size_origin;
        let p = self.parameter_size(s);
        if p > size_origin {
            s.a_lin = p * r.relative;
        }
        let v = r.angular * s.scales.scales[0];
        s.a_ang = s.a_lin;
        if s.a_lin > v || s.a_lin > r.linear {
            s.a_lin = r.linear;
            s.a_ang = v;
        }
    }

    /// `DCM2_subdiagram::parameter_size()` (0xaa9320): the size of the parameters of the parametric geometries. O(n).
    ///
    /// The original returns 0.0 if the counts at +16, +20, and +28 of the object at +24 are 0, or if the subdiagram
    /// has no v record. The slice has no parametric geometry. The two scenarios measure a_lin = 10ε × S_o, thus the
    /// result is not more than S_o.
    ///
    /// # Panics
    ///
    /// For a member or a fixed neighbour of a parametric type.
    #[must_use]
    pub fn parameter_size(&self, s: &Subdiagram) -> f64 {
        assert!(
            s.g.iter().chain(&s.fixed).all(|r| {
                let kind = self.geometry(r.node).kind.0;
                !(0..64).contains(&kind) || PARAMETRIC_TYPES & (1 << kind) == 0
            }),
            "parameter_size (0xaa9320) of a parametric geometry is not in the slice"
        );
        0.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::numeric::subdiagram::tests::free_angle_lines;

    /// With S = S_o = 1, a_lin = a_ang = 10ε (the measured values of the two scenarios). A large S_o gives the
    /// linear resolution and A × S/(2π).
    #[test]
    fn the_accuracies_of_the_free_angle_lines() {
        let (s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        sub.diagnostic = true;
        sub.params_374 = true;
        s.collect_members(&mut sub);
        s.estimate_size(&mut sub);
        sub.re_order_nodes();
        s.initialise_accuracies_inline(&mut sub);
        assert_eq!((sub.a_lin, sub.a_ang), (0.0, 0.0), "no row: no change");
        assert!(s.process_for_resolve(&mut sub, false));
        assert_eq!(s.parameter_size(&sub), 0.0);
        s.initialise_accuracies_inline(&mut sub);
        let relative = s.globals.resolutions.relative;
        assert_eq!(sub.a_lin.to_bits(), (relative * 1.0).to_bits());
        assert_eq!(sub.a_ang.to_bits(), 2.220_446_049_250_313e-15_f64.to_bits());
        let mut size = sub.size.expect("the sizes");
        size.size_origin = 1.0e12;
        sub.size = Some(size);
        s.initialise_accuracies_inline(&mut sub);
        let r = &s.globals.resolutions;
        assert_eq!((sub.a_lin, sub.a_ang), (r.linear, r.angular * sub.scales.scales[0]));
    }
}
