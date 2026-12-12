//! The count of a regenerated spline in the constraint balance (task B.3, part n): the branch of `sum_constraints`
//! (0x62f320, the decompiled lines 119 thru 238) for a node that `a_regenerated_parametric(false)` accepts.
//!
//! `gdb` measured `b3_comsol_spline` at the abort count 207 (the `count_constraints` of the first `re_evaluate`): the
//! spline has 4 dependees (2 of them fixed, the first a point), +140 = 2, and the freedoms 3. Thus the rows get 3 − 4
//! = −1, and the constraint count of the record is 4.

use dcm_frustum::app::Application;

use super::System;
use super::nodes::{FixedState, GNode};
use crate::model::arena::Id;
use crate::model::list::nodes_of;

/// The dependees of a parametric g node: the result of `DCM2_g_node::n_dependees(true, &fixed, &first)` (0x795940).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Dependees {
    /// The number of dependees (the result)
    pub count: i32,
    /// The number of fixed dependees (+140 is 0): the first output
    pub fixed: i32,
    /// The first dependee: the second output
    pub first: Option<Id<GNode>>,
}

impl<F: Application> System<F> {
    /// `DCM2_g_node::n_dependees(true, &fixed, &first)` (0x795940) of `g`. O(b) in the bonds of `g`.
    ///
    /// A type outside 4 to 6 gives no dependee. Else the bonds of `g` (the list +168), from the head, until the first
    /// passive bond (+52 is 1): each bond with a d node of the type 15 or 24 whose first bond (+120) is on `g` (the
    /// dependent) counts its other bond. The first such dependee is the second output, and a fixed dependee (+140 is
    /// 0) also counts in the first output.
    #[must_use]
    pub fn n_dependees(&self, g: Id<GNode>) -> Dependees {
        let mut result = Dependees {
            count: 0,
            fixed: 0,
            first: None,
        };
        if !(4..=6).contains(&self.geometry(g).kind.0) {
            return result;
        }
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            if self.bonds[h].passive {
                break;
            }
            let node = &self.d_nodes[self.bonds[h].d_node];
            if !matches!(node.kind.0, 15 | 24) || self.bonds[node.bonds[0]].g_node != g {
                continue;
            }
            let dependee = self.bonds[node.bonds[1]].g_node;
            result.count += 1;
            result.first.get_or_insert(dependee);
            if self.g_nodes[dependee].fixed == FixedState::FIXED {
                result.fixed += 1;
            }
        }
        result
    }

    /// The branch of `sum_constraints` (0x62f320, the decompiled lines 126 thru 238) for a regenerated parametric `g`
    /// with the freedoms `freedoms` (v50, the output of slot 88). The result is the rows and the freedoms to add.
    /// O(b + n) in the bonds and the control points of `g`.
    ///
    /// 1. v23 = [`Self::n_dependees`]. A fixed `g` (+140 is 0) gives 0. One dependee that is not fixed and not of the
    ///    type 4 gives 1. Else no dependee gives 0, and k dependees give `freedoms` − k. The rows get v23. Only the arm
    ///    of k dependees is measured: the arms of a fixed `g`, of one dependee, and of no dependee are from reading.
    /// 2. A spline: n is the number of control points. A spline with no limits (slot 70, `has_limits`) subtracts the
    ///    order − 1 (slot 140), the degree. Each control point that is null, or that is a system node (slot 55) and not slot 94, adds 2 to
    ///    the freedoms and to the rows. An interpolation spline (slot 52) subtracts 2n from the rows and adds
    ///    `n_dof` of each interpolation condition (the list of slot 50, [`super::spline_interp::n_dof`]).
    ///
    /// `gdb` measured the `InterpolationCurve` of `x2_comsol_spline` in the first `re_evaluate`: 4 dependees (none
    /// fixed), +140 = 2, the freedoms 3, 4 null control points, and 4 `G_COI` conditions with `n_dof` 2. Thus the rows
    /// get 3 − 4 + 8 − 8 + 8 = 7, and the freedoms get 8.
    ///
    /// # Panics
    ///
    /// For a regenerated parametric that is not a spline, a conic, or a parametric curve (task B.3). A conic takes
    /// `conic_balance`.
    pub(crate) fn regenerated_parametric_balance(&self, g: Id<GNode>, freedoms: i32) -> (i32, i32) {
        let d = self.n_dependees(g);
        let rows = if self.g_nodes[g].fixed == FixedState::FIXED {
            0
        } else if d.count == 1 && d.fixed == 0 && d.first.is_some_and(|first| self.geometry(first).kind.0 != 4) {
            1
        } else if d.count <= 0 {
            0
        } else {
            freedoms.wrapping_sub(d.count)
        };
        let kind = self.geometry(g).kind.0;
        if kind == 6 {
            return self.conic_balance(g, rows);
        }
        if kind == 4 {
            // A parametric curve of the application goes to `LABEL_7` after the rows (0x62f320, decompiled line 141).
            return (rows, 0);
        }
        assert!(
            kind == 5,
            "the regenerated parametric of the type {kind} in sum_constraints (0x62f320) comes with task B.3"
        );
        let spline = self.spline(g);
        // A periodic spline (slot 70 is not 1) counts n − (order − 1) control points (the order is slot 140): the
        // last p control points repeat the first p.
        let all = i32::try_from(spline.control_nodes.len()).expect("the number of control points fits in an i32");
        let n = if spline.limits.limited {
            all
        } else {
            all - i32::try_from(spline.curve.degree).expect("the degree fits in an i32")
        };
        let (mut rows, mut more) = (rows, 0_i32);
        for i in 0..usize::try_from(n).unwrap_or(0) {
            // A null control point, or one whose original (slot 62) is a system node (slot 55) that is not unmovable
            // (slot 94, `unmovable(null)`): the internal point of `process_spline`.
            let free = self.control_point(g, i).is_none_or(|cp| {
                let original = self.split_original(cp);
                self.system_node(original) && !self.unmovable(original)
            });
            if free {
                rows = rows.wrapping_add(2);
                more = more.wrapping_add(2);
            }
        }
        if spline.dependence == 1 {
            rows = rows.wrapping_sub(n.wrapping_mul(2));
            for c in &spline.conditions {
                rows = rows.wrapping_add(super::spline_interp::n_dof(c.kind));
            }
        }
        (rows, more)
    }

    /// The branch of the conic in `sum_constraints` (0x62f320, the decompiled lines 143 thru 177) for the conic `g` with
    /// the rows `rows` of step 1 of [`Self::regenerated_parametric_balance`]. O(n) in the control points.
    ///
    /// A rho variable (node data +40) adds 1 to the rows and to the freedoms. Each control point that is null, or
    /// whose original (slot 62) is a system node (slot 55) that is not unmovable (slot 94, `unmovable(null)`), adds 2
    /// to the rows and to the freedoms: the internal point of a control vector.
    fn conic_balance(&self, g: Id<GNode>, rows: i32) -> (i32, i32) {
        let conic = self.conic(g);
        let (mut rows, mut more) = (rows, 0_i32);
        if conic.rho_variable.is_some() {
            rows = rows.wrapping_add(1);
            more = more.wrapping_add(1);
        }
        for cp in &conic.control_nodes {
            let free = cp.is_none_or(|cp| {
                let original = self.split_original(cp);
                self.system_node(original) && !self.unmovable(original)
            });
            if free {
                rows = rows.wrapping_add(2);
                more = more.wrapping_add(2);
            }
        }
        (rows, more)
    }
}

#[cfg(test)]
mod tests {
    use crate::system::spline_shape::tests::{comsol, processed};

    #[test]
    fn the_spline_of_b3_comsol_spline_has_four_dependees_and_takes_one_row() {
        // Measured with gdb at 0x62f527: 4 dependees, 2 of them fixed, the first a point, and the rows 3 − 4 = −1.
        let (s, g, points, _) = processed();
        let d = s.n_dependees(g);
        assert_eq!((d.count, d.fixed), (4, 2));
        assert!(d.first.is_some_and(|first| points.contains(&first)));
        assert_eq!(s.regenerated_parametric_balance(g, 3), (-1, 0));
        // A point has no dependee.
        assert_eq!(s.n_dependees(points[1]).count, 0);
    }

    #[test]
    fn a_fixed_spline_takes_no_row() {
        let (mut s, g, _, _) = processed();
        s.fix(g);
        assert_eq!(s.regenerated_parametric_balance(g, 3), (0, 0));
    }

    #[test]
    fn a_spline_with_no_dependee_takes_no_row() {
        let (s, g, _) = comsol();
        assert_eq!(s.n_dependees(g).count, 0);
        assert_eq!(s.regenerated_parametric_balance(g, 3), (0, 0));
    }

    #[test]
    fn an_interpolation_spline_counts_its_null_control_points_and_its_conditions() {
        // The arithmetic of the InterpolationCurve of x2_comsol_spline, measured with gdb: each null control point
        // adds 2 to the rows and to the freedoms, the rows lose 2n, and each G_COI condition adds n_dof 2.
        let (mut s, g, _) = comsol();
        let n = s.spline(g).control_nodes.len();
        let spline = s.spline_mut(g);
        spline.dependence = 1;
        spline.control_nodes = vec![None; n];
        spline.control_bonds = vec![None; n];
        spline.conditions = (0..4)
            .map(|i| crate::system::spline_interp::InterpCondition::new(i, 1))
            .collect();
        assert_eq!(n, 4);
        assert_eq!(s.regenerated_parametric_balance(g, 3), (8, 8));
    }
}
