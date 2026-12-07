//! `DCM2_dependence_row` (0x88 bytes, vtable 0xdee2c0, constructor 0x6e2540): the row of a DEPENDENCE (15) d node
//! of a curve (the dependent, for example a spline) on one of its control points (the dependee).
//!
//! The row has no equation of its own: the constructor of the base `DCM2_matrix_row(v, −1, list, flags, 1)`
//! (0x6da2b0) gives the row number −1 to its one row. The row is in the list +344 of the subdiagram, not in the
//! list +304 of the matrix rows. Its derivative writer (slot 280, 0x718cb0) adds to the rows of the other matrix
//! rows that the regeneration of the dependent changes (the children, +96) the derivatives for the unknowns of the
//! dependee, with a finite difference of their residuals.
//!
//! The slots of the vtable 0xdee2c0 that are not the slots of a `DCM2_dimension_row` (0xde8f90): the destructors,
//! `write_derivative` (slot 35), `write_2nd_derivatives` and `non_zero_2nd_derivative_entries` (the empty functions of
//! `DCM2_matrix_row`, slots 36 and 37), `solved` (slot 48, 0x6cf6e0, always `true`), `type` (slot 52, 0x6cef90, 28),
//! and `set_allow_move_off_dcon` (slot 81, 0x6d0060).
//!
//! # The measured path (`gdb` in the generated CAD model of seed 7987)
//!
//! A point on a spline of four control points. Each of the 124 rows of the run comes from `d_node_diag_row` (76),
//! `d_node_compute_row` (24), or `d_node_overdef_row` (24), through `make_dependence_row` with
//! `get_identical_dependees`, the constructor, and `initialise_dependencies` (from `DCM2_subdiagram::
//! verify_row_numbers`) with `collect_dependents`. Each row has the row number −1 and one child: the
//! `DCM2_parametric_row` of the point on the spline, with two rows. The destructor (slot 1) comes from the
//! destructor of the subdiagram (88), `tidy_up` (24), and `resolve` (12).

use std::cell::RefCell;

use dcm_frustum::app::Application;

use super::subdiagram::Subdiagram;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::nodes_of;
use crate::system::System;
use crate::system::nodes::{DNode, GNode, VNode};

/// The type of a dependence row: slot 52 (`DCM2_dependence_row::type`, 0x6cef90) gives 28.
pub const DEPENDENCE_ROW_TYPE: i32 = 28;

/// The number of columns of the matrix of a child (+56): `matrix(rows, 6)` in `initialise_dependencies`.
pub const CHILD_COLUMNS: usize = 6;

/// The bit of the byte +297 of a d node (the bit 0x400 of the flag word +296) that gives no dependence row.
const NO_DEPENDENCE_ROW: u32 = 0x400;

/// A matrix row that a dependence row reads (a child of the list +96).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ChildRow {
    /// The index of a row of [`Subdiagram::rows`] (the list +304)
    Row(usize),
    /// The index of a row of [`Subdiagram::min_rows`] (the list +336)
    Minimum(usize),
}

/// A child of a dependence row (a node of 0x50 bytes, vtable 0xde8bb8).
#[derive(Clone, PartialEq, Debug)]
pub struct DependenceChild {
    /// The matrix row (+64)
    pub row: ChildRow,
    /// The matrix of r × 6 values (+56, column major: the entry (i, j) is at i + r·j), with r the number of rows
    /// (+64) of the matrix row. `calculate_derivatives` (0x714110) writes it and `write_derivative` reads it. The
    /// entries that a call does not write keep their values.
    pub matrix: RefCell<Vec<f64>>,
}

/// A `DCM2_dependence_row` (vtable 0xdee2c0).
#[derive(Clone, PartialEq, Debug)]
pub struct DependenceRow {
    /// The index of the v record of the d node
    pub v: usize,
    /// The d node (+72, `my_dnode`)
    pub d: Id<DNode>,
    /// The dependent (+80, `DCM2_d_node::dependent`: the g node of the first bond +120)
    pub dependent: Id<GNode>,
    /// The dependee (+88, `DCM2_d_node::dependee`: the g node of the pair of the first bond)
    pub dependee: Id<GNode>,
    /// The identical dependees (+112, the count at +104): the nodes of `get_identical_dependees` other than the
    /// dependee, in the order of the stack from its bottom
    pub identical: Vec<Id<GNode>>,
    /// The step of the angle component (+120): `fmax(1000·10ε·S/(2π), 10·A)`
    pub angle_step: f64,
    /// The step of the other components (+128): `S·(10·A)`
    pub step: f64,
    /// The children (+96), in the order of `initialise_dependencies`
    pub children: Vec<DependenceChild>,
}

impl<F: Application> System<F> {
    /// `DCM2_subdiagram::make_dependence_row(d)` (0xaaab70): the row of the DEPENDENCE `d`, or `None`. O(b) in the
    /// bonds of the dependent.
    ///
    /// 1. The bit 0x400 of +296 (the bit 2 of the byte +297) gives no row.
    /// 2. [`Self::get_identical_dependees`] of the dependee. If one of them, from the top of the stack, has a creation
    ///    number (slot 22) less than the creation number of the dependee, the row is null: the oldest identical
    ///    dependee makes the row. The two calls of `global_fixed_state` of the dependee change nothing.
    /// 3. Else a new row ([`Self::new_dependence_row`]) in the list +344.
    ///
    /// # Panics
    ///
    /// For a g node whose creation number is the slot 310 (the type bits 0xA703800), and for the panics of the steps.
    #[must_use]
    pub fn make_dependence_row(&self, s: &Subdiagram, d: Id<DNode>) -> Option<DependenceRow> {
        if self.d_nodes[d].flags & NO_DEPENDENCE_ROW != 0 {
            return None;
        }
        let [dependent, dependee] = self.d_ends(d);
        let identical = self.get_identical_dependees(s, dependee, dependent);
        let creation = |g: Id<GNode>| self.creation_number(g).unwrap_or_else(|stop| panic!("{stop}"));
        let own = creation(dependee);
        if identical.iter().rev().any(|&g| creation(g) < own) {
            return None;
        }
        Some(self.new_dependence_row(s, d, dependee, identical))
    }

    /// `DCM2_subdiagram::get_identical_dependees(a, G, stack)` (0xaaa930): the dependees of the dependent `G` that are
    /// identical to the dependee `a`, in the order of their push. O(b·k) in the bonds of G and the components.
    ///
    /// Only a point `a` (the type 0) with a record (+296) has identical dependees. Each active bond of G (the list
    /// +168, its first count) of the type 15 or 24 has a dependee b. A b other than `a` is identical if its
    /// identity class (+144) is more than 0 and the class of `a`, it has a record, and the k components of the
    /// record of `a` (+48) have the same columns in the record of b (`comp`).
    #[must_use]
    pub fn get_identical_dependees(&self, s: &Subdiagram, a: Id<GNode>, dependent: Id<GNode>) -> Vec<Id<GNode>> {
        let mut out = Vec::new();
        let Some(ra) = Self::numeric_record(s, a) else {
            return out;
        };
        if self.geometry(a).kind != GeometryKind::POINT {
            return out;
        }
        let class = self.g_nodes[a].identity_class;
        for h in self.active_bonds(dependent) {
            let d = self.bonds[h].d_node;
            if !matches!(self.d_nodes[d].kind.0, 15 | 24) {
                continue;
            }
            let b = self.d_ends(d)[1];
            if b == a || self.g_nodes[b].identity_class <= 0 || self.g_nodes[b].identity_class != class {
                continue;
            }
            let Some(rb) = Self::numeric_record(s, b) else {
                continue;
            };
            let k = ra.columns.len();
            if (0..k).all(|c| rb.columns.get(c) == Some(&ra.columns[c])) {
                out.push(b);
            }
        }
        out
    }

    /// `DCM2_dependence_row::DCM2_dependence_row(d, a, list, stack)` (0x6e2540) for the dependee `a` and the identical
    /// dependees `stack`. O(k) in the stack.
    ///
    /// 1. The base `DCM2_matrix_row(v, −1, list, flags, 1)` (0x6da2b0): `set_nrows(1)` of the v record, and the row
    ///    number −1 (`make_rows` writes the count).
    /// 2. The base `DCM2_dimension_row` part calls `regenerate_if_necessary` (0x6df180) for the two ends of `d`.
    ///    `make_rows` calls it after this function (refer to [`Self::regenerate_if_necessary`]): the fields of the
    ///    row do not read the geometries.
    /// 3. +80 and +88 get the dependent and `a`, and +96 a new list of children.
    /// 4. With A and 10ε the manager globals +96 and +104 of the dependent, S the size of the subdiagram (+240), and
    ///    S/(2π) its angle scale (+400): +128 = S·(10·A), and +120 = `fmax((1000·10ε)·S/(2π), 10·A)`.
    /// 5. +112 gets the nodes of the stack other than the dependee +88, and +104 their count.
    ///
    /// # Panics
    ///
    /// Before `estimate_size` (the subdiagram has no size).
    #[must_use]
    pub fn new_dependence_row(
        &self,
        s: &Subdiagram,
        d: Id<DNode>,
        dependee: Id<GNode>,
        stack: Vec<Id<GNode>>,
    ) -> DependenceRow {
        let v =
            s.v.iter()
                .position(|r| r.node == VNode::D(d))
                .expect("the d node of a dependence row has a v record");
        let res = &self.globals.resolutions;
        let size = s
            .size
            .as_ref()
            .expect("the dependence row comes after estimate_size")
            .size;
        let ten_a = 10.0 * res.angular;
        let step = size * ten_a;
        let angle_step = (1000.0 * res.relative * s.scales.scales[0]).max(ten_a);
        let identical = stack.into_iter().filter(|&g| g != dependee).collect();
        DependenceRow {
            v,
            d,
            dependent: self.d_ends(d)[0],
            dependee,
            identical,
            angle_step,
            step,
            children: Vec::new(),
        }
    }

    /// `DCM2_dependence_row::initialise_dependencies()` (0x6dee80), from `DCM2_subdiagram::verify_row_numbers`
    /// (0xaad650): the children of the row `k` of the list +344. O(m·c) in the rows and the collected nodes.
    ///
    /// [`Self::collect_dependents`] of the dependent gives a stack. Each row of the list +304 from its head (the
    /// reverse of [`Subdiagram::rows`]), and then each row of the list +336 from its head (the reverse of
    /// [`Subdiagram::min_rows`]), gets a child with a zero matrix of r × 6 values if slot 71
    /// (`affected_by_regeneration`) of the row gives `true` for a node of the stack, from its top.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::affected_by_regeneration`].
    pub fn initialise_dependencies(&self, s: &mut Subdiagram, k: usize) {
        let stack = self.collect_dependents(s, &s.dependence_rows[k]);
        let mut children = Vec::new();
        let candidates = (0..s.rows.len())
            .rev()
            .map(ChildRow::Row)
            .chain((0..s.min_rows.len()).rev().map(ChildRow::Minimum));
        for row in candidates {
            if stack.iter().rev().any(|&g| self.affected_by_regeneration(s, row, g)) {
                let count = Self::child_row(s, row).numbers.len();
                children.push(DependenceChild {
                    row,
                    matrix: RefCell::new(vec![0.0; count * CHILD_COLUMNS]),
                });
            }
        }
        s.dependence_rows[k].children = children;
    }

    /// The matrix row of a child. O(1).
    #[must_use]
    pub fn child_row(s: &Subdiagram, row: ChildRow) -> &super::process::MatrixRow {
        match row {
            ChildRow::Row(i) => &s.rows[i],
            ChildRow::Minimum(i) => &s.min_rows[i],
        }
    }

    /// Slot 71 (`affected_by_regeneration(g)`) of a matrix row. O(d) in the depth of the split children.
    ///
    /// - `DCM2_dimension_row` (0x6d5400), also for a parametric row: `original(g)` (slot 62) is the root curve
    ///   (slot 127, `DCM2_g_node_data::root_curve`, 0x5df4d0: the fixed point of `original`) of one of the two ends of
    ///   the d node.
    /// - `DCM2_pattern_row` (0x6d2010): `original(g)` is `original` of the `offset_and_copy_base` (slot 308, 0x5e3f10)
    ///   of `gact_node` or `goth_node` of the star (+72). The port has no offset node and no copy, thus the base is
    ///   the node itself.
    /// - `DCM2_radius_row` and `DCM2_pp_on_l_row`: the slot is the base function 0x6cf2c0, which gives `false`.
    /// - `DCM2_equal_parameter_row` (0x6d3d00): [`Self::equal_parameter_affected_by_regeneration`]. A
    ///   `DCM2_fixed_parameter_row` has the slot of the dimension row.
    ///
    /// # Panics
    ///
    /// For a singular tangent row (0x6cfeb0).
    #[must_use]
    pub fn affected_by_regeneration(&self, s: &Subdiagram, row: ChildRow, g: Id<GNode>) -> bool {
        let row = Self::child_row(s, row);
        // Slot 568 of a scale row is 0x6cf2c0, and of a loop row 0x6e3310: the two give 0.
        if row.scale.is_some() || row.loop_row.is_some() {
            return false;
        }
        assert!(
            row.singular.is_none(),
            "DCM2_singular_tangent_row::affected_by_regeneration (0x6cfeb0) comes with task N.3 (dependence row)"
        );
        if let Some(star) = row.pattern {
            // Slot 568 of a `DCM2_symmetry_row` is 0x6cf2c0, which gives 0.
            if self.is_symmetry_star(star) {
                return false;
            }
            let original = self.split_original(g);
            return [self.gact_node(star), self.goth_node(star)]
                .into_iter()
                .any(|e| self.split_original(e) == original);
        }
        let VNode::D(d) = row.d else {
            return false;
        };
        if row.pp_on_l.is_some() {
            return false;
        }
        if let Some(p) = row.parameter.as_deref()
            && p.kind == super::parameter_row::ParameterRowKind::Equal
        {
            return self.equal_parameter_affected_by_regeneration(p, g);
        }
        let root = |mut n: Id<GNode>| loop {
            let o = self.split_original(n);
            if o == n {
                break n;
            }
            n = o;
        };
        let original = self.split_original(g);
        self.d_ends(d).into_iter().any(|e| root(e) == original)
    }

    /// `DCM2_dependence_row::collect_dependents(g, stack, flag) const` (0x713af0): `g` and, recursively, the dependents
    /// of `g` and of the nodes of its offset tree. The result has the order of the pushes (the bottom of the stack
    /// first). O(b²) in the bonds.
    ///
    /// The depth counter +2672 of the system (−1000 for each level, the byte +2676 for a negative value) stops the
    /// recursion of the original only after many levels. The port has no such counter.
    ///
    /// 1. `gather_offset_tree(stack, true, false)` (0x76aa90) gives `g` only: the port has no offset curve.
    /// 2. `g` gets the flag.
    /// 3. For each node n of the offset tree from its top that is a member (`contains(n, false, true)`), each
    ///    active bond of n of the type 66, 24, or 15 whose dependee is n has a dependent D. A D with the flag is
    ///    not collected (the port has no t node, slot 279). Else the active bonds of D other than the bond of n
    ///    decide (v40): a bond of the type 15 or 24 to the dependent D from a dependee e gives `false` if an active
    ///    DEPENDENCE of e (`store_all_active(15)`, from the top) goes from a dependee of the class of e (more than 0)
    ///    to a dependent with the flag, else `true`. Each other bond to a node of a class c > 0 gives `c ≠` the class
    ///    of the dependee of the row. A `false` at a bond before the last bond stops the walk with no recursion. At
    ///    the end of the walk (or with no bond), the recursion goes into D if v40 is `true`, or if the last bond
    ///    did not set v40.
    /// 4. `g` goes onto the stack after its dependents.
    ///
    /// The row gives its dependee (+88) to the class test.
    #[must_use]
    pub fn collect_dependents(&self, s: &Subdiagram, row: &DependenceRow) -> Vec<Id<GNode>> {
        let mut flagged = vec![row.dependent];
        let mut stack = Vec::new();
        self.collect_dependents_into(s, row.dependent, &mut stack, &mut flagged, row.dependee);
        stack
    }

    /// The recursion of [`Self::collect_dependents`] with the flagged nodes `flagged` and the dependee `row_dependee`
    /// of the row (+88) for the class test. O(b²).
    fn collect_dependents_into(
        &self,
        s: &Subdiagram,
        g: Id<GNode>,
        stack: &mut Vec<Id<GNode>>,
        flagged: &mut Vec<Id<GNode>>,
        row_dependee: Id<GNode>,
    ) {
        if !flagged.contains(&g) {
            flagged.push(g);
        }
        let tree = [g];
        for &n in tree.iter().rev() {
            if !s.g.iter().any(|r| r.node == n) {
                continue;
            }
            for h in self.active_bonds(n) {
                let d = self.bonds[h].d_node;
                if !matches!(self.d_nodes[d].kind.0, 66 | 24 | 15) {
                    continue;
                }
                let [dependent, dependee] = self.d_ends(d);
                if dependee != n || flagged.contains(&dependent) {
                    continue;
                }
                if self.dependent_collected(dependent, d, flagged, row_dependee) {
                    self.collect_dependents_into(s, dependent, stack, flagged, row_dependee);
                }
            }
        }
        stack.push(g);
    }

    /// The walk of the bonds of the dependent `dependent` (the step 3 of [`Self::collect_dependents`]) for its bond
    /// `d`: `true` if the recursion goes into `dependent`. O(b²).
    fn dependent_collected(
        &self,
        dependent: Id<GNode>,
        d: Id<DNode>,
        flagged: &[Id<GNode>],
        row_dependee: Id<GNode>,
    ) -> bool {
        let bonds: Vec<_> = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[dependent].bonds)
            .into_iter()
            .take(usize::try_from(self.g_nodes[dependent].bond_counts.0[0]).unwrap_or(0))
            .collect();
        let mut v40 = true;
        for (i, &h) in bonds.iter().enumerate() {
            let other = self.bonds[h].d_node;
            if other == d {
                continue;
            }
            let last = i + 1 == bonds.len();
            if matches!(self.d_nodes[other].kind.0, 15 | 24) {
                let [od, e] = self.d_ends(other);
                if od != dependent {
                    continue;
                }
                let class = self.g_nodes[e].identity_class;
                v40 = !self
                    .active_stack(e, crate::model::kinds::ConstraintKind::DEPENDENCE)
                    .iter()
                    .any(|&b| {
                        let [bd, be] = self.d_ends(self.bonds[b].d_node);
                        let c = self.g_nodes[be].identity_class;
                        c > 0 && c == class && flagged.contains(&bd)
                    });
            } else {
                let far = self.bonds[h].pair.map(|p| self.bonds[p].g_node);
                let c = far.map_or(0, |f| self.g_nodes[f].identity_class);
                if c <= 0 {
                    continue;
                }
                let own = self.g_nodes[row_dependee].identity_class;
                v40 = own != c;
            }
            if !last && !v40 {
                return false;
            }
        }
        v40
    }

    /// `DCM2_dependence_row::zero_derivatives_in_parallel_with_dependence(J) const` (0x7142f0): for a conic dependent
    /// (the type 6), the zero of the entries of J of the children rows in the columns of the dependee. The function
    /// does nothing for the other dependents. O(1) for them.
    ///
    /// # Panics
    ///
    /// For a conic dependent (task N.3, dependence row).
    pub fn zero_derivatives_in_parallel_with_dependence(&self, row: &DependenceRow) {
        assert!(
            self.geometry(row.dependent).kind.0 != 6,
            "zero_derivatives_in_parallel_with_dependence (0x7142f0) of a conic comes with task N.3 (dependence row)"
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::kinds::ConstraintKind;
    use crate::system::test_app::TestApp;

    /// The clamped cubic spline of `system::spline_shape::tests::processed` (the four control points, with the
    /// first and the last fixed) and the subdiagram of the spline after `estimate_size`, with the DEPENDENCE d nodes
    /// of the spline in the order of its bonds.
    fn spline_subdiagram() -> (System<TestApp>, Subdiagram, Id<GNode>, Vec<Id<DNode>>) {
        let (s, g, _, _) = crate::system::spline_shape::tests::processed();
        let mut sub = Subdiagram::new(g, false);
        s.collect_members(&mut sub);
        s.estimate_size(&mut sub);
        let dependences = s
            .active_bonds(g)
            .into_iter()
            .map(|h| s.bonds[h].d_node)
            .filter(|&d| s.d_nodes[d].kind == ConstraintKind::DEPENDENCE)
            .collect();
        (s, sub, g, dependences)
    }

    /// Each DEPENDENCE of a control point gets a row with the spline as the dependent, no identical dependee, and
    /// the steps of the size. The collected dependents are the spline only.
    #[test]
    fn each_control_point_of_a_spline_gets_a_dependence_row() {
        let (s, sub, g, dependences) = spline_subdiagram();
        assert_eq!(dependences.len(), 4);
        for &d in &dependences {
            let row = s.make_dependence_row(&sub, d).expect("a dependence row");
            assert_eq!(row.dependent, g);
            assert_eq!(row.dependee, s.d_ends(d)[1]);
            assert!(row.identical.is_empty());
            let size = sub.size.as_ref().expect("a size").size;
            let ten_a = 10.0 * s.globals.resolutions.angular;
            assert_eq!(row.step.to_bits(), (size * ten_a).to_bits());
            assert!(row.angle_step >= ten_a);
            assert_eq!(s.collect_dependents(&sub, &row), vec![g]);
            assert_eq!(DEPENDENCE_ROW_TYPE, 28);
        }
    }

    /// The bit 0x400 of +296 gives no row.
    #[test]
    fn the_bit_0x400_gives_no_dependence_row() {
        let (mut s, sub, _, dependences) = spline_subdiagram();
        let d = dependences[0];
        s.d_nodes[d].flags |= NO_DEPENDENCE_ROW;
        assert!(s.make_dependence_row(&sub, d).is_none());
    }
}
