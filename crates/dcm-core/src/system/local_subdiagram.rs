//! The local subdiagram (`DCM2_local_subdiagram`, constructor 0x683910) of a geometry with the term of a non-linear
//! equation, the rank test of its resolve stage, and the finite difference of the derivative of a g node term
//! (`DCM2_cf_node::derivative_value`, 0x2d4eb0).
//!
//! The path of `e2_equation_g_node` (measured with `gdb`): `DCM2_g_node_data::resolvable` (0x90a110) of the circle
//! has an active cf node, thus `DCM2_local_subdiagram::resolvable` (0x687b10) gives the code 23. Then
//! `determine_resolve_level` (0x908a00) calls `DCM2_local_subdiagram::mark_resolved` (0x683c90), and
//! `DCM2_subdiagram::resolvable` (0xaca400) takes the trial path with n = 3, m = 1, and s = 3. The two
//! `matrix_rank` calls (0xacab1f and 0xacad32) each write the row of the equation with three finite differences
//! (`DCM2_nl_equation_row::write_derivative`, 0x70a700). The result is 0, thus the level is 0. After the variable
//! of the equation resolves, its resolve makes the three cf nodes of the circle passive, one at a time.

mod query;
mod walk;

use d3u::maths;
use dcm_frustum::app::Application;
use dcm_matrix::Matrix;

use super::System;
use super::e_node::{ENode, EType};
use super::nodes::{DNode, GNode, VNode};
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::GeometryKind;
use crate::numeric::params::SubResolvabilityParameters;
use crate::numeric::row_lists::{ListOwner, RowList, VariableRow};
use crate::numeric::subdiagram::{NO_EQUATION_ROW, NumericG, NumericV, Subdiagram, VRecord};
pub use query::LocalQuery;
pub use walk::{LocalData, LocalV};

/// `DCM2_sub_resolvability_parameters::build_for_single_subdiagram()` (0xabbb80): 0x1000100000100, the bytes 1, 4,
/// and 6 set.
const SINGLE_SUBDIAGRAM: [bool; 7] = [false, true, false, false, true, false, true];
/// The factor of the step test of `DCM2_cf_node::derivative_value` (`dbl_B883F0`)
const STEP_TEST: f64 = 0.1;
/// The number of components of the increments of `canonical_modify` (`MAX_COMPONENTS` of `numeric::jiggle`)
const COMPONENTS: usize = 6;
/// The bit 0 of the flag word (+296) of a d node: a bond between two identical nodes (`set_identity`)
const D_IDENTITY: u32 = 1;

/// The counts of `DCM2_local_subdiagram::locate_subdiagram(&a1, &a2, &a3, &a4)` (0x6873a0)
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct LocateCounts {
    /// a1: the angular freedoms (slot 664) of the members
    pub angular: i32,
    /// a2: the other freedoms of the members (+136 minus the internal and the angular freedoms)
    pub other: i32,
    /// a3: the internal freedoms of the members (`DCM2_g_node::internal_freedoms`)
    pub internal: i32,
    /// a4: the members that are not a variable (slot 2480) and not an equal size node (slot 2136)
    pub plain: i32,
}

/// `DCM2_local_subdiagram::DCM2_local_subdiagram(system, g)` (0x683910): the base constructor with the flag 1 (+176),
/// and the vtable of the local subdiagram ([`Subdiagram::local`]). O(1).
#[must_use]
pub fn new_local_subdiagram(g: Id<GNode>) -> Subdiagram {
    let mut s = Subdiagram::new(g, true);
    s.local = true;
    s
}

/// `DCM2_local_subdiagram::DCM2_local_subdiagram(system, g, kind, a4, a5)` (0x6839b0): the base constructor with the
/// flag 1 (+176), the set bond type `kind` (+3680), a4 at +3678, and a5 at +3674. The bytes +3673, +3675, +3676, and
/// +3677 are 0. O(1).
///
/// The only caller, the case 1 of the three bonds of `calculate_s_index` (0x910b33), gives the set bond type of the
/// node (+292) and a4 = a5 = 0 (`xor r8d, r8d` and `xor r9d, r9d`). Thus the port takes only the kind.
#[must_use]
pub fn new_local_subdiagram_of_kind(g: Id<GNode>, kind: i32) -> Subdiagram {
    let mut s = new_local_subdiagram(g);
    s.local_kind = Some(kind);
    s
}

/// `DCM2_local_subdiagram::init_members(data)` (0x683f10): the arrays of `s` from the tops of the stacks of the local
/// data. Thus each array is in the reverse order of the pushes. The port keeps the e nodes of the v array in
/// `Subdiagram::equations`, in the same order. The caller does `make_position_only` for the byte +3673. O(n).
fn init_local_members(s: &mut Subdiagram, data: &LocalData) {
    s.g = data.members.iter().rev().map(|&g| NumericG::new(g)).collect();
    s.fixed = data.fixed.iter().rev().map(|&g| NumericG::new(g)).collect();
    (s.v, s.equations, s.equation_slots) = (Vec::new(), Vec::new(), Vec::new());
    for v in data.v.iter().rev() {
        match *v {
            LocalV::V(node) => s.v.push(NumericV::new(node)),
            LocalV::E(e) => {
                s.equations.push(e);
                s.equation_slots.push(s.v.len());
            }
        }
    }
}

impl<F: Application> System<F> {
    /// `DCM2_g_node::n_active_cf()` (0x60e660): the active count (+16) of the cf list (+344) of `g`. O(e·t) in the e
    /// nodes and their terms, because the port finds the g node terms in the stacks of the e nodes.
    #[must_use]
    pub fn n_active_cf(&self, g: Id<GNode>) -> usize {
        if self.is_public_variable(g) {
            return self.active_cfs(g).len();
        }
        self.e_nodes
            .iter()
            .flat_map(|(_, e)| &e.terms)
            .filter(|t| t.variable == g && !t.passive)
            .count()
    }

    /// The e node of the g node terms in the cf list (+344) of the geometry `g`, or `None` if `g` has no g node term.
    /// O(e·t).
    ///
    /// # Panics
    ///
    /// If `g` is a term of more than one e node: the sequence of the cf list is not measured (task N.3).
    #[must_use]
    pub(crate) fn geometry_term_equation(&self, g: Id<GNode>) -> Option<Id<ENode>> {
        let mut found = self
            .e_nodes
            .iter()
            .filter(|(_, node)| node.terms.iter().any(|t| t.variable == g));
        let first = found.next().map(|(e, _)| e);
        assert!(
            found.next().is_none(),
            "the cf list of a geometry with the terms of two e nodes comes with task N.3"
        );
        first
    }

    /// The cf loop of `DCM2_subdiagram::component_constrained` (0xab5fc0, the decompiled lines 154 thru 163): `true` if
    /// an active cf node of `g` has the component `c` (+80). O(e·t).
    ///
    /// The path of the offset-1 component (the decompiled lines 168 thru 313) is not read. The measured n = 3 of the
    /// circle of `e2_equation_g_node` shows that the radius component is constrained too.
    #[must_use]
    pub(crate) fn active_term_component(&self, g: Id<GNode>, c: i32) -> bool {
        let Ok(c) = usize::try_from(c) else {
            return false;
        };
        self.e_nodes
            .iter()
            .flat_map(|(_, e)| &e.terms)
            .any(|t| t.variable == g && !t.passive && t.component == Some(c))
    }

    /// `DCM2_local_subdiagram::collect_members(null)` (slot 96, 0x686440) with `init_members` (0x683f10): the walk of
    /// [`Self::collect_local_data`], then the arrays of the subdiagram from the tops of the stacks of the local data.
    /// A walk that fails gives no member. O(n²) in the nodes of the walk.
    ///
    /// The members, the fixed neighbours, and the v nodes are each in the reverse order of the pushes. The port keeps
    /// the e nodes of the v array in `Subdiagram::equations`, in the same order. In `e2_equation_g_node` the walk
    /// gives one member (the circle) and one e node, and the free variable of the e node is not a member (measured
    /// with `gdb`). In `x2_comsol_params` (step 130) the walk of the point 9 gives the members (the variable 48, the
    /// point 9), the fixed neighbours (the line 7, the point 6, the circle 12), and the v records (the COINCIDENT 10,
    /// the DISTANCE 44, the DISTANCE 47).
    ///
    /// The kind of the walk is [`Subdiagram::local_kind`], or the kind of [`Self::collect_local_data`] for the
    /// constructor 0x683910.
    fn collect_local_members(&self, s: &mut Subdiagram) {
        let data = match s.local_kind {
            Some(kind) if s.local_symmetric_pairs => self.collect_local_data_with_pairs(s.seed, kind),
            Some(kind) => self.collect_local_data_of_kind(s.seed, kind),
            None => self.collect_local_data(s.seed),
        };
        if let Some(data) = data {
            init_local_members(s, &data);
        }
    }

    /// `DCM2_local_subdiagram::locate_subdiagram(&a1, &a2, &a3, &a4)` (0x6873a0). The result is `None` for the result
    /// 0 of the original, else the counts. O(n²) for the walk, then O(n) in the records.
    ///
    /// 1. Slot 96 (`collect_members`), then `process_members`. No member gives `None`.
    /// 2. Each member adds its freedoms to the counts (the byte +3676 is clear, thus no regeneration). A member that
    ///    is not a variable (slot 310) and not an equal size node (slot 267) adds 1 to a4. An equal size member has
    ///    all its active hes nodes in the subdiagram (`process_members` removes the other ones), and it adds the
    ///    freedoms of the type 13 (one freedom, no angular and no internal freedom, from the tables of the port).
    ///    Measured with `gdb` in the step 538 of `x2_comsol_polygon`: each `locally_numerical_resolvable` call from
    ///    the abort count 2630 to 2710 gives the result of the original. Slot 83 of `DCM2_equal_dist` is not measured.
    /// 3. Each record of the v array, in its sequence, removes its freedoms. A record whose v node depends on an
    ///    inequality (the bit 0 of +228) gives `None` at once. Refer to [`Self::locate_d_record`] for a d record. An r
    ///    record (slot 7, `an_r_node`) subtracts 1 from a3. A linear e record subtracts 1 from a1 for an angle
    ///    equation, else from a2. An e record of an inequality class (slot 160) that is not linear gives `None`. A
    ///    non-linear e record calls `remove_non_linear_equation` (0x684240), which changes the counts only for a
    ///    member that is the variable of a dimension (`variable_v`) and a term of the e node.
    ///
    /// # Panics
    ///
    /// For a `DCM2_e_node` with an inequality equation object or a rigid linear equation, for an angle equation, for
    /// `remove_non_linear_equation` of a dimension variable member, and for the panics of the collect and of
    /// [`Self::locate_d_record`].
    fn locate_subdiagram(&self, s: &mut Subdiagram) -> Option<LocateCounts> {
        self.collect_local_members(s);
        if s.g.is_empty() {
            return None;
        }
        let _ = self.process_members(s);
        let mut counts = LocateCounts::default();
        for r in &s.g {
            let g = r.node;
            // An equal size member (slot 267) that `process_members` keeps has all its active hes nodes in the
            // subdiagram. It adds its freedoms, but not 1 to a4 (the decompiled lines 101 to 121).
            let equal_size = self.g_nodes[g].equal_size.is_some();
            // `DCM2_variable_g_node::angular_freedoms` (0xb7c2b0): 1 for the variable of an angle d node (slot 105 of
            // the v node, the kind 1), else 0.
            let angle_variable = self.is_public_variable(g) && self.public_variable(g).kind == 1;
            if !self.is_public_variable(g) && !equal_size {
                counts.plain += 1;
            }
            let kind = self.geometry(g).kind;
            let angular = if angle_variable {
                1
            } else {
                super::resolve::angular_freedoms(kind)
            };
            let internal = super::resolve::internal_freedoms(kind);
            let freedoms = i32::try_from(self.g_nodes[g].freedoms).unwrap_or(i32::MAX);
            counts.angular += angular;
            counts.other += freedoms - (internal + angular);
            counts.internal += internal;
        }
        let mut seen = Vec::new();
        for record in s.v_array() {
            // The decompiled line 152: a v node with the bit 0 of +228 (it depends on an inequality) stops the walk
            // with the result 0.
            let depends = match record {
                VRecord::V(VNode::D(d)) => self.d_nodes[d].depends_on_inequality,
                VRecord::V(VNode::R(r)) => self.r_nodes[r].depends_on_inequality,
                VRecord::E(e) => self.e_nodes[e].depends_on_inequality,
            };
            if depends {
                return None;
            }
            let e = match record {
                VRecord::V(VNode::D(d)) => {
                    if !self.locate_d_record(d, &mut counts, &mut seen) {
                        return None;
                    }
                    continue;
                }
                VRecord::V(VNode::R(_)) => {
                    counts.internal -= 1;
                    continue;
                }
                VRecord::E(e) => e,
            };
            // Slot 160 (`inequality`) of an e node that is not linear gives the result 0 (LABEL_48).
            if self.e_nodes[e].class.inequality() {
                return None;
            }
            match self.e_nodes[e].equation.kind {
                EType::LINEAR => {
                    assert!(
                        !self.e_nodes[e]
                            .terms
                            .iter()
                            .any(|t| self.is_public_variable(t.variable) && self.public_variable(t.variable).kind == 1),
                        "DCM2_e_node::angle_equation (0x458c70) of locate_subdiagram (0x6873a0) comes with task N.3"
                    );
                    counts.other -= 1;
                }
                EType::NON_LINEAR => self.remove_non_linear_equation(s, e, &mut counts),
                _ => {
                    panic!("an inequality or a rigid linear e node of locate_subdiagram (0x6873a0) comes with task N.3")
                }
            }
        }
        Some(counts)
    }

    /// `DCM2_local_subdiagram::remove_non_linear_equation(e, &a2, &a1, &a3)` (0x684240) of a non-linear e node of
    /// `locate_subdiagram`. O(t·m) in the terms and the members.
    ///
    /// For each term of the stack of `e` and each member of `s` that is a variable (slot 310) and is the variable of
    /// the term, with a v node (`variable_v`): a d node that is not an angle (slot 105) sets the flag of a2, an angle
    /// d node sets the flag of a1, and an r node (slot 7) sets the flag of a3. Then a2, a1, and a3 each lose 1 for a
    /// set flag. A free variable sets no flag.
    fn remove_non_linear_equation(&self, s: &Subdiagram, e: Id<ENode>, counts: &mut LocateCounts) {
        let (mut other, mut angular, mut internal) = (false, false, false);
        for term in &self.e_nodes[e].terms {
            let v = term.variable;
            if !s.g.iter().any(|r| r.node == v) || !self.is_public_variable(v) {
                continue;
            }
            match self.public_variable(v).dimension {
                // Slot 105 (`an_angle`, 0x3fe110) is slot 204 (`angle(false)`).
                Some(VNode::D(d)) if self.d_angle(d) => angular = true,
                Some(VNode::D(_)) => other = true,
                Some(VNode::R(_)) => internal = true,
                None => {}
            }
        }
        counts.other -= i32::from(other);
        counts.angular -= i32::from(angular);
        counts.internal -= i32::from(internal);
    }

    /// One d record of `locate_subdiagram` (0x6873a0, the decompiled lines 154 thru 312). The result is `false` for
    /// the result 0 of the original. O(1).
    ///
    /// - A d node with the bit 0 of +296 (an identity bond): the g node of its first bond (d +120) removes its
    ///   angular, internal, and other freedoms.
    /// - An angle d node (slot 204, `angle(false)`) subtracts 1 from a1.
    /// - The types 15 and 24 give the result 0 (the byte +3676 is clear).
    /// - A `PARAMETER_VALUE` (46) subtracts 1 from a1 if the g node of its second bond is a line, else from a2
    ///   (LABEL_64). An internal equal parameter value (`an_internal_equal_parameter_value`, 0x40caa0) first looks
    ///   at its equal parameter (slot 77) in `seen`, the local array of the original: if a g node of `seen` has the
    ///   same identity class (+144), and the class is more than 0, the d node subtracts nothing. Else its equal
    ///   parameter goes into `seen`.
    /// - Each other d node subtracts its rows (`n_constraints`) from a2. The bytes +3676 and +3677 are clear.
    ///
    /// In `x2_comsol_params` (step 130, measured with `gdb`) the COINCIDENT 10, the DISTANCE 44, and the DISTANCE 47
    /// with its variable each subtract 1 from a2.
    ///
    /// # Panics
    ///
    /// For the types 8 (the table `CSWTCH_606`) and 66 (the flag of its dependee).
    fn locate_d_record(&self, d: Id<DNode>, counts: &mut LocateCounts, seen: &mut Vec<Id<GNode>>) -> bool {
        let node = &self.d_nodes[d];
        if node.flags & D_IDENTITY != 0 {
            let g = self.bonds[node.bonds[0]].g_node;
            let kind = self.geometry(g).kind;
            let angular = super::resolve::angular_freedoms(kind);
            let internal = super::resolve::internal_freedoms(kind);
            let freedoms = i32::try_from(self.g_nodes[g].freedoms).unwrap_or(i32::MAX);
            counts.angular -= angular;
            counts.internal -= internal;
            counts.other -= freedoms - (angular + internal);
            return true;
        }
        if self.d_angle(d) {
            counts.angular -= 1;
            return true;
        }
        match node.kind.0 {
            15 | 24 => false,
            46 => {
                if node.equal.is_some() {
                    // `an_internal_equal_parameter_value` (0x40caa0) and slot 77 (`equal_size`): the equal parameter
                    // of an internal d node counts one time for each identity class (+144) that is more than 0.
                    let size = self
                        .equal_size_of_d(d)
                        .expect("an internal equal parameter value has its equal size");
                    let class = self.g_nodes[size].identity_class;
                    if seen.iter().any(|&s| {
                        let c = self.g_nodes[s].identity_class;
                        c > 0 && c == class
                    }) {
                        return true;
                    }
                    seen.push(size);
                }
                // LABEL_64: the geometry of the second bond (d +120, then +64) is a line (type 1): a1, else a2.
                let other = self.bonds[node.bonds[1]].g_node;
                if self.geometry(other).kind == GeometryKind::LINE {
                    counts.angular -= 1;
                } else {
                    counts.other -= 1;
                }
                true
            }
            t @ (8 | 66) => {
                panic!("the d record of the type {t} of locate_subdiagram (0x6873a0) comes with task N.3")
            }
            _ => {
                counts.other -= self.d_rows(d);
                true
            }
        }
    }

    /// `DCM2_local_subdiagram::resolvable()` (0x687b10): the code of the local subdiagram of `g`. O(e·t).
    ///
    /// With the counts of `locate_subdiagram` (0x6873a0): a1 < 0 gives 22 if the first member is a line (type 1), a2 is
    /// 0, and a4 is 1, else 0. Else, with v = a3, or `a3 | (a1 + a2 + a3)` if a2 < 0, the code is 23 if v is not
    /// negative, else 0.
    pub fn local_subdiagram_resolvable(&self, g: Id<GNode>) -> i32 {
        self.local_subdiagram_resolvable_with(g, false)
    }

    /// [`Self::local_subdiagram_resolvable`] of a local subdiagram with the byte +3677 `sing_tan`. With the byte, the
    /// collect is [`Self::collect_ellipse_singular_tangent`], which gives no member. Thus `locate_subdiagram` gives
    /// 0, and the code is 0. O(e·t), or O(b) in the bonds of `g` with the byte.
    ///
    /// # Panics
    ///
    /// For the panics of `locate_subdiagram`.
    fn local_subdiagram_resolvable_with(&self, g: Id<GNode>, sing_tan: bool) -> i32 {
        if sing_tan {
            let collected = self.collect_ellipse_singular_tangent(g);
            debug_assert!(!collected, "the singular tangent collect of the port gives no member");
            return 0;
        }
        self.note_subdiagram();
        let mut s = new_local_subdiagram(g).with_simplex(self.simplex());
        let Some(c) = self.locate_subdiagram(&mut s) else {
            return 0;
        };
        if c.angular < 0 {
            let line = self.geometry(s.g[0].node).kind.0 == 1;
            return if line && c.other == 0 && c.plain == 1 { 22 } else { 0 };
        }
        let v = if c.other < 0 {
            c.internal | (c.angular + c.other + c.internal)
        } else {
            c.internal
        };
        if v < 0 { 0 } else { 23 }
    }

    /// `DCM2_g_node::locally_numerical_resolvable(V)` (0x909090): the code of a local subdiagram of `g`, with V the
    /// count of the bonds with a variable of the resolving util. O(n²) for the walk.
    ///
    /// - V ≠ 0: a local subdiagram with the byte +3675 = (V > 0) and the bytes +3676 and +3677 clear gives the code
    ///   of [`Self::local_subdiagram_resolvable`]. The walk does not read +3675 (refer to `walk`).
    /// - V = 0: the types 0, 1, 2, 7 to 21, and 23 to 26 give 0 (0x9091a0). An ellipse (3) gives the code of
    ///   [`Self::local_subdiagram_resolvable`], with the byte +3677 = `n_constraints(true) > 5`. Measured with `gdb` in
    ///   the generated CAD model of seed 12854: the ellipse with a CONCENTRIC, a COINCIDENT, and a MAJOR_RADIUS gives 23.
    ///   With the byte +3677 the code is 0 (the CAD seeds 13115 and 2382). A spline (5) with the solving mode 0 gives
    ///   the code of [`Self::local_subdiagram_resolvable`] (the CAD seeds 2932 and 13271: 0). The other parametrics
    ///   are [`Self::parametric_numerical_resolvable`]. The default of the switch (the type 22, a t node of the type
    ///   27, and each other type) gives the code of [`Self::local_subdiagram_resolvable`], as V ≠ 0 does.
    ///
    /// Measured with `gdb` in `x2_comsol_params` (step 130): the circle 12 (V = 1) gives 0, because its walk fails at
    /// its fourth bond, and the point 9 (V = 1) gives 23. In `x2_comsol_fillet` (step 1135) each call gives 0: the
    /// linear e nodes of the variables make a2 less than 0.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::local_subdiagram_resolvable`] and [`Self::parametric_numerical_resolvable`].
    #[must_use]
    pub fn locally_numerical_resolvable(&self, g: Id<GNode>, v: i32) -> i32 {
        if v != 0 {
            return self.local_subdiagram_resolvable(g);
        }
        match self.geometry(g).kind.0 {
            0..=2 | 7..=21 | 23..=26 => 0,
            // The byte +3677 is `n_constraints(true) > 5` (slot 199), and +3675 and +3676 are clear.
            3 => self.local_subdiagram_resolvable_with(g, self.n_constraints(g, true) > 5),
            5 if self.spline(g).solving_mode == 0 => self.local_subdiagram_resolvable(g),
            4..=6 => self.parametric_numerical_resolvable(g),
            // The default of the switch (the types 22, 27, and each other type) goes to `LABEL_4`: the local
            // subdiagram with the bytes +3676 and +3677 clear, as for V ≠ 0.
            _ => self.local_subdiagram_resolvable(g),
        }
    }

    /// The cases 4 and 6 of `locally_numerical_resolvable(0)` (0x909090, the decompiled label 7), and the case 5 of a
    /// spline with the solving mode (slot 59 of the node data, +44) not 0. O(b) in the bonds, and the cost of the
    /// walk.
    ///
    /// With n the constraints (`n_constraints(true)`, slot 199) and f the freedoms (+136): the code of
    /// [`Self::local_subdiagram_resolvable`] if f is not less than n, else 0. The bytes +3675 thru +3677 are clear.
    ///
    /// # Panics
    ///
    /// With `use_t_nodes`: `currently_regenerating`, `all_fixed_shapes_resolved`, and `n_unique_dependees` (they can
    /// decrease n, and they set +3676) come with task N.3. Also for the panics of the walk.
    #[must_use]
    pub fn parametric_numerical_resolvable(&self, g: Id<GNode>) -> i32 {
        let rows = self.n_constraints(g, true);
        let freedoms = i32::try_from(self.g_nodes[g].freedoms).unwrap_or(i32::MAX);
        assert!(
            !self.use_t_nodes(self.partition_of(g)),
            "the t node path of locally_numerical_resolvable (0x909090) of the type {} comes with task N.3",
            self.geometry(g).kind.0
        );
        if freedoms >= rows {
            self.local_subdiagram_resolvable(g)
        } else {
            0
        }
    }

    /// The codes 22 and 23 of `DCM2_g_node::determine_resolve_level` (0x908a00, notes section 104.1) with
    /// `DCM2_local_subdiagram::mark_resolved(&s, code == 22)` (0x683c90). The result is the level. O(e·t) and the
    /// cost of the rank test.
    ///
    /// `mark_resolved` writes the byte +3673, builds the parameters of a single subdiagram, and calls
    /// `DCM2_subdiagram::resolvable(&s, params, true)`. The port does the collect of slot 96 itself, then calls
    /// [`Self::subdiagram_resolvable`] with `collect` false: the original clears the result of `process_members`
    /// (+357) after the collect. A result other than 1 is the level. The pruner gives `false` in the port.
    ///
    /// This is [`Self::local_subdiagram_level_want`] with `want` set, for the callers of the old form.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::local_subdiagram_level_want`].
    pub fn local_subdiagram_level(&mut self, g: Id<GNode>, code: i32) -> i32 {
        self.local_subdiagram_level_want(g, code, true)
    }

    /// The codes 22 and 23 of `DCM2_g_node::determine_resolve_level(alt, stack, want, prune)` (0x908a00) with the
    /// argument `want` (a3). The result is the level. O(e·t) and the cost of the rank test.
    ///
    /// 1. `DCM2_local_subdiagram::mark_resolved` (refer to [`Self::local_subdiagram_level`]) gives the level and the
    ///    estimate.
    /// 2. With the level 1 (0x908cf4): the s index data of the node (+256) gets the estimate as its value, and
    ///    `set_case_from_value` (0x96e3d0) runs two times on it. +488 gets the mask 0x20000000. With `want`, the
    ///    level becomes 2, or with `use_t_nodes` 1 + `a_support_resolvable` (0x908e32). Measured with `gdb` in
    ///    the feat session 62 (the ellipse app#2 with the fixed points app#1 and app#5): `a_support_resolvable` gives
    ///    1 in the three `DCM_re_evaluate` calls and 0 in the first `DCM_evaluate`. There the level is 1, and the
    ///    resolved list after the evaluate holds 1, 5, 2.
    /// 3. The other levels with `prune` can run the equal parallel pruner, which gives `false` in the port.
    ///
    /// Measured with `gdb` in `x2_comsol_params` (step 130): the point 9 gives the level 1 with the estimate
    /// 0x3fd8722191a02d5f (n = m = s = 3), and the final level 2.
    ///
    /// # Panics
    ///
    /// For an ellipse with more than five constraints, and for the panics of [`Self::local_mark_resolved`].
    pub fn local_subdiagram_level_want(&mut self, g: Id<GNode>, code: i32, want: bool) -> i32 {
        assert!(
            self.geometry(g).kind.0 != 3 || self.n_constraints(g, true) <= 5,
            "the byte +3677 of the local subdiagram of determine_resolve_level (0x908a00) of an ellipse with more than \
             five constraints comes with task N.3"
        );
        self.note_subdiagram();
        let mut s = new_local_subdiagram(g).with_simplex(self.simplex());
        let mut estimate = 0.0;
        let level = self.local_mark_resolved(&mut s, &mut estimate, code == 22);
        if level != 1 {
            return level;
        }
        let node = &mut self.g_nodes[g];
        let mut index = crate::resolve::s_index::SIndex {
            value: estimate,
            case: node.s_index_case,
        };
        index.set_case_from_value();
        index.set_case_from_value();
        (node.s_index, node.s_index_case) = (index.value, index.case);
        node.flags |= super::resolve::S_INDEX_SET;
        if !want {
            return 1;
        }
        // With `use_t_nodes`, the level is 1 + `a_support_resolvable` (0x908d3a).
        if self.use_t_nodes(self.partition_of(g)) {
            return 1 + i32::from(self.a_support_resolvable(&s));
        }
        2
    }

    /// `DCM2_local_subdiagram::a_support_resolvable()` (0x6843d0): `true` if a node next to the local subdiagram `s`
    /// can be resolved first. "Resolvable" is slot 165 (`resolvable(null, null, true, null)`, [`Self::resolvable`])
    /// of the graph node with a code that is not 0. O(n + f + b + t) and the cost of the resolvable tests.
    ///
    /// 1. Each fixed record (+80) whose graph node is not unmovable (slot 94).
    /// 2. Each member (+48) whose graph node has an identity class (+144) that is not positive or that differs from
    ///    the identity class of the seed (+40).
    /// 3. Each fixed record whose graph node is a value g node (slot 281, `value_g_node`): each of its active bonds
    ///    (the count +16 of the list +168, from the head) whose other node (the owner of the pair bond +64) is not in
    ///    the subdiagram (`contains(g, true, true)`, 0xaafea0). A star d node (slot 324, `rigid_star_d_node`) gives
    ///    its other two nodes (`other_two_nodes`, 0x9cbf10) in their order. Another d node gives the graph node of the
    ///    pair bond.
    /// 4. Each e record (slot 69 of the v node, `actual_e_node`): each term of its cf stack (+240, the array +1032)
    ///    from the index 0 whose g node has an identity class as in step 2.
    ///
    /// The first resolvable node gives `true`. Else the result is `false`.
    fn a_support_resolvable(&mut self, s: &Subdiagram) -> bool {
        let seed_class = self.g_nodes[s.seed].identity_class;
        let other_class = |this: &Self, g: Id<GNode>| {
            let class = this.g_nodes[g].identity_class;
            class <= 0 || class != seed_class
        };
        let fixed: Vec<Id<GNode>> = s.fixed.iter().map(|r| r.node).collect();
        for &f in &fixed {
            let g = self.graph_node(f);
            if !self.unmovable(g) && self.resolvable(g, true, false).0 != 0 {
                return true;
            }
        }
        let members: Vec<Id<GNode>> = s.g.iter().map(|r| r.node).collect();
        for m in members {
            let g = self.graph_node(m);
            if other_class(self, g) && self.resolvable(g, true, false).0 != 0 {
                return true;
            }
        }
        for &f in &fixed {
            let g = self.graph_node(f);
            if self.g_nodes[g].value_node.is_none() {
                continue;
            }
            for h in self.active_bonds(g) {
                let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
                let other = self.bonds[pair].g_node;
                if self.contains_member(s, other) || s.fixed.iter().any(|r| r.node == other) {
                    continue;
                }
                let d = self.bonds[h].d_node;
                let candidates = if self.star_of_d(d).is_some() {
                    let (a, b) = self.star_other_two_nodes(d);
                    vec![self.graph_node(a), self.graph_node(b)]
                } else {
                    vec![self.graph_node(other)]
                };
                for c in candidates {
                    if self.resolvable(c, true, false).0 != 0 {
                        return true;
                    }
                }
            }
        }
        for &e in &s.equations {
            let terms: Vec<Id<GNode>> = self.e_nodes[e].terms.iter().map(|t| t.variable).collect();
            for v in terms {
                if !other_class(self, v) {
                    continue;
                }
                let g = self.graph_node(v);
                if self.resolvable(g, true, false).0 != 0 {
                    return true;
                }
            }
        }
        false
    }

    /// `DCM2_local_subdiagram::mark_resolved(&estimate, position_only)` (0x683c90) of the local subdiagram `s`. The
    /// result is the state of `DCM2_subdiagram::resolvable` (0xaca400). O(n²) for the walk, and the cost of the rank
    /// test.
    ///
    /// 1. The byte +3673 gets `position_only`. With it, `init_members` (0x683f10) calls `make_position_only`
    ///    (0x683d90): only the first angle v record stays.
    /// 2. `DCM2_subdiagram::resolvable(&estimate, build_for_single_subdiagram(), true)`. The collect of slot 96
    ///    (`collect_members`, 0x686440, with `init_members`) and `process_members` come first in the port, then
    ///    [`Self::subdiagram_resolvable`] with `collect` false: `resolvable` clears the result of `process_members`
    ///    (+357) after the collect. A walk that fails gives no member.
    /// 3. With the result 1, each member that is an offset node (slot 12 of its node data) calls
    ///    `regenerating_offset_to_endpoint` (0x683af0), and a result `true` writes
    ///    0.0 to `estimate`.
    ///
    /// The trial path of `resolvable` asks `abort_dcm` two times. Measured with `gdb` in `x2_comsol_model1` (step
    /// 762, the call of `calculate_s_index` at 0x910b51): the kind 0, n = m = s = 3, 2 members, 4 v records, 3 fixed
    /// neighbours, the result 1, and the estimate 0x3fc822161b75eddd.
    ///
    /// # Panics
    ///
    /// For `position_only` with e records (task N.3), and for the panics of the collect and of the rank test.
    pub fn local_mark_resolved(&mut self, s: &mut Subdiagram, estimate: &mut f64, position_only: bool) -> i32 {
        self.collect_local_members(s);
        if position_only {
            self.make_position_only(s);
        }
        self.local_mark_resolved_collected(s, estimate)
    }

    /// `DCM2_local_subdiagram::make_position_only()` (0x683d90), at the end of `init_members` (0x683f10) with the
    /// byte +3673: the v records lose each angle record (slot 105 of the v node, `an_angle`) after the first one, and
    /// keep their sequence. `initialise_v_array` then makes the array again with the remaining records. O(v) in the
    /// v records.
    ///
    /// # Panics
    ///
    /// For a subdiagram with e records: the port keeps them apart from the v records, and slot 105 of an e node is
    /// not read (task N.3).
    fn make_position_only(&self, s: &mut Subdiagram) {
        assert!(
            s.equations.is_empty(),
            "make_position_only (0x683d90) of a local subdiagram with e records comes with task N.3"
        );
        let mut first = true;
        s.v.retain(|v| {
            let angle = match v.node {
                VNode::D(d) => self.d_an_angle(d),
                VNode::R(r) => self.r_an_angle(r),
            };
            let keep = !angle || first;
            first &= !angle;
            keep
        });
    }

    /// The local subdiagram of `g` with the query `query` (the constructor 0x683a60), then its
    /// `mark_resolved(&estimate, false)` (0x683c90). The result is the state of `DCM2_subdiagram::resolvable`
    /// (0xaca400). O(n²) for the collect, and the cost of the rank test.
    ///
    /// The constructor writes the query at +3688, 0 to the bytes +3672 thru +3678, the set bond type 5 to +3680, and
    /// 0 to +4752. The collect of slot 96 is [`Self::collect_local_query_data`], which does not read the set bond
    /// type. The steps after the collect are the steps of [`Self::local_mark_resolved`].
    ///
    /// Measured with `gdb` in the generated CAD models (step 6 of `calculate_ladder_resolved_set_s_index`, 0x920760,
    /// with `ladder_bond_centre_defining`): seed 17370 gives 6 members, the result 1, and the estimate
    /// 0x3fb2da70de70e616. Seed 17122 gives no member and the result 0.
    ///
    /// # Panics
    ///
    /// For the panics of the collect and of the rank test.
    pub fn local_mark_resolved_with_query(&mut self, g: Id<GNode>, query: LocalQuery<F>, estimate: &mut f64) -> i32 {
        self.note_subdiagram();
        let mut s = new_local_subdiagram(g).with_simplex(self.simplex());
        if let Some(data) = self.collect_local_query_data(g, query) {
            init_local_members(&mut s, &data);
        }
        self.local_mark_resolved_collected(&mut s, estimate)
    }

    /// The local subdiagram of `g` with the local data `data` (the constructor 0x684190), then its
    /// `mark_resolved(estimate, false)` (0x683c90). The result is the state of `DCM2_subdiagram::resolvable`. O(n²)
    /// and the cost of the rank test.
    ///
    /// The constructor writes the set bond type 5 to +3680, copies the arrays from the data (`init_members`, which sets
    /// the byte +3672), and calls `estimate_size`. With the byte +3672, `collect_members` (slot 96) of `mark_resolved`
    /// does not walk again. `estimate` is `None` for a null pointer.
    ///
    /// # Panics
    ///
    /// For the panics of the rank test.
    pub(crate) fn local_mark_resolved_with_data(
        &mut self,
        g: Id<GNode>,
        data: &LocalData,
        estimate: Option<&mut f64>,
    ) -> i32 {
        self.note_subdiagram();
        let mut s = new_local_subdiagram(g).with_simplex(self.simplex());
        s.local_kind = Some(5);
        init_local_members(&mut s, data);
        self.estimate_size(&mut s);
        let _ = self.process_members(&mut s);
        let mut params = SubResolvabilityParameters(SINGLE_SUBDIAGRAM);
        self.subdiagram_resolvable(&mut s, &mut params, false, estimate)
    }

    /// The steps of `mark_resolved` (0x683c90) after the collect of slot 96: `process_members` (0xaa7a30), and
    /// [`Self::subdiagram_resolvable`] with the parameters of a single subdiagram and `collect` false. O(n²) and the
    /// cost of the rank test.
    fn local_mark_resolved_collected(&mut self, s: &mut Subdiagram, estimate: &mut f64) -> i32 {
        let _ = self.process_members(s);
        let mut params = SubResolvabilityParameters(SINGLE_SUBDIAGRAM);
        let result = self.subdiagram_resolvable(s, &mut params, false, Some(estimate));
        if result == 1 && s.g.iter().any(|r| self.regenerating_offset_to_endpoint(s, r.node)) {
            *estimate = 0.0;
        }
        result
    }

    /// `DCM2_subdiagram::regenerating_offset_to_endpoint(g)` (0x683af0) of the member `g`, the step 3 of
    /// `DCM2_local_subdiagram::mark_resolved` (0x683c90) for a member that is an offset node (slot 12 of the node
    /// data). O(m) in the members.
    ///
    /// The root curve of `g` (slot 127, the base of its offset tree) must be a member or have its set as a member
    /// (`contains(root, false, true)`), and must be regenerating now ([`Self::currently_regenerating`]). Else the
    /// result is `false`.
    ///
    /// # Panics
    ///
    /// For a regenerating root: the tests of the single bond of `g`, its partner as a fixed neighbour, and the
    /// parameter of the help point at an end of the limits of the root (`safe_parameter_values_equal`) come with task
    /// C.1ow.
    fn regenerating_offset_to_endpoint(&self, s: &Subdiagram, g: Id<GNode>) -> bool {
        if self.g_nodes[g].offset_parent.is_none() {
            return false;
        }
        let root = self.offset_root(g);
        let member =
            s.g.iter()
                .any(|r| r.node == root || self.my_set(root).is_some_and(|set| set == r.node));
        if !member || !self.currently_regenerating(root) {
            return false;
        }
        panic!(
            "the help point at an end of the limits in regenerating_offset_to_endpoint (0x683af0) comes with task C.1ow"
        )
    }

    /// `DCM2_g_node::locally_numerical_resolve(R, U)` (0x903b00): the resolve of the code 23 of
    /// `DCM2_g_node::resolve` (0x90f230). The result is `true`. O(n²) for the walk, and O(n + m) for the resolve.
    ///
    /// 1. A new local subdiagram of `g` (0x683910). With `currently_regenerating` and `use_t_nodes`, the word +3675
    ///    gets 256 if `all_fixed_shapes_resolved`: a named stop. An ellipse with more than five constraints
    ///    (`n_constraints(true)`, slot 199) sets +3677, which `collect_members` (0x686440) and `locate_subdiagram`
    ///    (0x6873a0) read (`DCM2_collect_ellipse_sing_tan_subdiagram`).
    /// 2. `collect_members(null)` (slot 96) and `process_members(null)`.
    /// 3. A `DCM2_numerical_g_node(subdiagram, R)` (0x360200) at the head of R
    ///    ([`Self::new_numerical_g_node_without_sequence`]).
    /// 4. `DCM2_subdiagram::resolve(R, U)` (0x75ea10, [`Self::subdiagram_resolve`]). The resolve of an internal equal
    ///    dimension (`numerical_equal_d_resolved`) takes plan counters.
    /// 5. The plan counter of the system (+2524) goes into +320 of the numerical node, and the counter increases by 1
    ///    ([`Self::take_plan_sequence`]).
    ///
    /// # Panics
    ///
    /// For an ellipse with more than five constraints (+3677), for a regenerating node with t nodes, and for the
    /// panics of the steps.
    pub fn locally_numerical_resolve(
        &mut self,
        p: Id<super::Partition>,
        g: Id<GNode>,
        unknown: Id<crate::model::list::NodeList<GNode>>,
    ) -> bool {
        assert!(
            self.geometry(g).kind.0 != 3 || self.n_constraints(g, true) <= 5,
            "the ellipse with more than five constraints (+3677, DCM2_collect_ellipse_sing_tan_subdiagram) of \
             locally_numerical_resolve (0x903b00) comes with task N.3"
        );
        assert!(
            !(self.use_t_nodes(p) && self.currently_regenerating(g)),
            "all_fixed_shapes_resolved and the word +3675 of locally_numerical_resolve (0x903b00) with t nodes come \
             with task {}",
            super::value_nodes::TASK
        );
        self.note_subdiagram();
        let mut s = new_local_subdiagram(g).with_simplex(self.simplex());
        self.collect_local_members(&mut s);
        let _ = self.process_members(&mut s);
        let node = self.new_numerical_g_node_without_sequence(p, s);
        let resolved = self.partitions[p].resolved;
        self.subdiagram_resolve(p, node, resolved, unknown);
        self.take_plan_sequence(p, node);
        true
    }

    /// The e node part of the row loop of `process_for_resolve` (0xac7e40, the decompiled lines 393 to 432): each e
    /// record of the v array before the d or r record `slot` (or at the end, for `slot` = the count of [`Subdiagram::v`])
    /// gets one row with the next row number. `next` is the index of the next e record of [`Subdiagram::equations`].
    /// O(e).
    ///
    /// The record of an e node is `required` (one new row with the status 3). `DCM2_subdiagram::list` (0xaaa6c0,
    /// [`Self::subdiagram_list`]) gives the list of the row: the row list +304, the list +320 for a term of a simple
    /// inequality variable ([`Subdiagram::variable_rows`]), or in the diagnostic mode no list and no row. A linear
    /// equation (slot 1232) gets
    /// a `DCM2_equation_row` (0x6da500), a conic rho equation (slot 1256) a `DCM2_nl_equation_row` with the vtable
    /// 0xdf27a0, and a non-linear equation a `DCM2_nl_equation_row` (0x6da560). Each row has one active row
    /// (`n_active_rows`).
    ///
    /// An inequality (slot 160, `inequality`) gets no row in the list +304: `process_for_resolve` makes no row for it,
    /// and `process_for_compute` (0xac8e20) puts its row into the inequality list +328 ([`Self::make_inequality_row`]).
    /// Its row number in the list +304 is −1, and its position is [`NO_EQUATION_ROW`].
    ///
    /// # Panics
    ///
    /// For a rigid linear equation: task B.2 (rigid equations).
    pub(crate) fn make_equation_rows(&self, s: &mut Subdiagram, next: &mut usize, slot: usize, compute: bool) {
        if *next == 0 {
            s.nl_rows.clear();
            s.equation_row_after.clear();
            s.equation_order.clear();
        }
        while let Some(&at) = s.equation_slots.get(*next) {
            if at > slot {
                break;
            }
            let e = s.equations[*next];
            if self.e_nodes[e].class.inequality() {
                if compute {
                    self.make_inequality_row(s, *next);
                }
                s.nl_rows.push(-1);
                s.equation_order.push(s.equation_row_after.len());
                s.equation_row_after.push(NO_EQUATION_ROW);
                *next += 1;
                continue;
            }
            let list = self.subdiagram_list(s, ListOwner::Equation(e));
            s.equation_order.push(s.equation_row_after.len());
            let Some(list) = list else {
                // No list (the diagnostic mode): `process_for_resolve` makes no row (decompiled line 396).
                s.nl_rows.push(-1);
                s.equation_row_after.push(NO_EQUATION_ROW);
                *next += 1;
                continue;
            };
            let kind = self.e_nodes[e].equation.kind;
            assert!(
                matches!(kind, EType::LINEAR | EType::NON_LINEAR),
                "the row of a rigid linear e record in process_for_resolve (0xac7e40) comes with task B.2 (rigid \
                 equations)"
            );
            if list == RowList::Variable {
                // The row goes to the list +320 with the number m. `process_for_compute` (0xac8e20, decompiled line
                // 504) does not add it to m, and `process_for_resolve` (line 492) adds it.
                s.nl_rows.push(-1);
                s.equation_row_after.push(NO_EQUATION_ROW);
                s.variable_rows.push(VariableRow::Equation {
                    record: *next,
                    number: s.m,
                });
                if !compute {
                    s.m += 1;
                }
                *next += 1;
                continue;
            }
            s.nl_rows.push(s.m);
            s.equation_row_after.push(s.rows.len());
            s.m += 1;
            *next += 1;
        }
    }

    /// `DCM2_nl_equation_row::write_derivative(J, limits)` (0x70a700) of the non-linear equation `e` with the row
    /// number `row`: one entry (row, column, factor, d) for each term that gives a derivative. O(t·n) in the terms and
    /// the records, and the callbacks of the derivatives.
    ///
    /// For each cf node of the stack (+240), from the index 0: a g node with active dependees
    /// ([`Self::active_dependees`]) or with no record (+296) gives nothing. Then the first case that applies:
    ///
    /// 1. A `DCM2_crcf_node` (cf slot 40): the port has no such cf node.
    /// 2. A variable g node (slot 310, `variable_g`) with the component 0 free: the column of the component 0 and the
    ///    factor `1.0 / L`, with the angle scale L (+40) of the numeric geometry. The derivative is
    ///    `DCM2_cf_node::derivative_value` (slot 30, [`Self::cf_derivative_value`]): the callback
    ///    `equation_derivative_value`.
    /// 3. A `DCM2_gcf_node` (cf slot 37) with its component c (+80) in the record and free: the column of c and the
    ///    factor 1.0 (`1.0 / L` for the angle component, which is not in the slice). A conic rho equation (slot
    ///    1256) multiplies the factor by +424. The derivative is the finite difference of
    ///    [`Self::gcf_derivative_value`].
    /// 4. A `DCM2_t_cf_node`: the port has no such cf node.
    ///
    /// A derivative that does not fail gives `J[row][column] = factor·d + J`. The p node terms (+256) are not in the
    /// port.
    ///
    /// # Panics
    ///
    /// For the angle component of a g node term (task N.3).
    pub(crate) fn nl_row_derivatives(
        &mut self,
        s: &Subdiagram,
        e: Id<ENode>,
        row: usize,
        entries: &mut Vec<(usize, usize, f64, f64)>,
    ) {
        for t in 0..self.e_nodes[e].terms.len() {
            let term = self.e_nodes[e].terms[t];
            if self.active_dependees(term.variable) {
                continue;
            }
            let Some(r) = s.g.iter().chain(&s.fixed).find(|r| r.node == term.variable) else {
                continue;
            };
            let Some(c) = term.component else {
                if !self.is_variable_g(term.variable) || crate::numeric::scaling::fixed_type(r, 0) != 0 {
                    continue;
                }
                let column = r.columns.first().and_then(|&c| usize::try_from(c).ok());
                let column = column.expect("a free component has a column");
                let factor = 1.0 / r.angle_scale;
                if let Some(d) = self.cf_derivative_value(e, term.variable) {
                    entries.push((row, column, factor, d));
                }
                continue;
            };
            if r.columns.len() <= c || r.fixed[c] != 0 {
                continue;
            }
            let column = usize::try_from(r.columns[c]).expect("a free component has a column");
            let angle = self.subdiagram_angle_component(s, r.node);
            assert!(
                usize::try_from(angle).ok() != Some(c),
                "the angle component of DCM2_nl_equation_row::write_derivative (0x70a700) comes with task N.3"
            );
            if let Some(d) = self.gcf_derivative_value(e, term.variable, c) {
                entries.push((row, column, 1.0, d));
            }
        }
    }

    /// `DCM2_equation_row::write_derivative(J, limits)` (0x70a540) of the linear equation `e` with the row number
    /// `row`: one entry (row, column, factor, c) for each term with a free component 0. O(t·n) in the terms and the
    /// records.
    ///
    /// For each cf node of the stack (+240) of the e node, from the head (the passive terms too): the variable g node
    /// (cf +8, then +24) with a record (+296) and the component 0 free (`fixed_type(0)` is 0) gives the column of the
    /// component 0. The factor is `(1.0 / L) / R` with the angle scale L (+40) and the rho scale R (+72) of the
    /// numeric geometry (+136), which are 1.0 for a variable that is not an angle or a rho variable (the constructor
    /// 0x74f4d0 writes the pair (1.0, 1.0) of 0xb89870, and `init_numeric_g`, 0xab7f00, changes them only for these
    /// two). The factor of an angle equation (slot 153) is also multiplied by the angle scale +400, and of a rho
    /// equation by +424. The g node is not a t node (slot 279), thus the factor is not divided by +48. c is
    /// `DCM2_cf_node::coefficient_value` (the cached coefficient +16, because the manager globals byte +146 is 0).
    /// `J[row][column]` becomes `factor·c + J`. A term of an angle freedom (cf slot 41, a public variable of the
    /// kind 1) also writes the step limit of its column: `limits[column] = (π·L)·0.125`. No g node of the port is a
    /// rho variable, thus R is 1.0 and the rho equation (`rho_equation`, 0x45a030) is `false`.
    pub(crate) fn linear_row_derivatives(
        &self,
        s: &Subdiagram,
        e: Id<super::e_node::ENode>,
        row: usize,
        entries: &mut Vec<(usize, usize, f64, f64)>,
        limits: &mut [f64],
    ) {
        let angle = self.angle_equation(e);
        for term in &self.e_nodes[e].terms {
            let Some(r) = s.g.iter().chain(&s.fixed).find(|r| r.node == term.variable) else {
                continue;
            };
            if crate::numeric::scaling::fixed_type(r, 0) != 0 {
                continue;
            }
            let column = usize::try_from(r.columns[0]).expect("a free component has a column");
            let mut factor = 1.0 / r.angle_scale;
            if angle {
                factor *= s.scales.angle_scale();
            }
            let factor = factor / 1.0;
            entries.push((row, column, factor, term.value));
            let angle_freedom = self.is_public_variable(term.variable) && self.public_variable(term.variable).kind == 1;
            if angle_freedom && let Some(limit) = limits.get_mut(column) {
                *limit = std::f64::consts::PI * r.angle_scale * 0.125;
            }
        }
    }

    /// Slot 280 (`write_derivative`) of the equation row of the e record `index` of [`Subdiagram::equations`], if
    /// the row has an active row number: `J = factor·d + J` for each entry. O(t·n) in the terms and the records.
    ///
    /// A linear row gets [`Self::linear_row_derivatives`] (`DCM2_equation_row::write_derivative`, 0x70a540). A
    /// non-linear row gets [`Self::nl_row_derivatives`] (`DCM2_nl_equation_row::write_derivative`, 0x70a700) with its
    /// callbacks and its finite differences, at its position in the row list: the rows after it read the geometry
    /// after the steps of the finite differences.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::linear_row_derivatives`] and [`Self::nl_row_derivatives`].
    pub(crate) fn write_equation_derivative(
        &mut self,
        s: &Subdiagram,
        index: usize,
        j: &mut Matrix,
        limits: &mut [f64],
    ) {
        let Ok(row) = usize::try_from(s.nl_rows[index]) else {
            return;
        };
        let e = s.equations[index];
        let mut entries = Vec::new();
        if self.e_nodes[e].equation.kind == EType::LINEAR {
            self.linear_row_derivatives(s, e, row, &mut entries, limits);
        } else {
            self.nl_row_derivatives(s, e, row, &mut entries);
        }
        for (row, column, factor, d) in entries {
            let x = j.get_mut(row, column).expect("the row and the column are in J");
            // The original adds `factor·d + J`. An addition of two values gives the same bits in the two orders.
            *x += factor * d;
        }
    }

    /// `DCM2_gcf_node::variable_value()` (slot 32, 0x2d4270): the component `c` of the geometry `g` in the present
    /// view. O(1).
    ///
    /// The original switches on the geometry type (+24) with the cases 0 to 6 (`cmp 6` and `ja` at 0x2d428c). The
    /// point (case 0) gives x for 0 and y for 1 (slot 169, `value(true)`). The circle (case 2) gives x, y, and its
    /// radius for 2 (slot 54, `circle_radius(true)`). Each type more than 6, thus also the fixed-radius circle (12),
    /// goes to the default case (0x201881), which gives 0.0 for each component.
    ///
    /// Measured with `gdb` in all the scenarios: only the type 2 reaches the function, with the components 0, 1, and
    /// 2 (`e2_equation_g_node`, `x1_walks_equations`, and `x1_satisfied_equations`).
    ///
    /// # Panics
    ///
    /// For the default case of a fixed-radius circle, which no scenario reaches, and for the other types and
    /// components (a line, an ellipse, the types 4 to 6, and the components that give 0.0), which come with task N.3.
    #[must_use]
    pub fn gcf_variable_value(&self, g: Id<GNode>, c: usize) -> f64 {
        let kind = self.geometry(g).kind;
        assert!(
            kind != GeometryKind::FIXED_RADIUS_CIRCLE,
            "DCM2_gcf_node::variable_value (0x2d4270) of a FIXED_RADIUS_CIRCLE goes to the default case (0x201881), \
             which gives 0.0. No scenario reaches it: task N.3"
        );
        let value = self.numeric_geometry(&NumericG::new(g)).value;
        match (kind, value, c) {
            (GeometryKind::POINT, GeometryValue::Point { position: p }, 0)
            | (GeometryKind::CIRCLE, GeometryValue::Circle { centre: p, .. }, 0) => p.x,
            (GeometryKind::POINT, GeometryValue::Point { position: p }, 1)
            | (GeometryKind::CIRCLE, GeometryValue::Circle { centre: p, .. }, 1) => p.y,
            (GeometryKind::CIRCLE, _, 2) => self.circle_radius(g, true),
            _ => panic!(
                "DCM2_gcf_node::variable_value (0x2d4270) of the geometry type {} and the component {c} comes with \
                 task N.3",
                kind.0
            ),
        }
    }

    /// `DCM2_gcf_node::step_in_variable(a)` (slot 33, 0x2d3fc0): `maxsd(s, x·s)` with s = √a and x the value of the
    /// component. A negative a calls the `sqrt` of the maths library. O(1).
    #[must_use]
    pub fn gcf_step_in_variable(&self, g: Id<GNode>, c: usize, a: f64) -> f64 {
        // `sqrtsd`, or the `sqrt` of the library for a < 0: the two give the same bits.
        let s = maths::sqrt(a);
        let product = self.gcf_variable_value(g, c) * s;
        // `maxsd xmm1, xmm0`: the second operand for a NaN or for two equal values.
        if s > product { s } else { product }
    }

    /// `DCM2_gcf_node::take_step_in_variable(h)` (slot 34, 0x2d4730). The result is `false` if the new radius of a
    /// circle is less than the linear resolution. O(1).
    ///
    /// The step is `DCM2_gm_canonical_modify` with the increment h on the component c and 0.0 on the other
    /// components. For the radius of a circle, the result is `L <= r + h` (L at manager globals +88).
    ///
    /// # Panics
    ///
    /// For a geometry that is not a point or a circle, which comes with task N.3.
    pub fn gcf_take_step(&mut self, g: Id<GNode>, c: usize, h: f64) -> bool {
        let kind = self.geometry(g).kind.0;
        assert!(
            matches!(kind, 0 | 2),
            "DCM2_gcf_node::take_step_in_variable (0x2d4730) of the type {kind} comes with task N.3"
        );
        let ok = if kind == 2 && c == 2 {
            // `comisd L, r + h` with `setbe` (0x2d487d): a NaN gives `true`.
            crate::branch::jbe(self.globals.resolutions.linear, self.circle_radius(g, true) + h)
        } else {
            true
        };
        let mut increments = [0.0; COMPONENTS];
        increments[c] = h;
        self.canonical_modify(&NumericG::new(g), &increments);
        ok
    }

    /// `DCM2_cf_node::derivative_value(&d)` (slot 30, 0x2d4eb0) of the g node term with the component `c` of the
    /// geometry `g` in the non-linear e node `e`: the finite difference of the residual. The result is the
    /// derivative, or `None` if the original gives 0. O(1) and four residual callbacks or less.
    ///
    /// With x0 the value of the component and h = `step_in_variable(10ε)` (manager globals +104):
    ///
    /// 1. Step +h. If the step and the residual r₊ succeed, the next step is −2h. Else a value change of more than
    ///    0.1·h gives −2h, and no change gives −h.
    /// 2. The second step, the residual r₋, and the step +h back. With r₊: d = 0.0 if `jb(|r₊ − r₋|, L)`, else
    ///    (r₊ − r₋)/(h + h). Without r₊: one more residual r gives (r − r₋)/h.
    /// 3. A failed second step or residual: a step back (+h, or −h·[the value changed]) and one more residual r give
    ///    (r₊ − r)/h if r₊ is known.
    pub fn gcf_derivative_value(&mut self, e: Id<ENode>, g: Id<GNode>, c: usize) -> Option<f64> {
        let x0 = self.gcf_variable_value(g, c);
        let h = self.gcf_step_in_variable(g, c, self.globals.resolutions.relative);
        let mut r_plus = 0.0;
        let mut plus_ok = false;
        let x1;
        let moved;
        let factor;
        let first = self.gcf_take_step(g, c, h);
        if first {
            let (ok, r) = self.e_residual(e);
            r_plus = r;
            plus_ok = ok;
        }
        if plus_ok {
            x1 = self.gcf_variable_value(g, c);
            moved = true;
            factor = -2.0;
        } else {
            x1 = self.gcf_variable_value(g, c);
            moved = (x1 - x0).abs() > h * STEP_TEST;
            factor = if moved { -2.0 } else { -1.0 };
        }
        if self.gcf_take_step(g, c, factor * h) {
            let (ok, r_minus) = self.e_residual(e);
            if ok {
                let _ = self.gcf_variable_value(g, c);
                let _ = self.gcf_take_step(g, c, h);
                if !plus_ok {
                    let (ok, r) = self.e_residual(e);
                    return ok.then(|| (r - r_minus) / h);
                }
                let difference = r_plus - r_minus;
                if crate::branch::jb(difference.abs(), self.globals.resolutions.linear) {
                    return Some(0.0);
                }
                return Some(difference / (h + h));
            }
        }
        let x2 = self.gcf_variable_value(g, c);
        let back = if (x2 - x1).abs() > h * STEP_TEST {
            h
        } else {
            // `neg r15d` and `cvtsi2sd`: no change gives +0.0, not −0.0.
            f64::from(-i32::from(moved)) * h
        };
        let _ = self.gcf_take_step(g, c, back);
        let (ok, r) = self.e_residual(e);
        (plus_ok && ok).then(|| (r_plus - r) / h)
    }

    /// The cf node of the term `t` of the non-linear equation `e` in the subdiagram `s`, with its column and its
    /// factor, as `DCM2_nl_equation_row::write_2nd_derivatives` (0x703a90) selects them. `None` for a term that gives
    /// no second derivative. O(n) in the records.
    ///
    /// A variable with active dependees, or with no member record (`DCM2_subdiagram::index`, 0xab0500, the record
    /// +64, must be more than 0), gives `None`. A variable g node (slot 310) gives the column of its component 0 and
    /// the factor `1.0 / L` (the angle scale +40 of its numeric geometry), if the component 0 is free. A g node term
    /// gives the column of its component c (+80) and the factor 1.0, if the component c is free.
    ///
    /// # Panics
    ///
    /// For the angle component of a g node term (the factor `1.0 / L`, task N.3).
    fn nl_second_term(&self, s: &Subdiagram, e: Id<ENode>, t: usize) -> Option<(CfTerm, usize, f64)> {
        let (term, column, factor) = self.nl_term_column(s, e, t)?;
        if let CfTerm::Geometry(g, c) = term {
            assert!(
                usize::try_from(self.subdiagram_angle_component(s, g)).ok() != Some(c),
                "the angle component of DCM2_nl_equation_row::write_2nd_derivatives (0x703a90) comes with task N.3"
            );
        }
        Some((term, column, factor))
    }

    /// The cf node of the term `t` of the non-linear equation `e` in the subdiagram `s` and its column, with the
    /// factor `1.0 / L` of a variable g node (1.0 for a g node term), as `DCM2_nl_equation_row::write_2nd_derivatives`
    /// (0x703a90) and `non_zero_2nd_derivative_entries` (0x704040) select them. Refer to [`Self::nl_second_term`].
    /// O(n) in the records.
    fn nl_term_column(&self, s: &Subdiagram, e: Id<ENode>, t: usize) -> Option<(CfTerm, usize, f64)> {
        let term = self.e_nodes[e].terms[t];
        let g = term.variable;
        if self.active_dependees(g) {
            return None;
        }
        let r = s.g.iter().find(|r| r.node == g && r.index > 0)?;
        let Some(c) = term.component else {
            if !self.is_variable_g(g) || crate::numeric::scaling::fixed_type(r, 0) != 0 {
                return None;
            }
            let column = usize::try_from(r.columns[0]).expect("a free component has a column");
            return Some((CfTerm::Variable(g), column, 1.0 / r.angle_scale));
        };
        if r.columns.len() <= c || r.fixed[c] != 0 {
            return None;
        }
        let column = usize::try_from(r.columns[c]).expect("a free component has a column");
        Some((CfTerm::Geometry(g, c), column, 1.0))
    }

    /// `DCM2_nl_equation_row::non_zero_2nd_derivative_entries(v)` (slot 296, 0x704040) of the non-linear equation
    /// `e`: the column of each term of [`Self::nl_term_column`], in the order of the columns. The p node terms (+256)
    /// are not in the port. O(t·n) in the terms and the records.
    pub(crate) fn nl_non_zero_2nd_derivative_entries(&self, s: &Subdiagram, e: Id<ENode>, n: usize) -> Vec<usize> {
        let mut marks = vec![false; n];
        for t in 0..self.e_nodes[e].terms.len() {
            if let Some((_, column, _)) = self.nl_term_column(s, e, t) {
                marks[column] = true;
            }
        }
        (0..n).filter(|&i| marks[i]).collect()
    }

    /// `DCM2_nl_equation_row::write_2nd_derivatives(M, limits, k, &flag)` (slot 288, 0x703a90) of the non-linear
    /// equation `e`: the second derivatives of the residual for each pair of terms. O(t²) in the terms, with four
    /// residual callbacks or less for each pair.
    ///
    /// For each term i (from the index 0 of the stack +240) that gives a column cᵢ and a factor fᵢ
    /// ([`Self::nl_second_term`]), and each term j from i, with cⱼ and fⱼ: if `second_derivative` of the cf node i
    /// with the cf node j ([`Self::cf_second_derivative`]) succeeds with d, then `M[cⱼ][cᵢ]` and `M[cᵢ][cⱼ]` become
    /// `(fⱼ·fᵢ)·d`. The p node terms (+256) are not in the port.
    ///
    /// The finite differences move each variable by +h and −h. A step of a variable is `set_value(value + h)`, thus
    /// the transform of the variable keeps the rounding of the steps (measured with `gdb` in the `wide` model 10260:
    /// the transform of slot 0 of the variable of the arc length becomes 2.2e-16).
    pub(crate) fn nl_write_2nd_derivatives(&mut self, s: &Subdiagram, e: Id<ENode>, m: &mut Matrix) {
        let n = self.e_nodes[e].terms.len();
        for i in 0..n {
            let Some((a, column_i, factor_i)) = self.nl_second_term(s, e, i) else {
                continue;
            };
            for j in i..n {
                let Some((b, column_j, factor_j)) = self.nl_second_term(s, e, j) else {
                    continue;
                };
                if let Some(d) = self.cf_second_derivative(e, a, b, i == j) {
                    let v = (factor_j * factor_i) * d;
                    *m.get_mut(column_j, column_i).expect("in M") = v;
                    *m.get_mut(column_i, column_j).expect("in M") = v;
                }
            }
        }
    }

    /// `DCM2_cf_node::step_in_variable(a)` (slot 33) of the term `t`. O(1).
    ///
    /// A g node term is `DCM2_gcf_node::step_in_variable` ([`Self::gcf_step_in_variable`]). A variable term is the
    /// base 0x2d4090, which does not read a: s = √L (manager globals +88) for a variable with a v node that is not an
    /// angle (slot 105), else s = √A (+96). The result is `maxsd(s, |x|·s)` with the value x of the variable.
    fn cf_step_in_variable(&self, t: CfTerm, a: f64) -> f64 {
        match t {
            CfTerm::Geometry(g, c) => self.gcf_step_in_variable(g, c, a),
            CfTerm::Variable(v) => {
                let res = self.globals.resolutions;
                let distance = match self.public_variable(v).dimension {
                    Some(VNode::D(d)) => !crate::measure::residual::d_node_angle(self.d_nodes[d].kind, false),
                    Some(VNode::R(r)) => {
                        let circular = self.geometry(self.radius_bond_owner(r)).kind.0 == 17;
                        !crate::measure::residual::r_node_an_angle(self.r_nodes[r].kind, circular)
                    }
                    None => false,
                };
                let x = self.public_variable(v).value_in(self.globals.apply_state);
                // `ucomisd 0, t` and `ja` to the `sqrt` of the library for t < 0: the two give the same bits.
                let s = maths::sqrt(if distance { res.linear } else { res.angular });
                let product = x.abs() * s;
                // `maxsd xmm2, xmm0`: the second operand for a NaN or for two equal values.
                if s > product { s } else { product }
            }
        }
    }

    /// `DCM2_cf_node::take_step_in_variable(h)` (slot 34) of the term `t`. O(1).
    ///
    /// A g node term is `DCM2_gcf_node::take_step_in_variable` ([`Self::gcf_take_step`]). A variable term is the base
    /// 0x2d3f70: `set_value(value + h)` (slot 369) with the value of the present state, and the result `true`.
    fn cf_take_step(&mut self, t: CfTerm, h: f64) -> bool {
        match t {
            CfTerm::Geometry(g, c) => self.gcf_take_step(g, c, h),
            CfTerm::Variable(v) => {
                let value = self.public_variable(v).value_in(self.globals.apply_state);
                self.public_variable_set_value(v, value + h);
                true
            }
        }
    }

    /// `DCM2_cf_node::derivative_value(&d)` (slot 30) of the term `t` of `e`: [`Self::gcf_derivative_value`] for a
    /// g node term, and [`Self::cf_derivative_value`] for a variable term. O(1) and the callbacks.
    fn cf_derivative(&mut self, e: Id<ENode>, t: CfTerm) -> Option<f64> {
        match t {
            CfTerm::Geometry(g, c) => self.gcf_derivative_value(e, g, c),
            CfTerm::Variable(v) => self.cf_derivative_value(e, v),
        }
    }

    /// `DCM2_cf_node::second_derivative(B, &d)` (slot 31, 0x2d39a0) of the cf node `a` of `e` with the cf node `b`.
    /// `same` is `true` if `b` is `a`. The result is d, or `None` if the original gives 0. O(1) and four residual
    /// callbacks or less.
    ///
    /// h is `step_in_variable(E)` of A (E at manager globals +104) times 10.0.
    ///
    /// With a different B: the steps (+h, +h) of (A, B) give r₊₊, then (−2h on A) r₋₊, (−2h on B) r₋₋, and (+2h on
    /// A) r₊₋. Then A gets −h and B gets +h, and d = `(((r₊₊ − r₋₊) − r₊₋) + r₋₋) / ((4.0·h)·h)`. A failed residual
    /// moves A and B back to the start and gives `None`.
    ///
    /// With B = A, the derivatives (slot 30) d₊ at +h and d₋ at −h, then the step +h back: d = 0.0 if
    /// `|d₊ − d₋| < L` (`comisd` with `jb`, L at the linear resolution, as in [`Self::gcf_derivative_value`]), else
    /// `−(d₊ − d₋) / (−2h)`. A failed step or derivative uses the derivative d₀ at the start: `(d₀ − d₋)/h` or
    /// `(d₊ − d₀)/h`.
    fn cf_second_derivative(&mut self, e: Id<ENode>, a: CfTerm, b: CfTerm, same: bool) -> Option<f64> {
        let relative = self.globals.resolutions.relative;
        if !same {
            let h = self.cf_step_in_variable(a, relative) * 10.0;
            let t = h * -2.0;
            let _ = self.cf_take_step(a, h);
            let _ = self.cf_take_step(b, h);
            let (ok, r_pp) = self.e_residual(e);
            if !ok {
                // 0x2d3a59: A and B take −2h, A takes +2h, then A takes −h and B takes +h.
                let _ = self.cf_take_step(a, t);
                let _ = self.cf_take_step(b, t);
                let _ = self.cf_take_step(a, -t);
                let _ = self.cf_take_step(a, -h);
                let _ = self.cf_take_step(b, h);
                return None;
            }
            let _ = self.cf_take_step(a, t);
            let (ok, r_mp) = self.e_residual(e);
            if !ok {
                // 0x2d3de0: B takes −2h, then the path of 0x2d3aa6.
                let _ = self.cf_take_step(b, t);
                let _ = self.cf_take_step(a, -t);
                let _ = self.cf_take_step(a, -h);
                let _ = self.cf_take_step(b, h);
                return None;
            }
            let _ = self.cf_take_step(b, t);
            let (ok, r_mm) = self.e_residual(e);
            if !ok {
                // 0x2d3dd0: the path of 0x2d3aa6 with −2h.
                let _ = self.cf_take_step(a, -t);
                let _ = self.cf_take_step(a, -h);
                let _ = self.cf_take_step(b, h);
                return None;
            }
            let _ = self.cf_take_step(a, -t);
            let (ok, r_pm) = self.e_residual(e);
            let _ = self.cf_take_step(a, -h);
            let _ = self.cf_take_step(b, h);
            return ok.then(|| (((r_pp - r_mp) - r_pm) + r_mm) / ((4.0 * h) * h));
        }
        let h = self.cf_step_in_variable(b, relative) * 10.0;
        let t = h * -2.0;
        if !self.cf_take_step(b, h) {
            // 0x2d3d60: the step −2h, the derivative d₋, the step +h, and the derivative d₀.
            let minus = self.cf_take_step(b, t).then(|| self.cf_derivative(e, b)).flatten();
            let Some(d_minus) = minus else {
                let _ = self.cf_take_step(b, h);
                return None;
            };
            let _ = self.cf_take_step(a, h);
            return self.cf_derivative(e, a).map(|d0| (d0 - d_minus) / h);
        }
        let plus = self.cf_derivative(e, b);
        let minus = self.cf_take_step(b, t).then(|| self.cf_derivative(e, b)).flatten();
        let Some(d_minus) = minus else {
            // 0x2d3e49: the step +h back, then (d₊ − d₀)/h.
            let _ = self.cf_take_step(a, h);
            let d_plus = plus?;
            return self.cf_derivative(e, a).map(|d0| (d_plus - d0) / h);
        };
        let _ = self.cf_take_step(b, h);
        let Some(d_plus) = plus else {
            // 0x2d3e11: (d₀ − d₋)/h.
            return self.cf_derivative(e, a).map(|d0| (d0 - d_minus) / h);
        };
        let difference = d_plus - d_minus;
        // `comisd |d₊ − d₋|, L` with `jb` (0x2d3d2d): the result stays 0.0.
        if crate::branch::jb(difference.abs(), self.globals.resolutions.linear) {
            return Some(0.0);
        }
        Some(-difference / t)
    }
}

/// A cf node of a non-linear equation in [`System::nl_write_2nd_derivatives`]: the term of a variable g node (the
/// base `DCM2_cf_node`), or the component of a g node (`DCM2_gcf_node`).
#[derive(Clone, Copy, Debug)]
enum CfTerm {
    /// A variable g node
    Variable(Id<GNode>),
    /// A g node and its component
    Geometry(Id<GNode>, usize),
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;

    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    /// The model of `e2_equation_g_node` without the distance: the circle 1 at (0, 0) with the radius 1, the free
    /// variable 2, and the non-linear equation 4 with the circle and the variable as terms.
    fn circle_term() -> (System<TestApp>, Id<GNode>, Id<GNode>, Id<ENode>) {
        let mut app = TestApp::default();
        app.variables.borrow_mut().extend([(2, 0.5)]);
        app.shapes.insert(1, Shape::Circle([0.0, 0.0], 1.0));
        app.equations.insert(4, (1, 3.0));
        app.coefficients.insert(6, -2.0);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let c = s.add_g(AppPtr::from_addr(1)).expect("a circle");
        let v = s.add_free_variable(AppPtr::from_addr(2));
        let e = s.add_equation(AppPtr::from_addr(4)).expect("a non-linear equation");
        assert_eq!(s.add_term(AppPtr::from_addr(5), e, c), 1);
        assert_eq!(s.add_term(AppPtr::from_addr(6), e, v), 1);
        let dcm_types::handles::AnyNode::V(handle) = crate::system::delete::v_handle(v) else {
            panic!("a variable has a v handle")
        };
        s.app.residual_terms.insert(4, vec![(handle, -2.0)]);
        let _ = s.app.take_log();
        (s, c, v, e)
    }

    #[test]
    fn the_locally_numerical_resolve_makes_a_numerical_node_with_the_local_subdiagram() {
        let (mut s, c, _, _) = circle_term();
        let p = s.partition_of(c);
        let unknown = s.partitions[p].unknown;
        let counter = s.partitions[p].plan_counter;
        assert!(s.locally_numerical_resolve(p, c, unknown));
        let (node, n) = s
            .g_nodes
            .iter()
            .find(|(_, n)| n.subdiagram.is_some())
            .expect("the numerical node");
        let sub = n.subdiagram.as_deref().expect("the subdiagram of the node");
        assert!(sub.local && sub.g.iter().any(|r| r.node == c));
        assert_eq!(
            (s.g_nodes[node].sequence, s.partitions[p].plan_counter),
            (counter, counter + 1)
        );
    }

    #[test]
    fn the_circle_term_gives_the_measured_counts_and_the_code_23() {
        let (s, c, v, _) = circle_term();
        assert_eq!((s.n_active_cf(c), s.n_active_cf(v)), (3, 1));
        let mut sub = Subdiagram::new(c, true);
        let counts = s.locate_subdiagram(&mut sub).expect("a member");
        let measured = LocateCounts {
            angular: 0,
            other: 2,
            internal: 1,
            plain: 1,
        };
        assert_eq!((counts, sub.g.len(), sub.equations.len()), (measured, 1, 1));
        assert_eq!(s.local_subdiagram_resolvable(c), 23);
        assert!(s.active_term_component(c, 2) && !s.active_term_component(c, 3));
    }

    /// The point 2 at (3, 1) and a PARAMETER_VALUE d node from the curve 1 (`curve`) to the point.
    fn point_with_parameter_value(curve: Shape) -> (System<TestApp>, Id<DNode>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, curve);
        app.shapes.insert(2, Shape::Point([3.0, 1.0]));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let c = s.add_g(AppPtr::from_addr(1)).expect("a curve");
        let p = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let list = s.partitions[s.partition_of(p)].system_dimensions;
        let d = s.construct_plain_d_node(p, c, crate::model::ConstraintKind::PARAMETER_VALUE, list);
        s.activate(d);
        (s, d)
    }

    #[test]
    fn a_parameter_value_subtracts_from_a1_for_a_line_and_from_a2_for_each_other_geometry() {
        let (s, d) = point_with_parameter_value(Shape::Line([0.0, 0.0], [1.0, 0.0]));
        let mut counts = LocateCounts::default();
        assert!(s.locate_d_record(d, &mut counts, &mut Vec::new()));
        assert_eq!((counts.angular, counts.other), (-1, 0));
        let (s, d) = point_with_parameter_value(Shape::Circle([0.0, 0.0], 1.0));
        let mut counts = LocateCounts::default();
        assert!(s.locate_d_record(d, &mut counts, &mut Vec::new()));
        assert_eq!((counts.angular, counts.other), (0, -1));
    }

    /// `make_position_only` keeps the non-angle records and the first angle record, in their sequence: the v records
    /// A1 D1 A2 D2 A3 become A1 D1 D2.
    #[test]
    fn make_position_only_keeps_only_the_first_angle_record() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        app.shapes.insert(2, Shape::Line([0.0, 1.0], [1.0, 0.0]));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let a = s.add_g(AppPtr::from_addr(1)).expect("a line");
        let b = s.add_g(AppPtr::from_addr(2)).expect("a line");
        let list = s.partitions[s.partition_of(a)].system_dimensions;
        let kinds = [
            crate::model::ConstraintKind::ANGLE,
            crate::model::ConstraintKind::DISTANCE,
            crate::model::ConstraintKind::PARALLEL,
            crate::model::ConstraintKind::DISTANCE,
            crate::model::ConstraintKind::PERPENDICULAR,
        ];
        let d = kinds.map(|k| s.construct_plain_d_node(a, b, k, list));
        let mut sub = Subdiagram::new(a, true);
        sub.v = d.iter().map(|&x| NumericV::new(VNode::D(x))).collect();
        s.make_position_only(&mut sub);
        let kept: Vec<VNode> = sub.v.iter().map(|v| v.node).collect();
        assert_eq!(kept, [d[0], d[1], d[3]].map(VNode::D));
    }

    /// An e record makes `always_solve` (0xab83a0) true: slot 4 (`an_e_node`) of the record gives `true` at once.
    /// Without the e record, the records of the circle give `false`.
    #[test]
    fn an_e_record_always_solves() {
        let (s, c, _, e) = circle_term();
        let mut sub = new_local_subdiagram(c);
        s.collect_local_members(&mut sub);
        assert_eq!(sub.equations, [e]);
        assert!(s.always_solve(&sub));
        sub.equations.clear();
        assert!(!s.always_solve(&sub));
    }

    /// The solve of `e2_equation_g_node` without the distance: the rank test gives 12 residual callbacks before the
    /// first derivative callback, its row has the measured n, m, and s, and the Newton solve gives v = 1.5.
    #[test]
    fn the_solve_does_the_rank_test_of_the_circle_then_the_newton_solve() {
        let (mut s, c, v, e) = circle_term();
        assert_eq!(s.geometry_term_equation(c), Some(e));
        // The rank test alone: the members, the row, and the result 0 of the trial path.
        let mut sub = new_local_subdiagram(c);
        s.collect_local_members(&mut sub);
        s.estimate_size(&mut sub);
        assert!(s.process_for_resolve(&mut sub, false));
        assert_eq!((sub.n, sub.m, sub.side, sub.nl_rows.clone()), (3, 1, 3, vec![0]));
        assert!(!s.subdiagram_globally_overconstrained(&sub));
        let mut entries = Vec::new();
        s.nl_row_derivatives(&sub, e, 0, &mut entries);
        let columns: Vec<usize> = entries.iter().map(|&(_, column, _, _)| column).collect();
        assert_eq!(columns, [0, 1, 2]);
        assert!(
            entries
                .iter()
                .all(|&(row, _, factor, d)| row == 0 && factor == 1.0 && d == 0.0)
        );
        let mut j = Matrix::zeros(3, 3);
        s.write_equation_derivative(&sub, 0, &mut j, &mut [0.0; 3]);
        assert_eq!(j.get(0, 2), Some(0.0));
        assert_eq!(s.local_subdiagram_level(c, 23), 0);
        // The level 0 does not write the s index, with or without `want`.
        let flags = s.g_nodes[c].flags;
        assert_eq!(s.local_subdiagram_level_want(c, 23, false), 0);
        assert_eq!(s.g_nodes[c].flags, flags);
        let _ = s.app.take_log();
        s.re_evaluate(true, dcm_types::enums::SolvingMode::StandardSolve);
        let log = s.app.take_log();
        let first = log
            .iter()
            .position(|l| l.starts_with("equation_derivative_value"))
            .expect("a derivative callback");
        let residuals = log[..first]
            .iter()
            .filter(|l| l.starts_with("equation_residual"))
            .count();
        assert_eq!(residuals, 12, "{log:?}");
        assert_eq!(s.variable_value(v), 1.5);
        assert_eq!(s.partition_of(c), s.partition_of(v));
    }

    /// A fixed seed is unmovable (slot 94): the walk keeps it as a fixed neighbour, thus the subdiagram has no member
    /// and the code is 0.
    #[test]
    fn a_fixed_seed_is_a_fixed_neighbour_and_gives_no_member() {
        let (mut s, c, _, _) = circle_term();
        s.fix(c);
        let data = s.collect_local_data(c).expect("the walk of a fixed seed succeeds");
        assert_eq!((data.members.len(), data.fixed.clone(), data.v.len()), (0, vec![c], 0));
        let mut sub = new_local_subdiagram(c);
        s.collect_local_members(&mut sub);
        assert!(sub.g.is_empty() && sub.fixed.len() == 1);
        assert_eq!(s.local_subdiagram_resolvable(c), 0);
        // `a_support_resolvable` (0x6843d0): the fixed neighbour is unmovable (step 1) and is not a value g node
        // (step 3), and the subdiagram has no member and no e record. Thus no support can be resolved first.
        assert!(!s.a_support_resolvable(&sub));
        assert!(!s.a_support_resolvable(&new_local_subdiagram(c)));
    }

    #[test]
    fn the_step_is_the_root_of_the_resolution_times_the_larger_value() {
        let (s, c, _, _) = circle_term();
        let relative = s.globals.resolutions.relative;
        let step = s.gcf_step_in_variable(c, 0, relative);
        assert_eq!(step, maths::sqrt(relative));
        // The radius 1 gives the product 1·s, which maxsd selects for two equal values.
        assert_eq!(s.gcf_step_in_variable(c, 2, relative), maths::sqrt(relative));
        assert_eq!(s.gcf_variable_value(c, 2), 1.0);
    }

    /// The cases 0 and 2 of the switch of 0x2d4270: a circle gives x, y, and the radius, and a point gives x and y.
    #[test]
    fn the_variable_value_of_a_circle_and_of_a_point_are_the_components_of_the_value() {
        let (mut s, c, _, _) = circle_term();
        assert_eq!([0, 1, 2].map(|k| s.gcf_variable_value(c, k)), [0.0, 0.0, 1.0]);
        s.app.shapes.insert(7, Shape::Point([0.25, -0.5]));
        let p = s.add_g(AppPtr::from_addr(7)).expect("a point");
        assert_eq!([0, 1].map(|k| s.gcf_variable_value(p, k)), [0.25, -0.5]);
    }

    /// The type 12 is more than 6, thus the original goes to the default case (0x201881) and gives 0.0. No scenario
    /// reaches it, thus the port stops with a name.
    #[test]
    #[should_panic(expected = "variable_value (0x2d4270) of a FIXED_RADIUS_CIRCLE goes to the default case")]
    fn the_default_case_of_a_fixed_radius_circle_is_a_named_stop() {
        let (mut s, c, _, _) = circle_term();
        s.geometry_mut(c).kind = GeometryKind::FIXED_RADIUS_CIRCLE;
        let _ = s.gcf_variable_value(c, 0);
    }

    #[test]
    fn the_finite_difference_of_a_constant_residual_is_zero_and_the_steps_cancel() {
        let (mut s, c, _, e) = circle_term();
        s.globals.apply_state = crate::model::view::ApplyState(4);
        let before = s.gcf_variable_value(c, 0);
        assert_eq!(s.gcf_derivative_value(e, c, 0), Some(0.0));
        let residuals = s
            .app
            .take_log()
            .iter()
            .filter(|l| l.starts_with("equation_residual"))
            .count();
        assert_eq!(residuals, 2);
        assert!((s.gcf_variable_value(c, 0) - before).abs() < 1.0e-12);
        // A radius step to less than the linear resolution fails.
        assert!(!s.gcf_take_step(c, 2, -2.0));
    }

    /// The mixed second derivative of two circle components of a residual that does not read the circle is 0.0. It
    /// asks for four residuals, and the steps of the two components cancel.
    #[test]
    fn the_mixed_second_derivative_of_a_constant_residual_is_zero_and_the_steps_cancel() {
        let (mut s, c, _, e) = circle_term();
        s.globals.apply_state = crate::model::view::ApplyState(4);
        let (x, y) = (s.gcf_variable_value(c, 0), s.gcf_variable_value(c, 1));
        let d = s.cf_second_derivative(e, CfTerm::Geometry(c, 0), CfTerm::Geometry(c, 1), false);
        assert_eq!(d, Some(0.0));
        let residuals = s
            .app
            .take_log()
            .iter()
            .filter(|l| l.starts_with("equation_residual"))
            .count();
        assert_eq!(residuals, 4);
        assert!((s.gcf_variable_value(c, 0) - x).abs() < 1.0e-12);
        assert!((s.gcf_variable_value(c, 1) - y).abs() < 1.0e-12);
    }
}
