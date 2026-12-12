//! The fixed help-point pass of `DCM2_subdiagram::compute` (0x762f50): `attempt_fixed_hp_pass` (0xacb220), the
//! `DCM2_fixed_hp` objects (0xabafa0 thru 0xacb140), and the steps of the passes with f1 = 0 (the word +448).
//!
//! A help parameter of a d node on a curve (the types 4 thru 6) can reach a limit of the curve in the relax of
//! `DCM2_d_node::set_parametric_ends` (0x4098d0). `attempt_fixed_hp_pass` then makes a `DCM2_fixed_hp` for each such
//! end: the p node of the end gets a fixed state and a PARAMETER_VALUE d node in the system dimension list. A pass
//! with f1 = 0 adds a v record for each of these d nodes (`init_numerics`, 0xacc330), and the parameter row of the
//! record holds the help parameter at the limit (`DCM2_parameter_row::write_residual`, 0x71c9c0). `tidy_up`
//! (0x75bd90) frees the p nodes and removes the records, and `tidy_up_after_fixed_hp_pass` (0x75a4c0) erases the
//! objects after the first pass that runs.
//!
//! Measured with `gdb` in the generated CAD model of the seed 570 (size 30): the relax of a COINCIDENT of a point and
//! a spline converges to the upper limit 1.0 (the `nr_info` +4 = 1, +8 = 2, +32 the spline, +48 = 1.0), and
//! `DCM2_help_parameter::set_parametric_end(2)` follows. The next compute makes one fixed help point with a new p node
//! (`DCM2_d_node::make_parameter_node`, 0x857090). The pass 2 runs `process_for_compute` with +448 = 1, and the solve
//! gives 0 (`skip_numerical_solve` with more rows than unknowns). Then the pass 4 solves.

use dcm_frustum::app::Application;

use super::subdiagram::{NumericV, Subdiagram};
use crate::construct::spline_root::{NrSolveInfo, dm_relax_parameter_with_info};
use crate::model::arena::Id;
use crate::model::help_parameter::ParametricLimits;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::system::System;
use crate::system::nodes::{Bond, DNode, FixedState, GNode, VNode};
use crate::system::p_node::PNode;
use crate::system::p_node_solve::{D_HAS_PARAMETER_BOND, PARAMETER_VALUE};

/// The d node types of `set_parametric_ends` (the mask 0x10027800C1): DISTANCE, COINCIDENT, TANGENT, the four equal
/// derivatives (19 thru 22), CURVE_LENGTH (25), and 36.
const RELAX_KINDS: [i32; 9] = [0, 6, 7, 19, 20, 21, 22, 25, 36];

/// The type bits that are not a geometry (0xA703800): an end with one of them gets no fixed help point.
const NOT_GEOMETRY_BITS: u32 = 0x0A70_3800;

/// `DCM2_fixed_hp` (48 bytes, the constructor 0xabafa0): one help point that the pass fixes. Each field gives its
/// offset. The port has no t nodes, thus the g node +32 of `initialise_t` is always null.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct FixedHp {
    /// The h node (+0): the bond of the end with the help point
    pub bond: Id<Bond>,
    /// The PARAMETER_VALUE d node (+8): the new d node of `initialise_p`, or the d node of the bond +120 of a p node
    /// that was fixed before
    pub d: Option<Id<DNode>>,
    /// The first bond of the d node +8 (+16)
    pub parameter_bond: Option<Id<Bond>>,
    /// The p node of the end (+24)
    pub p: Option<Id<PNode>>,
    /// The byte +40: the p node was fixed (+248 is 0) before the pass
    pub was_fixed: bool,
    /// The byte +41: `initialise_p` made the p node
    pub made: bool,
}

/// The fields of a `DCM2_nr_info` that `hit_minimum` (0x74c4a0) and `hit_maximum` (0x74c620) read after one relax:
/// the solver kind (+4), the status (+8), and the result (+48). The geometry +32 is the curve of the relax, and the
/// geometry +40 is null (one curve).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct NrInfo {
    /// The solver kind (+4): 1 after a 1-D solve
    pub kind: i32,
    /// The status of the solve (+8)
    pub status: i32,
    /// The result of the solve (+48)
    pub result: f64,
}

impl NrInfo {
    /// The `nr_info` of a relax that the 1-D solve wrote. O(1).
    #[must_use]
    pub const fn of_solve(info: NrSolveInfo) -> Self {
        Self {
            kind: 1,
            status: info.status,
            result: info.result,
        }
    }

    /// `DCM2_nr_info::hit_minimum(curve)` (0x74c4a0) for the curve +32 of one relax, with the limits of slot 66 and
    /// the parametric accuracy a (slot 187). O(1).
    ///
    /// A curve with no limits gives `false`. The solver kind must be 1 or 2. The statuses 7, 13, and 14 give `true`,
    /// else a > |r − lo| (`comisd`: a NaN gives `false`).
    #[must_use]
    pub fn hit_minimum(&self, limits: ParametricLimits, accuracy: f64) -> bool {
        if !limits.limited || !matches!(self.kind, 1 | 2) {
            return false;
        }
        matches!(self.status, 7 | 13 | 14) || accuracy > (self.result - limits.lo).abs()
    }

    /// `DCM2_nr_info::hit_maximum(curve)` (0x74c620) for the curve +32 of one relax: as [`Self::hit_minimum`] with the
    /// statuses 8, 11, and 12 and the upper limit. O(1).
    #[must_use]
    pub fn hit_maximum(&self, limits: ParametricLimits, accuracy: f64) -> bool {
        if !limits.limited || !matches!(self.kind, 1 | 2) {
            return false;
        }
        matches!(self.status, 8 | 11 | 12) || accuracy > (self.result - limits.hi).abs()
    }
}

impl<F: Application> System<F> {
    /// `DCM2_subdiagram::attempt_fixed_hp_pass()` (0xacb220): make the fixed help points of `s`. The result is `true`
    /// if the subdiagram has one. O(m) in the v records, plus the relaxes.
    ///
    /// The function returns `false` at once in the apply states 2, 5, 6, 12, and 13 (`CSWTCH_2835` at 0xba7e90) and
    /// 7 thru 9. Else each d record (slot 3) that is required (`DCM2_numeric_v::required(false)`) and that is not a
    /// system d node (slot 129) gets `set_parametric_ends`. Then its two ends, the first bond (+120) first:
    /// an end with no t node (+80), a geometry with none of the type bits 0xA703800, a help object
    /// (`enquire_help_point`, 0x407620) whose slot 13 (`parametric_end`) is not 0, and a g node that is its own
    /// original (slot 62) goes onto a stack. A TANGENT of two spline ends at the end control points
    /// (`get_spline_end_control_points`, 0xaa3de0) can skip its record.
    ///
    /// An end whose t node (+80) has a class with the state 3 (fixed) stays off the stack.
    ///
    /// With a stack, +112 gets its size, and each `DCM2_fixed_hp` of the array +120 gets a bond from the top of the
    /// stack and `initialise_fixed_hp` (`initialise_p` without `use_t_nodes`). The flag of the d nodes of the loop has
    /// no reader.
    ///
    /// # Panics
    ///
    /// For a TANGENT of two spline ends whose two help parameters are at limits (`get_spline_end_control_points`,
    /// task N.3), with `use_t_nodes` and a stack (`DCM2_fixed_hp::initialise_t`, 0xabb0d0, makes the fixed t
    /// parameters), and for the panics of the steps.
    pub fn attempt_fixed_hp_pass(&mut self, s: &mut Subdiagram) -> bool {
        if matches!(self.globals.apply_state.0, 2 | 5..=9 | 12 | 13) {
            return false;
        }
        let mut stack = Vec::new();
        for i in 0..s.v.len() {
            let VNode::D(d) = s.v[i].node else {
                continue;
            };
            if !super::process::required(&s.v[i]) || self.d_system(d) {
                continue;
            }
            self.set_parametric_ends(s, d);
            let [h1, h2] = self.d_nodes[d].bonds;
            if self.d_nodes[d].kind == ConstraintKind::TANGENT {
                let spline_end = |h: Id<Bond>| {
                    self.geometry(self.bonds[h].g_node).kind == GeometryKind::SPLINE && self.help_parametric_end(h) != 0
                };
                assert!(
                    !(spline_end(h1) && spline_end(h2)),
                    "get_spline_end_control_points (0xaa3de0) of a TANGENT of two spline ends in attempt_fixed_hp_pass \
                     (0xacb220) comes with task N.3"
                );
            }
            for h in [h1, h2] {
                let g = self.bonds[h].g_node;
                // A t node (+80) whose class has the state 3 (fixed) keeps its end out.
                let fixed_t = self.bonds[h].t_node.is_some_and(|t| {
                    let tt = self.active_tt(self.partition_of(t));
                    let scalar = crate::system::type_classes::GComp::SCALAR;
                    self.type_classes.type_class_unchecked(t, scalar, tt).is_some_and(|c| {
                        self.type_classes.class(c).state == crate::system::type_classes::FcState::Fixed
                    })
                });
                if !fixed_t
                    && self.geometry(g).type_bit & NOT_GEOMETRY_BITS == 0
                    && self.help_parametric_end(h) != 0
                    && self.split_original(g) == g
                {
                    stack.push(h);
                }
            }
        }
        if stack.is_empty() {
            return false;
        }
        if self.subdiagram_t_nodes(s) {
            crate::system::t_nodes::t_node_stop(
                "DCM2_fixed_hp::initialise_t (the fixed t parameters) of attempt_fixed_hp_pass",
                0xab_b0d0,
            );
        }
        while let Some(h) = stack.pop() {
            let fixed = self.initialise_fixed_hp(h);
            s.fixed_hps.push(fixed);
        }
        true
    }

    /// Slot 13 (`parametric_end`) of the help object of the end of the bond `h` (`DCM2_d_node::enquire_help_point`,
    /// 0x407620): the dword +76 of a help parameter if +28 is 0 (0x619d10), else 0. A help vector gives 0 (0x619b70),
    /// and an end with no help object gives 0. O(1).
    fn help_parametric_end(&self, h: Id<Bond>) -> i32 {
        let d = self.bonds[h].d_node;
        let node = &self.d_nodes[d];
        let i = usize::from(node.bonds[0] != h);
        node.data.parameters[i].map_or(0, |e| if e.help.dword_28 == 0 { e.help.parametric_end } else { 0 })
    }

    /// Slot 13 (`parametric_end`) of the help object of the p node `p` (`DCM2_p_node::enquire_help_point`, 0x853070):
    /// the end of the bond of `p` (`help_parametric_end`). O(1).
    #[must_use]
    pub fn p_node_help_parametric_end(&self, p: Id<PNode>) -> i32 {
        self.help_parametric_end(self.p_nodes.nodes[p].bond)
    }

    /// `DCM2_d_node::set_parametric_ends()` (0x4098d0) of the d node `d` of a record of `s`. O(k) in the iterations of
    /// the relax.
    ///
    /// The function acts for the types of [`RELAX_KINDS`] if the offset base (slot 13 of the node data) of one end has
    /// a geometry of the types 4 thru 6, the two bases have different geometries, and the dimension data has a help
    /// object (`n_help_points`). The `DCM2_bond_data` has the geometries of the two g nodes (+208) and the order byte
    /// 1. A new `DCM2_nr_info` (mode 0) goes to the relax:
    ///
    /// - Only the first base is parametric: `DCM2_dm_relax_parameter(&t, true, g1, data, g2, nr)`, then
    ///   [`Self::set_parametric_end`] of the first bond.
    /// - Only the second base is parametric: `DCM2_dm_relax_parameter(&t, false, g2, data, g1, nr)`, then
    ///   `set_parametric_end` of the second bond.
    /// - The two bases are parametric: `DCM2_dm_relax_parameters` and `set_parametric_end` of the two bonds.
    ///
    /// The port relaxes a spline end with a point or a line at the other end, with no help object at that end and a
    /// type other than NORMAL ([`dm_relax_parameter_with_info`]). The other relaxes write only their solve statuses
    /// and a parametric end, which the port does not have: the statuses of the subdiagram get the mark of
    /// [`crate::system::solve_statuses::SolveStatuses::mark_unported`].
    fn set_parametric_ends(&mut self, s: &Subdiagram, d: Id<DNode>) {
        let node = &self.d_nodes[d];
        if !RELAX_KINDS.contains(&node.kind.0) {
            return;
        }
        let [h1, h2] = node.bonds;
        let [g1, g2] = [self.bonds[h1].g_node, self.bonds[h2].g_node];
        let [b1, b2] = [self.offset_base(g1), self.offset_base(g2)];
        let parametric = |g: Id<GNode>| (4..=6).contains(&self.geometry(g).kind.0);
        let (p1, p2) = (parametric(b1), parametric(b2));
        if !(p1 || p2) || self.g_nodes[b1].geometry == self.g_nodes[b2].geometry {
            return;
        }
        let data = &node.data;
        if (0..2).all(|i| data.parameters[i].is_none() && data.vectors[i].is_none()) {
            return;
        }
        let (first, h, curve, other) = match (p1, p2) {
            (true, false) => (true, h1, g1, g2),
            (false, true) => (false, h2, g2, g1),
            _ => {
                self.subdiagram_statuses(s)
                    .mark_unported("DCM2_dm_relax_parameters (set_parametric_ends, 0x4098d0)");
                return;
            }
        };
        let i = usize::from(!first);
        let ported = self.geometry(curve).kind == GeometryKind::SPLINE
            && matches!(self.geometry(other).kind, GeometryKind::POINT | GeometryKind::LINE)
            && data.kind != ConstraintKind::NORMAL
            && crate::construct::ellipse::help_point_available_at(data, first, GeometryKind::SPLINE)
            && data.parameters[1 - i].is_none()
            && data.vectors[1 - i].is_none()
            && !data.help_points[1 - i];
        if !ported {
            self.subdiagram_statuses(s)
                .mark_unported("DCM2_dm_relax_parameter (set_parametric_ends, 0x4098d0)");
            return;
        }
        let globals = self.bond_globals();
        let (curve_geometry, other_geometry) = (self.bond_geometry(curve), self.bond_geometry(other));
        let (_, _, info) = dm_relax_parameter_with_info(data, first, &curve_geometry, &other_geometry, &globals, 0);
        let limits = curve_geometry.spline_limits();
        self.set_parametric_end(d, h, NrInfo::of_solve(info), limits);
    }

    /// `DCM2_d_node::set_parametric_end(h, nr)` (0x409820): the help object of the end of `h` with +28 and +32 not 1
    /// gets `set_parametric_end(1)` (slot 14) if `hit_minimum` of the curve of `h`, else `set_parametric_end(2)` if
    /// `hit_maximum`. Only a help parameter keeps it (0x619d20); a help vector has an empty slot 14 (0x619b80). The
    /// accuracy is slot 187 of the spline ([`ParametricLimits::accuracy`]). O(1).
    fn set_parametric_end(&mut self, d: Id<DNode>, h: Id<Bond>, nr: NrInfo, limits: ParametricLimits) {
        let accuracy = limits.accuracy(self.globals.resolutions.relative);
        let i = usize::from(self.d_nodes[d].bonds[0] != h);
        let Some(end) = self.d_nodes[d].data.parameters[i].as_mut() else {
            return;
        };
        if end.help.dword_28 == 1 || end.help.dword_32 == 1 {
            return;
        }
        if nr.hit_minimum(limits, accuracy) {
            end.help.parametric_end = 1;
        } else if nr.hit_maximum(limits, accuracy) {
            end.help.parametric_end = 2;
        }
    }

    /// `DCM2_fixed_hp::initialise_p(h, d)` (0xacaf50) of a new fixed help point on the bond `h`. O(n) in the p nodes of
    /// the g node.
    ///
    /// 1. +24 gets `DCM2_g_node::parameter_node(h)` (0x854f50) of the g node G of `h`, and +40 = (its fixed state is
    ///    0). With no p node, `DCM2_d_node::make_parameter_node(h, &p)` (0x857090) makes one in the p node list of G
    ///    with the inline `initialise`, and +41 = 1.
    /// 2. With +40: the d node +8 is the d node of the bond +120 of the p node, and +16 is that bond.
    /// 3. Else the PARAMETER_VALUE d node between G and the g node of the first bond of `d` (the second bond if that g
    ///    node has the identity class of G, more than 0) goes to the head of the system dimension list
    ///    (`just_constructed` and slot 51 with `(0, true, false)`). +16 gets its first bond. Then `fix`: the d node of
    ///    the bond of the p node gets the bit 0x20 of +296, the p node +120 gets +16, and
    ///    `DCM2_p_node::set_fixed_state(0, 4)` (0x853ec0) writes 0 into +248.
    fn initialise_fixed_hp(&mut self, h: Id<Bond>) -> FixedHp {
        let (g, d) = (self.bonds[h].g_node, self.bonds[h].d_node);
        let mut fixed = FixedHp {
            bond: h,
            d: None,
            parameter_bond: None,
            p: None,
            was_fixed: false,
            made: false,
        };
        let p = if let Some(p) = self.parameter_node_of_bond(g, h) {
            fixed.was_fixed = self.p_nodes.nodes[p].fixed == FixedState::FIXED;
            p
        } else {
            let p = self.new_p_node(h);
            self.initialise_p_node(p);
            fixed.made = true;
            p
        };
        fixed.p = Some(p);
        if fixed.was_fixed {
            fixed.parameter_bond = self.p_nodes.nodes[p].parameter_bond;
            fixed.d = fixed.parameter_bond.map(|b| self.bonds[b].d_node);
            return fixed;
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        let class = self.g_nodes[g].identity_class;
        let mut other = self.bonds[h1].g_node;
        if class > 0 && self.g_nodes[other].identity_class == class {
            other = self.bonds[h2].g_node;
        }
        let list = self.partitions[self.partition_of_d(d)].system_dimensions;
        let pd = self.make_unpruned_constraint(g, other, ConstraintKind(PARAMETER_VALUE), list);
        fixed.d = Some(pd);
        fixed.parameter_bond = Some(self.d_nodes[pd].bonds[0]);
        self.fix_fixed_hp(&fixed);
        fixed
    }

    /// `DCM2_fixed_hp::fix()` (0xabb160) with no g node +32: the d node of the bond of the p node gets the bit 0x20 of
    /// +296, the p node +120 gets +16, and `set_fixed_state(0, 4)` writes 0 into +248 (the reason 4 does not change
    /// the flag word +184). O(1).
    fn fix_fixed_hp(&mut self, fixed: &FixedHp) {
        let Some(p) = fixed.p else {
            return;
        };
        let d = self.bonds[self.p_nodes.nodes[p].bond].d_node;
        self.d_nodes[d].flags |= D_HAS_PARAMETER_BOND;
        let node = &mut self.p_nodes.nodes[p];
        node.parameter_bond = fixed.parameter_bond;
        node.fixed = FixedState::FIXED;
    }

    /// `DCM2_fixed_hp::unfix()` (0xabb1b0) with no g node +32: `DCM2_p_node::set_fixed_state(2, 0)` writes 2 into +248
    /// of the p node, and its +120 becomes null. The d node D of the bond of the p node keeps the bit 0x20 of +296 only
    /// if `DCM2_g_node::parameter_node(D)` (0x854dc0) of the g node of the second bond of the d node +8 is a fixed p
    /// node. O(n) in the p nodes of that g node.
    fn unfix_fixed_hp(&mut self, fixed: &FixedHp) {
        let Some(p) = fixed.p else {
            return;
        };
        let node = &mut self.p_nodes.nodes[p];
        node.fixed = FixedState::FREE;
        node.parameter_bond = None;
        let d = self.bonds[node.bond].d_node;
        let pd = fixed
            .d
            .expect("DCM2_fixed_hp::unfix (0xabb1b0) reads the d node +8 of the fixed help point");
        let other = self.bonds[self.d_nodes[pd].bonds[1]].g_node;
        let fixed_other = self
            .g_parameter_node(other, d)
            .is_some_and(|q| self.p_nodes.nodes[q].fixed == FixedState::FIXED);
        if fixed_other {
            self.d_nodes[d].flags |= D_HAS_PARAMETER_BOND;
        } else {
            self.d_nodes[d].flags &= !D_HAS_PARAMETER_BOND;
        }
    }

    /// The fixed help points of the pass in `init_numerics` (0xacc330, decompiled lines 93 thru 173), with +448 set:
    /// each fixed help point adds a v record of its d node +8 (`set_v_node`) after the records, then gets `fix`. O(m)
    /// in the records.
    pub fn add_fixed_hp_records(&mut self, s: &mut Subdiagram) {
        if !s.fixed_hp_pass {
            return;
        }
        for k in 0..s.fixed_hps.len() {
            let fixed = s.fixed_hps[k];
            let d = fixed
                .d
                .expect("init_numerics (0xacc330) reads the d node +8 of a fixed help point");
            s.v.push(NumericV::new(VNode::D(d)));
            self.fix_fixed_hp(&fixed);
        }
    }

    /// The fixed help point part of `DCM2_subdiagram::tidy_up()` (0x75bd90): with +448 set, the count of the records
    /// loses the fixed help points, each fixed help point gets `unfix` (`unfix_fixed_hp`), and +448 becomes 0. O(m).
    pub fn tidy_up_fixed_hp(&mut self, s: &mut Subdiagram) {
        if !s.fixed_hp_pass {
            return;
        }
        let n = s.fixed_hps.len();
        s.v.truncate(s.v.len().saturating_sub(n));
        for k in 0..n {
            let fixed = s.fixed_hps[k];
            self.unfix_fixed_hp(&fixed);
        }
        s.fixed_hp_pass = false;
    }

    /// `DCM2_subdiagram::tidy_up_after_fixed_hp_pass()` (0x75a4c0): with +448 still set, the records of the fixed help
    /// points leave the count (+448 then becomes 0). Then the destructor of each `DCM2_fixed_hp` (0xabafc0), from the
    /// last: `unfix`, then for a d node +8 with no +40, slot 21 (`erase`) of the p node with +41, then slot 21 of the
    /// d node. The array +120 and the count +112 become empty. O(m), plus the erases.
    pub fn tidy_up_after_fixed_hp_pass(&mut self, s: &mut Subdiagram) {
        if s.fixed_hp_pass {
            let n = s.fixed_hps.len();
            s.v.truncate(s.v.len().saturating_sub(n));
            s.fixed_hp_pass = false;
        }
        while let Some(fixed) = s.fixed_hps.pop() {
            self.unfix_fixed_hp(&fixed);
            let Some(d) = fixed.d else {
                continue;
            };
            if fixed.was_fixed {
                continue;
            }
            if fixed.made
                && let Some(p) = fixed.p
            {
                self.erase_p_node(p);
            }
            self.erase_between_fixed(d);
        }
    }

    /// `DCM2_subdiagram::prune_subdiagram_for_fixed_hp_pass(pruned)` (0x762950): with fixed help points, a TANGENT
    /// record between two different curves (the types 4 thru 6) whose two p nodes are the p nodes of fixed help
    /// points gets `remove_coincident_point_bonds`. O(m · k) in the records and the fixed help points.
    ///
    /// # Panics
    ///
    /// For such a TANGENT: `remove_coincident_point_bonds` comes with task N.3.
    pub fn prune_subdiagram_for_fixed_hp_pass(&self, s: &Subdiagram) {
        if s.fixed_hps.is_empty() {
            return;
        }
        let fixed = |g: Id<GNode>, d: Id<DNode>| {
            self.g_parameter_node(g, d)
                .is_some_and(|p| s.fixed_hps.iter().any(|f| f.p == Some(p)))
        };
        let parametric = |g: Id<GNode>| (4..=6).contains(&self.geometry(g).kind.0);
        for v in &s.v {
            let VNode::D(d) = v.node else {
                continue;
            };
            if self.d_nodes[d].kind != ConstraintKind::TANGENT {
                continue;
            }
            let [g1, g2] = self.d_ends(d);
            assert!(
                !(fixed(g1, d) && parametric(g1) && fixed(g2, d) && parametric(g2) && g1 != g2),
                "remove_coincident_point_bonds of prune_subdiagram_for_fixed_hp_pass (0x762950) comes with task N.3"
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const LIMITS: ParametricLimits = ParametricLimits {
        limited: true,
        hi: 1.0,
        lo: 0.0,
    };

    #[test]
    fn a_solve_at_the_upper_limit_hits_the_maximum() {
        let nr = NrInfo {
            kind: 1,
            status: 2,
            result: 1.0,
        };
        assert!(nr.hit_maximum(LIMITS, 1.0e-12) && !nr.hit_minimum(LIMITS, 1.0e-12));
    }

    #[test]
    fn the_limit_statuses_hit_the_limits() {
        let at = |status| NrInfo {
            kind: 1,
            status,
            result: 0.5,
        };
        assert!(at(7).hit_minimum(LIMITS, 1.0e-12) && at(8).hit_maximum(LIMITS, 1.0e-12));
        assert!(!at(2).hit_minimum(LIMITS, 1.0e-12) && !at(2).hit_maximum(LIMITS, 1.0e-12));
    }

    #[test]
    fn no_limits_and_no_solver_hit_nothing() {
        let nr = NrInfo {
            kind: 1,
            status: 7,
            result: 0.0,
        };
        let open = ParametricLimits {
            limited: false,
            ..LIMITS
        };
        assert!(!nr.hit_minimum(open, 1.0e-12));
        assert!(!NrInfo { kind: 0, ..nr }.hit_minimum(LIMITS, 1.0e-12));
    }
}
