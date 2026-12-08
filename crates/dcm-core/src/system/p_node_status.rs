//! The p nodes in the steps of a solve after the prune. The module has `DCM2_artificially_fixed::fix_p_nodes`
//! (0xb41320) of `do_fix` (0xb43ef0) in `resolve_geometries` (0x64f210), and
//! `DCM2_g_node::set_p_node_compute_statuses` (0x8563d0) of `restore_graph` in `DCM2_g_node::compute` (from
//! `compute_node`).
//!
//! The module also has the p node steps of `set_solved_statuses` (0xb4ca80): `set_p_node_solved_status` (0xb476e0)
//! with `DCM2_p_node::values_differ` (0x8534c0), and `DCM2_d_node::find_pnodes` (0x8564b0) with
//! `DCM2_p_node::check_solved_status` (0xb4b560).
//!
//! The output steps are `set_p_node_statuses` (0x62e1e0) at the end of `process_g_node_statuses`, with
//! `DCM2_g_node::set_p_node_statuses` (0x8561d0) for each node, and `DCM2_p_node_list::output_status` (0x8546e0) in
//! `DCM2_g_node_data::output_status` of `output_all_g_statuses`. No scenario gets to them at this time: the solve of
//! the two COMSOL spline scenarios stops before them in `set_solved_statuses`. Their measured branches are those of
//! `x2_comsol_spline` (a fixed p node gives no write, and no p node has the application bit).
//!
//! `e2_p_node_term` has two calls of `fix_p_nodes` in each solve, both from `do_fix`.
//!
//! # The measured p node statuses of the two COMSOL spline scenarios
//!
//! `gdb` measured each call of `set_p_node_solved_status` in `b3_comsol_spline` (5 calls) and in `x2_comsol_spline`
//! (132 calls, 8 `re_evaluate` steps). Only a spline has a p node list. Each p node (fixed or free) gets
//! `values_differ` with the box flag `false` and the state 5. The p node has no variable (+144 is null), the side of
//! its end is 2, the dimension data is not single-geometry data, and the worse t status of the two g nodes is 2. The
//! two help parameters are the same (the difference is 0.0), thus each p node gets the status 12. Then each
//! `check_solved_status` reads the status 12 and returns.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::edit::status_slot;
use super::nodes::{Bond, DNode, FixedState, GNode};
use super::p_node::{APPLICATION, D_HAS_P_NODE, PNode, not_ported};
use super::prepare::maxsd;
use super::statuses::jiggled_state;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::help_parameter::ParameterEnd;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::model::status::{TStatus, g_node_status_of};
use crate::model::view::ApplyState;

/// The option key 10290: `DCM_OP_NORMAL_ROTATION` gives it the value 1, and `DCM_OP_NORMAL_TRANSLATION` the value 0.
const NORMAL_OPTION: i32 = 10290;
/// The factor of the linear accuracy in the tolerance of `values_differ` (the double at 0xb883e0).
const TOLERANCE_FACTOR: f64 = 10.0;
/// The internal status `WELL_DEF`
const WELL_DEF: i32 = 12;
/// The internal status `UNDER_DEF`
const UNDER_DEF: i32 = 13;
/// The bit 0x10 of the flag word +36 of a dimension end: the end has a side of a discontinuity
const END_HAS_SIDE: u32 = 0x10;
/// The bit 0x20 of the flag word +36 of a dimension end: the side is the lower side (0), else the upper side (1)
const END_LOWER_SIDE: u32 = 0x20;
/// The side `DCM_PN_DEFAULT` of `DCM2_dim_end::pn_discon_side` (0x389400) for an end with no side
const PN_DEFAULT: i32 = 2;
/// The bit 0x4000 of the d node flag word +296 that `fix_p_nodes` (0xb41320) gives to the parameter bond of a p node
const ARTIFICIAL_PARAMETER: u32 = 0x4000;
/// The bit 0x20 of the d node flag word +296: a d node with a fixed parameter
const FIXED_PARAMETER: u32 = 0x20;
/// The status 11 of `DCM2_s_node::status`: resolved
const RESOLVED: i32 = 11;

/// `DCM2_dim_end::pn_discon_side()` (0x389400) of `end`: 2 if the end has no side (bit 0x10 of +36 clear), else 1 for
/// the bit 0x20 clear and 0 for the bit 0x20 set. O(1).
const fn end_discon_side(end: &ParameterEnd) -> i32 {
    if end.mask & END_HAS_SIDE == 0 {
        PN_DEFAULT
    } else if end.mask & END_LOWER_SIDE == 0 {
        1
    } else {
        0
    }
}

impl<F: Application> System<F> {
    /// `DCM2_artificially_fixed::fix_p_nodes()` (0xb41320) in `do_fix` (0xb43ef0) of the partition `p`. The result is
    /// the result of `do_fix` for the p nodes. O(d) in the d nodes of `system_dimension_list`.
    ///
    /// The function acts only if the option 10290 is 1. Then each TANGENT d node of `system_dimension_list` (from the
    /// head) with a normal d node (slot 212) and `normal_rotation` can fix the p node of each of its two bonds, the
    /// first bond first. The p node of a bond is `DCM2_g_node::parameter_node(g, h)` ([`Self::parameter_node_of_bond`]).
    /// A p node whose bond (+112) is active (+52 is 0) and that has no fixed set (`DCM2_p_node_util::fixed_set(p,
    /// false, false)`, [`Self::fixed_set`]) gets:
    ///
    /// 1. `DCM2_p_node::fix(2)` (0x853ef0): for a p node with no application bit, the reason has no effect
    ///    ([`Self::fix_internal_p_node`]).
    /// 2. `DCM2_p_node::make_parameter_bond` (0x858440): the new PARAMETER_VALUE d node at the head of
    ///    `system_dimension_list`, which the walk does not reach.
    /// 3. The bit 0x4000 of the new d node, and the bit 0x20 of the TANGENT.
    /// 4. A push onto the stack +2080 of the object ([`PlanState::artificially_fixed_p_nodes`]).
    ///
    /// The result is `true` if a p node got the fix.
    ///
    /// Slot 212 is `DCM2_d_node::my_normal_d_node` (0x287660), which gives null. Only
    /// `DCM2_normal_support_d_node::my_normal_d_node` (0x416e00) overrides it (measured in the relocations), and only
    /// a NORMAL constraint makes such a d node. `gdb` measured two calls in each solve of `e2_p_node_term`, and one in
    /// `b3_comsol_spline`, with no TANGENT d node in `system_dimension_list`. In the generated `wide` model of the seed
    /// 2932 (a NORMAL of a line and a spline), each solve fixes the p node of the TANGENT support on the spline with
    /// the reason 2, and `unfix_and_resolve` makes it free again.
    ///
    /// The TANGENT support of a circle and its line has no p node: the help point of a circle is a help vector.
    ///
    /// # Panics
    ///
    /// For a p node with the application bit (the status steps of `fix`, task B.2, part p).
    ///
    /// [`PlanState::artificially_fixed_p_nodes`]: super::plan::PlanState::artificially_fixed_p_nodes
    pub fn fix_p_nodes(&mut self, p: Id<Partition>) -> bool {
        if self.globals.options.get(NORMAL_OPTION) != 1 {
            return false;
        }
        let list = self.partitions[p].system_dimensions;
        let mut result = false;
        for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
            if self.d_nodes[d].kind != ConstraintKind::TANGENT {
                continue;
            }
            let Some(normal) = self.normal_of_support(d) else {
                continue;
            };
            if !self.normal_rotation(normal) {
                continue;
            }
            for h in self.d_nodes[d].bonds {
                let Some(q) = self.parameter_node_of_bond(self.bonds[h].g_node, h) else {
                    continue;
                };
                let bond = self.p_nodes.nodes[q].bond;
                if self.bonds[bond].passive || self.fixed_set(q).is_some() {
                    continue;
                }
                self.fix_internal_p_node(q);
                let parameter = self.make_parameter_bond(q);
                self.d_nodes[parameter].flags |= ARTIFICIAL_PARAMETER;
                let support = self.bonds[bond].d_node;
                self.d_nodes[support].flags |= FIXED_PARAMETER;
                self.partitions[p].plan.artificially_fixed_p_nodes.insert(0, q);
                result = true;
            }
        }
        result
    }

    /// The p node loop of `DCM2_artificially_fixed::unfix_and_resolve(last)` (0xb41720) of the partition `p`, before
    /// the loop of the g nodes. The result is `true` if the stack had a p node. O(n) in the stack.
    ///
    /// Each p node q of the stack, from the top, leaves the stack and gets:
    ///
    /// 1. `DCM2_p_node::fix(0)` ([`Self::fix_internal_p_node`]): q becomes free.
    /// 2. Slot 58 (`prune(15)`) of the PARAMETER_VALUE d node of the parameter bond of q (+120):
    ///    `prune_without_t_nodes` (0x4144f0) with the status 15.
    /// 3. The help object of the end of q (`DCM2_p_node::enquire_help_point`, 0x853070): a locked object (+28 or +32
    ///    is 1) gets 0 at +28, and +32 gets 0.
    /// 4. The bit 0x20 of the d node of the bond of q (+112) becomes 0.
    /// 5. The graph node (`DCM2_g_node::graph_node`: the set of a set member, or the node) of the g node of the
    ///    parameter bond and then of its pair: a node with a status that is not 11 moves to the head of
    ///    `unknown_list` (slot 20). The p node has no s node at +144 in the port.
    ///
    /// The caller then calls `resolve_more`.
    pub fn unfix_artificially_fixed_p_nodes(&mut self, p: Id<Partition>) -> bool {
        let stack = std::mem::take(&mut self.partitions[p].plan.artificially_fixed_p_nodes);
        for &q in &stack {
            self.fix_internal_p_node(q);
            let parameter = self.p_nodes.nodes[q]
                .parameter_bond
                .expect("a p node of fix_p_nodes (0xb41320) has its parameter bond");
            self.prune_without_t_nodes(
                self.bonds[parameter].d_node,
                crate::model::status::NodeStatus::Redundant,
            );
            let bond = self.p_nodes.nodes[q].bond;
            let d = self.bonds[bond].d_node;
            let end = usize::from(self.d_nodes[d].bonds[1] == bond);
            let help = &mut self.d_nodes[d].data.parameters[end]
                .as_mut()
                .unwrap_or_else(|| {
                    panic!("DCM2_p_node::enquire_help_point (0x853070) of a p node with no help parameter")
                })
                .help;
            if help.locked() {
                help.dword_28 = 0;
            }
            help.dword_32 = 0;
            self.d_nodes[d].flags &= !FIXED_PARAMETER;
            let first = self.bonds[parameter].g_node;
            for g in [first, self.other_node(parameter)] {
                // `DCM2_g_node::graph_node` (0x5e52e0): the set of a set member, or the node.
                let g = self.my_set(g).unwrap_or(g);
                if self.s_status(g) != RESOLVED {
                    let unknown = self.partitions[p].unknown;
                    crate::model::list::move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(unknown), None);
                }
            }
        }
        !stack.is_empty()
    }

    /// `DCM2_g_node::parameter_node(h)` (0x854f50) of `g`: the p node of the bond `h`, or `None`. O(n) in the p nodes of
    /// the original of `g`.
    ///
    /// 1. A d node of `h` that is not a PARAMETER_VALUE (46) and has no bit 0x10 of +296 gives `None`.
    /// 2. An internal equal parameter value (`an_internal_equal_parameter_value`: the type 46 with an equal parameter
    ///    handler) on the first bond gives `equal_para_pnode`, the p node of its handler.
    /// 3. Slot 78 (`var_para_d_node`) is `true` only for a `DCM2_var_para_d_node`: the first bond gives its slot 182
    ///    (`var_para_pnode`). Then a type 46 with `h` that is not the first bond (+120) gives `None`.
    /// 4. The walk of the p node list (+184) of the original of `g` (slot 63), from the head: for the type 46, the first
    ///    p node whose bond +120 is `h`, else the first p node whose bond +112 is `h`.
    #[must_use]
    pub fn parameter_node_of_bond(&self, g: Id<GNode>, h: Id<Bond>) -> Option<Id<PNode>> {
        let d = self.bonds[h].d_node;
        let node = &self.d_nodes[d];
        let parameter_value = node.kind.0 == 46;
        if !parameter_value && node.flags & D_HAS_P_NODE == 0 {
            return None;
        }
        let first = node.bonds[0] == h;
        if parameter_value
            && first
            && let Some(super::equal_distance::EqualLink::Parameter { p_node, .. }) = node.equal
        {
            return Some(p_node);
        }
        if first && let Some(p) = self.var_para_pnode(d) {
            return Some(p);
        }
        if parameter_value && !first {
            return None;
        }
        let list = self.p_nodes.by_g.get(&self.split_original(g))?;
        nodes_of(&self.p_nodes.nodes, &self.p_nodes.lists, *list)
            .into_iter()
            .find(|&p| {
                let q = &self.p_nodes.nodes[p];
                if parameter_value {
                    q.parameter_bond == Some(h)
                } else {
                    q.bond == h
                }
            })
    }

    /// `DCM2_g_node::set_p_node_compute_statuses(status, a2)` (0x8563d0) of `g`: the p nodes at the two ends of the
    /// bonds of `g` get the internal status `status`. O(b·n) for b bonds and n p nodes.
    ///
    /// The walk takes each bond of the list +168, from the head, for the count of the list. With `a2` false, only a bond
    /// whose other bond (+64) has a passive state (+52) that is not 0 counts. For such a bond, `parameter_node` of the g
    /// node of the first bond of the d node, then of the second bond ([`Self::parameter_node_of_bond`]). A p node with a
    /// fixed state (+248) that is not 0 gets slot 29 (`DCM2_s_node::set_status(status, false)`, 0x9d6660): the status
    /// goes into the slot of the apply-transforms state.
    ///
    /// `gdb` measured the first `re_evaluate` of `x2_comsol_spline`: 30 walks find 32 p nodes, and each one is fixed,
    /// thus no status changes. The later solves of the scenario give 12 writes. `b3_comsol_spline` has 12 walks and no
    /// write.
    pub fn set_p_node_compute_statuses(&mut self, g: Id<GNode>, status: i32, a2: bool) {
        let k = status_slot(self.globals.apply_state.0);
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
            if !a2 && !self.bonds[pair].passive {
                continue;
            }
            let [h1, h2] = self.d_nodes[self.bonds[h].d_node].bonds;
            let ends = [
                self.parameter_node_of_bond(self.bonds[h1].g_node, h1),
                self.parameter_node_of_bond(self.bonds[h2].g_node, h2),
            ];
            for p in ends.into_iter().flatten() {
                let node = &mut self.p_nodes.nodes[p];
                if node.fixed != FixedState::FIXED {
                    node.s_status[k] = status;
                }
            }
        }
    }

    /// `DCM2_d_node::find_pnodes(&p1, &p2)` (0x8564b0) of `d`: the p node of the first bond (+120) and the p node of its
    /// other bond (+64), each from `DCM2_g_node::parameter_node(h)` of the g node of the bond
    /// ([`Self::parameter_node_of_bond`]). O(n) in the p nodes of the two g nodes.
    #[must_use]
    pub fn find_pnodes(&self, d: Id<DNode>) -> [Option<Id<PNode>>; 2] {
        let h1 = self.d_nodes[d].bonds[0];
        let h2 = self.bonds[h1]
            .pair
            .expect("a bond of a d node has the other bond (+64)");
        [h1, h2].map(|h| self.parameter_node_of_bond(self.bonds[h].g_node, h))
    }

    /// The dimension end of the bond of the p node `p` (`DCM2_h_node::dim_end`, 0x61dc70): the end of the dimension
    /// data of the d node of the bond, by the position of the bond in the d node. O(1).
    ///
    /// # Panics
    ///
    /// For an end with no help parameter: the original reads a null help object.
    fn p_node_end(&self, p: Id<PNode>) -> ParameterEnd {
        let h = self.p_nodes.nodes[p].bond;
        let node = &self.d_nodes[self.bonds[h].d_node];
        let i = usize::from(node.bonds[1] == h);
        node.data.parameters[i]
            .unwrap_or_else(|| panic!("DCM2_h_node::dim_end (0x61dc70) of a p node with no help parameter"))
    }

    /// `DCM2_p_node::discon_side()` (0x8543a0) of `p`: `DCM2_dimension_data::pn_discon_side` (slot 10, 0x382930) of
    /// the end of the bond of the p node. The dimension data of the port is not single-geometry data (slot 6), thus
    /// the end is the end of the parametric, by the position of the bond in the d node. An end with no help parameter
    /// gives 2. O(1).
    pub(crate) fn p_node_discon_side(&self, p: Id<PNode>) -> i32 {
        let h = self.p_nodes.nodes[p].bond;
        let node = &self.d_nodes[self.bonds[h].d_node];
        let i = usize::from(node.bonds[1] == h);
        node.data.parameters[i].as_ref().map_or(PN_DEFAULT, end_discon_side)
    }

    /// The internal status of the p node `p` in the slot of the apply state (`DCM2_s_node::status`). O(1).
    pub(crate) fn p_s_status(&self, p: Id<PNode>) -> i32 {
        self.p_nodes.nodes[p].s_status[status_slot(self.globals.apply_state.0)]
    }

    /// `DCM2_d_node::enquire_computed_help_parameter(g, &t)` (slot 198, 0x400930) of `d` in the apply state `state`:
    /// the parameter of the help point of the end of `g` (`DCM2_dim_end::parameter_value`, 0x389830: slot 4 of the help
    /// object with `true`). The end is the first end if `g` is the g node of the first bond or the reference +256, else
    /// the second end if `g` is the g node of the second bond or the reference +264 ([`Self::reference_ends`]). O(1).
    ///
    /// A bond on a copy of a geometry has the original at its reference, and [`Self::parametric`] gives that original
    /// for a p node. The CAD session of the seed 18219 asks the end of such a reference.
    ///
    /// # Panics
    ///
    /// For a `g` that is not at an end: the original then gives 0 with no value, which no caller reads. Also for an
    /// end with no help parameter.
    fn computed_help_parameter(&self, d: Id<DNode>, g: Id<GNode>, state: ApplyState) -> f64 {
        let node = &self.d_nodes[d];
        let [h1, h2] = node.bonds;
        let [r1, r2] = self.reference_ends(d);
        let i = if g == self.bonds[h1].g_node || g == r1 {
            0
        } else if g == self.bonds[h2].g_node || g == r2 {
            1
        } else {
            not_ported(
                "enquire_computed_help_parameter of a g node that is not at an end of the d node",
                0x40_0930,
            )
        };
        let Some(end) = node.data.parameters[i] else {
            panic!("DCM2_dim_end::parameter_value (0x389830) of an end with no help parameter")
        };
        end.help.parameter(state, true)
    }

    /// `DCM2_p_node::values_differ(f, at)` (0x8534c0) of the p node `p`: `true` if the parameter of the help point of
    /// the p node in the state `at` and in the present state differ by more than a tolerance. O(p²) in the degree of
    /// the spline.
    ///
    /// 1. The tolerance τ is the parametric accuracy of the curve (slot 187).
    /// 2. t is `DCM2_p_node::parameter_value` (0x853440), snapped with slot 227. The port keeps no discontinuity map:
    ///    `snapped_parameter` gives t (refer to `parameter_values_equal`).
    /// 3. P′ at t from slot 61 with `transformed` = 1 and the side of the end (`DCM2_dim_end::pn_discon_side`,
    ///    0x389400). If |P′| > E (the manager globals +104, `comisd` with `ja`), τ = `maxsd((10.0 · Lg) / |P′|, τ)`.
    /// 4. The p node +144 (a variable g node) is null: no function of the port makes such a variable.
    /// 5. The worse t status of the two g nodes of the d node, each the worse of +216 and the t status of the slot of
    ///    `at` (2 for `at` = 0). The status 1 or `f` gives τ = (L / (10.0 · Lg)) · τ, with L the linear resolution of
    ///    the manager globals (+88) and Lg the linear accuracy of the g2 globals (+88), in that order of operations.
    /// 6. If slot 6 of the dimension data (`single_geometry`) is 0, v1 is slot 198 (`enquire_computed_help_parameter`,
    ///    0x400930) in the state `at` (`DCM2_apply_transforms`), and v0 is slot 198 in the present state. Else v1 and v0
    ///    are `enquire_computed_help_parameter(active_end, v)` (0x407760): `parameter(true)` of the end 0 for the bond
    ///    +120 of the d node, else of the end 1.
    /// 7. The result is |v0 − v1| > τ (`comisd` with `setnbe`, thus a NaN gives `false`).
    ///
    /// The bits of τ agree with `gdb` for the four p nodes of the first solves of `b3_comsol_spline` and
    /// `x2_comsol_spline`. At the end t = 1.0 of the spline of b3, P′ = (1.5, −6.0) and τ = 0x3d343617e4be7f57, after
    /// `regenerate_during_compute` (0x8fd980) writes the control point 2 = (3.5, 2.0) into the curve in the state 4
    /// (refer to [`super::spline_shape`]). At t = 0.0, P′ = (3.0, 6.0) and τ = 0x3d32a24742139ed9.
    ///
    /// A conic has the limits 1 and 0 (`parametric_limits`, 0x305a80), no discontinuity, and the conic evaluator as
    /// slot 61. `gdb` measured τ = E (0x3ce4000000000000) at the step 1 for the two p nodes of the implied COINCIDENT
    /// constraints of the conic of the seed 295 of the `api` profile: the limits +408 and +416 are 1 and 0.
    ///
    /// # Panics
    ///
    /// An ellipse has the accuracy of the limits 2π and 0 (`DCM2_parametric::parametric_accuracy`, 0x76d350), no
    /// discontinuity, and the ellipse evaluator (0x443870, or the evaluator of a copy) as slot 61.
    ///
    /// # Panics
    ///
    /// For a p node on a geometry that is not a spline, a conic, a parametric curve, or an ellipse (the slots 187, 227,
    /// and 61 of the other parametric types), and for the panics of the called functions.
    #[must_use]
    pub fn p_node_values_differ(&self, p: Id<PNode>, f: bool, at: ApplyState) -> bool {
        let g = self.parametric(p);
        let kind = self.geometry(g).kind;
        if !matches!(
            kind,
            GeometryKind::SPLINE | GeometryKind::CONIC | GeometryKind::PARAMETRIC | GeometryKind::ELLIPSE
        ) {
            not_ported(
                &format!("DCM2_p_node::values_differ of a p node on the geometry type {}", kind.0),
                0x85_34c0,
            );
        }
        let r = &self.globals.resolutions;
        let lg = self.globals.linear_accuracy;
        let conic = kind == GeometryKind::CONIC;
        // Slot 187: the accuracy of the limits of a spline or a conic, and the accuracy +440 of a parametric curve
        // of the application (`DCM2_parametric::parametric_accuracy`, 0x76d350).
        let mut tolerance = if conic {
            crate::model::help_parameter::ParametricLimits {
                limited: true,
                hi: 1.0,
                lo: 0.0,
            }
            .accuracy(r.relative)
        } else if kind == GeometryKind::PARAMETRIC {
            self.parametric_curve(g).accuracy
        } else if kind == GeometryKind::ELLIPSE {
            crate::model::help_parameter::ParametricLimits::ELLIPSE.accuracy(r.relative)
        } else {
            self.spline(g).limits.accuracy(r.relative)
        };
        let end = self.p_node_end(p);
        let side = end_discon_side(&end);
        let mut t = end.help.parameter(self.globals.apply_state, true);
        if kind == GeometryKind::PARAMETRIC {
            t = self.parametric_curve(g).discontinuities.snapped_parameter(t);
        }
        let globals = self.bond_globals();
        let geometry = self.bond_geometry(g);
        let first: Vec2 = if kind == GeometryKind::ELLIPSE {
            super::equal_derivative::derivatives(&geometry, &globals.view, t, side, lg).0
        } else if conic {
            geometry.conic_evaluator(&globals.view, t, true).first
        } else if kind == GeometryKind::PARAMETRIC {
            // Slot 61 with P′ only.
            geometry
                .parametric_app_evaluator(&globals.view, t, true, side, [false, true, false])
                .first
        } else {
            geometry.spline_evaluator(&globals.view, t, true, side).first
        };
        if first.length() > r.relative {
            tolerance = maxsd((TOLERANCE_FACTOR * lg) / first.length(), tolerance);
        }
        let d = self.bonds[self.p_nodes.nodes[p].bond].d_node;
        let h1 = self.d_nodes[d].bonds[0];
        let h2 = self.bonds[h1]
            .pair
            .expect("a bond of a d node has the other bond (+64)");
        let worse = |h: Id<Bond>| {
            let node = &self.g_nodes[self.bonds[h].g_node];
            let t_at = if at.0 == 0 {
                TStatus::Exact
            } else {
                node.t_status[at.slot()]
            };
            node.t_status[0].worse(t_at)
        };
        if worse(h1).worse(worse(h2)) == TStatus::Resolution || f {
            // 0x853860: `divsd` of L by 10·Lg, then `mulsd` with τ (a product of two values is commutative).
            tolerance *= r.linear / (TOLERANCE_FACTOR * lg);
        }
        if self.d_nodes[d].data.single_geometry {
            // `enquire_computed_help_parameter(active_end(h), v)` (0x407760) of the d node: the end 0 for the bond
            // +120 of the d node, else the end 1.
            let i = usize::from(self.p_nodes.nodes[p].bond != h1);
            let Some(end) = self.d_nodes[d].data.parameters[i] else {
                panic!("DCM2_dim_end::parameter_value (0x389830) of an end with no help parameter")
            };
            let (then, now) = (
                end.help.parameter(at, true),
                end.help.parameter(self.globals.apply_state, true),
            );
            return (now - then).abs() > tolerance;
        }
        let then = self.computed_help_parameter(d, g, at);
        let now = self.computed_help_parameter(d, g, self.globals.apply_state);
        (now - then).abs() > tolerance
    }

    /// `set_p_node_solved_status(g, f)` (0xb476e0) in `set_solved_statuses`: each p node of the p node list of `g`
    /// (slot 216, `DCM2_g_node::p_list`: the list +184), from the head, gets the internal status 13 if
    /// [`Self::p_node_values_differ`] with `f` and the state `at`, else 12 (slot 29, `DCM2_s_node::set_status(s,
    /// false)`). `at` is 5 for the states 4, 5, 8, and 13, and 2 for each other state (0xb47738 thru 0xb47788): the
    /// function does not read option 17703. O(n) in the p nodes of `g`.
    ///
    /// The fixed state of a p node has no effect: `gdb` measured the status 12 on the fixed p nodes of the two COMSOL
    /// spline scenarios.
    pub fn set_p_node_solved_status(&mut self, g: Id<GNode>, f: bool) {
        let Some(&list) = self.p_nodes.by_g.get(&g) else {
            return;
        };
        let k = status_slot(self.globals.apply_state.0);
        let at = jiggled_state(self.globals.apply_state, false);
        for p in nodes_of(&self.p_nodes.nodes, &self.p_nodes.lists, list) {
            let status = if self.p_node_values_differ(p, f, at) {
                UNDER_DEF
            } else {
                WELL_DEF
            };
            self.p_nodes.nodes[p].s_status[k] = status;
        }
    }

    /// `DCM2_p_node::check_solved_status()` (0xb4b560) of `p`: a p node with an internal status that is not 13 does
    /// not change. O(n·b) in the nodes that the checks reach.
    ///
    /// c is the d node of the bond of `p`. The data of c is not single-geometry data (slot 6) in the port, thus:
    ///
    /// 1. A TANGENT c of a line and a parametric curve of the application (the types 1 and 4) asks slot 63 of the
    ///    curve (`locally_linear`) at the parameter of the end of the curve: a named stop.
    /// 2. With g1 and g2 the g nodes of the two bonds of c: if each of them has the internal status 12 or the fixed
    ///    state (+140) 0 or 1, and one of them has the status 12, the p node gets the status 12 (slot 29). Then slot
    ///    104 (`check_solved_status`, [`Self::check_solved_status_of_node`]) of g1 and of g2, and
    ///    `DCM2_ud_wd_check_p_node_statuses_of_p_node` (0xb4b830): this function for each p node of
    ///    [`Self::find_equal_p_nodes`], from the top of the stack.
    /// 3. Else, if a p node of [`Self::find_equal_p_nodes`] has the status 12, the same changes as in step 2.
    ///
    /// # Panics
    ///
    /// For the TANGENT of a line and a parametric curve (task C.1gc), and for the panics of the checks of the g nodes.
    pub fn check_p_node_solved_status(&mut self, p: Id<PNode>) {
        let k = status_slot(self.globals.apply_state.0);
        if self.p_nodes.nodes[p].s_status[k] != UNDER_DEF {
            return;
        }
        let c = self.bonds[self.p_nodes.nodes[p].bond].d_node;
        let [h1, h2] = self.d_nodes[c].bonds;
        let [g1, g2] = [h1, h2].map(|h| self.bonds[h].g_node);
        let kinds = [g1, g2].map(|g| self.geometry(g).kind.0);
        if self.d_nodes[c].kind == ConstraintKind::TANGENT && kinds.contains(&1) && kinds.contains(&4) {
            not_ported(
                "slot 63 (locally_linear, 0x7701c0) of a parametric curve in DCM2_p_node::check_solved_status",
                0xb4_b560,
            );
        }
        // The fixed state +140 is an unsigned compare (`<= 1u`).
        let settled = |s: &Self, g: Id<GNode>| {
            s.g_nodes[g].s_status[k] == WELL_DEF || u32::try_from(s.g_nodes[g].fixed.0).is_ok_and(|f| f <= 1)
        };
        let well_defined = settled(self, g1)
            && settled(self, g2)
            && (self.g_nodes[g1].s_status[k] == WELL_DEF || self.g_nodes[g2].s_status[k] == WELL_DEF);
        let well_defined = well_defined
            || self
                .find_equal_p_nodes(p)
                .into_iter()
                .any(|q| self.p_nodes.nodes[q].s_status[k] == WELL_DEF);
        if !well_defined {
            return;
        }
        self.p_nodes.nodes[p].s_status[k] = WELL_DEF;
        self.check_solved_status_of_node(g1);
        self.check_solved_status_of_node(g2);
        for q in self.find_equal_p_nodes(p) {
            self.check_p_node_solved_status(q);
        }
    }

    /// `DCM2_g_node::set_p_node_statuses()` (0x8561d0) of `g`: the public status +256 of each p node of the p node list
    /// of `g` (+184), from the head, from the internal status of the d node of its bond. A fixed p node (+248 is 0)
    /// does not change. O(n) in the p nodes of `g`.
    ///
    /// | d node status | +256 |
    /// |---|---|
    /// | 0 | 4 |
    /// | 1 thru 3 | 3 |
    /// | 4, 5 | 9 |
    /// | 6, 7 | 6, 7 |
    /// | 8, 9 | 8 |
    /// | 10 | 9 |
    /// | 11 thru 13 | 2 for a frozen p node, the map `CSWTCH.576` of the internal status of a free p node, else 0 |
    /// | 14 thru 16 | 0 |
    /// | other | no change |
    ///
    /// The statuses 4 and 5 read the `DCM2_evaluation` object at the partition +3280 (slot 28, `idim_sys`): a null
    /// object gives 9 (`LABEL_21`), else the case of the statuses 11 thru 13. Its only writer `set_evaluator`
    /// (0x65dfd0) has no caller, thus the object is null.
    ///
    /// `gdb` measured the free p node of `x2_comsol_spline` (`re_evaluate` 6 thru 8): the d node status 11 and the
    /// p node status 12 give 10.
    pub fn g_set_p_node_statuses(&mut self, g: Id<GNode>) {
        let Some(&list) = self.p_nodes.by_g.get(&g) else {
            return;
        };
        let k = status_slot(self.globals.apply_state.0);
        for p in nodes_of(&self.p_nodes.nodes, &self.p_nodes.lists, list) {
            let node = &self.p_nodes.nodes[p];
            if node.fixed == FixedState::FIXED {
                continue;
            }
            let d = self.bonds[node.bond].d_node;
            let status = match self.d_nodes[d].s_status[k] {
                0 => 4,
                1..=3 => 3,
                6 => 6,
                7 => 7,
                8 | 9 => 8,
                4 | 5 | 10 => 9,
                11..=13 if node.fixed == FixedState::FROZEN => 2,
                11..=13 if node.fixed == FixedState::FREE => g_node_status_of(node.s_status[k]),
                11..=16 => 0,
                _ => continue,
            };
            self.p_nodes.nodes[p].status = status;
        }
    }

    /// `set_p_node_statuses(list)` (0x62e1e0) at the end of `process_g_node_statuses` (0x633df0):
    /// [`Self::g_set_p_node_statuses`] on each node of `list`, from the head. O(n) in the nodes and their p nodes.
    ///
    /// A node with a set type bit (0x4000380) also gives the call to each member of slot 26, from the head.
    ///
    /// # Panics
    ///
    /// For a relative transform node in a partition with p nodes (the port keeps no member list for it, task B.5),
    /// and for the panics of [`Self::g_set_p_node_statuses`].
    pub fn set_p_node_statuses(&mut self, p: Id<Partition>, list: Id<NodeList<GNode>>) {
        const SET_TYPE_BITS: u32 = 0x0400_0380;
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            self.g_set_p_node_statuses(g);
            if self.is_app_set(g) {
                for m in self.set_members(g) {
                    self.g_set_p_node_statuses(m);
                }
            } else if self.geometry(g).type_bit & SET_TYPE_BITS != 0 {
                self.stop_at_p_nodes_in(p, "set_p_node_statuses of the members of a set", 0x62_e1e0);
            }
        }
    }

    /// `DCM2_p_node_list::output_status(sel)` (0x8546e0) of the p node list of `g`, in
    /// `DCM2_g_node_data::output_status` (0x5de910) between the status callback and the under-defined callback of the
    /// node: each p node with the application bit (bit 0 of +184), from the head, sends `p_status(old, +256)` if old is
    /// not +256. Old is +260 for `sel` and +252 else (0x854704): the opposite index of the g node. O(n) in the p nodes.
    ///
    /// The p nodes of the COMSOL scenarios have no application bit, thus they send no callback. The p node of
    /// `cb_parametric_closed` sends `p_status` after its first solve.
    pub fn p_node_list_output_status(&self, g: Id<GNode>, sel: bool) {
        let Some(&list) = self.p_nodes.by_g.get(&g) else {
            return;
        };
        for p in nodes_of(&self.p_nodes.nodes, &self.p_nodes.lists, list) {
            let node = &self.p_nodes.nodes[p];
            if node.flags & APPLICATION == 0 {
                continue;
            }
            // `DCM2_pn_change_status` (0x5c2240) with the version option 10060, as in `p_change_status`.
            self.p_change_status(node.previous_status[usize::from(sel)], node.status, node.app);
        }
    }

    /// The last loop of `set_solved_statuses` (0xb4ca80, the decompiled lines 198 thru 217) on the nodes `nodes` of the
    /// resolved list: for each bond of the bond list +168 of each node, from the head, [`Self::find_pnodes`] of its d
    /// node, then [`Self::check_p_node_solved_status`] of the first and of the second p node. A d node between two
    /// nodes of the list thus gets two walks. O(b·n) for b bonds and n p nodes.
    pub fn check_p_node_solved_statuses(&mut self, nodes: &[Id<GNode>]) {
        for &g in nodes {
            for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
                for p in self.find_pnodes(self.bonds[h].d_node).into_iter().flatten() {
                    self.check_p_node_solved_status(p);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::kinds::ConstraintKind;
    use crate::model::list::move_to_list;
    use crate::system::System;
    use crate::system::test_app::{Shape, TestApp};

    /// Two points 1 and 2 with the distance 10 in the system dimension list of their partition, as a TANGENT.
    fn system() -> (System<TestApp>, crate::model::arena::Id<crate::system::Partition>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([1.0, 0.0]));
        app.dimensions.insert(10, (DType::Distance, 1.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let a = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let b = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let d = s.add_d(AppPtr::from_addr(10), a, b).expect("a distance");
        let p = s.partition_of(a);
        let list = s.partitions[p].system_dimensions;
        move_to_list(&mut s.d_nodes, &mut s.d_lists, d, Some(list), None);
        s.d_nodes[d].kind = ConstraintKind::TANGENT;
        (s, p)
    }

    #[test]
    fn fix_p_nodes_does_nothing_without_a_normal() {
        let (mut s, p) = system();
        assert_eq!(s.globals.options.get(super::NORMAL_OPTION), 1, "the preset value");
        assert!(!s.fix_p_nodes(p), "no NORMAL constraint");
        s.partitions[p].global_data.normals = 1;
        let _ = s.globals.options.set_key(super::NORMAL_OPTION, 0, || false);
        assert!(!s.fix_p_nodes(p), "the normal translation");
    }

    #[test]
    fn a_tangent_with_no_normal_d_node_gets_no_fix_of_its_p_nodes() {
        let (mut s, p) = system();
        s.partitions[p].global_data.normals = 1;
        // Slot 212 (`my_normal_d_node`) of a TANGENT that is not a normal support d node gives null.
        assert!(!s.fix_p_nodes(p));
    }
}
