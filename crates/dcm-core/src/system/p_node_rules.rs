//! The p node rules of `DCM2_idimension_system::prune_overconstrained` (0x644410). The decompiled lines of the calls:
//!
//! | Line | Function | Port |
//! |---|---|---|
//! | 396 | `DCM2_equal_para_imply` (0x469780): the constructor keeps the unknown list and the system dimension list | no state |
//! | 1003 | `DCM2_equal_para_imply::imply` (0x46a320) | [`System::equal_para_imply`] |
//! | 1477, 2106 | `DCM2_add_offset_equal_parameters` (0x46b680) | [`System::add_offset_equal_parameters`] |
//! | 1915 | `DCM2_prune_part_symmetries` (0xa9b8d0), which calls `prune_fixed_p_node_symmetries` (0xa90120) | [`System::prune_part_symmetries`] (the module `graph_rules::part_symmetries`) |
//! | 2095 | `DCM2_equal_para_imply::prune_redundant_equal_d_nodes` (0x469840) | [`System::prune_redundant_equal_d_nodes`] |
//! | 2110 | `mark_effectively_fixed_p_nodes` (0x855c00) | [`System::mark_effectively_fixed_p_nodes`] |
//! | 2115 | `DCM2_process_equal_parameters` (0x46c5d0) | [`System::process_equal_parameters`] |
//! | 2120 | `DCM2_prune_fixed_pnode_identities` (0xa20fb0) | [`System::prune_fixed_pnode_identities`] |
//! | 2127 | `DCM2_prune_equal_derivative_cases` (0x4613d0) | [`System::prune_equal_derivative_cases`] |
//! | 2168 | `DCM2_process_equal_para_fixed_norm` (0x46c510) | [`System::process_equal_para_fixed_norm`] |
//!
//! `gdb` measured each call of the table in the solve of `e2_p_node_term` (step 23) and of `b3_comsol_spline` (step
//! 19), in the sequence of the table. Each rule after the line 1915 changes nothing in the two scenarios. The port of
//! each rule is the path of the measure, and a named stop where the rule can act.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::equal_distance::EqualLink;
use super::nodes::{Bond, DNode, FixedState, GNode};
use super::p_node::{EFFECTIVELY_FIXED, PNode, not_ported};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;

/// The type bits of a set geometry (0x4000380).
const SET_TYPE_BITS: u32 = 0x0400_0380;
/// The bit 0x40 of the d node flag word +296: an equal parameter bond (`prune_equal_parameter_bonds`, 0x4078c0).
const EQUAL_PARAMETER_BOND: u32 = 0x40;

impl<F: Application> System<F> {
    /// `DCM2_equal_para_imply::imply(global_data)` (0x46a320) of the partition `p` (decompiled line 1003 of
    /// `prune_overconstrained`). O(n + h²) in the system dimension list and the hes nodes of each class.
    ///
    /// The result is `false` with no other step if the global data count +68 (the EQUAL_PARAMETER d nodes) is 0.
    /// Else the walk of the system dimension list (+144), from the head: each internal equal parameter value
    /// (`an_internal_equal_parameter_value`) whose equal parameter (slot 77) has no walk flag gets the flag. Then
    /// `imply_ep_case_1` (0x4698e0) or the result so far calls `imply_ep_case_2` (0x46a060), and the result becomes
    /// `true`. Else the result is the result of `imply_ep_case_2`. At the end the flags go.
    ///
    /// # Panics
    ///
    /// For the panics of the two cases.
    pub fn equal_para_imply(&mut self, p: Id<Partition>) -> bool {
        if self.partitions[p].global_data.equal_parameters == 0 {
            return false;
        }
        let mut flagged: Vec<Id<GNode>> = Vec::new();
        let mut result = false;
        for d in nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].system_dimensions) {
            let Some(size) = self.internal_equal_parameter_value_size(d) else {
                continue;
            };
            if flagged.contains(&size) {
                continue;
            }
            flagged.push(size);
            if self.imply_ep_case_1(size) || result {
                let _ = self.imply_ep_case_2(size);
                result = true;
            } else {
                result = self.imply_ep_case_2(size);
            }
        }
        result
    }

    /// The equal parameter of `d` if `d` is an internal equal parameter value: `an_internal_equal_parameter_value`
    /// (0x40caa0, the handler +288 is not null and the type is 46), then slot 77 (`equal_size`). O(1).
    fn internal_equal_parameter_value_size(&self, d: Id<DNode>) -> Option<Id<GNode>> {
        match self.d_nodes[d].equal {
            Some(EqualLink::Parameter { size, .. }) if self.d_nodes[d].kind.0 == 46 => Some(size),
            _ => None,
        }
    }

    /// The parts of a hes node `x` of an equal parameter for `imply_ep_case_1` and `imply_ep_case_2`: the d node of
    /// the p node of `x` (the support d node), the g node of the first bond of `x` (the curve), and the g node of the
    /// second bond (the other end). O(1).
    fn equal_parameter_hes_parts(&self, x: Id<DNode>) -> (Id<DNode>, Id<GNode>, Id<GNode>) {
        let p = self
            .equal_para_pnode(x)
            .expect("an internal equal parameter value has a p node");
        let owner = self.bonds[self.p_nodes.nodes[p].bond].d_node;
        let [h1, h2] = self.d_nodes[x].bonds;
        (owner, self.bonds[h1].g_node, self.bonds[h2].g_node)
    }

    /// `DCM2_equal_para_imply::imply_ep_case_1(d, D)` (0x4698e0) of the equal parameter `size` of an internal equal
    /// parameter value. O(h² + b) in the active hes nodes.
    ///
    /// 1. The first active hes node, from the head, whose other end Q is a point, whose support d node S has a status
    ///    that is not 4 or 5, and the type 6 or 7. With no such node, the result is `false`.
    /// 2. Each active hes node Y, from the head, with its other end R, its curve C, and its support d node T: Y goes
    ///    if Q has an identity class (+144) and R has the same class, if C has no identity class or a class that is
    ///    not the class of the curve of step 1, if Q has a set and R has the same set, if T has the status 4 or 5 or
    ///    a type that is not 6 or 7, or if S and T have each a bit of 0xA0 in +296.
    /// 3. Else Y also goes if a COINCIDENT bond of Q (`store_all_bonds(6)`) has a partner with an identity class equal
    ///    to the class of R. Else a line, a circle, or an ellipse R gets `make_constraint(Q, COINCIDENT, R, D, null,
    ///    null, NOT_SPECIFIED, false, true)` (0x5f12d0): the d node goes onto the first stack of the imply object
    ///    (+1024), and Y onto the second (+2080, [`super::Partition::equal_para_implied`]). The result becomes `true`.
    ///    A point R gets `make_constraint(Q, IDENTICAL, R, D, null, null, NOT_SPECIFIED, false, true)`
    ///    ([`Self::make_identical`]) with no push, and the function returns `true` at once (decompiled lines 202 to
    ///    216).
    ///
    /// `gdb` measured step 3 in the wide session of the seed 19533: R is the line T of the NORMAL, the bonds of P give
    /// no class 3 of T in the first call, and the COINCIDENT of P and T follows. The second call finds it.
    ///
    /// # Panics
    ///
    /// For a curve R (a COINCIDENT with a help parameter), task B.3.
    fn imply_ep_case_1(&mut self, size: Id<GNode>) -> bool {
        let es = self.equal_size(size);
        let active = es.hes[..es.active.min(es.hes.len())].to_vec();
        let first = active.iter().find_map(|&x| {
            let (owner, curve, other) = self.equal_parameter_hes_parts(x);
            let status = self.d_status(owner);
            let found = self.geometry(other).kind == GeometryKind::POINT
                && !matches!(status, 4 | 5)
                && matches!(self.d_nodes[owner].kind.0, 6 | 7);
            found.then_some((owner, curve, other))
        });
        let Some((s, c, q)) = first else {
            return false;
        };
        let p = self.partition_of(q);
        let list = self.partitions[p].system_dimensions;
        let mut result = false;
        for y in active {
            let class = |s: &Self, g: Id<GNode>| s.g_nodes[g].identity_class;
            let (t, curve, r) = self.equal_parameter_hes_parts(y);
            let status = self.d_status(t);
            let skip = (class(self, q) > 0 && class(self, r) == class(self, q))
                || class(self, curve) <= 0
                || class(self, c) != class(self, curve)
                || (self.my_set(q).is_some() && self.my_set(r) == self.my_set(q))
                || matches!(status, 4 | 5)
                || !matches!(self.d_nodes[t].kind.0, 6 | 7)
                || (self.d_nodes[s].flags & 0xA0 != 0 && self.d_nodes[t].flags & 0xA0 != 0);
            if skip {
                continue;
            }
            let mut bonds = Vec::new();
            self.store_all_bonds_of_kind(q, ConstraintKind::COINCIDENT, None, &mut bonds);
            let target = class(self, r);
            let joined = bonds.iter().any(|&h| {
                let other = self.partner(h);
                class(self, other) > 0 && class(self, other) == target
            });
            if joined {
                continue;
            }
            match self.geometry(r).kind.0 {
                1 | 2 | 3 | 12 => {
                    let made = self.make_constraint(q, r, ConstraintKind::COINCIDENT, list);
                    self.update_type_classes_of_new_d(p, made);
                    self.partitions[p].equal_para_implied.push((made, y));
                    result = true;
                }
                0 => {
                    let _ = self.make_identical(p, q, r, list);
                    return true;
                }
                4..=6 | 18..=21 => not_ported(
                    "the COINCIDENT with a help parameter of DCM2_equal_para_imply::imply_ep_case_1",
                    0x46_98e0,
                ),
                _ => {}
            }
        }
        result
    }

    /// `DCM2_equal_para_imply::imply_ep_case_2(d, D)` (0x46a060) of the equal parameter `size` of an internal equal
    /// parameter value. O(h²) in the active hes nodes.
    ///
    /// 1. The first active hes node, from the head, whose other end L is a line and whose support d node S has a
    ///    status that is not 4 or 5 and the type 7 (TANGENT). With no such node, the result is `false`.
    /// 2. Each active hes node Y, from the head, with its other end M: Y can imply a PARALLEL of L and M if M is a
    ///    line, L has no identity class (+144) or M has a different class, the curve of Y has an identity class equal
    ///    to the class of the curve of step 1, L has no set or M has a different set, the support d node T of Y has a
    ///    status that is not 4 or 5 and the type 7, and S or T has no bit of 0xA0 in +296.
    ///
    /// The result is `false` if no Y can.
    ///
    /// # Panics
    ///
    /// For a Y that can: the PARALLEL of L and M (`make_constraint(8)`), task B.3.
    fn imply_ep_case_2(&self, size: Id<GNode>) -> bool {
        let es = self.equal_size(size);
        let active = &es.hes[..es.active.min(es.hes.len())];
        let first = active.iter().find_map(|&x| {
            let (owner, curve, other) = self.equal_parameter_hes_parts(x);
            let status = self.d_status(owner);
            let found = self.geometry(other).kind == GeometryKind::LINE
                && !matches!(status, 4 | 5)
                && self.d_nodes[owner].kind.0 == 7;
            found.then_some((owner, curve, other))
        });
        let Some((s, c, l)) = first else {
            return false;
        };
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        for &y in active {
            let (t, curve, m) = self.equal_parameter_hes_parts(y);
            let status = self.d_status(t);
            let can = self.geometry(m).kind == GeometryKind::LINE
                && (class(l) <= 0 || class(l) != class(m))
                && class(curve) > 0
                && class(curve) == class(c)
                && (self.my_set(l).is_none() || self.my_set(m) != self.my_set(l))
                && !matches!(status, 4 | 5)
                && self.d_nodes[t].kind.0 == 7
                && (self.d_nodes[s].flags & 0xA0 == 0 || self.d_nodes[t].flags & 0xA0 == 0);
            if can {
                not_ported(
                    "the implied PARALLEL of DCM2_equal_para_imply::imply_ep_case_2 (make_constraint)",
                    0x46_a060,
                );
            }
        }
        false
    }

    /// `DCM2_add_offset_equal_parameters(unknown_list, system_dimension_list, global_data)` (0x46b680) of the
    /// partition `p` (decompiled lines 1477 and 2106 of `prune_overconstrained`): the result is `false` with no other
    /// step if the global data count +36 (the offset curves) is 0. O(n·b) for n nodes and b bonds.
    ///
    /// Else each offset node of the unknown list (slot 12 of the node data) gets `add_offset_equal_para_case_1`
    /// (0x46abe0) and `_case_2` (0x466900). The two cases first need `any_equal_distances(g, base)` (0x4649b0): an
    /// active internal equal distance of the offset node whose other node has the identity class of the root of the
    /// tree (more than 0). With no such bond, the two cases give `false` and change nothing.
    ///
    /// # Panics
    ///
    /// For an offset node with such a bond: the walks and the p nodes of the two cases have no port.
    pub fn add_offset_equal_parameters(&self, p: Id<Partition>) -> bool {
        if self.partitions[p].global_data.offsets == 0 {
            return false;
        }
        let unknown = self.partitions[p].unknown;
        for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            if self.g_nodes[g].offset_parent.is_none() {
                continue;
            }
            let class = self.g_nodes[self.offset_root(g)].identity_class;
            let equal = self.active_bonds(g).into_iter().any(|h| {
                self.an_internal_equal_distance(self.bonds[h].d_node)
                    && class > 0
                    && self.g_nodes[self.other_node(h)].identity_class == class
            });
            if equal {
                not_ported(
                    "add_offset_equal_para_case_1 and _case_2 of DCM2_add_offset_equal_parameters with an internal \
                     equal distance between an offset node and its base",
                    0x46_b680,
                );
            }
        }
        false
    }

    /// `prune_fixed_p_node_symmetries(unknown_list, global_data)` (0xa90120) of the partition `p`. O(n + b) in the
    /// nodes of `unknown_list` and their bonds.
    ///
    /// The steps of the original:
    ///
    /// 1. If the global data counts +16, +20, and +28 (the ellipses, the parametric curves, and the splines) are all
    ///    0, the result is `false` with no other step.
    /// 2. For each g node of `unknown_list` from the head: if `an_alias_parametric` (0x591380) of its offset base
    ///    (slot 13 of the node data) is true and the node has no flag, `set_flag_on_identicals` (0x5efc50) gives the
    ///    flag to the node and its identicals, and the node goes onto a stack.
    /// 3. The active TANGENT bonds of the node (`store_all_active(7)`, 0x5ea880). With no such bond, the walk goes to
    ///    the next node.
    /// 4. The COINCIDENT bonds of the node, also the passive ones (`store_all_bonds(6)`, 0x5ecc80). With no such bond,
    ///    the walk goes to the next node.
    /// 5. Else, for each TANGENT bond to a line (the geometry type 1) with a p node that `use_t_nodes` or
    ///    `has_fixed_parameter` accepts, the walk reads the active SYMMETRY bonds of the line (`store_all_active(40)`)
    ///    and looks for a symmetry with the same equal parameter. Then `DCM2_rigid_star_node::prune_centre_component`
    ///    on the star of the symmetry bond. A line with no active SYMMETRY bond does nothing (measured with `gdb` in
    ///    the `feat` session of the seed 2952 with t nodes: `DCM2_h_node::star_partner` of the walk does not occur).
    /// 6. At the end, `reset_flag_on_identicals` on each node of the stack. The result is `true` if step 5 found a
    ///    symmetry.
    ///
    /// `gdb` measured `e2_p_node_term` (step 23): the counts (1, 0, 0), two points and the ellipse in the list, and
    /// no TANGENT bond on the ellipse. `b3_comsol_spline` (step 19): the counts (0, 0, 1), the spline and four points
    /// in the list, and no TANGENT bond on the spline. The result is `false` in the two scenarios. The flags of step 2
    /// change nothing after the function.
    ///
    /// # Panics
    ///
    /// For the offset base of an offset curve (`DCM2_offset_g_node_data::offset_base`, 0x769730), and where step 5
    /// can act: a TANGENT bond to a line with an active SYMMETRY bond, with a fixed parameter or in a partition that
    /// uses t nodes.
    pub fn prune_fixed_p_node_symmetries(&self, p: Id<Partition>) -> bool {
        let q = &self.partitions[p];
        let data = &q.global_data;
        if data.ellipses == 0 && data.parametrics == 0 && data.splines == 0 {
            return false;
        }
        let mut flagged = HashSet::new();
        for g in nodes_of(&self.g_nodes, &self.g_lists, q.unknown) {
            if !self.an_alias_parametric(self.offset_base(g)) || flagged.contains(&g) {
                continue;
            }
            self.flag_active_identicals(g, &mut flagged);
            let mut tangents = Vec::new();
            self.store_active_bonds_of_kind(g, ConstraintKind::TANGENT, None, &mut tangents);
            if tangents.is_empty() {
                continue;
            }
            let mut coincidents = Vec::new();
            self.store_all_bonds_of_kind(g, ConstraintKind::COINCIDENT, None, &mut coincidents);
            if coincidents.is_empty() {
                continue;
            }
            // Step 5 reads the active SYMMETRY bonds of the line (`store_all_active(40)`): a line with none does nothing.
            let acts = tangents.iter().any(|&h| {
                let line = self.other_node(h);
                let mut symmetries = Vec::new();
                if self.geometry(line).kind == GeometryKind::LINE
                    && (self.use_t_nodes(p) || self.has_fixed_parameter(h))
                {
                    self.store_active_bonds_of_kind(line, ConstraintKind::SYMMETRY, None, &mut symmetries);
                }
                !symmetries.is_empty()
            });
            if acts {
                not_ported(
                    "the symmetry of a TANGENT to a line with a fixed parameter in prune_fixed_p_node_symmetries",
                    0xa9_0120,
                );
            }
        }
        false
    }

    /// Slot 13 of the node data (`offset_base`) of the g node `g`: the g node of the node data (+8, 0x2813f0), or for
    /// an offset node the root of its tree (`DCM2_offset_g_node_data::offset_base`, 0x769730, refer to
    /// [`Self::offset_root`]). O(k) in the depth of the tree.
    pub(crate) fn offset_base(&self, g: Id<GNode>) -> Id<GNode> {
        self.offset_root(g)
    }

    /// `DCM2_h_node::has_fixed_parameter()` (0x859d90) of the bond `h`. O(1).
    ///
    /// 1. A bond with a t node (+80): `true` if the t node is not free (`DCM2_g_node::free`, 0x5e5510: the fixed state
    ///    +140 is more than 1, an unsigned compare). Else `true` if the t node has a type class in the state 3
    ///    (`fc_state`, fixed), and `false` with no class.
    /// 2. Else a p node (+88) with the fixed state 0 (+248) gives `true`, and no p node gives `false`.
    ///
    /// Measured with `gdb` in the `feat` session of the seed 193: the two calls of `make_para_point_coi` (0x25f690)
    /// of `DCM2_between_fixed` read the fixed t nodes of the two COINCIDENT constraints of the control points of the
    /// Bezier conic (`add_control_point_coi_if_required`, 0x310170), and make no second bond.
    #[must_use]
    pub fn has_fixed_parameter(&self, h: Id<Bond>) -> bool {
        if let Some(t) = self.bonds[h].t_node {
            if (0..=1).contains(&self.g_nodes[t].fixed.0) {
                return true;
            }
            return self
                .own_type_class(t)
                .is_some_and(|c| self.type_classes.class(c).state == crate::system::type_classes::FcState::Fixed);
        }
        self.p_nodes
            .by_bond
            .get(&h)
            .is_some_and(|&pn| self.p_nodes.nodes[pn].fixed == FixedState::FIXED)
    }

    /// The last 22 of the 29 abort tests of the decompiled lines 2064 to 2191 of `prune_overconstrained` (the tests of
    /// the lines 2097 to 2191), with the p node rules between them. The caller does the first seven tests (the lines
    /// 2064 to 2093). The result is `true` at an abort, and the tests and rules after it do not occur. O(n (n + b)) in
    /// the nodes of `unknown_list` and their bonds.
    ///
    /// The sequence of the original: [`Self::prune_redundant_equal_d_nodes`] (line 2095), 1 test,
    /// `DCM2_constraints_implied_by_offsets` in its prune form (line 2099), 1 test,
    /// [`Self::add_offset_equal_parameters`] (line 2106), 1 test, [`Self::mark_effectively_fixed_p_nodes`] (line
    /// 2110), 1 test, [`Self::process_equal_parameters`] (line 2115, without t nodes), 1 test,
    /// [`Self::prune_fixed_pnode_identities`] (line 2120), 1 test, [`Self::prune_equal_derivative_cases`] (line 2127,
    /// without t nodes), 2 tests, [`Self::transfer_patt_dist_to_val`] (line 2136), 8 tests,
    /// [`Self::process_equal_para_fixed_norm`] (line 2168), and 6 tests, with [`Self::prune_from_zero_radii`] (line
    /// 2187, the module `zero_radius_circles`) before the last one. The other rules of these lines are not p node
    /// rules: refer to the table of the module `prune_rules`.
    ///
    /// # Panics
    ///
    /// For the panics of the rules, and if [`Self::prune_fixed_pnode_identities`] gives `true`: then the original
    /// does `prune_identity` again (line 2121), which comes with task B.2 (part r).
    pub(crate) fn p_node_rules_at_prune_end(&mut self, p: Id<Partition>) -> bool {
        let tests = |s: &mut Self, n: usize| (0..n).any(|_| s.user_abort(false));
        self.prune_redundant_equal_d_nodes(p);
        if tests(self, 1) {
            return true;
        }
        // `DCM2_constraints_implied_by_offsets` in its prune form (line 2099): the caller does not read the result.
        let _ = self.constraints_implied_by_offsets(p, true);
        if tests(self, 1) {
            return true;
        }
        let _ = self.add_offset_equal_parameters(p);
        if tests(self, 1) {
            return true;
        }
        self.mark_effectively_fixed_p_nodes(p);
        if tests(self, 1) {
            return true;
        }
        if !self.use_t_nodes(p) {
            self.process_equal_parameters(p);
        }
        if tests(self, 1) {
            return true;
        }
        assert!(
            !self.prune_fixed_pnode_identities(p),
            "prune_identity after DCM2_prune_fixed_pnode_identities (0xa20fb0) comes with task B.2 (part r)"
        );
        if tests(self, 1) {
            return true;
        }
        if !self.use_t_nodes(p) {
            let _ = self.prune_equal_derivative_cases(p);
        }
        // `DCM2_simplify_patterned_configuration` (line 2132) comes after the first test, and
        // `DCM2_transfer_patt_dist_to_val` (line 2136) after the second.
        if tests(self, 2) {
            return true;
        }
        let _ = self.transfer_patt_dist_to_val(p);
        if tests(self, 8) {
            return true;
        }
        let _ = self.process_equal_para_fixed_norm(p);
        // `DCM2_prune_implied_by_midstars` (line 2172) after the first of the six tests.
        if tests(self, 1) {
            return true;
        }
        let _ = self.prune_implied_by_midstars(p);
        // `DCM2_prune_from_zero_radii` (line 2187) comes after the fourth of the last five tests. The caller does not
        // read its result.
        if tests(self, 4) {
            return true;
        }
        let _ = self.prune_from_zero_radii(p);
        tests(self, 1)
    }

    /// Return the active bonds of `g` with the constraint type `kind` from the top of the stack (the last push first):
    /// `DCM2_g_node::store_all_active(kind, stack, null)` (0x5ea880). The callers read the stack from the index 0,
    /// which is the top. O(n + b) in the identicals of `g`.
    pub(super) fn active_of_kind(&self, g: Id<GNode>, kind: ConstraintKind) -> Vec<Id<Bond>> {
        let mut out = Vec::new();
        self.store_active_bonds_of_kind(g, kind, None, &mut out);
        out.reverse();
        out
    }

    /// Return the nodes of the unknown list of the partition `p`, from the head. O(n).
    fn unknown_nodes(&self, p: Id<Partition>) -> Vec<Id<GNode>> {
        nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown)
    }

    /// `DCM2_equal_para_imply::prune_redundant_equal_d_nodes()` (0x469840, decompiled line 2095 of
    /// `prune_overconstrained`) of the partition `p`. O(1).
    ///
    /// The function takes the d nodes of the first stack (+1024) of the `DCM2_equal_para_imply` object from the top,
    /// each with the top of the second stack (+2080), and gives slot 58 (`prune(14)`) to the paired d node of each one
    /// with the status 14. Only `imply_ep_case_1` (0x4698e0) fills the stacks ([`Self::equal_para_imply`]). `gdb`
    /// measured an empty stack in `e2_p_node_term` and `b3_comsol_spline`.
    ///
    /// # Panics
    ///
    /// For a COINCIDENT of the stack with the status 14: the prune of its internal equal parameter value comes with
    /// task B.3.
    pub fn prune_redundant_equal_d_nodes(&mut self, p: Id<Partition>) {
        let implied = core::mem::take(&mut self.partitions[p].equal_para_implied);
        for &(d, _value) in implied.iter().rev() {
            if self.d_status(d) == 14 {
                not_ported(
                    "slot 58 (prune(14)) of an internal equal parameter value in \
                     DCM2_equal_para_imply::prune_redundant_equal_d_nodes",
                    0x46_9840,
                );
            }
        }
    }

    /// `DCM2_idimension_system::mark_effectively_fixed_p_nodes(unknown_list)` (0x855c00, decompiled line 2110 of
    /// `prune_overconstrained`) of the partition `p`: each g node of `unknown_list` with `an_alias_parametric`
    /// (0x591380), from the head, gets `mark_effectively_fixed_p_nodes_case_1` (0x8550a0) and then
    /// `mark_effectively_fixed_p_nodes_case_2` (0x8555d0). O(n t c b) in the nodes of `unknown_list`, their TANGENT
    /// and COINCIDENT bonds, and the bonds of the walks.
    ///
    /// The two cases give the bit [`EFFECTIVELY_FIXED`] to a p node only if `find_equal_para` (0x4693c0) gives a
    /// value for the p node of a TANGENT. Only an internal equal parameter d node gives that value, and the port has
    /// none. Thus the rule changes nothing in the port. `gdb` measured the two cases on the ellipse of
    /// `e2_p_node_term` and on the spline of `b3_comsol_spline`: no TANGENT bond.
    ///
    /// # Panics
    ///
    /// For an offset curve (`DCM2_offset_g_node_data::offset_base`, 0x769730), and for a match of `find_equal_para`
    /// (slot 275 of the d node).
    pub fn mark_effectively_fixed_p_nodes(&mut self, p: Id<Partition>) {
        for g in self.unknown_nodes(p) {
            if !self.an_alias_parametric(g) {
                continue;
            }
            self.mark_effectively_fixed_case_1(g);
            self.mark_effectively_fixed_case_2(g);
        }
    }

    /// `mark_effectively_fixed_p_nodes_case_1(g)` (0x8550a0, static) of the alias parametric `g`. O(t c b) in the
    /// TANGENT and COINCIDENT bonds of `g` and the bonds of the walks.
    ///
    /// 1. The function returns if the fixed state (+140) of the offset base of `g` is not 0, if `g` has no active
    ///    TANGENT bond, or if `g` has no active COINCIDENT bond (`store_all_active`).
    /// 2. For each TANGENT bond to a line with a p node (`DCM2_g_node::parameter_node(h)`) and an equal parameter
    ///    ([`Self::equal_para_of_p_node`]), each COINCIDENT bond to a point with a p node of the same equal parameter
    ///    gets a walk. The walk does not occur if the two p nodes have the bit [`EFFECTIVELY_FIXED`].
    /// 3. The walk: the active COINCIDENT bonds of the point to a line perpendicular to the TANGENT line
    ///    (`DCM2_g_node::perpendicular`, 0x48d0d0). If an active COINCIDENT bond of such a line goes to a node with a
    ///    fixed set (`fixed_set`, 0x5e6aa0), the two p nodes get the bit, and the walk stops.
    fn mark_effectively_fixed_case_1(&mut self, g: Id<GNode>) {
        let base = self.offset_base(g);
        if self.g_nodes[base].fixed != FixedState::FIXED {
            return;
        }
        let tangents = self.active_of_kind(g, ConstraintKind::TANGENT);
        if tangents.is_empty() {
            return;
        }
        let coincidents = self.active_of_kind(g, ConstraintKind::COINCIDENT);
        if coincidents.is_empty() {
            return;
        }
        for &h in &tangents {
            let line = self.other_node(h);
            if self.geometry(line).kind != GeometryKind::LINE {
                continue;
            }
            let Some(tangent_p) = self.parameter_node_of_bond(self.bonds[h].g_node, h) else {
                continue;
            };
            let Some(equal) = self.equal_para_of_p_node(tangent_p) else {
                continue;
            };
            for &k in &coincidents {
                let point = self.other_node(k);
                if self.geometry(point).kind != GeometryKind::POINT {
                    continue;
                }
                let Some(point_p) = self.parameter_node_of_bond(self.bonds[k].g_node, k) else {
                    continue;
                };
                let marked = |s: &Self, q: Id<PNode>| s.p_nodes.nodes[q].flags & EFFECTIVELY_FIXED != 0;
                if self.equal_para_of_p_node(point_p) != Some(equal)
                    || (marked(self, tangent_p) && marked(self, point_p))
                {
                    continue;
                }
                let held = self
                    .active_of_kind(point, ConstraintKind::COINCIDENT)
                    .into_iter()
                    .map(|m| self.other_node(m))
                    .filter(|&other| {
                        self.geometry(other).kind == GeometryKind::LINE && self.perpendicular_classes(other, line)
                    })
                    .any(|other| {
                        self.active_of_kind(other, ConstraintKind::COINCIDENT)
                            .into_iter()
                            .any(|n| self.fixed_set_node(self.other_node(n), None).is_some())
                    });
                if held {
                    self.p_nodes.nodes[tangent_p].flags |= EFFECTIVELY_FIXED;
                    self.p_nodes.nodes[point_p].flags |= EFFECTIVELY_FIXED;
                }
            }
        }
    }

    /// `mark_effectively_fixed_p_nodes_case_2(g)` (0x8555d0, static) of the alias parametric `g`. O(t c b) in the
    /// TANGENT and COINCIDENT bonds of `g` and the bonds of the walks.
    ///
    /// 1. The function returns if `g` has no active COINCIDENT bond.
    /// 2. For each active TANGENT bond to a line with a p node, each active COINCIDENT bond to a point with a p node
    ///    gets a walk if the two p nodes have the same equal parameter ([`Self::equal_para_of_p_node`]) and if the
    ///    point has two or more active COINCIDENT bonds.
    /// 3. The walk: each line on the point (an active COINCIDENT) that is perpendicular to the TANGENT line, and that
    ///    has two or more active COINCIDENT bonds. Each point on such a line that is not of the identity class (+144,
    ///    more than 0) of the first point walks all its COINCIDENT bonds (`store_all_bonds`). A bond to a curve that
    ///    is not `g`, with a p node of the bit [`EFFECTIVELY_FIXED`], gives the bit to the two p nodes of step 2, and
    ///    the walk stops.
    ///
    /// In step 3 the original compares the offset base of `g` with the offset base of `g` (the two calls read the
    /// node data of `g`), thus the test is always true. The port calls [`Self::offset_base`] for its panic.
    fn mark_effectively_fixed_case_2(&mut self, g: Id<GNode>) {
        let coincidents = self.active_of_kind(g, ConstraintKind::COINCIDENT);
        if coincidents.is_empty() {
            return;
        }
        let tangents = self.active_of_kind(g, ConstraintKind::TANGENT);
        let kind = |s: &Self, n: Id<GNode>| s.geometry(n).kind;
        // The original compares the count of a stack as a 32-bit signed value with 1.
        let two_or_more = |bonds: &[Id<Bond>]| i32::try_from(bonds.len()).unwrap_or(i32::MAX) > 1;
        for &h in &tangents {
            let line = self.other_node(h);
            if kind(self, line) != GeometryKind::LINE {
                continue;
            }
            let Some(tangent_p) = self.parameter_node_of_bond(self.bonds[h].g_node, h) else {
                continue;
            };
            for &k in &coincidents {
                let point = self.other_node(k);
                if kind(self, point) != GeometryKind::POINT {
                    continue;
                }
                let Some(point_p) = self.parameter_node_of_bond(self.bonds[k].g_node, k) else {
                    continue;
                };
                let Some(equal) = self.equal_para_of_p_node(tangent_p) else {
                    continue;
                };
                if self.equal_para_of_p_node(point_p) != Some(equal) {
                    continue;
                }
                let on_point = self.active_of_kind(point, ConstraintKind::COINCIDENT);
                if !two_or_more(&on_point) {
                    continue;
                }
                if self.case_2_walk(g, point, line, &on_point) {
                    self.p_nodes.nodes[tangent_p].flags |= EFFECTIVELY_FIXED;
                    self.p_nodes.nodes[point_p].flags |= EFFECTIVELY_FIXED;
                }
            }
        }
    }

    /// The walk of step 3 of [`Self::mark_effectively_fixed_case_2`] from `point` (the bonds `on_point`) with the
    /// TANGENT line `line` of the curve `g`. The result is `true` at the first bond to a different curve with a p node
    /// of the bit [`EFFECTIVELY_FIXED`]. O(l b) in the lines of the walk and their bonds.
    fn case_2_walk(&self, g: Id<GNode>, point: Id<GNode>, line: Id<GNode>, on_point: &[Id<Bond>]) -> bool {
        let class = self.g_nodes[point].identity_class;
        for &m in on_point {
            let other = self.other_node(m);
            if self.geometry(other).kind != GeometryKind::LINE || !self.perpendicular_classes(other, line) {
                continue;
            }
            let on_line = self.active_of_kind(other, ConstraintKind::COINCIDENT);
            if i32::try_from(on_line.len()).unwrap_or(i32::MAX) <= 1 {
                continue;
            }
            for &n in &on_line {
                let far = self.other_node(n);
                let far_class = self.g_nodes[far].identity_class;
                if self.geometry(far).kind != GeometryKind::POINT || (far_class > 0 && far_class == class) {
                    continue;
                }
                let mut bonds = Vec::new();
                self.store_all_bonds_of_kind(far, ConstraintKind::COINCIDENT, None, &mut bonds);
                for q in bonds.into_iter().rev() {
                    let pair = self.bonds[q].pair.expect("a bond of a d node has a pair (+64)");
                    let curve = self.bonds[pair].g_node;
                    if curve == g {
                        continue;
                    }
                    let _ = self.offset_base(g);
                    let marked = self
                        .parameter_node_of_bond(curve, pair)
                        .is_some_and(|q| self.p_nodes.nodes[q].flags & EFFECTIVELY_FIXED != 0);
                    if marked {
                        return true;
                    }
                }
            }
        }
        false
    }

    /// `DCM2_d_node::equal_para_pnode()` (0x40b7c0) of `d`: null if the handler +288 is null, else the field +40 of
    /// slot 8 of the handler (`equal_parameter_handler`). Slot 8 of the equal distance handler (0x471360 in the vtable
    /// 0xdc26f8) gives null, and slot 8 of the equal derivative handler (vtable 0xdc2798) is the base function. Slot 8
    /// of the equal parameter handler (0x471430) gives the handler, whose +40 is its p node. O(1).
    pub(super) fn equal_para_pnode(&self, d: Id<DNode>) -> Option<Id<PNode>> {
        match self.d_nodes[d].equal {
            Some(EqualLink::Parameter { p_node, .. }) => Some(p_node),
            Some(EqualLink::Handler { .. } | EqualLink::Owner { .. } | EqualLink::Derivative { .. }) | None => None,
        }
    }

    /// `DCM2_process_equal_parameters(system)` (0x46c5d0, decompiled line 2115 of `prune_overconstrained`, only if
    /// `use_t_nodes` is false) of the partition `p`. O(n (n + b)) in the nodes of `unknown_list` and their bonds.
    ///
    /// The function returns at once if the global data counts +16, +20, +28, and +32 (the ellipses, the parametric
    /// curves, the splines, and the conics) are all 0. Else it has four walks of `unknown_list`:
    ///
    /// 1. Each node of the geometry type 4 to 6 (a parametric curve, a spline, or a conic) walks its COINCIDENT bonds
    ///    to points (`store_all_bonds(6)`). A passive bond to a dependee, or an active bond with the bit 0x20 or 0x40
    ///    of d +296, walks the lines on the point that the curve is tangent to (`tangent_to`, 0x5f2d20), and the other
    ///    points on such a line that are on the curve. A point with no bit 0x60 on its bond to the line then needs a
    ///    table of turning points (`DCM2_create_turning_points_table`, 0x780b60), which can give an IDENTICAL of the
    ///    two points (`make_constraint(8)`). `gdb` measured the fifth `re_evaluate` of `x2_comsol_spline`
    ///    (step 302): four `enquire_help_parameter` calls of walk 1, one `tangent_to` of the spline and the line 2 with
    ///    the result 0, and no `make_constraint`.
    /// 2. Each node whose offset base has the alias 3 gets [`Self::add_implied_equal_para`] (0x467500, module
    ///    `p_node_implied`). Else a set walks its members (slot 26).
    /// 3. Each alias parametric walks the COINCIDENT bonds of its bond list (+168) to points with the bit 0x40 of d
    ///    +296 (the equal parameter bonds), refer to `equal_parameters_walk_3`.
    /// 4. Each node with no flag and with slot 272 (`DCM2_g_node::equal_para`, 0x277550) goes onto a stack. Only
    ///    `DCM2_equal_para` (the vtable 0xdc7e70) has an override of slot 272 (0x47f780, which gives the node itself):
    ///    the other equal size classes (0xdc6670, 0xdc4ea0, 0xdc7270, 0xdc5a70) have the base function, which gives 0.
    ///    Then the heap of the equal parameters: refer to `equal_parameters_walk_4` (module `equal_para_walk`).
    ///
    /// `gdb` measured the sixth `re_evaluate` of `x2_comsol_spline` (step 376): in walk 2, `add_implied_equal_para`
    /// of the spline calls `implied_coincident` (0x466e70) and `DCM2_separated_spline_point` (0x9382c0) for each of
    /// the four points, then `make_parameter_node` two times, `DCM2_collect_bond_data` two times,
    /// `DCM2_st_same_point_tangent` (0xa8c130) with the result 1, and `DCM2_p_node_util::make_equal_para` (0x858ef0)
    /// with the result 1. Then the result is 1, and walk 4 has the new `DCM2_equal_para` node.
    ///
    /// `gdb` measured `e2_p_node_term` (step 23): no node of walk 1, `add_implied_equal_para` of the ellipse with the
    /// result 0, and no `parameter_node` in walk 3. `b3_comsol_spline` (step 19): two `enquire_help_parameter` in walk
    /// 1 (the COINCIDENT bonds of the spline to its two end points, with the bit 0x20 of the parameter bond), then
    /// `add_implied_equal_para` of the spline with the result 0, and no `parameter_node` in walk 3.
    ///
    /// # Panics
    ///
    /// For a table of turning points in walk 1 (`DCM2_create_turning_points_table` and `DCM2_newtraph_1D` have no
    /// port), and for the dependees of a conic in walk 1 (`DCM2_conic_g_node_data::set_flag_on_dependees`, 0x309b30).
    /// Also for a relative transform node in walk 2, for the panics of [`Self::add_implied_equal_para`], and for the
    /// panics of
    /// `equal_parameters_walk_3` (an equal parameter class in walk 3).
    pub fn process_equal_parameters(&mut self, p: Id<Partition>) {
        let data = &self.partitions[p].global_data;
        if data.ellipses == 0 && data.parametrics == 0 && data.splines + data.conics == 0 {
            return;
        }
        let nodes = self.unknown_nodes(p);
        for &g in &nodes {
            if matches!(self.geometry(g).kind.0, 4..=6) {
                self.equal_parameters_walk_1(g);
            }
        }
        // Walk 2 makes a new flag (manager +140) and gives it to no node, thus each node gets the walk.
        for &g in &nodes {
            if self.geometry(self.offset_base(g)).kind.class_alias() == GeometryKind::ELLIPSE {
                let _ = self.add_implied_equal_para(g);
            } else if self.geometry(g).type_bit & SET_TYPE_BITS != 0 && self.is_app_set(g) {
                // The members of the set (slot 26), from the head: the same test of the offset base.
                for m in self.set_members(g) {
                    if self.geometry(self.offset_base(m)).kind.class_alias() == GeometryKind::ELLIPSE {
                        let _ = self.add_implied_equal_para(m);
                    }
                }
            } else if self.geometry(g).type_bit & SET_TYPE_BITS != 0 {
                not_ported(
                    "the members of a relative transform node in DCM2_process_equal_parameters",
                    0x46_c5d0,
                );
            }
        }
        for &g in &nodes {
            if self.an_alias_parametric(g) {
                self.equal_parameters_walk_3(g);
            }
        }
        self.equal_parameters_walk_4(p);
    }

    /// Walk 3 of [`Self::process_equal_parameters`] (the `an_alias_parametric` call at 0x46cc6b thru the
    /// `reset_flag_on_dependees` at 0x46ce47) for the alias parametric `g`. O(c b) in the bonds of `g`.
    ///
    /// 1. The dependees of `g` get a flag (slot 128, [`Self::curve_dependees`]).
    /// 2. Each COINCIDENT bond h of the bond list of `g` (+168, from the head, also the passive bonds) to a point P,
    ///    with the bit 0x40 of its d node +296, and with an active side or a flagged P, gets its p node
    ///    (`DCM2_g_node::parameter_node(h)`, [`Self::parameter_node_of_bond`]).
    /// 3. With a p node, each of the first active bonds of `g` (the count +16) that is a TANGENT to a line, a circle,
    ///    or the type 12, with the bit 0x40 of +296 and a p node of the same equal parameter class
    ///    (`DCM2_p_node_util::equal_parameter`, [`Self::equal_parameter`]), gets the walk of the active TANGENT bonds
    ///    of its partner. That walk can make a TANGENT d node (`DCM2_help_point_dimension` at 0x46db0d) and an
    ///    EQUAL_PARAMETER d node (`DCM2_equal_parameter_d_node::construct` at 0x46dd45).
    ///
    /// # Panics
    ///
    /// At step 3 with an equal parameter class: the class `DCM2_equal_para` has no port. Also for the panics of
    /// [`Self::parameter_node_of_bond`].
    fn equal_parameters_walk_3(&self, g: Id<GNode>) {
        let dependees = self.curve_dependees(g);
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let d = self.bonds[h].d_node;
            let point = self.other_node(h);
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair (+64)");
            let side = !self.bonds[h].passive || !self.bonds[pair].passive || dependees.contains(&point);
            if self.d_nodes[d].kind != ConstraintKind::COINCIDENT
                || self.geometry(point).kind != GeometryKind::POINT
                || self.d_nodes[d].flags & EQUAL_PARAMETER_BOND == 0
                || !side
            {
                continue;
            }
            let Some(on_point) = self.parameter_node_of_bond(g, h) else {
                continue;
            };
            for k in self.active_bonds(g) {
                let tangent = self.bonds[k].d_node;
                let line = self.other_node(k);
                if self.d_nodes[tangent].kind != ConstraintKind::TANGENT
                    || !matches!(self.geometry(line).kind.0, 1 | 2 | 12)
                    || self.d_nodes[tangent].flags & EQUAL_PARAMETER_BOND == 0
                {
                    continue;
                }
                let equal = self
                    .parameter_node_of_bond(g, k)
                    .is_some_and(|on_tangent| self.equal_parameter(on_tangent, on_point));
                if equal {
                    self.equal_parameters_tangent_walk(g, point, line, &dependees);
                }
            }
        }
    }

    /// The TANGENT walk of walk 3 of [`Self::process_equal_parameters`] (0x46cd90 thru 0x46db0d) for the curve `g`,
    /// the point `point` of its COINCIDENT, and the partner `line` of its TANGENT of the same equal parameter class.
    /// O(t) in the TANGENT bonds of `line`.
    ///
    /// The active TANGENT bonds of `line` (`store_all_active(7)`), from the top of the stack. A partner R of the type
    /// 1 to 6 or 12 that has no identity class (+144) of `g` and no flag of the dependees of `g` gets the tests: for a
    /// line or a circle, R must be coincident to `point` (`coincident_to`). For a curve, the d node of the bond must
    /// have the bit 0x40 of +296, and the p node of R on it must exist and not be fixed.
    ///
    /// `gdb` measured the wide session of the seed 19533: the only TANGENT of the line T of a NORMAL goes back to the
    /// ellipse, whose identity class is the class of `g`, thus nothing occurs.
    ///
    /// # Panics
    ///
    /// For an R that passes the tests: the new TANGENT with a help point dimension, the new EQUAL_PARAMETER d node and
    /// its `construct` (0x46db0d and 0x46dd45), and for a curve R the remaining tests (`tangent_to`, the bit 0x80, and
    /// the p node of the COINCIDENT), task B.3.
    fn equal_parameters_tangent_walk(
        &self,
        g: Id<GNode>,
        point: Id<GNode>,
        line: Id<GNode>,
        dependees: &std::collections::HashSet<Id<GNode>>,
    ) {
        let mut stack = Vec::new();
        self.store_active_bonds_of_kind(line, ConstraintKind::TANGENT, None, &mut stack);
        let class = self.g_nodes[g].identity_class;
        for &m in stack.iter().rev() {
            let other = self.partner(m);
            let kind = self.geometry(other).kind.0;
            if !matches!(kind, 1..=6 | 12) {
                continue;
            }
            let other_class = self.g_nodes[other].identity_class;
            if (other_class > 0 && other_class == class) || dependees.contains(&other) {
                continue;
            }
            if matches!(kind, 1 | 2 | 12) {
                if self.coincident_to(point, other) {
                    not_ported(
                        "the TANGENT and the EQUAL_PARAMETER d node of the TANGENT walk of walk 3 of \
                         DCM2_process_equal_parameters",
                        0x46_db0d,
                    );
                }
                continue;
            }
            let d = self.bonds[m].d_node;
            let pair = self.bonds[m].pair.expect("a bond of a d node has a pair (+64)");
            let free = self
                .parameter_node_of_bond(other, pair)
                .is_some_and(|q| self.p_nodes.nodes[q].fixed != FixedState::FIXED);
            if self.d_nodes[d].flags & EQUAL_PARAMETER_BOND != 0 && free {
                not_ported(
                    "the curve partner of the TANGENT walk of walk 3 of DCM2_process_equal_parameters",
                    0x46_c5d0,
                );
            }
        }
    }

    /// Walk 1 of [`Self::process_equal_parameters`] (0x46c6a0 thru 0x46c8c7, and 0x46e001 thru 0x46e1ad) for the
    /// curve `g` of the geometry type 4 to 6. O(c p l b) in the COINCIDENT bonds of `g`, the bonds of their points,
    /// the bonds of the lines, and the bonds of the identicals.
    ///
    /// The steps of the original:
    ///
    /// 1. Slot 128 of `g` (`set_flag_on_dependees(flag, true)`) gives the flag to the dependees of `g`
    ///    ([`Self::curve_dependees`]).
    /// 2. Each COINCIDENT bond h of `g` (`store_all_bonds(6)`, from the top) to a point P gets a walk if h is passive
    ///    and P has the flag, or if h is active and its d node has the bit 0x20 or 0x40 of +296. The walk reads the
    ///    help parameter t0 of h (`enquire_help_parameter(h)`, 0x4076b0).
    /// 3. For each active COINCIDENT bond of P to a line L with `tangent_to(g, L)` (0x5f2d20): the help parameter t1
    ///    of the TANGENT bond, then each active COINCIDENT bond k of L to a node Q. Q must not have the identity class
    ///    (+144, more than 0) of P, Q must be on `g` (`coincident_to(Q, g, &c)`, 0x5f2150), and the d node of k must
    ///    have no bit 0x60 of +296 and no `var_para_pnode` (slot 182).
    /// 4. Then the help parameter t2 of Q on `g` (slot 197 of c), and `DCM2_create_turning_points_table(g, L,
    ///    sqrt(L_r), 20)` (0x780b60) with the linear resolution `L_r` (manager globals +88). If the table is not
    ///    empty, `DCM2_values_get_next` (0xb7b380) gives the next turning point after t0, t2, and t1, in the direction
    ///    of t2 > t1. If slot 85 of the geometry of `g` (+680) is true for (t0', t2') and for (t0', t1'), the original
    ///    makes an IDENTICAL of P and Q (`make_constraint(8)`) and gives the status 14 to c (slot 58).
    ///
    /// The tests of the steps 2 and 3 only read: the port does the test of step 2 after step 3, before the named stop
    /// of step 4. The help parameters go only to step 4, thus the port does not read them. `var_para_pnode` gives null
    /// for each d node of the port (the port has no `DCM2_var_para_d_node`). `gdb` measured the sixth `re_evaluate` of
    /// `x2_comsol_spline` (step 376): four bonds of step 2 (t0 = 0.0, 0.354, 0.646, and 1.0). The first one has a line
    /// with `tangent_to` 1 (t1 = 0.0), and one `coincident_to` of that line gives 0.
    ///
    /// # Panics
    ///
    /// At step 4: `DCM2_create_turning_points_table` (with `DCM2_newtraph_1D`) has no port. Also for the panics of
    /// [`Self::curve_dependees`].
    fn equal_parameters_walk_1(&self, g: Id<GNode>) {
        let mut coincidents = Vec::new();
        self.store_all_bonds_of_kind(g, ConstraintKind::COINCIDENT, None, &mut coincidents);
        let mut dependees = None;
        for &h in coincidents.iter().rev() {
            let point = self.other_node(h);
            if self.geometry(point).kind != GeometryKind::POINT {
                continue;
            }
            for m in self.active_of_kind(point, ConstraintKind::COINCIDENT) {
                let line = self.other_node(m);
                if self.geometry(line).kind != GeometryKind::LINE || self.tangent_bond_to(g, line).is_none() {
                    continue;
                }
                for k in self.active_of_kind(line, ConstraintKind::COINCIDENT) {
                    let q = self.other_node(k);
                    let class = self.g_nodes[q].identity_class;
                    if (class > 0 && class == self.g_nodes[point].identity_class)
                        || self.coincident_d_node(q, g).is_none()
                        || self.d_nodes[self.bonds[k].d_node].flags & 0x60 != 0
                    {
                        continue;
                    }
                    let walks = if self.bonds[h].passive {
                        dependees
                            .get_or_insert_with(|| self.curve_dependees(g))
                            .contains(&point)
                    } else {
                        self.d_nodes[self.bonds[h].d_node].flags & 0x60 != 0
                    };
                    if walks {
                        not_ported(
                            "DCM2_create_turning_points_table of a curve tangent to a line in walk 1 of \
                             DCM2_process_equal_parameters",
                            0x78_0b60,
                        );
                    }
                }
            }
        }
    }

    /// The nodes that `set_flag_on_dependees(flag, true)` (slot 128 of the g node of `g`) flags. O(n + b) in the bonds
    /// of `g` and the identicals.
    ///
    /// The base g node calls slot 36 of its node data. The base node data and the spline node data (the vtables
    /// 0xde0d30 and 0xe17468) have `DCM2_g_node_data::set_flag_on_dependees` (0x795ff0): for a geometry of the type 4
    /// to 6, each d node of the type 15 or 24 in the bond list (+168) whose first bond is on `g` gives
    /// `set_flag_on_identicals` (0x5efc50) to the node of its second bond.
    ///
    /// The conic node data (the vtable 0xDA7A88) has `DCM2_conic_g_node_data::set_flag_on_dependees` (0x309b30): with
    /// `true`, each control g node that is not null gets `set_flag_on_identicals`, then the rho variable (node data
    /// +40) gets the flag if it is not fixed (+140 is not 0), then the base function.
    pub(super) fn curve_dependees(&self, g: Id<GNode>) -> HashSet<Id<GNode>> {
        let mut flagged = HashSet::new();
        if let Some(conic) = self.geometry(g).conic.as_deref() {
            for &cp in conic.control_nodes.iter().flatten() {
                self.flag_active_identicals(cp, &mut flagged);
            }
            if let Some(v) = conic.rho_variable
                && self.g_nodes[v].fixed != super::nodes::FixedState::FIXED
            {
                flagged.insert(v);
            }
        }
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let d = &self.d_nodes[self.bonds[h].d_node];
            if matches!(d.kind.0, 15 | 24) && self.bonds[d.bonds[0]].g_node == g {
                self.flag_active_identicals(self.bonds[d.bonds[1]].g_node, &mut flagged);
            }
        }
        flagged
    }

    /// `DCM2_prune_fixed_pnode_identities(unknown_list, global_data)` (0xa20fb0, decompiled line 2120 of
    /// `prune_overconstrained`) of the partition `p`. The result `true` makes the caller do `prune_identity` again. O(n
    /// + b) in the nodes of `unknown_list` and their bonds.
    ///
    /// Each node of `unknown_list` with no flag whose offset base has the alias 3 gets `identity_case_1` (0xa11ca0) and
    /// `identity_case_2` (0xa208d0), and then the flag. The result is `true` if the sum of the two cases is more than
    /// 0. The two cases give 0 if the node has one active PARAMETER_VALUE bond or less. `identity_case_1` also needs
    /// `use_t_nodes` to be false. `gdb` measured the count 0 and the results 0 on the ellipse of `e2_p_node_term` and
    /// on the spline of `b3_comsol_spline`.
    ///
    /// In `b3_comsol_spline`, the two PARAMETER_VALUE bonds of the spline are passive at this step. A watchpoint on the
    /// bond measured the writer: `DCM2_imply_spline_control_constraints` (0x9ab940, decompiled line 1801 of
    /// `prune_overconstrained`), with `imply_spline_control_con_int`, `create_coi`, and `DCM2_d_node::prune`
    /// (`prune_fixed_parameter_bonds`). The module `graph_rules` has the port of that rule.
    ///
    /// With two or more active PARAMETER_VALUE bonds, each case walks them (the stack of `store_all_active(46)`): a
    /// bond whose other end has an offset base of the alias 3 (two curves with one parameter) goes on to the tests of
    /// the p nodes. The internal equal parameter values of a NORMAL to a curve have a point and a line at the other
    /// ends, thus the two cases give 0 (`gdb` measured the wide session of the seed 19533: no
    /// `DCM2_prune_repeated_constraint` and no `tangent_point`).
    ///
    /// # Panics
    ///
    /// For a node with two or more active PARAMETER_VALUE bonds whose other end is a curve, or for a partition that
    /// uses t nodes with such bonds.
    pub fn prune_fixed_pnode_identities(&self, p: Id<Partition>) -> bool {
        for g in self.unknown_nodes(p) {
            if self.geometry(self.offset_base(g)).kind.class_alias() != GeometryKind::ELLIPSE {
                continue;
            }
            let values = self.active_of_kind(g, ConstraintKind::PARAMETER_VALUE);
            if values.len() <= 1 {
                continue;
            }
            let curve_pair = values.iter().any(|&h| {
                let other = self.partner(h);
                self.geometry(self.offset_base(other)).kind.class_alias() == GeometryKind::ELLIPSE
            });
            if self.use_t_nodes(p) || curve_pair {
                not_ported(
                    "identity_case_1 and identity_case_2 of a node with PARAMETER_VALUE bonds in \
                     DCM2_prune_fixed_pnode_identities",
                    0xa2_0fb0,
                );
            }
        }
        false
    }

    /// `DCM2_prune_equal_derivative_cases(unknown_list, system_dimension_list, global_data)` (0x4613d0, decompiled line
    /// 2127 of `prune_overconstrained`, only if `use_t_nodes` is false) of the partition `p`. The result is `false` if
    /// the global data count +76 (the constraints of equal derivatives) is 0. `gdb` measured the count 0 in
    /// `e2_p_node_term` and `b3_comsol_spline`. O(n·b²) in the g nodes and their active bonds.
    ///
    /// Else the walk of `unknown_list` from the head gives each g node that is not a point (the geometry type +24 is
    /// not 0) to `remove_occ_equal_derivatives` (0x45e600) and then to `equal_derivative_tangent_case` (0x4605b0).
    /// The result is `true` if the sum of their counts is more than 0.
    ///
    /// - `remove_occ_equal_derivatives`: the active bonds of the g node whose d node is an internal equal derivative
    ///   (`an_internal_equal_derivative`) with the g node at the two ends. Three or less give 0 with no change.
    /// - `equal_derivative_tangent_case`: the active TANGENT (7) bonds of the g node, and its active bonds that are
    ///   the bond +120 of an internal d node of the type 49 or 53 (`an_internal_equal_deriv1_dir`,
    ///   `an_internal_equal_derivative1`). If one of the two stacks is empty, or no pair of the two stacks has
    ///   partners with the same identity class (+144, more than 0), the result is 0 with no change.
    ///
    /// # Panics
    ///
    /// For more than three such bonds of `remove_occ_equal_derivatives`, and for a pair of the tangent case with the
    /// same identity class: their graph changes come with task C.1ex.
    pub fn prune_equal_derivative_cases(&self, p: Id<Partition>) -> bool {
        if self.partitions[p].global_data.equal_derivatives == 0 {
            return false;
        }
        for g in self.unknown_nodes(p) {
            if self.geometry(g).kind == GeometryKind::POINT {
                continue;
            }
            let active: Vec<Id<Bond>> = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
                .into_iter()
                .filter(|&h| !self.bonds[h].passive)
                .collect();
            let occ = active
                .iter()
                .filter(|&&h| {
                    let d = self.bonds[h].d_node;
                    let [h1, h2] = self.d_nodes[d].bonds;
                    self.an_internal_equal_derivative(d) && self.bonds[h1].g_node == self.bonds[h2].g_node
                })
                .count();
            assert!(
                occ <= 3,
                "remove_occ_equal_derivatives (0x45e600) of more than three equal derivatives on one geometry comes \
                 with task C.1ex"
            );
            let tangents: Vec<Id<Bond>> = (active.iter().copied())
                .filter(|&h| self.d_nodes[self.bonds[h].d_node].kind == ConstraintKind::TANGENT)
                .collect();
            let derivatives: Vec<Id<Bond>> = (active.iter().copied())
                .filter(|&h| {
                    let d = self.bonds[h].d_node;
                    let node = &self.d_nodes[d];
                    let kind = node.kind;
                    self.an_internal_equal_dimension(d)
                        && matches!(kind, ConstraintKind::DERIV1_DIR | ConstraintKind::DERIVATIVE1)
                        && node.bonds[0] == h
                })
                .collect();
            let class = |h: Id<Bond>| self.g_nodes[self.partner(h)].identity_class;
            let pair = tangents
                .iter()
                .any(|&t| derivatives.iter().any(|&e| class(e) > 0 && class(e) == class(t)));
            assert!(
                !pair,
                "equal_derivative_tangent_case (0x4605b0) of a TANGENT and an equal derivative to the same identity \
                 class comes with task C.1ex"
            );
        }
        false
    }

    /// `DCM2_process_equal_para_fixed_norm(unknown_list, system_dimension_list, global_data)` (0x46c510, decompiled
    /// line 2168 of `prune_overconstrained`) of the partition `p`. O(n).
    ///
    /// The result is `false` if the global data counts +20, +28, and +44 (the parametric curves, the splines, and the
    /// TANGENT constraints) are all 0. Else each node of `unknown_list` with a member list (slot 26) gets the function
    /// on its members. Each other node of the geometry type 4 to 6 with the fixed state 0 (+140) gets the static
    /// `process_equal_para_fixed_norm` (0x46bd20). `gdb` measured the counts (0, 0, 0) in `e2_p_node_term`, and (0, 1,
    /// 0) in `b3_comsol_spline` with no call of 0x46bd20: the spline is not fixed.
    ///
    /// # Panics
    ///
    /// For a relative transform node (the port keeps no member list for it), and where
    /// `process_equal_para_fixed_norm_of_curve` panics.
    pub fn process_equal_para_fixed_norm(&self, p: Id<Partition>) -> bool {
        let data = &self.partitions[p].global_data;
        if data.parametrics == 0 && data.splines == 0 && data.tangents == 0 {
            return false;
        }
        self.process_equal_para_fixed_norm_of_list(&self.unknown_nodes(p));
        false
    }

    /// The walk of `DCM2_process_equal_para_fixed_norm` (0x46c510) on the nodes `nodes` of a list, from the head: a set
    /// walks its member list with the same function. O(n).
    fn process_equal_para_fixed_norm_of_list(&self, nodes: &[Id<GNode>]) {
        for &g in nodes {
            let geometry = self.geometry(g);
            if self.is_app_set(g) {
                self.process_equal_para_fixed_norm_of_list(&self.set_members(g));
            } else if geometry.type_bit & SET_TYPE_BITS != 0 {
                not_ported(
                    "the members of a relative transform node in DCM2_process_equal_para_fixed_norm",
                    0x46_c510,
                );
            } else if matches!(geometry.kind.0, 4..=6) && self.g_nodes[g].fixed == FixedState::FIXED {
                self.process_equal_para_fixed_norm_of_curve(g);
            }
        }
    }

    /// The static `process_equal_para_fixed_norm(g, unknown_list, system_dimension_list)` (0x46bd20) of the fixed
    /// curve `g`. O(b) in the bonds of `g`.
    ///
    /// A curve with no limits (slot 66) does nothing. Else `store_all_active(PERPENDICULAR)` of `g`: a bond to a line
    /// whose d node has the bit 0x40 of +296 (an equal parameter bond) goes on to the p nodes of the bond. Each other
    /// bond does nothing. A conic has the limits 1 and 0.
    ///
    /// # Panics
    ///
    /// For a PERPENDICULAR to a line with the bit 0x40 (`find_equal_p_nodes` and the new d nodes of the original,
    /// task B.2).
    fn process_equal_para_fixed_norm_of_curve(&self, g: Id<GNode>) {
        const D_EQUAL_PARAMETER: u32 = 0x40;
        let limited = self.geometry(g).kind == GeometryKind::CONIC || self.curve_limits(g).limited;
        if !limited {
            return;
        }
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(g, ConstraintKind::PERPENDICULAR, None, &mut bonds);
        for h in bonds {
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            let partner = self.bonds[pair].g_node;
            let d = self.bonds[h].d_node;
            assert!(
                !(self.geometry(partner).kind == GeometryKind::LINE && self.d_nodes[d].flags & D_EQUAL_PARAMETER != 0),
                "process_equal_para_fixed_norm (0x46bd20) of a PERPENDICULAR to a line with an equal parameter bond \
                 comes with task B.2"
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::model::kinds::{ConstraintKind, GeometryKind};
    use crate::model::list::move_to_list;
    use crate::system::nodes::FixedState;
    use crate::system::test_app::{Shape, TestApp};
    use crate::system::{Partition, System};

    /// A fixed ellipse 1 with the point 2 on it (the coincident 10) and the p node 20 of the coincident.
    fn system() -> (System<TestApp>, Id<Partition>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 3.0, 2.0));
        app.shapes.insert(2, Shape::Point([2.9, 0.6]));
        app.dimensions.insert(10, (DType::Coincident, 0.0));
        app.help_parameters.borrow_mut().insert((10, 1), 0.2);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let ellipse = s.add_g(AppPtr::from_addr(1)).expect("an ellipse");
        let point = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let d = s.add_d(AppPtr::from_addr(10), point, ellipse).expect("a coincident");
        let _ = s.parameter_node(AppPtr::from_addr(20), ellipse, d).expect("a p node");
        let p = s.partition_of(ellipse);
        (s, p)
    }

    #[test]
    fn the_rules_with_a_count_of_0_give_false() {
        let (mut s, p) = system();
        assert!(!s.equal_para_imply(p));
        assert!(!s.add_offset_equal_parameters(p));
    }

    /// With an EQUAL_PARAMETER count and no internal equal parameter value in the system dimension list, the walk of
    /// the imply finds nothing.
    #[test]
    fn an_equal_parameter_count_with_no_internal_value_gives_false() {
        let (mut s, p) = system();
        s.partitions[p].global_data.equal_parameters = 1;
        assert!(!s.equal_para_imply(p));
        assert!(s.partitions[p].equal_para_implied.is_empty());
    }

    #[test]
    fn an_offset_count_with_no_offset_node_gives_false() {
        let (mut s, p) = system();
        s.partitions[p].global_data.offsets = 1;
        assert!(!s.add_offset_equal_parameters(p));
    }

    /// Put each g node of the partition `p` into its unknown list, and give the global data one ellipse.
    fn unknown(s: &mut System<TestApp>, p: Id<Partition>) {
        let list = s.partitions[p].unknown;
        let nodes: Vec<_> = s.g_nodes.iter().map(|(g, _)| g).collect();
        for g in nodes {
            move_to_list(&mut s.g_nodes, &mut s.g_lists, g, Some(list), None);
        }
        s.partitions[p].global_data.ellipses = 1;
    }

    #[test]
    fn an_ellipse_with_no_tangent_gives_no_p_node_symmetry() {
        let (mut s, p) = system();
        assert!(!s.prune_part_symmetries(p), "the counts are 0");
        unknown(&mut s, p);
        let ellipse = s.g_nodes.iter().map(|(g, _)| g).next().expect("the ellipse");
        assert!(s.an_alias_parametric(s.offset_base(ellipse)));
        assert!(!s.prune_part_symmetries(p), "no TANGENT bond (measured)");
    }

    /// The system of [`system`] with the point 4 on the ellipse (the coincident 12). The port cannot make a TANGENT
    /// between a line and an ellipse (`DCM2_r_l_pa`, task G.7). Thus the test gives the point 2 the geometry type of a
    /// line, and the d node 10 the type TANGENT. The p node 20 of the d node 10 is fixed if `fixed`.
    fn tangent_system(fixed: bool) -> (System<TestApp>, Id<Partition>) {
        let (mut s, p) = system();
        s.app.shapes.insert(4, Shape::Point([-2.9, 0.6]));
        s.app.dimensions.insert(12, (DType::Coincident, 0.0));
        s.app.help_parameters.borrow_mut().insert((12, 1), 0.4);
        let ids: Vec<_> = s.g_nodes.iter().map(|(g, _)| g).collect();
        let (ellipse, point) = (ids[0], ids[1]);
        let other = s.add_g(AppPtr::from_addr(4)).expect("a point");
        let _ = s.add_d(AppPtr::from_addr(12), other, ellipse).expect("a coincident");
        let d10 = s.d_nodes.iter().map(|(d, _)| d).next().expect("the coincident 10");
        s.d_nodes[d10].kind = ConstraintKind::TANGENT;
        s.geometry_mut(point).kind = GeometryKind::LINE;
        let pn = s.p_nodes.nodes.iter().map(|(pn, _)| pn).next().expect("the p node 20");
        if fixed {
            s.fix_p_node(pn);
        }
        unknown(&mut s, p);
        (s, p)
    }

    #[test]
    fn a_tangent_with_a_free_p_node_gives_no_p_node_symmetry() {
        let (s, p) = tangent_system(false);
        assert!(!s.prune_fixed_p_node_symmetries(p));
    }

    #[test]
    fn a_tangent_with_a_fixed_p_node_to_a_line_with_no_symmetry_gives_no_p_node_symmetry() {
        let (s, p) = tangent_system(true);
        assert!(!s.prune_fixed_p_node_symmetries(p));
    }

    #[test]
    fn the_p_node_rules_at_the_prune_end_change_nothing_on_an_ellipse_with_no_tangent() {
        let (mut s, p) = system();
        unknown(&mut s, p);
        let flags: Vec<u32> = s.d_nodes.iter().map(|(_, d)| d.flags).collect();
        assert!(!s.p_node_rules_at_prune_end(p), "no abort");
        assert!(!s.prune_fixed_pnode_identities(p));
        assert!(!s.prune_equal_derivative_cases(p));
        assert!(
            !s.process_equal_para_fixed_norm(p),
            "the counts +20, +28, and +44 are 0"
        );
        assert_eq!(flags, s.d_nodes.iter().map(|(_, d)| d.flags).collect::<Vec<_>>());
    }

    /// The TANGENT 10 of the fixed ellipse to the line 2 has the p node 20, and the COINCIDENT 12 to the point 4 has
    /// no p node. With no internal equal parameter d node, `find_equal_para` gives null, and no p node gets the bit.
    #[test]
    fn a_tangent_and_a_coincident_with_no_equal_parameter_mark_no_p_node() {
        for fixed in [false, true] {
            let (mut s, p) = tangent_system(fixed);
            let flags: Vec<u32> = s.p_nodes.nodes.iter().map(|(_, q)| q.flags).collect();
            s.mark_effectively_fixed_p_nodes(p);
            assert_eq!(flags, s.p_nodes.nodes.iter().map(|(_, q)| q.flags).collect::<Vec<_>>());
            let pn = s.p_nodes.nodes.iter().map(|(pn, _)| pn).next().expect("the p node 20");
            assert_eq!(s.equal_para_of_p_node(pn), None);
            assert!(s.p_nodes.nodes[pn].flags & super::EFFECTIVELY_FIXED == 0);
        }
    }

    /// The point 4 of [`tangent_system`] is not on the line 2: `implied_coincident` gives null, and walk 2 makes no p
    /// node.
    #[test]
    fn a_tangent_with_no_implied_coincident_makes_no_equal_parameter_class() {
        let (mut s, p) = tangent_system(false);
        let count = s.p_nodes.nodes.len();
        s.process_equal_parameters(p);
        assert_eq!(s.p_nodes.nodes.len(), count);
    }

    /// The system of [`tangent_system`] with the point 4 also on the line 2 (an internal COINCIDENT, because the
    /// shape of the line 2 is a point), and one identity class for the line and the point 4.
    fn implied_system() -> (System<TestApp>, Id<Partition>) {
        let (mut s, p) = tangent_system(false);
        let ids: Vec<_> = s.g_nodes.iter().map(|(g, _)| g).collect();
        let (line, point) = (ids[1], ids[2]);
        let list = s.partitions[p].system_dimensions;
        let _ = s.construct_plain_d_node(point, line, ConstraintKind::COINCIDENT, list);
        s.g_nodes[line].identity_class = 7;
        s.g_nodes[point].identity_class = 3;
        unknown(&mut s, p);
        (s, p)
    }

    #[test]
    fn implied_coincident_takes_the_active_coincident_to_the_class_of_the_line() {
        let (s, _) = implied_system();
        let ids: Vec<_> = s.g_nodes.iter().map(|(g, _)| g).collect();
        let (ellipse, line, point) = (ids[0], ids[1], ids[2]);
        let implied = s.implied_coincident(point, line).expect("the internal coincident");
        assert_eq!(s.d_nodes[implied.d].kind, ConstraintKind::COINCIDENT);
        assert_eq!((implied.star, implied.component), (None, 0));
        assert_eq!(
            s.implied_coincident(point, ellipse),
            None,
            "the ellipse has the class 0"
        );
        assert_eq!(s.separated_spline_point(ellipse, point), None, "no set");
    }

    /// `DCM2_st_same_point_tangent` reaches the turning point of the ellipse and the TANGENT partner. The partner of
    /// the test is a point with the type of a line, thus its read as a line panics there.
    #[test]
    #[should_panic(expected = "line_direction (slot 52) of a geometry that is not a line")]
    fn an_implied_coincident_point_on_a_tangent_line_reaches_the_same_point_tangent() {
        let (mut s, p) = implied_system();
        s.process_equal_parameters(p);
    }

    #[test]
    fn walk_3_with_an_equal_parameter_bond_and_no_class_changes_nothing() {
        let (mut s, p) = system();
        unknown(&mut s, p);
        let d = s.d_nodes.iter().map(|(d, _)| d).next().expect("the coincident");
        s.d_nodes[d].flags |= super::EQUAL_PARAMETER_BOND;
        let flags: Vec<u32> = s.p_nodes.nodes.iter().map(|(_, q)| q.flags).collect();
        s.process_equal_parameters(p);
        assert_eq!(flags, s.p_nodes.nodes.iter().map(|(_, q)| q.flags).collect::<Vec<_>>());
    }

    /// With t nodes, `identity_case_1` gives 0 at once, and `identity_case_2` gives 0 for one PARAMETER_VALUE bond or
    /// less.
    #[test]
    fn t_nodes_with_no_parameter_value_bonds_give_no_identities() {
        let (mut s, p) = system();
        unknown(&mut s, p);
        s.partitions[p].global_data.t_nodes = 1;
        assert!(!s.prune_fixed_pnode_identities(p));
    }

    #[test]
    fn the_equal_derivative_cases_with_no_internal_equal_derivative_change_nothing() {
        let (mut s, p) = system();
        unknown(&mut s, p);
        s.partitions[p].global_data.equal_derivatives = 1;
        assert!(!s.prune_equal_derivative_cases(p));
    }

    /// An implied COINCIDENT that is not pruned (the status is not 14) leaves its equal parameter value, and the stack
    /// becomes empty.
    #[test]
    fn an_implied_coincident_that_is_not_pruned_changes_nothing() {
        let (mut s, p) = system();
        let d = crate::model::list::nodes_of(&s.d_nodes, &s.d_lists, s.partitions[p].dimensions)[0];
        s.partitions[p].equal_para_implied.push((d, d));
        s.prune_redundant_equal_d_nodes(p);
        assert!(s.partitions[p].equal_para_implied.is_empty());
    }

    #[test]
    fn a_fixed_parametric_curve_with_no_perpendicular_changes_nothing_in_the_fixed_norm() {
        let (mut s, p) = system();
        unknown(&mut s, p);
        let curve = s.g_nodes.iter().map(|(g, _)| g).next().expect("the ellipse");
        s.partitions[p].global_data.parametrics = 1;
        let geometry = s.geometry_mut(curve);
        geometry.kind = GeometryKind::PARAMETRIC;
        geometry.parametric = Some(Box::new(crate::system::parametric::ParametricGeometry::new(1e-8)));
        s.g_nodes[curve].fixed = FixedState::FREE;
        assert!(!s.process_equal_para_fixed_norm(p), "a free curve");
        s.g_nodes[curve].fixed = FixedState::FIXED;
        assert!(
            !s.process_equal_para_fixed_norm(p),
            "a fixed curve with limits and no PERPENDICULAR"
        );
    }
}
