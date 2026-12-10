//! The p nodes in the solve of a partition (notes section 47): `DCM2_p_node::initialise` (0x856fd0),
//! `initialise_before_preprocess` (0x858500), and the discontinuity sides of `pre_process_constraints` (0x644050).
//!
//! `gdb` gave the sequence of the p node functions in the solve of `e2_p_node_term` (step 23). Each function of this
//! module has its place in that sequence:
//!
//! 1. The walk of `partition()`: refer to the module `partition::p_nodes`.
//! 2. `DCM2_g_node::initialise` (0x5fa9b0, step 7): `initialise_p_nodes_of_g`.
//! 3. `DCM2_g_node_list::initialise_before_preprocess` in `initialise_nodes` (0x640540, decompiled line 33):
//!    `p_nodes_before_preprocess`.
//! 4. `process_equal_parameter_constraints` (0x46bc60, step 5 of `pre_process_constraints`) and
//!    `DCM2_g_node::process_discon_sides` (0x856e10, step 9): `process_discon_sides`.
//!
//! The next functions of the sequence are the p node rules of `prune_overconstrained` (0x644410), from
//! `DCM2_equal_para_imply` (0x469780). Refer to the module `p_node_rules`.

use dcm_frustum::app::Application;
use dcm_types::ffi;

use super::nodes::{FixedState, GNode};
use super::p_node::{PNode, not_ported};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::nodes_of;

/// The bit 0x20 of the d node flag word +296: `initialise_before_preprocess` (0x858500) of a fixed p node made the
/// PARAMETER_VALUE d node of the p node (`make_parameter_bond`, 0x858440).
pub const D_HAS_PARAMETER_BOND: u32 = 0x20;

/// The bit 0x80 of the d node flag word +296: `initialise_before_preprocess` (0x858500) made the variable of the
/// terms of the p node of a bond of the d node ([`System::make_terms_variable`]).
pub const D_HAS_VARIABLE: u32 = 0x80;

/// The constraint type `PARAMETER_VALUE` (46) of the d node of `make_parameter_bond` (0x858440).
pub const PARAMETER_VALUE: i32 = 46;

/// The bit 0x10 of the flag word +36 of a dimension end: the side of the discontinuity is specified
/// (`DCM2_dimension_data::set_discon_side_specified`, 0x387370).
const DISCON_SIDE_SPECIFIED: u32 = 0x10;

/// The bit 0x20 of the flag word +36 of a dimension end: the specified side is the upper side
/// (`DCM2_dimension_data::set_discon_side_upper`, 0x3873e0).
const DISCON_SIDE_UPPER: u32 = 0x20;

impl<F: Application> System<F> {
    /// Return the p nodes of the p node list of the g node `g` (+184), from the head. O(n) in the p nodes of `g`.
    #[must_use]
    pub fn p_nodes_of_g(&self, g: Id<GNode>) -> Vec<Id<PNode>> {
        self.p_nodes
            .by_g
            .get(&g)
            .map(|&list| nodes_of(&self.p_nodes.nodes, &self.p_nodes.lists, list))
            .unwrap_or_default()
    }

    /// `DCM2_p_node::initialise()` (0x856fd0) of the p node `p`. `parameter_node` (0x8577a0) and
    /// `make_parameter_node` (0x857540) have an inline copy. O(1).
    ///
    /// 1. `DCM2_s_node::set_status_slots_from_current` (0x9d6530): the internal status of the apply state goes into
    ///    the three statuses and the two stored statuses.
    /// 2. If the PGM solve iteration (manager +2224) is 1, the statuses +252 and +260 get the public status +256.
    /// 3. The bit 1 of +184 is cleared. A node with a fixed state that is not 0 adds 1 to the global data +136, and
    ///    also to +140 with the bit 0 of +184. A fixed node adds 1 to +144. The global data is that of the partition
    ///    of the g node of `p` (+56).
    pub fn initialise_p_node(&mut self, p: Id<PNode>) {
        let k = super::edit::status_slot(self.globals.apply_state.0);
        let iteration = self.solve_iteration;
        let partition = self.partition_of_p(p);
        let node = &mut self.p_nodes.nodes[p];
        let current = node.s_status[k];
        node.s_status = [current; 3];
        node.stored_status = [current; 2];
        if iteration == 1 {
            node.previous_status = [node.status; 2];
        }
        node.flags &= !super::p_node::INCREMENTAL;
        let counts = &mut self.partitions[partition].global_data.p_nodes;
        if node.fixed == FixedState::FIXED {
            counts.fixed += 1;
        } else {
            counts.free += 1;
            if node.flags & super::p_node::APPLICATION != 0 {
                counts.application += 1;
            }
        }
    }

    /// Step 7 of `DCM2_g_node::initialise` (0x5fa9b0, slot 194): [`Self::initialise_p_node`] on each p node of the
    /// list +184 of the g node `g`, from the head. O(n) in the p nodes of `g`.
    pub(crate) fn initialise_p_nodes_of_g(&mut self, g: Id<GNode>) {
        for p in self.p_nodes_of_g(g) {
            self.initialise_p_node(p);
        }
    }

    /// `DCM2_g_node_list::initialise_before_preprocess` (decompiled line 33 of `initialise_nodes`, 0x640540) on the
    /// unknown list of the partition `p`: `DCM2_g_node::initialise_before_preprocess` (slot 196, 0x5e81e0) of each
    /// node, from the head. O(n + q) in the g nodes and the p nodes.
    ///
    /// A g node with a p node list calls `DCM2_g_node::process_p_nodes` (0xb13480) only if `use_t_nodes` is true.
    /// Then [`Self::p_node_before_preprocess`] runs on each p node of the list, from the head.
    ///
    /// # Panics
    ///
    /// For a p node with t nodes: `process_p_nodes` makes a `DCM2_t_of_p_node` for it, or moves it through a second
    /// list (refer to [`super::t_nodes`]).
    pub(crate) fn p_nodes_before_preprocess(&mut self, p: Id<Partition>) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            let p_nodes = self.p_nodes_of_g(g);
            if !p_nodes.is_empty() {
                self.stop_with_t_nodes(p, "DCM2_g_node::process_p_nodes", 0xb1_3480);
            }
            for q in p_nodes {
                self.p_node_before_preprocess(q);
            }
        }
    }

    /// `DCM2_p_node::initialise_before_preprocess()` (0x858500) of the p node `p`. O(1) for the ported paths, plus
    /// the new d node of [`Self::make_parameter_bond`].
    ///
    /// The function first sets the bit 0x10 of the d node of the bond (+296) and writes 0 into the parametric end
    /// (+216). A node with a fixed state that is not 0 and with no term (the list +136) then returns. `gdb` measured
    /// these two writes for the free p node of `e2_p_node_term`. For a fixed node, the steps are:
    ///
    /// 1. Dimension data that is not single-geometry data (slot 48) gets `lock_help_points(d, g)` (0x856560): the help
    ///    object of the end of the parametric g node gets 1 at +28, if `help_point_available`. Single-geometry data
    ///    (a curve length) gives the help object of the active end of the bond of `p` (`active_end`, 0x61dc60) 1 at
    ///    +28: the two ends are on the same g node.
    /// 2. `DCM2_d_node::directed_distance(null, null)` (0x408630) gives 0 for a type other than 0 and 38.
    /// 3. Slot 135 (`dormant`, 0x3fe510) is false: the port has no dormant list. Slot 106 is the base function
    ///    `DCM2_d_node::passive`, thus the function does not call it.
    /// 4. [`Self::make_parameter_bond`], and the bit 0x20 of the d node flag word +296.
    /// 5. +144 gets null (the variable g node of the terms). Slot 207 (`normal_constraint`, 0x287620) gives 0, thus
    ///    a node with no term returns. A node with terms gets [`Self::make_terms_variable`].
    ///
    /// A free node with terms also goes to step 2 and then to step 5.
    ///
    /// # Panics
    ///
    /// For a d node of the type 0 or 38 (the directed distance), and for the panics of
    /// [`Self::make_terms_variable`].
    pub(crate) fn p_node_before_preprocess(&mut self, p: Id<PNode>) {
        let node = &mut self.p_nodes.nodes[p];
        node.parametric_end = 0;
        let (fixed, terms) = (node.fixed == FixedState::FIXED, !node.terms.is_empty());
        let d = self.bonds[node.bond].d_node;
        self.d_nodes[d].flags |= super::p_node::D_HAS_P_NODE;
        if !fixed && !terms {
            return;
        }
        if fixed && self.d_nodes[d].data.single_geometry {
            // Single-geometry data (slot 48): the help object of the active end of the bond (`active_end`, 0x61dc60:
            // the end 0 for the first bond of the d node, else the end 1) gets 1 at +28.
            let h = self.p_nodes.nodes[p].bond;
            let end = usize::from(self.d_nodes[d].bonds[0] != h);
            if let Some(e) = self.d_nodes[d].data.parameters[end].as_mut() {
                e.help.dword_28 = 1;
            }
        } else if fixed {
            self.lock_help_point(d, self.parametric(p));
        }
        if matches!(self.d_nodes[d].kind.0, 0 | 38) {
            not_ported(
                "DCM2_d_node::directed_distance (0x408630) in initialise_before_preprocess of a p node",
                0x85_8500,
            );
        }
        if fixed {
            self.make_parameter_bond(p);
            self.d_nodes[d].flags |= D_HAS_PARAMETER_BOND;
        }
        self.p_nodes.nodes[p].variable = None;
        if terms {
            self.make_terms_variable(p);
        }
    }

    /// The terms part of `DCM2_p_node::initialise_before_preprocess()` (0x858500, the decompiled lines 102 thru 189):
    /// the variable of the terms of the p node `p`. O(t) in the terms of `p`, plus the terms of their e nodes.
    ///
    /// 1. The `DCM2_var_para_d_node(p, list)` (0xb7fdc0): a PARAMETER_VALUE (46) d node between the parametric g node
    ///    of `p` and the g node of the pair of its bond, at the head of the system dimension list (+144) of the
    ///    partition, with `p` at +312. Then `just_constructed` and slot 51 (`initialise(0, true, false)`).
    /// 2. The d node D of the bond of `p` gets the bit 0x80 of +296, and `set_variable_help_parameter(active_end)`
    ///    (0x387190) sets the bit 3 of the flag word +36 of the end of the bond.
    /// 3. A `DCM2_variable(null, g2, mg, true)` with the application pointer of `p` at +40, then the
    ///    `DCM2_variable_g_node(var, unknown, v, gd, mg, true)` (0xb7db30) of the new d node at the head of the
    ///    unknown list (+56), and its `initialise` (0xb7f7f0). `p` +144 gets the variable.
    /// 4. A free `p` (+248 is not 0): `make_internal` of the dimension data of D.
    /// 5. For each term of `p` (the pncf list +136, from the head): `DCM2_variable_g_node::add_reference(e, pncf)`
    ///    (0xb7bfb0) makes a `DCM2_cfp_node` with the coefficient of the term at the head of the cf list of the
    ///    variable, and the function pushes it onto the start of the stack (+240) of the e node of the term.
    ///
    /// # Panics
    ///
    /// For the panics of the measure of the new d node in the variable constructor.
    pub fn make_terms_variable(&mut self, p: Id<PNode>) {
        let h = self.p_nodes.nodes[p].bond;
        let d = self.bonds[h].d_node;
        let g = self.parametric(p);
        let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
        let other = self.bonds[pair].g_node;
        let partition = self.partition_of_d(d);
        let list = self.partitions[partition].system_dimensions;
        let vp = self.make_unpruned_constraint(g, other, ConstraintKind(PARAMETER_VALUE), list);
        self.p_nodes.var_para.insert(vp, p);
        self.d_nodes[d].flags |= D_HAS_VARIABLE;
        let end = usize::from(self.d_nodes[d].bonds[0] != h);
        let data = &mut self.d_nodes[d].data;
        if let Some(e) = data.parameters[end].as_mut() {
            e.mask |= 8;
        }
        if let Some(e) = data.vectors[end].as_mut() {
            e.mask |= 8;
        }
        let unknown = self.partitions[partition].unknown;
        let v = self.new_internal_variable(unknown, super::nodes::VNode::D(vp), false);
        self.geometry_mut(v).app = self.p_nodes.nodes[p].app;
        self.initialise_g_node(partition, v);
        self.initialise_public_variable(v);
        self.p_nodes.nodes[p].variable = Some(v);
        if self.p_nodes.nodes[p].fixed != FixedState::FIXED {
            self.d_nodes[d].data.make_internal();
        }
        for term in self.p_nodes.nodes[p].terms.clone() {
            let cf_stamp = self.next_cf_stamp(v);
            self.e_nodes[term.equation].terms.insert(
                0,
                super::e_node::Term {
                    variable: v,
                    app: term.app,
                    value: 0.0,
                    offset: 0.0,
                    fixed: false,
                    passive: false,
                    component: None,
                    cf_stamp,
                },
            );
            self.public_variable_mut(v).equations.insert(0, term.equation);
        }
    }

    /// `DCM2_g_node::parameter_node(g1, h1)` (0x854f50) for the first bond h1 (+120) of the PARAMETER_VALUE (46) d
    /// node `d`, as `DCM2_d_node::measured_value` (0x409f90) calls it: the p node of a `DCM2_var_para_d_node` (slot
    /// 182), else the first p node of the original of g1 (slot 63, the list +184) whose bond +120
    /// ([`PNode::parameter_bond`]) is h1. O(n) in the p nodes of the original of g1.
    #[must_use]
    pub fn parameter_value_p_node(&self, d: Id<super::nodes::DNode>) -> Option<Id<PNode>> {
        if let Some(p) = self.var_para_pnode(d) {
            return Some(p);
        }
        let h1 = self.d_nodes[d].bonds[0];
        let owner = self.split_original(self.bonds[h1].g_node);
        let list = *self.p_nodes.by_g.get(&owner)?;
        nodes_of(&self.p_nodes.nodes, &self.p_nodes.lists, list)
            .into_iter()
            .find(|&p| self.p_nodes.nodes[p].parameter_bond == Some(h1))
    }

    /// `DCM2_p_node::relaxed_parameter_value(&t)` (0x853940) of the p node `p` in the present apply state: the
    /// parameter of the projection of the other geometry of the bond of `p` onto the parametric g node. O(k) in the
    /// iterations of the projection.
    ///
    /// The d node D of the bond is not an external equal d node (slot 244 is null) and not a NORMAL (slot 207). Thus
    /// the data is that of D, the curve is the geometry of the g node of `p`, the other geometry is that of the pair
    /// bond, and the end is the end of the bond of `p`. With no dependence bond (+128), no equal derivative handler
    /// (+288), and a type other than 25, the result is `DCM2_dim_end::dm_relax_parameter(&t, curve, other, null)`
    /// (0x392270): `DCM2_dm_relax_parameter` (0x391ac0) with the end of the bond. The function ignores the success.
    ///
    /// # Panics
    ///
    /// For an external equal d node, a NORMAL, a dependence bond, an equal derivative handler, or a CURVE_LENGTH (the
    /// type 25): task K.6. Also for the panics of `dm_relax_parameter`.
    #[must_use]
    pub fn relaxed_parameter_value(&self, p: Id<PNode>) -> f64 {
        let node = &self.p_nodes.nodes[p];
        let h = node.bond;
        let d = self.bonds[h].d_node;
        let kind = self.d_nodes[d].kind;
        if self.is_external_equal_d(d)
            || kind == ConstraintKind::NORMAL
            || node.dependence.is_some()
            || self.d_nodes[d].equal.is_some()
            || kind.0 == 25
        {
            not_ported(
                "DCM2_p_node::relaxed_parameter_value of an external equal d node, a NORMAL, a dependence bond, an \
                 equal derivative handler, or a CURVE_LENGTH",
                0x85_3940,
            );
        }
        let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
        // The curve is +208 of the g node of the p node list (+8, its +16), not of the g node of the bond: a bond on a
        // copy of the curve keeps the geometry of the original here.
        let curve = self.bond_geometry(self.parametric(p));
        let other = self.bond_geometry(self.bonds[pair].g_node);
        let first = self.d_nodes[d].bonds[0] == h;
        let globals = self.bond_globals();
        crate::construct::ellipse::dm_relax_parameter(&self.d_nodes[d].data, first, &curve, &other, &globals).1
    }

    /// Stop if `d` is a `DCM2_var_para_d_node`: the function `function` (at `address`) reads slot 78
    /// (`var_para_d_node`, 0xb7fe40) or slot 182 (`var_para_pnode`, 0xb7fe30) of `d`, and its port takes the base
    /// functions (`false` and null). O(1).
    ///
    /// # Panics
    ///
    /// If `d` is a `DCM2_var_para_d_node` (task B.2, part p).
    #[track_caller]
    pub(crate) fn stop_at_var_para(&self, d: Id<super::nodes::DNode>, function: &str, address: u32) {
        if self.p_nodes.var_para.contains_key(&d) {
            not_ported(&format!("{function} of a DCM2_var_para_d_node"), address);
        }
    }

    /// `true` if the term of `v` is a `DCM2_cfp_node`: `v` is the variable of the terms of a p node, whose d node
    /// is a `DCM2_var_para_d_node`. O(1).
    #[must_use]
    pub fn is_var_para_variable(&self, v: Id<GNode>) -> bool {
        self.g_nodes[v].public_variable.as_deref().is_some_and(
            |data| matches!(data.dimension, Some(super::nodes::VNode::D(d)) if self.p_nodes.var_para.contains_key(&d)),
        )
    }

    /// `DCM2_d_node::pseudo_fixed()` (slot 104, 0x404c60) of the `DCM2_var_para_d_node` `d`, which has its variable
    /// (the cf node +128 is not null). O(1).
    ///
    /// With no directed d node (+272), the result is `true` if the g nodes of the two bonds are fixed (+140 is 0).
    /// Else slot 262 (`internal_to_set`, the base function) decides: the result is `false` unless the two bonds have
    /// the same graph node, a set (the type bits 0x4000380), and the d node is internal to that set. Then the result
    /// is `true` if the type of the graph node is 10.
    ///
    /// # Panics
    ///
    /// For a d node with a directed d node: the walk of the chain +272 comes with task B.4 (part p).
    #[must_use]
    pub fn var_para_pseudo_fixed(&self, d: Id<super::nodes::DNode>) -> bool {
        const SET_TYPE_BITS: u32 = 0x0400_0380;
        assert!(
            self.directed_d_node_of(d).is_none(),
            "the chain +272 of DCM2_d_node::pseudo_fixed (0x404c60) comes with task B.4 (part p)"
        );
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        if self.g_nodes[g1].fixed == FixedState::FIXED && self.g_nodes[g2].fixed == FixedState::FIXED {
            return true;
        }
        let graph = self.graph_node(g1);
        if self.geometry(graph).type_bit & SET_TYPE_BITS == 0 || graph != self.graph_node(g2) {
            return false;
        }
        self.internal_to_set(d) && self.geometry(graph).kind.0 == 10
    }

    /// Slot 182 (`var_para_pnode`) of the d node `d`: the p node of a `DCM2_var_para_d_node` (0xb7fe30), else null
    /// (the base function). O(1).
    #[must_use]
    pub fn var_para_pnode(&self, d: Id<super::nodes::DNode>) -> Option<Id<PNode>> {
        self.p_nodes.var_para.get(&d).copied()
    }

    /// `DCM2_d_node::set_dimension_value(value, false)` (slot 117, 0x404660) of the PARAMETER_VALUE (46) d node `d` of
    /// the variable of the terms of a p node. O(1).
    ///
    /// The p node P is `DCM2_g_node::parameter_node(g, d)` of the g node of the first bond of `d`: the p node of
    /// `d` ([`Self::var_para_pnode`]). A free P (+248 is not 0) gives the value to the end of its bond (+112,
    /// `DCM2_h_node::dim_end`): `DCM2_dim_end::set_locked_help_parameter(value)` (0x389970). The help parameter (+24)
    /// gets `set_value(map_to_parametric_limits(value))` (slots 15 and 30, with the limits of the curve of P and the
    /// tolerance E of the manager globals +104), its dword +32 becomes 1, and bit 0 of the flag word +36 of the end is
    /// set. The clone p node of P (+152) is null in the port.
    ///
    /// # Panics
    ///
    /// If `d` has no p node, and for an end with a help point that is not a help parameter (task B.2, part p).
    pub fn var_para_set_dimension_value(&mut self, d: Id<super::nodes::DNode>, value: f64) {
        let p = self
            .var_para_pnode(d)
            .expect("the PARAMETER_VALUE d node of a variable has its p node");
        if self.p_nodes.nodes[p].fixed == super::nodes::FixedState::FIXED {
            return;
        }
        let h = self.p_nodes.nodes[p].bond;
        let curve = self.bonds[h].g_node;
        let owner = self.bonds[h].d_node;
        let i = usize::from(self.d_nodes[owner].bonds[0] != h);
        let limits = self.help_parameter_limits(curve, "DCM2_dim_end::set_locked_help_parameter (0x389970)");
        let (state, tol) = (self.globals.apply_state, self.globals.resolutions.relative);
        let data = &mut self.d_nodes[owner].data;
        assert!(
            data.vectors[i].is_none(),
            "DCM2_dim_end::set_locked_help_parameter (0x389970) of a help vector comes with task B.2 (part p, the p \
             nodes on curves)"
        );
        if let Some(end) = data.parameters[i].as_mut() {
            let t = end.help.map_to_parametric_limits(value, limits, tol);
            end.help.set_value(state, t);
            end.help.dword_32 = 1;
            end.mask |= 1;
        }
    }

    /// `DCM2_d_node::lock_help_points(d, g)` (0x856560) for a geometry `g` of the d node `d` with dimension data
    /// that is not single-geometry data: refer to [`Self::set_help_point_lock`]. O(1).
    fn lock_help_point(&mut self, d: Id<super::nodes::DNode>, g: Id<GNode>) {
        self.set_help_point_lock(d, g, true);
    }

    /// `DCM2_p_node::make_parameter_bond()` (0x858440) of the p node `p`: the PARAMETER_VALUE (46) d node with no
    /// dimension between the parametric g node of `p` and the g node of the pair of its bond, at the head of the
    /// system dimension list (+144) of the partition. Then `just_constructed`, the field +120 of `p` gets the first
    /// bond of the new d node, and slot 51 (`initialise(0, true, false)`). The result is the new d node. O(1).
    pub(crate) fn make_parameter_bond(&mut self, p: Id<PNode>) -> Id<super::nodes::DNode> {
        let h = self.p_nodes.nodes[p].bond;
        let g = self.parametric(p);
        let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
        let other = self.bonds[pair].g_node;
        let list = self.partitions[self.partition_of(g)].system_dimensions;
        let d = self.make_unpruned_constraint(g, other, ConstraintKind(PARAMETER_VALUE), list);
        self.p_nodes.nodes[p].parameter_bond = Some(self.d_nodes[d].bonds[0]);
        d
    }

    /// `DCM2_p_node::fix(p, 0)` (0x853ef0) of a p node with no application bit (bit 0 of +184): a node with a fixed
    /// state that is not 0 becomes fixed, gets the bit 4 of +184, and moves from the counter +136 to +144. A fixed
    /// node becomes free, loses the bit 4, and moves back. O(1).
    ///
    /// # Panics
    ///
    /// For a node with the application bit: the status steps and `DCM2_pn_change_status` of that branch are in
    /// [`Self::fix_p_node`], which calls this function only for the other branch.
    pub fn fix_internal_p_node(&mut self, p: Id<PNode>) {
        let partition = self.partition_of_p(p);
        let node = &mut self.p_nodes.nodes[p];
        if node.flags & super::p_node::APPLICATION != 0 {
            not_ported("DCM2_p_node::fix(0) of an application p node", 0x85_3ef0);
        }
        let counts = &mut self.partitions[partition].global_data.p_nodes;
        if node.fixed == FixedState::FIXED {
            node.fixed = FixedState::FREE;
            node.flags &= !super::p_node::FIXED_BIT;
            counts.fixed -= 1;
            counts.free += 1;
        } else {
            node.fixed = FixedState::FIXED;
            node.flags |= super::p_node::FIXED_BIT;
            counts.fixed += 1;
            counts.free -= 1;
        }
    }

    /// `DCM2_h_node::make_fixed_parameter(end, false, false)` (0x85a5a0) of the bond `h`. With `use_t_nodes` false
    /// for the partition of the g node of `h`, the steps are:
    ///
    /// 1. `DCM2_g_node::make_parameter_node(d, &p, null)` (0x857540) on the g node of `h`, with the d node of `h`.
    /// 2. [`Self::fix_internal_p_node`], then [`Self::p_node_before_preprocess`], then `set_parametric_end(end)`.
    ///
    /// The result is the p node. O(n) in the p nodes of the g node.
    ///
    /// # Panics
    ///
    /// With t nodes: the original makes a t node of the bond (`DCM2_h_node::make_t_node`, 0xafd100) in the place of
    /// the p node (refer to [`super::t_nodes`]). Also if `make_parameter_node` gives null: the original then calls
    /// `fix` on a null pointer.
    pub(crate) fn make_fixed_parameter(&mut self, h: Id<super::nodes::Bond>, end: i32) -> Id<PNode> {
        let (g, d) = (self.bonds[h].g_node, self.bonds[h].d_node);
        self.stop_with_t_nodes(
            self.partition_of(g),
            "DCM2_h_node::make_fixed_parameter (the t node of DCM2_h_node::make_t_node, 0xafd100)",
            0x85_a5a0,
        );
        let Some((p, _)) = self.make_parameter_node(g, d) else {
            panic!(
                "make_parameter_node (0x857540) gives null in make_fixed_parameter (0x85a5a0): the original calls \
                 DCM2_p_node::fix on a null pointer"
            );
        };
        self.fix_internal_p_node(p);
        self.p_node_before_preprocess(p);
        self.p_nodes.nodes[p].parametric_end = end;
        p
    }

    /// Step 5 of `pre_process_constraints` (0x644050): `process_equal_parameter_constraints()` (0x46bc60) of the
    /// partition `p`. O(d) in the d nodes, plus the constructs.
    ///
    /// The function returns if the global data count +68 (the EQUAL_PARAMETER d nodes) is 0. Else each d node of
    /// `dimension_list` (+104), from the head, with an active first bond (+52 is not 1) that is a
    /// `DCM2_equal_parameter_d_node` (the `__dynamic_cast`) gets `construct(unknown_list, system_dimension_list)`
    /// ([`Self::construct_equal_parameter`]). With t nodes, the call is `make_equal_t`.
    ///
    /// # Panics
    ///
    /// For `make_equal_t` (the t nodes, task B.2), and for the panics of the construct.
    pub(crate) fn process_equal_parameter_constraints(&mut self, p: Id<Partition>) {
        if self.partitions[p].global_data.equal_parameters == 0 {
            return;
        }
        let (unknown, list) = (self.partitions[p].unknown, self.partitions[p].system_dimensions);
        for d in nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].dimensions) {
            if self.bonds[self.d_nodes[d].bonds[0]].passive || !self.p_nodes.equal_parameters.contains_key(&d) {
                continue;
            }
            if self.use_t_nodes(p) {
                not_ported("DCM2_equal_parameter_d_node::make_equal_t (the t nodes)", 0x46_bc60);
            }
            self.construct_equal_parameter(d, unknown, list);
        }
    }

    /// Step 8 of `pre_process_constraints` (0x644050): `DCM2_idimension_system::reset_discon_sides` (0x63c350) of the
    /// partition `p`. `DCM2_d_node_list::reset_discon_sides` (0x72dec0) on the dimension list (+104), then on the
    /// system dimension list (+144), clears the bit 0x10 of the flag word +36 of the two end records (+40, then +32)
    /// of the dimension data of each d node (`set_discon_side_specified(end, 0)`, 0x387450). O(d) in the d nodes.
    pub(crate) fn reset_discon_sides(&mut self, p: Id<Partition>) {
        for list in [self.partitions[p].dimensions, self.partitions[p].system_dimensions] {
            for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
                let data = &mut self.d_nodes[d].data;
                for e in data.parameters.iter_mut().flatten() {
                    e.mask &= !DISCON_SIDE_SPECIFIED;
                }
                for e in data.vectors.iter_mut().flatten() {
                    e.mask &= !DISCON_SIDE_SPECIFIED;
                }
            }
        }
    }

    /// Step 9 of `pre_process_constraints` (0x644050) for the p nodes of the partition `p`: `DCM2_g_node_list::apply`
    /// with slot 300 (`DCM2_g_node::process_discon_sides`, 0x856e10). Each g node of the unknown list calls
    /// [`Self::get_discon_side`] on each p node of its list +184, from the head. O(n + q) in the g nodes and the p
    /// nodes, plus the bonds of the walks of `find_equal_para`.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::p_node_get_discon_side`].
    pub(crate) fn process_discon_sides(&mut self, p: Id<Partition>) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            for q in self.p_nodes_of_g(g) {
                self.get_discon_side(q);
            }
        }
    }

    /// `DCM2_p_node::get_discon_side(null)` (0x856b60) of the p node `p`: [`Self::p_node_get_discon_side`] with no
    /// second p node.
    pub(crate) fn get_discon_side(&mut self, p: Id<PNode>) {
        self.p_node_get_discon_side(p, None);
    }

    /// `DCM2_p_node::get_discon_side(q)` (0x856b60) of the p node `p`, with the second p node `q` or null. O(b) in
    /// the bonds of the walk of [`Self::fixed_set`].
    ///
    /// The end of the dimension data of the d node of the bond of `p` is the end of the geometry of `p` (the port
    /// data is not single-geometry data, slot 6). The steps are:
    ///
    /// 1. F is `DCM2_p_node_util::fixed_set(p, false, false)` ([`Self::fixed_set`]).
    /// 2. With a null application pointer (+192) and no `q`, with no F, or if the parameter of F
    ///    (`DCM2_p_node::parameter_value`, 0x853440) is not at a discontinuity of the geometry
    ///    (`DCM2_geometry::is_discon(t, null, null)`, 0x774ae0), the function clears the bit 0x10 (the side is
    ///    specified) of the flag word +36 of the end (`set_discon_side_specified(g, 0)`, 0x387370) and returns.
    /// 3. Else the side S is the side of the end of `q` (slot 10 of its dimension data, `pn_discon_side`, 0x382930)
    ///    or, with no `q`, the callback `p_node_discon_side` of `p` (slot 45 of the frustum wrapper).
    /// 4. S = 2 (`DCM_PN_DEFAULT`) is the step 2. S = 1 (`DCM_PN_LOWER`) sets the bit 0x10 and clears the bit 0x20
    ///    (`set_discon_side_upper(g, 0)`, 0x3873e0). S = 0 (`DCM_PN_UPPER`) sets the two bits. Other values change
    ///    no bit.
    /// 5. For each S other than 2: slot 60 of the d node (`set_root_number(0)`), then slot 258
    ///    (`set_alignment(null)`) if slot 242 (`equal_derivative_d_node`) is not null.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::is_discon`] (a parametric curve, or a spline with a discontinuity: task N.3), and
    /// for an F whose end has no help parameter (`parameter_value` reads a null help object).
    pub(crate) fn p_node_get_discon_side(&mut self, p: Id<PNode>, q: Option<Id<PNode>>) {
        let h = self.p_nodes.nodes[p].bond;
        let d = self.bonds[h].d_node;
        let end = usize::from(self.d_nodes[d].bonds[1] == h);
        let app = self.p_nodes.nodes[p].app;
        let fixed = self.fixed_set(p);
        let side = match fixed {
            Some(f) if !app.is_null() || q.is_some() => {
                // The ported types of `is_discon` give their result before the first read of t.
                let _t = self.p_node_parameter_value(f);
                if self
                    .is_discon(self.parametric(p), "DCM2_p_node::get_discon_side (0x856b60)")
                    .is_some()
                {
                    match q {
                        Some(q) => ffi::DCM_pn_discon_side(self.p_node_discon_side(q)),
                        None => self.app.p_node_discon_side(app),
                    }
                } else {
                    ffi::DCM_pn_discon_side::DCM_PN_DEFAULT
                }
            }
            _ => ffi::DCM_pn_discon_side::DCM_PN_DEFAULT,
        };
        // The setters change nothing for an end with no record.
        let mut no_record = 0;
        let mask = self.d_nodes[d].data.parameters[end]
            .as_mut()
            .map_or(&mut no_record, |e| &mut e.mask);
        match side {
            ffi::DCM_pn_discon_side::DCM_PN_DEFAULT => {
                *mask &= !DISCON_SIDE_SPECIFIED;
                return;
            }
            ffi::DCM_pn_discon_side::DCM_PN_LOWER => *mask = (*mask | DISCON_SIDE_SPECIFIED) & !DISCON_SIDE_UPPER,
            ffi::DCM_pn_discon_side::DCM_PN_UPPER => *mask |= DISCON_SIDE_SPECIFIED | DISCON_SIDE_UPPER,
            _ => {}
        }
        self.set_root_number(d);
        if self.equal_derivative_class(d).is_some() {
            self.set_alignment(d);
        }
    }

    /// `DCM2_p_node_util::fixed_set(p, false, false)` (0x856a90): `p` if it is fixed (+248 is 0). Else the first
    /// fixed node of [`Self::find_equal_p_nodes`], or `None`. O(b) in the bonds of the walk of `find_equal_para`.
    #[must_use]
    pub fn fixed_set(&self, p: Id<PNode>) -> Option<Id<PNode>> {
        self.fixed_set_with(p, false)
    }

    /// `DCM2_p_node_util::fixed_set(p, active, false)` (0x856a90): as [`Self::fixed_set`], with `active` as the
    /// second argument of `find_equal_p_nodes` (the bonds of `find_equal_para`: only the active bonds with `true`).
    /// O(b) in the bonds of the walk.
    #[must_use]
    pub fn fixed_set_with(&self, p: Id<PNode>, active: bool) -> Option<Id<PNode>> {
        if self.p_nodes.nodes[p].fixed == FixedState::FIXED {
            return Some(p);
        }
        self.find_equal_p_nodes_with(p, active)
            .into_iter()
            .find(|&q| self.p_nodes.nodes[q].fixed == FixedState::FIXED)
    }

    /// `DCM2_p_node::find_equal_p_nodes(stack, false, false)` (0x855c60) of the p node `p`: the p nodes that an
    /// internal equal parameter d node makes equal to `p`. O(b) in the bonds of the first geometry of the d node of
    /// `p`.
    ///
    /// The function calls `DCM2_g_node::find_equal_para(g1, g2, p, false)` ([`Self::find_equal_para`], all the bonds)
    /// with the two geometries of the d node of the bond of `p`. With no class, the result is empty. With a class, it
    /// walks all the hes nodes (+528) of the class, from the head: the p nodes of the two bonds of the d node of each
    /// hes node (`DCM2_g_node::parameter_node(h)`, [`Self::parameter_node_of_bond`]) whose g node is the g node of `p`
    /// go onto a stack, the first bond first. The result is the stack from its top, thus in the opposite sequence.
    #[must_use]
    pub fn find_equal_p_nodes(&self, p: Id<PNode>) -> Vec<Id<PNode>> {
        self.find_equal_p_nodes_with(p, false)
    }

    /// `DCM2_p_node::find_equal_p_nodes(stack, active, false)` (0x855c60): as [`Self::find_equal_p_nodes`], with
    /// `find_equal_para(g1, g2, p, active)`. O(b) in the bonds of the walk.
    #[must_use]
    pub fn find_equal_p_nodes_with(&self, p: Id<PNode>, active: bool) -> Vec<Id<PNode>> {
        let d = self.bonds[self.p_nodes.nodes[p].bond].d_node;
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let Some(class) = self.find_equal_para(g1, g2, p, active) else {
            return Vec::new();
        };
        let own = self.bonds[self.p_nodes.nodes[p].bond].g_node;
        let mut stack = Vec::new();
        for x in self.equal_size(class).hes.clone() {
            for h in self.d_nodes[x].bonds {
                let found = self.parameter_node_of_bond(self.bonds[h].g_node, h);
                if let Some(q) = found.filter(|&q| self.bonds[self.p_nodes.nodes[q].bond].g_node == own) {
                    stack.push(q);
                }
            }
        }
        stack.reverse();
        stack
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::system::p_node::{D_HAS_P_NODE, PNodeCounts};
    use crate::system::test_app::{Shape, TestApp};

    /// The system of `e2_equal_parameter`: a fixed ellipse 1 with the points 2 and 3 on it (the coincidents 10 and
    /// 11), and the p nodes 20 and 21 of the two coincidents on the ellipse.
    fn system() -> (System<TestApp>, Id<GNode>, [Id<PNode>; 2]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 3.0, 2.0));
        app.shapes.insert(2, Shape::Point([2.9, 0.6]));
        app.shapes.insert(3, Shape::Point([-0.5, 2.1]));
        app.dimensions.insert(10, (DType::Coincident, 0.0));
        app.dimensions.insert(11, (DType::Coincident, 0.0));
        app.help_parameters.borrow_mut().insert((10, 1), 0.2);
        app.help_parameters.borrow_mut().insert((11, 1), 1.1);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2, 3].map(|id| s.add_g(AppPtr::from_addr(id)).expect("a geometry"));
        let d10 = s.add_d(AppPtr::from_addr(10), g[1], g[0]).expect("a coincident");
        let d11 = s.add_d(AppPtr::from_addr(11), g[2], g[0]).expect("a coincident");
        let p20 = s.parameter_node(AppPtr::from_addr(20), g[0], d10).expect("a p node");
        let p21 = s.parameter_node(AppPtr::from_addr(21), g[0], d11).expect("a p node");
        let _ = s.app.take_log();
        (s, g[0], [p20, p21])
    }

    fn counts(s: &System<TestApp>, p: Id<PNode>) -> (i32, i32, i32) {
        let PNodeCounts {
            free,
            application,
            fixed,
        } = s.partitions[s.partition_of_p(p)].global_data.p_nodes;
        (free, application, fixed)
    }

    /// The initialise of the solve: `zero` of the global data, then step 7 of each g node initialise.
    fn initialise(s: &mut System<TestApp>, ellipse: Id<GNode>, p: Id<PNode>) {
        let partition = s.partition_of_p(p);
        s.partitions[partition].global_data.zero();
        s.initialise_p_nodes_of_g(ellipse);
    }

    #[test]
    fn the_counters_agree_with_the_measures_of_e2_equal_parameter() {
        let (mut s, ellipse, [p20, p21]) = system();
        // The inline copy in parameter_node counts before the application bit.
        assert_eq!(counts(&s, p20), (2, 0, 0));
        initialise(&mut s, ellipse, p20);
        assert_eq!(counts(&s, p20), (2, 2, 0), "after the first solve");
        s.fix_p_node(p20);
        assert_eq!(counts(&s, p20), (1, 2, 1), "after DCM_fix_p");
        initialise(&mut s, ellipse, p20);
        assert_eq!(counts(&s, p20), (1, 1, 1), "after the second solve");
        assert_eq!(s.p_nodes_of_g(ellipse), vec![p21, p20], "a new node goes to the head");
    }

    #[test]
    fn the_initialise_copies_the_status_of_the_state_and_clears_the_bit_1() {
        let (mut s, _, [p20, _]) = system();
        let k = crate::system::edit::status_slot(s.globals.apply_state.0);
        let node = &mut s.p_nodes.nodes[p20];
        node.s_status[k] = 11;
        node.status = 10;
        node.flags |= crate::system::p_node::INCREMENTAL;
        s.solve_iteration = 1;
        s.initialise_p_node(p20);
        let node = &s.p_nodes.nodes[p20];
        assert_eq!((node.s_status, node.stored_status), ([11; 3], [11; 2]));
        assert_eq!(node.previous_status, [10, 10]);
        assert_eq!(node.flags & crate::system::p_node::INCREMENTAL, 0);
    }

    #[test]
    fn a_free_p_node_with_no_terms_gets_two_writes_before_the_preprocess() {
        let (mut s, _, [p20, _]) = system();
        let d = s.bonds[s.p_nodes.nodes[p20].bond].d_node;
        s.d_nodes[d].flags &= !D_HAS_P_NODE;
        s.p_nodes.nodes[p20].parametric_end = 2;
        s.p_node_before_preprocess(p20);
        assert_eq!(s.d_nodes[d].flags & D_HAS_P_NODE, D_HAS_P_NODE);
        assert_eq!(s.p_nodes.nodes[p20].parametric_end, 0);
        assert_eq!(s.d_nodes[d].flags & D_HAS_PARAMETER_BOND, 0);
    }

    #[test]
    fn a_fixed_p_node_locks_its_end_and_gets_a_parameter_bond() {
        let (mut s, ellipse, [p20, _]) = system();
        s.fix_p_node(p20);
        let h = s.p_nodes.nodes[p20].bond;
        let d = s.bonds[h].d_node;
        let point = s.bonds[s.bonds[h].pair.expect("a pair")].g_node;
        let system_list = s.partitions[s.partition_of(ellipse)].system_dimensions;
        s.p_node_before_preprocess(p20);
        assert_eq!(s.d_nodes[d].flags & 0x30, D_HAS_P_NODE | D_HAS_PARAMETER_BOND);
        // The ellipse is the second geometry of the coincident 10: the end 1.
        assert_eq!(s.d_nodes[d].data.parameters[1].expect("the end").help.dword_28, 1);
        let bond = s.p_nodes.nodes[p20].parameter_bond.expect("the bond +120");
        let value = s.bonds[bond].d_node;
        assert_eq!(s.d_nodes[value].kind, ConstraintKind(PARAMETER_VALUE));
        assert_eq!(s.bonds[bond].g_node, ellipse);
        assert_eq!(s.d_lists[system_list].head(), Some(value));
        assert_eq!(s.d_nodes[value].bonds.map(|b| s.bonds[b].g_node), [ellipse, point]);
        // The clean up of the g node writes null into +120.
        s.clean_up_p_nodes_of_g(ellipse);
        assert_eq!(s.p_nodes.nodes[p20].parameter_bond, None);
    }

    #[test]
    fn a_p_node_with_terms_gets_a_variable_and_a_var_para_d_node() {
        let (mut s, ellipse, [p20, _]) = system();
        s.app.equations.insert(30, (1, 0.0));
        let e = s.add_e(AppPtr::from_addr(30)).expect("an equation");
        assert_eq!(s.add_p_term(AppPtr::from_addr(31), e, p20), 1);
        let h = s.p_nodes.nodes[p20].bond;
        let d = s.bonds[h].d_node;
        s.p_node_before_preprocess(p20);
        let v = s.p_nodes.nodes[p20].variable.expect("the variable +144");
        let partition = s.partition_of(ellipse);
        let system_list = s.partitions[partition].system_dimensions;
        let vp = s.d_lists[system_list].head().expect("the var para d node");
        assert_eq!(s.var_para_pnode(vp), Some(p20));
        assert_eq!(s.d_nodes[vp].kind, ConstraintKind(PARAMETER_VALUE));
        assert_eq!(s.parameter_value_p_node(vp), Some(p20));
        assert_eq!(s.constraint_solvability_state(vp, 0), 4);
        assert!(s.is_var_para_variable(v));
        assert_eq!(s.geometry(v).app, s.p_nodes.nodes[p20].app);
        assert_eq!(s.d_lists[system_list].head(), Some(vp));
        assert_eq!(s.g_lists[s.partitions[partition].unknown].head(), Some(v));
        // The term of the variable is at the start of the stack of the e node, with the coefficient of the term.
        let term = s.e_nodes[e].terms[0];
        assert_eq!((term.variable, term.app), (v, AppPtr::from_addr(31)));
        assert_eq!(s.d_nodes[d].flags & D_HAS_VARIABLE, D_HAS_VARIABLE);
        // The ellipse is the second geometry of the coincident 10: the end 1 gets the bit 3, and the free node makes
        // the dimension data internal.
        assert_eq!(s.d_nodes[d].data.parameters[1].expect("the end").mask & 8, 8);
        assert!(s.d_nodes[d].data.internal_source.is_some());
        // The erase of the var para d node releases the p node and keeps the variable.
        s.erase_between_fixed(vp);
        assert_eq!(s.p_nodes.nodes[p20].variable, None);
        assert_eq!(s.d_nodes[d].data.parameters[1].expect("the end").mask & 8, 0);
        assert!(s.public_variable(v).dimension.is_none());
        s.clean_up_listed_g_node(v);
        assert!(s.g_nodes.get(v).is_none());
        assert!(s.e_nodes[e].terms.iter().all(|t| t.variable != v));
    }

    #[test]
    fn the_term_of_a_p_node_gets_a_central_difference_and_locks_the_help_parameter() {
        let (mut s, _, [p20, _]) = system();
        s.app.equations.insert(30, (1, -0.25));
        let e = s.add_e(AppPtr::from_addr(30)).expect("an equation");
        assert_eq!(s.add_p_term(AppPtr::from_addr(31), e, p20), 1);
        s.p_node_before_preprocess(p20);
        let v = s.p_nodes.nodes[p20].variable.expect("the variable +144");
        let dcm_types::handles::AnyNode::V(handle) = crate::system::delete::v_handle(v) else {
            panic!("a variable has a v handle")
        };
        s.app.residual_terms.insert(30, vec![(handle, 2.0)]);
        s.globals.apply_state = crate::model::view::ApplyState(1);
        let x = s.variable_value(v);
        let _ = s.app.take_log();
        let d = s.cfp_derivative_value(e, v).expect("a derivative");
        // r = 2x − 0.25 is linear: the central difference gives 2 up to the rounding of the steps.
        assert!((d - 2.0).abs() < 1.0e-6, "{d}");
        let log = s.app.take_log();
        assert_eq!(log.iter().filter(|l| l.starts_with("equation_residual")).count(), 2);
        // The steps x + h, x − 2h, and x + h bring the variable back to x, up to the rounding.
        assert!((s.variable_value(v) - x).abs() < 1.0e-12);
        // The free p node locks the help parameter of the end of its bond (the ellipse, the end 1 of the coincident).
        let d10 = s.bonds[s.p_nodes.nodes[p20].bond].d_node;
        let end = s.d_nodes[d10].data.parameters[1].expect("the end");
        assert_eq!((end.help.dword_32, end.mask & 1), (1, 1));
    }

    #[test]
    fn the_jiggle_of_the_variable_of_a_p_node_does_not_lock_the_help_parameter() {
        // `DCM2_variable_g_node::jiggle` (0xb7eb30) calls `set_value(value, false, true)`: with a3 `true` the
        // PARAMETER_VALUE d node writes nothing into the help parameter (api 3412).
        let (mut s, _, [p20, _]) = system();
        s.app.equations.insert(30, (1, -0.25));
        let e = s.add_e(AppPtr::from_addr(30)).expect("an equation");
        assert_eq!(s.add_p_term(AppPtr::from_addr(31), e, p20), 1);
        s.p_node_before_preprocess(p20);
        let v = s.p_nodes.nodes[p20].variable.expect("the variable +144");
        s.globals.apply_state = crate::model::view::ApplyState(2);
        let x = s.variable_value(v);
        let mut jiggler = crate::system::jiggle::Jiggler::new(10);
        assert!(s.variable_g_jiggle(v, &mut jiggler, 1.0, true));
        assert_eq!(jiggler.numerator, 2);
        assert!(s.variable_value(v) != x);
        let d10 = s.bonds[s.p_nodes.nodes[p20].bond].d_node;
        let end = s.d_nodes[d10].data.parameters[1].expect("the end");
        assert_eq!((end.help.dword_32, end.mask & 1), (0, 0));
    }

    #[test]
    fn the_internal_fix_moves_the_node_between_the_counters() {
        let (mut s, ellipse, [_, _]) = system();
        let d = s.bonds[s.p_nodes.nodes[s.p_nodes_of_g(ellipse)[0]].bond].d_node;
        let (p, added) = s.make_parameter_node(ellipse, d).expect("the p node from before");
        assert!(!added);
        s.p_nodes.nodes[p].flags &= !crate::system::p_node::APPLICATION;
        let before = counts(&s, p);
        s.fix_internal_p_node(p);
        assert_eq!(counts(&s, p), (before.0 - 1, before.1, before.2 + 1));
        assert_eq!(s.p_nodes.nodes[p].fixed, FixedState::FIXED);
        assert_ne!(s.p_nodes.nodes[p].flags & crate::system::p_node::FIXED_BIT, 0);
        s.fix_internal_p_node(p);
        assert_eq!(counts(&s, p), before);
        assert_eq!(s.p_nodes.nodes[p].flags & crate::system::p_node::FIXED_BIT, 0);
    }

    #[test]
    fn make_fixed_parameter_makes_a_fixed_internal_p_node_with_a_parameter_bond() {
        let (mut s, ellipse, [_, _]) = system();
        s.app.shapes.insert(5, Shape::Point([0.0, 2.0]));
        s.app.dimensions.insert(12, (DType::Coincident, 0.0));
        s.app.help_parameters.borrow_mut().insert((12, 1), 1.5);
        let point = s.add_g(AppPtr::from_addr(5)).expect("a point");
        let d = s.add_d(AppPtr::from_addr(12), point, ellipse).expect("a coincident");
        let before = counts(&s, s.p_nodes_of_g(ellipse)[0]);
        let h = s.d_nodes[d].bonds[1];
        let p = s.make_fixed_parameter(h, 0);
        let node = &s.p_nodes.nodes[p];
        assert_eq!(
            (node.fixed, node.flags, node.parametric_end),
            (FixedState::FIXED, 0x10, 0)
        );
        assert_eq!(node.app, AppPtr::NULL);
        assert_eq!(s.p_nodes_of_g(ellipse)[0], p, "the new node is at the head");
        // The inline initialise counts the node as free, and the fix moves it to the fixed counter.
        assert_eq!(counts(&s, p), (before.0, before.1, before.2 + 1));
        assert_eq!(s.d_nodes[d].flags & 0x30, 0x30);
        let bond = node.parameter_bond.expect("the bond +120");
        assert_eq!(s.d_nodes[s.bonds[bond].d_node].kind, ConstraintKind(PARAMETER_VALUE));
        assert!(s.app.take_log().iter().all(|entry| !entry.starts_with("p_status")));
    }

    #[test]
    fn restore_graph_gives_the_status_13_to_the_free_p_nodes_of_the_passive_bonds() {
        let (mut s, ellipse, _) = system();
        let p = s.p_nodes_of_g(ellipse)[0];
        let h = s.p_nodes.nodes[p].bond;
        let pair = s.bonds[h].pair.expect("a pair");
        let point = s.bonds[pair].g_node;
        let k = crate::system::edit::status_slot(s.globals.apply_state.0);
        let before = s.p_nodes.nodes[p].s_status[k];
        assert_ne!(before, 13);
        // The other bond of the d node is active: the walk of the ellipse does not count the bond.
        s.set_node_status(ellipse, crate::system::resolve::RESOLVED);
        s.restore_graph(ellipse);
        assert_eq!(s.p_nodes.nodes[p].s_status[k], before);
        assert_eq!(s.g_status(ellipse), 13);
        // From the point, the other bond (on the ellipse) is passive: the p node of the ellipse end changes.
        s.bonds[h].passive = true;
        s.set_node_status(point, crate::system::resolve::RESOLVED);
        s.restore_graph(point);
        assert_eq!(s.p_nodes.nodes[p].s_status[k], 13);
        // A fixed p node does not change.
        s.p_nodes.nodes[p].s_status[k] = before;
        s.p_nodes.nodes[p].fixed = FixedState::FIXED;
        s.set_node_status(point, crate::system::resolve::RESOLVED);
        s.restore_graph(point);
        assert_eq!(s.p_nodes.nodes[p].s_status[k], before);
    }

    #[test]
    #[should_panic(expected = "DCM2_p_node::fix(0) of an application p node")]
    fn the_internal_fix_of_an_application_node_stops() {
        let (mut s, _, [p20, _]) = system();
        s.fix_internal_p_node(p20);
    }

    #[test]
    fn a_free_p_node_has_no_fixed_set_and_no_discontinuity_side() {
        let (mut s, ellipse, [p20, p21]) = system();
        assert_eq!(s.find_equal_p_nodes(p20), Vec::new());
        assert_eq!(s.fixed_set(p20), None);
        let partition = s.partition_of(ellipse);
        s.process_discon_sides(partition);
        assert!(s.app.take_log().is_empty());
        // A fixed node is its own fixed set.
        s.fix_p_node(p21);
        assert_eq!(s.fixed_set(p21), Some(p21));
    }

    #[test]
    fn a_fixed_application_p_node_on_an_ellipse_gets_no_discontinuity_side() {
        let (mut s, _, [p20, _]) = system();
        s.fix_p_node(p20);
        let h = s.p_nodes.nodes[p20].bond;
        let d = s.bonds[h].d_node;
        let end = usize::from(s.d_nodes[d].bonds[1] == h);
        s.d_nodes[d].data.parameters[end].as_mut().expect("the end").mask |= DISCON_SIDE_SPECIFIED;
        let _ = s.app.take_log();
        // An ellipse has no discontinuity: the side is not specified, and the callback is not called.
        s.get_discon_side(p20);
        assert!(s.app.take_log().is_empty());
        let mask = s.d_nodes[d].data.parameters[end].expect("the end").mask;
        assert_eq!(mask & DISCON_SIDE_SPECIFIED, 0);
    }
}
