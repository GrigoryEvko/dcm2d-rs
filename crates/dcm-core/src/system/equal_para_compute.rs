//! The compute of an equal parameter (`DCM2_equal_para`, vtable 0xdc7e70) and the parameter reads of its p nodes:
//! `DCM2_equal_para::compute` (slot 185, 0x488070), `compute_size` (slot 367, 0x4801b0), `initialise_variable`
//! (slot 259, 0x4806e0), `canonical_modify_ng` (slot 248, 0x481660), `DCM2_p_node::relaxed_parameter_value`
//! (0x853940), and `DCM2_p_node::set_help_parameter` (0x8530e0), task C.1gc.
//!
//! The vtable of `DCM2_equal_para` has the base `DCM2_equal_scalar::size` (0x480350) at slot 377 and the base
//! `DCM2_equal_size::restore_graph` (0x480320) at slot 186 (read with `gdb`).
//!
//! `gdb` measured `wide_11479_30` (a NORMAL of a line and an ellipse): each compute of the two equal parameters reads
//! the defining p node on its TANGENT support (the type 7). Slot 276 of that support gives 4 and its bonds are
//! active, thus the value is `DCM2_p_node::parameter_value`. Then the help parameter of each of the two p nodes gets
//! slot 30 (`set_value`) with the value directly, because the defining p node is free.

use dcm_frustum::app::Application;

use super::System;
use super::equal_distance::EqualLink;
use super::nodes::{Bond, DNode, FixedState, GNode};
use super::p_node::PNode;
use super::resolve::RESOLVED;
use crate::compute::ComputeArgs;
use crate::construct::ellipse::dm_relax_parameter;
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;

/// The status that slot 186 (`DCM2_equal_size::restore_graph`, 0x480320) writes into a node with the status 11
const COMPUTED: i32 = 13;
/// The type `CURVE_LENGTH` of a d node (+236)
const CURVE_LENGTH: ConstraintKind = ConstraintKind(25);
/// The internal statuses 1 and 3, for which `compute_size` and `initialise_variable` start at the head of the hes list
const HEAD_STATUSES: [i32; 2] = [1, 3];

impl<F: Application> System<F> {
    /// The p node of the hes node of the d node `x` (`DCM2_d_node::equal_para_pnode`, 0x40b7c0: the p node +40 of
    /// the `DCM2_equal_parameter_handler` at +288). O(1).
    ///
    /// # Panics
    ///
    /// If `x` has no equal parameter handler: the original reads a null p node.
    fn hes_p_node(&self, x: Id<DNode>) -> Id<PNode> {
        match self.d_nodes[x].equal {
            Some(EqualLink::Parameter { p_node, .. }) => p_node,
            _ => panic!("DCM2_d_node::equal_para_pnode (0x40b7c0) of a hes node with no equal parameter handler"),
        }
    }

    /// The d node of the bond (+112) of the p node `p` and the end index of that bond in its dimension data
    /// (`DCM2_h_node::dim_end`, 0x61dc70: +32 for the first bond, else +40). O(1).
    fn p_node_end_index(&self, p: Id<PNode>) -> (Id<DNode>, usize) {
        let h = self.p_nodes.nodes[p].bond;
        let d = self.bonds[h].d_node;
        (d, usize::from(self.d_nodes[d].bonds[0] != h))
    }

    /// `DCM2_equal_para::compute(args)` (slot 185, 0x488070) of the equal parameter `g`. The result is always `true`.
    /// O(h) in the hes nodes, plus the relax of the defining p node.
    ///
    /// If `DCM2_equal_size::defining` ([`Self::equal_size_defining`]) gives a hes node and the byte +561 (the resolve
    /// of `prune_for_resolve`) is clear:
    ///
    /// 1. p is the p node of the defining hes node, and c is the d node of its bond (+112).
    /// 2. a is `true` if c is not passive (slot 106, the base `passive`: the two bonds have +52 = 1). For an internal
    ///    equal distance c, a is `true` if the passive states of its two bonds are different.
    /// 3. The value v is `DCM2_p_node::parameter_value` ([`Self::p_node_parameter_value`]) if slot 276 of c
    ///    (`constraint_solvability_state(0, 0, 0)`) gives 4 and a is `true`, or if c is a CURVE_LENGTH and the help
    ///    object of p is locked (+28 or +32 is 1). Else v is the output of `DCM2_p_node::relaxed_parameter_value`
    ///    ([`Self::p_node_relaxed_parameter_value`]), whose result is not read.
    /// 4. The scalar freedom and +552 get v. Then the size s is v, or slot 377 (the scalar freedom) with the byte
    ///    +560.
    /// 5. Each hes node of the list, from the head, whose p node q is not fixed (+248 is not 0): the help object of q
    ///    gets s. If the d node of q is not a CURVE_LENGTH and p is not fixed, slot 30 of the help object
    ///    (`set_value`) gets s directly. Else `DCM2_p_node::set_help_parameter` ([`Self::p_node_set_help_parameter`]).
    ///    Then +32 of the help object becomes 1.
    /// 6. With the incremental byte (2) and at least one such hes node: [`Self::mark_incremental`].
    ///
    /// At the end, slot 186 (`restore_graph`) writes the status 13 into a node with the status 11.
    ///
    /// # Panics
    ///
    /// For the panics of the relax, and for a free p node with no help object.
    pub(crate) fn equal_para_compute(&mut self, g: Id<GNode>, args: &ComputeArgs) -> bool {
        if let Some(defining) = self.equal_size_defining(g)
            && !self.equal_size(g).prune.resolved
        {
            let p = self.hes_p_node(defining);
            let (c, end) = self.p_node_end_index(p);
            let [h1, h2] = self.d_nodes[c].bonds;
            let mut active = !(self.bonds[h1].passive && self.bonds[h2].passive);
            if self.an_internal_equal_distance(c) {
                active = self.bonds[h2].passive != self.bonds[h1].passive;
            }
            let curve_length = self.d_nodes[c].kind == CURVE_LENGTH;
            let fixed_value = (self.constraint_solvability_state(c, 0) == 4 && active)
                || (curve_length && self.help_object_locked(c, end));
            let v = if fixed_value {
                self.p_node_parameter_value(p)
            } else {
                self.p_node_relaxed_parameter_value(p).1
            };
            let state = self.globals.apply_state;
            let es = self.equal_size_mut(g);
            es.set_value_in(state, v);
            es.size = v;
            let s = if es.scalar_size { es.value_in(state) } else { v };
            let direct = self.p_nodes.nodes[p].fixed != FixedState::FIXED;
            let mut changed = false;
            for x in self.equal_size(g).hes.clone() {
                let q = self.hes_p_node(x);
                if self.p_nodes.nodes[q].fixed == FixedState::FIXED {
                    continue;
                }
                let (cq, end_q) = self.p_node_end_index(q);
                if self.d_nodes[cq].kind != CURVE_LENGTH && direct {
                    self.help_object_set_value(cq, end_q, s);
                } else {
                    self.p_node_set_help_parameter(q, s);
                }
                self.lock_help_object(cq, end_q);
                changed = true;
            }
            if args.incremental && changed {
                self.mark_incremental(g);
            }
        }
        if self.s_status(g) == RESOLVED {
            self.set_g_status(g, COMPUTED);
        }
        true
    }

    /// `DCM2_equal_para::compute_size()` (slot 367, 0x4801b0) of the equal parameter `g`. The result is always `true`.
    /// O(h) in the hes nodes.
    ///
    /// With the internal status 1 or 3 the source hes node is the head of the hes list, else its tail. The scalar
    /// freedom and +552 get `DCM2_p_node::parameter_value` of the p node of that hes node. Then the dimension data
    /// (slot 40) of the d node of each hes node, from the head and until the source hes node, gets the value
    /// (`DCM2_dimension_data::set_value`). Thus with the head as the source each hes node gets it.
    ///
    /// # Panics
    ///
    /// For an empty hes list (the original reads a null hes node).
    pub(crate) fn equal_para_compute_size(&mut self, g: Id<GNode>) -> bool {
        let hes = self.equal_size(g).hes.clone();
        let source = if HEAD_STATUSES.contains(&self.s_status(g)) {
            0
        } else {
            hes.len()
                .checked_sub(1)
                .expect("compute_size (0x4801b0) of an equal parameter with no hes node")
        };
        let p = self.hes_p_node(hes[source]);
        let v = self.p_node_parameter_value(p);
        let state = self.globals.apply_state;
        let es = self.equal_size_mut(g);
        es.set_value_in(state, v);
        es.size = v;
        let count = if source == 0 { hes.len() } else { source };
        for &x in &hes[..count] {
            self.d_nodes[x].data.set_value(v);
        }
        true
    }

    /// `DCM2_equal_para::initialise_variable()` (slot 259, 0x4806e0) of the equal parameter `g` in a numeric solve.
    /// `in_subdiagram` tells if a d node has a v record in the subdiagram (slot 103, `DCM2_d_node::numeric_v`). O(h) in
    /// the hes nodes.
    ///
    /// An empty hes list gives no change. With the internal status 1 or 3, the source hes node is the first hes node
    /// from the head whose p node is fixed (+248 is 0). With no such node, it is the first of the active hes nodes
    /// (the count +16) whose d node has a v record, else the head. With other statuses, it is the tail. The scalar
    /// freedom and +552 get `DCM2_p_node::parameter_value` of the p node of the source hes node.
    pub(crate) fn equal_para_initialise_variable(&mut self, g: Id<GNode>, in_subdiagram: &dyn Fn(Id<DNode>) -> bool) {
        let es = self.equal_size(g);
        let Some(&tail) = es.hes.last() else {
            return;
        };
        let source = if HEAD_STATUSES.contains(&self.s_status(g)) {
            let fixed = es
                .hes
                .iter()
                .copied()
                .find(|&x| self.p_nodes.nodes[self.hes_p_node(x)].fixed == FixedState::FIXED);
            fixed.unwrap_or_else(|| {
                es.hes[..es.active]
                    .iter()
                    .copied()
                    .find(|&x| in_subdiagram(x))
                    .unwrap_or(es.hes[0])
            })
        } else {
            tail
        };
        let v = self.p_node_parameter_value(self.hes_p_node(source));
        let state = self.globals.apply_state;
        let es = self.equal_size_mut(g);
        es.set_value_in(state, v);
        es.size = v;
    }

    /// `DCM2_equal_para::canonical_modify_ng(ng, increments, k)` (slot 248, 0x481660) of the equal parameter `g`, with
    /// the increment `u` of the component 0 and the parameter scale (+48) of the numeric geometry: the scalar freedom
    /// and +552 get slot 377 (the size) plus u / scale. O(1).
    ///
    /// # Panics
    ///
    /// For the byte +560 of the equal size (task K.5).
    pub(crate) fn equal_para_canonical_modify(&mut self, g: Id<GNode>, u: f64, scale: f64) {
        let v = self.equal_scalar_size(g) + u / scale;
        let state = self.globals.apply_state;
        let es = self.equal_size_mut(g);
        es.set_value_in(state, v);
        es.size = v;
    }

    /// `true` if the help object of the end `end` of the data of `d` is locked (its +28 or +32 is 1). O(1).
    ///
    /// # Panics
    ///
    /// For an end with no help object (`DCM2_p_node::enquire_help_point`, 0x853070, gives null).
    fn help_object_locked(&self, d: Id<DNode>, end: usize) -> bool {
        let data = &self.d_nodes[d].data;
        if let Some(e) = &data.parameters[end] {
            return e.help.locked();
        }
        let Some(e) = &data.vectors[end] else {
            panic!("DCM2_p_node::enquire_help_point (0x853070) of a p node with no help object");
        };
        e.locked()
    }

    /// Slot 30 (`set_value`) of the help object of the end `end` of the data of `d` with the parameter `t`, in the
    /// apply state: [`crate::model::help_parameter::HelpParameter::set_value`]. Slot 30 of a help vector
    /// (`DCM2_help_vector::set_value(double)`, 0x619b40) is a `ret`. O(1).
    ///
    /// # Panics
    ///
    /// For an end with no help object.
    fn help_object_set_value(&mut self, d: Id<DNode>, end: usize, t: f64) {
        let state = self.globals.apply_state;
        let data = &mut self.d_nodes[d].data;
        if let Some(e) = data.parameters[end].as_mut() {
            e.help.set_value(state, t);
            return;
        }
        assert!(
            data.vectors[end].is_some(),
            "DCM2_p_node::enquire_help_point (0x853070) of a p node with no help object"
        );
    }

    /// The dword +32 of the help object of the end `end` of the data of `d` becomes 1. O(1).
    ///
    /// # Panics
    ///
    /// For an end with no help object.
    fn lock_help_object(&mut self, d: Id<DNode>, end: usize) {
        self.set_help_object_dword_32(d, end, 1);
    }

    /// The constructor of `DCM2_lc_equal_para_unlocker(subdiagram, globals)` (0x677710) for the g records `members`
    /// of a last chance subdiagram whose v records hold the d nodes `v_records`. The result is the stack of the p
    /// nodes that the destructor ([`Self::equal_para_relock_help_objects`]) locks again. O(m·h) in the members and the
    /// hes nodes.
    ///
    /// A flag goes onto the node of each v record. For each member, from the record 0, that is an equal parameter
    /// (slot 272, `equal_para`), each hes node of the list +528 from the head whose d node has the flag gives the p node
    /// q (`equal_para_pnode`). If q is not fixed (+248 is not 0) and its help object is locked (+28 or +32 is 1), +32
    /// of the help object becomes 0 and q goes onto the stack. Thus the numeric solve of the last chance can write the
    /// help parameters of the equal parameter (`DCM2_dim_end::set_help_parameter`, 0x3898a0, does not write a locked
    /// help object).
    pub(crate) fn equal_para_unlock_help_objects(
        &mut self,
        members: &[Id<GNode>],
        v_records: &std::collections::BTreeSet<Id<DNode>>,
    ) -> Vec<Id<PNode>> {
        let mut unlocked = Vec::new();
        for &g in members {
            if !self.is_equal_para(g) {
                continue;
            }
            for x in self.equal_size(g).hes.clone() {
                if !v_records.contains(&x) {
                    continue;
                }
                let q = self.hes_p_node(x);
                if self.p_nodes.nodes[q].fixed == FixedState::FIXED {
                    continue;
                }
                let (d, end) = self.p_node_end_index(q);
                if self.help_object_locked(d, end) {
                    self.set_help_object_dword_32(d, end, 0);
                    unlocked.push(q);
                }
            }
        }
        unlocked
    }

    /// The destructor of `DCM2_lc_equal_para_unlocker` (0x6763c0): +32 of the help object of each p node of the stack
    /// `unlocked` of [`Self::equal_para_unlock_help_objects`], from the top, becomes 1. O(n).
    pub(crate) fn equal_para_relock_help_objects(&mut self, unlocked: &[Id<PNode>]) {
        for &q in unlocked.iter().rev() {
            let (d, end) = self.p_node_end_index(q);
            self.set_help_object_dword_32(d, end, 1);
        }
    }

    /// `DCM2_equal_para::synch_help_points(false)` (0x484a10) of the equal parameter `g`, from
    /// `DCM2_subdiagram::compute_succeeded` (0x75e170). O(h) in the hes nodes.
    ///
    /// s is slot 377 of `g` (`DCM2_equal_scalar::size`, [`Self::equal_scalar_size`]). For each hes node of the list
    /// +528 from the head whose p node q (`equal_para_pnode`) is not fixed (+248 is not 0): if the curve of q has
    /// limits (slot 66, hi and lo) and s is outside them by more than the parametric accuracy a (slot 187: `lo − a >
    /// s` or `s > a + hi`), the help object does not change. Else a CURVE_LENGTH d node of q gets
    /// `DCM2_p_node::set_help_parameter(s)`, and each other d node gets slot 30 of the help object (`set_value`) with
    /// s. Then +32 of the help object becomes 1.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::equal_scalar_size`] and of the limits of the curve.
    pub(crate) fn equal_para_synch_help_points(&mut self, g: Id<GNode>) {
        let s = self.equal_scalar_size(g);
        for x in self.equal_size(g).hes.clone() {
            let q = self.hes_p_node(x);
            if self.p_nodes.nodes[q].fixed == FixedState::FIXED {
                continue;
            }
            let curve = self.parametric(q);
            let limits = self.help_parameter_limits(curve, "DCM2_equal_para::synch_help_points (0x484a10)");
            let outside = limits.limited && {
                let globals = self.bond_globals();
                let accuracy =
                    crate::construct::turning_bounds::parametric_accuracy(&self.bond_geometry(curve), &globals);
                limits.lo - accuracy > s || s > accuracy + limits.hi
            };
            let (d, end) = self.p_node_end_index(q);
            if !outside {
                if self.d_nodes[d].kind == CURVE_LENGTH {
                    self.p_node_set_help_parameter(q, s);
                } else {
                    self.help_object_set_value(d, end, s);
                }
            }
            self.set_help_object_dword_32(d, end, 1);
        }
    }

    /// The dword +32 of the help object of the end `end` of the data of `d` becomes `value`. O(1).
    ///
    /// # Panics
    ///
    /// For an end with no help object.
    fn set_help_object_dword_32(&mut self, d: Id<DNode>, end: usize, value: i32) {
        let data = &mut self.d_nodes[d].data;
        if let Some(e) = data.parameters[end].as_mut() {
            e.help.dword_32 = value;
            return;
        }
        let Some(e) = data.vectors[end].as_mut() else {
            panic!("DCM2_p_node::enquire_help_point (0x853070) of a p node with no help object");
        };
        e.dword_32 = value;
    }

    /// `DCM2_p_node::set_help_parameter(t)` (0x8530e0) of the p node `p`: `DCM2_dimension_data::set_help_parameter`
    /// of the end of the bond of `p` in the data of its d node, then `DCM2_dim_end::set_help_parameter(t, null)`
    /// (0x3898a0). An end whose help object is not locked gets slot 30 (`set_value`, a `ret` for a help vector), bit
    /// 0 of the mask +36, and the status +32 = 2. An end with no help object does not change. O(1).
    pub(crate) fn p_node_set_help_parameter(&mut self, p: Id<PNode>, t: f64) {
        let (d, end) = self.p_node_end_index(p);
        let state = self.globals.apply_state;
        let data = &mut self.d_nodes[d].data;
        if let Some(e) = data.parameters[end].as_mut() {
            if !e.help.locked() {
                e.help.set_value(state, t);
                e.mask |= 1;
                e.status = 2;
            }
            return;
        }
        if let Some(e) = data.vectors[end].as_mut()
            && !e.locked()
        {
            e.mask |= 1;
            e.status = 2;
        }
    }

    /// `DCM2_p_node::relaxed_parameter_value(&t)` (0x853940) of the p node `p`: the result of the relax and t. O(k) in
    /// the iterations of the relax.
    ///
    /// c is the d node of the bond of `p` (+112), and g the g node of `p`.
    ///
    /// 1. c with an external equal d node (slot 244) is a named stop.
    /// 2. A NORMAL c (slot 207, `normal_constraint`): if `support(2)` is not null and the offset base of the g node of
    ///    the first bond of c is the offset base of g, the source is that support. Else the same test with
    ///    `support(3)` and the second bond of c. With a source support, the curve is the g node of its first bond,
    ///    the other node is the g node of its second bond, and the end is the first end of its data.
    /// 3. With no source: the data of c, the end of the bond of `p`, the curve g, and the other node of the bond.
    /// 4. If the p node +128 (the dependence bond) is not null and its d node has the status 11: of the two g nodes of
    ///    that d node, the node with the identity class (+144, more than 0) of g is the curve, else the g node of its
    ///    first bond. The other g node is the other node.
    /// 5. An equal derivative handler of c: `DCM2_equal_derivative_handler::get_help_parameter` (0x470790,
    ///    [`Self::equal_derivative_handler_help_parameter`]).
    /// 6. Else `DCM2_dim_end::dm_relax_parameter(&t, curve, other, null)` (0x392270, [`dm_relax_parameter`]).
    ///
    /// # Panics
    ///
    /// For the external equal d node, for an equal derivative d node (slot 242, `DCM2_dm_relax_derivative_parameter`,
    /// 0x3922b0) and a CURVE_LENGTH (`DCM2_dm_relax_curve_length_parameter`, 0x392c70): task C.1gc. Also for the panics
    /// of the relax.
    pub(crate) fn p_node_relaxed_parameter_value(&self, p: Id<PNode>) -> (bool, f64) {
        let h = self.p_nodes.nodes[p].bond;
        let c = self.bonds[h].d_node;
        let g = self.parametric(p);
        assert!(
            !self.is_external_equal_d(c),
            "DCM2_p_node::relaxed_parameter_value (0x853940) of a d node with an external equal d node (slot 244) \
             comes with task C.1gc"
        );
        let (mut curve, mut other, source, end_bond) = match self.normal_relax_source(c, g) {
            Some(s) => {
                let sb = self.d_nodes[s].bonds[0];
                (self.bonds[sb].g_node, self.other_node(sb), s, sb)
            }
            None => (g, self.other_node(h), c, h),
        };
        if let Some(dependence) = self.p_nodes.nodes[p].dependence {
            let x = self.bonds[dependence].d_node;
            if self.d_status(x) == RESOLVED {
                let [g1, g2] = self.d_nodes[x].bonds.map(|b| self.bonds[b].g_node);
                let class = self.g_nodes[g2].identity_class;
                (curve, other) = if class > 0 && class == self.g_nodes[g].identity_class {
                    (g2, g1)
                } else {
                    (g1, g2)
                };
            }
        }
        if matches!(self.d_nodes[c].equal, Some(EqualLink::Derivative { .. })) {
            return self.equal_derivative_handler_help_parameter(c);
        }
        assert!(
            self.equal_derivative_class(c).is_none(),
            "DCM2_dm_relax_derivative_parameter (0x3922b0) of DCM2_p_node::relaxed_parameter_value (0x853940) comes \
             with task C.1gc"
        );
        assert!(
            self.d_nodes[c].kind != CURVE_LENGTH,
            "DCM2_dm_relax_curve_length_parameter (0x392c70) of DCM2_p_node::relaxed_parameter_value (0x853940) comes \
             with task C.1gc"
        );
        let data = &self.d_nodes[source].data;
        let first = self.d_nodes[source].bonds[0] == end_bond;
        let globals = self.bond_globals();
        dm_relax_parameter(
            data,
            first,
            &self.bond_geometry(curve),
            &self.bond_geometry(other),
            &globals,
        )
    }

    /// The support of the NORMAL `c` that `relaxed_parameter_value` (0x853940) reads for the g node `g`, or `None`
    /// if `c` is not a normal d node or no support fits (refer to step 2 of
    /// [`Self::p_node_relaxed_parameter_value`]). O(k) in the depth of the offset trees.
    fn normal_relax_source(&self, c: Id<DNode>, g: Id<GNode>) -> Option<Id<DNode>> {
        if !self.is_normal_d(c) {
            return None;
        }
        let base = self.offset_root(g);
        let supports = self.normal_supports(c);
        let [h1, h2]: [Id<Bond>; 2] = self.d_nodes[c].bonds;
        if let Some(s) = supports[2]
            && self.offset_root(self.bonds[h1].g_node) == base
        {
            return Some(s);
        }
        supports[3].filter(|_| self.offset_root(self.bonds[h2].g_node) == base)
    }

    /// `DCM2_equal_parameter_d_node::satisfied(a1, a2, a3)` (slot 107, 0x466d30) of the EQUAL_PARAMETER d node `d`:
    /// with no t nodes, `DCM2_p_node::equal_parameter_satisfied` ([`Self::p_node_equal_parameter_satisfied`]) of the
    /// two p nodes (+328 and +336). The arguments have no effect. O(k) in the iterations of the relaxes.
    ///
    /// # Panics
    ///
    /// With t nodes (`DCM2_t_node::value_equal_to`, task C.1gc), and for the panics of the called functions.
    pub(crate) fn equal_parameter_d_satisfied(&self, d: Id<DNode>) -> bool {
        let e = self.p_nodes.equal_parameters[&d];
        assert!(
            !self.use_t_nodes(self.partition_of_d(d)),
            "DCM2_t_node::value_equal_to of DCM2_equal_parameter_d_node::satisfied (0x466d30) comes with task C.1gc"
        );
        self.p_node_equal_parameter_satisfied(e.p_nodes[0], e.p_nodes[1])
    }

    /// `DCM2_p_node::equal_parameter_satisfied(b)` (0x854550) of the p nodes `a` and `b`. O(k) in the iterations of
    /// the relaxes.
    ///
    /// With a discontinuity side (`discon_side`) of `a` or `b` that is not 2, the result is slot 85 of the geometry of
    /// `a` (`parameter_values_equal`) of the two parameter values. Else:
    ///
    /// 1. t1 is the parameter value of `a` (`snapped_parameter` gives it with no change for the curves of the port).
    ///    If the curvature at t1 (`DCM2_geometry::curvature` with the side 2) is not zero (`DCM2_g_misc::
    ///    zero_curvature`), t1 becomes the output of `relaxed_parameter_value` of `a`, and a failed relax marks the
    ///    result `true`.
    /// 2. t2 of `b` in the same way. A zero curvature, or a relax that succeeds, then gives slot 85 of the geometry of
    ///    `a` of t1 and t2, unless step 1 failed. Each other path gives `true`.
    ///
    /// # Panics
    ///
    /// For a parametric curve of the application (its discontinuity map, task C.1gc), and for the panics of the called
    /// functions.
    pub(crate) fn p_node_equal_parameter_satisfied(&self, a: Id<PNode>, b: Id<PNode>) -> bool {
        let g = self.parametric(a);
        let (side_a, side_b) = (self.p_node_discon_side(a), self.p_node_discon_side(b));
        if side_b != 2 || side_a != 2 {
            return self.parameter_values_equal(g, self.p_node_parameter_value(a), self.p_node_parameter_value(b));
        }
        let globals = self.bond_globals();
        let snapped_curvature = |q: Id<PNode>| -> (f64, bool) {
            let c = self.parametric(q);
            assert!(
                self.geometry(c).kind != crate::model::kinds::GeometryKind::PARAMETRIC,
                "snapped_parameter of a parametric curve in DCM2_p_node::equal_parameter_satisfied (0x854550) comes \
                 with task C.1gc"
            );
            let t = self.p_node_parameter_value(q);
            let k = crate::measure::curvature::curvature(&self.bond_geometry(c), t, 2, &globals);
            (t, self.zero_curvature_value(k))
        };
        let (mut t1, zero1) = snapped_curvature(a);
        let mut failed = false;
        if !zero1 {
            let (ok, t) = self.p_node_relaxed_parameter_value(a);
            failed = !ok;
            t1 = t;
        }
        let (mut t2, zero2) = snapped_curvature(b);
        let second = zero2 || {
            let (ok, t) = self.p_node_relaxed_parameter_value(b);
            t2 = t;
            ok
        };
        if second && !failed {
            return self.parameter_values_equal(g, t1, t2);
        }
        true
    }

    /// `DCM2_g_misc::zero_curvature(k, mg, g2)` (0x5d5ad0): `(L + L) / (q·q) > |k|` with q = Lg / (5.0·E), L and E
    /// the linear and the relative resolutions of the manager globals (+88, +104), and Lg the linear accuracy of the
    /// g2 globals (+88). O(1).
    fn zero_curvature_value(&self, k: f64) -> bool {
        let r = &self.globals.resolutions;
        let q = self.globals.linear_accuracy / (5.0 * r.relative);
        (r.linear + r.linear) / (q * q) > k.abs()
    }
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeSet;

    use dcm_types::AppPtr;
    use dcm_types::enums::{DType, SolvingMode};

    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    /// An ellipse 1 with the points 2 and 3 on it (the coincidents 10 and 11), the p nodes 20 and 21 of the two
    /// coincidents, and the EQUAL_PARAMETER 13 of the two p nodes, after one evaluate. The result has the equal
    /// parameter g node of the prune.
    fn system() -> (System<TestApp>, Id<GNode>) {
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
        let p20 = s.parameter_node(AppPtr::from_addr(20), g[0], d10);
        let p21 = s.parameter_node(AppPtr::from_addr(21), g[0], d11);
        s.add_dp(AppPtr::from_addr(13), p20, p21).expect("an equal parameter");
        s.evaluate(SolvingMode::StandardSolve);
        let _ = s.app.take_log();
        let para = s
            .g_nodes
            .iter()
            .map(|(g, _)| g)
            .find(|&g| s.is_equal_para(g))
            .expect("the prune makes an equal parameter g node");
        (s, para)
    }

    /// The dwords +32 of the help objects of the hes nodes of `g`, from the head of the list.
    fn locks(s: &System<TestApp>, g: Id<GNode>) -> Vec<i32> {
        s.equal_size(g)
            .hes
            .iter()
            .map(|&x| {
                let (d, end) = s.p_node_end_index(s.hes_p_node(x));
                s.d_nodes[d].data.parameters[end]
                    .expect("a help parameter")
                    .help
                    .dword_32
            })
            .collect()
    }

    #[test]
    fn the_unlocker_opens_only_the_locked_help_objects_of_the_v_records_and_its_end_locks_them_again() {
        let (mut s, g) = system();
        let hes = s.equal_size(g).hes.clone();
        assert_eq!(hes.len(), 2);
        for &x in &hes {
            let (d, end) = s.p_node_end_index(s.hes_p_node(x));
            s.lock_help_object(d, end);
        }
        // Only the first hes node is a v record.
        let v_records: BTreeSet<Id<DNode>> = std::iter::once(hes[0]).collect();
        let unlocked = s.equal_para_unlock_help_objects(&[g], &v_records);
        assert_eq!(unlocked, vec![s.hes_p_node(hes[0])]);
        assert_eq!(locks(&s, g), vec![0, 1]);
        // A member that is not an equal parameter gives nothing.
        let other = s.bonds[s.d_nodes[hes[0]].bonds[0]].g_node;
        assert!(s.equal_para_unlock_help_objects(&[other], &v_records).is_empty());
        s.equal_para_relock_help_objects(&unlocked);
        assert_eq!(locks(&s, g), vec![1, 1]);
    }

    #[test]
    fn the_synch_writes_the_size_into_each_help_parameter_and_locks_it() {
        let (mut s, g) = system();
        let hes = s.equal_size(g).hes.clone();
        for &x in &hes {
            let (d, end) = s.p_node_end_index(s.hes_p_node(x));
            s.set_help_object_dword_32(d, end, 0);
        }
        // The state 4 of a compute: the state 0 reads only the base of a help parameter.
        s.globals.apply_state = crate::model::view::ApplyState(4);
        s.equal_size_mut(g).size = 0.75;
        s.equal_para_synch_help_points(g);
        for &x in &hes {
            let q = s.hes_p_node(x);
            assert_eq!(
                (s.p_node_parameter_value(q), s.p_nodes.nodes[q].fixed),
                (0.75, FixedState::FREE)
            );
        }
        assert_eq!(locks(&s, g), vec![1, 1]);
    }
}
