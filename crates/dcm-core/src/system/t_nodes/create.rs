//! The constructors of the t nodes and of the t d nodes (task C.1ml): the type-27 g nodes in the arena of the system,
//! at the head of the unknown list of their partition.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::{AppEqualT, TDKind, TDNodeClass, TNodeData, TNodeKind};
use crate::model::arena::Id;
use crate::model::dimension::DimensionData;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_list};
use crate::model::view::ApplyState;
use crate::system::nodes::{DNode, GNode, Geometry};
use crate::system::{Partition, System};

impl<F: Application> System<F> {
    /// The g node constructor (0x5e4ee0) of a t node with the type 27 (`T_NODE`) and no application geometry, in the
    /// partition `p`. O(1).
    ///
    /// `make_geometry_data` (0x5e4750) makes a `DCM2_scalar_freedom` (0x59a3b0) with the start value 0 and the
    /// transforms 0. The s node constructor puts the node at the head of the unknown list (+56), and the node takes the
    /// next handle. The node has 1 freedom and the fixed state 2 (free). The constructors of the subclasses write 0
    /// into +32 of the geometry: the geometry is internal.
    pub(super) fn new_t_g_node(&mut self, p: Id<Partition>, data: TNodeData) -> Id<GNode> {
        let mut geometry = Geometry::new(GeometryKind::T_NODE, AppPtr::NULL, false);
        geometry.internal = true;
        let bonds = self.bond_lists.insert(NodeList::new());
        let g = self.insert_g_node(geometry, bonds);
        let unknown = self.partitions[p].unknown;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(unknown), None);
        self.g_nodes[g].t_node = Some(Box::new(data));
        g
    }

    /// `DCM2_llt_node(globals, global data, curve, unknown_list)` (0xb01160): a long-lived t node on the curve `curve`
    /// in the partition `p`. O(1).
    ///
    /// The g node constructor ([`Self::new_t_g_node`]) with the fields of the t node (+544 thru +608: 0, and +568:
    /// −1.0) and the byte +616 = 1. Then `verify_llt_on_g_list` (0xafd980) makes the llt list of the curve (+400) for
    /// the first llt node, and a `DCM2_node` (vtable 0xe28810) with the llt node at its +56 goes to the head of that
    /// list (+624 of the llt node). The manager hook `new_g_node` (slot 29 of the manager) is the base function in the
    /// port, which does nothing.
    pub(crate) fn new_llt_node(&mut self, p: Id<Partition>, curve: Id<GNode>) -> Id<GNode> {
        let mut data = TNodeData::new(TNodeKind::LongLived);
        data.curve = Some(curve);
        let g = self.new_t_g_node(p, data);
        self.g_nodes[curve].llt_nodes.insert(0, g);
        g
    }

    /// The constructor of a `DCM2_t_d_node` (0xaf2550 with the curve `curve`, 0xaf2720 with no curve) of the class
    /// `class` on the g nodes `ends`, with the dimension data `data` and its type, at the head of the dimension list
    /// (+104) of the partition `p`. O(1).
    ///
    /// The d node constructor (0x405980) makes the two bonds. Its `make_dimension_data` asks no callback for an end
    /// that is a t node, and the constructor of the subclass replaces the data (`set_dimension_data`). A curve goes to
    /// +312 with its `DCM2_hx_node` (+304), which adds the d node to the application d nodes of the curve. Then each
    /// end that is a t node whose value does not come from its own bond (slot 375, [`TNodeData::value_from_h`]) gets
    /// the bond of the d node on it (+600).
    fn new_t_d_node(
        &mut self,
        p: Id<Partition>,
        ad: AppPtr,
        ends: [Id<GNode>; 2],
        data: DimensionData,
        curve: Option<Id<GNode>>,
        class: TDKind,
    ) -> Id<DNode> {
        let list = self.partitions[p].dimensions;
        let kind = data.kind;
        let d = self.insert_d_node(list, ad, ends[0], ends[1], kind, data);
        self.d_nodes[d].t_d = Some(TDNodeClass {
            kind: class,
            tcl_star: None,
        });
        if let Some(curve) = curve {
            self.new_hx_node(d, curve, 0);
        }
        for h in self.d_nodes[d].bonds {
            let g = self.bonds[h].g_node;
            if let Some(t) = self.g_nodes[g].t_node.as_deref_mut()
                && !t.value_from_h()
            {
                t.t_d_bond = Some(h);
            }
        }
        d
    }

    /// The geometry node of an end of a t d node (decompiled lines 26 thru 36 of 0xaf2720): a node with a type bit of
    /// 0xA703800 is a t node, and slot 377 of its t node gives the curve. O(1).
    ///
    /// # Panics
    ///
    /// For a t node with a bond: slot 377 of a `DCM2_t_node` (0xafdb80) has no port.
    pub(crate) fn t_end_geometry_node(&self, g: Id<GNode>) -> Id<GNode> {
        if !self.geometry(g).is_not_geometry() {
            return g;
        }
        match self.g_nodes[g].t_node.as_deref() {
            Some(t) if t.kind == TNodeKind::LongLived => t.curve.expect("an llt node has its curve"),
            _ => super::t_node_stop(
                "slot 377 of a DCM2_t_node in the constructor of DCM2_t_d_node",
                0xaf_2720,
            ),
        }
    }

    /// `DCM2_make_t_curve_length_d_node(system, g, ad)` (0xaf2340): the CURVE_LENGTH of the curve `g` in the partition
    /// `p` with t nodes, which `add_d` with one geometry (0x631200) makes in the place of a `DCM2_curve_length_d_node`.
    /// O(1).
    ///
    /// 1. Two llt nodes on `g` ([`Self::new_llt_node`]), each at the head of the unknown list.
    /// 2. The constructor of `DCM2_t_d_node(ad, llt1, llt2, g, 25, dimension_list, null)` (0xaf2550,
    ///    [`Self::new_t_d_node`]) with a `DCM2_single_geometry_dimension_data(globals, ad, null, 25, G)` (0x383ff0) on
    ///    the geometry of `g` ([`Self::single_geometry_data`]).
    /// 3. The vtable 0xe22dc0 of `DCM2_t_curve_length_d_node`, and +328 (the tcl star) = null.
    /// 4. `DCM2_t_d_node::just_constructed` (0xaf2ac0, [`Self::t_d_just_constructed`]).
    ///
    /// The caller `add_d` does not activate the d node (slot 52): `DCM2_t_curve_length_d_node::activate` (0xaf1fd0)
    /// makes the tcl star later.
    pub(crate) fn make_t_curve_length_d_node(&mut self, p: Id<Partition>, g: Id<GNode>, ad: AppPtr) -> Id<DNode> {
        let first = self.new_llt_node(p, g);
        let second = self.new_llt_node(p, g);
        let kind = ConstraintKind::CURVE_LENGTH;
        let data = self.single_geometry_data(kind, g);
        let d = self.new_t_d_node(p, ad, [first, second], data, Some(g), TDKind::CurveLength);
        self.t_d_just_constructed(d);
        d
    }

    /// `DCM2_make_t_equal_derivative_d_node(ad, g, kind, system)` (0xaf4fc0): the equal derivative of the type `kind`
    /// (19 thru 22, or 36) on the one curve `g` in the partition `p` with t nodes. O(1) plus the callbacks of the
    /// refresh.
    ///
    /// The steps of [`Self::make_t_curve_length_d_node`] with the type `kind` and the vtable 0xe263c0, then slot 50
    /// (`update_cache(true)`, 0x4080d0, [`Self::update_d_cache`]). The caller `add_d` with one geometry calls slot 50
    /// again.
    pub(crate) fn make_t_equal_derivative_d_node_on_one(
        &mut self,
        p: Id<Partition>,
        ad: AppPtr,
        g: Id<GNode>,
        kind: ConstraintKind,
    ) -> Id<DNode> {
        let first = self.new_llt_node(p, g);
        let second = self.new_llt_node(p, g);
        let data = self.single_geometry_data(kind, g);
        let d = self.new_t_d_node(p, ad, [first, second], data, Some(g), TDKind::EqualDerivative);
        self.t_d_just_constructed(d);
        self.update_d_cache(d, true);
        d
    }

    /// `DCM2_make_t_equal_derivative_d_node(ad, g1, g2, kind, system)` (0xaf5140): the equal derivative of the type
    /// `kind` between `g1` and `g2` in the partition `p` with t nodes. O(1) plus the callbacks.
    ///
    /// 1. Each of `g1` and `g2` that is an alias parametric node (`an_alias_parametric`, 0x591380) gets an llt node
    ///    ([`Self::new_llt_node`]), `g1` first, and the bond of that end goes to the llt node.
    /// 2. The constructor `DCM2_t_d_node(ad, e1, e2, kind, dimension_list, null)` (0xaf2720): no curve (+312 is
    ///    null), and the dimension data of `new_dd_from_hps(ad, null, kind, G1, G2, 0)` (0x405580,
    ///    [`Self::help_point_data`]) on the geometries of `g1` and `g2` (slot 377 of an llt end,
    ///    [`Self::t_end_geometry_node`]).
    /// 3. The vtable 0xe263c0, +328 = 1, and +336 = null. Then `DCM2_t_d_node::just_constructed` (0xaf2ac0) and slot 50
    ///    (`update_cache(true)`).
    pub(crate) fn make_t_equal_derivative_d_node(
        &mut self,
        p: Id<Partition>,
        ad: AppPtr,
        g1: Id<GNode>,
        g2: Id<GNode>,
        kind: ConstraintKind,
    ) -> Id<DNode> {
        let mut ends = [g1, g2];
        for end in &mut ends {
            if self.an_alias_parametric(*end) {
                *end = self.new_llt_node(p, *end);
            }
        }
        let [c1, c2] = ends.map(|g| self.t_end_geometry_node(g));
        let data = self.help_point_data(ad, kind, c1, c2);
        let d = self.new_t_d_node(p, ad, ends, data, None, TDKind::EqualDerivative);
        self.t_d_just_constructed(d);
        self.update_d_cache(d, true);
        d
    }

    /// `DCM2_t_node::make_external(ad)` (0xafec70) of the t node `t`: the geometry gets the application pointer `ad`
    /// (+40) and becomes external (+32 = 1), then slot 370 (`set_long_lived_internal(false)`). O(1).
    fn make_t_external(&mut self, t: Id<GNode>, ad: AppPtr) {
        let geometry = self.geometry_mut(t);
        geometry.app = ad;
        geometry.internal = false;
        if let Some(data) = self.g_nodes[t].t_node.as_deref_mut() {
            data.long_lived_internal = false;
        }
    }

    /// `DCM2_idim_sys_manager::t_parameter_node(ad, d, end, false)` (0xaf8030), which `dimension_system::parameter_node`
    /// (0x3a5db0) of `DCM_parameter_node_at_end` calls with the manager globals byte +16. O(1).
    ///
    /// `DCM2_idimension_system::t_parameter_node` (0xaf7e00): the bond of the end (+120 for the end 0, else its pair)
    /// and slot 279 (`t_node`) of its g node, which `make_external(ad)` makes external: the geometry gets the pointer
    /// `ad` (+40) and +32 = 1, and an llt node gets the byte +616 = 0. The manager then calls its hook `new_g_node` (slot
    /// 29) for a node with no x2d freedom (+480): the base function in the port, which does nothing.
    ///
    /// # Panics
    ///
    /// For an end that is not a t node: the original calls `make_external` on a null pointer.
    pub fn t_parameter_node_at_end(&mut self, ad: AppPtr, d: Id<DNode>, end: i32) -> Option<Id<GNode>> {
        let h = self.d_nodes[d].bonds[usize::from(end != 0)];
        let t = self.bonds[h].g_node;
        assert!(
            self.g_nodes[t].t_node.is_some(),
            "DCM2_idimension_system::t_parameter_node (0xaf7e00) of an end that is not a t node: the original calls \
             make_external on a null pointer"
        );
        self.make_t_external(t, ad);
        Some(t)
    }

    /// `DCM2_idim_sys_manager::t_parameter_node(ad, g, d, false)` (0xaf7f50), which `dimension_system::parameter_node`
    /// (0x3a5ba0) of `DCM_parameter_node` calls with the manager globals byte +16. O(1).
    ///
    /// `DCM2_idimension_system::t_parameter_node` (0xaf7cd0) of a t d node (slot 233): the t node of the first end
    /// (`tact`) if its curve (slot 377) is `g`, else the t node of the second end (`toth`) if its curve is `g`, made
    /// external (`make_external`, 0xafec70). Else the result is `None`.
    ///
    /// For a d node that is not a t d node: `DCM2_g_node::make_t_node(d, &t, false)` (0xafd7c0, `g_make_t_node`), the
    /// t node of the bond of `d` on `g`. With the result `true`, the geometry of the t node gets `ad` (+40) and +32 = 1. Slot
    /// 135 of the d node (`dormant`) is false in the port, which has no dormant list. The manager hook `new_g_node`
    /// does nothing.
    pub fn t_parameter_node(&mut self, ad: AppPtr, g: Id<GNode>, d: Id<DNode>) -> Option<Id<GNode>> {
        if self.d_nodes[d].t_d.is_none() {
            let (t, made) = self.g_make_t_node(g, d);
            if made && let Some(t) = t {
                let geometry = self.geometry_mut(t);
                geometry.internal = false;
                geometry.app = ad;
            }
            return t;
        }
        let ends = self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node);
        let t = ends
            .into_iter()
            .find(|&e| self.g_nodes[e].t_node.is_some() && self.t_parametric(e) == Some(g))?;
        self.make_t_external(t, ad);
        Some(t)
    }

    /// `DCM2_g_node::make_t_node(d, &t, false)` (0xafd7c0) of the g node `g`: the t node of the bond of `d` on `g`.
    /// The result is the t node (the output `t`) and the result flag of the original. O(1).
    ///
    /// 1. Two bonds on one g node with slot 129 (`system(false)`) false give `(None, false)`.
    /// 2. The bond: +120 if `g` is the g node of the first bond (+256), its pair if `g` is the g node of the second
    ///    bond (+264). A bond with a t node (+80) gives that t node and `true`.
    /// 3. `DCM2_combination_ok_for_p_node(g, d)` (0x856090) false gives `(None, false)`.
    /// 4. A new `DCM2_t_node(globals, global data, h, unknown_list, false)` (0xafea90) in the partition of the g node
    ///    of the bond, with no initialise, goes to +80 of the bond. The result is `true`.
    ///
    /// # Panics
    ///
    /// For a `g` that is not a g node of a bond of `d`: `DCM_check_list_for_p_node` and the walk of the children
    /// (`find_suitable_h_on_family`) have no port.
    pub(crate) fn g_make_t_node(&mut self, g: Id<GNode>, d: Id<DNode>) -> (Option<Id<GNode>>, bool) {
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        if g1 == g2 && !self.d_system(d) {
            return (None, false);
        }
        let h = if g == g1 {
            h1
        } else if g == g2 {
            h2
        } else {
            super::t_node_stop("DCM_check_list_for_p_node of DCM2_g_node::make_t_node", 0xaf_d7c0)
        };
        if let Some(t) = self.bonds[h].t_node {
            return (Some(t), true);
        }
        if !self.combination_ok_for_p_node(g, d) {
            return (None, false);
        }
        let p = self.partition_of(self.bonds[h].g_node);
        let mut data = TNodeData::new(TNodeKind::Bond);
        data.bond = Some(h);
        let t = self.new_t_g_node(p, data);
        self.bonds[h].t_node = Some(t);
        (Some(t), true)
    }

    /// `DCM2_t_node::on_same_parametric(other)` (0xb00700) of the t nodes `a` and `b`. O(k) in the depth of the two
    /// offset trees.
    ///
    /// The curve of each node (slot 377, [`Self::t_parametric`]) gives its root curve (slot 127, the base
    /// `DCM2_g_node::root_curve` with `DCM2_g_node_data::root_curve`, 0x5df4d0: the root of the offset tree,
    /// [`Self::offset_root`]). If the root of `a` has a type class (`DCM2_g_node::type_class`, 0xb39120), the result is
    /// `true` for the same class at the root of `b`. Else the result is `true` for the same root.
    pub(crate) fn t_on_same_parametric(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let root = |t: Id<GNode>| self.offset_root(self.t_parametric(t).expect("a t node has its curve"));
        let (x, y) = (root(a), root(b));
        match self.own_type_class(x) {
            Some(class) => self.own_type_class(y) == Some(class),
            None => x == y,
        }
    }

    /// `DCM2_idim_sys_manager::add_d(ad, t1, t2)` (0xaf80f0), which `dimension_system::add_d` (0x39fc50) of
    /// `DCM_add_dp` calls with the manager globals byte +16: the EQUAL_T (72) between the two t parameter nodes `t1`
    /// and `t2`. O(n) in the nodes of the two partitions (the merge and the reset).
    ///
    /// A null node gives null, with no other step. The manager does not ask slot 7 (`allowed_to_add_v`), as the form
    /// with p nodes does. The partitions of `t1` and `t2` merge (in this sequence), then
    /// `DCM2_idimension_system::add_d` (0xaf7760, `add_application_equal_t`), `reset_checkers`, and the
    /// manager hook `new_v_node` (slot 31), the base function in the port, which does nothing.
    pub fn add_dt(&mut self, ad: AppPtr, t1: Option<Id<GNode>>, t2: Option<Id<GNode>>) -> Option<Id<DNode>> {
        let (Some(t1), Some(t2)) = (t1, t2) else {
            return None;
        };
        let (a, b) = (self.partition_of(t1), self.partition_of(t2));
        let partition = self.merge(a, b);
        let d = self.add_application_equal_t(partition, ad, t1, t2);
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        d
    }

    /// `DCM2_idimension_system::add_d(ad, t1, t2)` (0xaf7760) in the partition `p`. O(n) in the nodes of `p` (the
    /// reset).
    ///
    /// 1. Two t nodes on different curves ([`Self::t_on_same_parametric`]) give null.
    /// 2. `reset(0, 0, 1, 0)`.
    /// 3. The d node constructor (0x405980) of the type 72 between `t1` and `t2` at the head of the dimension list
    ///    (+104), with a `DCM2_dimension(EQUAL_T, 0.0, DCM_DIMENSION_NON_RIGID)`. `make_dimension_data` (0x405700)
    ///    takes the geometry of a t node as null (the mask 0xA703800), two t nodes share no offset tree, and
    ///    `new_dd_from_hps` (0x405580) of the type 72 makes a dimension data with no help point and no callback.
    /// 4. The vtable 0xe26e48 of `DCM2_application_equal_t_node`, and the word +312 = 0 ([`AppEqualT`]).
    /// 5. `DCM2_d_node::just_constructed` (0x412f50). The original calls no `activate` here.
    pub(crate) fn add_application_equal_t(
        &mut self,
        p: Id<Partition>,
        ad: AppPtr,
        t1: Id<GNode>,
        t2: Id<GNode>,
    ) -> Option<Id<DNode>> {
        if !self.t_on_same_parametric(t1, t2) {
            return None;
        }
        self.reset(p, true);
        let kind = ConstraintKind::EQUAL_T;
        debug_assert!(!self.shares_offset_tree(t1, t2), "a t node is not an offset node");
        let data = DimensionData::new(kind, true, 0.0, 0, None, None);
        let list = self.partitions[p].dimensions;
        let d = self.insert_d_node(list, ad, t1, t2, kind, data);
        self.d_nodes[d].app_equal_t = Some(AppEqualT::default());
        self.just_constructed(d);
        Some(d)
    }

    /// `DCM2_t_d_node::just_constructed()` (slot 39, 0xaf2ac0) of the t d node `d`: the base
    /// `DCM2_d_node::just_constructed` (0x412f50, [`Self::just_constructed`]), then
    /// `DCM2_t_node::initialise_value_from_td` (0xaff200, [`Self::initialise_value_from_td`]) of the t node of each
    /// end whose value does not come from its own bond (slot 375), end 0 first. O(1).
    pub(crate) fn t_d_just_constructed(&mut self, d: Id<DNode>) {
        self.just_constructed(d);
        for h in self.d_nodes[d].bonds {
            let g = self.bonds[h].g_node;
            if self.g_nodes[g].t_node.as_deref().is_some_and(|t| !t.value_from_h()) {
                self.initialise_value_from_td(g);
            }
        }
    }

    /// `DCM2_t_node::initialise_value_from_td()` (0xaff200) of the t node `t`: in the apply state 0 (a
    /// `DCM2_apply_transforms` with the status 0), the start value of the geometry becomes slot 368
    /// (`parameter_value`, [`Self::t_parameter_value`]), and the byte +544 becomes 1. O(1).
    pub(crate) fn initialise_value_from_td(&mut self, t: Id<GNode>) {
        let value = self.t_parameter_value(t, ApplyState(0));
        let data = self.g_nodes[t].t_node.as_deref_mut().expect("a t node has its data");
        data.start = value;
        data.value_set = true;
    }

    /// `DCM2_t_node::parameter_value()` (slot 368, 0xafe9e0) of the t node `t` in the apply state `state`. O(1).
    ///
    /// A t node whose value comes from its own bond (slot 375) reads the dim end of that bond
    /// (`DCM2_h_node::dim_end`, 0x61dc70: +32 of the dimension data for the first bond of the d node, else +40). Else,
    /// with no bond of a t d node (+600), the value of the geometry (`DCM2_scalar_freedom::value(true)`, 0x59a650).
    /// Else the dim end of that bond in the dimension data of its d node (slot 237 of the d node gives the t d node, and
    /// the end is +32 for the first bond, else +40). The result is `parameter(true)` (slot 4) of the help object of the
    /// dim end, or the value of the geometry for an end with no help object.
    ///
    /// An ic t node has its own slot 368 (`DCM2_ic_t_node::parameter_value`, 0xafe550): the parameter of its
    /// condition ([`Self::ic_t_value`]), in each apply state.
    ///
    /// # Panics
    ///
    /// For a dim end with a help vector and no help parameter: slot 4 of a help vector has no port (task C.1ml).
    pub(crate) fn t_parameter_value(&self, t: Id<GNode>, state: ApplyState) -> f64 {
        if let Some(value) = self.ic_t_value(t) {
            return value;
        }
        let data = self.g_nodes[t].t_node.as_deref().expect("a t node has its data");
        let own = crate::model::scalar_freedom::value(data.start, &data.transforms, state);
        let bond = if data.value_from_h() { data.bond } else { data.t_d_bond };
        let Some(h) = bond else {
            return own;
        };
        let d = self.bonds[h].d_node;
        let end = usize::from(self.d_nodes[d].bonds[0] != h);
        let dimension = &self.d_nodes[d].data;
        assert!(
            dimension.parameters[end].is_some() || dimension.vectors[end].is_none(),
            "slot 4 of the help vector of the dim end of a t node in DCM2_t_node::parameter_value (0xafe9e0) comes \
             with task {}",
            super::TASK
        );
        dimension.parameters[end].map_or(own, |end| end.help.parameter(state, true))
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::kinds::{ConstraintKind, GeometryKind};
    use crate::model::list::nodes_of;
    use crate::system::System;
    use crate::system::t_nodes::TDKind;
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the ellipse 1 and the CURVE_LENGTH 10, with the t nodes of the backdoor.
    fn ellipse_with_t_nodes() -> (System<TestApp>, crate::model::arena::Id<crate::system::nodes::GNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 3.0, 2.0));
        s.app.dimensions.insert(10, (DType::CurveLength, 4.0));
        let g = s.add_g(AppPtr::from_addr(1)).expect("an ellipse");
        s.globals.backdoor.create_t_nodes = true;
        (s, g)
    }

    /// The system of [`ellipse_with_t_nodes`] with the points 2 and 3, the coincidents 11 and 12 of the points on the
    /// ellipse (the help parameters 0.2 and 1.1), and the t parameter nodes 21 and 22 of the two coincidents.
    fn two_t_parameter_nodes() -> (
        System<TestApp>,
        crate::model::arena::Id<crate::system::nodes::GNode>,
        [crate::model::arena::Id<crate::system::nodes::GNode>; 2],
    ) {
        let (mut s, g) = ellipse_with_t_nodes();
        s.app.shapes.insert(2, Shape::Point([2.9, 0.6]));
        s.app.shapes.insert(3, Shape::Point([1.4, 1.8]));
        for (d, value) in [(11, 0.2), (12, 1.1)] {
            s.app.dimensions.insert(d, (DType::Coincident, 0.0));
            s.app.help_parameters.borrow_mut().insert((d, 1), value);
        }
        let points = [2, 3].map(|id| s.add_g(AppPtr::from_addr(id)).expect("a point"));
        let t = [(11, points[0], 21), (12, points[1], 22)].map(|(ad, point, pn)| {
            let d = s.add_d(AppPtr::from_addr(ad), point, g).expect("a coincident");
            s.t_parameter_node(AppPtr::from_addr(pn), g, d).expect("a t node")
        });
        (s, g, t)
    }

    #[test]
    fn the_add_dp_of_two_t_nodes_is_an_application_equal_t_node() {
        let (mut s, _, [t1, t2]) = two_t_parameter_nodes();
        assert_eq!(s.add_dt(AppPtr::from_addr(30), None, Some(t2)), None);
        let d = s.add_dt(AppPtr::from_addr(30), Some(t1), Some(t2)).expect("an EQUAL_T");
        let node = &s.d_nodes[d];
        assert_eq!(node.kind, ConstraintKind::EQUAL_T);
        assert_eq!(node.app_equal_t, Some(super::AppEqualT::default()));
        assert_eq!(node.bonds.map(|h| s.bonds[h].g_node), [t1, t2]);
        assert_eq!(node.data.parameters, [None, None], "no help point on a t node");
        assert!(s.t_on_same_parametric(t1, t2));
    }

    #[test]
    fn the_t_star_of_a_t_node_with_a_bond_joins_the_curve_the_point_and_the_t_node() {
        let (mut s, g, [t1, _]) = two_t_parameter_nodes();
        let h = s.g_nodes[t1].t_node.as_deref().and_then(|t| t.bond).expect("a bond");
        let value = s.t_parameter_value(t1, crate::model::view::ApplyState(0));
        let help = s.d_nodes[s.bonds[h].d_node].data.parameters[1]
            .expect("a help parameter")
            .help;
        assert_eq!(
            value.to_bits(),
            help.parameter(crate::model::view::ApplyState(0), true).to_bits(),
            "the value of a t node with a bond is the help parameter of its dim end"
        );
        s.construct_t_star(t1, h);
        let star = s.g_nodes[t1].t_node.as_deref().and_then(|t| t.star).expect("a t star");
        let data = s.g_nodes[star].star.as_ref().expect("the star data");
        assert_eq!(data.kind, crate::system::star::StarKind::T);
        assert_eq!(data.origin, s.bonds[h].d_node);
        let point = s.bonds[s.bonds[h].pair.expect("a pair")].g_node;
        let ends = data
            .d_nodes
            .map(|x| x.expect("three star d nodes"))
            .map(|x| (s.d_nodes[x].kind, s.bonds[s.d_nodes[x].bonds[0]].g_node));
        assert_eq!(
            ends,
            [g, point, t1].map(|e| (ConstraintKind::T_VALUE, e)),
            "the star d nodes are on the curve, the other g node of the bond, and the t node"
        );
    }

    /// `prune_with_t_nodes` (0x407d90) of the COINCIDENT of a t node: `prune_t_star` (0xaff130) erases the t star with
    /// its three star d nodes (the erase of `DCM2_g_node`, 0x5fb5b0, from the head of the bond list of the star), and
    /// then the COINCIDENT gets the status 14.
    #[test]
    fn the_prune_of_a_bond_with_a_t_node_erases_its_t_star() {
        let (mut s, g, [t1, _]) = two_t_parameter_nodes();
        let h = s.g_nodes[t1].t_node.as_deref().and_then(|t| t.bond).expect("a bond");
        s.construct_t_star(t1, h);
        let star = s.g_nodes[t1].t_node.as_deref().and_then(|t| t.star).expect("a t star");
        let stars = s.star_d_nodes(star);
        let point = s.bonds[s.bonds[h].pair.expect("a pair")].g_node;
        let counts = |s: &System<TestApp>| [g, point, t1].map(|x| s.g_nodes[x].bond_counts.0);
        let before = counts(&s);
        let d = s.bonds[h].d_node;
        assert!(s.prune_with_t_nodes(d, crate::model::status::NodeStatus::Pruned));
        assert!(!s.g_nodes.contains(star), "the t star goes");
        assert!(
            stars.iter().all(|&x| !s.d_nodes.contains(x)),
            "the three star d nodes go"
        );
        assert_eq!(s.g_nodes[t1].t_node.as_deref().and_then(|t| t.star), None);
        let after = counts(&s);
        for (b, a) in before.iter().zip(&after) {
            assert_eq!(a[1], b[1] - 1, "each end loses the bond of its star d node");
        }
        assert_eq!(s.d_status(d), crate::model::status::NodeStatus::Pruned as i32);
    }

    /// `DCM2_t_node::erase` (0xb02470) of a t node with a bond: the count of the global data goes down, the bond
    /// loses its t node (+80), and the help object of the dim end gets the dword +28 = 0.
    #[test]
    fn the_erase_of_a_t_node_frees_its_bond_and_unlocks_the_help_parameter() {
        let (mut s, g, [t1, _]) = two_t_parameter_nodes();
        let h = s.g_nodes[t1].t_node.as_deref().and_then(|t| t.bond).expect("a bond");
        let p = s.partition_of(g);
        s.partitions[p].global_data.t_nodes = 1;
        let d = s.bonds[h].d_node;
        let end = usize::from(s.d_nodes[d].bonds[0] != h);
        let help = |s: &System<TestApp>| {
            s.d_nodes[d].data.parameters[end]
                .expect("a help parameter")
                .help
                .dword_28
        };
        s.d_nodes[d].data.parameters[end]
            .as_mut()
            .expect("a help parameter")
            .help
            .dword_28 = 1;
        s.erase_t_node(t1);
        assert_eq!(s.partitions[p].global_data.t_nodes, 0);
        assert_eq!(s.bonds[h].t_node, None);
        assert_eq!(help(&s), 0, "the help parameter is unlocked");
        assert!(!s.g_nodes.contains(t1), "the t node goes");
    }

    #[test]
    fn the_parameter_node_at_an_end_is_the_external_llt_node_and_its_fix_locks_the_help_parameter() {
        let (mut s, g) = ellipse_with_t_nodes();
        let d = s.add_d(AppPtr::from_addr(10), g, g).expect("a curve length");
        let t = s
            .t_parameter_node_at_end(AppPtr::from_addr(20), d, 1)
            .expect("a t node");
        assert_eq!(t, s.bonds[s.d_nodes[d].bonds[1]].g_node);
        assert!(!s.geometry(t).internal && s.geometry(t).app == AppPtr::from_addr(20));
        let data = s.g_nodes[t].t_node.as_deref().expect("a t node");
        assert!(!data.long_lived_internal);
        assert_eq!(
            s.t_parameter_node(AppPtr::from_addr(21), g, d),
            Some(s.bonds[s.d_nodes[d].bonds[0]].g_node)
        );
        s.fix(t);
        assert_eq!(s.g_nodes[t].fixed, crate::system::nodes::FixedState::FIXED);
        let help = s.d_nodes[d].data.parameters[1].expect("a help parameter").help;
        assert_eq!(help.dword_28, 1, "lock_parameter writes +28 of the help object");
        assert_eq!(s.g_nodes[t].status, 1);
        s.fix(t);
        assert_eq!(s.g_nodes[t].fixed, crate::system::nodes::FixedState::FREE);
        assert_eq!(
            s.d_nodes[d].data.parameters[1].expect("a help parameter").help.dword_28,
            0
        );
    }

    /// `DCM2_t_node::discon_side` (0xb01310) of an llt node: `DCM2_t_d_node::discon_side(first)` (0xaf3270) reads the
    /// flag word +36 of the dim end of the t d node on the node (`DCM2_dimension_data::pn_discon_side`, 0x37fff0).
    #[test]
    fn the_discontinuity_side_of_an_llt_node_comes_from_the_dim_end_of_its_t_d_node() {
        let (mut s, g) = ellipse_with_t_nodes();
        let d = s.add_d(AppPtr::from_addr(10), g, g).expect("a curve length");
        let ends = s.d_nodes[d].bonds.map(|h| s.bonds[h].g_node);
        assert_eq!(ends.map(|t| s.t_discon_side(t)), [2, 2]);
        for (end, mask) in [(0, 0x10), (1, 0x30)] {
            s.d_nodes[d].data.parameters[end]
                .as_mut()
                .expect("a help parameter")
                .mask |= mask;
        }
        assert_eq!(ends.map(|t| s.t_discon_side(t)), [1, 0]);
    }

    /// `DCM2_t_curve_length_d_node::satisfied` (0xaf2220) and the three star d nodes of its tcl star
    /// (`DCM2_tcl_star_d_node::satisfied`, 0xaec210) compare the value of the dimension with the length of the curve
    /// between the values of the two llt nodes.
    #[test]
    fn the_tcl_star_d_nodes_are_satisfied_with_the_t_curve_length() {
        let (mut s, g) = ellipse_with_t_nodes();
        let d = s.add_d(AppPtr::from_addr(10), g, g).expect("a curve length");
        s.activate_t_curve_length(d);
        let star = s.d_nodes[d].t_d.and_then(|c| c.tcl_star).expect("a tcl star");
        let stars = s.star_d_nodes(star);
        let [t1, t2] = s.d_nodes[d].bonds.map(|h| s.bonds[h].g_node);
        let globals = s.bond_globals();
        let length = crate::numeric::curve_length_row::total_curve_length(
            &s.bond_geometry(g),
            &globals,
            s.t_value(t1),
            s.t_value(t2),
        )
        .expect("a length of the ellipse");
        for (value, satisfied) in [(length, true), (length + 1.0e-3, false)] {
            s.d_nodes[d].data.value = value;
            assert_eq!(s.t_curve_length_satisfied(d), satisfied);
            assert!(stars.iter().all(|&x| s.star_d_node_satisfied(x) == satisfied));
            assert!(stars.iter().all(|&x| s.d_node_satisfied_option(x, 1) == satisfied));
        }
    }

    #[test]
    fn the_curve_length_with_t_nodes_is_a_t_d_node_between_two_llt_nodes() {
        let (mut s, g) = ellipse_with_t_nodes();
        let d = s.add_d(AppPtr::from_addr(10), g, g).expect("a curve length");
        let p = s.partition_of(g);
        let node = &s.d_nodes[d];
        assert_eq!(node.kind, ConstraintKind::CURVE_LENGTH);
        assert_eq!(node.extra[0], Some(g), "the curve is at +312");
        assert!(
            node.t_d
                .is_some_and(|c| c.kind == TDKind::CurveLength && c.tcl_star.is_none())
        );
        let ends = node.bonds.map(|h| s.bonds[h].g_node);
        assert!(ends.iter().all(|&t| s.geometry(t).kind == GeometryKind::T_NODE));
        assert_eq!(
            s.g_nodes[g].llt_nodes,
            [ends[1], ends[0]],
            "each new llt node goes to the head"
        );
        let unknown = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[p].unknown);
        assert_eq!(&unknown[..2], &[ends[1], ends[0]]);
        assert!(
            ends.iter()
                .all(|&t| s.g_nodes[t].freedoms == 1 && s.geometry(t).internal)
        );
        assert_eq!(s.g_nodes[g].app_d_nodes, [d]);
        assert_eq!(node.rows, 1, "the base slot 158 gives 1 row for the type 25");
        assert_eq!(
            s.ends_solvability_state(d, 1),
            4,
            "slot 279 of the two free llt nodes leaves no set, and a free node gives 4"
        );
        assert_eq!(
            s.partitions[p].global_data.t_nodes, 0,
            "only activate and initialise count a t node"
        );
        for (i, &t) in ends.iter().enumerate() {
            let data = s.g_nodes[t].t_node.as_deref().expect("a t node");
            assert_eq!(
                data.t_d_bond,
                Some(node.bonds[i]),
                "an llt node gets the bond of the t d node (+600)"
            );
            assert!(data.value_set && !data.value_from_h());
            let help = node.data.parameters[i].expect("a help parameter").help;
            assert_eq!(
                data.start.to_bits(),
                help.base.to_bits(),
                "the start value is the help parameter"
            );
        }
    }
}
