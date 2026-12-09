//! The constructors of the t nodes and of the t d nodes (task C.1ml): the type-27 g nodes in the arena of the system,
//! at the head of the unknown list of their partition.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::{TDKind, TDNodeClass, TNodeData, TNodeKind};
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
    fn new_t_g_node(&mut self, p: Id<Partition>, data: TNodeData) -> Id<GNode> {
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
    /// With no bond of a t d node (+600), the value of the geometry (`DCM2_scalar_freedom::value(true)`, 0x59a650).
    /// Else the dim end of that bond in the dimension data of its d node (slot 237 of the d node gives the t d node, and
    /// the end is +32 for the first bond, else +40): `parameter(true)` (slot 4) of its help object, or the value of the
    /// geometry for an end with no help object.
    ///
    /// # Panics
    ///
    /// For a t node whose value comes from its own bond (slot 375): `DCM2_h_node::dim_end` has no port.
    pub(crate) fn t_parameter_value(&self, t: Id<GNode>, state: ApplyState) -> f64 {
        let data = self.g_nodes[t].t_node.as_deref().expect("a t node has its data");
        let own = crate::model::scalar_freedom::value(data.start, &data.transforms, state);
        if data.value_from_h() {
            super::t_node_stop("DCM2_h_node::dim_end of DCM2_t_node::parameter_value", 0xaf_e9e0);
        }
        let Some(h) = data.t_d_bond else {
            return own;
        };
        let d = self.bonds[h].d_node;
        let end = usize::from(self.d_nodes[d].bonds[0] != h);
        self.d_nodes[d].data.parameters[end].map_or(own, |end| end.help.parameter(state, true))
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
