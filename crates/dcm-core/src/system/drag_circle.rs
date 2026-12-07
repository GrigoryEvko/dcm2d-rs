//! The release of a dragged circle (task K.5, part f): `DCM2_g_node::unfix_circle_position` (0x4344b0), the
//! concentric point (`make_concentric_point`, 0x5f16b0, and `DCM2_new_internal_point`, 0x662d10), and the minimum
//! constraint (`add_minimum_constraint`, 0x433b70, and `DCM2_minimum_d_node`, 0x6f2640) (notes section 72).
//!
//! # The path of `c8_circle_tangent_lines` (measured with `gdb`)
//!
//! The circle is tangent to two fixed lines and has a radius. `apply_drag` gives it a fixed point partner at its
//! centre and a CONCENTRIC (refer to `drag_partner`). The circle stays free. Then:
//!
//! 1. The first `resolve_more(false)` resolves no node: all nodes go to the unresolved list with the status 1.
//! 2. `unfix_circle_position(last)`: the CONCENTRIC of the partner is not resolved, thus it goes. A new concentric
//!    point at the centre of the circle gets a CONCENTRIC to the circle, and a minimum d node (a DISTANCE 0.0) joins
//!    the concentric point to the partner. The circle goes to the head of the unknown list. The result is 1.
//! 3. The second `resolve_more(false)` resolves no node. Its two calls of `seek_numerical` ask `is_a_minimum` of the
//!    minimum d node in `not_resolvable` (0xab9edd), `always_solve` (0xab8525), and `init_numerics` (0xacca7d). The
//!    first call then goes through `remove_equivalences` to `concentric_set_solved` (0xaadad0), and asks
//!    `is_a_minimum` in `DCM2_subdiagram::list` (0xaaa867, two times) and `d_node_row` (0xab182d). The port stops
//!    at `concentric_set_solved` (the numeric code of `numeric::equivalence`, task K.5).
//! 4. `unfix_circle_position(last)`: the minimum d node is not resolved, thus it goes. The concentric point and the
//!    partner go to the head of the unknown list, and the circle has no partner. The result is 2.
//! 5. In the mode 0, each node of the unknown list gets the depth 3 (the count 2 plus 1). Then `resolve_more(true)`
//!    resolves [line 1, line 2, circle, concentric point, partner].
//!
//! The next `reset` erases the CONCENTRIC of the concentric point, the concentric point, and the partner.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::System;
use super::drag_plan::DragData;
use super::nodes::{DNode, GNode};
use crate::model::arena::Id;
use crate::model::dimension::flags;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_list, nodes_of};

/// The bit of the circle flag word +488 that stops `DCM2_ig_concentric_point::update_geometry` (0x661610). The same
/// bit of the circle or of the point stops `DCM2_ig_arc_length_line::update_geometry` (0x661a30).
pub(super) const G_NO_CONCENTRIC_UPDATE: u32 = 0x20;

/// The splittable state 2 that `add_minimum_constraint` (0x433b70) gives to the two ends of the minimum d node.
const SPLITTABLE_2: i32 = 2;

/// Bit 20 of the d node flag word +296 that `add_minimum_constraint` (0x433b70) sets on the minimum d node.
const D_MINIMUM_BIT_20: u32 = 0x10_0000;

/// The result 31 of `DCM2_g_node::min_dist_ineq_resolvable` (0x6f0f40).
const MIN_DIST_INEQ_RESOLVABLE: i32 = 31;

/// The drag status 7 that `being_dragged_directly(true)` (0x42ecb0) does not count.
const DRAG_STATUS_7: i32 = 7;

impl<F: Application> System<F> {
    /// `DCM2_g_node::unfix_circle_position(last, U)` (0x4344b0). The result is 0, 1, or 2. O(b) in the bonds of the
    /// partner, plus the erases.
    ///
    /// 1. The CONCENTRIC of the partner ([`Self::drag_partner_bond`]) that is not resolved goes (slot 21,
    ///    `DCM2_d_node::erase` 0x414e70). With `last`: [`Self::make_concentric_point`] for the circle of its first
    ///    bond, [`Self::add_minimum_constraint`], the circle goes to the head of `U`, and the result is 1. Without
    ///    `last`: the step 3 with the circle.
    /// 2. Else the DISTANCE of the partner. No DISTANCE, a renormalised d node (slot 82), an internal distance of an
    ///    EQUAL_DISTANCE, or a resolved DISTANCE gives 0. Else the DISTANCE goes, and the step 3 runs with the g node
    ///    of its first bond (the concentric point).
    /// 3. The node goes to the head of `U` (slot 20), then the partner. The circle has no partner (`set_partner(null)`).
    ///    The result is 2.
    ///
    /// # Panics
    ///
    /// If the circle has no partner at the step 3.
    pub fn unfix_circle_position(&mut self, g: Id<GNode>, last: bool, unknown: Id<NodeList<GNode>>) -> i32 {
        let node = if let Some(d) = self.drag_partner_bond(g, ConstraintKind::CONCENTRIC)
            && !self.d_resolved(d)
        {
            let circle = self.bonds[self.d_nodes[d].bonds[0]].g_node;
            self.erase_between_fixed(d);
            if last {
                let list = self.partitions[self.partition_of(g)].system_dimensions;
                let point = self.make_concentric_point(circle, list);
                self.add_minimum_constraint(g, point);
                move_to_list(&mut self.g_nodes, &mut self.g_lists, circle, Some(unknown), None);
                return 1;
            }
            circle
        } else {
            let Some(d) = self.drag_partner_bond(g, ConstraintKind::DISTANCE) else {
                return 0;
            };
            if self.d_directed(d) || self.an_internal_equal_distance(d) || self.d_resolved(d) {
                return 0;
            }
            let first = self.bonds[self.d_nodes[d].bonds[0]].g_node;
            self.erase_between_fixed(d);
            first
        };
        move_to_list(&mut self.g_nodes, &mut self.g_lists, node, Some(unknown), None);
        let partner = self
            .drag_partner(g)
            .expect("unfix_circle_position (0x4344b0) needs the drag partner of the circle");
        move_to_list(&mut self.g_nodes, &mut self.g_lists, partner, Some(unknown), None);
        self.set_partner(g, None);
        2
    }

    /// `DCM2_g_node::make_concentric_point(D, null)` (0x5f16b0) on a circle. The result is the new point. O(1).
    ///
    /// 1. [`Self::new_internal_point`] with the depth (+272) of the circle and the unknown list of the owner of `D`.
    /// 2. The d node constructor (0x405980) with no dimension: a CONCENTRIC (type 2) between the circle and the point,
    ///    at the head of `D`. Then `just_constructed`, the dd alignment +72 = 0, and slot 51 (`initialise(0, 1, 0)`).
    ///    A CONCENTRIC has bit 0 of +296 clear, thus `prune_identity_class` does not run.
    /// 3. The point gets the concentric class (+152) of the circle and the identity class (+144) +2508 + 1.
    ///
    /// Measured in `c8_circle_tangent_lines`: the point has the classes (6, 0, 3) and the depth 1, and the CONCENTRIC
    /// has the flag word 0x100.
    pub fn make_concentric_point(&mut self, circle: Id<GNode>, list: Id<NodeList<DNode>>) -> Id<GNode> {
        self.make_concentric_point_with_d(circle, list).0
    }

    /// `DCM2_g_node::a_concentric_point(D, false, null)` (0x5ffdc0) of a circle or an ellipse `g`: the concentric
    /// point of `g` (`concentric_point(false)`), or else a new internal point with its CONCENTRIC at the head of `D`.
    /// O(b) in the bonds of the concentric nodes.
    ///
    /// The new point has the steps of [`Self::make_concentric_point`]: the d node constructor with no dimension,
    /// `just_constructed`, the dd alignment +72 = 0, slot 51 (`initialise(0, 1, 0)`), then the concentric class (+152)
    /// of `g` and the identity class +2508 + 1. Each caller of the port gives a null stack, thus the push of the new
    /// d node onto the stack does not occur.
    pub(crate) fn a_concentric_point(&mut self, g: Id<GNode>, list: Id<NodeList<DNode>>) -> Id<GNode> {
        match self.concentric_point(g, false) {
            Some(point) => point,
            None => self.make_concentric_point(g, list),
        }
    }

    /// [`Self::make_concentric_point`] with the output `d` of `make_concentric_point(D, &d)` (0x5f16b0): the new point
    /// and the new CONCENTRIC. O(1).
    pub fn make_concentric_point_with_d(
        &mut self,
        circle: Id<GNode>,
        list: Id<NodeList<DNode>>,
    ) -> (Id<GNode>, Id<DNode>) {
        let p = self.d_owner[&list];
        let unknown = self.partitions[p].unknown;
        let point = self.new_internal_point(circle, self.g_nodes[circle].depth, unknown);
        let d = self.make_unpruned_constraint(circle, point, ConstraintKind::CONCENTRIC, list);
        self.d_nodes[d].data.alignments[0] = 0;
        // Slot 210 of the initialise (`update_type_classes(true, true)`) acts only if the classes can change, as in
        // `DCM2_imply_zero_radii` (0xa1ef80).
        self.update_type_classes_of_new_d(p, d);
        self.g_nodes[point].classes[1] = self.g_nodes[circle].classes[1];
        self.partitions[p].plan.identity_count += 1;
        self.g_nodes[point].identity_class = self.partitions[p].plan.identity_count;
        (point, d)
    }

    /// `DCM2_new_internal_point(g, depth, U)` (0x662d10): an internal point at slot 169 (`value(true)`) of `g` in the
    /// present view. O(1).
    ///
    /// The g node constructor (0x5e4ee0, a6 = 1) puts the point at the head of `U`. Then `DCM2_g_node::initialise`, the
    /// depth (+272), and the object `DCM2_ig_concentric_point` of `g` at +336 ([`GNode::concentric_circle`]). The call
    /// of `DCM2_geometry::transform` only reads the transform of `g`, and `store_in_cache` has no positions cache in
    /// the port.
    pub fn new_internal_point(&mut self, g: Id<GNode>, depth: i32, unknown: Id<NodeList<GNode>>) -> Id<GNode> {
        self.assert_no_positions_cache("store_in_cache of new_internal_point");
        let view = self.bond_globals().view;
        let position = self.bond_geometry(g).value(&view);
        let point = self.new_initialised_point(position, unknown);
        self.g_nodes[point].depth = depth;
        self.g_nodes[point].concentric_circle = Some(g);
        point
    }

    /// The internal point at `position` that the g node constructor (0x5e4ee0, a6 = 1) puts at the head of `unknown`
    /// ([`Self::new_internal_point_at`]), then `DCM2_g_node::initialise` (0x5fa9b0) with `create_new_type_classes`
    /// (0xb39630) if the classes can change. The steps of [`Self::new_internal_point`] and of
    /// `DCM2_fixed_set::initialise` (0xacbad0). O(1).
    pub(crate) fn new_initialised_point(&mut self, position: Vec2, unknown: Id<NodeList<GNode>>) -> Id<GNode> {
        let point = self.new_internal_point_at(position, unknown);
        let p = self.owner[&unknown];
        self.initialise_g_node(p, point);
        // `DCM2_g_node::initialise` (0x5fa9b0) calls `create_new_type_classes` (0xb39630) if the classes can change.
        if self.modify_type_classes(p) {
            self.create_new_type_classes_of_node(p, point, 0);
            self.create_new_type_classes_of_node(p, point, 1);
        }
        point
    }

    /// Slot 2 (`update_geometry`) of the object at g node +336, which `DCM2_g_node::re_initialise` (0x5e5700) calls
    /// with the geometry of the node. The original calls it with `re_initialise(false)`, and with
    /// `re_initialise(true)` only if no node is incremental (`any_incremental`, 0x659c50), in the state 0. A node with
    /// no object does not change. O(1).
    ///
    /// - A concentric point: [`Self::update_concentric_point`] (0x661610).
    /// - A line of an arc length: [`Self::update_arc_length_line`] (0x661a30).
    /// - A line of a directed distance: [`Self::update_dir_dist_line`] (0x661b40).
    /// - A line through two points: [`Self::update_pp_line`] (0x661e60).
    ///
    /// # Panics
    ///
    /// As [`Self::update_dir_dist_line`].
    pub fn update_geometry_object(&mut self, g: Id<GNode>) {
        if let Some(object) = self.g_nodes[g].dir_dist_line {
            self.update_dir_dist_line(g, object);
            return;
        }
        if let Some(line) = self.g_nodes[g].arc_length_line {
            self.update_arc_length_line(g, line);
            return;
        }
        if let Some(points) = self.g_nodes[g].pp_line {
            self.update_pp_line(g, points);
            return;
        }
        self.update_concentric_point(g);
    }

    /// `DCM2_ig_concentric_point::update_geometry(geometry)` (0x661610): if bit 5 of the flag word +488 of the circle
    /// is clear, the point gets the centre of the circle (slot 169, `value(true)`, in the present view) as its cached
    /// position (`DCM2_point::set_fvalue`, +392). A node that is not a concentric point does not change. O(1).
    pub fn update_concentric_point(&mut self, g: Id<GNode>) {
        let Some(circle) = self.g_nodes[g].concentric_circle else {
            return;
        };
        if self.g_nodes[circle].flags & G_NO_CONCENTRIC_UPDATE != 0 {
            return;
        }
        let view = self.bond_globals().view;
        let position = self.bond_geometry(circle).value(&view);
        self.geometry_mut(g).cached = Some(GeometryValue::Point { position });
    }

    /// `DCM2_g_node::add_minimum_constraint(point)` (0x433b70) for a circle with a partner. O(1).
    ///
    /// 1. The case 2 of the switch: the circle has a partner, thus no new partner occurs.
    /// 2. `DCM2_minimum_d_node(DCM2_dimension(DISTANCE, 0.0, NON_RIGID), point, partner, +144)` (0x6f2640): a
    ///    DISTANCE between the point and the partner, at the head of the system dimension list. Then
    ///    `just_constructed` and slot 51 (`initialise(0, 1, 0)`). The `DCM2_dimension` is the internal source of the
    ///    dimension data (+136, value 0.0), thus `just_constructed` does not set the magnitude flag.
    /// 3. The drag construction bit and bit 20 of +296.
    /// 4. The partner gets the identity class (+144) +2508 + 1 and the concentric class (+152) +2512 + 1.
    /// 5. The partner and the point get the splittable state 2. The point gets new drag data first.
    ///
    /// Measured in `c8_circle_tangent_lines`: the minimum d node has the flag word 0x110000, and the partner has the
    /// classes (7, 0, 4).
    ///
    /// The cases 0 and 1 of a point (measured in `c8_over_defined`) and of a line (`set_drag_translate` with the
    /// manager globals byte +245): the node gets a point partner first (`make_drag_partner(POINT, false)`), and the
    /// node itself is the first end of the DISTANCE. The original reads no `point` argument in that case.
    ///
    /// An ellipse takes the default case of the switch: the DISTANCE joins `point` to the partner that the ellipse has
    /// before the call. The other steps are the steps of a circle. A set (the types 7 thru 10) with a `point` (the
    /// internal point of `unfix_set_translate`, 0x434bc0) takes the same steps with the partner of the set.
    ///
    /// # Panics
    ///
    /// For a node that is not a point, a circle, an ellipse, or a set, and for a circle, an ellipse, or a set with no
    /// partner (task K.5).
    pub fn add_minimum_constraint(&mut self, g: Id<GNode>, point: Id<GNode>) -> Id<DNode> {
        let kind = self.geometry(g).kind;
        assert!(
            matches!(
                kind,
                GeometryKind::CIRCLE | GeometryKind::POINT | GeometryKind::LINE | GeometryKind::ELLIPSE
            ) || (7..=10).contains(&kind.0),
            "add_minimum_constraint (0x433b70) of the geometry type {} comes with task K.5",
            kind.0
        );
        let point = if kind == GeometryKind::POINT || kind == GeometryKind::LINE {
            if self.drag_partner(g).is_none() {
                self.make_drag_partner(g, GeometryKind::POINT, false);
            }
            g
        } else {
            point
        };
        let partner = self
            .drag_partner(g)
            .expect("add_minimum_constraint (0x433b70) of a circle with no partner comes with task K.5");
        let p = self.partition_of(g);
        let list = self.partitions[p].system_dimensions;
        let d = self.make_unpruned_constraint(point, partner, ConstraintKind::DISTANCE, list);
        let data = &mut self.d_nodes[d].data;
        data.internal_source = Some(0.0);
        data.flags &= !flags::MAGNITUDE;
        self.minimum_d_nodes.insert(d);
        self.set_drag_construction(d);
        self.d_nodes[d].flags |= D_MINIMUM_BIT_20;
        let plan = &mut self.partitions[p].plan;
        plan.identity_count += 1;
        plan.class_counts.0 += 1;
        let (identity, concentric) = (plan.identity_count, plan.class_counts.0);
        self.g_nodes[partner].identity_class = identity;
        self.g_nodes[partner].classes[1] = concentric;
        self.set_splittable_state(partner, SPLITTABLE_2);
        self.g_nodes[point].drag.get_or_insert(DragData::NEW);
        self.set_splittable_state(point, SPLITTABLE_2);
        d
    }

    /// `DCM2_v_node::is_a_minimum()` (0x287540): `true` for a `DCM2_minimum_d_node` (0x6f2670). O(1).
    #[must_use]
    pub fn is_a_minimum(&self, d: Id<DNode>) -> bool {
        self.minimum_d_nodes.contains(&d)
    }

    /// `DCM2_g_node::being_dragged_directly(flag)` (0x42ecb0): the drag status is not 0, and with `flag` it is also
    /// not 7. O(1).
    #[must_use]
    pub fn being_dragged_directly(&self, g: Id<GNode>, flag: bool) -> bool {
        let status = self.drag_status(g);
        (!flag || status != DRAG_STATUS_7) && status != 0
    }

    /// `DCM2_g_node::min_dist_ineq_resolvable()` (0x6f0f40): 31 for a point whose active bonds are one minimum d node
    /// and inequality variables, else 0. O(b·t) in the active bonds and the cf nodes of their variables.
    ///
    /// The loop goes from the head of the bonds through the active count (+16 of the list +168). A second minimum d
    /// node gives 0. A d node that is not a minimum must be a DISTANCE (+236 = 0) with a variable g node
    /// (`DCM2_v_node::variable_g`, [`Self::v_variable_g`]) that is an inequality variable
    /// ([`Self::inequality_variable`]) with two active coefficients or less
    /// ([`Self::n_active_coefficients_for_resolving`]). No minimum d node gives 0.
    #[must_use]
    pub fn min_dist_ineq_resolvable(&self, g: Id<GNode>) -> i32 {
        if self.geometry(g).kind != GeometryKind::POINT {
            return 0;
        }
        let active = usize::try_from(self.g_nodes[g].bond_counts.0[0]).unwrap_or(0);
        if active == 0 {
            return 0;
        }
        let mut minimum = false;
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
            .into_iter()
            .take(active)
        {
            let d = self.bonds[h].d_node;
            if self.is_a_minimum(d) {
                if minimum {
                    return 0;
                }
                minimum = true;
                continue;
            }
            if self.d_nodes[d].kind != ConstraintKind::DISTANCE {
                return 0;
            }
            let variable = self.v_variable_g(super::nodes::VNode::D(d));
            if !variable
                .is_some_and(|v| self.inequality_variable(v) && self.n_active_coefficients_for_resolving(v) <= 2)
            {
                return 0;
            }
        }
        if minimum { MIN_DIST_INEQ_RESOLVABLE } else { 0 }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::nodes::FixedState;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    /// A part of the model of `c8_circle_tangent_lines`: the fixed line 1 through (0, 0) with the direction (1, 0),
    /// and the circle 2 at (2, 0.9) with the radius 0.8. The TANGENT 3 joins 1 and 2. The circle has drag data with
    /// the type 1, the depth 1, the concentric class 3, and a point partner. As after the first `resolve_more`, the
    /// circle and the partner are in the unresolved list.
    fn dragged_circle() -> (System<TestApp>, Id<GNode>, Id<GNode>) {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Line([0.0, 0.0], [1.0, 0.0])),
            (2, Shape::Circle([2.0, 0.9], 0.8)),
        ]);
        app.dimensions.insert(3, (DType::Tangent, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let line = s.add_g(AppPtr::from_addr(1)).expect("a line");
        let circle = s.add_g(AppPtr::from_addr(2)).expect("a circle");
        s.add_d(AppPtr::from_addr(3), line, circle).expect("a TANGENT");
        s.fix(line);
        s.init_drag(circle, 1);
        s.set_drag_status(circle, 3);
        s.g_nodes[circle].depth = 1;
        s.g_nodes[circle].classes[1] = 3;
        let partner = s.make_drag_partner(circle, GeometryKind::POINT, true);
        let unresolved = s.partitions[s.partition_of(circle)].unresolved;
        for g in [partner, circle] {
            move_to_list(&mut s.g_nodes, &mut s.g_lists, g, Some(unresolved), None);
        }
        (s, circle, partner)
    }

    #[test]
    fn the_two_calls_of_unfix_circle_position_give_1_then_2() {
        let (mut s, circle, partner) = dragged_circle();
        let p = s.partition_of(circle);
        let unknown = s.partitions[p].unknown;
        let identity = s.partitions[p].plan.identity_count;
        let concentric = s.partitions[p].plan.class_counts.0;
        assert_eq!(s.unfix_circle_position(circle, true, unknown), 1);
        // The CONCENTRIC of the partner went, and the circle is at the head of the unknown list.
        assert_eq!(s.drag_partner_bond(circle, ConstraintKind::CONCENTRIC), None);
        assert_eq!(s.g_lists[unknown].head(), Some(circle));
        let dims = nodes_of(&s.d_nodes, &s.d_lists, s.partitions[p].system_dimensions);
        let kinds: Vec<(i32, u32)> = dims
            .iter()
            .map(|&d| (s.d_nodes[d].kind.0, s.d_nodes[d].flags))
            .collect();
        assert_eq!(kinds, [(0, 0x11_0000), (2, 0x100)]);
        let minimum = dims[0];
        assert!(s.is_a_minimum(minimum) && !s.is_a_minimum(dims[1]));
        assert_eq!(s.d_nodes[minimum].data.internal_source, Some(0.0));
        let point = s.bonds[s.d_nodes[minimum].bonds[0]].g_node;
        // The classes that `gdb` reads at the second call: the point (6, 0, 3) and the partner (7, 0, 4).
        let classes = |g: Id<GNode>| {
            (
                s.g_nodes[g].identity_class,
                s.g_nodes[g].classes[0],
                s.g_nodes[g].classes[1],
            )
        };
        assert_eq!(classes(point), (identity + 1, 0, 3));
        assert_eq!(classes(partner), (identity + 2, 0, concentric + 1));
        assert_eq!(
            (
                s.g_nodes[point].fixed,
                s.g_nodes[point].depth,
                s.g_nodes[point].concentric_circle
            ),
            (FixedState::FREE, 1, Some(circle))
        );
        assert_eq!(s.g_nodes[point].drag.map(|d| d.splittable), Some(2));
        // The second `resolve_more` moves the circle and the point to the unresolved list. Then the second call erases
        // the minimum d node, which is not resolved.
        let unresolved = s.partitions[p].unresolved;
        for g in [circle, point] {
            move_to_list(&mut s.g_nodes, &mut s.g_lists, g, Some(unresolved), None);
        }
        assert_eq!(s.unfix_circle_position(circle, true, unknown), 2);
        assert_eq!(s.drag_partner(circle), None);
        assert_eq!(s.g_nodes[partner].flags & super::super::drag_partner::G_DRAG_PARTNER, 0);
        let list = nodes_of(&s.g_nodes, &s.g_lists, unknown);
        assert_eq!(list[..2], [partner, point]);
        // With no partner, a third call gives 0.
        assert_eq!(s.unfix_circle_position(circle, true, unknown), 0);
    }

    #[test]
    fn the_result_2_gives_the_depths_and_the_reset_erases_the_temporary_nodes() {
        let (mut s, circle, partner) = dragged_circle();
        let p = s.partition_of(circle);
        let (unknown, unresolved) = (s.partitions[p].unknown, s.partitions[p].unresolved);
        assert_eq!(s.unfix_circle_position(circle, true, unknown), 1);
        let point = nodes_of(&s.g_nodes, &s.g_lists, unknown)
            .into_iter()
            .find(|&g| s.g_nodes[g].concentric_circle == Some(circle))
            .expect("the concentric point");
        // As after the second `resolve_more`: each node is in the unresolved list.
        for g in nodes_of(&s.g_nodes, &s.g_lists, unknown) {
            move_to_list(&mut s.g_nodes, &mut s.g_lists, g, Some(unresolved), None);
        }
        assert_eq!(s.unfix_circle_position(circle, true, unknown), 2);
        // The measured depth 3: the count 2 of the unknown list plus 1.
        s.last_unfix_depths(p, &[]);
        assert_eq!((s.g_nodes[partner].depth, s.g_nodes[point].depth), (3, 3));
        // An earlier drag gets `set_depth(1)`, which goes through the CONCENTRIC to the concentric point.
        s.g_nodes[circle].depth = -1;
        s.last_unfix_depths(p, &[circle]);
        let depths = |s: &System<TestApp>| [circle, point, partner].map(|g| s.g_nodes[g].depth);
        assert_eq!(depths(&s), [1, 1, 3]);
        // The reset erases the CONCENTRIC of the concentric point, the concentric point, and the partner, as the
        // original does.
        s.reset_with(p, false, true, true, false);
        assert!(!s.g_nodes.contains(point) && !s.g_nodes.contains(partner));
        assert!(s.d_lists[s.partitions[p].system_dimensions].is_empty());
        assert_eq!(s.drag_partner_bond(circle, ConstraintKind::CONCENTRIC), None);
    }

    #[test]
    fn unfix_circle_position_without_last_releases_the_partner_at_once() {
        let (mut s, circle, partner) = dragged_circle();
        let unknown = s.partitions[s.partition_of(circle)].unknown;
        assert_eq!(s.unfix_circle_position(circle, false, unknown), 2);
        assert_eq!(s.drag_partner(circle), None);
        let list = nodes_of(&s.g_nodes, &s.g_lists, unknown);
        assert_eq!(list[..2], [partner, circle]);
    }

    #[test]
    fn the_concentric_point_follows_the_centre_of_its_circle() {
        let (mut s, circle, _) = dragged_circle();
        let unknown = s.partitions[s.partition_of(circle)].unknown;
        let point = s.new_internal_point(circle, 4, unknown);
        assert_eq!(s.g_nodes[point].depth, 4);
        let k = s.globals.apply_state.slot();
        s.geometry_mut(circle).slots.slots[k].tx = 1.0;
        s.update_concentric_point(point);
        let centre = |s: &System<TestApp>| match s.geometry(point).cached {
            Some(GeometryValue::Point { position }) => position,
            other => panic!("a point has the cached value {other:?}"),
        };
        let view = s.bond_globals().view;
        assert_eq!(centre(&s), s.bond_geometry(circle).value(&view));
        // Bit 5 of +488 of the circle stops the update.
        s.g_nodes[circle].flags |= G_NO_CONCENTRIC_UPDATE;
        s.geometry_mut(circle).slots.slots[k].tx = 2.0;
        let before = centre(&s);
        s.update_concentric_point(point);
        assert_eq!(centre(&s), before);
        // A node that is not a concentric point does not change.
        s.update_concentric_point(circle);
    }

    /// The jiggled collection of the numeric solver jiggles a drag partner only if the partner is a fixed point with
    /// no transform, and a fixed neighbour of the subdiagram.
    #[test]
    fn jiggle_drag_partner_jiggles_only_a_fixed_partner_of_the_subdiagram() {
        use crate::numeric::jiggled_collection::JiggledCollection;
        use crate::numeric::subdiagram::{NumericG, Subdiagram};
        let (mut s, circle, partner) = dragged_circle();
        let mut sub = Subdiagram::new(circle, false);
        sub.g.push(NumericG::new(circle));
        let mut collection = JiggledCollection::new();
        s.g_nodes[partner].fixed = FixedState::FIXED;
        s.jiggle_drag_partner(&sub, &mut collection, circle);
        sub.fixed.push(NumericG::new(partner));
        // The columns of `process_for_resolve`: the unknowns of the circle and the negative columns of the partner.
        sub.g[0].columns = vec![0, 1, 2];
        sub.fixed[0].columns = vec![-1, -2];
        s.g_nodes[partner].fixed = FixedState::FREE;
        s.jiggle_drag_partner(&sub, &mut collection, circle);
        assert!(collection.jiggled.is_empty());
        s.g_nodes[partner].fixed = FixedState::FIXED;
        s.jiggle_drag_partner(&sub, &mut collection, circle);
        assert_eq!(
            (collection.jiggled.as_slice(), collection.counter),
            ([partner].as_slice(), 2)
        );
        // The transform of the jiggled partner is not the identity: a second jiggle does not occur.
        s.jiggle_drag_partner(&sub, &mut collection, circle);
        s.jiggle_drag_partner(&sub, &mut collection, partner);
        assert_eq!(collection.jiggled, [partner]);
    }

    /// The drag status 0 is not a direct drag. With the flag, the status 7 is also not a direct drag.
    #[test]
    fn being_dragged_directly_reads_the_drag_status() {
        let (mut s, circle, partner) = dragged_circle();
        assert!(s.being_dragged_directly(circle, false) && s.being_dragged_directly(circle, true));
        assert!(!s.being_dragged_directly(partner, false));
        s.set_drag_status(circle, DRAG_STATUS_7);
        assert!(s.being_dragged_directly(circle, false) && !s.being_dragged_directly(circle, true));
        s.set_drag_status(circle, 0);
        assert!(!s.being_dragged_directly(circle, false));
    }

    /// Only a point with one active bond, the minimum d node, gives 31. The concentric point also has its
    /// CONCENTRIC, and the circle is not a point.
    #[test]
    fn min_dist_ineq_resolvable_gives_31_for_a_point_with_only_the_minimum() {
        let (mut s, circle, partner) = dragged_circle();
        let unknown = s.partitions[s.partition_of(circle)].unknown;
        assert_eq!(s.min_dist_ineq_resolvable(partner), 0);
        assert_eq!(s.unfix_circle_position(circle, true, unknown), 1);
        let point = nodes_of(&s.g_nodes, &s.g_lists, unknown)
            .into_iter()
            .find(|&g| s.g_nodes[g].concentric_circle == Some(circle))
            .expect("the concentric point");
        assert_eq!(s.min_dist_ineq_resolvable(circle), 0);
        assert_eq!(s.min_dist_ineq_resolvable(point), 0);
        assert_eq!(s.min_dist_ineq_resolvable(partner), MIN_DIST_INEQ_RESOLVABLE);
    }

    #[test]
    #[should_panic(expected = "add_minimum_constraint (0x433b70) of a circle with no partner")]
    fn add_minimum_constraint_of_a_circle_with_no_partner_stops() {
        let (mut s, circle, _) = dragged_circle();
        s.set_partner(circle, None);
        let unknown = s.partitions[s.partition_of(circle)].unknown;
        let point = s.new_internal_point(circle, 1, unknown);
        s.add_minimum_constraint(circle, point);
    }
}
