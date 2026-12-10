//! The solve of a linear or a circular pattern node: the value of the pattern geometry and the jiggle.

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::view::ApplyState;
use crate::system::System;
use crate::system::jiggle::Jiggler;
use crate::system::nodes::GNode;

/// The constant at 0xB99A18 (21959.04834, the bits 0x40D571C31800A7C6): `DCM2_gm_jiggle` (0x5c25c0) divides the
/// linear resolution by this constant times the linear resolution for a circular pattern.
const CIRCULAR_JIGGLE: f64 = f64::from_bits(0x40D5_71C3_1800_A7C6);
/// `DCM_ALIGNMENT_ALIGN`: the alignment of the internal PARALLEL of a linear pattern node.
const ALIGN: i32 = 2;

impl<F: Application> System<F> {
    /// `DCM2_pattern::pattern_value(transformed)` (slot 86, 0x5b8bb0): the value (+392). With `transformed` and an
    /// apply-transforms state that is not 0, `apply_tr_offset_1_to` (0x5b86d0) adds the offset 1 of the transform of
    /// the state if it is not 0. O(1).
    ///
    /// # Panics
    ///
    /// If `g` is not a pattern node.
    #[must_use]
    pub(crate) fn pattern_value(&self, g: Id<GNode>, transformed: bool) -> f64 {
        let value = self
            .geometry(g)
            .pattern
            .unwrap_or_else(|| panic!("pattern_value (slot 86) of the g node {g:?}, which is not a pattern"))
            .value;
        if transformed {
            self.transformed_radius(g, value)
        } else {
            value
        }
    }

    /// The pattern cases of `DCM2_gm_jiggle(geometry, factor, size, rotate, zero_offsets)` (0x5c25c0) after the
    /// transform: the offset 1 of the slot of the apply-transforms state changes by `then_offset_1` (0xb18ac0). O(1).
    ///
    /// - The type 16: the change is `(v + o1) − v`, with v = `pattern_value(true)` read two times.
    /// - The type 17: the change is `(((L / (K·L)) / md)·o1 + v) − v`, with L the linear resolution (manager globals
    ///   +88), K = 21959.04834, and md = `sqrt((L·a) / E)` (a the linear accuracy at g2 globals +88, E the relative
    ///   resolution at manager globals +104). The disassembly at 0x5c29e0 thru 0x5c2a5e gives the order.
    ///
    /// # Panics
    ///
    /// If `g` is not a pattern node, and for a negative `(L·a) / E`: the original then calls `_sqrt` (0x5c2c85).
    pub(crate) fn jiggle_pattern_offset(&mut self, g: Id<GNode>, offset_1: f64) {
        let delta = if self.geometry(g).kind == GeometryKind::CIRCULAR_PATTERN {
            let v = self.pattern_value(g, true);
            let linear = self.globals.resolutions.linear;
            let k = CIRCULAR_JIGGLE * linear;
            let q = (linear * self.globals.linear_accuracy) / self.globals.resolutions.relative;
            assert!(
                q >= 0.0,
                "the call of _sqrt for a negative argument in DCM2_gm_jiggle (0x5c2c85) comes with task B.4"
            );
            let sum = (((linear / k) / d3u::maths::sqrt(q)) * offset_1) + v;
            sum - self.pattern_value(g, true)
        } else {
            let sum = self.pattern_value(g, true) + offset_1;
            sum - self.pattern_value(g, true)
        };
        self.then_offset_1(g, delta);
    }

    /// The cases 16 and 17 of `DCM2_underdef_g_status_calc::calculate()` (0xb60640, decompiled lines 361 to 404) with
    /// the byte a5 (+60) clear: the under-defined bits of a pattern node. O(1).
    ///
    /// The function reads the values in the state `at`, then in the current state s0, and puts s0 back.
    ///
    /// - The type 16: 8 if `|u' × u| > a`, with u = `pattern_direction(true, true)` (slot 94). Then 512 more if
    ///   `|v' − v| > L` (the linear resolution, manager globals +88), with v = `pattern_value(true)` (slot 86).
    /// - The type 17: 16 if `length(c' − c) > d`, with c = `pattern_centre(true)` (slot 95). Then 512 more if
    ///   `|v' − v| > A` (the angular resolution, manager globals +96).
    ///
    /// Each compare is `comisd` with `ja`, thus a NaN gives no bit.
    ///
    /// The two value thresholds are +88 and +96 of the object at +8 of the calc object. The port uses L and A of the
    /// manager globals for them: this is an interpretation, because the constructor of the calc object is not read.
    /// The second solve of `p4_circular_pattern` gives the bit 512 for the type 17, as in the record.
    pub(crate) fn pattern_underdefined_calculate(&mut self, g: Id<GNode>, d: f64, a: f64, at: ApplyState) -> i32 {
        let s0 = self.globals.apply_state;
        let axis = self
            .geometry(g)
            .pattern
            .unwrap_or_else(|| panic!("calculate (0xb60640) of the g node {g:?}, which is not a pattern"))
            .axis;
        let linear = self.geometry(g).kind == GeometryKind::LINEAR_PATTERN;
        let read = |s: &Self| {
            let vector = if linear {
                s.line_direction(g, axis)
            } else {
                s.transformed_position(g, axis)
            };
            (vector, s.pattern_value(g, true))
        };
        self.globals.apply_state = at;
        let (vector_at, value_at) = read(self);
        self.globals.apply_state = s0;
        let (vector, value) = read(self);
        let r = self.globals.resolutions;
        let (bits, threshold) = if linear {
            (if vector_at.cross(vector).abs() > a { 8 } else { 0 }, r.linear)
        } else {
            (if (vector_at - vector).length() > d { 16 } else { 0 }, r.angular)
        };
        if (value_at - value).abs() > threshold {
            bits + 512
        } else {
            bits
        }
    }

    /// Slot 194 of a pattern node: `DCM2_linear_pattern_node::initialise()` (0x79f7b0) or
    /// `DCM2_circular_pattern_node::initialise()` (0x79f910). O(1) plus the base initialise.
    ///
    /// 1. `DCM2_g_node::initialise` (0x5fa9b0), then the byte +536 = 0.
    /// 2. If the application does not supply the value: `initialise_pattern_value(0.0)` (slot 211, 0x5b1430) writes
    ///    the value 0.0. The numeric geometry +384 of the geometry is null in the port.
    /// 3. `pattern_set_closed_value(0)` (slot 92, 0x5a5290): +404 = 0.
    /// 4. A circular node: +540 = 0.
    /// 5. The axis from the reference: `set_fdirection` (slot 214, 0x5b0870) with slot 172 (`direction(true, true)`)
    ///    of a reference line, or `initialise_circular_pattern_centre` (slot 215, 0x5b08b0) with slot 169
    ///    (`value(true)`).
    /// 6. A circular node: the geometry +432 = 0, `init_sense(1, false)` (0x5be600) writes +424 = 1, +428 = 1, and
    ///    +429 = 0, then the word +428 = 0. The node bytes +545 and the qword +552 become 0.
    /// 7. The internal constraint between the node and its reference in the system dimension list (+144 of the
    ///    partition): refer to [`Self::make_pattern_parallel`] and [`Self::make_pattern_concentric`]. The original
    ///    sets the bit 0x200 of the flag word +228 of the new d node. Only the constraint loops read that bit, and the
    ///    port keeps no constraint loop.
    /// 8. A circular node: +568 = the CONCENTRIC, the byte +544 = 0, and +560 = 0.
    pub(crate) fn initialise_pattern_node(
        &mut self,
        p: crate::model::arena::Id<crate::system::Partition>,
        g: Id<GNode>,
    ) {
        self.initialise_base_g_node(p, g);
        let reference = {
            let data = self.g_nodes[g].pattern.as_mut().expect("a pattern node");
            data.byte_536 = false;
            data.reference
        };
        let linear = self.geometry(g).kind == GeometryKind::LINEAR_PATTERN;
        let data = self.geometry_mut(g).pattern.as_mut().expect("a pattern geometry");
        if !data.app_supplies {
            data.value = 0.0;
        }
        data.int_404 = 0;
        let list = self.partitions[p].system_dimensions;
        let view = self.bond_globals().view;
        if linear {
            let direction = self.bond_geometry(reference).direction(&view);
            self.geometry_mut(g).pattern.as_mut().expect("a pattern geometry").axis = direction;
            self.make_pattern_parallel(g, reference, list);
            return;
        }
        self.g_nodes[g].pattern.as_mut().expect("a pattern node").int_540 = 0;
        let centre = self.bond_geometry(reference).value(&view);
        let data = self.geometry_mut(g).pattern.as_mut().expect("a pattern geometry");
        data.axis = centre;
        data.qword_432 = 0;
        data.int_424 = 1;
        data.word_428 = 0;
        let node = self.g_nodes[g].pattern.as_mut().expect("a pattern node");
        node.word_544 &= !0xFF00;
        node.qword_552 = 0;
        let concentric = self.make_constraint(g, reference, crate::model::kinds::ConstraintKind::CONCENTRIC, list);
        let node = self.g_nodes[g].pattern.as_mut().expect("a pattern node");
        node.concentric = Some(concentric);
        node.word_544 &= !0xFF;
        node.bytes_560[0] = 0;
    }

    /// `DCM2_g_node::make_constraint(reference, PARALLEL, list, DCM_ALIGNMENT_ALIGN, true)` (0x6003f0) on the
    /// linear pattern node `g`. The result is the new d node. O(1).
    ///
    /// 1. The d node constructor (0x405980) with no dimension: [`Self::new_star_d_node`] makes the same node with the
    ///    bonds on `g` and `reference` at the head of `list`. The dimension data of the constructor
    ///    (`make_dimension_data`, 0x405700) gets the types of the two geometries.
    /// 2. The pp alignment of the dimension data (+72) becomes `ALIGN` (2).
    /// 3. Slot 39 (`just_constructed`, 0x412f50).
    /// 4. Slot 51 (`DCM2_d_node::initialise(false, true, false)`, 0x414740): refer to `initialise_d_node`. Its
    ///    activate counts the PARALLEL, and its `set_alignment` reads the alignment `ALIGN`.
    ///
    /// The overload 0x6003f0 does not call `DCM2_pp_alignment_handler::add_constraint`.
    pub(crate) fn make_pattern_parallel(
        &mut self,
        g: Id<GNode>,
        reference: Id<GNode>,
        list: Id<crate::model::list::NodeList<crate::system::nodes::DNode>>,
    ) -> Id<crate::system::nodes::DNode> {
        use crate::model::kinds::ConstraintKind;
        let kinds = (self.geometry(g).kind, self.geometry(reference).kind);
        let d = self.new_star_d_node(list, ConstraintKind::PARALLEL, g, reference);
        let mut data =
            crate::model::dimension::DimensionData::new(ConstraintKind::PARALLEL, false, 0.0, 0, None, Some(kinds));
        data.alignments[0] = ALIGN;
        self.d_nodes[d].data = data;
        self.just_constructed(d);
        self.initialise_d_node(d);
        d
    }

    /// `DCM2_patterned_d_node::activate(a1)` (slot 52, 0x7bda10): `count_dimension(16)` on the global data of the
    /// partition, then slot 89 (`prepare_for_resolve(a1, null, null)`, 0x7bda80) if the d node has no pattern star
    /// (+320). The function does not call the base activate: the bonds and the rows do not change. The port calls it
    /// as `activate(true)`: refer to [`Self::prepare_patterned_for_resolve`]. O(1).
    pub(crate) fn activate_patterned_d_node(&mut self, d: crate::model::arena::Id<crate::system::nodes::DNode>) {
        let p = self.partition_of_d(d);
        self.partitions[p].global_data.count_dimension(16);
        if self.d_nodes[d].star.is_none() {
            self.prepare_patterned_for_resolve(d, true);
        }
    }

    /// `DCM2_pattern_node::compute(args)` (slot 185, 0x79def0). The result is `true` for a success. O(b) in the
    /// supports.
    ///
    /// 1. Slot 187 (`restore_subgraphs`): no d node of the slice has a helper object.
    /// 2. A node that is not `RESOLVED`, a fixed or frozen node (+140 ≤ 1), or the root −1 gives `true`.
    /// 3. Slot 188 (`apply_internal`, 0x79f6e0): refer to [`Self::apply_pattern_internal`]. The result 0 gives
    ///    `false`.
    /// 4. `the_internal_compute_method(args byte 1, null)`: [`TStatus::Failed`] gives `false`.
    /// 5. Slot 186 (`restore_graph`), then the transform of the geometry (`DCM2_geometry::transform`, 0x5b4480).
    ///    With the incremental byte (2) and a transform that is not an offset identity (with the relative resolution
    ///    of the manager globals +104 and the incremental accuracy of the g2 globals +96, `movsd xmm0, [r12+60h]` at
    ///    0x79dff7), [`Self::mark_incremental`]: a pattern node is not a parametric curve or a set, thus only its bit
    ///    0 of +488 changes.
    ///
    /// The function writes no t status, and the byte 3 (`status_only`) has no effect.
    ///
    /// Pitfall: the incremental accuracy is not the angular resolution. In the `wide` model 18256, `gdb` measures
    /// 8.6e-14 for it, and the offset 2.66e-14 of the pattern value after a reset marks the node. The angular
    /// resolution (1e-11) does not, and the incremental computes of the next drags did not move the value.
    pub(crate) fn pattern_node_compute(&mut self, g: Id<GNode>, args: &crate::compute::ComputeArgs) -> bool {
        use crate::model::status::TStatus;
        let node = &self.g_nodes[g];
        if self.s_status(g) != crate::system::resolve::RESOLVED || node.fixed.0 as u32 <= 1 || node.root_number == -1 {
            return true;
        }
        if self.apply_pattern_internal(g) == TStatus::Failed {
            return false;
        }
        if self.the_internal_compute_method(g, args.transform_propagation) == TStatus::Failed {
            return false;
        }
        self.restore_graph(g);
        if args.incremental {
            let r = self.globals.resolutions;
            let t = self
                .geometry(g)
                .slots
                .read(self.globals.apply_state, r.angular, r.relative);
            if !t.am_i_offset_identity(r.relative, self.globals.incremental_accuracy) {
                self.mark_incremental(g);
            }
        }
        true
    }

    /// `DCM2_pattern_node::apply_internal()` (slot 188, 0x79f6e0). O(1).
    ///
    /// A node with no radius bond list (+176), or with an active count that is not 1, gives the status 2. A step r
    /// node that is not `RESOLVED` also gives 2. Else slot 158 of the r node ([`Self::r_effective_value`]) gives the
    /// value v, and `then_offset_1(v − pattern_value(true), false)` moves the value of the pattern.
    /// The result is slot 96 of the r node (`DCM2_v_node::value_t_status`, 0xb856d0): 2 for an r node with no
    /// variable (+128).
    ///
    /// Pitfall: `initialise_value` (slot 373, from slot 197) sets the value first. `gdb` measures the value 1.625
    /// after it in the first solve of `p4_linear_pattern`, thus the sum is `1.625 + (1.5 − 1.625)`, not
    /// `0 + (1.5 − 0)`. Refer to `linear_pattern_initialise_value`.
    pub(crate) fn apply_pattern_internal(&mut self, g: Id<GNode>) -> crate::model::status::TStatus {
        use crate::model::status::TStatus;
        let node = &self.g_nodes[g];
        let Some(list) = node.radius_bonds else {
            return TStatus::Exact;
        };
        if node.radius_bond_counts.0[0] != 1 {
            return TStatus::Exact;
        }
        let head = self.radius_bond_lists[list]
            .head()
            .expect("a radius bond list with an active count has a head");
        let r = self.radius_bonds[head].r_node;
        let k = crate::system::edit::status_slot(self.globals.apply_state.0);
        if self.r_nodes[r].s_status[k] != crate::system::resolve::RESOLVED {
            return TStatus::Exact;
        }
        let value = self.r_effective_value(r);
        let delta = value - self.pattern_value(g, true);
        self.then_offset_1(g, delta);
        TStatus::Exact
    }

    /// `DCM2_pattern_node::update_internal_geometry()` (slot 204, 0x79d9a0). `output_all_transforms` (0x634db0)
    /// calls it before the state becomes 0. O(1).
    ///
    /// 1. With bit 0 of +492 and an application value (slot 105): `pattern_set_app_supplies_value(false)` (slot 106).
    /// 2. Slot 42 of the geometry (`update_system_geometry`): if the application does not supply the value, the value
    ///    (+392) becomes `pattern_value(true)`. Then the axis (+408) becomes the direction of the present view
    ///    (`DCM2_linear_pattern`, 0x5ba1f0, normalised if the g2 globals byte +26 is 0, which the port takes as 0)
    ///    or `pattern_centre(true)` (`DCM2_circular_pattern`, 0x5b8fb0).
    pub(crate) fn update_pattern_internal_geometry(&mut self, g: Id<GNode>) {
        if self.g_nodes[g].flags_492 & 1 != 0 {
            self.geometry_mut(g)
                .pattern
                .as_mut()
                .expect("a pattern geometry")
                .app_supplies = false;
        }
        let view = self.bond_globals().view;
        let geometry = self.bond_geometry(g);
        let value = self.pattern_value(g, true);
        let axis = if geometry.kind == GeometryKind::LINEAR_PATTERN {
            geometry.pattern_direction(&view, true, true)
        } else {
            geometry.value(&view)
        };
        let data = self.geometry_mut(g).pattern.as_mut().expect("a pattern geometry");
        if !data.app_supplies {
            data.value = value;
        }
        data.axis = axis;
    }

    /// `DCM2_g_node_list::output_pattern_values()` (0x729db0) on the unknown (+56), the resolved (+72), and the
    /// unresolved (+80) list of `p`, each from its head: the callback `pattern_value_update` (frustum slot 440).
    /// O(n).
    ///
    /// A node that is not a geometry, a system node (slot 55), and a node with no application pointer give nothing.
    /// For a pattern node (the types 16 and 17): if the application does not supply the value, the callback gets
    /// `sense · pattern_value(false)`, with the sense of slot 96 (1 for a linear pattern, +424 for a circular
    /// pattern). With a value of the application, the callback comes only if the offset 1 of the transform of the
    /// last state is not zero to the tolerance. A 2D pattern node (type 25) gets [`Self::output_pattern_2d_value`].
    ///
    /// # Panics
    ///
    /// For a value of the application: task B.4.
    pub(crate) fn output_all_pattern_values(&mut self, p: crate::model::arena::Id<crate::system::Partition>) {
        let partition = &self.partitions[p];
        let lists = [partition.unknown, partition.resolved, partition.unresolved];
        for list in lists {
            self.output_pattern_values(list);
        }
    }

    /// `DCM2_g_node_list::output_pattern_values()` (0x729db0) on one list, from its head: refer to
    /// [`Self::output_all_pattern_values`]. After a node that gives its value (or that is not a pattern), the member
    /// list of a set (slot 26) gets the same function. O(n) in the nodes and the members of their sets.
    fn output_pattern_values(&mut self, list: crate::model::arena::Id<crate::model::list::NodeList<GNode>>) {
        for g in crate::model::list::nodes_of(&self.g_nodes, &self.g_lists, list) {
            let geometry = self.geometry(g);
            if geometry.is_not_geometry() || self.geometry_internal(g) || geometry.app.is_null() {
                continue;
            }
            self.output_pattern_value(g);
            if let Some(members) = self.g_nodes[g].app_set.as_deref().map(|d| d.members) {
                self.output_pattern_values(members);
            }
        }
    }

    /// The callback of one node of [`Self::output_pattern_values`]: a pattern node (the types 16 and 17), or a 2D
    /// pattern node ([`Self::output_pattern_2d_value`]). O(1).
    fn output_pattern_value(&mut self, g: Id<GNode>) {
        let geometry = self.geometry(g);
        let Some(data) = geometry.pattern else {
            self.output_pattern_2d_value(g);
            return;
        };
        assert!(
            !data.app_supplies,
            "output_pattern_values (0x729db0) with a value of the application comes with task B.4"
        );
        let sense = if geometry.kind == GeometryKind::CIRCULAR_PATTERN {
            data.int_424
        } else {
            1
        };
        let app = geometry.app;
        self.app.pattern_value_update(app, f64::from(sense) * data.value);
    }

    /// `DCM2_pattern_node::jiggle(jiggler, size, rotate)` (slot 244, 0x79f570): the value before the jiggle, then
    /// `DCM2_gm_jiggle` with the factor of the jiggler and `zero_offsets` false, then the jiggler counts one more. The
    /// result is always `true`: the function does not test the fixed state. O(1).
    ///
    /// # Panics
    ///
    /// For the byte +536 of the node: `DCM2_geometry::then_offset_1(v − pattern_value(true), false)` is not read
    /// (task B.4).
    pub(crate) fn jiggle_pattern_node(&mut self, g: Id<GNode>, jiggler: &mut Jiggler, size: f64, rotate: bool) -> bool {
        let _before = self.pattern_value(g, true);
        let factor = jiggler.factor();
        self.gm_jiggle(g, factor, size, rotate, false);
        jiggler.inc_jiggle_factor();
        let byte_536 = self.g_nodes[g].pattern.as_ref().is_some_and(|data| data.byte_536);
        assert!(
            !byte_536,
            "DCM2_geometry::then_offset_1 of the pattern jiggle (0x79f570) with the byte +536 comes with task B.4"
        );
        true
    }
}

#[cfg(test)]
mod tests {
    use d3u::geom::Vec2;
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::CIRCULAR_JIGGLE;
    use crate::model::arena::Id;
    use crate::model::kinds::ConstraintKind;
    use crate::model::list::nodes_of;
    use crate::model::view::ApplyState;
    use crate::system::System;
    use crate::system::jiggle::Jiggler;
    use crate::system::nodes::GNode;
    use crate::system::prepare::{Box2, GlobalData};
    use crate::system::test_app::{Shape, TestApp};

    /// The jiggled state of the pre-jiggle mode, with its own transform slot.
    const JIGGLED: ApplyState = ApplyState(5);

    /// A system with a linear pattern of the line 1 (`linear` true) or a circular pattern of the point 4 at (1, 2),
    /// with the value 1.5. Return the system and the pattern node.
    fn pattern(linear: bool) -> (System<TestApp>, Id<GNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s.app.shapes.insert(4, Shape::Point([1.0, 2.0]));
        let reference = s
            .add_g(AppPtr::from_addr(if linear { 1 } else { 4 }))
            .expect("the reference");
        let node = s.add_pattern(AppPtr::from_addr(10), reference).expect("a pattern");
        s.geometry_mut(node).pattern.as_mut().expect("the pattern data").value = 1.5;
        (s, node)
    }

    /// Slot 107 (0x93fc50) of the PATTERN_VALUE r node of a linear pattern compares its value with
    /// `pattern_value(true)` to the linear resolution. The r node of a circular pattern compares the two angles in
    /// the period 2π (`equal_values`, 0x79e0b0).
    #[test]
    fn the_step_of_a_pattern_is_satisfied_at_the_value_of_the_pattern() {
        use crate::system::satisfied::SatisfiedMeasure;
        for linear in [true, false] {
            let (mut s, node) = pattern(linear);
            s.app.dimensions.insert(21, (DType::PatternValue, 1.5));
            let r = s.add_r(AppPtr::from_addr(21), node).expect("a step");
            assert_eq!(s.r_satisfied_measure(r), SatisfiedMeasure::Measured);
            assert!(s.r_node_satisfied(r));
            s.globals.apply_state = JIGGLED;
            s.then_offset_1(node, 0.25);
            assert!(!s.r_node_satisfied(r), "1.75 is not the value 1.5");
            if !linear {
                s.then_offset_1(node, std::f64::consts::TAU - 0.25);
                assert!(s.r_node_satisfied(r), "1.5 + 2π is the angle 1.5");
            }
        }
    }

    #[test]
    fn the_value_of_a_state_adds_the_offset_of_its_transform() {
        let (mut s, node) = pattern(true);
        assert_eq!(s.pattern_value(node, true), 1.5);
        s.globals.apply_state = JIGGLED;
        s.then_offset_1(node, 0.25);
        assert_eq!(s.pattern_value(node, true), 1.75);
        assert_eq!(s.pattern_value(node, false), 1.5);
    }

    #[test]
    fn the_jiggle_of_a_linear_pattern_adds_the_offset_to_its_value() {
        let (mut s, node) = pattern(true);
        s.globals.apply_state = JIGGLED;
        s.jiggle_pattern_offset(node, 0.125);
        assert_eq!(s.pattern_value(node, true), 1.625);
    }

    #[test]
    fn the_jiggle_of_a_circular_pattern_scales_the_offset_by_the_resolutions() {
        let (mut s, node) = pattern(false);
        s.globals.apply_state = JIGGLED;
        let r = s.globals.resolutions;
        let md = d3u::maths::sqrt((r.linear * s.globals.linear_accuracy) / r.relative);
        let expected = ((((r.linear / (CIRCULAR_JIGGLE * r.linear)) / md) * 0.5) + 1.5) - 1.5;
        s.jiggle_pattern_offset(node, 0.5);
        assert_eq!(s.pattern_value(node, true), 1.5 + expected);
        assert!(expected > 0.0 && expected < 0.5);
    }

    #[test]
    fn the_jiggle_of_a_pattern_node_moves_it_and_counts_the_jiggler() {
        let (mut s, node) = pattern(true);
        s.globals.apply_state = JIGGLED;
        let mut jiggler = Jiggler::new(4);
        let before = jiggler;
        assert!(s.jiggle_pattern_node(node, &mut jiggler, 1.0, true));
        assert_ne!(jiggler, before, "the jiggler counts one more");
        assert!(s.pattern_value(node, true) != 1.5, "the value moved");
    }

    #[test]
    fn a_change_of_the_value_gives_the_bit_512() {
        for linear in [true, false] {
            let (mut s, node) = pattern(linear);
            s.globals.apply_state = ApplyState(0);
            assert_eq!(s.pattern_underdefined_calculate(node, 1.0e-6, 1.0e-6, JIGGLED), 0);
            s.globals.apply_state = JIGGLED;
            s.then_offset_1(node, 0.25);
            s.globals.apply_state = ApplyState(0);
            assert_eq!(s.pattern_underdefined_calculate(node, 1.0e-6, 1.0e-6, JIGGLED), 512);
            assert_eq!(s.globals.apply_state, ApplyState(0), "the state comes back");
        }
    }

    #[test]
    fn the_initialise_of_a_linear_pattern_makes_its_internal_aligned_parallel() {
        let (mut s, node) = pattern(true);
        let main = s.main;
        let reference = s.g_nodes[node].pattern.as_ref().expect("a pattern node").reference;
        s.initialise_g_node(main, node);
        let system = nodes_of(&s.d_nodes, &s.d_lists, s.partitions[main].system_dimensions);
        let [d] = system[..] else {
            panic!("one internal constraint: {system:?}");
        };
        assert_eq!(s.d_nodes[d].kind, ConstraintKind::PARALLEL);
        let ends = s.d_nodes[d].bonds.map(|h| s.bonds[h].g_node);
        assert_eq!(ends, [node, reference]);
        assert_eq!(s.d_nodes[d].data.pp_alignment(), 2);
        let data = s.geometry(node).pattern.expect("the pattern data");
        assert_eq!((data.value, data.axis), (0.0, Vec2::new(1.0, 0.0)));
        assert_eq!(s.partitions[main].global_data.parallels, 1);
        assert_eq!(
            s.partitions[main].global_data.alignments.pp, 1,
            "the free pattern node and ALIGN"
        );
    }

    #[test]
    fn the_initialise_of_a_circular_pattern_makes_its_internal_concentric() {
        let (mut s, node) = pattern(false);
        let main = s.main;
        s.geometry_mut(node)
            .pattern
            .as_mut()
            .expect("the pattern data")
            .word_428 = 0x101;
        s.initialise_g_node(main, node);
        let data = *s.g_nodes[node].pattern.as_deref().expect("a pattern node");
        let d = data.concentric.expect("the CONCENTRIC at +568");
        assert_eq!(s.d_nodes[d].kind, ConstraintKind::CONCENTRIC);
        assert_eq!(s.d_nodes[d].bonds.map(|h| s.bonds[h].g_node), [node, data.reference]);
        let geometry = s.geometry(node).pattern.expect("the pattern data");
        assert_eq!(
            (geometry.int_424, geometry.word_428, geometry.axis),
            (1, 0, Vec2::new(1.0, 2.0))
        );
    }

    #[test]
    fn the_output_writes_the_value_of_the_state_and_sends_it_to_the_application() {
        let (mut s, node) = pattern(true);
        s.globals.apply_state = JIGGLED;
        s.then_offset_1(node, 0.5);
        s.update_pattern_internal_geometry(node);
        assert_eq!(s.geometry(node).pattern.map(|data| data.value), Some(2.0));
        let main = s.main;
        let _ = s.app.take_log();
        s.output_all_pattern_values(main);
        assert_eq!(s.app.take_log(), ["pattern_value_update(10, 2)"]);
    }

    #[test]
    fn the_activate_of_a_patterned_dimension_makes_the_pattern_star() {
        let (mut s, node) = pattern(true);
        s.app.shapes.insert(2, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(3, Shape::Point([3.0, 0.5]));
        s.app.dimensions.insert(20, (DType::Patterned, 0.0));
        s.app.multipliers.insert(20, 2);
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("the point 2");
        let g3 = s.add_g(AppPtr::from_addr(3)).expect("the point 3");
        let d = s
            .add_d3(AppPtr::from_addr(20), g2, g3, node)
            .expect("a patterned dimension");
        s.activate(d);
        let star = s.d_nodes[d].star.expect("the pattern star");
        s.activate(d);
        assert_eq!(s.d_nodes[d].star, Some(star), "a second activate keeps the star");
        assert_eq!(s.partitions[s.main].global_data.patterned, 2);
    }

    #[test]
    fn the_counts_and_the_box_know_the_two_pattern_types() {
        let mut data = GlobalData::default();
        data.count_geometry(crate::model::kinds::GeometryKind::LINEAR_PATTERN);
        data.count_geometry(crate::model::kinds::GeometryKind::CIRCULAR_PATTERN);
        assert_eq!((data.linear_patterns, data.circular_patterns), (1, 1));
        let (s, node) = pattern(false);
        let mut b = Box2::UNSET;
        s.box_node(node, &mut b);
        assert_eq!(b, {
            let mut centre = Box2::UNSET;
            centre.add(Vec2::new(1.0, 2.0));
            centre
        });
        let (s, node) = pattern(true);
        let mut b = Box2::UNSET;
        s.box_node(node, &mut b);
        assert_eq!(b, Box2::UNSET, "a linear pattern adds nothing");
    }
}
