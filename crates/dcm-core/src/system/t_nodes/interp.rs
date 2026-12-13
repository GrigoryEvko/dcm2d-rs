//! The t node of an interpolation condition (task C.1pr): `DCM2_ic_node::process_t_interp_g_coi` (0x620fa0) and the
//! `DCM2_ic_t_node` (0x270 bytes, vtable 0xe2a120, constructor 0xb04040).
//!
//! A `DCM2_ic_t_node` is a `DCM2_t_node` on the COINCIDENT bond of a `G_COI` condition of a spline (+528), with the
//! condition at +592 and the parameter of the condition at +616. `gdb` read the vtable: it differs from the vtable of
//! `DCM2_t_node` (0xe288f0) only in the slots 0 and 1 (the destructors), 207, 380, and 383
//! (`numerical_compute_succeeded`, empty), 358 and 363 (the export), 368 and 369 (`parameter_value`), 371, 373, and
//! 374 (`set_value`, empty), 375 (`value_from_h`), 378 (`update_frozen_value`), 381 (`discon_side`), 382 (`value`),
//! and 384 (`ic_t_node`). The port keeps one t node type and selects these slots by [`TNodeKind::Interp`].

use dcm_frustum::app::Application;

use super::{TNodeData, TNodeKind};
use crate::model::arena::Id;
use crate::system::System;
use crate::system::nodes::{Bond, GNode};

/// The `DCM_bs_rigidity` of a scalable spline (node data +36): `DCM2_spline_g_node_data::scalable` (0x628610)
const SCALABLE_SPLINE: i32 = 1;

impl<F: Application> System<F> {
    /// `DCM2_ic_node::process_t_interp_g_coi()` (0x620fa0) of the condition `i` of the spline `g`, with `h` the first
    /// bond (on the spline) of the COINCIDENT of the condition (+176). O(1), plus the initialise of the t node.
    ///
    /// 1. A spline that slot 25 of its node data gives as effectively rigid (`effectively_rigid`, 0x989700: the
    ///    rigidity +36 is 0, the spline is fixed, or it is in a rigid set), or that slot 26 gives as scalable (the
    ///    rigidity 1), gets no t node.
    /// 2. With t the parameter of the condition (+72), the limits (lo, hi) of the spline (slot 66), and the parametric
    ///    accuracy a (slot 187): the fixed state F is 1 if the spline has no limits or lo + a ≤ t ≤ hi − a (two
    ///    `comisd`), and if the `effective_parameterisation` (0x9986e0) is not 0. Else F is 0.
    /// 3. The constructor `DCM2_ic_t_node(globals, global data, ic, F, h, unknown_list)` (0xb04040,
    ///    [`Self::new_ic_t_node`]), which the condition keeps (+184).
    /// 4. `DCM2_t_node::initialise_internal` (0xafed10): +32 of the geometry becomes 0, slot 194
    ///    ([`Self::initialise_t_node`], with the t star of `h`), and slot 197
    ///    ([`Self::t_initialise_after_constraints`]: the start value becomes the parameter of the condition).
    ///
    /// # Panics
    ///
    /// For the panics of the initialise of the t node.
    pub(crate) fn process_t_interp_g_coi(&mut self, g: Id<GNode>, i: usize, h: Id<Bond>) {
        let spline = self.spline(g);
        let effectively_rigid = spline.rigidity == 0
            || self.g_nodes[g].fixed == crate::system::nodes::FixedState::FIXED
            || self.in_rigid_set(g);
        if effectively_rigid || spline.rigidity == SCALABLE_SPLINE {
            return;
        }
        let t = spline.conditions[i].parameter;
        let limits = spline.limits;
        let accuracy = limits.accuracy(self.globals.resolutions.relative);
        let inside = crate::branch::jbe(accuracy + limits.lo, t) && crate::branch::jbe(t, limits.hi - accuracy);
        let fixed_state = i32::from((!limits.limited || inside) && spline.parameterisation != 0);
        let node = self.new_ic_t_node(g, i, fixed_state, h);
        self.spline_mut(g).conditions[i].t_node = Some(node);
        let p = self.partition_of(node);
        self.geometry_mut(node).internal = true;
        self.initialise_t_node(p, node);
        self.t_initialise_after_constraints(node);
    }

    /// The constructor `DCM2_ic_t_node(globals, global data, ic, a4, h, list)` (0xb04040) of the condition `i` of the
    /// spline `g` on the bond `h`, in the partition of the spline. The result is the t node. O(1).
    ///
    /// 1. The g node constructor of the type 27 ([`Self::new_t_g_node`]) with the fields of `DCM2_t_node` (0, and −1.0
    ///    at +568), the bond `h` at +528, the condition at +592, and its parameter t at +616.
    /// 2. `set_start_value(t)` of the scalar freedom. With no bond of a t d node (+600), slot 30 of the help object of
    ///    the dim end of `h` (`DCM2_help_parameter::set_value(t)`, 0x61a7e0) in the present apply state.
    /// 3. The byte +544 becomes 1 (the value is set), and +32 and +40 of the geometry become 0.
    /// 4. With `a4` 0, the inline body of `DCM2_t_node::fix` ([`Self::fix_t_node`]): the node is internal (a system
    ///    node), thus `set_fixed_state(0, 5)` and the lock of the help object (+28 = 1).
    /// 5. `h` gets the node at +80.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::fix_t_node`].
    fn new_ic_t_node(&mut self, g: Id<GNode>, i: usize, a4: i32, h: Id<Bond>) -> Id<GNode> {
        let t = self.spline(g).conditions[i].parameter;
        let p = self.partition_of(g);
        let mut data = TNodeData::new(TNodeKind::Interp);
        data.bond = Some(h);
        data.interp_condition = Some((g, i));
        data.interp_start = t;
        data.start = t;
        let node = self.new_t_g_node(p, data);
        if let Some((d, end)) = self.t_dim_end(node) {
            let state = self.globals.apply_state;
            if let Some(e) = self.d_nodes[d].data.parameters[end].as_mut() {
                e.help.set_value(state, t);
            }
        }
        self.g_nodes[node]
            .t_node
            .as_deref_mut()
            .expect("a t node has its data")
            .value_set = true;
        let geometry = self.geometry_mut(node);
        geometry.internal = true;
        geometry.app = dcm_types::AppPtr::NULL;
        if a4 == 0 {
            self.fix_t_node(node);
        }
        self.bonds[h].t_node = Some(node);
        node
    }

    /// The parameter of the condition of an ic t node `t` (`DCM2_ic_node::parameter`, 0x61ffe0, of +592): slot 382
    /// (`DCM2_ic_t_node::value`, 0xafe130) and slot 368 (`parameter_value`, 0xafe550). `None` for another t node.
    /// O(m) in the m conditions of the spline.
    #[must_use]
    pub(crate) fn ic_t_value(&self, t: Id<GNode>) -> Option<f64> {
        let data = self.g_nodes[t].t_node.as_deref()?;
        if data.kind != TNodeKind::Interp {
            return None;
        }
        let (g, i) = data.interp_condition.expect("an ic t node has its condition (+592)");
        Some(self.spline(g).conditions[i].parameter)
    }

    /// `DCM2_ic_t_node::update_frozen_value(a1)` (slot 378, 0xb01530) of the ic t node `t`, which
    /// `DCM2_ic_node::set_parameter` (0x6227b0) calls with the new parameter. O(1).
    ///
    /// A fixed node (+140 is 0) with `a1` equal to its parameter at the constructor (+616, `ucomisd`) does not
    /// change. A fixed node with another `a1` asks `parameters_within_resolution` of its curve, and does not read the
    /// result: the port does not ask it. Then the help object of the dim end of the bond (+528) gets
    /// `set_value(a1)` (slot 30).
    pub(crate) fn ic_t_update_frozen_value(&mut self, t: Id<GNode>, a1: f64) {
        let data = self.g_nodes[t].t_node.as_deref().expect("a t node has its data");
        #[allow(clippy::float_cmp)]
        let same = data.interp_start == a1;
        if self.g_nodes[t].fixed == crate::system::nodes::FixedState::FIXED && same {
            return;
        }
        if data.bond.is_none() {
            return;
        }
        if let Some((d, end)) = self.t_dim_end(t) {
            let state = self.globals.apply_state;
            if let Some(e) = self.d_nodes[d].data.parameters[end].as_mut() {
                e.help.set_value(state, a1);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;

    use super::super::{TNodeData, TNodeKind};
    use crate::model::view::ApplyState;
    use crate::system::System;
    use crate::system::spline::SplineInput;
    use crate::system::spline::bits::{CP_G_NODES, KNOT_VECTOR};
    use crate::system::spline_interp::{G_COI, InterpCondition};
    use crate::system::test_app::{Shape, TestApp};

    /// The cubic knots of a spline with two clamped ends
    const CLAMPED: [f64; 8] = [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];

    /// The slots 368, 381, and 382 of a `DCM2_ic_t_node` (0xafe550, 0xafdcf0, 0xafe130) read the condition: the value
    /// is the parameter of the condition (+72), not the start value of the scalar freedom, and the side is 2.
    /// `DCM2_ic_node::set_parameter` (0x6227b0) changes the value.
    #[test]
    fn the_value_of_an_ic_t_node_is_the_parameter_of_its_condition() {
        let mut app = TestApp::default();
        for (i, p) in [[0.0, 0.0], [1.0, 2.0], [3.0, 2.0], [4.0, 0.0]].iter().enumerate() {
            app.shapes.insert(i + 1, Shape::Point(*p));
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let points: Vec<_> = (1..=4)
            .map(|i| s.add_g(AppPtr::from_addr(i)).expect("a point"))
            .collect();
        let cp: Vec<_> = points.iter().copied().map(Some).collect();
        let data = SplineInput {
            mask: 0x3c7,
            given: KNOT_VECTOR | CP_G_NODES,
            rigidity: 3,
            degree: 3,
            cp_n: 4,
            knots: &CLAMPED,
            cp_g_nodes: &cp,
            ..SplineInput::default()
        };
        let g = s.add_spline_g(AppPtr::from_addr(5), &data).node.expect("a spline");
        s.spline_mut(g).conditions = vec![InterpCondition {
            parameter: 0.4,
            ..InterpCondition::new(0, G_COI)
        }];
        let p = s.partition_of(g);
        let mut t = TNodeData::new(TNodeKind::Interp);
        t.interp_condition = Some((g, 0));
        t.start = 0.25;
        let node = s.new_t_g_node(p, t);
        s.spline_mut(g).conditions[0].t_node = Some(node);
        assert_eq!(s.ic_t_value(node).map(f64::to_bits), Some(0.4_f64.to_bits()));
        assert_eq!(s.t_value(node).to_bits(), 0.4_f64.to_bits());
        assert_eq!(s.t_discon_side_slot(node), 2);
        s.set_ic_parameter(g, 0, 0.6);
        assert_eq!(s.t_value(node).to_bits(), 0.6_f64.to_bits());
        assert_eq!(s.t_parameter_value(node, ApplyState(0)).to_bits(), 0.6_f64.to_bits());
    }
}
