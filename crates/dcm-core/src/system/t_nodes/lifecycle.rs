//! The initialise and the activate of the t nodes and of the t d nodes (task C.1ml).

use dcm_frustum::app::Application;

use super::TDKind;
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::status::NodeStatus;
use crate::system::nodes::{DNode, GNode};
use crate::system::star::StarKind;
use crate::system::{Partition, System};

impl<F: Application> System<F> {
    /// `DCM2_t_node::initialise()` (slot 194, 0xb02580) of the t node `g` in the partition `p`. O(1).
    ///
    /// 1. The bytes +544 and +545 (the start value is set), +564, and the dword +580 become 0.
    /// 2. Slot 27 of the geometry: `DCM2_scalar_freedom::reset_transform(false)` (0x599a60).
    /// 3. A node whose value comes from its bond (slot 375) locks the help object of the dim end of the bond if the node
    ///    is not free (+28 = 1), else it unlocks it (+28 = 0).
    /// 4. The base `DCM2_g_node::initialise` (0x5fa9b0, [`Self::initialise_base_g_node`]).
    /// 5. Slot 195 (`DCM2_t_node::activate`, 0xafefb0, inline): the global data count +152 for a fixed node (+140 is
    ///    0), else +148. The port keeps the sum of the two counts. A node with a bond (+528) gets its t star
    ///    (`construct_t_star`, 0xafed40).
    ///
    /// # Panics
    ///
    /// For a node with a bond: the dim end of the bond (step 3) and the t star (step 5) have no port.
    pub(crate) fn initialise_t_node(&mut self, p: Id<Partition>, g: Id<GNode>) {
        let (state, undone) = (self.globals.apply_state, self.globals.prepare_undone);
        let epsilon = self.globals.resolutions.relative;
        let data = self.g_nodes[g].t_node.as_deref_mut().expect("a t node has its data");
        data.value_set = false;
        let undo_for_dynamic = data.undo_for_dynamic;
        crate::model::scalar_freedom::reset_transform(
            &mut data.transforms,
            state,
            false,
            undo_for_dynamic,
            undone,
            epsilon,
        );
        if data.bond.is_some() {
            super::t_node_stop(
                "DCM2_t_node::initialise of a t node with a bond (the dim end and construct_t_star)",
                0xb0_2580,
            );
        }
        self.initialise_base_g_node(p, g);
        // A fixed node (+140 is 0) counts at +152, and each other node at +148: the port keeps the sum.
        self.partitions[p].global_data.t_nodes += 1;
    }

    /// `DCM2_t_equal_derivative_d_node::set_alignment(null)` (slot 258, 0xaf59a0) of the t d node `d`. O(1).
    ///
    /// The ed alignment of the dimension data (its slot, `ed_alignment`). The value 2 takes `current_alignment`
    /// (0xaf56f0, [`Self::t_current_alignment`]). The result 0 sets the flag 0x10 of the data (+120), and each other
    /// result clears it.
    pub(crate) fn t_equal_derivative_set_alignment(&mut self, d: Id<DNode>) {
        let mut a = self.d_nodes[d].data.alignments[1];
        if a == 2 {
            a = i32::from(self.t_current_alignment(d));
        }
        let data = &mut self.d_nodes[d].data;
        if a == 0 {
            data.flags |= crate::model::dimension::flags::MEASURED_SIDE;
        } else {
            data.flags &= !crate::model::dimension::flags::MEASURED_SIDE;
        }
    }

    /// Slot 52 (`activate(a1)`) of the t d node `d`: [`Self::activate_t_curve_length`] for a
    /// `DCM2_t_curve_length_d_node`. O(1).
    ///
    /// # Panics
    ///
    /// For a `DCM2_t_equal_derivative_d_node`: its `activate` (0xaf70b0, the scalar value g node and the ted stars)
    /// has no port.
    pub(crate) fn activate_t_d_node(&mut self, d: Id<DNode>) {
        let kind = self.d_nodes[d].t_d.expect("a t d node has its class").kind;
        match kind {
            TDKind::CurveLength => self.activate_t_curve_length(d),
            TDKind::EqualDerivative => super::t_node_stop(
                "DCM2_t_equal_derivative_d_node::activate (the scalar value g node and the ted stars)",
                0xaf_70b0,
            ),
        }
    }

    /// `DCM2_t_curve_length_d_node::activate(a1)` (slot 52, 0xaf1fd0) of the t d node `d`. O(1).
    ///
    /// 1. `count_dimension(25)` of the global data.
    /// 2. The tcl star: `DCM2_tcl_star(globals, global data, d, unknown_list)` (0xaec740), a star g node
    ///    ([`Self::new_star_g_node`]) with `d` at +552, goes to +328 of `d`.
    /// 3. Three `DCM2_tcl_star_d_node(g, star, system_dimension_list)` (0xaec4a0): star d nodes of the type 25
    ///    ([`Self::new_star_d_node`]) on `tact` (the t node of the first bond), on `toth` (the t node of the second
    ///    bond), and on the curve (+312), then `set_star` (0x9ccec0).
    /// 4. Slot 194 of the star: the base `DCM2_g_node::initialise` (0x5fa9b0, [`Self::initialise_g_node`]).
    /// 5. Slot 39 of each star d node: the base `just_constructed` (0x412f50). Then slot 51 of each:
    ///    `DCM2_star_d_node::initialise(false, a1, false)` (0x9cca40, [`Self::initialise_star_d_node`]).
    /// 6. Slot 58 of `d`: the base `DCM2_d_node::prune(14)` (0x4145f0). The d node has no helper object (+288), and
    ///    its bonds have no t node (+80), thus that is `prune_without_t_nodes(14)` (0x4144f0).
    ///
    /// # Panics
    ///
    /// For a d node with a variable (+128): `DCM2_variable_g_node::replace_variable_v` has no port.
    pub(crate) fn activate_t_curve_length(&mut self, d: Id<DNode>) {
        let p = self.partition_of_d(d);
        self.partitions[p]
            .global_data
            .count_dimension(ConstraintKind::CURVE_LENGTH.0);
        let star = self.new_star_g_node(p, StarKind::TCurveLength, d);
        if let Some(class) = self.d_nodes[d].t_d.as_mut() {
            class.tcl_star = Some(star);
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        let curve = self.d_nodes[d].extra[0].expect("a t curve length d node has its curve at +312");
        let ends = [self.bonds[h1].g_node, self.bonds[h2].g_node, curve];
        let list = self.partitions[p].system_dimensions;
        let stars = ends.map(|g| self.new_star_d_node(list, ConstraintKind::CURVE_LENGTH, g, star));
        self.g_nodes[star].star.as_mut().expect("the star has its data").d_nodes = stars.map(Some);
        self.initialise_g_node(p, star);
        for x in stars {
            self.just_constructed(x);
        }
        for x in stars {
            self.initialise_star_d_node(x, true);
        }
        assert!(
            !self.dimension_variables.contains_key(&d),
            "DCM2_variable_g_node::replace_variable_v of DCM2_t_curve_length_d_node::activate (0xaf1fd0) comes with \
             task C.1ml"
        );
        let _ = self.prune_without_t_nodes(d, NodeStatus::Pruned);
    }
}
