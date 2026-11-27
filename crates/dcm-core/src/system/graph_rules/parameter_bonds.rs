//! The prune of a d node with a fixed parameter: `DCM2_d_node::prune_fixed_parameter_bonds` (0x4077d0, and its part
//! 0x401270) and `DCM2_d_node::prune_without_equal_parameter` (0x407e00).
//!
//! `DCM2_p_node::initialise_before_preprocess` (0x858500) of a fixed p node makes a PARAMETER_VALUE d node and sets
//! the bit 0x20 of +296 of the d node of the p node. A prune of that d node then also prunes the PARAMETER_VALUE d
//! node. `gdb` measured this in `b3_comsol_spline`: the prune of each implied COINCIDENT of the spline (the type 6,
//! +296 = 0x30) calls slot 58 with the status 14 on its PARAMETER_VALUE d node (the type 46, +296 = 0), from
//! 0x401343.

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::status::NodeStatus;
use crate::system::System;
use crate::system::nodes::DNode;

/// The bit of d node +296 for the equal parameter bonds (`prune_equal_parameter_bonds`, 0x4078c0).
const D_EQUAL_PARAMETER: u32 = 0x40;

impl<F: Application> System<F> {
    /// `DCM2_d_node::prune_without_equal_parameter(status)` (0x407e00) of the d node `d`: slot 58 with the bit 0x40 of
    /// +296 clear during the call, and then the bit as before. The result is the result of slot 58. O(1), plus the
    /// moves of the bonds.
    ///
    /// Slot 58 of a d node with no t node (+288 null) is `DCM2_d_node::prune` (0x4145f0), measured for the COINCIDENT
    /// of `b3_comsol_spline`. That function calls [`Self::prune_without_t_nodes`] and then
    /// `in_parallel_with_dependence` (0x408ab0), which only reads nodes. Its result acts only on the t nodes of the two
    /// bonds (+80), which the port does not have.
    pub(crate) fn prune_without_equal_parameter(&mut self, d: Id<DNode>, status: NodeStatus) -> bool {
        let equal = self.d_nodes[d].flags & D_EQUAL_PARAMETER;
        self.d_nodes[d].flags &= !D_EQUAL_PARAMETER;
        let result = self.prune_without_t_nodes(d, status);
        self.d_nodes[d].flags |= equal;
        result
    }

    /// `DCM2_d_node::prune_fixed_parameter_bonds()` (0x4077d0, the part 0x401270) of the d node `d`, which
    /// [`Self::prune_without_t_nodes`] calls for the bit 0x20 of +296. O(1), plus the moves of the bonds.
    ///
    /// `DCM2_d_node::find_pnodes` (0x8564b0) gives the p node of the first bond (+120) and of its pair (+64), with
    /// `DCM2_g_node::parameter_node`. For each p node whose bond (+112) is a bond of `d`, the PARAMETER_VALUE d node
    /// of its parameter bond (+120) gets slot 58 with the status 14 (`PRUNED`), if its status is not 14.
    pub(crate) fn prune_fixed_parameter_bonds(&mut self, d: Id<DNode>) {
        let h1 = self.d_nodes[d].bonds[0];
        let h2 = self.bonds[h1].pair.expect("a bond of a d node has a pair");
        let p_nodes = [h1, h2].map(|h| self.p_nodes.by_bond.get(&h).copied());
        for p in p_nodes.into_iter().flatten() {
            let node = &self.p_nodes.nodes[p];
            if self.bonds[node.bond].d_node != d {
                continue;
            }
            let Some(parameter) = node.parameter_bond else {
                continue;
            };
            let value = self.bonds[parameter].d_node;
            if self.d_status(value) != NodeStatus::Pruned as i32 {
                self.prune_without_t_nodes(value, NodeStatus::Pruned);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::model::kinds::ConstraintKind;
    use crate::model::status::NodeStatus;
    use crate::system::System;
    use crate::system::nodes::DNode;
    use crate::system::test_app::{Shape, TestApp};

    /// The COINCIDENT 10 between the point 2 and the ellipse 1, with a fixed p node on the bond of the ellipse
    /// (`make_fixed_parameter`). Return the system, the COINCIDENT, and its PARAMETER_VALUE d node.
    fn fixed_end() -> (System<TestApp>, Id<DNode>, Id<DNode>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 3.0, 2.0));
        app.shapes.insert(2, Shape::Point([0.0, 2.0]));
        app.dimensions.insert(10, (DType::Coincident, 0.0));
        app.help_parameters.borrow_mut().insert((10, 1), 1.5);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let ellipse = s.add_g(AppPtr::from_addr(1)).expect("an ellipse");
        let point = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let coincident = s.add_d(AppPtr::from_addr(10), point, ellipse).expect("a coincident");
        let h = s.d_nodes[coincident].bonds[1];
        let pn = s.make_fixed_parameter(h, 0);
        let value = s.bonds[s.p_nodes.nodes[pn].parameter_bond.expect("a parameter bond")].d_node;
        assert_eq!(s.d_nodes[value].kind, ConstraintKind::PARAMETER_VALUE);
        assert_eq!(s.d_nodes[coincident].flags & 0x20, 0x20);
        (s, coincident, value)
    }

    #[test]
    fn the_prune_of_a_fixed_parameter_end_also_prunes_its_parameter_value() {
        let (mut s, coincident, value) = fixed_end();
        s.d_nodes[coincident].flags |= 0x40;
        assert!(s.prune_without_equal_parameter(coincident, NodeStatus::Pruned));
        assert_eq!(s.d_nodes[coincident].flags & 0x60, 0x60, "the bit 0x40 comes back");
        for d in [coincident, value] {
            assert_eq!(s.d_status(d), NodeStatus::Pruned as i32);
            assert!(s.d_nodes[d].bonds.iter().all(|&h| s.bonds[h].passive));
        }
    }

    #[test]
    fn a_pruned_parameter_value_does_not_get_the_prune_again() {
        let (mut s, coincident, value) = fixed_end();
        s.set_d_status(value, NodeStatus::Pruned as i32);
        s.prune_fixed_parameter_bonds(coincident);
        assert!(s.d_nodes[value].bonds.iter().all(|&h| !s.bonds[h].passive));
        s.set_d_status(value, 0);
        s.prune_fixed_parameter_bonds(coincident);
        assert!(s.d_nodes[value].bonds.iter().all(|&h| s.bonds[h].passive));
        assert!(
            s.d_nodes[coincident].bonds.iter().all(|&h| !s.bonds[h].passive),
            "only the parameter value changes"
        );
    }
}
