//! The level of a variable circle with the code 6 in GEN of `resolve_level` (task B.5): the path at 0x9168d1 thru
//! 0x91697c and 0x916f89 (the decompiled lines 985 to 1064, notes section 114.3).

use dcm_frustum::app::Application;

use super::{End, not_in_slice};
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::system::System;
use crate::system::nodes::GNode;

/// The level 2 of `resolve_level` (the exit 0x914cd0, `LABEL_116`).
const LEVEL_2: i32 = 2;

impl<F: Application> System<F> {
    /// `true` if GEN of `resolve_level` takes the path of a variable circle set (0x914de8 thru 0x914e11 and 0x9168d1
    /// thru 0x9168f7) for the node `g` in a partition of the mode `mode`. O(1).
    ///
    /// In the mode 0 with the set bond type 1 (+292), the code goes to 0x916981. That path calls `a_variable_circle`
    /// for the code 6, but it does not read the result, and it goes back to 0x914e17. Else the code 6 goes to
    /// 0x9168d1, and only a variable circle takes the path. The other nodes go back to 0x914e17.
    pub(super) fn takes_variable_circle_set_path(&self, g: Id<GNode>, mode: i32) -> bool {
        let node = &self.g_nodes[g];
        if mode == 0 && node.set_bond_type == 1 {
            return false;
        }
        node.resolvable_type == 6 && self.a_variable_circle(g)
    }

    /// The level of a variable circle g with the code 6 and the two support ends `e1` and `e2` (0x9168fd thru
    /// 0x91697c and 0x916f89). O(n²) in the supports, as `DCM2_find_bonds_between_rigid_supports`. Only the steps
    /// that the port does not have read g, thus the function has no argument for it.
    ///
    /// Measured with `gdb` in the generated CAD model of the seed 4: the original gets to 0x9168d1 26 times with the
    /// code 6, and the byte +19 is 0 each time.
    ///
    /// 1. With the manager globals byte +19 ("use best code") clear: 2 (0x916909).
    /// 2. With the g2 globals byte +8 (correct s indices): `level_0_tangent_supports(g, h1, h2)` (0x91692c). If
    ///    it is `false`, or if `DCM2_geometries_coincident` of the two partners is `true`, the level is 2. Else
    ///    `set_s_index(4)` and the level 1.
    /// 3. Else the d nodes B of `DCM2_find_bonds_between_rigid_supports(o1, o2, g1, g2)`, with o1 and o2 the own
    ///    ends of the two bonds. The loop reads B from the top, and skips a d node with a variable (d +128) or an
    ///    internal equal dimension. For a `TANGENT` d node, the step 2 runs with that d node. The level is 2 at the
    ///    end of B.
    ///
    /// # Panics
    ///
    /// For the byte +19 set, with the byte +8 set or with a `TANGENT` in B: `level_0_tangent_supports` (0x913c00)
    /// is not ported (task G.7).
    pub(super) fn variable_circle_set_level(&self, e1: End, e2: End) -> i32 {
        if !self.globals.use_best_code {
            return LEVEL_2;
        }
        if self.globals.correct_s_indices_required {
            not_in_slice(
                "level_0_tangent_supports of the variable circle set path of resolve_level",
                0x91_692c,
                "G.7",
            );
        }
        let (_, b) = self.find_bonds_between_rigid_supports(self.own_end(e1), self.own_end(e2), e1.other, e2.other);
        if self
            .read_bonds_between_supports(&b)
            .iter()
            .any(|&d| self.d_nodes[d].kind == ConstraintKind::TANGENT)
        {
            not_in_slice(
                "level_0_tangent_supports of a TANGENT of the variable circle set path of resolve_level",
                0x91_6f89,
                "G.7",
            );
        }
        LEVEL_2
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::super::End;
    use crate::system::System;
    use crate::system::test_app::{Shape, TestApp};

    /// A circle with no radius and two DISTANCE bonds to the points 2 and 3. The node of the circle gets the code 6.
    #[test]
    fn a_variable_circle_set_with_the_byte_19_clear_has_the_level_2() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Circle([0.0, 0.0], 1.0));
        s.app.shapes.insert(2, Shape::Point([3.0, 0.0]));
        s.app.shapes.insert(3, Shape::Point([0.0, 3.0]));
        let [c, p, q] = [1, 2, 3].map(|a| s.add_g(AppPtr::from_addr(a)).expect("add_g gives a node"));
        s.app.dimensions.insert(10, (DType::Distance, 1.0));
        s.app.dimensions.insert(11, (DType::Distance, 1.0));
        let d1 = s.add_d(AppPtr::from_addr(10), c, p).expect("add_d gives a node");
        let d2 = s.add_d(AppPtr::from_addr(11), c, q).expect("add_d gives a node");
        s.g_nodes[c].bond_counts.0[0] = 2;
        assert!(s.a_variable_circle(c));
        assert!(!s.takes_variable_circle_set_path(c, 0));
        s.g_nodes[c].resolvable_type = 6;
        assert!(s.takes_variable_circle_set_path(c, 0));
        assert!(s.takes_variable_circle_set_path(c, 4));
        // The mode 0 with the set bond type 1 goes back to 0x914e17.
        s.g_nodes[c].set_bond_type = 1;
        assert!(!s.takes_variable_circle_set_path(c, 0));
        assert!(s.takes_variable_circle_set_path(c, 4));
        let (e1, e2) = (End { d: d1, other: p }, End { d: d2, other: q });
        assert_eq!(s.variable_circle_set_level(e1, e2), 2);
    }
}
