//! `DCM2_subdiagram::well_defined()` (0xaae150) and the two steps of `set_solved_statuses` (0xb4ca80) that read the
//! numeric computing object of a node.
//!
//! The scenario `k2_over_defined_point` measures four calls of `well_defined` with `gdb`, from 0xb4cfc0 in
//! `set_solved_statuses`: one for each of the free points 6 and 5 in each of the two solves. The subdiagram has no
//! fixed neighbour and +361 is 0. The first call reads the state 2 of the constructor, writes 1, and gives 0. The
//! next calls read 1 and give 0. Thus the points keep the status 13 (under defined).

use dcm_frustum::app::Application;

use super::subdiagram::Subdiagram;
use crate::model::arena::Id;
use crate::system::System;
use crate::system::nodes::GNode;

/// The type bits that are not a geometry (0xA703800).
const NOT_GEOMETRY: u32 = 0x0A70_3800;

/// The internal status `WELL_DEF`.
const WELL_DEF: i32 = 12;

/// The internal status `UNDER_DEF`.
const UNDER_DEF: i32 = 13;

/// The state +352 of a subdiagram after `well_defined` with the result `true`.
const WELL_DEFINED: i32 = 0;

/// The state +352 of a subdiagram after `well_defined` with the result `false`.
const NOT_WELL_DEFINED: i32 = 1;

/// The state +352 that the constructor of a subdiagram (0xabd7d0) writes.
const NOT_KNOWN: i32 = 2;

impl<F: Application> System<F> {
    /// `DCM2_subdiagram::well_defined()` (0xaae150): `true` if the members of the subdiagram are well defined. The
    /// state +352 keeps the result. O(1) in the measured path.
    ///
    /// 1. The state 0 gives `true`, and the state 1 gives `false`.
    /// 2. In the state 2, the result is `false` and the state becomes 1, unless +361 is set, the subdiagram has more
    ///    than two fixed neighbours (+80), and +370 is clear.
    /// 3. In that case, a v record that is not slot 75 (+600), is slot 82 (+656), and is `required(0)`, or a fixed
    ///    neighbour with +140 above 1 and a status other than 12, also gives `false` and the state 1. Else the state
    ///    becomes 0, and the result is +361.
    ///
    /// # Panics
    ///
    /// For the loops of step 3 (task N.7), and for a state other than 0, 1, and 2.
    pub fn subdiagram_well_defined(&self, s: &mut Subdiagram) -> bool {
        match s.well_defined_state {
            WELL_DEFINED => return true,
            NOT_KNOWN => {}
            state => {
                // The original gives 0 for each state other than 0 and 2. Only 0, 1, and 2 occur.
                assert!(
                    state == NOT_WELL_DEFINED,
                    "the state {state} of well_defined (0xaae150) does not occur"
                );
                return false;
            }
        }
        assert!(
            !(s.well_defined && s.fixed.len() > 2 && !s.flag_370),
            "the loops of the v records and the fixed neighbours in well_defined (0xaae150) come with task N.7"
        );
        s.well_defined_state = NOT_WELL_DEFINED;
        false
    }

    /// The two steps of `set_solved_statuses` (0xb4ca80, the decompiled lines 153 thru 190) that read the computing
    /// object (+304) of a node of the resolved list, in this order. O(n) in the nodes.
    ///
    /// 1. For each node: a free geometry node (+140 more than 1) with the internal status 13 asks slot 110 of its
    ///    computing object. Only `DCM2_numerical_g_node` overrides that slot (0x35d660, measured in the vtables of the
    ///    chain g node, the resolved set, and the numeric node): [`Self::subdiagram_well_defined`]. A `true` result
    ///    gives the status 12 and +508 = 0.
    /// 2. For each node: `DCM2_g_node::group_status_correction_1` (0x5f9b80) acts only on a circle (types 2 and 12)
    ///    with the status 12, a computing object for which slot 124 (`numerical_g_node`) is not null, and +140 not 0.
    ///
    /// # Panics
    ///
    /// For a `true` result of `well_defined`, which writes the field +508 that the port does not keep, and for the
    /// correction of a circle, which needs `make_under_defined` (task N.7).
    pub fn numeric_status_corrections(&mut self, nodes: &[Id<GNode>]) {
        for &g in nodes {
            let Some(c) = self.numeric_computing_object(g) else {
                continue;
            };
            let node = &self.g_nodes[g];
            if self.geometry(g).type_bit & NOT_GEOMETRY != 0 || matches!(node.fixed.0, 0 | 1) {
                continue;
            }
            if self.s_status(g) != UNDER_DEF {
                continue;
            }
            let mut s = self.g_nodes[c]
                .subdiagram
                .take()
                .expect("a numeric computing object has a subdiagram");
            let well_defined = self.subdiagram_well_defined(&mut s);
            self.g_nodes[c].subdiagram = Some(s);
            assert!(
                !well_defined,
                "the status 12 after DCM2_subdiagram::well_defined (0xaae150) in set_solved_statuses (0xb4ca80) comes \
                 with task N.7"
            );
        }
        for &g in nodes {
            if self.numeric_computing_object(g).is_none() {
                continue;
            }
            let fixed = self.g_nodes[g].fixed.0;
            assert!(
                !matches!(self.geometry(g).kind.0, 2 | 12) || self.s_status(g) != WELL_DEF || fixed == 0,
                "group_status_correction_1 (0x5f9b80) of a numeric member comes with task N.7"
            );
        }
    }

    /// The computing object (+304) of a node if it is a numeric node, which has a subdiagram. O(1).
    fn numeric_computing_object(&self, g: Id<GNode>) -> Option<Id<GNode>> {
        self.g_nodes[g]
            .computing_object
            .filter(|&c| self.g_nodes.contains(c) && self.g_nodes[c].subdiagram.is_some())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::numeric::order::tests::points;

    /// The measured path of `k2_over_defined_point`: +361 is clear, thus the first call writes 1, and each call gives
    /// `false`. The state 0 gives `true`.
    #[test]
    fn well_defined_keeps_its_result_in_the_state() {
        let (s, g) = points(&[[10.0, 0.0], [11.0, 0.0]], &[]);
        let mut sub = Subdiagram::new(g[0], false);
        assert_eq!(sub.well_defined_state, 2);
        assert!(!s.subdiagram_well_defined(&mut sub));
        assert_eq!(sub.well_defined_state, 1);
        assert!(!s.subdiagram_well_defined(&mut sub));
        sub.well_defined_state = 0;
        assert!(s.subdiagram_well_defined(&mut sub));
        // +361 with two fixed neighbours or less does not start the loops.
        sub.well_defined_state = 2;
        sub.well_defined = true;
        assert!(!s.subdiagram_well_defined(&mut sub));
    }

    #[test]
    #[should_panic(expected = "the loops of the v records and the fixed neighbours in well_defined (0xaae150)")]
    fn well_defined_with_three_fixed_neighbours_stops() {
        let (s, g) = points(&[[0.0, 0.0], [4.0, 0.0], [1.0, 0.0], [2.0, 2.0]], &[0, 2, 3]);
        let mut sub = Subdiagram::new(g[1], false);
        s.collect_members(&mut sub);
        assert_eq!(sub.fixed.len(), 3);
        sub.well_defined = true;
        let _ = s.subdiagram_well_defined(&mut sub);
    }

    /// A free member with the status 13 of a numeric node asks `well_defined`, which writes the state 1.
    #[test]
    fn a_free_member_of_a_numeric_node_asks_well_defined() {
        let (mut s, g) = points(&[[10.0, 0.0], [11.0, 0.0]], &[]);
        let sub = Subdiagram::new(g[0], false);
        let k = crate::system::edit::status_slot(s.globals.apply_state.0);
        s.g_nodes[g[1]].subdiagram = Some(Box::new(sub));
        s.g_nodes[g[0]].computing_object = Some(g[1]);
        s.g_nodes[g[0]].s_status[k] = UNDER_DEF;
        assert!(!matches!(s.g_nodes[g[0]].fixed.0, 0 | 1));
        s.numeric_status_corrections(&[g[0], g[1]]);
        let state = s.g_nodes[g[1]].subdiagram.as_ref().map(|x| x.well_defined_state);
        assert_eq!(state, Some(1));
        // A node with a different status does not ask.
        s.g_nodes[g[1]]
            .subdiagram
            .as_mut()
            .expect("the subdiagram")
            .well_defined_state = 2;
        s.g_nodes[g[0]].s_status[k] = WELL_DEF;
        s.numeric_status_corrections(&[g[0]]);
        let state = s.g_nodes[g[1]].subdiagram.as_ref().map(|x| x.well_defined_state);
        assert_eq!(state, Some(2));
    }
}
