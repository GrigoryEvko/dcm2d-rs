//! The collect of `DCM2_local_subdiagram::collect_members` (slot 96, 0x686440) for a local subdiagram with a query
//! (the constructor 0x683a60 writes the query at +3688). The bytes +3676 and +3677 are clear, thus the collect is
//! `DCM2_g_node::collect_local_sub_members` (0x685c50) of the seed, then `collect_local_sub_vnodes` (0x685ee0).
//!
//! The query is a function of a d node. A bond whose d node the query accepts connects two members. Each other bond
//! gives a v record, and its partner is a fixed neighbour if the partner is not a member. The members, the fixed
//! neighbours, and the v nodes use the flagged lists of [`LocalData`], thus `init_members` (0x683f10) gives each array
//! in the reverse order of the pushes, as for the walk of the constructor 0x683910.
//!
//! The constructor 0x683a60 writes 0 to +4752, and no collect of this module writes that byte. Thus
//! `solve_supports_to_fixed` does not occur.

use dcm_frustum::app::Application;

use super::walk::SET_TYPE_BITS;
use super::{LocalData, LocalV};
use crate::model::arena::Id;
use crate::system::System;
use crate::system::nodes::{DNode, GNode, VNode};
use crate::system::variable_solve::Cf;

/// The query of a local subdiagram (+3688): a function of a d node, for example `ladder_bond_centre_defining`
/// (0x9181b0)
pub type LocalQuery<F> = fn(&System<F>, Id<DNode>) -> bool;

impl<F: Application> System<F> {
    /// The collect of `collect_members` (0x686440) with the query `query`: `collect_local_sub_members(data, query,
    /// null)` of the seed, then `collect_local_sub_vnodes(data, query, null)`. The result is `None` if one of the two
    /// gives `false`: then `init_members` does not occur, and the subdiagram has no member. O(n²) in the nodes that
    /// the collect gets to, because of the linear search of the pushes.
    ///
    /// # Panics
    ///
    /// For the panics of the two collects.
    #[must_use]
    pub fn collect_local_query_data(&self, seed: Id<GNode>, query: LocalQuery<F>) -> Option<LocalData> {
        let mut data = LocalData::default();
        if !self.collect_local_sub_members(seed, &mut data, query, None) {
            return None;
        }
        self.collect_local_sub_vnodes(seed, &mut data, query, None)
            .then_some(data)
    }

    /// `DCM2_g_node::collect_local_sub_members(data, query, from)` (0x685c50) of the node `g`. `from` is the d node of
    /// the bond of the caller. O(n²) for the collect below the node.
    ///
    /// 1. The result is `false` for a node in a set (`my_set`), for a set geometry (the type bits 0x4000380), for an
    ///    unmovable node (slot 94 with 0), and for a member.
    /// 2. The node goes onto the members, and its freedoms (+136) add to the dword +20.
    /// 3. The first (active count) bonds, from the head, except the bond whose d node is `from`:
    ///    - If the query accepts the d node, the d node goes onto the v nodes (`count_v` of a d node adds its rows to
    ///      the dword +24). Then the collect of the partner with the d node. A collect that fails gives `false`.
    ///    - Else, a variable of the d node (d +128) that is not a member gets its collect with no d node, and its
    ///      result is ignored. The equal size of an internal equal dimension (slot 77) goes onto the members, and a
    ///      new member adds its freedoms.
    /// 4. The first (active count) radius bonds: an r node with a variable (r +128) that is not a member gets the
    ///    collect of its variable with no d node, and its result is ignored.
    ///
    /// # Panics
    ///
    /// For the variable of a chain (task N.3), and for the panics of the query.
    fn collect_local_sub_members(
        &self,
        g: Id<GNode>,
        data: &mut LocalData,
        query: LocalQuery<F>,
        from: Option<Id<DNode>>,
    ) -> bool {
        let excluded = self.my_set(g).is_some()
            || self.geometry(g).type_bit & SET_TYPE_BITS != 0
            || self.unmovable(g)
            || data.is_member(g);
        if excluded {
            return false;
        }
        if data.push_member(g) {
            data.freedoms += freedoms_of(self, g);
        }
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if from == Some(d) {
                continue;
            }
            let partner = self.other_node(h);
            if query(self, d) {
                self.count_v(data, LocalV::V(VNode::D(d)));
                if !self.collect_local_sub_members(partner, data, query, Some(d)) {
                    return false;
                }
                continue;
            }
            if let Some(v) = self.local_variable_of(d)
                && !data.is_member(v)
            {
                let _ = self.collect_local_sub_members(v, data, query, None);
            }
            if self.an_internal_equal_dimension(d) {
                let size = self
                    .equal_size_of_d(d)
                    .expect("an internal equal dimension has an equal size (slot 77)");
                if data.push_member(size) {
                    data.freedoms += freedoms_of(self, size);
                }
            }
        }
        for r in self.active_radius_nodes(g) {
            if let Some(v) = self.r_nodes[r].variable
                && !data.is_member(v)
            {
                let _ = self.collect_local_sub_members(v, data, query, None);
            }
        }
        true
    }

    /// `DCM2_g_node::collect_local_sub_vnodes(data, query, from)` (0x685ee0) of the node `g`. The result is `false`
    /// if the rows (the dword +24) become more than the freedoms (+20). O(n²) for the collect below the node.
    ///
    /// 1. The first (active count) bonds, from the head, except the bond whose d node is `from`:
    ///    - If the query accepts the d node, the collect of the partner with the d node. A collect that fails gives
    ///      `false`.
    ///    - Else the partner goes onto the fixed neighbours if it is not a member. A variable of the d node gets its
    ///      collect with no d node, and its result is ignored. Then `count_v` of the d node, and the rows must not be
    ///      more than the freedoms.
    /// 2. The first (active count) radius bonds: an r node with a variable (r +128) gets the collect of its variable
    ///    with no d node, and its result is ignored. Then `count_v` of the r node (slot 3 of an r node is the base
    ///    `a_d_node`, thus one row), and the rows must not be more than the freedoms.
    /// 3. The first (`n_active_cf`) cf nodes of the cf list (+344): `count_v` of the v node of each (+56). For a
    ///    geometry, the port gives the e node of its g node terms. For a public variable, the v node is the e node of
    ///    a term or the d node of the dimension.
    /// 4. The result is `true` if the rows are not more than the freedoms.
    ///
    /// # Panics
    ///
    /// For the variable of a chain (task N.3), for a geometry with the terms of two e nodes, and for the panics of the
    /// query.
    fn collect_local_sub_vnodes(
        &self,
        g: Id<GNode>,
        data: &mut LocalData,
        query: LocalQuery<F>,
        from: Option<Id<DNode>>,
    ) -> bool {
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if from == Some(d) {
                continue;
            }
            let partner = self.other_node(h);
            if query(self, d) {
                if !self.collect_local_sub_vnodes(partner, data, query, Some(d)) {
                    return false;
                }
                continue;
            }
            if !data.is_member(partner) {
                data.push_fixed(partner);
            }
            if let Some(v) = self.local_variable_of(d) {
                let _ = self.collect_local_sub_vnodes(v, data, query, None);
            }
            self.count_v(data, LocalV::V(VNode::D(d)));
            if data.rows > data.freedoms {
                return false;
            }
        }
        for r in self.active_radius_nodes(g) {
            if let Some(v) = self.r_nodes[r].variable {
                let _ = self.collect_local_sub_vnodes(v, data, query, None);
            }
            self.count_v(data, LocalV::V(VNode::R(r)));
            if data.rows > data.freedoms {
                return false;
            }
        }
        if self.is_public_variable(g) {
            for cf in self.active_cfs(g) {
                let v = match cf {
                    Cf::Equation(e) => LocalV::E(e),
                    Cf::Dimension(d) => LocalV::V(VNode::D(d)),
                    Cf::Radius(r) => LocalV::V(VNode::R(r)),
                };
                self.count_v(data, v);
            }
        } else {
            let cf = self.n_active_cf(g);
            if cf > 0
                && let Some(e) = self.geometry_term_equation(g)
            {
                self.count_v(data, LocalV::E(e));
            }
        }
        data.rows <= data.freedoms
    }
}

/// The freedoms (+136) of the node `g` as the dword of the local data. O(1).
fn freedoms_of<F: Application>(s: &System<F>, g: Id<GNode>) -> i32 {
    i32::try_from(s.g_nodes[g].freedoms).unwrap_or(i32::MAX)
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::system::nodes::FixedState;
    use crate::system::test_app::{Shape, TestApp};

    /// The point 1 with a DISTANCE 6 to the point 4 and a DISTANCE 8 to the point 7. Each d node has one row.
    struct Model {
        s: System<TestApp>,
        points: [Id<GNode>; 3],
        d: [Id<DNode>; 2],
    }

    fn model() -> Model {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([2.3, 1.1]));
        app.shapes.insert(4, Shape::Point([3.0, 1.1]));
        app.shapes.insert(7, Shape::Point([2.3, 2.0]));
        app.dimensions.insert(6, (DType::Distance, 0.7));
        app.dimensions.insert(8, (DType::Distance, 0.9));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let p1 = s.add_g(AppPtr::from_addr(1)).expect("point 1");
        let p4 = s.add_g(AppPtr::from_addr(4)).expect("point 4");
        let p7 = s.add_g(AppPtr::from_addr(7)).expect("point 7");
        let d6 = s.add_d(AppPtr::from_addr(6), p1, p4).expect("distance 6");
        let d8 = s.add_d(AppPtr::from_addr(8), p1, p7).expect("distance 8");
        for d in [d6, d8] {
            s.d_nodes[d].rows = 1;
        }
        Model {
            s,
            points: [p1, p4, p7],
            d: [d6, d8],
        }
    }

    /// The query of the tests: the d node of the DISTANCE 6 (the first d node of the model) connects two members.
    fn first_d_only(s: &System<TestApp>, d: Id<DNode>) -> bool {
        s.d_nodes.iter().next().is_some_and(|(first, _)| first == d)
    }

    /// A query that accepts no d node gives the seed as the only member, the partners as fixed neighbours, and the
    /// bonds from the head (the newest first) as the v nodes.
    #[test]
    fn a_query_that_accepts_no_bond_gives_the_seed_and_its_partners() {
        let m = model();
        let [p1, p4, p7] = m.points;
        let [d6, d8] = m.d;
        let data =
            m.s.collect_local_query_data(p1, |_, _| false)
                .expect("the collect succeeds");
        assert_eq!(data.members, vec![p1]);
        assert_eq!(data.fixed, vec![p7, p4]);
        let v = |d| LocalV::V(VNode::D(d));
        assert_eq!(data.v, vec![v(d8), v(d6)]);
        assert_eq!((data.freedoms, data.rows), (2, 2));
    }

    /// A bond that the query accepts makes its partner a member. Its d node goes onto the v nodes in the collect of
    /// the members, thus before the d node of the other bond.
    #[test]
    fn an_accepted_bond_makes_its_partner_a_member() {
        let m = model();
        let [p1, p4, p7] = m.points;
        let [d6, d8] = m.d;
        let data =
            m.s.collect_local_query_data(p1, first_d_only)
                .expect("the collect succeeds");
        assert_eq!(data.members, vec![p1, p4]);
        assert_eq!(data.fixed, vec![p7]);
        let v = |d| LocalV::V(VNode::D(d));
        assert_eq!(data.v, vec![v(d6), v(d8)]);
        assert_eq!((data.freedoms, data.rows), (4, 2));
    }

    /// An unmovable partner of an accepted bond makes the collect of the members fail. An unmovable seed also fails.
    #[test]
    fn an_unmovable_node_on_an_accepted_path_fails() {
        let mut m = model();
        let [p1, p4, _] = m.points;
        m.s.g_nodes[p4].fixed = FixedState::FIXED;
        assert!(m.s.collect_local_query_data(p1, first_d_only).is_none());
        assert!(m.s.collect_local_query_data(p1, |_, _| false).is_some());
        m.s.g_nodes[p1].fixed = FixedState::FIXED;
        assert!(m.s.collect_local_query_data(p1, |_, _| false).is_none());
    }

    /// The rows of the v nodes must not be more than the freedoms of the members.
    #[test]
    fn the_collect_fails_when_the_rows_are_more_than_the_freedoms() {
        let mut m = model();
        let [p1, ..] = m.points;
        let [d6, _] = m.d;
        m.s.d_nodes[d6].rows = 2;
        assert!(m.s.collect_local_query_data(p1, |_, _| false).is_none());
    }
}
