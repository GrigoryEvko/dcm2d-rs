//! The SYMMETRIC candidates of the auto-constrain: the walk of the fourth list in `generate_constraints` (0x29fd20),
//! `check_and_add_constraint(D, g1, g2, g3)` (0x29b690), and `check_d(null, D, g1, g2, g3)` (0x2dd310).
//!
//! Each node of the fourth list is an axis. A candidate is a SYMMETRIC of two nodes of "autodim_list" (+2904) about
//! an axis: the two nodes are symmetric about the axis with the tolerances of the call.

use dcm_frustum::app::Application;
use dcm_frustum::automatic::Automatic;
use dcm_types::enums::DType;
use dcm_types::{AppPtr, ffi};

use super::super::dimension_edit::Facts;
use super::super::nodes::GNode;
use super::super::{Partition, System};
use super::frame::AutoconRun;
use super::{AUTOCON_MAX_CONSTRAINTS, AUTOCON_V49, Candidate, S_UNDERDEFINED, not_ported};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};

/// The two nodes of a pair of the identity classes.
type NodePair = (Id<GNode>, Id<GNode>);

impl<F: Application + Automatic> System<F> {
    /// The SYMMETRIC path of `generate_constraints` (0x29fd20, the decompiled lines 346 thru 537). O(a · n²) for a
    /// axes and n nodes of `list`.
    ///
    /// For each axis X of the fourth list (+3000), in its order:
    ///
    /// - With no first list: each pair (a, b) of `list`, with b after a, where a and b are not X.
    /// - With a first list: each node a of the stack +3072 from the bottom, with each node b of `list` after a (from
    ///   the head if a is not in `list`), where b is not X or a, and a is not X.
    ///
    /// Each triple goes to [`Self::symmetric_candidate`].
    pub(super) fn symmetric_candidates(
        &mut self,
        run: &mut AutoconRun,
        list: Id<NodeList<GNode>>,
        tolerances: [f64; 2],
    ) {
        let axes = run.lists[3].clone();
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, list);
        let Some(first) = run.first.clone() else {
            for &axis in &axes {
                for (i, &a) in nodes.iter().enumerate() {
                    for &b in &nodes[i + 1..] {
                        if b != axis && a != axis {
                            self.symmetric_candidate(run, a, b, axis, tolerances);
                        }
                    }
                }
            }
            return;
        };
        for &axis in &axes {
            for &a in &first {
                let start = if self.g_nodes[a].links.list_field() == Some(list) {
                    nodes.iter().position(|&n| n == a).map_or(0, |i| i + 1)
                } else {
                    0
                };
                for &b in &nodes[start..] {
                    if b != axis && b != a && axis != a {
                        self.symmetric_candidate(run, a, b, axis, tolerances);
                    }
                }
            }
        }
    }

    /// The tests of one triple in the SYMMETRIC path of `generate_constraints` (0x29fd20). O(b) in the bonds of `a`,
    /// plus the check.
    ///
    /// 1. With option 10100 not 1: `DCM2_g_node::is_symmetric(a, b, axis)` (0xae0420) must be `false`.
    /// 2. Option 10100 at 1, or one of the three nodes is under-defined (the internal status 13).
    /// 3. The numbers (+48) of the three nodes are not one number other than 0.
    /// 4. `DCM2_con_allowed(SYMMETRIC, A, B, X)` (0x38da30): the axis is a line, and a and b have one type.
    /// 5. `DCM2_geometries_symmetric(A, B, X, L, A)` (0x5c9eb0) with the tolerances of the call.
    ///
    /// Then a SYMMETRIC goes to [`Self::check_and_add_constraint3`].
    ///
    /// # Panics
    ///
    /// For the geometry types of `DCM2_geometries_symmetric` that the port does not have (task K.3).
    fn symmetric_candidate(
        &mut self,
        run: &mut AutoconRun,
        a: Id<GNode>,
        b: Id<GNode>,
        axis: Id<GNode>,
        tolerances: [f64; 2],
    ) {
        let max = self.globals.options.get(AUTOCON_MAX_CONSTRAINTS) == 1;
        if !max && self.g_is_symmetric(a, b, axis) {
            return;
        }
        let under = |g: Id<GNode>| self.s_status(g) == S_UNDERDEFINED;
        if !(max || under(a) || under(b) || under(axis)) {
            return;
        }
        let number = self.g_nodes[a].number;
        if number == self.g_nodes[b].number && self.g_nodes[axis].number == number && number != 0 {
            return;
        }
        if self.geometry(axis).kind != GeometryKind::LINE || self.geometry(a).kind != self.geometry(b).kind {
            return;
        }
        let view = self.bond_globals().view;
        let [linear, angular] = tolerances;
        let symmetric = super::super::symmetric::geometries_symmetric(
            &self.bond_geometry(a),
            &self.bond_geometry(b),
            &self.bond_geometry(axis),
            linear,
            angular,
            &view,
        )
        .unwrap_or_else(|| {
            panic!(
                "DCM2_geometries_symmetric (0x5c9eb0) of the type {} in the auto-constrain comes with task K.3",
                self.geometry(a).kind.0
            )
        });
        if symmetric {
            self.check_and_add_constraint3(run, ConstraintKind::SYMMETRIC.0, a, b, axis);
        }
    }

    /// `DCM2_g_node::is_symmetric(b, axis)` (0xae0420) of `a`: a SYMMETRIC d node of `a` makes `a` symmetric to `b`
    /// about `axis`. O(b) in the bonds of `a` and of its identical nodes.
    ///
    /// The bonds of `store_all_bonds(SYMMETRIC, stack, null)` (0x5ecc80) of `a`, from the top: with an identity class
    /// (+144) of `b` of 0 or less, the result is `false`. A bond whose other end has the class of `b`, and whose d node
    /// has an axis (slot 287, `symmetry_axis`, +312) with the class of `axis` (more than 0), gives `true`.
    fn g_is_symmetric(&self, a: Id<GNode>, b: Id<GNode>, axis: Id<GNode>) -> bool {
        let mut stack = Vec::new();
        self.store_all_bonds_of_kind(a, ConstraintKind::SYMMETRIC, None, &mut stack);
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        for &h in stack.iter().rev() {
            let class_b = class(b);
            if class_b <= 0 {
                return false;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
            if class(self.bonds[pair].g_node) != class_b {
                continue;
            }
            let x = self.d_nodes[self.bonds[h].d_node].extra[0].expect("a SYMMETRIC d node has its axis at +312");
            let class_axis = class(axis);
            if class_axis > 0 && class_axis == class(x) {
                return true;
            }
        }
        false
    }

    /// `DCM2_idimension_system::check_and_add_constraint(D, g1, g2, g3)` (0x29b690) of a SYMMETRIC with the axis
    /// `g3`. O(n) plus the check.
    ///
    /// 1. `check_d(null, D, g1, g2, g3)` ([`Self::autocon_check_d3`]): the result 2 deletes the candidate.
    /// 2. The weight w. With option 10110 off and option 10100 not 1, the pairs (n1, n2) of the entries of the
    ///    identity classes of g1 and g2 (the array +3080, n1 outside) give w = `autocon_weight3(n1, n2, g3)` until a w
    ///    of 0.0 or more (`comisd` with `jnb`: a NaN goes on), and the candidate takes n1 and n2. Else w is the weight
    ///    of g1, g2, and g3. A w less than −A (the angular resolution, manager globals +96) deletes the candidate. The
    ///    weight has no lower limit of 0.0.
    /// 3. The priority: (s2 + s1) + s3, with s the score of each node in the third list (+2984): its count minus its
    ///    position, or 0.0. A third list with no node gives 0.0.
    /// 4. The counter of the manager (+36) gets 1 more, and the candidate goes onto the stack +3048.
    ///
    /// # Panics
    ///
    /// For option 10100 at 1 (`existing_constraint`, 0x29a4b0), and for a walk of the identity classes with no pair of
    /// a weight of 0.0 or more and a last weight of −A or more: the original adds a candidate with null nodes.
    pub(super) fn check_and_add_constraint3(
        &mut self,
        run: &mut AutoconRun,
        dimension: i32,
        g1: Id<GNode>,
        g2: Id<GNode>,
        g3: Id<GNode>,
    ) {
        let max = self.globals.options.get(AUTOCON_MAX_CONSTRAINTS) == 1;
        if max {
            not_ported("existing_constraint of check_and_add_constraint", 0x29_b690);
        }
        if self.autocon_check_d3(run.p, dimension, g1, g2, g3) == super::super::check::NOT_POSSIBLE {
            return;
        }
        let angular = self.globals.resolutions.angular;
        let (n1, n2, weight) = if self.globals.options.flag(AUTOCON_V49) {
            (g1, g2, self.autocon_weight3(dimension, g1, g2, g3))
        } else {
            let (found, w) = self.identity_triple(run, dimension, g1, g2, g3);
            match found {
                Some((n1, n2)) => (n1, n2, w),
                None => {
                    assert!(
                        -angular > w,
                        "check_and_add_constraint (0x29b690) with no pair of the identity classes adds a candidate \
                         with null nodes"
                    );
                    return;
                }
            }
        };
        if -angular > weight {
            return;
        }
        let priority = self.autocon_priority3(&run.lists[2], [n1, n2, g3]);
        self.globals.geometry_counter = self.globals.geometry_counter.wrapping_add(1);
        run.candidates.push(Candidate {
            kind: dimension,
            weight,
            priority,
            measured: None,
            measure_stop: None,
            help: [None, None],
            nodes: [Some(n1), Some(n2), Some(g3), None],
            node: None,
            creation: self.globals.geometry_counter,
        });
    }

    /// The walk of the identity classes of `check_and_add_constraint` (0x29b690, 0x29ba20 thru 0x29bb88). The result
    /// is the first pair with a weight of 0.0 or more and that weight, or `None` and the last weight (0.0 with no
    /// weight). O(m²) weights.
    fn identity_triple(
        &self,
        run: &AutoconRun,
        dimension: i32,
        g1: Id<GNode>,
        g2: Id<GNode>,
        g3: Id<GNode>,
    ) -> (Option<NodePair>, f64) {
        let array = run
            .identicals
            .as_ref()
            .expect("the array of the identity classes (+3080)");
        let entry = |g: Id<GNode>| {
            let class = self.g_nodes[g].identity_class;
            let k = usize::try_from(class - 1).expect("a candidate has an identity class more than 0");
            &array[k]
        };
        let mut w = 0.0;
        for &n1 in entry(g1) {
            for &n2 in entry(g2) {
                w = self.autocon_weight3(dimension, n1, n2, g3);
                if w >= 0.0 {
                    return (Some((n1, n2)), w);
                }
            }
            if !(w < 0.0 || w.is_nan()) {
                break;
            }
        }
        (None, w)
    }

    /// The priority of `check_and_add_constraint` (0x29b690, 0x29b7ad thru 0x29b866) of the three nodes: (s2 + s1) +
    /// s3. O(n).
    fn autocon_priority3(&self, list: &[Id<GNode>], nodes: [Id<GNode>; 3]) -> f64 {
        if list.is_empty() {
            return 0.0;
        }
        let count = f64::from(i32::try_from(list.len()).unwrap_or(i32::MAX));
        let score = |g: Id<GNode>| {
            let mut value = count;
            for &n in list {
                if n == g {
                    return value;
                }
                value -= 1.0;
            }
            0.0
        };
        let [g1, g2, g3] = nodes;
        let first = score(g1);
        let pair = score(g2) + first;
        pair + score(g3)
    }

    /// `DCM2_dimension::autocon_weight(g1, g2, g3, G1, G2, G3)` (0x387ab0): the callback `autocon_weight3(T, g1, g2,
    /// g3, ag1, ag2, ag3)`. O(1).
    ///
    /// # Panics
    ///
    /// For a type that is not SYMMETRIC: the weight rules of the other types (the two nodes g1 and g2) have no port
    /// with three nodes.
    fn autocon_weight3(&self, dimension: i32, g1: Id<GNode>, g2: Id<GNode>, g3: Id<GNode>) -> f64 {
        assert!(
            dimension == ConstraintKind::SYMMETRIC.0,
            "the weight of the type {dimension} in check_and_add_constraint (0x29b690) comes with task C.1fl"
        );
        let d_type = DType::try_from(ffi::DCM_d_type(dimension)).expect("a candidate has a public type");
        let nodes = [g1, g2, g3].map(|g| Some(super::super::delete::g_node_handle(g)));
        let apps: [AppPtr; 3] = [g1, g2, g3].map(|g| self.geometry(g).app);
        self.app.autocon_weight3(d_type, nodes, apps)
    }

    /// `DCM2_idimension_system::check_d(null, D, g1, g2, g3)` (0x2dd310). The result is a `DCM_check_result` value.
    /// O(n) plus the check.
    ///
    /// `g3` equal to `g1` or to `g2` gives 2, and a type that is not SYMMETRIC or MIDPOINT gives 2. Then
    /// `pre_check_d_node(&T, D, last command 9, g1, g2, g3, null)`, `DCM2_dm_allowed(T, G1, G2, G3)` (`false` gives
    /// 1), and `DCM2_idimension_system::check(D, T, g1, g2, g3, null)` (0x2dd1c0).
    pub(super) fn autocon_check_d3(
        &mut self,
        p: Id<Partition>,
        dimension: i32,
        g1: Id<GNode>,
        g2: Id<GNode>,
        g3: Id<GNode>,
    ) -> i32 {
        if g1 == g3 || g3 == g2 || !matches!(dimension, 9 | 14) {
            return super::super::check::NOT_POSSIBLE;
        }
        let mut kind = ConstraintKind(dimension);
        let executing = self.partitions[p].last_command == 9;
        let result = self.pre_check_d_node(&mut kind, executing, [g1, g2], [Some(g3), None], None);
        if result != 0 {
            return result;
        }
        let facts = |g: Id<GNode>| Facts {
            geometry: self.geometry(g),
            node: g,
        };
        if !crate::measure::allowed::allowed_three(kind, &facts(g1), &facts(g2), &facts(g3)) {
            return super::super::check::UNKNOWN;
        }
        self.idim_check3(p, kind, g1, g2, g3)
    }
}
