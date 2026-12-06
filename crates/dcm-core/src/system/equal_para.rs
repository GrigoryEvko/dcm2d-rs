//! The internal EQUAL_PARAMETER d node and its equal parameter: `DCM2_equal_parameter_d_node(p1, p2, D, null)`
//! (0x469220), `construct` (0x46b750), `DCM2_g_node::make_equal_parameter` (0x4692c0), and `DCM2_equal_para`
//! (constructor 0x4847f0), task B.3.
//!
//! `DCM2_normal_d_node::construct_half` (0x7426a0) of a curve end makes two p nodes on the curve: P1 of the TANGENT
//! support and P2 of the COINCIDENT support. The EQUAL_PARAMETER d node of P1 and P2 holds the two parameters equal:
//! its `construct` makes a `DCM2_equal_para` g node (an equal size with one scalar freedom, the parameter) and one
//! internal PARAMETER_VALUE d node (46) for each p node, between the curve and the other end of the d node of the p
//! node. Each PARAMETER_VALUE has a `DCM2_equal_parameter_handler` (+288) with its p node (+40) and its hes node in
//! the equal parameter. Then the EQUAL_PARAMETER d node becomes passive, with the status 15.
//!
//! `gdb` measured the path in the wide sessions of the seeds 19533 (an ellipse) and 3496 (a spline): the two searches
//! of `construct` find no internal equal dimension, thus the d node makes a new equal parameter.

use dcm_frustum::app::Application;

use super::System;
use super::equal_distance::{EqualLink, EqualSizeKind};
use super::nodes::{DNode, GNode};
use super::p_node::{EqualParameterD, PNode, not_ported};
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::NodeList;

/// The type `DCM_EQUAL_PARAMETER` of the d node.
const EQUAL_PARAMETER: ConstraintKind = ConstraintKind(17);
/// The type `PARAMETER_VALUE` of the internal d nodes.
const PARAMETER_VALUE: ConstraintKind = ConstraintKind(46);
/// The bit 0x40 of the d node flag word +296: the d node of a p node of an equal parameter.
const D_EQUAL_PARAMETER: u32 = 0x40;
/// The status that `construct` writes into the EQUAL_PARAMETER d node (slot 29).
const CONSTRUCTED: i32 = 15;

impl<F: Application> System<F> {
    /// The EQUAL_PARAMETER d node of the p nodes `p1` and `p2` of `construct_half` (0x7426a0, decompiled lines 345 to
    /// 350): `DCM2_equal_parameter_d_node(p1, p2, D, null)` (0x469220), slot 39 (`just_constructed`), slot 51
    /// (`initialise(0, 1, 0)`), and `construct(U, D)` ([`Self::construct_equal_parameter`]). Return the d node.
    /// O(b) in the bonds of the ends.
    ///
    /// The constructor is the d node constructor (0x405980) of the type 17 with no dimension and no application
    /// pointer, between the two geometries of the d node of `p1` (the g node of the bond of `p1` first), at the head of
    /// `D`. The fields +312 and +320 get the two geometries of the d node of `p2`, +328 and +336 the two p nodes, and
    /// +344 null ([`EqualParameterD`]). The constructor adds no application d node.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::construct_equal_parameter`].
    pub(crate) fn make_internal_equal_parameter(
        &mut self,
        p1: Id<PNode>,
        p2: Id<PNode>,
        lists: (Id<NodeList<GNode>>, Id<NodeList<DNode>>),
    ) -> Id<DNode> {
        let (unknown, list) = lists;
        let ends = |s: &Self, p: Id<PNode>| -> [Id<GNode>; 2] {
            let h = s.p_nodes.nodes[p].bond;
            let pair = s.bonds[h].pair.expect("a bond of a d node has a pair");
            [s.bonds[h].g_node, s.bonds[pair].g_node]
        };
        let [g1, g2] = ends(self, p1);
        let geometries = ends(self, p2);
        let d = self.construct_plain_d_node(g1, g2, EQUAL_PARAMETER, list);
        self.p_nodes.equal_parameters.insert(
            d,
            EqualParameterD {
                geometries,
                p_nodes: [p1, p2],
                size: None,
            },
        );
        self.just_constructed(d);
        self.initialise_new_d_node(d);
        self.construct_equal_parameter(d, unknown, list);
        d
    }

    /// `DCM2_equal_parameter_d_node::construct(U, D)` (0x46b750) of the EQUAL_PARAMETER d node `d`. O(b) in the bonds
    /// of the two first geometries.
    ///
    /// 1. +344 becomes null.
    /// 2. The search of the internal equal dimension of the first pair ([`Self::internal_equal_parameter`]): a bond of
    ///    g1 (the first geometry of `d`) whose d node has an equal handler, whose other end is g2, and whose p node
    ///    (`equal_para_pnode`) is P1. Its slot 275 (`equal_para`) gives E1, or null. Then the same search for the
    ///    second pair (g3, g4, P2) gives E2.
    /// 3. With no E1 and no E2: `new_equal_size_class`, a new `DCM2_equal_para` of the class with the g2 globals of
    ///    g1, at the head of `U` (+344), `DCM2_equal_scalar::initialise` ([`Self::new_equal_size`]), a second
    ///    `new_equal_size_class` (its result goes nowhere), then `DCM2_g_node::make_equal_parameter` of the first pair
    ///    and of the second pair ([`Self::make_equal_parameter`]).
    /// 4. With E1 and no E2, the second pair joins E1. With E2 and no E1, the first pair joins E2. With E1 = E2, the
    ///    first pair joins it, and slot 58 (`prune(14)`) of its new internal d node follows. Two different equal
    ///    parameters merge: slot 368 of E1 (`DCM2_equal_size::make_equal(E2, null, null)`,
    ///    [`Self::equal_size_make_equal`]), and +344 becomes E1.
    /// 5. `make_passive`, and slot 29 (`set_status(15, false)`).
    ///
    /// # Panics
    ///
    /// For the prune of step 4 (task B.3), and for the panics of [`Self::make_equal_parameter`] and of the merge.
    pub(crate) fn construct_equal_parameter(
        &mut self,
        d: Id<DNode>,
        unknown: Id<NodeList<GNode>>,
        list: Id<NodeList<DNode>>,
    ) {
        let equal = self.equal_parameter_d_mut(d);
        equal.size = None;
        let ([g3, g4], [p1, p2]) = (equal.geometries, equal.p_nodes);
        let [g1, g2] = self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node);
        let e1 = self
            .internal_equal_parameter(g1, g2, p1)
            .and_then(|x| self.equal_para_of(x));
        let e2 = self
            .internal_equal_parameter(g3, g4, p2)
            .and_then(|x| self.equal_para_of(x));
        let p = self.partition_of_d(d);
        debug_assert_eq!(
            unknown, self.partitions[p].unknown,
            "U is the unknown list of the partition"
        );
        match (e1, e2) {
            (None, None) => {
                self.partitions[p].plan.equal_size_classes += 1;
                let class = self.partitions[p].plan.equal_size_classes;
                let size = self.new_equal_size(p, class, EqualSizeKind::Para);
                self.equal_parameter_d_mut(d).size = Some(size);
                self.partitions[p].plan.equal_size_classes += 1;
                self.make_equal_parameter(p1, size, list, Some(d));
                self.make_equal_parameter(p2, size, list, Some(d));
            }
            (Some(a), Some(b)) if a == b => not_ported(
                "make_equal_parameter and slot 58 (prune(14)) of the first pair of an equal parameter class in \
                 DCM2_equal_parameter_d_node::construct",
                0x46_b750,
            ),
            (Some(a), None) => {
                self.equal_parameter_d_mut(d).size = Some(a);
                self.make_equal_parameter(p2, a, list, Some(d));
            }
            (None, Some(b)) => {
                self.equal_parameter_d_mut(d).size = Some(b);
                self.make_equal_parameter(p1, b, list, Some(d));
            }
            (Some(a), Some(b)) => {
                // Slot 368 of E1 (`DCM2_equal_size::make_equal(E2, null, null)`, 0x480f80), then +344 becomes E1.
                self.equal_size_make_equal(a, b);
                self.equal_parameter_d_mut(d).size = Some(a);
            }
        }
        self.make_passive(d);
        self.set_d_status(d, CONSTRUCTED);
    }

    /// The fields of the EQUAL_PARAMETER d node `d` for a change.
    ///
    /// # Panics
    ///
    /// If `d` is not an EQUAL_PARAMETER d node.
    fn equal_parameter_d_mut(&mut self, d: Id<DNode>) -> &mut EqualParameterD {
        self.p_nodes
            .equal_parameters
            .get_mut(&d)
            .expect("the d node is an EQUAL_PARAMETER d node")
    }

    /// The search of `construct` (0x46b750): the first of the active bonds of `g` (the count +16 of the bond list
    /// +168, from the head) whose d node has an equal handler (`an_internal_equal_dimension`), whose other end is
    /// `other`, and whose p node (`equal_para_pnode`) is `p`. Return its d node. O(b) in the bonds of `g`.
    fn internal_equal_parameter(&self, g: Id<GNode>, other: Id<GNode>, p: Id<PNode>) -> Option<Id<DNode>> {
        let bonds = self.active_bonds(g);
        bonds.into_iter().map(|h| (h, self.bonds[h].d_node)).find_map(|(h, x)| {
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            (self.an_internal_equal_dimension(x)
                && self.bonds[pair].g_node == other
                && self.equal_para_pnode(x) == Some(p))
            .then_some(x)
        })
    }

    /// `DCM2_d_node::equal_para()` (slot 275, 0x40b7a0): the equal size of the equal handler of `x` if it is a
    /// `DCM2_equal_para` (slot 272 of the equal size), else `None`. O(1).
    pub(crate) fn equal_para_of(&self, x: Id<DNode>) -> Option<Id<GNode>> {
        self.equal_size_of_d(x).filter(|&g| {
            self.g_nodes[g]
                .equal_size
                .as_ref()
                .is_some_and(|es| es.kind == EqualSizeKind::Para)
        })
    }

    /// `DCM2_g_node::make_equal_parameter(g2, p, E, D, origin)` (0x4692c0) on the g node `g1`: the internal
    /// PARAMETER_VALUE d node (46) of the p node `p` in the equal parameter `size`. Return the d node. O(1).
    ///
    /// 1. The d node constructor (0x405980) of the type 46 between the parametric g node of `p` and the other end of
    ///    the d node of `p`, with no dimension and no application pointer, at the head of `D`. The equal size and the
    ///    origin make `DCM2_d_node::make_equal` (0x405250): a `DCM2_equal_parameter_handler` (0x30 bytes) at +288,
    ///    whose hes node goes to the head of the list +528 of the equal parameter, and `make_internal` (0x3846e0) of
    ///    the data. The handler +40 gets `p`.
    /// 2. Slot 39 (`just_constructed`). The d node of the bond of `p` gets the bit 0x40 of +296.
    /// 3. Slot 51 (`initialise(0, 1, 0)`), then slot 253 (`add_implied_parallel(D, true, null, true,
    ///    NOT_SPECIFIED, false)`), which gives null for a d node that is not a DISTANCE.
    ///
    /// The original also takes the g node and the other end of the pair as arguments, but it reads the two ends from
    /// `p`, thus the port does not take them. `DCM2_p_node_util::make_equal_para` gives no origin.
    pub(crate) fn make_equal_parameter(
        &mut self,
        p: Id<PNode>,
        size: Id<GNode>,
        list: Id<NodeList<DNode>>,
        origin: Option<Id<DNode>>,
    ) -> Id<DNode> {
        let curve = self.parametric(p);
        let h = self.p_nodes.nodes[p].bond;
        let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
        let other = self.bonds[pair].g_node;
        let x = self.construct_plain_d_node(curve, other, PARAMETER_VALUE, list);
        crate::system::equal_distance::make_internal(&mut self.d_nodes[x].data);
        // `make_equal` (0x405250): the `DCM2_equal_dimension_handler` (0x46f000) of the type 46 takes a handle.
        self.skip_handle();
        self.d_nodes[x].equal = Some(EqualLink::Parameter {
            size,
            origin,
            p_node: p,
            pruned: false,
        });
        let es = self.equal_size_mut(size);
        es.hes.insert(0, x);
        es.active += 1;
        self.just_constructed(x);
        let owner = self.bonds[h].d_node;
        self.d_nodes[owner].flags |= D_EQUAL_PARAMETER;
        self.initialise_new_d_node(x);
        let made = self.add_implied_parallel_slot(x, list, true, true, false);
        assert!(made.is_none(), "an implied PARALLEL of a PARAMETER_VALUE d node");
        x
    }

    /// `true` if `g` is a `DCM2_equal_para` (slot 272, `equal_para`, is not null). O(1).
    #[must_use]
    pub fn is_equal_para(&self, g: Id<GNode>) -> bool {
        self.g_nodes[g]
            .equal_size
            .as_ref()
            .is_some_and(|es| es.kind == EqualSizeKind::Para)
    }

    /// `DCM2_equal_para::mark_resolved(alt, want, prune)` (slot 178, 0x480380) of the equal parameter `g` in the
    /// partition `p`. The result is the level. O(1).
    ///
    /// An equal parameter with an active hes node (the count +16 of the hes list +528) gives the level 0, and its
    /// resolvable type (+288) does not change. Else the resolvable type becomes 4, and the level is 6 in a localising
    /// solving mode ([`Self::solving_mode_localising`]), else 4. The function does not call slot 165 (`resolvable`),
    /// unlike `DCM2_equal_size::mark_resolved` (0x4891a0). `gdb` on wide seed 6938: the first `resolve_level` of the
    /// equal parameter in the third evaluate gives 4, thus it is the first node of the resolved list.
    pub(crate) fn equal_para_mark_resolved(&mut self, p: Id<super::Partition>, g: Id<GNode>) -> i32 {
        if self.equal_size(g).active != 0 {
            return 0;
        }
        self.g_nodes[g].resolvable_type = 4;
        if self.solving_mode_localising(p) { 6 } else { 4 }
    }
}
