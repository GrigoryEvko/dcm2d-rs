//! The check of a dimension type on geometries: `DCM_check_type(ds, type, g1, g2, g3, g4)` (0x39a8f0).
//!
//! The path of the original: `dimension_system::check(type, g1, g2, g3, g4)` (0x3a1b80) calls
//! `DCM2_idim_sys_manager::check(type, g1, g2, g3, g4)` (0x691b50). That function makes a `DCM2_dimension(type, 0.0,
//! DCM_DIMENSION_NON_RIGID)` and calls `DCM2_idim_sys_manager::check(null, g1, g2, g3, g4, dimension)` (0x690530).
//!
//! The port has the steps before the test of the dimension: the deletes of the two checkers, the part replacement, the
//! two fast answers, and the refresh of each partition. The test stops by name: `check_r` (0x2dd6c0) for one
//! geometry, the paths of three and four geometries, and `DCM2_idim_sys_manager::pre_check_d_node` (0x68acf0) for two
//! geometries. That last path continues with a temporary d node and `DCM2_idimension_system::check_d_node` (0x2db8a0).

use dcm_frustum::app::Application;
use dcm_types::enums::CheckResult;

use super::nodes::GNode;
use super::{Partition, System};
use crate::model::arena::Id;

/// The dimension type that the check refuses at once: the result is `DCM_CHECK_RESULT_UNKNOWN`.
const REFUSED_TYPE: i32 = 25;

impl<F: Application> System<F> {
    /// `DCM2_idim_sys_manager::check(type, g1, g2, g3, g4)` (0x691b50): the check of the dimension type `kind` on the
    /// geometries. `g[0]` must not be null. O(n) nodes of the refresh.
    ///
    /// The function deletes the re-evaluate checker and the dynamic checker, then calls the check of a dimension
    /// (0x690530) with the part replacements of the four g nodes. Refer to `Self::check_dimension`.
    ///
    /// # Panics
    ///
    /// For the panics of `Self::check_dimension`.
    pub fn check_type(&mut self, kind: i32, g: [Option<Id<GNode>>; 4]) -> CheckResult {
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        let replaced = self.part_replacement(g);
        self.check_dimension(kind, replaced)
    }

    /// `DCM2_idim_sys_manager::check(null, g1, g2, g3, g4, dimension)` (0x690530) for a dimension of the type `kind`.
    /// O(n) nodes of the refresh.
    ///
    /// 1. The function deletes the two checkers again, and takes the part replacements again.
    /// 2. The type 25 gives `DCM_CHECK_RESULT_UNKNOWN`, and `g1 == g2` gives `DCM_CHECK_RESULT_NOT_POSSIBLE`, with no
    ///    refresh.
    /// 3. The partition of each g node that is not null, in the sequence g1 thru g4, gets the refresh
    ///    `update_cache(true, 1, 0, 15, null)` (0x63acd0) if its cache status is not 1.
    /// 4. The test of the dimension: refer to the module documentation.
    ///
    /// # Panics
    ///
    /// At step 4 (task T.4), and for the panics of the refresh.
    fn check_dimension(&mut self, kind: i32, g: [Option<Id<GNode>>; 4]) -> CheckResult {
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        let g = self.part_replacement(g);
        if kind == REFUSED_TYPE {
            return CheckResult::Unknown;
        }
        if g[0] == g[1] {
            return CheckResult::NotPossible;
        }
        for node in g.into_iter().flatten() {
            let p = self.partition_of(node);
            self.use_g2(p);
            if self.globals.cache_status != 1 {
                self.refresh_partition_with(p, true, 1, 15);
            }
        }
        match g {
            [_, None, _, _] => panic!("check_r (0x2dd6c0) of DCM_check_type with one geometry comes with task T.4"),
            [_, _, Some(_), _] => {
                panic!("the check of three or four geometries (0x690530) of DCM_check_type comes with task T.4")
            }
            _ => panic!(
                "DCM2_idim_sys_manager::pre_check_d_node (0x68acf0) of DCM_check_type of the type {kind} on two \
                 geometries comes with task T.4"
            ),
        }
    }

    /// `DCM2_part_replacement(g1, g2, g3, g4)` (0x797290) and `replacement` (0x797400): the replacement of each g node
    /// in one partition. O(c·n) in the part children.
    ///
    /// The first try uses the partition of `g1`, and the next tries the partition of each part child of `g1`, from the
    /// first one. In a try, each other g node that is not null is the node, if it is in the partition, else its first
    /// part child in the partition. The first try in which each g node has a replacement gives the replacements. If no
    /// try succeeds, each g node is its own replacement. Thus a g node with no part child is its own replacement.
    ///
    /// # Panics
    ///
    /// If `g1` is null: the original reads its part children with no check.
    fn part_replacement(&self, g: [Option<Id<GNode>>; 4]) -> [Option<Id<GNode>>; 4] {
        let first = g[0].expect("the first g node of DCM2_part_replacement (0x797290) is not null");
        let children = &self.g_nodes[first].part_children;
        let in_partition = |node: Id<GNode>, p: Id<Partition>| -> Option<Id<GNode>> {
            if self.partition_of(node) == p {
                return Some(node);
            }
            self.g_nodes[node]
                .part_children
                .iter()
                .copied()
                .find(|&child| self.partition_of(child) == p)
        };
        for candidate in core::iter::once(first).chain(children.iter().copied()) {
            let p = self.partition_of(candidate);
            let mut out = [Some(candidate), None, None, None];
            let found = (1..4).all(|i| match g[i] {
                None => true,
                Some(node) => {
                    out[i] = in_partition(node, p);
                    out[i].is_some()
                }
            });
            if found {
                return out;
            }
        }
        g
    }

    /// The replacements of the g nodes `nodes` (one to four, the first is g1) of a manager `add_d` (0x68e830, 0x68ea70,
    /// and 0x68ece0): [`Self::part_replacement`], then `DCM2_part_replacement::replacement(g)` (0x797400) of each
    /// node. `replacement` gives the replacement of the first place that holds the node, thus two places with one node
    /// give one replacement. O(c·n) in the part children.
    ///
    /// # Panics
    ///
    /// If `nodes` has more than four nodes.
    pub(super) fn part_replacements<const N: usize>(&self, nodes: [Id<GNode>; N]) -> [Id<GNode>; N] {
        assert!(N <= 4, "DCM2_part_replacement (0x797290) takes four g nodes or less");
        let mut g = [None; 4];
        for (place, &node) in g.iter_mut().zip(&nodes) {
            *place = Some(node);
        }
        let out = self.part_replacement(g);
        nodes.map(|node| {
            let place = g.iter().position(|&x| x == Some(node));
            place
                .and_then(|i| out[i])
                .expect("DCM2_part_replacement (0x797290) gives a replacement for each g node that is not null")
        })
    }
}
