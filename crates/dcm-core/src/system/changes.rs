//! The change marks of the nodes and the changed status of a partition (notes section 27.2).
//!
//! Each g node (+316), d node, and r node (`DCM2_v_node` +144) has a change mark: 0 "changed until `re_evaluate`"
//! (`CHANGED_UNTIL_RE_EVALUATE`), 1 "changed until `evaluate`" (`CHANGED_UNTIL_EVALUATE`), or 2 "no change". The
//! constructors write 2, and `initialise` does not write the mark. Only `changed()` (task K.4) writes 0 or 1, and
//! COMSOL does not call it. Thus each mark of a COMSOL model stays 2.
//!
//! The changed status of a partition (+2776) is 0 (no change), 1 (only marks "until `evaluate`"), 2 (only marks
//! "until `re_evaluate`"), 3 (the two kinds), or 4 (not known: calculate it again). The reset writes 4.
//!
//! The slice has no system dimension list (+144), no list at +136, and no system radius list (+152). Thus the
//! functions of this module skip these lists: they are empty. An e node is also a `DCM2_v_node`: the e list functions
//! (`worst_changed_status` 0x72f4b0, `reset_changed` 0x72f470) read and write the same mark at +144. An add of a term
//! writes the mark 0, and the reset after a solve writes 2 again (measured with `gdb` in `e2_comsol`).

use dcm_frustum::app::Application;

use super::nodes::{DNode, GNode, RNode};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::list::{NodeList, nodes_of};

/// The mark "no change": the g node constructor (0x5e4ee0) writes the qword 0x2FFFFFFFF at +312, and the v node
/// constructor (0xb85ef0) writes the qword 2 at +144.
pub const NO_CHANGE: i32 = 2;

/// The step of `worst_changed_status` for one node with the mark `mark` (0x72bed0, 0x72e090, and 0x72eea0).
///
/// The status 0 or 4 becomes `2 − mark` for a mark of 0 thru 2 (an unsigned compare in the original). The status 1
/// becomes 3 for the mark 0, and the status 2 becomes 3 for the mark 1. The other statuses do not change. Thus 3 is
/// the worst status, and a fold of this step over a list gives the worst status of the list.
#[must_use]
pub const fn worst_changed(status: i32, mark: i32) -> i32 {
    match status {
        0 | 4 if 0 <= mark && mark < 3 => 2 - mark,
        1 if mark == 0 => 3,
        2 if mark == 1 => 3,
        _ => status,
    }
}

/// `DCM2_g_node::reset_changed(a)` (0x5f4050) and `DCM2_v_node::reset_changed(a)` (0xb863a0): the mark becomes 2 if
/// `a` is false or the mark is 0. Thus `a` = true clears only the marks "until `re_evaluate`".
#[must_use]
pub const fn reset_mark(mark: i32, a: bool) -> i32 {
    if !a || mark == 0 { NO_CHANGE } else { mark }
}

impl<F: Application> System<F> {
    /// `DCM2_g_node_list::worst_changed_status(status)` (0x72bed0) on one list, from the head: the fold of
    /// [`worst_changed`] over the marks (+316). O(n).
    ///
    /// The original also walks the member list (slot 26) of each node. No node of the slice has a member list.
    #[must_use]
    pub fn g_list_worst_changed(&self, list: Id<NodeList<GNode>>, status: i32) -> i32 {
        nodes_of(&self.g_nodes, &self.g_lists, list)
            .into_iter()
            .fold(status, |s, g| worst_changed(s, self.g_nodes[g].changed))
    }

    /// `DCM2_d_node_list::worst_changed_status(status)` (0x72e090) on one list, from the head: the fold of
    /// [`worst_changed`] over the marks (+144). O(n).
    #[must_use]
    pub fn d_list_worst_changed(&self, list: Id<NodeList<DNode>>, status: i32) -> i32 {
        nodes_of(&self.d_nodes, &self.d_lists, list)
            .into_iter()
            .fold(status, |s, d| worst_changed(s, self.d_nodes[d].changed))
    }

    /// `DCM2_r_node_list::worst_changed_status(status)` (0x72eea0) on one list, from the head. The code is the code
    /// of the d list. `None` is the empty radius list of a partition with no r node. O(n).
    #[must_use]
    pub fn r_list_worst_changed(&self, list: Option<Id<NodeList<RNode>>>, status: i32) -> i32 {
        list.map_or(status, |l| {
            nodes_of(&self.r_nodes, &self.r_lists, l)
                .into_iter()
                .fold(status, |s, r| worst_changed(s, self.r_nodes[r].changed))
        })
    }

    /// `DCM2_idimension_system::calculate_changed_status()` (0x62ea90, the part after the test): the changed status
    /// (+2776) becomes the worst status of the node lists. The fold starts at 0. O(n) in the nodes.
    ///
    /// The sequence of the lists: the dimension list (+104), the system dimension list (+144), the list at +136, the
    /// radius list (+160), the system radius list (+152), the e list (+184), then the unknown (+56), the resolved
    /// (+72), and the unresolved list (+80). The slice has only the dimension list, the radius list, and the three g
    /// lists. With all marks 2, the result is 0.
    pub fn calculate_changed_status(&mut self, p: Id<Partition>) -> i32 {
        let q = &self.partitions[p];
        let (dimensions, radii) = (q.dimensions, q.radii);
        let (unknown, resolved, unresolved) = (q.unknown, q.resolved, q.unresolved);
        let mut status = self.d_list_worst_changed(dimensions, 0);
        status = self.r_list_worst_changed(radii, status);
        status = self.e_list_worst_changed(p, status);
        for list in [unknown, resolved, unresolved] {
            status = self.g_list_worst_changed(list, status);
        }
        self.partitions[p].changed_status = status;
        status
    }

    /// `DCM2_idimension_system::reset_changed(a)` (0x65a230): [`reset_mark`] on each node of the lists of
    /// [`Self::calculate_changed_status`], in the same sequence. O(n) in the nodes.
    ///
    /// The g list function (0x72bb30) also walks the member lists. No node of the slice has a member list.
    pub fn reset_changed(&mut self, p: Id<Partition>, a: bool) {
        let q = &self.partitions[p];
        let (dimensions, radii) = (q.dimensions, q.radii);
        let (unknown, resolved, unresolved) = (q.unknown, q.resolved, q.unresolved);
        for d in nodes_of(&self.d_nodes, &self.d_lists, dimensions) {
            let node = &mut self.d_nodes[d];
            node.changed = reset_mark(node.changed, a);
        }
        if let Some(radii) = radii {
            for r in nodes_of(&self.r_nodes, &self.r_lists, radii) {
                let node = &mut self.r_nodes[r];
                node.changed = reset_mark(node.changed, a);
            }
        }
        self.reset_e_changed(p, a);
        for list in [unknown, resolved, unresolved] {
            for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
                let node = &mut self.g_nodes[g];
                node.changed = reset_mark(node.changed, a);
            }
        }
    }

    /// `DCM2_idimension_system::reset_incremental_things(a)` (0x65a470). O(n) in the nodes.
    ///
    /// Each node of the resolved list (+72) loses the bit 0 of +488. With `a` and a changed status that is not 0,
    /// `reset_changed(false)` clears all marks, and the changed status becomes 0. The incremental compute status
    /// (+2816) becomes 0.
    pub fn reset_incremental_things(&mut self, p: Id<Partition>, a: bool) {
        let resolved = self.partitions[p].resolved;
        for g in nodes_of(&self.g_nodes, &self.g_lists, resolved) {
            self.g_nodes[g].flags &= !1;
        }
        self.partitions[p].incremental_status = 0;
        if a && self.partitions[p].changed_status != 0 {
            self.reset_changed(p, false);
            self.partitions[p].changed_status = 0;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::list::move_to_list;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    /// Make a system with two points, a distance between them, and a radius on a circle.
    fn system() -> (System<TestApp>, [Id<GNode>; 3]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([1.0, 0.0]));
        app.shapes.insert(3, Shape::Circle([5.0, 0.0], 1.0));
        app.dimensions.insert(9, (DType::Distance, 1.0));
        app.dimensions.insert(10, (DType::Radius, 1.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let c = s.add_g(AppPtr::from_addr(3)).expect("a circle");
        s.add_d(AppPtr::from_addr(9), g1, g2).expect("a distance");
        s.add_r(AppPtr::from_addr(10), c).expect("a radius");
        (s, [g1, g2, c])
    }

    #[test]
    fn the_step_follows_the_table_of_the_original() {
        // (status, mark 0, mark 1, mark 2, mark 3)
        for (status, out) in [
            (0, [2, 1, 0, 0]),
            (1, [3, 1, 1, 1]),
            (2, [2, 3, 2, 2]),
            (3, [3, 3, 3, 3]),
            (4, [2, 1, 0, 4]),
            (5, [5, 5, 5, 5]),
        ] {
            for (mark, expected) in out.into_iter().enumerate() {
                let mark = i32::try_from(mark).expect("a small mark");
                assert_eq!(worst_changed(status, mark), expected, "status {status}, mark {mark}");
            }
        }
        // A negative mark is a large unsigned value: no change of the status 0.
        assert_eq!(worst_changed(0, -1), 0);
        assert_eq!(
            [reset_mark(0, true), reset_mark(1, true), reset_mark(1, false)],
            [2, 1, 2]
        );
    }

    #[test]
    fn new_nodes_have_no_mark_and_give_the_status_0() {
        let (mut s, _) = system();
        let main = s.main;
        s.partitions[main].changed_status = 4;
        assert_eq!(s.calculate_changed_status(main), 0);
        assert_eq!(s.partitions[main].changed_status, 0);
        // `initialise` keeps the marks.
        s.initialise_nodes(main, false);
        assert_eq!(s.calculate_changed_status(main), 0);
    }

    #[test]
    fn the_worst_status_comes_from_all_lists() {
        let (mut s, [g1, g2, c]) = system();
        let main = s.main;
        let r = s.partitions[main].radii.expect("a radius list");
        let r = nodes_of(&s.r_nodes, &s.r_lists, r)[0];
        s.g_nodes[g1].changed = 1;
        assert_eq!(s.calculate_changed_status(main), 1);
        s.r_nodes[r].changed = 0;
        assert_eq!(s.calculate_changed_status(main), 3);
        // A node of the resolved list also counts.
        s.g_nodes[g1].changed = NO_CHANGE;
        let resolved = s.partitions[main].resolved;
        move_to_list(&mut s.g_nodes, &mut s.g_lists, g2, Some(resolved), None);
        s.g_nodes[g2].changed = 1;
        assert_eq!(s.calculate_changed_status(main), 3);
        // `reset_changed(true)` clears only the mark 0.
        s.reset_changed(main, true);
        assert_eq!((s.r_nodes[r].changed, s.g_nodes[g2].changed), (NO_CHANGE, 1));
        assert_eq!(s.calculate_changed_status(main), 1);
        s.g_nodes[c].changed = 0;
        s.reset_changed(main, false);
        assert_eq!((s.g_nodes[c].changed, s.g_nodes[g2].changed), (NO_CHANGE, NO_CHANGE));
    }

    #[test]
    fn reset_incremental_things_clears_the_marks_only_with_its_argument() {
        let (mut s, [g1, _, _]) = system();
        let main = s.main;
        let resolved = s.partitions[main].resolved;
        move_to_list(&mut s.g_nodes, &mut s.g_lists, g1, Some(resolved), None);
        s.g_nodes[g1].flags = 0x3;
        s.g_nodes[g1].changed = 1;
        s.partitions[main].changed_status = 1;
        s.reset_incremental_things(main, false);
        assert_eq!((s.g_nodes[g1].flags, s.g_nodes[g1].changed), (0x2, 1));
        assert_eq!(s.partitions[main].changed_status, 1);
        s.reset_incremental_things(main, true);
        assert_eq!(
            (s.g_nodes[g1].changed, s.partitions[main].changed_status),
            (NO_CHANGE, 0)
        );
    }
}
