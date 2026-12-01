//! `DCM2_temp_move_transforms`: the temporary move transforms of a reader in a move and evaluate (task B.5).
//!
//! A graph rule that reads the values of geometries in a move and evaluate (the last command 4 or 7 of the
//! partition) makes this object on the stack, gives it the nodes with `apply_to` (0x6ff650), reads the values in the
//! present view, and then the destructor (0x6ff260) takes the transforms away again. The constructor is inline (for
//! example in `zero_triangle`, 0xa261c0): a null system pointer (+0), an empty stack with 128 places at +8, a
//! `DCM2_flag` of the flag controller of the global data (+1064), and the byte +1088 (`reapply`) at 0.
//!
//! The port keeps the stack and the byte. The flag of the object is the membership of the stack: a node gets the
//! flag only when it goes onto the stack, and the destructor clears it when it takes the node off.

use dcm_frustum::app::Application;

use super::move_evaluate::{G_MOVE_TRANSFORM, G_MOVED, SHAPE_CHANGE};
use super::nodes::GNode;
use super::{Partition, System};
use crate::model::arena::Id;

/// The type bits of the geometries that slot 241 (`DCM2_g_node::reset_geometry_transform`, 0x591810) does not change
const NOT_GEOMETRY_BITS: u32 = 0xA70_3800;

/// One `DCM2_temp_move_transforms` object.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct TempMoveTransforms {
    /// The system (+0): slot 224 (`idim_sys`) of the first node that `apply_to` gets. The port keeps its partition.
    partition: Option<Id<Partition>>,
    /// The stack of the nodes with the flag of the object (+1032 thru +1056). The last push is at the end.
    stack: Vec<Id<GNode>>,
    /// The byte +1088. With it, a node gets slot 241 at once and its move transform again in the destructor. Without
    /// it, a node gets its move transform at once and slot 241 in the destructor.
    reapply: bool,
}

impl TempMoveTransforms {
    /// The object of the inline constructor: no system, no node, and the byte +1088 at 0. O(1).
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// The object of an inline constructor that writes 1 into the byte +1088 (`reapply`), as
    /// `analyse_ambiguous_by_dcm` (0x3691b0) does: each node gets slot 241 at once, and its move transform again in
    /// the destructor. O(1).
    #[must_use]
    pub fn reapplying() -> Self {
        Self {
            reapply: true,
            ..Self::default()
        }
    }

    /// The nodes on the stack, from the first push. O(1).
    #[must_use]
    pub fn nodes(&self) -> &[Id<GNode>] {
        &self.stack
    }
}

impl<F: Application> System<F> {
    /// `DCM2_temp_move_transforms::apply_to(a1, a2, a3, a4)` (0x6ff650): the steps of
    /// [`Self::temp_move_apply_to_gn`] for each node that is not null, in this sequence. The result is `true` if one of
    /// the four steps gives `true`. Each step runs, also after a `true`. O(n) in the nodes of the object.
    pub fn temp_move_apply_to(&mut self, t: &mut TempMoveTransforms, nodes: [Option<Id<GNode>>; 4]) -> bool {
        let mut result = false;
        for g in nodes {
            result |= self.temp_move_apply_to_gn(t, g);
        }
        result
    }

    /// `DCM2_temp_move_transforms::apply_to_gn(g)` (0x6ff400). The result is `false` for a null node and for a node
    /// that the object does not change. O(n) in the nodes of the object.
    ///
    /// 1. The object gets the partition of `g` if it has no system.
    /// 2. The last command (+2800) of that partition must be 4 or 7. `g` must not have the flag of the object, must
    ///    have the bit 26 of +488 ([`G_MOVE_TRANSFORM`]), and must not be a shape change of the model changes
    ///    (`DCM2_model_changes::is_change_shape`, 0x6f5ed0: the flags 286 of its first entry).
    /// 3. `g` gets the flag and goes onto the stack.
    /// 4. With the byte +1088, slot 241 (`reset_geometry_transform(false)`) and the result `true`. Else, if slot 62
    ///    (`original`, 0x5eef90, [`Self::split_original`]) of `g` has the bit 5 of +488 ([`G_MOVED`]) and an entry in
    ///    the model changes (`DCM2_model_changes::index`, 0x6f5e60, the first entry), `g` gets the transform of that
    ///    entry (`set_move_transform`, [`Self::set_move_transform`]) and the result is `true`. Else `false`.
    pub fn temp_move_apply_to_gn(&mut self, t: &mut TempMoveTransforms, g: Option<Id<GNode>>) -> bool {
        let Some(g) = g else {
            return false;
        };
        let p = *t.partition.get_or_insert_with(|| self.partition_of(g));
        let partition = &self.partitions[p];
        let moving = matches!(partition.last_command, 4 | 7);
        let shape = partition.model_changes.as_ref().is_some_and(|c| {
            c.nodes
                .iter()
                .position(|&x| x == g)
                .is_some_and(|i| c.flags[i] == SHAPE_CHANGE)
        });
        if !moving || t.stack.contains(&g) || self.g_nodes[g].flags & G_MOVE_TRANSFORM == 0 || shape {
            return false;
        }
        t.stack.push(g);
        if t.reapply {
            self.temp_move_reset_geometry_transform(g);
            return true;
        }
        self.temp_move_set(p, g)
    }

    /// The destructor `~DCM2_temp_move_transforms` (0x6ff260): each node of the stack, from the last push, gets
    /// slot 241 (`reset_geometry_transform(false)`) without the byte +1088, or its move transform again with the byte
    /// (the step 4 of [`Self::temp_move_apply_to_gn`]). Then the node loses the flag of the object. O(n) in the nodes.
    pub fn temp_move_release(&mut self, t: TempMoveTransforms) {
        let TempMoveTransforms {
            partition,
            mut stack,
            reapply,
        } = t;
        while let Some(g) = stack.pop() {
            match (reapply, partition) {
                (true, Some(p)) => {
                    if matches!(self.partitions[p].last_command, 4 | 7) {
                        self.temp_move_set(p, g);
                    }
                }
                _ => self.temp_move_reset_geometry_transform(g),
            }
        }
    }

    /// The set of the move transform of the steps of `apply_to_gn` and of the destructor: `true` if slot 62 of `g`
    /// has the bit 5 of +488 and an entry in the model changes of the partition `p`, and then `g` gets the transform
    /// of the first entry of that node. O(m) in the model changes.
    fn temp_move_set(&mut self, p: Id<Partition>, g: Id<GNode>) -> bool {
        let original = self.split_original(g);
        if self.g_nodes[original].flags & G_MOVED == 0 {
            return false;
        }
        let Some(changes) = &self.partitions[p].model_changes else {
            return false;
        };
        let Some(i) = changes.nodes.iter().position(|&x| x == original) else {
            return false;
        };
        let transform = changes.transforms[i];
        self.set_move_transform(g, &transform);
        true
    }

    /// Slot 241 with `false`: `DCM2_g_node::reset_geometry_transform(false)` (0x591810), which calls slot 27 of the
    /// geometry ([`Self::reset_transform`]) if the geometry has no type bit of 0xA703800. An equal size
    /// (`DCM2_equal_scalar::reset_geometry_transform`, 0x47f860) calls slot 27 of its scalar freedom with `false`.
    /// O(1).
    ///
    /// # Panics
    ///
    /// For a variable g node (`DCM2_variable_g_node::reset_geometry_transform`, 0xb7bdc0): task B.5.
    pub(crate) fn temp_move_reset_geometry_transform(&mut self, g: Id<GNode>) {
        let state = self.globals.apply_state;
        let epsilon = self.globals.resolutions.relative;
        let undone = self.globals.prepare_undone;
        if let Some(size) = self.g_nodes[g].equal_size.as_deref_mut() {
            let undo_for_dynamic = size.undo_for_dynamic;
            crate::model::scalar_freedom::reset_transform(
                &mut size.transforms,
                state,
                false,
                undo_for_dynamic,
                undone,
                epsilon,
            );
            return;
        }
        assert!(
            !self.is_variable_g(g),
            "slot 241 of a variable g node (0xb7bdc0) in DCM2_temp_move_transforms comes with task B.5"
        );
        if self.geometry(g).type_bit & NOT_GEOMETRY_BITS == 0 {
            self.reset_transform(g, false);
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;

    use super::*;
    use crate::model::transform::Transform2d;
    use crate::model::view::ApplyState;
    use crate::system::move_evaluate::ModelChanges;
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the free points 1 and 2 in a move and evaluate (the last command 4, the apply state 1). The
    /// point 1 has a model change with a translation of 0.5 and the flags `flags`. Return the system and the points.
    fn moved_points(flags: u32) -> (System<TestApp>, [Id<GNode>; 2], Transform2d) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(2, Shape::Point([1.0, 0.0]));
        let g = [1, 2].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"));
        let main = s.main;
        s.partitions[main].last_command = 4;
        let mut t = Transform2d::IDENTITY;
        t.tx = 0.5;
        s.partitions[main].model_changes = Some(ModelChanges {
            nodes: vec![g[0]],
            transforms: vec![t],
            flags: vec![flags],
        });
        s.globals.apply_state = ApplyState(1);
        (s, g, t)
    }

    #[test]
    fn a_moved_node_gets_its_move_transform_until_the_release() {
        let (mut s, g, t) = moved_points(512);
        s.g_nodes[g[0]].flags |= G_MOVE_TRANSFORM | G_MOVED;
        let mut temp = TempMoveTransforms::new();
        assert!(s.temp_move_apply_to(&mut temp, [Some(g[0]), Some(g[1]), None, Some(g[0])]));
        // The point 2 has no bit 26, and the second point 1 has the flag of the object.
        assert_eq!(temp.nodes(), &[g[0]]);
        let k = s.globals.apply_state.slot();
        assert_eq!(s.geometry(g[0]).slots.slots[k], t);
        s.temp_move_release(temp);
        assert_eq!(s.geometry(g[0]).slots.slots[k], Transform2d::IDENTITY);
        assert!(s.g_nodes[g[0]].flags & G_MOVE_TRANSFORM != 0);
    }

    #[test]
    fn a_reapplying_object_takes_the_move_transform_away_until_the_release() {
        let (mut s, g, t) = moved_points(512);
        s.g_nodes[g[0]].flags |= G_MOVE_TRANSFORM | G_MOVED;
        let k = s.globals.apply_state.slot();
        s.set_move_transform(g[0], &t);
        let mut temp = TempMoveTransforms::reapplying();
        assert!(s.temp_move_apply_to(&mut temp, [Some(g[0]), None, None, None]));
        assert_eq!(s.geometry(g[0]).slots.slots[k], Transform2d::IDENTITY);
        s.temp_move_release(temp);
        assert_eq!(s.geometry(g[0]).slots.slots[k], t);
    }

    #[test]
    fn a_node_with_no_model_change_goes_onto_the_stack_with_no_transform() {
        let (mut s, g, _) = moved_points(512);
        s.g_nodes[g[1]].flags |= G_MOVE_TRANSFORM | G_MOVED;
        let mut temp = TempMoveTransforms::new();
        assert!(!s.temp_move_apply_to(&mut temp, [None, Some(g[1]), None, None]));
        assert_eq!(temp.nodes(), &[g[1]]);
        let k = s.globals.apply_state.slot();
        assert_eq!(s.geometry(g[1]).slots.slots[k], Transform2d::IDENTITY);
        s.temp_move_release(temp);
    }

    #[test]
    fn apply_to_changes_nothing_outside_a_move_and_evaluate_and_for_a_shape_change() {
        let (mut s, g, _) = moved_points(SHAPE_CHANGE);
        s.g_nodes[g[0]].flags |= G_MOVE_TRANSFORM | G_MOVED;
        let mut temp = TempMoveTransforms::new();
        assert!(!s.temp_move_apply_to(&mut temp, [Some(g[0]), None, None, None]));
        assert!(temp.nodes().is_empty());
        let main = s.main;
        s.partitions[main].last_command = 0;
        s.partitions[main].model_changes.as_mut().expect("the changes").flags[0] = 512;
        let mut temp = TempMoveTransforms::new();
        assert!(!s.temp_move_apply_to(&mut temp, [Some(g[0]), None, None, None]));
        assert!(temp.nodes().is_empty());
        s.temp_move_release(temp);
    }
}
