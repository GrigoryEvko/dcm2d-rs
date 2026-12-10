//! The g2 globals of each partition: `DCM2_g2_globals` (0xB8 bytes, the constructor 0x5a5f80 of the global data
//! makes one for each partition at global data +256).
//!
//! The original keeps one g2 globals object for each partition. Thus the apply-transforms state, the cache status,
//! the accuracies, and the model box of one partition do not change when a different partition solves. The port
//! keeps the values of one partition (the active partition) in [`Globals`], and the values of the other partitions
//! in [`Partition::g2`]. [`System::use_g2`] changes the active partition. The manager calls it before each step of a
//! partition: the refresh, the solve, and the output.
//!
//! An example of the effect: after a solve with the plan of the last solve, slot 1 of a geometry is the inverse of
//! slot 0. The output of the partition reads its own state 4 (slot 0 ∘ slot 1). The output of the last partition
//! writes the state 0 into its own g2 globals only.

use dcm_frustum::app::Application;

use super::model_box::ModelBox;
use super::prepare::Box2;
use super::{Globals, Partition, System};
use crate::manager::Resolutions;
use crate::model::arena::Id;
use crate::model::view::ApplyState;

/// The values of the g2 globals of one partition that the port keeps. Each field gives its offset.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct G2Globals {
    /// The apply-transforms state (+0)
    pub apply_state: ApplyState,
    /// The last apply-transforms state (`set_last_apply_transforms`, 0x5a6580)
    pub last_apply_state: ApplyState,
    /// The byte "correct s indices required" (+8)
    pub correct_s_indices_required: bool,
    /// The model box (the `D3U_box2` at +16)
    pub model_box: Box2,
    /// The `DCM2_model_box` of option 1038100 (the pointer at +72)
    pub x2d_model_box: Option<ModelBox>,
    /// The linear accuracy (+88)
    pub linear_accuracy: f64,
    /// The incremental accuracy (+96)
    pub incremental_accuracy: f64,
    /// The cache status (+108)
    pub cache_status: i32,
    /// The byte +136: the incremental path of `prepare(2)` writes 1
    pub prepare_undone: bool,
    /// The byte +138: the root writes
    pub root_writes: bool,
    /// The byte +104: `solving_for_foa` (refer to [`Globals::solving_for_foa`])
    pub solving_for_foa: bool,
}

impl G2Globals {
    /// The values of a new partition: the constructor of the g2 globals (0x5a5f80 calls it) and the partition
    /// constructor (0x63ed40), which writes the linear accuracy `((E·L)·0.2)/A` into +88 and +96, and the dword
    /// 0x10000 at +136. The partition constructor also calls `set_apply_transforms(1)` (measured with a watchpoint),
    /// thus the state is 1 until the output of the first solve of the partition.
    #[must_use]
    pub fn new(resolutions: &Resolutions) -> Self {
        let linear_accuracy = ((resolutions.relative * resolutions.linear) * 0.2) / resolutions.angular;
        Self {
            apply_state: ApplyState(1),
            last_apply_state: ApplyState(0),
            correct_s_indices_required: false,
            model_box: Box2::UNSET,
            x2d_model_box: None,
            linear_accuracy,
            incremental_accuracy: linear_accuracy,
            cache_status: 0,
            prepare_undone: false,
            root_writes: true,
            solving_for_foa: false,
        }
    }

    /// Copy the values of the active partition from the globals.
    #[must_use]
    pub const fn save(globals: &Globals) -> Self {
        Self {
            apply_state: globals.apply_state,
            last_apply_state: globals.last_apply_state,
            correct_s_indices_required: globals.correct_s_indices_required,
            model_box: globals.model_box,
            x2d_model_box: globals.x2d_model_box,
            linear_accuracy: globals.linear_accuracy,
            incremental_accuracy: globals.incremental_accuracy,
            cache_status: globals.cache_status,
            prepare_undone: globals.prepare_undone,
            root_writes: globals.root_writes,
            solving_for_foa: globals.solving_for_foa,
        }
    }

    /// Copy the values into the globals.
    pub const fn load(&self, globals: &mut Globals) {
        globals.apply_state = self.apply_state;
        globals.last_apply_state = self.last_apply_state;
        globals.correct_s_indices_required = self.correct_s_indices_required;
        globals.model_box = self.model_box;
        globals.x2d_model_box = self.x2d_model_box;
        globals.linear_accuracy = self.linear_accuracy;
        globals.incremental_accuracy = self.incremental_accuracy;
        globals.cache_status = self.cache_status;
        globals.prepare_undone = self.prepare_undone;
        globals.root_writes = self.root_writes;
        globals.solving_for_foa = self.solving_for_foa;
    }
}

impl<F> System<F> {
    /// The g2 globals of the partition `p` with no change of the active partition: the values of [`System::globals`]
    /// for the active partition, else the saved values, or the values of a new partition ([`G2Globals::new`]). O(1).
    #[must_use]
    pub fn partition_g2(&self, p: Id<Partition>) -> G2Globals {
        if p == self.g2_owner {
            G2Globals::save(&self.globals)
        } else {
            self.partitions[p]
                .g2
                .unwrap_or_else(|| G2Globals::new(&self.globals.resolutions))
        }
    }

    /// Write the apply-transforms state (g2 globals +0) of the partition `p` with no change of the active partition
    /// (`DCM2_g2_globals::set_apply_transforms`, 0x5a6570, on the g2 globals of `p`). O(1).
    pub fn set_partition_apply_state(&mut self, p: Id<Partition>, state: ApplyState) {
        if p == self.g2_owner {
            self.globals.apply_state = state;
        } else {
            let mut g2 = self.partition_g2(p);
            g2.apply_state = state;
            self.partitions[p].g2 = Some(g2);
        }
    }
}

impl<F: Application> System<F> {
    /// Make the g2 globals of the partition `p` the active values in [`System::globals`]. O(1).
    ///
    /// The values of the active partition go into its [`Partition::g2`], unless that partition was deleted. A
    /// partition with no saved values gets the values of a new partition ([`G2Globals::new`]).
    pub fn use_g2(&mut self, p: Id<Partition>) {
        if self.g2_owner == p {
            return;
        }
        // The writes of the Newton solvers go to the statuses of the g2 globals that were active at their time.
        self.flush_solve_statuses();
        let saved = G2Globals::save(&self.globals);
        if let Some(owner) = self.partitions.get_mut(self.g2_owner) {
            owner.g2 = Some(saved);
        }
        let values = self.partitions[p]
            .g2
            .take()
            .unwrap_or_else(|| G2Globals::new(&self.globals.resolutions));
        values.load(&mut self.globals);
        self.g2_owner = p;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::TestApp;

    #[test]
    fn each_partition_keeps_its_own_values() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let main = s.main;
        let fresh = G2Globals::save(&s.globals);
        assert_eq!(fresh, G2Globals::new(&s.globals.resolutions));
        let other = s.partitions.insert(Partition::new(&mut s.g_lists, &mut s.d_lists));
        s.globals.apply_state = ApplyState(4);
        s.globals.linear_accuracy = 3.0;
        s.use_g2(other);
        // A new partition gets the values of the constructor.
        assert_eq!(G2Globals::save(&s.globals), fresh);
        s.globals.apply_state = ApplyState(0);
        s.use_g2(main);
        assert_eq!((s.globals.apply_state, s.globals.linear_accuracy), (ApplyState(4), 3.0));
        s.use_g2(other);
        assert_eq!(s.globals.apply_state, ApplyState(0));
        // The values of a deleted partition go.
        s.partitions.remove(other);
        s.globals.apply_state = ApplyState(7);
        s.use_g2(main);
        assert_eq!(s.globals.apply_state, ApplyState(4));
    }
}
