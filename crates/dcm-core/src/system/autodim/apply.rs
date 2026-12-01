//! The application of the candidates: `DCM2_idimension_system::apply_dimensions` (0x2a96a0) and
//! `DCM2_autodim_applier` (0x2a66d0 thru 0x2a9440).

use dcm_frustum::app::Application;
use dcm_frustum::automatic::Automatic;

use super::super::{Partition, System};
use super::{AutodimRun, ModelChecker};
use crate::model::arena::Id;

impl<F: Application + Automatic> System<F> {
    /// `DCM2_idimension_system::apply_dimensions(checker, block, degree)` (0x2a96a0): an applier
    /// (`DCM2_autodim_applier`, 0x2a66d0) with the partition, the checker, `block`, the degree of singularity before
    /// the candidates (+3088), and the heap. Then `DCM2_autodim_applier::apply` (0x2a9440). The result is `false` if
    /// the application stopped the auto-dimension or a step failed. O(n²) in the nodes for each evaluate.
    ///
    /// `apply`:
    ///
    /// 1. The abort test with no reset gives `false`.
    /// 2. An empty heap (+32 is 0): `autodim_evaluate`, and on success the status output of the resolved list
    ///    (`DCM2_g_node_list::output_status(0, false)`).
    ///
    /// # Panics
    ///
    /// For a heap with candidates: `cache_candidate_dimensions` (0x2a67e0), `apply_all_at_once` (0x2a9070), and
    /// `apply_one_at_a_time` (0x2a8980) have no port yet.
    pub(crate) fn apply_dimensions(
        &mut self,
        run: &mut AutodimRun,
        checker: &mut ModelChecker,
        block: bool,
        degree: i32,
    ) -> bool {
        let _ = (checker, block, degree);
        let p = run.p;
        if self.user_abort(false) {
            return false;
        }
        let candidates = run.heap.as_ref().map_or(0, Vec::len);
        if candidates == 0 {
            return self.evaluate_and_output(p);
        }
        panic!(
            "DCM2_autodim_applier::apply_one_at_a_time (0x2a8980) of {candidates} candidate dimensions comes with task \
             C.1ff (part b)"
        )
    }

    /// `autodim_evaluate`, then on success `DCM2_g_node_list::output_status(0, false)` of the resolved list (+72).
    /// The result is the result of the evaluate. O(n²) in the nodes.
    fn evaluate_and_output(&mut self, p: Id<Partition>) -> bool {
        if !self.autodim_evaluate(p) {
            return false;
        }
        let resolved = self.partitions[p].resolved;
        self.g_list_output_status(resolved, false);
        true
    }

    /// The end of `clean_up_autodim` (0x2a4120): slot 21 (`erase`) of the head of the auto-dimension d list (+2912)
    /// until it is empty, then of the r list (+2920). O(n) in the nodes.
    pub(crate) fn erase_auto_nodes(&mut self, p: Id<Partition>) {
        let list = self.partitions[p].auto_dimensions;
        while let Some(d) = self.d_lists[list].head() {
            self.erase_d_node(d);
        }
        if let Some(list) = self.partitions[p].auto_radii {
            while let Some(r) = self.r_lists[list].head() {
                self.erase_r_node(r);
            }
        }
    }
}
