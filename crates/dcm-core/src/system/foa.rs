//! The first-order analysis (FOA) and the first-order test of the original: the C++ backdoor
//! `DCM2_test_FO_generation(void *, DCM_solving_mode)` (0x2b2b40), task C.1nn.
//!
//! # What the original does
//!
//! The backdoor calls `DCM2_idim_sys_manager::test_fo_generation(mode)` (0x539b30, [`System::test_fo_generation`]):
//!
//! 1. `reset(false, false)` of the manager (slot 13), `partition()`, and `update_cache_if_required(0)`.
//! 2. An array of `int` with n + 1 entries for the n partitions. The first entry is the count: n + 1 minus the
//!    partitions with no d node, no r node, and no e node (`has_no_dims_radii_eqns`, 0x63c240). Each other partition,
//!    from the head of the partition list, adds one entry: `DCM2_idimension_system::test_fo_generation(mode)`
//!    (0x5398f0, [`System::partition_test_fo_generation`]).
//! 3. `reset(false, false)` again. The journal gives the array (`D3U_jarray_int`), and the C runner of the oracle logs
//!    only the count.
//!
//! The test of a partition gives one code:
//!
//! - −1 if `model_supported_for_foa(false)` (0x535ae0) refuses the model before the evaluate, or
//!   `resolved_model_supported_for_foa` (0x5359e0) refuses it after the evaluate.
//! - Else the test sets option 10020 (`FANALYSE_OVERDEFINED`, it stays on), sets `solving_for_foa` (the g2 globals
//!   byte +104, [`super::Globals::solving_for_foa`]) and the byte +8 (`correct_s_indices_required`), and calls
//!   `DCM2_idimension_system::evaluate(0, null, mode)` (0x64f570): the evaluate of the partition with no output to
//!   the application. Then `solving_for_foa` is 0 again.
//! - 3 for a degree of singularity (+3088) more than 0, 2 or 5 for an over-defined model (5 if the unresolved list is
//!   empty), 4 for a compute failure, and 6 for more constraints (+2452) than freedoms (+2448).
//! - Else the apply state 1, the reset of the transforms of the resolved list and of the dimension list, and
//!   `create_first_order_representation` (0x539430): 10 for its result 0, 50 for a result other than 0, 1, and −1,
//!   −1 for −1, and for the result 1 the comparison of the freedoms with the analysis: 1 if the freedoms (+2448)
//!   minus the constraints (+2452) differ from the independent freedoms of the processor (the freedoms whose slot 30
//!   gives `false`) minus the count +408 of the processor, else 0. The processor is deleted at the end.
//!
//! `solving_for_foa` changes about twenty readers of the solve (refer to [`System::solving_for_foa`]), and the
//! evaluate of the test is the only writer of the flag outside the analysis.
//!
//! # The first-order analysis
//!
//! `create_first_order_representation` makes a `DCM2_foa_processor` (0xC38 bytes, vtable 0xDD33B0) for the partition:
//! the derivative scales of the model box, six freedom lists (`dependent_freedoms`, `independent_freedoms`,
//! `fixed_freedoms`, `solving_freedoms`, `local_supports`, and `system_supports`), the list `foa_g_nodes`, and the
//! stacks of the generating objects. `DCM2_foa_processor::generate` (0x538d50) then gives each node of the resolved
//! list its FOA data (`DCM2_g_node::generate_foa_data`, 0x2d9f00, the g node +408): a `DCM2_foa_g_data` that collects
//! the freedoms of the node and of its supports (`DCM2_foa_freedom_node`, `DCM2_foa_auxiliary_freedom_node` of
//! `create_aux` 0xaceb20, and the generalised freedoms), writes the derivatives of the constraints into the matrices
//! of the node, and with a singular value decomposition (`DCM2_foa_data::singular_value_decomposition`, 0x529280,
//! `form_nr_svd` of the internal maths frustum) finds which freedoms of the node depend on the freedoms of its
//! supports (`DCM2_foa_data::generalise_freedoms`, 0x529c50, and `record_dependence`). The p nodes of each node get
//! their data after the walk (`DCM2_p_node::generate_foa_data`, 0x534c60).
//!
//! # How the port fits it
//!
//! The FOA reads the node graph of the partition and writes nothing into it that stays after the test: the processor
//! and each FOA data go at the end. Thus the port keeps all FOA data in one processor value of the test (no field in
//! [`super::nodes::GNode`] or [`super::nodes::DNode`]): the FOA data of a node is an entry of a map from the arena
//! identifier ([`crate::model::arena::Id`]) of the node, and each freedom node refers to its g node, d node, or v
//! node with the same identifiers. The freedom lists of the original are lists of these freedom nodes. Thus the
//! analysis walks the arenas and the lists of the system, as each other part of the port does, and no second graph
//! exists. The original keeps the pointer of the data in the node (+408 of a g node, +224 of a p node), and its
//! destructor walks the lists again to clear them: the map has the same lookups with no clean-up walk.
//!
//! The module [`model`] has the values of the processor, and its documentation gives the structure. Two points are
//! better structured than the original:
//!
//! - No clean-up walk. The destructor of the processor (0x5366d0) walks the lists of the partition to clear the
//!   pointers of the FOA data in the nodes (`clean_all_lists`, `null_foa_data`). The maps of the processor go with
//!   it.
//! - No hash table walk. The hash table of a freedom node (+144) is a map, because the original only looks into it.
//!
//! # What the port has
//!
//! The backdoor, the manager and partition layers of the test, `solving_for_foa` and its readers in the evaluate, the
//! two support tests, and the analysis of the nodes of points, lines, circles, and curves with constraints between
//! them (module [`generate`]) and its matrix steps (module [`linear`]): the freedoms of each node, the derivative
//! matrices of its constraints and of its radius constraints (`DCM2_foa_r_node_data`, also in a
//! `DCM2_foa_g_node_if_data`), the generalised freedoms of the singular value decomposition, and the dependence on the
//! freedoms of the supports. The module [`parameters`] has the help parameters of the alias parametric ends, their
//! parameter equations, and the p node data. The module [`numerical`] has the data of a numerical g node, with
//! `DCM2_subdiagram::process_for_foa`. The other classes of FOA data and the singular tangent cases stop with
//! a named stop that gives the function of the original.

pub mod enode;
pub mod generate;
pub mod linear;
pub mod model;
pub mod numerical;
pub mod parameters;
pub mod regenerating;
pub mod resolved;
pub mod sets;
pub mod variable;

use dcm_frustum::app::Application;
use dcm_types::enums::SolvingMode;

use super::nodes::{DNode, GNode};
use super::refresh::ManagerCall;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::list::nodes_of;
use crate::model::view::ApplyState;

/// The task of the first-order analysis, for the texts of the named stops.
pub const TASK: &str = "C.1nn";

/// The manager call of the refresh of the first-order test: `update_cache_if_required(0)`.
const TEST_CALL: ManagerCall = ManagerCall(0);

/// The mask of `update_cache` in `update_cache_if_required` (0x69a9f0): all four parts of the refresh.
const FULL_MASK: u32 = 15;

/// The key of option 10020 (`FANALYSE_OVERDEFINED`): `set_analyse_overdefined` (0x68b880) writes it.
const ANALYSE_OVERDEFINED: i32 = 10_020;

/// The set type bits of a geometry (+28): a set has one of them.
const SET_BITS: u32 = 0x400_0380;

/// Stop at a function of the first-order analysis that has no port.
///
/// # Panics
///
/// Always.
#[track_caller]
pub(crate) fn not_ported(what: &str, address: u32) -> ! {
    panic!("{what} ({address:#x}) of the first-order analysis has no port (task {TASK})")
}

impl<F: Application> System<F> {
    /// `DCM2_idimension_system::solving_for_foa()` (0x535d80) of the partition `p`: the g2 globals byte +104. O(1).
    ///
    /// The readers in the solve: `set_solving_mode`, `correct_s_indices_required`, `resolve_singular_subsystems`,
    /// `resolve_level`, `pre_resolve`, `seek_numerical`, `resolve_geometries`, the singular tests of the s indices
    /// (`DCM2_s_index_data::singular` with the tolerance 1e-8), the splits, the local subdiagrams, the numeric
    /// subdiagrams (the fix of the translational and rotational freedoms), and the partial resolves.
    #[must_use]
    pub fn solving_for_foa(&self, p: Id<Partition>) -> bool {
        if p == self.g2_owner {
            self.globals.solving_for_foa
        } else {
            self.partitions[p].g2.is_some_and(|g2| g2.solving_for_foa)
        }
    }

    /// `DCM2_idimension_system::set_solving_for_foa(on)` (0x535d50) on the active g2 globals: the byte +104 gets `on`,
    /// and `on` also sets the byte +8 (`correct_s_indices_required`) if it is clear. O(1).
    fn set_solving_for_foa(&mut self, on: bool) {
        self.globals.solving_for_foa = on;
        if on {
            self.globals.correct_s_indices_required = true;
        }
    }

    /// `DCM2_test_FO_generation(ds, mode)` (0x2b2b40): the journal lines `ds` and `ds returning [array]` with the
    /// comment `Backdoor call`, and between them [`Self::test_fo_generation`]. The array is the result of that
    /// function. O(n) in the partitions, plus the evaluates and the analyses.
    ///
    /// # Panics
    ///
    /// Where [`Self::test_fo_generation`] panics.
    pub fn test_fo_generation_backdoor(&mut self, mode: SolvingMode) -> Vec<i32> {
        let system = self.app.journal_system();
        let first = |l: &mut d3u::journal::Line<'_>| {
            l.pointer(system);
        };
        let work = |s: &mut Self| s.test_fo_generation(mode);
        crate::journal::backdoor(self, "DCM2_test_FO_generation", first, work, |l, array: &Vec<i32>| {
            l.pointer(system).returning();
            // `operator<<(D3U_journal&, const D3U_jarray_int&)` (0xb6ea80): `[`, each value as `%d`, and `]`, with
            // the count of the first entry. The array is never null.
            l.token("[");
            for &value in array {
                l.int(value);
            }
            l.token("]");
        })
    }

    /// `DCM2_idim_sys_manager::test_fo_generation(mode)` (0x539b30): the first-order test of each partition. The
    /// result starts with its count: the partition count plus 1, minus the partitions with no d node, no r node, and no
    /// e node. O(n) in the partitions, plus the evaluates and the analyses.
    ///
    /// 1. `reset(false, false)` (slot 13, [`Self::reset_manager`]), `partition()`, and `update_cache_if_required(0)`
    ///    (0x69a9f0): the refresh with the call 0 and the mask 15 on the stack of `stack_partitions` (the slot
    ///    `configured` of the manager is the base function, thus the refresh always runs).
    /// 2. Each partition from the head of the partition list: [`Self::has_no_dims_radii_eqns`] decreases the count,
    ///    else the next entry is [`Self::partition_test_fo_generation`].
    /// 3. `reset(false, false)` again.
    ///
    /// The g2 globals of each partition become active for its test, as for the solves of the manager.
    ///
    /// # Panics
    ///
    /// Where [`Self::partition_test_fo_generation`] panics.
    pub fn test_fo_generation(&mut self, mode: SolvingMode) -> Vec<i32> {
        self.reset_manager(false, false);
        self.partition();
        let stack = self.stack_partitions();
        self.update_cache(&stack, TEST_CALL, FULL_MASK);
        let order = self.partition_list.clone();
        let total = i32::try_from(order.len() + 1).unwrap_or(i32::MAX);
        let mut array = vec![total];
        for p in order {
            if self.has_no_dims_radii_eqns(p) {
                array[0] -= 1;
            } else {
                let result = self.partition_test_fo_generation(p, mode);
                array.push(result);
            }
        }
        self.reset_manager(false, false);
        self.send_frustum_reads();
        array
    }

    /// `DCM2_idimension_system::has_no_dims_radii_eqns()` (0x63c240): the dimension list (+104), the radius list
    /// (+160), and the e node list (+184) are empty. O(1).
    #[must_use]
    pub fn has_no_dims_radii_eqns(&self, p: Id<Partition>) -> bool {
        let partition = &self.partitions[p];
        self.d_lists[partition.dimensions].is_empty()
            && partition.radii.is_none_or(|l| self.r_lists[l].is_empty())
            && partition.equations.is_none_or(|l| self.e_lists[l].is_empty())
    }

    /// `DCM2_idimension_system::test_fo_generation(mode)` (0x5398f0) of the partition `p`. Refer to the module
    /// documentation for the codes. O(n) in the nodes, plus the evaluate and the analysis.
    ///
    /// # Panics
    ///
    /// Where the evaluate panics, and at the analysis ([`Self::create_first_order_representation`]).
    pub fn partition_test_fo_generation(&mut self, p: Id<Partition>, mode: SolvingMode) -> i32 {
        self.use_g2(p);
        if !self.model_supported_for_foa(p, false) {
            return -1;
        }
        // `set_analyse_overdefined(true)` (0x68b880): `set_option_internal(1, false)`, with no post-change reset.
        let _ = self.globals.options.set_key(ANALYSE_OVERDEFINED, 1, || false);
        self.set_solving_for_foa(true);
        self.evaluate_partition(p, mode);
        self.use_g2(p);
        self.globals.solving_for_foa = false;
        if !self.resolved_model_supported_for_foa(p) {
            return -1;
        }
        if self.partitions[p].singularity_degree > 0 {
            return 3;
        }
        if self.foa_any_overdefined(p) {
            return if self.g_lists[self.partitions[p].unresolved].is_empty() {
                5
            } else {
                2
            };
        }
        if self.any_compute_failures(p) {
            return 4;
        }
        let [freedoms, constraints] = self.partitions[p].balance_counts;
        if freedoms < constraints {
            return 6;
        }
        self.set_apply_transforms(p, ApplyState(1));
        self.reset_resolved_transforms(p);
        self.reset_dimension_transforms(p);
        let (result, processor) = self.create_first_order_representation(p);
        match result {
            0 => 10,
            1 => {
                // Slot 30 (`a_system_variable(true)`) of each independent freedom: the freedoms that are not system
                // variables.
                let independent = processor
                    .list_nodes(processor.named.independent)
                    .into_iter()
                    .filter(|&f| !self.foa_constraint_a_system_variable(&processor, f))
                    .count();
                let independent = i32::try_from(independent).unwrap_or(i32::MAX);
                i32::from(freedoms - constraints != independent - processor.count_408)
            }
            -1 => -1,
            _ => 50,
        }
    }

    /// `DCM2_idimension_system::any_overdefined(false)` (0x535800) with the e node list: [`Self::any_overdefined`],
    /// or an e node of the e node list (+184, `DCM2_v_node_list::any_overdefined(false)`, 0x72fb00) with the public
    /// status 3 (`D_OVER_DEFINED`). O(n).
    fn foa_any_overdefined(&self, p: Id<Partition>) -> bool {
        self.any_overdefined(p)
            || self.partitions[p].equations.is_some_and(|list| {
                nodes_of(&self.e_nodes, &self.e_lists, list)
                    .into_iter()
                    .any(|e| self.e_nodes[e].status == 3)
            })
    }

    /// `DCM2_idimension_system::resolved_model_supported_for_foa()` (0x5359e0): each node of the resolved list (+72),
    /// from the head, is not a copy node (slot 304), has a computing object type (slot 58) that is not 8, 9, or 10, and
    /// passes `supported_gnode(g, true, false)` (`supported_g_node`). The members of a set (the type bits
    /// 0x4000380 at +28, the list of slot 26) get the same test. O(n + m) in the nodes and the members.
    #[must_use]
    pub fn resolved_model_supported_for_foa(&self, p: Id<Partition>) -> bool {
        let accepted = |g: Id<GNode>| {
            self.g_nodes[g].copy_of.is_none()
                && !(8..=10).contains(&self.lc_computing_object_type(g))
                && self.supported_g_node(g, true, false)
        };
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].resolved) {
            if !accepted(g) {
                return false;
            }
            if self.geometry(g).type_bit & SET_BITS != 0 {
                let members = self.set_members_list(g);
                if !nodes_of(&self.g_nodes, &self.g_lists, members)
                    .into_iter()
                    .all(accepted)
                {
                    return false;
                }
            }
        }
        true
    }

    /// The path of `supported_gnode(g, a2, a3)` (0x535610) for a parametric curve or a conic (the types 4 and 6).
    /// O(b) in the bonds of `g` and of its partner.
    ///
    /// With `a3` each branch gives `true`, and the tests have no side effect. Else:
    ///
    /// 1. If `g` is not unmovable (slot 94 with `false`): its offset base (slot 13 of the node data) that is
    ///    `currently_regenerating` or `a_regenerated_parametric(false)` goes to step 4.
    /// 2. With not exactly one active bond (+16 of the list +168), or with the bit 0 of the flag word +296 of the d node
    ///    of the head bond clear, step 4. Else P is the other node of that bond (the head of the list +64 of the bond).
    /// 3. If P is unmovable, or if the offset base of P is not `currently_regenerating` and not
    ///    `a_regenerated_parametric(false)`: step 4. Else `false`.
    /// 4. Not `regenerating_depending_on_regenerating(g)` ([`Self::regenerating_depending_on_regenerating`]).
    pub(crate) fn supported_regenerated_curve(&self, g: Id<GNode>, a3: bool) -> bool {
        if a3 {
            return true;
        }
        let regenerated = |x: Id<GNode>| {
            let base = self.offset_base(x);
            self.currently_regenerating(base) || self.a_regenerated_parametric(base, false)
        };
        let last = !self.regenerating_depending_on_regenerating(g);
        if self.foa_regenerating(g) {
            return last;
        }
        let bonds = self.active_bonds(g);
        let [h] = bonds[..] else {
            return last;
        };
        if self.d_nodes[self.bonds[h].d_node].flags & 1 == 0 {
            return last;
        }
        let partner = self.other_node(h);
        if self.unmovable(partner) || !regenerated(partner) {
            return last;
        }
        false
    }

    /// The static `DCM2_foa_processor::regenerating(g)` (0x537710): `false` for an unmovable node (slot 94 with
    /// `false`), else the offset base of `g` (slot 13 of the node data) is [`Self::currently_regenerating`] or
    /// `a_regenerated_parametric(false)`. O(b) in the bonds.
    pub(crate) fn foa_regenerating(&self, g: Id<GNode>) -> bool {
        if self.unmovable(g) {
            return false;
        }
        let base = self.offset_base(g);
        self.currently_regenerating(base) || self.a_regenerated_parametric(base, false)
    }

    /// `DCM2_g_node::currently_regenerating()` (0x795300): an active bond (the count +16 of the list +168, from the
    /// head) whose d node is not between rigid nodes (slot 147 with `false`), has the type 15 or 24, and has `g` as
    /// the g node of its first bond (the list +120). The bits of the types 43 and 66 of the mask 0x40080000001 give
    /// no result, because the original compares the type with 24 again. O(b) in the bonds.
    pub(crate) fn currently_regenerating(&self, g: Id<GNode>) -> bool {
        self.active_bonds(g).into_iter().any(|h| {
            let d = self.bonds[h].d_node;
            matches!(self.d_nodes[d].kind.0, 15 | 24)
                && !self.foa_between_rigid(d)
                && self.bonds[self.d_nodes[d].bonds[0]].g_node == g
        })
    }

    /// The static `regenerating_depending_on_regenerating(g)` (0x535370): with [`Self::currently_regenerating`], an
    /// active bond of `g` whose d node is not of the type 66, is not between rigid nodes (slot 147 with `false`), has
    /// `g` as its dependent (`DCM2_d_node::dependent`, 0x795270), and whose other node is currently regenerating. O(b²)
    /// in the bonds.
    pub(crate) fn regenerating_depending_on_regenerating(&self, g: Id<GNode>) -> bool {
        if !self.currently_regenerating(g) {
            return false;
        }
        self.active_bonds(g).into_iter().any(|h| {
            let d = self.bonds[h].d_node;
            self.d_nodes[d].kind.0 != 66
                && !self.foa_between_rigid(d)
                && self.d_dependent(d) == Some(g)
                && self.currently_regenerating(self.other_node(h))
        })
    }

    /// `DCM2_g_node_list::reset_transforms()` (0x728a00) of the resolved list (+72) of the partition `p`: slot 27
    /// (`reset_transform(false)`) of slot 20 (`geometry_freedom`) of the geometry of each node, also for the members
    /// of a set (slot 26). O(n) in the nodes and the members.
    fn reset_resolved_transforms(&mut self, p: Id<Partition>) {
        let resolved = self.partitions[p].resolved;
        self.reset_list_transforms(resolved);
    }

    /// `DCM2_d_node_list::reset_transform()` (0x72e210) of the dimension list (+104) of the partition `p`:
    /// `DCM2_v_node::reset_transform` (0xb863c0) of each d node, which calls `DCM2_dimension_data::reset_transform(false)`
    /// (0x3870e0) of its dimension data (+112). Each end (+32, +40) with a help object (+24) gets slot 24 of the help
    /// object with `false`: `DCM2_help_parameter::reset_transform` (0x61a9d0) or `DCM2_help_vector::reset_transform`
    /// (0x61ad40). O(d) in the d nodes.
    ///
    /// # Panics
    ///
    /// For a help point that is neither a help parameter nor a help vector: the help points come with task G.7.
    fn reset_dimension_transforms(&mut self, p: Id<Partition>) {
        let state = self.globals.apply_state;
        let undone = self.globals.prepare_undone;
        for d in nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].dimensions) {
            self.reset_d_help_transforms(d, state, undone);
        }
    }

    /// The help objects of [`Self::reset_dimension_transforms`] for one d node. O(1).
    fn reset_d_help_transforms(&mut self, d: Id<DNode>, state: ApplyState, undone: bool) {
        let data = &mut self.d_nodes[d].data;
        for end in 0..2 {
            match (data.parameters[end].as_mut(), data.vectors[end].as_mut()) {
                (Some(e), _) => e.help.reset_transform(state, false, undone),
                (None, Some(e)) => e.reset_transform(state, false, undone),
                (None, None) => assert!(
                    !data.help_points[end],
                    "DCM2_dim_end::reset_transform (0x389bc0) of a help point: the help points come with task G.7"
                ),
            }
        }
    }

    /// `DCM2_idimension_system::create_first_order_representation()` (0x539430) of the partition `p`: the processor
    /// of the analysis (`foa_processor`) and `DCM2_foa_processor::generate` (0x538d50, `foa_generate` of the module
    /// [`generate`]). The result is 2 for a user abort, 1 with no error, and 0 with an error, and the
    /// processor. After the analysis the byte +104 is 0 again, and the byte +8 (`correct_s_indices_required`) gets its
    /// value before the analysis (not after an abort). O(n) in the nodes, plus each generation.
    ///
    /// # Panics
    ///
    /// At a part of the analysis that has no port (refer to the module documentation).
    pub fn create_first_order_representation(&mut self, p: Id<Partition>) -> (i32, model::FoaProcessor) {
        let mut processor = self.foa_processor();
        let saved = self.globals.correct_s_indices_required;
        let Some(errors) = self.foa_generate(p, &mut processor) else {
            return (2, processor);
        };
        self.globals.solving_for_foa = false;
        self.globals.correct_s_indices_required = saved;
        (i32::from(!errors), processor)
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;

    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    /// A system with one free point: its partition has no d node, no r node, and no e node.
    fn system_with_point() -> (System<TestApp>, Id<GNode>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([1.0, 2.0]));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = s.add_g(AppPtr::from_addr(1)).expect("a point");
        (s, g)
    }

    #[test]
    fn a_model_with_no_dimension_gives_only_the_count() {
        // The original: the count n + 1 of the partitions, minus 1 for each partition with no d, r, or e node.
        let (mut s, g) = system_with_point();
        assert!(s.has_no_dims_radii_eqns(s.partition_of(g)));
        assert_eq!(s.test_fo_generation(SolvingMode::StandardSolve), vec![1]);
    }

    #[test]
    fn solving_for_foa_also_sets_the_byte_of_the_s_indices() {
        let (mut s, g) = system_with_point();
        let p = s.partition_of(g);
        s.use_g2(p);
        s.globals.correct_s_indices_required = false;
        s.set_solving_for_foa(true);
        assert!(s.solving_for_foa(p) && s.globals.correct_s_indices_required);
        // The test writes 0 after the evaluate, and the byte +8 stays.
        s.set_solving_for_foa(false);
        assert!(!s.solving_for_foa(p) && s.globals.correct_s_indices_required);
        // `set_solving_mode` gives the byte +8 again: the mode 1 clears it without the flag.
        s.set_solving_mode(p, 1);
        assert!(!s.globals.correct_s_indices_required);
        s.set_solving_for_foa(true);
        s.set_solving_mode(p, 1);
        assert!(s.globals.correct_s_indices_required);
    }

    #[test]
    fn two_free_points_with_a_distance_have_the_freedoms_of_the_analysis() {
        // The partition has 4 freedoms and 1 constraint. The analysis: the first point keeps its 2 independent
        // freedoms, the second point has 2 generalised freedoms, and the one with the zero singular value stays
        // independent. 3 = 4 − 1, thus the result 0.
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([3.0, 4.0]));
        app.dimensions.insert(9, (dcm_types::enums::DType::Distance, 5.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let a = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let b = s.add_g(AppPtr::from_addr(2)).expect("a point");
        s.add_d(AppPtr::from_addr(9), a, b).expect("a distance");
        assert_eq!(s.test_fo_generation(SolvingMode::StandardSolve), vec![2, 0]);
    }

    #[test]
    fn a_free_point_is_not_regenerating_and_is_supported() {
        let (s, g) = system_with_point();
        let p = s.partition_of(g);
        assert!(!s.currently_regenerating(g) && !s.regenerating_depending_on_regenerating(g));
        assert!(!s.foa_regenerating(g));
        assert!(s.model_supported_for_foa(p, false) && s.resolved_model_supported_for_foa(p));
    }
}
