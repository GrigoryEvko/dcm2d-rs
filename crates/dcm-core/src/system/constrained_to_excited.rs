//! `DCM2_constrained_to_excited` (constructor 0x49aed0, destructor 0x49b3f0) for a new symmetry star:
//! `DCM2_idimension_system::process_new_star` (0x4afde0) and the path of the analysis that it reaches.
//!
//! `DCM2_midpoint_d_node::replace_star` (0x6e6610) makes a SYMMETRIC d node about a new axis line, and its star. With
//! the type class gate, `process_new_star` makes the analysis object and calls
//! `DCM2_constrained_to_excited::process_new_star` (0x4afc50) for the new star. The two ends of the star are in classes
//! that a fixed geometry defines (the state 2 or 3). The analysis then finds the axis from the two ends: it solves a
//! copy of the axis three times with the geometry solver, and if the three solves agree, the class of the axis gets
//! the state 3 with that copy ([`super::type_classes::TypeClass::solved`]).
//!
//! The object of the original has the mode 5 (+40). `process_new_star` writes 0 into the byte +14011, and the
//! constructor writes 0 into the bytes +14009 and +14010. No function of this path writes them again: a write of
//! +14010 gives `+14010 && x`, which stays 0. Thus the port keeps no mode and no byte, and each test of a byte is the
//! test of the value 0.
//!
//! # The path
//!
//! 1. `process_new_star` (0x4afc50): the state tests of the three classes of the star, `class_now_defined` (0x4a3910)
//!    of the classes of the two ends, then `solve_from_fully_defining` (0x4af340) of the item of the first bond of the
//!    first star d node ([`System::process_new_star`]).
//! 2. `solve_from_fully_defining`: the case 40 (SYMMETRY) with an end class that is not a direction class goes to
//!    `solve_symmetry_axis` (0x4ade40) ([`System::excited_solve_from_fully_defining`]).
//! 3. `solve_symmetry_axis`: `compute(h, 1025)` (0x4a28e0) of the bond of the third star d node, then `solve(null)`
//!    (0x4ad790) ([`System::solve_symmetry_axis`]).
//!
//! # The measures (with `gdb` on the original)
//!
//! The 22 generated models that stopped at this path (the CAD seeds 1425, 3102, 7677, 16337, 16577, 16762, 17292,
//! 18278, 20185, 25545, 28469, 32785, and 37153, the wide seeds 8381, 13925, 16109, 16249, 17307, and 19084, and the
//! api seeds 1425, 3102, and 4889, each of the size 30) have 100 calls of `process_new_star`. 83 calls reach
//! `solve_from_fully_defining`, and 80 calls reach `solve_symmetry_axis`. In each of the 80 calls, `compute` and
//! `solve` succeed, the three solves of `compute` give 2 (exact), `define_from` gives 1, and `set_excitation` makes
//! the state 3. In the wide seed 13925, the transform of each solve and each mating transform is the identity, and
//! the copy of the constrained geometry is the cached line of the axis. In 6 models an end is not fixed:
//! `add_moving_gnode` and `transform_to_coincide` (0x591c80) run, 1 and 4 times for each `compute`.
//!
//! The excitation has no effect on the later callbacks in these models: the port that leaves the class of the axis
//! as it is gives the same classes of the 22 models as the port that gives it the state 3.
//!
//! # `process_defined_classes` with option 1038100 (the design, the entry layer ported)
//!
//! With the object +3280 (null in the port) or option 1038100, `prune_overconstrained` (0x644410, decompiled lines
//! 1107 thru 1126) makes `DCM2_temp_all_move_transforms(system, "BEFORE_STRIPPING", false)` (0x702660: it applies
//! the move transforms if the byte +2537 is clear, and its destructor 0x7026b0 resets them again), then calls
//! `DCM2_idimension_system::process_defined_classes(0, null)` (0x4bb430). After the call, the flag `v338` of the
//! prune becomes 0 if the byte +12 of the active types tables is set. The flag is read only for the object +3280.
//!
//! ## The entry
//!
//! `process_defined_classes(timing, flagged)` (0x4bb430) acts if the object +3280 is null or its status is 1:
//!
//! 1. The constructor (0x49aed0) makes the object of the analysis with the mode `timing` (+40), and the byte
//!    +14011 gets `timing <= 3`. It resets the integer +48 of the d nodes of the dimension list (+104) and of the
//!    system dimension list (+144) and of the list +184 (`DCM2_v_node_list::reset_int`).
//! 2. With the object +3280, `mark_bond_used` (0x4a3200) of its bond (null in the port).
//! 3. `determine_defined_classes(true, flagged)` (0x4ba860), then `determine_defined_classes(false, flagged)`. If both
//!    give `true`: the timing 3 calls `process_redundant_constraints` (0x4b6870), then `detect_contradictions`
//!    (0x4b7110). Else the byte +12 of the active types tables gets 1.
//! 4. The destructor (0x49b3f0): the used bond records (+5488) and the equation records (+6544) write 0 into the
//!    integer +48 of their nodes, each node of the stack +8624 gets 0 in its integer +48, each node of the temporary
//!    list +13984 gets slot 21 (`erase`), and the d node lists get `reset_int(0)`.
//!
//! The call at the decompiled line 2266 (the timing 3, after the rules) has another gate: the local byte of the
//! decompiled line 2256 is the result of `DCM2_user_abort` (line 2019), which only slot 25 of the object +3280 (line
//! 2024) changes. With no abort and no object, the byte is 0, thus the timing 3 does not occur in the port, and
//! `process_redundant_constraints` (428 decompiled lines) is a named stop for it.
//!
//! ## The analysis
//!
//! `determine_defined_classes(direction_only, flagged)` writes `direction_only` into the byte +14008. It pushes the
//! classes of the stack +48 (with `direction_only`, only the direction classes, mask 1) onto the flagged classes
//! +2200 (the state 3) or +1104 (the other states), and onto a local stack S. Without `direction_only`, each class
//! with members of the 20 types tables of the active tt (from the table 0) gets `equal_dist_class_defined_by_distances`
//! (0x4abf80) for the kind 0x40000 or `linear_pattern_value_defined` (0x4ab420) for the kind 9; a class with no
//! contradiction in the state 3 goes onto +2200 and S (not in the mode 3 with no fixed member, and not if +2200 holds
//! it already: the flag of that set is at +3264), in the state 2 onto +1104 and S (in the mode 3 only with the flag of
//! `flagged`). With
//! `direction_only`, the same for the sub class 1 of each direction class (table 0) and for the sub class 0x8000 of
//! each class of the table 14 (state 3 only), then `initialise_internal_freedoms` (0x4a40e0) of the internal freedom
//! list. Then the inner `process_defined_classes(S, F)` (0x4b9d10) with a new flag set F, and without
//! `direction_only` in the modes 0, 1, 2, 4, and 5: `stack_one_aways` (0x4b8800) of each class of +1104 (the stack
//! data at +2144, from the newest), the partner classes of the bonds of each class of +2200 (the stack data at +3240)
//! with an exciting value and a usable bond, `solve_stack(F, true)` (0x4b9520), and
//! `set_partially_excited_by_line_intersections` (0x4a54c0).
//!
//! ## The parts that the port has (task C.1oj)
//!
//! The entry layer is in the submodule `defined`: the entry with the constructor and the destructor,
//! `determine_defined_classes`, the inner `process_defined_classes`, `solve_stack`, `add_two_aways` with
//! `stack_two_aways`, `initialise_internal_freedoms`, `detect_contradictions`, and
//! `set_partially_excited_by_line_intersections`. The path is on: each callee that the port does not have is a named
//! stop at its entry (refer to the module doc of `defined`). A model whose entries find no defined class and no
//! internal freedom runs the whole analysis. Task C.1oq added `stack_one_aways`, and task C.1pa the local types tables
//! of the sets (the module `type_classes/local.rs`), `stack_from_sets`, and the layer of `propagate_fully_defining`
//! with `fully_defining`, `propagate_to_sub_class` of a fixed class, and the walks of the linear pattern members, the
//! point members with a size, and the rigidity of the lines of a set up to their acts. Task C.1pi added
//! `stack_constraints_to_fixed` with the `DCM2_cte_tch_constraint` objects and `DCM2_cte_constraint::unsatisfied`
//! (the submodule `constraints`), `stack_constraints_to_excited`, and the entry part of `class_defined` with
//! `stack_rigidities_to_defined` and the empty case of `solve_from`. Task C.1pk added the rest of `solve_from` (the
//! submodule `solve`): `collect_from_sub_classes`, the equivalence constraints, `sort_constraints` with
//! `DCM2_basic_heap` (the submodule `heap`), `solve_from_sub_set` with `could_well_define`, `could_partially_define`,
//! and `allowed_case`, and `solve_class` up to its `compute`, and `compute` up to `prepare_for_compute`. Task C.1pp
//! removed the named stop of that `compute` (refer to `excited_compute_stack` for the cause of the difference of the
//! `feat` session 2491, which was in the internal freedoms of the members of scalable sets), and added
//! `set_class_defined` up to its mating transforms (the submodule `set_class`) and the walks of
//! `propagate_from_point_classes` and `equal_dist_class_defined_by_distances`. Task C.1qf added the solve leaves (the
//! submodule `leaves`): `propagates_fully_defining_tch` with `mark_bond_used` and `mark_redundant`, the tch path of
//! `solve_from_fully_defining`, `solve_from_angle`, `compute(tch)`, both `load_compute_bond` functions with
//! `load_bond_values` and the jiggle of the copies, `compute(i)`, the general `solve(null)` and `define_from` of a
//! direction, a position, or a full component, and the rest of `compute(S, c)` and `solve_class` with
//! `unsatisfied(N, copy, i)` (0x4a7150). Task C.1qi added `load_bond` and `load_compute_bond` of the equivalence
//! constraints with `move_compute_gnode`, the rigid constraints of `make_implied_angle`, `internal_dof` with the
//! offsets of the jiggle of a circle copy and `set_internal_freedoms`, `make_equivalent` of the components 1 and 1025,
//! `scalar_from_defined_dnode`, the walk of `linear_pattern_value_defined`, and the tail of `class_defined`.
//!
//! The inner `process_defined_classes` pops the classes of S: `stack_one_aways` and `propagate_fully_defining(c, A,
//! B, true)` (0x4b4510). The result 1 stops with `false`, and the result 3 pushes the new classes A onto S (each with
//! `stack_one_aways`) and gives `propagate_from_internal_freedom` (0x4b8e70) to the freedoms B. Then the flagged
//! classes of `flagged` that the sets +1104, +2200, and +12880 do not hold (their flags are at +2168, +3264, and
//! +13944) get `class_defined(c, true)` (0x4b7e30), and a
//! defined class goes onto S (the bytes +13976 thru +13979 stop with `false`). Then `propagate_fully_defining(c, A,
//! B, false)` of the popped classes, `add_two_aways` (0x49b790), and `class_defined(c, false)` of the classes of the
//! local flag set, until S and `flagged` are empty.
//!
//! The leaves solve copies of the geometries with the geometry solver of the object (+14016) and the three exact
//! copies (+15720, +16152, +16584), as `solve_symmetry_axis` above does: `compute` (0x4a2d80, 0x4a2250, 0x4a25c0),
//! `solve` (0x4ad790, 0x4ad590), and `define_from` (0x4ad2c0). The constraints of a class are `DCM2_cte_constraint`
//! objects (`DCM2_cte_tch_constraint`, `DCM2_cte_h_constraint`, `DCM2_cte_equivalence_constraint`) in the temporary
//! list +13984, which `stack_constraints_to_excited` (0x4b5330), `stack_constraints_to_fixed` (0x4b60d0), and
//! `stack_rigidities_to_defined` (0x4b5b50) make. `DCM2_cte_constraint::unsatisfied` (0x4a6400, 0x4a7150) measures
//! them in `detect_contradictions`, which gives `force_contradicted` to the classes of a violated constraint.
//!
//! The effects that later steps read: the states and the constrained geometries of the type classes (2 and 3 from
//! `set_excitation`, 5 from `force_contradicted`), the used and the redundant marks of the bonds (the integer +48 of
//! the d nodes, until the destructor), and the byte +12 of the types tables.
//!
//! ## The measure
//!
//! `callgrind` of the original (`cargo xtask coverage`) on the 56 `feat` models of the seeds 0 thru 999 that stop at
//! this call (size 12): 102 functions of `DCM2_constrained_to_excited` run (94 of its 196 functions do not), and with
//! the classes `DCM2_cte_*` 175 functions of 18,276 decompiled lines. Each of the 56 models runs the core:
//! the entry, `determine_defined_classes`, the inner `process_defined_classes`, `stack_one_aways`,
//! `propagate_fully_defining`, `class_defined`, `solve_from`, `solve_class`, `solve_from_sub_set`, `compute`,
//! `could_well_define`, `could_partially_define`, `allowed_case`, `occ_overcount`, the three stack functions,
//! `detect_contradictions`, `add_two_aways`, `solve_stack`, and `set_partially_excited_by_line_intersections`. Thus
//! a port moves no model before the core is complete: the port order is the core from the entry down, then the
//! functions of fewer models (`propagate_to_sub_class` 55, `equal_dist_class_defined_by_distances` 47,
//! `stack_two_aways` 44, `stack_one_aways_from_number` 42, `solve_from_fully_defining` 25, `set_class_defined` 19,
//! `solve` and `define_from` 17).
//!
//! The calls of one model, measured with `gdb` (a breakpoint on each function of `DCM2_constrained_to_excited` and
//! `DCM2_cte_*`) in the `feat` model of the seed 1699 (size 12, 89 steps): 47 entries (47 objects, 94
//! `determine_defined_classes`, 94 inner `process_defined_classes`). The other counts: `add_two_aways` 94,
//! `class_defined` 113, `solve_from` 91, `solve_from_sub_set` 52, `sort_constraints` 52, `occ_overcount` 52,
//! `collect_from_sub_classes` 52, `make_equivalence_concentric` 52, `stack_rigidities_to_defined` 234,
//! `stack_constraints_to_fixed` 102, `stack_constraints_to_excited` 78, `stack_from_sets` 234 and 24 (the two
//! overloads), `stack_one_aways` 24, `propagate_fully_defining` 48 (with `propagate_from_point_classes`,
//! `propagate_to_internal_freedoms`, and `propagate_to_sub_classes` 48 each), `fully_defining` 144, `defined_value`
//! 170, `exciting_value` 291, `usable_bond` 209 and 72 (the clone), `freedoms` 65, `could_well_define` 39,
//! `intf_excited` 26, `support_bonds_imply_parallel` 26, `equal_dist_class_defined_by_distances` 11, and 13 each for
//! `solve_class`, `compute`, `init_compute`, `prepare_for_compute`, `make_geometry_solver`, `load_bonds`, `load_bond`,
//! `load_compute_bond`, `transform_node`, `transform_supports`, `clean_up_compute`, `allowed_case`,
//! `could_partially_define`, `add_support_relationships`, and `class_now_defined`. Each entry also runs
//! `solve_stack`, `set_partially_excited_by_line_intersections`, `initialise_internal_freedoms`, and
//! `detect_contradictions` (47 each). The constraint objects: `DCM2_cte_tch_constraint` (`dnode` 858,
//! `support_class` 221, `compute_class` 78, `support2_class` 78, `excited_value` 65, `erase` 52, `hnode` 52,
//! `tch_node` 26, `compute_gnode` 13, `support_gnode` 13), `DCM2_cte_constraint` (`type` 325, `to_excited` 78,
//! `constraint_counts` 52, `implies_parallel` 52, `inside_set` 13), `DCM2_cte_prepare_root` 13, and
//! `DCM2_cte_prepare_value::set_value` 13. Thus 13 solves of the geometry solver run in this model, and the port of
//! the solve leaves (`solve_class` thru `clean_up_compute`) is a part of the core.
//!
//! The port can keep the flagged node sets of the object as sets of class ids with a stack each (push keeps a class
//! one time, pop gives the last one), the stacks as vectors, and the integer +48 of the d nodes in
//! [`super::nodes::DNode::number`], as the module `constrained_to_fixed` does.

use std::collections::HashSet;

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::e_node::ENode;
use super::move_evaluate::{G_MOVE_TRANSFORM, G_MOVED};
use super::nodes::{Bond, DNode, GNode, Geometry};
use super::rigid_freedoms::{RigidFreedoms, has_gm_value, rigid_geometry_type};
use super::type_classes::equivalent::GeoView;
use super::type_classes::{FcState, GComp, InternalFreedom, TcItem, TypeClass};
use super::{Partition, System};
use crate::construct::dispatch::GeometrySolver;
use crate::construct::geometry::{BondGeometry, ViewContext};
use crate::construct::identical::identical;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;
use crate::model::view::{TransformSlots, ViewModelMode, view_state};
use crate::resolve::s_index::{LOW_S_INDEX, SIndexCase};

mod constraints;
mod defined;
mod heap;
mod leaves;
mod set_class;
mod solve;

/// The constraint types of the active bonds of `DCM2_g_node::currently_regenerating` (0x795300)
const REGENERATING_TYPES: [i32; 2] = [15, 24];
/// The value of an s index with no value in `compute(h, c)` (0x4a28e0): `define_from_single_double(0.3)`
const NO_VALUE_S_INDEX: f64 = 0.3;
/// The kinds of the classes whose solver has internal freedoms: the bits 0x18A, or 0x14 without 0x80
/// (`make_geometry_solver`, 0x49f290, and `solve`, 0x4ad790)
const INTERNAL_FREEDOM_BITS: u32 = 0x18A;

/// A `DCM2_flagged_nodes` of the analysis (for example `DCM2_flagged_type_classes`): a stack of nodes and their
/// flags. A push of a node with the flag does nothing, and a pop takes the top node and removes its flag.
///
/// `DCM2_flagged_nodes_base::push` (0x500660) writes at `data − 8` of the embedded stack, thus the loops of the
/// original that read the stack data from the index 0 read the newest node first ([`Self::newest_first`]).
#[derive(Debug)]
pub(super) struct Flagged<T> {
    /// The nodes in the sequence of the pushes: the top is the last item
    stack: Vec<Id<T>>,
    /// The nodes with the flag
    flags: HashSet<Id<T>>,
}

impl<T> Default for Flagged<T> {
    fn default() -> Self {
        Self {
            stack: Vec::new(),
            flags: HashSet::new(),
        }
    }
}

impl<T> Flagged<T> {
    /// `DCM2_flagged_nodes_base::push(node)` (0x500660): `false` if the node has the flag, else the node goes onto
    /// the stack and gets the flag. O(1).
    pub(super) fn push(&mut self, x: Id<T>) -> bool {
        if !self.flags.insert(x) {
            return false;
        }
        self.stack.push(x);
        true
    }

    /// `DCM2_flagged_nodes_base::pop` (0x5009b0): the top node, which loses its flag. O(1).
    pub(super) fn pop(&mut self) -> Option<Id<T>> {
        let x = self.stack.pop()?;
        self.flags.remove(&x);
        Some(x)
    }

    /// The test of the flag (+1064 → +8) on the flag word (+32) of a node: `true` if the node has the flag. O(1).
    pub(super) fn contains(&self, x: Id<T>) -> bool {
        self.flags.contains(&x)
    }

    /// `true` if the count of the stack (+1048) is 0. O(1).
    pub(super) fn is_empty(&self) -> bool {
        self.stack.is_empty()
    }

    /// The nodes of the stack from the index 0 of its data (+1040), that is from the newest push. O(1) for the
    /// iterator.
    pub(super) fn newest_first(&self) -> impl Iterator<Item = Id<T>> + '_ {
        self.stack.iter().rev().copied()
    }
}

/// The object `DCM2_constrained_to_excited` (constructor 0x49aed0, destructor 0x49b3f0): the fields that the ported
/// functions read and write. Each field gives its offset.
#[derive(Debug)]
pub(super) struct Excited {
    /// The mode (+40): the `DCM2_cte_process_timing` of `process_defined_classes`, or 5 for `process_new_star`
    mode: i32,
    /// The active tt of the global data of the object (+8 → +216)
    tt: u8,
    /// The flagged nodes +1104: the classes in the state 2
    defined: Flagged<TypeClass>,
    /// The flagged nodes +2200: the classes in the state 3
    fixed: Flagged<TypeClass>,
    /// The flagged nodes +3296: the internal freedoms whose constrained value has the state 2
    intf_defined: Flagged<InternalFreedom>,
    /// The flagged nodes +4392: the internal freedoms whose constrained value has the state 3
    intf_fixed: Flagged<InternalFreedom>,
    /// The flagged nodes +12880: the classes of `class_now_defined` while `solve_stack` runs (the byte +14009)
    partial: Flagged<TypeClass>,
    /// The stack +8624: the e nodes that `propagate_equations` (0x4a9f20) used, each with the integer +48 at 1. The
    /// destructor writes 0 into the integer +48 of each node of the stack.
    used_equations: Vec<Id<ENode>>,
    /// The bytes +13976 thru +13979: a contradiction (+13976) and the other three stops of the analysis
    stops: [bool; 4],
    /// The byte +14008: `determine_defined_classes` of the direction classes
    direction_only: bool,
    /// The byte +14009: `solve_stack` runs
    solving_stack: bool,
    /// The byte +14010: `load_compute_bond` with its last argument gives the copies 1 and 2 a jiggle, and
    /// `define_from` gives 0 for three copies that are not the same. `propagate_fully_defining` writes it before
    /// `propagates_fully_defining_tch` (the class is not in the flagged nodes +1104), and `solve_from_angle` before
    /// `solve`.
    jiggle_copies: bool,
    /// The byte +14011: `process_defined_classes` writes `timing <= 3`, and `process_new_star` writes 0. With it,
    /// `solve_from_fully_defining` (0x4af340) does not test the flags of the class that it defines.
    early_timing: bool,
    /// The class that `solve` defines (+13992)
    solve_class: Option<Id<TypeClass>>,
    /// The g node of the copies of `solve` (+14000)
    solve_node: Option<Id<GNode>>,
    /// The state (+32) of the constrained freedom of the class of the source (+20232), which `define_from` reads.
    /// `None` for a null freedom.
    end_state: Option<FcState>,
    /// The d nodes of the used bond records (+6512, `mark_bond_used`, 0x4a3200). The destructor writes 0 into their
    /// integer +48.
    used_bonds: Vec<Id<DNode>>,
    /// The d nodes of the redundant bond records (+7568, `mark_redundant`, 0x4a3670). The destructor writes 0 into
    /// their integer +48.
    redundant_bonds: Vec<Id<DNode>>,
}

impl Excited {
    /// The constructor (0x49aed0) with the mode `mode` for the active tt `tt`: empty flagged nodes and stacks, the
    /// bytes +13976 thru +14010 at 0, and null pointers +13992, +14000, and +20232. The byte +14011 is 0, as
    /// `process_new_star` writes it: `process_defined_classes` writes `timing <= 3` after the constructor. O(1).
    fn new(mode: i32, tt: u8) -> Self {
        Self {
            mode,
            tt,
            defined: Flagged::default(),
            fixed: Flagged::default(),
            intf_defined: Flagged::default(),
            intf_fixed: Flagged::default(),
            partial: Flagged::default(),
            used_equations: Vec::new(),
            stops: [false; 4],
            direction_only: false,
            solving_stack: false,
            jiggle_copies: false,
            early_timing: false,
            solve_class: None,
            solve_node: None,
            end_state: None,
            used_bonds: Vec::new(),
            redundant_bonds: Vec::new(),
        }
    }

    /// `class_now_defined(c)` (0x4a3910). O(1).
    ///
    /// With the byte +14009, the class goes to the flagged nodes +12880. Else a class in the state 3 goes to the
    /// flagged nodes +2200, and a class in the state 2 to the flagged nodes +1104. The original also pushes the class
    /// onto the stack +9680 (the state 3) or +10736 (the state 2) with no flag test. Only
    /// `process_with_changed_classes` and the `propagate_partially_excited` functions read these stacks, which the
    /// port does not have, thus the port keeps no stack.
    fn class_now_defined(&mut self, class: Id<TypeClass>, state: FcState) {
        if self.solving_stack {
            self.partial.push(class);
            return;
        }
        match state {
            FcState::Fixed => {
                self.fixed.push(class);
            }
            FcState::Defined => {
                self.defined.push(class);
            }
            _ => {}
        }
    }

    /// `class_now_defined(f)` (0x4a3ed0) of an internal freedom whose constrained value (+72) has the state `state`.
    /// O(1).
    ///
    /// The state 3 pushes the internal freedom onto the flagged nodes +4392, the state 2 onto the flagged nodes +3296.
    /// A push that gives `true` also pushes it onto the stack +11792 (the state 3) or +12848 (the state 2), which no
    /// function reads except the constructor and the destructor. Thus the port keeps no stack.
    fn freedom_now_defined(&mut self, f: Id<InternalFreedom>, state: FcState) {
        match state {
            FcState::Fixed => {
                self.intf_fixed.push(f);
            }
            FcState::Defined => {
                self.intf_defined.push(f);
            }
            _ => {}
        }
    }

    /// The test of the two masks (+2168 and +3264) on the flags (+32) of a class: `true` if one of the two flagged
    /// nodes has the class. A null class gives `false`. O(1).
    fn flagged(&self, class: Option<Id<TypeClass>>) -> bool {
        class.is_some_and(|c| self.fixed.contains(c) || self.defined.contains(c))
    }

    /// The three masks (+2168, +3264, and +13944) of the loops of the inner `process_defined_classes` and of
    /// `solve_stack`: `true` if the flagged nodes +1104, +2200, or +12880 have the class. O(1).
    fn known(&self, class: Id<TypeClass>) -> bool {
        self.defined.contains(class) || self.fixed.contains(class) || self.partial.contains(class)
    }

    /// `true` if one of the bytes +13976 thru +13979 is set. O(1).
    fn stopped(&self) -> bool {
        self.stops.iter().any(|&b| b)
    }
}

/// The fields of the object that `solve(null)` (0x4ad790) and `define_from` (0x4ad2c0) read.
#[derive(Clone, Copy, Debug)]
struct SolveTarget {
    /// The class that the solve defines (+13992)
    class: Id<TypeClass>,
    /// The g node of the copies (+14000). The reference copy of `solve(null)` is the node of `init_compute`
    /// (+15712), which is the same node for each caller of the port.
    node: Id<GNode>,
    /// The state of the constrained freedom of the class of the source (+20232), or `None`
    end_state: Option<FcState>,
    /// The byte +14009 (`solve_stack` runs)
    solving_stack: bool,
    /// The byte +14010 ([`Excited::jiggle_copies`])
    jiggle_copies: bool,
}

/// The kept transforms of a g node of `add_moving_gnode` (0x49ef30): slot 341 of the g node (`save_transform`).
#[derive(Clone, Debug)]
struct MovingNode {
    /// The g node
    node: Id<GNode>,
    /// The five transform slots of the geometry
    slots: TransformSlots,
    /// The inversion flag word +376 of the geometry
    inversion: u32,
}

/// `DCM2_types_table::equiv_g_comp()` (0xb35890) of a table with the mask `kind`: 1 stays 1, and each other mask
/// loses the bit 0x1. O(1).
const fn equiv_g_comp(kind: GComp) -> GComp {
    if kind.0 == 1 { kind } else { GComp(kind.0 & !1) }
}

/// Panic for a path of the analysis that the port does not have.
fn not_ported(function: &str, address: u32) -> ! {
    panic!("{function} ({address:#x}) of DCM2_constrained_to_excited::process_new_star comes with task B.4")
}

impl<F: Application> System<F> {
    /// `DCM2_idimension_system::process_new_star(star)` (0x4afde0) for the new symmetry star `star` of `p`, and
    /// `DCM2_constrained_to_excited::process_new_star` (0x4afc50). O(1) plus the analysis.
    ///
    /// With the manager globals byte +16, option 1038100, or option 10510 above 0 ([`Self::use_type_classes`]), the
    /// original makes the analysis object. The classes are `DCM2_g_node::type_class()` (0xb39120, the class of
    /// `g_comp` in the active tt) of the third node of the star (Z), of `gact_node` (A), and of `goth_node` (O):
    ///
    /// 1. The function returns if the state of Z is 2, 3, or 4, if the state of A is not 2 or 3, or if the state of O
    ///    is 4. (The original tests the state of A two times, where O is the second one.)
    /// 2. `class_now_defined` of A and of O ([`Excited::class_now_defined`]).
    /// 3. `solve_from_fully_defining` (0x4af340, [`Self::excited_solve_from_fully_defining`]) of the type class item of
    ///    the first bond (+120) of the first star d node (+528). The original asks `DCM2_h_node::tc_h_node` with the
    ///    component of the star: the port keeps one item for each bond and tt. The result is not read.
    ///
    /// The constructor (0x49aed0) and the destructor (0x49b3f0) of the analysis object change no state of the
    /// system that the port keeps: the ints of the v node lists are scratch values of the analysis.
    ///
    /// # Panics
    ///
    /// For a node of the star with no class, for a first bond with no item, and for the panics of
    /// [`Self::excited_solve_from_fully_defining`].
    pub(super) fn process_new_star(&mut self, p: Id<Partition>, star: Id<GNode>) {
        if !self.use_type_classes() {
            return;
        }
        let tt = self.active_tt(p);
        let state = |s: &Self, c: Id<TypeClass>| s.type_classes.classes[c].state;
        let class = |s: &Self, g: Id<GNode>| {
            s.node_type_class(g)
                .expect("DCM2_type_class::fc_state (0xb327a0) reads the class of a node of a new star")
        };
        let z = class(self, self.star_third_node(star));
        if matches!(state(self, z), FcState::Defined | FcState::Fixed | FcState::Frozen) {
            return;
        }
        let a = class(self, self.gact_node(star));
        let o = class(self, self.goth_node(star));
        let (sa, so) = (state(self, a), state(self, o));
        if !matches!(sa, FcState::Defined | FcState::Fixed) || so == FcState::Frozen {
            return;
        }
        let mut x = Excited::new(5, tt);
        x.class_now_defined(a, sa);
        x.class_now_defined(o, so);
        let first = self.star_d_nodes(star)[0];
        let h = self.d_nodes[first].bonds[0];
        let item = self.star_bond_item(h, self.rigid_star_g_comp(star), tt);
        let _ = self.excited_solve_from_fully_defining(&x, p, item);
    }

    /// `DCM2_h_node::tc_h_node(c)` (0x61e990) of the star bond `h` in the tt `tt`: the item of the sub class of the
    /// g node of `h` whose index `DCM2_g_node::index_of_component(c)` (0xb36180) gives. The port finds the item of `h`
    /// in the class of the g node for the component `c`, which is that sub class. O(b) in the items of the class.
    ///
    /// # Panics
    ///
    /// If the g node has no class for `c`, or the class has no item of `h`: the index of a component that is not a
    /// sub class, or a null item of the original (task B.4).
    fn star_bond_item(&self, h: Id<Bond>, c: GComp, tt: u8) -> Id<TcItem> {
        let g = self.bonds[h].g_node;
        self.type_classes
            .type_class(g, c, tt)
            .and_then(|class| {
                let items = &self.type_classes.classes[class].items;
                items
                    .iter()
                    .copied()
                    .find(|&item| self.type_classes.items[item].bond == h)
            })
            .unwrap_or_else(|| {
                panic!(
                    "DCM2_h_node::tc_h_node (0x61e990) of the component {} of a star bond with no item comes with \
                     task B.4",
                    c.0
                )
            })
    }

    /// `DCM2_constrained_to_excited::solve_from_fully_defining(item, &class)` (0x4af340) for the item `item` of a
    /// star bond, with the mode 5 of `process_new_star`. The result is 3 for a solved class, else 0. O(1) plus the
    /// solve.
    ///
    /// With C the class of the item, e = `equiv_g_comp` of C, and D the d node of the bond:
    ///
    /// 1. If `equivalence_constraining(D, false)` (0x27b420) has all bits of e, the result is 0.
    /// 2. A d node with no star (slot 280): the `defined_value` path (task B.4).
    /// 3. If [`Self::excited_star_has_component`] of C is `false`, the result is 0. Z is the third node of the star,
    ///    and V the class of Z (`g_comp` of Z).
    /// 4. The type 40 (SYMMETRY) of D: Q is the class of the partner of the g node of the bond (`partner`, 0x9ccee0)
    ///    with the component e. If Q is C, the result is 0. With e = 1, or with a flagged V, the original goes to
    ///    `solve_dir_from_symmetry` (0x4add20) or `solve_from_symmetry` (0x4adb30) (task B.4). Else the result is 0
    ///    if Q is not flagged, if [`Self::excited_star_has_third_component`] of V is `false`, or if V is flagged (the
    ///    byte +14011 is 0). Else `solve_symmetry_axis` ([`Self::solve_symmetry_axis`]).
    /// 5. The types 42 (a pattern star) and 64 (an equal relative transform): task B.4. Each other type gives 0.
    ///
    /// # Panics
    ///
    /// For the paths of task B.4 above, and for the panics of [`Self::solve_symmetry_axis`].
    fn excited_solve_from_fully_defining(&mut self, x: &Excited, p: Id<Partition>, item: Id<TcItem>) -> i32 {
        let tt = self.active_tt(p);
        let TcItem { bond: h, class: c, .. } = self.type_classes.items[item];
        let e = equiv_g_comp(self.type_classes.classes[c].kind());
        let d = self.bonds[h].d_node;
        let constraining = self.equivalence_constraining(d, false).map_or(0, |g| g.0);
        if e.0 & constraining == e.0 {
            return 0;
        }
        let Some(star) = self.symmetry_star_of_d(d).or_else(|| self.star_of_d(d)) else {
            not_ported("the defined_value path of solve_from_fully_defining", 0x4a_f340)
        };
        if !self.excited_star_has_component(star, c) {
            return 0;
        }
        let z = self.star_third_node(star);
        let v = self
            .type_classes
            .type_class(z, GComp::of_kind(self.geometry(z).kind), tt);
        match self.d_nodes[d].kind.0 {
            40 => {
                let g = self.bonds[h].g_node;
                let partner = self
                    .star_partner_of(star, g)
                    .expect("solve_from_fully_defining (0x4af340) reads the class of the partner of the bond");
                let q = self.type_classes.type_class(partner, e, tt);
                if q == Some(c) {
                    return 0;
                }
                if e == GComp::DIRECTION {
                    not_ported("solve_dir_from_symmetry and solve_symmetry_axis_dir", 0x4a_f340);
                }
                if x.flagged(v) {
                    not_ported("solve_from_symmetry", 0x4a_db30);
                }
                if !x.flagged(q) {
                    return 0;
                }
                let v = v.expect("star_has_third_component (0x49c840) reads the class of the third node");
                if !self.excited_star_has_third_component(star, v) || x.flagged(Some(v)) {
                    return 0;
                }
                self.solve_symmetry_axis(p, item, v, star)
            }
            42 | 64 => not_ported(
                &format!("solve_from_fully_defining of the star type {}", self.d_nodes[d].kind.0),
                0x4a_f340,
            ),
            _ => 0,
        }
    }

    /// `DCM2_constrained_to_excited::star_has_component(star, c)` (0x49c710) in the mode 5: `true` if
    /// `rigid_star_g_comp` of the star ([`Self::rigid_star_g_comp`]) has all bits of `equiv_g_comp` of `c`. O(1).
    fn excited_star_has_component(&self, star: Id<GNode>, c: Id<TypeClass>) -> bool {
        let e = equiv_g_comp(self.type_classes.classes[c].kind());
        e.0 & self.rigid_star_g_comp(star).0 == e.0
    }

    /// `DCM2_constrained_to_excited::star_has_third_component(star, c)` (0x49c840) in the mode 5: `true` if
    /// [`Self::rigid_star_g_comp_third`] has all bits of `equiv_g_comp` of `c`. O(1).
    fn excited_star_has_third_component(&self, star: Id<GNode>, c: Id<TypeClass>) -> bool {
        let e = equiv_g_comp(self.type_classes.classes[c].kind());
        e.0 & self.rigid_star_g_comp_third(star).0 == e.0
    }

    /// `DCM2_rigid_star_node::g_comp_third()` (0x931b30): with T the third node of the star and m = `g_comp` of T,
    /// the component of the star (+552) selects the result. 0 gives 0. 2 gives 1 for a line T, 8 for a circular
    /// pattern (17), else m. 1 gives 8 for a linear pattern (16), and m for the other types except a line. 3 gives m.
    /// O(1).
    ///
    /// # Panics
    ///
    /// For the component 1 with a line T: slot 59 of T is not ported (task B.4).
    fn rigid_star_g_comp_third(&self, star: Id<GNode>) -> GComp {
        let third = self.star_third_node(star);
        let kind = self.geometry(third).kind;
        let m = GComp::of_kind(kind);
        let component = self.g_nodes[star].rigid_star.map_or(3, |data| data.component);
        match (component, kind) {
            (0, _) => GComp::NONE,
            (2, GeometryKind::LINE) => GComp::DIRECTION,
            (2, GeometryKind::CIRCULAR_PATTERN) | (1, GeometryKind::LINEAR_PATTERN) => GComp(8),
            (1, GeometryKind::LINE) => not_ported("slot 59 of the third line of g_comp_third", 0x93_1b30),
            _ => m,
        }
    }

    /// `DCM2_constrained_to_excited::solve_symmetry_axis(item, axis_class, &class)` (0x4ade40). The result is 3 if
    /// the analysis defines the class of the axis, else 0. O(1) plus the solves.
    ///
    /// With C the class of the item (an end of the star):
    ///
    /// 1. If C includes a contradiction (the state 5), the result is 0.
    /// 2. The component of the star (+552) becomes 3 for the solve (the mode is not 3), and the old component comes
    ///    back at the end.
    /// 3. `compute(h, 1025)` ([`Self::excited_compute`]) of the first bond h (+120) of the third star d node (+544):
    ///    the component is 1 only for a direction class C, which step 4 of
    ///    [`Self::excited_solve_from_fully_defining`] does not send here.
    /// 4. `solve(null)` ([`Self::excited_solve`]). The result 1 of the two gives 3.
    ///
    /// The original also writes the class of the third star d node into +14000 and the constrained freedom of C into
    /// +20232: [`Self::excited_define_from`] reads the state of that freedom.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::excited_compute`] and [`Self::excited_solve`].
    fn solve_symmetry_axis(
        &mut self,
        p: Id<Partition>,
        item: Id<TcItem>,
        axis_class: Id<TypeClass>,
        star: Id<GNode>,
    ) -> i32 {
        let c = self.type_classes.items[item].class;
        if self.type_classes.classes[c].includes_contradiction() {
            return 0;
        }
        let end_state = self.type_classes.classes[c].state;
        let old = self.g_nodes[star].rigid_star.map(|data| data.component);
        if let Some(data) = self.g_nodes[star].rigid_star.as_mut() {
            data.component = 3;
        }
        let third = self.star_d_nodes(star)[2];
        let h = self.d_nodes[third].bonds[0];
        let axis = self.star_third_node(star);
        let target = SolveTarget {
            class: axis_class,
            node: axis,
            end_state: Some(end_state),
            solving_stack: false,
            jiggle_copies: false,
        };
        let solved = self
            .excited_compute(p, h, GComp::LINE)
            .is_some_and(|copies| self.excited_solve(&target, &copies).0 == 1);
        if let (Some(data), Some(component)) = (self.g_nodes[star].rigid_star.as_mut(), old) {
            data.component = component;
        }
        if solved { 3 } else { 0 }
    }

    /// An exact copy (`DCM2_exact_copy_geometry`, vtable 0xddae38) of the geometry of `g` with
    /// `reset_current_transform` (0x5b2110): the copy constructor (0x5bc4e0) and `reset_original` (0x5bc390) give the
    /// copy identity transforms, and the copy reads the cached values of the geometry of `g`. Its line direction is
    /// slot 52 of the original with `(false, false)`, then the rotation of the copy, then `normalise`: the same reads
    /// as a line that is not a copy. O(1).
    ///
    /// # Panics
    ///
    /// For a geometry with no cache (a part child: the reads of the copy are not measured, task B.4), and for a
    /// geometry that borrows a curve.
    fn excited_copy(&self, g: Id<GNode>) -> BondGeometry<'static> {
        assert!(
            !self.geometry(g).frustum_reads,
            "the exact copy of a part child in DCM2_constrained_to_excited (0x4a1ae0) comes with task B.4"
        );
        BondGeometry {
            slots: TransformSlots::default(),
            copy: false,
            identity: None,
            ..self.bond_geometry(g)
        }
        .detached("the exact copy of DCM2_constrained_to_excited", 0x4a_1ae0, "B.4")
    }

    /// The geometry solver of `compute(h, c)` (0x4a28e0) with the copy `copy` of the axis: `make_geometry_solver(1,
    /// axis, class)` (0x49f290), then `load_bond(h)` (0x49f900) or `load_compute_bond` (0x4a0f10). O(1).
    ///
    /// The solver constructor with the count 1 gives the bond 0. For a class with no internal freedoms,
    /// `make_geometry_solver` writes 0 into the byte +1657 and 1 into the byte +1656 (`LABEL_9`). The bond is slot 326
    /// of the third star d node (`load_into_bond(b, h, null, true)`, [`Self::load_symmetry_star_into_bond`]). The mode
    /// 5 writes the word 257 into +121: the distance part and the angle part are 1. Then `load_geom(copy, true)` loads
    /// the copy as the geometry that moves. The two ends are pointers in the original: the port reads them at each
    /// make, after the moves of [`Self::excited_transform_node`].
    fn excited_solver(&self, h: Id<Bond>, copy: &BondGeometry<'static>) -> GeometrySolver<'_> {
        let (mut b, _) = self.load_symmetry_star_into_bond(h, true);
        b.distance_part = true;
        b.angle_part = true;
        b.load_geom(*copy, true);
        let mut solver = GeometrySolver::new(vec![b]);
        solver.apply = true;
        solver.translate_only = false;
        solver
    }

    /// `DCM2_constrained_to_excited::compute(h, c)` (0x4a28e0) of the bond `h` of the third star d node, with the
    /// component `c` of the class of the axis. The result is the three solved copies of the axis, or `None` for the
    /// result 0. O(1) plus the solves.
    ///
    /// With A the g node of `h` (the axis, `original_geometry_node`):
    ///
    /// 1. `currently_regenerating(A)` (0x795300) gives 0. The class K of A with `c`. `init_compute(A)` (0x4a1ae0):
    ///    the three copies (+17016) become exact copies of A ([`Self::excited_copy`]).
    ///    `make_geometry_solver(1, A, K)`: a class with internal freedoms (task B.4).
    /// 2. `load_bond(h)` (0x49f900): each end of the star (`other_two_nodes`, gact then goth) that is not fixed (+140
    ///    is not 0) or has a move transform (bit 26 of +488) gets `add_moving_gnode` ([`Self::add_moving_gnode`]). The
    ///    original also keeps the root and the bit 0x10 of the dimension data, and `clean_up_compute` (0x4a1ce0)
    ///    resets the given flags and that bit. The port does not keep them. The root does not come back.
    /// 3. `root()` in the temporary view model mode 0 (the state 11). The root function writes the dimension data
    ///    of the SYMMETRIC d node, which the bond shares: the port writes the copy of the bond back.
    /// 4. With a root of 0 or more: `load_compute_bond(0, h, c, 0, false)` ([`Self::excited_transform_node`] of the
    ///    two ends), then `s_index(false)` of the solver. The case 1 (no value) becomes the value 0.3. The solve
    ///    gives 0 for a value less than 0.01 (`comisd 0.01, v` with `ja` at 0x4a2a09: a NaN continues).
    /// 5. For i = 0, 1, 2: `load_compute_bond(0, h, c, i, true)` and `compute(i, null, null)` (0x4a2250): the solver
    ///    constructs T from the identity, and the copy i gets T (`apply_transform(T, false)`). A load that fails, or
    ///    a construction that fails, gives the result 0.
    /// 6. `clean_up_compute`: the moved nodes get their transforms again.
    ///
    /// # Panics
    ///
    /// For a node with a bond of a dependence (`currently_regenerating`), for a class with internal freedoms, for an
    /// inverted axis (`toggle_inversion_flag`), and for the panics of the callees (task B.4).
    fn excited_compute(&mut self, p: Id<Partition>, h: Id<Bond>, comp: GComp) -> Option<[BondGeometry<'static>; 3]> {
        let axis = self.bonds[h].g_node;
        for b in self.active_bonds(axis) {
            if REGENERATING_TYPES.contains(&self.d_nodes[self.bonds[b].d_node].kind.0) {
                not_ported("DCM2_g_node::currently_regenerating of a dependence", 0x79_5300);
            }
        }
        let tt = self.active_tt(p);
        let class = self
            .type_classes
            .type_class(axis, comp, tt)
            .expect("compute (0x4a28e0) reads the class of the axis");
        let kind = self.type_classes.classes[class].kind();
        if kind.0 & INTERNAL_FREEDOM_BITS != 0 || matches!(kind.0, 9 | 514 | 519 | 520 | 647 | 4481) {
            not_ported("make_geometry_solver of a class with internal freedoms", 0x49_f290);
        }
        if self.geometry(axis).inverted() {
            not_ported("toggle_inversion_flag of an inverted axis in compute", 0x4a_2250);
        }
        let mut copies = [
            self.excited_copy(axis),
            self.excited_copy(axis),
            self.excited_copy(axis),
        ];
        let d = self.bonds[h].d_node;
        let star = self
            .symmetry_star_of_d(d)
            .expect("load_bond (0x49f900) of the third star d node of a symmetry star");
        let ends = [self.gact_node(star), self.goth_node(star)];
        let mut moving = Vec::new();
        for g in ends {
            if self.g_nodes[g].fixed.0 != 0 || self.g_nodes[g].flags & G_MOVE_TRANSFORM != 0 {
                self.add_moving_gnode(p, &mut moving, g);
            }
        }
        let result = self.excited_compute_loaded(p, h, &ends, &mut copies);
        while let Some(m) = moving.pop() {
            let geometry = self.geometry_mut(m.node);
            geometry.slots = m.slots;
            geometry.inversion_376 = m.inversion;
        }
        result.then_some(copies)
    }

    /// The steps 3 thru 5 of [`Self::excited_compute`]: the root, the s index, and the three solves into `copies`.
    /// The result is `true` if the three solves succeed. O(1) plus the solves.
    fn excited_compute_loaded(
        &mut self,
        p: Id<Partition>,
        h: Id<Bond>,
        ends: &[Id<GNode>; 2],
        copies: &mut [BondGeometry<'static>; 3],
    ) -> bool {
        let old = self.globals.apply_state;
        self.globals.apply_state = view_state(ViewModelMode(0), old, false, 0);
        let (root, data) = {
            let mut solver = self.excited_solver(h, &copies[0]);
            let root = solver.root();
            (root, solver.bonds[0].dimension)
        };
        self.globals.apply_state = old;
        if let Some(data) = data {
            let owner = self.original_data_owner(self.bonds[h].d_node);
            self.d_nodes[owner].data = data;
        }
        if root < 0 || !self.excited_transform_ends(p, ends, 0) {
            return false;
        }
        let mut s = self.excited_solver(h, &copies[0]).s_index(false);
        if s.case == SIndexCase::NO_VALUE {
            s.define_from_single_double(NO_VALUE_S_INDEX);
        }
        if !(s.case.has_value() && crate::branch::jbe(LOW_S_INDEX, s.value)) {
            return false;
        }
        for (i, copy) in copies.iter_mut().enumerate() {
            if !self.excited_transform_ends(p, ends, i) {
                return false;
            }
            let mut t = Transform2d::IDENTITY;
            let status = {
                let mut solver = self.excited_solver(h, copy);
                solver.root = root;
                solver.compute(&mut t)
            };
            if status == TStatus::Failed {
                return false;
            }
            let view = self.bond_globals().view;
            copy.apply_transform(&t, &view);
        }
        true
    }

    /// `add_moving_gnode(g)` (0x49ef30): a node that is not in the list yet goes onto it, with slot 341 of the node
    /// (`save_transform`, the five slots and the inversion, as [`Self::save_transforms`]). Then
    /// `reset_current_transform` (0x5b2110) of its geometry (the slot of the present state becomes the identity), and
    /// `apply_move_transform(g)` (0x6ff020): with the last command 4 or 7 and the bit 5 of +488 on the original of
    /// `g` (slot 62), the move transform of the model changes of that original ([`Self::set_move_transform`]). O(n) in
    /// the list.
    ///
    /// # Panics
    ///
    /// For an apply state that is not 1 (the slot of the present state), and for a set of the types 8 and 9 (the
    /// directed identity of `reset_current_transform`).
    fn add_moving_gnode(&mut self, p: Id<Partition>, moving: &mut Vec<MovingNode>, g: Id<GNode>) {
        if moving.iter().any(|m| m.node == g) {
            return;
        }
        assert!(
            self.globals.apply_state.0 == 1,
            "add_moving_gnode (0x49ef30) in the apply state {} comes with task B.4",
            self.globals.apply_state.0
        );
        if matches!(self.geometry(g).kind.0, 8 | 9) {
            not_ported("reset_current_transform of a set in add_moving_gnode", 0x49_ef30);
        }
        let Geometry {
            slots, inversion_376, ..
        } = self.geometry(g);
        moving.push(MovingNode {
            node: g,
            slots: *slots,
            inversion: *inversion_376,
        });
        let k = self.globals.apply_state.slot();
        self.geometry_mut(g).slots.slots[k] = Transform2d::IDENTITY;
        if !matches!(self.partitions[p].last_command, 4 | 7) {
            return;
        }
        let original = self.g_nodes[g].original.unwrap_or(g);
        if self.g_nodes[original].flags & G_MOVED == 0 {
            return;
        }
        let changes = self.partitions[p].model_changes.as_ref();
        let t = changes.and_then(|c| {
            let i = c.nodes.iter().position(|&n| n == original)?;
            Some(c.transforms[i])
        });
        if let Some(t) = t {
            self.set_move_transform(g, &t);
        }
    }

    /// The two calls of `transform_node` (0x49fd60) of `load_compute_bond(0, h, c, i, ...)` (0x4a0f10) for the third
    /// star d node: the ends (gact, then goth) with their classes of `g_comp_rigid` (the component is not 1). The
    /// result is `false` if a call gives 0. O(1) plus the moves.
    fn excited_transform_ends(&mut self, p: Id<Partition>, ends: &[Id<GNode>; 2], i: usize) -> bool {
        let tt = self.active_tt(p);
        ends.iter().all(|&g| {
            let comp = GComp::of_kind(self.geometry(g).kind).rigid();
            let class = self.type_classes.type_class(g, comp, tt);
            self.excited_transform_node(g, class, i)
        })
    }

    /// `DCM2_constrained_to_excited::transform_node(g, c, i)` (0x49fd60). O(1) plus the move.
    ///
    /// - The state 3: a node that is fixed (+140 is 0) and has no move transform (bit 26 of +488) gives `true`. Else
    ///   `DCM2_g_node::transform_to_coincide(g, copy, kind of c, r)` (0x591c80, [`Self::node_transform_to_coincide`])
    ///   with the first copy (+72) of the constrained geometry of `c` ([`Self::class_copy`]) moves `g` onto it. The
    ///   root r is 0, but for a directed `g` and a directed node G of the constrained geometry (+48) the alignment of
    ///   `g` to G (`relative_alignment`) gives r: ALIGN gives 1, ANTI_ALIGN gives 2, and each other alignment gives
    ///   `false`.
    /// - The state 2: the copy `i` of the three copies of the class (task B.4).
    /// - Each other state gives `false`.
    ///
    /// # Panics
    ///
    /// For a null class (the original reads it), for the state 2, and for the errors of the alignment, of the views,
    /// and of the move.
    fn excited_transform_node(&mut self, g: Id<GNode>, class: Option<Id<TypeClass>>, i: usize) -> bool {
        let c = class.expect("transform_node (0x49fd60) reads the class of the node");
        match self.type_classes.classes[c].state {
            FcState::Fixed => {
                let node = &self.g_nodes[g];
                if node.fixed.0 == 0 && node.flags & G_MOVE_TRANSFORM == 0 {
                    return true;
                }
                let class = &self.type_classes.classes[c];
                let other = class.constrained_geometry;
                let root = match other {
                    Some(o) if self.directed(g) && self.directed(o) => {
                        let alignment = self
                            .relative_alignment(class.partition, class.tt, g, o)
                            .unwrap_or_else(|reason| panic!("{reason} in transform_node (0x49fd60)"));
                        match alignment {
                            2 => 1,
                            3 => 2,
                            _ => return false,
                        }
                    }
                    _ => 0,
                };
                let kind = class.kind();
                let moved = self
                    .class_copy(c)
                    .and_then(|view| self.node_transform_to_coincide(g, &view, kind, root));
                moved.unwrap_or_else(|reason| panic!("transform_node (0x49fd60): {reason} (task B.4)"))
            }
            FcState::Defined => not_ported(&format!("the copy {i} of a defined class in transform_node"), 0x49_fd60),
            _ => false,
        }
    }

    /// `DCM2_constrained_to_excited::solve(null)` (0x4ad790) with the three solved copies `copies` of the node of
    /// `target`. The result is the result of `define_from` (1 if the class gets the excitation, 2 in `solve_stack`,
    /// else 0), and `true` if the class then includes a contradiction (the byte +13976). O(1).
    ///
    /// 1. With k the kind of the class: the rigid freedoms of each copy and of R, an exact copy of the node with
    ///    `reset_current_transform` ([`rigid_freedoms`]). The mating transform M_i of each copy and R
    ///    ([`mating_transform`]). A mating transform that fails gives 0.
    /// 2. The internal freedoms (the bits 0x18A, or 0x14 without 0x80, of k) are 0 here.
    /// 3. `solve(M, freedoms, null, k)` (0x4ad590): three new exact copies of the node, each with
    ///    `reset_current_transform` and M_i (`apply_transform(M_i, false)`). The inversion flags (+17040) are 0.
    /// 4. `define_from` ([`Self::excited_define_from`]).
    ///
    /// # Panics
    ///
    /// For a class with internal freedoms, and for the panics of the callees.
    fn excited_solve(&mut self, target: &SolveTarget, copies: &[BondGeometry<'static>; 3]) -> (i32, bool) {
        let kind = self.type_classes.classes[target.class].kind();
        if kind.0 & INTERNAL_FREEDOM_BITS != 0 || (kind.0 & 0x14 != 0 && kind.0 & 0x80 == 0) {
            not_ported("the internal freedoms of solve", 0x4a_d790);
        }
        let view = self.bond_globals().view;
        let r = self.globals.resolutions;
        let reference = rigid_freedoms(kind, &self.excited_copy(target.node), &view, &r);
        let mut finals = [
            self.excited_copy(target.node),
            self.excited_copy(target.node),
            self.excited_copy(target.node),
        ];
        for (copy, last) in copies.iter().zip(finals.iter_mut()) {
            let Some(m) = mating_transform(&rigid_freedoms(kind, copy, &view, &r), &reference, &r) else {
                return (0, false);
            };
            last.apply_transform(&m, &view);
        }
        self.excited_define_from(target, &finals)
    }

    /// `DCM2_constrained_to_excited::define_from(copies, k, null)` (0x4ad2c0) for the class and the node of
    /// `target`. The result is 1 for an excitation, 2 in `solve_stack`, else 0, and `true` if the class then includes
    /// a contradiction (the original writes the byte +13976). O(1).
    ///
    /// 1. The three copies are the same if `DCM2_geometry::equivalent(c0, k, c1, k, L, A)` (0x5c4530) and the same of
    ///    c0 and c2 are true ([`copies_equivalent`]). L and A are the linear and the angular resolutions (manager
    ///    globals +88 and +96).
    /// 2. The same copies: the byte +14009 gives 2. A class in the state 3 merges the copy with its own (task B.4,
    ///    refer to [`Self::set_excitation`]). Else, with an end freedom (+20232) that is not in the state 3, the
    ///    copies must also be the same with the g2 linear accuracy (+88) and the relative tolerance (manager globals
    ///    +104), else the result is 0. Then `set_excitation` (0xb327b0) of the class with
    ///    `DCM2_constrained_geometry(node, k, c0, 0)` (0x302ca0): the state 3 ([`Self::set_solved_excitation`]).
    /// 3. Copies that are not the same: the byte +14010 gives 0. The byte +14009 gives `set_partially_excited`, and
    ///    else the class gets the `DCM2_constrained_geometry` of the three copies (0x3029a0): task K.5.
    /// 4. The result is 1, with the test of `includes_contradiction` of the class.
    ///
    /// # Panics
    ///
    /// For the merge of step 2 and the paths of step 3 that the port does not have, and for the panics of
    /// [`Self::set_solved_excitation`].
    fn excited_define_from(&mut self, target: &SolveTarget, copies: &[BondGeometry<'static>; 3]) -> (i32, bool) {
        let view = self.bond_globals().view;
        let r = self.globals.resolutions;
        let kind = self.type_classes.classes[target.class].kind();
        let same = |linear: f64, angular: f64| {
            copies_equivalent(kind, &copies[0], &copies[1], linear, angular, &view)
                && copies_equivalent(kind, &copies[0], &copies[2], linear, angular, &view)
        };
        if !same(r.linear, r.angular) {
            if target.jiggle_copies {
                return (0, false);
            }
            not_ported(
                if target.solving_stack {
                    "set_partially_excited of three different copies in define_from"
                } else {
                    "the constrained geometry of three different copies in define_from"
                },
                0x4a_d2c0,
            );
        }
        if target.solving_stack {
            return (2, false);
        }
        if self.type_classes.classes[target.class].state == FcState::Fixed {
            not_ported("the merge of the excitation of a fixed class in define_from", 0x4a_d2c0);
        }
        if target.end_state.is_some_and(|s| s != FcState::Fixed) && !same(self.bond_globals().accuracy, r.relative) {
            return (0, false);
        }
        self.set_solved_excitation(target.class, target.node);
        (1, self.type_classes.classes[target.class].includes_contradiction())
    }

    /// `set_excitation` (0xb327b0) of `class` with `DCM2_constrained_geometry(axis, k, c0, 0)` (0x302ca0): the state 3,
    /// and the copy of c0. O(1).
    ///
    /// The constructor makes a new exact copy with `reset_original(c0)` (0x5bc390): its original is the original of
    /// c0, which is the geometry of the axis, and its transforms are the identity. Thus in the g2 globals status 0 or
    /// 1, the copy (+72, `DCM2_geo_2d::make_from(k, copy, true)`) is the view of the cached axis, and the transform of
    /// c0 has no effect. `DCM2_constrained_freedom::merge` (0x305220) with the state 0 of the class gives the state 3.
    ///
    /// # Panics
    ///
    /// For a class with a state that is not 0 (`DCM2_constrained_geometry::merge`, 0x303020, task B.5, part t), for
    /// a status above 1 (the transform of the copy in that status), and for a view that the port does not have.
    fn set_solved_excitation(&mut self, class: Id<TypeClass>, axis: Id<GNode>) {
        let status = self.globals.apply_state.0;
        assert!(
            status <= 1,
            "the DCM2_constrained_geometry (0x302ca0) of define_from in the status {status} comes with task B.4"
        );
        let c = &self.type_classes.classes[class];
        assert!(
            c.state == FcState::Free,
            "DCM2_constrained_geometry::merge (0x303020) of a class with the state {:?} comes with task B.5, part t",
            c.state
        );
        let kind = c.kind();
        let view = self.bond_globals().view;
        let inverted = self.geometry(axis).inverted();
        let solved = GeoView::make_from(kind, &self.excited_copy(axis), &view, inverted)
            .unwrap_or_else(|reason| panic!("the copy of define_from (0x4ad2c0): {reason}"));
        let c = &mut self.type_classes.classes[class];
        c.state = c.state.merge(FcState::Fixed);
        c.constrained_geometry = Some(axis);
        c.solved = Some(solved);
    }
}

/// `DCM2_rigid_freedoms::add(k, g, false)` (0x92db30) on a new object: the position is slot 169 of `g`
/// (`value(true)`) for a component with a position (`has_gm_value`), and the direction is slot 172
/// (`direction(true, true)`) for a component with the bit 0. Then `add(rigid_geometry_type(k), position,
/// direction)` (0x92d730) of the kind 0: a line class (1025) gives the kind 3, a direction class (1) the kind 1, and
/// a position class (512) the kind 2. O(1).
///
/// # Panics
///
/// For the components of a set and of a relative transform (task K.5).
fn rigid_freedoms(kind: GComp, g: &BondGeometry, view: &ViewContext, r: &crate::manager::Resolutions) -> RigidFreedoms {
    let comp = i32::try_from(kind.0).unwrap_or(i32::MAX);
    assert!(
        !matches!(comp, 0x8000 | 196_608),
        "DCM2_rigid_freedoms::add (0x92db30) of the component {comp} in DCM2_constrained_to_excited::solve comes with \
         task K.5"
    );
    let position = if has_gm_value(comp) { g.value(view) } else { Vec2::ZERO };
    let direction = if comp & 1 != 0 { g.direction(view) } else { Vec2::ZERO };
    let mut rf = RigidFreedoms::new();
    rf.add(rigid_geometry_type(comp), position, direction, r.linear, view.angular);
    rf
}

/// `DCM2_geometry::equivalent(a, k, b, k, linear, angular)` (0x5c4530) of two copies with the same component `k`.
/// O(1).
///
/// - A direction (1): `angular > |d_a × d_b|` with the directions of slot 172 (`direction(true, true)`), of `b`
///   first. A NaN gives `false`.
/// - A position (512): `linear > |p_a − p_b|` with the positions of slot 169 (`value(true)`), of `b` first.
/// - The full component of the two geometry types: `DCM2_geometry::identical(a, b, linear, angular, false)`
///   ([`identical`]).
///
/// # Panics
///
/// For each other component: `DCM2_geometries_equivalent` (task K.5).
fn copies_equivalent(
    kind: GComp,
    a: &BondGeometry,
    b: &BondGeometry,
    linear: f64,
    angular: f64,
    view: &ViewContext,
) -> bool {
    match kind {
        GComp::DIRECTION => {
            let db = b.direction(view);
            let da = a.direction(view);
            angular > da.cross(db).abs()
        }
        GComp::POSITION => {
            let pb = b.value(view);
            let pa = a.value(view);
            linear > (pa - pb).length()
        }
        _ if kind == GComp::of_kind(a.kind) && kind == GComp::of_kind(b.kind) => {
            identical(a, b, linear, angular, false, view)
        }
        _ => not_ported(
            &format!("DCM2_geometries_equivalent of the component {}", kind.0),
            0x5c_4530,
        ),
    }
}

/// `DCM2_rigid_freedoms::mating_transform(other, &M)` (0x92df70) of two freedoms of the same type: M moves `other`
/// onto `this`. `None` for two different types (the result 0). O(1).
///
/// The type 1 (a direction) gives the rotation of step 1 about (0, 0), and the type 2 (a position) gives
/// `then_translate(b − q)` with the positions b of `this` and q of `other`. The type 3 (a position and a direction):
///
/// 1. M is the identity. With d and e the directions of `this` and of `other`: `then_rotate(q, d * e, d % e, L, A,
///    E)` (0xb199c0, [`Transform2d::then_rotate_composed`]) about the position q of `other`, with the linear and the
///    angular resolutions and the relative tolerance of the manager globals (+88, +96, +104).
/// 2. `DCM2_ray_2d::projected_vec(q)` (0x5670b0) of the ray of `this` (the position b and the direction d): with
///    n = (d.y, −d.x), the projection is `q − ((q − b) % n)·n`. Then `then_translate(projection − q)`.
///
/// Here `*` is the cross product and `%` the scalar product.
///
/// # Panics
///
/// For other types (task B.4).
fn mating_transform(
    this: &RigidFreedoms,
    other: &RigidFreedoms,
    r: &crate::manager::Resolutions,
) -> Option<Transform2d> {
    if this.kind != other.kind {
        return None;
    }
    let mut m = Transform2d::IDENTITY;
    let (d, e) = (this.direction, other.direction);
    match this.kind {
        // A direction: `then_rotate((0, 0), d * e, d % e, L, A, E)`.
        1 => {
            m.then_rotate_composed(
                Vec2::new(0.0, 0.0),
                d.cross(e),
                d.dot(e),
                r.linear,
                r.angular,
                r.relative,
            );
            return Some(m);
        }
        // A position: `then_translate(b − q)` with b of `this` and q of `other`.
        2 => {
            m.then_translate(this.position - other.position);
            return Some(m);
        }
        3 => {}
        kind => panic!("DCM2_rigid_freedoms::mating_transform (0x92df70) of the type {kind} comes with task B.4"),
    }
    let cos = d.dot(e);
    let sin = d.cross(e);
    let q = other.position;
    m.then_rotate_composed(q, sin, cos, r.linear, r.angular, r.relative);
    let n = Vec2::new(d.y, -d.x);
    let k = (q - this.position).dot(n);
    let projection = q - n * k;
    m.then_translate(projection - q);
    Some(m)
}

#[cfg(test)]
mod tests {
    use d3u::geom::Vec2;

    use super::{RigidFreedoms, equiv_g_comp, mating_transform};
    use crate::manager::Resolutions;
    use crate::system::type_classes::GComp;

    fn resolutions() -> Resolutions {
        Resolutions {
            linear: 1.0e-8,
            angular: 1.0e-11,
            relative: 10.0 * f64::EPSILON,
        }
    }

    /// The view of the state 0, with the angular resolution of the profile `comsol_batch` (0x3da5fd7fe1796496).
    fn view() -> crate::construct::geometry::ViewContext {
        crate::construct::geometry::ViewContext {
            state: crate::model::view::ApplyState(0),
            angular: f64::from_bits(0x3da5_fd7f_e179_6496),
            epsilon: 1.0e-13,
            renorm: false,
        }
    }

    fn line(p: [f64; 2], d: [f64; 2]) -> crate::construct::geometry::BondGeometry<'static> {
        crate::construct::geometry::BondGeometry::new(
            crate::model::kinds::GeometryKind::LINE,
            crate::model::geometry::GeometryValue::Line {
                point: Vec2::new(p[0], p[1]),
                direction: Vec2::new(d[0], d[1]),
            },
        )
    }

    /// `DCM2_geometry::equivalent` (0x5c4530) of the direction component: `A > |d1 × d2|`, thus two parallel lines
    /// at a distance are the same direction, two lines that turn by more than A are not, and two opposite directions
    /// are the same. The position component compares the base points with L.
    #[test]
    fn the_equivalence_of_two_copies_reads_only_the_component() {
        let v = view();
        let a = line([0.0, 0.0], [1.0, 0.0]);
        let b = line([0.0, 5.0], [1.0, 0.0]);
        let c = line([0.0, 0.0], [1.0, 1.0e-9]);
        let d = line([3.0, 0.0], [-1.0, 0.0]);
        assert!(super::copies_equivalent(
            GComp::DIRECTION,
            &a,
            &b,
            1.0e-8,
            v.angular,
            &v
        ));
        assert!(!super::copies_equivalent(
            GComp::DIRECTION,
            &a,
            &c,
            1.0e-8,
            v.angular,
            &v
        ));
        assert!(super::copies_equivalent(
            GComp::DIRECTION,
            &a,
            &d,
            1.0e-8,
            v.angular,
            &v
        ));
        assert!(!super::copies_equivalent(GComp::LINE, &a, &b, 1.0e-8, v.angular, &v));
        assert!(super::copies_equivalent(GComp::LINE, &a, &a, 1.0e-8, v.angular, &v));
    }

    /// `DCM2_rigid_freedoms::add(1, line, false)` (0x92db30) of a direction class gives the kind 1 with the direction
    /// of slot 172 and no position, and the mating transform of two directions turns about (0, 0).
    #[test]
    fn the_rigid_freedoms_of_a_direction_class_have_no_position() {
        let v = view();
        let r = resolutions();
        let a = super::rigid_freedoms(GComp::DIRECTION, &line([2.0, 3.0], [0.0, 2.0]), &v, &r);
        assert_eq!((a.kind, a.position, a.direction), (1, Vec2::ZERO, Vec2::new(0.0, 1.0)));
        let b = super::rigid_freedoms(GComp::LINE, &line([2.0, 3.0], [0.0, 2.0]), &v, &r);
        assert_eq!((b.kind, b.position), (3, Vec2::new(2.0, 3.0)));
    }

    #[test]
    fn equiv_g_comp_clears_the_direction_bit_of_a_line() {
        assert_eq!(equiv_g_comp(GComp::LINE), GComp::LINE_OFFSET);
        assert_eq!(equiv_g_comp(GComp::DIRECTION), GComp::DIRECTION);
        assert_eq!(equiv_g_comp(GComp::POSITION), GComp::POSITION);
    }

    #[test]
    fn the_mating_transform_of_two_equal_lines_is_the_identity() {
        let line = RigidFreedoms {
            kind: 3,
            position: Vec2::new(1.0, 2.0),
            direction: Vec2::new(0.6, 0.8),
            transform: None,
        };
        let m = mating_transform(&line, &line, &resolutions()).expect("the same type");
        assert_eq!(m.apply(Vec2::new(3.0, -4.0)), Vec2::new(3.0, -4.0));
    }

    #[test]
    fn the_mating_transform_moves_the_other_line_onto_this_line() {
        let this = RigidFreedoms {
            kind: 3,
            position: Vec2::new(0.0, 1.0),
            direction: Vec2::new(1.0, 0.0),
            transform: None,
        };
        let other = RigidFreedoms {
            kind: 3,
            position: Vec2::new(2.0, 3.0),
            direction: Vec2::new(1.0, 0.0),
            transform: None,
        };
        let m = mating_transform(&this, &other, &resolutions()).expect("the same type");
        assert_eq!(m.apply(other.position), Vec2::new(2.0, 1.0));
        let point = RigidFreedoms { kind: 2, ..other };
        assert!(mating_transform(&this, &point, &resolutions()).is_none());
    }

    /// The type 1 (a direction) turns about (0, 0), and the type 2 (a position) moves by the difference of the two
    /// positions (`DCM2_rigid_freedoms::mating_transform`, 0x92df70).
    #[test]
    fn the_mating_transform_of_a_direction_turns_and_of_a_position_moves() {
        let zero = Vec2::new(0.0, 0.0);
        let this = RigidFreedoms {
            kind: 1,
            position: zero,
            direction: Vec2::new(1.0, 0.0),
            transform: None,
        };
        let other = RigidFreedoms {
            direction: Vec2::new(1.0, 0.0),
            ..this
        };
        let m = mating_transform(&this, &other, &resolutions()).expect("the same type");
        assert_eq!(m.apply(Vec2::new(3.0, -4.0)), Vec2::new(3.0, -4.0));
        let a = RigidFreedoms {
            kind: 2,
            position: Vec2::new(1.0, 2.0),
            direction: zero,
            transform: None,
        };
        let b = RigidFreedoms {
            position: Vec2::new(4.0, -1.0),
            ..a
        };
        let m = mating_transform(&a, &b, &resolutions()).expect("the same type");
        assert_eq!(m.apply(b.position), a.position);
    }
}
