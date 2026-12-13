//! The entry layer of `DCM2_idimension_system::process_defined_classes(timing, flagged)` (0x4bb430): the analysis
//! of the classes that the fixed geometries define, with option 1038100 (task K.5).
//!
//! # What the port has
//!
//! - The entry with the constructor and the destructor of the object ([`System::process_defined_classes`]).
//! - `determine_defined_classes` (0x4ba860), the inner `process_defined_classes` (0x4b9d10), `solve_stack`
//!   (0x4b9520), `add_two_aways` (0x49b790) with `stack_two_aways` (0x4997b0), `initialise_internal_freedoms`
//!   (0x4a40e0) with `DCM2_internal_freedom::current_state` (0x65f5e0) and `class_now_defined` (0x4a3ed0) of an
//!   internal freedom, `detect_contradictions` (0x4b7110), `set_partially_excited_by_line_intersections`
//!   (0x4a54c0), `stack_one_aways` (0x4b8800) with `stack_one_aways_via_radius` (0x499680), `stack_from_sets`
//!   (0x4b8460) with the local types tables of the sets (the module `type_classes/local.rs`) and
//!   `DCM2_type_class::perpendicular` (0xb34900), `defined_value` (0x4a43e0), `usable_bond` (0x49ccf0 and 0x49aa60),
//!   and `exciting_value` (0x4a41e0).
//! - `stack_constraints_to_fixed` (0x4b60d0) and `stack_constraints_to_excited` (0x4b5330) with the
//!   `DCM2_cte_tch_constraint` objects, and their measure `DCM2_cte_constraint::unsatisfied` in
//!   `detect_contradictions` (the module `constraints`, task C.1pi).
//! - The entry part of `class_defined` (0x4b7e30), `stack_rigidities_to_defined` (0x4b5b50) with the pairs of
//!   `stack_from_sets` (0x4a4b90), and the empty case of `solve_from` (0x4b7720) (task C.1pi).
//! - The rest of `solve_from` with the tests of the subsets, up to the `compute` of `solve_class` (the module
//!   `solve`, task C.1pk).
//! - `set_class_defined` (0x4b06c0) up to its mating transforms (the module `set_class`), the walks of
//!   `propagate_from_point_classes` (0x4b34c0) and of `equal_dist_class_defined_by_distances` (0x4abf80) up to their
//!   acts (task C.1pp).
//! - `stack_one_aways_from_number` (0x4a4530), and `propagate_equations` (0x4a9f20) with `required_value`
//!   (0x49c110) and the excitation of a scalar class by three values (task C.1pt).
//! - `scalar_from_defined_dnode` (0x4abc10), the walk of `linear_pattern_value_defined` (0x4ab420), and the tail of
//!   `class_defined` for a defined class (`mark_bond_used` of the subset and `class_now_defined`, task C.1qi).
//!
//! Each callee that the port does not have is a named stop at its entry: `constant_curvature` of a fixed spline in `stack_from_sets`, the parts of `propagate_fully_defining` (0x4b4510)
//! that its doc names, the mating transforms of `set_class_defined`, `scalable_set_class_defined` (0x4b0f30), the
//! scalar classes of `class_defined`, the solve leaves after a `prepare_for_compute` of 1 in `compute` (0x4a2d80),
//! the rigid constraints of `stack_rigidities_to_defined`, `line_class_defined_from_circle` (0x4b2690),
//! `propagate_from_internal_freedom` (0x4b8e70), `propagate_all_fully_defining` (0x4b9190), the two
//! `propagate_partially_excited` functions (0x49c330 and 0x4a3b30), the three values of a rigid value in
//! `scalar_from_defined_dnode`, the copies of a size class of `propagate_from_point_classes`, the merge and the
//! line pattern of `linear_pattern_value_defined`, `make_usable_bond` (0x4a9630, the modes 4 and 5) of the two stack
//! functions, `process_redundant_constraints`
//! (0x4b6870), the circle test of `set_partially_excited_by_line_intersections`, and `has_fixed_member` (0xb33d90,
//! the timing 3 only).
//!
//! # The measure
//!
//! Measured with `gdb` on the original in the `feat` model of the seed 1699 (size 12, a breakpoint on each function
//! of the entry layer): in the first and the fifth of the 47 entries, the two `determine_defined_classes` find no
//! class and no internal freedom. Thus each stack is empty, and the entry runs `initialise_internal_freedoms`, the two
//! inner `process_defined_classes` with `add_two_aways` each, `solve_stack` with an empty stack,
//! `set_partially_excited_by_line_intersections`, and `detect_contradictions`, with no other call. The second entry
//! puts one point class (the state 3) onto the stack of the classes, and `stack_one_aways`,
//! `propagate_fully_defining`, and `class_defined` follow. The fourth entry calls
//! `equal_dist_class_defined_by_distances` of a scalar class, and no other leaf.
//!
//! In the `feat` profile (the 421 models that stopped at the call), 344 models ran the first entry to its end and
//! stopped after `prune_overconstrained` at the model box of option 1038100 (task C.1oj). With the model box
//! (`super::super::model_box`), `current_state`, the alignments of option 1038100, and `stack_one_aways` (task
//! C.1oq), the core stops of the profile are `propagate_fully_defining(true)` (165 direction classes, 66 point
//! classes, 31 classes of the kind 196608, and 2 circle classes), `equal_dist_class_defined_by_distances` (23),
//! and `linear_pattern_value_defined` (4).
//!
//! Measured with `gdb` in the `feat` model of the seed 2748 (size 12): 195 calls of `stack_one_aways`, 36 of them
//! go to `stack_one_aways_from_number`, and `stack_from_sets` reads the local types tables of a set 144 times.

use std::collections::HashSet;

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::constraints::{CteConstraint, HConstraint};
use super::solve::{MAJOR_RADIUS, MINOR_RADIUS, PATTERN_VALUE, RADIUS};
use super::{Excited, Flagged};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::numeric::cache::a_dimension;
use crate::system::e_node::{CfOwner, ENode};
use crate::system::equal_distance::EqualLink;
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::type_classes::equivalent::GeoView;
use crate::system::type_classes::internal_freedom::ConstrainedValue;
use crate::system::type_classes::make::{n_sub_classes, sub_class};
use crate::system::type_classes::{ClassFlavour, FcState, GComp, InternalFreedom, TABLE_COUNT, TcItem, TypeClass};
use crate::system::{Partition, System};

/// The constraint type DISTANCE: `stack_two_aways` and `set_partially_excited_by_line_intersections` read the
/// distance bonds of a point class
const DISTANCE: i32 = 6;
/// The constraint type TANGENT: `stack_two_aways` reads the tangent bonds of a circle class
const TANGENT: i32 = 7;
/// The table index of the relative transform classes (0x8000), the types table +128
const RELATIVE_TRANSFORM_TABLE: usize = 14;
/// The timing 3 of `process_defined_classes` (decompiled line 2266 of `prune_overconstrained`)
const TIMING_REDUNDANT: i32 = 3;
/// The value of `current_state` before its first member: the double at 0xb8d560
const MEMBER_VALUE_START: f64 = -999.0;
/// The mode 4 of the analysis (+40): `stack_one_aways` then reads the sub classes also of a direction class
const MODE_4: i32 = 4;
/// Bit 2 of the d node flag word +296: a d node with an offset tree
const D_OFFSET_TREE: u32 = 0x4;

/// `DCM2_g_node::internal_freedom_type(i)` (0x591af0, the switch on the geometry type `kind`): the dimension type of the
/// internal freedom `i`. A circle (2) gives 3, an ellipse (3) 10 and 11, a pattern (16 and 17) 27, a 2D pattern (25)
/// 28 and 29, and each other case 0. O(1).
pub(super) const fn internal_freedom_type(kind: i32, i: i32) -> i32 {
    match (kind, i) {
        (2, _) => 3,
        (3, 0) => 10,
        (3, 1) => 11,
        (16 | 17, _) => 27,
        (25, 0) => 28,
        (25, 1) => 29,
        _ => 0,
    }
}

/// The type rule of `DCM2_d_node_util::can_have_half_space(a, b, d)` (0x417620) for the geometry types `ta` of `a`
/// and `tb` of `b`: 1, 2, and 12 give `true`, and 3 thru 6 and 18 thru 21 give `true` if `tb` is 0, 2, or 12 (the
/// mask 0x1005 for a type of 12 or less). Each other type gives `false`. O(1).
const fn half_space_by_type(ta: i32, tb: i32) -> bool {
    match ta {
        1 | 2 | 12 => true,
        3..=6 | 18..=21 => tb >= 0 && tb <= 12 && (0x1005 >> tb) & 1 != 0,
        _ => false,
    }
}

/// Panic at the entry of a callee of `process_defined_classes` that the port does not have.
pub(super) fn core_stop(function: &str, address: u32) -> ! {
    panic!("{function} ({address:#x}) of DCM2_idimension_system::process_defined_classes comes with task K.5")
}

/// The mode test of a cf node of `stack_one_aways_from_number` (0x4a4530) and `propagate_equations` (0x4a9f20) with
/// the passive dword (+52) `passive`: the modes 0, 1, and 3 take an active cf node, the modes 2, 4, and 5 take each
/// cf node, and each other mode takes none. O(1).
const fn cf_node_taken(mode: i32, passive: bool) -> bool {
    match mode {
        0 | 1 | 3 => !passive,
        2 | 4 | 5 => true,
        _ => false,
    }
}

/// The two classes `a` and `b` of the ends of a d node in `stack_one_aways_from_number` (0x4a4530): if one of them is
/// flagged and the other is not, the other goes onto F. Two flagged or two unflagged classes do nothing. O(1).
///
/// # Panics
///
/// If the class to push is null (one end is flagged and the other has no class): the original reads +32 of null.
fn push_other_end(x: &Excited, f: &mut Flagged<TypeClass>, a: Option<Id<TypeClass>>, b: Option<Id<TypeClass>>) {
    let other = match (x.flagged(a), x.flagged(b)) {
        (true, false) => b,
        (false, true) => a,
        _ => return,
    };
    f.push(other.expect("stack_one_aways_from_number (0x4a4530) pushes the null class of an end of a d node"));
}

impl<F: Application> System<F> {
    /// `DCM2_idimension_system::process_defined_classes(timing, flagged)` (0x4bb430). O(n) in the classes, plus the
    /// analysis.
    ///
    /// The function acts if the object +3280 is null (always in the port) or has the status 1:
    ///
    /// 1. The constructor (0x49aed0) makes the object with the mode `timing` (+40). It writes 0 into the integer +48
    ///    of the d nodes of the dimension list (+104), of the system dimension list (+144), and of the e nodes of the
    ///    list +184 (`DCM2_v_node_list::reset_int`, 0x72dc50, writes 0 for each argument).
    /// 2. With the object +3280, `mark_bond_used` of its bond: not in the port.
    /// 3. `determine_defined_classes(true, flagged)`, then `determine_defined_classes(false, flagged)`
    ///    ([`Self::determine_defined_classes`]). If both give `true`: the timing 3 calls
    ///    `process_redundant_constraints` (0x4b6870), then `detect_contradictions`
    ///    ([`Self::excited_detect_contradictions`]). Else the byte +12 of the active types tables becomes 1.
    /// 4. The destructor (0x49b3f0): the used bond records (+5488) and the equation records (+6544) write 0 into the
    ///    integer +48 of their nodes, the e nodes of the stack +8624 (`propagate_equations`) get 0, each
    ///    `DCM2_cte_constraint` of the list +13984 gets slot 21, and the dimension list and the system dimension list
    ///    get `reset_int`.
    ///
    /// # Panics
    ///
    /// At the callees that the port does not have (task K.5), and if the type classes are not complete.
    pub(in crate::system) fn process_defined_classes(
        &mut self,
        p: Id<Partition>,
        timing: i32,
        flagged: Option<&Flagged<TypeClass>>,
    ) {
        let mut x = Excited::new(timing, self.active_tt(p));
        x.early_timing = timing <= 3;
        self.reset_excited_ints(p, true);
        let defined = self.determine_defined_classes(p, &mut x, true, flagged)
            && self.determine_defined_classes(p, &mut x, false, flagged);
        if defined {
            if timing == TIMING_REDUNDANT {
                core_stop("process_redundant_constraints", 0x4b_6870);
            }
            self.excited_detect_contradictions(&mut x);
        } else {
            let tt = self.active_tt(p);
            self.type_classes.tables.entry((p, tt)).or_default().contradicted = true;
        }
        for &d in x.used_bonds.iter().chain(&x.redundant_bonds) {
            self.d_nodes[d].number = 0;
        }
        for &e in &x.used_equations {
            self.e_nodes[e].number = 0;
        }
        self.reset_excited_ints(p, false);
    }

    /// The `reset_int` calls of the constructor (`with_equations`) and of the destructor: the integer +48 of each d
    /// node of the dimension list (+104) and of the system dimension list (+144) becomes 0, and with
    /// `with_equations` also of each e node of the list +184. O(n) in the nodes.
    fn reset_excited_ints(&mut self, p: Id<Partition>, with_equations: bool) {
        let partition = &self.partitions[p];
        let (dimensions, system, equations) = (partition.dimensions, partition.system_dimensions, partition.equations);
        for list in [dimensions, system] {
            for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
                self.d_nodes[d].number = 0;
            }
        }
        if let (true, Some(list)) = (with_equations, equations) {
            for e in nodes_of(&self.e_nodes, &self.e_lists, list) {
                self.e_nodes[e].number = 0;
            }
        }
    }

    /// `DCM2_constrained_to_excited::determine_defined_classes(direction_only, flagged)` (0x4ba860). The result is
    /// the result of the inner `process_defined_classes`. O(n) in the classes, plus the analysis.
    ///
    /// The byte +14008 gets `direction_only`. The local stack S gets the classes of the stack +48, which no function
    /// of the port fills (only the constructor and this function read +1072 and +1080). Then:
    ///
    /// - Without `direction_only`: each class with members of the 20 types tables of the active tt, from the table 0
    ///   and from the head of each table. The kind 0x40000 calls `equal_dist_class_defined_by_distances` and the kind
    ///   9 `linear_pattern_value_defined`. A class with a contradiction is skipped. A class in the state 3 goes to the
    ///   flagged nodes +2200 and onto S, but not in the mode 3 with no fixed member, and not if +2200 has it. A class
    ///   in the state 2 goes to +1104 and onto S, in the mode 3 only with the flag of `flagged`.
    /// - With `direction_only`: the sub class 1 (`DCM2_type_class::type_class(1)`, 0xb33f30) of each class with
    ///   members of the table 0, with the same tests of the states (no test of +2200), then the sub class 0x8000 of
    ///   each class with members of the table 14 (the state 3 only). Then `initialise_internal_freedoms` of the
    ///   internal freedom list of the active tt ([`Self::initialise_internal_freedoms`]).
    ///
    /// Then the inner `process_defined_classes(S, F)` with a new flagged set F
    /// ([`Self::excited_process_defined_classes`]). With the result `true`, without `direction_only`, and in the
    /// modes 0, 1, 2, 4, and 5: `stack_one_aways` of each class of +1104 (from the newest), then for each class of
    /// +2200 (from the newest) and each bond item of the class (from the head) with a d node whose two bonds are
    /// active: `exciting_value` of the d node. Then `solve_stack(F, true)` ([`Self::excited_solve_stack`]) and
    /// [`Self::set_partially_excited_by_line_intersections`].
    ///
    /// # Panics
    ///
    /// At the callees that the port does not have (task K.5), for a class of the table 0 or 14 with no sub class, and
    /// if the type classes are not complete.
    fn determine_defined_classes(
        &mut self,
        p: Id<Partition>,
        x: &mut Excited,
        direction_only: bool,
        flagged: Option<&Flagged<TypeClass>>,
    ) -> bool {
        x.direction_only = direction_only;
        let tt = self.active_tt(p);
        let mut s: Vec<Id<TypeClass>> = Vec::new();
        let flagged_has = |c: Id<TypeClass>| flagged.is_some_and(|f| f.contains(c));
        if direction_only {
            for c in self.type_classes.classes_of(p, tt, 0) {
                if self.type_classes.classes[c].members.is_empty() {
                    continue;
                }
                let c1 = self
                    .sub_class_of(c, GComp::DIRECTION)
                    .expect("determine_defined_classes (0x4ba860) reads the direction class of a class of the table 0");
                let class = &self.type_classes.classes[c1];
                if class.includes_contradiction() {
                    continue;
                }
                match class.state {
                    FcState::Fixed => {
                        if x.mode != TIMING_REDUNDANT || self.excited_has_fixed_member(c1) {
                            x.fixed.push(c1);
                            s.push(c1);
                        }
                    }
                    FcState::Defined => {
                        if x.mode != TIMING_REDUNDANT || flagged_has(c1) {
                            x.defined.push(c1);
                            s.push(c1);
                        }
                    }
                    _ => {}
                }
            }
            for c in self.type_classes.classes_of(p, tt, RELATIVE_TRANSFORM_TABLE) {
                if self.type_classes.classes[c].members.is_empty() {
                    continue;
                }
                let c1 = self.sub_class_of(c, GComp::RELATIVE_TRANSFORM).expect(
                    "determine_defined_classes (0x4ba860) reads the relative transform class of a class of the table 14",
                );
                let class = &self.type_classes.classes[c1];
                if !class.includes_contradiction()
                    && class.state == FcState::Fixed
                    && (x.mode != TIMING_REDUNDANT || self.excited_has_fixed_member(c1))
                {
                    x.fixed.push(c1);
                    s.push(c1);
                }
            }
            self.initialise_internal_freedoms(p, x);
        } else {
            for index in 0..TABLE_COUNT {
                for c in self.type_classes.classes_of(p, tt, index) {
                    if self.type_classes.classes[c].members.is_empty() {
                        continue;
                    }
                    match self.type_classes.classes[c].kind() {
                        GComp::SCALAR => self.excited_equal_dist_class_defined_by_distances(x, c),
                        GComp::LINEAR_PATTERN => self.excited_linear_pattern_value_defined(x, c),
                        _ => {}
                    }
                    let class = &self.type_classes.classes[c];
                    if class.includes_contradiction() {
                        continue;
                    }
                    match class.state {
                        FcState::Fixed => {
                            if (x.mode == TIMING_REDUNDANT && !self.excited_has_fixed_member(c)) || x.fixed.contains(c)
                            {
                                continue;
                            }
                            x.fixed.push(c);
                            s.push(c);
                        }
                        FcState::Defined => {
                            if x.mode != TIMING_REDUNDANT || flagged_has(c) {
                                x.defined.push(c);
                                s.push(c);
                            }
                        }
                        _ => {}
                    }
                }
            }
        }
        let mut f = Flagged::default();
        let result = self.excited_process_defined_classes(x, &mut s, &mut f);
        if result && !direction_only && matches!(x.mode, 0 | 1 | 2 | 4 | 5) {
            let defined: Vec<Id<TypeClass>> = x.defined.newest_first().collect();
            for c in defined {
                self.excited_stack_one_aways(x, c, &mut f);
            }
            let fixed: Vec<Id<TypeClass>> = x.fixed.newest_first().collect();
            for c in fixed {
                let tt = self.type_classes.classes[c].tt;
                for &item in &self.type_classes.classes[c].items {
                    let h = self.type_classes.items[item].bond;
                    let d = self.bonds[h].d_node;
                    let [h1, h2] = self.d_nodes[d].bonds;
                    if !self.bonds[h1].passive
                        && !self.bonds[h2].passive
                        && self.excited_exciting_value(x, d, tt)
                        && self.excited_usable_bond(x, h, true)
                    {
                        let partner = self.excited_partner_class(item);
                        let state = self.type_classes.classes[partner].state;
                        if !matches!(state, FcState::Defined | FcState::Fixed | FcState::Frozen) {
                            f.push(partner);
                        }
                    }
                }
            }
            self.excited_solve_stack(x, &mut f, true);
            self.set_partially_excited_by_line_intersections(x);
        }
        result
    }

    /// `DCM2_type_class::has_fixed_member()` (0xb33d90) in the mode 3. The timing 3 is not in the port.
    ///
    /// # Panics
    ///
    /// Always (task K.5).
    fn excited_has_fixed_member(&self, c: Id<TypeClass>) -> bool {
        let kind = self.type_classes.classes[c].kind().0;
        core_stop(
            &format!("has_fixed_member of a class of the kind {kind} in the timing 3"),
            0xb3_3d90,
        )
    }

    /// `DCM2_constrained_to_excited::initialise_internal_freedoms(list)` (0x4a40e0): each internal freedom of the
    /// list of the active tt, from the head, that is not in the flagged nodes +3296 or +4392 gets `current_state`
    /// ([`Self::internal_freedom_current_state`]), and the states 2 and 3 give `class_now_defined(f)`
    /// ([`Excited::freedom_now_defined`]). O(f·m·r) for f internal freedoms with m members of r radius bonds.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::internal_freedom_current_state`].
    fn initialise_internal_freedoms(&self, p: Id<Partition>, x: &mut Excited) {
        let tt = self.active_tt(p);
        let Some(list) = self.type_classes.freedom_lists.get(&(p, tt)) else {
            return;
        };
        for &f in &list.freedoms {
            if x.intf_defined.contains(f) || x.intf_fixed.contains(f) {
                continue;
            }
            if matches!(
                self.internal_freedom_current_state(f),
                FcState::Defined | FcState::Fixed
            ) {
                x.freedom_now_defined(f, self.type_classes.freedoms[f].value.state);
            }
        }
    }

    /// `DCM2_internal_freedom::current_state()` (0x65f5e0): the state that the members of the internal freedom `f`
    /// give, with no write. O(m·r) for m members with r radius bonds.
    ///
    /// The tolerance T is the linear resolution (manager globals +88), or the angular resolution (+96) for the scalar
    /// type 1 (+208). The state s starts at 0 and the value v at −999.0 (the double at 0xb8d560). Each member (the list
    /// +200 from the head) with the geometry g and the dimension type t (+68):
    ///
    /// 1. If g is unmovable (slot 94, `unmovable(false)`) or in a set (`my_set(true)`), x is the value of the internal
    ///    freedom t of g (geometry slot 49, [`Self::present_internal_freedom`]). The state 2 gives 5. The state 3 gives
    ///    5 if |x − v| > T (`comisd` with `ja`), else v becomes x. The state 0 writes x into v and 3 into s.
    /// 2. Else each of the first (the active count +16) radius bonds of g (+176) from the head whose r node has the
    ///    type t (+236) and no variable (+128): a rigid r node (+232 bit 0) reads x = slot 95 (`solved_value`). The
    ///    state 3 then gives 5 if |x − v| > T, the state 2 gives 5, and the state 0 becomes 3 with no write of v. A
    ///    r node that is not rigid and has a non-rigid value (slot 145, the base `DCM2_r_node::non_rigid_value` of each
    ///    class: `a_dimension`, and no `hes_node`) gives 5 in the states 2 and 3, and the state 0 becomes 2.
    ///
    /// The result is s after the last member.
    ///
    /// # Panics
    ///
    /// For an internal freedom value with no port ([`Self::present_internal_freedom`]).
    fn internal_freedom_current_state(&self, f: Id<InternalFreedom>) -> FcState {
        let freedom = &self.type_classes.freedoms[f];
        let r = self.globals.resolutions;
        let tolerance = if freedom.scalar != 0 { r.angular } else { r.linear };
        let mut state = FcState::Free;
        let mut v = MEMBER_VALUE_START;
        let far = |x: f64, v: f64| (x - v).abs() > tolerance;
        for m in &freedom.members {
            if self.unmovable(m.g) || self.my_rigid_set(m.g).is_some() {
                let x = self
                    .present_internal_freedom(m.g, m.dim)
                    .unwrap_or_else(|reason| panic!("{reason} in DCM2_internal_freedom::current_state (0x65f5e0)"));
                match state {
                    FcState::Defined => return FcState::Contradicted,
                    FcState::Fixed if far(x, v) => return FcState::Contradicted,
                    _ => {
                        v = x;
                        state = FcState::Fixed;
                    }
                }
                continue;
            }
            let Some(list) = self.g_nodes[m.g].radius_bonds else {
                continue;
            };
            let count = usize::try_from(self.g_nodes[m.g].radius_bond_counts.0[0]).unwrap_or(0);
            for h in nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
                .into_iter()
                .take(count)
            {
                let rn = self.radius_bonds[h].r_node;
                let node = &self.r_nodes[rn];
                if node.kind.0 != m.dim || node.variable.is_some() {
                    continue;
                }
                if node.rigid {
                    let x = self.r_solved_value(rn);
                    match state {
                        FcState::Fixed if far(x, v) => return FcState::Contradicted,
                        FcState::Free | FcState::Fixed => state = FcState::Fixed,
                        _ => return FcState::Contradicted,
                    }
                } else if a_dimension(node.kind) {
                    if state != FcState::Free {
                        return FcState::Contradicted;
                    }
                    state = FcState::Defined;
                }
            }
        }
        state
    }

    /// The inner `DCM2_constrained_to_excited::process_defined_classes(S, F)` (0x4b9d10). The result is `false` if a
    /// propagation gives 1 or a stop byte (+13976 thru +13979) is set, else `true`. O(n) in the classes, plus the
    /// analysis.
    ///
    /// The local stack L, the stacks A (classes) and B (internal freedoms) of the propagations, and the local flagged
    /// set T. The stacks pop their newest item. Until S and F are empty:
    ///
    /// 1. Each class c that S pops goes onto L and gets `stack_one_aways(c, F)` and `propagate_fully_defining(c, A,
    ///    B, true)`. The result 1 gives `false`. The result 3 moves each class of A onto S and L (with
    ///    `stack_one_aways`), and gives each internal freedom of B `propagate_from_internal_freedom(f, F)`.
    /// 2. Each class that F pops and that +1104, +2200, and +12880 do not have goes to T. With `class_defined(c,
    ///    true)`, a stop byte gives `false`, else c goes onto S with `stack_one_aways`.
    /// 3. With S empty: each class that L pops gets `propagate_fully_defining(c, A, B, false)`, with the results as
    ///    in step 1. A class of A that goes onto S ends this step. Else `add_two_aways(T)`
    ///    ([`Self::excited_add_two_aways`]), and the first class that T pops, that the three flagged nodes do not
    ///    have, and that `class_defined(c, false)` defines goes onto S and L with `stack_one_aways` (a stop byte gives
    ///    `false`).
    ///
    /// # Panics
    ///
    /// At the callees that the port does not have (task K.5).
    fn excited_process_defined_classes(
        &mut self,
        x: &mut Excited,
        s: &mut Vec<Id<TypeClass>>,
        f: &mut Flagged<TypeClass>,
    ) -> bool {
        let mut l: Vec<Id<TypeClass>> = Vec::new();
        let mut a: Vec<Id<TypeClass>> = Vec::new();
        let mut b: Vec<Id<InternalFreedom>> = Vec::new();
        let mut t: Flagged<TypeClass> = Flagged::default();
        loop {
            while let Some(c) = s.pop() {
                l.push(c);
                self.excited_stack_one_aways(x, c, f);
                match self.excited_propagate_fully_defining(x, c, &mut a, &mut b, true) {
                    1 => return false,
                    3 => {
                        while let Some(n) = a.pop() {
                            s.push(n);
                            l.push(n);
                            self.excited_stack_one_aways(x, n, f);
                        }
                        while let Some(i) = b.pop() {
                            self.excited_propagate_from_internal_freedom(x, i, f);
                        }
                    }
                    _ => {}
                }
            }
            while let Some(c) = f.pop() {
                if x.known(c) {
                    continue;
                }
                t.push(c);
                if self.excited_class_defined(x, c, true) {
                    if x.stopped() {
                        return false;
                    }
                    s.push(c);
                    self.excited_stack_one_aways(x, c, f);
                }
            }
            if !s.is_empty() {
                continue;
            }
            let mut changed = false;
            while let Some(c) = l.pop() {
                match self.excited_propagate_fully_defining(x, c, &mut a, &mut b, false) {
                    1 => return false,
                    3 => {
                        changed = false;
                        while let Some(n) = a.pop() {
                            s.push(n);
                            l.push(n);
                            changed = true;
                            self.excited_stack_one_aways(x, n, f);
                        }
                        while let Some(i) = b.pop() {
                            self.excited_propagate_from_internal_freedom(x, i, f);
                        }
                        if changed {
                            break;
                        }
                    }
                    _ => {}
                }
            }
            if !changed {
                self.excited_add_two_aways(x, &mut t);
                while let Some(c) = t.pop() {
                    if !x.known(c) && self.excited_class_defined(x, c, false) {
                        if x.stopped() {
                            return false;
                        }
                        s.push(c);
                        l.push(c);
                        self.excited_stack_one_aways(x, c, f);
                        break;
                    }
                }
            }
            if s.is_empty() && f.is_empty() {
                return true;
            }
        }
    }

    /// `DCM2_constrained_to_excited::add_two_aways(F)` (0x49b790). O(n) in the classes of F.
    ///
    /// Each class that F pops goes onto a local stack L and to a local flagged set T. Then each circle class (the
    /// kind 514) of L, from the first pop, gets `stack_two_aways(c, T)` ([`Self::excited_stack_two_aways`]). Then
    /// each class that T pops goes to F. Thus F keeps the sequence of its classes, with the two-away classes below
    /// them.
    fn excited_add_two_aways(&self, x: &Excited, f: &mut Flagged<TypeClass>) {
        let mut popped = Vec::new();
        let mut t: Flagged<TypeClass> = Flagged::default();
        while let Some(c) = f.pop() {
            popped.push(c);
            t.push(c);
        }
        for c in popped {
            if self.type_classes.classes[c].kind() == GComp::CIRCLE {
                self.excited_stack_two_aways(x, c, &mut t);
            }
        }
        while let Some(c) = t.pop() {
            f.push(c);
        }
    }

    /// `DCM2_constrained_to_excited::stack_two_aways(c, F)` (0x4a4b70 and its part 0x4997b0) of a circle class `c`.
    /// O(b) in the bond items.
    ///
    /// 1. Each bond item of the position class of `c` (`type_class(512)`), from the head, whose d node is a DISTANCE
    ///    and whose partner class is a line class (the kind 1025) that +1104 and +2200 do not have: the partner class
    ///    goes to F.
    /// 2. The same for each bond item of `c` whose d node is a TANGENT.
    ///
    /// # Panics
    ///
    /// For a circle class with no position class.
    fn excited_stack_two_aways(&self, x: &Excited, c: Id<TypeClass>, f: &mut Flagged<TypeClass>) {
        let position = self
            .sub_class_of(c, GComp::POSITION)
            .expect("stack_two_aways (0x4997b0) reads the position class of a circle class");
        for (class, kind) in [(position, DISTANCE), (c, TANGENT)] {
            for &item in &self.type_classes.classes[class].items {
                let it = &self.type_classes.items[item];
                if self.d_nodes[self.bonds[it.bond].d_node].kind.0 != kind {
                    continue;
                }
                let partner = self.excited_partner_class(item);
                if self.type_classes.classes[partner].kind() == GComp::LINE && !x.flagged(Some(partner)) {
                    f.push(partner);
                }
            }
        }
    }

    /// The class of the partner item (+80 → +8 → +24) of the bond item `item`. O(1).
    ///
    /// # Panics
    ///
    /// For a bond item with no partner.
    pub(super) fn excited_partner_class(&self, item: Id<TcItem>) -> Id<TypeClass> {
        let partner = self.type_classes.items[item]
            .partner
            .expect("a bond item of DCM2_constrained_to_excited has a partner item (+80)");
        self.type_classes.items[partner].class
    }

    /// `DCM2_constrained_to_excited::solve_stack(F, b)` (0x4b9520). The result is `false` at a stop byte, else
    /// `true`. O(n) in the classes, plus the analysis.
    ///
    /// The byte +14009 gets `b`. Without `b`, `add_two_aways(F)` comes first. Then, while a class was defined in the
    /// last pass: each class c that F pops and that +1104, +2200, and +12880 do not have gets `class_defined(c,
    /// false)`. A defined class of +1104 or +2200 gets `propagate_all_fully_defining(c, F)`, and a defined class of
    /// +12880 the two `propagate_partially_excited` functions. A stop byte (+13976 thru +13979) then gives `false`. A
    /// class that is not defined goes to a local flagged set T. At the end,
    /// each class that T pops and that +1104 and +2200 do not have goes back to F, and the byte +14009 gets 0.
    ///
    /// # Panics
    ///
    /// At the callees that the port does not have (task K.5).
    fn excited_solve_stack(&mut self, x: &mut Excited, f: &mut Flagged<TypeClass>, b: bool) -> bool {
        x.solving_stack = b;
        let mut t: Flagged<TypeClass> = Flagged::default();
        if !x.solving_stack {
            self.excited_add_two_aways(x, f);
        }
        loop {
            let mut again = false;
            while let Some(c) = f.pop() {
                if x.known(c) {
                    continue;
                }
                if !self.excited_class_defined(x, c, false) {
                    t.push(c);
                    continue;
                }
                if x.defined.contains(c) || x.fixed.contains(c) {
                    self.excited_propagate_all_fully_defining(x, c, f);
                } else if x.partial.contains(c) {
                    core_stop("propagate_partially_excited_to_super_classes", 0x49_c330);
                }
                // The byte +13976 and the byte +13978 give 0 through `LABEL_19`, and the bytes +13977 and +13979 give
                // the value of the byte before them, which is 0 there.
                if x.stopped() {
                    return false;
                }
                again = true;
            }
            if !again {
                break;
            }
        }
        while let Some(c) = t.pop() {
            if !x.flagged(Some(c)) {
                f.push(c);
            }
        }
        x.solving_stack = false;
        true
    }

    /// `DCM2_constrained_to_excited::detect_contradictions()` (0x4b7110). O(n) in the classes, plus the measures.
    ///
    /// 1. For each class of +1104 (from the newest, the stack data +2144 from the index 0):
    ///    `stack_constraints_to_excited` and `stack_constraints_to_fixed`, then the measure of each constraint of the
    ///    local stack as in step 2.
    /// 2. For each class c of +2200 (from the newest, the stack data +3240 from the index 0):
    ///    `stack_constraints_to_fixed(c, S, a3, false)` with a3 = the mode is not 4 or 5
    ///    ([`Self::excited_stack_constraints_to_fixed`]) into a new local stack S. Each constraint of S from the
    ///    newest, up to a null one: a constraint with a d node (slot 30) whose compute class (slot 34) is flagged (the
    ///    masks +2168 and +3264) gets `unsatisfied(g)` ([`Self::cte_unsatisfied`]) with g the kind of c (the types
    ///    table +8 → +44). The result 1 gives `force_contradicted` (0xb32a30, [`Self::overdefine_class`]) to the
    ///    compute, the support (slot 36), and the support2 (slot 38, if any) classes in the modes other than 4, and
    ///    sets the byte +13976.
    ///
    /// With no class in the two flagged nodes, the function does nothing. The first walk calls
    /// `stack_constraints_to_excited(c, S, a3, true)` ([`Self::excited_stack_constraints_to_excited`]), then
    /// `stack_constraints_to_fixed(c, S, a3, false)`, into one stack.
    ///
    /// # Panics
    ///
    /// For the panics of the two stack functions and of [`Self::cte_unsatisfied`].
    pub(super) fn excited_detect_contradictions(&mut self, x: &mut Excited) {
        let a3 = !matches!(x.mode, 4 | 5);
        let defined: Vec<Id<TypeClass>> = x.defined.newest_first().collect();
        for c in defined {
            let mut stack = self.excited_stack_constraints_to_excited(x, c, a3, true);
            stack.extend(self.excited_stack_constraints_to_fixed(x, c, a3, false));
            self.excited_measure_constraints(x, c, &stack);
        }
        let fixed: Vec<Id<TypeClass>> = x.fixed.newest_first().collect();
        for c in fixed {
            let stack = self.excited_stack_constraints_to_fixed(x, c, a3, false);
            self.excited_measure_constraints(x, c, &stack);
        }
    }

    /// The measure of the stack of the class `c` in [`Self::excited_detect_contradictions`]: each constraint from the
    /// newest whose compute class is flagged gets `unsatisfied(g)` with g the kind of `c`. The result 1 overdefines
    /// the compute, the support, and the support2 classes (not in the mode 4) and sets the byte +13976. O(n) in the
    /// constraints, plus the measures.
    fn excited_measure_constraints(&mut self, x: &mut Excited, c: Id<TypeClass>, stack: &[CteConstraint]) {
        let g = self.type_classes.classes[c].kind();
        for &k in stack.iter().rev() {
            let compute = self.cte_compute_class(k);
            if !x.flagged(Some(compute)) || self.cte_unsatisfied(x, k, g) != 1 {
                continue;
            }
            if x.mode != MODE_4 {
                let support = self.cte_support_class(k);
                let support2 = self.cte_support2_class(x, k);
                self.overdefine_class(compute);
                self.overdefine_class(support);
                if let Some(t) = support2 {
                    self.overdefine_class(t);
                }
            }
            x.stops[0] = true;
        }
    }

    /// `DCM2_constrained_to_excited::stack_constraints_to_fixed(c, stack, a3, a4)` (0x4b60d0): the constraints of
    /// the class `c` to the fixed classes, in the sequence of the pushes (the original pushes at `data − 8`, thus the
    /// reads from the index 0 take the last one first). O(b) in the bond items and the bonds of the members.
    ///
    /// 1. Each bond item of `c` from the head whose partner class is in +2200 (the mask +3264), whose d node d has no
    ///    exciting value, a defined value, and is not within a set (slot 263): a star d node (slot 324) needs rows
    ///    (slot 64) and `a3`, and the class of its rigid star in +2200. For a rigid star (slot 280), the star must
    ///    have the component of `c` (`star_has_component`), and the class is the class of the third node for
    ///    `g_comp_third` (in the modes 0 thru 5). A star d node of a star that is not rigid reads slot 30 of the item
    ///    (`DCM2_tc_h_node::third`, null): no constraint. Then a usable bond (`usable_bond(h, true)`) makes a
    ///    `DCM2_cte_tch_constraint` (0x4a8df0), and else `make_usable_bond` (0x4a9630), which gives null in the modes
    ///    other than 4 and 5. The original also pushes the partner class onto a local flagged set if d is not moved
    ///    (`DCM2_d_node::moved`). Only its destructor reads the set, thus the port keeps no set.
    /// 2. With `a3`: each member from the head and each bond of its list (+168) from the head whose d node is a star d
    ///    node (slot 279) with a defined value, a usable bond (the clone of `usable_bond`), no bond item in the active
    ///    tt (`DCM2_h_node::tc_h_node`), no bit of `applies_to` of the bond in its integer +48, and rows: the
    ///    component of the bond (`applies_to`, or `g_comp` of the rigid star, or `g_comp_third` for its third star d
    ///    node without `a4`) with all bits of e (`equiv_g_comp` of `c`). Then the classes of the other two nodes of
    ///    the star (for `applies_to` of the first bond of each other star d node) in +2200 make a
    ///    `DCM2_cte_h_constraint` ([`Self::excited_h_constraint`]).
    ///
    /// # Panics
    ///
    /// At `make_usable_bond` in the modes 4 and 5 (task K.5), and for the panics of [`Self::excited_h_constraint`].
    pub(super) fn excited_stack_constraints_to_fixed(
        &self,
        x: &Excited,
        c: Id<TypeClass>,
        a3: bool,
        a4: bool,
    ) -> Vec<CteConstraint> {
        let mut stack = Vec::new();
        let class = &self.type_classes.classes[c];
        let tt = class.tt;
        for &item in &class.items {
            let partner = self.excited_partner_class(item);
            if !x.fixed.contains(partner) {
                continue;
            }
            let h = self.type_classes.items[item].bond;
            let d = self.bonds[h].d_node;
            if self.excited_exciting_value(x, d, tt) || !self.excited_defined_value(x, d, tt) || self.within_set(d) {
                continue;
            }
            if let Some(star) = self.star_of_d(d) {
                if self.d_rows(d) == 0 || !a3 {
                    continue;
                }
                if self.g_nodes[star].rigid_star.is_none() {
                    continue;
                }
                if !self.excited_star_has_component(star, c) {
                    continue;
                }
                let third = self.star_third_node(star);
                let comp = if x.mode <= 5 {
                    self.rigid_star_g_comp_third(star)
                } else {
                    GComp::NONE
                };
                let Some(t) = self.type_classes.type_class(third, comp, tt) else {
                    continue;
                };
                if !x.fixed.contains(t) {
                    continue;
                }
            }
            if self.excited_usable_bond(x, h, true) {
                stack.push(CteConstraint::Tch(item));
            } else if matches!(x.mode, 4 | 5) {
                core_stop(
                    &format!(
                        "make_usable_bond of stack_constraints_to_fixed of a class of the kind {}",
                        class.kind().0
                    ),
                    0x4a_9630,
                );
            }
        }
        if !a3 {
            return stack;
        }
        let e = super::equiv_g_comp(class.kind());
        for &g in &class.members {
            for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
                let d = self.bonds[h].d_node;
                let Some(star) = self.star_of_d(d) else {
                    continue;
                };
                if !self.excited_defined_value(x, d, tt)
                    || !self.excited_usable_bond(x, h, false)
                    || self.type_classes.bond_items.contains_key(&(h, x.tt))
                    || self.excited_used_components(d) & self.applies_to(h).0 != 0
                    || self.d_rows(d) == 0
                {
                    continue;
                }
                let comp = if self.g_nodes[star].rigid_star.is_none() {
                    self.applies_to(h)
                } else if self.star_d_nodes(star)[2] != d {
                    self.rigid_star_g_comp(star)
                } else if a4 {
                    continue;
                } else {
                    self.rigid_star_g_comp_third(star)
                };
                if !comp.has_sub_component(e) {
                    continue;
                }
                let (n1, n2) = self.other_two_nodes(star, d);
                let [b1, b2] = self.star_other_two(star, d);
                let class_of = |n: Id<GNode>, b: Id<DNode>| {
                    let comp = self.applies_to(self.d_nodes[b].bonds[0]);
                    self.type_classes.type_class(n, comp, tt)
                };
                if let (Some(t1), Some(t2)) = (class_of(n1, b1), class_of(n2, b2))
                    && x.fixed.contains(t1)
                    && x.fixed.contains(t2)
                {
                    stack.push(self.excited_h_constraint(h, [(n1, t1), (n2, t2)], tt));
                }
            }
        }
        stack
    }

    /// `DCM2_constrained_to_excited::stack_constraints_to_excited(c, stack, a3, a4)` (0x4b5330): the constraints of
    /// the class `c` to the defined classes, in the sequence of the pushes. O(b) in the bond items and the bonds of
    /// the members.
    ///
    /// 1. Each bond item of `c` from the head, with its d node d and the class P of its partner item: with an exciting
    ///    value of d ([`Self::excited_exciting_value`]), P must be flagged (+2168 or +3264). Else P must be in +1104
    ///    (the mask +2168 only), d must have a defined value, and d must not be within a set (slot 263). Then a star d
    ///    node (slot 324) needs rows (slot 64), `a3`, and a rigid star (slot 280) with the component of `c`
    ///    (`star_has_component`): the class of the third node for `g_comp_third` (the modes 0 thru 5) must be
    ///    flagged. A star that is not rigid reads slot 30 of the item (`DCM2_tc_h_node::third`, null): no constraint.
    ///    Then a usable bond (`usable_bond(h, true)`) makes a `DCM2_cte_tch_constraint`, and else `make_usable_bond`
    ///    (0x4a9630), which gives null in the modes other than 4 and 5. The original also pushes P onto a local
    ///    flagged set that only its destructor reads.
    /// 2. With `a3`: each member from the head and each bond h of its list (+168) from the head whose d node has a
    ///    star (slot 279), a defined value, a usable bond (the clone of `usable_bond`), no bit of `applies_to(h)` in
    ///    its integer +48, and no bond item in the active tt (`DCM2_h_node::tc_h_node`): the component of the bond
    ///    (`g_comp` of a rigid star, `g_comp_third` for its third star d node without `a4`, else `applies_to(h)`)
    ///    must have all bits of e (`equiv_g_comp` of `c`). Then the classes of the other two nodes of the star (for
    ///    `applies_to` of the first bond of each other star d node) that are both flagged, and not both in +2200, make
    ///    a `DCM2_cte_h_constraint` ([`Self::excited_h_constraint`]).
    ///
    /// # Panics
    ///
    /// At `make_usable_bond` in the modes 4 and 5 (task K.5), and for the panics of [`Self::excited_h_constraint`].
    pub(super) fn excited_stack_constraints_to_excited(
        &self,
        x: &Excited,
        c: Id<TypeClass>,
        a3: bool,
        a4: bool,
    ) -> Vec<CteConstraint> {
        let mut stack = Vec::new();
        let class = &self.type_classes.classes[c];
        let tt = class.tt;
        for &item in &class.items {
            let h = self.type_classes.items[item].bond;
            let d = self.bonds[h].d_node;
            let partner = self.excited_partner_class(item);
            if self.excited_exciting_value(x, d, tt) {
                if !x.flagged(Some(partner)) {
                    continue;
                }
            } else if !x.defined.contains(partner) || !self.excited_defined_value(x, d, tt) || self.within_set(d) {
                continue;
            }
            if let Some(star) = self.star_of_d(d) {
                if self.d_rows(d) == 0 || !a3 || self.g_nodes[star].rigid_star.is_none() {
                    continue;
                }
                if !self.excited_star_has_component(star, c) {
                    continue;
                }
                let comp = if x.mode <= 5 {
                    self.rigid_star_g_comp_third(star)
                } else {
                    GComp::NONE
                };
                let third = self.type_classes.type_class(self.star_third_node(star), comp, tt);
                if third.is_none() || !x.flagged(third) {
                    continue;
                }
            }
            if self.excited_usable_bond(x, h, true) {
                stack.push(CteConstraint::Tch(item));
            } else if matches!(x.mode, 4 | 5) {
                core_stop(
                    &format!(
                        "make_usable_bond of stack_constraints_to_excited of a class of the kind {}",
                        class.kind().0
                    ),
                    0x4a_9630,
                );
            }
        }
        if !a3 {
            return stack;
        }
        let e = super::equiv_g_comp(class.kind());
        for &g in &class.members {
            for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
                let d = self.bonds[h].d_node;
                let Some(star) = self.star_of_d(d) else {
                    continue;
                };
                if !self.excited_defined_value(x, d, tt)
                    || !self.excited_usable_bond(x, h, false)
                    || self.excited_used_components(d) & self.applies_to(h).0 != 0
                    || self.type_classes.bond_items.contains_key(&(h, x.tt))
                {
                    continue;
                }
                let comp = if self.g_nodes[star].rigid_star.is_none() {
                    self.applies_to(h)
                } else if self.star_d_nodes(star)[2] != d {
                    self.rigid_star_g_comp(star)
                } else if a4 {
                    continue;
                } else {
                    self.rigid_star_g_comp_third(star)
                };
                if !comp.has_sub_component(e) {
                    continue;
                }
                let (n1, n2) = self.other_two_nodes(star, d);
                let [b1, b2] = self.star_other_two(star, d);
                let class_of = |n: Id<GNode>, b: Id<DNode>| {
                    let comp = self.applies_to(self.d_nodes[b].bonds[0]);
                    self.type_classes.type_class(n, comp, tt)
                };
                if let (Some(t1), Some(t2)) = (class_of(n1, b1), class_of(n2, b2))
                    && x.flagged(Some(t1))
                    && x.flagged(Some(t2))
                    && !(x.fixed.contains(t1) && x.fixed.contains(t2))
                {
                    stack.push(self.excited_h_constraint(h, [(n1, t1), (n2, t2)], tt));
                }
            }
        }
        stack
    }

    /// The constructor of `DCM2_cte_h_constraint(h)` (0x4a8f90) of the bond `h` of a star d node, with the other two
    /// nodes of the star and their classes `others` (the type nodes of slot 333 for `applies_to` of the first bond of
    /// each other star d node). The compute class is the class of the g node of `h` for `applies_to(h)`. O(1).
    ///
    /// # Panics
    ///
    /// For a g node with no compute class (the original reads the class of a null type node).
    fn excited_h_constraint(&self, h: Id<Bond>, others: [(Id<GNode>, Id<TypeClass>); 2], tt: u8) -> CteConstraint {
        let compute_class = self
            .type_classes
            .type_class(self.bonds[h].g_node, self.applies_to(h), tt)
            .expect("the DCM2_cte_h_constraint (0x4a8f90) reads the class of a null compute type node");
        let [(support_g, support_class), (support2_g, support2_class)] = others;
        CteConstraint::H(HConstraint {
            bond: h,
            compute_class,
            support_g,
            support_class,
            support2_g,
            support2_class,
        })
    }

    /// `DCM2_constrained_to_excited::set_partially_excited_by_line_intersections()` (0x4a54c0). O(b²) in the bond
    /// items.
    ///
    /// For each line class (the kind 1025) of +1104, from the newest, and each bond item of it from the head: a
    /// partner point class (the kind 512) that is not in the states 2 thru 4, with a DISTANCE d node whose two bonds
    /// are active. Then for each bond item of that point class: a partner circle class (the kind 514) in the state 0
    /// that +1104 and +2200 do not have gets slot 43 of the class, the test of its DISTANCE, and the distances of the
    /// two rays of the constrained geometry of the line class to the circle. A circle that a ray does not reach gets
    /// `set_partially_excited` (0xb32880).
    ///
    /// # Panics
    ///
    /// At slot 43 of such a circle class (task K.5).
    fn set_partially_excited_by_line_intersections(&self, x: &Excited) {
        let defined: Vec<Id<TypeClass>> = x.defined.newest_first().collect();
        for line in defined {
            if self.type_classes.classes[line].kind() != GComp::LINE {
                continue;
            }
            for &item in &self.type_classes.classes[line].items {
                let point = self.excited_partner_class(item);
                let class = &self.type_classes.classes[point];
                if class.kind() != GComp::POSITION
                    || matches!(class.state, FcState::Defined | FcState::Fixed | FcState::Frozen)
                {
                    continue;
                }
                let d = self.bonds[self.type_classes.items[item].bond].d_node;
                let [h1, h2] = self.d_nodes[d].bonds;
                if self.bonds[h1].passive || self.bonds[h2].passive || self.d_nodes[d].kind.0 != DISTANCE {
                    continue;
                }
                for &other in &self.type_classes.classes[point].items {
                    let circle = self.excited_partner_class(other);
                    let class = &self.type_classes.classes[circle];
                    if class.kind() == GComp::CIRCLE && class.state == FcState::Free && !x.flagged(Some(circle)) {
                        core_stop(
                            "slot 43 of a circle class in set_partially_excited_by_line_intersections",
                            0x4a_54c0,
                        );
                    }
                }
            }
        }
    }

    /// `DCM2_constrained_to_excited::stack_one_aways(c, F)` (0x4b8800): the classes one bond away from the class `c`
    /// go onto F. O(m·b + i) for m members with b bonds and i bond items.
    ///
    /// C is the class of the kind of `c` (`DCM2_type_class::type_class`, 0xb33f30) and k its kind. A class is
    /// flagged if the flagged nodes +1104 or +2200 have it ([`Excited::flagged`]). Then:
    ///
    /// 1. Unless `direction_only` with k = 1 and a mode other than 4: for a class that is not a scalar class (slot 26,
    ///    `scalar_type_class`), each member from the head and each sub class s of its type with s ≠ k and all bits of
    ///    k pushes the class of s of the member (slot 334) if it is not flagged. The kind 0x40000 then goes to
    ///    `stack_one_aways_from_number` (0x4a4530, [`Self::excited_stack_one_aways_from_number`]) and ends.
    /// 2. Each bond item of C (+104) from the head, with its bond h, its d node d, and the class P of the partner item
    ///    (+80): the value node v is the variable of d (`variable_g`) or its equal distance (slot 274,
    ///    [`Self::excited_equal_dist`]). A flagged P ends the item, after the push of the scalar class S of v if v
    ///    exists and S is not flagged. Else, with `defined_value(d)` and `usable_bond(h, true)`: a d node with a rigid
    ///    star (slot 280) whose `g_comp` has all bits of k pushes P and the class of `g_comp_third` of the third node
    ///    of the star (slot 334). A d node with no rigid star pushes P.
    /// 3. Each member from the head and each bond h of its list (+168, all bonds) from the head with `usable_bond(h,
    ///    false)` (the clone 0x49aa60), `defined_value(d)`, and a star (slot 279): the other two nodes and the other
    ///    two bonds of the star d node give the classes of the two nodes (slot 334 with `applies_to` of the first bond
    ///    of each other star d node), or with `direction_only` their direction classes. If both exist, each one that
    ///    is not flagged goes onto F.
    /// 4. A kind with a bit of 0x11E and no bit 0x80: `stack_one_aways_via_radius` (0x499680,
    ///    [`Self::excited_stack_one_aways_via_radius`]).
    /// 5. `DCM2_type_class::collect_sets(&S, &M, false)` (0xb3c410): the first member of each set (`my_set`) of the
    ///    members, from the head. Then `stack_from_sets(C, M, F)` (0x4b8460, [`Self::excited_stack_from_sets`]).
    ///
    /// # Panics
    ///
    /// For the push of a null scalar class (the original reads +32 of null), and the panics of the helpers.
    fn excited_stack_one_aways(&self, x: &Excited, c: Id<TypeClass>, f: &mut Flagged<TypeClass>) {
        let own = self.type_classes.classes[c].kind();
        let c5 = self
            .sub_class_of(c, own)
            .expect("stack_one_aways (0x4b8800) reads the class of the kind of its class");
        let class = &self.type_classes.classes[c5];
        let (kind, tt) = (class.kind(), class.tt);
        let not_flagged = |t: Id<TypeClass>| !x.flagged(Some(t));
        if x.mode == MODE_4 || !x.direction_only || kind != GComp::DIRECTION {
            if !matches!(class.flavour, ClassFlavour::Scalar(_)) {
                for &g in &class.members {
                    let k = self.geometry(g).kind;
                    for s in (0..n_sub_classes(k)).filter_map(|i| sub_class(k, i)) {
                        if s != kind
                            && s.0 & kind.0 == kind.0
                            && let Some(t) = self.type_classes.type_class(g, s, tt)
                            && not_flagged(t)
                        {
                            f.push(t);
                        }
                    }
                }
            }
            if kind == GComp::SCALAR {
                self.excited_stack_one_aways_from_number(x, c5, f);
                return;
            }
        }
        for &item in &class.items {
            let h = self.type_classes.items[item].bond;
            let d = self.bonds[h].d_node;
            let partner = self.excited_partner_class(item);
            if x.flagged(Some(partner)) {
                let value = self.variable_of_dimension(d).or_else(|| self.excited_equal_dist(d));
                if let Some(v) = value {
                    let scalar = self.type_classes.type_class(v, GComp::SCALAR, tt);
                    if !x.flagged(scalar) {
                        f.push(
                            scalar
                                .expect("stack_one_aways (0x4b8c15) pushes the scalar class of a value node with none"),
                        );
                    }
                }
                continue;
            }
            if !self.excited_defined_value(x, d, tt) || !self.excited_usable_bond(x, h, true) {
                continue;
            }
            match self.excited_rigid_star_of_d(d) {
                Some(star) => {
                    if self.rigid_star_g_comp(star).0 & kind.0 != kind.0 {
                        continue;
                    }
                    f.push(partner);
                    let third = self.star_third_node(star);
                    if let Some(t) = self
                        .type_classes
                        .type_class(third, self.rigid_star_g_comp_third(star), tt)
                    {
                        f.push(t);
                    }
                }
                None => {
                    f.push(partner);
                }
            }
        }
        for &g in &class.members {
            for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
                let d = self.bonds[h].d_node;
                if !self.excited_usable_bond(x, h, false) || !self.excited_defined_value(x, d, tt) {
                    continue;
                }
                let Some(star) = self.star_of_d(d) else {
                    continue;
                };
                let (n1, n2) = self.other_two_nodes(star, d);
                let [b1, b2] = self.star_other_two(star, d);
                let class_of = |n: Id<GNode>, b: Id<DNode>| {
                    let comp = self.applies_to(self.d_nodes[b].bonds[0]);
                    self.type_classes.type_class(n, comp, tt)
                };
                let (mut t1, mut t2) = (class_of(n1, b1), class_of(n2, b2));
                if x.direction_only {
                    t1 = self.type_classes.type_class(n1, GComp::DIRECTION, tt);
                    t2 = self.type_classes.type_class(n2, GComp::DIRECTION, tt);
                }
                if let (Some(t1), Some(t2)) = (t1, t2) {
                    if not_flagged(t1) {
                        f.push(t1);
                    }
                    if not_flagged(t2) {
                        f.push(t2);
                    }
                }
            }
        }
        if kind.0 & 0x11E != 0 && kind.0 & 0x80 == 0 {
            self.excited_stack_one_aways_via_radius(x, c5, f);
        }
        let mut sets = HashSet::new();
        let members: Vec<Id<GNode>> = class
            .members
            .iter()
            .copied()
            .filter(|&g| self.my_set(g).is_some_and(|s| sets.insert(s)))
            .collect();
        self.excited_stack_from_sets(x, c5, &members, f);
    }

    /// `DCM2_constrained_to_excited::stack_one_aways_from_number(c, F)` (0x4a4530) of the scalar class `c`. O(m·t)
    /// for m members and t cf nodes, terms, or hes nodes of a member.
    ///
    /// Each member g of `c` from the head (+80):
    ///
    /// 1. A variable (slot 309, `variable_g`): each cf node of its cf list (+344) from the head, active or passive
    ///    ([`Self::cf_list`]: the cf list of the rho variable of a conic holds the cf nodes of its rho equations).
    ///    The modes 0, 1, and 3 skip a passive cf node (+52), the modes 2, 4, and 5 take each cf node, and each
    ///    other mode takes none. The owner (+56) of the cf node selects the act:
    ///    - A d node (slot 65) with no star (slot 279): the two classes of its ends (slot 334 of the g nodes +256 and
    ///      +264 with `applies_to` of the bond +120 and of the bond +64 of it) go to [`push_other_end`].
    ///    - An r node (slot 67): the class of its geometry (slot 334 with `g_comp`) goes onto F if it is not
    ///      flagged.
    ///    - A linear equation (slot 69, then slot 154): the terms of its stack (+240) from the index 0 (the newest
    ///      term). If each term but one has a flagged scalar class, the class of that one term goes onto F.
    /// 2. Else an equal distance (slot 270): each hes node of the equal size, active or not
    ///    (`DCM2_equal_size_util::get_next_hes_all`, 0x488e20), whose first bond is usable (`usable_bond(h, true)`):
    ///    the two classes of the ends of its d node go to [`push_other_end`]. The d node can have a star here.
    ///
    /// # Panics
    ///
    /// For a term of a linear equation that is not a variable (the original calls slot 334 of null), for the push of
    /// a null class (the original reads +32 of null), for an equal size with identicals, and for the panics of
    /// [`Self::excited_usable_bond`].
    fn excited_stack_one_aways_from_number(&self, x: &Excited, c: Id<TypeClass>, f: &mut Flagged<TypeClass>) {
        let class = &self.type_classes.classes[c];
        let tt = class.tt;
        let ends = |d: Id<DNode>| {
            let [h1, h2] = self.d_nodes[d].bonds;
            let end = |h: Id<Bond>| {
                self.type_classes
                    .type_class(self.bonds[h].g_node, self.applies_to(h), tt)
            };
            (end(h1), end(h2))
        };
        for &g in &class.members {
            if self.is_variable_g(g) {
                for (owner, passive) in self.cf_list(g) {
                    if !cf_node_taken(x.mode, passive) {
                        continue;
                    }
                    match owner {
                        CfOwner::D(d) => {
                            if self.star_of_d(d).is_none() {
                                let (a, b) = ends(d);
                                push_other_end(x, f, a, b);
                            }
                        }
                        CfOwner::R(r) => {
                            let circle = self.r_nodes[r].g_node;
                            let comp = GComp::of_kind(self.geometry(circle).kind);
                            if let Some(t) = self.type_classes.type_class(circle, comp, tt)
                                && !x.flagged(Some(t))
                            {
                                f.push(t);
                            }
                        }
                        CfOwner::E(e) => self.excited_stack_from_equation(x, e, tt, f),
                    }
                }
            } else if self.is_equal_dist(g) {
                let _ = self.equal_size_util_counts(g);
                for &d in &self.equal_size(g).hes {
                    if !self.excited_usable_bond(x, self.d_nodes[d].bonds[0], true) {
                        continue;
                    }
                    let (a, b) = ends(d);
                    push_other_end(x, f, a, b);
                }
            }
        }
    }

    /// The linear equation `e` of a cf node in `stack_one_aways_from_number` (0x4a4530, the decompiled lines 218
    /// thru 258): with n terms in the stack (+240), if n − 1 terms have a flagged scalar class, the class of the other
    /// term ([`Self::excited_free_term`]) goes onto F. A non-linear equation does nothing. O(t) in the terms.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::excited_free_term`], and for the push of a null class (the original reads +32 of
    /// null).
    fn excited_stack_from_equation(&self, x: &Excited, e: Id<ENode>, tt: u8, f: &mut Flagged<TypeClass>) {
        if !self.e_nodes[e].equation.linear_equation() {
            return;
        }
        if let Some((_, class)) = self.excited_free_term(x, e, tt) {
            f.push(class.expect("stack_one_aways_from_number (0x4a4530) pushes the null class of a term"));
        }
    }

    /// The one term of the stack (+240) of `e` whose scalar class (slot 334 with 0x40000 of `variable_g` of the term)
    /// is not flagged, from the index 0 (the newest term): its index and its class. A term with no scalar class counts
    /// as not flagged. The result is `None` if each term is flagged or if two terms are not. The walks of
    /// `stack_one_aways_from_number` (0x4a4530) and `propagate_equations` (0x4a9f20). O(t) in the terms.
    ///
    /// # Panics
    ///
    /// For a term that is not a variable: the original calls slot 334 of the null result of slot 309.
    fn excited_free_term(&self, x: &Excited, e: Id<ENode>, tt: u8) -> Option<(usize, Option<Id<TypeClass>>)> {
        let mut free = None;
        for (i, term) in self.e_nodes[e].terms.iter().enumerate() {
            assert!(
                self.is_variable_g(term.variable),
                "DCM2_constrained_to_excited (0x4a4530, 0x4a9f20) calls slot 334 of the null variable of a term that \
                 is not a variable"
            );
            let class = self.type_classes.type_class(term.variable, GComp::SCALAR, tt);
            if x.flagged(class) {
                continue;
            }
            if free.is_some() {
                return None;
            }
            free = Some((i, class));
        }
        free
    }

    /// `DCM2_constrained_to_excited::propagate_equations(c, A)` (0x4a9f20) of the scalar class `c`. The result is 1
    /// at a contradiction, 3 if a scalar class became defined, else 0. O(m·q·t²) for m members, q cf nodes, and t
    /// terms.
    ///
    /// Each member of `c` from the head (+80) must be a variable (slot 309): the first member that is not ends the
    /// walk. Each cf node of its cf list (+344) from the head, with the mode test of
    /// `stack_one_aways_from_number` ([`cf_node_taken`]), whose owner is an e node E (slot 69) with:
    ///
    /// 1. The integer +48 of E at 0 (not used yet), a linear equation (slot 154), and the rigid flag (+232 bit 0,
    ///    [`Self::e_i_am_rigid`]).
    /// 2. One term T whose scalar class S is not flagged ([`Self::excited_free_term`]).
    /// 3. Three required values of T (`required_value(E, T, i, &v)`, 0x49c110, [`Self::excited_required_value`]).
    ///    A failure ends the act of the cf node.
    ///
    /// Then S gets the excitation of `DCM2_constrained_value(v0, v1, v2, g, scalar_type(g), −1)` (0x3038d0), with g
    /// the variable of T ([`Self::excited_set_scalar_excitation`]). A contradiction of S sets the byte +13976, and the
    /// result is 1. Else E goes onto the stack +8624 with its integer +48 at 1, `class_now_defined(S)`, S goes onto
    /// A, and the result becomes 3.
    ///
    /// # Panics
    ///
    /// For the excitation of a null scalar class (the original calls `set_excitation` of null), for a variable with
    /// a t node (slot 279: the constructor of the value reads the range of the t node), and for the panics of the
    /// helpers.
    fn excited_propagate_equations(&mut self, x: &mut Excited, c: Id<TypeClass>, a: &mut Vec<Id<TypeClass>>) -> i32 {
        let tt = self.type_classes.classes[c].tt;
        let mut result = 0;
        for g in self.type_classes.classes[c].members.clone() {
            if !self.is_variable_g(g) {
                break;
            }
            for (owner, passive) in self.cf_list(g) {
                let CfOwner::E(e) = owner else {
                    continue;
                };
                let node = &self.e_nodes[e];
                if !cf_node_taken(x.mode, passive)
                    || node.number & 1 != 0
                    || !node.equation.linear_equation()
                    || !self.e_i_am_rigid(e)
                {
                    continue;
                }
                let Some((term, class)) = self.excited_free_term(x, e, tt) else {
                    continue;
                };
                let Some(values) = (0..3)
                    .map(|i| self.excited_required_value(e, term, i, tt))
                    .collect::<Option<Vec<f64>>>()
                else {
                    continue;
                };
                let class = class
                    .expect("propagate_equations (0x4a9f20) gives the excitation to the null scalar class of a term");
                let v = self.e_nodes[e].terms[term].variable;
                assert!(
                    self.g_nodes[v].t_node.is_none(),
                    "the range of the t node of a variable in DCM2_constrained_value (0x3038d0) of propagate_equations \
                     (0x4a9f20) comes with task K.5"
                );
                let r = self.globals.resolutions;
                let value = ConstrainedValue::three(
                    [values[0], values[1], values[2]],
                    self.variable_scalar_type(v),
                    -1,
                    r.linear,
                    r.angular,
                );
                self.excited_set_scalar_excitation(class, &value, v);
                let state = self.type_classes.classes[class].state;
                if state == FcState::Contradicted {
                    x.stops[0] = true;
                    return 1;
                }
                self.e_nodes[e].number = 1;
                x.used_equations.push(e);
                x.class_now_defined(class, state);
                a.push(class);
                result = 3;
            }
        }
        result
    }

    /// `DCM2_constrained_to_excited::required_value(E, T, i, &v)` (0x49c110): the value `i` of the variable of the
    /// term `term` of the linear equation `e` that gives the residual 0, with the value `i` of each other term. O(t)
    /// in the terms.
    ///
    /// With c the coefficient of T (`DCM2_cf_node::coefficient_value`, the cached value +16, because the manager
    /// globals byte +146 is 0): the result is `None` if the angular resolution A (manager globals +96) is more than
    /// |c| (`comisd` with `ja` at 0x49c14d, thus a NaN goes on). Else s starts with the value of the equation (slot 20,
    /// `DCM2_linear_equation::value`, 0x45c860: the constant +40 plus the offset +24), then s = s + x_j·c_j for each
    /// other term j from the index 0, with x_j the value `i` of the constrained value of its scalar class
    /// (`DCM2_constrained_value::value(i)`, 0x304230, with no range). The result is −s / c.
    ///
    /// # Panics
    ///
    /// For another term with no scalar class or with no value (the original reads the constrained value of null).
    fn excited_required_value(&self, e: Id<ENode>, term: usize, i: usize, tt: u8) -> Option<f64> {
        let node = &self.e_nodes[e];
        let c = node.terms[term].value;
        if self.globals.resolutions.angular > c.abs() {
            return None;
        }
        let mut s = node.equation.constant + node.equation.offset;
        for (j, t) in node.terms.iter().enumerate() {
            if j == term {
                continue;
            }
            let values = self
                .type_classes
                .type_class(t.variable, GComp::SCALAR, tt)
                .and_then(|k| self.type_classes.classes[k].scalar_value)
                .expect("required_value (0x49c110) reads the constrained value of a term with no value");
            s += values[i] * t.value;
        }
        Some(-s / c)
    }

    /// `DCM2_type_class::set_excitation(value)` (0xb327b0) of the scalar class `class` with the constrained value
    /// `value` of the variable `g`: `DCM2_constrained_freedom::merge` (0x305220), thus
    /// `DCM2_constrained_value::merge` (0x304250, [`ConstrainedValue::merge`]) into the constrained value of the
    /// class. A copy (the old state 0, 1, or 5 and the new state 2 thru 4) takes the values and the g node (+48) of
    /// `value`. A new state 5 (from another state) sets the byte +12 of the types tables of the class. O(1).
    ///
    /// The constrained value of the class has the scalar type of the class (+120) and its tolerance: the angular
    /// resolution for the scalar type 1, else the linear resolution.
    ///
    /// # Panics
    ///
    /// For a class that is not a scalar class.
    fn excited_set_scalar_excitation(&mut self, class: Id<TypeClass>, value: &ConstrainedValue, g: Id<GNode>) {
        let r = self.globals.resolutions;
        let c = &self.type_classes.classes[class];
        let ClassFlavour::Scalar(scalar) = c.flavour else {
            panic!("set_excitation (0xb327b0) of a constrained value on a class that is not a scalar class");
        };
        let old = c.state;
        let mut own = ConstrainedValue {
            state: old,
            values: c.scalar_value.unwrap_or([0.0; 3]),
            ..ConstrainedValue::new(scalar, r.linear, r.angular)
        };
        own.merge(value);
        let copied = matches!(old, FcState::Free | FcState::PartiallyDefined | FcState::Contradicted)
            && matches!(own.state, FcState::Defined | FcState::Fixed | FcState::Frozen);
        let (p, tt) = (c.partition, c.tt);
        let c = &mut self.type_classes.classes[class];
        c.state = own.state;
        if copied {
            c.scalar_value = Some(own.values);
            c.constrained_geometry = Some(g);
        }
        if own.state == FcState::Contradicted && old != FcState::Contradicted {
            self.type_classes.tables.entry((p, tt)).or_default().contradicted = true;
        }
    }

    /// `DCM2_constrained_to_excited::stack_one_aways_via_radius(c, F)` (0x499680): each member of `c` from the head
    /// and each of the first (the active count +16) radius bonds of its list (+176) from the head whose r node has a
    /// variable (`variable_g`) pushes the scalar class of the variable (slot 334 with 0x40000) if it is not flagged.
    /// O(m·r).
    ///
    /// # Panics
    ///
    /// For a tt other than 0 (the bit 0x80 of +228 of the r node, which the port does not keep, task K.5), and for a
    /// variable with no scalar class (the original reads +32 of null).
    fn excited_stack_one_aways_via_radius(&self, x: &Excited, c: Id<TypeClass>, f: &mut Flagged<TypeClass>) {
        let class = &self.type_classes.classes[c];
        let tt = class.tt;
        for &g in &class.members {
            let Some(list) = self.g_nodes[g].radius_bonds else {
                continue;
            };
            let count = usize::try_from(self.g_nodes[g].radius_bond_counts.0[0]).unwrap_or(0);
            for h in nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
                .into_iter()
                .take(count)
            {
                if tt != 0 {
                    core_stop(
                        "the bit 0x80 of +228 of an r node of stack_one_aways_via_radius in the tt 1 or 2",
                        0x49_96f6,
                    );
                }
                let Some(v) = self.r_nodes[self.radius_bonds[h].r_node].variable else {
                    continue;
                };
                let scalar = self.type_classes.type_class(v, GComp::SCALAR, tt);
                if !x.flagged(scalar) {
                    f.push(scalar.expect("stack_one_aways_via_radius (0x499680) pushes a null scalar class"));
                }
            }
        }
    }

    /// `DCM2_constrained_to_excited::stack_from_sets(c, M, F)` (0x4b8460) with the first member of each set of the
    /// members of `c` (`collect_sets`, in the sequence of the pushes). O(s·k·b) for s sets, k local classes, and b
    /// bond items.
    ///
    /// The kind k of `c` selects the components of the local tables: 512 and 1025 read the components 512 and 1025,
    /// and 1 reads the component 1. A spline class (16385) whose fixed member (`fixed_member(false, null,
    /// NOT_GEOMETRY)`) is a spline with no bit 5 of +488 and no constant curvature reads no component. Each other
    /// kind, and a spline class with no such member, does nothing.
    ///
    /// Each set S of M (`my_set`), from the newest push: a rigid set (10) pushes `set_class`, a scalable set (7)
    /// pushes `scalable_set_class`, and each other set is skipped. A scalable set reads its local tables only for the
    /// kind 1. For each component x, each local class L of the table of x of S (`local_types_table`, 0x960ff0), from
    /// the head, that is not `c` and has members: P is the class of the first member of L in the active tt
    /// (`DCM2_type_class::type_class(x)`). A null P, and a P of the flagged nodes +1104 or +2200, are skipped. Then
    /// the kind 512 needs no COINCIDENT of `c` to P (slot 32, `coincident(P, false, null, null)`), the kind 1025 the
    /// same, and the kind 1 no PERPENDICULAR of P to `c` (`DCM2_type_class::perpendicular`, 0xb34900,
    /// [`Self::excited_classes_perpendicular`]). For x = 1025, the local direction class of the first member of L
    /// must also be new in a local flagged set. A push of P that is new counts, and the 21st new push ends the table.
    ///
    /// # Panics
    ///
    /// For a spline class with a fixed spline member (`DCM2_spline_g_node_data::constant_curvature`, 0x99a8f0, task
    /// K.5), and for the panics of [`Self::excited_classes_perpendicular`].
    fn excited_stack_from_sets(
        &self,
        x: &Excited,
        c: Id<TypeClass>,
        members: &[Id<GNode>],
        f: &mut Flagged<TypeClass>,
    ) {
        let class = &self.type_classes.classes[c];
        let (kind, tt) = (class.kind(), class.tt);
        let (comps, scalable): (&[GComp], bool) = match kind {
            GComp::POSITION | GComp::LINE => (&[GComp::POSITION, GComp::LINE], false),
            GComp::DIRECTION => (&[GComp::DIRECTION], true),
            GComp::SPLINE => {
                let spline = self
                    .class_fixed_member(c, None)
                    .filter(|&g| self.geometry(g).kind == GeometryKind::SPLINE && self.g_nodes[g].flags & 0x20 == 0);
                if spline.is_some() {
                    core_stop(
                        "DCM2_spline_g_node_data::constant_curvature of a fixed spline in stack_from_sets",
                        0x4b_8460,
                    );
                }
                return;
            }
            _ => return,
        };
        let mut local_flags: HashSet<Id<TypeClass>> = HashSet::new();
        for &g in members.iter().rev() {
            let set = self.my_set(g).expect("collect_sets keeps the members in a set");
            let (comp, tables) = match self.geometry(set).kind.0 {
                10 => (GComp::RIGID_SET, true),
                7 => (GComp::SCALABLE_SET, scalable),
                _ => continue,
            };
            let t = self
                .type_classes
                .type_class(set, comp, tt)
                .expect("stack_from_sets (0x4b8460) pushes the class of a set that has none");
            f.push(t);
            if !tables {
                continue;
            }
            for &x_comp in comps {
                let mut pushed = 0;
                for l in self.local_types_table(set, x_comp) {
                    if l == c || self.type_classes.classes[l].members.is_empty() {
                        continue;
                    }
                    let Some(p) = self.sub_class_of(l, x_comp) else {
                        continue;
                    };
                    if x.flagged(Some(p)) {
                        continue;
                    }
                    let accept = match kind {
                        GComp::POSITION | GComp::LINE => self.coincident_bond(c, p, false).is_none(),
                        _ => !self.excited_classes_perpendicular(p, c),
                    };
                    if !accept {
                        continue;
                    }
                    if x_comp == GComp::LINE {
                        let first = self.type_classes.classes[l].members[0];
                        let dir = self
                            .local_type_class(first, GComp::DIRECTION)
                            .expect("stack_from_sets (0x4b87cd) pushes the local direction class of a line");
                        if !local_flags.insert(dir) {
                            continue;
                        }
                    }
                    if f.push(p) {
                        pushed += 1;
                        if pushed > 20 {
                            break;
                        }
                    }
                }
            }
        }
    }

    /// `DCM2_type_class::perpendicular(a1)` (0xb34900) of `this`: `true` if an item of `this`, from the head, to the
    /// class `a1` has a PERPENDICULAR (5). An item of a COINCIDENT (6) of a class that is not a position class (512)
    /// reads `offset_constrained`. O(b) in the items.
    ///
    /// # Panics
    ///
    /// At `DCM2_type_class::offset_constrained(item, a1, 5, 0, 0)` (0xb34900 at the COINCIDENT, task K.5).
    fn excited_classes_perpendicular(&self, this: Id<TypeClass>, a1: Id<TypeClass>) -> bool {
        let class = &self.type_classes.classes[this];
        for &t in &class.items {
            if self.other_end_class(t) != Some(a1) {
                continue;
            }
            let d = self.bonds[self.type_classes.items[t].bond].d_node;
            match self.d_nodes[d].kind.0 {
                5 => return true,
                6 if class.kind() != GComp::POSITION => core_stop(
                    "DCM2_type_class::offset_constrained of a COINCIDENT in DCM2_type_class::perpendicular",
                    0xb3_4900,
                ),
                _ => {}
            }
        }
        false
    }

    /// `DCM2_constrained_to_excited::defined_value(d)` (0x4a43e0): `true` if the value of `d` is known. O(1).
    ///
    /// A d node with an equal size (slot 77) gives `true`, unless the size has a scalar class (slot 268,
    /// `equal_scalar`, and `scalar_type_class`: only an equal distance has one), which then must be flagged. The
    /// vector class of an equal derivative (slot 278) is null: the size has no type class data. A d node with a
    /// variable (`variable_g`) gives `true` if the scalar class of the variable is flagged (no class gives `false`).
    /// Each other d node gives `true`.
    pub(super) fn excited_defined_value(&self, x: &Excited, d: Id<DNode>, tt: u8) -> bool {
        if let Some(size) = self.equal_size_of_d(d) {
            return self
                .type_classes
                .type_class(size, GComp::SCALAR, tt)
                .is_none_or(|t| x.flagged(Some(t)));
        }
        match self.variable_of_dimension(d) {
            Some(v) => {
                let scalar = self.type_classes.type_class(v, GComp::SCALAR, tt);
                scalar.is_some() && x.flagged(scalar)
            }
            None => true,
        }
    }

    /// `DCM2_constrained_to_excited::exciting_value(d)` (0x4a41e0): `true` if the value of `d` comes from a class of
    /// the flagged nodes +1104 (the mask +2168 only). O(1).
    ///
    /// A d node with an equal size (slot 77) needs the scalar class of the size (only an equal distance has one; the
    /// vector class of an equal derivative is null). A d node with a variable needs the scalar class of the variable
    /// (slot 334 with 0x40000). Each other d node gives slot 145 (`DCM2_d_node::non_rigid_value`, 0x400ac0, the
    /// base of each class): no equal handler (+288), `a_dimension`, no variable, and no rigidity bit.
    ///
    /// # Panics
    ///
    /// For a variable with no scalar class (the original reads +32 of null).
    pub(super) fn excited_exciting_value(&self, x: &Excited, d: Id<DNode>, tt: u8) -> bool {
        if let Some(size) = self.equal_size_of_d(d) {
            return self
                .type_classes
                .type_class(size, GComp::SCALAR, tt)
                .is_some_and(|t| x.defined.contains(t));
        }
        if let Some(v) = self.variable_of_dimension(d) {
            let scalar = self
                .type_classes
                .type_class(v, GComp::SCALAR, tt)
                .expect("exciting_value (0x4a41e0) reads the scalar class of a variable with none");
            return x.defined.contains(scalar);
        }
        let node = &self.d_nodes[d];
        !self.an_internal_equal_dimension(d) && a_dimension(node.kind) && !node.rigid
    }

    /// `DCM2_constrained_to_excited::usable_bond(h, a2)` (0x49ccf0, and the clone 0x49aa60 with `a2` false): `true` if
    /// the analysis can use the d node d of the bond `h`. O(1).
    ///
    /// A minimum (slot 122, `is_a_minimum`), a CURVE_LENGTH, and without `a2` a d node with an offset tree (bit 2 of
    /// +296) give `false`. Then the mode 3 (and the mode 2 in the tt 0) needs the two bonds active (+52 = 0). The
    /// modes 0, 1, 4, and 5 give `true` for a d node that is not passive (slot 106), and a passive d node gives
    /// `true` only if its equal distance (slot 274) has d as its defining hes node (`DCM2_equal_size::defining`,
    /// [`Self::equal_size_defining`]). Each other mode gives `true`.
    ///
    /// # Panics
    ///
    /// For a tt other than 0: the bit 0x80 of +228 of d, which the port does not keep (task K.5).
    fn excited_usable_bond(&self, x: &Excited, h: Id<Bond>, a2: bool) -> bool {
        let d = self.bonds[h].d_node;
        if x.tt != 0 {
            core_stop(
                "the bit 0x80 of +228 of a d node of usable_bond in the tt 1 or 2",
                0x49_ccf0,
            );
        }
        if self.is_a_minimum(d) {
            return false;
        }
        let node = &self.d_nodes[d];
        if node.kind == ConstraintKind::CURVE_LENGTH || (!a2 && node.flags & D_OFFSET_TREE != 0) {
            return false;
        }
        let [h1, h2] = node.bonds;
        match x.mode {
            2 | 3 => !self.bonds[h1].passive && !self.bonds[h2].passive,
            0 | 1 | 4 | 5 => {
                !self.d_passive(d)
                    || self
                        .excited_equal_dist(d)
                        .is_some_and(|size| self.equal_size_defining(size) == Some(d))
            }
            _ => true,
        }
    }

    /// `DCM2_d_node::equal_dist()` (slot 274, 0x401fb0): the equal size of the hes node of `d` (the handler +288 →
    /// +16) if it is an equal distance (slot 270, `DCM2_equal_dist::equal_dist`), else `None`. O(1).
    pub(super) fn excited_equal_dist(&self, d: Id<DNode>) -> Option<Id<GNode>> {
        match self.d_nodes[d].equal {
            Some(
                EqualLink::Handler { size, .. }
                | EqualLink::Derivative { size, .. }
                | EqualLink::Parameter { size, .. },
            ) if self.is_equal_dist(size) => Some(size),
            _ => None,
        }
    }

    /// `DCM2_d_node::rigid_star_node()` (slot 280) of `d`: the symmetry star (+320) of a SYMMETRIC, and for a star d
    /// node of a rigid star (`DCM2_rigid_star_d_node::rigid_star_node`, 0x9cb060) its star. Each other d node gives
    /// `None` (the base 0x287940). O(1).
    ///
    /// # Panics
    ///
    /// For a PATTERNED (0x7bd820) and an EQUAL_RELATIVE_TRANSFORM (0x94b8e0): the star +320 (task K.5).
    pub(super) fn excited_rigid_star_of_d(&self, d: Id<DNode>) -> Option<Id<GNode>> {
        match self.d_nodes[d].kind {
            ConstraintKind::SYMMETRIC => self.d_nodes[d].star,
            ConstraintKind::PATTERNED => core_stop("DCM2_patterned_d_node::rigid_star_node", 0x7b_d820),
            ConstraintKind::EQUAL_RELATIVE_TRANSFORM => core_stop(
                "DCM2_equal_relative_transform::equal_relative_transform_star",
                0x94_b8e0,
            ),
            _ => self.star_of_d(d).filter(|&s| self.g_nodes[s].rigid_star.is_some()),
        }
    }

    /// `DCM2_constrained_to_excited::propagate_fully_defining(c, A, B, first)` (0x4b4510). The result is 1 at a stop
    /// of the analysis, 3 if a class or an internal freedom became defined, else 0. O(n) in the classes, plus the
    /// analysis.
    ///
    /// With k the kind of `c` and e = `equiv_g_comp` of its table:
    ///
    /// 1. A scalar class (0x40000) gives `propagate_equations` ([`Self::excited_propagate_equations`]), and a set
    ///    class (196608 or 196640) `propagate_from_set` ([`Self::excited_propagate_from_set`]).
    /// 2. The new classes go onto a local stack L: `propagate_to_linear_pattern_classes` for k = 1
    ///    ([`Self::excited_propagate_to_linear_pattern_classes`]), `propagate_from_point_classes` for k = 512
    ///    ([`Self::excited_propagate_from_point_classes`]), then `propagate_to_sub_classes`
    ///    ([`Self::excited_propagate_to_sub_classes`]). `propagate_to_internal_freedoms` pushes onto B
    ///    ([`Self::excited_propagate_to_internal_freedoms`]). If one of the three gives `true`: a stop byte gives 1,
    ///    else each class that L pops goes onto A and gets `propagate_fully_defining(class, A, B, first)` (1 gives 1),
    ///    and the result is 3.
    /// 3. A line class (1025): the rigidity of the lines of its rigid sets ([`Self::excited_propagate_line_rigidity`]).
    /// 4. Without `first`: each bond item of `c` from the head whose bond is usable (`usable_bond(h, true)`), whose d
    ///    node has no bit of e in its integer +48, and is fully defining for e ([`Self::excited_fully_defining`])
    ///    gets the byte +14010 (`c` is not in the flagged nodes +1104) and `propagates_fully_defining_tch` (0x4afe90,
    ///    [`Self::excited_propagates_fully_defining_tch`]): 1 gives 1, and 3 with the class n gives
    ///    `class_now_defined(n)`, n onto A, `propagate_fully_defining(n, A, B, false)` (1 gives 1), and the result 3.
    ///    Then each member from the head and each bond of its list
    ///    (+168) from the head with the same tests (the clone of `usable_bond`) whose d node is the third star d
    ///    node of a rigid star with the third component of `c` gets `propagates_fully_defining_star_d` (0x4ae460).
    ///
    /// # Panics
    ///
    /// At the callees that the port does not have (task K.5).
    fn excited_propagate_fully_defining(
        &mut self,
        x: &mut Excited,
        c: Id<TypeClass>,
        a: &mut Vec<Id<TypeClass>>,
        b: &mut Vec<Id<InternalFreedom>>,
        first: bool,
    ) -> i32 {
        let kind = self.type_classes.classes[c].kind();
        let e = super::equiv_g_comp(kind);
        if kind == GComp::SCALAR {
            return self.excited_propagate_equations(x, c, a);
        }
        if kind.0 & !0x20 == 0x3_0000 {
            return self.excited_propagate_from_set(x, c);
        }
        let mut local: Vec<Id<TypeClass>> = Vec::new();
        let v13 = match kind {
            GComp::DIRECTION => self.excited_propagate_to_linear_pattern_classes(x, c, &mut local),
            GComp::POSITION => self.excited_propagate_from_point_classes(x, c, &mut local),
            _ => false,
        };
        let v14 = self.excited_propagate_to_sub_classes(x, c, &mut local);
        let v15 = self.excited_propagate_to_internal_freedoms(x, c, b);
        let mut result = 0;
        if v13 || v14 || v15 {
            if x.stopped() {
                return 1;
            }
            while let Some(n) = local.pop() {
                a.push(n);
                if self.excited_propagate_fully_defining(x, n, a, b, first) == 1 {
                    return 1;
                }
            }
            result = 3;
        }
        if kind == GComp::LINE {
            self.excited_propagate_line_rigidity(x, c);
        }
        if first {
            return result;
        }
        let tt = self.type_classes.classes[c].tt;
        for item in self.type_classes.classes[c].items.clone() {
            let h = self.type_classes.items[item].bond;
            let d = self.bonds[h].d_node;
            if self.excited_usable_bond(x, h, true)
                && self.excited_used_components(d) & e.0 == 0
                && self.excited_fully_defining(x, d, e, tt)
            {
                x.jiggle_copies = !x.defined.contains(c);
                match self.excited_propagates_fully_defining_tch(x, item) {
                    (1, _) => return 1,
                    (3, Some(n)) => {
                        x.class_now_defined(n, self.type_classes.classes[n].state);
                        a.push(n);
                        if self.excited_propagate_fully_defining(x, n, a, b, false) == 1 {
                            return 1;
                        }
                        result = 3;
                    }
                    _ => {}
                }
            }
        }
        for g in self.type_classes.classes[c].members.clone() {
            for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
                let d = self.bonds[h].d_node;
                if !self.excited_fully_defining(x, d, e, tt)
                    || !self.excited_usable_bond(x, h, false)
                    || self.excited_used_components(d) & e.0 != 0
                {
                    continue;
                }
                let Some(star) = self
                    .excited_rigid_star_of_d(d)
                    .filter(|&s| self.d_nodes[d].star == Some(s))
                else {
                    continue;
                };
                if self.star_d_nodes(star)[2] == d && self.excited_star_has_third_component(star, c) {
                    core_stop(
                        "propagates_fully_defining_star_d of propagate_fully_defining",
                        0x4a_e460,
                    );
                }
            }
        }
        result
    }

    /// `DCM2_constrained_to_excited::propagate_from_set(c, A)` (0x4b0400) of the set class `c` (the kinds 196608 and
    /// 196640). The result is 0, or the result 1 or 3 of `class_defined_from_set`. O(m·k) for m members and k sub
    /// classes.
    ///
    /// S is slot 228 (`set_gnode`) of the first member of `c`: the set g node itself. Each member of S (slot 26, the
    /// member list from the head) and each sub class s of its type (`n_sub_classes` and `sub_class`) with no bit of
    /// 0x11E (no size): with a local class L of the member for s (`local_type_class`) and a class T of the member for
    /// s in the active tt (slot 334) that the flagged nodes +1104 and +2200 do not have, `class_defined_from_set(L,
    /// S)` (0x4b0020) gives 1 (the result), or 3 (T goes onto A, and the result becomes 3).
    ///
    /// Measured with `gdb` in the `feat` model of the seed 1189 (size 12): the 4 calls give 0 with no call of
    /// `class_defined_from_set`.
    ///
    /// # Panics
    ///
    /// At `class_defined_from_set` (the three copies of the constrained geometry of the set class, task K.5).
    fn excited_propagate_from_set(&self, x: &Excited, c: Id<TypeClass>) -> i32 {
        let set = self.type_classes.classes[c].members[0];
        let tt = x.tt;
        for m in self.set_members(set) {
            let kind = self.geometry(m).kind;
            for s in (0..n_sub_classes(kind)).filter_map(|i| sub_class(kind, i)) {
                if s.0 & 0x11E != 0 || self.local_type_class(m, s).is_none() {
                    continue;
                }
                let Some(t) = self.type_classes.type_class(m, s, tt) else {
                    continue;
                };
                if !x.flagged(Some(t)) {
                    core_stop(
                        &format!("class_defined_from_set of the component {} of propagate_from_set", s.0),
                        0x4b_0020,
                    );
                }
            }
        }
        0
    }

    /// `DCM2_constrained_to_excited::equal_dist_class_defined_by_distances(c)` (0x4abf80) of the scalar class `c`.
    /// O(h·i) for h hes nodes and i bond items of a class.
    ///
    /// The first member of `c` (slot 266, `equal_size`) must be an equal size E, else nothing occurs. The walk of
    /// `DCM2_equal_size_util` (0x486770) reads each hes node of E, active or not, from the head of the list +528
    /// (`get_next_hes_all`, 0x488e20). With D the d node of the hes node, A its first bond (+120), and B the other bond
    /// (+64 of A):
    ///
    /// 1. A must be a usable bond (`usable_bond(A, true)`, [`Self::excited_usable_bond`]). C1 and C2 are the classes
    ///    of A and B (`DCM2_h_node::type_class`). H1 and H2 are `can_have_half_space(g1, g2, D)` and `(g2, g1, D)`
    ///    of the two g nodes ([`Self::excited_can_have_half_space`]). H1 needs the half space of g1 (+92 of the
    ///    dimension data of D) and H2 the half space of g2 (+96).
    /// 2. Each bond item of C1 from the head whose partner item has the class C2, with its bond K and the d node X of
    ///    K: K must be usable (`usable_bond(K, true)`), the two bonds of X active (+52 is 0), X of the type 0, not an
    ///    internal equal distance, and with no variable (+128). H1 and H2 need the half spaces of X in the same way.
    ///    Then `scalar_from_defined_dnode(c, E, X, D)` ([`Self::excited_scalar_from_defined_dnode`]).
    ///
    /// Measured with `gdb` on the original in the `feat` models of the seeds 1049, 1142, and 2645 (size 12): 194,
    /// 35, and 72 calls. In 2645, 24 hes nodes give two `can_have_half_space` of 0 each and one item with a usable
    /// bond, and no call reaches `scalar_from_defined_dnode`.
    ///
    /// # Panics
    ///
    /// For an equal size with identicals (the stack of `DCM2_equal_size_util`), for a first bond with no class, and
    /// for the panics of [`Self::excited_usable_bond`] and [`Self::excited_scalar_from_defined_dnode`].
    fn excited_equal_dist_class_defined_by_distances(&mut self, x: &mut Excited, c: Id<TypeClass>) {
        let Some(&size) = self.type_classes.classes[c].members.first() else {
            return;
        };
        if self.g_nodes[size].equal_size.is_none() {
            return;
        }
        let _ = self.equal_size_util_counts(size);
        let tt = x.tt;
        for d in self.equal_size(size).hes.clone() {
            let [a, b] = self.d_nodes[d].bonds;
            if !self.excited_usable_bond(x, a, true) {
                continue;
            }
            let (g1, g2) = (self.bonds[a].g_node, self.bonds[b].g_node);
            let c1 = self
                .bond_type_class(a, tt)
                .expect("equal_dist_class_defined_by_distances (0x4abf80) reads the class of the first bond");
            let c2 = self.bond_type_class(b, tt);
            let h1 = self.excited_can_have_half_space(g1, g2, d);
            let h2 = self.excited_can_have_half_space(g2, g1, d);
            let half = |s: &Self, d: Id<DNode>| {
                let spaces = s.d_nodes[d].data.half_spaces;
                (!h1 || spaces[0] != 0) && (!h2 || spaces[1] != 0)
            };
            if !half(self, d) {
                continue;
            }
            for item in self.type_classes.classes[c1].items.clone() {
                if self.other_end_class(item) != c2 {
                    continue;
                }
                let k = self.type_classes.items[item].bond;
                if !self.excited_usable_bond(x, k, true) {
                    continue;
                }
                let e = self.bonds[k].d_node;
                let [k1, k2] = self.d_nodes[e].bonds;
                if self.bonds[k1].passive
                    || self.bonds[k2].passive
                    || self.d_nodes[e].kind.0 != 0
                    || self.an_internal_equal_distance(e)
                    || self.dimension_has_variable(e)
                    || !half(self, e)
                {
                    continue;
                }
                self.excited_scalar_from_defined_dnode(x, c, size, e, d);
            }
        }
    }

    /// `DCM2_constrained_to_excited::linear_pattern_value_defined(c)` (0x4ab420) of the linear pattern class `c` (the
    /// kind 9). O(m·b) in the members and their active bonds.
    ///
    /// 1. I is the internal freedom of `c` for the pattern value (27, `DCM2_type_class::internal_freedom`). No I, or
    ///    an I in the flagged nodes +3296 or +4392, gives nothing.
    /// 2. `internal_fc_state(c, 27, &v, ..)` ([`Self::excited_internal_fc_state`]): the states 2 and 3 merge the
    ///    constrained value of v into I (`DCM2_internal_freedom::merge`) and give `class_now_defined(I)`, a named
    ///    stop. Then a flagged I gives nothing.
    /// 3. With D the direction class of `c`: each active bond of each member of `c`, from the head, whose d node is a
    ///    PATTERNED d node (the type 42). With A and O the gact and the goth nodes of its star (slot 279), and m the
    ///    multiplier of the d node (slot 293, the cached value, [`Self::signed_pattern_multiplier`]): a line A (the
    ///    type 1) goes to the tests of D (`DCM2_type_class::perpendicular`, `common_set`, and `constrained`), a named
    ///    stop. Each other A has no effect.
    ///
    /// Measured with `gdb` on the original in the `feat` sessions of the seeds 1056 and 2219 (size 12): 11 and 6
    /// calls, each with I, the state 0, and one PATTERNED d node whose A is not a line.
    ///
    /// # Panics
    ///
    /// For the merge of step 2 and the line A of step 3 (task K.5), and for the panics of
    /// [`Self::excited_internal_fc_state`].
    fn excited_linear_pattern_value_defined(&self, x: &Excited, c: Id<TypeClass>) {
        let Some(&first) = self.type_classes.classes[c].members.first() else {
            return;
        };
        let Some(i) = self.internal_freedom_of(first, PATTERN_VALUE, x.tt) else {
            return;
        };
        if x.intf_defined.contains(i) || x.intf_fixed.contains(i) {
            return;
        }
        if matches!(self.excited_internal_fc_state(x, c, PATTERN_VALUE), 2 | 3) {
            core_stop(
                "the merge of the pattern value of linear_pattern_value_defined",
                0x4a_b4aa,
            );
        }
        for &m in &self.type_classes.classes[c].members {
            for h in self.active_bonds(m) {
                let d = self.bonds[h].d_node;
                if self.d_nodes[d].kind != ConstraintKind::PATTERNED {
                    continue;
                }
                let star = self
                    .star_of_d(d)
                    .expect("linear_pattern_value_defined (0x4ab420) reads the star of a PATTERNED d node");
                if self.geometry(self.gact_node(star)).kind == GeometryKind::LINE {
                    core_stop(
                        "the line of a linear pattern in linear_pattern_value_defined",
                        0x4a_b6f0,
                    );
                }
            }
        }
    }

    /// `DCM2_constrained_to_excited::scalar_from_defined_dnode(c, E, X, D)` (0x4abc10) of the scalar class `c`, the
    /// equal size `size` (E), the DISTANCE X, and the hes d node D of E. O(1).
    ///
    /// A class `c` in the flagged nodes +1104 or +2200 gives nothing. With v the value of X (slot 95,
    /// [`Self::solved_value`]):
    ///
    /// 1. A rigid X (+232 bit 0): v becomes |v| for a d node of an offset tree (+296 bit 2), and `c` gets the
    ///    excitation of `DCM2_constrained_value(v, E, scalar_type(E), −1)` (0x303b50, the state 3).
    /// 2. Else, for i = 0, 1, 2: `DCM2_cte_prepare_root(X, null, mode)` ([`Self::cte_prepare_root`]), then
    ///    `DCM2_cte_prepare_value::set_value(X, i)`. A failure ends the function. Else the value `i` is the value of X,
    ///    negated if it is more than 0 and slot 377 of the g node of slot 268 of E is less than 0. Then `c` gets the
    ///    excitation of the three values (0x3038d0).
    /// 3. A contradiction of `c` sets the byte +13976. With e the component of the first bond of X
    ///    (`DCM2_h_node::applies_to`): `mark_bond_used(X, e)`, `mark_bond_used(D, e)`, and `class_now_defined(c)`.
    ///
    /// The object +32 of the analysis is null, thus `set_value` of a d node with a non-rigid value gives 0
    /// ([`Self::non_rigid_value`]). The caller gives only an X with no variable and not an internal equal distance.
    ///
    /// # Panics
    ///
    /// For the value of a rigid X in step 2 (slot 377 of the size, task K.5), and for the panics of the callees.
    fn excited_scalar_from_defined_dnode(
        &mut self,
        x: &mut Excited,
        c: Id<TypeClass>,
        size: Id<GNode>,
        e: Id<DNode>,
        d: Id<DNode>,
    ) {
        if x.flagged(Some(c)) {
            return;
        }
        let r = self.globals.resolutions;
        let scalar = self.variable_scalar_type(size);
        let value = if self.d_nodes[e].rigid {
            let mut v = self.solved_value(e);
            if self.d_nodes[e].flags & D_OFFSET_TREE != 0 {
                v = v.abs();
            }
            ConstrainedValue::fixed(v, scalar, -1, r.linear, r.angular)
        } else {
            let kept = self.cte_prepare_root(x, e);
            if self.non_rigid_value(e) {
                if let Some(roots) = kept {
                    self.restore_roots(&roots);
                }
                return;
            }
            core_stop(
                "the three values of a rigid value of scalar_from_defined_dnode",
                0x4a_bc10,
            );
        };
        self.excited_set_scalar_excitation(c, &value, size);
        if self.type_classes.classes[c].includes_contradiction() {
            x.stops[0] = true;
        }
        let state = self.type_classes.classes[c].state;
        let comp = self.applies_to(self.d_nodes[e].bonds[0]);
        self.excited_mark_bond_used(x, e, comp);
        self.excited_mark_bond_used(x, d, comp);
        x.class_now_defined(c, state);
    }

    /// `DCM2_d_node_util::can_have_half_space(a, b, d)` (0x417620). O(1).
    ///
    /// A d node that is not an EQUAL_DISTANCE (slot 229, `an_equal_distance`) and not an internal equal distance,
    /// with the same offset base (slot 13 of the node data) for `a` and `b`, gives `true`. Else the geometry type of
    /// `a` decides: 1, 2, and 12 give `true`, 0 gives `false`, and 3 thru 6 and 18 thru 21 give `true` if the type of
    /// `b` is 0, 2, or 12 (the mask 0x1005). Each other type gives `false`.
    fn excited_can_have_half_space(&self, a: Id<GNode>, b: Id<GNode>, d: Id<DNode>) -> bool {
        let equal = self.d_nodes[d].kind == ConstraintKind::EQUAL_DISTANCE || self.an_internal_equal_distance(d);
        if !equal && self.offset_base(a) == self.offset_base(b) {
            return true;
        }
        half_space_by_type(self.geometry(a).kind.0, self.geometry(b).kind.0)
    }

    /// The integer +48 of the d node `d` as the mask of the components that `mark_bond_used` (0x4a3200) and
    /// `mark_redundant` (0x4a3670) wrote: the same 32 bits as a `DCM2_g_comp`. O(1).
    pub(super) fn excited_used_components(&self, d: Id<DNode>) -> u32 {
        u32::from_ne_bytes(self.d_nodes[d].number.to_ne_bytes())
    }

    /// `DCM2_constrained_to_excited::fully_defining(d, e)` (0x49bf40): `true` if the d node `d` defines the component
    /// `e` of its classes. O(1).
    ///
    /// 1. The value: a d node with an equal size (slot 77) whose size has a scalar class (slot 268 and
    ///    `scalar_type_class`; the vector class of slot 278 is null in the port) needs that class flagged (+2168 or
    ///    +3264). A d node with a variable (`variable_g`) needs the scalar class of the variable, flagged.
    /// 2. The type (+236): 1 gives `true`. 0 gives `true` for two bonds with `applies_to` 1025, else bit 2 of +296.
    ///    The types 40 thru 42, 64, and 65 give the test of e on `g_comp` of the rigid star (slot 280), or on
    ///    `g_comp_third` for the third star d node (+544). Each other type gives `false`.
    fn excited_fully_defining(&self, x: &Excited, d: Id<DNode>, e: GComp, tt: u8) -> bool {
        let scalar = |g: Id<GNode>| self.type_classes.type_class(g, GComp::SCALAR, tt);
        if let Some(size) = self.equal_size_of_d(d) {
            if let Some(t) = scalar(size)
                && !x.flagged(Some(t))
            {
                return false;
            }
        } else if let Some(v) = self.variable_of_dimension(d) {
            match scalar(v) {
                Some(t) if x.flagged(Some(t)) => {}
                _ => return false,
            }
        }
        let node = &self.d_nodes[d];
        match node.kind.0 {
            1 => true,
            0 => {
                let [h1, h2] = node.bonds;
                if self.applies_to(h1) == GComp::LINE && self.applies_to(h2) == GComp::LINE {
                    true
                } else {
                    node.flags & D_OFFSET_TREE != 0
                }
            }
            40..=42 | 64 | 65 => {
                let star = self
                    .excited_rigid_star_of_d(d)
                    .expect("fully_defining (0x49bf40) reads the rigid star of a star d node");
                let comp = if self.star_d_nodes(star)[2] == d {
                    self.rigid_star_g_comp_third(star)
                } else {
                    self.rigid_star_g_comp(star)
                };
                e.0 & comp.0 == e.0
            }
            _ => false,
        }
    }

    /// `DCM2_constrained_to_excited::propagate_to_linear_pattern_classes(c, L)` (0x4b3f30) of the direction class
    /// `c`: each member of the type 16 (a linear pattern) gives its linear pattern class a new defined value. The
    /// result is `false` with no linear pattern member. O(m) in the members.
    ///
    /// # Panics
    ///
    /// For a linear pattern member (the copies and the constrained geometry of its pattern class, task K.5).
    fn excited_propagate_to_linear_pattern_classes(
        &self,
        x: &Excited,
        c: Id<TypeClass>,
        local: &mut Vec<Id<TypeClass>>,
    ) -> bool {
        let _ = (x, local);
        for &g in &self.type_classes.classes[c].members {
            if self.geometry(g).kind == GeometryKind::LINEAR_PATTERN {
                core_stop(
                    "the linear pattern member of propagate_to_linear_pattern_classes",
                    0x4b_3f30,
                );
            }
        }
        false
    }

    /// `DCM2_constrained_to_excited::propagate_from_point_classes(c, L)` (0x4b34c0) of the position class `c`: each
    /// member whose `g_comp` has a bit of 0x11E (a size: a circle, an ellipse, or a pattern) can give the class of
    /// that component a defined value. The result is `false` if no class gets a value. O(m·r) in the members and
    /// their radius bonds.
    ///
    /// For each member g from the head with such a component k and a class T of g for k (slot 334):
    ///
    /// 1. A T that includes a contradiction sets the byte +13976, and the result is `false`.
    /// 2. A T that a local flagged set has already, or that the flagged nodes +2200 or +1104 have, is skipped.
    /// 3. `get_internal_freedoms(T, d)` (0x49dc00) of the internal freedoms of k: the radius (3) for 514, the pattern
    ///    value (27) for 520, and for 519 the major radius (10) and then the minor radius (11), only with a flagged
    ///    direction class of g. T is not flagged, thus each call is `internal_fc_state(T, d)` (0x49dd90,
    ///    [`Self::excited_internal_fc_state`]) with the result 1 for the states 2 and 3. Each other component, and the
    ///    result 0, go to the next member.
    /// 4. Else the three copies of the geometry of g with the internal freedoms, `set_excitation` of T, and T onto L:
    ///    a named stop.
    ///
    /// Measured with `gdb` on the original in the `feat` models of the seeds 788 (a circle) and 356 (an ellipse with
    /// a direction class that is not flagged), size 12: 170 and 198 calls give 0, and each `get_internal_freedoms`
    /// gives 0.
    ///
    /// # Panics
    ///
    /// At step 4 (task K.5), and for the panics of [`Self::excited_internal_fc_state`].
    fn excited_propagate_from_point_classes(
        &self,
        x: &mut Excited,
        c: Id<TypeClass>,
        local: &mut Vec<Id<TypeClass>>,
    ) -> bool {
        let _ = local;
        let tt = self.type_classes.classes[c].tt;
        let mut seen: Flagged<TypeClass> = Flagged::default();
        for &g in &self.type_classes.classes[c].members {
            let comp = GComp::of_kind(self.geometry(g).kind);
            if comp.0 & 0x11E == 0 {
                continue;
            }
            let Some(t) = self.type_classes.type_class(g, comp, tt) else {
                continue;
            };
            if self.type_classes.classes[t].includes_contradiction() {
                x.stops[0] = true;
                return false;
            }
            if !seen.push(t) || x.flagged(Some(t)) {
                continue;
            }
            let defined = |s: &Self, dim: i32| matches!(s.excited_internal_fc_state(x, t, dim), 2 | 3);
            let internal = match comp.0 {
                519 => {
                    let direction = self.type_classes.type_class(g, GComp::DIRECTION, tt);
                    x.flagged(direction) && defined(self, MAJOR_RADIUS) && defined(self, MINOR_RADIUS)
                }
                520 => defined(self, PATTERN_VALUE),
                514 => defined(self, RADIUS),
                _ => false,
            };
            if internal {
                core_stop(
                    &format!(
                        "the copies with the internal freedoms of the member with the component {} of \
                         propagate_from_point_classes",
                        comp.0
                    ),
                    0x4b_34c0,
                );
            }
        }
        false
    }

    /// `DCM2_constrained_to_excited::propagate_to_sub_classes(c, L)` (0x4ad210): `propagate_to_sub_class(c, s, L)`
    /// ([`Self::excited_propagate_to_sub_class`]) of 512 and then 1 for the kind 519 (both run), of 512 for 514 and
    /// 520, and of 1 for 1025 and 9. Each other kind gives `false`. O(1) plus the sub classes.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::excited_propagate_to_sub_class`].
    fn excited_propagate_to_sub_classes(
        &mut self,
        x: &mut Excited,
        c: Id<TypeClass>,
        local: &mut Vec<Id<TypeClass>>,
    ) -> bool {
        match self.type_classes.classes[c].kind().0 {
            519 => {
                let position = self.excited_propagate_to_sub_class(x, c, GComp::POSITION, local);
                let direction = self.excited_propagate_to_sub_class(x, c, GComp::DIRECTION, local);
                position | direction
            }
            514 | 520 => self.excited_propagate_to_sub_class(x, c, GComp::POSITION, local),
            1025 | 9 => self.excited_propagate_to_sub_class(x, c, GComp::DIRECTION, local),
            _ => false,
        }
    }

    /// `DCM2_constrained_to_excited::propagate_to_sub_class(c, s, L)` (0x4ac7d0): the sub class T of the component `s`
    /// of the constrained geometry of `c` gets the value of `c`. The result is `true` if T is flagged or became
    /// defined, else `false`. O(1).
    ///
    /// 1. A class `c` that includes a contradiction sets the byte +13976 and gives `false`.
    /// 2. With g the g node of the constrained geometry of `c` (+48), T is the class of g for `s` (slot 334). A T of
    ///    the flagged nodes +2200 or +1104 gives `true`. A T that includes a contradiction sets the byte +13976 and
    ///    gives `false`.
    /// 3. A fixed class `c` (the state 3): an exact copy of g (`DCM2_copy_geometry` with the vtable 0xddae38),
    ///    `mating_transform(copy, fixed_geo of c, s, &M)` (0x49c260): the rigid freedoms of `s` of the copy (slot 169
    ///    for a component with a position, then slot 172) and of the first copy of `c` (+72, slots 17 and 19 of the
    ///    view), and the mating transform M of the two ([`super::mating_transform`]). A transform that fails gives
    ///    `false`. Else the copy gets M (`apply_transform(M, false)`), and `set_excitation(T, DCM2_constrained_geometry
    ///    (g, s, copy, 0))` gives T the state 3 with the view of the copy ([`Self::excited_set_fixed_sub_class`]).
    /// 4. Then a T with no contradiction gets `class_now_defined` and goes onto L, with the result `true`. Else the
    ///    byte +13976 and `false`.
    ///
    /// # Panics
    ///
    /// For a defined class `c` (the state 2: the three copies of its constrained geometry, task K.5), for a null T
    /// (the original reads it), and for a view that the port does not have.
    fn excited_propagate_to_sub_class(
        &mut self,
        x: &mut Excited,
        c: Id<TypeClass>,
        s: GComp,
        local: &mut Vec<Id<TypeClass>>,
    ) -> bool {
        if self.type_classes.classes[c].includes_contradiction() {
            x.stops[0] = true;
            return false;
        }
        let g = self.type_classes.classes[c]
            .constrained_geometry
            .expect("propagate_to_sub_class (0x4ac7d0) reads the constrained geometry of the class");
        let tt = self.active_tt(self.partition_of(g));
        let t = self.type_classes.type_class(g, s, tt);
        if x.flagged(t) {
            return true;
        }
        let t = t.unwrap_or_else(|| {
            panic!(
                "propagate_to_sub_class (0x4ac7d0) reads the null class of the component {}",
                s.0
            )
        });
        if self.type_classes.classes[t].includes_contradiction() {
            x.stops[0] = true;
            return false;
        }
        if self.type_classes.classes[c].state != FcState::Fixed {
            core_stop(
                &format!(
                    "the three copies of a class in the state {:?} in propagate_to_sub_class",
                    self.type_classes.classes[c].state
                ),
                0x4a_c7d0,
            );
        }
        let view = self.bond_globals().view;
        let mut copy = self.excited_copy(g);
        let fixed = self
            .class_copy(c)
            .unwrap_or_else(|reason| panic!("the fixed geo of propagate_to_sub_class (0x4ac7d0): {reason}"));
        let (kind, other) = match s {
            GComp::DIRECTION => (
                1,
                super::RigidFreedoms {
                    kind: 1,
                    position: Vec2::new(0.0, 0.0),
                    direction: copy.direction(&view),
                    transform: None,
                },
            ),
            GComp::POSITION => (
                2,
                super::RigidFreedoms {
                    kind: 2,
                    position: copy.value(&view),
                    direction: Vec2::new(0.0, 0.0),
                    transform: None,
                },
            ),
            _ => unreachable!("propagate_to_sub_classes gives the components 1 and 512"),
        };
        let read = |r: Result<Vec2, String>| {
            r.unwrap_or_else(|reason| panic!("the fixed geo of propagate_to_sub_class (0x4ac7d0): {reason}"))
        };
        let this = super::RigidFreedoms {
            kind,
            position: if kind == 2 {
                read(fixed.position())
            } else {
                Vec2::new(0.0, 0.0)
            },
            direction: if kind == 1 {
                read(fixed.direction())
            } else {
                Vec2::new(0.0, 0.0)
            },
            transform: None,
        };
        let r = self.globals.resolutions;
        let Some(m) = super::mating_transform(&this, &other, &r) else {
            return false;
        };
        copy.apply_transform(&m, &view);
        self.excited_set_fixed_sub_class(t, g, s, &copy);
        if self.type_classes.classes[t].includes_contradiction() {
            x.stops[0] = true;
            return false;
        }
        let state = self.type_classes.classes[t].state;
        x.class_now_defined(t, state);
        local.push(t);
        true
    }

    /// `DCM2_type_class::set_excitation(DCM2_constrained_geometry(g, s, copy, 0))` of the class `t` in the state 0:
    /// the state 3, the g node `g`, and the view of `s` of the copy (`DCM2_geo_2d::make_from(s, copy, true)`). A view
    /// that is the same as the view of the geometry of `g` keeps no solved copy, as the excitation of a fixed member.
    /// O(1).
    ///
    /// # Panics
    ///
    /// For a class `t` with a state (the merge of two constrained geometries, task K.5), and for a view that the port
    /// does not have.
    fn excited_set_fixed_sub_class(
        &mut self,
        t: Id<TypeClass>,
        g: Id<GNode>,
        s: GComp,
        copy: &crate::construct::geometry::BondGeometry<'static>,
    ) {
        let state = self.type_classes.classes[t].state;
        if state != FcState::Free {
            core_stop(
                &format!("the merge of the excitation of a class in the state {state:?} in propagate_to_sub_class"),
                0x4a_c7d0,
            );
        }
        let view = self.bond_globals().view;
        let inverted = self.geometry(g).inverted();
        let make = |geometry: &crate::construct::geometry::BondGeometry| {
            GeoView::make_from(s, geometry, &view, inverted)
                .unwrap_or_else(|reason| panic!("the view of propagate_to_sub_class (0x4ac7d0): {reason}"))
        };
        let solved = make(copy);
        let own = make(&self.excited_copy(g));
        let class = &mut self.type_classes.classes[t];
        class.state = FcState::Fixed;
        class.constrained_geometry = Some(g);
        class.solved = (solved != own).then_some(solved);
    }

    /// `DCM2_constrained_to_excited::propagate_to_internal_freedoms(c, B)` (0x4aa450): a class whose kind has a bit
    /// of 0x18A (the sizes) gives its internal freedoms the values of its constrained geometry. Each other kind gives
    /// `false`. O(k) for k internal freedoms.
    ///
    /// With G the first member of `c`: for each index i of the internal freedoms of G (`internal_freedoms`), the
    /// internal freedom I of the class for `internal_freedom_type(i)` (`DCM2_type_class::internal_freedom`: the one of
    /// G). An I that the flagged nodes +3296 and +4392 do not have (and that is actively connected in the mode 3) gets
    /// the constrained value of the three copies (`DCM2_internal_freedom::merge`), and goes onto B. With no such I the
    /// result is `false`.
    ///
    /// Measured with `gdb` in the `feat` model of the seed 4618 (size 12): 490 calls, each with the result 0 and no
    /// merge.
    ///
    /// # Panics
    ///
    /// At the merge and at `actively_connected` of the mode 3 (the three copies of the constrained geometry, task K.5).
    fn excited_propagate_to_internal_freedoms(
        &self,
        x: &Excited,
        c: Id<TypeClass>,
        b: &mut Vec<Id<InternalFreedom>>,
    ) -> bool {
        let _ = b;
        let kind = self.type_classes.classes[c].kind();
        if kind.0 & 0x18A == 0 {
            return false;
        }
        let g = self.type_classes.classes[c].members[0];
        let geometry = self.geometry(g).kind;
        for i in 0..crate::system::resolve::internal_freedoms(geometry) {
            let dim = internal_freedom_type(geometry.0, i);
            let Some(f) = self.internal_freedom_of(g, dim, x.tt) else {
                continue;
            };
            if x.intf_defined.contains(f) || x.intf_fixed.contains(f) {
                continue;
            }
            core_stop(
                &format!(
                    "the merge of the internal freedom {dim} of a class of the kind {} in propagate_to_internal_freedoms",
                    kind.0
                ),
                0x4a_a450,
            );
        }
        false
    }

    /// The part of `propagate_fully_defining` (0x4b4510) of a line class `c`: the lines of its rigid sets.
    /// O(m·k) for m members and k local classes.
    ///
    /// `DCM2_type_class::collect_sets(&S, &M, true)` (0xb3c410) gives the first member of each set of the members
    /// that is not a non-rigid set (slot 111, the types 7 thru 9). For each member g that M pops (from the newest)
    /// with a local line class L1 and a local direction class L0 of two or more members: each member m of L0 from
    /// the head whose local line class is not L1 and is new in a local flagged set, and whose line class (in the
    /// active tt) is not flagged, gets `solve_from_l_l_rigidity(g, m)` (0x4aed30).
    ///
    /// # Panics
    ///
    /// At `solve_from_l_l_rigidity` (task K.5).
    fn excited_propagate_line_rigidity(&self, x: &Excited, c: Id<TypeClass>) {
        let mut sets = HashSet::new();
        let members: Vec<Id<GNode>> = self.type_classes.classes[c]
            .members
            .iter()
            .copied()
            .filter(|&g| {
                self.my_set(g)
                    .is_some_and(|s| !matches!(self.geometry(s).kind.0, 7..=9) && sets.insert(s))
            })
            .collect();
        let mut flagged: HashSet<Id<TypeClass>> = HashSet::new();
        for &g in members.iter().rev() {
            let (Some(l1), Some(l0)) = (
                self.local_type_class(g, GComp::LINE),
                self.local_type_class(g, GComp::DIRECTION),
            ) else {
                continue;
            };
            if self.type_classes.classes[l0].members.len() <= 1 {
                continue;
            }
            for &m in &self.type_classes.classes[l0].members {
                let Some(l) = self.local_type_class(m, GComp::LINE) else {
                    continue;
                };
                if l == l1 || !flagged.insert(l) {
                    continue;
                }
                let tt = self.active_tt(self.partition_of(m));
                if x.flagged(self.type_classes.type_class(m, GComp::LINE, tt)) {
                    continue;
                }
                core_stop("solve_from_l_l_rigidity of propagate_fully_defining", 0x4a_ed30);
            }
        }
    }

    /// `DCM2_constrained_to_excited::propagate_from_internal_freedom(f, F)` (0x4b8e70).
    ///
    /// # Panics
    ///
    /// Always (task K.5).
    fn excited_propagate_from_internal_freedom(&self, x: &Excited, i: Id<InternalFreedom>, f: &mut Flagged<TypeClass>) {
        let _ = (x, f);
        let number = self.type_classes.freedoms[i].number;
        core_stop(
            &format!("propagate_from_internal_freedom of the internal freedom {number}"),
            0x4b_8e70,
        )
    }

    /// `DCM2_constrained_to_excited::class_defined(c, first)` (0x4b7e30): `true` if the analysis defines the class
    /// `c`. O(m·b) in the members and the bonds, plus the solve.
    ///
    /// A flagged class (+2168 or +3264) gives `false`. Then the kind k of `c` selects the path:
    ///
    /// - 196608 (a rigid set class): `set_class_defined` (0x4b06c0, [`Self::excited_set_class_defined`]) gives the
    ///   result, and 196640 (a scalable set class): `scalable_set_class_defined` (0x4b0f30).
    /// - 0x40000 (a scalar class): `false` with `first`, else `variable_class_defined` (0x4ac210) or
    ///   `equal_dist_class_defined` (0x4aab00) of its first member.
    /// - 1, 9, 512, 514, 519, 520, 1025, and 0x8000 go on. The range 512 thru 520 is a bit test of 0x185 with the
    ///   count k − 512 (`shr` uses the count mod 64).
    /// - 647, 4481, 8321, and 16513 go on only if the class of the offset base (slot 13 of the node data,
    ///   [`Self::offset_base`]) of the first member, for the `g_comp` of that base, is flagged.
    /// - Each other kind (for example 16385, a spline class) gives `false`.
    ///
    /// Then the stack S1 gets `stack_rigidities_to_defined(c, S1, true)` and `(c, S1, false)`
    /// ([`Self::excited_stack_rigidities_to_defined`]). Without `first`, S1 also gets
    /// `stack_constraints_to_excited(c, S1, true, false)` ([`Self::excited_stack_constraints_to_excited`]), and a
    /// stack S2 gets `stack_constraints_to_fixed(c, S2, true, false)`. `solve_from(c, S1, S2, S3)`
    /// ([`Self::excited_solve_from`]) gives the result. A defined class then marks the bonds of S3 used
    /// (`mark_bond_used`, 0x4a3200) and gets `class_now_defined`. A line class that is not defined, with a flagged
    /// direction class, goes to `line_class_defined_from_circle` (0x4b2690) without `first`.
    ///
    /// Measured with `gdb` on the original in the `feat` models of the seeds 1699 and 2748 (size 12): each
    /// `class_defined(true)` of a point class or a line class calls `solve_from` with two empty stacks, which gives 0
    /// (no bit of 0x11E). The spline classes (16385) do not reach `solve_from`. No call gives a defined class: the
    /// calls of `solve_from_sub_set` end at `could_well_define` (0) or at `compute` (0, after `prepare_for_compute`
    /// gives 0).
    ///
    /// # Panics
    ///
    /// At the callees that the port does not have (task K.5), and for the panics of the stack functions.
    fn excited_class_defined(&mut self, x: &mut Excited, c: Id<TypeClass>, first: bool) -> bool {
        if x.flagged(Some(c)) {
            return false;
        }
        let kind = self.type_classes.classes[c].kind();
        match kind.0 {
            196_608 => return self.excited_set_class_defined(x, c),
            196_640 => core_stop("scalable_set_class_defined of class_defined", 0x4b_0f30),
            0x4_0000 if first => return false,
            0x4_0000 => core_stop(
                "variable_class_defined and equal_dist_class_defined of class_defined",
                0x4a_c210,
            ),
            1 | 9 | 512 | 514 | 519 | 520 | 1025 | 0x8000 => {}
            647 | 4481 | 8321 | 16513 => {
                let first_member = self.type_classes.classes[c].members[0];
                let base = self.offset_base(first_member);
                let tt = self.type_classes.classes[c].tt;
                let class = self
                    .type_classes
                    .type_class(base, GComp::of_kind(self.geometry(base).kind), tt);
                if !x.flagged(class) {
                    return false;
                }
            }
            _ => return false,
        }
        let mut s1 = self.excited_stack_rigidities_to_defined(x, c, true);
        s1.extend(self.excited_stack_rigidities_to_defined(x, c, false));
        let mut s2 = Vec::new();
        if !first {
            s1.extend(self.excited_stack_constraints_to_excited(x, c, true, false));
            s2 = self.excited_stack_constraints_to_fixed(x, c, true, false);
        }
        if let Some(s3) = self.excited_solve_from(x, c, &s1, &s2) {
            self.excited_class_now_defined_from(x, c, &s3);
            return true;
        }
        if kind == GComp::LINE && !first && x.flagged(self.sub_class_of(c, GComp::DIRECTION)) {
            return self.excited_line_class_defined_from_circle(x, c);
        }
        false
    }

    /// `DCM2_constrained_to_excited::line_class_defined_from_circle(c, b)` (0x4b2690, the part after the tests of the
    /// wrapper 0x4b2970) of the line class `c`. The result is `true` if the class is defined. O(i·m·j) in the bond
    /// items of `c`, the members of the partner classes, and their items.
    ///
    /// Each bond item t of `c` from the head, with h its bond and d the d node of h: the tests of the clone of
    /// `usable_bond(h, false)` (0x49aa60, [`Self::excited_usable_bond`]) must pass, and the integer +48 of d must
    /// have no bit of `applies_to(h)`. Then a COINCIDENT gives `distanced_to_line_via_coi_po_tan_cir(c, P)` with P the
    /// class of the partner item, if P is null or not flagged (+2168 or +3264)
    /// ([`Self::excited_distanced_via_coincident`]). A TANGENT whose partner class has the kind 514 and is not flagged
    /// gives `distanced_to_line_via_tangent_circle(t)` ([`Self::excited_distanced_via_tangent`]). A distance found
    /// gives `line_distance_to_line(type node of t, H, distance, h)` (0x4b22a0, a named stop). Else the result is 0.
    ///
    /// # Panics
    ///
    /// At `line_distance_to_line` (the rigid constraint of the type 0, task K.5), and for the panics of the callees.
    fn excited_line_class_defined_from_circle(&mut self, x: &mut Excited, c: Id<TypeClass>) -> bool {
        for t in self.type_classes.classes[c].items.clone() {
            let h = self.type_classes.items[t].bond;
            let d = self.bonds[h].d_node;
            if !self.excited_usable_bond(x, h, false) {
                continue;
            }
            if self.d_nodes[d].number & i32::from_ne_bytes(self.applies_to(h).0.to_ne_bytes()) != 0 {
                continue;
            }
            let partner = self.excited_partner_class(t);
            let found = match self.d_nodes[d].kind {
                ConstraintKind::COINCIDENT if !x.flagged(Some(partner)) => {
                    self.excited_distanced_via_coincident(x, c, partner)
                }
                ConstraintKind::TANGENT
                    if self.type_classes.classes[partner].kind() == GComp::CIRCLE && !x.flagged(Some(partner)) =>
                {
                    self.excited_distanced_via_tangent(x, t)
                }
                _ => None,
            };
            if found.is_some() {
                core_stop("line_distance_to_line of line_class_defined_from_circle", 0x4b_22a0);
            }
        }
        false
    }

    /// `distanced_to_line_via_coi_po_tan_cir(c, P, &v, &H)` (0x49d720) of the line class `c` and the point class `P`:
    /// the radius v and the TANGENT bond H of a circle of P that touches a line parallel to `c`, or `None`. O(m·i) in
    /// the members of P and the items of their circle classes.
    ///
    /// With D the direction class of `c`: each member of P from the head that is a circle (the types 2 and 12) with a
    /// circle class C (`DCM2_g_node::circle_class`) that is not flagged and whose `internal_fc_state(C, 3, &v)`
    /// (the constprop 0x49d5c0, [`Self::excited_internal_fc_values`]) is 3: v is the radius, and each bond item of C
    /// from the head whose d node is a TANGENT with a usable bond (`usable_bond(h, false)`) and a partner class L of
    /// the kind 1025 that is not `c` and has the direction class D gives H, the bond of the item.
    fn excited_distanced_via_coincident(
        &self,
        x: &Excited,
        c: Id<TypeClass>,
        p: Id<TypeClass>,
    ) -> Option<(f64, Id<Bond>)> {
        let direction = self.sub_class_of(c, GComp::DIRECTION);
        for &m in &self.type_classes.classes[p].members {
            if !matches!(self.geometry(m).kind.0, 2 | 12) {
                continue;
            }
            let Some(circle) = self.type_classes.type_class(m, GComp::CIRCLE, x.tt) else {
                continue;
            };
            if x.flagged(Some(circle)) {
                continue;
            }
            let (state, values) = self.excited_internal_fc_values(x, circle, RADIUS);
            if state != 3 {
                continue;
            }
            if let Some(h) = self.excited_tangent_to_parallel_line(x, circle, c, direction, false) {
                return Some((values[0], h));
            }
        }
        None
    }

    /// The walk of the bond items of the circle class `circle` in the two `distanced_to_line_via_*` functions: the
    /// bond of the first item from the head whose d node is a TANGENT with a usable bond (`usable_bond(h, false)`),
    /// whose partner class L has the kind 1025, is not `c`, and has the direction class `direction`. With `unused`,
    /// the integer +48 of the d node must also have no bit of `applies_to(h)`. O(i) in the items.
    fn excited_tangent_to_parallel_line(
        &self,
        x: &Excited,
        circle: Id<TypeClass>,
        c: Id<TypeClass>,
        direction: Option<Id<TypeClass>>,
        unused: bool,
    ) -> Option<Id<Bond>> {
        self.type_classes.classes[circle].items.iter().find_map(|&item| {
            let h = self.type_classes.items[item].bond;
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].kind != ConstraintKind::TANGENT || !self.excited_usable_bond(x, h, false) {
                return None;
            }
            if unused && self.d_nodes[d].number & i32::from_ne_bytes(self.applies_to(h).0.to_ne_bytes()) != 0 {
                return None;
            }
            let l = self.excited_partner_class(item);
            (self.type_classes.classes[l].kind() == GComp::LINE
                && l != c
                && self.sub_class_of(l, GComp::DIRECTION) == direction)
                .then_some(h)
        })
    }

    /// `distanced_to_line_via_tangent_circle(t, &v, &H)` (0x49d8b0) of the bond item `t` of a line class to a circle
    /// class C: the distance v and the TANGENT bond H of a line parallel to the line of `t`, or `None`. O(i) in the
    /// items of C, plus the walk of the concentric circles.
    ///
    /// `internal_fc_state(C, 3, &r)` must be 3. Then a TANGENT item of C ([`Self::excited_tangent_to_parallel_line`]
    /// with the test of the integer +48) gives v = r + r and its bond. Else the walk of the circles of the centre class
    /// of C (`DCM2_h_node::normal_direction` of the two bonds, a named stop).
    ///
    /// # Panics
    ///
    /// At the walk of the concentric circles (task K.5).
    fn excited_distanced_via_tangent(&self, x: &Excited, t: Id<TcItem>) -> Option<(f64, Id<Bond>)> {
        let line = self.type_classes.items[t].class;
        let circle = self.excited_partner_class(t);
        let (state, values) = self.excited_internal_fc_values(x, circle, RADIUS);
        if state != 3 {
            return None;
        }
        let r = values[0];
        let direction = self.sub_class_of(line, GComp::DIRECTION);
        if let Some(h) = self.excited_tangent_to_parallel_line(x, circle, line, direction, true) {
            return Some((r + r, h));
        }
        core_stop(
            "the concentric circles of distanced_to_line_via_tangent_circle (DCM2_h_node::normal_direction)",
            0x49_d8b0,
        )
    }

    /// The tail of `class_defined` (0x4b7e30, decompiled lines 186 thru 243) for the class `c` that `solve_from`
    /// defines with the subset `s3`. O(n) in the constraints.
    ///
    /// X is `true` if `c` is not a direction class, its direction class D exists and is not flagged (+2168 or
    /// +3264), and the byte +14009 is clear. Each constraint of S3 from its data (the newest first): with one
    /// constraint and X, a d node (slot 30) of a rigid star (slot 280) whose third node is not of the type 16 gets
    /// `DCM2_rigid_star_node::active_angle` (a named stop). Then a d node with the byte +14009 clear gets
    /// `mark_bond_used(d, e)` ([`Self::excited_mark_bond_used`]) with e the kind of the compute class (slot 34). A d
    /// node of a rigid star marks the star d node +528 with `g_comp` of the star (a named stop). Then
    /// `class_now_defined(c)`.
    ///
    /// # Panics
    ///
    /// For the rigid stars (task K.5), and for the panics of [`Self::excited_rigid_star_of_d`].
    fn excited_class_now_defined_from(&mut self, x: &mut Excited, c: Id<TypeClass>, s3: &[CteConstraint]) {
        let direction = self.sub_class_of(c, GComp::DIRECTION);
        let star_test = self.type_classes.classes[c].kind() != GComp::DIRECTION
            && direction.is_some_and(|d| !x.flagged(Some(d)))
            && !x.solving_stack;
        for &k in s3.iter().rev() {
            let Some(d) = self.cte_dnode(k) else {
                continue;
            };
            let active_angle = s3.len() == 1 && star_test;
            if (active_angle || !x.solving_stack) && self.excited_rigid_star_of_d(d).is_some() {
                core_stop(
                    if active_angle {
                        "DCM2_rigid_star_node::active_angle of class_defined"
                    } else {
                        "the rigid star d node of mark_bond_used in class_defined"
                    },
                    0x4b_7e30,
                );
            }
            if !x.solving_stack {
                let comp = self.type_classes.classes[self.cte_compute_class(k)].kind();
                self.excited_mark_bond_used(x, d, comp);
            }
        }
        let state = self.type_classes.classes[c].state;
        x.class_now_defined(c, state);
    }

    /// `DCM2_constrained_to_excited::stack_rigidities_to_defined(c, S, defined)` (0x4b5b50): the constraints of the
    /// rigid sets of the members of `c` to the classes of +1104 (`defined`) or +2200 (not `defined`). O(s·k) for s
    /// sets and k local classes.
    ///
    /// `DCM2_type_class::collect_sets(&S, &M, true)` gives the first member of each set of the members that is not a
    /// non-rigid set. `stack_from_sets(c, M, A, B, defined, F)` (0x4a4b90, [`Self::excited_rigid_pairs`]) fills the
    /// pairs of type nodes A and B. Each pair (from the newest) whose class of B is flagged makes a
    /// `DCM2_cte_rigid_constraint`: `make_angle_from_rigid` (0x4a97c0) for the kind 1, else
    /// `make_distance_from_rigid` (0x4a5090).
    ///
    /// # Panics
    ///
    /// At a pair: the rigid constraints are not in the port (task K.5).
    pub(super) fn excited_stack_rigidities_to_defined(
        &self,
        x: &Excited,
        c: Id<TypeClass>,
        defined: bool,
    ) -> Vec<CteConstraint> {
        let mut sets = HashSet::new();
        let members: Vec<Id<GNode>> = self.type_classes.classes[c]
            .members
            .iter()
            .copied()
            .filter(|&g| {
                self.my_set(g)
                    .is_some_and(|s| !matches!(self.geometry(s).kind.0, 7..=9) && sets.insert(s))
            })
            .collect();
        if let Some(&(_, _, comp)) = self.excited_rigid_pairs(x, c, &members, defined).last() {
            let kind = self.type_classes.classes[c].kind();
            if kind == GComp::DIRECTION {
                core_stop("make_angle_from_rigid of stack_rigidities_to_defined", 0x4a_97c0);
            }
            core_stop(
                &format!(
                    "make_distance_from_rigid of the component {} of stack_rigidities_to_defined",
                    comp.0
                ),
                0x4a_5090,
            );
        }
        Vec::new()
    }

    /// `DCM2_constrained_to_excited::stack_from_sets(c, M, A, B, defined, F)` (0x4a4b90): the pairs (g, m, x) of a
    /// member g of `c` (from M) and the first member m of a local class of a rigid set of g, with the component x,
    /// in the sequence of the pushes. O(s·k) for s sets and k local classes.
    ///
    /// The kinds 512 and 1025 read the components 1025 and then 512 (the qword 0x20000000401), and the kind 1 reads
    /// the component 1. Each other kind gives no pair. Each member g that M pops (from the newest) with a set that is
    /// not a non-rigid set (slot 111), and each component x: each local class L of the table of x of the set
    /// (`local_types_table`), from the head, with members: P is `DCM2_type_class::type_class(x)` of L
    /// ([`Self::sub_class_of`]). A null P and `c` itself are skipped. P must be in +1104 with `defined`, else in
    /// +2200. For x = 1025, the local direction class of the first member of L must be new in the flagged set F.
    /// Then a P that is new in F gives the pair, and the fourth pair ends the function. F is one set for each call.
    fn excited_rigid_pairs(
        &self,
        x: &Excited,
        c: Id<TypeClass>,
        members: &[Id<GNode>],
        defined: bool,
    ) -> Vec<(Id<GNode>, Id<GNode>, GComp)> {
        let kind = self.type_classes.classes[c].kind();
        let comps: &[GComp] = match kind {
            GComp::POSITION | GComp::LINE => &[GComp::LINE, GComp::POSITION],
            GComp::DIRECTION => &[GComp::DIRECTION],
            _ => return Vec::new(),
        };
        let mut flags: HashSet<Id<TypeClass>> = HashSet::new();
        let mut pairs = Vec::new();
        for &g in members.iter().rev() {
            let Some(set) = self.my_set(g).filter(|&s| !matches!(self.geometry(s).kind.0, 7..=9)) else {
                continue;
            };
            for &comp in comps {
                for l in self.local_types_table(set, comp) {
                    let Some(&m) = self.type_classes.classes[l].members.first() else {
                        continue;
                    };
                    let Some(p) = self.sub_class_of(l, comp).filter(|&p| p != c) else {
                        continue;
                    };
                    let flagged = if defined {
                        x.defined.contains(p)
                    } else {
                        x.fixed.contains(p)
                    };
                    if !flagged {
                        continue;
                    }
                    if comp == GComp::LINE {
                        let dir = self
                            .local_type_class(m, GComp::DIRECTION)
                            .expect("stack_from_sets (0x4a4b90) pushes the local direction class of a line");
                        if !flags.insert(dir) {
                            continue;
                        }
                    }
                    if flags.insert(p) {
                        pairs.push((g, m, comp));
                        if pairs.len() == 4 {
                            return pairs;
                        }
                    }
                }
            }
        }
        pairs
    }

    /// `DCM2_constrained_to_excited::propagate_all_fully_defining(c, F)` (0x4b9190).
    ///
    /// # Panics
    ///
    /// Always (task K.5).
    fn excited_propagate_all_fully_defining(&self, x: &Excited, c: Id<TypeClass>, f: &mut Flagged<TypeClass>) {
        let _ = (x, f);
        let kind = self.type_classes.classes[c].kind().0;
        core_stop(
            &format!("propagate_all_fully_defining of a class of the kind {kind}"),
            0x4b_9190,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::super::Flagged;
    use crate::model::arena::Arena;
    use crate::model::list::nodes_of;
    use crate::system::type_classes::FcState;

    /// A push of a flagged node does nothing, a pop takes the newest node and removes its flag, and the read from the
    /// index 0 of the data gives the newest node first (the push of `DCM2_flagged_nodes_base`, 0x500660, writes at
    /// `data − 8`).
    #[test]
    fn the_flagged_classes_keep_each_class_one_time_and_read_from_the_top() {
        let mut arena: Arena<u8> = Arena::new();
        let ids: Vec<_> = (0..3).map(|i| arena.insert(i)).collect();
        let mut f: Flagged<u8> = Flagged::default();
        assert!(f.push(ids[0]));
        assert!(f.push(ids[1]));
        assert!(!f.push(ids[0]));
        assert!(f.push(ids[2]));
        assert_eq!(f.newest_first().collect::<Vec<_>>(), [ids[2], ids[1], ids[0]]);
        assert_eq!(f.pop(), Some(ids[2]));
        assert!(!f.contains(ids[2]));
        assert!(f.push(ids[2]), "a popped class loses its flag");
        while f.pop().is_some() {}
        assert!(f.is_empty());
    }

    /// The model of `p4_relative_transform` with its classes: the five fixed points have point classes in the state
    /// 3. The pass of all classes puts them onto the stack of the classes, and the inner `process_defined_classes`
    /// calls `stack_one_aways` of the newest one first (no member is in a set), then `propagate_fully_defining`.
    /// A point class with only point members gives 0 in the first pass, thus the walk goes on to `class_defined(true)`
    /// of the relative transform class that `stack_one_aways` pushed. That class has no member in a set and no size
    /// (no bit of 0x11E), thus `solve_from` with two empty stacks gives `false`, as each `class_defined(true)` of the
    /// `feat` models 1699 and 2748 in the original. The second pass of `propagate_fully_defining` then reaches a fully
    /// defining bond item of a rigid star d node, and `solve_from_fully_defining` (0x4af340) stops at its star paths.
    #[test]
    #[should_panic(expected = "the star paths of solve_from_fully_defining")]
    fn a_fixed_point_class_goes_to_stack_one_aways() {
        let (mut s, _, _, _) = crate::system::type_classes::make::tests::with_classes();
        let main = s.main;
        s.process_defined_classes(main, 0, None);
    }

    /// `stack_one_aways` of a fixed point class of `p4_relative_transform` with no flagged class: the bond item of a
    /// rigid star d node pushes its partner class and the class of the third node of the star.
    #[test]
    fn stack_one_aways_pushes_the_partner_classes() {
        use super::super::Excited;
        use crate::system::type_classes::GComp;
        let (s, _, _, _) = crate::system::type_classes::make::tests::with_classes();
        let c = s
            .type_classes
            .classes
            .iter()
            .find(|(_, k)| k.state == FcState::Fixed && !k.items.is_empty())
            .map(|(c, _)| c)
            .expect("a fixed class with bond items");
        let partners: Vec<_> = s.type_classes.classes[c]
            .items
            .iter()
            .map(|&i| s.excited_partner_class(i))
            .collect();
        let x = Excited::new(0, 0);
        let mut f = Flagged::default();
        s.excited_stack_one_aways(&x, c, &mut f);
        let pushed: Vec<_> = f.newest_first().collect();
        // The one item is a star d node (the type 64) of the relative transform star: its partner class goes first,
        // then the relative transform class (0x8000) of the third node of the star (`g_comp_third`).
        assert_eq!(pushed.len(), 2);
        assert!(partners.contains(&pushed[1]));
        assert_eq!(s.type_classes.classes[pushed[0]].kind(), GComp::RELATIVE_TRANSFORM);
    }

    /// The two ends of a d node in `stack_one_aways_from_number` (0x4a4530, the decompiled lines 105 thru 157 and 274
    /// thru 340): only one flagged end pushes the other end. Two flagged ends, two unflagged ends, and an unflagged
    /// end with a null partner push nothing.
    #[test]
    fn stack_one_aways_from_number_pushes_the_end_that_is_not_flagged() {
        use super::super::Excited;
        use super::push_other_end;
        let (s, _, _, _) = crate::system::type_classes::make::tests::with_classes();
        let ids: Vec<_> = s.type_classes.classes.iter().map(|(c, _)| c).collect();
        let (a, b, c) = (ids[0], ids[1], ids[2]);
        let mut x = Excited::new(0, 0);
        x.fixed.push(a);
        x.defined.push(c);
        let pushed = |p: Option<_>, q: Option<_>| {
            let mut f = Flagged::default();
            push_other_end(&x, &mut f, p, q);
            f.newest_first().collect::<Vec<_>>()
        };
        assert_eq!(pushed(Some(a), Some(b)), [b]);
        assert_eq!(pushed(Some(b), Some(c)), [b]);
        assert!(pushed(Some(a), Some(c)).is_empty());
        assert!(pushed(Some(b), Some(b)).is_empty());
        assert!(pushed(Some(b), None).is_empty() && pushed(None, Some(b)).is_empty());
    }

    /// A flagged end and a null partner: the original pushes null and reads +32 of null.
    #[test]
    #[should_panic(expected = "pushes the null class of an end of a d node")]
    fn stack_one_aways_from_number_stops_at_a_null_push() {
        use super::super::Excited;
        use super::push_other_end;
        let (s, _, _, _) = crate::system::type_classes::make::tests::with_classes();
        let a = s.type_classes.classes.iter().map(|(c, _)| c).next().expect("a class");
        let mut x = Excited::new(0, 0);
        x.fixed.push(a);
        push_other_end(&x, &mut Flagged::default(), Some(a), None);
    }

    /// `current_state` of the radius freedom of a free circle: no r node gives 0, a rigid RADIUS gives 3, and a second
    /// rigid RADIUS of the same value gives 5, because the first one does not write the value v (−999.0).
    #[test]
    fn current_state_reads_the_rigid_radii_of_the_members() {
        use crate::model::kinds::GeometryKind;
        use crate::system::type_classes::internal_freedom::RADIUS;
        let (mut s, g, ..) = crate::system::pre_resolve_general::prg::tests::scenario();
        let main = s.main;
        s.initialise_nodes(main, false);
        s.pre_resolve(main);
        s.geometry_mut(g[6]).kind = GeometryKind::CIRCLE;
        let (a1, a2) = (s.temporary_d_list(main), s.temporary_d_list(main));
        s.initialise_type_classes(main, 0, a1, a2);
        let f = s
            .internal_freedom_of(g[6], RADIUS, 0)
            .expect("the radius freedom of the circle");
        assert_eq!(s.internal_freedom_current_state(f), FcState::Free);
        let list = s.system_radius_list(main);
        s.new_rigid_radius(list, g[6], 2.0);
        assert_eq!(s.internal_freedom_current_state(f), FcState::Fixed);
        s.new_rigid_radius(list, g[6], 2.0);
        assert_eq!(s.internal_freedom_current_state(f), FcState::Contradicted);
    }

    /// The type rule of `can_have_half_space` (0x417620): a line, a circle, or a fixed radius circle can have a half
    /// space, a point cannot, and an ellipse, a parametric curve, a spline, a conic, or an offset curve can only
    /// against a point or a circle.
    #[test]
    fn the_half_space_types_agree_with_the_switch() {
        use super::half_space_by_type;
        assert!(half_space_by_type(1, 5) && half_space_by_type(2, 3) && half_space_by_type(12, 0));
        assert!(!half_space_by_type(0, 1) && !half_space_by_type(5, 1) && half_space_by_type(5, 0));
        assert!(half_space_by_type(3, 0) && half_space_by_type(6, 2) && half_space_by_type(19, 12));
        assert!(!half_space_by_type(3, 1) && !half_space_by_type(18, 13) && !half_space_by_type(4, -1));
    }

    /// `DCM2_g_node::internal_freedom_type` (0x591af0): the radius of a circle, the two radii of an ellipse, the value
    /// of a pattern, and the two values of a 2D pattern.
    #[test]
    fn the_internal_freedom_types_agree_with_the_switch() {
        use super::internal_freedom_type;
        assert_eq!([0, 1].map(|i| internal_freedom_type(2, i)), [3, 3]);
        assert_eq!([0, 1, 2].map(|i| internal_freedom_type(3, i)), [10, 11, 0]);
        assert_eq!([internal_freedom_type(16, 0), internal_freedom_type(17, 0)], [27, 27]);
        assert_eq!([0, 1, 2].map(|i| internal_freedom_type(25, i)), [28, 29, 0]);
        assert_eq!([internal_freedom_type(12, 0), internal_freedom_type(0, 0)], [0, 0]);
    }

    /// With no class in the states 2 and 3 and no internal freedom, the two `determine_defined_classes` find no class,
    /// and the entry runs to its end with no leaf, as the first entry of the `feat` model 1699 in the original. The
    /// constructor and the destructor write 0 into the integer +48 of each d node of the dimension list.
    #[test]
    fn with_no_defined_class_the_entry_runs_to_its_end() {
        let (mut s, _, _, _) = crate::system::type_classes::make::tests::with_classes();
        let main = s.main;
        let ids: Vec<_> = s.type_classes.classes.iter().map(|(c, _)| c).collect();
        for c in ids {
            s.type_classes.classes[c].state = FcState::Free;
        }
        let dimensions = nodes_of(&s.d_nodes, &s.d_lists, s.partitions[main].dimensions);
        assert!(!dimensions.is_empty());
        for &d in &dimensions {
            s.d_nodes[d].number = 7;
        }
        s.process_defined_classes(main, 0, None);
        assert!(dimensions.iter().all(|&d| s.d_nodes[d].number == 0));
        let tt = s.active_tt(main);
        assert!(!s.type_classes.tables[&(main, tt)].contradicted);
    }
}
