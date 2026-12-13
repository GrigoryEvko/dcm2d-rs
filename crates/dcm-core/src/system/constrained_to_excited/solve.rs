//! `DCM2_constrained_to_excited::solve_from` (0x4b7720) and the tests of the subsets of its constraints:
//! `collect_from_sub_classes` (0x4b7580), the two equivalence constraints (`make_equivalence_concentric` 0x4a9430,
//! `make_equivalence_parallel` 0x4a9220), `sort_constraints` (0x4a60e0) with `DCM2_basic_heap` and `compare`
//! (0x4a5eb0), `solve_from_sub_set` (0x4b2aa0), `could_well_define` (0x4a8820), `could_partially_define`
//! (0x4a0560), `allowed_case` (0x4a82c0), `freedoms` (0x49ea90), `internal_fc_state` (0x49dd90), `intf_excited`
//! (0x4a2ae0), `occ_overcount` (0x49e320), `solve_class` (0x4b1730), and `compute` (0x4a2d80) with its s index and
//! its three computes (task C.1qf). The leaves that `compute(tch)` also uses are in the submodule `leaves`.
//!
//! # The stacks
//!
//! The stacks of the original (`d3_stl::v1::X1::stack`) grow downward, and each walk of a stack reads its data from
//! the index 0: the newest constraint first. The port keeps a stack as a vector in the sequence of the pushes, thus
//! each walk reads it in reverse.
//!
//! # The measure
//!
//! Measured with `gdb` on the original in the `feat` models of the seeds 1699 and 3755 (size 12, a breakpoint on each
//! function of this module): each `solve_from_sub_set` of `class_defined` ends at `could_well_define` with 0 (the
//! freedoms of the class are more than the counts of the constraints). In `solve_stack` (the byte +14009),
//! `could_partially_define` gives 1, `allowed_case` gives 1, and `solve_class` calls `compute`, which gives 0 at
//! `prepare_for_compute`: the `load_compute_bond` of the first constraint gives 0.

use std::f64::consts::PI;

use dcm_frustum::app::Application;

use super::constraints::{CteConstraint, EquivalenceConstraint, RigidConstraint};
use super::defined::core_stop;
use super::heap::BasicHeap;
use super::leaves::ComputeState;
use super::{Excited, SolveTarget};
use crate::branch::jbe;
use crate::construct::bond::BondData;
use crate::construct::geometry::BondGeometry;
use crate::measure::residual::effective_type;
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::resolve::s_index::SIndexCase;
use crate::system::nodes::GNode;
use crate::system::patterns::circular::map_into_range;
use crate::system::type_classes::make::centre;
use crate::system::type_classes::{FcState, GComp, TypeClass};
use crate::system::{System, balance};

/// The constraint type PARALLEL
const PARALLEL: i32 = 4;
/// The constraint type PERPENDICULAR
const PERPENDICULAR: i32 = 5;
/// The constraint type COINCIDENT
const COINCIDENT: i32 = 6;
/// The constraint type TANGENT
const TANGENT: i32 = 7;
/// The constraint type EQUAL_RADIUS
const EQUAL_RADIUS: i32 = 12;
/// The constraint type DEPENDENCE: `allowed_case` gives 0, and the walks skip it
const DEPENDENCE: i32 = 15;
/// The internal type 46: a constraint of this type makes the class not defined
const TYPE_46: i32 = 46;
/// The internal type 71 (a t value bond): the walks read it with `t_node_bond_in_stack`
const T_VALUE: i32 = 71;
/// The kind of the classes of a relative transform
const RELATIVE_TRANSFORM: u32 = 0x8000;
/// The mode 3 of the analysis (+40)
const MODE_3: i32 = 3;
/// The least s index of `compute(S, c)` (0x4a2d80): the double at 0xb929d8 (0x3f947ae147ae147b)
const STACK_S_INDEX: f64 = 0.02;
/// The value of an s index with no value in `compute(S, c)`: `define_from_single_double(0.3)`
const NO_VALUE_S_INDEX: f64 = 0.3;
/// The internal freedom type of the pattern value (`PATT2D_EXT|0x1`)
pub(super) const PATTERN_VALUE: i32 = 27;
/// The internal freedom type of the radius of a circle
pub(super) const RADIUS: i32 = 3;
/// The internal freedom types of the two radii of an ellipse
pub(super) const MAJOR_RADIUS: i32 = 10;
/// The minor radius of an ellipse
pub(super) const MINOR_RADIUS: i32 = 11;

/// The counts of `freedoms` (0x49ea90): the result and the five outputs.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
struct Freedoms {
    /// The result: the sum of the four counts
    total: i32,
    /// `*a2`: the direction freedom (1 for a kind with the bit 0x1)
    direction: i32,
    /// `*a3`: the rigid freedoms of the geometry type less the direction freedom
    rigid: i32,
    /// `*a4`: the free internal freedoms of the components 0x2 and 0x8
    internal_0: i32,
    /// `*a5`: the free internal freedoms of the component 0x4
    internal_1: i32,
    /// `*a6`: an internal freedom has the state 2
    excited: bool,
}

/// `DCM2_g_component::geometry_type()` (0x562600) of a mask: the geometry type of the mask, and 23 for a mask with
/// no type. O(1).
const fn comp_geometry_type(comp: GComp) -> i32 {
    match comp.0 {
        512 => 0,
        1 | 1024 | 1025 => 1,
        514 => 2,
        519 => 3,
        8193 => 4,
        16385 | 16417 | 16449 => 5,
        4353 => 6,
        196_640 => 7,
        196_672 => 8,
        3_342_336 => 9,
        196_608 => 10,
        9 => 16,
        520 => 17,
        8321 => 18,
        647 => 19,
        4481 => 20,
        16513 => 21,
        2073 => 25,
        0x8000 => 26,
        _ => 23,
    }
}

impl<F: Application> System<F> {
    /// `DCM2_g_node::my_set(true)` (0x5f3c90): the set of `g` if it is a rigid set (the type 10), else `None`. O(1).
    fn excited_rigid_set(&self, g: Id<GNode>) -> Option<Id<GNode>> {
        self.my_rigid_set(g)
    }

    /// `DCM2_constrained_to_excited::solve_from(c, S1, S2, S3)` (0x4b7720). The result is `true` if a subset of the
    /// constraints defines `c`. O(n log n) in the constraints, plus the solves.
    ///
    /// 1. A local stack L gets the constraints of S2 from the newest (up to a null one), then those of S1 from the
    ///    newest.
    /// 2. An L with constraints of a direction class (the kind 1) goes to step 5. An empty L of a class whose kind has
    ///    no bit of 0x11E (no size) gives `false`.
    /// 3. With D the direction class of `c` (`DCM2_type_class::type_class(1)`): `collect_from_sub_classes(c, L)`
    ///    ([`Self::excited_collect_from_sub_classes`]), then L gets the equivalence constraint of
    ///    `make_equivalence_concentric` ([`Self::excited_make_equivalence_concentric`]), if any.
    /// 4. A flagged D (+2168 or +3264), or a D with `support_bonds_imply_parallel(L)`
    ///    ([`Self::excited_support_bonds_imply_parallel`]), gives L the constraint of `make_equivalence_parallel`
    ///    ([`Self::excited_make_equivalence_parallel`]), if any.
    /// 5. `sort_constraints(L)` ([`Self::excited_sort_constraints`]), then `solve_from_sub_set(c, L, S3)`
    ///    ([`Self::excited_solve_from_sub_set`]).
    ///
    /// The result is the subset S3 that defines `c` (in the sequence of its pushes), or `None` for the result 0.
    ///
    /// # Panics
    ///
    /// For the panics of the callees.
    pub(super) fn excited_solve_from(
        &mut self,
        x: &mut Excited,
        c: Id<TypeClass>,
        s1: &[CteConstraint],
        s2: &[CteConstraint],
    ) -> Option<Vec<CteConstraint>> {
        let mut l: Vec<CteConstraint> = s2.iter().rev().chain(s1.iter().rev()).copied().collect();
        let kind = self.type_classes.classes[c].kind();
        let direction = self.sub_class_of(c, GComp::DIRECTION);
        if l.is_empty() || kind != GComp::DIRECTION {
            if l.is_empty() && kind.0 & 0x11E == 0 {
                return None;
            }
            self.excited_collect_from_sub_classes(x, c, &mut l);
            if let Some(k) = self.excited_make_equivalence_concentric(x, c) {
                l.push(CteConstraint::Equivalence(k));
            }
            if direction.is_some_and(|d| x.flagged(Some(d)) || self.excited_support_bonds_imply_parallel(&l))
                && let Some(k) = self.excited_make_equivalence_parallel(x, c)
            {
                l.push(CteConstraint::Equivalence(k));
            }
        }
        self.excited_sort_constraints(&mut l);
        self.excited_solve_from_sub_set(x, c, &l)
    }

    /// `DCM2_constrained_to_excited::collect_from_sub_classes(c, L)` (0x4b7580): the constraints of the sub classes
    /// of `c` that the flagged nodes +1104 and +2200 do not have go onto L. O(b) in the bond items and the bonds of
    /// the members of the sub classes.
    ///
    /// The kind 519 reads the direction class, then the position class. The kinds 514 and 520 read the position
    /// class, and the kinds 1025 and 9 the direction class. Each other kind does nothing. For a sub class S:
    /// `stack_constraints_to_excited(S, L, false, false)`, `stack_constraints_to_fixed(S, L, false, false)`, and
    /// `stack_rigidities_to_defined(S, L, true)` and `(S, L, false)`.
    ///
    /// # Panics
    ///
    /// For a class with no such sub class (the original reads a null class), and for the panics of the stack
    /// functions.
    fn excited_collect_from_sub_classes(&self, x: &Excited, c: Id<TypeClass>, l: &mut Vec<CteConstraint>) {
        let comps: &[GComp] = match self.type_classes.classes[c].kind().0 {
            519 => &[GComp::DIRECTION, GComp::POSITION],
            514 | 520 => &[GComp::POSITION],
            1025 | 9 => &[GComp::DIRECTION],
            _ => return,
        };
        for &comp in comps {
            let s = self.sub_class_of(c, comp).unwrap_or_else(|| {
                panic!(
                    "collect_from_sub_classes (0x4b7580) reads the null class of the component {}",
                    comp.0
                )
            });
            if x.flagged(Some(s)) {
                continue;
            }
            l.extend(self.excited_stack_constraints_to_excited(x, s, false, false));
            l.extend(self.excited_stack_constraints_to_fixed(x, s, false, false));
            l.extend(self.excited_stack_rigidities_to_defined(x, s, true));
            l.extend(self.excited_stack_rigidities_to_defined(x, s, false));
        }
    }

    /// `make_equivalence_concentric(c)` (0x4a9430): the concentric (2, the value 0) of the centre of `c` to the
    /// constrained geometry of its flagged centre class. O(k) in the members.
    ///
    /// The kinds with the bit 0x80, with no bit 0x200, and the kind 512 give `None`. With N the simplest node of `c`
    /// (`simplest_node`) and e its centre component (`g_comp_centre`), the class of N for e must be flagged (+2168
    /// or +3264). Then the compute type node is the node of the first member of `c` for e.
    ///
    /// # Panics
    ///
    /// For a compute class with no constrained geometry (the constructor 0x4a9140 reads it).
    fn excited_make_equivalence_concentric(&self, x: &Excited, c: Id<TypeClass>) -> Option<EquivalenceConstraint> {
        let kind = self.type_classes.classes[c].kind();
        if kind.0 & 0x80 != 0 || kind.0 & 0x200 == 0 || kind == GComp::POSITION {
            return None;
        }
        let tt = self.type_classes.classes[c].tt;
        let n = self.simplest_node(c)?;
        let e = centre(GComp::of_kind(self.geometry(n).kind));
        let centre_class = self.type_classes.type_class(n, e, tt);
        if !x.flagged(centre_class) {
            return None;
        }
        let first = self.type_classes.classes[c].members[0];
        Some(self.excited_equivalence(first, e, tt, ConstraintKind::CONCENTRIC.0, 0.0))
    }

    /// `make_equivalence_parallel(c)` (0x4a9220): the parallel (4) of the first member of `c` to the constrained
    /// geometry of the direction class D of `c`. O(1).
    ///
    /// The kinds with the bit 0x80 or with no bit 0x1 give `None`. With F the first member of `c` and G the g node of
    /// the constrained geometry of D (+48): a null D or G gives `None`. A G that is not F and is in the set of F (not
    /// a set of the type 8) must have the direction of F (`DCM2_vec_2d::parallel`, with the accuracy of the g2
    /// globals and the relative tolerance). F and G must be in one direction alignment class. Then
    /// `relative_alignment(F, G)` gives the value: ANTI_ALIGN (3) gives π, 0 and the alignments 4 and 5 give `None`,
    /// and each other value gives 0.
    ///
    /// # Panics
    ///
    /// For a G in the set of F (task K.5), and for the errors of `relative_alignment`.
    fn excited_make_equivalence_parallel(&self, x: &Excited, c: Id<TypeClass>) -> Option<EquivalenceConstraint> {
        let kind = self.type_classes.classes[c].kind();
        if kind.0 & 0x80 != 0 || kind.0 & 1 == 0 {
            return None;
        }
        let d = self.sub_class_of(c, GComp::DIRECTION)?;
        let f = self.type_classes.classes[c].members[0];
        let g = self.type_classes.classes[d].constrained_geometry?;
        if g != f
            && let Some(set) = self.my_set(f)
            && self.my_set(g) == Some(set)
            && self.geometry(set).kind.0 != 8
        {
            core_stop(
                "DCM2_vec_2d::parallel of two members of one set in make_equivalence_parallel",
                0x4a_9220,
            );
        }
        let tt = x.tt;
        let p = self.type_classes.classes[c].partition;
        let alignment = self
            .relative_alignment(p, tt, f, g)
            .unwrap_or_else(|reason| panic!("{reason} in make_equivalence_parallel (0x4a9220)"));
        let value = match alignment {
            3 => PI,
            0 | 4 | 5 => return None,
            _ => 0.0,
        };
        Some(self.excited_equivalence(f, GComp::DIRECTION, tt, PARALLEL, value))
    }

    /// The constructor of `DCM2_cte_equivalence_constraint` (0x4a9140) with the compute type node of `g` for `comp`:
    /// the support node is the type node of the g node of the constrained geometry (+48) of the compute class, for
    /// the kind of the compute class. O(1).
    ///
    /// # Panics
    ///
    /// For a compute node with no class, and for a class with no constrained geometry or with no support class.
    fn excited_equivalence(&self, g: Id<GNode>, comp: GComp, tt: u8, kind: i32, value: f64) -> EquivalenceConstraint {
        let compute_class = self
            .type_classes
            .type_class(g, comp, tt)
            .expect("DCM2_cte_equivalence_constraint (0x4a9140) reads the class of its compute node");
        let class = &self.type_classes.classes[compute_class];
        let support_g = class
            .constrained_geometry
            .expect("DCM2_cte_equivalence_constraint (0x4a9140) reads the constrained geometry of the compute class");
        let support_class = self
            .type_classes
            .type_class(support_g, class.kind(), tt)
            .expect("DCM2_cte_equivalence_constraint (0x4a9140) reads the class of its support node");
        EquivalenceConstraint {
            compute_g: g,
            compute_class,
            support_g,
            support_class,
            kind,
            value,
        }
    }

    /// `support_bonds_imply_parallel(L)` (0x49ce60): `true` if a constraint of L (from the newest) has a support class
    /// and a compute class of the kind 1025 and the type 0 (a DISTANCE of two lines). O(n).
    fn excited_support_bonds_imply_parallel(&self, l: &[CteConstraint]) -> bool {
        l.iter().rev().any(|&k| {
            self.type_classes.classes[self.cte_support_class(k)].kind() == GComp::LINE
                && self.type_classes.classes[self.cte_compute_class(k)].kind() == GComp::LINE
                && self.cte_type(k) == 0
        })
    }

    /// `sort_constraints(L)` (0x4a60e0). O(n log n) compares.
    ///
    /// Each constraint that L pops (from the newest) goes into a `DCM2_simple_heap` with `compare`
    /// ([`Self::excited_compare`]). Then each constraint that the heap gives (the smallest first) goes onto L. A
    /// constraint that is a duplicate of the last one (`a_duplicate`, [`Self::excited_a_duplicate`]) replaces it:
    /// the pop of the top, then the push.
    ///
    /// # Panics
    ///
    /// For the panics of the compares.
    fn excited_sort_constraints(&self, l: &mut Vec<CteConstraint>) {
        let mut compare = |a: CteConstraint, b: CteConstraint| self.excited_compare(a, b);
        let mut heap = BasicHeap::new();
        while let Some(k) = l.pop() {
            heap.insert(k, &mut compare);
        }
        let mut last: Option<CteConstraint> = None;
        while let Some(k) = heap.remove(&mut compare) {
            if let Some(previous) = last
                && self.excited_a_duplicate(previous, k)
            {
                l.pop();
            }
            l.push(k);
            last = Some(k);
        }
    }

    /// `DCM2_constrained_to_excited::compare(a, b)` (0x4a5eb0): −1, 0, or 1. O(1).
    ///
    /// 1. A constraint with `equivalence` (slot 33) comes after one without.
    /// 2. A constraint between rigid nodes (slot 43) with the byte +404 clear comes after one that is not. The port
    ///    has no writer of the byte +404 (`make_redundant` of `process_redundant_constraints`), thus it is 0.
    /// 3. `compare_by_type` ([`Self::excited_compare_by_type`]), then `compare_by_active_passive`
    ///    ([`Self::excited_compare_by_active_passive`]).
    fn excited_compare(&self, a: CteConstraint, b: CteConstraint) -> i32 {
        let (ea, eb) = (self.cte_equivalence(a), self.cte_equivalence(b));
        if ea != eb {
            return if ea { 1 } else { -1 };
        }
        let (ra, rb) = (self.cte_between_rigid(a), self.cte_between_rigid(b));
        if ra != rb {
            return if ra { 1 } else { -1 };
        }
        match self.excited_compare_by_type(a, b) {
            0 => self.excited_compare_by_active_passive(a, b),
            r => r,
        }
    }

    /// `compare_by_type(a, b)` (0x4a5980): −1, 0, or 1. O(1).
    ///
    /// 1. A PARALLEL (4) comes after the other types, and so does an EQUAL_RADIUS (12).
    /// 2. An angle (`an_angle`) comes after a constraint that is not one.
    /// 3. Two constraints that are not angles: the fewer rows (slot 42) first, then a constraint with a variable
    ///    after one without, then the types: a COINCIDENT (6) last, then a DISTANCE (0), then a TANGENT (7), and each
    ///    other type first. The same type: a constraint with a line class (1025, the compute or the support class)
    ///    after one without, then the values (slot 32): equal within the linear resolution (manager globals +88)
    ///    gives 0, else the smaller first.
    /// 4. Two angles: a PERPENDICULAR (5) after the other types, a variable after none, then the values mapped into
    ///    [−π/2, π/2]: their absolute values within the angular resolution (+96) give 0, else the smaller first.
    ///
    /// The value compares are `comisd` with `ja`: a NaN gives −1.
    fn excited_compare_by_type(&self, a: CteConstraint, b: CteConstraint) -> i32 {
        let ordered = |first_after: bool| if first_after { 1 } else { -1 };
        let (ta, tb) = (self.cte_type(a), self.cte_type(b));
        if (ta == PARALLEL) != (tb == PARALLEL) {
            return ordered(ta == PARALLEL);
        }
        if (ta == EQUAL_RADIUS) != (tb == EQUAL_RADIUS) {
            return ordered(ta == EQUAL_RADIUS);
        }
        let variable = |k: CteConstraint| {
            self.cte_dnode(k)
                .is_some_and(|d| self.variable_of_dimension(d).is_some())
        };
        let r = self.globals.resolutions;
        let (aa, ab) = (self.cte_an_angle(a), self.cte_an_angle(b));
        if aa && ab {
            if (ta == PERPENDICULAR) != (tb == PERPENDICULAR) {
                return ordered(ta == PERPENDICULAR);
            }
            if variable(a) {
                if !variable(b) {
                    return 1;
                }
            } else if variable(b) {
                return -1;
            }
            let half = std::f64::consts::FRAC_PI_2;
            let va = map_into_range(self.cte_value(a), -half, half).abs();
            let vb = map_into_range(self.cte_value(b), -half, half).abs();
            return value_order(va, vb, r.angular);
        }
        if aa != ab {
            return ordered(aa);
        }
        let (na, nb) = (self.cte_n_constraints(a), self.cte_n_constraints(b));
        if na != nb {
            return if na <= nb { -1 } else { 1 };
        }
        if variable(a) {
            if !variable(b) {
                return 1;
            }
        } else if variable(b) {
            return -1;
        }
        if ta != tb {
            return match (ta, tb) {
                (COINCIDENT, _) => 1,
                (_, COINCIDENT) => -1,
                (0, _) => 1,
                (_, 0) => -1,
                (TANGENT, _) => 1,
                _ => -1,
            };
        }
        let line = |k: CteConstraint| {
            self.type_classes.classes[self.cte_compute_class(k)].kind() == GComp::LINE
                || self.type_classes.classes[self.cte_support_class(k)].kind() == GComp::LINE
        };
        let (la, lb) = (line(a), line(b));
        if la != lb {
            return ordered(la);
        }
        value_order(self.cte_value(a), self.cte_value(b), r.linear)
    }

    /// `compare_by_active_passive(a, b)` (0x49ee10): with the two bonds (slot 29), a bond that moved
    /// (`DCM2_h_node::moved`: its g node is not its reference g node of the d node, +256 or +264) comes first, then a
    /// passive bond (+52 is 1) after an active one. A constraint with no bond gives 0. O(1).
    fn excited_compare_by_active_passive(&self, a: CteConstraint, b: CteConstraint) -> i32 {
        let (Some(ha), Some(hb)) = (self.cte_hnode(a), self.cte_hnode(b)) else {
            return 0;
        };
        let moved = |h| self.bonds[h].g_node != self.initial_g_node(h);
        let (ma, mb) = (moved(ha), moved(hb));
        if ma != mb {
            return if ma { -1 } else { 1 };
        }
        let (pa, pb) = (self.bonds[ha].passive, self.bonds[hb].passive);
        if pa == pb {
            0
        } else if pa {
            1
        } else {
            -1
        }
    }

    /// `DCM2_cte_constraint::a_duplicate(other)` (0x4a5fa0) of `this`: the same type, the same compute and support
    /// classes, and values within the resolution (the angular one for an angle, else the linear one). Two
    /// constraints with bonds then need `help_points_match`. O(1).
    ///
    /// # Panics
    ///
    /// At `DCM2_d_node_util::help_points_match` (0x419c30) of two bonds (task K.5).
    fn excited_a_duplicate(&self, this: CteConstraint, other: CteConstraint) -> bool {
        if self.cte_type(this) != self.cte_type(other)
            || self.cte_compute_class(this) != self.cte_compute_class(other)
            || self.cte_support_class(this) != self.cte_support_class(other)
        {
            return false;
        }
        let r = self.globals.resolutions;
        let tolerance = if self.cte_an_angle(this) { r.angular } else { r.linear };
        if (self.cte_value(this) - self.cte_value(other)).abs() > tolerance {
            return false;
        }
        if self.cte_hnode(this).is_some() && self.cte_hnode(other).is_some() {
            core_stop("DCM2_d_node_util::help_points_match of a_duplicate", 0x41_9c30);
        }
        true
    }

    /// `solve_from_sub_set(c, L, S3)` (0x4b2aa0). The result is the subset S3 of L that defines `c`, or `None` for the
    /// result 0. O(n⁴) subsets of L.
    ///
    /// Without the byte +14009, `could_well_define(c, L)` ([`Self::excited_could_well_define`]) must be `true`, with
    /// it `could_partially_define` ([`Self::excited_could_partially_define`]). Then the subsets of one to four
    /// constraints of L, in the sequence of L from the newest: each subset gets the next constraint of L, and after it
    /// its implied angle (`make_implied_angle`) if it implies a parallel (slot 45: for the second and the next ones,
    /// only if the first one is not a PARALLEL). `allowed_case` ([`Self::excited_allowed_case`]) of the subset then
    /// gives 2 (the subset is too small: add the next constraints), 3 (`solve_class`, then the next subset), 1
    /// (`solve_class`, then add the next constraints), or another value (the next subset). The first `solve_class`
    /// that gives `true` ends the walk: the result is its flag.
    ///
    /// # Panics
    ///
    /// For the panics of the callees.
    fn excited_solve_from_sub_set(
        &mut self,
        x: &mut Excited,
        c: Id<TypeClass>,
        l: &[CteConstraint],
    ) -> Option<Vec<CteConstraint>> {
        let able = if x.solving_stack {
            self.excited_could_partially_define(x, c, l)
        } else {
            self.excited_could_well_define(x, c, l)
        };
        if !able {
            return None;
        }
        let mut order: Vec<CteConstraint> = l.iter().rev().copied().collect();
        let mut subset: Vec<CteConstraint> = Vec::new();
        // The walk returns at once at the end, thus `subset` holds the subset of the `solve_class` that ended it
        // (`copy_stack(S3, subset)`).
        (self.excited_sub_sets(x, c, &mut order, 0, &mut subset) == Some(true)).then_some(subset)
    }

    /// The walk of the subsets of [`Self::excited_solve_from_sub_set`] from the index `start` of `order`, with the
    /// constraints of the subset `subset` (in the sequence of the pushes). `Some(flag)` ends the walk with the flag
    /// of `solve_class`, and `subset` then keeps the subset of that `solve_class`. O(n⁴) subsets.
    ///
    /// The original keeps pointers to the constraint objects, thus a change of an equivalence constraint in a
    /// `compute` (`move_compute_gnode`) stays for the next subsets: the port writes the changed constraints of the
    /// subset back into `order` ([`sync_equivalences`]).
    fn excited_sub_sets(
        &mut self,
        x: &mut Excited,
        c: Id<TypeClass>,
        order: &mut [CteConstraint],
        start: usize,
        subset: &mut Vec<CteConstraint>,
    ) -> Option<bool> {
        let depth = subset.iter().filter(|&&k| !self.excited_is_implied(k)).count();
        for i in start..order.len() {
            let k = order[i];
            let first_parallel = subset.first().is_some_and(|&f| self.cte_type(f) == PARALLEL);
            let implied = if !first_parallel && self.cte_implies_parallel(k) {
                self.excited_make_implied_angle(x, k)
            } else {
                None
            };
            let size = subset.len();
            subset.push(k);
            subset.extend(implied);
            let case = self.excited_allowed_case(x, c, subset);
            let deeper = match case {
                2 => true,
                1 | 3 => {
                    let flag = self.excited_solve_class(x, c, subset);
                    sync_equivalences(order, subset);
                    if flag.is_some() {
                        return flag;
                    }
                    case == 1
                }
                _ => false,
            };
            if deeper && depth < 3 {
                if let Some(flag) = self.excited_sub_sets(x, c, order, i + 1, subset) {
                    return Some(flag);
                }
            }
            subset.truncate(size);
        }
        None
    }

    /// `true` for an implied angle of `make_implied_angle` in a subset: a rigid constraint. The list L holds no rigid
    /// constraint (the port has no `make_angle_from_rigid` and no `line_distance_to_line`), thus each other
    /// constraint of a subset is a constraint of L. O(1).
    const fn excited_is_implied(&self, k: CteConstraint) -> bool {
        matches!(k, CteConstraint::Rigid(_))
    }

    /// `DCM2_cte_constraint::make_implied_angle()` (0x4a99b0) of `k`: a `DCM2_cte_rigid_constraint` of the type 4
    /// (PARALLEL) between the direction nodes of the compute and the support g nodes, with the value of their
    /// alignment, or `None`. O(1).
    ///
    /// Two g nodes in one rigid set (`my_set(true)`) give `make_angle_from_rigid` (0x4a97c0). Else `implies_parallel`
    /// (slot 45) must be `true`, and `relative_alignment` gives the value: ANTI_ALIGN (3) gives π, 0 and the
    /// alignments 4 and 5 give `None`, and each other value gives 0. The constructor (0x4a9520) gets the type nodes
    /// of the two g nodes for the component 1 (slot 333), the type 4, the value, and the count −1, thus the count
    /// +444 is 1. `calculate_and_set_root` acts only for the type 0.
    ///
    /// # Panics
    ///
    /// At `make_angle_from_rigid` (task K.5), and for a g node with no direction class.
    fn excited_make_implied_angle(&self, x: &Excited, k: CteConstraint) -> Option<CteConstraint> {
        let (g1, g2) = (self.cte_compute_gnode(k), self.cte_support_gnode(k));
        let set = self.excited_rigid_set(g1);
        if set.is_some() && set == self.excited_rigid_set(g2) {
            core_stop("make_angle_from_rigid of make_implied_angle", 0x4a_97c0);
        }
        if !self.cte_implies_parallel(k) {
            return None;
        }
        let p = self.partition_of(g1);
        let alignment = self
            .relative_alignment(p, x.tt, g1, g2)
            .unwrap_or_else(|reason| panic!("{reason} in make_implied_angle (0x4a99b0)"));
        let value = match alignment {
            0 | 4 | 5 => return None,
            3 => PI,
            _ => 0.0,
        };
        let class = |g: Id<GNode>| {
            self.type_classes
                .type_class(g, GComp::DIRECTION, x.tt)
                .expect("make_implied_angle (0x4a99b0) reads the direction type node of a g node")
        };
        Some(CteConstraint::Rigid(RigidConstraint {
            base: EquivalenceConstraint {
                compute_g: g1,
                compute_class: class(g1),
                support_g: g2,
                support_class: class(g2),
                kind: PARALLEL,
                value,
            },
            n_constraints: 1,
        }))
    }

    /// `could_well_define(c, L)` (0x4a8820): `true` if the constraints of L can remove the freedoms of `c`. O(n) in
    /// the constraints, plus `occ_overcount`.
    ///
    /// F is `freedoms(c)` ([`Self::excited_freedoms`]), and a flag X starts with its internal flag `*a6`. Each
    /// constraint of L from the newest that is not a DEPENDENCE (15), and not a type 71 outside of the stack
    /// (`t_node_bond_in_stack`): a compute class `c` sets X. A PARALLEL after the first support class S of a
    /// PARALLEL (or of an implied parallel) is skipped. A constraint that implies a parallel (slot 45) counts one
    /// angle if no S is set, and sets S. Two PERPENDICULARs to one direction class end the walk, and to two different
    /// direction classes give `false`. Then the constraint counts (`constraint_counts`) add up, and a d node of the
    /// type 46 gives `false`.
    ///
    /// With X: the result is F ≤ i1 + i0 + min(angular, the direction freedom) + positional − `occ_overcount`. Else
    /// `false`. An empty L gives the same with the counts 0, only with the internal flag of `freedoms`.
    ///
    /// # Panics
    ///
    /// For a constraint of the type 71 (`t_node_bond_in_stack`, task K.5), and for the panics of the callees.
    fn excited_could_well_define(&self, x: &Excited, c: Id<TypeClass>, l: &[CteConstraint]) -> bool {
        let f = self.excited_freedoms(x, c);
        let mut found = f.excited;
        let (mut angular, mut positional, mut i0, mut i1) = (0, 0, 0, 0);
        let mut parallel: Option<Id<TypeClass>> = None;
        let mut perpendicular: Option<Id<TypeClass>> = None;
        for &k in l.iter().rev() {
            let kind = self.cte_type(k);
            if kind == DEPENDENCE {
                continue;
            }
            if kind == T_VALUE {
                self.excited_t_node_bond_in_stack(k);
            }
            if self.cte_compute_class(k) == c {
                found = true;
            }
            // The original calls slots 40 and 41 each time, and does not read their flag after the walk.
            let _ = (self.cte_to_excited(x, k), self.cte_excited_value(x, k));
            let support = self.cte_support_class(k);
            if kind == PARALLEL {
                if parallel.is_some() {
                    continue;
                }
                parallel = Some(support);
            } else if self.cte_implies_parallel(k) {
                if parallel.is_none() {
                    angular += 1;
                    parallel = Some(support);
                }
            } else if kind == PERPENDICULAR {
                // The first PERPENDICULAR to a null direction class also ends the walk: the original compares with
                // the null start value.
                let d = self.sub_class_of(support, GComp::DIRECTION);
                if d == perpendicular {
                    break;
                }
                if perpendicular.is_some() {
                    return false;
                }
                perpendicular = d;
            }
            let counts = self.cte_constraint_counts(k);
            positional += counts.positional;
            i0 += counts.internal_0;
            angular += counts.angular;
            i1 += counts.internal_1;
            if self.cte_dnode(k).is_some_and(|d| self.d_nodes[d].kind.0 == TYPE_46) {
                return false;
            }
        }
        if !found {
            return false;
        }
        let occ = self.excited_occ_overcount(c, l);
        f.total <= i1 + i0 + angular.min(f.direction) + positional - occ
    }

    /// `could_partially_define(c, L)` (0x4a0560): `true` if a constraint of L has the compute class `c`, and an
    /// internal freedom of `c` has the state 2 (`freedoms`, `*a6`), or a constraint goes to the excited classes
    /// (slot 40), or one has an excited value (slot 41) with a support class in +2200. O(n).
    ///
    /// Each constraint of L from the newest that is not a DEPENDENCE and not a type 71 outside of the stack: a d node
    /// of the type 46 gives `false`. For a line class `c`, a constraint of two line classes with no support2 class
    /// (slot 38) gives `false`. For a point class `c`, a COINCIDENT to a line class in the state 2 reads the rotation
    /// centre of its constrained geometry (`tcrot_cen`).
    ///
    /// # Panics
    ///
    /// For the type 71, and for a COINCIDENT of a point class to a line class in the state 2 (the three copies of its
    /// constrained geometry, task K.5).
    fn excited_could_partially_define(&self, x: &Excited, c: Id<TypeClass>, l: &[CteConstraint]) -> bool {
        let f = self.excited_freedoms(x, c);
        let mut excited = f.excited;
        let mut valued = false;
        let mut found = false;
        let kind = self.type_classes.classes[c].kind();
        for &k in l.iter().rev() {
            let t = self.cte_type(k);
            if t == DEPENDENCE {
                continue;
            }
            if t == T_VALUE {
                self.excited_t_node_bond_in_stack(k);
            }
            if self.cte_compute_class(k) == c {
                found = true;
            }
            if !excited {
                excited = self.cte_to_excited(x, k);
            }
            let support = self.cte_support_class(k);
            if !valued {
                valued = self.cte_excited_value(x, k) && x.fixed.contains(support);
            }
            if self.cte_dnode(k).is_some_and(|d| self.d_nodes[d].kind.0 == TYPE_46) {
                return false;
            }
            let support_kind = self.type_classes.classes[support].kind();
            if kind == GComp::LINE
                && self.type_classes.classes[self.cte_compute_class(k)].kind() == GComp::LINE
                && support_kind == GComp::LINE
                && self.cte_support2_class(x, k).is_none()
            {
                return false;
            }
            if kind == GComp::POSITION
                && support_kind == GComp::LINE
                && t == COINCIDENT
                && self.type_classes.classes[support].state == FcState::Defined
            {
                core_stop(
                    "tcrot_cen of a line class in the state 2 in could_partially_define",
                    0x4a_0560,
                );
            }
        }
        found && (excited || valued)
    }

    /// `allowed_case(c, S)` (0x4a82c0) of the subset S: 0 (not allowed), 1 (solve, then try more), 2 (too few
    /// constraints), 3 (solve), or 4 (too many constraints). O(n) in S, plus `occ_overcount`.
    ///
    /// With F the result of `freedoms(c)` (1 for a direction class): more constraints in S than F give 4. Then a
    /// flag X: `*a6` of `freedoms`, or a kind with a bit of 0x10A and no free internal freedom `*a4`, gives X; a kind
    /// with a bit of 0x14 gives X if `*a5` is 0; else X is clear. Each constraint of S from the newest: a DEPENDENCE
    /// gives 0, a compute class `c` sets X, and the counts add up (a, p, i0, i1). With the bit 0x80, a > 0 or p > 1
    /// give 0. A d node of the type 46 gives 0, and a type 71 outside of the stack gives 0. With no X: 2. Then, with
    /// the total T = a + p + i0 + i1 and n constraints:
    ///
    /// - The kind 0x8000: T' = T − `occ_overcount`. T' = 0 gives 2, F > T' gives 2 − the byte +14009, n > 2 gives 4,
    ///   else the last step.
    /// - The kind 520: with i0 or `*a4`, the mode 3 needs p in 2..=3 and i0 in 1..=2, each other mode p > 1 and
    ///   i0 > 0, for the last step. Without them, a = 0, p = 2, and F = 2 go to the last step. Else T in 1..=3 gives
    ///   2 − the byte +14009, T ≤ 0 gives 2, and T > 3 gives 4.
    /// - Each other kind: i0 > `*a4`, i1 > `*a5`, or a > 1 give 4. T' = T − `occ_overcount`. With the byte +14009,
    ///   0 < T' < F gives 1. Then n > F gives 4, F > T' gives 2, F < T' gives 4.
    /// - The last step: a kind other than 514 gives 3 for n ≠ 2, else `not_resolvable_case` + 3. The kind 514 with
    ///   n = 2 gives 4 for `avoid_missing_inverting_case`, else `not_resolvable_case` + 3. Else 3.
    ///
    /// # Panics
    ///
    /// For the panics of the callees.
    fn excited_allowed_case(&self, x: &Excited, c: Id<TypeClass>, s: &[CteConstraint]) -> i32 {
        let kind = self.type_classes.classes[c].kind().0;
        let f = self.excited_freedoms(x, c);
        let free = if kind == 1 { 1 } else { f.total };
        let count = i32::try_from(s.len()).unwrap_or(i32::MAX);
        if free < count {
            return 4;
        }
        let mut excited = f.excited;
        let mut found = if f.excited || (kind & 0x10A != 0 && f.internal_0 == 0) {
            true
        } else if kind & 0x14 != 0 {
            f.internal_1 == 0
        } else {
            if s.is_empty() {
                return 2;
            }
            false
        };
        let (mut a, mut p, mut i0, mut i1, mut n) = (0, 0, 0, 0, 0);
        for &k in s.iter().rev() {
            let t = self.cte_type(k);
            if t == DEPENDENCE {
                return 0;
            }
            if self.cte_compute_class(k) == c {
                found = true;
            }
            if !excited {
                excited = self.cte_to_excited(x, k);
            }
            let counts = self.cte_constraint_counts(k);
            a += counts.angular;
            p += counts.positional;
            i0 += counts.internal_0;
            i1 += counts.internal_1;
            if kind & 0x80 != 0 && (a > 0 || p > 1) {
                return 0;
            }
            if self.cte_dnode(k).is_some_and(|d| self.d_nodes[d].kind.0 == TYPE_46) {
                return 0;
            }
            if t == T_VALUE {
                self.excited_t_node_bond_in_stack(k);
            }
            n += 1;
        }
        if !found {
            return 2;
        }
        let total = i1 + i0 + a + p;
        let partial = i32::from(x.solving_stack);
        let last_step = |s2: &Self| -> i32 {
            if kind == 514 {
                if n == 2 {
                    if s2.excited_avoid_missing_inverting_case(c, s) {
                        return 4;
                    }
                    return i32::from(s2.excited_not_resolvable_case(c, s)) + 3;
                }
                return 3;
            }
            if n == 2 {
                i32::from(s2.excited_not_resolvable_case(c, s)) + 3
            } else {
                3
            }
        };
        if kind == RELATIVE_TRANSFORM {
            let t = total - self.excited_occ_overcount(c, s);
            if t == 0 {
                return 2;
            }
            if free > t {
                return 2 - partial;
            }
            if n > 2 {
                return 4;
            }
            return last_step(self);
        }
        if kind == 520 {
            let to_last = if i0 != 0 || f.internal_0 != 0 {
                if x.mode == MODE_3 {
                    (2..=3).contains(&p) && (1..=2).contains(&i0)
                } else {
                    p > 1 && i0 > 0
                }
            } else {
                a == 0 && p == 2 && free == 2
            };
            if to_last {
                return last_step(self);
            }
            if total <= 3 {
                return if total > 0 { 2 - partial } else { 2 };
            }
            return 4;
        }
        if i0 > f.internal_0 || i1 > f.internal_1 || a > 1 {
            return 4;
        }
        let t = total - self.excited_occ_overcount(c, s);
        if x.solving_stack && t > 0 && free > t {
            return 1;
        }
        if n > free {
            return 4;
        }
        if free != t {
            return if free > t { 2 } else { 4 };
        }
        last_step(self)
    }

    /// `not_resolvable_case(c, S)` (0x49e050) of a subset of two constraints A (the newest) and B, with their support
    /// classes P and Q: `true` only for a point class `c`, and then if A has the effective type 0 and B is a
    /// COINCIDENT with P the position class of Q, or the same with A and B changed, or if both have the effective
    /// type 0 and P and Q are line classes of one direction class. O(1).
    fn excited_not_resolvable_case(&self, c: Id<TypeClass>, s: &[CteConstraint]) -> bool {
        let (Some(&a), Some(&b)) = (s.last(), s.iter().rev().nth(1)) else {
            panic!("not_resolvable_case (0x49e050) reads two constraints of a subset");
        };
        let (p, q) = (self.cte_support_class(a), self.cte_support_class(b));
        if self.type_classes.classes[c].kind() != GComp::POSITION {
            return false;
        }
        let distance = |k: CteConstraint| effective_type(ConstraintKind(self.cte_type(k))).0 == 0;
        if distance(a) && self.cte_type(b) == COINCIDENT && Some(p) == self.sub_class_of(q, GComp::POSITION) {
            return true;
        }
        if distance(b) && self.cte_type(a) == COINCIDENT && Some(q) == self.sub_class_of(p, GComp::POSITION) {
            return true;
        }
        if !distance(a)
            || !distance(b)
            || self.type_classes.classes[p].kind() != GComp::LINE
            || self.type_classes.classes[q].kind() != GComp::LINE
        {
            return false;
        }
        self.sub_class_of(p, GComp::DIRECTION) == self.sub_class_of(q, GComp::DIRECTION)
    }

    /// `avoid_missing_inverting_case(c, S)` (0x49e1e0): `true` if a constraint of S with a point compute class has
    /// `equivalence` (slot 33), another one is a COINCIDENT with no equivalence to a point support class, and a bond
    /// item of `c` (from the head) has a d node of the type 0 with an equal size (slot 77). O(n + i).
    fn excited_avoid_missing_inverting_case(&self, c: Id<TypeClass>, s: &[CteConstraint]) -> bool {
        let mut equivalence = false;
        let mut coincident = false;
        for &k in s.iter().rev() {
            if self.type_classes.classes[self.cte_compute_class(k)].kind() == GComp::POSITION && self.cte_equivalence(k)
            {
                equivalence = true;
            } else if self.type_classes.classes[self.cte_support_class(k)].kind() == GComp::POSITION
                && !self.cte_equivalence(k)
                && self.cte_type(k) == COINCIDENT
            {
                coincident = true;
            }
        }
        if !equivalence || !coincident {
            return false;
        }
        self.type_classes.classes[c].items.iter().any(|&t| {
            let d = self.bonds[self.type_classes.items[t].bond].d_node;
            self.d_nodes[d].kind.0 == 0 && self.equal_size_of_d(d).is_some()
        })
    }

    /// `t_node_bond_in_stack(k, S)` (0x4a04b0) of a constraint of the type 71.
    ///
    /// # Panics
    ///
    /// Always: the type 71 (a t value bond) is not in the port (task K.5).
    fn excited_t_node_bond_in_stack(&self, k: CteConstraint) -> bool {
        let _ = k;
        core_stop("t_node_bond_in_stack of a constraint of the type 71", 0x4a_04b0)
    }

    /// `freedoms(c, &a2, &a3, &a4, &a5, &a6)` (0x49ea90): the freedoms of the class `c`. O(m·r) in the members and
    /// their radius bonds.
    ///
    /// A kind with the bit 0x1 has the direction freedom (`*a2` = 1), and the kind 1 gives 1. With t the geometry
    /// type of the kind (`DCM2_g_component::geometry_type`): the types 18 thru 21 (the offset curves) give `*a4` = 1,
    /// `*a2` = 0, and the result 1. The type 26 (a relative transform) gives `*a2` = 1, `*a3` = 2, and the result 3.
    /// Else `*a3` is the rigid freedoms of t (`DCM2_gm_rigid_body_freedoms`) less `*a2`. Then for the bits 0x2, 0x4,
    /// and 0x8 of the kind, `internal_fc_state` ([`Self::excited_internal_fc_state`]) of the dimension type of the
    /// bit for the geometry of the first member (`DCM2_g_component::d_type`): the state 0 adds 1 to `*a4` (the bits
    /// 0x2 and 0x8) or to `*a5` (0x4), and the state 2 sets `*a6`. The result is `*a2 + *a3 + *a4 + *a5`.
    fn excited_freedoms(&self, x: &Excited, c: Id<TypeClass>) -> Freedoms {
        let kind = self.type_classes.classes[c].kind();
        let mut f = Freedoms::default();
        if kind.0 & 1 != 0 {
            f.direction = 1;
            if kind.0 == 1 {
                f.total = 1;
                return f;
            }
        }
        let t = comp_geometry_type(kind);
        if (18..=21).contains(&t) {
            f.internal_0 = 1;
            f.direction = 0;
            f.total = 1;
            return f;
        }
        if t == 26 {
            f.direction = 1;
            f.rigid = 2;
            f.total = 3;
            return f;
        }
        f.rigid = balance::rigid_body_freedoms(t) - f.direction;
        let first = self.type_classes.classes[c].members[0];
        let geometry = self.geometry(first).kind;
        for bit in [2, 4, 8] {
            if kind.0 & bit == 0 {
                continue;
            }
            let dim = crate::system::type_classes::d_type(GComp(bit), geometry);
            match self.excited_internal_fc_state(x, c, dim) {
                0 if bit == 4 => f.internal_1 += 1,
                0 => f.internal_0 += 1,
                2 => f.excited = true,
                _ => {}
            }
        }
        f.total = f.internal_1 + f.internal_0 + f.direction + f.rigid;
        f
    }

    /// `internal_fc_state(c, dim, null)` (0x49dd90 and its parts 0x49d310, 0x49d5c0): the state of the internal
    /// freedom `dim` of the class `c`. O(m·r) in the members and their radius bonds.
    ///
    /// For a class that is not flagged: I is the internal freedom of the first member for `dim`
    /// (`DCM2_type_class::internal_freedom`). With I, a mode other than 2 (and up to 5) whose flagged nodes +4392
    /// have I gives 3 if the state of I (+104) is 3. Then a flagged I (+3296 or +4392) gives its state. Else each
    /// member from the head: an unmovable member (slot 94) or a member of a rigid set (`my_set(true)`) gives 3. Else
    /// each radius bond of the member (+176, from the head) whose r node is usable (`usable_r_node`) and has the type
    /// `dim` (+236): with no variable, a rigid r node (+232 bit 0) gives 3, and else 0 (the object +32 of the
    /// analysis is null: `internal_fcs_from_r_node`, 0x49d130). A variable with a flagged scalar class gives
    /// `internal_fcs_from_variable` (0x49d220): 3 for a fixed scalar class. No such member gives 0.
    ///
    /// # Panics
    ///
    /// For a flagged class (the three copies of its constrained geometry), and for a variable with a scalar class in
    /// the state 2 (task K.5).
    pub(super) fn excited_internal_fc_state(&self, x: &Excited, c: Id<TypeClass>, dim: i32) -> i32 {
        self.excited_internal_fc_values(x, c, dim).0
    }

    /// `internal_fc_state(c, dim, &v)` with the values v: the state of [`Self::excited_internal_fc_state`], and for
    /// the states 2 and 3 the three values of the internal freedom (each other state leaves v as it is, the port gives
    /// 0). O(m·r) in the members and their radius bonds.
    ///
    /// A fixed internal freedom gives `DCM2_constrained_value::value(0)` three times. A flagged internal freedom gives
    /// `freedom_constrained_state` (0x65ec50): the three values for the state 2, and the value 0 three times for the
    /// state 3. An unmovable member or a member of a rigid set gives `measured_internal_freedom(dim)` (geometry slot
    /// 49, 0x5b0470) three times: the radius (slot 54) of a circle for the type 3. A rigid r node gives its value
    /// (slot 95, [`Self::r_solved_value`]) three times (`internal_fcs_from_r_node`, 0x49d130). A variable gives the
    /// three values of the constrained value of its fixed scalar class (`internal_fcs_from_variable`, 0x49d220).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::excited_internal_fc_state`], and for `measured_internal_freedom` of another geometry
    /// than a circle (task K.5).
    pub(super) fn excited_internal_fc_values(&self, x: &Excited, c: Id<TypeClass>, dim: i32) -> (i32, [f64; 3]) {
        if x.flagged(Some(c)) {
            core_stop("the copies of a flagged class in internal_fc_state", 0x49_dd90);
        }
        let class = &self.type_classes.classes[c];
        if let Some(&first) = class.members.first()
            && let Some(i) = self.internal_freedom_of(first, dim, x.tt)
        {
            let value = &self.type_classes.freedoms[i].value;
            let state = value.state;
            if x.mode != 2 && x.mode <= 5 && x.intf_fixed.contains(i) && state == FcState::Fixed {
                return (3, [value.values[0]; 3]);
            }
            if x.intf_defined.contains(i) || x.intf_fixed.contains(i) {
                let values = match state {
                    FcState::Defined => value.values,
                    FcState::Fixed => [value.values[0]; 3],
                    _ => [0.0; 3],
                };
                return (fc_state_number(state), values);
            }
        }
        for &g in &class.members {
            if self.unmovable(g) || self.excited_rigid_set(g).is_some() {
                let kind = self.geometry(g).kind.0;
                if !(matches!(kind, 2 | 12) && dim == RADIUS) {
                    core_stop(
                        &format!("measured_internal_freedom of the type {kind} for the dimension type {dim}"),
                        0x5b_0470,
                    );
                }
                let view = self.bond_globals().view;
                return (3, [self.bond_geometry(g).radius(&view); 3]);
            }
            let Some(list) = self.g_nodes[g].radius_bonds else {
                continue;
            };
            for h in crate::model::list::nodes_of(&self.radius_bonds, &self.radius_bond_lists, list) {
                let r = self.radius_bonds[h].r_node;
                if !self.excited_usable_r_node(x, r) || self.r_nodes[r].kind.0 != dim {
                    continue;
                }
                let Some(v) = self.r_nodes[r].variable else {
                    return if self.r_nodes[r].rigid {
                        (3, [self.r_solved_value(r); 3])
                    } else {
                        (0, [0.0; 3])
                    };
                };
                let Some(scalar) = self.type_classes.type_class(v, GComp::SCALAR, x.tt) else {
                    continue;
                };
                if !x.flagged(Some(scalar)) {
                    continue;
                }
                if self.type_classes.classes[scalar].state != FcState::Fixed {
                    core_stop("internal_fcs_from_variable of a scalar class in the state 2", 0x49_d220);
                }
                return (3, self.type_classes.classes[scalar].scalar_value.unwrap_or([0.0; 3]));
            }
        }
        (0, [0.0; 3])
    }

    /// `usable_r_node(r)` (0x49cbe0): a variable needs a flagged scalar class. The modes 0, 1, and 3 need the active
    /// radius bond (+120 → +52 is 0), the modes 2, 4, and 5 give `true`, and each other mode `false`. O(1).
    ///
    /// # Panics
    ///
    /// For a tt other than 0: the bit 0x80 of +228 of the r node, which the port does not keep (task K.5).
    fn excited_usable_r_node(&self, x: &Excited, r: Id<crate::system::nodes::RNode>) -> bool {
        if let Some(v) = self.r_nodes[r].variable
            && !x.flagged(self.type_classes.type_class(v, GComp::SCALAR, x.tt))
        {
            return false;
        }
        if x.tt != 0 {
            core_stop(
                "the bit 0x80 of +228 of an r node of usable_r_node in the tt 1 or 2",
                0x49_cbe0,
            );
        }
        match x.mode {
            0 | 1 | 3 => !self.radius_bonds[self.r_nodes[r].bond].passive,
            2 | 4 | 5 => true,
            _ => false,
        }
    }

    /// `intf_excited(c)` (0x4a2ae0): `true` if an internal freedom of `c` has the state 2. The kind 519 reads the
    /// types 10 and 11, the kinds 520 and 9 the type 27, and the kind 514 the type 3. Each other kind gives `false`.
    /// O(m·r).
    ///
    /// # Panics
    ///
    /// For a flagged class (the three copies of its constrained geometry, task K.5).
    pub(super) fn excited_intf_excited(&self, x: &Excited, c: Id<TypeClass>) -> bool {
        let dims: &[i32] = match self.type_classes.classes[c].kind().0 {
            519 => &[MAJOR_RADIUS, MINOR_RADIUS],
            520 | 9 => &[PATTERN_VALUE],
            514 => &[RADIUS],
            _ => return false,
        };
        if x.flagged(Some(c)) {
            core_stop("the copies of a flagged class in intf_excited", 0x4a_2ae0);
        }
        dims.iter().any(|&dim| self.excited_internal_fc_state(x, c, dim) == 2)
    }

    /// `occ_overcount(c, S)` (0x49e320): the constraints of S that the counts take twice. O(n³) in S.
    ///
    /// - The kind 0x8000: 2 if two star d nodes of S (from the newest, the second after the first) have rigid stars
    ///   whose gact nodes are lines, and the two gact nodes or the two goth nodes have one direction class
    ///   (`same_direction_class`). Else 0.
    /// - The kind 514, with the walks from the newest: (A) a COINCIDENT K of a point compute class to a line
    ///   support class and two other COINCIDENTs of circle compute classes to point support classes P2 and P3 with
    ///   `symmetric(P2, P3, support of K)` give 1 (and the next walk adds 2), else the next walk adds 1. (B) The same
    ///   with two TANGENTs of circle compute classes, to a line support class and to a point support class, gives that
    ///   count. (C) Each TANGENT of S to a circle support class whose two position classes A and B differ and have a
    ///   mutual COINCIDENT line class M (`one_mutual_coincident(B, 1025)`) adds 1 for each other COINCIDENT of S with
    ///   the compute class A and the support class M.
    /// - Each other kind gives 0.
    ///
    /// # Panics
    ///
    /// At `DCM2_type_class::symmetric` (0xb32050) and at `same_direction_class` (task K.5).
    fn excited_occ_overcount(&self, c: Id<TypeClass>, s: &[CteConstraint]) -> i32 {
        let kind = self.type_classes.classes[c].kind().0;
        let order: Vec<CteConstraint> = s.iter().rev().copied().collect();
        let class_kind = |t: Id<TypeClass>| self.type_classes.classes[t].kind().0;
        if kind == RELATIVE_TRANSFORM {
            // Slot 324 (`star_d_node`) of the d node of the bond, then slot 280 (`rigid_star_node`).
            let line_star = |k: CteConstraint| {
                let d = self.bonds[self.cte_hnode(k)?].d_node;
                let star = self.star_of_d(d).filter(|&s| self.g_nodes[s].rigid_star.is_some())?;
                (self.geometry(self.gact_node(star)).kind.0 == 1).then_some(star)
            };
            for (i, &k) in order.iter().enumerate() {
                if line_star(k).is_none() {
                    continue;
                }
                if order[i + 1..].iter().any(|&k2| line_star(k2).is_some()) {
                    core_stop("same_direction_class of occ_overcount", 0x49_e320);
                }
            }
            return 0;
        }
        if kind != 514 {
            return 0;
        }
        let coincident_to = |k: CteConstraint, compute: u32, support: u32| {
            self.cte_type(k) == COINCIDENT
                && class_kind(self.cte_compute_class(k)) == compute
                && class_kind(self.cte_support_class(k)) == support
        };
        for &k1 in &order {
            if !coincident_to(k1, 512, 1025) {
                continue;
            }
            for (j, &k2) in order.iter().enumerate() {
                if !coincident_to(k2, 514, 512) {
                    continue;
                }
                if order[j + 1..]
                    .iter()
                    .any(|&k3| k3 != k1 && k3 != k2 && coincident_to(k3, 514, 512))
                {
                    core_stop("DCM2_type_class::symmetric of occ_overcount", 0xb3_2050);
                }
            }
        }
        for &k1 in &order {
            if !coincident_to(k1, 512, 1025) {
                continue;
            }
            for (j, &k2) in order.iter().enumerate() {
                let tangent_to = |k: CteConstraint, support: u32| {
                    self.cte_type(k) == TANGENT
                        && class_kind(self.cte_support_class(k)) == support
                        && class_kind(self.cte_compute_class(k)) == 514
                };
                if !tangent_to(k2, 1025) {
                    continue;
                }
                if order[j + 1..]
                    .iter()
                    .any(|&k3| k3 != k1 && k3 != k2 && tangent_to(k3, 512))
                {
                    core_stop("DCM2_type_class::symmetric of occ_overcount", 0xb3_2050);
                }
            }
        }
        let mut count = 0;
        for &k in &order {
            if self.cte_type(k) != TANGENT || class_kind(self.cte_support_class(k)) != 514 {
                continue;
            }
            let a = self.sub_class_of(self.cte_compute_class(k), GComp::POSITION);
            let b = self.sub_class_of(self.cte_support_class(k), GComp::POSITION);
            let (Some(a), Some(b)) = (a, b) else {
                panic!("occ_overcount (0x49e320) reads the position classes of a TANGENT of two circles");
            };
            if a == b {
                continue;
            }
            let Some(m) = self
                .mutual_coincident_classes(a, b, GComp::LINE, true)
                .first()
                .map(|m| m.class)
            else {
                continue;
            };
            count += order
                .iter()
                .filter(|&&k2| {
                    k2 != k
                        && self.cte_compute_class(k2) == a
                        && self.cte_type(k2) == COINCIDENT
                        && self.cte_support_class(k2) == m
                })
                .count();
        }
        i32::try_from(count).unwrap_or(i32::MAX)
    }

    /// The part of `solve_class(c, S, L, &flag)` (0x4b1730) before its `compute`. The result is `Some(flag)` if the
    /// class is solved (the walk of the subsets ends), else `None`. O(n) in S, plus the solve.
    ///
    /// 1. X is `intf_excited(c)` ([`Self::excited_intf_excited`]). Each constraint of S from the newest sets X with
    ///    slot 40 or slot 41. A support class with the bit 0x80 (an offset curve) reads its root curve class
    ///    (`root_curve_class`): two of them with one root curve class give `None`. The common set of the constraints
    ///    (slot 44), and the support g node (slot 37) of the last constraint of the effective type 0 whose support
    ///    class is fixed (the state 3) and has a position class, are the inputs of `solve`.
    /// 2. The byte +14010 gets the negation of X, then `compute(S, c)` and the rest of `solve_class`
    ///    ([`Self::excited_solve_class_compute`]).
    ///
    /// # Panics
    ///
    /// At `root_curve_class` (0xb33…), and for the panics of [`Self::excited_solve_class_compute`] (task K.5).
    fn excited_solve_class(&mut self, x: &mut Excited, c: Id<TypeClass>, s: &mut [CteConstraint]) -> Option<bool> {
        let mut excited = self.excited_intf_excited(x, c);
        let mut set: Option<Id<GNode>> = None;
        let mut support_g: Option<Id<GNode>> = None;
        for (i, &k) in s.iter().rev().enumerate() {
            if !excited {
                excited = self.cte_to_excited(x, k) || self.cte_excited_value(x, k);
            }
            let support = self.cte_support_class(k);
            if self.cte_type(k) != T_VALUE && self.type_classes.classes[support].kind().0 & 0x80 != 0 {
                core_stop("DCM2_type_class::root_curve_class of solve_class", 0x4b_1730);
            }
            let inside = self.cte_inside_set(k);
            if i == 0 {
                set = inside;
            } else if set != inside {
                set = None;
            }
            if effective_type(ConstraintKind(self.cte_type(k))).0 == 0
                && self.sub_class_of(support, GComp::POSITION).is_some()
                && self.type_classes.classes[support].state == FcState::Fixed
            {
                support_g = Some(self.cte_support_gnode(k));
            }
        }
        // The support g node is the argument of `solve`, which only `define_from` of three different copies reads
        // (a named stop).
        let _ = support_g;
        x.jiggle_copies = !excited;
        self.excited_solve_class_compute(x, c, s, set)
    }

    /// The part of `solve_class` (0x4b1730) from its `compute`. O(n²) plus the solves.
    ///
    /// 1. `compute(S, c)` ([`Self::excited_compute_stack`]): 0 gives `None`.
    /// 2. Each constraint k of S from the newest whose compute class (slot 34) is `c`: `unsatisfied(N, copy j, j)`
    ///    (0x4a7150, [`Self::cte_unsatisfied_compute`]) for j = 0, 1, 2. The first result 1 ends the walk: in
    ///    `solve_stack` the result is `None`. With the common set `set` and the set of k (slot 44) the same, the
    ///    result is `Some(false)`, and so is it with a constraint of S whose byte +404 is set (only
    ///    `make_angle_from_rigid` writes 1, a named stop). Else the class is violated.
    /// 3. `init_solve(c, S)` (0x49ca50): the first constraint of S from the newest whose support class (slot 36) is
    ///    in the flagged nodes +1104 gives +20232 the constrained freedom of that class (else +20232 keeps its value).
    ///    +13992 gets `c`, and +14000 the node N.
    /// 4. `solve(support g)` ([`Self::excited_solve`]): 2 gives `Some(false)`, and a result other than 1 gives `None`.
    ///    The result 1 gives `Some(true)`. A violated class then gets the byte +13976 and the overdefined
    ///    excitation (`DCM2_constrained_freedom::overdefine`, a named stop).
    ///
    /// # Panics
    ///
    /// For the overdefined excitation, and for the panics of the callees (task K.5).
    fn excited_solve_class_compute(
        &mut self,
        x: &mut Excited,
        c: Id<TypeClass>,
        s: &mut [CteConstraint],
        set: Option<Id<GNode>>,
    ) -> Option<bool> {
        let (node, copies) = self.excited_compute_stack(x, s, c)?;
        let mut violated = false;
        'walk: for &k in s.iter().rev() {
            if self.cte_compute_class(k) != c {
                continue;
            }
            for (j, copy) in copies.iter().enumerate() {
                if self.cte_unsatisfied_compute(x, k, node, copy, j) == 1 {
                    if x.solving_stack {
                        return None;
                    }
                    if set.is_some() && set == self.cte_inside_set(k) {
                        return Some(false);
                    }
                    violated = true;
                    break 'walk;
                }
            }
        }
        if let Some(k) = s
            .iter()
            .rev()
            .copied()
            .find(|&k| x.defined.contains(self.cte_support_class(k)))
        {
            let support = self.cte_support_class(k);
            let class = &self.type_classes.classes[support];
            x.end_state = class.constrained_geometry.map(|_| class.state);
        }
        x.solve_class = Some(c);
        x.solve_node = Some(node);
        let target = SolveTarget {
            class: c,
            node,
            end_state: x.end_state,
            solving_stack: x.solving_stack,
            jiggle_copies: x.jiggle_copies,
        };
        let (result, contradiction) = self.excited_solve(&target, &copies);
        if contradiction {
            x.stops[0] = true;
        }
        match result {
            1 => {
                if violated {
                    x.stops[0] = true;
                    core_stop(
                        "DCM2_constrained_freedom::overdefine of a violated class in solve_class",
                        0x4b_1730,
                    );
                }
                Some(true)
            }
            2 => Some(false),
            _ => None,
        }
    }

    /// `DCM2_constrained_to_excited::compute(S, c)` (0x4a2d80) of the subset `s` for the class `c`. The result is the
    /// node N and its three solved copies, or `None` for the result 0. O(n²) in the constraints (the support
    /// relationships), plus the solves.
    ///
    /// 1. N is the simplest node of `c`. Each constraint of S from the newest whose compute class has the kind of `c`
    ///    gives N its compute g node (slot 35), and a passive bond (slot 29, +52 is 1) ends the walk.
    /// 2. `init_compute(N)` and `make_geometry_solver(n, N, c)` ([`Self::excited_init_compute`]), with n the
    ///    constraints that are not of the types 12 and 71. The original writes the byte +15673 before
    ///    `init_compute`, and `make_geometry_solver` writes 0 into it.
    /// 3. `load_bonds(S)` (0x4a0960, [`Self::excited_load_bonds`]): the result 0 gives 0 (with `clean_up_compute`).
    /// 4. `add_support_relationships(S)` (0x4a1fe0), and the root ([`Self::excited_compute_root`]).
    /// 5. With a root of 0 or more: `prepare_for_compute(c, S, 0, N, k, false)`
    ///    ([`Self::excited_prepare_for_compute`]). 0 gives 0.
    /// 6. `s_index(false)` of the solver. The case 1 (no value) becomes the value 0.3. A value less than 0.02 gives 0
    ///    in the modes other than 4 and 5 (`comisd 0.02, v` with `ja` at 0x4a3042: a NaN continues).
    /// 7. For i = 0, 1, 2: `prepare_for_compute(c, S, i, N, k, true)` (0 gives 0), then `compute(i, N, S)`
    ///    ([`Self::excited_compute_copy_of_stack`]). A failed compute writes 1 into the byte +13977 + i (a stop of the
    ///    analysis) and gives 0. After the copy 2, each constraint of S from the newest gets slot 48
    ///    (`restore_help_data(0)`, no effect with no help point), and the result is 1.
    /// 8. `clean_up_compute` ([`Self::excited_clean_up_compute`]).
    ///
    /// Measured with `gdb` in the `feat` model of the seed 1699 (size 12): in `solve_stack`, `load_bonds` gives 1,
    /// and `prepare_for_compute` gives 0 at the first `load_compute_bond` (`transform_supports` gives 1, then the
    /// value of the non-rigid d node gives 0).
    ///
    /// # The session of the seed 2491
    ///
    /// The named stop of task C.1pk at this call moved the `feat` session of the seed 2491 (size 12) to a difference
    /// at the entry 642 of step 120. Measured with `gdb` on the original: the one `compute` of the analysis of step
    /// 120 gives 0 in the original and in the port, and the two `determine_defined_classes` give 1. The difference
    /// came from the resolve: the original gives the level 0 to the line app#44 and to the two scalable sets, then
    /// `subdiagram_decomposition` (`DCM2_scalable` 0, `DCM2_split_reducible` 1) splits a copy of app#44
    /// (`make_split_child` of `split_off_one_point`). In the port, `DCM2_internal_freedom::prune` (0x65ed10) pruned
    /// the EQUAL_RADIUS of the two circles of the scalable sets, and the sets got the level 1. The original reads
    /// `my_set(true)` (a rigid set only) in `DCM2_internal_freedom::add`, `current_state`, `prune`, and
    /// `directly_fixed`, thus the radius of a circle of a scalable set is not measured and its internal freedom has
    /// the state 0 or 1 (refer to [`System::my_rigid_set`]).
    ///
    /// # Panics
    ///
    /// At the parts that the port does not have (task K.5): the offsets of the copies (an internal freedom in the
    /// state 2 or 3), an ellipse class, a t value bond, a bond on another node than N (`add_moving_hnode`), a star d
    /// node, the modes 4 and 5, an `intf_excited` class, and the named stops of the callees.
    fn excited_compute_stack(
        &mut self,
        x: &mut Excited,
        s: &mut [CteConstraint],
        c: Id<TypeClass>,
    ) -> Option<(Id<GNode>, [BondGeometry<'static>; 3])> {
        let kind = self.type_classes.classes[c].kind();
        let mut node = self
            .simplest_node(c)
            .expect("compute (0x4a2d80) reads the simplest node of the class");
        for &k in s.iter().rev() {
            if self.type_classes.classes[self.cte_compute_class(k)].kind() == kind {
                node = self.cte_compute_gnode(k);
                if self.cte_hnode(k).is_some_and(|h| self.bonds[h].passive) {
                    break;
                }
            }
        }
        let mut st = self.excited_init_compute(x, c, node);
        let Some(loaded) = self.excited_load_bonds(x, &mut st, s) else {
            self.excited_clean_up_compute(&mut st);
            return None;
        };
        let order: Vec<CteConstraint> = s.iter().rev().copied().collect();
        self.excited_add_support_relationships(&order, &loaded, &mut st.bonds);
        let root = self.excited_compute_root(&mut st);
        let indexed: Vec<(usize, CteConstraint)> = loaded
            .iter()
            .enumerate()
            .map(|(index, &(pos, _))| (index, order[pos]))
            .collect();
        let solved = root >= 0 && self.excited_compute_stack_loaded(x, &mut st, c, &indexed, s);
        self.excited_clean_up_compute(&mut st);
        solved.then_some((node, st.copies))
    }

    /// `load_bonds(S)` (0x4a0960) of the constraints `s` (from the newest). The result is the index in the sequence
    /// from the newest and the partner g node of each loaded constraint, in the sequence of the bonds of the solver,
    /// or `None` for the result 0. O(n) plus the moves.
    ///
    /// Each constraint that is not of the type 71 gets `load_bond` (0x49fc20): a tch or an h constraint loads its bond
    /// (`load_bond(h)`, [`Self::excited_load_bond_h`]), and an equivalence constraint the bond of `load_bond_data`
    /// ([`Self::excited_load_bond_equivalence`]), which can change the constraint in `s` (`move_compute_gnode`). The
    /// first result 0 gives 0. Then each constraint of the type 71 gets `load_t_value_bond` (0x4a0880, a named stop).
    ///
    /// # Panics
    ///
    /// For a constraint of the type 71 (task K.5), and for the panics of the callees.
    fn excited_load_bonds(
        &mut self,
        x: &Excited,
        st: &mut ComputeState,
        s: &mut [CteConstraint],
    ) -> Option<Vec<(usize, Id<GNode>)>> {
        let n = s.len();
        let mut loaded: Vec<(usize, Id<GNode>)> = Vec::new();
        let mut t_values = false;
        for pos in 0..n {
            let k = &mut s[n - 1 - pos];
            if self.cte_type(*k) == T_VALUE {
                t_values = true;
                continue;
            }
            let ends = match k {
                CteConstraint::Equivalence(e) => Some((e, None)),
                CteConstraint::Rigid(RigidConstraint { base, n_constraints }) => Some((base, Some(*n_constraints))),
                _ => None,
            };
            if let Some((e, rigid)) = ends {
                if !self.excited_load_bond_equivalence(x, st, e, rigid) {
                    return None;
                }
                loaded.push((pos, e.support_g));
            } else {
                let h = self
                    .cte_hnode(*k)
                    .expect("load_bond (0x49fc20) reads the h node of a tch or an h constraint");
                self.excited_load_bond_h(x, st, h);
                loaded.push((pos, self.partner(h)));
            }
        }
        if t_values {
            core_stop("load_t_value_bond of load_bonds", 0x4a_0880);
        }
        Some(loaded)
    }

    /// The steps 5 thru 7 of [`Self::excited_compute_stack`] with the loaded constraints `indexed` (each with its bond
    /// index, from the newest). The result is `true` for the result 1. O(n) in the constraints, plus the solves.
    fn excited_compute_stack_loaded(
        &mut self,
        x: &mut Excited,
        st: &mut ComputeState,
        c: Id<TypeClass>,
        indexed: &[(usize, CteConstraint)],
        s: &[CteConstraint],
    ) -> bool {
        if !self.excited_prepare_for_compute(x, st, c, indexed, 0, false) {
            return false;
        }
        // The `feat` session of the seed 2756 (size 12) differs with a part child partner (the line app#36): the port
        // sends one `line_direction(app#36)` fewer than the original at the entry 540, in the reads of the root, the
        // s index, and the three computes (`r_pp_pl_translate`, `DCM2_r_p_l`, `DCM2_singular_vector`, and
        // `DCM2_t_p_l`, measured with `gdb`). The cause is not found.
        if st.bonds.iter().any(|b| b.fixed.is_some_and(|f| f.frustum.is_some())) {
            core_stop(
                "the reads of a part child partner in the s index and the computes of compute",
                0x4a_2d80,
            );
        }
        let mut index = Self::excited_solver_of(st).s_index(false);
        if index.case == SIndexCase::NO_VALUE {
            index.define_from_single_double(NO_VALUE_S_INDEX);
        }
        if !index.case.has_value() || !(jbe(STACK_S_INDEX, index.value) || matches!(x.mode, 4 | 5)) {
            return false;
        }
        for i in 0..3 {
            if !self.excited_prepare_for_compute(x, st, c, indexed, i, true) {
                return false;
            }
            if !self.excited_compute_copy_of_stack(x, st, i, s) {
                x.stops[1 + i] = true;
                return false;
            }
        }
        true
    }

    /// `add_support_relationships(S)` (0x4a1fe0) of the loaded bonds `loaded` (the index of each constraint in
    /// `order`, from the newest, and its bond). O(n²).
    ///
    /// For each two constraints of the effective type 0 with bonds, the first before the second: a COINCIDENT of
    /// their support classes (slot 32, `coincident(P, false, null, null)`) gives the two bonds the relationship 6,
    /// and else a TANGENT (`DCM2_type_class::constrained(P, 7, false, false, true)`) the relationship 7. The bond of
    /// the first gets the entry for the second (`DCM2_bond_data::add_support_relationship`, 0x2bed50, with the value
    /// 0), then the bond of the second the entry for the first. `bonds` are the bond data of the solver (+14016),
    /// in the sequence of `loaded`. The key of an entry stands for the partner geometry (+8) of the other bond, which
    /// `support_relationship` compares: the slot of the partner g node of its bond.
    ///
    /// # Panics
    ///
    /// For the errors of `constrained`, and for a bond with more than four relationships.
    fn excited_add_support_relationships(
        &self,
        order: &[CteConstraint],
        loaded: &[(usize, Id<GNode>)],
        bonds: &mut [BondData<'static>],
    ) {
        let distance = |k: CteConstraint| effective_type(ConstraintKind(self.cte_type(k))).0 == 0;
        let key = |g: Id<GNode>| u32::try_from(g.slot()).expect("a slot fits in 32 bits");
        for (i, &(pi, hi)) in loaded.iter().enumerate() {
            let ki = order[pi];
            if !distance(ki) {
                continue;
            }
            let si = self.cte_support_class(ki);
            for (j, &(pj, hj)) in loaded.iter().enumerate().skip(i + 1) {
                let kj = order[pj];
                if !distance(kj) {
                    continue;
                }
                let sj = self.cte_support_class(kj);
                let kind = if self.coincident_bond(si, sj, false).is_some() {
                    ConstraintKind::COINCIDENT
                } else if self
                    .constrained_by(si, sj, TANGENT)
                    .unwrap_or_else(|reason| panic!("{reason} in add_support_relationships (0x4a1fe0)"))
                    .is_some()
                {
                    ConstraintKind(TANGENT)
                } else {
                    continue;
                };
                let (ka, kb) = (key(hi), key(hj));
                bonds[i].support_key = Some(ka);
                bonds[j].support_key = Some(kb);
                bonds[i].add_support_relationship(kb, kind, 0.0);
                bonds[j].add_support_relationship(ka, kind, 0.0);
            }
        }
    }
}

/// Write each equivalence constraint of `subset` into the entries of `order` for the same constraint object. The
/// list L of `solve_from` (0x4b7720) has at most one equivalence constraint of each type (one of
/// `make_equivalence_concentric` and one of `make_equivalence_parallel`), and `move_compute_gnode` changes only the
/// compute node and the value, thus the type and the support node identify the object. O(n·m).
fn sync_equivalences(order: &mut [CteConstraint], subset: &[CteConstraint]) {
    for k in subset {
        let CteConstraint::Equivalence(moved) = k else {
            continue;
        };
        for entry in order.iter_mut() {
            if let CteConstraint::Equivalence(e) = entry
                && e.kind == moved.kind
                && e.support_g == moved.support_g
            {
                *e = *moved;
            }
        }
    }
}

/// The order of two values in `compare_by_type` (0x4a5980): 0 if the resolution is more than |a − b|, else 1 if
/// a > b, else −1 (`comisd` with `ja`: a NaN gives −1). O(1).
fn value_order(a: f64, b: f64, resolution: f64) -> i32 {
    if resolution > (a - b).abs() {
        0
    } else if a > b {
        1
    } else {
        -1
    }
}

/// The number of a `DCM2_freedom_constrained_state` (`freedom_constrained_state`, 0x65ec50, gives the dword +104 of
/// the internal freedom). O(1).
const fn fc_state_number(state: FcState) -> i32 {
    match state {
        FcState::Free => 0,
        FcState::PartiallyDefined => 1,
        FcState::Defined => 2,
        FcState::Fixed => 3,
        FcState::Frozen => 4,
        FcState::Contradicted => 5,
    }
}

#[cfg(test)]
mod tests {
    use super::{comp_geometry_type, fc_state_number, value_order};
    use crate::system::type_classes::{FcState, GComp};

    /// `DCM2_g_component::geometry_type` (0x562600) of the masks of the 20 types tables and of the other masks of its
    /// switch.
    #[test]
    fn the_geometry_type_of_each_mask_agrees_with_the_switch() {
        let cases = [
            (1, 1),
            (512, 0),
            (1025, 1),
            (1024, 1),
            (514, 2),
            (519, 3),
            (8193, 4),
            (16385, 5),
            (16417, 5),
            (16449, 5),
            (647, 19),
            (8321, 18),
            (4353, 6),
            (4481, 20),
            (16513, 21),
            (9, 16),
            (520, 17),
            (0x8000, 26),
            (2073, 25),
            (196_608, 10),
            (196_640, 7),
            (196_672, 8),
            (3_342_336, 9),
            (0x4_0000, 23),
            (2, 23),
        ];
        for (mask, t) in cases {
            assert_eq!(comp_geometry_type(GComp(mask)), t, "the mask {mask}");
        }
    }

    /// A value within the resolution gives 0, else the smaller value first, and a NaN gives −1.
    #[test]
    fn the_values_of_compare_by_type_are_equal_within_the_resolution() {
        assert_eq!(value_order(1.0, 1.0 + 1e-9, 1e-8), 0);
        assert_eq!(value_order(1.0, 2.0, 1e-8), -1);
        assert_eq!(value_order(2.0, 1.0, 1e-8), 1);
        assert_eq!(value_order(f64::NAN, 1.0, 1e-8), -1);
        assert_eq!(fc_state_number(FcState::Defined), 2);
        assert_eq!(fc_state_number(FcState::Contradicted), 5);
    }

    /// The model of `p4_relative_transform` with its classes: the free point 7 has a DISTANCE of the value 2 to the
    /// fixed point 1. As in the `feat` model 1699 (measured with `gdb`): `could_well_define` gives 0 (the 2 freedoms
    /// of a point are more than the 1 positional constraint). In `solve_stack`, `could_partially_define` gives 1 (an
    /// excited value to a fixed class), `allowed_case` gives 1 (0 < 1 < 2), and `compute` gives 0 at
    /// `load_compute_bond`: the fixed point 1 does not move, and the DISTANCE has a non-rigid value.
    #[test]
    fn a_distance_to_a_fixed_point_does_not_define_a_free_point() {
        use super::super::Excited;
        use super::super::constraints::CteConstraint;
        let (mut s, g, _, _) = crate::system::type_classes::make::tests::with_classes();
        let main = s.main;
        let tt = s.active_tt(main);
        let class = |s: &crate::system::System<_>, x| {
            s.type_classes
                .type_class(x, GComp::POSITION, tt)
                .expect("the point class")
        };
        let (c7, c1) = (class(&s, g[6]), class(&s, g[0]));
        assert_eq!(s.type_classes.classes[c1].state, FcState::Fixed);
        let item = s.type_classes.classes[c7]
            .items
            .iter()
            .copied()
            .find(|&t| s.d_nodes[s.bonds[s.type_classes.items[t].bond].d_node].kind.0 == 0)
            .expect("the item of the DISTANCE");
        let k = [CteConstraint::Tch(item)];
        let mut x = Excited::new(0, tt);
        x.fixed.push(c1);
        let f = s.excited_freedoms(&x, c7);
        assert_eq!((f.total, f.direction, f.rigid), (2, 0, 2));
        assert!(!s.excited_could_well_define(&x, c7, &k));
        x.solving_stack = true;
        assert!(s.excited_could_partially_define(&x, c7, &k));
        assert_eq!(s.excited_allowed_case(&x, c7, &k), 1);
        let before = s.d_nodes[s.cte_dnode(k[0]).expect("a d node")].data.flags;
        let mut l = k;
        assert_eq!(s.excited_solve_class_compute(&mut x, c7, &mut l, None), None);
        assert_eq!(s.d_nodes[s.cte_dnode(k[0]).expect("a d node")].data.flags, before);
    }
}
