//! The solve leaves of `DCM2_constrained_to_excited` for one fully defining bond: `propagates_fully_defining_tch`
//! (0x4afe90), the tch path of `solve_from_fully_defining` (0x4af340), `solve_from_angle` (0x4ae7c0), `compute(tch)`
//! (0x4a25c0) with `load_compute_bond(tch)` (0x4a1380), `load_bond_values` (0x4a0a30), and `compute(i)` (0x4a2250),
//! and the records of `mark_bond_used` (0x4a3200) and `mark_redundant` (0x4a3670). The parts of a compute that
//! `compute(S, c)` (0x4a2d80) also uses are here: `init_compute` (0x4a1ae0), `make_geometry_solver` (0x49f290),
//! `load_bond(h)` (0x49f900), the root, and `clean_up_compute` (0x4a1ce0).
//!
//! # The object of a compute
//!
//! The original keeps the solver (+14016, its bonds of 328 bytes each, the count +17048), the node of the compute
//! (+15712), the three exact copies (+15720, +16152, and +16584, with the pointers +17016), the inversion flags of
//! the copies (+17040), the moved g nodes (+18080), the moved h nodes (+19136), and the records of the dimension data
//! (+20200) in the object. The port keeps them in a [`ComputeState`] for each compute: no field of the object lives
//! from one compute to the next, because `init_compute` and `clean_up_compute` reset them.
//!
//! # The measure
//!
//! Measured with `gdb` on the original in the `feat` session of the seed 213 (size 12): 25 calls of
//! `solve_from_angle`, each with a direction class (the kind 1) and the byte +14010 set. Each `compute(tch)` has a
//! root of 0, and its first `load_compute_bond` gives 0 at `transform_supports`: `transform_node` of the end of the
//! source class gives 0.

use core::f64::consts::{PI, TAU};

use dcm_frustum::app::Application;

use super::constraints::{CteConstraint, EquivalenceConstraint, RigidConstraint};
use super::defined::core_stop;
use super::{Excited, INTERNAL_FREEDOM_BITS, MovingNode, SolveTarget, equiv_g_comp};
use crate::branch::jbe;
use crate::construct::bond::BondData;
use crate::construct::dispatch::{GeometrySolver, SolverGeometry};
use crate::construct::geometry::BondGeometry;
use crate::model::arena::Id;
use crate::model::dimension::flags::MEASURED_SIDE;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;
use crate::model::view::{ViewModelMode, view_state};
use crate::resolve::s_index::SIndexCase;
use crate::system::jiggle::{PerturbationGenerator, then_offset_1_of};
use crate::system::move_evaluate::G_MOVE_TRANSFORM;
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::patterns::circular::map_into_range;
use crate::system::type_classes::{GComp, TcItem, TypeClass};
use crate::system::{Partition, System};

/// The least s index of `compute(tch)` (0x4a25c0): the double at 0xb883f0 (0x3fb999999999999a)
const COMPUTE_S_INDEX: f64 = 0.1;
/// The value of an s index with no value in `compute(tch)`: `define_from_single_double(0.3)`
const NO_VALUE_S_INDEX: f64 = 0.3;
/// The factor of the jiggle of a copy in `load_compute_bond` (0x4a1380): `DCM2_gm_jiggle(copy, 0.8, 1.0, true, z)`
const COPY_JIGGLE_FACTOR: f64 = 0.8;
/// The type bits (+28) of the geometry that moves for which `load_bond_values` (0x4a0a30) reads the solved value
const SOLVED_VALUE_TYPES: u32 = 0x404;
/// The type bits that "use best code" (manager globals +19) keeps from the transform of a jiggle
const BEST_CODE_TYPES: u32 = 0xF_0000;
/// The constraint type ANGLE
const ANGLE: i32 = 1;
/// The constraint type SYMMETRIC
const SYMMETRIC: i32 = 40;
/// The table `CSWTCH_160` (0xb97c60) of `DCM2_g_node::internal_dof` (0x591a60): the internal freedoms of the
/// geometry types 2 thru 25
const INTERNAL_DOF: [i32; 24] = [1, 2, 0, 0, 0, 1, 1, 2, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 0, 0, 2];
/// The `relative_alignment` ALIGN
const ALIGN: i32 = 2;
/// The `relative_alignment` ANTI_ALIGN
const ANTI_ALIGN: i32 = 3;

/// `DCM2_geometry::set_internal_freedom(j, v)` (0x5bb600) of the geometry `geometry` in the view `view`: a circle (the
/// types 2 and 12) gets `then_offset_1(v − r)` (`DCM2_geometry::then_offset_1(x, false)`) on the slot `k` of the apply
/// state, with r the radius (slot 54 with `true`) and the relative tolerance `epsilon`. O(1).
///
/// # Panics
///
/// For the other types (the ellipse, the patterns, and the offset curves: task K.5).
fn excited_set_internal_freedom(
    geometry: &mut BondGeometry<'static>,
    j: i32,
    v: f64,
    view: &crate::construct::geometry::ViewContext,
    k: usize,
    epsilon: f64,
) {
    if !matches!(geometry.kind.0, 2 | 12) {
        core_stop(
            &format!(
                "DCM2_geometry::set_internal_freedom {j} of the type {}",
                geometry.kind.0
            ),
            0x5b_b600,
        );
    }
    let delta = v - geometry.radius(view);
    then_offset_1_of(&mut geometry.slots.slots[k], delta, epsilon);
}

/// `DCM2_cte_equivalence_constraint::n_constraints()` (slot 42, 0x499aa0) of the dimension type `kind`: 1 for the
/// types 4 and 6 (PARALLEL and the type 6), 2 for the type 2 (CONCENTRIC), and 0 for each other type. O(1).
const fn equivalence_n_constraints(kind: i32) -> i32 {
    if kind & !2 == 4 {
        1
    } else if kind == 2 {
        2
    } else {
        0
    }
}

/// The fields of the object for one compute (refer to the module doc).
#[derive(Debug)]
pub(super) struct ComputeState {
    /// The node of `init_compute` (+15712)
    pub(super) node: Id<GNode>,
    /// The partition of the node
    p: Id<Partition>,
    /// The three exact copies of the node (+17016)
    pub(super) copies: [BondGeometry<'static>; 3],
    /// The bonds of the solver (+14016), in the sequence of the loads
    pub(super) bonds: Vec<BondData<'static>>,
    /// The h node of each bond of [`Self::bonds`], or `None` for the bond of an equivalence constraint
    pub(super) hs: Vec<Option<Id<Bond>>>,
    /// The byte +1656 of the solver (`LABEL_9` of `make_geometry_solver`)
    apply: bool,
    /// The geometry of the solver (`set_geometry`) of a class with internal freedoms
    geometry: Option<BondGeometry<'static>>,
    /// The root of the solver (+15660)
    pub(super) root: i32,
    /// The moved g nodes (+18080) with their kept transforms
    pub(super) moving: Vec<MovingNode>,
    /// The records of the dimension data (+20200): the d node and its bit 0x10
    records: Vec<(Id<DNode>, bool)>,
}

impl<F: Application> System<F> {
    /// `init_compute(node)` (0x4a1ae0), then `make_geometry_solver(n, node, c)` (0x49f290) for the class `c`.
    /// O(1).
    ///
    /// `init_compute` writes `node` into +15712, resets the solver, the moved h nodes, and the records, and the three
    /// copies become exact copies of the node ([`Self::excited_copy`]). `make_geometry_solver` writes the word 257 at
    /// +1656, then +1657 gets 0. A kind with a bit of 0x18A gives the solver the geometry of the node
    /// (`set_geometry`: +1656 gets 0). The kinds 514, 520, and 9 then read `internal_fc_state` of the radius (3) or of
    /// the pattern value (27): a state other than 2 and 3 writes the byte +19168 and ends. The kinds 647, 4481, 8321,
    /// and 16513 end the same with no read. Each other kind gives +1656 the value 1 (`LABEL_9`). The byte +19168 has
    /// no other reader.
    ///
    /// # Panics
    ///
    /// For an internal freedom in the state 2 or 3 (the offsets of the copies), and for an ellipse class (task K.5).
    pub(super) fn excited_init_compute(&mut self, x: &Excited, c: Id<TypeClass>, node: Id<GNode>) -> ComputeState {
        let kind = self.type_classes.classes[c].kind();
        let p = self.partition_of(node);
        let copy = self.excited_copy(node);
        let mut apply = true;
        let mut geometry = None;
        if kind.0 & INTERNAL_FREEDOM_BITS != 0 {
            geometry = Some(self.bond_geometry(node).detached(
                "make_geometry_solver of DCM2_constrained_to_excited",
                0x49_f290,
                "K.5",
            ));
            apply = false;
            match kind.0 {
                514 | 520 | 9 => {
                    let dim = if kind.0 == 514 {
                        super::solve::RADIUS
                    } else {
                        super::solve::PATTERN_VALUE
                    };
                    if matches!(self.excited_internal_fc_state(x, c, dim), 2 | 3) {
                        core_stop(
                            "the offsets of the copies of make_geometry_solver (an internal freedom in the state 2 or 3)",
                            0x49_f290,
                        );
                    }
                }
                647 | 4481 | 8321 | 16513 => {}
                519 => core_stop(
                    "the internal freedoms of an ellipse class in make_geometry_solver",
                    0x49_f290,
                ),
                _ => apply = true,
            }
        }
        ComputeState {
            node,
            p,
            copies: [copy; 3],
            bonds: Vec::new(),
            hs: Vec::new(),
            apply,
            geometry,
            root: 0,
            moving: Vec::new(),
            records: Vec::new(),
        }
    }

    /// `DCM2_constrained_to_excited::load_bond(h)` (0x49f900): the bond of `h` goes into the next bond of the solver.
    /// O(1) plus the moves.
    ///
    /// The record of the dimension data (its bit 0x10) goes onto the stack +20200. The bond is slot 326 of the d node
    /// with the value. Then a partner that is not fixed (+140) or has a move transform (bit 26 of +488) gets
    /// `add_moving_gnode`, slot 327 (`reload_geom_f_into_bond`) loads the geometry of the partner, a position bond
    /// (`applies_to` is 512) gets the byte +129, and `load_geom(copy 0, true)` loads the copy.
    ///
    /// # Panics
    ///
    /// For a bond on another node than the node of the compute (`add_moving_hnode`), for a star d node, and for the
    /// modes 4 and 5 (slot 28 of the copy): task K.5.
    pub(super) fn excited_load_bond_h(&mut self, x: &Excited, st: &mut ComputeState, h: Id<Bond>) {
        let d = self.bonds[h].d_node;
        st.records.push((d, self.d_nodes[d].data.flags & MEASURED_SIDE != 0));
        if self.bonds[h].g_node != st.node {
            core_stop("add_moving_hnode of load_bond", 0x49_f900);
        }
        if self.star_of_d(d).is_some() {
            core_stop("the star d node of load_bond", 0x49_f900);
        }
        if matches!(x.mode, 4 | 5) {
            core_stop("slot 28 of the copy of load_bond in the modes 4 and 5", 0x49_f900);
        }
        let mut b =
            self.load_into_bond(h, true)
                .0
                .detached("load_bond of DCM2_constrained_to_excited", 0x49_f900, "K.5");
        let f = self.partner(h);
        if self.g_nodes[f].fixed.0 != 0 || self.g_nodes[f].flags & G_MOVE_TRANSFORM != 0 {
            self.add_moving_gnode(st.p, &mut st.moving, f);
        }
        b.load_geom_f(self.bond_geometry(f).detached(
            "reload_geom_f_into_bond of DCM2_constrained_to_excited",
            0x49_f900,
            "K.5",
        ));
        if self.applies_to(h) == GComp::POSITION {
            b.to_centre = true;
        }
        b.load_geom(st.copies[0], true);
        st.bonds.push(b);
        st.hs.push(Some(h));
    }

    /// `DCM2_constrained_to_excited::load_bond(k)` (0x49fc20) of the equivalence constraint `e`: the bond of
    /// `load_bond_data` (0x4993c0) goes into the next bond of the solver. The result is `false` for the result 0. O(1)
    /// plus the moves.
    ///
    /// 1. A compute g node (slot 35) that is not the node of the compute (+15712) gets `move_compute_gnode(N)`
    ///    (slot 46, [`Self::excited_move_compute_gnode`]). The result 0 gives 0.
    /// 2. `load_bond_data` ([`Self::cte_load_bond_data`]) gives the bond data of the constraint (+72). In the modes 4
    ///    and 5, slot 28 of the copy 0 (a named stop). `load_geom(copy 0, true)` loads the copy, the constraint gets
    ///    the index of the bond (+400), and the bond goes into the solver.
    /// 3. A support g node (slot 37) that is not fixed (+140) or has a move transform (bit 26 of +488) gets
    ///    `add_moving_gnode`.
    ///
    /// The bond keeps a pointer to the support geometry in the original. The port reads the geometry after
    /// `add_moving_gnode`, and `load_compute_bond` reads it again after `transform_node`
    /// ([`Self::excited_load_compute_bond_cte`]).
    ///
    /// A rigid constraint `r` (`rigid` is `Some(r)`) has its own `move_compute_gnode` (0x49a4a0,
    /// [`Self::excited_move_rigid_compute_gnode`]) and `load_bond_data` (0x49a1a0): the same loads with its count
    /// +444, then the rigid supports of the kind 512 (named stops) and the root of the type 0 (the byte +452).
    ///
    /// # Panics
    ///
    /// For the modes 4 and 5 and the named stops of the rigid constraint (task K.5), and for the errors of
    /// `relative_alignment`.
    pub(super) fn excited_load_bond_equivalence(
        &mut self,
        x: &Excited,
        st: &mut ComputeState,
        e: &mut EquivalenceConstraint,
        rigid: Option<i32>,
    ) -> bool {
        if e.compute_g != st.node {
            let moved = if rigid.is_some() {
                self.excited_move_rigid_compute_gnode(x, e, st.node)
            } else {
                self.excited_move_compute_gnode(x, e, st.node)
            };
            if !moved {
                return false;
            }
        }
        if matches!(x.mode, 4 | 5) {
            core_stop("slot 28 of the copy of load_bond in the modes 4 and 5", 0x49_fc20);
        }
        let f = e.support_g;
        if self.g_nodes[f].fixed.0 != 0 || self.g_nodes[f].flags & G_MOVE_TRANSFORM != 0 {
            self.add_moving_gnode(st.p, &mut st.moving, f);
        }
        let mut b = self.cte_load_bond_data(e);
        if let Some(n) = rigid {
            b.n_constraints = n;
            let kind = |c: Id<TypeClass>| self.type_classes.classes[c].kind();
            if (kind(e.support_class) == GComp::POSITION && b.gm_type_f().0 == 3)
                || (kind(e.compute_class) == GComp::POSITION && b.moving_kind.0 == 3)
            {
                core_stop(
                    "the ellipse supports of DCM2_cte_rigid_constraint::load_bond_data",
                    0x49_a1a0,
                );
            }
            if e.kind == 0 {
                core_stop(
                    "calculate_and_set_root of a DCM2_cte_rigid_constraint of the type 0",
                    0x49_a780,
                );
            }
        }
        b.load_geom(st.copies[0], true);
        st.bonds.push(b);
        st.hs.push(None);
        true
    }

    /// `DCM2_cte_rigid_constraint::move_compute_gnode(N)` (slot 46, 0x49a4a0) of the rigid constraint with the nodes
    /// and the value `e`. The result is `false` for the result 0. O(1).
    ///
    /// With the byte +440 (the types 0 and 6) the compute type node becomes the type node of N for the kind of the
    /// compute class, and the result is 1. Else the type 4 reads `relative_alignment(N, support g node)`: ALIGN (2)
    /// gives the value 0, ANTI_ALIGN (3) gives π, and each other alignment gives 0 with no change. The types 1 and 5
    /// give the value `DCM2_geometry::measured_angle` of the geometries of N and of the support g node. Then the
    /// compute type node becomes the type node of N for the component 1, and the result is 1.
    ///
    /// # Panics
    ///
    /// For a node N with no class, and for the errors of `relative_alignment`.
    fn excited_move_rigid_compute_gnode(&self, x: &Excited, e: &mut EquivalenceConstraint, n: Id<GNode>) -> bool {
        let comp = if matches!(e.kind, 0 | 6) {
            self.type_classes.classes[e.compute_class].kind()
        } else {
            if e.kind == 4 {
                let p = self.partition_of(n);
                let alignment = self
                    .relative_alignment(p, x.tt, n, e.support_g)
                    .unwrap_or_else(|reason| panic!("{reason} in move_compute_gnode (0x49a4a0)"));
                e.value = match alignment {
                    ALIGN => 0.0,
                    ANTI_ALIGN => PI,
                    _ => return false,
                };
            } else if e.kind & !4 == 1 {
                e.value = self.measured_angle(n, e.support_g);
            }
            GComp::DIRECTION
        };
        e.compute_g = n;
        e.compute_class = self
            .type_classes
            .type_class(n, comp, x.tt)
            .expect("move_compute_gnode (0x49a4a0) reads the type node of N");
        true
    }

    /// `DCM2_cte_equivalence_constraint::move_compute_gnode(N)` (slot 46, 0x49a0c0) of `e` to the node `n`. The
    /// result is `false` for the result 0. O(1).
    ///
    /// With k the kind of the compute class (slot 34): for k = 1, `relative_alignment(N, support g node)` gives the
    /// value (+432): ALIGN (2) gives 0, ANTI_ALIGN (3) gives π, and each other alignment gives 0 with no change. Then
    /// the compute type node (+408) becomes the type node of N for k (slot 333), thus the compute g node is N and the
    /// compute class is the class of that node.
    ///
    /// # Panics
    ///
    /// For a node N with no class for k, and for the errors of `relative_alignment`.
    fn excited_move_compute_gnode(&self, x: &Excited, e: &mut EquivalenceConstraint, n: Id<GNode>) -> bool {
        let kind = self.type_classes.classes[e.compute_class].kind();
        if kind == GComp::DIRECTION {
            let p = self.partition_of(n);
            let alignment = self
                .relative_alignment(p, x.tt, n, e.support_g)
                .unwrap_or_else(|reason| panic!("{reason} in move_compute_gnode (0x49a0c0)"));
            e.value = match alignment {
                ALIGN => 0.0,
                ANTI_ALIGN => PI,
                _ => return false,
            };
        }
        e.compute_g = n;
        e.compute_class = self
            .type_classes
            .type_class(n, kind, x.tt)
            .expect("move_compute_gnode (0x49a0c0) reads the type node of N for the kind of the compute class");
        true
    }

    /// `DCM2_cte_constraint::load_bond_data()` (slot 27, 0x4993c0) of the equivalence constraint `e`: its bond data
    /// (+72, made by `DCM2_bond_data()` in the constructor 0x4a9140). O(1).
    ///
    /// `load_geom(compute geometry, false)` (slot 35) and `load_geom_f(support geometry)` (slot 37). The type (+92) is
    /// slot 31, the value (+64) and the effective value (+72) are slot 32, the bytes +40 and +88 are 1, and the count
    /// +124 is slot 42 (`n_constraints`, 0x499aa0). A compute class of the kind 512 sets the byte +129, which the
    /// constructor already sets. The constructor writes each other field, and no function writes them later.
    fn cte_load_bond_data(&self, e: &EquivalenceConstraint) -> BondData<'static> {
        let mut b = BondData::empty(self.bond_globals());
        b.load_geom(
            self.bond_geometry(e.compute_g)
                .detached("load_bond_data of DCM2_cte_constraint", 0x49_93c0, "K.5"),
            false,
        );
        b.load_geom_f(self.bond_geometry(e.support_g).detached(
            "load_bond_data of DCM2_cte_constraint",
            0x49_93c0,
            "K.5",
        ));
        b.kind = ConstraintKind(e.kind);
        b.value = e.value;
        b.order = true;
        b.effective_value = e.value;
        b.value_valid = true;
        b.n_constraints = equivalence_n_constraints(e.kind);
        if self.type_classes.classes[e.compute_class].kind() == GComp::POSITION {
            b.to_centre = true;
        }
        b
    }

    /// The geometry solver (+14016) of `st`: its bonds, the geometry, the byte +1656, and the root. O(n) in the bonds.
    pub(super) fn excited_solver_of(st: &ComputeState) -> GeometrySolver<'static> {
        let mut solver = GeometrySolver::new(st.bonds.clone());
        solver.translate_only = false;
        if let Some(g) = &st.geometry {
            solver.set_geometry(SolverGeometry::Other(Box::new(*g)));
        }
        solver.apply = st.apply;
        solver.root = st.root;
        solver
    }

    /// `DCM2_geometry_solver::root()` of the solver of `st` in the temporary view model mode 0 (the state 11). The
    /// root function writes the dimension data of the d nodes, which the bonds share: the port writes the data of each
    /// bond back. The result goes to [`ComputeState::root`]. O(n) in the bonds, plus the root.
    pub(super) fn excited_compute_root(&mut self, st: &mut ComputeState) -> i32 {
        let mut solver = Self::excited_solver_of(st);
        let old = self.globals.apply_state;
        self.globals.apply_state = view_state(ViewModelMode(0), old, false, 0);
        let root = solver.root();
        self.globals.apply_state = old;
        for (&h, b) in st.hs.iter().zip(&solver.bonds) {
            if let Some(h) = h {
                self.store_bond_roots(h, b.dimension);
            }
        }
        st.bonds = solver.bonds;
        st.root = root;
        root
    }

    /// `clean_up_compute` (0x4a1ce0): the moved g nodes get their transforms again (slot 342, from the newest), and
    /// each record of `load_bond` (from the newest) clears the given bit (bit 0 of +36) of the two dimension ends
    /// (`reset_given`) and writes its bit 0x10 back. The list of the moved h nodes is empty in the port. O(n).
    pub(super) fn excited_clean_up_compute(&mut self, st: &mut ComputeState) {
        while let Some(m) = st.moving.pop() {
            let geometry = self.geometry_mut(m.node);
            geometry.slots = m.slots;
            geometry.inversion_376 = m.inversion;
        }
        while let Some((d, bit)) = st.records.pop() {
            let data = &mut self.d_nodes[d].data;
            for end in data.parameters.iter_mut().flatten() {
                end.mask &= !1;
            }
            for end in data.vectors.iter_mut().flatten() {
                end.mask &= !1;
            }
            data.flags = (data.flags & !MEASURED_SIDE) | if bit { MEASURED_SIDE } else { 0 };
        }
    }

    /// `transform_supports(item, i)` (0x4a0d10) of the item `item` for the copy `i`: for a d node with no star (slot
    /// 324), `transform_node` ([`Self::excited_transform_node`]) of the partner node of the bond and the class of the
    /// partner item. O(1) plus the move.
    ///
    /// # Panics
    ///
    /// For a star d node (task K.5), and for the panics of [`Self::excited_transform_node`].
    pub(super) fn excited_transform_supports(&mut self, item: Id<TcItem>, i: usize) -> bool {
        let h = self.type_classes.items[item].bond;
        if self.star_of_d(self.bonds[h].d_node).is_some() {
            core_stop("transform_supports of a star d node", 0x4a_0d10);
        }
        let partner = self.partner(h);
        let class = self.excited_partner_class(item);
        self.excited_transform_node(partner, Some(class), i)
    }

    /// `load_bond_values(h, b, comp)` (0x4a0a30) of the bond `h` into the bond data `b`. O(1).
    ///
    /// 1. v is 0.0 for a SYMMETRIC d node, else the value of `b` (+64).
    /// 2. The moved h nodes of the object (+19136) are empty (`add_moving_hnode` is a named stop), thus the two ends of
    ///    slot 156 are null. If `applies_to(h)` is not the component of the g node of `h`, the end of `h` is
    ///    `original_geometry_node(h)` (the initial g node).
    /// 3. A SYMMETRIC d node gives `b` the value v (+64 and +72) and the result 1 (+88). Each other d node gives slot
    ///    156 (`effective_value`): the value goes to +64 and +72, and the result to +88. The result becomes 1 if the
    ///    class of the equal size of d (slot 77) is flagged (+2168 or +3264).
    /// 4. A geometry that moves with a type bit of 0x404 (a circle) gives +80 the solved value (slot 95), and +64 too
    ///    if the byte +129 is clear.
    /// 5. An ANGLE or a PERPENDICULAR (the type and not 4 is 1) on a moved bond (`DCM2_h_node::moved`) whose initial
    ///    node is anti-aligned (`relative_alignment` 3) to the g node of `h` gets the value `map_into_range(v + π, 0,
    ///    2π)`.
    ///
    /// # Panics
    ///
    /// For an end that is not the end of the d node (the original geometry node of a moved bond in slot 156), and for
    /// the errors of `relative_alignment`.
    pub(super) fn excited_load_bond_values(&self, x: &Excited, h: Id<Bond>, b: &mut BondData<'static>) {
        let d = self.bonds[h].d_node;
        let g = self.bonds[h].g_node;
        let kind = self.d_nodes[d].kind.0;
        let initial = self.initial_g_node(h);
        if self.applies_to(h) != GComp::of_kind(self.geometry(g).kind) && initial != g {
            core_stop(
                "slot 156 of load_bond_values with the original geometry node of a moved bond",
                0x4a_0a30,
            );
        }
        if kind == SYMMETRIC {
            b.value = 0.0;
            b.effective_value = 0.0;
            b.value_valid = true;
        } else {
            let (ok, v) = self.d_effective_value(d);
            let tt = x.tt;
            let flagged_size = self
                .equal_size_of_d(d)
                .and_then(|size| self.type_classes.type_class(size, GComp::SCALAR, tt))
                .is_some_and(|t| x.flagged(Some(t)));
            b.value_valid = ok || flagged_size;
            b.value = v;
            b.effective_value = v;
        }
        if self.geometry(g).type_bit & SOLVED_VALUE_TYPES != 0 {
            let s = self.solved_value(d);
            b.solved_value = s;
            if !b.to_centre {
                b.value = s;
            }
        } else if kind == SYMMETRIC {
            return;
        }
        if kind & !4 == ANGLE && initial != g {
            let p = self.partition_of(g);
            let alignment = self
                .relative_alignment(p, x.tt, initial, g)
                .unwrap_or_else(|reason| panic!("{reason} in load_bond_values (0x4a0a30)"));
            if alignment == ANTI_ALIGN {
                b.value = map_into_range(b.value + PI, 0.0, TAU);
            }
        }
    }

    /// `DCM2_gm_jiggle(copy, 0.8, 1.0, true, zero_offsets)` (0x5c25c0) of a copy of the node `node`: the transform of
    /// `make_transform4(0.8)` goes into the slot of the apply state, unless "use best code" (manager globals +19) is
    /// set and the type bit of the geometry has a bit of 0xF0000. O(1).
    ///
    /// A circle copy (the type 2) then gets the offset 1 `(r + o1) − r` in the slot of the apply state, with r the
    /// radius of the copy (slot 54, read two times after the transform) and o1 the first offset of
    /// `make_transform4` (0 with `zero_offsets`), as [`System::gm_jiggle`] does for a g node.
    ///
    /// # Panics
    ///
    /// For a geometry of another type than a point, a line, and a circle (the other offsets): task K.5.
    fn excited_jiggle_copy(&self, copy: &mut BondGeometry<'static>, node: Id<GNode>, zero_offsets: bool) {
        let geometry = self.geometry(node);
        if !matches!(geometry.kind.0, 0..=2) {
            core_stop(
                &format!("DCM2_gm_jiggle of a copy of the geometry type {}", geometry.kind.0),
                0x5c_25c0,
            );
        }
        let mut generator = PerturbationGenerator::new(&self.globals, 1.0, true);
        if let Some(b) = generator.model_box
            && b.count > 1
            && b.diagonal() > generator.linear
        {
            generator.model_box_rule = true;
        }
        let (t, offset_1, _) = generator.make_transform4(COPY_JIGGLE_FACTOR);
        let offset_1 = if zero_offsets { 0.0 } else { offset_1 };
        let view = self.bond_globals().view;
        if !self.globals.use_best_code || geometry.type_bit & BEST_CODE_TYPES == 0 {
            copy.apply_transform(&t, &view);
        }
        if geometry.kind == GeometryKind::CIRCLE {
            let sum = copy.radius(&view) + offset_1;
            let delta = sum - copy.radius(&view);
            let k = self.globals.apply_state.slot();
            then_offset_1_of(&mut copy.slots.slots[k], delta, self.globals.resolutions.relative);
        }
    }

    /// `LABEL_6` of `load_compute_bond` (0x4a1380 and 0x4a1630) with the byte +14010 and `last`: the copy `i` of `st`
    /// gets `reset_original(copy 0)` (an exact copy of the node of the compute), `DCM2_gm_jiggle(copy, 0.8, 1.0, true,
    /// internal_dof(g) == 0)` ([`Self::excited_jiggle_copy`]), and `set_internal_freedoms(g, i)`
    /// ([`Self::excited_set_internal_freedoms`]). O(1).
    fn excited_jiggle_copy_of(&mut self, x: &Excited, st: &mut ComputeState, i: usize, g: Id<GNode>) {
        let mut copy = self.excited_copy(st.node);
        let zero_offsets = self.excited_internal_dof(g) == 0;
        self.excited_jiggle_copy(&mut copy, st.node, zero_offsets);
        st.copies[i] = copy;
        self.excited_set_internal_freedoms(x, st, g, i);
    }

    /// `set_internal_freedoms(g, i)` (0x4a1250): with C the class of `g` for its own component (slot 334 with
    /// `g_comp`), each internal freedom j < `internal_dof(g)` whose `internal_fc_state(C, internal_freedom_type(j),
    /// &v)` ([`Self::excited_internal_fc_values`]) is 2 or 3 gets `add_moving_gnode(g)` and
    /// `set_internal_freedom_value(j, v)` of `g` ([`Self::excited_set_internal_freedom`]), with v the value `i` (the
    /// state 2) or the value 0 (the state 3). Then the copy `i` gets the value `i` (the state 2), or each copy k gets
    /// the value k (the state 3). Each other state has no effect. O(1).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::excited_internal_fc_values`] and [`Self::excited_set_internal_freedom`].
    fn excited_set_internal_freedoms(&mut self, x: &Excited, st: &mut ComputeState, g: Id<GNode>, i: usize) {
        let kind = self.geometry(g).kind;
        let Some(class) = self.type_classes.type_class(g, GComp::of_kind(kind), x.tt) else {
            return;
        };
        let mut j = 0;
        while j < self.excited_internal_dof(g) {
            let dim = super::defined::internal_freedom_type(kind.0, j);
            let (state, values) = self.excited_internal_fc_values(x, class, dim);
            if matches!(state, 2 | 3) {
                self.add_moving_gnode(st.p, &mut st.moving, g);
                let own = if state == 2 { values[i] } else { values[0] };
                let view = self.bond_globals().view;
                let k = self.globals.apply_state.slot();
                let epsilon = self.globals.resolutions.relative;
                let mut geometry = self.bond_geometry(g).detached(
                    "set_internal_freedom_value of set_internal_freedoms",
                    0x4a_1250,
                    "K.5",
                );
                excited_set_internal_freedom(&mut geometry, j, own, &view, k, epsilon);
                self.geometry_mut(g).slots.slots[k] = geometry.slots.slots[k];
                // The solver of a class with internal freedoms keeps a pointer to the geometry of the node of the
                // compute (`set_geometry` of `make_geometry_solver`), thus it reads the moved geometry.
                if g == st.node && st.geometry.is_some() {
                    st.geometry = Some(self.bond_geometry(g).detached(
                        "make_geometry_solver of DCM2_constrained_to_excited",
                        0x49_f290,
                        "K.5",
                    ));
                }
                if state == 2 {
                    excited_set_internal_freedom(&mut st.copies[i], j, values[i], &view, k, epsilon);
                } else {
                    for (copy, v) in st.copies.iter_mut().zip(values) {
                        excited_set_internal_freedom(copy, j, v, &view, k, epsilon);
                    }
                }
            }
            j += 1;
        }
    }

    /// `DCM2_g_node::internal_dof()` (0x591a60): the internal freedoms of `g`. O(1), or O(m) for a member of a set.
    ///
    /// The table `CSWTCH_160` (0xb97c60) for the geometry types 2 thru 25 gives the count: 1 for a circle (2), the
    /// types 7, 8, 18, and 19, 2 for an ellipse (3) and the types 9 and 25, and 0 for each other type. A count of 0
    /// or an unmovable node (slot 94 with null, [`Self::unmovable`]) gives 0. Then the set of `g` (`my_set(false)`):
    /// no set gives the count, a set of the type 8 gives 0 for the count 1, and a set of the type 10 gives 0.
    pub(super) fn excited_internal_dof(&self, g: Id<GNode>) -> i32 {
        let kind = self.geometry(g).kind.0;
        let count = kind
            .checked_sub(2)
            .and_then(|i| usize::try_from(i).ok())
            .and_then(|i| INTERNAL_DOF.get(i).copied())
            .unwrap_or(0);
        if count == 0 || self.unmovable(g) {
            return 0;
        }
        match self.my_set(g).map(|s| self.geometry(s).kind.0) {
            Some(8) if count == 1 => 0,
            Some(10) => 0,
            _ => count,
        }
    }

    /// `load_compute_bond(index, item, i, comp, last)` (0x4a1380) of the tch item `item` into the bond `index` of
    /// `st`, for the copy `i`. The result is `false` for the result 0. O(1) plus the moves.
    ///
    /// 1. `transform_supports(item, i)` ([`Self::excited_transform_supports`]): `false` gives `false`.
    /// 2. `DCM2_cte_prepare_root(d, b +8, mode)` ([`Self::cte_prepare_root`]).
    /// 3. `DCM2_cte_prepare_value`: a d node with a variable or an equal distance is a named stop. A d node with a
    ///    non-rigid value (slot 145) gives `set_value` 0 (the object +32 of the analysis is null): the prepared roots
    ///    come back, and the result is `false`.
    /// 4. `load_bond_values` ([`Self::excited_load_bond_values`]), then the bond +44 gets `circle_root(1)` of d, and
    ///    the prepared roots come back.
    /// 5. The copy 0 goes into the bond (`load_geom(copy, true)`). Another copy: in `solve_stack` with the modes 4
    ///    and 5, slot 28 of the copy (a named stop). Else with the byte +14010 and `last`: the copy gets
    ///    `reset_original(copy 0)` (an exact copy of the node), `DCM2_gm_jiggle(copy, 0.8, 1.0, true, z)` with z the
    ///    test `internal_dof(N) == 0` of the g node N of the bond ([`Self::excited_jiggle_copy`]), and
    ///    `set_internal_freedoms(N, i)` (no effect for no internal freedom). Then the copy goes into the bond.
    ///
    /// # Panics
    ///
    /// For the named stops above, for an inverted copy (`DCM2_dynamic_root_update`), and for the panics of the
    /// callees.
    fn excited_load_compute_bond_tch(
        &mut self,
        x: &Excited,
        st: &mut ComputeState,
        index: usize,
        item: Id<TcItem>,
        i: usize,
        last: bool,
    ) -> bool {
        if !self.excited_transform_supports(item, i) {
            return false;
        }
        let h = self.type_classes.items[item].bond;
        let d = self.bonds[h].d_node;
        if self.geometry(st.node).inverted() {
            core_stop(
                "DCM2_dynamic_root_update of an inverted copy in DCM2_cte_prepare_root",
                0x4a_0270,
            );
        }
        let kept = self.cte_prepare_root(x, d);
        if self.variable_of_dimension(d).is_some() {
            core_stop(
                "DCM2_cte_prepare_value::set_value of a variable in load_compute_bond",
                0x49_ff60,
            );
        }
        if self.excited_equal_dist(d).is_some() {
            core_stop(
                "DCM2_cte_prepare_value::set_value of an equal distance in load_compute_bond",
                0x4a_0030,
            );
        }
        if self.non_rigid_value(d) {
            if let Some(roots) = kept {
                self.restore_roots(&roots);
            }
            return false;
        }
        let mut b = st.bonds[index];
        self.excited_load_bond_values(x, h, &mut b);
        b.root_argument = self.d_nodes[d].circle_roots[1];
        if let Some(roots) = kept {
            self.restore_roots(&roots);
        }
        if i != 0 {
            if x.solving_stack {
                if matches!(x.mode, 4 | 5) {
                    core_stop(
                        "slot 28 of the copy of load_compute_bond in the modes 4 and 5",
                        0x4a_1380,
                    );
                }
            } else if x.jiggle_copies && last {
                let g = self.bonds[h].g_node;
                self.excited_jiggle_copy_of(x, st, i, g);
            }
        }
        b.load_geom(st.copies[i], true);
        st.bonds[index] = b;
        true
    }

    /// `load_compute_bond(index, k, i, comp, last)` (0x4a1630) of the constraint `k` into the bond `index` of `st`,
    /// for the copy `i`. The result is `false` for the result 0. O(1) plus the moves.
    ///
    /// 1. A tch constraint (slot 28): `transform_supports(item, i)` ([`Self::excited_transform_supports`]): `false`
    ///    gives `false`. An equivalence constraint: [`Self::excited_load_compute_support`], then step 5.
    /// 2. The types 47 and 48 (a named stop). `DCM2_cte_prepare_root(d, b +8, mode)` ([`Self::cte_prepare_root`]).
    /// 3. `DCM2_cte_prepare_value`: a d node with a variable or an equal distance is a named stop. A d node with a
    ///    non-rigid value (slot 145) gives `set_value` 0: the prepared roots come back, and the result is `false`.
    /// 4. `load_bond_values` ([`Self::excited_load_bond_values`]), then the bond +44 gets `circle_root(1)` of d, and
    ///    the prepared roots come back.
    /// 5. `LABEL_6`: with the byte +14010 and `last`, the copy `i` gets `reset_original(copy 0)` (an exact copy of the
    ///    node), `DCM2_gm_jiggle(copy, 0.8, 1.0, true, z)` with z the test `internal_dof(N) == 0` of the compute g node
    ///    N (slot 35) ([`Self::excited_jiggle_copy`]), and `set_internal_freedoms(N, i)` (no effect for no internal
    ///    freedom). Else in `solve_stack` with the modes 4 and 5, slot 28 of the copy (a named stop). Then the copy
    ///    goes into the bond (`load_geom(copy, true)`).
    ///
    /// # Panics
    ///
    /// For an h constraint (task K.5), for the named stops above, for an inverted copy (`DCM2_dynamic_root_update`),
    /// and for the panics of the callees.
    pub(super) fn excited_load_compute_bond_cte(
        &mut self,
        x: &Excited,
        st: &mut ComputeState,
        index: usize,
        k: CteConstraint,
        i: usize,
        last: bool,
    ) -> bool {
        let mut b = st.bonds[index];
        let loaded = match k {
            CteConstraint::Tch(item) => self.excited_load_compute_values_tch(x, st, item, i, &mut b),
            CteConstraint::Equivalence(e) | CteConstraint::Rigid(RigidConstraint { base: e, .. }) => {
                self.excited_load_compute_support(&e, i, &mut b)
            }
            CteConstraint::H(_) => core_stop("load_compute_bond of an h constraint", 0x4a_1630),
        };
        if !loaded {
            return false;
        }
        if x.jiggle_copies && last {
            let g = self.cte_compute_gnode(k);
            self.excited_jiggle_copy_of(x, st, i, g);
        } else if x.solving_stack && matches!(x.mode, 4 | 5) {
            core_stop(
                "slot 28 of the copy of load_compute_bond in the modes 4 and 5",
                0x4a_1630,
            );
        }
        b.load_geom(st.copies[i], true);
        st.bonds[index] = b;
        true
    }

    /// The part of `load_compute_bond` (0x4a1630) for a constraint with no tch node (slot 28) and no d node (slot
    /// 30): an equivalence constraint `e` for the copy `i`. The result is `false` for the result 0. O(1) plus the move.
    ///
    /// `transform_node` of the support g node (slot 37) and its class (slot 36): `false` gives `false`. The support2
    /// class (slot 38) of an equivalence constraint is null. The bond has the partner of `load_bond_data`, thus the
    /// loads of the rigid support (`load_gm_direction_f` of the kind 1, `load_gm_value_f` of the kind 512, else the
    /// warning "Missing cte rigid support") do not occur. The bond keeps a pointer to the support geometry in the
    /// original: the port reads the moved geometry again (`load_geom_f`).
    fn excited_load_compute_support(&mut self, e: &EquivalenceConstraint, i: usize, b: &mut BondData<'static>) -> bool {
        if !self.excited_transform_node(e.support_g, Some(e.support_class), i) {
            return false;
        }
        b.load_geom_f(self.bond_geometry(e.support_g).detached(
            "load_compute_bond of DCM2_cte_constraint",
            0x4a_1630,
            "K.5",
        ));
        true
    }

    /// The part of `load_compute_bond` (0x4a1630) for a tch constraint of the item `item` for the copy `i`, up to
    /// `LABEL_6`: the steps 1 thru 4 of [`Self::excited_load_compute_bond_cte`] into the bond `b`. The result is
    /// `false` for the result 0. O(1) plus the moves.
    fn excited_load_compute_values_tch(
        &mut self,
        x: &Excited,
        st: &ComputeState,
        item: Id<TcItem>,
        i: usize,
        b: &mut BondData<'static>,
    ) -> bool {
        if !self.excited_transform_supports(item, i) {
            return false;
        }
        let h = self.type_classes.items[item].bond;
        let d = self.bonds[h].d_node;
        if matches!(self.d_nodes[d].kind.0, 47 | 48) {
            core_stop("the types 47 and 48 of load_compute_bond", 0x4a_1630);
        }
        if self.geometry(st.node).inverted() {
            core_stop(
                "DCM2_dynamic_root_update of an inverted copy in DCM2_cte_prepare_root",
                0x4a_0270,
            );
        }
        let kept = self.cte_prepare_root(x, d);
        if self.variable_of_dimension(d).is_some() {
            core_stop(
                "DCM2_cte_prepare_value::set_value of a variable in load_compute_bond",
                0x49_ff60,
            );
        }
        if self.excited_equal_dist(d).is_some() {
            core_stop(
                "DCM2_cte_prepare_value::set_value of an equal distance in load_compute_bond",
                0x4a_0030,
            );
        }
        if self.non_rigid_value(d) {
            if let Some(roots) = kept {
                self.restore_roots(&roots);
            }
            return false;
        }
        self.excited_load_bond_values(x, h, b);
        b.root_argument = self.d_nodes[d].circle_roots[1];
        if let Some(roots) = kept {
            self.restore_roots(&roots);
        }
        true
    }

    /// `prepare_for_compute(c, S, i, N, comp, last)` (0x4a2c50) of the loaded constraints `loaded` (each with its
    /// bond index, from the newest) for the copy `i`. The result is `false` at the first `load_compute_bond` of 0.
    /// O(n) in the constraints.
    ///
    /// # Panics
    ///
    /// For a class with an excited internal freedom (`intf_excited`: `add_moving_gnode` and `set_internal_freedoms`,
    /// task K.5), and for the panics of [`Self::excited_load_compute_bond_cte`].
    pub(super) fn excited_prepare_for_compute(
        &mut self,
        x: &mut Excited,
        st: &mut ComputeState,
        c: Id<TypeClass>,
        loaded: &[(usize, CteConstraint)],
        i: usize,
        last: bool,
    ) -> bool {
        if self.excited_intf_excited(x, c) {
            core_stop(
                "add_moving_gnode and set_internal_freedoms of prepare_for_compute",
                0x4a_2c50,
            );
        }
        loaded
            .iter()
            .all(|&(index, k)| self.excited_load_compute_bond_cte(x, st, index, k, i, last))
    }

    /// `compute(i, N, S)` (0x4a2250) of the solver of `st` for the copy `i`, with the node N of the compute and the
    /// constraints `s` (from the newest). The result is `true` if the construction does not fail. O(n) in the
    /// constraints.
    ///
    /// The solver constructs T from the identity, and the byte +17040 + i gets 0. A construction that does not fail
    /// gives the copy T (`apply_transform(T, false)`), and outside `solve_stack` each constraint gets slot 47
    /// (`store_help_data(i)`, 0x499dd0). A failed construction of a circle N (the types 2 and 12) with the byte +1656
    /// clear tries `DCM2_invert_circle` (a named stop). Else the result is `false`.
    ///
    /// `store_help_data` of a tch constraint with no star keeps a help point of the dimension data (`enquire_help_point`
    /// of one end) in the partner item (`DCM2_tc_h_node::store_help_point`). The port keeps no help point: a d node
    /// with a help point on an end is a named stop, and each other d node keeps nothing.
    ///
    /// # Panics
    ///
    /// For an inverted copy (`toggle_inversion_flag`), for `DCM2_invert_circle`, and for a help point (task K.5).
    pub(super) fn excited_compute_copy_of_stack(
        &mut self,
        x: &Excited,
        st: &mut ComputeState,
        i: usize,
        s: &[CteConstraint],
    ) -> bool {
        let mut t = Transform2d::IDENTITY;
        let status = Self::excited_solver_of(st).compute(&mut t);
        if status == TStatus::Failed {
            if matches!(self.geometry(st.node).kind.0, 2 | 12) && !st.apply {
                core_stop("DCM2_invert_circle of a failed compute", 0x4a_2250);
            }
            return false;
        }
        if self.geometry(st.node).inverted() {
            core_stop("toggle_inversion_flag of an inverted copy in compute", 0x4a_2250);
        }
        let view = self.bond_globals().view;
        st.copies[i].apply_transform(&t, &view);
        if !x.solving_stack {
            for &k in s.iter().rev() {
                // The equivalence and the h constraints have the empty base `store_help_data` (0x4bb5d0).
                let CteConstraint::Tch(item) = k else {
                    continue;
                };
                let h = self.type_classes.items[item].bond;
                let d = self.bonds[h].d_node;
                let ends = self.d_nodes[d].bonds.map(|e| self.bonds[e].g_node);
                if self.star_of_d(d).is_none() && ends.iter().any(|&g| self.d_help_point_on(d, g)) {
                    core_stop("DCM2_tc_h_node::store_help_point of store_help_data", 0x49_9dd0);
                }
            }
        }
        true
    }

    /// `compute(i, null, null)` (0x4a2250) of the solver of `st` for the copy `i`: the solver constructs T from the
    /// identity (`DCM2_geometry_solver::compute`), the byte +17040 + i gets 0, and a construction that does not fail
    /// gives the copy T (`apply_transform(T, false)`) and the result `true`. With no node and no stack, a failed
    /// construction gives `false`. O(n) in the bonds.
    ///
    /// # Panics
    ///
    /// For an inverted copy (`toggle_inversion_flag`, task K.5).
    fn excited_compute_copy(&mut self, st: &mut ComputeState, i: usize) -> bool {
        let mut t = Transform2d::IDENTITY;
        let status = Self::excited_solver_of(st).compute(&mut t);
        if status == TStatus::Failed {
            return false;
        }
        if self.geometry(st.node).inverted() {
            core_stop("toggle_inversion_flag of an inverted copy in compute", 0x4a_2250);
        }
        let view = self.bond_globals().view;
        st.copies[i].apply_transform(&t, &view);
        true
    }

    /// `DCM2_constrained_to_excited::compute(item)` (0x4a25c0) of the tch item `item`. The result is the three solved
    /// copies of the g node N of the bond of the item, or `None` for the result 0. O(1) plus the solves.
    ///
    /// 1. `currently_regenerating(N)` (0x795300): a node with a dependence is a named stop.
    /// 2. `init_compute(N)` and `make_geometry_solver(1, N, C)` with C the class of the item
    ///    ([`Self::excited_init_compute`]). k is the kind of C.
    /// 3. `load_bond(h)` ([`Self::excited_load_bond_h`]), and the root in the view model mode 0
    ///    ([`Self::excited_compute_root`]).
    /// 4. With a root of 0 or more: `load_compute_bond(0, item, 0, k, false)`
    ///    ([`Self::excited_load_compute_bond_tch`]), then `s_index(false)` of the solver. The case 1 (no value)
    ///    becomes the value 0.3. A value less than 0.1 gives 0 (`comisd 0.1, v` with `ja`: a NaN continues).
    /// 5. For i = 0, 1, 2: `load_compute_bond(0, item, i, k, true)` (0 ends the loop with the result 0), then
    ///    `compute(i, null, null)` ([`Self::excited_compute_copy`]). A failed compute writes 1 into the byte
    ///    +13977 + i (a stop of the analysis) and ends with 0. After the copy 2, the result is 1.
    /// 6. `clean_up_compute` ([`Self::excited_clean_up_compute`]).
    ///
    /// # Panics
    ///
    /// For the named stops of the callees.
    fn excited_compute_tch(&mut self, x: &mut Excited, item: Id<TcItem>) -> Option<[BondGeometry<'static>; 3]> {
        let h = self.type_classes.items[item].bond;
        let node = self.bonds[h].g_node;
        for b in self.active_bonds(node) {
            if super::REGENERATING_TYPES.contains(&self.d_nodes[self.bonds[b].d_node].kind.0) {
                core_stop("DCM2_g_node::currently_regenerating of a dependence", 0x79_5300);
            }
        }
        let c = self.type_classes.items[item].class;
        let mut st = self.excited_init_compute(x, c, node);
        self.excited_load_bond_h(x, &mut st, h);
        let root = self.excited_compute_root(&mut st);
        let solved = root >= 0 && self.excited_compute_tch_loaded(x, &mut st, item);
        self.excited_clean_up_compute(&mut st);
        solved.then_some(st.copies)
    }

    /// The steps 4 and 5 of [`Self::excited_compute_tch`]. O(1) plus the solves.
    fn excited_compute_tch_loaded(&mut self, x: &mut Excited, st: &mut ComputeState, item: Id<TcItem>) -> bool {
        if !self.excited_load_compute_bond_tch(x, st, 0, item, 0, false) {
            return false;
        }
        let mut s = Self::excited_solver_of(st).s_index(false);
        if s.case == SIndexCase::NO_VALUE {
            s.define_from_single_double(NO_VALUE_S_INDEX);
        }
        if !(s.case.has_value() && jbe(COMPUTE_S_INDEX, s.value)) {
            return false;
        }
        for i in 0..3 {
            if !self.excited_load_compute_bond_tch(x, st, 0, item, i, true) {
                return false;
            }
            if !self.excited_compute_copy(st, i) {
                x.stops[1 + i] = true;
                return false;
            }
        }
        true
    }

    /// `solve_from_angle(item, Q, &class)` (0x4ae7c0) of the tch item `item` of an ANGLE, with Q the class of the
    /// partner item. The result is 3 with the class Q, or 0. O(1) plus the solves.
    ///
    /// 1. +13992 gets Q, +14000 the g node of the partner item, and +20232 null. A class C of the item with a
    ///    contradiction gives 0. +20232 gets the constrained freedom of C.
    /// 2. `compute(partner item)` ([`Self::excited_compute_tch`]): 0 gives 0.
    /// 3. The byte +14010 gets 0, or with C in the flagged nodes +2200 the negation of `exciting_value(d)`.
    /// 4. `solve(null)` ([`Self::excited_solve`]): a result other than 1 gives 0. Else the result is 3 with Q.
    ///
    /// # Panics
    ///
    /// For the panics of the callees.
    fn excited_solve_from_angle(&mut self, x: &mut Excited, item: Id<TcItem>, q: Option<Id<TypeClass>>) -> i32 {
        let partner = self.type_classes.items[item]
            .partner
            .expect("solve_from_angle (0x4ae7c0) reads the partner item (+80)");
        let partner_node = self.bonds[self.type_classes.items[partner].bond].g_node;
        x.solve_class = q;
        x.solve_node = Some(partner_node);
        x.end_state = None;
        let c = self.type_classes.items[item].class;
        if self.type_classes.classes[c].includes_contradiction() {
            return 0;
        }
        x.end_state = self.type_classes.classes[c]
            .constrained_geometry
            .map(|_| self.type_classes.classes[c].state);
        let Some(copies) = self.excited_compute_tch(x, partner) else {
            return 0;
        };
        let d = self.bonds[self.type_classes.items[item].bond].d_node;
        x.jiggle_copies = x.fixed.contains(c) && !self.excited_exciting_value(x, d, x.tt);
        let q = q.expect("solve (0x4ad790) reads the kind of the class +13992");
        let target = SolveTarget {
            class: q,
            node: partner_node,
            end_state: x.end_state,
            solving_stack: x.solving_stack,
            jiggle_copies: x.jiggle_copies,
        };
        let (result, contradiction) = self.excited_solve(&target, &copies);
        if contradiction {
            x.stops[0] = true;
        }
        if result == 1 { 3 } else { 0 }
    }

    /// The tch path of `DCM2_constrained_to_excited::solve_from_fully_defining(item, &class)` (0x4af340) outside
    /// the mode 5: the result is 0, or the result of the solve with the class that it defines. O(1) plus the solves.
    ///
    /// With C the class of the item, e = `equiv_g_comp` of C, d the d node, and Q the class of the partner item:
    ///
    /// 1. If `equivalence_constraining(d, false)` has all bits of e, the result is 0.
    /// 2. A d node of a rigid star: the star paths (a named stop).
    /// 3. If `defined_value(d)` is `false`, the result is 0.
    /// 4. An ANGLE: with the byte +14011 clear and a flagged Q, 0. Else `solve_from_angle` (0x4ae7c0).
    /// 5. e = 1024 with a line class Q (1025): `solve_from_l_l_dist` (0x4ae8b0), a named stop.
    /// 6. Else, if the offset bases of the two g nodes differ, 0. Else (with the byte +14011 clear and a flagged Q, 0)
    ///    `solve_from_offset_distance` (0x4aef70), a named stop.
    ///
    /// # Panics
    ///
    /// For the named stops above and the panics of the callees.
    fn excited_solve_from_fully_defining_tch(
        &mut self,
        x: &mut Excited,
        item: Id<TcItem>,
    ) -> (i32, Option<Id<TypeClass>>) {
        let c = self.type_classes.items[item].class;
        let e = equiv_g_comp(self.type_classes.classes[c].kind());
        let h = self.type_classes.items[item].bond;
        let d = self.bonds[h].d_node;
        let constraining = self.equivalence_constraining(d, false).map_or(0, |g| g.0);
        if e.0 & constraining == e.0 {
            return (0, None);
        }
        if self.excited_rigid_star_of_d(d).is_some() {
            core_stop("the star paths of solve_from_fully_defining", 0x4a_f340);
        }
        if !self.excited_defined_value(x, d, x.tt) {
            return (0, None);
        }
        let partner = self.type_classes.items[item]
            .partner
            .expect("solve_from_fully_defining (0x4af340) reads the partner item (+80)");
        let q = Some(self.type_classes.items[partner].class);
        let skip = |x: &Excited| !x.early_timing && x.flagged(q);
        if self.d_nodes[d].kind.0 == ANGLE {
            if skip(x) {
                return (0, None);
            }
            let result = self.excited_solve_from_angle(x, item, q);
            return (result, q.filter(|_| result == 3));
        }
        let q_kind = q.map(|q| self.type_classes.classes[q].kind());
        if e == GComp::LINE_OFFSET && q_kind == Some(GComp::LINE) {
            if skip(x) {
                return (0, None);
            }
            core_stop("solve_from_l_l_dist of solve_from_fully_defining", 0x4a_e8b0);
        }
        let own = self.offset_base(self.bonds[h].g_node);
        let other = self.offset_base(self.bonds[self.type_classes.items[partner].bond].g_node);
        if own != other || skip(x) {
            return (0, None);
        }
        core_stop("solve_from_offset_distance of solve_from_fully_defining", 0x4a_ef70)
    }

    /// `propagates_fully_defining_tch(item, &class)` (0x4afe90) of the tch item `item`. The result is 0, 1 at a stop
    /// of the analysis, 2 for a redundant bond, or 3 with the class that the bond defines. O(1) plus the solves.
    ///
    /// With e = `equiv_g_comp` of the class of the item and d the d node of its bond: a d node with a bit of e in its
    /// integer +48 gives 0. Else slot 280 of d (`rigid_star_node`, no effect), then `solve_from_fully_defining`
    /// ([`Self::excited_solve_from_fully_defining_tch`]). A stop byte (+13976 thru +13979) gives 1. The result 3 with
    /// a flagged class Q (+2168 or +3264) gives `mark_redundant(d, e)` and the result 2. Else `mark_bond_used(d, e)`,
    /// and if Q is the class of the partner item, e is not 1, and the kind of Q has the bit 0x1, the direction sub
    /// class of Q (`DCM2_type_class::type_class(1)`) that is null or not flagged gives `mark_bond_used(d, 1)`.
    ///
    /// # Panics
    ///
    /// For the panics of the callees.
    pub(super) fn excited_propagates_fully_defining_tch(
        &mut self,
        x: &mut Excited,
        item: Id<TcItem>,
    ) -> (i32, Option<Id<TypeClass>>) {
        let c = self.type_classes.items[item].class;
        let e = equiv_g_comp(self.type_classes.classes[c].kind());
        let d = self.bonds[self.type_classes.items[item].bond].d_node;
        if self.excited_used_components(d) & e.0 != 0 {
            return (0, None);
        }
        let (result, q) = self.excited_solve_from_fully_defining_tch(x, item);
        if x.stopped() {
            return (1, q);
        }
        if result != 3 {
            return (result, q);
        }
        if x.flagged(q) {
            self.excited_mark_redundant(x, d, e);
            return (2, q);
        }
        self.excited_mark_bond_used(x, d, e);
        let partner_class = self.excited_partner_class(item);
        if let Some(qc) = q
            && partner_class == qc
            && e != GComp::DIRECTION
            && self.type_classes.classes[qc].kind().0 & 1 != 0
        {
            let direction = self.sub_class_of(qc, GComp::DIRECTION);
            if !x.flagged(direction) {
                self.excited_mark_bond_used(x, d, GComp::DIRECTION);
            }
        }
        (result, q)
    }

    /// `mark_bond_used(d, comp)` (0x4a3200): the record (d, comp) goes onto the stack +6512, and the integer +48 of
    /// d gets the bits of `comp`. O(1).
    ///
    /// # Panics
    ///
    /// For a d node of a star (slot 324): the other two bonds (task K.5).
    pub(super) fn excited_mark_bond_used(&mut self, x: &mut Excited, d: Id<DNode>, comp: GComp) {
        x.used_bonds.push(d);
        self.d_nodes[d].number |= i32::from_ne_bytes(comp.0.to_ne_bytes());
        if self.star_of_d(d).is_some() {
            core_stop("the other two bonds of a star d node in mark_bond_used", 0x4a_3200);
        }
    }

    /// `mark_redundant(d, comp)` (0x4a3670): the record (d, comp) goes onto the stack +7568, and the integer +48 of d
    /// gets the bits of `comp`. O(1).
    ///
    /// # Panics
    ///
    /// For a d node of a star (slot 324): the other two bonds (task K.5).
    fn excited_mark_redundant(&mut self, x: &mut Excited, d: Id<DNode>, comp: GComp) {
        if self.star_of_d(d).is_some() {
            core_stop("the other two bonds of a star d node in mark_redundant", 0x4a_3670);
        }
        x.redundant_bonds.push(d);
        self.d_nodes[d].number |= i32::from_ne_bytes(comp.0.to_ne_bytes());
    }
}

#[cfg(test)]
mod tests {
    use super::{COMPUTE_S_INDEX, COPY_JIGGLE_FACTOR, INTERNAL_DOF, equivalence_n_constraints};

    /// The constants of `compute(tch)` (the double at 0xb883f0) and of `load_compute_bond` (0x4a1380).
    #[test]
    fn the_constants_have_the_bits_of_the_original() {
        assert_eq!(COMPUTE_S_INDEX.to_bits(), 0x3fb9_9999_9999_999a);
        assert_eq!(COPY_JIGGLE_FACTOR.to_bits(), 0x3fe9_9999_9999_999a);
    }

    /// The table `CSWTCH_160` at 0xb97c60 (read with `xxd` from the library): the 24 dwords of the geometry types 2
    /// thru 25.
    #[test]
    fn the_internal_dof_table_has_the_dwords_of_the_original() {
        let bytes: [u32; 24] = [1, 2, 0, 0, 0, 1, 1, 2, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 0, 0, 2];
        for (t, (&a, &b)) in INTERNAL_DOF.iter().zip(&bytes).enumerate() {
            assert_eq!(u32::try_from(a).ok(), Some(b), "the type {}", t + 2);
        }
    }

    /// `DCM2_cte_equivalence_constraint::n_constraints` (0x499aa0): `(type & ~2) == 4` gives 1, the type 2 gives 2.
    #[test]
    fn the_count_of_an_equivalence_constraint_follows_its_type() {
        assert_eq!(equivalence_n_constraints(4), 1);
        assert_eq!(equivalence_n_constraints(6), 1);
        assert_eq!(equivalence_n_constraints(2), 2);
        assert_eq!(equivalence_n_constraints(0), 0);
        assert_eq!(equivalence_n_constraints(5), 0);
    }
}
