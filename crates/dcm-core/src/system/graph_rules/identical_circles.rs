//! `DCM2_prune_implied_identical_circles(unknown_list, system_dimension_list, global data)` (0xa3bd00, decompiled
//! line 819 of `prune_overconstrained`, 0x644410): an IDENTICAL for two circles that the constraints make the same
//! circle.
//!
//! The rule returns `false` at once if the circle count (+12) of the global data is 0 or the unknown list is empty.
//! Else, for each circle v (the type 2 or 12) of the unknown list, from the head, with no contradiction in its circle
//! class (`circle_class`, 0xb37440, and `includes_contradiction`, 0xb32910):
//!
//! 1. The walk of the bonds of v ([`System::identical_circle_bonds`]) has three act paths: two circles that are
//!    concentric with an equal radius (path 1, decompiled lines 176 to 231), a TANGENT to a concentric circle (path 2,
//!    lines 233 to 287), and two concentric circles through one COINCIDENT point (path 3, lines 290 to 391).
//! 2. If the flag of the rule (a `DCM2_auto_reset_flag`) is on v, the rule goes to the next circle. Else
//!    `set_flag_on_identicals` (0x5efc50) puts the flag on v and its identicals.
//! 3. Two TANGENT circles with two COINCIDENT points (path 4, lines 410 to 525,
//!    [`System::tangent_circles_through_two_points`]).
//! 4. Two TANGENT circles with a tangent line through a COINCIDENT point (path 5, lines 526 to 839,
//!    [`System::tangent_circles_through_tangent_lines`]).
//!
//! The result is `true` if one path makes an IDENTICAL. Then the rules of `prune_overconstrained` start again.
//!
//! # The measured paths
//!
//! Measured with `gdb` on the original (breakpoints on each `make_constraint` of the rule, on the return of each test,
//! and on the deep tests of the paths 4 and 5) in the 42 generated models (size 30) where the guard of the rule
//! stopped: 14 COMSOL models and 28 CAD models. In each of them the rule acts, only through the paths 1 and 3:
//!
//! - Path 1 acts 208 times in 26 models, 20 CAD and 6 COMSOL (for example 11 times in `cad_12401_30`, the first time
//!   between the circles app#13 and app#2 with the identity classes 5 and 6, the concentric class 1, and the radius
//!   class 2). The new d node has the type 6, the flag word 0x101, and the property bits 23.
//! - Path 3 acts 72 times in 16 models, 8 CAD and 8 COMSOL (for example 7 times in `cad_19616_30`). The circle v gets
//!   the radius class of the other circle (1 becomes 2), and slot 58 of the COINCIDENT is `DCM2_d_node::prune`
//!   (0x4145f0) with the flag word 0.
//! - The two circles of each act have the type 2.
//! - The circle class of each circle exists (1917 reads), and `includes_contradiction` gives 0 in each read.
//! - `causes_tc_contradiction` gives 1 in 32 of the 305 reads of path 1 (all in `cad_13797_30`), and 0 in the 72 reads
//!   of path 3.
//! - `fixed_set` of the circle of path 3 gives null in each of the 72 reads, thus the second `fixed_set` does not
//!   occur.
//! - `collect_constraint_loops(0)` gives 1 at each act, thus each act makes a `DCM2_constraint_loop`.
//!
//! The paths 2, 4, and 5 need TANGENT bonds. Measured with `gdb` in the 6718 generated models of the two profiles
//! (seeds 0 to 19999, size 30) with a TANGENT: no make of the paths 2, 4, and 5 occurs. Path 2 gets to its test
//! `concentric(w, v)` in 29 models. Path 4 gets to the COINCIDENT bonds of the circle c in 30 models, but it finds no
//! point P. Path 5 gets to the TANGENT bonds of the line L in 2 models, and `concentric_point` and the path search do
//! not occur. Thus the acts of the paths 2, 4, and 5 and the path search stop with a named panic.
//!
//! In the COMSOL model of the seed 6276, the rule acts 6 times through path 3, the first time at the abort 1187. The
//! point of that path reaches the second circle through an identity bond (`store_all_active` follows the identity
//! bonds), which the former guard did not read.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::model::status::NodeStatus;
use crate::numeric::equivalence::a_concentric_type;
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::type_classes::GComp;
use crate::system::{Partition, System};

/// The internal type 42: a star d node of a pattern star.
const PATTERN_STAR_D: i32 = 42;

/// The component 2 (the radius) of `DCM2_constraint_loop::add_path`.
const RADIUS: GComp = GComp(2);

/// One call on a `DCM2_constraint_loop` ("DCM2_prune_implied_identical_circles") before the make of its IDENTICAL, in
/// the sequence of the original.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CircleLoopStep {
    /// `DCM2_constraint_loop::add(d)` (0x317ae0): the d node
    Add(Id<DNode>),
    /// `DCM2_constraint_loop::add_path(from, to, comp)` (0x318e10): the two g nodes and the component. Before the
    /// rule stores the loop, [`System::add_path_steps`] replaces the step with an `Add` of each d node of the path,
    /// because the path reads the graph at the time of the call.
    Path(Id<GNode>, Id<GNode>, GComp),
}

/// A `DCM2_constraint_loop` (constructor 0x316480) with the name "DCM2_prune_implied_identical_circles". The
/// constructor puts the loop into the loop list of the partition (+256), and `clean_up_nodes` (0x640850) empties the
/// list.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct IdenticalCircleLoop {
    /// The calls on the loop before the make, in their sequence, with each path resolved to its d nodes
    pub steps: Vec<CircleLoopStep>,
    /// The new IDENTICAL of `add_implied` (0x317e60)
    pub implied: Id<DNode>,
}

/// The flag of the rule (a `DCM2_auto_reset_flag`, 0xa3bd4e) in the port.
///
/// A circle whose circle class the port cannot read (types tables that are not complete) flags its identicals as the
/// original does if the class has no contradiction. If the class has a contradiction, the original does not flag
/// them. Thus such a flag is not sure, and the port does the paths 4 and 5 of a node with only such a flag. These
/// paths change nothing before an act, and each act of them stops with a named panic. A circle with a known class
/// makes the flags of its identicals sure.
#[derive(Debug, Default)]
struct RuleFlags {
    /// The nodes with the flag
    flagged: HashSet<Id<GNode>>,
    /// The nodes of `flagged` whose flag comes only from circles with a class that the port cannot read
    unsure: HashSet<Id<GNode>>,
}

impl RuleFlags {
    /// `true` if the original surely skips the paths 4 and 5 of `v`: `v` has a sure flag. O(1).
    fn skip(&self, v: Id<GNode>) -> bool {
        self.flagged.contains(&v) && !self.unsure.contains(&v)
    }
}

/// `true` for a circle: the type 2 or 12. O(1).
fn circle_kind(kind: GeometryKind) -> bool {
    matches!(kind.0, 2 | 12)
}

impl<F: Application> System<F> {
    /// `DCM2_prune_implied_identical_circles(unknown_list, system_dimension_list, global data)` (0xa3bd00). The result
    /// is `true` if the rule makes an IDENTICAL. O(n·b³) for n circles and b bonds in the walks of the paths.
    ///
    /// # Panics
    ///
    /// For an act on a circle whose class has types tables that are not complete, for the acts of the paths 2, 4, and
    /// 5, for the path search of path 5 (task X.4), and as the called functions.
    pub(crate) fn prune_implied_identical_circles(&mut self, p: Id<Partition>) -> bool {
        if self.partitions[p].global_data.circles == 0 {
            return false;
        }
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown);
        let mut flags = RuleFlags::default();
        let mut acted = false;
        for v in nodes {
            if !circle_kind(self.geometry(v).kind) {
                continue;
            }
            let known = self.known_circle_class_contradiction(p, v);
            if known == Some(true) {
                continue;
            }
            acted |= self.identical_circle_bonds(p, v);
            if flags.skip(v) {
                continue;
            }
            self.flag_circle_identicals(v, known.is_some(), &mut flags);
            self.tangent_circles_through_two_points(p, v);
            self.tangent_circles_through_tangent_lines(p, v);
        }
        acted
    }

    /// `DCM2_g_node::circle_class()` (0xb37440) and `DCM2_type_class::includes_contradiction()` (0xb32910) of `v`:
    /// `Some(true)` if the class of `v` in the circle table of the active tt has the state 5, `Some(false)` for another
    /// state or for no class, and `None` if the types tables that the read needs are not complete. O(t) for t types
    /// tables.
    ///
    /// The tests of the rule have no side effect, and the circle class only removes `v` from the rule. Thus the port
    /// needs the class only at an act: [`Self::make_identical_circles`] reads it again with the checked reader, which
    /// stops if the tables are not complete. The flag of the rule also depends on the class (refer to [`RuleFlags`]).
    fn known_circle_class_contradiction(&self, p: Id<Partition>, v: Id<GNode>) -> Option<bool> {
        let classes = &self.type_classes;
        let tt = self.active_tt(p);
        match classes.type_class_unchecked(v, GComp::CIRCLE, tt) {
            Some(c) => {
                let class = classes.class_unchecked(c);
                let complete = classes
                    .tables
                    .get(&(class.partition, tt))
                    .is_none_or(|t| t.unported.is_none());
                complete.then(|| class.includes_contradiction())
            }
            None => {
                let complete = classes
                    .tables
                    .iter()
                    .all(|(&(_, t), tables)| t != tt || tables.unported.is_none());
                complete.then_some(false)
            }
        }
    }

    /// `DCM2_g_node::set_flag_on_identicals(flag, null, null, false)` (0x5efc50) with the flag of the rule: flag `v`
    /// and its identicals (through the active identity bonds). The walk of the original stops at a node with the flag,
    /// but such a node and its identicals have the flag already, thus the port flags all the identicals. O(n + b) in
    /// the identicals.
    fn flag_circle_identicals(&self, v: Id<GNode>, known: bool, flags: &mut RuleFlags) {
        let mut identicals = HashSet::new();
        self.flag_active_identicals(v, &mut identicals);
        for g in identicals {
            let new = flags.flagged.insert(g);
            if known {
                flags.unsure.remove(&g);
            } else if new {
                flags.unsure.insert(g);
            }
        }
    }

    /// The walk of the bonds of the circle `v` (decompiled lines 160 to 399 of 0xa3bd00). The result is `true` if a
    /// path makes an IDENTICAL. O(b²) for b bonds, plus the makes.
    ///
    /// The walk starts at the head of the bond list (+168) and follows the next bond (+16). It stops when the count of
    /// the walk is not less than the active count (+16 of the list), which it reads again after each bond. A make adds
    /// a bond at the head of the list of `v`, and it adds 1 to the active count. Thus after a make the walk also reads
    /// the bond after the last active bond of the start.
    ///
    /// For each bond h with the d node D and the partner w (`DCM2_h_node::star_partner` for the type 42, else the other
    /// end of the pair bond):
    ///
    /// 1. `a_concentric_geometry(w)` (0x5913b0): the type of w is 0, 2, 3, 12, or 17.
    /// 2. D has the type 42, or the identity class (+144) of `v` is 0 or less, or w has a different class.
    /// 3. If w is a circle: `allowed_implication(v, w)`, no `causes_tc_contradiction(v, w, IDENTICAL)`, and D is not
    ///    of the type 42.
    /// 4. Path 1: `concentric(v, w)` (0x48d0f0) and `equal_radius(v, w, false)` (0x48d110) give an IDENTICAL of `v`
    ///    and w ([`Self::make_identical_circles`], with the loop steps `add_path(v, w, 512)` and `add_path(v, w, 2)`).
    /// 5. Path 2: a TANGENT (7) D, `concentric(w, v)`, and a circle w.
    /// 6. Path 3: a COINCIDENT (6) D and a point w: [`Self::concentric_circles_through_point`].
    ///
    /// With a part child in the partition, the tests occur in the sequence of the original: `causes_tc_contradiction`
    /// can read a part child, which sends callbacks. With no part child, the port tests `causes_tc_contradiction`
    /// only when path 1 or path 2 agrees, because only its result acts.
    ///
    /// # Panics
    ///
    /// For the act of path 2 (0xa3c543): task X.4.
    fn identical_circle_bonds(&mut self, p: Id<Partition>, v: Id<GNode>) -> bool {
        let list = self.g_nodes[v].bonds;
        let Some(mut h) = self.bond_lists[list].head() else {
            return false;
        };
        if self.g_nodes[v].bond_counts.0[0] <= 0 {
            return false;
        }
        let mut count = 0;
        let mut acted = false;
        loop {
            acted |= self.identical_circle_bond(p, v, h);
            count += 1;
            h = self.bonds[h]
                .links
                .next()
                .expect("a bond of a circular list has a next bond (+16)");
            if self.g_nodes[v].bond_counts.0[0] <= count {
                return acted;
            }
        }
    }

    /// The tests and the acts of one bond `h` of the circle `v` in [`Self::identical_circle_bonds`]. The result is
    /// `true` if a path makes an IDENTICAL. O(b) for b bonds of the partner, plus the makes.
    ///
    /// # Panics
    ///
    /// As [`Self::identical_circle_bonds`].
    fn identical_circle_bond(&mut self, p: Id<Partition>, v: Id<GNode>, h: Id<Bond>) -> bool {
        let d = self.bonds[h].d_node;
        let kind = self.d_nodes[d].kind;
        let w = if kind.0 == PATTERN_STAR_D {
            self.pattern_partner(h)
        } else {
            self.partner(h)
        };
        let w_kind = self.geometry(w).kind;
        if !a_concentric_type(w_kind.0) {
            return false;
        }
        let class = self.g_nodes[v].identity_class;
        if kind.0 != PATTERN_STAR_D && class > 0 && self.g_nodes[w].identity_class == class {
            return false;
        }
        let w_circle = circle_kind(w_kind);
        // Decompiled lines 179 thru 183: `allowed_implication`, then `causes_tc_contradiction`, then the type 42. The
        // contradiction test can read a part child (`make_equivalent` of `between_fixed_consistent`), thus with a part
        // child in the partition it occurs before the tests of the paths, as in the original (measured with `gdb` in
        // the CAD model of the seed 18140). Its only other effect is the result, which acts only on the paths 1 and 2:
        // with no part child the port tests it after the paths, and a path that the port does not have (for example
        // `make_equivalent` of some classes) does not stop a rule that does not act.
        let eager = self.partition_has_part_child(p);
        if w_circle
            && (!self.allowed_implication(v, w)
                || (eager && self.causes_circle_identical_contradiction(p, v, w))
                || kind.0 == PATTERN_STAR_D)
        {
            return false;
        }
        let path_1 = self.concentric(v, w) && self.equal_radius_classes(v, w);
        let path_2 = kind == ConstraintKind::TANGENT && self.concentric(w, v) && w_circle;
        if !eager && (path_1 || path_2) && w_circle && self.causes_circle_identical_contradiction(p, v, w) {
            return false;
        }
        if path_1 {
            let steps = vec![
                CircleLoopStep::Path(v, w, GComp::POSITION),
                CircleLoopStep::Path(v, w, RADIUS),
            ];
            self.make_identical_circles(p, v, w, steps);
            return true;
        }
        assert!(
            !path_2,
            "DCM2_prune_implied_identical_circles (0xa3bd00) makes an IDENTICAL of a circle and a concentric circle of \
             a TANGENT (path 2, 0xa3c543): comes with task X.4"
        );
        if kind == ConstraintKind::COINCIDENT && w_kind == GeometryKind::POINT {
            return self.concentric_circles_through_point(p, v, h, w);
        }
        false
    }

    /// The partner of the bond `h` of a d node of the type 42: `DCM2_h_node::star_partner` (0x61dd70), the other end of
    /// the pattern star or of the equal relative transform star of the d node. O(log n).
    ///
    /// # Panics
    ///
    /// If the d node has no such star, or if the g node of `h` is not an end of the star.
    fn pattern_partner(&self, h: Id<Bond>) -> Id<GNode> {
        let d = self.bonds[h].d_node;
        self.pattern_star_of_d(d)
            .or_else(|| self.ert_star_of_d(d))
            .and_then(|star| self.star_partner_of(star, self.bonds[h].g_node))
            .expect("DCM2_h_node::star_partner (0x61dd70) of a d node of the type 42 gives the other end of its star")
    }

    /// `true` if the unknown list of `p` has a part child with no cache, whose reads make the sequence of the tests
    /// visible. O(n).
    fn partition_has_part_child(&self, p: Id<Partition>) -> bool {
        nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown)
            .into_iter()
            .any(|g| self.geometry(g).frustum_reads)
    }

    /// `DCM2_g_node::causes_tc_contradiction(w, IDENTICAL)` (0x5e6ac0) of the circle `v` with the active tt of `p`
    /// ([`Self::causes_identical_contradiction`]). O(m) in the items of the classes.
    ///
    /// # Panics
    ///
    /// If the types tables of the active tt are not complete, and as [`Self::causes_identical_contradiction`].
    fn causes_circle_identical_contradiction(&mut self, p: Id<Partition>, v: Id<GNode>, w: Id<GNode>) -> bool {
        let tt = self.active_tt(p);
        self.causes_identical_contradiction(v, w, tt)
    }

    /// Path 3 of [`Self::identical_circle_bonds`] (decompiled lines 290 to 391 of 0xa3bd00) for the circle `v`, its
    /// COINCIDENT bond `h`, and the point `w` at the other end. The result is `true` if the path makes an IDENTICAL.
    /// O(b) for b bonds of `w` and its identicals, plus the makes.
    ///
    /// `store_all_active(w, COINCIDENT)` puts the active COINCIDENT bonds of `w` on a stack. For each bond k from the
    /// top of the stack that is not the pair bond of `h`, with the partner x:
    ///
    /// 1. x is a circle, and the identity class of x is 0 or less or not the class of `v`.
    /// 2. Not the two fixed sets (`fixed_set`, 0x5e6aa0) of x and `v`, `allowed_implication(v, x)`, no
    ///    `causes_tc_contradiction(v, x, IDENTICAL)`, and `concentric(x, v)`.
    /// 3. Slot 58 of the d node of k (`DCM2_d_node::prune(14)`, 0x4145f0, [`Self::prune_concentric_coincident`]).
    /// 4. The IDENTICAL of `v` and x ([`Self::make_identical_circles`]), with the loop steps `add(D of h)`,
    ///    `add_path(v, v, 514)`, `add(D of k)`, `add_path(w, end of k, 512)`, and `add_path(x, v, 512)`. The second
    ///    argument of the first path is the g node of the list of `h`, which is `v`.
    ///
    /// The walk of the stack continues after an act.
    ///
    /// # Panics
    ///
    /// For x that is `v` (task X.4), and as [`Self::prune_concentric_coincident`] and [`Self::make_identical_circles`].
    fn concentric_circles_through_point(&mut self, p: Id<Partition>, v: Id<GNode>, h: Id<Bond>, w: Id<GNode>) -> bool {
        let back = self.bonds[h].pair;
        let mut stack = Vec::new();
        self.store_active_bonds_of_kind(w, ConstraintKind::COINCIDENT, None, &mut stack);
        let mut acted = false;
        for &k in stack.iter().rev() {
            if Some(k) == back {
                continue;
            }
            let x = self.other_node(k);
            if !circle_kind(self.geometry(x).kind) {
                continue;
            }
            let class = self.g_nodes[x].identity_class;
            if class > 0 && class == self.g_nodes[v].identity_class {
                continue;
            }
            let fixed_sets = self.fixed_set_node(x, None).is_some() && self.fixed_set_node(v, None).is_some();
            // The sequence of the original (decompiled lines 318 thru 325) with a part child: refer to
            // `identical_circle_bond`.
            let eager = self.partition_has_part_child(p);
            if fixed_sets
                || !self.allowed_implication(v, x)
                || (eager && self.causes_circle_identical_contradiction(p, v, x))
                || !self.concentric(x, v)
                || (!eager && self.causes_circle_identical_contradiction(p, v, x))
            {
                continue;
            }
            assert!(
                x != v,
                "DCM2_prune_implied_identical_circles (0xa3bd00) makes an IDENTICAL of a circle with itself through a \
                 point with two COINCIDENT bonds (path 3, 0xa3c86c): comes with task X.4"
            );
            let coincident = self.bonds[k].d_node;
            self.prune_concentric_coincident(coincident);
            let steps = vec![
                CircleLoopStep::Add(self.bonds[h].d_node),
                CircleLoopStep::Path(v, self.bonds[h].g_node, GComp::CIRCLE),
                CircleLoopStep::Add(coincident),
                CircleLoopStep::Path(w, self.bonds[k].g_node, GComp::POSITION),
                CircleLoopStep::Path(x, v, GComp::POSITION),
            ];
            self.make_identical_circles(p, v, x, steps);
            acted = true;
        }
        acted
    }

    /// Slot 58 of the COINCIDENT `d` of path 3 (0xa3c73f): `DCM2_d_node::prune(14)` (0x4145f0). With no helper object
    /// (+288) and no t node, that function is `prune_without_t_nodes(14)` (0x4144f0): the status 14 and two passive
    /// bonds. O(1), plus the moves of the bonds.
    ///
    /// A between-fixed d node goes to `prune_without_t_nodes` too, which gives `false` and does not change it.
    /// Measured with `gdb` in `cad_12508_30`: a COINCIDENT with +296 = 2 and no helper object.
    ///
    /// # Panics
    ///
    /// For a d node with a helper object (slot 13 of the helper): task X.4.
    pub(crate) fn prune_concentric_coincident(&mut self, d: Id<DNode>) {
        assert!(
            self.d_nodes[d].equal.is_none(),
            "DCM2_d_node::prune (0x4145f0) of a COINCIDENT with a helper object (+288) in \
             DCM2_prune_implied_identical_circles (0xa3bd00) comes with task X.4"
        );
        let _ = self.prune_without_t_nodes(d, NodeStatus::Pruned);
    }

    /// The act of the paths 1 and 3 (0xa3c311 and 0xa3c86c) for the circles `v` and `w` of the partition `p`. O(n + b)
    /// for the ring of `v` and its bonds, plus the make.
    ///
    /// 0. The circle class of `v` (refer to [`Self::known_circle_class_contradiction`]) with the checked reader
    ///    (`TypeClasses::type_class`). The rule skips a circle with a contradiction, thus the class has none here.
    /// 1. `collect_constraint_loops(0)` (0x316130) of the partition of `v`. With `true`, a `DCM2_constraint_loop`
    ///    ("DCM2_prune_implied_identical_circles") gets the calls `steps`.
    /// 2. `make_constraint(v, IDENTICAL, w, D, null, null, NOT_SPECIFIED, false, true)` (0x5f12d0,
    ///    [`Self::make_identical`]) with the system dimension list D of `p` (the second argument of the rule).
    /// 3. With the loop: `add_implied` (0x317e60) of the new d node and `loop_complete` (0x316910). The loop goes into
    ///    [`crate::system::plan::PlanState::identical_circle_loops`].
    ///
    /// # Panics
    ///
    /// If the types tables of the circle class of `v` are not complete, and as [`Self::make_identical`].
    fn make_identical_circles(&mut self, p: Id<Partition>, v: Id<GNode>, w: Id<GNode>, steps: Vec<CircleLoopStep>) {
        let tt = self.active_tt(p);
        let contradicted = self
            .type_classes
            .type_class(v, GComp::CIRCLE, tt)
            .is_some_and(|c| self.type_classes.class(c).includes_contradiction());
        assert!(
            !contradicted,
            "DCM2_prune_implied_identical_circles (0xa3bd00) acts on a circle with a contradiction in its circle class"
        );
        let looped = self
            .collect_constraint_loops(self.partition_of(v), 0)
            .then(|| self.add_path_steps(steps));
        let list = self.partitions[p].system_dimensions;
        let implied = self.make_identical(p, v, w, list);
        if let Some(steps) = looped {
            let record = IdenticalCircleLoop { steps, implied };
            self.partitions[p].plan.identical_circle_loops.push(record);
        }
    }

    /// Path 4 of `DCM2_prune_implied_identical_circles` (decompiled lines 410 to 525 of 0xa3bd00): two TANGENT
    /// circles with two COINCIDENT points. O(t·c·d) for t TANGENT bonds, c COINCIDENT bonds, and d DISTANCE bonds.
    ///
    /// `store_all_active(v, TANGENT)` puts the TANGENT bonds of `v` on a stack. For each bond from the top with a
    /// circle c at the other end, whose identity class is 0 or less or not the class of `v`:
    ///
    /// 1. The COINCIDENT bonds of c from the top of their stack give a point P with `coincident_to(P, v)` (0x5f2150).
    /// 2. The DISTANCE (0) bonds of P from the top of their stack give a point Q with `coincident_to(Q, c)` and
    ///    `coincident_to(Q, v)`.
    /// 3. `allowed_implication(v, c)` and no `causes_tc_contradiction(v, c, IDENTICAL)`: the rule makes an IDENTICAL
    ///    of `v` and c (0xa3caaa).
    ///
    /// If P gives no act, the walk continues with the next COINCIDENT bond of c.
    ///
    /// # Panics
    ///
    /// For the act (0xa3caaa): task X.4.
    fn tangent_circles_through_two_points(&mut self, p: Id<Partition>, v: Id<GNode>) {
        let class = self.g_nodes[v].identity_class;
        for c in self.circles_of_kind(v, ConstraintKind::TANGENT) {
            if !circle_kind(self.geometry(c).kind) {
                continue;
            }
            let class_c = self.g_nodes[c].identity_class;
            if class_c > 0 && class_c == class {
                continue;
            }
            for point in self.circles_of_kind(c, ConstraintKind::COINCIDENT) {
                if self.geometry(point).kind != GeometryKind::POINT || !self.coincident_to(point, v) {
                    continue;
                }
                for q in self.circles_of_kind(point, ConstraintKind::DISTANCE) {
                    let act = self.geometry(q).kind == GeometryKind::POINT
                        && self.coincident_to(q, c)
                        && self.coincident_to(q, v)
                        && self.allowed_implication(v, c)
                        && !self.causes_circle_identical_contradiction(p, v, c);
                    assert!(
                        !act,
                        "DCM2_prune_implied_identical_circles (0xa3bd00) makes an IDENTICAL of two TANGENT circles \
                         with two COINCIDENT points (path 4, 0xa3caaa): comes with task X.4"
                    );
                }
            }
        }
    }

    /// The other ends of the active bonds of the type `kind` of `g` (`store_all_active(g, kind)`, 0x5ea880), from the
    /// top of the stack. O(n + b) in the identicals of `g`.
    fn circles_of_kind(&self, g: Id<GNode>, kind: ConstraintKind) -> Vec<Id<GNode>> {
        let mut stack = Vec::new();
        self.store_active_bonds_of_kind(g, kind, None, &mut stack);
        stack.iter().rev().map(|&h| self.other_node(h)).collect()
    }

    /// Path 5 of `DCM2_prune_implied_identical_circles` (decompiled lines 526 to 839 of 0xa3bd00): two TANGENT
    /// circles with a tangent line through a COINCIDENT point. O(c·b⁴) for c COINCIDENT bonds of `v` and b bonds in
    /// the inner walks.
    ///
    /// If `v` has two active TANGENT bonds or more (the stack T of `store_all_active(v, TANGENT)`), each COINCIDENT
    /// bond of `v` from the top of its stack with a point P goes to these tests:
    ///
    /// 1. Each COINCIDENT bond of P gives a line L with `tangent_to(v, L, null, T)` (0x5f2d20) and two TANGENT bonds or
    ///    more.
    /// 2. Each TANGENT bond of L gives a circle c whose identity class is 0 or less or not the class of `v`, with
    ///    `coincident_to(c, P)` and a concentric point C (`concentric_point(c, false)`, 0x5ffc30).
    /// 3. Each COINCIDENT bond of C gives a line M that is not perpendicular to L (0x48d0d0). If M is not parallel to
    ///    L (0x48d0b0) and one of the two lines has no fixed set, `DCM2_find_path` and `all_connected` (0x60cc00)
    ///    search a path from M to L.
    /// 4. Each COINCIDENT bond of M gives a point N with an identity class that is 0 or less or not the class of C,
    ///    with `coincident_to(N, v)`.
    /// 5. Each COINCIDENT bond of N gives a circle E with `tangent_to(v, E, null, T)`, a concentric point of E with an
    ///    identity class that is 0 or less or not the class of C, and `coincident_to(that point, M)`.
    /// 6. `allowed_implication(v, c)`, no `causes_tc_contradiction(v, c, IDENTICAL)`, and `v` or c free (+140 not 0)
    ///    or `DCM2_geometry::identical(v, c, L, A, false)` (0x5c35e0): the rule makes an IDENTICAL of `v` and c
    ///    (0xa3d125).
    ///
    /// The stack T does not change before an act, thus `tangent_to(v, X, null, T)` is [`Self::tangent_to`].
    ///
    /// # Panics
    ///
    /// For the path search of step 3 (0xa3ce20) and for the act (0xa3d125): task X.4.
    fn tangent_circles_through_tangent_lines(&mut self, p: Id<Partition>, v: Id<GNode>) {
        let mut tangents = Vec::new();
        self.store_active_bonds_of_kind(v, ConstraintKind::TANGENT, None, &mut tangents);
        if tangents.len() <= 1 {
            return;
        }
        for point in self.circles_of_kind(v, ConstraintKind::COINCIDENT) {
            if self.geometry(point).kind != GeometryKind::POINT {
                continue;
            }
            for line in self.circles_of_kind(point, ConstraintKind::COINCIDENT) {
                if self.geometry(line).kind != GeometryKind::LINE || !self.tangent_to(v, line) {
                    continue;
                }
                let circles = self.circles_of_kind(line, ConstraintKind::TANGENT);
                if circles.len() <= 1 {
                    continue;
                }
                for c in circles {
                    self.tangent_circle_of_line(p, v, point, line, c);
                }
            }
        }
    }

    /// The steps 2 to 6 of [`Self::tangent_circles_through_tangent_lines`] for the circle `c` of the TANGENT bond of
    /// the line `line` through the point `point`. O(b³) in the bonds of the inner walks.
    ///
    /// # Panics
    ///
    /// As [`Self::tangent_circles_through_tangent_lines`].
    fn tangent_circle_of_line(
        &mut self,
        p: Id<Partition>,
        v: Id<GNode>,
        point: Id<GNode>,
        line: Id<GNode>,
        c: Id<GNode>,
    ) {
        if !circle_kind(self.geometry(c).kind) {
            return;
        }
        let class = self.g_nodes[c].identity_class;
        if class > 0 && class == self.g_nodes[v].identity_class {
            return;
        }
        if !self.coincident_to(c, point) {
            return;
        }
        let Some(centre) = self.concentric_point(c, false) else {
            return;
        };
        let centre_class = self.g_nodes[centre].identity_class;
        let other_class = |s: &Self, g: Id<GNode>| {
            let class = s.g_nodes[g].identity_class;
            class <= 0 || class != centre_class
        };
        for m in self.circles_of_kind(centre, ConstraintKind::COINCIDENT) {
            if self.geometry(m).kind != GeometryKind::LINE || self.perpendicular(m, line) {
                continue;
            }
            let fixed = self.fixed_set_node(line, None).is_some() && self.fixed_set_node(m, None).is_some();
            assert!(
                self.g_parallel(line, m) || fixed,
                "DCM2_find_path and DCM2_g_node_util::all_connected (0x60cc00) of two lines that are not parallel in \
                 DCM2_prune_implied_identical_circles (0xa3bd00, path 5, 0xa3ce20) come with task X.4"
            );
            for n in self.circles_of_kind(m, ConstraintKind::COINCIDENT) {
                if self.geometry(n).kind != GeometryKind::POINT || !other_class(self, n) || !self.coincident_to(n, v) {
                    continue;
                }
                for e in self.circles_of_kind(n, ConstraintKind::COINCIDENT) {
                    if !circle_kind(self.geometry(e).kind) || !self.tangent_to(v, e) {
                        continue;
                    }
                    let Some(end) = self.concentric_point(e, false) else {
                        continue;
                    };
                    if !other_class(self, end) || !self.coincident_to(end, m) {
                        continue;
                    }
                    let act = self.allowed_implication(v, c)
                        && !self.causes_circle_identical_contradiction(p, v, c)
                        && (self.g_nodes[v].fixed.0 != 0
                            || self.g_nodes[c].fixed.0 != 0
                            || self.circles_identical(v, c));
                    assert!(
                        !act,
                        "DCM2_prune_implied_identical_circles (0xa3bd00) makes an IDENTICAL of two TANGENT circles \
                         with a tangent line through a COINCIDENT point (path 5, 0xa3d125): comes with task X.4"
                    );
                }
            }
        }
    }

    /// `DCM2_geometry::identical(v, c, L, A, false)` (0x5c35e0, [`crate::construct::identical::identical`]) of two
    /// fixed circles, with L and A of the manager globals (+88 and +96). O(1).
    fn circles_identical(&self, v: Id<GNode>, c: Id<GNode>) -> bool {
        let r = &self.globals.resolutions;
        let view = self.bond_globals().view;
        let (gv, gc) = (self.bond_geometry(v), self.bond_geometry(c));
        crate::construct::identical::identical(&gv, &gc, r.linear, r.angular, false, &view)
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashSet;

    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::{CircleLoopStep, IdenticalCircleLoop};
    use crate::model::arena::Id;
    use crate::model::kinds::ConstraintKind;
    use crate::system::System;
    use crate::system::nodes::{DNode, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the free geometries `shapes` (the application pointers 1, 2, …) and the dimensions `dims` (the
    /// application pointers 10, 11, …), each with its type and the indices of its two geometries in `shapes`, after
    /// `initialise_nodes`. Return the system, the g nodes, and the d nodes.
    fn model(shapes: &[Shape], dims: &[(DType, usize, usize)]) -> (System<TestApp>, Vec<Id<GNode>>, Vec<Id<DNode>>) {
        let mut app = TestApp::default();
        for (a, &shape) in (1..).zip(shapes) {
            app.shapes.insert(a, shape);
        }
        for (a, &(kind, _, _)) in (10..).zip(dims) {
            app.dimensions.insert(a, (kind, 0.0));
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<_> = (1..=shapes.len())
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        let d: Vec<_> = (10..)
            .zip(dims)
            .map(|(a, &(_, i, j))| s.add_d(AppPtr::from_addr(a), g[i], g[j]).expect("a dimension"))
            .collect();
        let main = s.main;
        s.initialise_nodes(main, false);
        (s, g, d)
    }

    /// Write the identity class (+144), the concentric class (+152), and the radius class (+156) of `g`.
    fn classes(s: &mut System<TestApp>, g: Id<GNode>, identity: i32, concentric: i32, radius: i32) {
        s.g_nodes[g].identity_class = identity;
        s.g_nodes[g].classes[1] = concentric;
        s.g_nodes[g].classes[2] = radius;
    }

    /// The d nodes of `s` that are not in `before`.
    fn new_d_nodes(s: &System<TestApp>, before: &HashSet<Id<DNode>>) -> Vec<Id<DNode>> {
        s.d_nodes
            .iter()
            .map(|(d, _)| d)
            .filter(|d| !before.contains(d))
            .collect()
    }

    #[test]
    fn two_concentric_circles_with_an_equal_radius_get_an_identical_and_a_loop() {
        let circle = Shape::Circle([0.0, 0.0], 1.0);
        let dims = [(DType::Concentric, 0, 1), (DType::EqualRadius, 0, 1)];
        let (mut s, g, dims) = model(&[circle, circle], &dims);
        // The classes of the first measured act of `cad_12401_30`.
        classes(&mut s, g[0], 5, 1, 2);
        classes(&mut s, g[1], 6, 1, 2);
        let main = s.main;
        assert!(s.partitions[main].global_data.circles > 0);
        let before = s.d_nodes.iter().map(|(d, _)| d).collect();
        assert!(s.prune_implied_identical_circles(main));
        let [d] = new_d_nodes(&s, &before)[..] else {
            panic!("the rule makes one d node")
        };
        // The measured d node: the type 6, the flag word 0x101, and the property bits 23. The first end gets the
        // identity class of the second end.
        let node = &s.d_nodes[d];
        assert_eq!(
            (node.kind, node.flags, node.properties),
            (ConstraintKind::COINCIDENT, 0x101, 23)
        );
        let [v, w] = node.bonds.map(|h| s.bonds[h].g_node);
        assert_eq!(s.g_nodes[v].identity_class, s.g_nodes[w].identity_class);
        assert!([v, w] == [g[0], g[1]] || [v, w] == [g[1], g[0]]);
        // `add_path(v, w, 512)` takes the CONCENTRIC, and `add_path(v, w, 2)` takes the EQUAL_RADIUS (the type 12).
        let looped = s.collect_constraint_loops(main, 0);
        let steps = vec![CircleLoopStep::Add(dims[0]), CircleLoopStep::Add(dims[1])];
        let loops = looped
            .then_some(IdenticalCircleLoop { steps, implied: d })
            .into_iter()
            .collect::<Vec<_>>();
        assert_eq!(s.partitions[main].plan.identical_circle_loops, loops);
        // The next call finds the two circles in one identity class.
        assert!(!s.prune_implied_identical_circles(main));
    }

    #[test]
    fn two_concentric_circles_through_one_point_get_an_identical() {
        let circle = Shape::Circle([0.0, 0.0], 1.0);
        let point = Shape::Point([1.0, 0.0]);
        let dims = [(DType::Coincident, 0, 1), (DType::Coincident, 1, 2)];
        let (mut s, g, d) = model(&[circle, point, circle], &dims);
        // The classes of the first measured act of `cad_19616_30`: the radius classes 1 and 2.
        classes(&mut s, g[0], 4, 2, 1);
        classes(&mut s, g[1], 7, 0, 0);
        classes(&mut s, g[2], 5, 2, 2);
        let main = s.main;
        let before = s.d_nodes.iter().map(|(d, _)| d).collect();
        assert!(s.prune_implied_identical_circles(main));
        let [identical] = new_d_nodes(&s, &before)[..] else {
            panic!("the rule makes one d node")
        };
        let [v, x] = s.d_nodes[identical].bonds.map(|h| s.bonds[h].g_node);
        assert!([v, x] == [g[0], g[2]] || [v, x] == [g[2], g[0]]);
        // The COINCIDENT of the point and x gets slot 58 with the status 14, and the ring walk gives v the radius class
        // of x.
        let pruned = if x == g[2] { d[1] } else { d[0] };
        assert_eq!(s.d_status(pruned), 14);
        assert!(s.d_nodes[pruned].bonds.iter().all(|&h| s.bonds[h].passive));
        assert_eq!(s.g_nodes[v].classes[2], s.g_nodes[x].classes[2]);
        let h = if v == g[0] { d[0] } else { d[1] };
        // The first two paths go from a node to itself, and no d node joins x and v: the three paths add nothing.
        let steps = vec![CircleLoopStep::Add(h), CircleLoopStep::Add(pruned)];
        if s.collect_constraint_loops(main, 0) {
            let record = IdenticalCircleLoop {
                steps,
                implied: identical,
            };
            assert_eq!(s.partitions[main].plan.identical_circle_loops, [record]);
        }
    }

    #[test]
    #[should_panic(expected = "a concentric circle of a TANGENT (path 2, 0xa3c543)")]
    fn a_tangent_to_a_concentric_circle_stops_at_the_act() {
        let (mut s, g, _) = model(
            &[Shape::Circle([0.0, 0.0], 1.0), Shape::Circle([0.0, 0.0], 2.0)],
            &[(DType::Tangent, 0, 1)],
        );
        classes(&mut s, g[0], 1, 3, 1);
        classes(&mut s, g[1], 2, 3, 2);
        let main = s.main;
        let _ = s.prune_implied_identical_circles(main);
    }

    #[test]
    fn circles_with_other_concentric_classes_give_no_identical() {
        let circle = Shape::Circle([0.0, 0.0], 1.0);
        let (mut s, g, _) = model(&[circle, circle], &[(DType::EqualRadius, 0, 1)]);
        classes(&mut s, g[0], 1, 3, 1);
        classes(&mut s, g[1], 2, 4, 1);
        let main = s.main;
        assert!(!s.prune_implied_identical_circles(main));
        assert!(s.partitions[main].plan.identical_circle_loops.is_empty());
    }
}
