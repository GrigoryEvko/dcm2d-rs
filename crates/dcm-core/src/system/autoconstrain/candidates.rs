//! The candidates of the auto-constrain: `DCM2_idimension_system::generate_constraints` (0x29fd20), the candidate
//! makers, `check_constraint` (0x29a5c0), and `check_and_add_constraint` (0x29a6e0 and its form 0x29eb80).

use dcm_frustum::app::Application;
use dcm_frustum::automatic::Automatic;
use dcm_types::enums::DType;
use dcm_types::{AppPtr, ffi};

use super::super::check::CheckDimension;
use super::super::nodes::GNode;
use super::super::{Partition, System};
use super::frame::AutoconRun;
use super::{AUTOCON_MAX_CONSTRAINTS, AUTOCON_V49, Candidate, S_UNDERDEFINED, not_ported};
use crate::measure::generate_dimensions::HelpEnd;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;

/// The key of option 10320 (`FVER_AUTOCON_EQUIV_CLASS`). The typed value is 1 for the versions 67 and 1000.
const AUTOCON_EQUIV_CLASS: i32 = 10320;

/// The types of the pair walk of `generate_constraints`: the bits of 0x411F4 (2, 4 thru 8, 12, and 18).
const PAIR_TYPES: u32 = 0x4_11F4;

/// The key of option 10090 (`FAUTOCON_HELP_POINTS`).
const AUTOCON_HELP_POINTS: i32 = 10090;

/// The help points of a `DCM2_help_point_dimension` at the index of the end: the help vector of a circle or the help
/// parameter of an ellipse, or `None`.
pub(crate) type Help = [Option<HelpEnd>; 2];

/// The class types of the equivalence classes: the bits of 0x3114 (2, 4, 8, 12, and 13).
pub(super) const CLASS_TYPES: u32 = 0x3114;

/// Return `true` if the type has its bit in `mask`. O(1).
pub(super) const fn type_in(t: i32, mask: u32, last: i32) -> bool {
    t >= 0 && t <= last && mask >> t & 1 != 0
}

impl<F: Application + Automatic> System<F> {
    /// `DCM2_idimension_system::generate_constraints(list, T, L, A, mask)` (0x29fd20). O(n²) pairs.
    ///
    /// The flag "large" is option 10320 at 1 and option 10100 not 1.
    ///
    /// - The types 2, 4 thru 8, 12, and 18, with a first list: the class types with "large" go to the large tolerance
    ///   classes with the stack +3072. Else each node of +3072, from its bottom, with each node of `list` after it
    ///   (from the head if it is not in `list`), gets [`Self::create_candidate_pair`].
    /// - The same types with no first list: the class types with option 10110 off go to the large tolerance classes
    ///   (with "large") or to the small tolerance classes. Else each pair of `list` (the second node after the first)
    ///   gets [`Self::create_candidate_constraints`].
    /// - SYMMETRIC and EQUAL_DISTANCE: the candidates of the fourth list, and of the fifth and the sixth list.
    ///
    /// A pair needs option 10100 at 1, or one under-defined node (the internal status 13).
    pub(super) fn generate_constraints(&mut self, run: &mut AutoconRun, t: i32, tolerances: [f64; 2], mask: i32) {
        let large = self.globals.options.get(AUTOCON_EQUIV_CLASS) == 1
            && self.globals.options.get(AUTOCON_MAX_CONSTRAINTS) != 1;
        let max = self.globals.options.get(AUTOCON_MAX_CONSTRAINTS) == 1;
        if !type_in(t, PAIR_TYPES, 18) {
            match t {
                9 if !run.lists[3].is_empty() => {
                    if let Some(list) = run.list
                        && self.g_lists[list].head().is_some()
                    {
                        self.symmetric_candidates(run, list, tolerances);
                    }
                }
                13 if !run.lists[5].is_empty() => {
                    not_ported("the EQUAL_DISTANCE candidates of generate_constraints", 0x29_fd20);
                }
                _ => {}
            }
            return;
        }
        let Some(list) = run.list else {
            return;
        };
        if self.g_lists[list].head().is_none() {
            return;
        }
        if let Some(first) = run.first.clone() {
            if large && type_in(t, CLASS_TYPES, 13) {
                self.autocon_classes_large_tolerance(run, list, t, tolerances, mask);
                return;
            }
            for &a in &first {
                let nodes = nodes_of(&self.g_nodes, &self.g_lists, list);
                let start = if self.g_nodes[a].links.list_field() == Some(list) {
                    nodes.iter().position(|&n| n == a).map_or(0, |i| i + 1)
                } else {
                    0
                };
                for &b in &nodes[start..] {
                    if b == a || !(max || self.s_status(a) == S_UNDERDEFINED || self.s_status(b) == S_UNDERDEFINED) {
                        continue;
                    }
                    if self.legal_constraint(t, a, b, mask) {
                        self.create_candidate_pair(run, t, a, b, tolerances);
                    }
                }
            }
            return;
        }
        if type_in(t, CLASS_TYPES, 13) && !self.globals.options.flag(AUTOCON_V49) {
            if large {
                self.autocon_classes_large_tolerance(run, list, t, tolerances, mask);
            } else {
                not_ported("DCM2_equivalence_classes_small_tolerance", 0x29_acf0);
            }
            return;
        }
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, list);
        for (i, &a) in nodes.iter().enumerate().take(nodes.len().saturating_sub(1)) {
            if self.user_abort(false) {
                break;
            }
            for &b in &nodes[i + 1..] {
                if max || self.s_status(a) == S_UNDERDEFINED || self.s_status(b) == S_UNDERDEFINED {
                    self.create_candidate_constraints(run, a, b, t, tolerances, mask);
                }
            }
        }
    }

    /// `legal_constraint(T, a, b, mask)` (0x2963e0): not the same number (+48) other than 0, `DCM2_con_allowed(T, G1,
    /// G2, mask)` with the smaller type first, two rigid splines for IDENTICAL, and an application pointer for a
    /// geometry with bit 2 of +32 (the port writes only bit 0 of +32, thus the test passes). O(1).
    pub(super) fn legal_constraint(&self, t: i32, a: Id<GNode>, b: Id<GNode>, mask: i32) -> bool {
        let number = self.g_nodes[a].number;
        if self.g_nodes[b].number == number && number != 0 {
            return false;
        }
        let (ka, kb) = (self.geometry(a).kind.0, self.geometry(b).kind.0);
        let (s, l) = if ka > kb { (b, a) } else { (a, b) };
        let bits = [self.geometry(s).type_bit, self.geometry(l).type_bit];
        let (small, large) = (self.geometry(s).kind.0, self.geometry(l).kind.0);
        if !con_allowed(t, small, large, mask, bits) {
            return false;
        }
        if t == 8 && small == GeometryKind::SPLINE.0 {
            not_ported("the rigid test of two splines in legal_constraint", 0x29_63e0);
        }
        true
    }

    /// The candidate of a pair in the walk of the first list in `generate_constraints` (0x29fd20, the decompiled lines
    /// 101 thru 160) and in `create_candidate_constraints` (0x29f980): the two nodes in the order of their types
    /// (the smaller type first, a first for the same type), then the test of the type. O(1) plus the check.
    fn create_candidate_pair(
        &mut self,
        run: &mut AutoconRun,
        t: i32,
        a: Id<GNode>,
        b: Id<GNode>,
        tolerances: [f64; 2],
    ) {
        let (ka, kb) = (self.geometry(a).kind.0, self.geometry(b).kind.0);
        let (g1, g2) = if ka <= kb { (a, b) } else { (b, a) };
        let [linear, angular] = tolerances;
        let view = self.bond_globals().view;
        let (b1, b2) = (self.bond_geometry(g1), self.bond_geometry(g2));
        let dimension = match t {
            2 => super::super::failure::rig::geometries_concentric(&b1, &b2, linear, &view).then_some(2),
            4 => super::super::failure::rig::geometries_parallel(&b1, &b2, angular, &view).then_some(4),
            5 => super::super::failure::rig::geometries_perpendicular(&b1, &b2, angular, &view).then_some(5),
            8 => crate::construct::identical::identical(&b1, &b2, linear, angular, false, &view).then_some(6),
            12 => crate::construct::identical::equal_radii(&b1, &b2, linear, &view).then_some(12),
            6 | 7 => {
                self.create_candidate_coin_or_tan(run, g1, g2, t, linear);
                None
            }
            18 => {
                self.create_candidate_normal(run, g1, g2, tolerances);
                None
            }
            _ => None,
        };
        if let Some(d) = dimension {
            self.check_and_add_constraint(run, d, g1, g2);
        }
    }

    /// `DCM2_idimension_system::create_candidate_normal(a, b, L, A)` (0x29b1e0). O(k) checks for k pairs.
    ///
    /// 1. The manager globals +88 and +96 get L and A of the candidates, then `DCM2_gm_generate_dimensions(G1, G2, h1,
    ///    h2, 20, true)` (0x5aca50) gives the pairs of help points of the normal, then +88 and +96 get their values
    ///    again.
    /// 2. With option 10090 (`FAUTOCON_HELP_POINTS`) at 1, or one pair or less: each pair with L > |h1 − h2| (the
    ///    vectors of slot 3 with `true`, `comisd` with `ja`) gives a NORMAL `DCM2_help_point_dimension` (the type 18).
    ///    The help point of a geometry type more than 1 goes into it, and the dimension goes to
    ///    `check_and_add_constraint(a, b)`.
    ///
    /// # Panics
    ///
    /// For the nearest pair of option 10090 off with two pairs or more (the slot 84 of each geometry, task C.1km), and
    /// for the pairs of `DCM2_gm_generate_dimensions` that the port does not have.
    fn create_candidate_normal(&mut self, run: &mut AutoconRun, a: Id<GNode>, b: Id<GNode>, tolerances: [f64; 2]) {
        let [linear, angular] = tolerances;
        let mut globals = self.bond_globals();
        let view = globals.view;
        globals.linear = linear;
        globals.angular = angular;
        globals.view.angular = angular;
        let (ga, gb) = (self.bond_geometry(a), self.bond_geometry(b));
        let (ka, kb) = (ga.kind.0, gb.kind.0);
        let pairs = crate::measure::generate_dimensions::gm_generate_dimensions(&ga, &gb, 20, true, &globals);
        if self.globals.options.get(AUTOCON_HELP_POINTS) != 1 && pairs.len() > 1 {
            not_ported("the nearest pair of create_candidate_normal", 0x29_b1e0);
        }
        let ends: Vec<[HelpEnd; 2]> = pairs
            .iter()
            .map(|(h1, h2)| [HelpEnd::of(h1, &ga, &view), HelpEnd::of(h2, &gb, &view)])
            .collect();
        for [e1, e2] in ends {
            let point = |e: HelpEnd| d3u::geom::Vec2::new(e.point[0], e.point[1]);
            if crate::branch::jbe(linear, (point(e1) - point(e2)).length()) {
                continue;
            }
            let help = [(ka > 1).then_some(e1), (kb > 1).then_some(e2)];
            self.check_and_add_with_help(run, 18, help, a, b);
        }
    }

    /// `DCM2_idimension_system::create_candidate_constraints(a, b, T, L, A, mask)` (0x29f980): the tests of
    /// `legal_constraint` (inlined), then [`Self::create_candidate_pair`]. O(1) plus the check.
    fn create_candidate_constraints(
        &mut self,
        run: &mut AutoconRun,
        a: Id<GNode>,
        b: Id<GNode>,
        t: i32,
        tolerances: [f64; 2],
        mask: i32,
    ) {
        if self.legal_constraint(t, a, b, mask) {
            self.create_candidate_pair(run, t, a, b, tolerances);
        }
    }

    /// `DCM2_idimension_system::create_candidate_coin_or_tan(a, b, T, L)` (0x29f270): for a point or a line with a
    /// point or a line, the distance of the position (slot 50) of the geometry of the smaller type to the other
    /// geometry (`DCM2_gm_distance_to_point`, 0x5c2ec0). If L is more than it, the plain dimension of T goes to
    /// `check_and_add_constraint(a, b)`. O(1) plus the check.
    ///
    /// # Panics
    ///
    /// For the other geometries: the pairs of help points of `DCM2_gm_generate_dimensions` and the help point
    /// dimensions (task C.1fl).
    fn create_candidate_coin_or_tan(&mut self, run: &mut AutoconRun, a: Id<GNode>, b: Id<GNode>, t: i32, linear: f64) {
        let (ka, kb) = (self.geometry(a).kind.0, self.geometry(b).kind.0);
        if (ka | kb) as u32 > 1 {
            self.create_help_point_candidates(run, a, b, t, linear);
            return;
        }
        let (p, other) = if kb < ka { (b, a) } else { (a, b) };
        let view = self.bond_globals().view;
        let position = self.bond_geometry(p).value(&view);
        let distance = crate::measure::geometries::gm_distance_to_point(position, &self.bond_geometry(other), &view);
        if linear > distance {
            self.check_and_add_constraint(run, t, a, b);
        }
    }

    /// The help point path of `create_candidate_coin_or_tan` (0x29f270, the decompiled lines 39 thru 112) for a
    /// geometry type more than 1: the pairs of `DCM2_gm_generate_dimensions(G1, G2, h1, h2, 20, false)` (0x5aca50).
    /// O(k) checks for k pairs.
    ///
    /// With option 10090 (`FAUTOCON_HELP_POINTS`) at 1, or one pair or less: each pair with |h1 − h2| less than L (the
    /// vectors of slot 3 with `true`) gives a `DCM2_help_point_dimension` of T (0x3880d0). The help point of a
    /// geometry type more than 1 goes into it (`set_help_point_1`, slot 7 for the second), and the dimension goes to
    /// `check_and_add_constraint(a, b)`.
    ///
    /// # Panics
    ///
    /// For TANGENT of two ellipses and for the nearest pair of option 10090 off (task C.1fl), and for the pairs of
    /// `DCM2_gm_generate_dimensions` that the port does not have.
    fn create_help_point_candidates(&mut self, run: &mut AutoconRun, a: Id<GNode>, b: Id<GNode>, t: i32, linear: f64) {
        let globals = self.bond_globals();
        let view = globals.view;
        let (ga, gb) = (self.bond_geometry(a), self.bond_geometry(b));
        let (ka, kb) = (ga.kind.0, gb.kind.0);
        let pairs = crate::measure::generate_dimensions::gm_generate_dimensions(&ga, &gb, 20, false, &globals);
        if self.globals.options.get(AUTOCON_HELP_POINTS) != 1 && pairs.len() > 1 {
            not_ported("the nearest pair of create_candidate_coin_or_tan", 0x29_f270);
        }
        let ends: Vec<[HelpEnd; 2]> = pairs
            .iter()
            .map(|(h1, h2)| [HelpEnd::of(h1, &ga, &view), HelpEnd::of(h2, &gb, &view)])
            .collect();
        for [e1, e2] in ends {
            let point = |e: HelpEnd| d3u::geom::Vec2::new(e.point[0], e.point[1]);
            let (v2, v1) = (point(e2), point(e1));
            if crate::branch::jbe(linear, (v1 - v2).length()) {
                continue;
            }
            if t == 7 && ka == 3 && kb == 3 {
                not_ported("the TANGENT of two ellipses in create_candidate_coin_or_tan", 0x29_f270);
            }
            let help = [(ka > 1).then_some(e1), (kb > 1).then_some(e2)];
            self.check_and_add_with_help(run, t, help, a, b);
        }
    }

    /// `DCM2_idimension_system::check_constraint(D, g1, g2)` (0x29a5c0). With option 10100 not 1: the result of
    /// `check_d(null, D, g1, g2)` (0x2dd0d0) is not 2 (`DCM_CHECK_RESULT_NOT_POSSIBLE`). With option 10100 at 1:
    /// `existing_constraint` gives `false` (task C.1fl). O(n) plus the check.
    ///
    /// `check_d`: `pre_check_d_node(&T, D, last command 9, g1, g2)`, then `DCM2_dm_allowed(T, G1, G2)` (`false` gives
    /// 1), then `DCM2_idimension_system::check(D, T, g1, g2, null, null)` (0x2dcf90). After the check, the original of
    /// each spline (g1 first) gets `DCM2_spline::set_from_previous` (0x5dd310): the curve "previous" goes back into the
    /// curve of the spline.
    pub(super) fn check_constraint(&mut self, p: Id<Partition>, dimension: i32, g1: Id<GNode>, g2: Id<GNode>) -> bool {
        self.check_constraint_with(p, dimension, [None, None], g1, g2)
    }

    /// [`Self::check_constraint`] with the help points of a `DCM2_help_point_dimension`. O(n) plus the check.
    fn check_constraint_with(
        &mut self,
        p: Id<Partition>,
        dimension: i32,
        help: Help,
        g1: Id<GNode>,
        g2: Id<GNode>,
    ) -> bool {
        if self.globals.options.get(AUTOCON_MAX_CONSTRAINTS) == 1 {
            not_ported("existing_constraint of check_constraint", 0x29_a5c0);
        }
        let result = self.autocon_check_d(p, dimension, help, g1, g2);
        for g in [g1, g2] {
            if self.geometry(g).kind == GeometryKind::SPLINE {
                // Slot 62 of the g node (the original), then slot 51 of its node data (the spline):
                // `DCM2_spline::set_from_previous` (0x5dd310) copies the curve "previous" (+2816) into +520.
                let original = self.split_original(g);
                let spline = self.spline_mut(original);
                spline.curve = spline.previous.clone();
            }
        }
        result != super::super::check::NOT_POSSIBLE
    }

    /// `DCM2_idimension_system::check_d(null, D, g1, g2)` (0x2dd0d0). The result is a `DCM_check_result` value. O(n)
    /// plus the check. The help points of a help point dimension go to the check d node.
    pub(super) fn autocon_check_d(
        &mut self,
        p: Id<Partition>,
        dimension: i32,
        help: Help,
        g1: Id<GNode>,
        g2: Id<GNode>,
    ) -> i32 {
        let mut kind = ConstraintKind(dimension);
        let executing = self.partitions[p].last_command == 9;
        let result = self.pre_check_d_node(&mut kind, executing, [g1, g2], [None, None], None);
        if result != 0 {
            return result;
        }
        if !self.allowed_pair_of(kind, g1, g2) {
            return super::super::check::UNKNOWN;
        }
        self.idim_check_with_value(p, kind, g1, g2, false, CheckDimension::Plain(kind), 0.0, help)
    }

    /// `DCM2_idimension_system::check_and_add_constraint(D, g1, g2)` (0x29a6e0 and 0x29eb80). O(n) plus the check.
    ///
    /// 1. `check_constraint`: a failure deletes the candidate.
    /// 2. The weight: 0.0 for a COINCIDENT of two geometries of one type and for the types that are not COINCIDENT,
    ///    TANGENT, or NORMAL. Else slot 22 of the dimension (`autocon_weight`, 0x380c70): the callback
    ///    `autocon_weight(T, g1, g2, ag1, ag2, null, null, 0.0, 0.0)`. A weight less than −A (the angular resolution,
    ///    manager globals +96) deletes the candidate, and a negative weight becomes 0.0.
    /// 3. With option 10110 off and option 10100 not 1, COINCIDENT, TANGENT, and NORMAL take the first pair of the
    ///    identity classes of g1 and g2 (the array +3080) with a weight of −A or more (task C.1fl).
    /// 4. The priority: for each of g1 and g2 in the third list (+2984), its count minus its position.
    /// 5. The counter of the manager (+36) gets 1 more, and the candidate goes onto the stack +3048.
    pub(super) fn check_and_add_constraint(
        &mut self,
        run: &mut AutoconRun,
        dimension: i32,
        g1: Id<GNode>,
        g2: Id<GNode>,
    ) {
        self.check_and_add_with_help(run, dimension, [None, None], g1, g2);
    }

    /// [`Self::check_and_add_constraint`] of a `DCM2_help_point_dimension` with the help points `help` (the position
    /// of the help point of a circle at the index of its end). The help points go to the check, to the weight, and to
    /// the candidate. O(n) plus the check.
    ///
    /// # Panics
    ///
    /// For a pair of the identity classes that is not (g1, g2) with help points: slot 32 of the help points and slots
    /// 14 and 15 of the dimension move them to the new geometries (task C.1fl).
    fn check_and_add_with_help(
        &mut self,
        run: &mut AutoconRun,
        dimension: i32,
        help: Help,
        g1: Id<GNode>,
        g2: Id<GNode>,
    ) {
        if !self.check_constraint_with(run.p, dimension, help, g1, g2) {
            return;
        }
        let v49 = self.globals.options.flag(AUTOCON_V49);
        let max = self.globals.options.get(AUTOCON_MAX_CONSTRAINTS) == 1;
        let angular = self.globals.resolutions.angular;
        let (n1, n2, weight) = if !v49 && !max && matches!(dimension, 6 | 7 | 18) {
            match self.identity_pair(run, dimension, help, g1, g2) {
                Some(found) => found,
                None => return,
            }
        } else {
            let w = self.candidate_weight(dimension, help, g1, g2);
            if w < -angular {
                return;
            }
            (g1, g2, if w < 0.0 { 0.0 } else { w })
        };
        if help != [None, None] && (n1, n2) != (g1, g2) {
            not_ported("the help points of an other pair of the identity classes", 0x29_a6e0);
        }
        let (g1, g2) = (n1, n2);
        let priority = self.autocon_priority(&run.lists[2], g1, g2);
        self.globals.geometry_counter = self.globals.geometry_counter.wrapping_add(1);
        run.candidates.push(Candidate {
            kind: dimension,
            weight,
            priority,
            measured: None,
            measure_stop: None,
            help,
            nodes: [Some(g1), Some(g2), None, None],
            node: None,
            creation: self.globals.geometry_counter,
        });
    }

    /// The weight of a candidate in `check_and_add_constraint` (0x29a6e0): 0.0 for a COINCIDENT of two geometries of
    /// one type and for the types that are not COINCIDENT, TANGENT, or NORMAL, else [`Self::autocon_weight`]. O(1).
    ///
    /// # Panics
    ///
    /// For SYMMETRIC: the original stops (`BUG()`).
    fn candidate_weight(&self, dimension: i32, help: Help, g1: Id<GNode>, g2: Id<GNode>) -> f64 {
        let same = self.geometry(g1).kind == self.geometry(g2).kind;
        if same && dimension == 6 {
            return 0.0;
        }
        assert!(
            dimension != 9,
            "check_and_add_constraint (0x29a6e0) of a SYMMETRIC stops the original (BUG)"
        );
        if matches!(dimension, 6 | 7 | 18) {
            self.autocon_weight(dimension, help, g1, g2)
        } else {
            0.0
        }
    }

    /// The identity class pairs of `check_and_add_constraint` (0x29a6e0, the decompiled lines 39 thru 88): with
    /// option 10110 off and option 10100 not 1, COINCIDENT, TANGENT, and NORMAL take the first pair (n1, n2) of the
    /// entries of the identity classes of g1 and g2 in the array +3080 (n1 outside) with a weight of −A or more. The
    /// result is the pair and its weight (not less than 0.0), or `None`. O(m²) weights.
    fn identity_pair(
        &self,
        run: &AutoconRun,
        dimension: i32,
        help: Help,
        g1: Id<GNode>,
        g2: Id<GNode>,
    ) -> Option<(Id<GNode>, Id<GNode>, f64)> {
        let array = run
            .identicals
            .as_ref()
            .expect("the array of the identity classes (+3080)");
        let entry = |g: Id<GNode>| {
            let class = self.g_nodes[g].identity_class;
            let k = usize::try_from(class - 1).expect("a candidate has an identity class more than 0");
            &array[k]
        };
        let angular = self.globals.resolutions.angular;
        for &n1 in entry(g1) {
            for &n2 in entry(g2) {
                let w = self.candidate_weight(dimension, help, n1, n2);
                if -angular <= w {
                    return Some((n1, n2, if w > 0.0 { w } else { 0.0 }));
                }
            }
        }
        None
    }

    /// The priority of a candidate in `check_and_add_constraint` (0x29a6e0, the decompiled lines 197 thru 233): for
    /// each of g1 and g2 in the third list, the count of the list minus its position (the position from 0). The sum
    /// is a double. O(n).
    fn autocon_priority(&self, list: &[Id<GNode>], g1: Id<GNode>, g2: Id<GNode>) -> f64 {
        let count = f64::from(i32::try_from(list.len()).unwrap_or(i32::MAX));
        let score = |g: Id<GNode>| {
            let mut value = count;
            for &n in list {
                if n == g {
                    return value;
                }
                value -= 1.0;
            }
            0.0
        };
        let first = score(g1);
        first + score(g2)
    }

    /// Slot 22 of a plain `DCM2_dimension`, `autocon_weight(g1, g2, G1, G2)` (0x380c70): the callback
    /// `autocon_weight(T, g1, g2, ag1, ag2, null, null, 0.0, 0.0)`. The slot of a `DCM2_help_point_dimension`
    /// (0x381140) gives the help points of `set_output_vars_1` and `set_output_vars_2` ([`HelpEnd::outputs`]: the
    /// position of the help point of a circle or an ellipse, and the parameter of an ellipse). O(1).
    fn autocon_weight(&self, dimension: i32, help: Help, g1: Id<GNode>, g2: Id<GNode>) -> f64 {
        let d_type = DType::try_from(ffi::DCM_d_type(dimension)).expect("a candidate has a public type");
        let nodes = [Some(g1), Some(g2)].map(|g| g.map(super::super::delete::g_node_handle));
        let apps: [AppPtr; 2] = [self.geometry(g1).app, self.geometry(g2).app];
        let (points, values) = HelpEnd::outputs(help);
        self.app.autocon_weight(d_type, nodes, apps, points, values)
    }

    /// `DCM2_dm_allowed(type, G1, G2)` (0x38b500) of the geometries of two g nodes. O(1).
    fn allowed_pair_of(&self, kind: ConstraintKind, g1: Id<GNode>, g2: Id<GNode>) -> bool {
        use super::super::dimension_edit::Facts;
        let facts = |g: Id<GNode>| Facts {
            geometry: self.geometry(g),
            node: g,
        };
        crate::measure::allowed::allowed_two(kind, &facts(g1), &facts(g2))
    }
}

/// `DCM2_con_allowed(T, G1, G2, mask)` (0x38d8b0) with the types `small` and `large` in their order (the function
/// takes the smaller type first). `bits` are the type bits of the two geometries in the order of the call: the
/// geometry of the smaller type first. O(1).
///
/// The type 10 gives `false`. CONCENTRIC: two types of 0, 2, 3, and 12 but not two points. PARALLEL and
/// PERPENDICULAR: the two in the directed mask. COINCIDENT: a point and a geometry that is not a point, and not the
/// type 17. TANGENT and NORMAL: a larger type of 2 thru 6 or 12, and a smaller type that is not a point. IDENTICAL:
/// one type (or the two with a bit of 0x404), but not the type 4. EQUAL_RADIUS: two of the types 2 and 12. The types
/// 44 and 45: two ellipses.
pub(super) fn con_allowed(t: i32, small: i32, large: i32, mask: i32, bits: [u32; 2]) -> bool {
    if small == 10 || large == 10 {
        return false;
    }
    let [first, second] = bits;
    match t {
        2 => {
            let ok = |k: i32| (0..=12).contains(&k) && 0x100D >> k & 1 != 0;
            !(small == 0 && large == 0) && ok(small) && ok(large)
        }
        4 | 5 => {
            super::classes::in_directed_mask(GeometryKind(small), mask)
                && super::classes::in_directed_mask(GeometryKind(large), mask)
        }
        6 => small != 17 && large != 17 && large != 0 && small == 0,
        7 | 18 => (large == 12 || (2..=6).contains(&large)) && small != 0,
        8 => {
            let mut ok = small == large;
            if !ok && first & 0x404 != 0 {
                ok = second & 0x404 != 0;
            }
            ok && small != 4
        }
        12 => matches!(small, 2 | 12) && matches!(large, 2 | 12),
        44 | 45 => small == 3 && large == 3,
        _ => false,
    }
}
