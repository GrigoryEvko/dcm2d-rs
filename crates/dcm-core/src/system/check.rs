//! The check of a dimension type on geometries: `DCM_check_type(ds, type, g1, g2, g3, g4)` (0x39a8f0).
//!
//! The path of the original: `dimension_system::check(type, g1, g2, g3, g4)` (0x3a1b80) calls
//! `DCM2_idim_sys_manager::check(type, g1, g2, g3, g4)` (0x691b50). That function makes a `DCM2_dimension(type, 0.0,
//! DCM_DIMENSION_NON_RIGID)` and calls `DCM2_idim_sys_manager::check(null, g1, g2, g3, g4, dimension)` (0x690530).
//!
//! The port has the steps before the test of the dimension: the deletes of the two checkers, the part replacement, the
//! two fast answers, and the refresh of each partition. For two geometries, the port has
//! `DCM2_idim_sys_manager::pre_check_d_node` (0x68acf0), `DCM2_dm_allowed`, the computed test, the jiggle of a
//! stale partition, the temporary d node (refer to [`super::check_d_node`]), and the second jiggle. For one geometry,
//! the port has `check_r` (0x2dd760) with its temporary r node. The test stops by name for the paths of three and four
//! geometries.
//!
//! The results of the check are the integer values of `DCM_check_result`: 0 `DCM_CHECK_POSSIBLE`, 1
//! `DCM_CHECK_UNKNOWN`, 2 `DCM_CHECK_NOT_POSSIBLE`, and 3 `DCM_CHECK_NOT_EVALUATED`.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_types::AppPtr;
use dcm_types::enums::CheckResult;

use super::check_d_node::NodeMover;
use super::nodes::{FixedState, GNode};
use super::{Partition, System};
use crate::measure::allowed::allowed_two;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::view::ApplyState;

/// The dimension type that the check refuses at once: the result is `DCM_CHECK_RESULT_UNKNOWN`.
const REFUSED_TYPE: i32 = 25;
/// The type bits of `pre_check_d_node` (the mask −262274 = 0xFFFFFFFFFFFBFF7E): a bit is clear only for the types
/// 0, 7, and 18 (DISTANCE, TANGENT, and NORMAL). These three types refuse an ellipse and a circle.
const NOT_DISTANCE_LIKE: u64 = 0xFFFF_FFFF_FFFB_FF7E;
/// The internal status 12 of a g node: `pre_check_d_node` counts it as fixed.
const STATUS_12: i32 = 12;
/// The geometry type that the slots 24 of `pre_check_d_node` give for a missing third or fourth geometry.
const NO_GEOMETRY: i32 = 23;

/// The result 0 of the check: `DCM_CHECK_POSSIBLE`.
pub(crate) const POSSIBLE: i32 = 0;
/// The result 1 of the check: `DCM_CHECK_UNKNOWN`.
pub(crate) const UNKNOWN: i32 = 1;
/// The result 2 of the check: `DCM_CHECK_NOT_POSSIBLE`.
pub(crate) const NOT_POSSIBLE: i32 = 2;
/// The result 3 of the check: `DCM_CHECK_NOT_EVALUATED`.
pub(crate) const NOT_EVALUATED: i32 = 3;

/// The dimension of a check (`DCM2_idim_sys_manager::check`, 0x690530).
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum CheckDimension {
    /// A `DCM2_dimension(type, 0.0, DCM_DIMENSION_NON_RIGID)`: `DCM_check_type` (0x691b50), and `DCM_check_directed`
    /// with no vector (0x691970)
    Plain(ConstraintKind),
    /// A `DCM2_directed_dimension(vector)` (0x387d70) of `DCM_check_directed` (0x691970): a DISTANCE with the fixed
    /// direction `vector`
    Directed(Vec2),
    /// No dimension: `DCM_check_dimension` gives an application pointer, and the callback `dimension_type`
    /// (`DCM2_frustum_dimension_type`) gives the type
    App(AppPtr),
}

/// Return the `DCM_check_result` of an integer result of the check.
///
/// # Panics
///
/// For a value that is not 0 thru 3.
fn check_result(value: i32) -> CheckResult {
    match value {
        POSSIBLE => CheckResult::Possible,
        UNKNOWN => CheckResult::Unknown,
        NOT_POSSIBLE => CheckResult::NotPossible,
        NOT_EVALUATED => CheckResult::NotEvaluated,
        other => panic!("the check result {other} is not a DCM_check_result"),
    }
}

impl<F: Application> System<F> {
    /// `DCM2_idim_sys_manager::check(type, g1, g2, g3, g4)` (0x691b50): the check of the dimension type `kind` on the
    /// geometries. `g[0]` must not be null. O(n) nodes of the refresh.
    ///
    /// The function deletes the re-evaluate checker and the dynamic checker, then calls the check of a dimension
    /// (0x690530) with the part replacements of the four g nodes. Refer to `Self::check_dimension`.
    ///
    /// # Panics
    ///
    /// For the panics of `Self::check_dimension`.
    pub fn check_type(&mut self, kind: i32, g: [Option<Id<GNode>>; 4]) -> CheckResult {
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        let replaced = self.part_replacement(g);
        self.check_dimension(CheckDimension::Plain(ConstraintKind(kind)), replaced)
    }

    /// `DCM_check_directed(ds, g1, g2, vector)` (0x39a900): the C++ method (0x3a1db0) calls
    /// `DCM2_idim_sys_manager::check(DISTANCE, g1, g2, null, vector, null)` (0x691970). O(n) nodes of the refresh.
    ///
    /// The function deletes the two checkers and takes the part replacements of g1 and g2. With a vector, the
    /// dimension is a `DCM2_directed_dimension(vector)` (0x387d70), else a plain DISTANCE: then the check is the
    /// check of [`Self::check_type`]. Refer to the private function `check_dimension`.
    ///
    /// # Panics
    ///
    /// For the panics of the check of two geometries.
    pub fn check_directed(&mut self, g1: Id<GNode>, g2: Id<GNode>, vector: Option<[f64; 2]>) -> CheckResult {
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        let replaced = self.part_replacement([Some(g1), Some(g2), None, None]);
        let dimension = vector.map_or(CheckDimension::Plain(ConstraintKind::DISTANCE), |[x, y]| {
            CheckDimension::Directed(Vec2::new(x, y))
        });
        self.check_dimension(dimension, replaced)
    }

    /// `DCM_check_dimension(ds, ad, g1, g2, g3, g4)` (0x39a8e0): the C++ method (0x3a1930) calls
    /// `DCM2_idim_sys_manager::check(ad, g1, g2, g3, g4, null)` (0x690530) directly. The callback `dimension_type`
    /// gives the type, and the null dimension selects the path of `a3` in `pre_check_d_node`. Refer to the private
    /// function `check_dimension`. O(n) nodes of the refresh.
    ///
    /// The temporary d node or r node of the check gets the application pointer, and the callbacks of the d node
    /// constructor and of its `update_cache(true)` read it.
    ///
    /// # Panics
    ///
    /// For the panics of the check.
    pub fn check_application_dimension(&mut self, ad: AppPtr, g: [Option<Id<GNode>>; 4]) -> CheckResult {
        self.check_dimension(CheckDimension::App(ad), g)
    }

    /// `DCM2_idim_sys_manager::check(ad, g1, g2, g3, g4, dimension)` (0x690530) for the dimension `dimension`. O(n)
    /// nodes of the refresh.
    ///
    /// 1. The function deletes the two checkers again, and takes the part replacements again.
    /// 2. The type: the callback `dimension_type` for an application pointer, else the type of the dimension (+8).
    /// 3. The type 25 gives `DCM_CHECK_RESULT_UNKNOWN`, and `g1 == g2` gives `DCM_CHECK_RESULT_NOT_POSSIBLE`, with no
    ///    refresh.
    /// 4. The partition of each g node that is not null, in the sequence g1 thru g4, gets the refresh
    ///    `update_cache(true, 1, 0, 15, null)` (0x63acd0) if its cache status is not 1.
    /// 5. The test of the dimension: [`Self::check_r`] for one geometry, and [`Self::check_two`] for two geometries.
    ///
    /// # Panics
    ///
    /// For three or four geometries (task T.4), and for the panics of the refresh, of [`Self::check_r`], and of
    /// [`Self::check_two`].
    fn check_dimension(&mut self, dimension: CheckDimension, g: [Option<Id<GNode>>; 4]) -> CheckResult {
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        let g = self.part_replacement(g);
        let kind = match dimension {
            CheckDimension::Plain(kind) => kind.0,
            CheckDimension::Directed(_) => ConstraintKind::DISTANCE.0,
            CheckDimension::App(ad) => self.app.dimension_type(ad) as i32,
        };
        if kind == REFUSED_TYPE {
            return CheckResult::Unknown;
        }
        if g[0] == g[1] {
            return CheckResult::NotPossible;
        }
        for node in g.into_iter().flatten() {
            let p = self.partition_of(node);
            self.use_g2(p);
            if self.globals.cache_status != 1 {
                self.refresh_partition_with(p, true, 1, 15);
            }
        }
        let result = match g {
            [Some(g1), None, _, _] => check_result(self.check_r(g1, dimension)),
            [_, _, Some(_), _] => {
                panic!("the check of three or four geometries (0x690530) of DCM_check_type comes with task T.4")
            }
            [Some(g1), Some(g2), None, _] => check_result(self.check_two(ConstraintKind(kind), g1, g2, dimension)),
            [None, ..] => unreachable!("DCM2_part_replacement (0x797290) gives a first g node that is not null"),
        };
        // The measures of `check_d_node` read a geometry with no cache through the application (measured with `gdb`
        // in the CAD model of the seed 16123: `line_direction` and `line_point` of a part child in
        // `DCM2_dm_distance`). These reads are callbacks of this call, thus they go before the return.
        self.send_frustum_reads();
        result
    }

    /// `DCM2_idimension_system::check_r(ad, dimension, g)` (0x2dd760) in the partition P of `g`: the check of a
    /// dimension on one geometry. The result is a `DCM_check_result` value. O(1) plus the jiggle of the check.
    ///
    /// 1. If `e_status` of P is not 1, or the internal status of `g` is 11 or less, the result is 3.
    /// 2. The internal status 12, or a fixed `g` (+140 is 0), gives 2.
    /// 3. The type: the callback `dimension_type` again for an application pointer, else the type of the dimension.
    ///    The type 37, a type that `DCM2_dm_allowed(type, G, null)` refuses, and the lock types 32 thru 34 give
    ///    `e_status`, thus 1.
    /// 4. Else the temporary r node of [`Self::idim_check_r`]: the application pointer of `DCM_check_dimension` with
    ///    no dimension, or the dimension of the value 0.0 with no application pointer.
    fn check_r(&mut self, g: Id<GNode>, dimension: CheckDimension) -> i32 {
        let p = self.partition_of(g);
        let e_status = self.partitions[p].e_status;
        if e_status != 1 || self.s_status(g) <= 11 {
            return NOT_EVALUATED;
        }
        if self.s_status(g) == STATUS_12 || self.g_nodes[g].fixed == FixedState::FIXED {
            return NOT_POSSIBLE;
        }
        let (kind, ad, value) = match dimension {
            CheckDimension::App(ad) => (ConstraintKind(self.app.dimension_type(ad) as i32), ad, None),
            CheckDimension::Plain(kind) => (kind, AppPtr::NULL, Some(0.0)),
            // The type of a `DCM2_directed_dimension` (+8) is DISTANCE.
            CheckDimension::Directed(_) => (ConstraintKind::DISTANCE, AppPtr::NULL, Some(0.0)),
        };
        let facts = super::dimension_edit::Facts {
            geometry: self.geometry(g),
            node: g,
        };
        let allowed = crate::measure::allowed::allowed_one(kind, &facts);
        if kind.0 == 37 || !allowed || (32..=34).contains(&kind.0) {
            return e_status;
        }
        self.idim_check_r_with(p, kind, g, ad, value)
    }

    /// The tail of `DCM2_idim_sys_manager::check` (0x690530, the decompiled lines 604 thru 717) for the two g nodes
    /// `g1` and `g2` and the dimension type `kind`. The result is a `DCM_check_result` value. O(n) plus the jiggles.
    ///
    /// 1. [`Self::pre_check_d_node`] with the flag of a changed type: a result that is not 0 is the result. A null
    ///    dimension (an application pointer) takes the path of `a3` (the test `!a2` of 0x68acf0).
    /// 2. `DCM2_dm_allowed(type, G1, G2)` (0x38b500) of the type after step 1: `false` gives 1.
    /// 3. If `DCM2_g_node_util::computed` ([`Self::util_computed`]) is `false` for g1 or g2, the result is 3.
    /// 4. The partition of g1, then of g2, with the stale byte +2805: [`Self::jiggle_stale_for_check`] with the start
    ///    1 for g1 and 2 for g2.
    /// 5. A `DCM2_node_mover` moves g2 to the head of the unknown list (+56) of the partition P of g1, then
    ///    [`Self::idim_check`] in P.
    /// 6. If the result is 2: g2 goes back, the starts of the second jigglers are set
    ///    ([`Self::set_second_jiggle_factor_starts`]), the partition of g1 and then of g2 gets
    ///    [`Self::jiggle_evaluated_for_check`], g2 moves again, and [`Self::idim_check`] gives the result.
    /// 7. g2 goes back to its list, before its old next node. A g2 at the head of its list thus becomes its tail.
    ///
    /// Measured with `gdb` in the CAD models of the seeds 1096, 17732, 6111, 3625, and 11129: each measure of
    /// `measure_dimension` (0x2dabf0) in the two calls of `check_d_node` agrees bit for bit (for example 0x0, then
    /// 0x3cac000000000000 in the state 6 and 0x3c90000000000000 in the state 9 for 1096), and the moved node is at the
    /// tail of the resolved list after the check (11129).
    ///
    /// # Panics
    ///
    /// For the panics of the steps.
    fn check_two(&mut self, kind: ConstraintKind, g1: Id<GNode>, g2: Id<GNode>, dimension: CheckDimension) -> i32 {
        let mut kind = kind;
        let mut changed = false;
        let null_dimension = matches!(dimension, CheckDimension::App(_));
        let result = self.pre_check_d_node(&mut kind, null_dimension, [g1, g2], [None, None], Some(&mut changed));
        if result != POSSIBLE {
            return result;
        }
        if !self.allowed_pair(kind, g1, g2) {
            return UNKNOWN;
        }
        if !self.util_computed(g1) || !self.util_computed(g2) {
            return NOT_EVALUATED;
        }
        self.jiggle_stale_for_check(g1, 1);
        self.jiggle_stale_for_check(g2, 2);
        let p1 = self.partition_of(g1);
        let mut mover = NodeMover::new(g2, self.partitions[p1].unknown);
        self.mover_move(&mut mover);
        let mut result = self.idim_check(p1, kind, g1, g2, changed, dimension);
        if result == NOT_POSSIBLE {
            self.mover_move_back(&mut mover);
            self.set_second_jiggle_factor_starts();
            self.jiggle_evaluated_for_check(g1);
            self.jiggle_evaluated_for_check(g2);
            self.mover_move(&mut mover);
            result = self.idim_check(p1, kind, g1, g2, changed, dimension);
        }
        self.mover_move_back(&mut mover);
        result
    }

    /// The second jiggle of `DCM2_idim_sys_manager::check` (0x690530, for example 0x691865 thru 0x69189a): if the
    /// byte +2806 of the partition of `g` is set, it becomes 0. Then `set_apply_transforms(9)`,
    /// `jiggle_and_recompute(true, true, false, false)` with the second jiggler, and `set_apply_transforms(0)`. The
    /// jiggled positions stay in the transforms of the state 9 for the next checks. O(n) plus the compute.
    pub(crate) fn jiggle_evaluated_for_check(&mut self, g: Id<GNode>) {
        let p = self.partition_of(g);
        if !self.partitions[p].evaluated {
            return;
        }
        self.partitions[p].evaluated = false;
        self.set_apply_transforms(p, ApplyState(9));
        self.jiggle_and_recompute(p, true, true, false, false);
        self.set_apply_transforms(p, ApplyState(0));
    }

    /// `DCM2_dm_allowed(type, G1, G2)` (0x38b500) of the geometries of two g nodes. O(1).
    fn allowed_pair(&self, kind: ConstraintKind, g1: Id<GNode>, g2: Id<GNode>) -> bool {
        use super::dimension_edit::Facts;
        let facts = |g: Id<GNode>| Facts {
            geometry: self.geometry(g),
            node: g,
        };
        allowed_two(kind, &facts(g1), &facts(g2))
    }

    /// The jiggle of a stale partition in `DCM2_idim_sys_manager::check` (0x690530, for example 0x691336 thru
    /// 0x691392): if the byte +2805 of the partition of `g` is set, it becomes 0. Then `set_apply_transforms(6)`, the
    /// member jiggler gets `reset(start)` (0x665b60), `jiggle_and_recompute(true, false, false, false)`, the jiggler
    /// gets `reset(1)`, and `set_apply_transforms(0)`. O(n) plus the compute.
    pub(crate) fn jiggle_stale_for_check(&mut self, g: Id<GNode>, start: i32) {
        let p = self.partition_of(g);
        if !self.partitions[p].stale {
            return;
        }
        self.partitions[p].stale = false;
        self.set_apply_transforms(p, ApplyState(6));
        self.partitions[p].jiggler.reset_to(start);
        self.jiggle_and_recompute(p, true, false, false, false);
        self.partitions[p].jiggler.reset_to(1);
        self.set_apply_transforms(p, ApplyState(0));
    }

    /// `DCM2_idimension_system::set_apply_transforms(state)` (0x63a1d0 calls `DCM2_g2_globals::set_apply_transforms`):
    /// the apply state of the g2 globals of `p`. The port makes `p` the owner of the g2 globals first. O(1).
    pub(crate) fn set_apply_transforms(&mut self, p: Id<Partition>, state: ApplyState) {
        self.use_g2(p);
        self.globals.apply_state = state;
    }

    /// `DCM2_g_node_util::computed(g)` (0x604440): `true` for a fixed node (+140 is 0). Else the internal status s
    /// (`DCM2_s_node::status`) gives `s != 0` for s up to 3, and `s − 11 <= 2` (an unsigned compare) for the other
    /// values. O(1).
    pub(crate) fn util_computed(&self, g: Id<GNode>) -> bool {
        if self.g_nodes[g].fixed == FixedState::FIXED {
            return true;
        }
        // The two compares are unsigned (`ja` at 0x60445c and `setbe` at 0x604476).
        let s = u32::from_ne_bytes(self.own_s_status(g).to_ne_bytes());
        if s <= 3 { s != 0 } else { s.wrapping_sub(11) <= 2 }
    }

    /// `DCM2_s_node::status` (0x9d6f90) of `g` in the apply state of the g2 globals of its own partition. The port
    /// keeps the g2 globals of a partition that is not active in the partition. O(1).
    pub(crate) fn own_s_status(&self, g: Id<GNode>) -> i32 {
        let p = self.partition_of(g);
        let state = if p == self.g2_owner {
            self.globals.apply_state
        } else {
            self.partitions[p].g2.map_or(ApplyState(1), |values| values.apply_state)
        };
        self.g_nodes[g].s_status[super::edit::status_slot(state.0)]
    }

    /// `DCM2_idim_sys_manager::pre_check_d_node(&type, dimension, a3, g1, g2, g3, g4, &changed)` (0x68acf0): the
    /// fast answers of a check. The result is a `DCM_check_result` value, or 0 for the full test. O(b) in the bonds of
    /// the coincident tests.
    ///
    /// The steps, in sequence:
    ///
    /// 1. `changed` becomes `false`. A g node in a partition with an `e_status` (+2788) that is not 1 and a last
    ///    command (+2800) that is not 9 gives 3. A g node that is not `computed` ([`Self::util_computed`]) gives 3.
    /// 2. The type `EQUAL_CONSTRAINT` (38) gives 1.
    /// 3. If each g node has the status 12 or is fixed (+140 is 0), the result is 2.
    /// 4. The dimension of `DCM2_idim_sys_manager::check` (0x691b50) is a `DCM2_dimension`, whose slot 19 (0x37f5c0)
    ///    gives 0. Thus `a3` selects the path. Refer to the comments of the code for the two paths.
    ///
    /// The g nodes `g` are g1 and g2, and `more` are g3 and g4. A COINCIDENT of two parallel lines in one partition
    /// becomes a DISTANCE with `changed` set.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::perp_or_par_dir_dist_on_cois`].
    pub(crate) fn pre_check_d_node(
        &self,
        kind: &mut ConstraintKind,
        a3: bool,
        g: [Id<GNode>; 2],
        more: [Option<Id<GNode>>; 2],
        changed: Option<&mut bool>,
    ) -> i32 {
        let [a4, a5] = g;
        let [a6, a7] = more;
        let mut changed = changed;
        if let Some(c) = changed.as_deref_mut() {
            *c = false;
        }
        let evaluated = |node: Id<GNode>| {
            let p = &self.partitions[self.partition_of(node)];
            p.e_status == 1 || p.last_command == 9
        };
        if !evaluated(a4) || !evaluated(a5) || a6.is_some_and(|x| !evaluated(x)) || a7.is_some_and(|x| !evaluated(x)) {
            return NOT_EVALUATED;
        }
        let type_of = |node: Option<Id<GNode>>| node.map_or(NO_GEOMETRY, |x| self.geometry(x).kind.0);
        let (v36, v38, v39, v37) = (type_of(Some(a4)), type_of(Some(a5)), type_of(a6), type_of(a7));
        if !self.util_computed(a4)
            || !self.util_computed(a5)
            || a6.is_some_and(|x| !self.util_computed(x))
            || a7.is_some_and(|x| !self.util_computed(x))
        {
            return NOT_EVALUATED;
        }
        if *kind == ConstraintKind::EQUAL {
            return UNKNOWN;
        }
        let fixed =
            |node: Id<GNode>| self.own_s_status(node) == STATUS_12 || self.g_nodes[node].fixed == FixedState::FIXED;
        if fixed(a4) && fixed(a5) && a6.is_none_or(fixed) && a7.is_none_or(fixed) {
            return NOT_POSSIBLE;
        }
        // Slot 3 of the geometry (the alias): an ellipse alias with another type is an offset or a copy of an ellipse.
        let alias = |node: Id<GNode>| self.geometry(node).kind.class_alias() == GeometryKind::ELLIPSE;
        let (v42, v43) = (alias(a4), alias(a5));
        let v44 = v42 && v36 != GeometryKind::ELLIPSE.0;
        let v41 = v43 && v38 != GeometryKind::ELLIPSE.0;
        let same = |x: Id<GNode>, y: Id<GNode>| self.partition_of(x) == self.partition_of(y);
        let t = kind.0;
        // The path of `a3` goes to the labels 107, 100, and 43. The other path tests the types first.
        if !a3 {
            if (t as u32) > 18 {
                return self.pre_check_tail(*kind, [a4, a5], [a6, a7], [v36, v38, v39, v37], Label::L68);
            }
            if NOT_DISTANCE_LIKE & (1 << t) == 0 && (v42 || v43 || v36 == 2 || v38 == 2) {
                return UNKNOWN;
            }
            if t == 6 && (v44 || v41) {
                return UNKNOWN;
            }
        }
        match t {
            // LABEL_107: CONCENTRIC.
            2 => {
                if !same(a4, a5) {
                    return UNKNOWN;
                }
                i32::from(self.concentric(a4, a5)) + 1
            }
            // LABEL_100: COINCIDENT.
            6 => {
                if v36 != v38 && (!v42 || !v43) {
                    return POSSIBLE;
                }
                if v36 == 1 && same(a4, a5) && self.g_parallel(a4, a5) {
                    *kind = ConstraintKind::DISTANCE;
                    if let Some(c) = changed {
                        *c = true;
                    }
                    if v38 != 1 {
                        return POSSIBLE;
                    }
                    return self.pre_check_tail(*kind, [a4, a5], [a6, a7], [v36, v38, v39, v37], Label::L46);
                }
                // LABEL_104.
                if same(a4, a5) {
                    let class = self.g_nodes[a4].identity_class;
                    if class > 0 && class == self.g_nodes[a5].identity_class {
                        return NOT_POSSIBLE;
                    }
                }
                i32::from((v36 as u32) > 1)
            }
            // LABEL_43: DISTANCE.
            0 => {
                if v36 != v38 || v36 != 1 {
                    return POSSIBLE;
                }
                self.pre_check_tail(*kind, [a4, a5], [a6, a7], [v36, v38, v39, v37], Label::L46)
            }
            _ => self.pre_check_tail(*kind, [a4, a5], [a6, a7], [v36, v38, v39, v37], Label::L68),
        }
    }

    /// The labels 46, 68, 70, 73, and 81 of `pre_check_d_node` (0x68acf0). `types` are the geometry types of g1, g2,
    /// g3, and g4 (23 for a missing node). O(b) in the bonds of the coincident tests.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::perp_or_par_dir_dist_on_cois`].
    fn pre_check_tail(
        &self,
        kind: ConstraintKind,
        g: [Id<GNode>; 2],
        more: [Option<Id<GNode>>; 2],
        types: [i32; 4],
        start: Label,
    ) -> i32 {
        let [a4, a5] = g;
        let [v36, v38, v39, v37] = types;
        let t = kind.0;
        let same = |x: Id<GNode>, y: Id<GNode>| self.partition_of(x) == self.partition_of(y);
        let parallel = |x: Id<GNode>, y: Id<GNode>| same(x, y) && self.g_parallel(x, y);
        let perpendicular = |x: Id<GNode>, y: Id<GNode>| same(x, y) && self.perpendicular(x, y);
        let mut label = start;
        loop {
            label = match label {
                Label::L46 => {
                    if !parallel(a4, a5) {
                        if perpendicular(a4, a5) {
                            return NOT_POSSIBLE;
                        }
                        if self.angle_component_fixed(a4) {
                            return i32::from(self.angle_component_fixed(a5)) + 1;
                        }
                        return UNKNOWN;
                    }
                    if t == 9 { Label::L70 } else { Label::L73 }
                }
                Label::L68 => {
                    if t != 9 {
                        Label::L73
                    } else if v36 != 1 {
                        return UNKNOWN;
                    } else {
                        Label::L70
                    }
                }
                Label::L70 => {
                    if !parallel(a4, a5) {
                        return UNKNOWN;
                    }
                    Label::L73
                }
                Label::L73 => {
                    if t != 13 {
                        Label::L81
                    } else {
                        let (a6, a7) = (
                            more[0].expect("an EQUAL_DISTANCE of pre_check_d_node has a third g node"),
                            more[1].expect("an EQUAL_DISTANCE of pre_check_d_node has a fourth g node"),
                        );
                        if v36 == v38 && v36 == 1 {
                            if !parallel(a4, a5) {
                                return UNKNOWN;
                            }
                            if v37 != v39 || v39 != 1 || parallel(a6, a7) {
                                Label::L81
                            } else {
                                return UNKNOWN;
                            }
                        } else if v37 != v39 || v39 != 1 {
                            return POSSIBLE;
                        } else if parallel(a6, a7) {
                            Label::L81
                        } else {
                            return UNKNOWN;
                        }
                    }
                }
                Label::L81 => {
                    return match t {
                        4 => {
                            if self.perp_or_par_dir_dist_on_cois(a4, a5, true)
                                || self.perp_or_par_dir_dist_on_cois(a5, a4, true)
                                || parallel(a4, a5)
                            {
                                NOT_POSSIBLE
                            } else {
                                POSSIBLE
                            }
                        }
                        5 => {
                            if self.perp_or_par_dir_dist_on_cois(a4, a5, false)
                                || self.perp_or_par_dir_dist_on_cois(a5, a4, false)
                                || perpendicular(a4, a5)
                            {
                                NOT_POSSIBLE
                            } else {
                                POSSIBLE
                            }
                        }
                        12 if same(a4, a5) => 2 * i32::from(self.equal_radius_classes(a4, a5)),
                        _ => POSSIBLE,
                    };
                }
            };
        }
    }

    /// `angle_component_fixed(g)` (0x6883d0): `true` for a node that is fixed or frozen (+140 is 1 or less, an
    /// unsigned compare). Else `true` if an active ANGLE bond of the node (`store_all_active(ANGLE)`) goes to a node
    /// that is fixed or frozen. O(b).
    pub(crate) fn angle_component_fixed(&self, g: Id<GNode>) -> bool {
        if (self.g_nodes[g].fixed.0 as u32) <= 1 {
            return true;
        }
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(g, ConstraintKind::ANGLE, None, &mut bonds);
        bonds
            .into_iter()
            .any(|h| (self.g_nodes[self.partner(h)].fixed.0 as u32) <= 1)
    }

    /// `perp_or_par_dir_dist_on_cois(a1, a2, par)` (0x689e40): `true` if a line L, coincident to a point that is
    /// coincident to the line `a1`, is parallel (`par`) or perpendicular to the line `a2`, and a distance joins L to a
    /// third line of the points. O(b²) in the coincident bonds of the points.
    ///
    /// 1. `a1` and `a2` must be lines. S1 is `store_all_active(a1, COINCIDENT)`. An empty S1 gives `false`.
    /// 2. For each bond of S1 to a point P: `coincident_to(a1, P, &d)` writes the d node of a bond of `a1` to the
    ///    identity class of P into d, then `store_all_active(P, COINCIDENT, S2, d)` pushes the coincident bonds of P,
    ///    without the bonds of d. If `coincident_to` gives `false`, d does not change: the original reads its
    ///    uninitialised d for the first point, and the port gives no d.
    /// 3. For each bond of S2 to a line L that is not in the identity class of `a1` (the class of L is 0 or less, or
    ///    not the class of `a1`): with `par`, L and `a2` must be in one partition and parallel, or
    ///    `par_or_perp_by_fixed(L, a2, true)` ([`Self::par_or_perp_by_fixed`]). Without `par`, perpendicular, or
    ///    `par_or_perp_by_fixed(L, a2, false)`. Else the next bond.
    /// 4. Then each bond of S2 to a line M not in the identity classes of L and `a1` with `distanced_from(M, L, null)`
    ///    (0x5e8a80, [`Self::distanced_from`]) gives `true`.
    ///
    /// Each stack goes from its last push, as the loops of the original read it.
    pub(crate) fn perp_or_par_dir_dist_on_cois(&self, a1: Id<GNode>, a2: Id<GNode>, par: bool) -> bool {
        let line = |g: Id<GNode>| self.geometry(g).kind == GeometryKind::LINE;
        if !line(a1) || !line(a2) {
            return false;
        }
        let mut s1 = Vec::new();
        self.store_active_bonds_of_kind(a1, ConstraintKind::COINCIDENT, None, &mut s1);
        if s1.is_empty() {
            return false;
        }
        // The stacks of the original grow down, and each loop reads them from index 0, the last push.
        let mut s2 = Vec::new();
        let mut excluded = None;
        for &h in s1.iter().rev() {
            let point = self.partner(h);
            if self.geometry(point).kind != GeometryKind::POINT {
                continue;
            }
            if let Some(d) = self.coincident_d_node(a1, point) {
                excluded = Some(d);
            }
            self.store_active_bonds_of_kind(point, ConstraintKind::COINCIDENT, excluded, &mut s2);
        }
        let class_a1 = self.g_nodes[a1].identity_class;
        let same = |x: Id<GNode>, y: Id<GNode>| self.partition_of(x) == self.partition_of(y);
        for &h in s2.iter().rev() {
            let l = self.partner(h);
            if !line(l) {
                continue;
            }
            let class_l = self.g_nodes[l].identity_class;
            if class_l > 0 && class_l == class_a1 {
                continue;
            }
            let hit = if par {
                (same(l, a2) && self.g_parallel(l, a2)) || self.par_or_perp_by_fixed(l, a2, true)
            } else {
                (same(l, a2) && self.perpendicular(l, a2)) || self.par_or_perp_by_fixed(l, a2, false)
            };
            if !hit {
                continue;
            }
            for &k in s2.iter().rev() {
                let m = self.partner(k);
                if !line(m) {
                    continue;
                }
                let class_m = self.g_nodes[m].identity_class;
                if (class_m <= 0 || (class_m != class_l && class_m != class_a1)) && self.distanced_from(m, l, None) {
                    return true;
                }
            }
        }
        false
    }

    /// `par_or_perp_by_fixed(a1, a2, par)` (0x6886f0, static): `true` if a fixed line parallel to the line `a1` and
    /// a fixed line parallel to the line `a2` are parallel (`par`) or perpendicular to the angular resolution. O(n·(n
    /// + b)) in the lines that the PARALLEL and PERPENDICULAR d nodes join.
    ///
    /// The four stacks of `store_all_par_or_perp(g, push, −1, false)` ([`Self::store_all_par_or_perp`]) are P1 and
    /// P2 (with `push`) and Q1 and Q2 (without `push`) of `a1` and `a2`. P holds the lines at an even number of
    /// PERPENDICULAR d nodes, Q the lines at an odd number. Then the stack test ([`Self::par_or_perp_of_fixed`]) of
    /// (P1, P2, `par`), (Q1, Q2, `par`), (P1, Q2, `!par`), and (Q1, P2, `!par`), in this sequence, until one gives
    /// `true`. Two nodes that are not both lines give `false`.
    fn par_or_perp_by_fixed(&self, a1: Id<GNode>, a2: Id<GNode>, par: bool) -> bool {
        let line = |g: Id<GNode>| self.geometry(g).kind == GeometryKind::LINE;
        if !line(a1) || !line(a2) {
            return false;
        }
        let p1 = self.store_all_par_or_perp(a1, true, -1, false);
        let p2 = self.store_all_par_or_perp(a2, true, -1, false);
        let q1 = self.store_all_par_or_perp(a1, false, -1, false);
        let q2 = self.store_all_par_or_perp(a2, false, -1, false);
        self.par_or_perp_of_fixed(&p1, &p2, par)
            || self.par_or_perp_of_fixed(&q1, &q2, par)
            || self.par_or_perp_of_fixed(&p1, &q2, !par)
            || self.par_or_perp_of_fixed(&q1, &p2, !par)
    }

    /// `par_or_perp_by_fixed(s1, s2, par)` (0x6884f0, static) of two stacks: `true` if a node of `s1` and a node of
    /// `s2` have fixed sets (`DCM2_g_node::fixed_set`, 0x5e6aa0) and directions (slot 172) d1 and d2 with A >
    /// |d1 × d2| (`par`) or A > |d1 · d2|, for A the angular resolution (the globals +96 of the node of `s1`). Each
    /// stack goes from its last push. O(|s1|·|s2|·(n + b)) in the identicals.
    fn par_or_perp_of_fixed(&self, s1: &[Id<GNode>], s2: &[Id<GNode>], par: bool) -> bool {
        let view = self.bond_globals().view;
        let angular = self.globals.resolutions.angular;
        for &g in s1.iter().rev() {
            if self.fixed_set_node(g, None).is_none() || s2.is_empty() {
                continue;
            }
            for &h in s2.iter().rev() {
                if self.fixed_set_node(h, None).is_none() {
                    continue;
                }
                let d1 = self.bond_geometry(g).direction(&view);
                let d2 = self.bond_geometry(h).direction(&view);
                let value = if par { d1.cross(d2) } else { d1.dot(d2) };
                if angular > value.abs() {
                    return true;
                }
            }
        }
        false
    }
}

/// The labels of the second half of `pre_check_d_node` (0x68acf0).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Label {
    /// LABEL_46: the two lines of a DISTANCE (or of a COINCIDENT that became a DISTANCE)
    L46,
    /// LABEL_68: the SYMMETRIC test
    L68,
    /// LABEL_70: the parallel test of a SYMMETRIC
    L70,
    /// LABEL_73: the EQUAL_DISTANCE test
    L73,
    /// LABEL_81: the switch of the PARALLEL, PERPENDICULAR, and EQUAL_RADIUS types
    L81,
}

impl<F: Application> System<F> {
    /// `DCM2_part_replacement(g1, g2, g3, g4)` (0x797290) and `replacement` (0x797400): the replacement of each g node
    /// in one partition. O(c·n) in the part children.
    ///
    /// The first try uses the partition of `g1`, and the next tries the partition of each part child of `g1`, from the
    /// first one. In a try, each other g node that is not null is the node, if it is in the partition, else its first
    /// part child in the partition. The first try in which each g node has a replacement gives the replacements. If no
    /// try succeeds, each g node is its own replacement. Thus a g node with no part child is its own replacement.
    ///
    /// # Panics
    ///
    /// If `g1` is null: the original reads its part children with no check.
    fn part_replacement(&self, g: [Option<Id<GNode>>; 4]) -> [Option<Id<GNode>>; 4] {
        let first = g[0].expect("the first g node of DCM2_part_replacement (0x797290) is not null");
        let children = &self.g_nodes[first].part_children;
        let in_partition = |node: Id<GNode>, p: Id<Partition>| -> Option<Id<GNode>> {
            if self.partition_of(node) == p {
                return Some(node);
            }
            self.g_nodes[node]
                .part_children
                .iter()
                .copied()
                .find(|&child| self.partition_of(child) == p)
        };
        for candidate in core::iter::once(first).chain(children.iter().copied()) {
            let p = self.partition_of(candidate);
            let mut out = [Some(candidate), None, None, None];
            let found = (1..4).all(|i| match g[i] {
                None => true,
                Some(node) => {
                    out[i] = in_partition(node, p);
                    out[i].is_some()
                }
            });
            if found {
                return out;
            }
        }
        g
    }

    /// The replacements of the g nodes `nodes` (one to four, the first is g1) of a manager `add_d` (0x68e830, 0x68ea70,
    /// and 0x68ece0): [`Self::part_replacement`], then `DCM2_part_replacement::replacement(g)` (0x797400) of each
    /// node. `replacement` gives the replacement of the first place that holds the node, thus two places with one node
    /// give one replacement. O(c·n) in the part children.
    ///
    /// # Panics
    ///
    /// If `nodes` has more than four nodes.
    pub(super) fn part_replacements<const N: usize>(&self, nodes: [Id<GNode>; N]) -> [Id<GNode>; N] {
        assert!(N <= 4, "DCM2_part_replacement (0x797290) takes four g nodes or less");
        let mut g = [None; 4];
        for (place, &node) in g.iter_mut().zip(&nodes) {
            *place = Some(node);
        }
        let out = self.part_replacement(g);
        nodes.map(|node| {
            let place = g.iter().position(|&x| x == Some(node));
            place
                .and_then(|i| out[i])
                .expect("DCM2_part_replacement (0x797290) gives a replacement for each g node that is not null")
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::list::NodeList;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;

    /// A system with the geometries `shapes` in the main partition, which has the `e_status` 1.
    fn system(shapes: &[(usize, Shape)]) -> (System<TestApp>, Vec<Id<GNode>>) {
        let mut app = TestApp::default();
        app.shapes.extend(shapes.iter().copied());
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let ids = shapes
            .iter()
            .map(|&(a, _)| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        let main = s.main;
        s.partitions[main].e_status = 1;
        s.app.take_log();
        (s, ids)
    }

    #[test]
    fn util_computed_reads_the_fixed_state_and_the_status() {
        let (mut s, g) = system(&[(1, Shape::Point([0.0, 0.0]))]);
        let slot = super::super::edit::status_slot(s.globals.apply_state.0);
        for (status, computed) in [
            (0, false),
            (1, true),
            (3, true),
            (4, false),
            (10, false),
            (11, true),
            (13, true),
        ] {
            s.g_nodes[g[0]].s_status[slot] = status;
            assert_eq!(s.util_computed(g[0]), computed, "the status {status}");
        }
        s.g_nodes[g[0]].s_status[slot] = 0;
        s.g_nodes[g[0]].fixed = FixedState::FIXED;
        assert!(s.util_computed(g[0]));
    }

    #[test]
    fn pre_check_gives_its_fast_answers() {
        let (mut s, g) = system(&[(1, Shape::Point([0.0, 0.0])), (2, Shape::Line([0.0, 0.0], [1.0, 0.0]))]);
        let slot = super::super::edit::status_slot(s.globals.apply_state.0);
        for &x in &g {
            s.g_nodes[x].s_status[slot] = 11;
        }
        let mut kind = ConstraintKind::DISTANCE;
        assert_eq!(
            s.pre_check_d_node(&mut kind, false, [g[0], g[1]], [None, None], None),
            POSSIBLE
        );
        // A DISTANCE refuses a circle.
        let (mut c, h) = system(&[(1, Shape::Point([0.0, 0.0])), (2, Shape::Circle([0.0, 0.0], 1.0))]);
        for &x in &h {
            c.g_nodes[x].s_status[slot] = 11;
        }
        assert_eq!(
            c.pre_check_d_node(&mut kind, false, [h[0], h[1]], [None, None], None),
            UNKNOWN
        );
        // The type EQUAL_CONSTRAINT gives 1, and two fixed nodes give 2.
        let mut equal = ConstraintKind::EQUAL;
        assert_eq!(
            s.pre_check_d_node(&mut equal, false, [g[0], g[1]], [None, None], None),
            UNKNOWN
        );
        for &x in &g {
            s.g_nodes[x].fixed = FixedState::FIXED;
        }
        assert_eq!(
            s.pre_check_d_node(&mut kind, false, [g[0], g[1]], [None, None], None),
            NOT_POSSIBLE
        );
        // A partition with no evaluation gives 3.
        let main = s.main;
        s.partitions[main].e_status = 0;
        let mut changed = true;
        assert_eq!(
            s.pre_check_d_node(&mut kind, false, [g[0], g[1]], [None, None], Some(&mut changed)),
            NOT_EVALUATED
        );
        assert!(!changed);
    }

    #[test]
    fn the_node_mover_puts_a_head_back_at_the_tail() {
        use crate::model::list::nodes_of;
        let (mut s, g) = system(&[
            (1, Shape::Point([0.0, 0.0])),
            (2, Shape::Point([1.0, 0.0])),
            (3, Shape::Point([2.0, 0.0])),
        ]);
        let main = s.main;
        let unknown = s.partitions[main].unknown;
        let other = s.g_lists.insert(NodeList::new());
        let before = nodes_of(&s.g_nodes, &s.g_lists, unknown);
        let head = before[0];
        let mut mover = NodeMover::new(head, other);
        s.mover_move(&mut mover);
        assert_eq!(nodes_of(&s.g_nodes, &s.g_lists, other), vec![head]);
        s.mover_move_back(&mut mover);
        let after = nodes_of(&s.g_nodes, &s.g_lists, unknown);
        assert_eq!(after, vec![before[1], before[2], head]);
        assert!(g.contains(&head));
        // The starts of the second jiggler: the resolved list is empty, thus the result is the start.
        assert_eq!(s.set_second_jiggle_factor_start(main, 5), 5);
        assert_eq!(s.partitions[main].second_jiggle_start, 5);
        // With one node in the resolved list, the result is the start plus 1 (0x2dd465 thru 0x2dd47f).
        let resolved = s.partitions[main].resolved;
        let mut into_resolved = NodeMover::new(head, resolved);
        s.mover_move(&mut into_resolved);
        assert_eq!(s.set_second_jiggle_factor_start(main, 5), 6);
        s.mover_move_back(&mut into_resolved);
        s.set_second_jiggle_factor_starts();
        assert!(s.second_jiggle_starts_set);
        assert_eq!(s.partitions[main].second_jiggle_start, 1);
    }

    #[test]
    fn check_r_gives_its_fast_answers_for_one_geometry() {
        let (mut s, g) = system(&[(1, Shape::Circle([0.0, 0.0], 1.0)), (2, Shape::Point([1.0, 0.0]))]);
        let radius = CheckDimension::Plain(ConstraintKind::RADIUS);
        let slot = super::super::edit::status_slot(s.globals.apply_state.0);
        let p = s.partition_of(g[0]);
        s.g_nodes[g[0]].s_status[slot] = 11;
        // A partition with no solve (`e_status` 0) gives `DCM_CHECK_NOT_EVALUATED`.
        s.partitions[p].e_status = 0;
        assert_eq!(s.check_r(g[0], radius), NOT_EVALUATED);
        s.partitions[p].e_status = 1;
        // The internal status 11 or less gives the same result.
        assert_eq!(s.check_r(g[0], radius), NOT_EVALUATED);
        s.g_nodes[g[0]].s_status[slot] = 13;
        s.g_nodes[g[0]].fixed = FixedState::FIXED;
        assert_eq!(s.check_r(g[0], radius), NOT_POSSIBLE);
        s.g_nodes[g[0]].fixed = FixedState::FREE;
        s.g_nodes[g[0]].s_status[slot] = 12;
        assert_eq!(s.check_r(g[0], radius), NOT_POSSIBLE);
        // A type that `DCM2_dm_allowed` refuses gives `e_status`, thus `DCM_CHECK_UNKNOWN`.
        let q = s.partition_of(g[1]);
        s.partitions[q].e_status = 1;
        s.g_nodes[g[1]].s_status[slot] = 13;
        s.g_nodes[g[1]].fixed = FixedState::FREE;
        assert_eq!(s.check_r(g[1], radius), UNKNOWN);
    }

    #[test]
    fn a_directed_check_gives_the_fast_answers_of_the_check_of_a_distance() {
        let (mut s, g) = system(&[(1, Shape::Point([0.0, 0.0])), (2, Shape::Point([1.0, 0.0]))]);
        let slot = super::super::edit::status_slot(s.globals.apply_state.0);
        for &x in &g {
            s.g_nodes[x].s_status[slot] = 11;
            s.g_nodes[x].fixed = FixedState::FIXED;
        }
        let pair = [Some(g[0]), Some(g[1]), None, None];
        assert_eq!(s.check_directed(g[0], g[1], Some([0.0, 1.0])), CheckResult::NotPossible);
        assert_eq!(s.check_directed(g[0], g[1], None), s.check_type(0, pair));
    }

    #[test]
    fn the_direction_of_an_internal_directed_dimension_gives_the_directed_record() {
        let (mut s, g) = system(&[(1, Shape::Point([0.0, 0.0])), (2, Shape::Point([1.0, 0.0]))]);
        let main = s.main;
        let list = s.partitions[main].system_dimensions;
        let d = s.construct_plain_d_node(g[0], g[1], ConstraintKind::DISTANCE, list);
        s.d_nodes[d].data.internal_source = Some(0.0);
        s.d_nodes[d].data.internal_direction = Some(Vec2::new(0.0, 1.0));
        s.update_d_cache(d, true);
        assert_eq!(s.d_directed_distance(d), (1, Vec2::new(0.0, 1.0)));
        assert_eq!(s.d_nodes[d].data.dd_alignment_state, 0);
        s.d_nodes[d].data.internal_direction = None;
        s.update_d_cache(d, true);
        assert_eq!(s.d_directed_distance(d).0, 0);
    }

    #[test]
    fn angle_component_fixed_reads_the_fixed_state() {
        let (mut s, g) = system(&[(1, Shape::Line([0.0, 0.0], [1.0, 0.0]))]);
        assert!(!s.angle_component_fixed(g[0]));
        s.g_nodes[g[0]].fixed = FixedState::FROZEN;
        assert!(s.angle_component_fixed(g[0]));
    }
}
