//! The size geometry of the application (the type 11, `DCM_DISTANCE_SIZE`): `DCM2_external_equal_dist` (constructor
//! 0x4be340, vtable 0xdce8e0), and the EQUAL constraint on it (`DCM2_external_equal_d_node`, task C.1ez).
//!
//! A `DCM2_external_equal_dist` is a `DCM2_equal_dist` (constructor 0x483b50) with the application pointer of the
//! size. Its geometry is a `DCM2_scalar_freedom` of the type 11, and the byte +560 is 1: thus `size` (slot 377) reads
//! the scalar freedom. The size class (+544) is −1 until `initialise` (slot 194) or `activate` (slot 195).
//!
//! An EQUAL constraint (the type 38) on two geometries and the size (`DCM_add_d` with three geometries) is a
//! `DCM2_external_equal_d_node` (constructor 0x4bdf20). Its internal d node of `prepare_for_resolve` (slot 89,
//! 0x4bf4d0) is a DISTANCE with an equal distance handler on the size, as the internal distances of an
//! EQUAL_DISTANCE: refer to the module `equal_distance`.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::equal_distance::{EqualLink, EqualSize, EqualSizeKind};
use super::nodes::{DNode, FixedState, GNode, Geometry};
use super::p_node::D_HAS_P_NODE;
use super::{Partition, System};
use crate::branch::jbe;
use crate::measure::dimension_points::gm_near_point_with_globals;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_list};
use crate::model::status::NodeStatus;
use crate::model::view::ApplyState;

/// The key of option 10000 (`FCACHEING`).
const CACHEING: i32 = 10000;
/// The node status `UNRESOLVED`.
const UNRESOLVED: i32 = 1;
/// Bit 15 of the g node flag word +488, which `DCM2_g_node::activate` (0x5e8280) clears.
const ACTIVATE_CLEAR: u32 = 0x8000;
/// The geometry types of the two ends of an EQUAL constraint (`add_equal_constraint_d`, the bit test of 0x3C107F):
/// the types 0 thru 6, 12, and 18 thru 21.
const EQUAL_END_TYPES: u32 = 0x3C_107F;
/// The number of hes nodes of a size after the merge of an EQUAL_DISTANCE by `DCM2_prune_equal_distance_case_2`.
const MERGED_HES: usize = 3;
/// The number of active hes nodes of a size after the merge of an EQUAL_DISTANCE.
const MERGED_ACTIVE: usize = 2;

/// The fields of a `DCM2_external_equal_d_node` (0x158 bytes) after the fields of the d node.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ExternalEqualD {
    /// The size (+328, slot 273 `equal_scalar`): the `DCM2_external_equal_dist` of the third geometry
    pub size: Id<GNode>,
    /// The type of the internal d node (+312): the constructor of `add_equal_constraint_d` writes 0 (DISTANCE)
    pub dimension_type: ConstraintKind,
    /// The internal d node of `prepare_for_resolve` (+320), or `None` before it
    pub internal: Option<Id<DNode>>,
}

impl<F: Application> System<F> {
    /// The branch of the type 11 of the partition `add_g` (0x650250): the constructor `DCM2_external_equal_dist`
    /// (0x4be340) and its `update_cache(true, true, true, 0)` (slot 45, 0x4bdec0). O(1).
    ///
    /// The constructor of `DCM2_equal_dist` (0x483b50) makes the scalar freedom of the type 11 with the application
    /// pointer, and the g node constructor puts the node at the head of `unknown_list`. Then the fields of
    /// `DCM2_equal_size`: the class −1, the word +548 = 0, a new hes list at +528, and `set_status(UNRESOLVED, 0)`.
    /// Then +552 = 0 and the byte +560 = 1. The add does not call `initialise` (slot 194), and the scalar freedom gets
    /// no creation number.
    ///
    /// # Panics
    ///
    /// If the application did not register `size_start_value`: the original sends "missing frustum function" and
    /// gives null (task C.1ez).
    pub(crate) fn add_external_equal_dist(&mut self, p: Id<Partition>, ag: AppPtr) -> Id<GNode> {
        assert!(
            self.app.registered_function("size_start_value") != 0,
            "the error \"missing frustum function\" of the size geometry in add_g (0x650250) comes with task C.1ez"
        );
        let caching = self.globals.options.flag(CACHEING);
        let bonds = self.bond_lists.insert(NodeList::new());
        let g = self.insert_g_node(Geometry::new(GeometryKind::DISTANCE_SIZE, ag, caching), bonds);
        let unknown = self.partitions[p].unknown;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(unknown), None);
        self.g_nodes[g].equal_size = Some(Box::new(EqualSize {
            kind: EqualSizeKind::External,
            class: -1,
            hes: Vec::new(),
            value: 0.0,
            start_value: 0.0,
            size: 0.0,
            scalar_size: true,
            zero: None,
            active: 0,
            hes_sequence: Vec::new(),
            defining: None,
            transforms: [0.0; 5],
            undo_for_dynamic: true,
            vector: None,
            prune: super::equal_distance::ParaPrune::default(),
        }));
        // `set_status(UNRESOLVED, 0)` and `copy_status_to_computing_slots` of the constructor of `DCM2_equal_size`.
        self.g_nodes[g].s_status = [UNRESOLVED; 3];
        self.update_external_equal_dist_cache(g);
        g
    }

    /// `DCM2_external_equal_dist::update_cache(a1, a2, a3, a4)` (slot 45, 0x4bdec0): slot 20 of the scalar freedom
    /// (the base refresh of a geometry freedom, which reads nothing), then `size_start_value` of the application
    /// pointer, and `DCM2_scalar_freedom::set_start_value` (0x59a400) with the result. O(1).
    pub(crate) fn update_external_equal_dist_cache(&mut self, g: Id<GNode>) {
        let ag = self.geometry(g).app;
        let start = self.app.size_start_value(ag);
        self.equal_size_mut(g).start_value = start;
    }

    /// `DCM2_external_equal_dist::initialise()` (slot 194, 0x4bf440). O(1).
    ///
    /// 1. `DCM2_equal_dist::initialise` (0x489070): slot 376 (`set_start_size(0.0)`, which does nothing for a size),
    ///    `set_value(0.0, false)` of the scalar freedom, +552 = 0, the array +536 goes, and the base
    ///    `DCM2_g_node::initialise` (0x5fa9b0). Then, if the types tables have classes and the node has no type class,
    ///    `create_new_type_classes`.
    /// 2. Slot 195 (`DCM2_external_equal_dist::activate`, 0x4bf400): the size class (+544) gets
    ///    `new_equal_size_class` (0x634ad0), `DCM2_g_node::activate` counts the geometry and the fixed state again
    ///    and clears bit 15 of +488, and `set_size(value(false))` writes the start value into the scalar freedom and
    ///    into +552.
    /// 3. `set_value(value(false), false)` of the scalar freedom.
    ///
    /// # Panics
    ///
    /// If the types tables have classes: `create_new_type_classes` in the initialise of a size comes with task C.1ez.
    pub(crate) fn initialise_external_equal_dist(&mut self, p: Id<Partition>, g: Id<GNode>) {
        let state = self.globals.apply_state;
        let es = self.equal_size_mut(g);
        es.set_value_in(state, 0.0);
        es.size = 0.0;
        es.defining = None;
        self.initialise_base_g_node(p, g);
        assert!(
            (0..2).all(|tt| !self.type_classes.status(p, tt).classes_exist()),
            "create_new_type_classes in DCM2_equal_dist::initialise (0x489070) of a size comes with task C.1ez"
        );
        self.partitions[p].plan.equal_size_classes += 1;
        let class = self.partitions[p].plan.equal_size_classes;
        let (kind, fixed) = (self.geometry(g).kind, self.g_nodes[g].fixed);
        let data = &mut self.partitions[p].global_data;
        data.count_geometry(kind);
        match fixed {
            FixedState::FIXED => data.fixed += 1,
            FixedState::FROZEN => data.frozen += 1,
            _ => {}
        }
        self.g_nodes[g].flags &= !ACTIVATE_CLEAR;
        let es = self.equal_size_mut(g);
        es.class = class;
        let start = es.value_in(ApplyState(0));
        es.set_value_in(state, start);
        es.size = start;
        es.set_value_in(state, start);
    }

    /// The guard of the equal distance rules of `prune_overconstrained` (0x644410, for example
    /// `DCM2_constraints_implied_by_equal_distances`, 0x8d03c0) for the size `g`. The rules of the port act for the
    /// internal equal distances, and the rule of a size of the application (`_case_12`) is not ported. O(1).
    ///
    /// Measured with `gdb` on 25 generated models of the profile `wide` with sizes of one EQUAL each (15 that agree and
    /// 10 with a difference, 2026-12-01): a breakpoint on the d node constructor, `make_passive`, `DCM2_d_node::prune`,
    /// `DCM2_h_node::passify`, the `set_status` of the s and g nodes, `force_contradicted`, the two `make_constraint`,
    /// `DCM2_type_class::merge`, `DCM2_bond_data::set_root`, `set_value` of a scalar freedom, and `set_size` gets no
    /// hit with a rule of an equal distance name on the stack. But the rules read the geometries: in `wide_16195_30`,
    /// `imply_ed_constraints_case_23` reads the direction of a fixed line three times (`DCM2_g_node::fixed_direction`),
    /// and a part child with no cache sends these reads to the application.
    ///
    /// The reads of a part child: measured with `gdb` (a breakpoint on each function of `DCM2_application_frustum`
    /// with the stack) in 8 of the 217 generated `wide` models of the baseline b2290bc9 that stopped at a size in a
    /// partition with a part child (2026-12-01). In 6 of them an equal distance rule reads a part child, and each of
    /// these rules has a port: `imply_ed_constraints_case_23` (0x8c3510, through `fixed_direction`),
    /// `DCM2_prune_equal_distance_case_p87` (0x8b2cd0, through `prune_ed_case_p87`), and
    /// `DCM2_prune_equal_distance_case_13` (0x8772e0, through `get_start_unit`). No read comes from `_case_12`, the
    /// rule of a size of the application. Thus the port does not stop for a part child.
    ///
    /// The merged size (task C.1if): `DCM2_prune_equal_distance_case_2` (0x87e600) finds an internal distance of an
    /// EQUAL_DISTANCE on the same pair as the internal distance of the EQUAL, and `DCM2_equal_dist::make_equal`
    /// (0x487b40) moves the two hes nodes of the EQUAL_DISTANCE to the size. Then the rule prunes the second internal
    /// distance of the pair. The size has three hes nodes, each a DISTANCE of two points, and two of them are
    /// active. The 29 generated `wide` models of the baseline d0cc9a95 that stopped here each have this shape. The
    /// probe of all their solves with `gdb` (1861 calls of 0x644410, with the breakpoints of the measure of
    /// the equal size guard of `prune_overconstrained`, removed in task C.1nh) finds each graph change with an equal distance frame in a rule that the
    /// port has: `DCM2_prune_equal_distance_case_2` (3066 hits, with `make_equal` and the loop),
    /// `mark_unresolvable_equal_distances` (893), `imply_ed_constraints_case_1` (65), `DCM2_prune_equal_distance_case_1`
    /// (65), and the equal parameter prunes of `DCM2_prune_identical` and `process_normal_constraints`. No change comes
    /// from `_case_12`.
    ///
    /// # Panics
    ///
    /// For a size with more than one hes node that does not have the merged shape (not measured).
    pub(crate) fn assert_measured_external_size(&self, g: Id<GNode>) {
        let es = self.equal_size(g);
        let point_distance = |d: Id<DNode>| {
            let [a, b] = self.hes_ends(d);
            self.d_nodes[d].kind == ConstraintKind::DISTANCE
                && a != b
                && [a, b].iter().all(|&x| self.geometry(x).kind == GeometryKind::POINT)
        };
        let merged =
            es.hes.len() == MERGED_HES && es.active == MERGED_ACTIVE && es.hes.iter().all(|&d| point_distance(d));
        assert!(
            es.hes.len() <= 1 || merged,
            "the equal distance rules of prune_overconstrained (0x644410) for a size with more than one hes node that \
             is not the merge of an EQUAL_DISTANCE (three DISTANCE hes nodes of points, two active) come with task C.1ez"
        );
    }

    /// `DCM2_idimension_system::add_equal_constraint_d(ad, g1, g2, size)` (0x4bdfd0): the EQUAL constraint of the
    /// partition `add_d` on three geometries (0x642db0) if g3 is a size. O(n) in the application d nodes of the three
    /// geometries.
    ///
    /// A null `ad` gives `None`. The types of g1 and g2 must be in the mask 0x3C107F (the types 0 thru 6, 12, and 18
    /// thru 21), and `dimension_type` must give 38: else `None`. Then `equal_value_dimension_type` must give 0
    /// (DISTANCE), else `None`. The constructor `DCM2_external_equal_d_node(ad, g1, g2, size, dimension_list, 0)`
    /// (0x4bdf20) is the d node constructor (0x405980) of the type 38 on g1 and g2, with +328 = the size, +320 = null,
    /// +312 = 0, and an hx node of the size at +336. Then `just_constructed` (0x412f50) and slot 50
    /// (`update_cache(true)`). g1, g2, and the size get the d node in their lists of application d nodes. Different
    /// from the other types, the partition gets no reset.
    ///
    /// # Panics
    ///
    /// If the application did not register `equal_value_dimension_type`: the original sends "missing frustum
    /// function".
    pub(crate) fn add_equal_constraint_d(
        &mut self,
        p: Id<Partition>,
        ad: AppPtr,
        g1: Id<GNode>,
        g2: Id<GNode>,
        size: Id<GNode>,
    ) -> Option<Id<DNode>> {
        if ad.is_null() {
            return None;
        }
        let allowed = |k: GeometryKind| u32::try_from(k.0).is_ok_and(|t| t <= 21 && EQUAL_END_TYPES >> t & 1 == 1);
        if !allowed(self.geometry(g1).kind) || !allowed(self.geometry(g2).kind) {
            return None;
        }
        if ConstraintKind(self.app.dimension_type(ad) as i32) != ConstraintKind::EQUAL {
            return None;
        }
        assert!(
            self.app.registered_function("equal_value_dimension_type") != 0,
            "the error \"missing frustum function\" of add_equal_constraint_d (0x4bdfd0) comes with task C.1ez"
        );
        if self.app.equal_value_dimension_type(ad).0 != ConstraintKind::DISTANCE.0 {
            return None;
        }
        let d = self.new_d_node(p, ad, g1, g2, ConstraintKind::EQUAL);
        self.external_equal.insert(
            d,
            ExternalEqualD {
                size,
                dimension_type: ConstraintKind::DISTANCE,
                internal: None,
            },
        );
        self.new_hx_node(d, size, 0);
        self.just_constructed(d);
        self.update_d_cache(d, true);
        for g in [g1, g2, size] {
            self.add_application_d_node(g, d);
        }
        Some(d)
    }

    /// `DCM2_external_equal_d_node::prepare_for_resolve(a1, null, null)` (slot 89, 0x4bf4d0): the internal d node of
    /// the EQUAL constraint `d`. O(b) in the bonds of its ends.
    ///
    /// Slot 149 of the size (+328) gives the size itself. The directed type of `d` (`DCM2_d_node::directed_distance`)
    /// is 0, thus:
    ///
    /// 1. A `DCM2_help_point_dimension` of the type +312 (DISTANCE). The help points of the data of `d` go into it.
    /// 2. The d node constructor (0x405980) of the type +312 on g1 and g2, with `system_dimension_list`, no
    ///    application pointer, the size as its equal size, and `d` as its origin: refer to
    ///    [`Self::new_internal_distance`]. It goes to +320. Then `just_constructed` and slot 51
    ///    (`initialise(false, true, false)`).
    /// 3. With `collect_constraint_loops(0)`, a `DCM2_constraint_loop` of `d` and the internal d node goes into the
    ///    loop list. The port keeps it in `PlanState::equal_distance_loops` as the pair of the internal d node with
    ///    itself: the handler of the internal d node gives `d`, thus the members are `d` and the internal d node.
    /// 4. The p nodes of the ends on `d` (`DCM2_g_node::parameter_node`) get `DCM2_p_node_util::clone`. The bonds
    ///    of the port have no t node (+80), thus `make_equal_t_value` does not run.
    /// 5. The half spaces +92 and +96 of the data of `d` go to the data of the internal d node. If one is set
    ///    (`half_space_set`, 0x407c20), `DCM2_dynamic_root_update`.
    /// 6. `prune_with_t_nodes(1, PRUNED)` of `d`, then slot 29 (`set_status(15, 0)`).
    ///
    /// The argument `a1` is not read.
    ///
    /// # Panics
    ///
    /// For a directed EQUAL (`DCM2_directed_distance_constructor`, 0x3ba590), for a help point (task G.7), for a p
    /// node of an end, and for a half space (the dynamic root update): task C.1ez.
    pub(crate) fn prepare_external_equal_for_resolve(&mut self, d: Id<DNode>) {
        let p = self.partition_of_d(d);
        let data = self.external_equal[&d];
        assert!(
            self.d_directed_distance(d).0 == 0,
            "DCM2_directed_distance_constructor (0x3ba590) of a directed EQUAL in \
             DCM2_external_equal_d_node::prepare_for_resolve (0x4bf4d0) comes with task C.1ez"
        );
        assert!(
            !self.d_nodes[d].data.help_points.contains(&true),
            "the help points of DCM2_external_equal_d_node::prepare_for_resolve (0x4bf4d0) come with task G.7"
        );
        assert!(
            self.d_nodes[d].flags & D_HAS_P_NODE == 0,
            "DCM2_p_node_util::clone of an end of DCM2_external_equal_d_node::prepare_for_resolve (0x4bf4d0) comes \
             with task C.1ez"
        );
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        debug_assert_eq!(
            data.dimension_type,
            ConstraintKind::DISTANCE,
            "add_equal_constraint_d writes the type 0"
        );
        let internal = self.new_internal_distance(p, g1, g2, data.size, Some(d));
        if let Some(e) = self.external_equal.get_mut(&d) {
            e.internal = Some(internal);
        }
        self.just_constructed(internal);
        self.initialise_d_node(internal);
        if self.collect_constraint_loops(p, 0) {
            self.partitions[p].plan.equal_distance_loops.push([internal, internal]);
        }
        let half = self.d_nodes[d].data.half_spaces;
        self.d_nodes[internal].data.half_spaces = half;
        assert!(
            half == [0, 0],
            "DCM2_dynamic_root_update of the internal d node of DCM2_external_equal_d_node::prepare_for_resolve \
             (0x4bf4d0) with a half space comes with task C.1ez"
        );
        self.prune_with_t_nodes(d, NodeStatus::Pruned);
        self.set_d_status(d, NodeStatus::Redundant as i32);
    }

    /// `DCM2_external_equal_d_node::satisfied(option, a2, a3)` (slot 107, 0x4bf0d0) of the EQUAL constraint `d`. O(1)
    /// plus the near point.
    ///
    /// The directed types 1 thru 3 go to `directed_model_satisfied` (0x4be540). Else
    /// `calculate_dual_purpose_satisfied_data` (0x6fd020) with no help point of the ends: with different originals
    /// (slot 62) of the two ends, `DCM2_gm_near_point(&p, &q, g2, g1, null)` gives m = |p − q|. Then the result is
    /// `true` if ||m| − |s|| is not more than the linear resolution (the `ja` at 0x4bf209: a NaN gives `true`), with s
    /// the value of the scalar freedom of the size (`value(true)`), and if `external_equal_d_node_half_spaces_satisfied`
    /// (0x4be220) is `true`: with the half spaces +92 and +96 of the data at 0, it is `true`. The look of option 10270
    /// has no effect.
    ///
    /// # Panics
    ///
    /// For a directed EQUAL, for a help point of an end, for two ends with the same original (the offsets), for a
    /// half space, and for a part child with no cache (task C.1ez).
    pub(crate) fn external_equal_satisfied(&self, d: Id<DNode>) -> bool {
        assert!(
            self.d_directed_distance(d).0 == 0,
            "directed_model_satisfied (0x4be540) of a directed EQUAL comes with task C.1ez"
        );
        let node = &self.d_nodes[d];
        assert!(
            !node.data.help_points.contains(&true),
            "the help points of calculate_dual_purpose_satisfied_data (0x6fd020) come with task C.1ez"
        );
        assert!(
            node.data.half_spaces == [0, 0],
            "external_equal_d_node_half_spaces_satisfied (0x4be220) with a half space comes with task C.1ez"
        );
        self.assert_no_satisfied_reads(d);
        let [h1, h2] = node.bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let original = |g: Id<GNode>| self.g_nodes[g].original.unwrap_or(g);
        assert!(
            original(g1) != original(g2),
            "calculate_dual_purpose_satisfied_data (0x6fd020) of two ends with the same original comes with task C.1ez"
        );
        let globals = self.bond_globals();
        let linear = self.globals.resolutions.linear;
        let (first, second) = (self.quiet_geometry(g1), self.quiet_geometry(g2));
        let (p, q, _) = gm_near_point_with_globals(&second, &first, linear, &globals);
        let m = (p - q).length();
        let size = self.external_equal[&d].size;
        let s = self.equal_size(size).value_in(self.globals.apply_state);
        jbe((m.abs() - s.abs()).abs(), linear)
    }

    /// The destructor of the equal distance handler (+288) of an erased internal distance `d`
    /// (`DCM2_equal_distance_handler::~DCM2_equal_distance_handler`, 0x4714c0): slot 21 of its hes node (+16), which
    /// leaves the hes list (+528) of the equal size. An active hes node also leaves the active count. O(h) in the hes
    /// nodes.
    ///
    /// The internal equal sizes go in the same clean up, thus only a size of the application keeps its list. The
    /// port changes the list of each equal size that is still in the arena.
    pub(crate) fn erase_hes_node_of(&mut self, d: Id<DNode>) {
        let Some(EqualLink::Handler { size, .. }) = self.d_nodes[d].equal else {
            return;
        };
        let Some(es) = self.g_nodes.get_mut(size).and_then(|g| g.equal_size.as_deref_mut()) else {
            return;
        };
        if let Some(k) = es.hes.iter().position(|&x| x == d) {
            es.hes.remove(k);
            if k < es.active {
                es.active -= 1;
            }
        }
        es.hes_sequence.retain(|&(x, _)| x != d);
    }

    /// Slot 37 of a size (`DCM2_equal_size::clean_up`, 0x489c60) before the base `DCM2_g_node::clean_up`: the byte +549
    /// (the mark of the zero value) becomes 0, and the array +536 goes. O(1).
    pub(crate) fn clean_up_external_equal_dist(&mut self, g: Id<GNode>) {
        let es = self.equal_size_mut(g);
        es.zero = None;
        es.defining = None;
    }

    /// `DCM2_external_equal_d_node::activate(a1)` (slot 52, 0x4bdd50) of the EQUAL constraint `d`. O(1).
    ///
    /// 1. `DCM2_h_node::activate` of the bond +120, then of its pair.
    /// 2. `count_dimension` of the type of `d` (38, which counts nothing).
    /// 3. With no internal d node (+320) and the type +312 DISTANCE (0), `count_dimension(13)`: the count of the
    ///    EQUAL_DISTANCE constraints (+60) increases by 1. Thus `DCM2_prune_equal_distance_consistencies` (0x8d0f00) and
    ///    the other rules that need the count run for the size.
    ///
    /// The function does not do the other steps of the base `DCM2_d_node::activate` (0x414b30). Measured with `gdb` in
    /// the generated `wide` model 10604: `count_dimension(13)` comes from the `initialise` of the EQUAL in each
    /// `prepare`.
    pub(crate) fn activate_external_equal_d(&mut self, d: Id<DNode>) {
        let [h1, h2] = self.d_nodes[d].bonds;
        self.activate_bond(h1);
        self.activate_bond(h2);
        let p = self.partition_of_d(d);
        let kind = self.d_nodes[d].kind.0;
        self.partitions[p].global_data.count_dimension(kind);
        let data = self.external_equal[&d];
        if data.internal.is_none() && data.dimension_type == ConstraintKind::DISTANCE {
            self.partitions[p].global_data.count_dimension(13);
        }
    }

    /// Slot 244 of a d node (`external_equal_d_node`): `true` for a `DCM2_external_equal_d_node` (0x4bfa70), whose
    /// slot gives the node itself. The base function (0x287870) gives null. O(1).
    #[must_use]
    pub fn is_external_equal_d(&self, d: Id<DNode>) -> bool {
        self.external_equal.contains_key(&d)
    }

    /// Slot 149 of a g node (`external_equal_dist`): the node itself for a `DCM2_external_equal_dist` (0x4bfa30), and
    /// null for each other g node (the base function 0x277400). O(1).
    #[must_use]
    pub fn is_external_equal_dist(&self, g: Id<GNode>) -> bool {
        self.g_nodes[g]
            .equal_size
            .as_ref()
            .is_some_and(|es| es.kind == EqualSizeKind::External)
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::kinds::ConstraintKind;
    use crate::model::list::nodes_of;
    use crate::system::System;
    use crate::system::equal_distance::{EqualLink, EqualSizeKind};
    use crate::system::test_app::{Shape, TestApp};

    /// Two points and a size of 2.5.
    fn two_points_and_a_size() -> System<TestApp> {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(2, Shape::Point([3.0, 0.0]));
        s.app.shapes.insert(3, Shape::Size(2.5));
        s
    }

    #[test]
    fn the_add_of_a_size_reads_its_start_value() {
        let mut s = two_points_and_a_size();
        let size = s.add_g(AppPtr::from_addr(3)).expect("a size");
        assert_eq!(s.app.take_log(), ["g_identify(3)", "size_start_value(3)"]);
        assert!(s.is_external_equal_dist(size));
        let es = s.equal_size(size);
        assert_eq!((es.kind, es.class, es.start_value), (EqualSizeKind::External, -1, 2.5));
        assert!(es.scalar_size, "the byte +560 is 1");
        assert_eq!(s.g_nodes[size].s_status, [1; 3]);
        let unknown = s.partitions[s.main].unknown;
        assert_eq!(nodes_of(&s.g_nodes, &s.g_lists, unknown)[0], size);
        // The refresh asks the start value again.
        s.update_g_cache(size, true, 0);
        assert_eq!(s.app.take_log(), ["size_start_value(3)"]);
    }

    /// `DCM2_external_equal_dist::fixed_freedoms` (0x4bd960) reads the fixed state of the size, not its hes list: a
    /// free size has one freedom, and a frozen or a fixed size has none (measured in the `wide` seed 1039: the
    /// `DCM_freeze` of a size decreases the freedoms of `DCM_constraint_balance` by one).
    #[test]
    fn a_frozen_size_has_no_freedom() {
        use crate::system::nodes::FixedState;

        let mut s = two_points_and_a_size();
        let size = s.add_g(AppPtr::from_addr(3)).expect("a size");
        assert_eq!(s.equal_size_fixed_freedoms(size, true), (1, 0));
        s.g_nodes[size].fixed = FixedState::FROZEN;
        assert_eq!(s.equal_size_fixed_freedoms(size, true), (0, 1));
        s.g_nodes[size].fixed = FixedState::FIXED;
        assert_eq!(s.equal_size_fixed_freedoms(size, false), (0, 1));
    }

    #[test]
    fn an_equal_on_a_size_makes_its_internal_distance_in_the_pre_process() {
        let mut s = two_points_and_a_size();
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let size = s.add_g(AppPtr::from_addr(3)).expect("a size");
        s.app.dimensions.insert(10, (DType::Equal, 0.0));
        let d = s.add_d3(AppPtr::from_addr(10), g1, g2, size).expect("an EQUAL");
        assert!(s.is_external_equal_d(d));
        assert_eq!(s.d_nodes[d].kind, ConstraintKind::EQUAL);
        assert!(s.g_nodes[size].app_d_nodes.contains(&d));
        let main = s.main;
        s.process_equal_distance_constraints(main);
        let internal = s.external_equal[&d].internal.expect("slot 89 made the internal d node");
        assert_eq!(s.d_nodes[internal].kind, ConstraintKind::DISTANCE);
        assert!(matches!(
            s.d_nodes[internal].equal,
            Some(EqualLink::Handler { size: x, origin, .. }) if x == size && origin == Some(d)
        ));
        assert_eq!(s.equal_size(size).hes, [internal]);
        assert!(
            s.bonds[s.d_nodes[d].bonds[0]].passive,
            "prune_with_t_nodes passified the EQUAL"
        );
        let k = crate::system::edit::status_slot(s.globals.apply_state.0);
        assert_eq!(s.d_nodes[d].s_status[k], 15);
        // The erase of the internal d node takes its hes node from the size.
        s.erase_between_fixed(internal);
        assert!(s.equal_size(size).hes.is_empty());
        assert_eq!(s.equal_size(size).active, 0);
    }

    /// Slot 379 of a size of the application (`DCM2_external_equal_dist::historical_size_return`, 0x4bfa50) gives 1:
    /// the effective value of its internal distance is valid for each s status of the size.
    #[test]
    fn the_effective_value_of_the_internal_distance_of_a_size_is_always_valid() {
        let mut s = two_points_and_a_size();
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let size = s.add_g(AppPtr::from_addr(3)).expect("a size");
        s.app.dimensions.insert(10, (DType::Equal, 0.0));
        let d = s.add_d3(AppPtr::from_addr(10), g1, g2, size).expect("an EQUAL");
        let main = s.main;
        s.process_equal_distance_constraints(main);
        let internal = s.external_equal[&d].internal.expect("slot 89 made the internal d node");
        let k = crate::system::edit::status_slot(s.globals.apply_state.0);
        for status in [1, 3, 10, 11, 14] {
            s.g_nodes[size].s_status[k] = status;
            let (valid, value) = s.equal_distance_effective_value(internal);
            assert!(valid, "the s status {status}");
            assert_eq!(value.to_bits(), s.d_nodes[internal].data.value.to_bits());
        }
    }

    #[test]
    fn a_three_geometry_add_on_a_size_that_is_not_an_equal_gives_none() {
        let mut s = two_points_and_a_size();
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let size = s.add_g(AppPtr::from_addr(3)).expect("a size");
        s.app.dimensions.insert(10, (DType::Distance, 1.0));
        assert_eq!(s.add_d3(AppPtr::from_addr(10), g1, g2, size), None);
        assert!(s.external_equal.is_empty());
    }
}
