//! `add_d` and the dimension side of the cache refresh (notes section 111).
//!
//! The d node of the slice: the constructor with its two bonds, `just_constructed`, `activate`, and
//! `update_cache` with the frustum wrappers of 111.9. Each step that the slice does not reach panics with the task
//! that ports it, so that no path gives a silent difference.

use dcm_types::{AppPtr, ffi};

use dcm_frustum::app::Application;

use super::nodes::{Bond, DNode, FixedState, GNode, Geometry, VNode};
use super::p_node::PNode;
use super::{Partition, System};
use crate::measure::allowed::{GeometryFacts, allowed_two, n_constraints};
use crate::model::arena::Id;
use crate::model::dimension::{DimensionData, DirectedRecord, flags};
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_list};

/// The internal status `UNRESOLVED`.
const UNRESOLVED: i32 = 1;
/// The geometry types that `DCM2_encode_help_points` counts as curves: the mask 0x3C107C on a type of 21 or less.
const CURVE_TYPES: u32 = 0x003C_107C;
/// The types whose `requires_parameter` (slot 84) is true: the mask 0x340070.
const PARAMETER_TYPES: u32 = 0x0034_0070;
/// The types of S of `set_rigidity` up to 24: the mask 0xD0B.
const RIGID_TYPES_LOW: u64 = 0x0D0B;
/// The types of S of `set_rigidity` from 25: the mask 0x100000FBF04445D at `t − 25`.
const RIGID_TYPES_HIGH: u64 = 0x0100_000F_BF04_445D;
/// The type bits of `DCM2_g_node_util::ok_for_fixed_al_tan` (0x603920): the geometries that can keep a fixed
/// tangent alignment.
const FIXED_TANGENT_TYPES: u32 = 0x000F_047E;

/// The facts of one geometry of a g node for the permitted-pair rules. A geometry of the slice is no copy, thus it is
/// its own copy base.
pub(super) struct Facts<'a> {
    /// The geometry of the node
    pub(super) geometry: &'a Geometry,
    /// The node
    pub(super) node: Id<GNode>,
    /// The base curve of an offset curve (slot 114 of its geometry, the field +392: the root of its offset tree,
    /// [`System::offset_root`]), or the node itself
    pub(super) parent: Id<GNode>,
}

impl<F> System<F> {
    /// The facts of the geometry of `g` for the permitted-pair rules. O(k) in the depth of its offset tree.
    pub(super) fn facts(&self, g: Id<GNode>) -> Facts<'_> {
        let mut parent = g;
        while let Some(p) = self.g_nodes[parent].offset_parent {
            parent = p;
        }
        Facts {
            geometry: self.geometry(g),
            node: g,
            parent,
        }
    }
}

impl GeometryFacts for Facts<'_> {
    type Identity = Id<GNode>;
    fn kind(&self) -> GeometryKind {
        self.geometry.kind
    }
    fn identity(&self) -> Id<GNode> {
        self.node
    }
    fn copy_base(&self) -> Id<GNode> {
        self.node
    }
    fn offset_parent(&self) -> Id<GNode> {
        self.parent
    }
}

/// Return `true` if a raw geometry type is a curve for `DCM2_encode_help_points`.
fn is_curve(kind: GeometryKind) -> bool {
    u32::try_from(kind.0).is_ok_and(|t| t <= 21 && CURVE_TYPES & (1 << t) != 0)
}

/// `g_can_have_half_space` (0x384d10) for the types 0, 38, and 43: the type rule on the type of `own`, with `other`
/// as the other geometry (notes sections 94.5 and 111.9). Two different geometries never have the same parent.
fn can_have_half_space(own: GeometryKind, other: GeometryKind, circle_rule: bool) -> bool {
    match own.0 {
        1 | 12 => true,
        2 => circle_rule,
        3..=6 | 18..=21 => matches!(other.0, 0 | 2 | 12),
        _ => false,
    }
}

/// Return the two answers of `equal_distance_half_space` (frustum slot 117, 0x549520) for the cache of an
/// EQUAL_DISTANCE. The library writes 0 (`DCM_HALF_SPACE_NOT_SPECIFIED`) into each output first (0x560f50), and the
/// default of the library does not change them.
///
/// # Panics
///
/// For an answer that is not 0: `DCM2_process_equal_distance_half_spaces` (0x465020) and the prune rules that read
/// the half spaces of an EQUAL_DISTANCE have no port (task B.4).
pub(super) fn equal_distance_half_spaces(
    answer: (ffi::DCM_half_space, ffi::DCM_half_space),
) -> (ffi::DCM_half_space, ffi::DCM_half_space) {
    assert!(
        answer.0.0 == 0 && answer.1.0 == 0,
        "a half space of an EQUAL_DISTANCE from equal_distance_half_space ({}, {}): \
         DCM2_process_equal_distance_half_spaces (0x465020) comes with task B.4",
        answer.0.0,
        answer.1.0
    );
    answer
}

impl<F: Application> System<F> {
    /// Add a dimension or a constraint between two geometries: `DCM2_idim_sys_manager::add_d(ad, g1, g2, false)`
    /// (0x68e830) and the partition `add_d` (0x6506a0).
    ///
    /// First, `DCM2_part_replacement(g1, g2, null, null)` (0x797290, `part_replacements`) gives the two g
    /// nodes of the d node: a part child takes the place of its parent if the other g node is in the partition of the
    /// child. Measured with `gdb` in the generated CAD model of the seed 50 (the size 30): the d node of a point and a
    /// fixed line bonds to the part child of the line in the partition of the point, and
    /// `DCM2_d_node::activate` (0x414b30) of `add_d` reads the part child (`DCM2_r_p_l` from `DCM2_rigid_set_g_root`).
    ///
    /// Then `merge` (0x6a6ed0) puts the partitions of the two nodes together (notes section 111.3). The merge
    /// occurs also for a null `ad` and for a refused pair. Then the callbacks: `dimension_type`, then
    /// `dimension_point` for each curve end of a type that can have a help point, then the full refresh of
    /// `update_d_cache`. A null `ad` or a pair that `DCM2_dm_allowed` refuses gives `None`. One geometry (`g1 == g2`)
    /// goes to [`Self::add_d_one`].
    ///
    /// # Panics
    ///
    /// For each path that the slice does not reach, with the task that ports it: the replay commands, the types 19 to
    /// 22 and 36 with t nodes, the directed distances with a line, and the stops of [`Self::add_d_one`].
    pub fn add_d(&mut self, ad: AppPtr, g1: Id<GNode>, g2: Id<GNode>) -> Option<Id<DNode>> {
        self.add_d_with(ad, g1, g2, false)
    }

    /// [`Self::add_d`] with the PGM flag `pgm` of the manager `add_d(ad, g1, g2, pgm)` (0x68e830): slot 8 of the PGM
    /// interface gives `true` (refer to `pgm_add_d` in the module `pgm::nodes`).
    ///
    /// # Panics
    ///
    /// As [`Self::add_d`], and with `pgm` for one geometry (the `add_d` of 0x631200 with the flag).
    pub(crate) fn add_d_with(&mut self, ad: AppPtr, g1: Id<GNode>, g2: Id<GNode>, pgm: bool) -> Option<Id<DNode>> {
        let [g1, g2] = self.part_replacements([g1, g2]);
        let (p1, p2) = (self.partition_of(g1), self.partition_of(g2));
        let target = self.merge(p1, p2);
        // The partition `add_d` (0x6506a0) goes to the `add_d` of one geometry (0x631200) for g1 = g2.
        let d = if g1 == g2 {
            if pgm {
                crate::pgm::not_ported(
                    "the add of slot 8 with one geometry (add_d with the PGM flag)",
                    0x63_1200,
                );
            }
            self.add_d_one(target, ad, g1)
        } else {
            self.add_d_to_partition(target, ad, g1, g2, pgm)
        };
        // The manager deletes the two checkers after each add, also after a null result.
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        // The reads of a part child in `activate` come before the return.
        self.send_frustum_reads();
        d
    }

    /// The partition `add_d` (0x6506a0): the part of [`Self::add_d`] in the partition `p` of the two nodes. With
    /// `pgm`, `DCM2_frustum_dimension_type` asks slot 67 of the profile manager, the dimension data gets the flag
    /// 0x20 ([`flags::VALUE_ARGUMENT`]: its readers ask the PGM frustum), and the positioner of the manager globals
    /// (+400) does not act.
    ///
    /// # Panics
    ///
    /// With `pgm`: for an equal derivative type with t nodes, for an end that is not a point (the help points of
    /// `DCM2_encode_help_points` with the flag), and for a null profile manager.
    fn add_d_to_partition(
        &mut self,
        p: Id<Partition>,
        ad: AppPtr,
        g1: Id<GNode>,
        g2: Id<GNode>,
        pgm: bool,
    ) -> Option<Id<DNode>> {
        if ad.is_null() {
            return None;
        }
        let kind = if pgm {
            let Some(manager) = self.pgm.shared_manager() else {
                crate::pgm::not_ported("the PGM dimension_type with no profile manager", 0x55_e350);
            };
            self.app.send_frustum_reads();
            ConstraintKind(manager.pgm_dimension_type(ad))
        } else {
            ConstraintKind(self.app.dimension_type(ad) as i32)
        };
        let allowed = allowed_two(kind, &self.facts(g1), &self.facts(g2));
        if !allowed {
            return None;
        }
        assert!(
            !matches!(self.partitions[p].last_command, 8 | 9),
            "the replay path of add_d comes with task K.4"
        );
        let equal_derivative = super::equal_derivative::is_equal_derivative_type(kind.0);
        if pgm
            && ((equal_derivative && self.use_t_nodes(p))
                || self.geometry(g1).kind != GeometryKind::POINT
                || self.geometry(g2).kind != GeometryKind::POINT)
        {
            crate::pgm::not_ported(
                "the add of slot 8 with an end that is not a point, or with t nodes (the PGM frustum of the help \
                 points)",
                0x65_06a0,
            );
        }
        if equal_derivative && self.use_t_nodes(p) {
            // The t form (0x6506a0, decompiled line 179): no reset and no activate (slot 52).
            let d = self.make_t_equal_derivative_d_node(p, ad, g1, g2, kind);
            self.partitions[p].balance_valid = false;
            self.add_application_d_node(g1, d);
            self.add_application_d_node(g2, d);
            return Some(d);
        }
        match self.partitions[p].e_status {
            4 => {
                self.reset(p, true);
                self.partitions[p].e_status = 5;
            }
            5 => {}
            _ => self.reset(p, true),
        }
        let d = self.new_d_node(p, ad, g1, g2, kind);
        if pgm {
            // The constructor of the d node with the flag `true` (0x405980, `make_dimension_data`).
            self.d_nodes[d].data.flags |= flags::VALUE_ARGUMENT;
        }
        if kind == ConstraintKind::NORMAL {
            // The constructor of `DCM2_normal_d_node` (0x73ea00) after the base constructor: +312 is null, and +320 is
            // the node itself. With no `DCM2_dimension` argument, the data +84 does not change.
            self.d_nodes[d].normal = Some(super::normal::NormalPart::Normal(Default::default()));
        }
        if equal_derivative {
            // The constructor of `DCM2_equal_derivative_d_node` (0x45edb0) after the base constructor: +320 is null,
            // and the three bytes +312 thru +314 are 1.
            self.d_nodes[d].equal_derivative = Some(Default::default());
        }
        self.just_constructed(d);
        self.activate(d);
        self.update_d_cache(d, true);
        self.partitions[p].balance_valid = false;
        for g in [g1, g2] {
            let list = &mut self.g_nodes[g].app_d_nodes;
            if !list.contains(&d) {
                list.push(d);
            }
        }
        assert!(
            !matches!(self.d_nodes[d].data.directed.map(|r| r.kind), Some(2 | 3)),
            "a directed distance with a reference line comes with task B.4"
        );
        Some(d)
    }

    /// `DCM2_idimension_system::add_d(ad, g, false)` (0x631200): a constraint on one geometry, which the partition
    /// `add_d` (0x6506a0) calls for g1 = g2. The manager `add_d` merged the partition before, and the function does not
    /// reset the partition. O(1) plus the callbacks.
    ///
    /// 1. A null `ad` gives `None`. The callback `dimension_type`, then `DCM2_dm_allowed(type, g, null)` (0x38b500,
    ///    [`crate::measure::allowed::allowed_one`]): a refused type gives `None`.
    /// 2. A CURVE_LENGTH (25) makes a `DCM2_curve_length_d_node` (0x2f4b70), and an equal derivative (the types 19
    ///    thru 22 and 36) a `DCM2_equal_derivative_d_node` (0x45ed50): the d node constructor with the two bonds on g
    ///    and a `DCM2_single_geometry_dimension_data` (`new_single_geometry_d_node`, no callback). The solve
    ///    object of a curve length d node (+312) is null. Then slot 39 (`just_constructed`), whose
    ///    `reset_help_points` asks `dimension_parameters` (`update_my_hp_cache`, 0x386c40), slot 52 (`activate(true)`),
    ///    and slot 50 (`update_d_cache(true)`), whose `update_cached_help_points` (0x383190) asks it again.
    /// 3. +2428 (`balance_valid`) becomes 0, and g gets the d node in its list of application d nodes. The positioner
    ///    (manager globals +400) is null in the port.
    ///
    /// # Panics
    ///
    /// For a partition with t nodes (`DCM2_make_t_curve_length_d_node` and `DCM2_make_t_equal_derivative_d_node`, task
    /// C.1ml), for the other types (`BUG()` in the original), and for the stops of `new_single_geometry_d_node` (a
    /// geometry with no class pointer or with no help parameter, task B.3).
    pub fn add_d_one(&mut self, p: Id<Partition>, ad: AppPtr, g: Id<GNode>) -> Option<Id<DNode>> {
        if ad.is_null() {
            return None;
        }
        let kind = ConstraintKind(self.app.dimension_type(ad) as i32);
        let facts = self.facts(g);
        if !crate::measure::allowed::allowed_one(kind, &facts) {
            return None;
        }
        let equal_derivative = match kind.0 {
            25 => false,
            19..=22 | 36 => true,
            t => panic!("add_d with one geometry (0x631200) of the type {t} is BUG() in the original"),
        };
        let d = if self.use_t_nodes(p) {
            // The t forms make and construct the d node, and they do not activate it (slot 52).
            if equal_derivative {
                self.make_t_equal_derivative_d_node_on_one(p, ad, g, kind)
            } else {
                self.make_t_curve_length_d_node(p, g, ad)
            }
        } else {
            let d = self.new_single_geometry_d_node(p, ad, g, kind);
            if equal_derivative {
                // The constructor 0x45ed50 after the base constructor: +320 is null, and the bytes +312 thru +314 are
                // 1.
                self.d_nodes[d].equal_derivative = Some(Default::default());
            }
            self.just_constructed(d);
            self.activate(d);
            d
        };
        self.update_d_cache(d, true);
        self.partitions[p].balance_valid = false;
        let list = &mut self.g_nodes[g].app_d_nodes;
        if !list.contains(&d) {
            list.push(d);
        }
        Some(d)
    }

    /// The d node constructor (0x405980) with its two bonds (0x61dae0) and `make_dimension_data` (0x405700).
    ///
    /// The d node goes to the head of the dimension list of the partition `p`, and each bond to the head of the
    /// bond list of its g node. The help points of the ends come from `DCM2_encode_help_points` (0x383710), with
    /// its callbacks.
    pub(super) fn new_d_node(
        &mut self,
        p: Id<Partition>,
        ad: AppPtr,
        g1: Id<GNode>,
        g2: Id<GNode>,
        kind: ConstraintKind,
    ) -> Id<DNode> {
        let list = self.partitions[p].dimensions;
        self.new_d_node_in(list, ad, g1, g2, kind)
    }

    /// [`Self::new_d_node`] at the head of the list `list`: `DCM2_idimension_system::check` (0x2dcf90) gives the
    /// system dimension list (+144) and the application pointer of `DCM_check_dimension`.
    pub(super) fn new_d_node_in(
        &mut self,
        list: Id<NodeList<DNode>>,
        ad: AppPtr,
        g1: Id<GNode>,
        g2: Id<GNode>,
        kind: ConstraintKind,
    ) -> Id<DNode> {
        // `make_dimension_data` (0x405700): two nodes of one offset tree (`shares_offset_tree`, 0x76a180) get a
        // dimension data with no help point and the flag 0x01000000 (+120), with no callback.
        let shared = !matches!(kind.0, 16 | 26 | 78) && self.shares_offset_tree(g1, g2);
        let data = if shared {
            let kinds = (self.geometry(g1).kind, self.geometry(g2).kind);
            let mut data = DimensionData::new(kind, true, 0.0, 0, None, Some(kinds));
            data.flags |= 0x0100_0000;
            data
        } else {
            self.help_point_data(ad, kind, g1, g2)
        };
        self.insert_d_node(list, ad, g1, g2, kind, data)
    }

    /// `DCM2_d_node::new_dd_from_hps(ad, null, kind, G1, G2, 0)` (0x405580) on the geometries of `g1` and `g2`: the
    /// help point bits of [`Self::encode_help_points`], with its callbacks, and a help object for each end with its
    /// bit. O(1) plus the callbacks.
    pub(super) fn help_point_data(
        &mut self,
        ad: AppPtr,
        kind: ConstraintKind,
        g1: Id<GNode>,
        g2: Id<GNode>,
    ) -> DimensionData {
        let code = self.encode_help_points(ad, kind, g1, g2);
        let kinds = (self.geometry(g1).kind, self.geometry(g2).kind);
        let mut data = DimensionData::new(kind, true, 0.0, 0, None, Some(kinds));
        data.help_points = [code & 1 != 0, code & 2 != 0];
        for (i, g) in [g1, g2].into_iter().enumerate() {
            if data.help_points[i] {
                data.parameters[i] = self.new_parameter_end(kind, g);
                data.vectors[i] = self.new_vector_end(g);
            }
        }
        data
    }

    /// The d node constructor (0x405980) of a d node with its two ends on `g` (`DCM2_curve_length_d_node`, 0x2f4b70,
    /// and `DCM2_equal_derivative_d_node`, 0x45ed50), at the head of the dimension list of the partition `p`.
    ///
    /// `make_dimension_data` (0x405700) goes to `new_dd_from_hps` (0x405580) with the application pointer, which
    /// makes a `DCM2_single_geometry_dimension_data` (0x383ff0) with no callback: the flags
    /// [`flags::NOT_NEGATIVE`], and two ends on the geometry, each with `DCM2_new_help_point(g, t == 25)`. Then
    /// `just_constructed` of the data (0x384a60). Slot 33 of the geometry (`pgm_loop_parametric`) is the base function
    /// in the port, which has no profile frustum, thus the PGM loop bit (0x200000) does not occur. O(1).
    ///
    /// # Panics
    ///
    /// For a geometry with a bit of the mask 0xA703800 at +28 (`make_dimension_data` takes it as null), and for a
    /// geometry with no help object (the two ends of the port need one): task B.3.
    pub(super) fn new_single_geometry_d_node(
        &mut self,
        p: Id<Partition>,
        ad: AppPtr,
        g: Id<GNode>,
        kind: ConstraintKind,
    ) -> Id<DNode> {
        let geometry = self.geometry(g);
        assert!(
            geometry.type_bit & 0x0A70_3800 == 0,
            "the single geometry dimension data (0x383ff0) of a geometry with no class pointer (the mask 0xA703800, \
             make_dimension_data 0x405700) comes with task B.3"
        );
        let data = self.single_geometry_data(kind, g);
        let list = self.partitions[p].dimensions;
        self.insert_d_node(list, ad, g, g, kind, data)
    }

    /// `DCM2_single_geometry_dimension_data(globals, ad, null, kind, G)` (0x383ff0) on the geometry of `g`, with no
    /// callback: the flags [`flags::NOT_NEGATIVE`], and two ends on the geometry, each with `DCM2_new_help_point(g, t ==
    /// 25)`. O(1).
    ///
    /// # Panics
    ///
    /// For a geometry with no help object (the two ends of the port need one): task B.3.
    pub(super) fn single_geometry_data(&mut self, kind: ConstraintKind, g: Id<GNode>) -> DimensionData {
        let mut data = DimensionData::new(kind, true, 0.0, 0, None, None);
        data.single_geometry = true;
        for i in 0..2 {
            data.parameters[i] = self.new_parameter_end(kind, g);
            data.vectors[i] = self.new_vector_end(g);
            data.help_points[i] = data.parameters[i].is_some() || data.vectors[i].is_some();
        }
        assert!(
            data.help_points == [true, true],
            "a single geometry dimension data (0x383ff0) on the geometry type {} with no help object comes with task \
             B.3",
            self.geometry(g).kind.0
        );
        data
    }

    /// The part of the d node constructor (0x405980) after `make_dimension_data`: the creation number, the two bonds
    /// (0x61dae0), and the d node at the head of the list `list`. O(1).
    pub(super) fn insert_d_node(
        &mut self,
        list: Id<NodeList<DNode>>,
        ad: AppPtr,
        g1: Id<GNode>,
        g2: Id<GNode>,
        kind: ConstraintKind,
        data: DimensionData,
    ) -> Id<DNode> {
        self.globals.node_counter = self.globals.node_counter.wrapping_add(1);
        let creation_number = self.globals.node_counter;
        // The d node needs its bond ids, and each bond needs the d node id: the arena gives the next ids in order.
        let d = self.d_nodes.next_id();
        let h1 = self.new_bond(d, g1);
        let h2 = self.new_bond(d, g2);
        self.bonds[h1].pair = Some(h2);
        self.bonds[h2].pair = Some(h1);
        let inserted = self.d_nodes.insert(DNode {
            links: crate::model::list::Links::default(),
            app: ad,
            data,
            bonds: [h1, h2],
            kind,
            rows: 0,
            creation_number,
            s_status: [16; 3],
            help_point_class: 0,
            properties: -1,
            flags: 0,
            rigid: false,
            status: 0,
            previous_status: [0, 0],
            number: 0,
            walk: false,
            circle_roots: [0, 0],
            changed: super::changes::NO_CHANGE,
            unusable: false,
            depends_on_inequality: false,
            stored_status: [16; 2],
            no_status: false,
            extra: [None, None],
            internal: None,
            star: None,
            equal: None,
            directed_class: None,
            normal: None,
            equal_derivative: None,
            t_d: None,
            app_equal_t: None,
            ted: None,
        });
        debug_assert_eq!(inserted, d, "the arena gave the announced id");
        self.take_handle(super::delete::d_handle(d));
        move_to_list(&mut self.d_nodes, &mut self.d_lists, d, Some(list), None);
        d
    }

    /// `DCM2_h_node::DCM2_h_node(d, g)` (0x61dae0): a bond at the head of the bond list of `g`. Each of the two
    /// counters of the list increases by 1.
    pub(crate) fn new_bond(&mut self, d: Id<DNode>, g: Id<GNode>) -> Id<Bond> {
        self.assert_not_dormant(g, "DCM2_h_node::DCM2_h_node (0x61dae0)");
        let list = self.g_nodes[g].bonds;
        let bond = self.bonds.insert(Bond {
            links: crate::model::list::Links::default(),
            g_node: g,
            d_node: d,
            pair: None,
            passive: false,
            number: 0,
            t_node: None,
        });
        move_to_list(&mut self.bonds, &mut self.bond_lists, bond, Some(list), None);
        let counts = &mut self.g_nodes[g].bond_counts.0;
        counts[0] += 1;
        counts[1] += 1;
        bond
    }

    /// `DCM2_encode_help_points(app, dim, t, G1, G2, pgm)` (0x383710): bit 0 for a help point on G1, bit 1 on
    /// G2. For the types 0, 6, 7, 18, and 38, each curve end asks `dimension_point`, G1 first. An end with
    /// `requires_parameter` (slot 84: a spline or a parametric curve) gives the bit with no callback. An ellipse end
    /// asks `ellipse_dimension_parameter` first, and the answer `PARAMETER` gives the bit with no `dimension_point`. If
    /// G1 and G2 are not curves, the result is 0 for all types, before the switch of the type. For the types 19 to 22
    /// and 36, each curve end whose `alias()` (slot 3) is 3 gives its bit with no callback. For the type 13, refer to
    /// [`Self::encode_equal_distance_help_points`].
    ///
    /// # Panics
    ///
    /// For a curve end of the types 49 to 59 (tasks B.3 and B.4).
    pub(super) fn encode_help_points(&mut self, ad: AppPtr, kind: ConstraintKind, g1: Id<GNode>, g2: Id<GNode>) -> u8 {
        let (k1, k2) = (self.geometry(g1).kind, self.geometry(g2).kind);
        if !is_curve(k1) && !is_curve(k2) {
            return 0;
        }
        let (c1, c2) = (is_curve(k1), is_curve(k2));
        match kind.0 {
            0 | 6 | 7 | 18 | 38 => {}
            19..=22 | 36 => {
                // Each curve end whose `alias()` (slot 3) is 3 gives its bit, with no callback.
                let parametric = |c: bool, g: Id<GNode>| u8::from(c && self.alias_is_parametric(g));
                return parametric(c1, g1) + 2 * parametric(c2, g2);
            }
            13 => return self.encode_equal_distance_help_points(ad, [g1, g2], [c1, c2]),
            // The case 25 (`LABEL_47`): the two ends get a help point, with no callback.
            25 => return 3,
            49..=59 => {
                panic!("the help points of type {} come with tasks B.3 and B.4", kind.0)
            }
            _ => return 0,
        }
        if c1 && c2 && kind.0 == 6 {
            return 0;
        }
        let end = |g: Id<GNode>| -> u8 {
            let geometry = self.geometry(g);
            let t = u32::try_from(geometry.kind.0).unwrap_or(u32::MAX);
            // Slot 84 (`requires_parameter`) gives the bit with no callback (0x383710, the decompiled line 92).
            if t <= 21 && PARAMETER_TYPES & (1 << t) != 0 {
                return 1;
            }
            // An ellipse with no PGM asks `ellipse_dimension_parameter` first (0x383750 thru 0x383a9e).
            if (geometry.kind.0 & !16) == 3 && self.ellipse_end_has_parameter(ad, geometry.app) {
                return 1;
            }
            u8::from(self.app.dimension_point(ad, geometry.app).is_some())
        };
        let mut code = 0;
        if c1 {
            code += end(g1);
        }
        if c2 {
            code += 2 * end(g2);
        }
        code
    }

    /// The type 13 (`DCM_EQUAL_DISTANCE`) of `DCM2_encode_help_points` (0x383710, the cases 13 at 0x383938 and
    /// 0x3839d9). `curves` tells which of the two ends are curves (the mask 0x3C107C), and at least one is. O(1).
    ///
    /// If slot 114 (`offset_base`) of the two geometries gives one geometry, the result is 0 with no callback. Else
    /// each curve end `g`, G1 first, with the other end `o`:
    ///
    /// 1. `requires_parameter` (slot 84) gives the bit with no callback.
    /// 2. An ellipse or an offset ellipse asks `equal_distance_dimension_parameter(d, g, o)` (0x55f990). The answer 0
    ///    (`DCM_ED_PARAMETER`) gives the bit.
    /// 3. Else the bit is the answer of `equal_distance_dimension_point(d, g, o)` (0x55e5d0).
    ///
    /// The port has no PGM dimension (the argument `DCM2_dimension *` is null), thus the pgm branches (slot 20 of the
    /// dimension, 0x383891) do not occur.
    fn encode_equal_distance_help_points(&mut self, ad: AppPtr, g: [Id<GNode>; 2], curves: [bool; 2]) -> u8 {
        let base = |s: &Self, n: Id<GNode>| s.geometry_offset_base(s.g_nodes[n].geometry);
        if base(self, g[0]) == base(self, g[1]) {
            return 0;
        }
        let end = |this: Id<GNode>, other: Id<GNode>| -> u8 {
            let geometry = self.geometry(this);
            let t = u32::try_from(geometry.kind.0).unwrap_or(u32::MAX);
            if t <= 21 && PARAMETER_TYPES & (1 << t) != 0 {
                return 1;
            }
            let (a, b) = (geometry.app, self.geometry(other).app);
            if (geometry.kind.0 & !16) == 3 && self.app.equal_distance_dimension_parameter(ad, a, b).0.0 == 0 {
                return 1;
            }
            u8::from(self.app.equal_distance_dimension_point(ad, a, b).is_some())
        };
        let mut code = 0;
        if curves[0] {
            code += end(g[0], g[1]);
        }
        if curves[1] {
            code += 2 * end(g[1], g[0]);
        }
        code
    }

    /// Slot 114 (`offset_base`) of the geometry `id`: the base curve of an offset curve (0x5d6d00), else the geometry
    /// itself (0x5da4c0). A copy (0x5d6d50) of a geometry with an offset type bit (0xF0000) gives the offset base of
    /// its original, unless the byte "use best code" (manager globals +19) is set. The offset base field of a copy
    /// (+400) has no writer in the port, thus it is null. O(1).
    pub(crate) fn geometry_offset_base(&self, id: Id<Geometry>) -> Id<Geometry> {
        let geometry = &self.geometries[id];
        if let Some(offset) = &geometry.offset {
            return offset.base;
        }
        match geometry.original {
            Some(original) if !self.globals.use_best_code && geometry.type_bit & 0xF_0000 != 0 => {
                self.geometry_offset_base(original)
            }
            _ => id,
        }
    }

    /// `DCM2_d_node::just_constructed()` (slot 39, 0x412f50): CONCENTRIC between two points becomes COINCIDENT,
    /// the flag bits, the identity bit, the property bits, and the rows. No callback.
    pub(crate) fn just_constructed(&mut self, d: Id<DNode>) {
        let (k1, k2) = self.end_kinds(d);
        if self.d_nodes[d].kind == ConstraintKind::CONCENTRIC && k1 == GeometryKind::POINT && k2 == GeometryKind::POINT
        {
            self.d_nodes[d].kind = ConstraintKind::COINCIDENT;
            self.d_nodes[d].data.kind = ConstraintKind::COINCIDENT;
        }
        self.set_dimension_properties(d);
        let t = self.d_nodes[d].kind.0;
        if t == 6 {
            // `set_identity` (0x400e90): the classes of the two geometries, with 12 as 2.
            let class = |k: GeometryKind| if k.0 == 12 { 2 } else { k.0 };
            if class(k1) == class(k2) {
                self.d_nodes[d].flags |= 1;
            }
        }
        let b0 = self.d_nodes[d].flags & 1 != 0;
        let lines = k1 == GeometryKind::LINE && k2 == GeometryKind::LINE;
        let circle1 = matches!(k1.0, 2 | 12);
        let ellipse1 = k1 == GeometryKind::ELLIPSE;
        // The bit 1 with B0 needs `a_concentric_geometry` (0x5913b0) of g1: the types 0, 2, 3, 12, and 17 give `true`.
        // Measured with two points: the IDENTICAL of `x2_comsol_circles` and a COINCIDENT of `x2_comsol_polygon`
        // (step 538) have the bits 7. The bit 3 with B0 needs `an_alias_parametric` (0x591380, slot 3 of the geometry
        // is 3): a point, a line, and a circle give `false` for it.
        let concentric1 = crate::numeric::equivalence::a_concentric_type(k1.0);
        let p = [
            b0 || (lines && t == 0),
            t == 2 || (b0 && concentric1),
            b0,
            matches!(t, 4 | 5),
            t == 12 || (b0 && circle1),
            t == 44 || (b0 && ellipse1),
            t == 45 || (b0 && ellipse1),
            t == 72,
        ];
        let node = &mut self.d_nodes[d];
        node.properties = p
            .into_iter()
            .enumerate()
            .filter(|&(_, on)| on)
            .fold(0, |bits, (k, _)| bits | 1 << k);
        match t {
            6 => {
                if node.flags & 1 != 0 {
                    node.flags |= 0x100;
                }
            }
            2 | 43 => node.flags |= 0x100,
            0 if lines => node.flags |= 0x100,
            _ => {}
        }
        self.set_n_constraints(d);
        // `DCM2_dimension_data::initialise(g2 byte +138, false)` (0x4131df).
        self.d_nodes[d].data.initialise_roots(false);
        self.initialise_dimension_ends(VNode::D(d), false);
        // The end: bit 2 of +296 for two g nodes of one offset tree (`shares_offset_tree`, 0x76a180).
        let [h1, h2] = self.d_nodes[d].bonds;
        if self.shares_offset_tree(self.bonds[h1].g_node, self.bonds[h2].g_node) {
            self.d_nodes[d].flags |= 4;
        }
    }

    /// `set_n_constraints()` (slot 158, 0x4028c0): the rows of `DCM2_dm_n_constraints`. A d node with an equal
    /// derivative handler (+288, its slot 6) takes the rows of
    /// [`Self::equal_derivative_handler_set_n_constraints`].
    pub(crate) fn set_n_constraints(&mut self, d: Id<DNode>) {
        // A `DCM2_t_curve_length_d_node` and a `DCM2_tcl_star_d_node` keep the base slot 158 (0x4028c0, the relocations
        // of 0xe22dc0 and 0xe21618).
        let plain_curve_length = self.d_nodes[d].t_d.is_none() && self.star_of_d(d).is_none();
        if self.d_nodes[d].kind == ConstraintKind::CURVE_LENGTH && plain_curve_length {
            self.curve_length_set_n_constraints(d);
            return;
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let rows = n_constraints(self.d_nodes[d].kind, &self.facts(g1), &self.facts(g2));
        if matches!(
            self.d_nodes[d].equal,
            Some(super::equal_distance::EqualLink::Derivative { .. })
        ) {
            self.equal_derivative_handler_set_n_constraints(d, rows);
            return;
        }
        self.d_nodes[d].rows = rows;
    }

    /// Return the geometry types of the two ends of a d node.
    fn end_kinds(&self, d: Id<DNode>) -> (GeometryKind, GeometryKind) {
        let [h1, h2] = self.d_nodes[d].bonds;
        (
            self.geometry(self.bonds[h1].g_node).kind,
            self.geometry(self.bonds[h2].g_node).kind,
        )
    }

    /// `set_dimension_properties()` (slot 41, 0x406850): the flag bits that select the query callbacks.
    ///
    pub(crate) fn set_dimension_properties(&mut self, d: Id<DNode>) {
        let (k1, k2) = self.end_kinds(d);
        let t = self.d_nodes[d].kind.0;
        let lin = (k1.0 & !2) == 1;
        let implies_pp = match t {
            0 => k1 == GeometryKind::LINE && k2 == GeometryKind::LINE,
            6 | 16 | 26 => (k1 == k2) && matches!(k1.0, 1 | 3),
            _ => false,
        };
        // Slot 244 (`external_equal_d_node`) of an EQUAL constraint is not null.
        let pp = matches!(t, 4 | 5) || self.is_external_equal_d(d) || (lin && t == 9) || implies_pp;
        // Slot 123, `DCM2_d_node::can_be_rigid_dimension` (0x400de0): false for a d node with a variable.
        let rigid = !self.dimension_has_variable(d)
            && match t {
                25 => self.globals.options.get(10330) != 0,
                0 | 1 | 31 => self.globals.options.get(10340) != 0,
                _ => false,
            };
        // Slot 207 (`normal_constraint`): 1 for a `DCM2_normal_d_node` (0x743ea0), 0 in the base class.
        let normal = self.is_normal_d(d);
        let f = &mut self.d_nodes[d].data.flags;
        for (bit, on) in [
            (flags::READ_PP_ALIGNMENT, pp),
            (flags::READ_TAN_ALIGNMENT, t == 7),
            (flags::READ_NORM_ALIGNMENT, normal),
            (flags::READ_RIGIDITY, rigid),
            (flags::READ_ED_ALIGNMENT, matches!(t, 19..=22 | 36)),
        ] {
            if on {
                *f |= bit;
            } else {
                *f &= !bit;
            }
        }
    }

    /// `DCM2_d_node::activate(true)` (slot 52, 0x414b30): the rows, the two bonds, the status `UNRESOLVED`, the root
    /// steps of [`Self::activate_roots`], and the help point class. The only callback is the read of a locked help
    /// parameter (slot 20 of the dimension data, [`Self::reset_all_locked_help`]).
    ///
    /// `add_d` calls it for a new d node, and `DCM2_d_node::initialise` (0x414740) calls it in each full solve.
    /// `DCM2_v_node::activate(true)` (0xb85610) clears the unusable bit (0x40 of +228) and activates the cf node of the
    /// variable of the d node (+128, `DCM2_ap_node::activate`, 0x61dab0, [`Self::set_dimension_cf_passive`]). Thus in
    /// `initialise_nodes` (0x640540) the cf node of the d node goes to the head before the e node terms do: measured
    /// with `gdb` in the ineq session 2945, the cf list of the distance variable is the term and then the d node. `DCM2_h_node::activate`
    /// (0x61dbf0) runs on the bond +120 and then on its pair bond (+64), thus a bond that the last plan made passive
    /// goes to the head of its list again. Then `count_dimension` (0x5a62e0) on the global data of the partition of
    /// the node (d node +56).
    pub(crate) fn activate(&mut self, d: Id<DNode>) {
        if self.d_nodes[d].t_d.is_some() {
            // Slot 52 of the two classes of t d nodes (0xaf1fd0, 0xaf70b0).
            self.activate_t_d_node(d);
            return;
        }
        if let Some(&v) = self.dimension_variables.get(&d) {
            self.set_dimension_cf_passive(v, false);
        }
        if self.d_nodes[d].kind == ConstraintKind::SYMMETRIC {
            self.activate_symmetric(d);
            return;
        }
        if self.patterned.contains_key(&d) {
            self.activate_patterned_d_node(d);
            return;
        }
        if self.patterned_2d.contains_key(&d) {
            self.activate_patterned_2d_d_node(d);
            return;
        }
        if self.equal_relative_transforms.contains_key(&d) {
            self.activate_equal_relative_transform(d);
            return;
        }
        if self.is_external_equal_d(d) {
            self.activate_external_equal_d(d);
            return;
        }
        self.d_nodes[d].unusable = false;
        self.set_n_constraints(d);
        let [h1, h2] = self.d_nodes[d].bonds;
        self.activate_bond(h1);
        self.activate_bond(h2);
        let k = super::edit::status_slot(self.globals.apply_state.0);
        let node = &mut self.d_nodes[d];
        node.s_status[k] = UNRESOLVED;
        let status = node.s_status[k];
        node.s_status = [status; 3];
        let kind = node.kind.0;
        let p = self.partition_of_d(d);
        self.partitions[p].global_data.count_dimension(kind);
        // Slot 20 of the dimension data (`reset_all_locked_help`, 0x37ffc0): an end whose help object is locked (a
        // fixed t node of its bond writes +28 = 1) reads its help parameter again.
        self.reset_all_locked_help(super::nodes::VNode::D(d));
        self.activate_roots(d);
        let node = &mut self.d_nodes[d];
        node.flags &= !2;
        // `classify_help_point_type` (0x40b020): 0 with no help point. Slot 261 of a normal support d node (0x3fe3b0)
        // writes 0.
        match node.data.help_points {
            [false, false] => node.help_point_class = 0,
            _ if matches!(node.normal, Some(super::normal::NormalPart::Support { .. })) => node.help_point_class = 0,
            _ => self.classify_help_point_type(d),
        }
        // Decompiled lines 38 thru 52: a d node with a handler (+288) gets the value of its measure.
        if matches!(
            self.d_nodes[d].equal,
            Some(super::equal_distance::EqualLink::Handler { .. })
        ) {
            self.activate_internal_distance_value(d);
        }
    }

    /// `DCM2_d_node::update_cache(full)` (slot 50, 0x4080d0): the dimension refresh of a d node with its callbacks
    /// (notes section 111.8).
    ///
    /// The full refresh sets the properties first, then runs the refresh of the dimension data, then
    /// `set_rigidity`, [`Self::update_cache_on_replaced_directed_distances`],
    /// [`Self::assess_cache_changes_for_directed_distances`], `set_alignment`, and the last step of
    /// [`Self::refresh_roots_from_half_space`]. The refresh that is not full runs only the refresh of the data and
    /// `update_cache_on_replaced_directed_distances`. Slot 50 of EQUAL_DISTANCE (0x465220) then refreshes the
    /// internal dimension data ([`Self::update_internal_data_cache`]).
    pub(crate) fn update_d_cache(&mut self, d: Id<DNode>, full: bool) {
        self.update_cache_status(2);
        let line = if full { self.directed_reference_line(d) } else { None };
        if full {
            self.set_dimension_properties(d);
        }
        if full && self.patterned.contains_key(&d) {
            // Slot 12 of a `DCM2_patterned_dimension_data` (0x385c00) reads the multiplier first.
            self.update_pattern_multiplier(d);
        }
        if full && self.patterned_2d.contains_key(&d) {
            // Slot 12 of a `DCM2_patt2d_dimension_data` (0x385af0) reads the two multipliers first.
            self.update_pattern_2d_multipliers(d);
        }
        self.update_data_cache(VNode::D(d), full);
        if full {
            self.set_rigidity(VNode::D(d));
        }
        self.update_cache_on_replaced_directed_distances(d);
        if full {
            self.assess_cache_changes_for_directed_distances(d, line);
            self.set_alignment(d);
            self.refresh_roots_from_half_space(d);
        }
        if self.d_nodes[d].internal.is_some() {
            self.update_internal_data_cache(d, full);
        }
        if self.arc_lengths.contains_key(&d) {
            self.update_arc_length_cache(d, full);
        }
    }

    /// The last step of `DCM2_d_node::update_cache(true)` (0x4080d0, notes section 111.8). O(1) plus the update.
    ///
    /// Slot 129 of a plain d node is `DCM2_d_node::system` (0x3fe2b0). Thus slot 317
    /// ([`Self::update_roots_from_half_space`]) runs only if the list of the node (+8) is the dimension list (+104)
    /// or the dormant dimension list (+112) of its partition (list +16). The port has no dormant dimension list, and
    /// a d node of the system dimension list (+144) does not get the step.
    pub(crate) fn refresh_roots_from_half_space(&mut self, d: Id<DNode>) {
        let p = self.partition_of_d(d);
        if self.d_nodes[d].links.list_field() == Some(self.partitions[p].dimensions) {
            self.update_roots_from_half_space(d);
        }
    }

    /// Return the dimension data of a v node: slot 40 (`dimension_data`).
    pub(crate) fn data(&self, v: VNode) -> &DimensionData {
        match v {
            VNode::D(d) => &self.d_nodes[d].data,
            VNode::R(r) => &self.r_nodes[r].data,
        }
    }

    /// Return the dimension data of a v node for a change: slot 40 (`dimension_data`).
    pub(crate) fn data_mut(&mut self, v: VNode) -> &mut DimensionData {
        match v {
            VNode::D(d) => &mut self.d_nodes[d].data,
            VNode::R(r) => &mut self.r_nodes[r].data,
        }
    }

    /// `DCM2_frustum_wrapper::dimension_alignment(data, globals)` (0x55d590) of the dimension data of `v` with the
    /// application pointer `ad`, the d type `t`, and the dimension flags `f` (+120). O(1).
    ///
    /// - A SYMMETRIC (the type 9) asks `symmetry_alignment` ([`Self::symmetry_alignment_of`]).
    /// - A circular pattern (slot 5 of the data, `is_circular_pattern`, 0x388f20: the byte +148 of a
    ///   `DCM2_patterned_dimension_data`, and 0 in the base 0x3124e0) asks slot 95 of the frustum (+760,
    ///   `circular_pattern_alignment`). A result that is not 1 thru 3 gives 0. Measured in the record of
    ///   `x2_comsol_pattern`: the d nodes of the linear patterns ask `dimension_alignment`, and the d node 143 of a
    ///   circular pattern asks no callback.
    /// - Each other type asks `dimension_alignment`: a PERPENDICULAR (5) gives 0 for the answers 2 and 3, and the
    ///   other types give 0 for the answers 4 and 5.
    ///
    /// `DCM2_dimension_data::pp_alignment` (0x385d50) of the debug transmit calls the same wrapper.
    ///
    /// # Panics
    ///
    /// For the object at the manager globals +344 (bit 0x20 of the flags): task B.4.
    pub(crate) fn frustum_pp_alignment(&self, v: VNode, ad: dcm_types::AppPtr, t: i32, f: u32) -> i32 {
        let circular = matches!(v, VNode::D(d) if self.patterned_d(d).is_some_and(|x| x.circular));
        if t == 9 {
            return self.symmetry_alignment_of(ad, f);
        }
        let pgm = f & flags::VALUE_ARGUMENT != 0;
        if circular {
            let a = if pgm {
                self.pgm_frustum_manager(0x55_d590).pgm_dimension_alignment(87, ad)
            } else {
                self.app.circular_pattern_alignment(ad).0
            };
            return if (1..=3).contains(&a) { a } else { 0 };
        }
        let a = if pgm {
            self.pgm_frustum_manager(0x55_d590).pgm_dimension_alignment(85, ad)
        } else {
            self.app.dimension_alignment(ad).0
        };
        match t {
            5 if matches!(a, 2 | 3) => 0,
            5 => a,
            _ if matches!(a, 4 | 5) => 0,
            _ => a,
        }
    }

    /// `DCM2_dimension_data::update_cache(full)` (dd slot 12, 0x385740): the refresh of the dimension data of a d node
    /// or an r node, with its callbacks (notes section 111.9).
    ///
    /// The full refresh asks, in this order and only with their flag bits: `directed_distance`, `dd_alignment`,
    /// `dimension_alignment`, `tangent_alignment`, `dimension_rigid`, `dimension_half_space`, `normal_alignment`, and
    /// `dimension_value`. The refresh that is not full asks only `dimension_value`. The half spaces need two ends,
    /// thus an r node never asks for them. A SYMMETRIC (the type 9) asks `symmetry_alignment` in place of
    /// `dimension_alignment` (refer to [`Self::symmetry_alignment_of`]).
    pub(crate) fn update_data_cache(&mut self, v: VNode, full: bool) {
        let (ad, t) = match v {
            VNode::D(d) => (self.d_nodes[d].app, self.d_nodes[d].kind.0),
            VNode::R(r) => (self.r_nodes[r].app, self.r_nodes[r].kind.0),
        };
        // Slot 19 (`update_cached_help_points`, 0x385782) if option 10140 is on.
        self.update_cached_help_points(v);
        if full {
            self.read_directed_distance(v, ad);
            let f = self.data(v).flags;
            if f & flags::READ_PP_ALIGNMENT != 0 && ad.is_null() {
                // No application pointer (+24): slot 24 of the internal dimension (+136), the base `pp_alignment`
                // (0x388dc0, measured for the `DCM2_patterned_dimension` of `make_pattern_constraint`), gives 0.
                assert!(
                    self.data(v).internal_source.is_some(),
                    "the pp alignment of dimension data with no application pointer and no internal dimension \
                     (0x385740) comes with task B.4"
                );
                self.data_mut(v).alignments[0] = 0;
            } else if f & flags::READ_PP_ALIGNMENT != 0 {
                let filtered = self.frustum_pp_alignment(v, ad, t, f);
                self.data_mut(v).alignments[0] = filtered;
            }
            let pgm = f & flags::VALUE_ARGUMENT != 0;
            if f & flags::READ_ED_ALIGNMENT != 0 && !ad.is_null() {
                if pgm {
                    crate::pgm::not_ported(
                        "the equal derivative alignment of a dimension of the PGM frustum (flag 0x20)",
                        0x38_5740,
                    );
                }
                // Slot 90 of the frustum (`equal_derivative_alignment`) with no filter of the answer.
                self.data_mut(v).alignments[1] = self.app.equal_derivative_alignment(ad).0;
            } else if f & flags::READ_ED_ALIGNMENT != 0 && self.data(v).internal_source.is_some() {
                // No application pointer and an internal dimension (+136): the alignment is 2 (0x385740).
                self.data_mut(v).alignments[1] = 2;
            }
            if f & flags::READ_TAN_ALIGNMENT != 0 && !ad.is_null() {
                // `DCM2_frustum_wrapper::tangent_alignment` (0x55d400): slot 83 of the profile manager for the flag.
                self.data_mut(v).alignments[2] = if pgm {
                    self.pgm_frustum_manager(0x55_d400).pgm_tangent_alignment(ad)
                } else {
                    self.app.tangent_alignment(ad).0
                };
            } else if f & flags::READ_TAN_ALIGNMENT != 0 && self.data(v).internal_source.is_some() {
                // No application pointer: slot 25 of the internal dimension (+136), the base `tan_alignment`
                // (0x388dd0), gives 3. With no internal dimension, the alignment does not change.
                self.data_mut(v).alignments[2] = 3;
            }
            // The original reads the rigidity only with an application pointer (0x385740, decompiled line 98).
            if f & flags::READ_RIGIDITY != 0 && !ad.is_null() {
                // `DCM2_frustum_wrapper::dimension_rigid` (0x55e8a0): slot 70 of the profile manager for the flag, with
                // a buffer that holds 0.
                self.data_mut(v).rigidity = if pgm {
                    self.pgm_frustum_manager(0x55_e8a0).pgm_dimension_rigid(ad).unwrap_or(0)
                } else {
                    self.app.dimension_rigid(ad).0
                };
            }
            if let VNode::D(d) = v {
                self.read_half_spaces(d, ad);
                if f & flags::READ_NORM_ALIGNMENT != 0 && ad.is_null() {
                    // `update_cached_norm_alignment` (0x385e90) with no application pointer: slot 26 of the internal
                    // dimension (+136), `DCM2_dimension::norm_alignment` (0x388de0, which no class of the library
                    // replaces), gives 3. With no internal dimension, the alignment does not change.
                    if self.d_nodes[d].data.internal_source.is_some() {
                        self.d_nodes[d].data.alignments[3] = 3;
                    }
                } else if f & flags::READ_NORM_ALIGNMENT != 0 {
                    // `DCM2_frustum_wrapper::normal_alignment` (0x55d440) with the application pointers of the
                    // geometries of the two ends. It does not filter the answer.
                    assert!(
                        f & flags::VALUE_ARGUMENT == 0,
                        "the normal alignment from the PGM frustum (0x55d440) comes with task B.4"
                    );
                    let [h1, h2] = self.d_nodes[d].bonds;
                    let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
                    let (a1, a2) = (self.geometry(g1).app, self.geometry(g2).app);
                    self.d_nodes[d].data.alignments[3] = self.app.normal_alignment(ad, a1, a2).0;
                }
            }
        }
        let option_10430 = self.globals.options.flag(10430);
        // `DCM2_frustum_wrapper::dimension_value` (0x55e390): slot 69 of the profile manager for the flag 0x20. The
        // status of the slot goes to an output that this caller does not give.
        let manager = (self.data(v).flags & flags::VALUE_ARGUMENT != 0).then(|| self.pgm_frustum_manager(0x55_e390));
        let data = match v {
            VNode::D(d) => &mut self.d_nodes[d].data,
            VNode::R(r) => &mut self.r_nodes[r].data,
        };
        let app = &self.app;
        data.update_cached_value(full, option_10430, |pgm| match (&manager, pgm) {
            (Some(manager), true) => manager.pgm_dimension_value(ad).1,
            _ => app.dimension_value(ad),
        });
    }

    /// `update_cached_dir_dist_data` (0x385520) and `update_cached_dd_alignment` (0x3856b0).
    ///
    /// With no application pointer, the record goes: slot 9 of an internal dimension (`directed_distance`, 0x37f5a0)
    /// gives 0, and with no internal dimension the original deletes the record at once. Thus the dd alignment is 0.
    fn read_directed_distance(&mut self, v: VNode, ad: AppPtr) {
        if ad.is_null() {
            // No application pointer: slot 9 (`directed_distance`) of the internal source (+136) with the bit
            // `CURVE_DISTANCE`. A `DCM2_dimension` gives 0, and a `DCM2_directed_dimension` of the vector form gives the
            // type 1 and its vector (0x37fb60). Its slot 10 (`dd_alignment`, 0x388e20) gives 0, thus the state is 0.
            let data = self.data_mut(v);
            data.directed = match data.internal_direction {
                Some(direction) if data.flags & flags::CURVE_DISTANCE != 0 => Some(DirectedRecord {
                    kind: 1,
                    direction,
                    line: None,
                }),
                _ => None,
            };
            data.dd_alignment_state = 0;
            return;
        }
        if self.data(v).flags & flags::CURVE_DISTANCE == 0 {
            self.data_mut(v).directed = None;
        } else {
            let answer = self.app.directed_distance(ad);
            let data = self.data_mut(v);
            // Unsigned compares: 0 deletes, 1 to 3 keep a record, and other values keep the old record.
            match u32::try_from(answer.kind.0) {
                Ok(0) => data.directed = None,
                Ok(1) => {
                    let direction = d3u::geom::Vec2::new(answer.direction[0], answer.direction[1]);
                    data.directed = Some(DirectedRecord {
                        kind: 1,
                        direction,
                        line: None,
                    });
                }
                Ok(r @ (2 | 3)) => {
                    data.directed = Some(DirectedRecord {
                        kind: r as i32,
                        direction: d3u::geom::Vec2::ZERO,
                        line: Some(answer.line),
                    });
                }
                _ => {}
            }
        }
        let record = self.data(v).directed;
        let state = match record {
            Some(r) if (r.kind & !2) != 0 => {
                let a = self.app.dd_alignment(ad).0;
                match u32::try_from(a) {
                    Ok(2) => 1,
                    Ok(3) => 2,
                    Ok(0 | 1 | 4 | 5) => 0,
                    _ => 2,
                }
            }
            Some(_) => self.data(v).dd_alignment_state,
            None => 0,
        };
        self.data_mut(v).dd_alignment_state = state;
    }

    /// `update_cached_half_spaces` (0x3850e0) for the types 0, 13, 38, and 43: both half spaces become 0, then one
    /// call of the wrapper `dimension_half_space` (0x560f50) asks for the permitted ones. The wrapper calls the
    /// frustum slot 117 (`equal_distance_half_space`) for the type 13, and slot 116 (`dimension_half_space`) for the
    /// other types. Measured in `cb_equal_distance_half_space`: the first pair (point, line) of an EQUAL_DISTANCE
    /// gives `equal_distance_half_space(ad, ag1, ag2, null, h2)`.
    ///
    /// # Panics
    ///
    /// For the type 13 with an answer that is not 0 (refer to [`equal_distance_half_spaces`]).
    pub(super) fn read_half_spaces(&mut self, d: Id<DNode>, ad: AppPtr) {
        self.d_nodes[d].data.half_spaces = [0, 0];
        let t = self.d_nodes[d].kind.0;
        // With no application pointer, `DCM2_frustum_wrapper::dimension_half_space` (0x560f50) asks nothing.
        if !matches!(t, 0 | 13 | 38 | 43) || ad.is_null() {
            return;
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let help = self.d_nodes[d].data.help_points;
        let want = self.half_space_rule(t, g1, g2, help);
        if !want.0 && !want.1 {
            return;
        }
        if self.d_nodes[d].data.flags & flags::VALUE_ARGUMENT != 0 {
            // The flag 0x20: slot 88 (the type 13) or 89 of the profile manager with the PGM frustum pointers (+48) of
            // the two geometries. The buffers hold `DCM_HALF_SPACE_NOT_SPECIFIED`.
            let (p1, p2) = (self.geometry(g1).pgm.pointer, self.geometry(g2).pgm.pointer);
            let slot = if t == 13 { 88 } else { 89 };
            let (r1, r2) = self
                .pgm_frustum_manager(0x56_0f50)
                .pgm_dimension_half_space(slot, ad, p1, p2);
            if t == 13 && (r1.unwrap_or(0) != 0 || r2.unwrap_or(0) != 0) {
                crate::pgm::not_ported(
                    "a half space of an EQUAL_DISTANCE of the PGM frustum (DCM2_process_equal_distance_half_spaces)",
                    0x46_5020,
                );
            }
            let data = &mut self.d_nodes[d].data;
            if want.0 {
                data.half_spaces[0] = r1.unwrap_or(0);
            }
            if want.1 {
                data.half_spaces[1] = r2.unwrap_or(0);
            }
            return;
        }
        let (a1, a2) = (self.geometry(g1).app, self.geometry(g2).app);
        let (r1, r2) = if t == 13 {
            equal_distance_half_spaces(self.app.equal_distance_half_space(ad, a1, a2, want))
        } else {
            self.app.dimension_half_space(ad, a1, a2, want)
        };
        let data = &mut self.d_nodes[d].data;
        if want.0 {
            data.half_spaces[0] = r1.0;
        }
        if want.1 {
            data.half_spaces[1] = r2.0;
        }
    }

    /// The two half-space rules of `update_cached_half_spaces` (0x3850e0) for the geometries G1 and G2 of a
    /// dimension data of the type `kind`: `g_can_have_half_space(G1, G2)` (0x384d10) and the rule of G2. `help` gives
    /// the help point of each end. No callback.
    ///
    /// Two geometries with the same base curve (slot 114, the two ends of one offset tree) get a half space for the
    /// types 0, 38, and 43, and the answer of option 10600 for the type 13, before the type rule.
    pub(super) fn half_space_rule(&self, kind: i32, g1: Id<GNode>, g2: Id<GNode>, help: [bool; 2]) -> (bool, bool) {
        let options = &self.globals.options;
        if self.offset_root(g1) == self.offset_root(g2) {
            let same = if kind == 13 { options.flag(10_600) } else { true };
            return (same, same);
        }
        let (k1, k2) = (self.geometry(g1).kind, self.geometry(g2).kind);
        let circle = options.flag(1_038_100) || options.flag(1_000_560);
        (
            can_have_half_space(k1, k2, circle || help[0]),
            can_have_half_space(k2, k1, circle || help[1]),
        )
    }

    /// `DCM2_v_node::set_rigidity()` (slot 38, 0xb85df0) of a d node or an r node: the rigidity bit is the answer
    /// `DCM_DIMENSION_RIGID` for a type of S. The v node +128 (`DCM2_ap_node`) is null in the slice.
    pub(crate) fn set_rigidity(&mut self, v: VNode) {
        let (t, rigidity) = match v {
            VNode::D(d) => (self.d_nodes[d].kind.0, self.d_nodes[d].data.rigidity),
            VNode::R(r) => (self.r_nodes[r].kind.0, self.r_nodes[r].data.rigidity),
        };
        let in_s = match u32::try_from(t) {
            Ok(t @ 0..=24) => RIGID_TYPES_LOW & (1 << t) != 0,
            Ok(t @ 25..=88) => RIGID_TYPES_HIGH & (1 << (t - 25)) != 0,
            _ => false,
        };
        let rigid = in_s && rigidity == 1;
        match v {
            VNode::D(d) => self.d_nodes[d].rigid = rigid,
            VNode::R(r) => self.r_nodes[r].rigid = rigid,
        }
    }

    /// `set_alignment(null)` (slot 258, 0x3ff6b0): the alignment logicals of the dimension data and the alignment
    /// counters of the partition.
    ///
    /// - The types 4, 5, and 9 (`directly_pp_aligned`, 0x417400) use `set_logicals_from_cached_pp_alignment`.
    /// - The type 7 between two geometries that are not two lines, each with a type bit of 0xF047E
    ///   (`ok_for_fixed_al_tan`, 0x603920), and with an application pointer, uses the cached tangent alignment.
    /// - Other types change nothing.
    ///
    /// An equal derivative d node uses slot 258 of its class: refer to [`Self::equal_derivative_set_alignment`].
    ///
    /// # Panics
    ///
    /// As [`Self::set_logicals_from_cached_pp_alignment`]. The circular patterns (dd slot 5) need a patterned
    /// dimension data, which the slice does not have.
    ///
    /// The full refresh of a d node calls it. `DCM2_d_node::initialise(bool, bool, bool)` (0x414740) also calls it
    /// (slot 258 at 0x41480b), after `activate(true)`, and counts again after the `zero()` of the global data.
    pub(crate) fn set_alignment(&mut self, d: Id<DNode>) {
        if self.d_nodes[d]
            .t_d
            .is_some_and(|c| c.kind == super::t_nodes::TDKind::EqualDerivative)
        {
            // Slot 258 of `DCM2_t_equal_derivative_d_node` (0xaf59a0).
            self.t_equal_derivative_set_alignment(d);
            return;
        }
        if self.equal_derivative_class(d).is_some() {
            // Slot 258 of `DCM2_equal_derivative_d_node` (0x45f240).
            self.equal_derivative_set_alignment(d);
            return;
        }
        let t = self.d_nodes[d].kind.0;
        // `directly_pp_aligned` (0x417400) is true for the types 4, 5, and 9.
        if matches!(t, 4 | 5 | 9) || self.patterned_d(d).is_some_and(|data| data.circular) {
            // `directly_pp_aligned` (0x417400) of the type 16 gives slot 5 of the dimension data. The port takes it as
            // `DCM2_patterned_dimension_data::is_circular_pattern` (0x388f20): an interpretation, the vtable is not read.
            self.set_logicals_from_cached_pp_alignment(d);
            return;
        }
        if t != 7 {
            return;
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let (k1, k2) = (self.geometry(g1).kind, self.geometry(g2).kind);
        if k1 == GeometryKind::LINE && k2 == GeometryKind::LINE {
            return;
        }
        let ok_for_fixed_al_tan = |g: Id<GNode>| self.geometry(g).type_bit & FIXED_TANGENT_TYPES != 0;
        if !ok_for_fixed_al_tan(g1) || !ok_for_fixed_al_tan(g2) {
            return;
        }
        let data = &mut self.d_nodes[d].data;
        if !data.has_app {
            return;
        }
        let a = data.tan_alignment();
        if data.set_tan_alignment_logicals(a) {
            let p = self.partition_of_d(d);
            self.partitions[p].global_data.alignments.tangent += 1;
        }
    }

    /// `DCM2_d_node::set_logicals_from_cached_pp_alignment()` (0x85bc20).
    ///
    /// The cached pp alignment writes the logicals. Then the pp counter (global data +172) increases if the
    /// constraint solvability state is 2 or 4, the alignment is not 0, and bit 2 of d node +296 is clear. For a
    /// SYMMETRIC (the type 9), the symmetry counter (+180) also increases.
    ///
    /// # Panics
    ///
    /// For a circular pattern (the type 16) that counts: the counter +184 comes with task B.4.
    pub(crate) fn set_logicals_from_cached_pp_alignment(&mut self, d: Id<DNode>) {
        let a = self.d_nodes[d].data.pp_alignment();
        self.d_nodes[d].data.set_pp_alignment_logicals(a);
        // The original calls slot 276 before the other tests. The state has no side effect.
        let state = self.constraint_solvability_state(d, 0);
        // `cmp eax, 1` with `jbe`, then `cmp eax, 3` with `jz` (0x85bc59 to 0x85bc61).
        if (state as u32) > 1 && state != 3 && a != 0 && self.d_nodes[d].flags & 4 == 0 {
            let p = self.partition_of_d(d);
            self.partitions[p].global_data.alignments.pp += 1;
            if self.d_nodes[d].kind.0 == 9 {
                self.partitions[p].global_data.alignments.symmetry += 1;
            }
            assert!(
                self.d_nodes[d].kind.0 != 16,
                "the counter +184 of a circular pattern with an alignment (0x85bc20) comes with task B.4"
            );
        }
    }

    /// `DCM2_d_node::constraint_solvability_state(0, graph, false)` (slot 276, 0x3ffe90) for a plain d node between
    /// two application geometries. `graph` is 0 for a d node of `dimension_list` and 1 for a d node of
    /// `system_dimension_list` (`DCM2_d_node::system(false)`, slot 129). O(1).
    ///
    /// The result is 4 if an end is free or has bit 27 of +488. Else it is 2 if an end is frozen. Else it is 3 if a
    /// lock fixes an end (only with the graph 0), and 1 if no lock fixes an end.
    ///
    /// A d node with an equal parameter handler (+288, slot 8 of the handler) gives 4. Else the function makes the
    /// computer (0x540420): refer to [`Self::computer_solvability_state`]. The computer adds no t node. For geometries
    /// in no set, `constraint_solvability_state` (0x540b90) gives `global_state` (0x540a90). That function tests bit 3
    /// of g node byte +491, which is bit 27 of the flag word +488, on each node first. `global_state(g)` (0x540d00)
    /// then reads `global_fixed_state` (0x5e6490): 2 with bit 3 of +492, else +140.
    ///
    /// A star d node uses slot 276 of its class (0x9cb1e0): refer to [`Self::star_solvability_state`]. A
    /// `DCM2_var_para_d_node` uses 0xb7fd70, which gives 4. An EQUAL_PARAMETER d node uses 0x468d10: refer to
    /// [`Self::equal_parameter_solvability_state`].
    #[must_use]
    pub fn constraint_solvability_state(&self, d: Id<DNode>, graph: i32) -> i32 {
        // Slot 276 of a `DCM2_var_para_d_node` (0xb7fd70) gives 4.
        if self.var_para_pnode(d).is_some() {
            return 4;
        }
        if self.star_of_d(d).is_some() {
            return self.star_solvability_state(d, graph);
        }
        if self.d_nodes[d]
            .t_d
            .is_some_and(|c| c.kind == super::t_nodes::TDKind::EqualDerivative)
        {
            // The computer of slot 276 of `DCM2_t_equal_derivative_d_node` (0xaf4510) also holds the curves of the
            // two t nodes (slot 377 of `tact` and `toth`).
            super::t_nodes::t_node_stop(
                "DCM2_t_equal_derivative_d_node::constraint_solvability_state (the curves of the t nodes in the \
                 computer)",
                0xaf_4510,
            );
        }
        if let Some(equal) = self.p_nodes.equal_parameters.get(&d) {
            return self.equal_parameter_solvability_state(d, equal.p_nodes, equal.geometries[1], graph);
        }
        // Slot 8 of the handler +288 (`equal_parameter_handler`) is not null only for a
        // `DCM2_equal_parameter_handler` (0x471430): the base function then gives 4.
        if matches!(
            self.d_nodes[d].equal,
            Some(super::equal_distance::EqualLink::Parameter { .. })
        ) {
            return 4;
        }
        self.computer_solvability_state(d, None, &[], graph, true)
    }

    /// `DCM2_d_node::constraint_solvability_state(1, graph, false)` (slot 276 with the bond members 1) of the d node
    /// `d`: the computer (0x540420) holds only the two ends, thus the axis of a SYMMETRIC d node does not count. O(1).
    ///
    /// A `DCM2_var_para_d_node` (0xb7fd70) and a d node with an equal parameter handler (+288, slot 8 of the handler)
    /// give 4. A t d node (`DCM2_t_d_node` and `DCM2_t_curve_length_d_node`) has the base slot (0x3ffe90, read in
    /// the vtables 0xe23848 and 0xe22dc0): its two ends are t nodes, which slot 279 of the computer reads.
    ///
    /// # Panics
    ///
    /// For a star d node (0x9cb1e0), an EQUAL_PARAMETER d node (0x468d10), a `DCM2_curve_length_d_node` (0x2f4ec0),
    /// and a `DCM2_t_equal_derivative_d_node` (0xaf4510): their slot 276 with the bond members 1 is not measured
    /// (task C.1ml).
    #[must_use]
    pub fn ends_solvability_state(&self, d: Id<DNode>, graph: i32) -> i32 {
        if self.var_para_pnode(d).is_some() {
            return 4;
        }
        let node = &self.d_nodes[d];
        let curve_length = node.kind == ConstraintKind::CURVE_LENGTH && node.t_d.is_none();
        let equal_derivative = node
            .t_d
            .is_some_and(|c| c.kind == super::t_nodes::TDKind::EqualDerivative);
        assert!(
            self.star_of_d(d).is_none()
                && !self.p_nodes.equal_parameters.contains_key(&d)
                && !curve_length
                && !equal_derivative,
            "slot 276 with the bond members 1 of a star, an EQUAL_PARAMETER, a curve length, or a t equal derivative \
             d node (0x9cb1e0, 0x468d10, 0x2f4ec0, 0xaf4510) comes with task C.1ml"
        );
        if matches!(node.equal, Some(super::equal_distance::EqualLink::Parameter { .. })) {
            return 4;
        }
        self.computer_solvability_state(d, None, &[], graph, false)
    }

    /// `DCM2_equal_parameter_d_node::constraint_solvability_state(0, graph, false)` (slot 276, 0x468d10) of the
    /// EQUAL_PARAMETER d node `d` with the p nodes `p_nodes` (+328, +336) and the geometry `g4` (+320). O(1).
    ///
    /// 1. If the two p nodes are fixed (+248 is 0), the result is 1.
    /// 2. `temp_fix_interp_point` (0x4667e0) of each p node: if the parametric of the p node is a fixed spline
    ///    (+140 is 0) with the dependence `INTERP` (slot 52 of the node data, `an_interp_dependent_spline`), and its
    ///    bonding node (the other end of the bond of the p node) is an interpolation point (slot 60,
    ///    `is_an_interpolation_point`), the bonding node is fixed (`set_fixed_state(0, 4)`) until the end.
    /// 3. If the d node of the bond of a p node has the type 25, the result is 4.
    /// 4. Else the result is the state of the computer (0x540420) of `d` with `g4` added.
    ///
    /// # Panics
    ///
    /// With t nodes (`use_t_nodes`): the computer of the t nodes of the two bonds is not in the slice.
    #[must_use]
    pub fn equal_parameter_solvability_state(
        &self,
        d: Id<DNode>,
        p_nodes: [Id<PNode>; 2],
        g4: Id<GNode>,
        graph: i32,
    ) -> i32 {
        assert!(
            !self.use_t_nodes(self.partition_of_d(d)),
            "DCM2_equal_parameter_d_node::constraint_solvability_state (0x468d10) with t nodes comes with task K.5"
        );
        if p_nodes
            .iter()
            .all(|&p| self.p_nodes.nodes[p].fixed == FixedState::FIXED)
        {
            return 1;
        }
        let fixed: Vec<Id<GNode>> = p_nodes
            .iter()
            .filter_map(|&p| self.temp_fixed_interp_point(p))
            .collect();
        let type_25 = p_nodes
            .iter()
            .any(|&p| self.d_nodes[self.bonds[self.p_nodes.nodes[p].bond].d_node].kind.0 == 25);
        if type_25 {
            return 4;
        }
        self.computer_solvability_state(d, Some(g4), &fixed, graph, true)
    }

    /// The bonding node that `temp_fix_interp_point(p)` (0x4667e0) fixes for a moment, or `None`: the bonding node
    /// (`DCM2_p_node::bonding_node`, 0x853050, the g node of the pair of the bond of `p`) of a p node whose
    /// parametric is a fixed spline with the dependence `INTERP`, if the bonding node is an interpolation point of the
    /// spline. O(c) in the interpolation conditions.
    fn temp_fixed_interp_point(&self, p: Id<PNode>) -> Option<Id<GNode>> {
        let curve = self.parametric(p);
        let h = self.p_nodes.nodes[p].bond;
        let bonding = self.bonds[self.bonds[h].pair.expect("a bond of a d node has a pair")].g_node;
        let interp = self.geometry(curve).kind == GeometryKind::SPLINE
            && self.g_nodes[curve].fixed == FixedState::FIXED
            && self.spline(curve).dependence == 1
            && self.is_an_interpolation_point(curve, bonding);
        interp.then_some(bonding)
    }

    /// `DCM2_constraint_solvability_computer::constraint_solvability_state` (0x540b90) of the computer (0x540420) of
    /// the d node `d`, with the node `added` (`DCM2_constraint_solvability_computer::add`) if it is not `None`. The
    /// nodes of `fixed` count as fixed (+140 is 0): `temp_fix_interp_point` fixes them for the call. O(n) in the
    /// nodes of the computer.
    ///
    /// The computer holds the two ends. With `all_members` (the bond members 0 or 2, `(a1 & ~2) == 0`), it also holds
    /// the node of slot 172 (the base `third_node`, 0x61f1f0, reads the hx node +304, and the MIDPOINT override,
    /// 0x6f05f0, reads +320: the two give `extra[0]`), the node of slot 173 (`fourth_node`: the base, 0x61f240, gives
    /// null, and the equal dimension d node, 0x61f250, reads the hx node +360: `extra[1]`), the variable g node of a
    /// dimension variable (the cf node +128, `DCM2_v_node::variable_g`), and the equal size of slot 77. Each caller
    /// with `all_members` has the bond members 0, thus the computer then also holds its t nodes
    /// (`add_t_nodes`, 0x540190). The result does not depend on the sequence of the nodes. Measured with `gdb`
    /// in the generated CAD model of seed 544 (step 40): the DISTANCE 7 between two fixed points keeps the status 1.
    #[must_use]
    pub fn computer_solvability_state(
        &self,
        d: Id<DNode>,
        added: Option<Id<GNode>>,
        fixed: &[Id<GNode>],
        graph: i32,
        all_members: bool,
    ) -> i32 {
        let [h1, h2] = self.d_nodes[d].bonds;
        let ends = [self.bonds[h2].g_node, self.bonds[h1].g_node];
        let [third, fourth] = if all_members {
            self.d_nodes[d].extra
        } else {
            [None, None]
        };
        let members: Vec<Id<GNode>> = if all_members {
            let variable = self.dimension_variables.get(&d).copied();
            [third, fourth, variable, self.solvability_equal_size(d)]
                .into_iter()
                .flatten()
                .chain(self.solvability_t_nodes(d))
                .collect()
        } else {
            Vec::new()
        };
        let in_set: Vec<Id<GNode>> = members.iter().copied().chain(added).collect();
        if let Some(state) = self.solvability_state_in_set(d, ends, &in_set, fixed, graph) {
            return state;
        }
        let global = |g: Id<GNode>| {
            if fixed.contains(&g) {
                self.solvability_fixed_global_state(g, graph)
            } else {
                self.solvability_global_state(g, graph)
            }
        };
        let mut states: Vec<i32> = ends.into_iter().chain(added).map(global).collect();
        if !states.contains(&3) {
            states.extend(members.into_iter().map(global));
        }
        Self::solvability_of_states(&states)
    }

    /// The t nodes that `DCM2_constraint_solvability_computer::add_t_nodes(d)` (0x540190) adds to the computer of the
    /// bond members 0: the t node (+80) of the first bond (+120), then the t node of its pair (+64). An equal
    /// derivative d node (slot 242, `equal_derivative_d_node`, is not null) adds each t node. Each other d node adds
    /// a t node only with a bond (+528) and a t star (+536). O(1).
    fn solvability_t_nodes(&self, d: Id<DNode>) -> Vec<Id<GNode>> {
        let first = self.d_nodes[d].bonds[0];
        let pair = self.bonds[first].pair.expect("a bond of a d node has a pair");
        let equal_derivative = self.equal_derivative_class(d).is_some();
        [first, pair]
            .into_iter()
            .filter_map(|h| self.bonds[h].t_node)
            .filter(|&t| {
                equal_derivative
                    || self.g_nodes[t]
                        .t_node
                        .as_deref()
                        .is_some_and(|data| data.bond.is_some() && data.star.is_some())
            })
            .collect()
    }

    /// Slot 279 of the g node `g` (`t_node`): the node itself for a t node (`DCM2_t_node::t_node`, 0xb04990), else
    /// null (`DCM2_g_node::t_node`, 0x2775c0). The cf node of a dimension variable (0xaebce0) gives slot 279 of the g
    /// node of its variable, which is not a t node. O(1).
    fn slot_279_t_node(&self, g: Id<GNode>) -> Option<Id<GNode>> {
        self.g_nodes[g].t_node.is_some().then_some(g)
    }

    /// The node of slot 77 (`DCM2_d_node::equal_size`) that the computer (0x540420) holds: the equal size of an
    /// EQUAL_DISTANCE d node or of an internal equal dimension ([`Self::equal_size_of_d`]), or the equal parameter
    /// (+344) of an EQUAL_PARAMETER d node. O(1).
    fn solvability_equal_size(&self, d: Id<DNode>) -> Option<Id<GNode>> {
        self.equal_size_of_d(d)
            .or_else(|| self.p_nodes.equal_parameters.get(&d).and_then(|e| e.size))
    }

    /// The set part of `DCM2_constraint_solvability_computer::constraint_solvability_state` (0x540b90) for the d node
    /// `d` with the two ends `ends` and the other nodes `others` of the computer: the state if each node of the
    /// computer is in one set, else `None` (the original then gives `global_state`). The nodes of `fixed` are not
    /// frozen. O(n) in the nodes.
    ///
    /// Each node whose slot 279 (`t_node`, [`Self::slot_279_t_node`]) is null or a t node that is not fixed (+140 is
    /// not 0) must have a set: with the graph 0 its original set (`DCM2_g_node::original_set`,
    /// [`GNode::original_set`]), else `my_set`. The sets must be one set S, and no such node gives `None`. Then the
    /// state is 4 if slot 370 of S (`solvable_in_set(d)`, [`Self::solvable_in_set`]) gives `true`, or if `d` has the
    /// type 49 and slot 254 (`an_interp_d_node`) gives `false`. Else the state is 2 if a node with a null slot 279 is
    /// frozen (+140 is 1), else 0.
    fn solvability_state_in_set(
        &self,
        d: Id<DNode>,
        ends: [Id<GNode>; 2],
        others: &[Id<GNode>],
        fixed: &[Id<GNode>],
        graph: i32,
    ) -> Option<i32> {
        let nodes: Vec<Id<GNode>> = others.iter().copied().chain(ends).collect();
        let set_of = |g: Id<GNode>| {
            if graph == 0 {
                self.g_nodes[g].original_set
            } else {
                self.my_set(g)
            }
        };
        let tested = |g: &Id<GNode>| {
            self.slot_279_t_node(*g)
                .is_none_or(|t| self.g_nodes[t].fixed != FixedState::FIXED)
        };
        let mut set = None;
        for &g in nodes.iter().filter(|g| tested(g)) {
            let s = set_of(g)?;
            if set.is_some_and(|x| x != s) {
                return None;
            }
            set = Some(s);
        }
        let set = set?;
        // The port has no `DCM2_interp_d_node` (0x53f5b0), thus slot 254 is the base function (0x2878c0): `false`.
        if self.solvable_in_set(set, d) || self.d_nodes[d].kind.0 == 49 {
            return Some(4);
        }
        let frozen = nodes.iter().any(|&g| {
            self.slot_279_t_node(g).is_none() && !fixed.contains(&g) && self.g_nodes[g].fixed == FixedState::FROZEN
        });
        Some(if frozen { 2 } else { 0 })
    }

    /// `global_state(g)` (0x540d00) of a node whose fixed state (+140) is 0 for the call (`temp_fix_interp_point`):
    /// [`Self::solvability_global_state`] with the fixed state 0. With the graph 2, `effective_fixed_state` of a fixed
    /// node is 0. O(1).
    fn solvability_fixed_global_state(&self, g: Id<GNode>, graph: i32) -> i32 {
        /// Bit 27 of the g node flag word +488 (bit 3 of byte +491).
        const UNSOLVABLE: u32 = 0x800_0000;
        let node = &self.g_nodes[g];
        if node.flags & UNSOLVABLE != 0 || (graph != 2 && node.flags_492 & 8 != 0) {
            return 3;
        }
        if graph == 0 {
            i32::from(self.fixing_by_lock(g))
        } else {
            0
        }
    }

    /// Slot 370 of the set g node `set` (`solvable_in_set(d)`) for the d node `d`. O(1).
    ///
    /// - A rigid set (`DCM2_set_g_node`, 0x95bf90): `false`.
    /// - A scalable set (`DCM2_scalable_set_g_node`, 0x731930): `true` for the types 0, 25, and 43 (the mask
    ///   0xFFFFF7FFFDFFFFFE has these three bits clear). The types 49 and 50 give slot 254 (`an_interp_d_node`), which
    ///   is `false` in the port. The other types give `false`.
    /// - A uni-scalable or bi-scalable set (`DCM2_ani_scalable_set_g_node`, 0x274b90): `true` for the types 0, 13,
    ///   and 43 (the mask 0x80000002001). Else `DCM2_d_node::a_scalable_angle` ([`Self::a_scalable_angle`]).
    #[must_use]
    pub fn solvable_in_set(&self, set: Id<GNode>, d: Id<DNode>) -> bool {
        use super::set_node::SetKind;
        // The two functions compare the type as an unsigned value (`cmp ecx, 0x32` and `cmp ecx, 0x2B` with `ja`).
        let t = self.d_nodes[d].kind.0 as u32;
        match self.app_set_data(set).kind {
            SetKind::Rigid => false,
            SetKind::Scalable => t <= 0x2B && (0xFFFF_F7FF_FDFF_FFFE_u64 >> t) & 1 == 0,
            SetKind::UniScalable | SetKind::BiScalable => {
                (t <= 0x2B && (0x800_0000_2001_u64 >> t) & 1 != 0) || self.a_scalable_angle(d)
            }
        }
    }

    /// `DCM2_d_node::a_scalable_angle()` (0x40b1f0): `true` if `d` has the type 1 or 5 (`ANGLE` or `PERPENDICULAR`),
    /// the graph node of its first bond (+120) is an anisotropically scalable set (slot 117), and the graph node of
    /// the pair bond (+64) is the same node. The graph node of a bond is the set of its g node, or the g node
    /// (`DCM2_g_node::graph_node`, 0x5e52e0). O(1).
    #[must_use]
    pub fn a_scalable_angle(&self, d: Id<DNode>) -> bool {
        if self.d_nodes[d].kind.0 & !4 != 1 {
            return false;
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        let graph_node = |h: Id<super::nodes::Bond>| {
            let g = self.bonds[h].g_node;
            self.my_set(g).unwrap_or(g)
        };
        let first = graph_node(h1);
        let anisotropic = self.g_nodes[first]
            .app_set
            .as_deref()
            .is_some_and(|data| data.kind.anisotropic());
        anisotropic && graph_node(h2) == first
    }

    /// `DCM2_constraint_solvability_computer::global_state(g)` (0x540d00) with no drag: 3 for bit 27 of +488 or a free
    /// node, 2 for a frozen node, and for a fixed node 1 if a lock fixes it (only with the graph 0), else 0. O(1).
    ///
    /// The fixed state is `global_fixed_state` (0x5e6490, with the fixed state of the set of a member), or
    /// `effective_fixed_state` (0x5e63a0) with the graph 2 ([`Self::effective_fixed_state`]).
    #[must_use]
    pub fn solvability_global_state(&self, g: Id<GNode>, graph: i32) -> i32 {
        /// Bit 27 of the g node flag word +488 (bit 3 of byte +491).
        const UNSOLVABLE: u32 = 0x800_0000;
        let node = &self.g_nodes[g];
        if node.flags & UNSOLVABLE != 0 {
            return 3;
        }
        // `global_fixed_state` reads the fixed state of the set of a member: a free member of a fixed set is fixed
        // (the seed 293 of the `matrix` profile, the state 3 of a DISTANCE between two members of a fixed set).
        let fixed = if graph == 2 {
            FixedState(self.effective_fixed_state(g))
        } else {
            FixedState(self.global_fixed_state(g))
        };
        match fixed {
            FixedState::FROZEN => 2,
            FixedState::FIXED if graph == 0 => i32::from(self.fixing_by_lock(g)),
            FixedState::FIXED => 0,
            _ => 3,
        }
    }

    /// The result of `DCM2_constraint_solvability_computer::constraint_solvability_state` (0x540b90) from the global
    /// states of the nodes of the computer: 4 if a node is free, else 2 if a node is frozen, else 3 if a lock fixes a
    /// node, else 1. O(n) in the nodes.
    #[must_use]
    pub fn solvability_of_states(states: &[i32]) -> i32 {
        if states.contains(&3) {
            4
        } else if states.contains(&2) {
            2
        } else if states.contains(&1) {
            3
        } else {
            1
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::enums::DType;

    fn system(shapes: &[(usize, Shape)], dimensions: &[(usize, DType, f64)]) -> System<TestApp> {
        let mut app = TestApp::default();
        app.shapes.extend(shapes.iter().copied());
        app.dimensions.extend(dimensions.iter().map(|&(a, t, v)| (a, (t, v))));
        System::new(app, 1.0e-8, 1000.0)
    }

    fn add(s: &mut System<TestApp>, a: usize) -> Id<GNode> {
        s.add_g(AppPtr::from_addr(a)).expect("a geometry")
    }

    #[test]
    fn a_point_point_distance_asks_the_measured_callbacks() {
        let mut s = system(
            &[(1, Shape::Point([0.0, 0.0])), (2, Shape::Point([3.0, 4.0]))],
            &[(9, DType::Distance, 10.0)],
        );
        let (g1, g2) = (add(&mut s, 1), add(&mut s, 2));
        s.app.take_log();
        let d = s.add_d(AppPtr::from_addr(9), g1, g2).expect("a distance");
        // Measured (notes 111.12 a): type, directed_distance, rigid, value.
        assert_eq!(
            s.app.take_log(),
            [
                "dimension_type(9)",
                "directed_distance(9)",
                "dimension_rigid(9)",
                "dimension_value(9)"
            ]
        );
        let node = &s.d_nodes[d];
        assert_eq!((node.rows, node.creation_number, node.data.value), (1, 1, 10.0));
        assert_eq!(s.g_nodes[g1].bond_counts.0, [1, 1]);
        assert_eq!(s.g_nodes[g2].app_d_nodes, [d]);
    }

    #[test]
    fn an_identity_of_two_points_or_two_circles_has_the_concentric_property() {
        let mut s = system(
            &[
                (1, Shape::Point([0.0, 0.0])),
                (2, Shape::Point([0.0, 0.0])),
                (3, Shape::Circle([0.0, 0.0], 1.0)),
                (4, Shape::Circle([0.0, 0.0], 1.0)),
                (5, Shape::Line([0.0, 0.0], [1.0, 0.0])),
                (6, Shape::Line([0.0, 0.0], [1.0, 0.0])),
            ],
            &[
                (9, DType::Coincident, 0.0),
                (10, DType::Coincident, 0.0),
                (11, DType::Coincident, 0.0),
            ],
        );
        let g: Vec<_> = (1..=6).map(|a| add(&mut s, a)).collect();
        let points = s.add_d(AppPtr::from_addr(9), g[0], g[1]).expect("a COINCIDENT");
        let circles = s.add_d(AppPtr::from_addr(10), g[2], g[3]).expect("a COINCIDENT");
        let lines = s.add_d(AppPtr::from_addr(11), g[4], g[5]).expect("a COINCIDENT");
        let bits = [points, circles, lines].map(|d| (s.d_nodes[d].flags & 1, s.d_nodes[d].properties));
        // Measured with `gdb` in `x2_comsol_circles`: the IDENTICAL of two points has the property bits 7. From reading,
        // a circle also passes `a_concentric_geometry` (0x5913b0), and it has the bit 4 too. A line does not pass it (5,
        // measured in `x2_comsol_pattern`).
        assert_eq!(bits, [(1, 7), (1, 0x17), (1, 5)]);
    }

    #[test]
    fn a_point_line_distance_asks_one_half_space() {
        let mut s = system(
            &[(1, Shape::Point([0.0, 1.0])), (2, Shape::Line([0.0, 0.0], [1.0, 0.0]))],
            &[(9, DType::Distance, 2.0)],
        );
        let (g1, g2) = (add(&mut s, 1), add(&mut s, 2));
        s.app.take_log();
        s.add_d(AppPtr::from_addr(9), g1, g2).expect("a distance");
        // Measured (notes 111.12 b): no directed_distance, and the half space between the rigidity and the value.
        assert_eq!(
            s.app.take_log(),
            [
                "dimension_type(9)",
                "dimension_rigid(9)",
                "dimension_half_space(9, 1, 2, (false, true))",
                "dimension_value(9)"
            ]
        );
    }

    /// Add two lines and a pp constraint of `kind` with the answer `alignment`. Fix the lines of `fixed` first.
    fn pp_constraint(kind: DType, alignment: i32, fixed: &[usize]) -> (System<TestApp>, Id<DNode>) {
        let mut s = system(
            &[
                (1, Shape::Line([0.0, 0.0], [1.0, 0.0])),
                (2, Shape::Line([0.0, 1.0], [1.0, 0.1])),
            ],
            &[(9, kind, 0.0)],
        );
        s.app.alignment_answer = Some(alignment);
        let g = [add(&mut s, 1), add(&mut s, 2)];
        for &a in fixed {
            s.fix(g[a - 1]);
        }
        s.app.take_log();
        let d = s.add_d(AppPtr::from_addr(9), g[0], g[1]).expect("a pp constraint");
        (s, d)
    }

    #[test]
    fn a_specified_pp_alignment_with_a_free_end_counts() {
        let (s, d) = pp_constraint(DType::Parallel, 2, &[1]);
        // Measured (notes 111.12): the type, then the alignment, and no other callback.
        assert_eq!(s.app.take_log(), ["dimension_type(9)", "dimension_alignment(9)"]);
        assert_eq!(s.d_nodes[d].data.flags & 0xD0, 0xD0);
        assert_eq!(s.partitions[s.main].global_data.alignments.pp, 1);
        // The answer 2 (ALIGN) is not permitted for a perpendicular constraint: the filter gives 0.
        let (s, d) = pp_constraint(DType::Perpendicular, 2, &[]);
        assert_eq!(s.d_nodes[d].data.pp_alignment(), 0);
        assert_eq!(s.d_nodes[d].data.flags & 0x40, 0);
        assert_eq!(s.partitions[s.main].global_data.alignments.pp, 0);
        let (s, d) = pp_constraint(DType::Perpendicular, 4, &[2]);
        assert_eq!(s.d_nodes[d].data.flags & 0xD0, 0xC0);
        assert_eq!(s.partitions[s.main].global_data.alignments.pp, 1);
    }

    #[test]
    fn a_pp_alignment_between_two_fixed_lines_does_not_count() {
        let (s, d) = pp_constraint(DType::Parallel, 3, &[1, 2]);
        assert_eq!(s.constraint_solvability_state(d, 0), 1);
        assert_eq!(s.d_nodes[d].data.flags & 0xD0, 0xC0);
        assert_eq!(s.partitions[s.main].global_data.alignments.pp, 0);
    }

    #[test]
    fn the_solvability_state_gives_the_worst_end() {
        let (mut s, d) = pp_constraint(DType::Parallel, 0, &[1]);
        assert_eq!(s.constraint_solvability_state(d, 0), 4);
        let [_, h2] = s.d_nodes[d].bonds;
        let g2 = s.bonds[h2].g_node;
        s.g_nodes[g2].fixed = FixedState::FROZEN;
        assert_eq!(s.constraint_solvability_state(d, 0), 2);
        s.g_nodes[g2].fixed = FixedState::FIXED;
        assert_eq!(s.constraint_solvability_state(d, 0), 1);
    }

    /// An EQUAL_PARAMETER d node of `DCM_add_dp` (0x468d10): the free ellipse gives 4 while a p node is free. With
    /// the two p nodes fixed, the result is 1, also with a free ellipse (the wide seed 10674, where the original gives
    /// the d node the status `D_BETWEEN_FIXED`). A fixed ellipse with the free point of the second p node (+320) gives
    /// 4 again.
    #[test]
    fn an_equal_parameter_of_two_fixed_p_nodes_is_between_fixed() {
        let mut s = system(
            &[
                (1, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 3.0, 2.0)),
                (2, Shape::Point([3.0, 0.0])),
                (3, Shape::Point([0.0, 2.0])),
            ],
            &[(10, DType::Coincident, 0.0), (11, DType::Coincident, 0.0)],
        );
        s.app.help_parameters.borrow_mut().insert((10, 1), 0.0);
        s.app.help_parameters.borrow_mut().insert((11, 1), 1.5);
        let [ellipse, p2, p3] = [1, 2, 3].map(|a| add(&mut s, a));
        let d10 = s.add_d(AppPtr::from_addr(10), p2, ellipse).expect("a coincident");
        let d11 = s.add_d(AppPtr::from_addr(11), p3, ellipse).expect("a coincident");
        let q1 = s.parameter_node(AppPtr::from_addr(20), ellipse, d10).expect("a p node");
        let q2 = s.parameter_node(AppPtr::from_addr(21), ellipse, d11).expect("a p node");
        let d = s
            .add_dp(AppPtr::from_addr(30), Some(q1), Some(q2))
            .expect("an equal parameter");
        assert_eq!(s.constraint_solvability_state(d, 0), 4);
        s.fix_p(q1);
        assert_eq!(s.constraint_solvability_state(d, 0), 4);
        s.fix_p(q2);
        assert_eq!(s.constraint_solvability_state(d, 0), 1);
        s.p_nodes.nodes[q2].fixed = FixedState::FREE;
        s.g_nodes[ellipse].fixed = FixedState::FIXED;
        s.g_nodes[p2].fixed = FixedState::FIXED;
        assert_eq!(s.constraint_solvability_state(d, 0), 4);
        s.g_nodes[p3].fixed = FixedState::FIXED;
        assert_eq!(s.constraint_solvability_state(d, 0), 1);
    }

    #[test]
    fn solvable_in_set_follows_the_mask_of_the_set_class() {
        let (mut s, d) = pp_constraint(DType::Parallel, 0, &[]);
        s.app.shapes.insert(3, Shape::Set(dcm_types::enums::GType::Set));
        s.app.shapes.insert(4, Shape::Set(dcm_types::enums::GType::ScalableSet));
        let (rigid, scalable) = (add(&mut s, 3), add(&mut s, 4));
        let mut solvable = |kind: i32| {
            s.d_nodes[d].kind = ConstraintKind(kind);
            (s.solvable_in_set(rigid, d), s.solvable_in_set(scalable, d))
        };
        for kind in [0, 25, 43] {
            assert_eq!(solvable(kind), (false, true), "the type {kind}");
        }
        for kind in [1, 4, 13, 44, 49, 50, 51, -1] {
            assert_eq!(solvable(kind), (false, false), "the type {kind}");
        }
        // The two lines are in no set: the graph node of each bond is its g node, which is not a set.
        s.d_nodes[d].kind = ConstraintKind::ANGLE;
        assert!(!s.a_scalable_angle(d));
    }

    #[test]
    fn a_fixed_tangent_alignment_counts_and_free_clears_the_specified_bit() {
        let tangent = |answer: Option<i32>| {
            let mut s = system(
                &[
                    (1, Shape::Line([0.0, 0.0], [1.0, 0.0])),
                    (2, Shape::Circle([0.0, 1.0], 1.0)),
                ],
                &[(9, DType::Tangent, 0.0)],
            );
            s.app.tangent_answer = answer;
            let (g1, g2) = (add(&mut s, 1), add(&mut s, 2));
            s.app.take_log();
            let d = s.add_d(AppPtr::from_addr(9), g1, g2).expect("a tangent");
            let log = s.app.take_log();
            (
                s.d_nodes[d].data.flags & 0xD0,
                s.partitions[s.main].global_data.alignments.tangent,
                log,
            )
        };
        let (logicals, count, log) = tangent(Some(0));
        // Measured (notes 111.12): the type, the help point of the circle, then the alignment.
        assert_eq!(
            log,
            ["dimension_type(9)", "dimension_point(9, 2)", "tangent_alignment(9)"]
        );
        assert_eq!((logicals, count), (0xD0, 1));
        assert_eq!(tangent(Some(1)).0, 0xC0);
        assert_eq!(tangent(Some(2)).1, 1);
        assert_eq!(tangent(None).0 & 0x40, 0);
        assert_eq!(tangent(None).1, 0);
    }

    #[test]
    fn set_alignment_ignores_a_tangent_between_two_lines() {
        // `DCM2_dm_allowed` refuses a tangent between two lines, thus the test changes the type of a parallel.
        let (mut s, d) = pp_constraint(DType::Parallel, 0, &[]);
        s.d_nodes[d].kind = ConstraintKind::TANGENT;
        s.d_nodes[d].data.alignments[2] = 0;
        let before = s.d_nodes[d].data.flags;
        s.set_alignment(d);
        assert_eq!(s.d_nodes[d].data.flags, before);
        assert_eq!(s.partitions[s.main].global_data.alignments.tangent, 0);
    }

    #[test]
    fn a_coincidence_of_two_points_asks_the_type_only_and_concentric_becomes_coincident() {
        let mut s = system(
            &[(1, Shape::Point([0.0, 0.0])), (2, Shape::Point([1.0, 0.0]))],
            &[(8, DType::Coincident, 0.0), (9, DType::Concentric, 0.0)],
        );
        let (g1, g2) = (add(&mut s, 1), add(&mut s, 2));
        s.app.take_log();
        let c = s.add_d(AppPtr::from_addr(8), g1, g2).expect("a coincidence");
        assert_eq!(s.app.take_log(), ["dimension_type(8)"]);
        assert_eq!(s.d_nodes[c].rows, 2);
        let k = s.add_d(AppPtr::from_addr(9), g1, g2).expect("a concentric constraint");
        assert_eq!(s.d_nodes[k].kind, ConstraintKind::COINCIDENT);
        // The new d node is at the head of the dimension list.
        let list = s.partitions[s.main].dimensions;
        assert_eq!(crate::model::list::nodes_of(&s.d_nodes, &s.d_lists, list), [k, c]);
    }
}
