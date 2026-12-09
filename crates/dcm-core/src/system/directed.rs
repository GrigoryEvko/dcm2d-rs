//! The directed distances (task B.4, part p): `process_directed_distances` (0x3ba540 and 0x3ba4b0), and the
//! construction of `DCM2_directed_distance_constructor` (0x3ba590) for a distance of a fixed direction.
//!
//! COMSOL gives a directed distance for the `XDistance` and `YDistance` dimensions of a sketch and for the
//! displacement of a Copy. The callback `directed_distance` writes the direction and gives `DCM_FIXED_DIRECTION`
//! (1). The dimension data keeps the answer in its directed record (+64).
//!
//! In each full solve, slot 89 (`DCM2_d_node::prepare_for_resolve`, 0x403520) of the DISTANCE changes it into
//! internal nodes. Let g1 and g2 be the two ends, and u the unit direction. The construction makes:
//!
//! - A fixed internal line F with the direction u⊥ = (u.y, −u.x) through a point between g1 and g2
//!   (`create_fixed_direction_line`, 0x3bb460).
//! - The two lines L1 through g1 and L2 through g2, with the direction u⊥ (`new_dir_dist_line`, 0x3bbb80).
//! - The `DCM2_directed_d_node` between L1 and L2: a DISTANCE with the value of the original
//!   ([`System::new_directed_d_node`]). The original DISTANCE gets the status `PRUNED` and then `RESOLVED`, and
//!   its two bonds become passive.
//! - The implied PARALLEL between L1 and L2, the two `DCM2_directed_support_d_node` COINCIDENT nodes (L1, g1) and
//!   (L2, g2), and the PARALLEL between F and L1.
//!
//! The new g nodes go to the head of `unknown_list` (+56), and the new d nodes to the head of
//! `system_dimension_list` (+144). The solve sees only the internal nodes.
//!
//! Measured with `gdb` in `x2_fixed_direction` (breakpoints on each function of the two classes and of the
//! constructor): `pre_process_constraints`, `process_directed_distances` of `dimension_list`, slot 89, the plain
//! constructor (type 1), `construct`, `construct_fixed_direction`, `direction_for_fixed_line`,
//! `find_fixed_line(5, false)`, `dm_directed_help_vectors`, `create_fixed_direction_line`,
//! `DCM2_new_internal_line`, `create_angular_construction`, two `new_dir_dist_line`, then
//! `construct_directed_constraints`, `add_directed_constraints`, two `update_line` (each one gives `false`), the
//! directed d node constructor (0x413ff0) and its `construct`, `add_implied_parallel` (with `make_constraint`
//! 0x5f0ff0 and `collect_constraint_loops(2)`), the two support constructors (0x40d5d0), the directed
//! `initialise` (0x414ae0), `make_constraint` (0x6003f0, PARALLEL), `external_half_spaces`, and
//! `collect_constraint_loops(0)` of `construct`, which gives `true`. `DCM2_ig_dir_dist_line::update_geometry`
//! (0x661b40) got no hit.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::failure::rig::{geometries_parallel, geometries_perpendicular};
use super::nodes::{DNode, FixedState, GNode, RNode};
use super::{Partition, System};
use crate::branch::jbe;
use crate::model::arena::Id;
use crate::model::dimension::{DimensionData, flags};
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::model::status::NodeStatus;

/// Stop on a path that the port does not have.
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

/// The key of option 1038100 (`FX2D_BEHAVIOUR`).
const X2D_BEHAVIOUR: i32 = 1_038_100;

/// `DCM_FIXED_DIRECTION` (1) of `DCM_directed_type`: the record keeps the direction.
pub const FIXED_DIRECTION: i32 = 1;

/// The factor of the x coordinate of the offset of `create_fixed_direction_line` (0x3bb460): the double at 0xb8f138
/// (1335.4218563, read with `gdb`).
const OFFSET_X: f64 = f64::from_bits(0x4094_ddaf_fb19_1072);

/// The factor of the y coordinate of that offset: the double at 0xb8f130 (−2784.83974663, read with `gdb`).
const OFFSET_Y: f64 = f64::from_bits(0xc0a5_c1ad_f345_318d);

/// The weight of the second end in the base point of the fixed line: the double at 0xb8f140 (0.669, read with
/// `gdb`).
const SECOND_WEIGHT: f64 = f64::from_bits(0x3fe5_6872_b020_c49c);

/// The weight of the first end in that base point: the double at 0xb8f148 (0.331, read with `gdb`).
const FIRST_WEIGHT: f64 = f64::from_bits(0x3fd5_2f1a_9fbe_76c9);

/// The types of `DCM2_dimension_data::help_point_available(g)` (0x386220): the mask 0x3C107C.
const SUPPORT_HELP_TYPES: u32 = 0x003C_107C;

/// The help point of the geometry of a support of a directed distance (`DCM2_directed_support_d_node`, 0x40d5d0).
#[derive(Clone, Copy, Debug, PartialEq)]
enum SupportHelp {
    /// A help vector (slot 7, `new_vector`)
    Vector(Vec2),
    /// A help parameter (slot 6, `new_value`)
    Parameter(crate::model::help_parameter::HelpParameter),
}

/// The part of a d node in the construction of a directed distance.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DirectedClass {
    /// The original DISTANCE, a plain `DCM2_d_node`: +272 is its directed d node
    Original {
        /// The `DCM2_directed_d_node` (+272)
        directed: Id<DNode>,
    },
    /// A `DCM2_directed_d_node` (0x158 bytes, vtable 0xdb94e0)
    Directed {
        /// The original DISTANCE (+312)
        original: Id<DNode>,
        /// The two support d nodes (+320 and +328), or `None` before `add_directed_constraints` writes them
        supports: [Option<Id<DNode>>; 2],
        /// The `DCM2_directed_r_node` of a dd alignment (+336): `make_directed_r` (0x3bdac0) writes it. `None` for the
        /// dd alignment 0.
        readout: Option<Id<RNode>>,
    },
    /// A `DCM2_directed_support_d_node` (0x140 bytes, vtable 0xdb9f50)
    Support {
        /// The original DISTANCE (+312, the +312 of the directed d node)
        original: Id<DNode>,
    },
}

/// The object `DCM2_ig_dir_dist_line` (0x18 bytes, vtable 0xd969f8) at g node +336 of the lines L1 and L2.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DirDistLine {
    /// The original DISTANCE (+8)
    pub d_node: Id<DNode>,
    /// The byte +16: the argument `a4` of `new_dir_dist_line` (0x3bbb80), `true` for L1
    pub first: bool,
    /// The byte +17: the argument `a5`
    pub second: bool,
}

/// A `DCM2_constraint_loop` (0x70 bytes) of `DCM2_directed_distance_constructor::construct` (0x3bd930) with the
/// name "DCM2_directed_distance_constructor::construct".
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DirectedLoop {
    /// The original DISTANCE: the v node of the loop constructor
    pub origin: Id<DNode>,
    /// The d nodes of the d stack of the constructor (+1200), from the last push to the first push.
    ///
    /// `DCM2_constraint_loop::add(stack)` (0x318ce0) reads the stack from its top (+1032 of the stack, the last
    /// push), and `DCM2_flagged_nodes_base::push` keeps each node one time. Measured with `gdb` in
    /// `x2_fixed_direction`: the count 5 and, from the top, the directed d node, the PARALLEL of F and L1, the
    /// support of L2, the support of L1, and the PARALLEL of L1 and L2. With a dd alignment (measured in
    /// `x2_comsol_pattern`): the third star d node of the pattern star, the PARALLEL of the pattern node and F, the
    /// PERPENDICULAR of F and L1, the support of L2, and the support of L1.
    pub members: Vec<Id<DNode>>,
    /// The r nodes of the fourth stack of the constructor (+3312), from the last push to the first push:
    /// `DCM2_constraint_loop::add` (0x319300 for an r node stack) after the d stack. Empty for the dd alignment 0,
    /// and the `DCM2_directed_r_node` of `make_directed_r` for a dd alignment (measured in `x2_comsol_pattern`).
    pub readouts: Vec<Id<RNode>>,
}

/// The fields of `DCM2_directed_distance_constructor` (0x3ba590) that the path of a fixed direction reads.
#[derive(Debug)]
struct Constructor {
    /// The partition of the d node (the system at +32)
    p: Id<Partition>,
    /// The original DISTANCE (+64)
    d: Id<DNode>,
    /// The directed type (+56)
    kind: i32,
    /// The first end g1 (+80)
    g1: Id<GNode>,
    /// The second end g2 (+88)
    g2: Id<GNode>,
    /// The unit direction (+96)
    direction: Vec2,
    /// The dd alignment (+120): the constructor writes 0, and `construct` writes `DCM2_d_node::dd_alignment`
    alignment: i32,
    /// The type of the constraint between the fixed line and L1 (+124): the constructor writes 3, and
    /// `construct_fixed_direction` writes 4 (PARALLEL) or 5 (PERPENDICULAR)
    parallel_kind: ConstraintKind,
    /// `unknown_list` of the system (+40)
    unknown: Id<NodeList<GNode>>,
    /// `system_dimension_list` of the system (+48)
    list: Id<NodeList<DNode>>,
    /// The g stack (+1168): the new lines, in the sequence of the pushes
    g_stack: Vec<Id<GNode>>,
    /// The d stack (+2224): the new d nodes, in the sequence of the pushes
    d_stack: Vec<Id<DNode>>,
    /// The third stack (+2256, its count at +3296): the PATTERNED d node and the first two star d nodes of
    /// `add_pattern_constraints` (0x3bdbb0), in the sequence of the pushes. Only the destructor (0x3ba990) reads it.
    patterned: Vec<Id<DNode>>,
    /// The fourth stack (+3312, its count at +4352): the r nodes of `make_directed_r` (0x3bdac0), in the sequence of
    /// the pushes
    readouts: Vec<Id<RNode>>,
}

impl Constructor {
    /// `DCM2_directed_distance_constructor::direction_for_fixed_line() const` (slot 0, 0x3ba290): the direction, or
    /// its opposite with the dd alignment 2. O(1).
    fn direction_for_fixed_line(&self) -> Vec2 {
        if self.alignment == 2 {
            Vec2::new(-self.direction.x, -self.direction.y)
        } else {
            self.direction
        }
    }
}

impl<F: Application> System<F> {
    /// `DCM2_idimension_system::process_directed_distances()` (0x3ba540): the walk of `dimension_list` (+104) and
    /// then of the auto-dimension list (+2912). The result goes only to `debug_plot`. O(d) in the d nodes, plus the
    /// constructions.
    ///
    /// # Panics
    ///
    /// As [`Self::process_directed_distances_of`].
    pub fn process_directed_distances(&mut self, p: Id<Partition>) {
        for list in [self.partitions[p].dimensions, self.partitions[p].auto_dimensions] {
            self.process_directed_distances_of(list);
        }
    }

    /// `DCM2_idimension_system::process_directed_distances(list)` (0x3ba4b0): from the head, an active d node (the
    /// first bond +52 is not 1) with no external equal d node (slot 244) and a directed type that is not 0
    /// ([`Self::d_directed_distance`]) gets slot 89 ([`Self::prepare_distance_for_resolve`]). The result is `true`
    /// if a d node got slot 89. O(d) in the d nodes, plus the constructions.
    ///
    /// The new d nodes go into `system_dimension_list`, thus the walk of `list` sees the same nodes.
    ///
    /// Measured with `gdb` in `x2_xy_distances`: the incremental second solve keeps the construction of the first
    /// solve (no slot 89, no destructor). The bonds of the original DISTANCE are passive, thus the walk does not
    /// change it. The new value goes to the directed d node in the refresh of the original before the solve
    /// ([`Self::update_cache_on_replaced_directed_distances`]).
    ///
    /// # Panics
    ///
    /// As [`Self::prepare_distance_for_resolve`].
    pub fn process_directed_distances_of(&mut self, list: Id<NodeList<DNode>>) -> bool {
        let mut acted = false;
        for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
            let node = &self.d_nodes[d];
            if self.bonds[node.bonds[0]].passive {
                continue;
            }
            if self.is_external_equal_d(d) || self.d_directed_distance(d).0 == 0 {
                continue;
            }
            acted = true;
            self.prepare_distance_for_resolve(d);
        }
        acted
    }

    /// `DCM2_d_node::update_cache_on_replaced_directed_distances()` (0x407ec0) of the d node `d`, at the end of the
    /// refresh of slot 50 (`update_cache`, 0x4080d0). O(1).
    ///
    /// For a DISTANCE or a type 38 that is not directed (slot 166), with a directed type that is not 0 in the record
    /// of the data (`DCM2_dimension_data::directed_distance`, 0x3845d0): if +272 holds a directed d node, its data
    /// gets `set_value` (0x3849a0) with the value of the data of `d`. Then the flag word (+120) of that data gets bit
    /// 29 (`NOT_NEGATIVE`) of the data of `d`, and its dd alignment state (+56) gets the state of the data of `d`.
    /// The types 2 and 3 continue only if the record has a line.
    ///
    /// Measured with `gdb` in `x2_xy_distances`: in the second solve, the refresh that is not full
    /// (`DCM2_d_node_list::update_cache`, `Cache_updater`) gives 1.5 (0x3ff8000000000000) to the directed d node of
    /// the YDistance and 2.5 (0x4004000000000000) to the directed d node of the XDistance. `set_value` writes the
    /// internal dimension (+136, its +16) and the value (+48).
    ///
    /// # Panics
    ///
    /// For the types 2 and 3 with a directed d node: task B.4 (part q).
    pub fn update_cache_on_replaced_directed_distances(&mut self, d: Id<DNode>) {
        let node = &self.d_nodes[d];
        if !matches!(node.kind.0, 0 | 38) || self.d_is_directed(d) {
            return;
        }
        let Some(record) = node.data.directed else {
            return;
        };
        if record.kind == 0 {
            return;
        }
        let Some(directed) = self.directed_d_node_of(d) else {
            return;
        };
        if matches!(record.kind, 2 | 3) {
            not_ported(
                "update_cache_on_replaced_directed_distances of a distance with a reference line",
                0x40_7ec0,
                "B.4 (part q)",
            );
        }
        let original = &self.d_nodes[d].data;
        let (value, sign, state) = (
            original.value(),
            original.flags & flags::NOT_NEGATIVE,
            original.dd_alignment_state,
        );
        let data = &mut self.d_nodes[directed].data;
        data.set_value(value);
        data.flags = (data.flags & !flags::NOT_NEGATIVE) | sign;
        data.dd_alignment_state = state;
    }

    /// The reference line of the record of `d` that `DCM2_d_node::assess_cache_changes_for_directed_distances(L)`
    /// (0x407fe0) compares in the full refresh of slot 50 (0x4080d0): `directed_distance(null, &line)` (0x408630) of
    /// a DISTANCE or a type 38 that is not directed (slot 166). Only the types 2 and 3 of the record keep a line.
    /// O(1).
    #[must_use]
    pub fn directed_reference_line(&self, d: Id<DNode>) -> Option<dcm_types::AppPtr> {
        let node = &self.d_nodes[d];
        if !matches!(node.kind.0, 0 | 38) || self.d_is_directed(d) {
            return None;
        }
        node.data
            .directed
            .filter(|record| matches!(record.kind, 2 | 3))
            .and_then(|record| record.line)
    }

    /// `DCM2_d_node::assess_cache_changes_for_directed_distances(L)` (0x407fe0) of the full refresh of slot 50
    /// (0x4080d0), with `before` the reference line before the refresh ([`Self::directed_reference_line`]). With the
    /// same line, the function does nothing. O(1).
    ///
    /// # Panics
    ///
    /// For a changed reference line: the slot 21 of the `DCM2_hx_node` (+304), the new `DCM2_hx_node`, and slot 26
    /// of the x2d constraint (+208) come with task B.4 (part q).
    pub fn assess_cache_changes_for_directed_distances(&self, d: Id<DNode>, before: Option<dcm_types::AppPtr>) {
        if self.directed_reference_line(d) != before {
            not_ported(
                "assess_cache_changes_for_directed_distances with a changed reference line",
                0x40_7fe0,
                "B.4 (part q)",
            );
        }
    }

    /// `DCM2_d_node::directed_distance(dir, line) const` (0x408630) with its part 0x401660: the directed type and
    /// the direction of the record of the dimension data. O(1).
    ///
    /// A type other than 0 (DISTANCE) and 38, or a directed d node (slot 166, `directed`), gives 0. Else
    /// `DCM2_dimension_data::directed_distance` (0x3845d0) reads the record (+64). The frustum call of that function
    /// needs the manager globals byte +146, which the port does not set. No record gives 0.
    ///
    /// # Panics
    ///
    /// For the types 2 and 3 (a reference line): task B.4 (part p).
    #[must_use]
    pub fn d_directed_distance(&self, d: Id<DNode>) -> (i32, Vec2) {
        let node = &self.d_nodes[d];
        if !matches!(node.kind.0, 0 | 38) || self.d_is_directed(d) {
            return (0, Vec2::ZERO);
        }
        let Some(record) = node.data.directed else {
            return (0, Vec2::ZERO);
        };
        if matches!(record.kind, 2 | 3) {
            not_ported(
                "directed_distance (0x401660) of a distance with a reference line",
                0x40_1660,
                "B.4 (part p)",
            );
        }
        (record.kind, record.direction)
    }

    /// `DCM2_d_node::prepare_for_resolve(a1, a2, a3)` (slot 89, 0x403520) of a DISTANCE or a type 38 that is not
    /// directed (slot 166). O(n + b) for the construction.
    ///
    /// 1. A directed type 0 does nothing. Else the direction gets `D3U_vec2::normalise` (0xb5f710, the same
    ///    sequence as [`Vec2::normalised`]).
    /// 2. A rigid d node with no variable (+128) reads slot 95 (`solved_value`).
    /// 3. A dd alignment state (dimension data +56) that is not 0 selects `DCM2_dir_dist_constructor_better`
    ///    (0x3ba790) only with an object at system +3280 (null in the port) or with option 1038100
    ///    (`FX2D_BEHAVIOUR`, decompiled lines 38 thru 45).
    /// 4. Else the plain constructor (0x3ba590) with the arguments (d, type, u, line, false, true, null), and its
    ///    `construct` (0x3bd930).
    ///
    /// Measured with `gdb` in `x2_comsol_pattern` at step 1219: the DISTANCE nodes c172 and c171 (the
    /// `DCM_ALIGNMENT_ALIGN` of the application) get slot 89 after the abort 909 of the solve, as in the port, and
    /// 0x3ba790 gets no call in the scenario.
    ///
    /// # Panics
    ///
    /// For a rigid d node with no variable (slot 95), and for a dd alignment state that is not 0 with option 1038100
    /// (the better constructor 0x3ba790): task B.4 (part p).
    pub fn prepare_distance_for_resolve(&mut self, d: Id<DNode>) {
        let node = &self.d_nodes[d];
        if !matches!(node.kind.0, 0 | 38) || self.d_is_directed(d) {
            return;
        }
        let (kind, direction) = self.d_directed_distance(d);
        if kind == 0 {
            return;
        }
        let direction = direction.normalised();
        if self.d_nodes[d].rigid && !self.dimension_has_variable(d) {
            not_ported(
                "solved_value (slot 95) of a rigid directed distance in prepare_for_resolve",
                0x40_3520,
                "B.4 (part p)",
            );
        }
        if self.d_nodes[d].data.dd_alignment_state != 0 && self.globals.options.flag(X2D_BEHAVIOUR) {
            not_ported(
                "DCM2_dir_dist_constructor_better of a dd alignment",
                0x3b_a790,
                "B.4 (part p)",
            );
        }
        let mut c = self.new_constructor(d, kind, direction);
        self.construct_directed_distance(&mut c);
    }

    /// `DCM2_directed_distance_constructor::DCM2_directed_distance_constructor(d, type, u, line, a6, a7, a8)`
    /// (0x3ba590) with `a6 = false` (no jiggle of the new lines), `a7 = true`, and no external equal distance
    /// (`a8`). The bytes +136 (`use_t_nodes`), +137 (`a7`), and +138 (`a6`) are constants of the ported path.
    /// O(1).
    fn new_constructor(&self, d: Id<DNode>, kind: i32, direction: Vec2) -> Constructor {
        let p = self.partition_of_d(d);
        let [h1, h2] = self.d_nodes[d].bonds;
        Constructor {
            p,
            d,
            kind,
            g1: self.bonds[h1].g_node,
            g2: self.bonds[h2].g_node,
            direction,
            alignment: 0,
            parallel_kind: ConstraintKind(3),
            unknown: self.partitions[p].unknown,
            list: self.partitions[p].system_dimensions,
            g_stack: Vec::new(),
            d_stack: Vec::new(),
            patterned: Vec::new(),
            readouts: Vec::new(),
        }
    }

    /// `DCM2_directed_distance_constructor::construct()` (0x3bd930). O(n + b).
    ///
    /// The type 1 reads the dd alignment (`DCM2_d_node::dd_alignment`, 0x40e8d0: the dimension data +56) into +120
    /// and calls [`Self::construct_fixed_direction`]. A rigid d node with no variable and a small solved value would
    /// write 0 into +120. Then, if `collect_constraint_loops(0)` is true, a `DCM2_constraint_loop` with the original
    /// DISTANCE and the d stack goes into the loop list of the partition ([`super::plan::PlanState::directed_loops`]).
    ///
    /// # Panics
    ///
    /// For the types 2 and 3 (`construct_wrt_line`, 0x3bd590), and for a rigid d node with no variable: task B.4
    /// (part p).
    fn construct_directed_distance(&mut self, c: &mut Constructor) {
        match c.kind {
            FIXED_DIRECTION => {
                c.alignment = self.d_nodes[c.d].data.dd_alignment_state;
                if self.d_nodes[c.d].rigid && !self.dimension_has_variable(c.d) {
                    not_ported(
                        "solved_value (slot 95) of a rigid directed distance in construct",
                        0x3b_d930,
                        "B.4 (part p)",
                    );
                }
                self.construct_fixed_direction(c);
            }
            2 | 3 => not_ported(
                "construct_wrt_line of a distance with a reference line",
                0x3b_d590,
                "B.4 (part p)",
            ),
            _ => {}
        }
        if self.collect_constraint_loops(c.p, 0) {
            self.partitions[c.p].plan.directed_loops.push(DirectedLoop {
                origin: c.d,
                members: c.d_stack.iter().rev().copied().collect(),
                readouts: c.readouts.iter().rev().copied().collect(),
            });
        }
    }

    /// `DCM2_directed_distance_constructor::construct_fixed_direction()` (0x3bcfc0). O(n + b).
    ///
    /// 1. v = slot 0 (`direction_for_fixed_line`). With the dd alignment 0, `find_fixed_line(v, PERPENDICULAR,
    ///    false)`, else `find_fixed_line(v, PARALLEL, true)` ([`Self::find_fixed_line`]).
    /// 2. +124 becomes PARALLEL with the dd alignment 0, else PERPENDICULAR. The depth is the signed maximum of the
    ///    depths (+272) of g1 and g2 (`pmaxsd`).
    /// 3. The two help vectors h1 and h2 of the ends ([`Self::directed_help_vectors`]), with the direction u.
    /// 4. With no fixed line, [`Self::create_fixed_direction_line`].
    /// 5. `create_angular_construction` ([`Self::create_angular_construction`]) gives null for two points.
    /// 6. L1 = `new_dir_dist_line(h1, (v.y, −v.x), depth, true, false)` and L2 = `new_dir_dist_line(h2, (v.y, −v.x),
    ///    depth, false, false)` go onto the g stack.
    /// 7. With a fixed line of step 1, `constrain_to_existing_line(L1, F, g1, h1, &s1, &a4)` and then the same for
    ///    L2, g2, and h2 ([`Self::constrain_to_existing_line`]). The flag `a4` starts as `true`, and s1 and s2 start
    ///    as null.
    /// 8. [`Self::construct_directed_constraints`] with `a4`, s1, and s2, and its result goes onto the d stack.
    ///
    /// Measured with `gdb` in `x2_xy_distances`: the two directed distances get a fixed line of step 1, and the four
    /// calls of step 7 give no line. Thus `a4` stays `true`, and s1 and s2 stay null.
    ///
    /// Measured with `gdb` in `x2_comsol_pattern` for the dd alignment 1 (the 18 calls of the solves 6 to 10): v is
    /// the direction u, `find_fixed_line(v, PARALLEL, true)` gives no line for u = (0, 1) and an existing fixed line for
    /// u = (1, 0), +124 is PERPENDICULAR, the angular construction is null, and step 7 gives no line.
    ///
    /// # Panics
    ///
    /// For the dd alignment 2 (the opposite direction of slot 0): task B.4 (part p). Also as the called functions.
    fn construct_fixed_direction(&mut self, c: &mut Constructor) {
        if c.alignment == 2 {
            not_ported(
                "construct_fixed_direction with the dd alignment 2",
                0x3b_cfc0,
                "B.4 (part p)",
            );
        }
        let v = c.direction_for_fixed_line();
        let fixed = if c.alignment == 0 {
            self.find_fixed_line(c, v, ConstraintKind::PERPENDICULAR, false)
        } else {
            self.find_fixed_line(c, v, ConstraintKind::PARALLEL, true)
        };
        c.parallel_kind = if c.alignment == 0 {
            ConstraintKind::PARALLEL
        } else {
            ConstraintKind::PERPENDICULAR
        };
        let depth = self.g_nodes[c.g1].depth.max(self.g_nodes[c.g2].depth);
        let (_, h1, h2) = self.directed_help_vectors(c.d, c.direction);
        let line = match fixed {
            Some(line) => line,
            None => self.create_fixed_direction_line(c, h1, h2, v, depth),
        };
        self.create_angular_construction(c, line);
        let normal = Vec2::new(v.y, -v.x);
        let l1 = self.new_dir_dist_line(c, h1, normal, depth, true, false);
        c.g_stack.push(l1);
        let l2 = self.new_dir_dist_line(c, h2, normal, depth, false, false);
        c.g_stack.push(l2);
        let mut aligned = true;
        let mut supports = [None, None];
        if fixed.is_some() {
            supports[0] = self.constrain_to_existing_line(c, l1, line, c.g1, h1, &mut aligned);
            supports[1] = self.constrain_to_existing_line(c, l2, line, c.g2, h2, &mut aligned);
        }
        let directed = self.construct_directed_constraints(c, [l1, l2], line, aligned, supports, (h1, h2));
        c.d_stack.push(directed);
    }

    /// `DCM2_directed_distance_constructor::constrain_to_existing_line(L, F, g, h, &s, &a4)` (0x3bb700): an existing
    /// line M through the end g replaces the support of the new line L. The result is s, the d node of g and M, or
    /// `None` with no such line. O(n + b) for the walk of [`Self::directed_line_through`].
    ///
    /// [`Self::directed_line_through`] of g with F, h, and the type +124 gives M and s. With no line, the function
    /// does nothing. With a line M:
    ///
    /// 1. `make_constraint(L, M, COINCIDENT, list, null, false, null, +137, NOT_SPECIFIED, 3, false)` (0x5f0ff0): the
    ///    d node constructor at the head of the list, slot 39 (`just_constructed`), and slot 51 (`initialise(0,
    ///    true, false)`), which ends with slot 210 (`update_type_classes(true, true)`). With a5 false and no
    ///    alignment, `prune_identity_class` and the pp alignment handler do not occur.
    /// 2. `a4` becomes `false`.
    /// 3. Slot 253 of the COINCIDENT (`add_implied_parallel(list, true, &p, +137, 0, 0)`,
    ///    [`Self::add_implied_parallel_with`]). If it gives `true`, slot 5 of the constructor
    ///    (`stack_non_construction`, 0x3ba3c0) pushes p onto the d stack (+1200).
    /// 4. Slot 5 pushes the COINCIDENT onto the d stack.
    ///
    /// Measured with `gdb` in `x2_xy_distances`: the four calls (two for each directed distance) give no line. Slot 5
    /// of the vtable 0xd8ec70 is 0x3ba3c0.
    ///
    /// # Panics
    ///
    /// As [`Self::directed_line_through`] and [`Self::add_implied_parallel_with`].
    fn constrain_to_existing_line(
        &mut self,
        c: &mut Constructor,
        line: Id<GNode>,
        fixed: Id<GNode>,
        g: Id<GNode>,
        h: Vec2,
        aligned: &mut bool,
    ) -> Option<Id<DNode>> {
        let (existing, support) = self.directed_line_through(g, fixed, h, c.parallel_kind)?;
        let coincident = self.make_unpruned_constraint(line, existing, ConstraintKind::COINCIDENT, c.list);
        self.update_type_classes_of_new_d(c.p, coincident);
        *aligned = false;
        if let Some(parallel) = self.add_implied_parallel_with(coincident, c.list, true, true) {
            c.d_stack.push(parallel);
        }
        c.d_stack.push(coincident);
        Some(support)
    }

    /// `DCM2_g_node::directed_line_through(F, h, &s, kind)` (0x5fd880) on the end g: an existing line M through h
    /// that is parallel (`kind` PARALLEL) or perpendicular (another `kind`) to F, and its d node s with g. O(b) in
    /// the bonds of g, plus a walk for each candidate.
    ///
    /// The walk reads the active bonds of g from the head. A bond is a candidate if its partner M is a line and its d
    /// node s is a COINCIDENT (for a point g) or the type 7 (for another g). Then M must have L ≥ |q − h| (`comisd`
    /// with `ja`, thus a NaN passes) for the base point q of M (geometry slot 51, `line_base_point(true)`) and the
    /// linear resolution L (manager globals +88). Then `DCM2_geometries_parallel(M, F, L, A)` (0x5c00e0) or
    /// `DCM2_geometries_perpendicular(M, F, L, A)` (0x5c0160) with the angular resolution A (+96).
    ///
    /// Last, the walk of `DCM2_collect_bonds_on_set` from M ([`Self::collect_bonds_on_set`]) collects the active
    /// bonds at the edge of the set of M: the set of the nodes that the d nodes with the property bit 0 join to M. The
    /// stack is read from its top, and the first bond whose d node is a PARALLEL (+236 is 4) and whose partner is F
    /// gives the result (M, s). Else the next candidate follows.
    ///
    /// Measured with `gdb` in `x2_xy_distances`: each candidate with a near base point fails the parallel test, thus
    /// the result is `None`.
    ///
    /// # Panics
    ///
    /// As [`Self::collect_bonds_on_set`].
    fn directed_line_through(
        &mut self,
        g: Id<GNode>,
        fixed: Id<GNode>,
        h: Vec2,
        kind: ConstraintKind,
    ) -> Option<(Id<GNode>, Id<DNode>)> {
        let wanted = if self.geometry(g).kind == GeometryKind::POINT {
            ConstraintKind::COINCIDENT
        } else {
            ConstraintKind(7)
        };
        let view = self.bond_globals().view;
        let (linear, angular) = (self.globals.resolutions.linear, self.globals.resolutions.angular);
        for b in self.active_bonds(g) {
            let line = self.partner(b);
            let support = self.bonds[b].d_node;
            if self.geometry(line).kind != GeometryKind::LINE || self.d_nodes[support].kind != wanted {
                continue;
            }
            let geometry = self.bond_geometry(line);
            if !jbe((geometry.line_base_point(&view) - h).length(), linear) {
                continue;
            }
            let fixed_geometry = self.bond_geometry(fixed);
            let passes = if kind == ConstraintKind::PARALLEL {
                geometries_parallel(&geometry, &fixed_geometry, angular, &view)
            } else {
                geometries_perpendicular(&geometry, &fixed_geometry, angular, &view)
            };
            if !passes {
                continue;
            }
            let stack = self.collect_bonds_on_set(line);
            if stack.iter().rev().any(|&e| {
                self.d_nodes[self.bonds[e].d_node].kind == ConstraintKind::PARALLEL && self.partner(e) == fixed
            }) {
                return Some((line, support));
            }
        }
        None
    }

    /// `DCM2_directed_distance_constructor::find_fixed_line(v, kind, aligned)` (0x3bb980): from the head of
    /// `unknown_list`, the first fixed line (+140 is 0, the geometry type 1) that is not dragged directly
    /// (`being_dragged_directly(false)`) and that passes the test of `kind`. O(n) in the g nodes.
    ///
    /// - PERPENDICULAR (5): `DCM2_perpendicular(v, G)` (0x5bffe0), A > |v · d|.
    /// - PARALLEL (4): `DCM2_parallel(v, G)` (0x5c0030), A > |v × d|. With `aligned`, a parallel line must also pass
    ///   `DCM2_aligned(v, G)` (0x5c0080), û · d > A with û = `normalised(v)`.
    ///
    /// A is the angular resolution (manager globals +96), and d is slot 172 (`direction(true, true)`) of the line.
    /// Each compare is `comisd` with `ja` or `jbe`, thus a NaN fails the test. Another `kind` finds no line.
    ///
    /// Measured with `gdb` in `x2_xy_distances`: the YDistance tests the first fixed line of the list, the internal
    /// line of a lock direction, and it is perpendicular. The XDistance tests three lines, and the third is
    /// perpendicular.
    ///
    /// With the last command 4 or 7 (a move) and an entry of the line in the model changes of the partition (+2664,
    /// with a count more than 0), the line gets the transform of its entry for the test (`set_move_transform`,
    /// 0x5f4280), and slot 241 (`reset_geometry_transform(false)`) after the test.
    fn find_fixed_line(&mut self, c: &Constructor, v: Vec2, kind: ConstraintKind, aligned: bool) -> Option<Id<GNode>> {
        let moving = matches!(self.partitions[c.p].last_command, 4 | 7);
        for g in nodes_of(&self.g_nodes, &self.g_lists, c.unknown) {
            if self.g_nodes[g].fixed != FixedState::FIXED || self.geometry(g).kind != GeometryKind::LINE {
                continue;
            }
            if self.being_dragged_directly(g, false) {
                continue;
            }
            let moved = self.partitions[c.p]
                .model_changes
                .as_ref()
                .filter(|_| moving)
                .and_then(|changes| {
                    changes
                        .nodes
                        .iter()
                        .position(|&x| x == g)
                        .map(|i| changes.transforms[i])
                });
            let passes = match moved {
                Some(t) => {
                    self.set_move_transform(g, &t);
                    let passes = self.fixed_line_test(g, v, kind, aligned);
                    self.temp_move_reset_geometry_transform(g);
                    passes
                }
                None => self.fixed_line_test(g, v, kind, aligned),
            };
            if passes {
                return Some(g);
            }
        }
        None
    }

    /// The test of [`Self::find_fixed_line`] for the fixed line `g`. O(1).
    fn fixed_line_test(&self, g: Id<GNode>, v: Vec2, kind: ConstraintKind, aligned: bool) -> bool {
        let view = self.bond_globals().view;
        let angular = self.globals.resolutions.angular;
        let d = self.bond_geometry(g).direction(&view);
        match kind {
            ConstraintKind::PERPENDICULAR => !jbe(angular, v.dot(d).abs()),
            ConstraintKind::PARALLEL => {
                let parallel = !jbe(angular, v.cross(d).abs());
                if aligned {
                    parallel && !jbe(v.normalised().dot(d), angular)
                } else {
                    parallel
                }
            }
            _ => false,
        }
    }

    /// `DCM2_dimension_data::dm_directed_help_vectors(u, G1, G2, &h1, &h2)` (0x391010): the result flag and the two
    /// help vectors h1 and h2 of the ends of `d`. O(1).
    ///
    /// Each end gives one or two vectors and a count ([`Self::end_directed_help_vectors`]). An end with the result
    /// `false` gives `false` and two zero vectors (the callers start with zero vectors). Let s = a · u (`operator%`)
    /// with the direction `u` as the caller gives it. The pair with the smallest |s1 − s2| is the result, with these
    /// compares (each `comisd` with `jbe` to the skip, thus a NaN keeps the pair):
    ///
    /// - Counts (2, 2): the pairs (a1, a2), (a1, b2), (b1, a2), and (b1, b2) in this sequence. A pair replaces the
    ///   last one only if the last difference is more than the new one.
    /// - Counts (2, 1): (a1, a2), or (b1, a2) if |s(a1) − s(a2)| > |s(b1) − s(a2)|.
    /// - Counts (1, 2): (a1, a2), or (a1, b2) if |s(a1) − s(a2)| > |s(a1) − s(b2)|.
    /// - Counts (1, 1): (a1, a2) and `true`.
    ///
    /// # Panics
    ///
    /// As [`Self::end_directed_help_vectors`].
    #[must_use]
    pub fn directed_help_vectors(&self, d: Id<DNode>, u: Vec2) -> (bool, Vec2, Vec2) {
        let [h1, h2] = self.d_nodes[d].bonds;
        let Some((a1, b1, c1)) = self.end_directed_help_vectors(h1, u) else {
            return (false, Vec2::ZERO, Vec2::ZERO);
        };
        let Some((a2, b2, c2)) = self.end_directed_help_vectors(h2, u) else {
            return (false, Vec2::ZERO, Vec2::ZERO);
        };
        let s1 = a1.dot(u);
        let pair = match (c1 == 2, c2 == 2) {
            (true, true) => {
                let (t1, s2, t2) = (b1.dot(u), a2.dot(u), b2.dot(u));
                let mut pair = (a1, a2);
                let mut m = (s1 - s2).abs();
                if m > (s1 - t2).abs() {
                    pair = (a1, b2);
                    m = (s1 - t2).abs();
                }
                if m > (t1 - s2).abs() {
                    m = (t1 - s2).abs();
                    pair = (b1, a2);
                }
                if m > (t1 - t2).abs() {
                    pair = (b1, b2);
                }
                pair
            }
            (true, false) => {
                let (t1, s2) = (b1.dot(u), a2.dot(u));
                if (s1 - s2).abs() > (t1 - s2).abs() {
                    (b1, a2)
                } else {
                    (a1, a2)
                }
            }
            (false, true) => {
                let (s2, t2) = (a2.dot(u), b2.dot(u));
                if (s1 - s2).abs() > (s1 - t2).abs() {
                    (a1, b2)
                } else {
                    (a1, a2)
                }
            }
            (false, false) => return (c1 == 1 && c2 == 1, a1, a2),
        };
        (true, pair.0, pair.1)
    }

    /// `DCM2_dim_end::dm_directed_help_vectors(u, G, &a, &b, &count)` (0x390870) of the end of the bond `h`: `None`
    /// for the result `false`, else the vectors a and b and the count (1 or 2). O(1).
    ///
    /// The count starts as 1, and û = `D3U_vec2::normalised(u)`. By the geometry type:
    ///
    /// - A point (0): its position (slot 50, `point_value(true)`).
    /// - A line (1): the result `false`.
    /// - A circle (2 and 12): the centre c (slot 53) and the radius r (slot 54) give p+ = c + r·û and p− = c − r·û
    ///   (`operator*(double, vec)`). With a help point q of the end (`DCM2_dim_end::dm_help_point`, 0x38c340, the
    ///   function `circle_end_help_point` of the port), a is p− if |p− − q| − L ≤ |p+ − q| (`comisd` with `jbe`, L the linear
    ///   resolution), else p+. With no help point, a = p+, b = p−, and the count 2.
    /// - An ellipse (3): refer to [`Self::ellipse_directed_help_vectors`].
    /// - A curve (the mask 0x3C0070): the turning point of the help parameter of the end and a line normal to û
    ///   (`curve_directed_help_vector`).
    /// - The types more than 26: a zero vector and `true`. The types of the mask 0x783EF80: `false`.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::ellipse_directed_help_vectors`] and of the curve case.
    #[must_use]
    pub fn end_directed_help_vectors(&self, h: Id<super::nodes::Bond>, u: Vec2) -> Option<(Vec2, Vec2, i32)> {
        let g = self.bonds[h].g_node;
        let view = self.bond_globals().view;
        // The original compares the type as an unsigned value.
        let kind = u32::try_from(self.geometry(g).kind.0).unwrap_or(u32::MAX);
        match kind {
            0 => Some((self.bond_geometry(g).value(&view), Vec2::ZERO, 1)),
            1 => None,
            2 | 12 => {
                let unit = u.normalised();
                let geometry = self.bond_geometry(g);
                let (centre, radius) = (geometry.value(&view), geometry.radius(&view));
                let plus = centre + unit * radius;
                let minus = centre - unit * radius;
                match self.circle_end_help_point(h) {
                    Some(q) => {
                        let near = (minus - q).length() - self.globals.resolutions.linear;
                        let a = if jbe(near, (plus - q).length()) { minus } else { plus };
                        Some((a, Vec2::ZERO, 1))
                    }
                    None => Some((plus, minus, 2)),
                }
            }
            3 => self.ellipse_directed_help_vectors(h, u),
            27.. => Some((Vec2::ZERO, Vec2::ZERO, 1)),
            k if (1 << k) & 0x783_EF80 != 0 => None,
            k if (1 << k) & 0x3C_0070 != 0 => Some(self.curve_directed_help_vector(h, u)),
            k => unreachable!("the masks 0x783EF80 and 0x3C0070 and the types 0 thru 3 and 12 hold the type {k}"),
        }
    }

    /// The curve case (the mask 0x3C0070) of `DCM2_dim_end::dm_directed_help_vectors(u, G, &a, &b, &count)` (0x390870)
    /// of the end of the bond `h`: the vector a, with b = (0, 0) and the count 1. O(k) in the iterations of the solve.
    ///
    /// 1. A new help parameter h of the curve (`DCM2_help_point(G, false)`) gets `DCM2_dim_end::dm_help_point(g, h)`
    ///    (0x38c340): the parameter of the help object of the end.
    /// 2. If h is not locked (+28 and +32 are not 1): a temporary `DCM2_line` through the origin with the direction
    ///    (û.y, −û.x), and `DCM2_parametric_turning_point(G, h, line, hl, h, hl, null)` (0x781de0, the case of a line,
    ///    [`crate::construct::spline_root::parametric_line_turning_point`] with the mode 0). A failed solve does not
    ///    change h.
    /// 3. a is `vector(true)` of h.
    ///
    /// # Panics
    ///
    /// For an offset curve (the types 18 thru 21, task B.4, part p), for an end with no help parameter, and for the
    /// panics of the turning point.
    fn curve_directed_help_vector(&self, h: Id<super::nodes::Bond>, u: Vec2) -> (Vec2, Vec2, i32) {
        use crate::construct::spline_root::{
            help_parameter_point, parametric_line_turning_point, spline_end_help_point,
        };
        let unit = u.normalised();
        let g = self.bonds[h].g_node;
        let globals = self.bond_globals();
        let geometry = self.bond_geometry(g);
        if !matches!(
            geometry.kind,
            GeometryKind::SPLINE | GeometryKind::PARAMETRIC | GeometryKind::CONIC
        ) {
            not_ported(
                &format!(
                    "dm_directed_help_vectors of an end of the offset curve type {}",
                    geometry.kind.0
                ),
                0x39_0870,
                "B.4 (part p)",
            );
        }
        let d = self.bonds[h].d_node;
        let end = usize::from(self.d_nodes[d].bonds[0] != h);
        let data = &self.d_nodes[d].data;
        let mut help = crate::model::help_parameter::HelpParameter::new(false);
        let locked = spline_end_help_point(data, end == 0, &mut help, geometry.spline_limits(), &globals);
        if !locked {
            let line = crate::construct::geometry::BondGeometry::new(
                GeometryKind::LINE,
                GeometryValue::Line {
                    point: Vec2::ZERO,
                    direction: Vec2::new(unit.y, -unit.x),
                },
            );
            if let Some((out, _)) = parametric_line_turning_point(&geometry, &help, &line, &globals, 0) {
                help = out;
            }
        }
        (help_parameter_point(&geometry, &help, &globals.view), Vec2::ZERO, 1)
    }

    /// The ellipse case (the type 3) of `DCM2_dim_end::dm_directed_help_vectors(u, G, &a, &b, &count)` (0x390870) of
    /// the end of the bond `h`. The count stays 1 in each path. O(1).
    ///
    /// - With no help point of the end (`DCM2_dim_end::dm_help_point` gives 0): t = `atan2(B % û, A % û)`, with A and B
    ///   of `DCM2_ellipse_vector_a` and `DCM2_ellipse_vector_b` (0x43fab0 and 0x43fb20, the vectors of
    ///   [`crate::construct::geometry::BondGeometry::ellipse_vectors`]) and û = `D3U_vec2::normalised(u)`. a and b are
    ///   `DCM2_ellipse_point` (0x43fde0) of t and of t + π.
    /// - With a help point that is locked (+28 is 1 after `dm_help_point`): a is `vector(true)` of the help point.
    /// - With a help point that is not locked: a temporary `DCM2_line` through the origin with the direction (û.y,
    ///   −û.x) and no transform, and `DCM2_ellipse_turning_point(e, h, line, hl, h, hl, null)` (0x446fb0, the case of a
    ///   line: `ellipse_line_turning_point` of `crate::construct::ellipse`). The help point h is the input and the
    ///   output.
    ///   a is `vector(true)` of h.
    ///
    /// # Panics
    ///
    /// For the panics of the turning point.
    #[must_use]
    pub fn ellipse_directed_help_vectors(&self, h: Id<super::nodes::Bond>, u: Vec2) -> Option<(Vec2, Vec2, i32)> {
        let unit = u.normalised();
        let g = self.bonds[h].g_node;
        let view = self.bond_globals().view;
        let d = self.bonds[h].d_node;
        let end = usize::from(self.d_nodes[d].bonds[0] != h);
        let data = &self.d_nodes[d].data;
        if !data.help_points[end] {
            let geometry = self.bond_geometry(g);
            let (major, minor) = geometry.ellipse_vectors(&view);
            let t = d3u::maths::atan2(minor.dot(unit), major.dot(unit));
            let a = crate::construct::ellipse::ellipse_point(&geometry, t, &view);
            let b = crate::construct::ellipse::ellipse_point(&geometry, t + core::f64::consts::PI, &view);
            return Some((a, b, 1));
        }
        let locked = data.parameters[end].is_some_and(|e| e.help.locked());
        if !locked {
            let globals = self.bond_globals();
            let geometry = self.bond_geometry(g);
            let mut he = crate::model::help_parameter::HelpParameter::new(false);
            crate::construct::ellipse::parameter_end_help_point(data, end == 0, &mut he, &globals);
            let line = crate::construct::geometry::BondGeometry::new(
                crate::model::kinds::GeometryKind::LINE,
                crate::model::geometry::GeometryValue::Line {
                    point: Vec2::ZERO,
                    direction: Vec2::new(unit.y, -unit.x),
                },
            );
            let input = he;
            let mut hl = crate::measure::dimension_points::HelpVector::default();
            crate::construct::ellipse::ellipse_line_turning_point(&geometry, &input, &line, &mut he, &mut hl, &globals);
            let point = crate::construct::ellipse::help_parameter_point(&geometry, &he, &view);
            return Some((point, Vec2::ZERO, 1));
        }
        let point = self
            .circle_end_help_point(h)
            .expect("an end with a help point gives its point");
        Some((point, Vec2::ZERO, 1))
    }

    /// `DCM2_directed_distance_constructor::create_fixed_direction_line(h1, h2, v, depth)` (0x3bb460): the fixed
    /// internal line F. O(1).
    ///
    /// 1. Let r be the linear resolution (manager globals +88) and o = (1335.4218563·r, r·(−2784.83974663)). If
    ///    |h1 − h2| ≤ r (`jbe`), the point q is h1 + o. Else q = 0.331·h1 + 0.669·h2.
    /// 2. The direction e is v with a dd alignment, else (u.y, −u.x) of the direction u (+96).
    /// 3. If r > |q × e| (the cross product `operator*`, 0xb5f1a0), q becomes o.
    /// 4. `DCM2_new_internal_line(e, q, depth, unknown_list)` ([`Self::new_internal_line`]), slot 86 (`fix`), the
    ///    push onto the g stack, and 1 more in the fixed count (global data +0).
    fn create_fixed_direction_line(
        &mut self,
        c: &mut Constructor,
        h1: Vec2,
        h2: Vec2,
        v: Vec2,
        depth: i32,
    ) -> Id<GNode> {
        let r = self.globals.resolutions.linear;
        let offset = Vec2::new(OFFSET_X * r, r * OFFSET_Y);
        let point = if jbe((h1 - h2).length(), r) {
            h1 + offset
        } else {
            h1 * FIRST_WEIGHT + h2 * SECOND_WEIGHT
        };
        let direction = if c.alignment == 0 {
            Vec2::new(c.direction.y, -c.direction.x)
        } else {
            v
        };
        let point = if jbe(r, point.cross(direction).abs()) {
            point
        } else {
            offset
        };
        let line = self.new_internal_line(direction, point, depth, c.unknown);
        self.set_fixed_state(line, FixedState::FIXED, 0);
        c.g_stack.push(line);
        self.partitions[c.p].global_data.fixed += 1;
        line
    }

    /// `DCM2_directed_distance_constructor::create_angular_construction(F)` (0x3bae90): null if g1 or g2 is not a
    /// point, or if g1 has no set (`my_set(true)`). O(1).
    ///
    /// # Panics
    ///
    /// For two points of one set: the measured distance, `DCM2_new_internal_pp_line`, and the PARALLEL come with
    /// task B.4 (part p).
    fn create_angular_construction(&self, c: &Constructor, _line: Id<GNode>) {
        let set = self.my_set(c.g1);
        let points = self.geometry(c.g1).kind == GeometryKind::POINT && self.geometry(c.g2).kind == GeometryKind::POINT;
        if points && set.is_some() {
            not_ported(
                "create_angular_construction of two points of a set",
                0x3b_ae90,
                "B.4 (part p)",
            );
        }
    }

    /// `DCM2_directed_distance_constructor::new_dir_dist_line(q, e, depth, a4, a5)` (0x3bbb80): a free internal line
    /// through q with the direction e. O(1).
    ///
    /// The steps are the steps of `DCM2_new_internal_line` ([`Self::new_internal_line`]): the `DCM2_line(q, e)`
    /// constructor, the g node constructor (a6 = 1) at the head of `unknown_list`, `DCM2_g_node::initialise`, and
    /// the depth (+272). Then the object `DCM2_ig_dir_dist_line` {original d node, a4, a5} at +336 and
    /// `store_in_cache`. The byte +138 of the constructor (a jiggle of q with `DCM2_rand`) is clear on the ported
    /// path.
    fn new_dir_dist_line(
        &mut self,
        c: &Constructor,
        point: Vec2,
        direction: Vec2,
        depth: i32,
        first: bool,
        second: bool,
    ) -> Id<GNode> {
        let line = self.new_internal_line(direction, point, depth, c.unknown);
        self.g_nodes[line].dir_dist_line = Some(DirDistLine {
            d_node: c.d,
            first,
            second,
        });
        line
    }

    /// `DCM2_ig_dir_dist_line::update_geometry(G)` (0x661b40): the object at +336 of the line `g` of a directed
    /// distance moves the line to its end. O(1).
    ///
    /// 1. The end is the g node of the first bond of the original DISTANCE (+8 of the object) if the byte +16 is set,
    ///    else of the second bond. If that end has a p node for the original (`DCM2_g_node::parameter_node`) that is
    ///    fixed (+248 is 0), the line does not change.
    /// 2. `DCM2_d_node::directed_distance` (0x408630) of the original gives the type and u. The type 1 gives the
    ///    direction e = (u.y, −u.x). The record direction does not get a normalisation here.
    /// 3. If bit 5 of the flag word +488 is clear on the two ends, `dm_directed_help_vectors(u, G1, G2)` gives h1 and
    ///    h2. The base point is h1 for the byte +16, else h2. With the byte +17, e becomes −e.
    /// 4. `DCM2_line::set_fbase_point` and `set_fdirection` (0x5bd500 and 0x5bd860, slots 206 and 207 of an internal
    ///    `DCM2_line`) write the two vectors with no normalisation.
    ///
    /// # Panics
    ///
    /// For the types 2 and 3 (a reference line, from [`Self::d_directed_distance`]), and as
    /// [`Self::directed_help_vectors`].
    pub fn update_dir_dist_line(&mut self, g: Id<GNode>, object: DirDistLine) {
        let d = object.d_node;
        let [h1, h2] = self.d_nodes[d].bonds;
        let end = self.bonds[if object.first { h1 } else { h2 }].g_node;
        if self
            .g_parameter_node(end, d)
            .is_some_and(|p| self.p_nodes.nodes[p].fixed == FixedState::FIXED)
        {
            return;
        }
        let (kind, u) = self.d_directed_distance(d);
        let (u, e) = if kind == FIXED_DIRECTION {
            (u, Vec2::new(u.y, -u.x))
        } else {
            (Vec2::ZERO, Vec2::ZERO)
        };
        let mask = super::drag_circle::G_NO_CONCENTRIC_UPDATE;
        let [g1, g2] = [h1, h2].map(|h| self.bonds[h].g_node);
        if (self.g_nodes[g1].flags | self.g_nodes[g2].flags) & mask != 0 {
            return;
        }
        let (_, v1, v2) = self.directed_help_vectors(d, u);
        let point = if object.first { v1 } else { v2 };
        let direction = if object.second { -e } else { e };
        self.geometry_mut(g).cached = Some(GeometryValue::Line { point, direction });
    }

    /// `DCM2_directed_distance_constructor::construct_directed_constraints(L1, L2, F, a4, s1, s2, h1, h2)`
    /// (0x3bce50). O(b).
    ///
    /// 1. [`Self::add_directed_constraints`] with `a4`, s1, and s2 gives the node R: the directed d node with the dd
    ///    alignment 0, else the
    ///    third star d node of [`Self::add_pattern_constraints`]. R gets bit 29 of the flag word (+120) of the
    ///    original data (`NOT_NEGATIVE`).
    /// 2. With the dd alignment 0, the half spaces +92 and +96 of R get the half spaces of
    ///    [`Self::external_half_spaces`], and then `DCM2_dynamic_root_update` ([`Self::d_dynamic_root_update`]).
    /// 3. With a dd alignment, `external_half_spaces` runs, but its results go to no node: a half space that is not 0
    ///    only gives a call of slot 40 of R, which reads the data. Then `DCM2_dynamic_root_update(R)`, and slot 58 of
    ///    the original (`prune(14)`) if the byte +136 (`use_t_nodes`) is clear.
    ///
    /// Measured with `gdb` in `x2_comsol_pattern` (the dd alignment 1): R is the third star d node, its root update
    /// changes nothing (the type bit 0x2000 of the star is a bit of 0xA703800), and the original gets the status 14.
    fn construct_directed_constraints(
        &mut self,
        c: &mut Constructor,
        lines: [Id<GNode>; 2],
        fixed: Id<GNode>,
        aligned: bool,
        supports: [Option<Id<DNode>>; 2],
        vectors: (Vec2, Vec2),
    ) -> Id<DNode> {
        let result = self.add_directed_constraints(c, lines, fixed, aligned, supports);
        let sign = self.d_nodes[c.d].data.flags & flags::NOT_NEGATIVE;
        let data = &mut self.d_nodes[result].data;
        data.flags = (data.flags & !flags::NOT_NEGATIVE) | sign;
        let half_spaces = self.external_half_spaces(c, vectors);
        if c.alignment == 0 {
            self.d_nodes[result].data.half_spaces = half_spaces;
            self.d_dynamic_root_update(result);
            return result;
        }
        self.d_dynamic_root_update(result);
        if !self.use_t_nodes(c.p) {
            self.prune_with_base_slot(c.d);
        }
        result
    }

    /// Slot 58 of a plain d node with the status 14: `DCM2_d_node::prune(14)` (0x4145f0). With no helper object
    /// (+288) and no t node, that function is `prune_without_t_nodes` (0x4144f0): the status 14 and two passive
    /// bonds. The directed d node and the original DISTANCE have the base slot ([`DIRECTED_D_OVERRIDES`]). O(1), plus
    /// the moves of the bonds.
    ///
    /// # Panics
    ///
    /// For a d node with a helper object (slot 13 of the helper): task B.4 (part p).
    fn prune_with_base_slot(&mut self, d: Id<DNode>) {
        if self.d_nodes[d].equal.is_some() {
            not_ported(
                "DCM2_d_node::prune of a directed distance with a helper object (+288)",
                0x41_45f0,
                "B.4 (part p)",
            );
        }
        let _ = self.prune_without_t_nodes(d, NodeStatus::Pruned);
    }

    /// `DCM2_directed_distance_constructor::external_half_spaces(h1, h2, L1, L2, &a, &b)` (0x3bb1d0): the half
    /// spaces (+92 and +96) of the original data. If `half_space_set` (0x407c20) is false, the function returns
    /// them. O(1).
    ///
    /// # Panics
    ///
    /// For a half space that is set: the tangent directions and `DCM2_help_lines_aligned` come with task B.4
    /// (part p).
    fn external_half_spaces(&self, c: &Constructor, _vectors: (Vec2, Vec2)) -> [i32; 2] {
        let half_spaces = self.d_nodes[c.d].data.half_spaces;
        if half_spaces != [0, 0] {
            not_ported("external_half_spaces with a half space", 0x3b_b1d0, "B.4 (part p)");
        }
        half_spaces
    }

    /// `DCM2_directed_distance_constructor::add_directed_constraints(L1, L2, F, a4, s1, s2)` (0x3bc450). O(b).
    ///
    /// 1. [`Self::update_line`] of L1 with the first bond and g1, and of L2 with the second bond and g2. Slot 244
    ///    gives no external equal d node, and the byte +136 (`use_t_nodes`) is clear.
    /// 2. The directed d node ([`Self::new_directed_d_node`]), then slot 39 (`just_constructed`).
    /// 3. With the dd alignment 0: slot 253 (`add_implied_parallel(list, true, &p, +137, NOT_SPECIFIED, false)`)
    ///    makes the PARALLEL p between L1 and L2, and p goes onto the d stack. The byte +137 is the argument `a7` of
    ///    the constructor, which `prepare_for_resolve` gives as 1.
    /// 4. With no s1: the support d node (L1, g1) ([`Self::new_directed_support_d_node`]), slot 39, slot 51
    ///    (`initialise(0, +137, 0)`), and the d stack. Then s1 goes into +320 of the directed d node. Then the same for
    ///    s2, (L2, g2), and +328. An existing support (the d node of an existing line through the end, from
    ///    [`Self::constrain_to_existing_line`]) does not go onto the d stack.
    /// 5. Slot 51 of the directed d node: `DCM2_directed_d_node::initialise` (0x414ae0) is the base initialise. It
    ///    then copies bit 0 of +228 of the original, but only that function sets the bit, thus the bit is clear.
    /// 6. With `a4`: slot 3 (`implied_alignment_from_fixed`, 0x3ba1c0) gives 0. Then `make_constraint(F, L1, +124,
    ///    list, 0, true)` (0x6003f0, [`Self::make_aligned_constraint`]) goes onto the d stack. L2 replaces L1 only if
    ///    `update_line` of L1 was true and g1 is `unmovable`.
    /// 7. With a dd alignment that is not 0, the tail jump to slot 2 (`constrain_dd_alignment(L1, L2, F, directed,
    ///    s1, s2)`, [`Self::constrain_dd_alignment`]) gives the result, and step 8 does not occur.
    /// 8. `DCM2_v_node::variable_g` of the original is null. The result is the directed d node.
    ///
    /// Measured with `gdb` in `x2_comsol_pattern` (the dd alignment 1): step 3 does not occur, slot 3 is 0x3ba1c0 and
    /// gives 0, the constraint of step 6 is a PERPENDICULAR, and slot 2 is 0x3be880.
    ///
    /// # Panics
    ///
    /// For a variable of the original (`replace_variable_v`), and for no implied PARALLEL: task B.4 (part p). Also as
    /// the called functions.
    fn add_directed_constraints(
        &mut self,
        c: &mut Constructor,
        lines: [Id<GNode>; 2],
        fixed: Id<GNode>,
        aligned: bool,
        existing: [Option<Id<DNode>>; 2],
    ) -> Id<DNode> {
        let [h1, h2] = self.d_nodes[c.d].bonds;
        let [l1, l2] = lines;
        let updated = [self.update_line(h1), self.update_line(h2)];
        let directed = self.new_directed_d_node(lines, c.d, c.list);
        self.just_constructed(directed);
        if c.alignment == 0 {
            let Some(parallel) = self.add_implied_parallel_with(directed, c.list, true, true) else {
                not_ported(
                    "add_directed_constraints with no implied PARALLEL",
                    0x3b_c450,
                    "B.4 (part p)",
                );
            };
            c.d_stack.push(parallel);
        }
        for (k, (line, g)) in [(l1, c.g1), (l2, c.g2)].into_iter().enumerate() {
            let s = existing[k].unwrap_or_else(|| {
                let s = self.new_directed_support_d_node(line, g, c.d, c.list);
                self.just_constructed(s);
                self.initialise_new_d_node(s);
                c.d_stack.push(s);
                s
            });
            if let Some(DirectedClass::Directed { supports: slots, .. }) = &mut self.d_nodes[directed].directed_class {
                slots[k] = Some(s);
            }
        }
        self.initialise_new_d_node(directed);
        if aligned {
            let end = if updated[0] {
                not_ported(
                    "unmovable (slot 94) in add_directed_constraints",
                    0x3b_c450,
                    "B.4 (part p)",
                )
            } else {
                l1
            };
            let parallel = self.make_aligned_constraint(fixed, end, c.parallel_kind, c.list, 0);
            c.d_stack.push(parallel);
        }
        if c.alignment != 0 {
            return self.constrain_dd_alignment(c, lines, fixed, directed);
        }
        if self.dimension_has_variable(c.d) {
            not_ported(
                "replace_variable_v of the original in add_directed_constraints",
                0x3b_c450,
                "B.4 (part p)",
            );
        }
        directed
    }

    /// `DCM2_directed_distance_constructor::constrain_dd_alignment(L1, L2, F, directed, p, s)` (slot 2, 0x3be880): the
    /// tail jump of [`Self::add_directed_constraints`] (0x3bc704) for a dd alignment that is not 0, after the PARALLEL
    /// of F and L1. O(1).
    ///
    /// 1. If the object +128 of the constructor (null in the port) is not null, or if option 10440
    ///    (`FDIRECTED_DISTANCE_MODE`) is on: the data of the directed d node gets +92 = 1 and +96 = 2, and the
    ///    variable of the original gets `replace_variable_v` with the directed d node.
    /// 2. Else: slot 58 of the directed d node with 14 (the base `prune`, [`Self::prune_with_base_slot`]), then
    ///    `add_pattern_constraints(L1, L2, F, s1, s2)` ([`Self::add_pattern_constraints`]), which gives the result.
    ///
    /// Measured with `gdb` in `x2_comsol_pattern`: COMSOL sets option 10440 to 0, and +128 is null. Thus each of the
    /// 18 calls in the solves 6 to 10 goes to step 2, the first two for the directed d nodes c265 and c275 at step
    /// 1219. After step 2 the directed d node has the internal status 14 and two passive bonds.
    ///
    /// # Panics
    ///
    /// For step 1, which is not measured: task B.4 (part p). Also as the called functions.
    fn constrain_dd_alignment(
        &mut self,
        c: &mut Constructor,
        lines: [Id<GNode>; 2],
        fixed: Id<GNode>,
        directed: Id<DNode>,
    ) -> Id<DNode> {
        if self.globals.options.flag(crate::options::keys::DIRECTED_DISTANCE_MODE) {
            not_ported(
                "constrain_dd_alignment (slot 2) with option 10440 on",
                0x3b_e880,
                "B.4 (part p)",
            );
        }
        self.prune_with_base_slot(directed);
        self.add_pattern_constraints(c, lines, fixed)
    }

    /// `DCM2_directed_distance_constructor::update_line(L, h, g)` (0x3baab0): `true` if the bond `h` has a fixed
    /// parameter value (`DCM2_h_node::fixed_parameter_value`, 0x85a8f0). With no t node, that function reads the p
    /// node of the end for the d node (`DCM2_g_node::parameter_node`): no p node, or a p node with a fixed state
    /// (+248) other than 0 (`FIXED`), gives `false`, which leaves the line. O(1).
    ///
    /// # Panics
    ///
    /// For a partition with t nodes (the t node of the bond, +80), and for a fixed p node (slot 197 of the d node,
    /// the geometry slot 61, and the new base point and direction of the line): task B.4 (part p).
    fn update_line(&self, h: Id<super::nodes::Bond>) -> bool {
        let g = self.bonds[h].g_node;
        self.stop_with_t_nodes(
            self.partition_of(g),
            "DCM2_h_node::fixed_parameter_value in update_line",
            0x85_a8f0,
        );
        let Some(p) = self.parameter_node_of_bond(g, h) else {
            return false;
        };
        if self.p_nodes.nodes[p].fixed != FixedState::FIXED {
            return false;
        }
        not_ported(
            "fixed_parameter_value of a fixed p node in update_line",
            0x3b_aab0,
            "B.4 (part p)",
        );
    }

    /// The `DCM2_directed_d_node(L1, L2, d, list)` constructor (0x413ff0) with its `construct(L1, L2, d)`
    /// (0x413c20). O(b) for the prune of the original.
    ///
    /// 1. The v node constructor at the head of `list` with the next creation number, the two bonds, and
    ///    `make_dimension_data` (`construct_plain_d_node` of the module `partition::between_fixed`).
    /// 2. The new data: a `DCM2_dimension(0, value, rigidity)` of the original data as the internal source, the
    ///    `DCM2_dimension_data` constructor with no application pointer, `just_constructed`, `initialise`, and
    ///    `set_value` with the value of the original.
    /// 3. With no t node and no external equal d node, slot 58 of the original (`prune(PRUNED)`,
    ///    `prune_without_t_nodes`, 0x4144f0). Then slot 29 (`set_status`) of the original with 11
    ///    (`NOT_CONSISTENT_PENDING | NOT_RESOLVABLE`, thus `RESOLVED`).
    /// 4. +272 of the original becomes the new node. The bits 0 and 1 of +300 of the original go to the new node:
    ///    only the profile code writes +300, thus the bits are clear.
    pub fn new_directed_d_node(&mut self, lines: [Id<GNode>; 2], d: Id<DNode>, list: Id<NodeList<DNode>>) -> Id<DNode> {
        let [l1, l2] = lines;
        let directed = self.construct_plain_d_node(l1, l2, ConstraintKind::DISTANCE, list);
        let original = &self.d_nodes[d].data;
        let (value, rigidity) = (original.value(), original.rigidity);
        let kinds = (self.geometry(l1).kind, self.geometry(l2).kind);
        let mut data = DimensionData::new(
            ConstraintKind::DISTANCE,
            false,
            value,
            rigidity,
            Some(value),
            Some(kinds),
        );
        self.constructor_sign(&mut data, value);
        data.initialise_roots(true);
        data.set_value(value);
        let node = &mut self.d_nodes[directed];
        node.data = data;
        node.directed_class = Some(DirectedClass::Directed {
            original: d,
            supports: [None, None],
            readout: None,
        });
        let p = self.partition_of_d(d);
        if !self.use_t_nodes(p) {
            self.prune_without_t_nodes(d, NodeStatus::Pruned);
        }
        self.set_d_status(d, NodeStatus::Resolved as i32);
        self.d_nodes[d].directed_class = Some(DirectedClass::Original { directed });
        directed
    }

    /// The `DCM2_directed_support_d_node(L, g, directed, list)` constructor (0x40d5d0): a COINCIDENT between the line L
    /// and a point g, else a TANGENT between L and g. O(1).
    ///
    /// The v node constructor at the head of `list`, the two bonds, and `make_dimension_data`
    /// (`construct_plain_d_node`). +312 is the original DISTANCE. The new data has an internal source, then
    /// `initialise`. The type (+236) is the type of the data. The internal source:
    ///
    /// - A point g (the type 0): `DCM2_dimension(6, 0.0, NON_RIGID)`.
    /// - Else, if `help_point_available(g)` (0x386220) of the data of the original (a type of the mask 0x3C107C and a
    ///   help point at the end of the original with the geometry of g): a `DCM2_help_point_dimension(7)` with a new
    ///   help point of g (`DCM2_new_help_point(g, false)`). The help point of the end of the original on g
    ///   (`enquire_help_point(first)`, with `first` for g at end 0 of the original) gives it: a help vector gets
    ///   `DCM2_gm_projected_point` of its `vector(true)` onto g (slot 7), and a help parameter gets a copy (slot 6).
    ///   Slot 14 (`set_help_point_1`) puts the help point on g, thus the help point of the data is at end 1, and the
    ///   data constructor has the mode 2.
    /// - Else `DCM2_dimension(7, 0.0, NON_RIGID)`.
    ///
    /// # Panics
    ///
    /// For an end of the original on g that `matches_fp` does not find, and for the panics of the projection.
    pub fn new_directed_support_d_node(
        &mut self,
        line: Id<GNode>,
        g: Id<GNode>,
        original: Id<DNode>,
        list: Id<NodeList<DNode>>,
    ) -> Id<DNode> {
        let point = self.geometry(g).kind == GeometryKind::POINT;
        let help = if point {
            None
        } else {
            self.directed_support_help(g, original)
        };
        let support = self.construct_plain_d_node(line, g, ConstraintKind::DISTANCE, list);
        let kinds = (self.geometry(line).kind, self.geometry(g).kind);
        let kind = if point {
            ConstraintKind::COINCIDENT
        } else {
            ConstraintKind::TANGENT
        };
        let mut data = DimensionData::new(kind, false, 0.0, 0, Some(0.0), Some(kinds));
        self.constructor_sign(&mut data, 0.0);
        data.initialise_roots(true);
        match help {
            Some(SupportHelp::Vector(v)) => {
                let mut source = crate::model::help_vector::VectorEnd::new(kinds.1)
                    .expect("a geometry with a help vector of the original has a help vector");
                source.new_vector(v);
                data.help_points[1] = true;
                data.vectors[1] = crate::model::help_vector::VectorEnd::new(kinds.1);
                data.vector_source[1] = Some(source);
            }
            Some(SupportHelp::Parameter(h)) => {
                let mut end = crate::model::help_parameter::ParameterEnd::new(false);
                end.help = h;
                data.help_points[1] = true;
                data.parameters[1] = Some(end);
                data.help_point_source[1] = Some(h);
            }
            None => {}
        }
        let node = &mut self.d_nodes[support];
        node.data = data;
        node.kind = kind;
        node.directed_class = Some(DirectedClass::Support { original });
        support
    }

    /// The help point of the support of the directed distance `original` on the geometry g that is not a point, in
    /// `DCM2_directed_support_d_node` (0x40d5d0): `None` if `help_point_available(g)` of the data of `original` is
    /// `false`. O(1), plus the projection.
    fn directed_support_help(&self, g: Id<GNode>, original: Id<DNode>) -> Option<SupportHelp> {
        let kind = self.geometry(g).kind;
        let in_mask = u32::try_from(kind.0).is_ok_and(|t| t <= 21 && SUPPORT_HELP_TYPES >> t & 1 != 0);
        if !in_mask {
            return None;
        }
        let data = &self.d_nodes[original].data;
        let ends = self.d_nodes[original].bonds.map(|h| self.bonds[h].g_node);
        let geometry = self.g_nodes[g].geometry;
        let end = ends
            .iter()
            .position(|&e| self.matches_fp(self.g_nodes[e].geometry, geometry))
            .expect("the geometry of a support of a directed distance is at an end of the original");
        if !data.help_points[end] {
            return None;
        }
        // `enquire_help_point(first)` with `first` for g at end 0 of the original: the end of g.
        let first = ends[0] == g;
        let end = usize::from(!first);
        if let Some(vector) = &data.vectors[end] {
            let v = vector.vector(self.globals.apply_state, true);
            let globals = self.bond_globals();
            let (p, _) = crate::measure::dimension_points::gm_projected_point(v, &self.bond_geometry(g), &globals);
            return Some(SupportHelp::Vector(p));
        }
        let Some(parameter) = data.parameters[end] else {
            panic!("the help point of the end of the original of a support of a directed distance (0x40d5d0) is null")
        };
        let mut h = crate::model::help_parameter::HelpParameter::new(false);
        h.new_value(&parameter.help, self.globals.apply_state);
        Some(SupportHelp::Parameter(h))
    }

    /// The sign bit of the `DCM2_dimension_data` constructor (0x383d00) for two geometries that are not a pgm loop
    /// (geometry slot 33 of a point and of a line is the base `pgm_loop_parametric`): the flag word (+120) gets
    /// bit 29 (`NOT_NEGATIVE`). Then, with an internal dimension, the bit goes again if −r > the value (`ja`), for the
    /// linear resolution r (manager globals +88). [`DimensionData::new`] writes the bit with the resolution 0.0, thus
    /// this function gives the test with the resolution of the manager (the same as
    /// [`DimensionData::new_with_resolution`]). O(1).
    fn constructor_sign(&self, data: &mut DimensionData, value: f64) {
        data.flags |= flags::NOT_NEGATIVE;
        if -self.globals.resolutions.linear > value {
            data.flags &= !flags::NOT_NEGATIVE;
        }
    }

    /// `DCM2_d_node::directed() const` (slot 166, +1328): `true` only for a `DCM2_directed_d_node` (0x3fe3a0). The
    /// base (vtable 0xdb7590) gives `false`. Slot 82 is a different test: `renormalised`, which gives `false` also for
    /// a directed d node (`d_directed` of the module `numeric::last_chance`). O(1).
    #[must_use]
    pub fn d_is_directed(&self, d: Id<DNode>) -> bool {
        matches!(self.d_nodes[d].directed_class, Some(DirectedClass::Directed { .. }))
    }

    /// The directed d node of a d node: +272 of the original DISTANCE, or `None`. O(1).
    #[must_use]
    pub fn directed_d_node_of(&self, d: Id<DNode>) -> Option<Id<DNode>> {
        match self.d_nodes[d].directed_class {
            Some(DirectedClass::Original { directed }) => Some(directed),
            _ => None,
        }
    }
}

mod pattern;
mod solve;
pub use pattern::DIRECTED_R_OVERRIDES;
pub use solve::{DIRECTED_D_OVERRIDES, SUPPORT_D_OVERRIDES};

#[cfg(test)]
mod tests;
