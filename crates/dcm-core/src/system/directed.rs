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
    /// For an external equal d node (the type 38): task B.4. Also as [`Self::prepare_distance_for_resolve`].
    pub fn process_directed_distances_of(&mut self, list: Id<NodeList<DNode>>) -> bool {
        let mut acted = false;
        for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
            let node = &self.d_nodes[d];
            if self.bonds[node.bonds[0]].passive {
                continue;
            }
            if node.kind == ConstraintKind::EQUAL {
                not_ported(
                    "slot 244 (external_equal_d_node) in process_directed_distances",
                    0x3b_a4b0,
                    "B.4",
                );
            }
            if self.d_directed_distance(d).0 == 0 {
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
        let (h1, h2) = self.directed_help_vectors(c.d, c.direction);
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
        if fixed.is_some() {
            self.constrain_to_existing_line(c, line, c.g1, h1);
            self.constrain_to_existing_line(c, line, c.g2, h2);
        }
        let directed = self.construct_directed_constraints(c, [l1, l2], line, (h1, h2));
        c.d_stack.push(directed);
    }

    /// `DCM2_directed_distance_constructor::constrain_to_existing_line(L, F, g, h, &s, &a4)` (0x3bb700): an existing
    /// line through the end g can replace the support of the new line L. O(b) in the bonds of g.
    ///
    /// [`Self::directed_line_through`] of g with F, h, and the type +124 gives a line M and its d node s with g. With
    /// no line, the function does nothing (the scenarios reach only this path). From reading only, with a line M:
    /// `make_constraint(L, M, COINCIDENT, list, null, false, null, +137, NOT_SPECIFIED, 3, false)` (0x5f0ff0), `a4`
    /// becomes `false`, slot 253 of the COINCIDENT (`add_implied_parallel(list, true, &p, +137, 0, 0)`), slot 5
    /// (`stack_non_construction`, 0x3ba3c0, a push onto the d stack +1200) of p if slot 253 is true, and then slot 5
    /// of the COINCIDENT. The out value s goes to `add_directed_constraints`, which uses it as a support.
    ///
    /// Measured with `gdb` in `x2_xy_distances`: the four calls (two for each directed distance) give no line. Slot 5
    /// of the vtable 0xd8ec70 is 0x3ba3c0.
    ///
    /// # Panics
    ///
    /// For an existing line: the COINCIDENT of `make_constraint` with the argument +137, the implied PARALLEL, and
    /// the existing supports of `add_directed_constraints` come with task B.4 (part q). Also as
    /// [`Self::directed_line_through`].
    fn constrain_to_existing_line(&self, c: &Constructor, fixed: Id<GNode>, g: Id<GNode>, h: Vec2) {
        if self.directed_line_through(g, fixed, h, c.parallel_kind).is_some() {
            not_ported(
                "constrain_to_existing_line with an existing line",
                0x3b_b700,
                "B.4 (part q)",
            );
        }
    }

    /// `DCM2_g_node::directed_line_through(F, h, &s, kind)` (0x5fd880) on the end g: an existing line M through h
    /// that is parallel (`kind` PARALLEL) or perpendicular (another `kind`) to F, and its d node s with g. O(b) in
    /// the bonds of g.
    ///
    /// The walk reads the active bonds of g from the head. A bond is a candidate if its partner M is a line and its d
    /// node s is a COINCIDENT (for a point g) or the type 7 (for another g). Then M must have L ≥ |q − h| (`comisd`
    /// with `ja`, thus a NaN passes) for the base point q of M (geometry slot 51, `line_base_point(true)`) and the
    /// linear resolution L (manager globals +88). Then `DCM2_geometries_parallel(M, F, L, A)` (0x5c00e0) or
    /// `DCM2_geometries_perpendicular(M, F, L, A)` (0x5c0160) with the angular resolution A (+96).
    ///
    /// Measured with `gdb` in `x2_xy_distances`: each candidate with a near base point fails the parallel test, thus
    /// the result is `None`.
    ///
    /// # Panics
    ///
    /// For a candidate that passes the two tests: the walk of `DCM2_collect_bonds_on_set` (0x26f300) with
    /// `DCM2_g_node_util::all_connected(M, data, null, true, true)` (0x60cc00) and the PARALLEL to F come with task
    /// B.4 (part q).
    fn directed_line_through(
        &self,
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
            if self.geometry(line).kind != GeometryKind::LINE || self.d_nodes[self.bonds[b].d_node].kind != wanted {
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
            if passes {
                not_ported(
                    "the walk of DCM2_collect_bonds_on_set in directed_line_through",
                    0x5f_d880,
                    "B.4 (part q)",
                );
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
    /// # Panics
    ///
    /// For the last commands 4 and 7 with model changes (the move transform, `set_move_transform` and slot 241):
    /// task B.4 (part p).
    fn find_fixed_line(&self, c: &Constructor, v: Vec2, kind: ConstraintKind, aligned: bool) -> Option<Id<GNode>> {
        if matches!(self.partitions[c.p].last_command, 4 | 7) {
            not_ported("the move transform of find_fixed_line", 0x3b_b980, "B.4 (part p)");
        }
        let view = self.bond_globals().view;
        let angular = self.globals.resolutions.angular;
        nodes_of(&self.g_nodes, &self.g_lists, c.unknown)
            .into_iter()
            .find(|&g| {
                if self.g_nodes[g].fixed != FixedState::FIXED || self.geometry(g).kind != GeometryKind::LINE {
                    return false;
                }
                if self.being_dragged_directly(g, false) {
                    return false;
                }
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
            })
    }

    /// `DCM2_dimension_data::dm_directed_help_vectors(u, G1, G2, &h1, &h2)` (0x391010) with
    /// `DCM2_dim_end::dm_directed_help_vectors` (0x390870) of each end. O(1).
    ///
    /// The direction gets `D3U_vec2::normalised` in the end function. A point end (type 0) gives one vector: its
    /// position (geometry slot 50, `point_value(true)`) with the count 1. With the count 1 at the two ends, the
    /// result is the two positions. `construct_fixed_direction` ignores the boolean result.
    ///
    /// # Panics
    ///
    /// For an end that is not a point (the circles, the ellipses, the curves, and the help points): task B.4
    /// (part p).
    fn directed_help_vectors(&self, d: Id<DNode>, _u: Vec2) -> (Vec2, Vec2) {
        let view = self.bond_globals().view;
        let [a, b] = self.d_nodes[d].bonds.map(|h| {
            let g = self.bonds[h].g_node;
            if self.geometry(g).kind != GeometryKind::POINT {
                not_ported(
                    "dm_directed_help_vectors of an end that is not a point",
                    0x39_0870,
                    "B.4 (part p)",
                );
            }
            self.bond_geometry(g).value(&view)
        });
        (a, b)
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

    /// `DCM2_directed_distance_constructor::construct_directed_constraints(L1, L2, F, a4, null, null, h1, h2)`
    /// (0x3bce50). O(b).
    ///
    /// 1. [`Self::add_directed_constraints`] gives the node R: the directed d node with the dd alignment 0, else the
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
        vectors: (Vec2, Vec2),
    ) -> Id<DNode> {
        let result = self.add_directed_constraints(c, lines, fixed);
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

    /// `DCM2_directed_distance_constructor::add_directed_constraints(L1, L2, F, true, null, null)` (0x3bc450). O(b).
    ///
    /// 1. [`Self::update_line`] of L1 with the first bond and g1, and of L2 with the second bond and g2. Slot 244
    ///    gives no external equal d node, and the byte +136 (`use_t_nodes`) is clear.
    /// 2. The directed d node ([`Self::new_directed_d_node`]), then slot 39 (`just_constructed`).
    /// 3. With the dd alignment 0: slot 253 (`add_implied_parallel(list, true, &p, true, NOT_SPECIFIED, false)`)
    ///    makes the PARALLEL p between L1 and L2, and p goes onto the d stack.
    /// 4. The support d node (L1, g1) ([`Self::new_directed_support_d_node`]), slot 39, slot 51 (`initialise(0, 1,
    ///    0)`), the d stack, and +320 of the directed d node. Then the same for (L2, g2) and +328.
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
    fn add_directed_constraints(&mut self, c: &mut Constructor, lines: [Id<GNode>; 2], fixed: Id<GNode>) -> Id<DNode> {
        let [h1, h2] = self.d_nodes[c.d].bonds;
        let [l1, l2] = lines;
        let updated = [self.update_line(h1), self.update_line(h2)];
        let directed = self.new_directed_d_node(lines, c.d, c.list);
        self.just_constructed(directed);
        if c.alignment == 0 {
            let Some(parallel) = self.add_implied_parallel_as(directed, c.list, true) else {
                not_ported(
                    "add_directed_constraints with no implied PARALLEL",
                    0x3b_c450,
                    "B.4 (part p)",
                );
            };
            c.d_stack.push(parallel);
        }
        let mut supports = [None, None];
        for (k, (line, g)) in [(l1, c.g1), (l2, c.g2)].into_iter().enumerate() {
            let s = self.new_directed_support_d_node(line, g, c.d, c.list);
            self.just_constructed(s);
            self.initialise_new_d_node(s);
            c.d_stack.push(s);
            supports[k] = Some(s);
            if let Some(DirectedClass::Directed { supports: slots, .. }) = &mut self.d_nodes[directed].directed_class {
                slots[k] = Some(s);
            }
        }
        self.initialise_new_d_node(directed);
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
        debug_assert_eq!(supports.map(|s| s.is_some()), [true, true]);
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
    /// node of the end for the d node (`DCM2_g_node::parameter_node`), and only a curve end has a p node. The
    /// result `false` leaves the line. O(1).
    ///
    /// # Panics
    ///
    /// For an end that is not a point (the p node, the geometry slot 61, and the new base point and direction of
    /// the line): task B.4 (part p).
    fn update_line(&self, h: Id<super::nodes::Bond>) -> bool {
        let g = self.bonds[h].g_node;
        if self.geometry(g).kind != GeometryKind::POINT {
            not_ported(
                "fixed_parameter_value of a curve end in update_line",
                0x3b_aab0,
                "B.4 (part p)",
            );
        }
        false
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

    /// The `DCM2_directed_support_d_node(L, g, directed, list)` constructor (0x40d5d0) for a point g: a COINCIDENT
    /// between the line L and g. O(1).
    ///
    /// The v node constructor at the head of `list`, the two bonds, and `make_dimension_data`
    /// (`construct_plain_d_node`). +312 is the original DISTANCE. The new data has a
    /// `DCM2_dimension(6, 0.0, NON_RIGID)` as the internal source, then `initialise`. The type (+236) is the type of
    /// the data.
    ///
    /// # Panics
    ///
    /// For an end that is not a point (the help point and the type 7): task B.4 (part p).
    pub fn new_directed_support_d_node(
        &mut self,
        line: Id<GNode>,
        g: Id<GNode>,
        original: Id<DNode>,
        list: Id<NodeList<DNode>>,
    ) -> Id<DNode> {
        if self.geometry(g).kind != GeometryKind::POINT {
            not_ported(
                "the help point of a support of a directed distance",
                0x40_d5d0,
                "B.4 (part p)",
            );
        }
        let support = self.construct_plain_d_node(line, g, ConstraintKind::DISTANCE, list);
        let kinds = (self.geometry(line).kind, self.geometry(g).kind);
        let mut data = DimensionData::new(ConstraintKind::COINCIDENT, false, 0.0, 0, Some(0.0), Some(kinds));
        self.constructor_sign(&mut data, 0.0);
        data.initialise_roots(true);
        let node = &mut self.d_nodes[support];
        node.data = data;
        node.kind = ConstraintKind::COINCIDENT;
        node.directed_class = Some(DirectedClass::Support { original });
        support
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
