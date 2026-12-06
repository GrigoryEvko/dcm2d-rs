//! EQUAL_DISTANCE (13): the equal size class and its internal distances (task B.4, part e).
//!
//! Slot 89 (`prepare_for_resolve`, 0x4664b0) of a `DCM2_equal_distance_d_node` (vptr 0xdc0668) makes one equal size
//! g node (`DCM2_equal_dist`, vptr 0xdc6680, the type `NUMBER` with one scalar freedom) and two internal DISTANCE d
//! nodes, one on g1 and g2 and one on g3 and g4. Each internal d node has an equal distance handler (+288) with a hes
//! node (`DCM2_hes_node`) in the list +528 of the equal size. Then the EQUAL_DISTANCE d node becomes passive with the
//! status 15. The value of the equal size is the target of the two internal distances.
//!
//! The slots of `DCM2_equal_dist` that the port reads, from the relocations of its vtable: 266, 267, and 270
//! (`DCM2_equal_dist::equal_dist`, 0x47f780, gives the node itself), 375 (`initialise_value`, 0x484440), 376
//! (`DCM2_equal_scalar::set_start_size`, 0x480070), 377 (`DCM2_equal_scalar::size`, 0x480350), and 194
//! (`DCM2_equal_dist::initialise`, 0x489070).

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::nodes::{DNode, FixedState, GNode, Geometry};
use super::type_classes::GComp;
use super::{Partition, System};
use crate::measure::residual::dm_measured_value;
use crate::model::arena::Id;
use crate::model::dimension::{DimensionData, flags};
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{Links, NodeList, move_to_list, nodes_of};
use crate::model::scalar_freedom;
use crate::model::vector_freedom::VectorFreedom;
use crate::model::view::{ApplyState, ViewModelMode, view_state};

/// The status that slot 89 writes into the EQUAL_DISTANCE d node (`set_status(15, 0)`).
const PASSIVE_STATUS: i32 = 15;
/// The node status `NOT_RESOLVABLE` (2) of `DCM2_equal_size::mark_unresolvable`
const NOT_RESOLVABLE: i32 = 2;
/// The bits that `DCM2_dimension_data::make_internal` (0x3846e0) clears in the flag word +120 for the types 0, 3, 8,
/// and 9.
const MAKE_INTERNAL_CLEAR: u32 = 0xDFFF_FFFD;
/// The bit that `make_internal` sets in the flag word +120 for the types 0, 3, 8, and 9.
const MAKE_INTERNAL_SET: u32 = 0x2000_0000;
/// The types of `make_internal` that do not change the flag word: the set bits of the mask −3082 (0xF3F6) for the
/// types 0 thru 11.
const MAKE_INTERNAL_KEEP: u64 = 0xF3F6;
/// The number of different ends of an equal size of two pairs with no shared end, in the guard of the prune.
const FOUR_ENDS: usize = 4;
/// The number of different ends of an equal size of two pairs with one shared end, in the guard of the prune.
const SHARED_ENDS: usize = 3;
/// The maximum number of equal sizes of a partition in the measured configurations of the guard of the prune.
const MEASURED_SIZES: usize = 5;
/// The number of hes nodes of an equal size after `merge_equal_size_classes` of two equal sizes of two pairs that
/// share one pair, in the guard of the prune.
const MERGED_HES: usize = 4;
/// The number of different pairs of the hes nodes of a merged equal size, in the guard of the prune.
const MERGED_PAIRS: usize = 3;
/// The minimum number of different ends of a merged equal size in the measured configurations of the guard.
const MERGED_ENDS_MIN: usize = 5;
/// The maximum number of different ends of a merged equal size in the measured configurations of the guard.
const MERGED_ENDS_MAX: usize = 6;
/// The number of different pairs of the hes nodes of an equal size after the merge of `imply_ed_case_5`
/// (0x8c4aa0), in the guard of the prune.
const RECTANGLE_PAIRS: usize = 4;
/// The number of different ends of an equal size after the merge of `imply_ed_case_5`, in the guard of the prune.
const RECTANGLE_ENDS: usize = 8;
/// The type bits of a geometry with a radius, which `DCM2_equal_distance_handler::effective_value` tests (0x46eeaf).
const RADIUS_BITS: u32 = 0x404;

/// The class of an equal size g node: the vtable that its constructor writes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EqualSizeKind {
    /// `DCM2_equal_dist` (constructor 0x483a60, vtable 0xdc6680): the equal size of an EQUAL_DISTANCE
    Dist,
    /// `DCM2_equal_dir` (constructor 0x485e10, vtable 0xdc8a80): the equal size of an EQUAL_DIRECTION (19). It has
    /// the fields of a `DCM2_equal_dist` and differs from it in the slots 174, 178, 194, 248, 259, 262, 263, 270, 335,
    /// 367, 368, 370, 374, 375, 378, 380, and 381.
    Dir,
    /// `DCM2_equal_cur` (constructor 0x485f00, vtable 0xdc9680): the equal size of an EQUAL_CURVATURE (20), with the
    /// fields of a `DCM2_equal_dir` and the slots 194, 375, 376, and 377 of `DCM2_equal_scalar`
    Cur,
    /// `DCM2_equal_cur_d` (constructor 0x486010, vtable 0xdca280): the equal size of an EQUAL_CURVATURE_DERIVATIVE
    /// (36), with the fields of a `DCM2_equal_dir` and the slots 194, 375, 376, and 377 of `DCM2_equal_scalar`
    CurD,
    /// `DCM2_external_equal_dist` (constructor 0x4be340, vtable 0xdce8e0): the size geometry of the application (the
    /// type 11, `DCM_DISTANCE_SIZE`). It is a `DCM2_equal_dist` with an application pointer and its own slots 45, 55,
    /// 57, 88, 141, 149, 150, 194, 195, 207, 244, 259, 375, 376, 377, and 379. Refer to the module `external_equal`
    External,
    /// `DCM2_equal_first` (constructor 0x4862b0, vtable 0xdcba50): the equal size of an EQUAL_FIRST_DERIVATIVE (21). It
    /// is a `DCM2_equal_der` (constructor 0x486100, vtable 0xdcae80) with its own slots 259 (`initialise_variable`,
    /// 0x4810d0), 276 (`equal_first`, the node itself), and 367 (`compute_size`, 0x480d00). The `DCM2_equal_der`
    /// slots are 88, 185, 194, 211, 212, 236, 239 thru 241, 243, 248, 278, 370, 374, and 375. Refer to
    /// [`EqualSize::vector`].
    First,
    /// `DCM2_equal_second` (constructor 0x486380, vtable 0xdcc620): the equal size of an EQUAL_SECOND_DERIVATIVE (22),
    /// a `DCM2_equal_der` with its own slots 259 (0x481110), 277 (`equal_second`), and 367 (0x480f50)
    Second,
    /// `DCM2_equal_para` (constructor 0x4847f0, 0xa78 bytes, vtable 0xdc7e80): the equal parameter of the p nodes of
    /// an EQUAL_PARAMETER d node, with one scalar freedom of the type 13 (`NUMBER`). It is a `DCM2_equal_scalar` with
    /// the byte +561 (0) and two stacks of 128 entries (+568 and +1624), and its own slots 185 (`compute`,
    /// 0x488070), 272 (`equal_para`), 371 (`mark_unresolvable`, 0x46ab00), and the resolve slots. Refer to the module
    /// `equal_para`.
    Para,
}

impl EqualSizeKind {
    /// `true` for the classes of the equal derivatives with one scalar freedom (`DCM2_equal_scalar`, slot 268 is not
    /// null): `DCM2_equal_dir`, `DCM2_equal_cur`, and `DCM2_equal_cur_d`. O(1).
    #[must_use]
    pub const fn derivative_scalar(self) -> bool {
        matches!(self, Self::Dir | Self::Cur | Self::CurD)
    }

    /// `true` for the classes of the equal derivatives with a vector freedom (`DCM2_equal_der`, slot 278 is not null):
    /// `DCM2_equal_first` and `DCM2_equal_second`. O(1).
    #[must_use]
    pub const fn derivative_vector(self) -> bool {
        matches!(self, Self::First | Self::Second)
    }
}

/// The fields of a `DCM2_equal_der` (0x570 bytes) after the fields of a `DCM2_equal_size`: the vector freedom (the
/// geometry +208, a `DCM2_vec_2d_freedom`) and the derivative +552.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct VectorSize {
    /// The vector freedom of the geometry +208
    pub freedom: VectorFreedom,
    /// The derivative +552 (two doubles): `set_deriv` (0x486260) and `set_start_deriv` (0x486290) write it, and
    /// `deriv` (0x486200) reads it with the byte +550 clear
    pub deriv: Vec2,
}

/// The data of an equal size g node: `DCM2_equal_size` (constructor 0x482a00) and `DCM2_equal_dist` (constructor
/// 0x483c40), +528 thru +561.
#[derive(Clone, Debug, PartialEq)]
pub struct EqualSize {
    /// The class of the node (its vtable)
    pub kind: EqualSizeKind,
    /// The size class (+544): the result of `DCM2_idimension_system::new_equal_size_class` (0x634ad0)
    pub class: i32,
    /// The d nodes of the hes nodes in the list +528 (`DCM2_hes_node`, 0x488b00), from the head. The constructor of
    /// a hes node puts it at the head of the list.
    pub hes: Vec<Id<DNode>>,
    /// The value of the scalar freedom (the geometry +208, `DCM2_scalar_freedom::set_value`)
    pub value: f64,
    /// The start value of the scalar freedom (`DCM2_scalar_freedom::set_start_value`)
    pub start_value: f64,
    /// The size (+552): `set_size` and `set_start_size` write it
    pub size: f64,
    /// The byte +560: `in_x2d_workflow` or `a_localised_solving_mode`. If it is set, `size` (slot 377) reads the
    /// scalar freedom, and else +552. For a `DCM2_equal_der` this is the byte +550: its constructor writes
    /// `a_localised_solving_mode`, and `deriv` (0x486200) reads the vector freedom if it is set.
    pub scalar_size: bool,
    /// The bytes +548 and +549: `mark_zero_valued_equal_sizes` (0x483470) writes `zero_value` and the mark that it
    /// is valid. `None` before the first write.
    pub zero: Option<bool>,
    /// The count +16 of the hes list +528: the active hes nodes, which are the first `active` entries of `hes`.
    /// `DCM2_ap_node::passify` (0x61da80) moves a hes node to the tail and decreases the count.
    pub active: usize,
    /// The dword +68 of each passive hes node: the plan sequence counter (+2524) of the system at its passify
    pub hes_sequence: Vec<(Id<DNode>, i32)>,
    /// The array +536 that the resolve branch of `move_equal_v_dependent` (0x489450) makes: the active hes nodes
    /// before the passify of the last one. `compute_size` (0x4803e0) measures its first d node.
    pub defining: Option<Vec<Id<DNode>>>,
    /// The five transforms of the scalar freedom (+64 thru +96): refer to [`crate::model::scalar_freedom`]. The start
    /// value is `start_value`. `value` is the value of the last `set_value`, and the value of a state is
    /// [`EqualSize::value_in`].
    pub transforms: [f64; 5],
    /// The byte +128 of the scalar freedom: the constructor (0x59a3b0) writes 1
    pub undo_for_dynamic: bool,
    /// The fields of a `DCM2_equal_der` ([`EqualSizeKind::derivative_vector`]), or `None` for an equal size with a
    /// scalar freedom. A `DCM2_equal_der` has no scalar freedom: the fields `value`, `start_value`, `size`, and
    /// `transforms` stay 0.
    pub vector: Option<VectorSize>,
    /// The temporary prune of a `DCM2_equal_para` (`prune_for_resolve`, 0x485030)
    pub prune: ParaPrune,
}

/// The fields of a `DCM2_equal_para` for `prune_for_resolve` (0x485030) and `unprune_for_resolve` (0x485680). Each
/// stack keeps its top at the end of the vector.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ParaPrune {
    /// The byte +561: `prune_for_resolve` resolved the equal parameter, and `unprune_for_resolve` did not undo it
    pub resolved: bool,
    /// The stack +1592: the d nodes of the active hes nodes that `prune_for_resolve` pruned
    pub values: Vec<Id<DNode>>,
    /// The stack +2648: the passive COINCIDENT d nodes that `find_connected` (0x484bf0) found
    pub coincidents: Vec<Id<DNode>>,
}

impl EqualSize {
    /// `DCM2_scalar_freedom::value(true)` (0x59a650) of the scalar freedom in the apply state `state`. O(1).
    #[must_use]
    pub fn value_in(&self, state: ApplyState) -> f64 {
        scalar_freedom::value(self.start_value, &self.transforms, state)
    }

    /// `DCM2_scalar_freedom::set_value(x, false)` (0x59a410) of the scalar freedom in the apply state `state`. `value`
    /// also gets x. O(1).
    pub fn set_value_in(&mut self, state: ApplyState, x: f64) {
        scalar_freedom::set_value(self.start_value, &mut self.transforms, state, x);
        self.value = x;
    }
}

/// The equal link of a d node: the fields of a `DCM2_equal_distance_d_node` after slot 89, or the equal distance
/// handler (+288) of an internal distance.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EqualLink {
    /// An EQUAL_DISTANCE d node after slot 89: the equal size (+336) and the internal d nodes of g1 and g2 (+344)
    /// and of g3 and g4 (+352)
    Owner {
        /// The equal size g node
        size: Id<GNode>,
        /// The two internal DISTANCE d nodes
        internal: [Id<DNode>; 2],
    },
    /// An internal DISTANCE d node: its `DCM2_equal_distance_handler` (0x46f120). `origin` is the handler +24
    /// (`make_equal`) and +40 (slot 89). The two are the EQUAL_DISTANCE d node.
    Handler {
        /// The equal size g node of the hes node (handler +16)
        size: Id<GNode>,
        /// The EQUAL_DISTANCE d node
        origin: Id<DNode>,
        /// The byte +32 of the handler: `DCM2_equal_dimension_handler::prune` (0x46e940) writes 1, and only the
        /// constructor (0x46f000) writes 0. `double_passive_allowed` (0x6752c0) reads it.
        pruned: bool,
    },
    /// An internal d node of the types 49, 51, 52, 53, or 54 of `make_equal_derivative` (0x45f670): its
    /// `DCM2_equal_derivative_handler` (constructor 0x470130, 0x30 bytes, vtable 0xdc2798) at +288.
    Derivative {
        /// The equal size g node of the hes node (handler +16)
        size: Id<GNode>,
        /// The `DCM2_equal_derivative_d_node` (handler +24, `make_equal`)
        origin: Id<DNode>,
        /// The bond of the equal derivative d node at the end of this d node (handler +40)
        end: Id<super::nodes::Bond>,
        /// The byte +64 of the hes node: 1 (aligned) after its constructor (0x486450). `construct` (0x45f8a0) writes
        /// 0 into the hes node of the second end if the measured side is clear. `DCM2_hes_node::my_deriv` (0x4865a0)
        /// and `my_size` (0x4864c0) read it.
        aligned: bool,
        /// The byte +32 of the handler: the constructor writes 0
        pruned: bool,
    },
    /// An internal PARAMETER_VALUE d node (46) of `DCM2_g_node::make_equal_parameter` (0x4692c0): its
    /// `DCM2_equal_parameter_handler` (0x30 bytes, vtable 0xdc28b8) at +288.
    Parameter {
        /// The equal parameter g node (`DCM2_equal_para`) of the hes node (handler +16)
        size: Id<GNode>,
        /// The EQUAL_PARAMETER d node (handler +24, `make_equal`), or `None` for the class of
        /// `DCM2_p_node_util::make_equal_para`
        origin: Option<Id<DNode>>,
        /// The p node of the handler (+40): `equal_para_pnode` gives it
        p_node: Id<super::p_node::PNode>,
        /// The byte +32 of the handler: the constructor writes 0
        pruned: bool,
    },
}

impl<F: Application> System<F> {
    /// `DCM2_idimension_system::process_equal_distance_constraints()` (0x4626d0): the walk of `dimension_list` and
    /// then of the auto-dimension list (+2912). The candidates of the auto-dimension are distances, angles, and radii,
    /// thus the walk of the second list changes nothing. O(d) in the d nodes. The result (an EQUAL_DISTANCE got slot
    /// 89) goes only to `debug_plot`.
    ///
    /// The walk of one list (`process_equal_distance_constraints(list, false)`, 0x4624a0), from the head:
    ///
    /// 1. A d node with a passive first bond (+52 is 1) does not change.
    /// 2. A d node with an external equal d node (slot 244) gets slot 89 (`prepare_for_resolve(true, 0, 0)`).
    /// 3. Else an EQUAL_DISTANCE d node gets slot 89 and goes onto a stack of `DCM2_flagged_nodes`.
    ///
    /// Then the stack gives each d node in the opposite sequence, and its equal size (slot 77) goes onto a second
    /// stack, once. At last the second stack gives each equal size in the opposite sequence, and slot 266 of the
    /// equal size (the node itself) gets slot 375 ([`Self::initialise_equal_dist_value`]).
    ///
    /// # Panics
    ///
    /// For the stops of slot 89 (refer also to `prepare_external_equal_for_resolve` in the module `external_equal`).
    pub fn process_equal_distance_constraints(&mut self, p: Id<Partition>) {
        let mut pushed = Vec::new();
        for d in nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].dimensions) {
            let node = &self.d_nodes[d];
            if self.bonds[node.bonds[0]].passive {
                continue;
            }
            if self.is_external_equal_d(d) {
                self.prepare_external_equal_for_resolve(d);
                continue;
            }
            if node.kind == ConstraintKind::EQUAL_DISTANCE {
                self.prepare_equal_distance_for_resolve(d, true);
                pushed.push(d);
            }
        }
        let mut sizes: Vec<Id<GNode>> = Vec::new();
        for &d in pushed.iter().rev() {
            let size = self.equal_size_of_d(d).expect("slot 89 gave the d node its equal size");
            if !sizes.contains(&size) {
                sizes.push(size);
            }
        }
        for &g in sizes.iter().rev() {
            self.initialise_equal_dist_value(g);
        }
    }

    /// `DCM2_d_node::equal_size()` (slot 77): the equal size of an EQUAL_DISTANCE d node (+336,
    /// `DCM2_equal_dimension_d_node::equal_size`, 0x2a2dd0), or of an internal distance (the handler, 0x401e80).
    /// `None` for each other d node. O(1).
    #[must_use]
    pub fn equal_size_of_d(&self, d: Id<DNode>) -> Option<Id<GNode>> {
        match self.d_nodes[d].equal? {
            EqualLink::Owner { size, .. }
            | EqualLink::Handler { size, .. }
            | EqualLink::Derivative { size, .. }
            | EqualLink::Parameter { size, .. } => Some(size),
        }
    }

    /// `DCM2_d_node::an_internal_equal_dimension()` (0x40b6e0): `true` for a d node with an equal handler (+288 is
    /// not null): an internal distance, an internal d node of an equal derivative, or an internal PARAMETER_VALUE of
    /// an equal parameter. O(1).
    #[must_use]
    pub fn an_internal_equal_dimension(&self, d: Id<DNode>) -> bool {
        matches!(
            self.d_nodes[d].equal,
            Some(EqualLink::Handler { .. } | EqualLink::Derivative { .. } | EqualLink::Parameter { .. })
        )
    }

    /// `DCM2_d_node::an_internal_equal_distance()`: `true` for a DISTANCE d node with an equal distance handler
    /// (+288). O(1).
    #[must_use]
    pub fn an_internal_equal_distance(&self, d: Id<DNode>) -> bool {
        let node = &self.d_nodes[d];
        node.kind == ConstraintKind::DISTANCE && matches!(node.equal, Some(EqualLink::Handler { .. }))
    }

    /// `DCM2_equal_distance_d_node::prepare_for_resolve(a1, null, null)` (slot 89, 0x4664b0). O(b) in the bonds of g1
    /// and g3 (`find_equal_size`).
    ///
    /// 1. `new_equal_size_class` (0x634ad0) adds 1 to the dword +2528 and gives the class.
    /// 2. The equal size: refer to [`Self::new_equal_dist`]. It goes to +336.
    /// 3. The dword +2508 (the identity count) increases by 1, and the identity class (+144) of the equal size gets
    ///    it. `prune_identity` in the same pre-process writes +2508 again.
    /// 4. [`Self::make_eqd_and_merge`] on g1 and g2 with the half spaces +92 and +96 of the dimension data. The
    ///    result goes to +336, and the internal d node to +344.
    /// 5. [`Self::make_eqd_and_merge`] on g3 (+312) and g4 (+320) with the half spaces of the internal dimension data
    ///    (+328): slot 319 (`half_space_3`) gives +92, and slot 320 (`half_space_4`) gives +96. The internal d node
    ///    goes to +352.
    /// 6. With `a1`, `collect_constraint_loops(0)` (0x316130). If it is true, a `DCM2_constraint_loop(this, name)` (0x317620)
    ///    of the two internal d nodes goes into the loop list of the partition (+256), then `loop_complete` (0x316910).
    ///    The port keeps the loop in `PlanState::equal_distance_loops`.
    /// 7. The handler +40 of each internal d node gets this d node. Then `make_passive` (0x4077b0) and slot 29
    ///    (`set_status(15, 0)`).
    ///
    /// # Panics
    ///
    /// If the d node has no g3, g4, or internal dimension data, and for the stops of [`Self::make_eqd_and_merge`].
    pub fn prepare_equal_distance_for_resolve(&mut self, d: Id<DNode>, a1: bool) {
        let p = self.partition_of_d(d);
        self.partitions[p].plan.equal_size_classes += 1;
        let class = self.partitions[p].plan.equal_size_classes;
        let size = self.new_equal_dist(p, class);
        self.mark_scalar_type_classes(p, size);
        self.partitions[p].plan.identity_count += 1;
        self.g_nodes[size].identity_class = self.partitions[p].plan.identity_count;
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let half = self.d_nodes[d].data.half_spaces;
        let (size, first) = self.make_eqd_and_merge(p, [g1, g2], half, size, d);
        let [Some(g3), Some(g4)] = self.d_nodes[d].extra else {
            panic!("an EQUAL_DISTANCE d node has g3 and g4 at +312 and +320");
        };
        let half = self.d_nodes[d]
            .internal
            .as_ref()
            .expect("an EQUAL_DISTANCE d node has its internal dimension data at +328")
            .half_spaces;
        let (size, second) = self.make_eqd_and_merge(p, [g3, g4], half, size, d);
        if a1 && self.collect_constraint_loops(p, 0) {
            self.partitions[p].plan.equal_distance_loops.push([first, second]);
        }
        self.d_nodes[d].equal = Some(EqualLink::Owner {
            size,
            internal: [first, second],
        });
        self.make_passive(d);
        self.set_d_status(d, PASSIVE_STATUS);
    }

    /// The constructor `DCM2_equal_dist(global data, globals, g2 globals, unknown_list, class)` (0x483c40) and slot
    /// 194 (`DCM2_equal_dist::initialise`, 0x489070). O(1).
    ///
    /// 1. The g node constructor (0x5e4ee0) with a new `DCM2_scalar_freedom` of the type 13 (`NUMBER`) puts the node
    ///    at the head of `unknown_list`.
    /// 2. `DCM2_equal_size`: +544 = the class, the word +548 = 0, a new hes list at +528, and `set_status(1, 0)`.
    /// 3. +552 = 0, and the byte +560 = `in_x2d_workflow` or `a_localised_solving_mode`. The two are false in the
    ///    port (option 1038100 and the localised solve are off).
    /// 4. `initialise`: slot 376 (`set_start_size(0.0)`), `set_value(0.0, 0)`, +552 = 0, +536 = 0, then
    ///    `DCM2_g_node::initialise` (0x5fa9b0). The types table has no type classes before `prune_overconstrained`,
    ///    thus `create_new_type_classes` does not run.
    pub fn new_equal_dist(&mut self, p: Id<Partition>, class: i32) -> Id<GNode> {
        self.new_equal_size(p, class, EqualSizeKind::Dist)
    }

    /// The constructor of an equal size of the class `kind` with one scalar freedom, and slot 194 (`initialise`), as
    /// [`Self::new_equal_dist`] describes. O(1).
    ///
    /// `DCM2_equal_dir(global data, globals, g2 globals, unknown_list, class)` (0x485e10) is the constructor of a
    /// `DCM2_equal_dist` with a different vtable. Its slot 194 (`DCM2_equal_scalar::initialise`, 0x488fb0) is slot
    /// 194 of a `DCM2_equal_dist` (0x489070) with no type class step.
    ///
    /// `DCM2_equal_first` (0x4862b0) and `DCM2_equal_second` (0x486380) are the constructor of a `DCM2_equal_der`
    /// (0x486100) with a new `DCM2_vec_2d_freedom` of the type 14 (`VECTOR`), +552 = (0, 0), and the byte +550 =
    /// `a_localised_solving_mode` (false in the port). Slot 194 (`DCM2_equal_der::initialise`, 0x489000): the start
    /// vector of the freedom and +552 get (0, 0), `set_value((0, 0), 0)`, +536 = 0, then `DCM2_g_node::initialise`.
    pub fn new_equal_size(&mut self, p: Id<Partition>, class: i32, kind: EqualSizeKind) -> Id<GNode> {
        let vector = kind.derivative_vector();
        let geometry_kind = if vector {
            GeometryKind::VECTOR
        } else {
            GeometryKind::NUMBER
        };
        let mut geometry = Geometry::new(geometry_kind, AppPtr::NULL, false);
        geometry.internal = true;
        let bonds = self.bond_lists.insert(NodeList::new());
        let g = self.insert_g_node(geometry, bonds);
        let unknown = self.partitions[p].unknown;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(unknown), None);
        self.g_nodes[g].equal_size = Some(Box::new(EqualSize {
            kind,
            class,
            hes: Vec::new(),
            value: 0.0,
            start_value: 0.0,
            size: 0.0,
            scalar_size: false,
            zero: None,
            active: 0,
            hes_sequence: Vec::new(),
            defining: None,
            transforms: [0.0; 5],
            undo_for_dynamic: true,
            vector: vector.then(VectorSize::default),
            prune: ParaPrune::default(),
        }));
        let state = self.globals.apply_state;
        if vector {
            self.equal_der_set_deriv(g, Vec2::ZERO);
        } else {
            self.equal_size_mut(g).set_value_in(state, 0.0);
        }
        self.initialise_g_node(p, g);
        g
    }

    /// `true` if slot 270 (`equal_dist`) of `g` is not null: a `DCM2_equal_dist` or a size of the application (its
    /// slot 270 is 0x47f780, the node itself). The equal sizes of the equal derivatives have the base function
    /// `DCM2_g_node::equal_dist` (0x277530), which gives null. O(1).
    #[must_use]
    pub fn is_equal_dist(&self, g: Id<GNode>) -> bool {
        self.g_nodes[g]
            .equal_size
            .as_deref()
            .is_some_and(|es| matches!(es.kind, EqualSizeKind::Dist | EqualSizeKind::External))
    }

    /// The fields of the `DCM2_equal_der` `g`. O(1).
    ///
    /// # Panics
    ///
    /// If `g` is not a `DCM2_equal_der`.
    #[must_use]
    pub fn equal_der(&self, g: Id<GNode>) -> &VectorSize {
        self.equal_size(g)
            .vector
            .as_ref()
            .expect("the equal size is a DCM2_equal_der (slot 278)")
    }

    /// The fields of the `DCM2_equal_der` `g`, for a change. O(1).
    ///
    /// # Panics
    ///
    /// If `g` is not a `DCM2_equal_der`.
    pub(crate) fn equal_der_mut(&mut self, g: Id<GNode>) -> &mut VectorSize {
        self.equal_size_mut(g)
            .vector
            .as_mut()
            .expect("the equal size is a DCM2_equal_der (slot 278)")
    }

    /// `DCM2_equal_der::deriv()` (0x486200) of the `DCM2_equal_der` `g`: +552 with the byte +550 clear, else the value of
    /// the vector freedom in the present state. O(1).
    ///
    /// # Panics
    ///
    /// If `g` is not a `DCM2_equal_der`.
    #[must_use]
    pub fn equal_der_deriv(&self, g: Id<GNode>) -> Vec2 {
        let v = self.equal_der(g);
        if self.equal_size(g).scalar_size {
            v.freedom.value(self.globals.apply_state)
        } else {
            v.deriv
        }
    }

    /// `DCM2_equal_der::set_deriv(v)` (0x486260): `DCM2_vec_2d_freedom::set_value(v, false)` in the present state,
    /// then +552 = v. O(1).
    ///
    /// # Panics
    ///
    /// If `g` is not a `DCM2_equal_der`.
    pub(crate) fn equal_der_set_deriv(&mut self, g: Id<GNode>, v: Vec2) {
        let state = self.globals.apply_state;
        let der = self.equal_der_mut(g);
        der.freedom.set_value(state, v);
        der.deriv = v;
    }

    /// `DCM2_equal_der::initialise_value()` (slot 375, 0x481b10) of the equal size `g`. O(1).
    ///
    /// With the byte +550 clear: `set_value((0, 0), 0)` of the vector freedom and +552 = (0, 0). Then v is +552
    /// (the value of the freedom with the byte +550), the start vector of the freedom (+56) and +552 get v,
    /// `set_value(v, 0)`, and +552 = v.
    ///
    /// # Panics
    ///
    /// For the byte +550 (slot 367, `compute_size`, before the value: the localised solve, task K.5).
    pub fn equal_der_initialise_value(&mut self, g: Id<GNode>) {
        assert!(
            !self.equal_size(g).scalar_size,
            "slot 367 (compute_size) of DCM2_equal_der::initialise_value (0x481b10) with the byte +550 comes with task \
             K.5"
        );
        self.equal_der_set_deriv(g, Vec2::ZERO);
        let v = self.equal_der_deriv(g);
        let der = self.equal_der_mut(g);
        der.freedom.start = [v.x, v.y];
        der.deriv = v;
        self.equal_der_set_deriv(g, v);
    }

    /// `make_eqd_and_merge(G1, G2, data, &d, es, system_dimension_list, origin, hs1, hs2, null)` (0x465f10): the
    /// internal DISTANCE d node of the pair `g`. Return the equal size (the result of the original) and the new d
    /// node (the output `d`). O(b) in the bonds of G1, plus the merge.
    ///
    /// 1. A `DCM2_help_point_dimension` of the type 0. The help points of `data` (`enquire_help_point(data, 1)` for
    ///    G1 and `(data, 0)` for G2) go into it.
    /// 2. The d node: refer to [`Self::new_internal_distance`]. Then slot 39 (`just_constructed`) and slot 51
    ///    (`initialise(false, true, false)`).
    /// 3. The half spaces +92 and +96 of its dimension data get `half`.
    /// 4. Slot 253 (`add_implied_parallel(list, true, null, false, NOT_SPECIFIED, false)`, 0x408890,
    ///    [`Self::add_implied_parallel_slot`]) acts only on two lines: a PARALLEL of the two lines goes into
    ///    `system_dimension_list`.
    /// 5. If a half space is set (`half_space_set`, 0x407c20), `DCM2_dynamic_root_update`.
    /// 6. `DCM2_g_node::find_equal_size(G2, d, hs1, hs2, d, &found)` (0x4646f0, `find_equal_size` of the module
    ///    `equal_merge`). With no found size, the result is `size`.
    /// 7. A found size that is not `size` gets slot 368 (`DCM2_equal_dist::make_equal(size, d, found)`,
    ///    `equal_dist_make_equal`): `size` goes into the found size.
    /// 8. With `collect_constraint_loops(0)`: a `DCM2_constraint_loop` of the type 3 with `d` and the found d node.
    /// 9. Slot 58 (`prune(14)`) of `d`, then the half spaces of the found d node (`merge_half_spaces`). The result is
    ///    the found size.
    ///
    /// Measured with `gdb` in the CAD models of the seeds 151, 425, 3034, 5858, 11048, 16465, and 20300: the second
    /// EQUAL_DISTANCE on a pair of an earlier one finds the earlier size, and the merge moves the new size into it.
    ///
    /// # Panics
    ///
    /// For a help point (task G.7), a half space (the dynamic root update, task B.4), and as
    /// [`Self::add_implied_parallel_slot`], `find_equal_size`, and `equal_dist_make_equal`.
    pub fn make_eqd_and_merge(
        &mut self,
        p: Id<Partition>,
        g: [Id<GNode>; 2],
        half: [i32; 2],
        size: Id<GNode>,
        origin: Id<DNode>,
    ) -> (Id<GNode>, Id<DNode>) {
        let help = self.d_nodes[origin]
            .internal
            .as_ref()
            .map_or([false; 2], |data| data.help_points);
        assert!(
            !self.d_nodes[origin].data.help_points.contains(&true) && help == [false, false],
            "the help points of make_eqd_and_merge (0x465f10) come with task G.7"
        );
        let [g1, g2] = g;
        let d = self.new_internal_distance(p, g1, g2, size, origin);
        self.just_constructed(d);
        self.initialise_d_node(d);
        self.d_nodes[d].data.half_spaces = half;
        // Slot 253: `add_implied_parallel(system_dimension_list, true, null, false, NOT_SPECIFIED, false)` (0x46608a).
        let list = self.partitions[p].system_dimensions;
        let _ = self.add_implied_parallel_slot(d, list, true, false, false);
        assert!(
            half == [0, 0],
            "DCM2_dynamic_root_update of an internal distance with a half space in make_eqd_and_merge (0x465f10) \
             comes with task B.4"
        );
        let Some((found_size, found)) = self.find_equal_size(g1, g2, d, half, d) else {
            return (size, d);
        };
        if found_size != size {
            // Slot 368 of the found size: `DCM2_equal_dist::make_equal(es, d, found)` (0x487b40).
            let _ = self.equal_dist_make_equal(found_size, size, Some(d), Some(found));
        }
        if self.collect_constraint_loops(p, 0) {
            // A `DCM2_constraint_loop` of the type 3 with the new d node and the found d node.
            self.partitions[p].plan.zero_triangle_loops.push(vec![d, found]);
        }
        let _ = self.prune_d_node(d, crate::model::status::NodeStatus::Pruned);
        self.merge_half_spaces(g1, d, found);
        (found_size, d)
    }

    /// The value of the DISTANCE d node between the type classes of `g1` and `g2` in `sensible_value` (0x483de0,
    /// decompiled lines 82 thru 114). O(i) in the bond items of the class of `g1`.
    ///
    /// C1 and C2 are the type classes of `g1` and `g2` (`DCM2_g_node::type_class`, 0xb39120: the class of the
    /// component of the geometry type). With no C1, the result is `None`. Else the walk reads each bond item of C1
    /// (the list +104, from the head, also the passive items): the first item whose d node (bond +56) has the type 0
    /// (DISTANCE), whose other item (+80) is in C2, whose two bonds are active (+52 is 0), with no equal size (slot
    /// 77), and with no variable (+128) gives the value of its d node (`DCM2_dimension_data::value`).
    ///
    /// A system with no types table (a test fixture) has no class: then each geometry is its own class, thus the
    /// walk reads the bond list of `g1` for a bond to `g2` ([`Self::distance_between_nodes`]).
    fn distance_between_classes(&self, g1: Id<GNode>, g2: Id<GNode>) -> Option<f64> {
        let class = |g: Id<GNode>| self.node_class(g, GComp::of_kind(self.geometry(g).kind));
        let Some(c1) = class(g1) else {
            return self.distance_between_nodes(g1, g2);
        };
        let c2 = class(g2);
        let found = self.type_classes.class(c1).items.iter().find_map(|&t| {
            let item = self.type_classes.item(t)?;
            let d = self.bonds[item.bond].d_node;
            let [h1, h2] = self.d_nodes[d].bonds;
            let other = item.partner.and_then(|q| self.type_classes.item(q)).map(|q| q.class);
            let candidate = self.d_nodes[d].kind == ConstraintKind::DISTANCE
                && other.is_some()
                && other == c2
                && !self.bonds[h1].passive
                && !self.bonds[h2].passive;
            (candidate && self.equal_size_of_d(d).is_none() && !self.has_variable(d)).then_some(d)
        })?;
        Some(self.d_nodes[found].data.value())
    }

    /// The walk of [`Self::distance_between_classes`] with each geometry its own class: the first bond of `g1`, from
    /// the head, to `g2` whose d node is a DISTANCE with its two bonds active, no equal size, and no variable. O(b) in
    /// the bonds of `g1`.
    fn distance_between_nodes(&self, g1: Id<GNode>, g2: Id<GNode>) -> Option<f64> {
        nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g1].bonds)
            .into_iter()
            .find(|&h| {
                let x = self.bonds[h].d_node;
                let pair = self.bonds[h].pair;
                self.d_nodes[x].kind == ConstraintKind::DISTANCE
                    && self.partner(h) == g2
                    && !self.bonds[h].passive
                    && pair.is_some_and(|q| !self.bonds[q].passive)
                    && self.equal_size_of_d(x).is_none()
                    && !self.has_variable(x)
            })
            .map(|h| self.d_nodes[self.bonds[h].d_node].data.value())
    }

    /// The two g nodes of the bonds of `d`. O(1).
    fn equal_ends(&self, d: Id<DNode>) -> [Id<GNode>; 2] {
        self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node)
    }

    /// The d node constructor (0x405980) with a `DCM2_help_point_dimension` of the type 0, `system_dimension_list`,
    /// no application pointer, the equal size `size`, and the d node `origin`. O(1).
    ///
    /// The first bond goes to the head of the bond list of `g1`, and the second bond to the head of the bond list of
    /// `g2`. The d node goes to the head of `system_dimension_list` (+144), and it takes the next number of the d
    /// node counter (manager globals +40). Then `DCM2_d_node::make_equal(size, origin)` (0x405250): the type 0 gets
    /// a `DCM2_equal_distance_handler` (0x46f120), whose hes node goes to the head of the list +528 of the equal
    /// size, and `DCM2_dimension_data::make_internal` (0x3846e0) gives the data an internal source of the value 0.
    pub fn new_internal_distance(
        &mut self,
        p: Id<Partition>,
        g1: Id<GNode>,
        g2: Id<GNode>,
        size: Id<GNode>,
        origin: Id<DNode>,
    ) -> Id<DNode> {
        let kind = ConstraintKind::DISTANCE;
        let kinds = (self.geometry(g1).kind, self.geometry(g2).kind);
        let mut data = DimensionData::new(kind, false, 0.0, 0, None, Some(kinds));
        make_internal(&mut data);
        self.globals.node_counter = self.globals.node_counter.wrapping_add(1);
        let creation_number = self.globals.node_counter;
        let d = self.d_nodes.next_id();
        let h1 = self.new_bond(d, g1);
        let h2 = self.new_bond(d, g2);
        self.bonds[h1].pair = Some(h2);
        self.bonds[h2].pair = Some(h1);
        let inserted = self.d_nodes.insert(DNode {
            links: Links::default(),
            app: AppPtr::NULL,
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
            equal: Some(EqualLink::Handler {
                size,
                origin,
                pruned: false,
            }),
            directed_class: None,
            normal: None,
            equal_derivative: None,
        });
        debug_assert_eq!(inserted, d, "the arena gave the announced id");
        self.take_handle(super::delete::d_handle(d));
        // `make_equal` (0x405250) of the constructor: the `DCM2_equal_distance_handler` (0x46f120) takes a handle.
        self.skip_handle();
        let list = self.partitions[p].system_dimensions;
        move_to_list(&mut self.d_nodes, &mut self.d_lists, d, Some(list), None);
        let es = self.equal_size_mut(size);
        es.hes.insert(0, d);
        es.active += 1;
        d
    }

    /// The data of the equal size g node `g`. O(1).
    ///
    /// # Panics
    ///
    /// If `g` is not an equal size g node.
    #[must_use]
    pub fn equal_size(&self, g: Id<GNode>) -> &EqualSize {
        self.g_nodes[g]
            .equal_size
            .as_deref()
            .expect("the g node is an equal size (DCM2_equal_size)")
    }

    /// The data of the equal size g node `g`, for a change. O(1).
    pub(crate) fn equal_size_mut(&mut self, g: Id<GNode>) -> &mut EqualSize {
        self.g_nodes[g]
            .equal_size
            .as_deref_mut()
            .expect("the g node is an equal size (DCM2_equal_size)")
    }

    /// `DCM2_equal_scalar::update_internal_values(only_numeric)` (0x483820) of the equal size `g`. O(h) in the hes
    /// nodes.
    ///
    /// The size s is slot 377 ([`Self::equal_scalar_size`]). Then the walk of the hes list +528 from the head gives s
    /// to the value (+48) of the dimension data of each d node (`DCM2_dimension_data::set_value`, 0x3849a0). With
    /// `only_numeric`, a d node with no v record (slot 103, `numeric_v`, `in_subdiagram`) does not change.
    ///
    /// Measured with `gdb` in `x2_comsol_polygon` (the step 633): the call of `compute_succeeded` (0x75e19d) in a last
    /// chance gives the two internal distances the size 0x3fefdaa249c4f557.
    ///
    /// # Panics
    ///
    /// For the byte +560 (refer to [`Self::equal_scalar_size`]), and if `g` is not an equal size.
    pub(crate) fn equal_scalar_update_internal_values(
        &mut self,
        g: Id<GNode>,
        only_numeric: bool,
        in_subdiagram: &dyn Fn(Id<DNode>) -> bool,
    ) {
        let size = self.equal_scalar_size(g);
        let hes = self.equal_size(g).hes.clone();
        for d in hes {
            if !only_numeric || in_subdiagram(d) {
                self.d_nodes[d].data.set_value(size);
            }
        }
    }

    /// `DCM2_equal_dist::initialise_value()` (slot 375, 0x484440): v = [`Self::equal_dist_sensible_value`], then
    /// slot 376 (`set_start_size(v)`, 0x480070: the start value and +552), `set_value(v, 0)` of the scalar freedom,
    /// and +552 = v. O(h²) in the hes nodes.
    pub fn initialise_equal_dist_value(&mut self, g: Id<GNode>) {
        self.initialise_equal_dist_value_with(g, false);
    }

    /// Slot 375 (0x484440) with or without the type classes of `prune_overconstrained`: refer to
    /// [`Self::initialise_equal_dist_value`] and [`Self::equal_dist_sensible_value_with`]. O(h·b) in the hes nodes
    /// and the bonds of their ends.
    pub fn initialise_equal_dist_value_with(&mut self, g: Id<GNode>, type_classes: bool) {
        // `sensible_value` makes a `DCM2_temp_view_model_mode(0, true)` (0xb848b0): the measures read the state 11,
        // and the destructor (0xb849a0) puts the old state back before `set_start_size`.
        let state = self.globals.apply_state;
        self.globals.apply_state = view_state(ViewModelMode(0), state, false, 0);
        let v = self.equal_dist_sensible_value_with(g, type_classes);
        self.globals.apply_state = state;
        let size = self.equal_size_mut(g);
        size.start_value = v;
        size.set_value_in(state, v);
        size.size = v;
    }

    /// `DCM2_equal_dist::initialise_variable()` (slot 259, 0x483d90), which `solve_constraints` (0x765850) calls for
    /// each member. `free` is the test of the numeric record of the node (+296): no record, or the component 0 with
    /// the fixed type 0. A free equal size gets the value v = [`Self::equal_dist_average_in_subdiagram`]: the scalar
    /// freedom gets `set_value(v, 0)` in the present state, and +552 gets v. O(h) in the hes nodes.
    ///
    /// Measured with `gdb` in the generated CAD model 860: in a drag, the first `solve_constraints` of the
    /// subdiagram with the equal size writes the transform 0x3f65b7e611ba2200 (+64) of the scalar freedom through
    /// this slot, after the jiggle of `resolvable` wrote 0x3f706c5f03a68800.
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::equal_dist_average_in_subdiagram`].
    pub fn equal_dist_initialise_variable(
        &mut self,
        g: Id<GNode>,
        free: bool,
        in_subdiagram: &dyn Fn(Id<DNode>) -> bool,
    ) {
        if !free {
            return;
        }
        let v = self.equal_dist_average_in_subdiagram(g, in_subdiagram);
        self.equal_size_set_initial(g, v);
    }

    /// `DCM2_external_equal_dist::initialise_variable()` (slot 259, 0x4bdac0) of the equal size `g` of the
    /// application. `free` is the test of [`Self::equal_dist_initialise_variable`]. O(h + r) in the hes nodes and the
    /// r nodes.
    ///
    /// 1. The sum s and the count c start at 0.0 and 0. Each hes node of the list (`get_next_hes_all`) whose d node
    ///    has a v record in the subdiagram (slot 103, `numeric_v`) and a measure (slot 93, `measure_dimension`) adds
    ///    the measure: s = s + m, as in [`Self::equal_dist_average_in_subdiagram`].
    /// 2. `store_all_active_r(stack, DISTANCE_SIZE_VALUE)` (0x5ed530) of `g` ([`Self::store_all_active_r`]). Each r
    ///    node of the stack, from its last push, with a v record in the subdiagram adds its value (slot 95,
    ///    `r_solved_value`): s = value + s.
    /// 3. With a count of more than 1, s = s / c. The size gets s (`set_size`).
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::equal_dist_average_in_subdiagram`].
    pub fn external_equal_dist_initialise_variable(
        &mut self,
        g: Id<GNode>,
        free: bool,
        in_subdiagram: &dyn Fn(Id<DNode>) -> bool,
        r_in_subdiagram: &dyn Fn(Id<super::nodes::RNode>) -> bool,
    ) {
        if !free {
            return;
        }
        let (mut sum, mut count) = self.equal_dist_measured_sum(g, in_subdiagram);
        for r in self
            .store_all_active_r(g, ConstraintKind::DISTANCE_SIZE_VALUE)
            .into_iter()
            .rev()
        {
            if r_in_subdiagram(r) {
                count += 1;
                // The original adds the value to the sum (`addsd`), which gives the same bits as the sum plus the
                // value.
                sum += self.r_solved_value(r);
            }
        }
        if count > 1 {
            sum /= f64::from(count);
        }
        self.equal_size_set_initial(g, sum);
    }

    /// `DCM2_g_node::store_all_active_r(stack, type)` (0x5ed530) with the static walk `store_all_active_r` (0x5e0220):
    /// the r nodes of the type `kind` of the first radius bonds of `g` (the list +176, the active count +16), in the
    /// sequence of the pushes. Then the walk goes through each of the first bonds of the list +168 (the active count
    /// +16) whose d node has the identity bit (bit 0 of +296) to the other node. A flag stops a second visit. O(n + b)
    /// in the identicals and their bonds.
    #[must_use]
    pub fn store_all_active_r(&self, g: Id<GNode>, kind: ConstraintKind) -> Vec<Id<super::nodes::RNode>> {
        fn walk<F: Application>(
            s: &System<F>,
            g: Id<GNode>,
            kind: ConstraintKind,
            stack: &mut Vec<Id<super::nodes::RNode>>,
            flagged: &mut std::collections::BTreeSet<Id<GNode>>,
        ) {
            if !flagged.insert(g) {
                return;
            }
            let node = &s.g_nodes[g];
            if let Some(list) = node.radius_bonds {
                let count = usize::try_from(node.radius_bond_counts.0[0]).unwrap_or(0);
                for hr in nodes_of(&s.radius_bonds, &s.radius_bond_lists, list)
                    .into_iter()
                    .take(count)
                {
                    let r = s.radius_bonds[hr].r_node;
                    if s.r_nodes[r].kind == kind {
                        stack.push(r);
                    }
                }
            }
            let count = usize::try_from(node.bond_counts.0[0]).unwrap_or(0);
            for h in nodes_of(&s.bonds, &s.bond_lists, node.bonds).into_iter().take(count) {
                if s.d_nodes[s.bonds[h].d_node].flags & 1 == 0 {
                    continue;
                }
                let pair = s.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
                walk(s, s.bonds[pair].g_node, kind, stack, flagged);
            }
        }
        let mut stack = Vec::new();
        walk(self, g, kind, &mut stack, &mut std::collections::BTreeSet::new());
        stack
    }

    /// The end of the two `initialise_variable` slots of an equal distance: `DCM2_equal_scalar::set_size(v)`, which
    /// gives the scalar freedom the value `v` in the present state and writes +552. O(1).
    fn equal_size_set_initial(&mut self, g: Id<GNode>, v: f64) {
        let state = self.globals.apply_state;
        let size = self.equal_size_mut(g);
        size.set_value_in(state, v);
        size.size = v;
    }

    /// `DCM2_equal_dist::average_in_subdiagram()` (0x483c80). O(h) in the hes nodes.
    ///
    /// With no hes node, the result is slot 377 (`size`): the scalar freedom with +560, else +552. Else the walk of
    /// the hes list from the head takes each d node with a v record in the subdiagram (slot 103, `numeric_v`,
    /// `in_subdiagram`) for which slot 93 (`measure_dimension(&m, 0, 0, 0, 0, 0)`) succeeds. The sum of the m
    /// values (`addsd` from 0.0, in the sequence of the walk) is the result for one value or none. For more than one
    /// value, the result is the sum divided by the count (`cvtsi2sd` and `divsd`).
    ///
    /// # Panics
    ///
    /// For a d node that is not a DISTANCE with no help point (task B.4), as [`Self::equal_dist_sensible_value`].
    #[must_use]
    pub fn equal_dist_average_in_subdiagram(&self, g: Id<GNode>, in_subdiagram: &dyn Fn(Id<DNode>) -> bool) -> f64 {
        let es = self.equal_size(g);
        if es.hes.is_empty() {
            return if es.scalar_size {
                es.value_in(self.globals.apply_state)
            } else {
                es.size
            };
        }
        let (sum, count) = self.equal_dist_measured_sum(g, in_subdiagram);
        if count > 1 { sum / f64::from(count) } else { sum }
    }

    /// The sum and the count of the measures of the hes walk of `average_in_subdiagram` (0x483c80) and of
    /// `DCM2_external_equal_dist::initialise_variable` (0x4bdac0): each d node of the hes list, from the head, with a v
    /// record in the subdiagram and a measure (slot 93) adds its measure (`addsd` from 0.0). O(h) in the hes nodes.
    ///
    /// # Panics
    ///
    /// For a d node that is not a DISTANCE with no help point (task B.4).
    fn equal_dist_measured_sum(&self, g: Id<GNode>, in_subdiagram: &dyn Fn(Id<DNode>) -> bool) -> (f64, i32) {
        let es = self.equal_size(g);
        let (mut sum, mut count) = (0.0_f64, 0_i32);
        for &d in &es.hes {
            if !in_subdiagram(d) {
                continue;
            }
            let node = &self.d_nodes[d];
            assert!(
                node.kind == ConstraintKind::DISTANCE && !node.data.help_points.contains(&true),
                "measure_dimension (0x415ac0) of a d node of the type {} in DCM2_equal_dist::average_in_subdiagram \
                 (0x483c80) comes with task B.4",
                node.kind.0
            );
            let ends = self.equal_ends(d).map(|x| self.view_value(x));
            if let Some(m) = dm_measured_value(node.kind, &ends[0], &ends[1], self.globals.resolutions.angular) {
                count += 1;
                sum += m;
            }
        }
        (sum, count)
    }

    /// `DCM2_equal_dist::sensible_value()` (0x483de0): the start value of the equal size. O(h²) in the hes nodes.
    ///
    /// The walk of the hes list from the head, in the view model mode 0, takes each d node whose hes node is active
    /// (+52 is not 1, or the first hes node has +52 = 1). The hes nodes of the port are always active.
    ///
    /// 1. If g1 of the d node has a type class: the type class branch. The port has no type classes.
    /// 2. Slot 93 (`measure_dimension(&m, 0, 0, 0, 0, 0)`, 0x415ac0) gives m. If it is false, the d node does not
    ///    count.
    /// 3. Slot 147 (`between_rigid(true)`, 0x4008d0): with no variable (+128), it is true if slot 94 (`unmovable`)
    ///    of the two ends is true, or if the two ends have the same rigid set (`my_set(true)`, the type 10)
    ///    ([`Self::d_between_rigid`]). If it is true, m becomes the rigid result, and the walk continues.
    /// 4. |m| goes into the sum and the count. If |m| is nearer than L (manager globals +88) to the value of a group,
    ///    the first such group gets 1 more vote. Else |m| makes a new group with 1 vote.
    ///
    /// Then slot 377 (`size`, its result is not used). The result is the last rigid result. With no rigid result: if
    /// a group got a vote, the result is the value of the first group with the most votes (more than 1). Else it is
    /// the mean of the |m|.
    ///
    /// The port measures m with [`dm_measured_value`] of the two ends. The original makes a
    /// `DCM2_temp_view_model_mode(0, true)` (0xb848b0) at the start, thus the measures read the state 11, and the
    /// destructor (0xb849a0) puts the old state back at the end. This function and
    /// [`Self::initialise_equal_dist_value`] set that state for the walk. Measured with `gdb` in the generated CAD
    /// model 860: in a drag, the two calls of `prune_overconstrained` give `set_start_size(1.4)`
    /// (0x3ff6666666666667), the distances of the state 11. The distances of the dragged state give
    /// 0x3ff66666801f621e. Measured with `gdb` in `wide_3453_30` (the evaluate 10, `solve_external_equal_dists`): the
    /// measures of the internal distances of a size of the application are its start value 0x3fedc3001b5a6f21, not
    /// the moved distance. The original measures through `measure_undirected_distance` (0x40a310) and
    /// `DCM2_dm_distance` (0x395570), whose last bits the port does not have (`DCM2_m_1d`).
    ///
    /// # Panics
    ///
    /// For a d node that is not a DISTANCE of two points or of a point and a line with no help point (task B.4), and
    /// for an end in a set.
    #[must_use]
    pub fn equal_dist_sensible_value(&mut self, g: Id<GNode>) -> f64 {
        let state = self.globals.apply_state;
        self.globals.apply_state = view_state(ViewModelMode(0), state, false, 0);
        let v = self.equal_dist_sensible_value_with(g, false);
        self.globals.apply_state = state;
        v
    }

    /// `DCM2_equal_dist::sensible_value()` (0x483de0) with the type classes of `prune_overconstrained`, or without
    /// them as in [`Self::equal_dist_sensible_value`]. O(h·b) in the hes nodes and the bonds of their ends.
    ///
    /// With the type classes (decompiled lines 78 thru 108), the walk looks in the bond list (+104) of the type class
    /// of g1 for a DISTANCE d node to the type class of g2, with its two bonds active (+52 is 0), no equal size (slot
    /// 77), and no variable (+128). If it finds one, its value (`DCM2_dimension_data::value`) is m, with 10 votes.
    /// Else slot 93 measures m, with 1 vote. The vote of a new group is 10 only for a found value.
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::equal_dist_sensible_value`], and for two line ends (slot 49 of the type class, task
    /// B.4).
    #[must_use]
    pub fn equal_dist_sensible_value_with(&self, g: Id<GNode>, type_classes: bool) -> f64 {
        let linear = self.globals.resolutions.linear;
        let (mut groups, mut votes): (Vec<f64>, Vec<i32>) = (Vec::new(), Vec::new());
        let (mut sum, mut count, mut voted) = (0.0_f64, 0_i32, false);
        let mut rigid = None;
        let es = self.equal_size(g);
        // The walk takes the hes nodes with +52 not 1 (active), or each hes node if the head is passive (+52 is 1).
        // The active hes nodes are the first ones of the list, thus a passive head has no active hes node after it.
        let walk = if es.active == 0 {
            &es.hes[..]
        } else {
            &es.hes[..es.active]
        };
        for &d in walk {
            let node = &self.d_nodes[d];
            assert!(
                node.kind == ConstraintKind::DISTANCE && !node.data.help_points.contains(&true),
                "measure_dimension (0x415ac0) of a d node of the type {} in DCM2_equal_dist::sensible_value comes \
                 with task B.4",
                node.kind.0
            );
            let [g1, g2] = self.equal_ends(d);
            let found = if type_classes {
                assert!(
                    [g1, g2].iter().any(|&x| self.geometry(x).kind != GeometryKind::LINE),
                    "slot 49 of the type class of two line ends in DCM2_equal_dist::sensible_value (0x483de0) comes \
                     with task B.4"
                );
                self.distance_between_classes(g1, g2)
            } else {
                None
            };
            let (m, weight) = if let Some(value) = found {
                (value, 10)
            } else {
                let ends = [g1, g2].map(|x| self.view_value(x));
                let Some(m) = dm_measured_value(node.kind, &ends[0], &ends[1], self.globals.resolutions.angular) else {
                    continue;
                };
                (m, 1)
            };
            // Slot 147 (`between_rigid(true)`, 0x4008d0) of the d node.
            if self.d_between_rigid(d, true) {
                rigid = Some(m);
            }
            let v = m.abs();
            count += 1;
            sum += v;
            // `while (L <= |v − x|)` stops at the first group with `|v − x| < L`, or with a NaN.
            match groups.iter().position(|&x| crate::branch::jb((v - x).abs(), linear)) {
                Some(k) => {
                    voted = true;
                    votes[k] += 1;
                }
                None => {
                    groups.push(v);
                    votes.push(weight);
                }
            }
        }
        if let Some(m) = rigid {
            return m;
        }
        if voted {
            let (mut best, mut most) = (0.0, 1);
            for (k, &x) in groups.iter().enumerate() {
                if votes[k] > most {
                    best = x;
                    most = votes[k];
                }
            }
            return best;
        }
        if count > 1 { sum / f64::from(count) } else { sum }
    }
}

impl<F: Application> System<F> {
    /// `DCM2_idimension_system::mark_unresolvable_equal_distances()` (0x4653e0): each g node of `unknown_list`, from
    /// the head, whose slot 266 (`equal_size`) is not null, gets slot 371 if `DCM2_equal_size_util::push_onto` puts
    /// its class onto the flagged nodes for the first time. Slot 371 is `DCM2_equal_para::mark_unresolvable`
    /// (0x46ab00) for an equal parameter, and [`Self::mark_unresolvable_equal_size`] for each other class. O(n + h²)
    /// for n g nodes and h hes nodes.
    ///
    /// # Panics
    ///
    /// For the stops of slot 371.
    pub fn mark_unresolvable_equal_distances(&mut self, p: Id<Partition>) {
        let mut flagged = Vec::new();
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if self.g_nodes[g].equal_size.is_some() && !flagged.contains(&g) {
                flagged.push(g);
                self.mark_unresolvable_slot_371(g);
            }
        }
    }

    /// `DCM2_equal_size::mark_unresolvable()` (slot 371, 0x486c40) of an equal size with no merged class. O(h·b) for
    /// h hes nodes and b bonds of an end.
    ///
    /// The walk of the hes nodes from the head, with each d node:
    ///
    /// 1. If g1 and g2 are the same node and the type is 46, or if the offset bases of g1 and g2 are the same and the
    ///    two half spaces of the data are the same and not 0, the d node goes onto the third stack and the walk
    ///    stops.
    /// 2. If slot 276 (`constraint_solvability_state(1, 2, 0)`) gives 0 or 1, slot 93 (`measure_dimension`) gives m.
    ///    The first m goes onto the stack of the values. Each next d node whose m is more than L from the first m also
    ///    goes onto it.
    /// 3. Else, for two points or lines: [`Self::distance_in_parallel`]. A result that is not an internal equal
    ///    distance and that is new in the flagged nodes puts the d node onto the parallel stack.
    ///
    /// Then slot 149 (`external_equal_dist`, 0x277400) of the equal size is null. If the third stack is not empty or
    /// the two other stacks have more than 1 d node in total, the d node of each of the first (active count) hes nodes
    /// of the list, from the head, and then its two g nodes get slot 29 (`set_status(2, 0)`, `NOT_RESOLVABLE`). The
    /// status 2 of a d node calls slot 42 (`evaluation_exit_opportunity`) of the manager, which is the base function
    /// (no change) for the managers of the port.
    ///
    /// The port has no offset tree, thus the offset bases are the same (null).
    ///
    /// # Panics
    ///
    /// For the third stack (task B.4), and for an end that is not free with a solvability state that the port does not
    /// compute (`effective_fixed_state` of the graph 2, task L.3).
    pub fn mark_unresolvable_equal_size(&mut self, g: Id<GNode>) {
        let linear = self.globals.resolutions.linear;
        let (mut values, mut parallel) = (Vec::new(), Vec::new());
        let mut flagged = Vec::new();
        let mut first: Option<f64> = None;
        for d in self.equal_size(g).hes.clone() {
            let [g1, g2] = self.equal_ends(d);
            let node = &self.d_nodes[d];
            let half = node.data.half_spaces;
            assert!(
                !((g1 == g2 && node.kind.0 == 46) || (half[0] != 0 && half[0] == half[1])),
                "the third stack of DCM2_equal_size::mark_unresolvable (0x486c40) comes with task B.4"
            );
            if self.equal_solvability_state(d) <= 1 {
                if let Some(m) = self.measure_undirected_distance(d) {
                    match first {
                        None => {
                            first = Some(m);
                            values.push(d);
                        }
                        Some(x) if (x - m).abs() > linear => values.push(d),
                        Some(_) => {}
                    }
                }
                continue;
            }
            let kinds = [g1, g2].map(|x| self.geometry(x).kind.0);
            if kinds == [0, 0]
                && let Some(x) = self.distance_in_parallel(d)
                && !self.an_internal_equal_distance(x)
                && !flagged.contains(&x)
            {
                flagged.push(x);
                parallel.push(d);
            }
        }
        if values.len() + parallel.len() <= 1 {
            return;
        }
        // Decompiled lines 461 thru 478: the first (active count, +16) hes nodes from the head.
        let es = self.equal_size(g);
        let active: Vec<Id<DNode>> = es.hes.iter().take(es.active).copied().collect();
        for d in active {
            self.set_d_status(d, NOT_RESOLVABLE);
            for end in self.equal_ends(d) {
                self.set_node_status(end, NOT_RESOLVABLE);
            }
        }
    }

    /// `DCM2_d_node::constraint_solvability_state(1, 2, 0)` (slot 276, 0x3ffe90) of an internal distance. O(1).
    ///
    /// The handler of an internal distance gives a null `equal_parameter_handler` (slot 8, 0x471360), thus the
    /// computer (0x540420) holds only the two ends (the bond members 1), with the graph 2: `effective_fixed_state`
    /// (0x5e63a0) gives the fixed state of each end. The measure of `b4_equal_distance` sees the path of a result
    /// more than 1 for each internal distance (two calls of `distance_in_parallel`).
    fn equal_solvability_state(&self, d: Id<DNode>) -> i32 {
        self.computer_solvability_state(d, None, &[], 2, false)
    }

    /// `DCM2_g_node_util::distance_in_parallel(d)` (0x6041b0): a DISTANCE d node from g1 to a g node of the identity
    /// class of g2. O(b) in the bonds of g1.
    ///
    /// The result is null if g1 or g2 is not a point or a line. Else `store_all_active(g1, 0, stack, null)` gives the
    /// active bonds of g1. The first bond whose partner has the identity class (+144) of g2, more than 0, gives its
    /// d node, if that d node is not in `system_dimension_list` (slot 129), has no bit 1 of +296, no variable (+128),
    /// no rigidity (+232 bit 0), and slot 276 (`constraint_solvability_state(0, 0, 0)`) gives 4.
    ///
    /// `store_all_active(g1, 0, stack, null)` (0x5ea880, `store_active_bonds_of_kind`) also walks the
    /// identicals of g1, and it does not push a bond to a node of the identity class of g1. The walk reads the stack
    /// from its top: the last push first. Measured with `gdb` in the COMSOL model 2231 (`re_evaluate` 13): the
    /// equal size of two hes nodes gets two d nodes on the parallel stack of `mark_unresolvable`, and the status 2
    /// of its ends.
    #[must_use]
    pub fn distance_in_parallel(&self, d: Id<DNode>) -> Option<Id<DNode>> {
        let [g1, g2] = self.equal_ends(d);
        if [g1, g2].iter().any(|&x| self.geometry(x).kind.0 > 1) {
            return None;
        }
        let class = self.g_nodes[g2].identity_class;
        let p = self.partition_of_d(d);
        let system = self.partitions[p].system_dimensions;
        let mut stack = Vec::new();
        self.store_active_bonds_of_kind(g1, ConstraintKind::DISTANCE, None, &mut stack);
        stack.into_iter().rev().find_map(|h| {
            let x = self.bonds[h].d_node;
            let node = &self.d_nodes[x];
            let partner = self.partner(h);
            let candidate = class > 0
                && self.g_nodes[partner].identity_class == class
                && node.links.list() != Some(system)
                && node.flags & 2 == 0
                && !node.rigid
                && !self.has_variable(x)
                && self.constraint_solvability_state(x, 0) == 4;
            candidate.then_some(x)
        })
    }

    /// `DCM2_d_node::satisfied(1, 0, 0)` (slot 107, 0x40f150) of an internal distance of two points, for the case 4
    /// of `passify_unusable_dimensions`. O(1).
    ///
    /// The handler (+288) gives no equal derivative handler (its slot 6). Then the measure m and the target t, which is
    /// the size of the equal size (slot 377). The d node is satisfied if `L > | |m| − |t| |` (0x4114a3 thru 0x4114d7,
    /// `comisd` with `setnbe`, L the linear resolution of the manager globals +88) and `verify_min_dist_satisfied`
    /// (0x40a650) is true. That function gives `true` with no circle end. Two point ends have no half space test.
    ///
    /// Measured with `gdb` in the step 448 of `x2_comsol_polygon`: the two internal distances give |m| = |t| (the bits
    /// 0x3ff23e2896280f23) and the result 1.
    ///
    /// The measure is slot 93 (`measure_undirected_distance`, 0x40a310) with the option 1, thus with no correction:
    /// `DCM2_dm_distance` (0x395570) of the two bond geometries, which goes to `DCM2_m_1d` (0xb23d60) for the root 0
    /// with no help point. A flag `false` gives `false`.
    ///
    /// # Panics
    ///
    /// For an end that is not a point (task B.4), and for the panics of `dm_distance_with_globals`.
    #[must_use]
    pub fn internal_distance_satisfied(&self, d: Id<DNode>) -> bool {
        let [g1, g2] = self.equal_ends(d);
        let both_points = [g1, g2].iter().all(|&x| self.geometry(x).kind == GeometryKind::POINT);
        assert!(
            both_points,
            "satisfied (0x40f150) of an internal distance that is not between two points comes with task B.4"
        );
        let node = &self.d_nodes[d];
        let [b1, b2] = [g1, g2].map(|x| self.bond_geometry(x));
        let (measured, m) = crate::measure::correct_points::dm_distance_with_globals(
            &b1,
            &b2,
            &node.data,
            node.circle_roots[1],
            false,
            0.0,
            &self.bond_globals(),
            self.point_tolerances(),
        );
        if !measured {
            return false;
        }
        let size = self
            .equal_size_of_d(d)
            .expect("an internal distance has its equal size");
        let t = self.equal_size(size).size;
        let linear = self.globals.resolutions.linear;
        // `comisd` with `setnbe`: a NaN gives `false`.
        linear > (m.abs() - t.abs()).abs()
    }

    /// Slot 93 (`measure_dimension(&m, 0, 0, 0, 0, 0)`, 0x415ac0) of a hes node of `mark_unresolvable`. `None` is the
    /// result `false`. O(1).
    ///
    /// - The type 46 (`PARAMETER_VALUE`): bit 0 of the mask 0xCEDFF7DE7 over `type − 46` gives the result `false`.
    /// - A DISTANCE with no direction: `DCM2_d_node::measure_undirected_distance(&m, false, false, false, null,
    ///   null)` (0x40a310). First `DCM2_dm_distance(&m, g1, g2, data, circle_root(1), false, 0.0, null, null, null,
    ///   false)` of the ends of the first bond and its pair, with the data of slot 170: the measure of slot 92
    ///   ([`Self::d_measured_value_in_present_state`]). It reads the help points of the data, thus it measures an
    ///   ellipse end. Then, if `DCM2_dm_factorisable_chirality(g1, g2)` (0x38d890) is false (two points) and the data
    ///   has the bit 0 of the byte +122 (the flag 0x10000), m changes its sign.
    ///
    /// # Panics
    ///
    /// For the other types of slot 93, and as slot 92.
    fn measure_undirected_distance(&self, d: Id<DNode>) -> Option<f64> {
        if self.d_nodes[d].kind.0 == 46 {
            return None;
        }
        assert!(
            self.d_nodes[d].kind == ConstraintKind::DISTANCE && self.d_directed_distance(d).0 == 0,
            "slot 93 (0x415ac0) of a d node of the type {} that is not a DISTANCE with no direction in \
             DCM2_equal_size::mark_unresolvable comes with task B.4",
            self.d_nodes[d].kind.0
        );
        let (ok, m) = self.d_measured_value_in_present_state(d);
        let [g1, g2] = self.equal_ends(d);
        let points = self.geometry(g1).kind.0 == 0 && self.geometry(g2).kind.0 == 0;
        let negate = points && self.d_nodes[d].data.flags & crate::model::dimension::flags::NEGATE_POINT_DISTANCE != 0;
        ok.then_some(if negate { -m } else { m })
    }

    /// The tail of `DCM2_d_node::activate` (0x414b30, decompiled lines 38 thru 52) for an internal distance (a d node
    /// with a handler at +288): slot 93 (`measure_dimension(&m, 0, 0, 0, 0, 0)`) and, if the measure succeeds,
    /// `DCM2_dimension_data::set_value(m)` (0x3849a0). O(1).
    ///
    /// Measured with a `gdb` watchpoint on the value (+48) of the data in `b4_comsol`: `initialise` in
    /// `make_eqd_and_merge` (0x465f10) gives the two internal distances sqrt(10) (0x40094c583ada5b53) and sqrt(6.5)
    /// (0x400465655f122ff7), the lengths of their pairs. Then `compute_size` (0x4803e0) gives the size to each hes
    /// node that is not the defining one. The port measures m of two points with `dm_measured_value` in the present
    /// view, as [`Self::internal_distance_satisfied`] does.
    ///
    /// For other ends, slot 93 is the general measure of a DISTANCE with no direction:
    /// `DCM2_d_node::measure_undirected_distance` (0x40a310), with the help points of the data.
    ///
    /// # Panics
    ///
    /// For a d node of an offset tree (bit 2 of +296: `measure_offset_dimension` of slot 93, task B.4), for a d node
    /// that is not a DISTANCE with no direction, and for the panics of slot 92 of the measure.
    pub fn activate_internal_distance_value(&mut self, d: Id<DNode>) {
        let [g1, g2] = self.equal_ends(d);
        if ![g1, g2].iter().all(|&x| self.geometry(x).kind == GeometryKind::POINT) {
            assert!(
                self.d_nodes[d].flags & 4 == 0,
                "the measure of activate (0x414b30) of an internal distance of an offset tree (measure_offset_dimension \
                 of slot 93, 0x415ac0) comes with task B.4"
            );
            if let Some(m) = self.measure_undirected_distance(d) {
                self.d_nodes[d].data.set_value(m);
            }
            return;
        }
        let ends = [g1, g2].map(|x| self.view_value(x));
        let angular = self.globals.resolutions.angular;
        if let Some(m) = dm_measured_value(ConstraintKind::DISTANCE, &ends[0], &ends[1], angular) {
            self.d_nodes[d].data.set_value(m);
        }
    }

    /// `DCM2_equal_distance_handler::effective_value(&t, &v, null, null)` (handler slot 12, 0x46edb0) of the internal
    /// distance `d`: d node slot 156 (`DCM2_d_node::effective_value`, 0x403810) of a d node with a handler (+288). The
    /// result and the value. The loader of a bond calls it first ([`Self::load_into_bond_writes`]). O(1).
    ///
    /// 1. Slot 270 of the equal size (the handler +16, then +8, then +24) gives the equal size, and slot 65 of the hes
    ///    node (+56) gives the d node of the hes node, which is `d`. The type is DISTANCE (0).
    /// 2. The value is the size (handler slot 2, [`Self::equal_distance_handler_size`]). The byte +48 of the handler
    ///    is 1 (the constructor 0x46f19a), thus the sign does not change (0x46ee18).
    /// 3. If `DCM2_dm_factorisable_chirality` (0x38d890) of the two ends is false (two points) and the data has the
    ///    flag 0x10000, the value changes its sign (0x46eef0).
    /// 4. `DCM2_dimension_data::set_value` (0x3849a0, the call at 0x46ee9c) writes the value into the data of `d`.
    /// 5. An end with a radius (the type bits 0x404) that is not concentric changes the value with the circle signs
    ///    (0x46ef08).
    /// 6. The result is slot 379 of the equal size (`DCM2_equal_scalar::historical_size_return`, 0x47fd70): `true` if
    ///    the s status is 11, 12, or 13. A size of the application overrides slot 379
    ///    (`DCM2_external_equal_dist::historical_size_return`, 0x4bfa50), and the result is always `true`.
    ///
    /// `gdb` measured the `wide` model of the seed 6166 (task C.1ih): after `DCM_freeze`, the internal distance that
    /// `DCM2_prune_equal_distance_case_2` moved to the size of the application gets 0x4bfa50 in the loads of
    /// `calculate_s_index` and `DCM2_rigid_set_g_g_compute`. The size is not resolved (its public status is 3),
    /// and the split child of the end point of the internal distance is computed with the value of the size.
    ///
    /// Measured with `gdb` (59 calls in `x2_comsol_polygon`, `x2_comsol_mirror`, `b4_comsol`, `b4_equal_distance`,
    /// `b4e_comsol_equal_lengths`, `b4e_comsol_shared_end`, and `j1_b4_journal`): the hes node gives `d`, the byte +48
    /// is 1, and no call goes to 0x46eef0, 0x46ef08, or 0x46eff0. In `x2_comsol_polygon` at abort 1846, the internal
    /// distances cn 35 and cn 36 get 0x3ff27c33a9f8db84 (the old values 0x3ff2ba3ebdc9a7e6 and 0x3ff23e2896280f23) and
    /// the result `false`. In `x2_comsol_mirror` at abort 3787 (from `calculate_s_index`), cn 189 and cn 190 get
    /// 0x3fe8000000000000.
    ///
    /// # Panics
    ///
    /// For the steps 3 and 5 (task B.4), and if `d` has no equal size.
    pub fn equal_distance_effective_value(&mut self, d: Id<DNode>) -> (bool, f64) {
        let size = self
            .equal_size_of_d(d)
            .expect("an internal distance has its equal size");
        let v = self.equal_distance_handler_size(d);
        let [g1, g2] = self.equal_ends(d);
        let points = self.geometry(g1).kind == GeometryKind::POINT && self.geometry(g2).kind == GeometryKind::POINT;
        assert!(
            !points || self.d_nodes[d].data.flags & flags::NEGATE_POINT_DISTANCE == 0,
            "the negative size of DCM2_equal_distance_handler::effective_value (0x46eef0) comes with task B.4"
        );
        self.d_nodes[d].data.set_value(v);
        let radius = (self.geometry(g1).type_bit | self.geometry(g2).type_bit) & RADIUS_BITS != 0;
        assert!(
            !radius || self.concentric(g1, g2),
            "the circle signs of DCM2_equal_distance_handler::effective_value (0x46ef08) come with task B.4"
        );
        if self.equal_size(size).kind == EqualSizeKind::External {
            return (true, v);
        }
        let status = self.s_status(size);
        (status > 10 && status <= 13, v)
    }

    /// The equal sizes of `unknown_list`, from the head. O(n) in the g nodes.
    fn equal_sizes_of(&self, p: Id<Partition>) -> Vec<Id<GNode>> {
        nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown)
            .into_iter()
            .filter(|&g| self.g_nodes[g].equal_size.is_some())
            .collect()
    }

    /// The equal size steps at the start of each pass of the rules of `prune_overconstrained` (0x644410, the loop head
    /// 0x6447d0, before the first abort test): slot 375 (`initialise_value`, 0x484440, called at 0x644813) of each
    /// equal size of `unknown_list` from the head, with the type classes ([`Self::equal_dist_sensible_value_with`]).
    /// O(n + h·b).
    ///
    /// The pass comes after `initialise_type_classes`, `add_identicals`, and
    /// `DCM2_imply_constraints_from_fixed_rt_nodes`. Thus a start of the rules again calls slot 375 again: the measure
    /// of `x2_comsol_polygon` sees two calls of `set_start_size` (0x480070) with the same value in each prune of the
    /// steps 362 and 448, one in each pass.
    ///
    /// The measure of `b4_equal_distance` with `gdb` (a run of 0x644410 with breakpoints on the d node constructor
    /// 0x405980, `make_passive` 0x4077b0, `mark_unresolvable` 0x486c40, `initialise_value` 0x484440, and
    /// `set_start_size` 0x480070) sees no new d node and no passive d node in the prune. The start value is the mean
    /// of 4.0 (the value of the distance 10, found in the type class) and √4.25 (measured). About 40 equal distance
    /// rules run between these steps (`create_lines_between_equal_dist_ends`, the singular rewrites,
    /// `imply_ed_constraints_case_*`, `DCM2_prune_equal_distance_consistencies`), but the port does not read them:
    /// they act on no node of the measured configuration.
    ///
    /// # Panics
    ///
    /// For an equal size whose configuration is not the measured one (refer to [`Self::assert_measured_equal_size`]).
    ///
    /// Slot 375 of a `DCM2_equal_dir`, `DCM2_equal_cur`, and `DCM2_equal_cur_d` is
    /// [`Self::equal_scalar_initialise_value`], of a `DCM2_equal_first` and a `DCM2_equal_second`
    /// [`Self::equal_der_initialise_value`], and the guard does not count them: the equal distance rules test slot
    /// 270 (`equal_dist`), which is null for these classes.
    pub fn equal_sizes_at_prune_start(&mut self, p: Id<Partition>) {
        for g in self.equal_sizes_of(p) {
            match self.equal_size(g).kind {
                EqualSizeKind::Dist => {
                    self.assert_measured_equal_size(g);
                    self.initialise_equal_dist_value_with(g, true);
                }
                // Slot 375 of a `DCM2_equal_para` is also `DCM2_equal_scalar::initialise_value`.
                EqualSizeKind::Dir | EqualSizeKind::Cur | EqualSizeKind::CurD | EqualSizeKind::Para => {
                    self.equal_scalar_initialise_value(g);
                }
                EqualSizeKind::First | EqualSizeKind::Second => self.equal_der_initialise_value(g),
                // Slot 375 of a `DCM2_external_equal_dist` (0x4bfa20) does nothing. Refer to
                // `assert_measured_external_size` in the module `external_equal` for the rules.
                EqualSizeKind::External => self.assert_measured_external_size(g),
            }
        }
    }

    /// `DCM2_equal_scalar::initialise_value()` (slot 375, 0x483790) of the equal size `g`. O(1).
    ///
    /// `set_value(0, 0)` of the scalar freedom and +552 = 0. Then v = slot 377 (`size`, +552 with the byte +560
    /// clear), slot 376 (`set_start_size(v)`), `set_value(v, 0)`, and +552 = v. Then `update_satisfied_cached`
    /// (0x483700), which acts only with an object at the system +3280 (null in the port).
    ///
    /// # Panics
    ///
    /// For the byte +560 (slot 367 before the size, task C.1ex).
    pub fn equal_scalar_initialise_value(&mut self, g: Id<GNode>) {
        let state = self.globals.apply_state;
        let size = self.equal_size_mut(g);
        assert!(
            !size.scalar_size,
            "slot 367 (compute_size) of DCM2_equal_scalar::initialise_value (0x483790) with the byte +560 comes with \
             task C.1ex"
        );
        size.set_value_in(state, 0.0);
        size.size = 0.0;
        let v = size.size;
        size.start_value = v;
        size.set_value_in(state, v);
        size.size = v;
    }

    /// The guard of the equal size rules of `prune_overconstrained` that the port does not read. O(s·h) in the equal
    /// sizes of the partition and their hes nodes.
    ///
    /// The measured family: a partition has one to five equal sizes, each equal size has two hes nodes, each
    /// hes node is a DISTANCE of two points, and the two pairs have three or four different ends (no pair of the same
    /// two points). The rules that act in this family have their own ports: refer to the crate function
    /// `imply_ed_constraints_case_1`.
    ///
    /// The measure of the generated models (task T.2) with `gdb` puts a breakpoint on each of 596 functions whose
    /// name has an equal distance word, on 37 graph functions, and on the results of the rules that 0x644410 calls.
    /// Its window is each call of 0x644410 in the solve where the port stopped at this guard. The 3525 models of the
    /// 20000 seeds of each profile (`comsol` 2920, `cad` 605) that stopped here make 181 and 88 groups by the
    /// configuration of their equal sizes (the count, the shared ends, the fixed ends, and the bonds between the ends).
    /// The probe of the smallest model and of two random models of each of the 60 largest `comsol` groups and the 30
    /// largest `cad` groups (242 models, with one, two, and three equal sizes, and three and four ends) finds no change
    /// of the graph from an equal distance rule and no rule result that is not 0 in 241 models. In the model of the
    /// `comsol` seed 6863, `DCM2_prune_equal_distance_case_1` (0x8728f0) prunes an equal distance. The probe of all the
    /// solves of each model that gave a difference after the guard took the family finds the same rule and
    /// `imply_ed_constraints_case_1` in 10 models. A last probe of all the solves of the 3525 models, with breakpoints
    /// on the 13 equal distance rules that 0x644410 calls and on the graph functions, finds 107 models where a rule
    /// acts. The port stops by name in each of them, in that solve or before it.
    ///
    /// The four and five equal sizes: the 35 `comsol` models of the 20000 seeds that stopped here with four equal sizes
    /// (each with two DISTANCE hes nodes of two points, and three or four different ends) get a probe of all their
    /// solves with `gdb`. Two of them (the seeds 13110 and 13267) have a later prune with five equal sizes. It reads the result of each of the 24 equal distance rules at its return site in 0x644410, and the
    /// stack of each graph change (the d node and g node constructors and destructors, `make_passive`, `make_active`,
    /// `DCM2_d_node::prune`, `DCM2_g_node::set_status`, `DCM2_h_node::passify`, the three `make_constraint`
    /// functions, `merge_type_classes`, `merge_equal_size_classes`, `new_equal_size_class`, and `mark_unresolvable`)
    /// under 0x644410 with an equal distance frame. In 32 models no rule gives a result that is not 0, and the only
    /// graph changes come from `mark_unresolvable_equal_distances`. In the models of the seeds 5981, 9843, and 13267,
    /// `imply_ed_constraints_case_1` (in `DCM2_constraints_implied_by_equal_distances`) makes a constraint and
    /// `DCM2_prune_equal_distance_case_1` (in `DCM2_prune_equal_distance_consistencies`) prunes a d node, with the
    /// result 1. The two rules have ports.
    ///
    /// The configurations of the earlier measures follow. Each measured configuration has two hes nodes for each equal
    /// size, and each hes node is a DISTANCE of two points. A partition with one equal size has one of these
    /// configurations:
    ///
    /// - The two fixed configurations: exactly one fixed or frozen end in each pair, and no bond of the type COINCIDENT
    ///   (6) or CONCENTRIC (2) on an end, thus no merged type class. The ends are four different points
    ///   (`b4_equal_distance` and `b4e_comsol_equal_lengths`), or three different points with the fixed end in the two
    ///   pairs (`b4_comsol`, the pairs (1, 2) and (1, 4)).
    /// - The free configuration: four different free points, and each point is the end of a segment. This is the
    ///   EQUAL_DISTANCE 30 of `x2_comsol_polygon` on the pairs (4, 8) and
    ///   (2, 16) of a closed polygon of five segments, in the steps 362 and 448. The point 2 also has a COINCIDENT to
    ///   the point 20 and to the fixed point 23. The other constraints of the polygon are on its lines.
    ///
    /// A partition with two equal sizes has the pair configuration of the step 538 of `x2_comsol_polygon`. The first
    /// equal size has the free configuration (the EQUAL_DISTANCE 30). The second equal size (the EQUAL_DISTANCE 32) is
    /// on the pairs (8, 12) and (12, 16), with the shared free end 12. Its two other ends are ends of the first one.
    /// Each end is a free segment end. The pair configuration can also have one end distance: the DISTANCE 33 of the
    /// step 633 on the points 2 and 4, which are ends of the two pairs of the EQUAL_DISTANCE 30 and of no other equal
    /// size.
    ///
    /// The measure of `b4_comsol` with `gdb` puts a breakpoint on the entry of each of the 554 functions whose name
    /// has an equal distance word, and on each constructor of a d node or a g node, `make_passive`, `set_status`, and
    /// `passify` in the prune. The prune calls 133 of the functions, and they make no change. Only these functions are
    /// new with respect to `b4_equal_distance`:
    ///
    /// - `DCM2_g_node::any_equal_distances(g)` (0x4649b0) in `create_lines_between_equal_dist_ends` (0x4785a0)
    /// - `imply_ed_case_4` (0x8beb60) in `imply_ed_constraints_case_2` (0x8ce850). Its gate is an active COINCIDENT
    ///   bond on the node (decompiled line 51). The fixed configurations have no such bond on an end. The free
    ///   configuration has such bonds, and in `x2_comsol_polygon` the function runs and makes no change.
    /// - `DCM2_prune_equal_distance_case_6` (0x874570) and `_case_16` (0x877e80), for the line 8
    /// - `imply_equal_distance_symmetries` (0xa6b2d0) and `equal_distance_coincident_points_` (0xa59750), for the
    ///   SYMMETRIC.
    ///
    /// The measure of `x2_comsol_polygon` with `gdb` uses the same breakpoints, also the two destructors of a d node
    /// and of a g node, `DCM2_d_node::prune` (0x4145f0), the three `make_constraint` functions, the constructor of a
    /// `DCM2_constraint_loop` (0x317620), and the node counter (`DCM2_io_handled`, 0x663950). Its window is the steps
    /// 362 thru 521. The two calls of 0x644410 (in the steps 362 and 448, each with two passes) call 150 of the
    /// functions, and all the equal distance rules give `false` at their call sites. Each change of the graph comes
    /// from a rule that is not an equal distance rule: `add_point_curve_coincidents`,
    /// `DCM2_add_implied_line_point_coincidences` (0x9f2340), `zero_triangle`, and the d node lists at the end. A
    /// second probe on the functions that merge or make type classes, identity classes, and equal size classes sees
    /// no call from an equal distance rule. `zero_value` gives `false`. These functions are new with respect to
    /// `b4_comsol`:
    ///
    /// - `DCM2_prune_equal_distance_case_1` (0x8728f0), `_case_3` (0x8735b0), `_case_15` (0x877790), `_case_20`
    ///   (0x879840), `_case_25` (0x88e380), and `DCM2_find_equal_distance_case_5_halves` (0x874090) in
    ///   `DCM2_prune_equal_distance_consistencies`, with `DCM2_g_node::equal_distance_class` (0x464fe0)
    /// - `get_next_ref_unit` (0x871640) in `_case_13`, and `prune_ed_case_p87` (0x8866d0) in `_case_p87`
    /// - The copy constructor of `DCM2_equal_size_util` (0x488970) in `imply_ed_constraints_case_1` and `_case_6`
    /// - `DCM2_prune_repeated_equal_distance` (0x8e62a0) and `DCM2_repeating_constraint::prune_equal_distance`
    ///   (0x8e5dc0), from `analyse_symmetry_ladders` of `DCM2_prune_constrained_to_fixed`.
    ///
    /// The measure of the pair configuration with `gdb` has its window in the one call of 0x644410 of the step 538
    /// (the seventh `re_evaluate`, the abort counts 2363 thru 2628). It uses the breakpoints of the measure of the
    /// steps 362 and 448, also `DCM2_d_node::make_active` (0x3ff160), `DCM2_g_node::set_status` (0x930f20),
    /// `DCM2_ap_node::passify` (0x61da80), the type class functions (0x27aa10, 0x27d5c0, 0x27d600, 0x27d660,
    /// 0x2802a0, 0xb32920, and 0xb33250), `merge_equal_size_classes` (0x4822b0), and `new_equal_size_class`
    /// (0x634ad0). Each change of the graph comes from a rule that is not an equal distance rule, as in the steps 362
    /// and 448. Each call of a type class function comes from `initialise_type_classes` or from the `initialise` of a
    /// d node of `make_constraint`, and no call comes from an equal distance rule. A list of the flags (+296), the
    /// statuses, the values, the roots, and the data flags of each d node, and of the classes of each g node, at the
    /// start and at the end of the prune shows only the changes of these rules. The two equal sizes keep their sizes,
    /// their classes (+544), and their two active hes nodes. They get the zero mark `false` (+548 0, +549 1).
    ///
    /// A breakpoint on each function whose name has an equal distance word (1035 breakpoints) finds 162 functions in
    /// the prune. These six functions are new with respect to the steps 362 and 448:
    ///
    /// - `DCM2_equal_dist::should_merge` (0x488440), from `DCM2_merge_equal_distance` (0x8b6a80) at the lines 1368 and
    ///   1501. Each of the two calls tests one pair: the equal size of the class 3 (the EQUAL_DISTANCE 32) and the
    ///   equal size of the class 2. `causes_tc_contradiction` gives 0, and slot 94 (`unmovable`) of the first gives 0.
    ///   Each of the four pairs of hes d nodes gets the relative result 2 from
    ///   `DCM2_equal_distance_handler::calculate_relative_measuring_definition` (0x46f820), thus the result is 0 and
    ///   the rule does not merge
    /// - `calculate_relative_measuring_definition` (0x46f820), `DCM2_equal_distance_handler::equivalent_bond`
    ///   (0x46f6d0), `DCM2_d_node::equal_distance_handler` (0x40b740), and
    ///   `DCM2_equal_distance_handler::equal_distance_handler` (0x4713b0), eight calls each, from `should_merge` and
    ///   the functions that it calls
    /// - `imply_ed_case_26` (0x8bffd0), eight calls. It makes a constraint only with `make_constraint`, which gets no
    ///   call from it.
    ///
    /// The midpoint configuration of `x2_comsol_mirror` (the steps 960 thru 2183, refer to the private function
    /// `midpoint_equal_size`) has one equal size, the EQUAL_DISTANCE 80 on the pairs (35, 6) and (35, 9). The
    /// three free points are on the line 7, and the points 6 and 9 have a SYMMETRIC to the points 44 and 46. The step
    /// 1441 adds the DISTANCE 85 of the points 6 and 9, and the step 2183 adds the DISTANCE 89 of the point 35 and the
    /// circle 12. The measure with `gdb` puts 2376 breakpoints on the functions whose name has an equal distance word or
    /// a symmetry word, and on the graph functions of the measure of the step 538. Its windows are the 12 calls of
    /// 0x644410 from the step 960 (the abort counts 3398 thru 8432). In the first call, 221 breakpoints on names with an
    /// equal distance word and 49 on names with a symmetry word get a hit (some names have the two words, and the two
    /// constructors of a class count two times). A second probe
    /// gives the callers of each hit of the d node constructor, `make_passive`, `set_status` of a d node,
    /// `DCM2_h_node::passify`, `DCM2_d_node::prune`, the `make_constraint` functions, the constructor of a
    /// `DCM2_constraint_loop`, the node counter, `merge_type_classes`, and `DCM2_bond_data::set_root`. Each change of
    /// the graph in the first call comes from a rule that is not an equal distance rule: `add_point_curve_coincidents`,
    /// `add_angular_constraints` of `add_equivalents`, `DCM2_d_node::add_implied_parallel`,
    /// `DCM2_add_implied_line_point_coincidences`, two `zero_triangle` calls, and the passive "d_fixed_ne" at the end.
    /// Each call of `merge_type_classes` comes from `initialise_type_classes` or from the `initialise` of a d node of
    /// `make_constraint`. The callers of the other root, status, and type class writes are not traced. The other 11
    /// calls call no function that the first call does not call, except in the steps 1931 and 2183. There the symmetry
    /// ladder acts (refer to the notes of 0xa810c0 in the module `prune_rules`), and these functions run one time each
    /// with no change of the graph: `DCM2_prune_equal_distance_case_7` (0x874690), `_case_50` (0x889280), and
    /// `_case_91` (0x8aca70).
    ///
    /// The measure of the end distance of the step 633 of `x2_comsol_polygon` (the eighth `re_evaluate`, the eleventh
    /// call of 0x644410) with `gdb` puts a breakpoint on each of 596 functions whose name (not the types of its
    /// arguments) has an equal distance word, on 37 graph functions (the functions of the measure of the step 538 and
    /// the root writes), and on `set_start_size` (0x480070), slot 276 (0x3ffe90), `distance_in_parallel` (0x6041b0),
    /// and `zero_value` (0x4832b0). The same probe in the step 538 gives the comparison. The prune of the step 633
    /// calls the same 144 of these functions as the prune of the step 538,
    /// with the same number of calls, except three accessors of a d node. Each rule with an equal distance word that
    /// 0x644410 calls gives 0. Each change of the graph comes from the same rules as in the step 538: no stack of a
    /// change has an equal distance function. The only other difference is one more call of `update_type_classes`
    /// from `initialise_type_classes`, for the DISTANCE 33. In the two passes, `set_start_size` gives the
    /// EQUAL_DISTANCE 30 the size 0x3ff23e2896280f23 and the EQUAL_DISTANCE 32 the size 0x3ff0f5703146e10a. In
    /// `mark_unresolvable`, slot 276 gives 4 and `distance_in_parallel` gives null for each of the four hes nodes, and
    /// `zero_value` gives 0 for the two equal sizes.
    ///
    /// The merged configuration (task C.1if): `merge_equal_size_classes` (0x4822b0) of two equal sizes whose
    /// EQUAL_DISTANCE constraints share one pair gives one equal size with four hes nodes on three different pairs of
    /// points, with five or six different ends (refer to the module `equal_merge`). The 43 generated models of the
    /// baseline d0cc9a95 that stopped here (`cad` 12, `comsol` 26, `wide` 2, `api` 3) each have one such equal size.
    /// The probe of all the solves of each model with `gdb` puts a breakpoint on the d node constructor and
    /// destructor, `make_passive`, `make_active`, `DCM2_d_node::prune`, `DCM2_equal_dimension_handler::prune`, the
    /// `set_status` of a d node and of a g node, `DCM2_ap_node::passify`, the `make_constraint` functions,
    /// `merge_type_classes`, `DCM2_bond_data::set_root`, `merge_equal_size_classes`, `new_equal_size_class`,
    /// `mark_unresolvable`, the constructor of a `DCM2_constraint_loop`, and the g node destructor. It records the
    /// stack of each hit under 0x644410 with an equal distance frame. In the 1487 calls of 0x644410, each such change
    /// comes from a rule that the port has: `mark_unresolvable_equal_distances` (755 hits),
    /// `imply_ed_constraints_case_1` and `imply_ed_case_18` (697), and `DCM2_prune_equal_distance_case_1` (645, with
    /// `equal_bond_pruned`). With this family, 39 of the 43 models agree, and the 4 others stop at named points of
    /// other tasks.
    ///
    /// The rectangle configuration (task C.1jh): `imply_ed_case_5` (0x8c4aa0, refer to the module
    /// `equal_distance_case_5`) merges two equal sizes of two pairs each into one equal size with four hes nodes on
    /// four different pairs of points, with eight different ends. The same probe of all the solves of the COMSOL model
    /// of the seed 21173 with `gdb` finds two sources of change with an equal distance frame under 0x644410:
    /// `imply_ed_case_5` (the destructor of the merged equal size in `DCM2_equal_dist::make_equal`, 4 hits) and
    /// `DCM2_prune_equal_distance_case_1` (`DCM2_d_node::prune`, 4 hits). The port has the two rules.
    ///
    /// # Panics
    ///
    /// For a configuration that is not in the measured family, for example six equal sizes in a partition, or a hes
    /// node that is not a DISTANCE of two points: the rules of the prune for it come with task B.4.
    pub fn assert_measured_equal_size(&self, g: Id<GNode>) {
        let p = self.equal_size(g).hes.first().map(|&d| self.partition_of_d(d));
        assert!(
            p.is_some_and(|p| self.measured_equal_size(p, g)),
            "the equal size rules of prune_overconstrained (0x644410) for a configuration that is not measured (more \
             than five equal sizes in a partition, or an equal size that does not have two DISTANCE hes nodes of two \
             points with three or four different ends, or four on three pairs with five or six ends, or four on four \
             pairs with eight ends) come with task B.4"
        );
    }

    /// `true` if the equal size `g` of the partition `p` is in the measured family of
    /// [`Self::assert_measured_equal_size`]. O(s·h²) in the equal sizes of `p` and their hes nodes.
    fn measured_equal_size(&self, p: Id<Partition>, g: Id<GNode>) -> bool {
        let sizes: Vec<Id<GNode>> = (self.equal_sizes_of(p).into_iter())
            .filter(|&e| self.equal_size(e).kind == EqualSizeKind::Dist)
            .collect();
        let point_pairs = |e: Id<GNode>| {
            let hes = &self.equal_size(e).hes;
            let Some(ends) = self.point_pair_ends(e) else {
                return false;
            };
            match hes.len() {
                2 => (SHARED_ENDS..=FOUR_ENDS).contains(&ends.len()),
                MERGED_HES => {
                    let mut pairs: Vec<[Id<GNode>; 2]> = Vec::with_capacity(MERGED_HES);
                    for &d in hes {
                        let [a, b] = self.equal_ends(d);
                        if a == b {
                            return false;
                        }
                        if !pairs.contains(&[a, b]) && !pairs.contains(&[b, a]) {
                            pairs.push([a, b]);
                        }
                    }
                    (pairs.len() == MERGED_PAIRS && (MERGED_ENDS_MIN..=MERGED_ENDS_MAX).contains(&ends.len()))
                        || (pairs.len() == RECTANGLE_PAIRS && ends.len() == RECTANGLE_ENDS)
                }
                _ => false,
            }
        };
        sizes.contains(&g) && sizes.len() <= MEASURED_SIZES && sizes.iter().all(|&e| point_pairs(e))
    }

    /// The different ends of the hes nodes of the equal size `g`, in the sequence of the hes list, if each hes node is
    /// a DISTANCE of two points. `None` for a different shape. O(h²).
    fn point_pair_ends(&self, g: Id<GNode>) -> Option<Vec<Id<GNode>>> {
        let hes = &self.equal_size(g).hes;
        let ends: Vec<Id<GNode>> = hes.iter().flat_map(|&d| self.equal_ends(d)).collect();
        let points = ends.iter().all(|&x| self.geometry(x).kind == GeometryKind::POINT);
        let distances = hes.iter().all(|&d| self.d_nodes[d].kind == ConstraintKind::DISTANCE);
        if !points || !distances {
            return None;
        }
        let mut unique = Vec::with_capacity(ends.len());
        for x in ends {
            if !unique.contains(&x) {
                unique.push(x);
            }
        }
        Some(unique)
    }

    /// The end that the first two hes nodes of the equal size `g` share, if they share exactly one end. O(h).
    #[must_use]
    pub fn shared_equal_end(&self, g: Id<GNode>) -> Option<Id<GNode>> {
        let hes = &self.equal_size(g).hes;
        let &[first, second] = hes.get(..2)? else {
            return None;
        };
        let ([a, b], [c, d]) = (self.equal_ends(first), self.equal_ends(second));
        let shared: Vec<Id<GNode>> = [a, b].into_iter().filter(|x| [c, d].contains(x)).collect();
        match shared.as_slice() {
            [x] if a != b && c != d => Some(*x),
            _ => None,
        }
    }

    /// The equal size steps at the end of `prune_overconstrained` (0x644410, decompiled lines 2276 thru 2308), after
    /// the last abort test. O(n + h²).
    ///
    /// 1. `mark_unresolvable_equal_distances` (0x4653e0) again: refer to
    ///    [`Self::mark_unresolvable_equal_distances`].
    /// 2. `mark_not_resolvable_parallelograms` (0x85f230, line 2279), which is not an equal size step: refer to
    ///    [`Self::mark_not_resolvable_parallelograms`]. Then `unify_statuses_after_preprocessing` (0x6336a0, line
    ///    2290): refer to [`Self::unify_statuses_after_preprocessing`]. The other steps of the lines 2278 thru 2289
    ///    are not read.
    /// 3. `DCM2_constraint_loop_list::tidy_equal_distances` (0x31a1b0): for each loop of the type 8 (an equal
    ///    distance loop), it erases the other loops of its d nodes if all their loops have the type 7 or 8. The port
    ///    keeps only the equal distance loops, and each internal distance is in one loop, thus nothing changes.
    /// 4. `reset_move_transforms(null)` (line 2307) if the last command is 4 or 7 and the byte +2537 is set: refer to
    ///    [`Self::reset_move_transforms`].
    /// 5. `mark_zero_valued_equal_sizes` (0x483470): refer to [`Self::mark_zero_valued_equal_size`].
    ///
    /// The resolve levels of the four free segment ends of the step 362 of `x2_comsol_polygon` agree with the original
    /// (measured with `gdb` at 0x6402fa in `empty_unknown_list`: each level, the code +288, and the sequence).
    pub fn equal_sizes_at_prune_end(&mut self, p: Id<Partition>) {
        self.mark_unresolvable_equal_distances(p);
        self.mark_not_resolvable_parallelograms(p);
        self.unify_statuses_after_preprocessing(p);
        // The line 2307: `reset_move_transforms(null)` with the last command 4 or 7 and the byte +2537 set (by the
        // `apply_move_transforms` of `post_process_bf_bonds`).
        if self.partitions[p].move_transforms_applied {
            self.reset_move_transforms(p);
        }
        for g in self.equal_sizes_of(p) {
            self.mark_zero_valued_equal_size(g);
        }
    }

    /// The step of `mark_zero_valued_equal_sizes` (0x483470) for one equal size: the byte +548 gets
    /// `DCM2_equal_size::zero_value` (0x4832b0), and the byte +549 gets 1. O(h·b).
    ///
    /// # Panics
    ///
    /// As [`Self::equal_size_zero_value`].
    pub fn mark_zero_valued_equal_size(&mut self, g: Id<GNode>) {
        let zero = self.equal_size_zero_value(g);
        self.equal_size_mut(g).zero = Some(zero);
    }

    /// `DCM2_equal_size::zero_value()` (0x4832b0) of the equal size `g`: `true` if the two ends of a hes node have a
    /// size of zero. O(h·b) for h hes nodes and b bond items of a type class.
    ///
    /// The tolerance is the linear resolution for an equal size with slot 270 (`equal_dist`: a `DCM2_equal_dist` or a
    /// `DCM2_external_equal_dist`), else the angular resolution. For each hes node of the list +528 from the head,
    /// passive ones also: the type classes C1 and C2 of the first bond of its d node and of its pair
    /// (`DCM2_h_node::type_class`, 0x61ef70). If the kinds (+44) of the two are 512 or 1025, the
    /// result is `true` if C1 is C2, or if a bond item of C1 (the list +104, from the head, passive items also) to C2
    /// has a COINCIDENT d node, or a d node that is a dimension (`DCM2_v_node::a_dimension`) with no variable, the
    /// class number 0, the rigidity bit (+232 bit 0), and a value (slot 95, [`Self::solved_value`]) with an absolute
    /// value of the tolerance or less (`comisd` with `ja` to the next item at 0x483439: a NaN gives `true`).
    ///
    /// # Panics
    ///
    /// For a read of the type classes before their tables are complete, and as [`Self::solved_value`].
    #[must_use]
    pub fn equal_size_zero_value(&self, g: Id<GNode>) -> bool {
        let es = self.equal_size(g);
        let r = self.globals.resolutions;
        let tolerance = if matches!(es.kind, EqualSizeKind::Dist | EqualSizeKind::External) {
            r.linear
        } else {
            r.angular
        };
        let point_or_line = |c| matches!(self.type_classes.class_unchecked(c).kind().0, 512 | 1025);
        for &d in &es.hes {
            let [h1, h2] = self.d_nodes[d].bonds;
            let tt = self.active_tt(self.partition_of(self.bonds[h1].g_node));
            let (Some(c1), Some(c2)) = (self.bond_type_class(h1, tt), self.bond_type_class(h2, tt)) else {
                continue;
            };
            if !point_or_line(c1) || !point_or_line(c2) {
                continue;
            }
            if c1 == c2 {
                return true;
            }
            for &t in &self.type_classes.classes[c1].items {
                if self.other_end_class(t) != Some(c2) {
                    continue;
                }
                let x = self.bonds[self.type_classes.items[t].bond].d_node;
                let node = &self.d_nodes[x];
                if node.kind == ConstraintKind::COINCIDENT {
                    return true;
                }
                if crate::numeric::cache::a_dimension(node.kind)
                    && !self.dimension_has_variable(x)
                    && self.class_number(x) == 0
                    && node.rigid
                    && crate::branch::jbe(self.solved_value(x).abs(), tolerance)
                {
                    return true;
                }
            }
        }
        false
    }

    /// `DCM2_equal_size::fixed_freedoms(&f, a2)` (slot 88, 0x47f790): f is 1 if the count +16 of the hes list (+528,
    /// the active hes nodes) is more than 0, else 0. The result (the rigid freedoms) is always 0. O(1).
    ///
    /// `DCM2_equal_der::fixed_freedoms` (0x47fad0) of the vector of an equal derivative gives 2 in place of 1.
    ///
    /// A size of the application has its own slot 88 (`DCM2_external_equal_dist::fixed_freedoms`, 0x4bd960), which
    /// reads the fixed state (+140) and not the hes list. A fixed size (0) gives (0, 1), unless `a2` is `false` and a
    /// lock fixes the size (`fixing_by_lock(true)`). A frozen size (1) gives (0, 1). Each other size gives (1, 0).
    #[must_use]
    pub fn equal_size_fixed_freedoms(&self, g: Id<GNode>, a2: bool) -> (i32, i32) {
        let es = self.equal_size(g);
        if es.kind == EqualSizeKind::External {
            let fixed = match self.g_nodes[g].fixed {
                FixedState::FIXED => a2 || !self.fixing_by_lock(g),
                FixedState::FROZEN => true,
                _ => false,
            };
            return if fixed { (0, 1) } else { (1, 0) };
        }
        let per = if es.kind.derivative_vector() { 2 } else { 1 };
        (per * i32::from(es.active > 0), 0)
    }

    /// `DCM2_equal_size::all_active_in_subdiagram(s)` (0x482c60): `true` if the subdiagram contains the d node of each
    /// of the first `active` hes nodes of the list +528 (its count +16). O(h·v) in the hes nodes and the v records.
    ///
    /// `DCM2_subdiagram::contains(v)` (0xab0370) also accepts a v record whose d node has an internal equal derivative
    /// (`an_internal_equal_derivative`, 0x40b710, slot 6 of the handler +288) with v as its slot 81. The handler of an
    /// internal distance does not change slot 6 (`equal_derivative_handler`, the base 0x471340 gives null). Thus
    /// only the record of the d node itself counts.
    #[must_use]
    pub fn all_active_in_subdiagram(&self, size: Id<GNode>, s: &crate::numeric::subdiagram::Subdiagram) -> bool {
        let es = self.equal_size(size);
        es.hes
            .iter()
            .take(es.active)
            .all(|&d| s.v.iter().any(|r| r.node == super::nodes::VNode::D(d)))
    }

    /// The equal size step of `DCM2_subdiagram::process_members` (0xaa7a30, decompiled lines 169 thru 279): each
    /// member that is an equal size (slot 267) and is not [`Self::all_active_in_subdiagram`] leaves the g records. The
    /// result is `true` if a member left (the original then clears +357). O(n·h·v).
    ///
    /// Slot 149 (`external_equal_dist`) of a `DCM2_equal_dist` is the base function 0x277400. A size of the
    /// application that leaves the g records goes on the stack of the external equal distances, and the stack goes to
    /// the end of the fixed records with new records (the decompiled lines 291 thru 373): the stack fills from its
    /// top, and the copy reads it from the top, thus the last size first. Measured with `gdb` in the step 362 of
    /// `x2_comsol_polygon`: the walk of the points 4, 8, and 16 gives two members (the equal size and the point), and
    /// `process_members` keeps only the point.
    pub fn remove_partial_equal_size_members(&self, s: &mut crate::numeric::subdiagram::Subdiagram) -> bool {
        let partial: Vec<Id<GNode>> = (s.g.iter())
            .map(|r| r.node)
            .filter(|&g| self.g_nodes[g].equal_size.is_some() && !self.all_active_in_subdiagram(g, s))
            .collect();
        s.g.retain(|r| !partial.contains(&r.node));
        for &g in partial.iter().rev() {
            if self.is_external_equal_dist(g) {
                s.fixed.push(crate::numeric::subdiagram::NumericG::new(g));
            }
        }
        !partial.is_empty()
    }

    /// `true` if the d node has a variable (+128): a public variable or the variable of a chain. O(n) in the g nodes.
    fn has_variable(&self, d: Id<DNode>) -> bool {
        self.dimension_has_variable(d)
    }
}

/// `DCM2_dimension_data::make_internal()` (0x3846e0): if the data has no internal source (+136), it gets one with
/// the value 0. For the types 0, 3, 8, and 9, the flag word +120 loses the bits 1 and 29 and gets the bit 29. O(1).
pub fn make_internal(data: &mut DimensionData) {
    if data.internal_source.is_some() {
        return;
    }
    data.internal_source = Some(0.0);
    let kind = data.kind.0;
    if (0..=11).contains(&kind) && MAKE_INTERNAL_KEEP & (1 << kind) == 0 {
        data.flags = data.flags & MAKE_INTERNAL_CLEAR | MAKE_INTERNAL_SET;
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::{EqualLink, make_internal};
    use crate::model::arena::Id;
    use crate::model::dimension::DimensionData;
    use crate::model::kinds::{ConstraintKind, GeometryKind};
    use crate::model::list::nodes_of;
    use crate::system::System;
    use crate::system::edit::status_slot;
    use crate::system::nodes::{DNode, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// The model of `b4_equal_distance`: the points 1 thru 4, the distance 10 of 1 and 2, and the equal distance 11
    /// of the pairs (1, 2) and (3, 4). The points of `fixed` are fixed.
    pub(crate) fn model(
        points: [[f64; 2]; 4],
        fixed: &[usize],
    ) -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>, Id<DNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        for (k, p) in points.iter().enumerate() {
            s.app.shapes.insert(k + 1, Shape::Point(*p));
        }
        let g: Vec<_> = (1..=4).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        s.app.dimensions.insert(10, (DType::Distance, 4.0));
        s.app.dimensions.insert(11, (DType::EqualDistance, 0.0));
        let d10 = s.add_d(AppPtr::from_addr(10), g[0], g[1]).expect("a distance");
        let d11 = s
            .add_d4(AppPtr::from_addr(11), g[0], g[1], g[2], g[3])
            .expect("an equal distance");
        for &k in fixed {
            s.fix(g[k]);
        }
        (s, g, d10, d11)
    }

    /// The points of `b4_equal_distance`.
    pub(crate) const B4: [[f64; 2]; 4] = [[0.0, 0.0], [3.0, 1.0], [0.0, 5.0], [2.0, 5.5]];

    #[test]
    fn slot_89_makes_the_equal_size_and_two_internal_distances() {
        let (mut s, g, _, d) = model(B4, &[0, 2]);
        let main = s.main;
        s.process_equal_distance_constraints(main);
        let Some(EqualLink::Owner { size, internal }) = s.d_nodes[d].equal else {
            panic!("slot 89 gave the d node its equal size");
        };
        assert!(s.bonds[s.d_nodes[d].bonds[0]].passive, "the equal distance is passive");
        let k = status_slot(s.globals.apply_state.0);
        assert_eq!(s.d_nodes[d].s_status[k], 15);
        assert_eq!(s.geometry(size).kind, GeometryKind::NUMBER);
        assert_eq!(s.g_nodes[size].identity_class, 1);
        let unknown = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[main].unknown);
        assert_eq!(
            unknown,
            vec![size, g[3], g[2], g[1], g[0]],
            "the equal size is at the head of unknown_list"
        );
        let system = s.partitions[main].system_dimensions;
        // `activate` (0x414b30) gives each internal distance the length of its pair: sqrt(10) is 0x40094c583ada5b53,
        // measured with `gdb` in `b4_comsol` for the same pair. `set_value` also writes the internal source.
        let lengths = [d3u::maths::sqrt(10.0), d3u::maths::sqrt(4.25)];
        assert_eq!(lengths[0].to_bits(), 0x4009_4c58_3ada_5b53);
        for ((x, ends), length) in internal.iter().zip([[g[0], g[1]], [g[2], g[3]]]).zip(lengths) {
            let node = &s.d_nodes[*x];
            assert_eq!(node.kind, ConstraintKind::DISTANCE);
            assert_eq!(node.rows, 1, "slot 51 activates the d node and writes its rows");
            assert_eq!(node.links.list(), Some(system));
            assert_eq!(s.equal_ends(*x), ends);
            assert_eq!(
                node.equal,
                Some(EqualLink::Handler {
                    size,
                    origin: d,
                    pruned: false
                })
            );
            assert_eq!(node.data.internal_source, Some(length));
            assert_eq!(node.data.value.to_bits(), length.to_bits());
            assert!(s.an_internal_equal_distance(*x));
            // `DCM2_d_node::scale_invariant` (0x401b60) reads the handler (+288).
            assert!(s.d_scale_invariant(*x));
        }
        assert!(!s.an_internal_equal_distance(d));
        let es = s.equal_size(size);
        assert_eq!(es.class, 1);
        assert_eq!(es.hes, vec![internal[1], internal[0]], "each hes node goes to the head");
        let mean = (d3u::maths::sqrt(10.0) + d3u::maths::sqrt(4.25)) / 2.0;
        assert_eq!((es.value, es.start_value, es.size), (mean, mean, mean));
        assert_eq!(s.equal_size_of_d(internal[0]), Some(size));
        assert_eq!(s.partitions[main].plan.equal_distance_loops, vec![internal]);
    }

    #[test]
    fn the_sensible_value_takes_the_group_with_the_most_votes_and_then_the_rigid_value() {
        let equal = [[0.0, 0.0], [3.0, 4.0], [0.0, 5.0], [4.0, 8.0]];
        let (mut s, _, _, d) = model(equal, &[0]);
        s.prepare_equal_distance_for_resolve(d, false);
        let size = s.equal_size_of_d(d).unwrap();
        assert_eq!(s.equal_dist_sensible_value(size), 5.0);
        let (mut s, _, _, d) = model(B4, &[2, 3]);
        s.prepare_equal_distance_for_resolve(d, false);
        let size = s.equal_size_of_d(d).unwrap();
        assert_eq!(
            s.equal_dist_sensible_value(size),
            d3u::maths::sqrt(4.25),
            "the pair (3, 4) is rigid"
        );
    }

    #[test]
    fn make_internal_changes_the_flags_of_the_type_0_one_time() {
        let mut data = DimensionData::new(ConstraintKind::DISTANCE, false, 0.0, 0, None, None);
        data.flags = 2;
        make_internal(&mut data);
        assert_eq!((data.flags, data.internal_source), (0x2000_0000, Some(0.0)));
        data.internal_source = Some(1.0);
        data.flags = 2;
        make_internal(&mut data);
        assert_eq!((data.flags, data.internal_source), (2, Some(1.0)));
        let mut angle = DimensionData::new(ConstraintKind::ANGLE, false, 0.0, 0, None, None);
        angle.flags = 2;
        make_internal(&mut angle);
        assert_eq!(angle.flags, 2);
    }

    #[test]
    fn the_unresolvable_marks_and_the_satisfied_test_of_the_scenario_change_nothing() {
        let (mut s, _, d10, d) = model(B4, &[0, 2]);
        let main = s.main;
        s.process_equal_distance_constraints(main);
        let Some(EqualLink::Owner { internal, .. }) = s.d_nodes[d].equal else {
            panic!("slot 89 gave the d node its equal size");
        };
        s.mark_unresolvable_equal_distances(main);
        assert!(!s.internal_distance_satisfied(internal[0]));
        assert_eq!(s.distance_in_parallel(internal[0]), None, "no identity class");
        let g2 = s.equal_ends(internal[0])[1];
        s.g_nodes[g2].identity_class = 3;
        assert_eq!(s.distance_in_parallel(internal[0]), Some(d10));
    }

    /// The effective value of an internal distance (0x46edb0) writes the size into the data, and its result is the s
    /// status test of the equal size (`historical_size_return`, 0x47fd70).
    #[test]
    fn the_effective_value_of_an_internal_distance_writes_the_size() {
        let (mut s, _, _, d) = model(B4, &[0, 2]);
        let main = s.main;
        s.process_equal_distance_constraints(main);
        let Some(EqualLink::Owner { internal, size }) = s.d_nodes[d].equal else {
            panic!("slot 89 gave the d node its equal size");
        };
        let mean = s.equal_size(size).size;
        assert_ne!(
            s.d_nodes[internal[0]].data.value, mean,
            "activate gives the length of the pair"
        );
        let k = status_slot(s.globals.apply_state.0);
        for (status, result) in [(10, false), (11, true), (13, true), (14, false)] {
            s.g_nodes[size].s_status[k] = status;
            assert_eq!(s.equal_distance_effective_value(internal[0]), (result, mean));
        }
        assert_eq!(s.d_nodes[internal[0]].data.value.to_bits(), mean.to_bits());
        // The loader with a value writes the size of the other internal distance first.
        let h = s.d_nodes[internal[1]].bonds[0];
        let w = s.load_into_bond_writes(h, true);
        assert_eq!(s.d_nodes[internal[1]].data.value.to_bits(), mean.to_bits());
        let (b, ok) = s.load_written_into_bond(h, true, &w);
        assert!(!ok);
        assert_eq!(b.value.to_bits(), mean.to_bits());
        assert_eq!(b.dimension, Some(s.d_nodes[internal[1]].data));
    }

    #[test]
    #[should_panic(expected = "writes the dimension data: the caller must use load_into_bond_writes")]
    fn the_effective_value_of_an_internal_distance_with_no_writes_stops() {
        let (mut s, _, _, d) = model(B4, &[0, 2]);
        let main = s.main;
        s.process_equal_distance_constraints(main);
        let Some(EqualLink::Owner { internal, .. }) = s.d_nodes[d].equal else {
            panic!("slot 89 gave the d node its equal size");
        };
        let _ = s.d_effective_value(internal[0]);
    }

    #[test]
    #[should_panic(expected = "the negative size of DCM2_equal_distance_handler::effective_value (0x46eef0)")]
    fn the_negative_size_of_two_points_stops() {
        let (mut s, _, _, d) = model(B4, &[0, 2]);
        let main = s.main;
        s.process_equal_distance_constraints(main);
        let Some(EqualLink::Owner { internal, .. }) = s.d_nodes[d].equal else {
            panic!("slot 89 gave the d node its equal size");
        };
        s.d_nodes[internal[0]].data.flags |= crate::model::dimension::flags::NEGATE_POINT_DISTANCE;
        let _ = s.equal_distance_effective_value(internal[0]);
    }

    /// Two pairs of the same length: the size of the equal size is the length, thus each internal distance is
    /// satisfied (L > ||m| − |t||, as in the step 448 of `x2_comsol_polygon`).
    #[test]
    fn an_internal_distance_at_the_size_is_satisfied() {
        let equal = [[0.0, 0.0], [3.0, 4.0], [0.0, 5.0], [3.0, 9.0]];
        let (mut s, _, _, d) = model(equal, &[0, 2]);
        let main = s.main;
        s.process_equal_distance_constraints(main);
        let Some(EqualLink::Owner { internal, size }) = s.d_nodes[d].equal else {
            panic!("slot 89 gave the d node its equal size");
        };
        assert_eq!(s.equal_size(size).size, 5.0);
        assert!(internal.iter().all(|&x| s.internal_distance_satisfied(x)));
    }

    /// Slot 107 (`satisfied`, 0x40f150) of an internal distance measures it as a DISTANCE with the size of the
    /// handler as t, for the two options. A size that is far from the length gives `false`.
    #[test]
    fn slot_107_of_an_internal_distance_compares_the_length_with_the_size() {
        let equal = [[0.0, 0.0], [3.0, 4.0], [0.0, 5.0], [3.0, 9.0]];
        let (mut s, _, _, d) = model(equal, &[0, 2]);
        let main = s.main;
        s.process_equal_distance_constraints(main);
        let Some(EqualLink::Owner { internal, size }) = s.d_nodes[d].equal else {
            panic!("slot 89 gave the d node its equal size");
        };
        for x in internal {
            assert!(s.d_node_satisfied(x) && s.d_node_satisfied_option(x, 1));
        }
        s.equal_size_mut(size).size = 6.0;
        assert!(internal.iter().all(|&x| !s.d_node_satisfied(x)));
    }

    /// Near the linear resolution L, the measure of `DCM2_m_1d` (the length of the difference of the two points)
    /// decides: half of L is satisfied, two times L is not.
    #[test]
    fn an_internal_distance_near_the_tolerance_uses_the_measure_of_m_1d() {
        let (mut s, _, _, d) = model(B4, &[0, 2]);
        let main = s.main;
        s.process_equal_distance_constraints(main);
        let Some(EqualLink::Owner { internal, size }) = s.d_nodes[d].equal else {
            panic!("slot 89 gave the d node its equal size");
        };
        let m = d3u::maths::sqrt(10.0);
        let linear = s.globals.resolutions.linear;
        s.equal_size_mut(size).size = m + 0.5 * linear;
        assert!(s.internal_distance_satisfied(internal[0]));
        s.equal_size_mut(size).size = m + 2.0 * linear;
        assert!(!s.internal_distance_satisfied(internal[0]));
    }

    #[test]
    fn the_prune_gives_the_start_value_of_the_type_classes_and_the_zero_mark() {
        let (mut s, _, _, d) = model(B4, &[0, 2]);
        let main = s.main;
        s.process_equal_distance_constraints(main);
        let size = s.equal_size_of_d(d).unwrap();
        assert_eq!(s.equal_size_fixed_freedoms(size, true), (1, 0));
        s.equal_sizes_at_prune_start(main);
        // The value of the distance 10 (4.0) and the measure of the pair (3, 4), measured in the original.
        let es = s.equal_size(size);
        assert_eq!(es.start_value.to_bits(), 0x4008_3f07_b357_f684);
        assert_eq!((es.value, es.size), (es.start_value, es.start_value));
        s.equal_sizes_at_prune_end(main);
        assert_eq!(s.equal_size(size).zero, Some(false));
    }

    /// The equal distance part of `b4_comsol`: the points 1, 2, and 4, the distance 10 of 1 and 2, and the equal
    /// distance 12 of the pairs (1, 2) and (1, 4). The point of `fixed` is fixed.
    pub(crate) fn shared_model(fixed: usize) -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        for (k, p) in [[0.0, 0.0], [3.0, 1.0], [0.5, 2.5]].iter().enumerate() {
            s.app.shapes.insert(k + 1, Shape::Point(*p));
        }
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        s.app.dimensions.insert(10, (DType::Distance, 4.0));
        s.app.dimensions.insert(12, (DType::EqualDistance, 0.0));
        s.add_d(AppPtr::from_addr(10), g[0], g[1]).expect("a distance");
        let d = s
            .add_d4(AppPtr::from_addr(12), g[0], g[1], g[0], g[2])
            .expect("an equal distance");
        s.fix(g[fixed]);
        (s, g, d)
    }

    #[test]
    fn the_shared_fixed_end_gives_the_measured_start_values() {
        let (mut s, g, d) = shared_model(0);
        let main = s.main;
        s.process_equal_distance_constraints(main);
        let size = s.equal_size_of_d(d).unwrap();
        assert_eq!(s.shared_equal_end(size), Some(g[0]));
        // The two calls of `set_start_size` (0x480070) in step 9 of `b4_comsol`, measured with `gdb`.
        assert_eq!(s.equal_size(size).start_value.to_bits(), 0x4006_d8de_ccf6_45a5);
        s.equal_sizes_at_prune_start(main);
        assert_eq!(s.equal_size(size).start_value.to_bits(), 0x400a_32b2_af89_17fc);
        s.equal_sizes_at_prune_end(main);
        assert_eq!(s.equal_size(size).zero, Some(false));
    }

    #[test]
    fn four_different_ends_share_no_end() {
        let (mut s, _, _, d) = model(B4, &[0, 2]);
        let main = s.main;
        s.process_equal_distance_constraints(main);
        assert_eq!(s.shared_equal_end(s.equal_size_of_d(d).unwrap()), None);
    }

    /// The family of the guard takes each configuration of two pairs of points with three or four ends: a shared
    /// free end, a pair of two fixed points, and free ends with no line.
    #[test]
    fn the_guard_takes_the_point_pairs_of_three_and_four_ends() {
        let (mut s, g, _) = shared_model(1);
        s.fix(g[2]);
        let main = s.main;
        s.process_equal_distance_constraints(main);
        s.equal_sizes_at_prune_start(main);
        for fixed in [&[0, 1][..], &[]] {
            let (mut s, _, _, _) = model(B4, fixed);
            let main = s.main;
            s.process_equal_distance_constraints(main);
            s.equal_sizes_at_prune_start(main);
        }
    }

    /// Five equal sizes of point pairs in a partition are in the measured family, and a sixth equal size stops.
    #[test]
    fn the_guard_takes_five_equal_sizes_and_stops_at_six() {
        let (mut s, g, _, d) = model(B4, &[]);
        let main = s.main;
        let mut sizes = Vec::new();
        for class in 9..15 {
            let size = s.new_equal_dist(main, class);
            for [a, b] in [[0, 1], [2, 3]] {
                s.new_internal_distance(main, g[a], g[b], size, d);
            }
            sizes.push(size);
            if sizes.len() == super::MEASURED_SIZES {
                s.assert_measured_equal_size(size);
            }
        }
        let stop = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| s.assert_measured_equal_size(sizes[0])));
        assert!(stop.is_err(), "six equal sizes stop by name");
    }

    #[test]
    #[should_panic(expected = "a configuration that is not measured")]
    fn the_guard_stops_at_an_equal_size_with_three_hes_nodes() {
        let (mut s, g, _, d) = model(B4, &[]);
        let main = s.main;
        let size = s.new_equal_dist(main, 9);
        for [a, b] in [[0, 1], [2, 3], [0, 2]] {
            s.new_internal_distance(main, g[a], g[b], size, d);
        }
        s.assert_measured_equal_size(size);
    }

    /// The merged equal size of `merge_equal_size_classes`: four hes nodes on three different pairs of points with five
    /// or six ends are in the measured family. Four different pairs, or four ends, stop.
    #[test]
    fn the_guard_takes_a_merged_equal_size_of_three_pairs() {
        let take = |pairs: [[usize; 2]; 4]| {
            let (mut s, mut g, _, d) = model(B4, &[]);
            for (k, p) in [[7.0, 1.0], [6.0, 4.0]].into_iter().enumerate() {
                s.app.shapes.insert(k + 5, Shape::Point(p));
                g.push(s.add_g(AppPtr::from_addr(k + 5)).unwrap());
            }
            let main = s.main;
            let size = s.new_equal_dist(main, 9);
            for [a, b] in pairs {
                s.new_internal_distance(main, g[a], g[b], size, d);
            }
            std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| s.assert_measured_equal_size(size))).is_ok()
        };
        assert!(take([[0, 1], [2, 3], [4, 5], [2, 3]]), "six ends");
        assert!(take([[0, 1], [1, 2], [3, 4], [1, 2]]), "five ends");
        assert!(!take([[0, 1], [2, 3], [4, 5], [1, 2]]), "four different pairs");
        assert!(!take([[0, 1], [2, 3], [0, 2], [2, 3]]), "four ends");
    }

    /// The equal distance 30 of `x2_comsol_polygon` before the step 362: the free points 1 thru 4 at the positions of
    /// the points 4, 8, 2, and 16 of the polygon, the line 5 through 1 and 2, the line 6 through 3 and 4, a COINCIDENT
    /// of each point and its line, and the equal distance 30 of the pairs (1, 2) and (3, 4).
    pub(crate) fn polygon_model() -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        let points = [
            [2.022_374_841_615_668_4, 0.0],
            [2.330_345_869_224_035_7, 1.129_227_101_230_681],
            [0.0, 0.0],
            [0.3, 1.1],
        ];
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        for (k, p) in points.iter().enumerate() {
            s.app.shapes.insert(k + 1, Shape::Point(*p));
        }
        s.app.shapes.insert(
            5,
            Shape::Line(points[0], [0.307_971_027_608_367_36, 1.129_227_101_230_681]),
        );
        s.app.shapes.insert(6, Shape::Line(points[2], [0.3, 1.1]));
        let g: Vec<_> = (1..=6).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        for (ad, point, line) in [(20, 0, 4), (21, 1, 4), (22, 2, 5), (23, 3, 5)] {
            s.app.dimensions.insert(ad, (DType::Coincident, 0.0));
            s.add_d(AppPtr::from_addr(ad), g[point], g[line]).expect("a COINCIDENT");
        }
        s.app.dimensions.insert(30, (DType::EqualDistance, 0.0));
        let d = s
            .add_d4(AppPtr::from_addr(30), g[0], g[1], g[2], g[3])
            .expect("an equal distance");
        (s, g, d)
    }

    #[test]
    fn the_free_segment_ends_give_the_measured_start_value() {
        let (mut s, g, d) = polygon_model();
        let main = s.main;
        s.process_equal_distance_constraints(main);
        let size = s.equal_size_of_d(d).unwrap();
        let ends = s.point_pair_ends(size).expect("two pairs of points");
        assert!(ends.len() == 4 && g[..4].iter().all(|x| ends.contains(x)));
        s.equal_sizes_at_prune_start(main);
        // The two calls of `set_start_size` (0x480070) in the prune of the step 362 of `x2_comsol_polygon`, measured
        // with `gdb`: the mean of the two measured lengths.
        assert_eq!(s.equal_size(size).start_value.to_bits(), 0x3ff2_7c33_a9f8_db84);
        // `zero_value` (0x4832b0) gives `false` in the steps 362 and 448, measured with `gdb`.
        s.mark_zero_valued_equal_size(size);
        assert_eq!(s.equal_size(size).zero, Some(false));
    }

    #[test]
    fn the_prune_end_of_four_free_segment_ends_gives_the_zero_mark() {
        let (mut s, _, d) = polygon_model();
        let main = s.main;
        s.process_equal_distance_constraints(main);
        s.equal_sizes_at_prune_start(main);
        s.equal_sizes_at_prune_end(main);
        let size = s.equal_size_of_d(d).unwrap();
        assert_eq!(s.equal_size(size).zero, Some(false));
    }

    #[test]
    fn the_guard_takes_a_fixed_segment_end_and_a_distance_on_two_segment_ends() {
        let (mut s, g, _) = polygon_model();
        s.fix(g[2]);
        s.app.dimensions.insert(33, (DType::Distance, 2.0));
        s.add_d(AppPtr::from_addr(33), g[2], g[0]).expect("a distance");
        let main = s.main;
        s.process_equal_distance_constraints(main);
        s.equal_sizes_at_prune_start(main);
    }

    /// The segments of `x2_comsol_polygon` in the step 538: the free points 1 thru 5 at the positions of the points 2,
    /// 4, 8, 12, and 16 of the polygon, the lines 6 thru 10 of the five segments, and a COINCIDENT of each point and
    /// each line of its two segments.
    fn polygon_segments() -> (System<TestApp>, Vec<Id<GNode>>) {
        let points = [
            [0.0, 0.0],
            [2.022_374_841_615_668_4, 0.0],
            [2.322_374_841_615_668, 1.1],
            [0.855_502_102_418_037_4, 2.002_690_916_429_311_4],
            [0.3, 1.1],
        ];
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        for (k, p) in points.iter().enumerate() {
            let q = points[(k + 1) % points.len()];
            s.app.shapes.insert(k + 1, Shape::Point(*p));
            s.app.shapes.insert(k + 6, Shape::Line(*p, [q[0] - p[0], q[1] - p[1]]));
        }
        let g: Vec<_> = (1..=10).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        for k in 0..points.len() {
            for (ad, point) in [(20 + 2 * k, k), (21 + 2 * k, (k + 1) % points.len())] {
                s.app.dimensions.insert(ad, (DType::Coincident, 0.0));
                s.add_d(AppPtr::from_addr(ad), g[point], g[k + 5])
                    .expect("a COINCIDENT");
            }
        }
        (s, g)
    }

    /// The EQUAL_DISTANCE 32 of the pairs (3, 4) and (4, 5) of the polygon segments, with the shared end 4.
    fn add_second_equal_distance(s: &mut System<TestApp>, g: &[Id<GNode>]) -> Id<DNode> {
        s.app.dimensions.insert(32, (DType::EqualDistance, 0.0));
        s.add_d4(AppPtr::from_addr(32), g[2], g[3], g[3], g[4])
            .expect("the equal distance 32")
    }

    /// The two equal sizes of `x2_comsol_polygon` in the step 538: the polygon segments, the EQUAL_DISTANCE 30 of the
    /// pairs (2, 3) and (1, 5), and the EQUAL_DISTANCE 32.
    pub(crate) fn polygon_pair_model() -> (System<TestApp>, Vec<Id<GNode>>, [Id<DNode>; 2]) {
        let (mut s, g) = polygon_segments();
        s.app.dimensions.insert(30, (DType::EqualDistance, 0.0));
        let first = s
            .add_d4(AppPtr::from_addr(30), g[1], g[2], g[0], g[4])
            .expect("the equal distance 30");
        let second = add_second_equal_distance(&mut s, &g);
        (s, g, [first, second])
    }

    #[test]
    fn the_two_equal_sizes_of_the_polygon_give_the_measured_start_values() {
        let (mut s, g, d) = polygon_pair_model();
        let main = s.main;
        s.process_equal_distance_constraints(main);
        let [first, second] = d.map(|x| s.equal_size_of_d(x).unwrap());
        assert_eq!(s.shared_equal_end(second), Some(g[3]));
        s.equal_sizes_at_prune_start(main);
        // The calls of `set_start_size` (0x480070) in the two passes of the prune of the step 538, measured with `gdb`:
        // the class 3 (the EQUAL_DISTANCE 32) and then the class 2 (the EQUAL_DISTANCE 30).
        assert_eq!(s.equal_size(second).start_value.to_bits(), 0x3ff6_4223_40ad_075f);
        assert_eq!(s.equal_size(first).start_value.to_bits(), 0x3ff2_3e28_9628_0f23);
        // `zero_value` (0x4832b0) gives `false` for the two (+548 is 0 and +549 is 1 at the end of the prune).
        s.equal_sizes_at_prune_end(main);
        assert_eq!([first, second].map(|x| s.equal_size(x).zero), [Some(false); 2]);
    }

    #[test]
    fn the_guard_takes_one_equal_size_with_a_shared_free_segment_end() {
        let (mut s, g) = polygon_segments();
        add_second_equal_distance(&mut s, &g);
        let main = s.main;
        s.process_equal_distance_constraints(main);
        s.equal_sizes_at_prune_start(main);
    }

    /// The polygon pair model with the DISTANCE `ad` of the value 2 on the points `a` and `b`, after slot 89.
    fn polygon_pair_with_distance(a: usize, b: usize, ad: usize) -> (System<TestApp>, [Id<GNode>; 2]) {
        let (mut s, g, d) = polygon_pair_model();
        s.app.dimensions.insert(ad, (DType::Distance, 2.0));
        s.add_d(AppPtr::from_addr(ad), g[a], g[b]).expect("a distance");
        let main = s.main;
        s.process_equal_distance_constraints(main);
        let sizes = d.map(|x| s.equal_size_of_d(x).unwrap());
        (s, sizes)
    }

    #[test]
    fn the_pair_configuration_takes_the_end_distance_of_the_step_633() {
        // The DISTANCE 33 of `x2_comsol_polygon` on the points 2 and 4: the point 1 of the pair (1, 5) and the point 2
        // of the pair (2, 3) of the EQUAL_DISTANCE 30.
        let (mut s, [first, second]) = polygon_pair_with_distance(0, 1, 33);
        let main = s.main;
        s.equal_sizes_at_prune_start(main);
        // The distance does not change the start values of the positions of the step 538.
        assert_eq!(s.equal_size(second).start_value.to_bits(), 0x3ff6_4223_40ad_075f);
        assert_eq!(s.equal_size(first).start_value.to_bits(), 0x3ff2_3e28_9628_0f23);
        s.equal_sizes_at_prune_end(main);
        assert_eq!([first, second].map(|x| s.equal_size(x).zero), [Some(false); 2]);
    }

    /// The polygon of the step 538 has no quadrilateral of lines: no line goes through the points 3 and 1 or through
    /// the points 3 and 5 (the second ends of the pairs (2, 3) and (1, 5)).
    #[test]
    fn the_polygon_has_no_quadrilateral_of_imply_ed_constraints_case_1() {
        let (mut s, _, _) = polygon_pair_model();
        let main = s.main;
        s.process_equal_distance_constraints(main);
        s.partitions[main].plan.identity_count = s.prune_identity(main);
        assert!(!s.imply_ed_constraints_case_1(main));
    }

    /// A rectangle of the points 1 thru 4 and its four lines 5 thru 8, with the equal distance of the pairs (1, 2) and
    /// (4, 3) on two opposite sides, and the identity classes of `prune_identity`.
    fn rectangle() -> (System<TestApp>, Vec<Id<GNode>>) {
        let points = [[0.0, 0.0], [2.0, 0.0], [2.0, 1.0], [0.0, 1.0]];
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        for (k, p) in points.iter().enumerate() {
            let q = points[(k + 1) % points.len()];
            s.app.shapes.insert(k + 1, Shape::Point(*p));
            s.app.shapes.insert(k + 5, Shape::Line(*p, [q[0] - p[0], q[1] - p[1]]));
        }
        let g: Vec<_> = (1..=8).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        for k in 0..points.len() {
            for (ad, point) in [(20 + 2 * k, k), (21 + 2 * k, (k + 1) % points.len())] {
                s.app.dimensions.insert(ad, (DType::Coincident, 0.0));
                s.add_d(AppPtr::from_addr(ad), g[point], g[k + 4])
                    .expect("a COINCIDENT");
            }
        }
        s.app.dimensions.insert(30, (DType::EqualDistance, 0.0));
        s.add_d4(AppPtr::from_addr(30), g[0], g[1], g[3], g[2])
            .expect("the equal distance");
        let main = s.main;
        s.process_equal_distance_constraints(main);
        s.partitions[main].plan.identity_count = s.prune_identity(main);
        (s, g)
    }

    /// With no parallel classes, `quadrilateral_case` gives 0 for the rectangle: no PARALLEL.
    #[test]
    fn the_rectangle_with_no_parallel_classes_makes_no_parallel() {
        let (mut s, _) = rectangle();
        let main = s.main;
        assert!(!s.imply_ed_constraints_case_1(main));
    }

    /// The lines 5 and 7 of the equal distances are parallel and the sides 6 and 8 are not: `quadrilateral_case`
    /// gives 2 (the side lines do not intersect, thus no bow tie), and the rule makes the PARALLEL of the sides 8 and
    /// 6. The line 6 gets the parallel class of the line 8.
    #[test]
    fn the_rectangle_with_parallel_pair_lines_makes_the_parallel_of_its_sides() {
        let (mut s, g) = rectangle();
        let main = s.main;
        s.g_nodes[g[4]].classes[0] = 1;
        s.g_nodes[g[6]].classes[0] = 1;
        s.g_nodes[g[7]].classes[0] = 2;
        let list = s.partitions[main].system_dimensions;
        let before = nodes_of(&s.d_nodes, &s.d_lists, list).len();
        assert!(s.imply_ed_constraints_case_1(main));
        let after = nodes_of(&s.d_nodes, &s.d_lists, list);
        assert_eq!(after.len(), before + 1);
        let d = after[0];
        assert_eq!(s.d_nodes[d].kind, ConstraintKind::PARALLEL);
        let ends = s.d_nodes[d].bonds.map(|h| s.bonds[h].g_node);
        assert_eq!(ends, [g[7], g[5]]);
        assert_eq!(s.g_nodes[g[5]].classes[0], 2);
    }

    /// The internal distances of the polygon model: the pair (1, 2) and the pair (3, 4).
    fn internal_distances(s: &System<TestApp>, d: Id<DNode>) -> [Id<DNode>; 2] {
        let Some(EqualLink::Owner { internal, .. }) = s.d_nodes[d].equal else {
            panic!("slot 89 gave the d node its equal size");
        };
        internal
    }

    /// Measured with `gdb` in the step 362 of `x2_comsol_polygon`: the walk of a free segment end gives two members
    /// (the equal size and the point, in the order of the array), and `process_members` keeps only the point. With
    /// the two internal distances in the v records, the equal size stays.
    #[test]
    fn a_partial_equal_size_member_leaves_the_subdiagram() {
        use crate::numeric::subdiagram::{NumericG, NumericV, Subdiagram};
        let (mut s, g, d) = polygon_model();
        let main = s.main;
        s.process_equal_distance_constraints(main);
        let size = s.equal_size_of_d(d).unwrap();
        let data = s.collect_local_data(g[1]).expect("the walk of the point 2 succeeds");
        assert_eq!(data.members, [g[1], size], "the order of the pushes");
        let freedoms = [g[1], size].map(|x| i32::try_from(s.g_nodes[x].freedoms).unwrap());
        assert_eq!(data.freedoms, freedoms[0] + freedoms[1]);
        let mut sub = Subdiagram::new(g[1], true);
        sub.g = data.members.iter().rev().map(|&x| NumericG::new(x)).collect();
        let internal = internal_distances(&s, d);
        sub.v = vec![NumericV::new(crate::system::nodes::VNode::D(internal[0]))];
        assert!(!s.all_active_in_subdiagram(size, &sub));
        let mut full = sub.clone();
        let mut partial = sub.clone();
        assert!(s.remove_partial_equal_size_members(&mut sub));
        assert_eq!(sub.g.iter().map(|r| r.node).collect::<Vec<_>>(), [g[1]]);
        assert!(s.process_members(&mut sub));
        // `process_members` itself removes the equal size, and with the constructor flag (+176) the byte +357 stays 0.
        assert!(!s.process_members(&mut partial));
        assert_eq!(partial.g.iter().map(|r| r.node).collect::<Vec<_>>(), [g[1]]);
        partial.single = false;
        assert!(s.process_members(&mut partial));
        full.v.push(NumericV::new(crate::system::nodes::VNode::D(internal[1])));
        assert!(s.all_active_in_subdiagram(size, &full));
        assert!(!s.remove_partial_equal_size_members(&mut full));
        assert_eq!(full.g.len(), 2);
        // `always_solve` (0xab83a0, from the disassembly at 0xab8437): an internal equal distance record makes the
        // result `true`. The original calls it in the first `re_evaluate` of `b4_equal_distance` (measured with `gdb`).
        assert!(s.always_solve(&sub));
    }

    /// From the decompiled text of `get_possibly_resolvable_set` (0x8ff560, line 132): an internal distance adds no
    /// rows to the walk of a set. The set of the points 7 and 3 (as the points 20 and 2 of `x2_comsol_polygon`) has
    /// three rows with no internal distance (the COINCIDENT 25 to the line 5, the DISTANCE 26 to the point 1, and the
    /// COINCIDENT of the point 3 to the line 6). Thus the walk passes (3 rows, the maximum for a point) only with the
    /// skip. Then `check_set_resolvable` gives the util the four supports of the set, and V (v61) is 1: the internal
    /// distance of the point 3, as the original gives V = 1 to the set of the points 20 and 2 (measured with `gdb`).
    #[test]
    fn an_internal_distance_adds_no_rows_to_the_walk_of_a_set() {
        let (mut s, g, d) = polygon_model();
        s.app.shapes.insert(7, Shape::Point([0.0, 0.0]));
        let p7 = s.add_g(AppPtr::from_addr(7)).unwrap();
        s.app.dimensions.insert(24, (DType::Coincident, 0.0));
        s.app.dimensions.insert(25, (DType::Coincident, 0.0));
        s.app.dimensions.insert(26, (DType::Distance, 2.0));
        let d24 = s
            .add_d(AppPtr::from_addr(24), p7, g[2])
            .expect("a COINCIDENT of two points");
        let d25 = s
            .add_d(AppPtr::from_addr(25), p7, g[4])
            .expect("a COINCIDENT to a line");
        let d26 = s.add_d(AppPtr::from_addr(26), p7, g[0]).expect("a distance");
        // The two facts of the prune for a set of the kind 0: the identity flag (bit 0 of +296) of the COINCIDENT of
        // two points (the required bond), and the same concentric class (+152) of the two points (an internal bond).
        s.d_nodes[d24].flags |= 1;
        s.g_nodes[p7].classes[1] = 5;
        s.g_nodes[g[2]].classes[1] = 5;
        let main = s.main;
        s.process_equal_distance_constraints(main);
        let internal = internal_distances(&s, d);
        let mut u = s.resolving_util(p7);
        assert_eq!(u.bonds.len(), 3);
        let _ = s.check_set_resolvable(p7, 0, &mut u, true);
        let supports: Vec<_> = u.bonds.iter().map(|&h| s.bonds[h].d_node).collect();
        assert_eq!(supports.len(), 4, "the supports of the set");
        for x in [d25, d26, internal[1]] {
            assert!(supports.contains(&x));
        }
        assert!(!supports.contains(&d24), "the bond in the set is not a support");
        assert_eq!(u.v, 1);
    }

    /// With no type classes, a pair of two fixed points has no class, thus the size is not zero.
    #[test]
    fn the_zero_mark_of_a_pair_of_two_fixed_points_with_no_classes_is_false() {
        let (mut s, _, _, d) = model(B4, &[2, 3]);
        let main = s.main;
        s.process_equal_distance_constraints(main);
        let size = s.equal_size_of_d(d).unwrap();
        s.mark_zero_valued_equal_size(size);
        assert_eq!(s.equal_size(size).zero, Some(false));
    }

    /// The size of the EQUAL_DISTANCE of the pairs `first` and `second` after the EQUAL_DISTANCE of `model`: the two
    /// EQUAL_DISTANCE d nodes share one size, and each pair of the second gives a merge or uses the merged size.
    fn second_equal_distance_size(first: [usize; 2], second: [usize; 2]) {
        let (mut s, g, _, d) = model(B4, &[0, 2]);
        s.prepare_equal_distance_for_resolve(d, false);
        let size = s.equal_size_of_d(d).expect("slot 89 gave the d node its equal size");
        s.app.dimensions.insert(12, (DType::EqualDistance, 0.0));
        let other = s
            .add_d4(
                AppPtr::from_addr(12),
                g[first[0]],
                g[first[1]],
                g[second[0]],
                g[second[1]],
            )
            .expect("a second equal distance");
        s.prepare_equal_distance_for_resolve(other, false);
        assert_eq!(
            s.equal_size_of_d(other),
            Some(size),
            "make_eqd_and_merge merges the second size"
        );
        assert_eq!(s.equal_size(size).hes.len(), 4);
    }

    #[test]
    fn a_second_equal_distance_on_the_reversed_pair_merges_the_sizes() {
        second_equal_distance_size([1, 0], [2, 3]);
    }

    #[test]
    fn a_second_equal_distance_on_the_same_pair_merges_the_sizes() {
        second_equal_distance_size([0, 1], [3, 2]);
    }

    /// The midpoint of `x2_comsol_mirror` in the step 960: the free points 1 (the point 6 of the scenario), 2 (the
    /// point 9), and 3 (the point 35), the line 4 (the line 7), the circle 5 (the circle 12), a COINCIDENT of each
    /// point and the line, and the EQUAL_DISTANCE 80 of the pairs (3, 1) and (3, 2).
    fn mirror_midpoint_model() -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([0.4, 0.3]));
        s.app.shapes.insert(2, Shape::Point([1.6, 1.2]));
        s.app.shapes.insert(3, Shape::Point([0.9, 0.9]));
        s.app.shapes.insert(4, Shape::Line([0.4, 0.3], [1.2, 0.9]));
        s.app.shapes.insert(5, Shape::Circle([1.2, 1.8], 0.3));
        let g: Vec<_> = (1..=5).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        for (ad, point) in [(8, 0), (10, 1), (79, 2)] {
            s.app.dimensions.insert(ad, (DType::Coincident, 0.0));
            s.add_d(AppPtr::from_addr(ad), g[point], g[3]).expect("a COINCIDENT");
        }
        s.app.dimensions.insert(80, (DType::EqualDistance, 0.0));
        let d = s
            .add_d4(AppPtr::from_addr(80), g[2], g[0], g[2], g[1])
            .expect("the equal distance 80");
        (s, g, d)
    }

    #[test]
    fn the_guard_takes_the_measured_midpoint_configurations() {
        let (mut s, g, d) = mirror_midpoint_model();
        let main = s.main;
        s.process_equal_distance_constraints(main);
        let size = s.equal_size_of_d(d).unwrap();
        assert_eq!(s.shared_equal_end(size), Some(g[2]));
        // The DISTANCE 85 of the two other ends (the steps 1441 thru 2183) and the DISTANCE 89 of the shared end and
        // the circle (the step 2183).
        s.app.dimensions.insert(85, (DType::Distance, 1.2));
        s.add_d(AppPtr::from_addr(85), g[0], g[1]).expect("a distance");
        s.app.dimensions.insert(89, (DType::Distance, 0.5));
        s.add_d(AppPtr::from_addr(89), g[2], g[4]).expect("a distance");
        s.equal_sizes_at_prune_start(main);
    }
}
