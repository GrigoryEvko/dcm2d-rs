//! The distance step handler (+2760 of a partition): `DCM2_step_handler::make_distance_handler` (0x9d5a40), the three
//! `DCM2_distance_step_handler` objects of a `DCM2_multi_step_handler`, and their `DCM2_distance_stepper` objects.
//!
//! `make_distance_handler` makes a multi handler with three distance handlers. The stepping types are 0 (linear,
//! vtable 0xd99970), 1 (decreasing exponential, 0xd99a10), and 2 (increasing exponential, 0xd999c0). A distance handler
//! has steppers only if the byte +156 of the global data is set ([`super::super::Partition::subdiagram_made`]): the
//! constructor of each subdiagram writes it.
//!
//! `compute_resolved` (0x64c890) gives `initialise_for_compute` and `tidy_up` of the handler through the janitor. If
//! the first compute is not complete and a distance handler has a stepper, `compute_in_steps(false, …)` computes the
//! plan again one time for each step: each step moves the value of each stepping dimension from its measure to its
//! value.
//!
//! The vtable slots of the multi handler (0xd99b10) and of a distance handler (0xd99a60) are the slots of the angle
//! handler: 2 `is_needed`, 3 `zero`, 4 `tidy_up`, 5 `increment`, 6 `initialise_for_compute`, and 7
//! `bookmark_failing_step`. The multi handler calls each slot on its handlers from the top of its stack: the types 2,
//! 1, and 0.
//!
//! The modes of a stepper: `create_step_mode` (0x9d2e30) makes the default mode (`DCM2_default_dist_step_mode`, mode 0,
//! vtable 0xd99788) or the try-harder mode (`DCM2_try_harder_dist_step_mode`, mode 1, vtable 0xd997e0). Only the mode
//! 0 can bookmark a failing step (`CSWTCH_474` at 0xba6617 has the bytes 1, 0, 0), and only for the two exponential
//! types (`failing_step_threshold`, 0x9d04b0). After a bookmark, the next pass of `compute_in_steps` reaches the
//! failed step, and `setup_for_failing_step` (0x9d3920) replaces the default mode with a try-harder mode that has 2
//! (decreasing) or 6 (increasing) times the steps. The try-harder mode writes 1 into the partition byte +2754, which
//! lets `try_homotopy_solving` (0x75cc10) start a homotopy during the steps.
//!
//! Measured with `gdb` in the COMSOL model of the seed 14008 (size 30): after a failed numeric node, `compute_resolved`
//! calls `compute_in_steps(false, …)` (the return address 0x64cb9b) with the type 2 handler, which has one stepper with
//! 5 steps (m = 0x3fdc8fd87a2e6228, V = 2.5, the increment 0x3fda49a18129ec5e). The step 1 fails, the bookmark
//! makes the step 1 the failed step, and the second pass goes on with a try-harder mode of 30 steps (the increment
//! 0x3fb1866bab71483f). The port gives the same bits.

use dcm_frustum::app::Application;

use super::super::nodes::{DNode, RNode, VNode};
use super::super::{Partition, System};
use crate::branch::jbe;
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::nodes_of;
use crate::system::jiggle::cvttsd2si;

/// The ratio limit of the linear stepping (0xba68c0).
const LINEAR_RATIO_LIMIT: f64 = 324.0;

/// The ratio limit of the exponential stepping (0xba0be8).
const EXPONENTIAL_RATIO_LIMIT: f64 = 20.0;

/// The step count of a stepping type for values that it cannot step.
const DEFAULT_STEPS: i32 = 20;

/// The stepping type of a distance handler (`DCM2_i_dist_stepping_type`, slot 7 `type`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum SteppingType {
    /// `DCM2_dist_linear_stepping` (type 0, "linear")
    Linear,
    /// `DCM2_dec_exponential_stepping` (type 1)
    Decreasing,
    /// `DCM2_inc_exponential_stepping` (type 2)
    Increasing,
}

impl SteppingType {
    /// Slot 2 of the stepping type with (|m|, |v|): `big_step` (0x9d0630) for the linear type, `valid_values`
    /// (0x9d0a80, 0x9d0b70) for the two exponential types. `size` is L/A (manager globals +88 / +96). O(1).
    ///
    /// - Linear: ||v| − |m|| > L/A (`comisd` with `seta`: a NaN gives `false`).
    /// - Decreasing: |m| > |v| (`comisd` with `jbe` to `false`), then ||v| − |m|| ≤ L/A (`setbe`: a NaN gives
    ///   `true`).
    /// - Increasing: |v| > |m|, then the same second test.
    #[must_use]
    pub fn valid(self, size: f64, m: f64, v: f64) -> bool {
        let difference = (v - m).abs();
        match self {
            Self::Linear => !jbe(difference, size),
            Self::Decreasing => !jbe(m.abs(), v.abs()) && jbe(difference, size),
            Self::Increasing => !jbe(v.abs(), m.abs()) && jbe(difference, size),
        }
    }

    /// Slot 3 of the stepping type with (m, v): `calculate_n_steps` (0x9d08f0 for the linear type, 0x9d0980 for the
    /// two exponential types). O(1).
    ///
    /// The value s with the smaller magnitude (`comisd |v|, |m|` with `ja`: m if |v| > |m|, else v) and the other
    /// value b. If L > |s|, the count is 20.
    ///
    /// - Linear: r = b/s. If r ≥ 324 (`jnb`, a NaN goes on), 20. Else `ceil(sqrt(r))` (`roundsd` 0x0A, the sqrt of a
    ///   negative r is NaN), then `cvttsd2si` plus 2.
    /// - Exponential: if b > 20·s (`ja`), 20. Else `cvttsd2si(floor(b/s))` (`roundsd` 9).
    #[must_use]
    pub fn n_steps(self, linear: f64, m: f64, v: f64) -> i32 {
        let (small, big) = if !jbe(v.abs(), m.abs()) { (m, v) } else { (v, m) };
        if !jbe(linear, small.abs()) {
            return DEFAULT_STEPS;
        }
        match self {
            Self::Linear => {
                let ratio = big / small;
                if ratio >= LINEAR_RATIO_LIMIT {
                    return DEFAULT_STEPS;
                }
                cvttsd2si(d3u::maths::sqrt(ratio).ceil()).wrapping_add(2)
            }
            Self::Decreasing | Self::Increasing => {
                if !jbe(big, EXPONENTIAL_RATIO_LIMIT * small) {
                    return DEFAULT_STEPS;
                }
                cvttsd2si((big / small).floor())
            }
        }
    }

    /// Slot 4 of the stepping type: `calculate_new_step(current, n)`. Linear (0x9d0650): k + 1. Decreasing
    /// (0x9d0680): (k + n), less 1 if it is odd, times 0.5. Increasing (0x9d0670): 2k + 1. O(1).
    #[must_use]
    pub fn new_step(self, current: i32, n: i32) -> i32 {
        match self {
            Self::Linear => current.wrapping_add(1),
            Self::Decreasing => {
                let mut sum = n.wrapping_add(current);
                if sum & 1 != 0 {
                    sum = sum.wrapping_sub(1);
                }
                cvttsd2si(f64::from(sum) * 0.5)
            }
            Self::Increasing => current.wrapping_mul(2).wrapping_add(1),
        }
    }

    /// Slot 5 of the stepping type: `final_step(current, n, new)`. Linear and increasing (0x9d0660): new ≥ n.
    /// Decreasing (0x9d06a0): current ≥ new. O(1).
    #[must_use]
    pub const fn final_step(self, current: i32, n: i32, new: i32) -> bool {
        match self {
            Self::Linear | Self::Increasing => new >= n,
            Self::Decreasing => current >= new,
        }
    }

    /// `DCM2_distance_stepper::failing_step_threshold(&t)` (slot 7, 0x9d04b0) by slot 7 (`type`) of the stepping
    /// type: none for the linear type, 0.9 for the decreasing type, and 0.0 for the increasing type. O(1).
    #[must_use]
    pub const fn failing_step_threshold(self) -> Option<f64> {
        match self {
            Self::Linear => None,
            Self::Decreasing => Some(0.9),
            Self::Increasing => Some(0.0),
        }
    }

    /// `DCM2_try_harder_dist_step_mode::multiplier` (0x9d26b0): 2 for the decreasing type, 6 for the increasing type,
    /// and 1 for the linear type. O(1).
    #[must_use]
    pub const fn multiplier(self) -> i32 {
        match self {
            Self::Linear => 1,
            Self::Decreasing => 2,
            Self::Increasing => 6,
        }
    }
}

/// `DCM2_default_dist_step_mode` (0x38 bytes, vtable 0xd99788, mode 0) of a distance stepper.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct DistanceStepMode {
    /// The step count n (+8)
    pub n_steps: i32,
    /// The value increment (+16): (V − m) / n
    pub value_increment: f64,
    /// The offset increment (+24): O / n
    pub offset_increment: f64,
    /// The current step k (+32)
    pub current: i32,
}

impl DistanceStepMode {
    /// `DCM2_dim_step_mode_base::initialise(n, value_change, offset, current)` (slot 2, 0x9d0350): the two increments
    /// are `divpd` of (value_change, offset) by (n, n). O(1).
    fn initialise(&mut self, n: i32, value_change: f64, offset: f64, current: i32) {
        self.n_steps = n;
        self.current = current;
        let n = f64::from(n);
        self.value_increment = value_change / n;
        self.offset_increment = offset / n;
    }
}

/// `DCM2_distance_stepper` (0x468 bytes, vtable 0xd99890) of one DISTANCE d node or one r node.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct DistanceStepper {
    /// The v node (+1072)
    pub v: VNode,
    /// The measure m (+1080): slot 93 (`measure_dimension(&m, true, …)`) writes it, and a measure that fails keeps
    /// the last value
    pub measured: f64,
    /// The value V of the dimension data (+48 of the data) at the initialise (+1088)
    pub value: f64,
    /// The offset O of the dimension data (+112 of the data) at the initialise (+1096)
    pub offset: f64,
    /// The failed step (+1104): −1, or the step of the last bookmark
    pub failed_step: i32,
    /// The last step (+1108): the step at the last `tidy_up`, or the final step of the last increment
    pub last_step: i32,
    /// The stepping type of the handler (+1120)
    pub kind: SteppingType,
    /// The default mode (mode 0) of the cache +1024
    pub mode: DistanceStepMode,
    /// The try-harder mode (mode 1) of the cache, which is then the mode +1064, or `None`
    pub harder: Option<DistanceStepMode>,
}

impl DistanceStepper {
    /// The mode +1064: the try-harder mode if there is one, else the default mode. O(1).
    fn current_mode(&mut self) -> &mut DistanceStepMode {
        self.harder.as_mut().unwrap_or(&mut self.mode)
    }

    /// The common start of `initialise` (0x9d2ae0) and `tidy_up` (0x9d29c0): with a try-harder mode,
    /// `delete_cached_step_mode(1)`, `restore_default_step_mode` (slot 0, 0x9d0500), and the failed step −1. O(1).
    fn drop_try_harder(&mut self) {
        if self.harder.take().is_some() {
            self.failed_step = -1;
        }
    }
}

/// `DCM2_distance_step_handler` (0x20 bytes, vtable 0xd99a60): the steppers (+8) in the sequence of the reads of the
/// handler, the step count (+16), and the stepping type (+24).
#[derive(Clone, PartialEq, Debug)]
pub struct DistanceStepHandler {
    /// The stepping type (+24)
    pub kind: SteppingType,
    /// The steppers, from the top of the stack
    pub steppers: Vec<DistanceStepper>,
    /// The step count (+16): the maximum of the counts of the stepping v nodes
    pub n_steps: i32,
}

/// The `DCM2_multi_step_handler` (0x10 bytes, vtable 0xd99b10) of `make_distance_handler`: its three distance
/// handlers, from the top of its stack (the types 2, 1, and 0).
#[derive(Clone, PartialEq, Debug)]
pub struct DistanceStepHandlers {
    /// The handlers of the types 2, 1, and 0
    pub handlers: Vec<DistanceStepHandler>,
}

impl DistanceStepHandlers {
    /// `DCM2_multi_step_handler::is_needed` (0x9d06b0): a handler has a stepper (`DCM2_step_handler::is_needed`,
    /// 0x9d0610). O(1).
    #[must_use]
    pub fn is_needed(&self) -> bool {
        self.handlers.iter().any(|h| !h.steppers.is_empty())
    }
}

impl<F: Application> System<F> {
    /// The constructor of a subdiagram (0xabd7d0) writes 1 into the byte +156 of the global data of its system. The
    /// port writes it on the partition of the active g2 globals. O(1).
    pub(crate) fn note_subdiagram(&self) {
        if let Some(partition) = self.partitions.get(self.g2_owner) {
            partition.subdiagram_made.set(true);
        }
    }

    /// `DCM2_step_handler::make_distance_handler(p)` (0x9d5a40): the three distance handlers of the types 0, 1, and 2
    /// (`DCM2_distance_step_handler(p, type)`, 0x9d5900), loaded in this order onto the stack of the multi handler.
    /// O(v) in the v nodes of the four lists, for each type.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::distance_handler`].
    pub(crate) fn make_distance_handler(&self, p: Id<Partition>) -> DistanceStepHandlers {
        let mut handlers: Vec<DistanceStepHandler> =
            [SteppingType::Linear, SteppingType::Decreasing, SteppingType::Increasing]
                .into_iter()
                .map(|kind| self.distance_handler(p, kind))
                .collect();
        handlers.reverse();
        DistanceStepHandlers { handlers }
    }

    /// `DCM2_distance_step_handler(p, type)` (0x9d5900). O(v) in the v nodes of the four lists.
    ///
    /// With the byte +156 of the global data (`valid_conditions`, 0x9d45c0): `setup_step_type`, then
    /// `collect_vnodes` (0x9d49a0) on the dimension list (+104), the system dimension list (+144), the radius list
    /// (+160), and the system radius list (+152). Each list goes onto its own stack: each v node with no variable
    /// (`DCM2_v_node::variable_g`) that is valid ([`Self::valid_stepping_d`], [`Self::valid_stepping_r`]) gives
    /// its representative v node. Then `filter_vnodes` (0x9d4350) reads the stack from its top. A v node goes onto the
    /// common stack if:
    ///
    /// 1. slot 93 measures m (`measure_dimension(&m, true, …)`, the measure of `init_unsatisfied_dimensions`), with v
    ///    the solved value (slot 95),
    /// 2. −E ≤ v·m (`comisd −E, v·m` with `ja` to the skip) and L ≤ |m − v| (`ja` to the skip),
    /// 3. slot 2 of the stepping type with (|m|, |v|) is true ([`SteppingType::valid`]), and
    /// 4. slot 3 with (m, v) is more than 1 ([`SteppingType::n_steps`]). The count of the handler (+16) becomes the
    ///    maximum of these counts.
    ///
    /// `cache_stepping_vnodes` (0x9d5720) then makes a `DCM2_distance_stepper` (0x9d5450) for each v node from the top
    /// of the common stack, and pushes it onto the stack of the handler. Thus the handler reads its steppers in the
    /// sequence of the pushes onto the common stack.
    ///
    /// # Panics
    ///
    /// For the panics of the valid tests, of `get_representative_vnode`, and of the measure.
    fn distance_handler(&self, p: Id<Partition>, kind: SteppingType) -> DistanceStepHandler {
        let mut handler = DistanceStepHandler {
            kind,
            steppers: Vec::new(),
            n_steps: 0,
        };
        if !self.partitions[p].subdiagram_made.get() {
            return handler;
        }
        let partition = &self.partitions[p];
        let r = self.globals.resolutions;
        let mut lists: Vec<Vec<VNode>> = Vec::with_capacity(4);
        for list in [partition.dimensions, partition.system_dimensions] {
            lists.push(
                nodes_of(&self.d_nodes, &self.d_lists, list)
                    .into_iter()
                    .map(VNode::D)
                    .collect(),
            );
        }
        for list in [partition.radii, partition.system_radii] {
            let nodes = list.map_or_else(Vec::new, |l| nodes_of(&self.r_nodes, &self.r_lists, l));
            lists.push(nodes.into_iter().map(VNode::R).collect());
        }
        let mut stepping = Vec::new();
        // The local of `filter_vnodes` keeps the m of the last measure.
        let mut m = 0.0;
        for list in lists {
            let collected: Vec<VNode> = list
                .into_iter()
                .filter(|&v| self.v_variable_g(v).is_none() && self.valid_stepping_v(v))
                .map(|v| self.representative_v(v))
                .collect();
            for &v in collected.iter().rev() {
                let t = self.homotopy_solved_value(v);
                let (measured, value) = self.homotopy_measure(v, m);
                m = value;
                if !measured || !jbe(-r.relative, t * m) || !jbe(r.linear, (m - t).abs()) {
                    continue;
                }
                if !kind.valid(r.linear / r.angular, m.abs(), t.abs()) {
                    continue;
                }
                let n = kind.n_steps(r.linear, m, t);
                if n > 1 {
                    handler.n_steps = handler.n_steps.max(n);
                    stepping.push(v);
                }
            }
        }
        for v in stepping {
            let stepper = self.distance_stepper(v, handler.n_steps, kind);
            handler.steppers.push(stepper);
        }
        handler
    }

    /// The valid test of `collect_vnodes`: `valid_dnode` (0x9d4730) of a d node, `valid_rnode` (0x9d4840) of an r
    /// node. O(1).
    fn valid_stepping_v(&self, v: VNode) -> bool {
        match v {
            VNode::D(d) => self.valid_stepping_d(d),
            VNode::R(r) => self.valid_stepping_r(r),
        }
    }

    /// `DCM2_distance_step_handler::valid_dnode(d)` (0x9d4730): a DISTANCE (+236 is 0) that is not passive (slot 106,
    /// the two bonds) with an application pointer (the data +24). Without the pointer, the test goes to the directed
    /// d node (slot 80), which is null (0x2874b0) for each d node that is not a `DCM2_directed_d_node`. O(1).
    ///
    /// Slot 80 of a `DCM2_directed_d_node` (0x416d90) gives the node itself. Its slot 106 (`passive`) is the base
    /// slot, thus the second passive test gives the result of the first. Then the result is the application pointer
    /// of the data of the original DISTANCE (+312).
    fn valid_stepping_d(&self, d: Id<DNode>) -> bool {
        let node = &self.d_nodes[d];
        if node.kind != ConstraintKind::DISTANCE {
            return false;
        }
        let [h1, h2] = node.bonds;
        if self.bonds[h1].passive && self.bonds[h2].passive {
            return false;
        }
        if node.data.has_app {
            return true;
        }
        match node.directed_class {
            Some(crate::system::directed::DirectedClass::Directed { original, .. }) => {
                self.d_nodes[original].data.has_app
            }
            _ => false,
        }
    }

    /// `DCM2_distance_step_handler::valid_rnode(r)` (0x9d4840): an r node that is not passive (slot 106, the radius
    /// bond) with an application pointer, of the type 3, 10, or 11, or of the type 27 on a geometry of the type 16.
    /// Without the pointer, the test goes to slot 170 (`compute_dimension_data`), which is null (0x287b50) for each r
    /// node that is not a `DCM2_directed_r_node`. O(1).
    ///
    /// # Panics
    ///
    /// For a `DCM2_directed_r_node` (its slots 106 and 170).
    fn valid_stepping_r(&self, r: Id<RNode>) -> bool {
        self.stop_at_directed_r_override(r, 106);
        let node = &self.r_nodes[r];
        if self.radius_bonds[node.bond].passive {
            return false;
        }
        if !node.data.has_app {
            self.stop_at_directed_r_override(r, 170);
            return false;
        }
        match node.kind.0 {
            3 | 10 | 11 => true,
            // The geometry (+208) of the g node of the list of the radius bond (the list +24) has the type 16.
            27 => self.geometry(self.radius_bonds[node.bond].g_node).kind.0 == 16,
            _ => false,
        }
    }

    /// `DCM2_distance_step_handler::get_representative_vnode(v)` (0x9d42e0): a d node gives itself. An r node gives
    /// itself if slot 170 is null (0x287b50, each r node that is not a `DCM2_directed_r_node`). O(1).
    ///
    /// # Panics
    ///
    /// For a `DCM2_directed_r_node` (its slot 170).
    fn representative_v(&self, v: VNode) -> VNode {
        if let VNode::R(r) = v {
            self.stop_at_directed_r_override(r, 170);
        }
        v
    }

    /// `DCM2_distance_stepper(v, n, type)` (0x9d5450): the failed step −1, the last step 0, slot 93 measures m (a
    /// measure that fails keeps 0.0), V = +48 and O = +112 of the dimension data, and the default mode gets
    /// `initialise(n, V − m, O, 0)`. O(1).
    fn distance_stepper(&self, v: VNode, n: i32, kind: SteppingType) -> DistanceStepper {
        let mut stepper = DistanceStepper {
            v,
            measured: 0.0,
            value: 0.0,
            offset: 0.0,
            failed_step: -1,
            last_step: 0,
            kind,
            mode: DistanceStepMode::default(),
            harder: None,
        };
        self.measure_distance_stepper(&mut stepper, n);
        stepper
    }

    /// The measure and the mode of `DCM2_dimension_stepper_base::initialise(n)` (0x9d2ae0) and of the constructor:
    /// slot 93 writes m, V and O come from the dimension data, `modify_initial_value` (0x9d0570) does nothing, and the
    /// default mode (`get_default_step_mode`, 0x9d3460) gets `initialise(n, V − m, O, 0)`. O(1).
    fn measure_distance_stepper(&self, stepper: &mut DistanceStepper, n: i32) {
        stepper.drop_try_harder();
        stepper.measured = self.homotopy_measure(stepper.v, stepper.measured).1;
        let data = self.v_dimension_data(stepper.v);
        (stepper.value, stepper.offset) = (data.value, data.offset);
        stepper
            .mode
            .initialise(n, stepper.value - stepper.measured, stepper.offset, 0);
    }

    /// The dimension data of a v node (slot 40). O(1).
    fn v_dimension_data(&self, v: VNode) -> &crate::model::dimension::DimensionData {
        match v {
            VNode::D(d) => &self.d_nodes[d].data,
            VNode::R(r) => &self.r_nodes[r].data,
        }
    }

    /// `DCM2_multi_step_handler::initialise_for_compute` (0x9d07d0): `DCM2_step_handler::initialise_for_compute`
    /// (0x9d2c60) of each handler, which gives `DCM2_dimension_stepper_base::initialise(n)` (0x9d2ae0) of each
    /// stepper with the count n of the handler. O(s) in the steppers.
    pub(crate) fn distance_handler_initialise_for_compute(&self, handlers: &mut DistanceStepHandlers) {
        for handler in &mut handlers.handlers {
            let n = handler.n_steps;
            for stepper in &mut handler.steppers {
                self.measure_distance_stepper(stepper, n);
            }
        }
    }

    /// `DCM2_multi_step_handler::zero` (0x9d0710): `DCM2_step_handler::zero` (0x9d0d20) of each handler. For each
    /// stepper, the current step becomes 0, the value of the dimension data becomes m, and the offset becomes 0.0.
    /// O(s) in the steppers.
    pub(crate) fn distance_handler_zero(&mut self, handlers: &mut DistanceStepHandlers) {
        for stepper in handlers.handlers.iter_mut().flat_map(|h| h.steppers.iter_mut()) {
            stepper.current_mode().current = 0;
            let data = self.data_mut(stepper.v);
            data.value = stepper.measured;
            data.offset = 0.0;
        }
    }

    /// `DCM2_multi_step_handler::increment` (0x9d0770): the or of `DCM2_step_handler::increment` (0x9d3be0) of each
    /// handler. A stepper whose current step is less than its count gets `DCM2_dimension_stepper_base::increment`
    /// (0x9d39d0). The result is `true` if a stepper moved. O(s) in the steppers.
    ///
    /// The new step is slot 4 of the stepping type ([`SteppingType::new_step`]). If slot 5 says that it is final
    /// ([`SteppingType::final_step`]), the last step (+1108) becomes the new step, and the new step becomes n. A new
    /// step at the failed step (+1104) goes to `setup_for_failing_step(k)` (0x9d3920): `create_step_mode(1)` makes a
    /// try-harder mode, which gets `initialise(n, V − m, O, k)` with the n of the default mode
    /// (`DCM2_try_harder_dist_step_mode::initialise`, 0x9d03c0: n, k, and thus the increments change by the
    /// [`SteppingType::multiplier`], and the partition byte +2754 becomes 1), and the failed step becomes −1. Then slot
    /// 4 of the new mode gives the new step, with no final test. The value of the dimension data becomes
    /// `(double) k · Δv + m` and the offset `(double) k · Δo`.
    pub(crate) fn distance_handler_increment(&mut self, p: Id<Partition>, handlers: &mut DistanceStepHandlers) -> bool {
        let mut moved = false;
        for stepper in handlers.handlers.iter_mut().flat_map(|h| h.steppers.iter_mut()) {
            let kind = stepper.kind;
            let mode = *stepper.current_mode();
            if mode.current >= mode.n_steps {
                continue;
            }
            let mut step = kind.new_step(mode.current, mode.n_steps);
            if kind.final_step(mode.current, mode.n_steps, step) {
                stepper.last_step = step;
                step = mode.n_steps;
            }
            if stepper.failed_step == step {
                let multiplier = kind.multiplier();
                let n = mode.n_steps.wrapping_mul(multiplier);
                let mut harder = DistanceStepMode::default();
                harder.initialise(
                    n,
                    stepper.value - stepper.measured,
                    stepper.offset,
                    mode.current.wrapping_mul(multiplier),
                );
                self.partitions[p].try_harder_steps = true;
                stepper.harder = Some(harder);
                stepper.failed_step = -1;
                step = kind.new_step(harder.current, harder.n_steps);
            }
            let measured = stepper.measured;
            let mode = stepper.current_mode();
            mode.current = step;
            let k = f64::from(step);
            let (value, offset) = (k * mode.value_increment + measured, k * mode.offset_increment);
            let data = self.data_mut(stepper.v);
            data.value = value;
            data.offset = offset;
            moved = true;
        }
        moved
    }

    /// `DCM2_multi_step_handler::bookmark_failing_step` (0x9d0830): the or of `DCM2_step_handler::bookmark_failing_step`
    /// (0x9d0ed0) of each handler. O(s) in the steppers.
    ///
    /// A stepper in the mode 0 (`CSWTCH_474`) with a threshold t ([`SteppingType::failing_step_threshold`]) and
    /// −E ≤ (k − 1.0)/n − t (`comisd −E, x` with `ja` to the skip) gets a bookmark: if slot 5 of the mode says that k
    /// is final (`final_step(k, n, k)`), the failed step (+1104) becomes the last step (+1108), else k. The result is
    /// `true` if a stepper gets a bookmark.
    pub(crate) fn distance_handler_bookmark_failing_step(&self, handlers: &mut DistanceStepHandlers) -> bool {
        let relative = self.globals.resolutions.relative;
        let mut bookmarked = false;
        for stepper in handlers.handlers.iter_mut().flat_map(|h| h.steppers.iter_mut()) {
            if stepper.harder.is_some() {
                continue;
            }
            let Some(threshold) = stepper.kind.failing_step_threshold() else {
                continue;
            };
            let mode = stepper.mode;
            let x = (f64::from(mode.current) - 1.0) / f64::from(mode.n_steps) - threshold;
            if !jbe(-relative, x) {
                continue;
            }
            stepper.failed_step = if stepper.kind.final_step(mode.current, mode.n_steps, mode.current) {
                stepper.last_step
            } else {
                mode.current
            };
            bookmarked = true;
        }
        bookmarked
    }

    /// `DCM2_multi_step_handler::tidy_up` (0x9d0890): `DCM2_step_handler::tidy_up` (0x9d29c0) of each handler. For
    /// each stepper, a try-harder mode goes (refer to `drop_try_harder`), the last step becomes the current step, the
    /// current step becomes n, and the dimension data gets the value V and the offset O of the initialise again. O(s)
    /// in the steppers.
    pub(crate) fn distance_handler_tidy_up(&mut self, handlers: &mut DistanceStepHandlers) {
        for stepper in handlers.handlers.iter_mut().flat_map(|h| h.steppers.iter_mut()) {
            stepper.drop_try_harder();
            stepper.last_step = stepper.mode.current;
            stepper.mode.current = stepper.mode.n_steps;
            let data = self.data_mut(stepper.v);
            data.value = stepper.value;
            data.offset = stepper.offset;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The step counts of the three stepping types (0x9d08f0 and 0x9d0980) with L = 1e-8.
    #[test]
    fn the_step_counts_follow_the_two_functions() {
        let l = 1.0e-8;
        // r = 4: ceil(2) + 2.
        assert_eq!(SteppingType::Linear.n_steps(l, 1.0, 4.0), 4);
        assert_eq!(SteppingType::Linear.n_steps(l, 4.0, 1.0), 4);
        // r = 400 is not less than 324.
        assert_eq!(SteppingType::Linear.n_steps(l, 1.0, 400.0), 20);
        // A negative ratio gives the sqrt NaN, thus i32::MIN + 2.
        assert_eq!(SteppingType::Linear.n_steps(l, 1.0, -4.0), i32::MIN + 2);
        assert_eq!(SteppingType::Increasing.n_steps(l, 1.0, 5.5), 5);
        assert_eq!(SteppingType::Decreasing.n_steps(l, 21.0, 1.0), 20);
        assert_eq!(SteppingType::Decreasing.n_steps(l, 1.0e-9, 1.0), 20);
    }

    /// The steps of the three stepping types (0x9d0650, 0x9d0680, 0x9d0670) and their final tests.
    #[test]
    fn the_steps_follow_the_three_types() {
        assert_eq!(SteppingType::Linear.new_step(2, 5), 3);
        assert_eq!(SteppingType::Increasing.new_step(3, 20), 7);
        assert_eq!(SteppingType::Decreasing.new_step(0, 5), 2);
        assert_eq!(SteppingType::Decreasing.new_step(2, 5), 3);
        assert!(SteppingType::Decreasing.final_step(4, 5, 4));
        assert!(SteppingType::Increasing.final_step(3, 5, 7));
        assert!(!SteppingType::Linear.final_step(3, 5, 4));
    }

    /// The valid tests of slot 2 with the size 1000.
    #[test]
    fn the_valid_tests_follow_slot_2() {
        assert!(SteppingType::Linear.valid(1000.0, 1.0, 2000.0));
        assert!(!SteppingType::Linear.valid(1000.0, 1.0, 2.0));
        assert!(SteppingType::Increasing.valid(1000.0, 1.0, 2.0));
        assert!(!SteppingType::Decreasing.valid(1000.0, 1.0, 2.0));
        assert!(SteppingType::Decreasing.valid(1000.0, 2.0, 1.0));
        // |m| > |v| is false for a NaN v (`jbe` is taken).
        assert!(!SteppingType::Decreasing.valid(1000.0, 2.0, f64::NAN));
    }
}
