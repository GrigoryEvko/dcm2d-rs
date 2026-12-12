//! The compute in steps of the angle step handler (task S.2): `DCM2_idimension_system::compute_in_steps`
//! (0x64c620), `compute_in_steps_inner` (0x64c450), the angle steppers, the status cache, and `reset_during_steps`
//! (0x64c3b0).
//!
//! `initialise_step_handlers(true)` (0x635df0) makes a `DCM2_angle_step_handler` for the ANGLEs whose value is π/4
//! or more from their measure (`System::angle_step_handler`). Each ANGLE gets a `DCM2_angle_stepper`.
//! `compute_resolved` (0x64c890) then computes the plan one time for each step: each step moves the value of each
//! ANGLE by one part of the change, from the measure to the value. The last step gives the value again (with the
//! rounding of the increments).
//!
//! The vtable slots of the handler (0xd99ab8, the base `DCM2_step_handler`): 2 `is_needed`, 3 `zero`, 4 `tidy_up`, 5
//! `increment`, 6 `initialise_for_compute`, and 7 `bookmark_failing_step`. Each stepper has only the default angle
//! mode (`DCM2_default_ang_step_mode`, the mode 2, vtable 0xd99838): `DCM2_angle_stepper::create_step_mode`
//! (0x9d2f30) makes no mode 1 (`try_harder`). `CSWTCH_474` (0xba6617, the bytes 1, 0, 0) gives `false` for the mode 2,
//! thus `bookmark_failing_step` gives `false`, and the failed step of a stepper (+1104) stays −1.
//!
//! The distance handler (+2760, `make_distance_handler`, 0x9d5a40) is in the module `distance_steps`. `compute_resolved`
//! gives it to `compute_in_steps(false, …)` after a compute that is not complete.

use std::f64::consts::PI;

use dcm_frustum::app::Application;

use super::super::nodes::{Bond, DNode, GNode, RNode, RadiusBond};
use super::super::p_node::PNode;
use super::super::{Partition, System, e_node::ENode, edit::status_slot};
use crate::model::arena::Id;
use crate::model::list::nodes_of;
use crate::model::scalar_freedom;
use crate::model::status::TStatus;
use crate::numeric::cache::{HelpPointCopy, HelpPointEntry};

/// The internal status `RESOLVED` of `DCM2_g_node_list::reset_status` (0x728ed0).
const RESOLVED: i32 = 11;

/// `DCM2_default_ang_step_mode` (0x28 bytes, vtable 0xd99838) of an angle stepper.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct AngleStepMode {
    /// The step count n (+8)
    pub n_steps: i32,
    /// The value increment (+16): (V − m) / n
    pub value_increment: f64,
    /// The offset increment (+24): O / n
    pub offset_increment: f64,
    /// The current step k (+32)
    pub current: i32,
}

impl AngleStepMode {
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

/// `DCM2_angle_stepper` (0x460 bytes, vtable 0xd99900) of one ANGLE.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct AngleStepper {
    /// The d node of the ANGLE (+1072)
    pub d: Id<DNode>,
    /// The measure m (+1080), in the range of O + V ± π
    pub measured: f64,
    /// The value V of the dimension data (+48 of the data) at the initialise (+1088)
    pub value: f64,
    /// The offset O of the dimension data (+112 of the data) at the initialise (+1096)
    pub offset: f64,
    /// The last step (+1108): the step at the last `tidy_up`, or the final step of the last increment
    pub last_step: i32,
    /// The mode (+1064)
    pub mode: AngleStepMode,
}

impl AngleStepper {
    /// The values of the constructor (0x9d3de0) before its measure: 0.0 for m, V, and O, −1 for the failed step
    /// (+1104), and 0 for the last step (+1108). O(1).
    #[must_use]
    pub fn new(d: Id<DNode>) -> Self {
        Self {
            d,
            measured: 0.0,
            value: 0.0,
            offset: 0.0,
            last_step: 0,
            mode: AngleStepMode::default(),
        }
    }
}

/// `DCM2_angle_step_handler` (0x20 bytes, vtable 0xd99ab8): the steppers (+8) in the sequence of the reads of the
/// handler, and the step count (+16).
#[derive(Clone, PartialEq, Debug, Default)]
pub struct AngleStepHandler {
    /// The steppers, in the sequence of the two d lists
    pub steppers: Vec<AngleStepper>,
    /// The step count (+16): the maximum of the counts of the ANGLEs
    pub n_steps: i32,
}

/// The step handler of `compute_in_steps(a1, …)` (0x64c620): the angle handler (+2768) for `a1` true, the distance
/// handler (+2760) for `a1` false.
#[derive(Debug)]
pub enum StepHandler<'a> {
    /// The angle step handler
    Angle(&'a mut AngleStepHandler),
    /// The multi handler of the three distance step handlers
    Distance(&'a mut super::distance_steps::DistanceStepHandlers),
}

/// The internal statuses of one g node in the status cache.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
struct NodeEntry {
    /// The g node
    g: Id<GNode>,
    /// `DCM2_s_node::status` (0x9d6f90)
    status: i32,
    /// `DCM2_g_node::t_status` (0x5f5480)
    t_status: TStatus,
    /// Slot 254 (`positioned`)
    positioned: bool,
    /// Bit 0 of the flag word +488
    flag: bool,
}

/// `DCM2_status_cache` (0x9d1560, 0x9d1290) of a partition. Each vector holds the entries in the sequence of `read`:
/// `store` pushes the entries onto stacks, and `read` reads each stack from the top.
#[derive(Clone, PartialEq, Debug, Default)]
pub struct StatusCache {
    /// The g nodes of the resolved list (+72). The port has no member list (slot 26).
    nodes: Vec<NodeEntry>,
    /// The bonds (+168) of each g node and their passive state (+52)
    bonds: Vec<(Id<Bond>, bool)>,
    /// The radius bonds (+176) of each g node and their passive state (+52)
    radius_bonds: Vec<(Id<RadiusBond>, bool)>,
    /// The d nodes of the dimension list (+104) and of the system dimension list (+144) and their statuses
    d_nodes: Vec<(Id<DNode>, i32)>,
    /// The r nodes of the radius list (+160) and of the system radius list (+152) and their statuses
    r_nodes: Vec<(Id<RNode>, i32)>,
    /// The e nodes of the equation list (+184) and their statuses. The port has no system equation list (+200).
    e_nodes: Vec<(Id<ENode>, i32)>,
    /// The p nodes of the p list (slot 27) of each g node and their statuses
    p_nodes: Vec<(Id<PNode>, i32)>,
}

impl<F: Application> System<F> {
    /// `DCM2_dimension_stepper_base::initialise(n)` (0x9d2ae0) of each stepper:
    /// `DCM2_step_handler::initialise_for_compute` (slot 6, 0x9d2c60). O(s) in the steppers.
    ///
    /// For each stepper: m = slot 93 of the ANGLE ([`Self::angle_measure`]), V = +48 and O = +112 of the dimension
    /// data. Then `modify_initial_value` (slot 8, 0x9d09e0) maps m into the range O + V ± π, and the default mode
    /// (`get_default_step_mode`, 0x9d2f90) gets `initialise(n, V − m, O, 0)` with the step count n of the handler.
    ///
    /// # Panics
    ///
    /// If slot 93 does not measure the ANGLE, and for the panics of [`Self::angle_measure`].
    pub(crate) fn angle_handler_initialise_for_compute(&self, handler: &mut AngleStepHandler) {
        let n = handler.n_steps;
        for stepper in &mut handler.steppers {
            stepper.measured = self
                .angle_measure(stepper.d)
                .expect("slot 93 measures an ANGLE of two lines");
            let data = &self.d_nodes[stepper.d].data;
            (stepper.value, stepper.offset) = (data.value, data.offset);
            let centre = stepper.offset + stepper.value;
            stepper.measured = super::super::patterns::map_into_range(stepper.measured, centre - PI, centre + PI);
            stepper
                .mode
                .initialise(n, stepper.value - stepper.measured, stepper.offset, 0);
        }
    }

    /// `DCM2_step_handler::zero` (slot 3, 0x9d0d20): for each stepper, the current step becomes 0, the value of the
    /// dimension data becomes m, and the offset becomes 0.0. O(s) in the steppers.
    fn angle_handler_zero(&mut self, handler: &mut AngleStepHandler) {
        for stepper in &mut handler.steppers {
            stepper.mode.current = 0;
            let data = &mut self.d_nodes[stepper.d].data;
            data.value = stepper.measured;
            data.offset = 0.0;
        }
    }

    /// `DCM2_step_handler::increment` (slot 5, 0x9d3be0): `DCM2_dimension_stepper_base::increment` (0x9d39d0) of each
    /// stepper whose current step is less than its count. The result is `true` if a stepper moved. O(s) in the
    /// steppers.
    ///
    /// The new step is k + 1 (`calculate_new_step`, 0x9d0460). If it is not less than n (`final_step`, 0x9d0470), the
    /// last step (+1108) becomes the new step, and the new step becomes n. The value of the dimension data becomes
    /// `(double) k · Δv + m` and the offset `(double) k · Δo` (`mulsd`, then `addsd`, 0x9d3a6c to 0x9d3a95).
    fn angle_handler_increment(&mut self, handler: &mut AngleStepHandler) -> bool {
        let mut moved = false;
        for stepper in &mut handler.steppers {
            let mode = &mut stepper.mode;
            if mode.current >= mode.n_steps {
                continue;
            }
            let mut step = mode.current + 1;
            if mode.n_steps <= step {
                stepper.last_step = step;
                step = mode.n_steps;
            }
            mode.current = step;
            let k = f64::from(step);
            let data = &mut self.d_nodes[stepper.d].data;
            data.value = k * mode.value_increment + stepper.measured;
            data.offset = k * mode.offset_increment;
            moved = true;
        }
        moved
    }

    /// `DCM2_step_handler::tidy_up` (slot 4, 0x9d29c0): for each stepper, the last step becomes the current step,
    /// the current step becomes n, and the dimension data gets the value V and the offset O of the initialise again.
    /// O(s) in the steppers.
    pub(crate) fn angle_handler_tidy_up(&mut self, handler: &mut AngleStepHandler) {
        for stepper in &mut handler.steppers {
            stepper.last_step = stepper.mode.current;
            stepper.mode.current = stepper.mode.n_steps;
            let data = &mut self.d_nodes[stepper.d].data;
            data.value = stepper.value;
            data.offset = stepper.offset;
        }
    }

    /// `DCM2_status_cache::store(p)` (0x9d1560). O(n + b) in the nodes and the bonds.
    ///
    /// The g nodes of the resolved list from the head go onto the g stack, and the p nodes of the p list of each node
    /// (slot 27, +184) onto the p stack. Then, for each g node from the top of the g stack, its bonds (+168) and its
    /// radius bonds (+176) from the head go onto their stacks. Then the d nodes, the r nodes, and the e nodes of the
    /// lists +104, +144, +160, +152, +184, and +200 go onto the s stack. The values are the internal status, the t
    /// status, slot 254, and bit 0 of +488 of each g node, the passive state +52 of each bond, and the status of each
    /// other node.
    pub(crate) fn store_status_cache(&self, p: Id<Partition>) -> StatusCache {
        let partition = &self.partitions[p];
        let k = status_slot(self.globals.apply_state.0);
        let slot = self.globals.apply_state.slot();
        let resolved = nodes_of(&self.g_nodes, &self.g_lists, partition.resolved);
        let mut cache = StatusCache::default();
        for &g in &resolved {
            for x in self.p_nodes_of_g(g) {
                cache.p_nodes.push((x, self.p_nodes.nodes[x].s_status[k]));
            }
        }
        for &g in resolved.iter().rev() {
            let node = &self.g_nodes[g];
            cache.nodes.push(NodeEntry {
                g,
                status: node.s_status[k],
                t_status: node.t_status[slot],
                positioned: self.split_nodes.positioned.contains(&g),
                flag: node.flags & 1 != 0,
            });
            for h in nodes_of(&self.bonds, &self.bond_lists, node.bonds) {
                cache.bonds.push((h, self.bonds[h].passive));
            }
            if let Some(list) = node.radius_bonds {
                for h in nodes_of(&self.radius_bonds, &self.radius_bond_lists, list) {
                    cache.radius_bonds.push((h, self.radius_bonds[h].passive));
                }
            }
        }
        for list in [partition.dimensions, partition.system_dimensions] {
            for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
                cache.d_nodes.push((d, self.d_nodes[d].s_status[k]));
            }
        }
        for list in [partition.radii, partition.system_radii].into_iter().flatten() {
            for r in nodes_of(&self.r_nodes, &self.r_lists, list) {
                cache.r_nodes.push((r, self.r_nodes[r].s_status[k]));
            }
        }
        if let Some(list) = partition.equations {
            for e in nodes_of(&self.e_nodes, &self.e_lists, list) {
                cache.e_nodes.push((e, self.e_nodes[e].s_status[k]));
            }
        }
        // The g stack is in its sequence of reads. Each other stack is read from the top.
        cache.p_nodes.reverse();
        cache.bonds.reverse();
        cache.radius_bonds.reverse();
        cache.d_nodes.reverse();
        cache.r_nodes.reverse();
        cache.e_nodes.reverse();
        cache
    }

    /// `DCM2_status_cache::read()` (0x9d1290). O(n + b) in the nodes and the bonds.
    ///
    /// 1. Each g node: slot 29 (`set_status(st, false)`, [`Self::set_node_status`]), `set_t_status`, slot 52
    ///    (`set_positioned`) or slot 53 (`reset_positioned`), and bit 0 of +488.
    /// 2. Each bond: `DCM2_h_node::activate` or `passify` ([`Self::activate_bond`], [`Self::passify_bond`]).
    /// 3. Each radius bond: `DCM2_ap_node::activate` or `DCM2_hr_node::passify`.
    /// 4. Each node of the s stack, then each p node: slot 29 (`DCM2_s_node::set_status`).
    pub(crate) fn read_status_cache(&mut self, cache: &StatusCache) {
        let k = status_slot(self.globals.apply_state.0);
        let slot = self.globals.apply_state.slot();
        for entry in &cache.nodes {
            self.set_node_status(entry.g, entry.status);
            self.g_nodes[entry.g].t_status[slot] = entry.t_status;
            if entry.positioned {
                self.split_nodes.positioned.insert(entry.g);
            } else {
                self.reset_positioned(entry.g);
            }
            let node = &mut self.g_nodes[entry.g];
            node.flags = (node.flags & !1) | u32::from(entry.flag);
        }
        for &(h, passive) in &cache.bonds {
            if passive {
                self.passify_bond(h);
            } else {
                self.activate_bond(h);
            }
        }
        for &(h, passive) in &cache.radius_bonds {
            if passive {
                self.passify_radius_bond(h);
            } else {
                self.activate_radius_bond(h);
            }
        }
        for &(d, status) in &cache.d_nodes {
            self.set_d_status(d, status);
        }
        for &(r, status) in &cache.r_nodes {
            self.r_nodes[r].s_status[k] = status;
        }
        for &(e, status) in &cache.e_nodes {
            self.set_e_status(e, status);
        }
        for &(x, status) in &cache.p_nodes {
            self.p_nodes.nodes[x].s_status[k] = status;
        }
    }

    /// `DCM2_idimension_system::reset_during_steps()` (0x64c3b0). O(n + d) in the nodes and the d nodes, plus the
    /// jiggle.
    ///
    /// 1. `DCM2_g_node_list::reset_transforms` (0x728a00) on the resolved list: slot 27 (`reset_transform(false)`,
    ///    [`Self::reset_transform`]) of slot 20 (`geometry_freedom`) of the geometry of each node, and after a node
    ///    with a member list (slot 26, a set of the application) the same walk of that list ([`Self::g_list_tree`]).
    ///    Measured with `gdb` in the `matrix` session of the seed 2121: in the `re_evaluate` after the edit of two
    ///    DISTANCE values, each `reset_during_steps` resets the line 5, a member of a set (the walk calls itself).
    /// 2. `unlock_help_points_for_compute` (0x72e490) on the dimension list and the system dimension list:
    ///    `DCM2_dimension_data::unlock_for_compute` (0x3864a0) writes 0 into +32 of each help object.
    /// 3. In a state of [`Self::jiggled_geometries_compute`] (the evaluator +3280 is null):
    ///    [`Self::jiggle_resolved_list`] with the size 1.0.
    /// 4. `unlock_help_points` (0x62e260) on the two lists: a help object of a d node with help points
    ///    (`n_help_points`) whose +28 or +32 is 1 gets 0 at +32.
    ///
    /// The geometry of an equal size and of a variable g node is a scalar freedom: its slot 27 is
    /// [`crate::model::scalar_freedom::reset_transform`] (0x599a60).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::reset_transform`] and of the jiggle.
    pub(crate) fn reset_during_steps(&mut self, p: Id<Partition>) {
        let (state, undone) = (self.globals.apply_state, self.globals.prepare_undone);
        let epsilon = self.globals.resolutions.relative;
        for g in self.g_list_tree(self.partitions[p].resolved) {
            if let Some(size) = self.g_nodes[g].equal_size.as_deref_mut() {
                let undo = size.undo_for_dynamic;
                scalar_freedom::reset_transform(&mut size.transforms, state, false, undo, undone, epsilon);
            } else if self.is_variable_g(g) {
                let (transforms, undo) = self.variable_g_transforms_mut(g);
                scalar_freedom::reset_transform(transforms, state, false, undo, undone, epsilon);
            } else {
                self.reset_transform(g, false);
            }
        }
        for d in self.step_d_nodes(p) {
            self.unlock_help_object(d, false);
        }
        if self.jiggled_geometries_compute() {
            self.jiggle_resolved_list(p, 1.0);
        }
        for d in self.step_d_nodes(p) {
            self.unlock_help_object(d, true);
        }
    }

    /// The d nodes of the dimension list (+104), then of the system dimension list (+144), from the heads. O(d).
    fn step_d_nodes(&self, p: Id<Partition>) -> Vec<Id<DNode>> {
        let partition = &self.partitions[p];
        [partition.dimensions, partition.system_dimensions]
            .into_iter()
            .flat_map(|l| nodes_of(&self.d_nodes, &self.d_lists, l))
            .collect()
    }

    /// Write 0 into +32 of the help object of each end of the dimension data of `d`. With `locked`, only a d node
    /// with help points and a help object whose +28 or +32 is 1 (`unlock_help_points`, 0x62e260). Else each help
    /// object (`unlock_for_compute`, 0x3864a0). O(1).
    fn unlock_help_object(&mut self, d: Id<DNode>, locked: bool) {
        let data = &mut self.d_nodes[d].data;
        let help = (0..2)
            .filter(|&end| data.parameters[end].is_some() || data.vectors[end].is_some())
            .count();
        if locked && help == 0 {
            return;
        }
        for end in 0..2 {
            let words = match (&mut data.parameters[end], &mut data.vectors[end]) {
                (Some(e), _) => Some((e.help.dword_28, &mut e.help.dword_32)),
                (None, Some(e)) => Some((e.dword_28, &mut e.dword_32)),
                (None, None) => None,
            };
            if let Some((word_28, word_32)) = words
                && (!locked || word_28 == 1 || *word_32 == 1)
            {
                *word_32 = 0;
            }
        }
    }

    /// The help point cache of `compute_in_steps` (`DCM2_hp_cache::add`, 0x61cc40): a copy of the help object of
    /// each end (`DCM2_d_node::enquire_help_point(h)`, 0x407620: end 0 for the bond +120, end 1 for its pair) of
    /// each d node of the dimension list and of the system dimension list. An end with no help object gives no copy.
    /// O(d).
    fn step_help_point_copies(&self, p: Id<Partition>) -> Vec<HelpPointEntry> {
        let mut copies = Vec::new();
        for d in self.step_d_nodes(p) {
            let data = &self.d_nodes[d].data;
            for end in 0..2 {
                let copy = match (&data.parameters[end], &data.vectors[end]) {
                    (Some(e), _) => HelpPointCopy::Parameter(e.help),
                    (None, Some(e)) => HelpPointCopy::Vector(e.help),
                    (None, None) => continue,
                };
                copies.push(HelpPointEntry { d, end, copy });
            }
        }
        copies
    }

    /// `DCM2_g_node_list::reset_status()` (0x728ed0) on the resolved list: each node gets `RESOLVED`. Slot 96
    /// (`set_member_statuses`) of a plain node has no body. O(n).
    fn reset_resolved_statuses(&mut self, p: Id<Partition>) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].resolved) {
            self.set_g_status(g, RESOLVED);
        }
    }

    /// Slot 3 (`zero`) of a step handler. O(s) in the steppers.
    fn step_handler_zero(&mut self, handler: &mut StepHandler<'_>) {
        match handler {
            StepHandler::Angle(h) => self.angle_handler_zero(h),
            StepHandler::Distance(h) => self.distance_handler_zero(h),
        }
    }

    /// Slot 5 (`increment`) of a step handler. O(s) in the steppers.
    fn step_handler_increment(&mut self, p: Id<Partition>, handler: &mut StepHandler<'_>) -> bool {
        match handler {
            StepHandler::Angle(h) => self.angle_handler_increment(h),
            StepHandler::Distance(h) => self.distance_handler_increment(p, h),
        }
    }

    /// Slot 7 (`bookmark_failing_step`) of a step handler. The default angle mode (mode 2) has the byte 0 in
    /// `CSWTCH_474` (0xba6617, the bytes 1, 0, 0), thus the angle handler gives `false`. O(s) in the steppers.
    fn step_handler_bookmark_failing_step(&self, handler: &mut StepHandler<'_>) -> bool {
        match handler {
            StepHandler::Angle(_) => false,
            StepHandler::Distance(h) => self.distance_handler_bookmark_failing_step(h),
        }
    }

    /// Slot 4 (`tidy_up`) of a step handler: `DCM2_step_handler_auto_tidy_up` gives it. O(s) in the steppers.
    fn step_handler_tidy_up(&mut self, handler: &mut StepHandler<'_>) {
        match handler {
            StepHandler::Angle(h) => self.angle_handler_tidy_up(h),
            StepHandler::Distance(h) => self.distance_handler_tidy_up(h),
        }
    }

    /// `DCM2_idimension_system::compute_in_steps(angle, cache, jiggled, incremental)` (0x64c620): the angle handler
    /// (+2768) with `angle`, else the distance handler (+2760). The result is `false` after an abort. O(k·c) for k
    /// steps of a compute c.
    ///
    /// 1. The help point cache ([`Self::step_help_point_copies`]) of the two d lists.
    /// 2. [`Self::compute_in_steps_inner`] with `reset` true. Its result `false` gives `false`. A complete compute
    ///    (+2813) gives `true`. After a bookmark of a failing step (slot 7, only a distance stepper), a second pass
    ///    follows the read of the status cache, [`Self::reset_during_steps`], and the restore of the help points.
    /// 3. Else `tidy_up` of the handler, +2813 = 1, the read of the status cache, [`Self::reset_during_steps`], the
    ///    restore of the help points, the status `RESOLVED` on the resolved list, and `do_the_compute`. If it is not
    ///    complete (and no abort) and `angle` is set, [`Self::compute_in_steps_inner`] with `reset` false gives the
    ///    result.
    ///
    /// `DCM2_step_handler_auto_tidy_up` gives `tidy_up` of the handler at the end of each pass of the inner function.
    pub(crate) fn compute_in_steps(
        &mut self,
        p: Id<Partition>,
        handler: &mut StepHandler<'_>,
        cache: &StatusCache,
        jiggled: bool,
        incremental: bool,
    ) -> bool {
        let angle = matches!(handler, StepHandler::Angle(_));
        let copies = self.step_help_point_copies(p);
        for pass in 1..=2 {
            let mut bookmark = false;
            let ok = self.compute_in_steps_inner(p, handler, cache, jiggled, incremental, true, &mut bookmark);
            if !ok || self.partitions[p].compute_complete {
                self.step_handler_tidy_up(handler);
                return ok;
            }
            if !bookmark || pass != 1 {
                break;
            }
            self.read_status_cache(cache);
            self.reset_during_steps(p);
            self.restore_help_points(&copies);
        }
        self.step_handler_tidy_up(handler);
        self.partitions[p].compute_complete = true;
        self.read_status_cache(cache);
        self.reset_during_steps(p);
        self.restore_help_points(&copies);
        self.reset_resolved_statuses(p);
        let complete = self.do_the_compute(p, jiggled, incremental);
        if !complete || self.partitions[p].compute_complete || !angle {
            return complete;
        }
        let ok = self.compute_in_steps_inner(p, handler, cache, jiggled, incremental, false, &mut false);
        self.step_handler_tidy_up(handler);
        ok
    }

    /// `DCM2_idimension_system::compute_in_steps_inner(angle, cache, handler, jiggled, incremental, reset, &bookmark)`
    /// (0x64c450). The result is `false` after an abort in `do_the_compute`. O(k·c) for k steps of a compute c.
    ///
    /// The byte +2753 is 1 during the function (`DCM2_set_compute_in_steps_tidy_up`). First `zero` of the handler,
    /// the step counter +2756 = 0 ([`Partition::step_count`]), and +2813 = 1. Then, while `increment` moves a
    /// stepper:
    ///
    /// 1. After the first step (the counter is not 0): with `angle` and `reset`, [`Self::reset_during_steps`]. Then
    ///    the read of the status cache.
    /// 2. The counter increases, the resolved list gets the status `RESOLVED`, and `do_the_compute` runs. The counter
    ///    keeps its value after the function.
    /// 3. A compute that is not complete (+2813 = 0) stops the loop with the result `true`, and `bookmark` gets slot 7
    ///    (`bookmark_failing_step`) of the handler.
    ///
    /// At the end, the destructor of `DCM2_set_compute_in_steps_tidy_up` writes 0 into +2753 and +2754.
    /// 4. `update_help_points` on the dimension list and the system dimension list.
    #[allow(clippy::too_many_arguments, reason = "the arguments of the original")]
    fn compute_in_steps_inner(
        &mut self,
        p: Id<Partition>,
        handler: &mut StepHandler<'_>,
        cache: &StatusCache,
        jiggled: bool,
        incremental: bool,
        reset: bool,
        bookmark: &mut bool,
    ) -> bool {
        let angle = matches!(handler, StepHandler::Angle(_));
        self.partitions[p].compute_in_steps = true;
        self.step_handler_zero(handler);
        self.partitions[p].step_count = 0;
        self.partitions[p].compute_complete = true;
        let ok = loop {
            if !self.step_handler_increment(p, handler) {
                break true;
            }
            if self.partitions[p].step_count != 0 {
                if angle && reset {
                    self.reset_during_steps(p);
                }
                self.read_status_cache(cache);
            }
            self.partitions[p].step_count = self.partitions[p].step_count.wrapping_add(1);
            self.reset_resolved_statuses(p);
            if !self.do_the_compute(p, jiggled, incremental) {
                break false;
            }
            if !self.partitions[p].compute_complete {
                *bookmark = self.step_handler_bookmark_failing_step(handler);
                break true;
            }
            self.update_help_points(p);
        };
        self.partitions[p].compute_in_steps = false;
        self.partitions[p].try_harder_steps = false;
        ok
    }
}

#[cfg(test)]
mod tests;
