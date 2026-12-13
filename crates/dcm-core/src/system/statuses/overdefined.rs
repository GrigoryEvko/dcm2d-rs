//! The over-defined path of `process_statuses` (0x6480f0): the selection of the constraint loops and the angle
//! loops (notes section 74.3).
//!
//! Each constructor of `DCM2_constraint_loop` (0x316480, 0x3163b0, 0x317620) puts the loop into the loop list of its
//! partition (+256). The port keeps no loop list: each rule that makes a loop keeps its members in a field of
//! `PlanState` (for example `copy_bond_loops`), and `old_algorithm` reads these fields. The loop that slot 89 of a
//! SYMMETRIC d node (0x413700) makes is in `symmetry_star_loops`. `gdb` measured no call
//! of the three constructors in `x2_comsol_spline` and in `b3_comsol_spline`: the `InterpolationCurve` of x2 makes no
//! constraint loop.
//!
//! The manager globals bytes +29 and +30 and the partition byte +3274 are 0: the constructors (0x5a6ba0 and
//! 0x63ed40) write 0, and the port has no writer. Manager slot 21 (`configuring_state`) is the base function, thus
//! the manager is not in the configuring state.

pub mod loop_paths;
pub mod one_point;

use std::collections::BTreeSet;

use dcm_frustum::app::Application;

use super::super::nodes::{DNode, RNode};
use super::super::{Partition, System};
use crate::model::arena::Id;
use crate::model::list::{NodeList, nodes_of};
use crate::options::keys;

/// The key of option 17302 (`FV73_OD_STATUSES`, default 1).
const V73_OD_STATUSES: i32 = 17302;
/// The key of option 1000550 (`FEARLY_X2D_OD_STATUSES`, default 1).
const EARLY_X2D_OD_STATUSES: i32 = 1_000_550;
/// The key of option 1038700 (`FX2D_CONSTRAINT_LOOPS_PHASE_2`, default 0).
const X2D_CONSTRAINT_LOOPS_PHASE_2: i32 = 1_038_700;
/// The public d status `D_OVER_DEFINED`.
const D_OVER_DEFINED: i32 = 3;
/// The property bit (+284) that `process_overdefined_angle_loops` reads: the internal types 4 and 5.
const ANGLE_LOOP_PROPERTY: i32 = 8;
/// The bond type of `process_overdefined_angle_loops`: the bit of [`ANGLE_LOOP_PROPERTY`].
const ANGLE_BOND_TYPE: u32 = 3;
/// The bit 1 of the d node flag word +296: the d node is between two fixed geometries.
const D_BETWEEN_FIXED: u32 = 2;
/// The public g status `G_OVER_DEFINED`.
const G_OVER_DEFINED: i32 = 3;

/// A member of a `DCM2_constraint_loop` (`DCM2_constraint_loop_member`, 0x40 bytes): a v node.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
enum LoopMember {
    /// A d node
    D(Id<DNode>),
    /// An r node, for example the lock r node of a lock direction
    R(Id<RNode>),
}

/// The algorithm that `DCM2_constraint_loop_list::set_statuses()` (0x31bf10) selects.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum LoopAlgorithm {
    /// `old_algorithm` (0x319750): it runs only if the loop list has a head
    Old,
    /// `new_algorithm` (0x31bc10)
    New,
    /// `algorithm_three` (0x31bd50): only for the manager globals byte +29
    Three,
}

impl<F: Application> System<F> {
    /// `DCM2_idimension_system::use_constraint_loops_for_od_statuses()` (0x3162d0). O(1).
    ///
    /// The result is `true` for the manager globals byte +30, for option 1038100 (`FX2D_BEHAVIOUR`), or for the
    /// partition byte +3274. Else, if manager slot 21 (`configuring_state`) gives 0, the result is option 1000550
    /// (`FEARLY_X2D_OD_STATUSES`). The two bytes are 0 and the manager is not configuring, thus the result is
    /// option 1038100 or option 1000550. The default is `true`, and the notes section 74.3 tells the opposite.
    #[must_use]
    pub fn use_constraint_loops_for_od_statuses(&self) -> bool {
        let options = &self.globals.options;
        options.flag(keys::X2D_BEHAVIOUR) || options.flag(EARLY_X2D_OD_STATUSES)
    }

    /// `DCM2_idimension_system::collect_constraint_loops(a1) const` (0x316130): `true` if the loops of the kind `a1`
    /// are permitted. The function makes no loop. O(1).
    ///
    /// 1. The last command (+2800) 8 or 9 gives `false`. Option 17302 (`FV73_OD_STATUSES`) 0 gives `false`.
    /// 2. Without option 1038700 (`FX2D_CONSTRAINT_LOOPS_PHASE_2`): option 1038100 gives `a1 <= 1`. Else option
    ///    1000550 gives `a1 == 0`, and its absence gives `false`.
    /// 3. With option 1038700: `a1 <= 1`, and for `a1 == 2` the byte +30 or option 1038700, thus `true`.
    ///
    /// The compares of `a1` are signed.
    #[must_use]
    pub fn collect_constraint_loops(&self, p: Id<Partition>, a1: i32) -> bool {
        let options = &self.globals.options;
        if matches!(self.partitions[p].last_command, 8 | 9) || !options.flag(V73_OD_STATUSES) {
            return false;
        }
        if !options.flag(X2D_CONSTRAINT_LOOPS_PHASE_2) {
            if options.flag(keys::X2D_BEHAVIOUR) {
                return a1 <= 1;
            }
            return options.flag(EARLY_X2D_OD_STATUSES) && a1 == 0;
        }
        a1 <= 2
    }

    /// The selection of `DCM2_constraint_loop_list::set_statuses()` (0x31bf10). O(1).
    ///
    /// The byte +29 gives [`LoopAlgorithm::Three`]. The last command 8 or 9, or option 17302 at 0, gives
    /// [`LoopAlgorithm::Old`]. Then the byte +3274, the byte +30, or option 1038700 gives [`LoopAlgorithm::New`]. Each
    /// other path gives [`LoopAlgorithm::Old`]. The path without option 1038100 reads option 1000550, but the jump at
    /// 0x31c0b9 ignores the value.
    #[must_use]
    pub fn select_loop_algorithm(&self, p: Id<Partition>) -> LoopAlgorithm {
        let options = &self.globals.options;
        if matches!(self.partitions[p].last_command, 8 | 9) || !options.flag(V73_OD_STATUSES) {
            return LoopAlgorithm::Old;
        }
        if options.flag(X2D_CONSTRAINT_LOOPS_PHASE_2) {
            LoopAlgorithm::New
        } else {
            LoopAlgorithm::Old
        }
    }

    /// `DCM2_constraint_loop_list::set_statuses()` (0x31bf10) on the loop list of the partition (+256). The result is
    /// the selected algorithm. O(L·m + v) for L loops with m members.
    ///
    /// [`LoopAlgorithm::Old`] is [`Self::old_algorithm`].
    ///
    /// # Panics
    ///
    /// For `new_algorithm` (option 1038700) and `algorithm_three`: task K.2.
    pub fn set_loop_statuses(&mut self, p: Id<Partition>) -> LoopAlgorithm {
        let algorithm = self.select_loop_algorithm(p);
        assert!(
            algorithm == LoopAlgorithm::Old,
            "{algorithm:?} of DCM2_constraint_loop_list::set_statuses (0x31bf10) comes with task K.2"
        );
        self.old_algorithm(p);
        algorithm
    }

    /// `DCM2_constraint_loop_list::old_algorithm()` (0x319750) on the loops of `constraint_loops`. O(L·m + v)
    /// for L loops with m members.
    ///
    /// The original does two passes over the loop list from the head:
    ///
    /// 1. `set_statuses_from_node_statuses` (0x319530): a loop with a member whose internal status gives the d status
    ///    3 (`node_status_to_d_node_status`) becomes `OVER_DEF` (+104 = 3). Each member gets slot 44
    ///    (`override_output_status`, 0xb853e0) with slot 42 (`compute_output_status(3)`).
    /// 2. `update_statuses_from_output_statuses` (0x319660) on each loop that is not `OVER_DEF`: a member with the
    ///    public status 3 (+216) makes the loop `OVER_DEF`, with the same writes. A d node member with bit 1 of +296
    ///    (between fixed geometries, through slot 65 `actual_d_node`) does not count. Then each `OVER_DEF` loop that is
    ///    not in the loop flag goes into it, and `propagate_overdefined` (0x315650) gives slot 44 with 3 to each of its
    ///    members (one time for each top call, the v node flag). The walk continues through the loops of each member
    ///    (the v node list +176) that are not in the loop flag.
    ///
    /// Measured with `gdb` in `cad_348_30` and `cad_4552_30`: each loop of a symmetry star (the kind 2 of
    /// `prepare_for_resolve`, and the kind 3 of `split_angular`) has the SYMMETRIC d node itself (slot 324 of its class
    /// gives no rigid star) and the third d node of a star. Only slot 44 writes the statuses, with the value 3.
    ///
    /// Thus the result does not depend on the sequence of the loops: the `OVER_DEF` loops are the loops that share a
    /// member, directly or through other loops, with a loop of step 1 or with a loop that has a member with the public
    /// status 3 at the start. Each member of these loops gets the public status 3 last, because slot 44 writes +216
    /// with no test and no class overrides it. Slot 42 has no side effect. The port does these steps on the closure.
    pub fn old_algorithm(&mut self, p: Id<Partition>) {
        let loops = self.constraint_loops(p);
        let k = crate::system::edit::status_slot(self.globals.apply_state.0);
        let over_defined = |s: &Self, m: LoopMember| -> bool {
            let (internal, public, between_fixed) = match m {
                LoopMember::D(d) => {
                    let node = &s.d_nodes[d];
                    (node.s_status[k], node.status, node.flags & D_BETWEEN_FIXED != 0)
                }
                LoopMember::R(r) => {
                    let node = &s.r_nodes[r];
                    (node.s_status[k], node.status, false)
                }
            };
            crate::model::status::d_node_status_of(internal) == D_OVER_DEFINED
                || (!between_fixed && public == D_OVER_DEFINED)
        };
        let mut loops_of: std::collections::HashMap<LoopMember, Vec<usize>> = std::collections::HashMap::new();
        for (i, members) in loops.iter().enumerate() {
            for &m in members {
                loops_of.entry(m).or_default().push(i);
            }
        }
        let mut flagged = vec![false; loops.len()];
        let mut stack: Vec<usize> = (0..loops.len())
            .filter(|&i| loops[i].iter().any(|&m| over_defined(self, m)))
            .collect();
        while let Some(i) = stack.pop() {
            if std::mem::replace(&mut flagged[i], true) {
                continue;
            }
            for m in &loops[i] {
                stack.extend(loops_of[m].iter().copied().filter(|&j| !flagged[j]));
            }
        }
        for (members, _) in loops.iter().zip(&flagged).filter(|(_, f)| **f) {
            for &m in members {
                match m {
                    LoopMember::D(d) => self.d_nodes[d].status = D_OVER_DEFINED,
                    LoopMember::R(r) => self.r_nodes[r].status = D_OVER_DEFINED,
                }
            }
        }
    }

    /// The members of each constraint loop of the partition (+256), each loop in the sequence of its adds and with
    /// each member one time (the flag +96 of the loop). O(L·m²) for L loops with m members.
    ///
    /// The constructor with a v node (0x317620) adds the v node first. `add(v)` (0x3174e0) and `add_implied`
    /// (0x317e60) add a d node of a rigid star (slot 324, `rigid_star_d_node`) as the third d node of its star
    /// (+544). The members of each kind:
    ///
    /// - An equal distance (0x4664b0): the EQUAL_DISTANCE d node and its two internal d nodes.
    /// - A lock direction (0x942240): the lock r node and its PARALLEL.
    /// - A directed distance: the original DISTANCE, the d stack, and the r stack.
    /// - `copy_bond` (0x9b52f0): the d node and the copy (the implied d node), or the PARALLEL and its implied d node.
    /// - The other kinds: the d nodes that the port keeps, and the implied d node. The d nodes of each `add_path`
    ///   (0x318e10) come from the rule, which reads the path at the time of the call
    ///   ([`Self::add_path_steps`]).
    ///
    /// # Panics
    ///
    /// For a rigid star of a 2D pattern (task B.4).
    fn constraint_loops(&self, p: Id<Partition>) -> Vec<Vec<LoopMember>> {
        let plan = &self.partitions[p].plan;
        let mut loops: Vec<Vec<LoopMember>> = Vec::new();
        let mut push = |s: &Self, nodes: Vec<LoopMember>| {
            let mut members = Vec::with_capacity(nodes.len());
            for m in nodes {
                // The erase of a v node also erases its loop members (the list +176), thus an erased node is not a
                // member.
                let m = match m {
                    LoopMember::D(d) if s.d_nodes.contains(d) => LoopMember::D(s.loop_member_d(d)),
                    LoopMember::R(r) if s.r_nodes.contains(r) => LoopMember::R(r),
                    _ => continue,
                };
                if !members.contains(&m) {
                    members.push(m);
                }
            }
            loops.push(members);
        };
        let ds = |nodes: &[Id<DNode>]| nodes.iter().map(|&d| LoopMember::D(d)).collect::<Vec<_>>();
        for &[first, second] in &plan.equal_distance_loops {
            // The handler (+40) of a live internal d node gives the EQUAL_DISTANCE d node, and the handler (+24) of an
            // internal d node of an equal derivative gives the equal derivative d node.
            let owner = [first, second]
                .into_iter()
                .find_map(|x| match self.d_nodes.get(x)?.equal {
                    Some(crate::system::equal_distance::EqualLink::Handler { origin, .. }) => origin,
                    Some(crate::system::equal_distance::EqualLink::Derivative { origin, .. }) => Some(origin),
                    _ => None,
                });
            let mut nodes: Vec<LoopMember> = owner.into_iter().map(LoopMember::D).collect();
            nodes.extend(ds(&[first, second]));
            push(self, nodes);
        }
        for &parallel in &plan.lock_loops {
            let lock = self
                .r_nodes
                .iter()
                .find(|(_, r)| r.lock.as_ref().is_some_and(|l| l.constraint == Some(parallel)))
                .map(|(id, _)| id);
            let mut nodes: Vec<LoopMember> = lock.into_iter().map(LoopMember::R).collect();
            nodes.push(LoopMember::D(parallel));
            push(self, nodes);
        }
        for directed in &plan.directed_loops {
            let mut nodes = ds(&[directed.origin]);
            nodes.extend(ds(&directed.members));
            nodes.extend(directed.readouts.iter().map(|&r| LoopMember::R(r)));
            push(self, nodes);
        }
        for nodes in &plan.circle_on_line_loops {
            push(self, ds(nodes));
        }
        for record in &plan.rigid_radii_loops {
            let mut nodes: Vec<LoopMember> = record.radii.iter().map(|&r| LoopMember::R(r)).collect();
            nodes.push(LoopMember::D(record.implied));
            push(self, nodes);
        }
        for members in &plan.rigid_radius_loops {
            let nodes = members
                .iter()
                .map(|&v| match v {
                    crate::system::nodes::VNode::D(d) => LoopMember::D(d),
                    crate::system::nodes::VNode::R(r) => LoopMember::R(r),
                })
                .collect();
            push(self, nodes);
        }
        for record in &plan.concentric_point_loops {
            let mut nodes = ds(&record.members);
            nodes.push(LoopMember::D(record.implied));
            push(self, nodes);
        }
        for members in plan
            .zero_triangle_loops
            .iter()
            .chain(&plan.symmetry_identical_loops)
            .chain(&plan.symmetry_star_loops)
            .chain(plan.repeating_symmetric_loops.iter().map(|r| &r.members))
            .chain(&plan.half_hotdog_loops)
            .chain(&plan.circle_case_9_loops)
            .chain(&plan.self_symmetric_circle_loops)
            .chain(&plan.zero_radius_circle_loops)
            .chain(&plan.ed_case_14_loops)
            .chain(&plan.circle_symmetry_loops)
        {
            push(self, ds(members));
        }
        // The rules resolve each `add_path` at the time of the call ([`Self::add_path_steps`]), thus a record has no
        // path step.
        let added = |steps: &[crate::system::graph_rules::CircleLoopStep]| -> Vec<LoopMember> {
            steps
                .iter()
                .map(|step| match *step {
                    crate::system::graph_rules::CircleLoopStep::Add(d) => LoopMember::D(d),
                    crate::system::graph_rules::CircleLoopStep::Path(..) => {
                        unreachable!("a loop record has its add_path (0x318e10) steps resolved by its rule")
                    }
                })
                .collect()
        };
        for record in plan
            .circle_on_line_make_loops
            .iter()
            .chain(&plan.identical_circle_loops)
            .chain(&plan.identical_ellipse_loops)
        {
            let mut nodes = added(&record.steps);
            nodes.push(LoopMember::D(record.implied));
            push(self, nodes);
        }
        for pair in plan.copy_bond_loops.iter().chain(&plan.symmetry_ladder_loops) {
            push(self, ds(pair));
        }
        for record in &plan.zero_diamond_loops {
            let mut nodes = added(&record.steps);
            nodes.push(LoopMember::D(record.implied));
            push(self, nodes);
        }
        for record in &plan.pseudo_fixed_line_loops {
            push(self, added(&record.steps));
        }
        for record in plan
            .implied_coincidence_loops
            .iter()
            .chain(&plan.zero_equal_distance_loops)
        {
            let mut nodes = added(&record.steps);
            nodes.push(LoopMember::D(record.implied));
            push(self, nodes);
        }
        for members in plan
            .zero_radius_loops
            .iter()
            .chain(&plan.closed_circular_angle_loops)
            .chain(&plan.collapse_loops)
            .chain(&plan.conic_control_loops)
            .chain(&plan.singular_loops)
            .chain(&plan.pattern_misc_loops)
        {
            let nodes = members
                .iter()
                .map(|&v| match v {
                    crate::system::nodes::VNode::D(d) => LoopMember::D(d),
                    crate::system::nodes::VNode::R(r) => LoopMember::R(r),
                })
                .collect();
            push(self, nodes);
        }
        loops
    }

    /// The member of `add(d)` (0x3174e0): the third d node of the star (+544) for a d node of a rigid star (slot
    /// 324), else `d`. O(1).
    ///
    /// # Panics
    ///
    /// For a d node of a 2D pattern star (task B.4).
    fn loop_member_d(&self, d: Id<DNode>) -> Id<DNode> {
        use crate::system::star::StarKind;
        let Some(star) = self.star_of_d(d) else {
            return d;
        };
        match self.g_nodes[star].star.as_ref().map(|s| s.kind) {
            Some(StarKind::Symmetry | StarKind::Pattern | StarKind::EqualRelativeTransform) => {
                self.star_d_nodes(star)[2]
            }
            Some(StarKind::Midpoint) | None => d,
            Some(kind) => {
                panic!("DCM2_constraint_loop::add (0x3174e0) of a d node of a {kind:?} star comes with task B.4")
            }
        }
    }

    /// `DCM2_v_node_list::any_overdefined(false) const` (0x72fb00) on a d list: a node has the public status 3
    /// (`D_OVER_DEFINED`, +216). O(n).
    #[must_use]
    pub fn any_overdefined_d(&self, list: Id<NodeList<DNode>>) -> bool {
        nodes_of(&self.d_nodes, &self.d_lists, list)
            .into_iter()
            .any(|d| self.d_nodes[d].status == D_OVER_DEFINED)
    }

    /// `DCM2_idimension_system::any_overdefined(false)` (0x535800): a d node of the dimension list (+104) or an r node
    /// of the radius list (+160) has the public status 3 (`D_OVER_DEFINED`, +216), or the unresolved list (+80) is
    /// not empty. The equation list (+184) of the port is empty. O(n).
    ///
    /// The argument `true` reads the internal status 1, 2, or 3 (`DCM2_s_node::status`), but `process_statuses` gives
    /// `false`.
    #[must_use]
    pub fn any_overdefined(&self, p: Id<Partition>) -> bool {
        let partition = &self.partitions[p];
        self.any_overdefined_d(partition.dimensions)
            || !self.g_lists[partition.unresolved].is_empty()
            || partition.radii.is_some_and(|radii| {
                nodes_of(&self.r_nodes, &self.r_lists, radii)
                    .into_iter()
                    .any(|r| self.r_nodes[r].status == D_OVER_DEFINED)
            })
    }

    /// `DCM2_idimension_system::process_overdefined_angle_loops()` (0x634040). O(n + b) for each find, and the walk
    /// of the dimension list (+104) is O(n).
    ///
    /// 1. Each d node of the dimension list from the head that has no flag gets the flag (a new `DCM2_flag`).
    /// 2. A d node with the property bit 3 (byte +284) gets [`Self::find_one_point_components`] of the g node of its
    ///    first bond with the bond type 3.
    /// 3. For each component of each list, in the order of the lists: each d node, from the top of the stack of the
    ///    component, gets the flag. The component is over-defined if one of its d nodes has the public status 3
    ///    (`D_OVER_DEFINED`, +216) and no bit 1 in the flag word +296.
    /// 4. Each d node of an over-defined component, from the top, gets slot 43 (`set_output_status(3, null)`,
    ///    [`Self::set_d_output_status`]). Then the g nodes of its first and its second bond get slot 68
    ///    (`set_output_status(3)`, [`Self::set_output_status`]).
    /// 5. The two d lists (+104, +144) lose the flag (slot 4).
    ///
    /// Measured with `gdb` in step 62 of `c8_over_defined_rectangle`: one find from line 5 (the PARALLEL 20). Only the
    /// component of the PERPENDICULAR 22 (the status 3) is over-defined. Slot 43 is `DCM2_v_node::set_output_status`
    /// (0xb854d0), and slot 68 is `DCM2_g_node::set_output_status` (0x2771c0). The four statuses are 3 before the calls.
    ///
    /// # Panics
    ///
    /// Where [`Self::find_one_point_components`] panics.
    pub fn process_overdefined_angle_loops(&mut self, p: Id<Partition>) {
        let dimensions = self.partitions[p].dimensions;
        let mut flagged = BTreeSet::new();
        for d in nodes_of(&self.d_nodes, &self.d_lists, dimensions) {
            if !flagged.insert(d) || self.d_nodes[d].properties & ANGLE_LOOP_PROPERTY == 0 {
                continue;
            }
            let first = self.bonds[self.d_nodes[d].bonds[0]].g_node;
            for list in self.find_one_point_components(first, ANGLE_BOND_TYPE) {
                for component in list.components {
                    let mut over_defined = false;
                    for &x in component.d_nodes.iter().rev() {
                        let node = &self.d_nodes[x];
                        if node.status == D_OVER_DEFINED && node.flags & D_BETWEEN_FIXED == 0 {
                            over_defined = true;
                        }
                        flagged.insert(x);
                    }
                    if !over_defined {
                        continue;
                    }
                    for &x in component.d_nodes.iter().rev() {
                        self.set_d_output_status(x, D_OVER_DEFINED);
                        let ends = self.d_nodes[x].bonds.map(|h| self.bonds[h].g_node);
                        for g in ends {
                            self.set_output_status(g, G_OVER_DEFINED);
                        }
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;

    /// A system with two points and one distance in the main partition.
    fn two_points() -> (System<TestApp>, Id<DNode>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([1.0, 0.0]));
        app.dimensions.insert(9, (dcm_types::enums::DType::Distance, 1.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let d = s.add_d(AppPtr::from_addr(9), g1, g2).expect("a distance");
        (s, d)
    }

    #[test]
    fn the_defaults_use_the_loops_of_the_kind_0_and_the_old_algorithm() {
        let (mut s, _) = two_points();
        let main = s.main;
        assert!(s.use_constraint_loops_for_od_statuses());
        let kinds = [0, 1, 2].map(|a1| s.collect_constraint_loops(main, a1));
        assert_eq!(kinds, [true, false, false]);
        assert_eq!(s.set_loop_statuses(main), LoopAlgorithm::Old);
        // The last command 8 stops the loops.
        s.partitions[main].last_command = 8;
        assert!(!s.collect_constraint_loops(main, 0));
        s.partitions[main].last_command = 0;
        // Option 1038100 permits the kinds 0 and 1, and option 1038700 the three kinds.
        s.globals.options.set_key(keys::X2D_BEHAVIOUR, 1, || false);
        assert_eq!(
            [0, 1, 2].map(|a1| s.collect_constraint_loops(main, a1)),
            [true, true, false]
        );
        s.globals.options.set_key(X2D_CONSTRAINT_LOOPS_PHASE_2, 1, || false);
        assert_eq!(
            [0, 2, 3].map(|a1| s.collect_constraint_loops(main, a1)),
            [true, true, false]
        );
        assert_eq!(s.select_loop_algorithm(main), LoopAlgorithm::New);
        // Option 1000550 off and option 1038100 off: no loops.
        s.globals.options.set_key(X2D_CONSTRAINT_LOOPS_PHASE_2, 0, || false);
        s.globals.options.set_key(keys::X2D_BEHAVIOUR, 0, || false);
        s.globals.options.set_key(EARLY_X2D_OD_STATUSES, 0, || false);
        assert!(!s.use_constraint_loops_for_od_statuses());
        assert!(!s.collect_constraint_loops(main, 0));
    }

    #[test]
    fn the_old_algorithm_gives_3_to_each_member_of_the_loops_that_share_members() {
        let (mut s, d1) = two_points();
        let main = s.main;
        let ends = s.d_nodes[d1].bonds.map(|h| s.bonds[h].g_node);
        let mut d = vec![d1];
        for a in 10..15 {
            s.app.dimensions.insert(a, (dcm_types::enums::DType::Distance, 1.0));
            d.push(s.add_d(AppPtr::from_addr(a), ends[0], ends[1]).expect("a distance"));
        }
        for &x in &d {
            s.d_nodes[x].status = 11;
            s.d_nodes[x].s_status = [11; 3];
        }
        // The loops (0, 1), (1, 2), and (3, 4). The internal status 3 of the d node 2 makes the first two loops
        // over-defined through the shared d node 1. The public status 3 of the d node 5 has the bit 1 of +296, thus it
        // does not count.
        let loops = &mut s.partitions[main].plan.copy_bond_loops;
        loops.extend([[d[0], d[1]], [d[1], d[2]], [d[3], d[4]]]);
        s.d_nodes[d[2]].s_status = [3; 3];
        s.d_nodes[d[5]].status = D_OVER_DEFINED;
        s.d_nodes[d[5]].flags |= D_BETWEEN_FIXED;
        s.partitions[main].plan.symmetry_ladder_loops.push([d[4], d[5]]);
        s.set_loop_statuses(main);
        let statuses: Vec<i32> = d.iter().map(|&x| s.d_nodes[x].status).collect();
        assert_eq!(statuses, [3, 3, 3, 11, 11, 3]);
        // A public status 3 of a member without the bit 1 makes the third loop over-defined.
        s.d_nodes[d[3]].status = D_OVER_DEFINED;
        s.set_loop_statuses(main);
        assert_eq!(s.d_nodes[d[4]].status, D_OVER_DEFINED);
        // The loop of a symmetry star (a SYMMETRIC d node and the third d node of its star): the internal status 1
        // (UNRESOLVED) of one member gives the public status 3 to the two, as in `cad_348_30`.
        let (mut s, d1) = two_points();
        let ends = s.d_nodes[d1].bonds.map(|h| s.bonds[h].g_node);
        s.app.dimensions.insert(10, (dcm_types::enums::DType::Distance, 1.0));
        let d2 = s.add_d(AppPtr::from_addr(10), ends[0], ends[1]).expect("a distance");
        s.d_nodes[d1].s_status = [11; 3];
        s.d_nodes[d2].s_status = [1; 3];
        s.partitions[main].plan.symmetry_star_loops.push(vec![d1, d2]);
        s.set_loop_statuses(main);
        assert_eq!([d1, d2].map(|x| s.d_nodes[x].status), [D_OVER_DEFINED; 2]);
    }

    #[test]
    #[should_panic(expected = "New of DCM2_constraint_loop_list::set_statuses (0x31bf10) comes with task K.2")]
    fn the_new_algorithm_stops() {
        let (mut s, _) = two_points();
        let main = s.main;
        s.globals.options.set_key(X2D_CONSTRAINT_LOOPS_PHASE_2, 1, || false);
        s.set_loop_statuses(main);
    }

    #[test]
    fn any_overdefined_reads_the_public_status_and_the_unresolved_list() {
        let (mut s, d) = two_points();
        let main = s.main;
        assert!(!s.any_overdefined(main));
        // The internal status 3 is not read.
        s.d_nodes[d].s_status = [3; 3];
        assert!(!s.any_overdefined(main));
        s.d_nodes[d].status = D_OVER_DEFINED;
        assert!(s.any_overdefined(main));
        assert!(s.any_overdefined_d(s.partitions[main].dimensions));
        s.d_nodes[d].status = 11;
        let g = s.d_nodes[d].bonds.map(|h| s.bonds[h].g_node)[0];
        let unresolved = s.partitions[main].unresolved;
        crate::model::list::move_to_list(&mut s.g_nodes, &mut s.g_lists, g, Some(unresolved), None);
        assert!(s.any_overdefined(main));
    }

    #[test]
    fn a_component_with_no_over_defined_d_node_keeps_the_statuses() {
        let (mut s, d) = two_points();
        let main = s.main;
        s.d_nodes[d].properties = ANGLE_LOOP_PROPERTY;
        s.d_nodes[d].status = 11;
        let ends = s.d_nodes[d].bonds.map(|h| s.bonds[h].g_node);
        s.process_overdefined_angle_loops(main);
        assert_eq!(s.d_nodes[d].status, 11);
        assert!(ends.iter().all(|&g| s.g_nodes[g].status == 0));
    }

    /// The angle lines of `c8_over_defined_rectangle` in the main dimension list, with the statuses of step 62: the
    /// PERPENDICULAR 22 has the status 3. Its component gets the writes. The flag word +296 with the bit 1 stops them.
    #[test]
    fn the_over_defined_perpendicular_gives_its_two_lines_the_status_3() {
        for between_fixed in [false, true] {
            let (mut s, [l5, l6, l7, l8], [d20, d21, d22]) = one_point::tests::angle_lines();
            let main = s.main;
            s.d_nodes[d20].status = 11;
            s.d_nodes[d21].status = 11;
            s.d_nodes[d22].status = D_OVER_DEFINED;
            if between_fixed {
                s.d_nodes[d22].flags |= D_BETWEEN_FIXED;
            }
            s.process_overdefined_angle_loops(main);
            let statuses = [l5, l6, l7, l8].map(|g| s.g_nodes[g].status);
            let expected = if between_fixed { [0; 4] } else { [3, 3, 0, 0] };
            assert_eq!(statuses, expected);
            assert_eq!([d20, d21, d22].map(|d| s.d_nodes[d].status), [11, 11, 3]);
        }
    }

    /// A partition as `n3_angle_lines_numerical` after `resolve_more`: the point 1 in the unresolved list, the
    /// distance 9 with the internal status 11 in the dimension list, and the coincident 8 with the internal status 1
    /// (`UNRESOLVED`) in the system dimension list. The result is (s, distance, coincident).
    fn over_defined(unresolved: bool) -> (System<TestApp>, Id<DNode>, Id<DNode>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([1.0, 0.0]));
        app.dimensions.insert(9, (dcm_types::enums::DType::Distance, 1.0));
        app.dimensions.insert(8, (dcm_types::enums::DType::Coincident, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let d = s.add_d(AppPtr::from_addr(9), g1, g2).expect("a distance");
        let e = s.add_d(AppPtr::from_addr(8), g1, g2).expect("a coincident");
        let main = s.main;
        let system = s.partitions[main].system_dimensions;
        crate::model::list::move_to_list(&mut s.d_nodes, &mut s.d_lists, e, Some(system), None);
        s.d_nodes[d].s_status = [11; 3];
        s.d_nodes[e].s_status = [1; 3];
        if unresolved {
            let list = s.partitions[main].unresolved;
            crate::model::list::move_to_list(&mut s.g_nodes, &mut s.g_lists, g1, Some(list), None);
        }
        s.app.take_log();
        (s, d, e)
    }

    #[test]
    fn the_over_defined_path_writes_the_system_dimension_list() {
        let (mut s, d, e) = over_defined(true);
        let main = s.main;
        assert!(!s.process_statuses(main, 0));
        assert_eq!((s.d_nodes[d].status, s.d_nodes[e].status), (11, D_OVER_DEFINED));
        assert!(s.app.take_log().is_empty());
    }

    /// With the property bit 3 on the distance only, the find gives one component and no status changes. With the bit
    /// 3 also on the coincident, the two d nodes make a loop between the two points: the back edge puts the two d
    /// nodes in one component, and the over-defined coincident gives the status 3 to the distance and the points.
    #[test]
    fn the_over_defined_path_reaches_the_angle_loops() {
        let (mut s, d, e) = over_defined(true);
        s.d_nodes[d].properties |= ANGLE_LOOP_PROPERTY;
        let main = s.main;
        assert!(!s.process_statuses(main, 0));
        assert_eq!((s.d_nodes[d].status, s.d_nodes[e].status), (11, D_OVER_DEFINED));
        let (mut s, d, e) = over_defined(true);
        s.d_nodes[d].properties |= ANGLE_LOOP_PROPERTY;
        s.d_nodes[e].properties |= ANGLE_LOOP_PROPERTY;
        assert!(!s.process_statuses(main, 0));
        let ends = s.d_nodes[d].bonds.map(|h| s.bonds[h].g_node);
        assert_eq!(
            (s.d_nodes[d].status, s.d_nodes[e].status),
            (D_OVER_DEFINED, D_OVER_DEFINED)
        );
        assert_eq!(ends.map(|g| s.g_nodes[g].status), [G_OVER_DEFINED; 2]);
    }

    #[test]
    fn the_angle_loops_need_an_over_defined_partition_at_the_start() {
        // The public statuses are 0 at the start, thus the system d node with the status 3 after the output does
        // not start the angle loops. The pass 1 of tidy_up does not start them either.
        let (mut s, d, e) = over_defined(false);
        s.d_nodes[d].properties |= ANGLE_LOOP_PROPERTY;
        let main = s.main;
        assert!(!s.process_statuses(main, 0));
        assert_eq!(s.d_nodes[e].status, D_OVER_DEFINED);
        let (mut s, d, _) = over_defined(true);
        s.d_nodes[d].properties |= ANGLE_LOOP_PROPERTY;
        let main = s.main;
        assert!(!s.process_statuses(main, 1));
    }

    /// The solve of `n3_angle_lines_numerical` gives the state that `gdb` measured in the original at the call of
    /// `process_overdefined_angle_loops`: the fixed line 1 and the fixed point 4 in the unresolved list, one
    /// coincident with the internal status 1 and the public status 3 in the system dimension list, the public status 1
    /// (`D_BETWEEN_FIXED`) for the coincident 13, and 11 for the other d nodes.
    #[test]
    fn the_solve_of_the_numeric_model_reaches_the_angle_loops() {
        use dcm_types::enums::{DType, SolvingMode};
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Line([0.0, 0.0], [1.0, 0.0])),
            (2, Shape::Line([1.0, 1.0], [0.8, 0.6])),
            (3, Shape::Point([1.0, 1.0])),
            (4, Shape::Point([0.0, 0.0])),
        ]);
        let dims = [
            (10, DType::Angle, 0.5, 1, 2),
            (11, DType::Coincident, 0.0, 3, 2),
            (12, DType::Distance, 2.0, 3, 1),
            (13, DType::Coincident, 0.0, 4, 1),
            (14, DType::Distance, 3.0, 4, 3),
        ];
        app.dimensions.extend(dims.iter().map(|&(a, t, v, _, _)| (a, (t, v))));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        s.globals.all_numerical = true;
        let g: Vec<_> = (1..=4)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        let d: Vec<_> = dims
            .iter()
            .map(|&(a, _, _, g1, g2)| {
                s.add_d(AppPtr::from_addr(a), g[g1 - 1], g[g2 - 1])
                    .expect("a dimension")
            })
            .collect();
        s.fix(g[0]);
        s.fix(g[3]);
        s.re_evaluate(true, SolvingMode::StandardSolve);
        let p = s
            .partition_list
            .iter()
            .copied()
            .find(|&p| !s.g_lists[s.partitions[p].unresolved].is_empty())
            .expect("a partition with unresolved nodes");
        let unresolved = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[p].unresolved);
        assert_eq!(unresolved.len(), 2);
        assert!(unresolved.contains(&g[0]) && unresolved.contains(&g[3]));
        let system = nodes_of(&s.d_nodes, &s.d_lists, s.partitions[p].system_dimensions);
        assert_eq!(system.len(), 1);
        assert_eq!(
            (s.d_nodes[system[0]].s_status[0], s.d_nodes[system[0]].status),
            (1, D_OVER_DEFINED)
        );
        let statuses: Vec<i32> = d.iter().map(|&x| s.d_nodes[x].status).collect();
        assert_eq!(statuses, [11, 11, 11, 1, 11]);
        assert!(s.any_overdefined_d(s.partitions[p].system_dimensions));
    }

    /// A well-defined member and the numeric node itself do not ask `well_defined`. An under-defined member asks it:
    /// the subdiagram has two fixed neighbours, thus the state becomes 1 and the status stays. The state 0 gives the
    /// status 12 and the under-defined bits 0.
    #[test]
    fn an_under_defined_numeric_member_asks_well_defined() {
        use crate::numeric::params::SubResolvabilityParameters;
        use crate::numeric::subdiagram::Subdiagram;
        let (mut s, [_, l2, p3, _], _) = crate::numeric::subdiagram::tests::free_angle_lines();
        let main = s.main;
        let mut sub = Subdiagram::new(l2, false);
        let mut params = SubResolvabilityParameters::global(true, false, false);
        assert_eq!(s.subdiagram_resolvable(&mut sub, &mut params, true, None), 1);
        let node = s.new_numerical_g_node(main, sub);
        let (resolved, unknown) = (s.partitions[main].resolved, s.partitions[main].unknown);
        s.subdiagram_resolve(main, node, resolved, unknown);
        let state = |s: &System<TestApp>| s.g_nodes[node].subdiagram.as_ref().map(|x| x.well_defined_state);
        s.set_g_status(p3, 12);
        s.numeric_status_corrections(&[p3, node]);
        assert_eq!(state(&s), Some(2));
        s.set_g_status(p3, 13);
        s.numeric_status_corrections(&[p3]);
        assert_eq!((state(&s), s.s_status(p3)), (Some(1), 13));
        if let Some(sub) = s.g_nodes[node].subdiagram.as_mut() {
            sub.well_defined_state = 0;
        }
        s.g_nodes[p3].underdefined = 16;
        s.numeric_status_corrections(&[p3]);
        assert_eq!((s.s_status(p3), s.g_nodes[p3].underdefined), (12, 0));
    }
}
