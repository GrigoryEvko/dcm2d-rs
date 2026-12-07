//! `DCM2_determine_closed_circular_patterns(system)` (0x7d68a0), step 3 of `DCM2_pin_implies_identical` (0x84ffe0,
//! decompiled line 867 of `prune_overconstrained`, 0x644410): the closed circular patterns and their loops.
//!
//! For each circular pattern node of the unknown list that is not collapsed (the byte +536), whose status is not 2,
//! and whose count +540 is 0 or less, the function runs `DCM2_closed_pattern_loop_processor::process_rnodes_and_loops`
//! (0x7d6510, [`System::process_rnodes_and_loops`]). The processor reads the PATTERN_VALUE r nodes of the pattern,
//! finds the loops of the pattern stars (`find_loops`, 0x7d5760), and then can close the pattern
//! (`DCM2_circular_pattern_node::set_closed_circular`, 0x7a49b0), give the status 2 to nodes, or make the pattern
//! bonds of a loop concentric to the reference (`collapse_pattern_bonds_from`, 0x7d4380).
//!
//! Measured with `callgrind` on the 800 `matrix` scenarios of the seeds 0 thru 799 (task C.1md): the processor runs
//! in 263 scenarios, `set_closed_circular` in 34 (24 from the r nodes, 10 from the loops), `collapse_pattern_bonds_from`
//! (0x7d63fd) in 89, and `set_not_resolvable` (0x7d63cb, 0x7d641a) in 41 and 10. `DCM2_pattern_node::collapse`
//! (0x7a4680), `collapse_points_coi_to_lines` (0x7d5950), and the other two calls of `collapse_pattern_bonds_from`
//! (0x7d62ef, 0x7d647d) get no hit. The collapse (the module `graph_rules::collapsed_linear`) and the two calls have
//! a port (task C.1mf). `collapse_points_coi_to_lines` and the two constraint loops of the processor (with the r
//! node) have a port (task C.1mi).
//!
//! A `DCM2_closed_pattern_loop` (0x30 bytes) has the processor pattern (+0), the value (+8), the start node (+16), the
//! end node (+24), the bond of an ANGLE (+32), and the skip byte (+40). The processor keeps its loops on a d3_stl
//! stack: the index 0 is the last push. The port keeps them in a vector in the push order, thus a walk "from the index
//! 0" is a walk from the end of the vector.

use std::collections::{HashMap, HashSet};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use crate::branch::jbe;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::system::effectively_fixed::a_concentric_geometry;
use crate::system::nodes::{Bond, DNode, GNode, RNode, VNode};
use crate::system::pattern_star::PATTERN_STAR_D;
use crate::system::patterns::{map_into_range, points_and_lines};
use crate::system::type_classes::{GComp, TypeClass};
use crate::system::zero_triangles::D_IDENTITY;
use crate::system::{Partition, System};

/// The status `NOT_RESOLVABLE` of `DCM2_node_status`.
const NOT_RESOLVABLE: i32 = 2;
/// The rigidity `DCM_DIMENSION_RIGID` of the `DCM2_dimension` (+24) of a new r node of the pattern value.
const RIGID: i32 = 1;
/// The value of `DCM2_g_node::relative_alignment` (0x3b9700) for two directions that are anti-aligned.
const ANTI_ALIGNED: i32 = 3;

/// A `DCM2_closed_pattern_loop` (0x30 bytes): a loop of the pattern stars of one circular pattern.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct ClosedLoop {
    /// The multiplier of the loop (+8): the number of pattern steps that close the loop
    value: i32,
    /// The start node (+16): the node where the walk found the loop. `None` for a loop of an ANGLE.
    start: Option<Id<GNode>>,
    /// The end node (+24): the second node of a loop of two parallel or perpendicular lines
    end: Option<Id<GNode>>,
    /// The bond of the ANGLE of the loop (+32), the pair of the bond on the first line
    angle: Option<Id<Bond>>,
    /// The skip byte (+40): `true` for a loop of the walk of the centres
    skip: bool,
}

/// The state of a `DCM2_closed_pattern_loop_processor` (0x440 bytes) of one circular pattern node.
#[derive(Debug)]
struct LoopProcessor {
    /// The partition of the pattern
    partition: Id<Partition>,
    /// The circular pattern node (+16)
    pattern: Id<GNode>,
    /// The r node (+32): the r node of the pattern value that `process_rnodes_and_loops` selects
    r: Option<Id<RNode>>,
    /// The loops (the stack +1064), in the push order
    loops: Vec<ClosedLoop>,
}

impl LoopProcessor {
    /// The loop at the stack index `i` (0 is the last push). O(1).
    fn at(&self, i: usize) -> ClosedLoop {
        self.loops[self.loops.len() - 1 - i]
    }
}

/// `DCM2_largest_common_divisor(a, b)` (0x5c94f0): the largest d from 2 to min(a, b) that divides `a` and `b`, or 1.
/// O(min(a, b)).
fn largest_common_divisor(a: i32, b: i32) -> i32 {
    let smallest = a.min(b);
    if smallest <= 1 {
        return 1;
    }
    (2..=smallest).filter(|&d| a % d == 0 && b % d == 0).max().unwrap_or(1)
}

/// The rounded loop count of a step value `v`: `floor(2π / v + 0.5)` (`roundsd` with the mode 9) and the distance of
/// 2π / v to it. O(1).
fn loop_count(v: f64) -> (i32, f64) {
    let q = TAU / v;
    // The original truncates the rounded double (`cvttsd2si`), which is exact for the values in range.
    #[allow(clippy::cast_possible_truncation)]
    let k = (q + 0.5).floor() as i32;
    (k, (q - f64::from(k)).abs())
}

impl<F: Application> System<F> {
    /// `DCM2_determine_closed_circular_patterns(system)` (0x7d68a0) of the partition `p`. The result is `true` if a
    /// processor reports a change. O(n · (b + l²)) for n nodes, b bonds, and l loops of a pattern.
    ///
    /// Each node of the unknown list (+56) from the head that is a circular pattern node (slot 138), without the byte
    /// +536, with a status other than 2 (`DCM2_s_node::status`), and with the count +540 at 0 or less, gets
    /// [`Self::process_rnodes_and_loops`]. The results are joined with OR.
    ///
    /// # Panics
    ///
    /// As [`Self::process_rnodes_and_loops`].
    pub(crate) fn determine_closed_circular_patterns(&mut self, p: Id<Partition>) -> bool {
        let mut result = false;
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if self.geometry(g).kind != GeometryKind::CIRCULAR_PATTERN {
                continue;
            }
            let Some(node) = self.g_nodes[g].pattern.as_ref() else {
                continue;
            };
            if node.byte_536 || node.int_540 > 0 || self.g_status(g) == NOT_RESOLVABLE {
                continue;
            }
            let mut processor = LoopProcessor {
                partition: p,
                pattern: g,
                r: None,
                loops: Vec::new(),
            };
            result |= self.process_rnodes_and_loops(&mut processor);
        }
        result
    }

    /// `DCM2_closed_pattern_loop_processor::process_rnodes_and_loops()` (0x7d6510). O(r + b + l²) for r radius bonds.
    ///
    /// 1. The active radius bonds (+176) of the pattern, from the head to the first passive bond: an r node with a
    ///    variable (+128) is skipped. Two r nodes that are not rigid, a rigid one and one that is not rigid, or two
    ///    rigid ones whose values differ (|`map_into_range(a − b, 0, 2π)`| more than A, the angular resolution) give
    ///    the status 2 (slot 29) to the pattern and the two r nodes, and the result `false`.
    /// 2. With a rigid r node R of the value v: s is the sign of v if |v| > A, else 0. If A > |`map_into_range(v, −π,
    ///    π)`|, or k = `floor(2π / v + 0.5)` is 0 with |2π / v − k| ≤ A, `DCM2_pattern_node::collapse` follows
    ///    ([`Self::collapse_pattern_node`]) with the result `true`. With |2π / v − k| ≤ A and k not 0,
    ///    [`Self::set_closed_circular`] with |k|, R, and s, and the result `true`. The processor r node (+32) is the r
    ///    node that is not rigid, else R.
    /// 3. With only an r node that is not rigid, it is the processor r node.
    /// 4. [`Self::find_loops`] and [`Self::process_loops`]. The result is joined with OR.
    ///
    /// # Panics
    ///
    /// As the callees.
    fn process_rnodes_and_loops(&mut self, processor: &mut LoopProcessor) -> bool {
        let pattern = processor.pattern;
        let tolerance = self.globals.resolutions.angular;
        let mut rigid: Option<Id<RNode>> = None;
        let mut free: Option<Id<RNode>> = None;
        let bonds = self.g_nodes[pattern]
            .radius_bonds
            .map(|list| nodes_of(&self.radius_bonds, &self.radius_bond_lists, list))
            .unwrap_or_default();
        for b in bonds {
            if self.radius_bonds[b].passive {
                break;
            }
            let r = self.radius_bonds[b].r_node;
            if self.r_nodes[r].variable.is_some() {
                continue;
            }
            let other = if self.r_nodes[r].rigid {
                match (free, rigid) {
                    (Some(f), _) => Some(f),
                    (None, Some(first)) => {
                        let difference = self.r_solved_value(first) - self.r_solved_value(r);
                        (map_into_range(difference, 0.0, TAU).abs() > tolerance).then_some(first)
                    }
                    (None, None) => {
                        rigid = Some(r);
                        None
                    }
                }
            } else {
                match (rigid, free) {
                    (Some(first), _) | (None, Some(first)) => Some(first),
                    (None, None) => {
                        free = Some(r);
                        None
                    }
                }
            };
            if let Some(other) = other {
                self.set_node_status(pattern, NOT_RESOLVABLE);
                self.set_r_status(r, NOT_RESOLVABLE);
                self.set_r_status(other, NOT_RESOLVABLE);
                return false;
            }
        }
        let mut result = false;
        if let Some(r) = rigid {
            let v = self.r_solved_value(r);
            let sense = if v.abs() > tolerance {
                if v > 0.0 { 1 } else { -1 }
            } else {
                0
            };
            // `comisd` of A and |v| with `ja` (0x7d671a): a NaN does not take the branch of the collapse.
            if tolerance > map_into_range(v, -PI, PI).abs() {
                return self.collapse_pattern_node(processor);
            }
            let (k, distance) = loop_count(v);
            if jbe(distance, tolerance) {
                if k == 0 {
                    return self.collapse_pattern_node(processor);
                }
                let list = self.system_radius_list(processor.partition);
                self.set_closed_circular(pattern, k.wrapping_abs(), list, Some(r), sense);
                result = true;
            }
            processor.r = Some(free.unwrap_or(r));
        } else if let Some(f) = free {
            processor.r = Some(f);
        }
        self.find_loops(processor);
        result | self.process_loops(processor)
    }

    /// `DCM2_pattern_node::collapse(null)` (0x7a4680, [`Self::collapse_pattern`]) of the processor: the processor
    /// ignores the result of the collapse (the call at 0x7d67ab) and gives `true`. No measured scenario calls it from the
    /// processor.
    ///
    /// # Panics
    ///
    /// As [`Self::collapse_pattern`].
    fn collapse_pattern_node(&mut self, processor: &LoopProcessor) -> bool {
        let _ = self.collapse_pattern(processor.partition, processor.pattern, None);
        true
    }

    /// `DCM2_closed_pattern_loop_processor::find_loops()` (0x7d5760): the loops of the pattern stars. O(b · (n + b)).
    ///
    /// Two passes: the angle pass and then the centre pass. Each pass has its own flag set F and its own integers +48
    /// (`reserve_ints`). For each active bond (the bonds without +52) of the pattern from the head, with a d node of
    /// the type 42: the star gact A (slot 282) must be an angular geometry (`an_angular_geometry(false)`) in the angle
    /// pass, or a concentric geometry (`a_concentric_geometry`) in the centre pass, and it must not be in F. Then
    /// [`Self::find_loops_from`] from A with a new flag set N, in the angle pass also
    /// [`Self::find_loops_closed_by_angles`] on N, and the nodes of N go into F. At the end of the pass, each node of
    /// F gets the integer 0 again, which the port does not keep.
    fn find_loops(&self, processor: &mut LoopProcessor) {
        let pattern = processor.pattern;
        let bonds = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[pattern].bonds);
        for angles in [true, false] {
            let mut flagged: HashSet<Id<GNode>> = HashSet::new();
            let mut numbers: HashMap<Id<GNode>, i32> = HashMap::new();
            for &h in &bonds {
                if self.bonds[h].passive {
                    continue;
                }
                let d = self.bonds[h].d_node;
                if self.d_nodes[d].kind != PATTERN_STAR_D {
                    continue;
                }
                let start = self.star_orig_gact(d);
                let suitable = if angles {
                    self.an_angular_geometry(start)
                } else {
                    a_concentric_geometry(self.geometry(start).kind)
                };
                if !suitable || flagged.contains(&start) {
                    continue;
                }
                let mut walked = Vec::new();
                self.find_loops_from(processor, start, &mut walked, &mut numbers, angles);
                if angles {
                    self.find_loops_closed_by_angles(processor, &walked, &numbers);
                }
                flagged.extend(walked);
            }
        }
    }

    /// `DCM2_closed_pattern_loop_processor::find_loops_from(start, flagged, angles)` (0x7d4fe0). `walked` gets the
    /// nodes of the walk in the push order of the flag set. O(n + b) for the nodes and the bonds of the walk.
    ///
    /// R is the reference of the pattern (slot 369, +528). The walk is a depth-first walk with a stack of nodes and a
    /// parallel stack of the stars by which each node came (null for `start`). `start` gets the integer 0. For each
    /// node X from the top of the stack (in the centre pass, a node concentric to R is not expanded), each of its
    /// active bonds (+16) from the head gives a partner Y and an integer m:
    ///
    /// - A d node of the type 42 whose pattern node (slot 290) is the pattern and whose star S (slot 280) is not the
    ///   star of X: S must have the active angle (angle pass) or the active centre (centre pass). Y is the star
    ///   partner, and m is the integer of X plus slot 293 (`pattern_multiplier(X, Y)`).
    /// - An identity (bit 0 of +296): Y is the other node and m the integer of X. In the angle pass, two nodes that
    ///   are anti-aligned (`relative_alignment` 3) give no partner.
    /// - A CONCENTRIC in the centre pass: Y is the other node and m the integer of X.
    ///
    /// A new Y gets the flag, the integer m, and goes onto the two stacks. For Y with the flag, if slot 367
    /// (`equal_multipliers(int of Y, m, false)`) gives `false`, a loop with the value |m − int of Y| goes onto the
    /// processor stack, with the start Y and the skip byte for the centre pass. For two lines with the centre of R on
    /// the two lines (`DCM2_point_on_gm` with the linear resolution), the value doubles if |p − 2π / v| > |p − π / v|
    /// for p = |`pattern_value`|.
    ///
    /// # Panics
    ///
    /// For an error of the direction alignment table in `relative_alignment`. As [`Self::pin_multiplier`].
    fn find_loops_from(
        &self,
        processor: &mut LoopProcessor,
        start: Id<GNode>,
        walked: &mut Vec<Id<GNode>>,
        numbers: &mut HashMap<Id<GNode>, i32>,
        angles: bool,
    ) {
        let pattern = processor.pattern;
        let p = processor.partition;
        let reference = self.pattern_reference(pattern);
        let mut flagged = HashSet::from([start]);
        walked.push(start);
        numbers.insert(start, 0);
        let mut stack: Vec<(Id<GNode>, Option<Id<GNode>>)> = vec![(start, None)];
        while let Some((x, from_star)) = stack.pop() {
            if !angles && self.concentric(x, reference) {
                continue;
            }
            let base = numbers[&x];
            for h in self.active_bonds(x) {
                let d = self.bonds[h].d_node;
                let (partner, m, star) = if self.d_nodes[d].kind == PATTERN_STAR_D {
                    if self.bond_pattern_node(h) != Some(pattern) {
                        continue;
                    }
                    let star = self.star_of_d(d);
                    if star == from_star {
                        continue;
                    }
                    let active = star.and_then(|s| self.g_nodes[s].rigid_star).is_some_and(|rigid| {
                        if angles {
                            rigid.active_angle()
                        } else {
                            rigid.active_centre()
                        }
                    });
                    if !active {
                        continue;
                    }
                    let Some(partner) = self.pin_partner(h) else {
                        continue;
                    };
                    (partner, base.wrapping_add(self.pin_multiplier(d, x, partner)), star)
                } else {
                    let other = self.other_node(h);
                    if self.d_nodes[d].flags & D_IDENTITY != 0 {
                        if angles && self.closed_relative_alignment(p, x, other) == ANTI_ALIGNED {
                            continue;
                        }
                    } else if self.d_nodes[d].kind != ConstraintKind::CONCENTRIC || angles {
                        continue;
                    }
                    (other, base, self.star_of_d(d))
                };
                if flagged.insert(partner) {
                    walked.push(partner);
                    numbers.insert(partner, m);
                    stack.push((partner, star));
                    continue;
                }
                let known = numbers[&partner];
                if self.equal_multipliers_half(pattern, known, m, false) {
                    continue;
                }
                let mut value = m.wrapping_sub(known).wrapping_abs();
                if self.geometry(x).kind == GeometryKind::LINE && self.geometry(partner).kind == GeometryKind::LINE {
                    value = self.double_for_centre_on_lines(pattern, reference, x, partner, value);
                }
                processor.loops.push(ClosedLoop {
                    value,
                    start: Some(partner),
                    end: None,
                    angle: None,
                    skip: !angles,
                });
            }
        }
    }

    /// The test of `find_loops_from` (0x7d4fe0) for a loop of the two lines `a` and `b`: with the centre C of the
    /// reference R (slot 169 with `true`) on the two lines (`DCM2_point_on_gm` with the linear resolution), the value
    /// `v` doubles if |p − 2π / v| > |p − π / v| for p = |`pattern_value(true)`|. O(1).
    fn double_for_centre_on_lines(
        &self,
        pattern: Id<GNode>,
        reference: Id<GNode>,
        a: Id<GNode>,
        b: Id<GNode>,
        value: i32,
    ) -> i32 {
        let globals = self.bond_globals();
        let view = &globals.view;
        let centre = self.bond_geometry(reference).value(view);
        let on = |g: Id<GNode>| {
            globals.linear > crate::measure::geometries::gm_distance_to_point(centre, &self.bond_geometry(g), view)
        };
        if !on(a) || !on(b) {
            return value;
        }
        let p = self.pattern_value(pattern, true).abs();
        let v = f64::from(value);
        if (p - TAU / v).abs() > (p - PI / v).abs() {
            value.wrapping_mul(2)
        } else {
            value
        }
    }

    /// `DCM2_g_node::relative_alignment(other)` (0x3b9700) for the walk of [`Self::find_loops_from`]. O(1).
    ///
    /// # Panics
    ///
    /// For an error of the direction alignment table.
    fn closed_relative_alignment(&self, p: Id<Partition>, g: Id<GNode>, other: Id<GNode>) -> i32 {
        let tt = self.active_tt(p);
        self.relative_alignment(p, tt, g, other)
            .unwrap_or_else(|e| panic!("find_loops_from (0x7d4fe0) stops at {e}"))
    }

    /// `DCM2_closed_pattern_loop_processor::find_loops_closed_by_angles(N)` (0x7d48d0) on the nodes `walked` of a walk
    /// (the flag set N, read from its top). O(n² · a) for n nodes and a ANGLE bonds of a node.
    ///
    /// For each pair of nodes A (the index i) and B (an index after i), m is the integer of B minus the integer of A.
    /// A pair with slot 367 (`equal_multipliers(m, 0, false)`) is skipped. Then:
    ///
    /// - A parallel to B (the class +148): a loop of A and B with the value [`Self::parallel_loop_value`] of |m|.
    /// - A not perpendicular to B: each ANGLE bond h of A (`store_all_active(ANGLE)`, from the top) whose other node
    ///   is parallel to B, and whose d node has no variable (+128), gives a loop of the pair of h: with a rigid d node
    ///   only if [`Self::angle_loop_value`] gives a value, else with the value |m|.
    /// - A perpendicular to B: a loop of A and B with the value [`Self::perpendicular_loop_value`] of |m|.
    fn find_loops_closed_by_angles(
        &self,
        processor: &mut LoopProcessor,
        walked: &[Id<GNode>],
        numbers: &HashMap<Id<GNode>, i32>,
    ) {
        let pattern = processor.pattern;
        let n = walked.len();
        let at = |i: usize| walked[n - 1 - i];
        for i in 0..n.saturating_sub(1) {
            let a = at(i);
            let mut angles = Vec::new();
            self.store_active_bonds_of_kind(a, ConstraintKind::ANGLE, None, &mut angles);
            for j in i + 1..n {
                let b = at(j);
                let m = numbers[&b].wrapping_sub(numbers[&a]);
                if self.equal_multipliers_half(pattern, m, 0, false) {
                    continue;
                }
                if self.same_parallel_class(a, b) {
                    let value = self.parallel_loop_value(pattern, m.wrapping_abs());
                    processor.loops.push(ClosedLoop {
                        value,
                        start: Some(a),
                        end: Some(b),
                        angle: None,
                        skip: false,
                    });
                } else if self.perpendicular(a, b) {
                    let value = self.perpendicular_loop_value(pattern, m.wrapping_abs());
                    processor.loops.push(ClosedLoop {
                        value,
                        start: Some(a),
                        end: Some(b),
                        angle: None,
                        skip: false,
                    });
                } else {
                    for &h in angles.iter().rev() {
                        if !self.same_parallel_class(b, self.other_node(h)) {
                            continue;
                        }
                        let d = self.bonds[h].d_node;
                        if self.v_variable_g(VNode::D(d)).is_some() {
                            continue;
                        }
                        let value = if self.d_nodes[d].rigid {
                            match self.angle_loop_value(pattern, h, m) {
                                Some(value) => value,
                                None => continue,
                            }
                        } else {
                            m.wrapping_abs()
                        };
                        processor.loops.push(ClosedLoop {
                            value,
                            start: None,
                            end: None,
                            angle: self.bonds[h].pair,
                            skip: false,
                        });
                    }
                }
            }
        }
    }

    /// `DCM2_closed_pattern_loop_processor::parallel_loop_value(m)` (0x7d3f40): 2m if the application does not
    /// supply the value (slot 105), else m, or 2m if `map_into_range(m · pattern_value(true), π/2, 5π/2)` is less than
    /// 3π/2. O(1).
    fn parallel_loop_value(&self, pattern: Id<GNode>, m: i32) -> i32 {
        if !self.geometry(pattern).pattern.is_some_and(|data| data.app_supplies) {
            return m.wrapping_mul(2);
        }
        let v = self.pattern_value(pattern, true);
        let reduced = map_into_range(f64::from(m) * v, FRAC_PI_2, 5.0 * FRAC_PI_2);
        if reduced < 3.0 * FRAC_PI_2 {
            m.wrapping_mul(2)
        } else {
            m
        }
    }

    /// `DCM2_closed_pattern_loop_processor::perpendicular_loop_value(m)` (0x7d3fe0). O(1).
    ///
    /// With v = `pattern_value(true)` and n = 4m: if m is not a multiple of 3, the value is n. Else a = |`map_into_range(n
    /// · v, −π, π)`| and b = |`map_into_range(n / 3 · v, −π, π)`|. The value is n if b − A > a (A the angular
    /// resolution), n / 3 if a − A > b. Else v becomes the different measured value (+545 and +552) if the node has
    /// one, and the value is n / 3 if m · v > π, else n.
    fn perpendicular_loop_value(&self, pattern: Id<GNode>, m: i32) -> i32 {
        let n = m.wrapping_mul(4);
        let mut v = self.pattern_value(pattern, true);
        if m % 3 != 0 {
            return n;
        }
        let a = map_into_range(f64::from(n) * v, -PI, PI).abs();
        let b = map_into_range(f64::from(n / 3) * v, -PI, PI).abs();
        let tolerance = self.globals.resolutions.angular;
        if b - tolerance > a {
            return n;
        }
        if a - tolerance > b {
            return n / 3;
        }
        if let Some(different) = self.different_measured_value(pattern) {
            v = different;
        }
        if f64::from(m) * v > PI { n / 3 } else { n }
    }

    /// `DCM2_circular_pattern_node::different_measured_value(&v)` (0x7a26b0): the qword +552 if the byte +545 is set.
    /// O(1).
    fn different_measured_value(&self, pattern: Id<GNode>) -> Option<f64> {
        let node = self.g_nodes[pattern].pattern.as_ref()?;
        (node.word_544 & 0xFF00 != 0).then(|| f64::from_bits(node.qword_552))
    }

    /// `DCM2_closed_pattern_loop_processor::angle_loop_value(h, m, &out)` (0x7d4150) of the ANGLE bond `h`. O(1).
    ///
    /// p is `pattern_value(true)`, and a the value of the d node of `h` (slot 95), negated if `h` is not the first
    /// bond (+120) of its d node, and negated again with m < 0 (then m = −m). Only m = 1 gives a value. With A the
    /// angular resolution: if A > |`map_into_range(p, −π, π)`|, k = 0, else k = `floor(2π / p + 0.5)` if |2π / p − k|
    /// ≤ A. With such a k and A > |`map_into_range(k · a, −π, π)`|, the value is k. Else the value comes from a: 0 if
    /// A > |`map_into_range(a, −π, π)`|, else `floor(2π / a + 0.5)` if it is within A of 2π / a, else no value.
    fn angle_loop_value(&self, pattern: Id<GNode>, h: Id<Bond>, m: i32) -> Option<i32> {
        let p = self.pattern_value(pattern, true);
        let d = self.bonds[h].d_node;
        let mut a = self.solved_value(d);
        if self.d_nodes[d].bonds[0] != h {
            a = -a;
        }
        let mut m = m;
        if m < 0 {
            m = m.wrapping_neg();
            a = -a;
        }
        if m != 1 {
            return None;
        }
        let tolerance = self.globals.resolutions.angular;
        let k = if tolerance > map_into_range(p, -PI, PI).abs() {
            Some(0)
        } else {
            let (k, distance) = loop_count(p);
            jbe(distance, tolerance).then_some(k)
        };
        if let Some(k) = k
            && tolerance > map_into_range(f64::from(k) * a, -PI, PI).abs()
        {
            return Some(k);
        }
        if tolerance > map_into_range(a, -PI, PI).abs() {
            return Some(0);
        }
        let (k, distance) = loop_count(a);
        jbe(distance, tolerance).then_some(k)
    }

    /// `DCM2_closed_pattern_loop_processor::process_loops()` (0x7d5e90). The result is `true` if the function closes
    /// the pattern or collapses a bond. O(l · (n + b)) for l loops.
    ///
    /// A loop of an ANGLE whose d node is not rigid is a free angle loop. Each walk reads the loops from the index 0.
    ///
    /// 1. The first walk, on the loops without the skip byte: a free angle loop L with a processor r node gives the
    ///    status 2 to the pattern and `set_not_resolvable` to L. Else the first one is F, and a second one with a
    ///    different d node gives the status 2 to the pattern and `set_not_resolvable` to F and to it. The result is
    ///    `false` in these cases.
    /// 2. The second walk, on the loops without the skip byte that are not free angle loops, with c the count +540:
    ///    with F, the status 2 to the pattern and `set_not_resolvable` to F and to the loop, and the result `false`.
    ///    With a processor r node R that is not rigid or whose value r gives A ≤ |`map_into_range(value · r, −π,
    ///    π)`|: the status 2 to the pattern and to R, `set_not_resolvable` to the loop, and the result `false`. With
    ///    R and c = 0: the dependencies of the loop go onto the stack S, and c = |value|. With no R: the dependencies
    ///    onto S, and c = |value| or `largest_common_divisor(c, |value|)`. A rigid angle loop with a value that is not
    ///    0 gives the sign s of its value, if s is still 0.
    /// 3. The third walk, on the loops with the skip byte that are not free angle loops, with c2 = c: with F, the
    ///    dependencies of the loop and of F onto S and `collapse_pattern_bonds_from(start, true, S, null)`
    ///    ([`Self::collapse_pattern_bonds_from`], 0x7d62ef). With R that fails the test of step 2: the dependencies
    ///    onto S and `collapse_pattern_bonds_from(start, true, S, R)`. With R and c2 = 0: the dependencies onto S and
    ///    c2 = |value|. With no R: c2 becomes |value| (c2 = 0) or the divisor, with the dependencies onto S, unless
    ///    the divisor is 1 and c > 1: then the dependencies onto S and `collapse_pattern_bonds_from(start, false, S,
    ///    null)` (0x7d647d).
    /// 4. With c2 not 0 and the count +540 at 0: [`Self::set_closed_circular`] with c2, R, and s, then with S not
    ///    empty and `collect_constraint_loops(0)` the loop "DCM2_determine_closed_circular_patterns" of the r node of
    ///    the pattern value and S, and the result `true`. Else with F: [`Self::collapse_points_coi_to_lines`].
    ///
    /// # Panics
    ///
    /// As the callees.
    fn process_loops(&mut self, processor: &LoopProcessor) -> bool {
        let n = processor.loops.len();
        if n == 0 {
            return false;
        }
        let pattern = processor.pattern;
        let tolerance = self.globals.resolutions.angular;
        let free_angle = |s: &Self, l: &ClosedLoop| l.angle.is_some_and(|b| !s.d_nodes[s.bonds[b].d_node].rigid);
        let mut first_free: Option<ClosedLoop> = None;
        for i in 0..n {
            let l = processor.at(i);
            if l.skip || !free_angle(self, &l) {
                continue;
            }
            if processor.r.is_some() {
                self.set_node_status(pattern, NOT_RESOLVABLE);
                self.set_loop_not_resolvable(processor, &l);
                return false;
            }
            match first_free {
                Some(f) => {
                    let d = |x: &ClosedLoop| x.angle.map(|b| self.bonds[b].d_node);
                    if d(&l) != d(&f) {
                        self.set_node_status(pattern, NOT_RESOLVABLE);
                        self.set_loop_not_resolvable(processor, &f);
                        self.set_loop_not_resolvable(processor, &l);
                        return false;
                    }
                }
                None => first_free = Some(l),
            }
        }
        // `comisd` of A and |x| with `jbe` (0x7d602a): a NaN fails.
        let r_fails = |s: &Self, r: Id<RNode>, l: &ClosedLoop| {
            !s.r_nodes[r].rigid
                || jbe(
                    tolerance,
                    map_into_range(f64::from(l.value) * s.r_solved_value(r), -PI, PI).abs(),
                )
        };
        let mut count = self.g_nodes[pattern].pattern.as_ref().map_or(0, |node| node.int_540);
        let mut sign = 0;
        let mut stack: Vec<Id<DNode>> = Vec::new();
        for i in 0..n {
            let l = processor.at(i);
            if l.skip || free_angle(self, &l) {
                continue;
            }
            if let Some(f) = first_free {
                self.set_node_status(pattern, NOT_RESOLVABLE);
                self.set_loop_not_resolvable(processor, &f);
                self.set_loop_not_resolvable(processor, &l);
                return false;
            }
            if let Some(r) = processor.r {
                if r_fails(self, r, &l) {
                    self.set_node_status(pattern, NOT_RESOLVABLE);
                    self.set_r_status(r, NOT_RESOLVABLE);
                    self.set_loop_not_resolvable(processor, &l);
                    return false;
                }
                if count == 0 {
                    self.stack_dependencies(processor, &l, &mut stack);
                    count = l.value.wrapping_abs();
                }
            } else {
                let value = l.value.wrapping_abs();
                self.stack_dependencies(processor, &l, &mut stack);
                count = if count == 0 {
                    value
                } else {
                    largest_common_divisor(count, value)
                };
                if l.angle.is_some() && l.value != 0 && sign == 0 {
                    sign = if l.value > 0 { 1 } else { -1 };
                }
            }
        }
        let mut closing = count;
        let mut result = false;
        for i in 0..n {
            let l = processor.at(i);
            if !l.skip || free_angle(self, &l) {
                continue;
            }
            let start = l
                .start
                .expect("a loop of the centre walk of find_loops_from (0x7d4fe0) has a start node");
            if let Some(f) = first_free {
                self.stack_dependencies(processor, &l, &mut stack);
                self.stack_dependencies(processor, &f, &mut stack);
                // The call at 0x7d62ef: `collapse_pattern_bonds_from(start, true, S, null)`.
                result |= self.collapse_pattern_bonds_from(processor, start, &stack, None);
                continue;
            }
            if let Some(r) = processor.r {
                if r_fails(self, r, &l) {
                    self.stack_dependencies(processor, &l, &mut stack);
                    result |= self.collapse_pattern_bonds_from(processor, start, &stack, Some(r));
                } else if closing == 0 {
                    self.stack_dependencies(processor, &l, &mut stack);
                    closing = l.value.wrapping_abs();
                }
                continue;
            }
            let value = l.value.wrapping_abs();
            if closing == 0 {
                self.stack_dependencies(processor, &l, &mut stack);
                closing = value;
                continue;
            }
            let divisor = largest_common_divisor(closing, value);
            if count <= 1 || divisor != 1 {
                self.stack_dependencies(processor, &l, &mut stack);
                closing = divisor;
                continue;
            }
            self.stack_dependencies(processor, &l, &mut stack);
            // The call at 0x7d647d: `collapse_pattern_bonds_from(start, false, S, null)`.
            result |= self.collapse_pattern_bonds_from(processor, start, &stack, None);
        }
        let closed = self.g_nodes[pattern].pattern.as_ref().map_or(0, |node| node.int_540);
        if closing == 0 || closed != 0 {
            if let Some(f) = first_free {
                result |= self.collapse_points_coi_to_lines(processor, &f);
            }
            return result;
        }
        let list = self.system_radius_list(processor.partition);
        let r = self.set_closed_circular(pattern, closing, list, processor.r, sign);
        // The constraint loop "DCM2_determine_closed_circular_patterns" (kind 0): the r node of the pattern value
        // and the d nodes of the stack.
        if !stack.is_empty() && self.collect_constraint_loops(processor.partition, 0) {
            let mut members = vec![VNode::R(r)];
            members.extend(stack.iter().map(|&d| VNode::D(d)));
            self.partitions[processor.partition]
                .plan
                .closed_circular_angle_loops
                .push(members);
        }
        true
    }

    /// `DCM2_closed_pattern_loop_processor::collapse_points_coi_to_lines(F)` (0x7d5950) of the free angle loop `f`.
    /// The result is `true` if the function calls `collapse_pattern_bonds_from`. O(t² · b²) for t nodes of the tree
    /// and b items of the line classes.
    ///
    /// The function acts only with [`Self::use_type_classes`]. T is the tree `DCM2_pattern_tree(pattern, true, true,
    /// false, points_and_lines)`. Each line L of T, in the sequence of the list, whose multiplier from the node before
    /// it in the list is not known (`mult`), gives the walk of the items of its line class (`line_class`, from the
    /// head):
    ///
    /// 1. An active item to a point class P with no contradiction and no flag of the walk. Q is the point of the item
    ///    if T has it, else the first member of the class of the point (slot 334) that T has. With no Q, the next item.
    /// 2. Each node M of T after L in the list: the multiplier m of L and M must be known, else the next item. Each
    ///    active item of the line class of M to a different point class R with no contradiction: S is the point of
    ///    the item or the first member of its class that T has. With S, a known multiplier of Q and S that is not m
    ///    gives P the flag, and the walk goes to the next item of L.
    ///
    /// Then the dependencies of `f` go onto the stack ([`Self::stack_dependencies`]). Each flagged class from the last
    /// flag (`DCM2_flagged_nodes_base::pop`), with the first member that T has, gets `collapse_pattern_bonds_from(member,
    /// false, S, null)`.
    ///
    /// # Panics
    ///
    /// For a node M of T with no line class: the original reads a null class. As the callees.
    fn collapse_points_coi_to_lines(&mut self, processor: &LoopProcessor, f: &ClosedLoop) -> bool {
        if !self.use_type_classes() {
            return false;
        }
        let tree = self.pattern_tree_with(processor.pattern, Some(points_and_lines));
        let class_of = |s: &Self, g: Id<GNode>| s.g_nodes[g].identity_class;
        let in_tree = |s: &Self, g: Id<GNode>| -> Option<Id<GNode>> {
            if tree.contains(class_of(s, g)) {
                return Some(g);
            }
            let tt = s.active_tt(s.partition_of(g));
            let c = s.type_classes.type_class(g, GComp::of_kind(s.geometry(g).kind), tt)?;
            s.type_classes
                .class(c)
                .members
                .iter()
                .copied()
                .find(|&m| tree.contains(class_of(s, m)))
        };
        let line_class = |s: &Self, g: Id<GNode>| {
            let tt = s.active_tt(s.partition_of(g));
            s.type_classes
                .type_class(g, GComp::LINE, tt)
                .expect("collapse_points_coi_to_lines (0x7d5950) reads the line class of a node of the tree")
        };
        // The point classes of the flagged nodes of the walk, in the sequence of the pushes.
        let mut flagged: Vec<Id<TypeClass>> = Vec::new();
        let mut before: Option<Id<GNode>> = None;
        for (i, node) in tree.nodes.iter().enumerate() {
            let l = node.g;
            let previous = before.replace(l);
            if self.geometry(l).kind != GeometryKind::LINE
                || previous.is_some_and(|b| tree.mult(class_of(self, b), class_of(self, l)).is_some())
            {
                continue;
            }
            for t in self.type_classes.class(line_class(self, l)).items.clone() {
                let item = &self.type_classes.items[t];
                let Some(partner) = item.partner.filter(|_| !item.passive) else {
                    continue;
                };
                let p_item = &self.type_classes.items[partner];
                let pc = p_item.class;
                let class = self.type_classes.class(pc);
                if class.kind() != GComp::POSITION || class.includes_contradiction() || flagged.contains(&pc) {
                    continue;
                }
                let Some(q) = in_tree(self, self.bonds[p_item.bond].g_node) else {
                    continue;
                };
                'nodes: for later in &tree.nodes[i + 1..] {
                    let Some(m) = tree.mult(class_of(self, l), class_of(self, later.g)) else {
                        break;
                    };
                    for u in self.type_classes.class(line_class(self, later.g)).items.clone() {
                        let other = &self.type_classes.items[u];
                        let Some(o_partner) = other.partner.filter(|_| !other.passive) else {
                            continue;
                        };
                        let o_item = &self.type_classes.items[o_partner];
                        let rc = o_item.class;
                        let r_class = self.type_classes.class(rc);
                        if rc == pc || r_class.kind() != GComp::POSITION || r_class.includes_contradiction() {
                            continue;
                        }
                        let Some(s_node) = in_tree(self, self.bonds[o_item.bond].g_node) else {
                            continue;
                        };
                        if tree
                            .mult(class_of(self, q), class_of(self, s_node))
                            .is_some_and(|k| k != m)
                        {
                            flagged.push(pc);
                            break 'nodes;
                        }
                    }
                }
            }
        }
        let mut stack = Vec::new();
        self.stack_dependencies(processor, f, &mut stack);
        let mut result = false;
        while let Some(c) = flagged.pop() {
            let first = (self.type_classes.class(c).members.iter())
                .copied()
                .find(|&g| tree.contains(class_of(self, g)));
            if let Some(g) = first {
                self.collapse_pattern_bonds_from(processor, g, &stack, None);
                result = true;
            }
        }
        result
    }

    /// `DCM2_closed_pattern_loop::stack_dependencies(S)` (0x7d39c0) of the loop `l`: the d nodes that the loop
    /// depends on go onto `stack` in the push order. O(n + b) for the walks.
    ///
    /// - A loop of an ANGLE bond h: `stack_pattern_path(g of h, other node of h, pattern, S, false)`, then the d
    ///   node of h.
    /// - A loop with an end node: `stack_pattern_path(start, end, pattern, S, false)`, then
    ///   `stack_equivalence_path(start, end, 1, S, true, false, false)`.
    /// - Else `stack_pattern_path(start, start, pattern, S, true)`: the path around the pattern.
    fn stack_dependencies(&self, processor: &LoopProcessor, l: &ClosedLoop, stack: &mut Vec<Id<DNode>>) {
        let (p, pattern) = (processor.partition, processor.pattern);
        if let Some(b) = l.angle {
            let (g, other) = (self.bonds[b].g_node, self.other_node(b));
            stack.extend(self.stack_pattern_path(p, g, other, pattern, false).into_iter().rev());
            stack.push(self.bonds[b].d_node);
            return;
        }
        let start = l
            .start
            .expect("a loop of find_loops (0x7d5760) has an ANGLE or a start node");
        match l.end {
            Some(end) => {
                stack.extend(self.stack_pattern_path(p, start, end, pattern, false).into_iter().rev());
                stack.extend(self.equivalence_path(start, end, GComp::DIRECTION).into_iter().rev());
            }
            None => stack.extend(
                self.stack_pattern_path(p, start, start, pattern, true)
                    .into_iter()
                    .rev(),
            ),
        }
    }

    /// `DCM2_closed_pattern_loop::set_not_resolvable()` (0x7d3b70): the status 2 (slot 29) to each d node of the
    /// dependencies of `l` ([`Self::stack_dependencies`]), from the top. O(n + b).
    fn set_loop_not_resolvable(&mut self, processor: &LoopProcessor, l: &ClosedLoop) {
        let mut stack = Vec::new();
        self.stack_dependencies(processor, l, &mut stack);
        for &d in stack.iter().rev() {
            self.set_d_status(d, NOT_RESOLVABLE);
        }
    }

    /// `DCM2_closed_pattern_loop_processor::collapse_pattern_bonds_from(start, implied, S, r)` (0x7d4380). The result
    /// is `true` if the function prunes the centre component of a star. O(n · b) for the nodes and the pins of the
    /// walk.
    ///
    /// R is the reference of the pattern. A depth-first walk from `start` with a stack of nodes (no flags): for each
    /// node G from the top, each pin of `store_all_active(42)` of G from the top whose rigid star (slot 280) has the
    /// active centre puts its star partner onto the stack, and the star gets `prune_centre_component` (the result
    /// becomes `true`). Then, if G is not concentric to R and `allowed_implication(G, R)` is `true`:
    ///
    /// - If G or R is not a point: a CONCENTRIC, unless the type classes (`use_type_classes`) give
    ///   `causes_tc_contradiction(G, R, CONCENTRIC)`.
    /// - Two points with the same identity class (+144, more than 0) get nothing. Else an IDENTICAL, unless the type
    ///   classes give `causes_tc_contradiction(G, R, IDENTICAL)`.
    ///
    /// The make is `make_constraint(G, kind, R, system_dimension_list, null, null, NOT_SPECIFIED, implied, true)`
    /// (0x5f12d0). The byte `implied` goes to the third argument of `initialise`, which acts only with a manager that
    /// checks the implied bonds, thus the port does not keep it. With `collect_constraint_loops(1)`, the loop
    /// "DCM2_closed_pattern_loop_processor::collapse_pattern_bonds_from" gets the new d node, the d nodes of S, and r.
    ///
    /// # Panics
    ///
    /// As the callees.
    fn collapse_pattern_bonds_from(
        &mut self,
        processor: &LoopProcessor,
        start: Id<GNode>,
        stack: &[Id<DNode>],
        r: Option<Id<RNode>>,
    ) -> bool {
        let p = processor.partition;
        let reference = self.pattern_reference(processor.pattern);
        let use_classes = self.use_type_classes();
        let mut result = false;
        let mut nodes = vec![start];
        while let Some(g) = nodes.pop() {
            let mut pins = Vec::new();
            self.store_active_bonds_of_kind(g, PATTERN_STAR_D, None, &mut pins);
            for &h in pins.iter().rev() {
                let star = self
                    .star_of_d(self.bonds[h].d_node)
                    .expect("a pin of collapse_pattern_bonds_from (0x7d4380) has a rigid star");
                if !self.g_nodes[star].rigid_star.is_some_and(|rigid| rigid.active_centre()) {
                    continue;
                }
                let partner = self
                    .pin_partner(h)
                    .expect("a pin of collapse_pattern_bonds_from (0x7d4380) has a star partner");
                nodes.push(partner);
                self.prune_rigid_star_centre_component(star);
                result = true;
            }
            if self.concentric(g, reference) || !self.allowed_implication(g, reference) {
                continue;
            }
            let points =
                self.geometry(g).kind == GeometryKind::POINT && self.geometry(reference).kind == GeometryKind::POINT;
            let tt = self.active_tt(p);
            if points {
                let class = self.g_nodes[g].identity_class;
                if class > 0 && class == self.g_nodes[reference].identity_class {
                    continue;
                }
                if use_classes && self.causes_identical_contradiction(g, reference, tt) {
                    continue;
                }
            } else if use_classes && self.causes_concentric_contradiction(g, reference, tt) {
                continue;
            }
            let list = self.partitions[p].system_dimensions;
            let made = if points {
                self.make_identical(p, g, reference, list)
            } else {
                self.make_closed_concentric(p, g, reference, list)
            };
            // The constraint loop "DCM2_closed_pattern_loop_processor::collapse_pattern_bonds_from" (kind 1): the new
            // d node, the d nodes of the stack, and the r node.
            if self.collect_constraint_loops(p, 1) {
                let mut members = vec![VNode::D(made)];
                members.extend(stack.iter().map(|&d| VNode::D(d)));
                members.extend(r.map(VNode::R));
                self.partitions[p].plan.collapse_loops.push(members);
            }
        }
        result
    }

    /// `DCM2_g_node::causes_tc_contradiction(a1, CONCENTRIC)` (0x5e6ac0) of `g`: the point classes (the type classes of
    /// the component 512) of the two nodes in `tt` exist and slot 36 (`can_be_merged`) gives `false`. O(m) in the
    /// items of the classes.
    ///
    /// # Panics
    ///
    /// For the errors of slot 36: task B.5.
    pub(super) fn causes_concentric_contradiction(&mut self, g: Id<GNode>, a1: Id<GNode>, tt: u8) -> bool {
        let this = self.type_classes.type_class(g, GComp::POSITION, tt);
        let other = self.type_classes.type_class(a1, GComp::POSITION, tt);
        let (Some(this), Some(other)) = (this, other) else {
            return false;
        };
        !self
            .can_be_merged(this, other)
            .unwrap_or_else(|e| panic!("causes_tc_contradiction (0x5e6ac0) of a CONCENTRIC stops at {e}"))
    }

    /// `make_constraint(g1, CONCENTRIC, g2, list, null, null, NOT_SPECIFIED, implied, true)` (0x5f12d0): the d node
    /// with its alignment (slot 258) and its type classes (slot 210), then the concentric class (+152) of each node of
    /// the ring of `g2` with the class of `g2` becomes the class of `g1`. O(n) in the ring.
    pub(super) fn make_closed_concentric(
        &mut self,
        p: Id<Partition>,
        g1: Id<GNode>,
        g2: Id<GNode>,
        list: Id<NodeList<DNode>>,
    ) -> Id<DNode> {
        let d = self.make_constraint(g1, g2, ConstraintKind::CONCENTRIC, list);
        self.set_alignment(d);
        self.update_type_classes_of_new_d(p, d);
        let class = self.g_nodes[g1].classes[1];
        self.replace_class_on_ring(g2, 1, class);
        d
    }

    /// `DCM2_circular_pattern_node::set_closed_circular(n, list, r, s)` (0x7a49b0) of `pattern`. The result is the r
    /// node of the pattern value. O(b + r) plus [`Self::determine_sense`].
    ///
    /// 1. The count +540 = n, and slot 92 of the geometry (`pattern_set_closed_value(n)`, +404 = n).
    /// 2. [`Self::determine_sense`].
    /// 3. If each active radius bond (+176) has an r node of the system radius list (slot 129, `system(false)`) and
    ///    the application does not supply the value (slot 105), s = 1. Else, if the sense is not negative (slot 103),
    ///    s = 1. Else s = −1 if it is 0, and a sense of −1 (slot 96) gives `init_sense(1, true)`.
    /// 4. With no `r`: a new rigid PATTERN_VALUE r node of the value (2s · π) / n at the head of `list`, with
    ///    `make_readout` (empty) and slot 51 (`initialise(false, true, false)`).
    /// 5. With a value of the application: `then_offset_1` with the value of the r node less `pattern_value(true)`.
    ///    Else slot 211 (`initialise_pattern_value`) with the value of the r node (slot 95), slot 27
    ///    (`reset_transform(false)`), and slot 60 (`set_root_number(0)`) of each pattern star d node of the active
    ///    bonds.
    ///
    /// # Panics
    ///
    /// As [`Self::determine_sense`] and [`Self::initialise_new_r_node`].
    pub(crate) fn set_closed_circular(
        &mut self,
        pattern: Id<GNode>,
        n: i32,
        list: Id<NodeList<RNode>>,
        r: Option<Id<RNode>>,
        sense: i32,
    ) -> Id<RNode> {
        self.g_nodes[pattern]
            .pattern
            .as_mut()
            .expect("a circular pattern node has its pattern data")
            .int_540 = n;
        self.geometry_mut(pattern)
            .pattern
            .as_mut()
            .expect("a circular pattern has its pattern geometry")
            .int_404 = n;
        self.determine_sense(pattern);
        let app_supplies = self.geometry(pattern).pattern.is_some_and(|data| data.app_supplies);
        let all_system = self.g_nodes[pattern].radius_bonds.is_none_or(|bonds| {
            nodes_of(&self.radius_bonds, &self.radius_bond_lists, bonds)
                .into_iter()
                .take_while(|&b| !self.radius_bonds[b].passive)
                .all(|b| self.r_node_system(self.radius_bonds[b].r_node))
        });
        let mut sense = sense;
        if (all_system && !app_supplies) || !self.sense_determined_negative(pattern) {
            sense = 1;
        } else {
            if sense == 0 {
                sense = -1;
            }
            if self.circular_sense(pattern) == -1 {
                self.init_sense(pattern, 1, true);
            }
        }
        let r = r.unwrap_or_else(|| {
            let value = (f64::from(sense) + f64::from(sense)) * PI / f64::from(n);
            let new = self.insert_r_node(list, AppPtr::NULL, pattern, ConstraintKind::PATTERN_VALUE, Some(value));
            self.r_nodes[new].data.rigidity = RIGID;
            self.initialise_new_r_node(new);
            new
        });
        let value = self.r_solved_value(r);
        if app_supplies {
            let delta = value - self.pattern_value(pattern, true);
            self.then_offset_1(pattern, delta);
        } else {
            self.initialise_pattern_value(pattern, value);
            self.reset_transform(pattern, false);
            self.set_pattern_star_roots(pattern);
        }
        r
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::enums::DType;

    use super::*;
    use crate::model::view::ApplyState;
    use crate::system::test_app::{Shape, TestApp};

    /// The test model: the system, the pattern node, the PATTERNED d nodes, and the step r node.
    type Model = (System<TestApp>, Id<GNode>, Vec<Id<DNode>>, Option<Id<RNode>>);

    /// A circular pattern of the fixed point 1 at the origin, with the points 2 at (2, 0) and 3 at (0, 2), and one
    /// PATTERNED dimension between the points 2 and 3 for each multiplier of `multipliers` (the dimensions 20, 22,
    /// ...). With `step`, the step r node 21 of that value.
    fn model(multipliers: &[i32], step: Option<f64>) -> Model {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(2, Shape::Point([2.0, 0.0]));
        s.app.shapes.insert(3, Shape::Point([0.0, 2.0]));
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let pattern = s.add_pattern(AppPtr::from_addr(10), g[0]).expect("a circular pattern");
        let mut ds = Vec::new();
        for (k, &m) in multipliers.iter().enumerate() {
            let a = 20 + 2 * k;
            s.app.dimensions.insert(a, (DType::Patterned, 0.0));
            s.app.multipliers.insert(a, m);
            ds.push(s.add_d3(AppPtr::from_addr(a), g[1], g[2], pattern).expect("the d node"));
        }
        let r = step.map(|value| {
            s.app.dimensions.insert(21, (DType::PatternValue, value));
            s.add_r(AppPtr::from_addr(21), pattern).expect("the step")
        });
        let main = s.main;
        s.initialise_g_node(main, pattern);
        for &d in &ds {
            s.prepare_patterned_for_resolve(d, true);
        }
        s.prune_identity(main);
        s.globals.apply_state = ApplyState(1);
        (s, pattern, ds, r)
    }

    /// A processor of `pattern` in the main partition.
    fn processor(s: &System<TestApp>, pattern: Id<GNode>) -> LoopProcessor {
        LoopProcessor {
            partition: s.main,
            pattern,
            r: None,
            loops: Vec::new(),
        }
    }

    #[test]
    fn a_rigid_step_of_a_fifth_of_a_turn_closes_the_pattern_with_five() {
        // Measured with `gdb` in the matrix scenario of the seed 32: the rigid step r node gives
        // `set_closed_circular(5, list, r, 1)` and the result 1.
        let (mut s, pattern, _, r) = model(&[1], Some(TAU / 5.0));
        let r = r.expect("the step");
        s.r_nodes[r].rigid = true;
        let mut processor = processor(&s, pattern);
        assert!(s.process_rnodes_and_loops(&mut processor));
        assert_eq!(processor.r, Some(r));
        assert_eq!(s.g_nodes[pattern].pattern.as_ref().map(|node| node.int_540), Some(5));
        assert_eq!(s.geometry(pattern).pattern.map(|data| data.int_404), Some(5));
    }

    #[test]
    fn a_step_that_is_not_rigid_closes_nothing_without_loops() {
        let (mut s, pattern, _, r) = model(&[1], Some(TAU / 5.0));
        let mut processor = processor(&s, pattern);
        assert!(!s.process_rnodes_and_loops(&mut processor));
        assert_eq!(processor.r, r);
        assert!(processor.loops.is_empty());
        assert_eq!(s.g_nodes[pattern].pattern.as_ref().map(|node| node.int_540), Some(0));
    }

    #[test]
    fn two_stars_of_different_multipliers_make_two_centre_loops_that_close_the_pattern() {
        // The walk from the point 2: the first star gives the point 3 with 1, the second star finds it again with
        // 3, and from the point 3 the second star finds the point 2 with 1 − 3. The loops have the value 2 and the
        // skip byte, thus the third walk of process_loops closes the pattern with 2.
        let (mut s, pattern, _, _) = model(&[1, 3], None);
        // Without the type classes (option 10510 at 0), `stack_pattern_path` gives no d node.
        s.globals.options.set_key(10_510, 0, || false);
        let mut processor = processor(&s, pattern);
        s.find_loops(&mut processor);
        assert_eq!(processor.loops.len(), 2);
        assert!(
            processor
                .loops
                .iter()
                .all(|l| l.value == 2 && l.skip && l.angle.is_none())
        );
        assert!(s.process_loops(&processor));
        assert_eq!(s.g_nodes[pattern].pattern.as_ref().map(|node| node.int_540), Some(2));
    }

    #[test]
    fn equal_multipliers_compare_modulo_the_count() {
        let (mut s, pattern, _, _) = model(&[1], None);
        assert!(!s.equal_multipliers_half(pattern, 1, 6, false));
        s.g_nodes[pattern].pattern.as_mut().expect("a pattern node").int_540 = 5;
        assert!(s.equal_multipliers_half(pattern, 1, 6, false));
        assert!(s.equal_multipliers_half(pattern, -4, 1, false));
        assert!(!s.equal_multipliers_half(pattern, 0, 2, true));
        s.g_nodes[pattern].pattern.as_mut().expect("a pattern node").int_540 = 4;
        assert!(s.equal_multipliers_half(pattern, 0, 2, true));
        assert!(!s.equal_multipliers_half(pattern, 0, 2, false));
    }

    #[test]
    fn largest_common_divisor_takes_the_largest_shared_factor_or_one() {
        assert_eq!(largest_common_divisor(12, 18), 6);
        assert_eq!(largest_common_divisor(7, 5), 1);
        assert_eq!(largest_common_divisor(1, 9), 1);
        assert_eq!(largest_common_divisor(0, 9), 1);
        assert_eq!(largest_common_divisor(8, 8), 8);
    }

    #[test]
    fn loop_count_rounds_two_pi_over_the_step() {
        let (k, distance) = loop_count(TAU / 6.0);
        assert_eq!(k, 6);
        assert!(distance < 1e-12);
        let (k, _) = loop_count(-TAU / 4.0);
        assert_eq!(k, -4);
        let (k, distance) = loop_count(1.0);
        assert_eq!(k, 6);
        assert!((distance - (TAU - 6.0)).abs() < 1e-12);
    }
}
