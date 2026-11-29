//! The fixed infos of `DCM2_effectively_fixed` (constructor 0x4caba0) and the reads of the part children in
//! `DCM2_effectively_fixed::process(unknown_list)` (0x4cbb00, decompiled line 787 of `prune_overconstrained`).
//!
//! The object keeps one `DCM2_fixed_info` (0x18 bytes, constructor 0x4ca380) for each node that an update reaches.
//! The info holds a copy of the geometry of its node (a `DCM2_point` or a `DCM2_line` with a cache) and three flags:
//! the position is fixed (+16), the angle is fixed (+17), and the info is inconsistent (+18). The port keeps the
//! flags and the position of a point, because the reads of a part child depend only on them. The geometry tests of
//! the updates (`DCM2_geometries_coincident`, `DCM2_geometries_parallel`) compare two geometries of one identity or
//! angle class: the port takes each test as consistent. An inconsistent test sets +18, which gives an update and one
//! more round.
//!
//! A part child has no cache, thus an update reads it through the application in two cases:
//!
//! - The make of its fixed info reads its base point, then its direction (`line_base_point` and `line_direction`,
//!   0x4ca565 and 0x4ca58f).
//! - In `process_identities`, the geometry G of the updates is the geometry of a fixed node. The tests and the makes
//!   of `DCM2_fixed_info::update_freedom` (0x4ca4a0) read G. In `process_angles` and `process_line_positions`, G is
//!   the copy of a fixed info or a temporary line, which have a cache.
//!
//! The port keeps the infos in the partition ([`super::Partition::fixed_infos`]) from the first call of `process`
//! in one `prune_overconstrained` to the next calls after a start again of the rules.

use std::collections::{HashMap, HashSet};

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::no_cache::LineRead;
use super::nodes::{FixedState, GNode};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;

/// The flag of an identity d node (bit 0 of d +296)
const IDENTITY: u32 = 1;

/// The state of one `DCM2_fixed_info` that the reads depend on.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FixedInfo {
    /// +16: the position is fixed
    pub position: bool,
    /// +17: the angle is fixed
    pub angle: bool,
    /// +18: the info is inconsistent
    pub inconsistent: bool,
    /// The position of the `DCM2_point` of the info (+8) for a point, `None` for a line
    pub point: Option<Vec2>,
}

/// The fixed infos of one `DCM2_effectively_fixed` object, by g node (the hash table +40).
pub type FixedInfos = HashMap<Id<GNode>, FixedInfo>;

/// The geometry G of an update.
#[derive(Clone, Copy, Debug)]
enum Target {
    /// The geometry of a node: a part child reads it through the application
    Node(Id<GNode>),
    /// The copy of the fixed info of a node (+8), which has a cache
    Info(Id<GNode>),
    /// A temporary line with a cache (`process_line_positions`)
    Temporary,
}

/// The arguments a2, a3, and a5 of `DCM2_fixed_info::update_freedom(G, a2, a3, a4, a5)` (0x4ca4a0). The argument
/// a4 (perpendicular) changes only the angle test, which the port takes as consistent.
#[derive(Clone, Copy, Debug)]
struct Freedom {
    /// a2: the update fixes the position
    position: bool,
    /// a3: the update fixes the angle
    angle: bool,
    /// a5: the source is inconsistent
    inconsistent: bool,
}

impl<F: Application> System<F> {
    /// The reads of `DCM2_effectively_fixed::process(unknown_list)` (0x4cbb00) for the part children of `p`. O(r · n
    /// · i) in the rounds, the nodes, and their identicals.
    ///
    /// `process` calls `process_identities` (0x4cb400), `process_angles` (0x4cb8c0), and `process_line_positions`
    /// (0x4cac10) again while one of them gives an update. With a part child with no identicals, the first round
    /// reads 5 values and the second round reads 4 values (the probe and `tests/part_reads.rs`).
    ///
    /// With `first` (the first call of the prune), the object is new and has no fixed info. Else the infos of the
    /// earlier calls exist. Measured with `gdb` in the generated model of the seed 15920 (the profile `cad`): four
    /// prunes have a second call of `process`, and each second call reads only the second round (0x4ca69c and
    /// 0x4ca5e9). In the seed 555, the second call also updates an identical of the part child that has only the
    /// angle from `process_angles` of the first call: `inconsistent_geometric_angle_with` reads the direction, then
    /// `DCM2_gm_make_identical` reads the direction, the base point, and the direction.
    ///
    /// # Panics
    ///
    /// For a part child that is not a fixed line (task K.3).
    pub fn effectively_fixed_reads(&mut self, p: Id<Partition>, first: bool) {
        let children = self.no_cache_nodes(p);
        if children.is_empty() {
            return;
        }
        for &g in &children {
            self.assert_fixed_line(g, "DCM2_effectively_fixed::process_identities (0x4cb400)");
        }
        let mut infos = if first {
            FixedInfos::new()
        } else {
            std::mem::take(&mut self.partitions[p].fixed_infos)
        };
        loop {
            if self.process_identities_reads(p, &mut infos) {
                self.process_angles_reads(p, &mut infos);
                self.process_line_positions_reads(p, &mut infos);
                continue;
            }
            if self.process_angles_reads(p, &mut infos) {
                self.process_line_positions_reads(p, &mut infos);
                continue;
            }
            if !self.process_line_positions_reads(p, &mut infos) {
                break;
            }
        }
        self.partitions[p].fixed_infos = infos;
    }

    /// `DCM2_effectively_fixed::process_identities(L)` (0x4cb400) on the unknown list of `p`. Return `true` if an
    /// update occurs. O(n · i).
    ///
    /// The walk goes from the head, and skips a node that is not a point or a line, or that has the flag of the call.
    /// A fixed node R gives its geometry G. A node R that is not fixed gives the copy of its fixed info if the info
    /// has the position (a point) or the position and the angle (a line), with a5 = +18 of the info. Then
    /// `DCM2_g_node::stack_identicals(R)` (0x5fc540) stacks R and its identicals ([`Self::identical_stack`]), and
    /// each node X from the top of the stack gets the flag and `update_freedom(X, G, true, true, false, a5)`.
    fn process_identities_reads(&self, p: Id<Partition>, infos: &mut FixedInfos) -> bool {
        let mut flagged = HashSet::new();
        let mut update = false;
        for r in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            let kind = self.geometry(r).kind;
            if !matches!(kind, GeometryKind::POINT | GeometryKind::LINE) || flagged.contains(&r) {
                continue;
            }
            let (g, inconsistent) = if self.g_nodes[r].fixed == FixedState::FIXED {
                (Target::Node(r), false)
            } else {
                // `a_concentric_geometry` is true for a point: it needs only the position.
                match infos.get(&r) {
                    Some(info) if info.position && (kind == GeometryKind::POINT || info.angle) => {
                        (Target::Info(r), info.inconsistent)
                    }
                    _ => continue,
                }
            };
            let freedom = Freedom {
                position: true,
                angle: true,
                inconsistent,
            };
            for x in self.identical_stack(r).into_iter().rev() {
                flagged.insert(x);
                update |= self.update_freedom_reads(infos, x, g, freedom);
            }
        }
        update
    }

    /// `DCM2_effectively_fixed::process_angles(L)` (0x4cb8c0) on the unknown list of `p`. Return `true` if an update
    /// occurs. O(n · b).
    ///
    /// For each line R from the head with no flag of the call and a fixed info with the angle, `stack_angled(R)`
    /// (0x4cb6f0) stacks the lines of the angle class of R ([`Self::angled_stack`], which flags them). Each line X
    /// from the top of the stack gets `update_freedom(X, copy of the info of R, false, true, perpendicular, +18 of the
    /// info of R)`.
    fn process_angles_reads(&self, p: Id<Partition>, infos: &mut FixedInfos) -> bool {
        let mut flagged = HashSet::new();
        let mut update = false;
        for r in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if self.geometry(r).kind != GeometryKind::LINE || flagged.contains(&r) {
                continue;
            }
            if !infos.get(&r).is_some_and(|info| info.angle) {
                continue;
            }
            let mut stack = Vec::new();
            self.angled_stack(r, &mut flagged, &mut stack);
            for x in stack.into_iter().rev() {
                // The loop reads +18 of the info of R again for each node (0x4cb9a0).
                let freedom = Freedom {
                    position: false,
                    angle: true,
                    inconsistent: infos[&r].inconsistent,
                };
                update |= self.update_freedom_reads(infos, x, Target::Info(r), freedom);
            }
        }
        update
    }

    /// `DCM2_effectively_fixed::process_line_positions(L)` (0x4cac10) on the unknown list of `p`. Return `true` if an
    /// update occurs. O(n · b²).
    ///
    /// For each point R from the head with no flag of the call, `set_flag_on_identicals` flags R and its identicals.
    /// If the info of R has the position, each line V of an active COINCIDENT of R (`store_all_active(6)`):
    ///
    /// - With a fixed info that has the angle: if that info is inconsistent, `update_freedom(R, copy of the info of R,
    ///   true, false, false, true)`. Else `update_freedom(V, the line through R with the direction of V, true, false,
    ///   false, +18 of R)`.
    /// - Else, for each point Q of an active COINCIDENT of V that is not in the identity class of R and has an info
    ///   with the position, at a distance L or more from R: `update_freedom(V, the line through R and Q, true, true,
    ///   false, +18 of Q or of R)`.
    fn process_line_positions_reads(&self, p: Id<Partition>, infos: &mut FixedInfos) -> bool {
        let linear = self.globals.resolutions.linear;
        let mut flagged = HashSet::new();
        let mut update = false;
        for r in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if self.geometry(r).kind != GeometryKind::POINT || flagged.contains(&r) {
                continue;
            }
            self.flag_active_identicals(r, &mut flagged);
            if !infos.get(&r).is_some_and(|info| info.position) {
                continue;
            }
            for h in self.active_stack(r, ConstraintKind::COINCIDENT) {
                let v = self.other_node(h);
                if self.geometry(v).kind != GeometryKind::LINE {
                    continue;
                }
                let info_r = infos[&r];
                match infos.get(&v).copied() {
                    Some(info_v) if info_v.angle => {
                        let (x, g, freedom) = if info_v.inconsistent {
                            (r, Target::Info(r), (true, false, true))
                        } else {
                            (v, Target::Temporary, (true, false, info_r.inconsistent))
                        };
                        let freedom = Freedom {
                            position: freedom.0,
                            angle: freedom.1,
                            inconsistent: freedom.2,
                        };
                        update |= self.update_freedom_reads(infos, x, g, freedom);
                    }
                    _ => {
                        let class = self.g_nodes[r].identity_class;
                        for h2 in self.active_stack(v, ConstraintKind::COINCIDENT) {
                            let q = self.other_node(h2);
                            if self.geometry(q).kind != GeometryKind::POINT
                                || (self.g_nodes[q].identity_class > 0 && self.g_nodes[q].identity_class == class)
                            {
                                continue;
                            }
                            let Some(info_q) = infos.get(&q).copied().filter(|info| info.position) else {
                                continue;
                            };
                            let (Some(a), Some(b)) = (infos[&r].point, info_q.point) else {
                                continue;
                            };
                            if linear <= (a - b).length() {
                                let freedom = Freedom {
                                    position: true,
                                    angle: true,
                                    inconsistent: info_q.inconsistent || infos[&r].inconsistent,
                                };
                                update |= self.update_freedom_reads(infos, v, Target::Temporary, freedom);
                            }
                        }
                    }
                }
            }
        }
        update
    }

    /// `DCM2_effectively_fixed::update_freedom(x, G, a2, a3, a4, a5)` (0x4ca870), then
    /// `DCM2_fixed_info::update_freedom` (0x4ca4a0): the reads of a part child and the new flags of the info of `x`.
    /// Return `true` for an update. O(1).
    ///
    /// 1. The function makes the info of `x` if it does not exist: a line reads its base point, then its direction.
    /// 2. An inconsistent info gives no update. With a5, the info becomes inconsistent: an update.
    /// 3. With a2 and the position: `DCM2_geometry::identical` (0x4ca69c) reads the direction of G, then the direction
    ///    and the base point. Then without a3, no update.
    /// 4. With a3 (the label at 0x4ca5d0): with the angle, `inconsistent_geometric_angle_with` (0x4ca5e9) reads the
    ///    direction of G. Then with a2, `DCM2_gm_make_identical` (0x4ca620) reads the direction, the base point, and
    ///    the direction of G, and the info gets the position and the angle, if it does not have the two. Without a2,
    ///    the make of a parallel or a perpendicular gives the angle, if the info does not have it.
    /// 5. With a2 and without a3: `DCM2_gm_make_concentric` gives the position, if the info does not have it.
    fn update_freedom_reads(&self, infos: &mut FixedInfos, x: Id<GNode>, g: Target, freedom: Freedom) -> bool {
        let reads = |r: &[LineRead]| {
            if let Target::Node(n) = g {
                self.record_line_reads(n, r);
            }
        };
        let info = *infos.entry(x).or_insert_with(|| {
            let point = match self.read_value(x) {
                Some(GeometryValue::Point { position }) => Some(position),
                _ => {
                    self.record_line_reads(x, &[LineRead::Point, LineRead::Direction]);
                    None
                }
            };
            FixedInfo {
                point,
                ..FixedInfo::default()
            }
        });
        if info.inconsistent {
            return false;
        }
        if freedom.inconsistent {
            infos.insert(
                x,
                FixedInfo {
                    inconsistent: true,
                    ..info
                },
            );
            return true;
        }
        if freedom.position && info.position {
            reads(&[LineRead::Direction, LineRead::Direction, LineRead::Point]);
            if !freedom.angle {
                return false;
            }
        }
        if freedom.angle {
            if info.angle {
                reads(&[LineRead::Direction]);
            }
            if freedom.position {
                if info.position && info.angle {
                    return false;
                }
                reads(&[LineRead::Direction, LineRead::Point, LineRead::Direction]);
                let point = info.point.map(|old| self.target_point(infos, g).unwrap_or(old));
                infos.insert(
                    x,
                    FixedInfo {
                        position: true,
                        angle: true,
                        point,
                        ..info
                    },
                );
                return true;
            }
            if info.angle {
                return false;
            }
            infos.insert(x, FixedInfo { angle: true, ..info });
            return true;
        }
        if !freedom.position || info.position {
            return false;
        }
        let point = info.point.map(|old| self.target_point(infos, g).unwrap_or(old));
        infos.insert(
            x,
            FixedInfo {
                position: true,
                point,
                ..info
            },
        );
        true
    }

    /// The position of the geometry G of an update for a point: the value of a node, or the point of a fixed info.
    fn target_point(&self, infos: &FixedInfos, g: Target) -> Option<Vec2> {
        match g {
            Target::Node(n) => match self.read_value(n) {
                Some(GeometryValue::Point { position }) => Some(position),
                _ => None,
            },
            Target::Info(n) => infos.get(&n).and_then(|info| info.point),
            Target::Temporary => None,
        }
    }

    /// The stack of `DCM2_g_node::stack_identicals(stack, null, false)` (0x5fc540, then
    /// `DCM2_g_node_util::stack_identicals`, 0x606310) of `g`, in the order of the pushes: `g`, then for each active
    /// identity bond (bit 0 of d +296) from the head of the bond list, the stack of the node at the other end if it
    /// has no flag of this call (a walk in preorder). O(n + b) in the identicals.
    #[must_use]
    pub fn identical_stack(&self, g: Id<GNode>) -> Vec<Id<GNode>> {
        let mut stack = Vec::new();
        self.stack_identicals_walk(g, &mut HashSet::new(), &mut stack);
        stack
    }

    /// The recursion of [`Self::identical_stack`]: push and flag `g`, then walk its active identity bonds.
    fn stack_identicals_walk(&self, g: Id<GNode>, flagged: &mut HashSet<Id<GNode>>, stack: &mut Vec<Id<GNode>>) {
        stack.push(g);
        flagged.insert(g);
        for h in self.active_bonds(g) {
            let other = self.other_node(h);
            if self.d_nodes[self.bonds[h].d_node].flags & IDENTITY != 0 && !flagged.contains(&other) {
                self.stack_identicals_walk(other, flagged, stack);
            }
        }
    }

    /// `stack_angled(g, flag, stack)` (0x4cb6f0): if `g` has no flag, flag it, push it, and walk each active bond
    /// to a line with an identity d node or a PARALLEL or a PERPENDICULAR (the types 4 and 5) in the same way (a
    /// walk in preorder). O(n + b) in the lines of the class.
    fn angled_stack(&self, g: Id<GNode>, flagged: &mut HashSet<Id<GNode>>, stack: &mut Vec<Id<GNode>>) {
        if !flagged.insert(g) {
            return;
        }
        stack.push(g);
        for h in self.active_bonds(g) {
            let other = self.other_node(h);
            let d = &self.d_nodes[self.bonds[h].d_node];
            let angled =
                d.flags & IDENTITY != 0 || matches!(d.kind, ConstraintKind::PARALLEL | ConstraintKind::PERPENDICULAR);
            if self.geometry(other).kind == GeometryKind::LINE && angled {
                self.angled_stack(other, flagged, stack);
            }
        }
    }
}
