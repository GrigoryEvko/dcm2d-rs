//! The guard of `DCM2_tangency_implies_identical(unknown_list, system_dimension_list, global)` (0x9ee180, decompiled
//! line 798 of `prune_overconstrained`).
//!
//! The rule walks `unknown_list` two times. The first walk reads each circle (the types 2 and 12) with no flag, and
//! flags it and its identicals. It has three parts, and each part can make an IDENTICAL into `system_dimension_list`:
//!
//! 1. Two TANGENT lines L1 and L2 of the circle C with a common point Q (decompiled lines 333 to 777, the make at
//!    0x9f01b5). The tests of the act read the help points or the near points of the two tangencies
//!    (`enquire_help_point`, `DCM2_gm_near_point`) and `different_directions`.
//! 2. A circle C2 tangent to C, with two points of different identity classes on C and C2 (lines 781 to 1256).
//! 3. Three circles A, B, and D that are tangent to C and to each other (lines 1260 to 1474), with
//!    `DCM2_dm_circle_signs` and `tangency_between_circles_is_outside`.
//!
//! The second walk (lines 1489 to 1667) calls the rule on the list of slot 26 of each node (the members of a set),
//! and reads each parametric curve (the types 4 to 6) with two TANGENT lines: two fixed parameter nodes with the same
//! parameter value, or a common point with `DCM2_g_misc::same_tangent`, give the IDENTICAL of the two lines.
//!
//! Measured with `gdb` (the effect files of task C.1gk, and a breakpoint on each make of the rule, task C.1gs): the
//! rule acts in 4 CAD models (size 30), and each act is part 1 (0x9f01b5): 10, 2, 7, and 1 times in the seeds 19479,
//! 20741, 26053, and 29851. The effect files give no act in COMSOL, but a breakpoint on the make at 0x9f01b5 sees 2,
//! 10, 4, and 6 makes in the COMSOL seeds 7421, 8885, 24356, and 28856, and the guard stops there. In the COMSOL seed
//! 32516 the first `different_directions` gives `true` 3 times, and the guard also does not stop. The port has no part
//! of the rule: the
//! guard [`System::guard_tangency_implies_identical`] stops where a part can act. The guard also reads the members of
//! each set of the application, as the second walk does.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use crate::measure::dimension_points::gm_near_point;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::system::nodes::{Bond, GNode};
use crate::system::{Partition, System};

impl<F: Application> System<F> {
    /// The guard of `DCM2_tangency_implies_identical` (0x9ee180) in the partition `p`: refer to the module doc. Each
    /// test reads the topology of a part up to its geometric tests, thus the guard can stop also where the original
    /// does not act. O(n·b³) in the nodes and their TANGENT and COINCIDENT bonds.
    ///
    /// # Panics
    ///
    /// Where a part can act: the parts of the rule come with task B.4.
    pub(crate) fn guard_tangency_implies_identical(&self, p: Id<Partition>) {
        let unknown = nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown);
        // The second walk gives the rule the member list (slot 26) of each set of the application.
        let members = unknown
            .iter()
            .filter(|&&g| self.is_app_set(g))
            .flat_map(|&g| self.set_members(g));
        let nodes: Vec<Id<GNode>> = unknown.iter().copied().chain(members).collect();
        for g in nodes {
            match self.geometry(g).kind.0 {
                2 | 12 => {
                    assert!(
                        !self.tangent_lines_meet(g),
                        "the IDENTICAL of two tangent lines of a circle with a common point in \
                         DCM2_tangency_implies_identical (0x9ee180) comes with task B.4"
                    );
                    assert!(
                        !self.tangent_circles_share_two_points(g),
                        "the IDENTICAL of two tangent circles with two common points in DCM2_tangency_implies_identical \
                         (0x9ee180) comes with task B.4"
                    );
                    assert!(
                        !self.three_tangent_circles(g),
                        "the IDENTICAL of a circle tangent to three tangent circles in DCM2_tangency_implies_identical \
                         (0x9ee180) comes with task B.4"
                    );
                }
                4..=6 => assert!(
                    !self.parametric_tangent_lines(g),
                    "the IDENTICAL of two tangent lines of a parametric curve in DCM2_tangency_implies_identical \
                     (0x9ee180) comes with task B.4"
                ),
                _ => {}
            }
        }
    }

    /// The topology of part 1 for the circle `c`: two TANGENT lines L1 and L2 of `c` in different identity classes
    /// (+144), a COINCIDENT of L1 to a point Q that is not coincident to `c`, a COINCIDENT of L2 to a node in the
    /// class of Q (more than 0), and [`Self::tangent_point_measured`] of Q. O(b³).
    fn tangent_lines_meet(&self, c: Id<GNode>) -> bool {
        let tangents = self.active_stack(c, ConstraintKind::TANGENT);
        if tangents.len() <= 1 {
            return false;
        }
        let lines: Vec<(Id<Bond>, Id<GNode>)> = tangents
            .iter()
            .map(|&h| (h, self.other_node(h)))
            .filter(|&(_, l)| self.geometry(l).kind == GeometryKind::LINE)
            .collect();
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        lines.iter().enumerate().any(|(i, &(h1, l1))| {
            lines.iter().enumerate().any(|(j, &(h2, l2))| {
                i != j
                    && (class(l2) <= 0 || class(l2) != class(l1))
                    && self.active_stack(l1, ConstraintKind::COINCIDENT).iter().any(|&k| {
                        let q = self.other_node(k);
                        self.geometry(q).kind == GeometryKind::POINT
                            && class(q) > 0
                            && !self.coincident_to(q, c)
                            && self.tangent_point_measured(c, q)
                            && self
                                .active_stack(l2, ConstraintKind::COINCIDENT)
                                .iter()
                                .any(|&m| class(self.other_node(m)) == class(q))
                            && self.one_tangent_point(c, [h1, h2], q)
                    })
            })
        })
    }

    /// The geometric tests of part 1 (decompiled lines 667 to 737) for the circle `c`, its TANGENT bonds `h1` and `h2`
    /// to the lines L1 and L2, and their common point `q`: the tangent points T1 and T2
    /// ([`Self::tangent_point`]) must have the same direction from the centre of `c` (slot 53) and from `q`
    /// (`different_directions` with the linear resolution is `false` for the two pairs of vectors). O(1).
    ///
    /// `different_directions(a, b, L)` (0x9dd780) is `true` if a or b is shorter than L, or if the scalar product of
    /// the two unit vectors is less than 1/√2.
    fn one_tangent_point(&self, c: Id<GNode>, [h1, h2]: [Id<Bond>; 2], q: Id<GNode>) -> bool {
        let view = self.bond_globals().view;
        let linear = self.globals.resolutions.linear;
        let centre = self.bond_geometry(c).value(&view);
        let (Some(t1), Some(t2)) = (self.tangent_point(c, h1), self.tangent_point(c, h2)) else {
            return false;
        };
        let point = self.bond_geometry(q).value(&view);
        let different = |a: Vec2, b: Vec2| {
            let (la, lb) = (a.length(), b.length());
            linear > la || linear > lb || a.dot(b) / (la * lb) < std::f64::consts::FRAC_1_SQRT_2
        };
        !different(t1 - centre, t2 - centre) && !different(t1 - point, t2 - point)
    }

    /// The tangent point of the TANGENT bond `h` of the circle `c` in part 1 (decompiled lines 675 to 710), or `None`
    /// where the original goes to the next bond. O(1).
    ///
    /// `DCM2_d_node::enquire_help_point(h)` (0x407620) gives the help object of the end of `h` (the end 0 for the
    /// bond +120, else the end 1), and the point is its `vector(true)` (slot 3). With no help vector, the point is
    /// `DCM2_gm_near_point(&q, L, C, &failed)` (0x5ccef0): the near point on C. If `failed` is set, the result is
    /// `None`.
    fn tangent_point(&self, c: Id<GNode>, h: Id<Bond>) -> Option<Vec2> {
        let view = self.bond_globals().view;
        let d = self.bonds[h].d_node;
        let end = usize::from(self.d_nodes[d].bonds[0] != h);
        if let Some(help) = self.d_nodes[d].data.vectors[end].as_ref() {
            return Some(help.vector(view.state, true));
        }
        let line = self.bond_geometry(self.other_node(h));
        let (point, _, failed) = gm_near_point(&line, &self.bond_geometry(c), &view, self.globals.resolutions.linear);
        (!failed).then_some(point)
    }

    /// The tests of part 1 for the point Q of two tangent lines of the circle `c` (decompiled lines 471 to 641): a
    /// DISTANCE of Q to a node in the class of `c`, or a circle C2 at a COINCIDENT of Q with a concentric point in a
    /// different class from the concentric point Z of `c`, a DISTANCE of Z (not an internal equal distance, not
    /// renormalised, with no variable) to a point in the class of the centre of C2, and a COINCIDENT line of Q tangent
    /// to `c` and to C2. O(b²).
    fn tangent_point_measured(&self, c: Id<GNode>, q: Id<GNode>) -> bool {
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let in_class = |h: Id<Bond>, x: Id<GNode>| class(x) > 0 && class(self.other_node(h)) == class(x);
        if self
            .active_stack(q, ConstraintKind::DISTANCE)
            .iter()
            .any(|&h| in_class(h, c))
        {
            return true;
        }
        let Some(centre) = self.concentric_point(c, false) else {
            return false;
        };
        let at_q = self.active_stack(q, ConstraintKind::COINCIDENT);
        at_q.iter().any(|&h| {
            let c2 = self.other_node(h);
            if !matches!(self.geometry(c2).kind.0, 2 | 12) || in_class(h, c) {
                return false;
            }
            let Some(centre2) = self.concentric_point(c2, false) else {
                return false;
            };
            if class(centre) > 0 && class(centre) == class(centre2) {
                return false;
            }
            let measured = self.active_stack(centre, ConstraintKind::DISTANCE).iter().any(|&k| {
                let d = self.bonds[k].d_node;
                !self.an_internal_equal_distance(d)
                    && !self.d_renormalised(d)
                    && !self.dimension_has_variable(d)
                    && self.geometry(self.other_node(k)).kind == GeometryKind::POINT
                    && in_class(k, centre2)
            });
            measured
                && at_q.iter().any(|&m| {
                    let line = self.other_node(m);
                    self.geometry(line).kind == GeometryKind::LINE
                        && self.tangent_to(line, c)
                        && self.tangent_to(line, c2)
                })
        })
    }

    /// The topology of part 2 for the circle `c`: a COINCIDENT of `c` to a point P1 that has a COINCIDENT to a circle
    /// C2 outside the class of `c`, with `c` tangent to C2, `c` and C2 not both with a fixed set, and a later
    /// COINCIDENT of `c` (from the top of the stack) to a point P2 in a different class from P1 that is coincident to
    /// C2. O(b²).
    fn tangent_circles_share_two_points(&self, c: Id<GNode>) -> bool {
        if self.active_stack(c, ConstraintKind::TANGENT).is_empty() {
            return false;
        }
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let fixed = self.fixed_set_node(c, None).is_some();
        let points = self.active_stack(c, ConstraintKind::COINCIDENT);
        points.iter().enumerate().any(|(i, &h)| {
            let p1 = self.other_node(h);
            self.geometry(p1).kind == GeometryKind::POINT
                && self.active_stack(p1, ConstraintKind::COINCIDENT).iter().any(|&k| {
                    let c2 = self.other_node(k);
                    matches!(self.geometry(c2).kind.0, 2 | 12)
                        && (class(c2) <= 0 || class(c2) != class(c))
                        && self.tangent_to(c, c2)
                        && !(fixed && self.fixed_set_node(c2, None).is_some())
                        && points[i + 1..].iter().any(|&m| {
                            let p2 = self.other_node(m);
                            self.geometry(p2).kind == GeometryKind::POINT
                                && (class(p1) <= 0 || class(p1) != class(p2))
                                && self.coincident_to(c2, p2)
                        })
                })
        })
    }

    /// The topology of part 3 for the circle `c`: three TANGENT bonds i < j < k of `c` (more than two bonds, from the
    /// top of the stack) to the circles A, B, and D, each one outside the classes of `c` and of the circles before it,
    /// with B tangent to A, and D tangent to A and to B. O(b³).
    fn three_tangent_circles(&self, c: Id<GNode>) -> bool {
        let tangents = self.active_stack(c, ConstraintKind::TANGENT);
        if tangents.len() <= 2 {
            return false;
        }
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let outside = |g: Id<GNode>, others: &[Id<GNode>]| {
            matches!(self.geometry(g).kind.0, 2 | 12) && (class(g) <= 0 || others.iter().all(|&o| class(o) != class(g)))
        };
        let ends: Vec<Id<GNode>> = tangents.iter().map(|&h| self.other_node(h)).collect();
        ends.iter().enumerate().any(|(i, &a)| {
            outside(a, &[c])
                && ends.iter().enumerate().skip(i + 1).any(|(j, &b)| {
                    outside(b, &[c, a])
                        && self.tangent_to(b, a)
                        && ends[j + 1..]
                            .iter()
                            .any(|&d| outside(d, &[c, a, b]) && self.tangent_to(d, b) && self.tangent_to(d, a))
                })
        })
    }

    /// The topology of the second walk for the parametric curve `g`: two TANGENT bonds i < j of `g` (from the top of
    /// the stack) to the lines L1 and L2 in different classes, with two parameter nodes that have a fixed set
    /// (`DCM2_p_node_util::fixed_set`), or with a COINCIDENT of L1 to a point in the class of a COINCIDENT end of L2.
    /// O(b³).
    fn parametric_tangent_lines(&self, g: Id<GNode>) -> bool {
        let tangents = self.active_stack(g, ConstraintKind::TANGENT);
        let class = |x: Id<GNode>| self.g_nodes[x].identity_class;
        let fixed = |h: Id<Bond>| {
            self.parameter_node_of_bond(g, h)
                .and_then(|n| self.fixed_set(n))
                .is_some()
        };
        let line = |h: Id<Bond>| self.geometry(self.other_node(h)).kind == GeometryKind::LINE;
        tangents.iter().enumerate().any(|(i, &hi)| {
            let l1 = self.other_node(hi);
            line(hi)
                && tangents[i + 1..].iter().any(|&hj| {
                    let l2 = self.other_node(hj);
                    if !line(hj) || (class(l2) > 0 && class(l2) == class(l1)) {
                        return false;
                    }
                    if fixed(hi) && fixed(hj) {
                        return true;
                    }
                    let at_l2 = self.active_stack(l2, ConstraintKind::COINCIDENT);
                    self.active_stack(l1, ConstraintKind::COINCIDENT).iter().any(|&k| {
                        let q = self.other_node(k);
                        self.geometry(q).kind == GeometryKind::POINT
                            && class(q) > 0
                            && at_l2.iter().any(|&m| class(self.other_node(m)) == class(q))
                    })
                })
        })
    }
}
