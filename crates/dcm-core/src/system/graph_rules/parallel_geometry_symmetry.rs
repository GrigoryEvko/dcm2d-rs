//! The static `parallel_geometry_symmetry(d, list)` (0xa7c090) in the first walk of `self_symmetry_triangles`
//! (0xa7c860): the rule of a symmetry star whose two ends G and H are parallel (the class +148) and not parallel or
//! perpendicular to the axis X.
//!
//! Two parallel ends that are symmetric about X are parallel or perpendicular to X. The rule decides which one and
//! makes the PARALLEL or the PERPENDICULAR of G and X. After a PERPENDICULAR, the two ends are on one line
//! perpendicular to X, and the rule makes the IDENTICAL of G and H, then prunes the star.
//!
//! # The measured path (`gdb` in the generated CAD models of the seeds 1995, 3388, and 7761)
//!
//! G and H have no fixed set, they are not identical, and `effectively_distanced` gives 0. The SYMMETRIC has no
//! specified alignment, thus the directions decide (0xa7c4af). In the seeds 1995 and 3388, the rule makes the
//! PERPENDICULAR (`allowed_implication` 1, `causes_tc_contradiction` 0), then the IDENTICAL of G and H (G is now
//! perpendicular to X), then slot 58 of the star d node. In the seed 7761, the rule makes the PARALLEL.

use dcm_frustum::app::Application;

use crate::branch::jbe;
use crate::model::arena::Id;
use crate::model::dimension::flags::ALIGNMENT_SPECIFIED;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::NodeList;
use crate::system::System;
use crate::system::failure::rig::{geometries_parallel, geometries_perpendicular};
use crate::system::nodes::{DNode, GNode};
use crate::system::type_classes::GComp;

/// The bit 0 of the d node flag word (+296): an identity
const D_IDENTITY: u32 = 1;

/// The constraint that the directions select: the label of the make in the original.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Make {
    /// `LABEL_25`: the PARALLEL of G and X
    Parallel,
    /// `LABEL_29`: the PERPENDICULAR of G and X, then the IDENTICAL of G and H
    Perpendicular,
}

impl<F: Application> System<F> {
    /// The first walk of `self_symmetry_triangles` (0xa7c860) for the type 41 star d node `d` with an active first
    /// bond: `parallel_geometry_symmetry(star d node +528, list)` if `an_angular_geometry(gact, true)` (0x5913e0) and
    /// `DCM2_g_node::parallel(gact, goth)` (0x48d0b0). The result is the number of new d nodes. O(b) plus the rule.
    ///
    /// # Panics
    ///
    /// As [`Self::parallel_geometry_symmetry`].
    pub(crate) fn parallel_geometry_symmetry_of(&mut self, d: Id<DNode>, list: Id<NodeList<DNode>>) -> u32 {
        let (gact, goth, _) = self.symmetry_star_nodes(d);
        if !self.an_angular_geometry_strict(gact) || !self.g_parallel(gact, goth) {
            return 0;
        }
        let star = self
            .symmetry_star_of_d(d)
            .expect("a type 41 d node is a star d node of a symmetry star");
        let first = self.star_d_nodes(star)[0];
        self.parallel_geometry_symmetry(first, list)
    }

    /// `parallel_geometry_symmetry(d, list)` (0xa7c090) for the first star d node `d` of a symmetry star: G is the
    /// node of the first bond of `d`, H its star partner (slot 277), and X the axis (slot 287). The result is 1 if the
    /// rule makes a d node, else 0. O(b) in the bonds of the walk of `effectively_distanced`, plus the makes.
    ///
    /// 1. The result is 0 if G is parallel or perpendicular to X (the class +148).
    /// 2. With the fixed sets of G and of H (`fixed_set(null, null)`, G first): the result is 0 if the geometries of G
    ///    and H are not parallel and not perpendicular (`DCM2_geometries_parallel` and
    ///    `DCM2_geometries_perpendicular` with the linear and the angular resolution).
    /// 3. If G and H have one identity class (+144, more than 0), the rule does no IDENTICAL. Else a line G that is
    ///    effectively distanced to H ([`Self::ends_effectively_distanced`]) selects the PARALLEL.
    /// 4. Else the directions dG and dH (slot 172) and dX (slot 52 of X) select: the PARALLEL if |(dH × dX)·(dG × dX)|
    ///    is not more than |(dH · dX)·(dG · dX)| (`comisd` with `jbe`), else the PERPENDICULAR.
    /// 5. The PARALLEL (`LABEL_25`): if G is not parallel to X, `allowed_implication(G, X)`, and no
    ///    `causes_tc_contradiction(G, X, PARALLEL)`, `make_constraint(G, PARALLEL, X, list, ...)` (0x5f12d0). Else the
    ///    result is 0.
    /// 6. The PERPENDICULAR (`LABEL_29`): if G is not perpendicular to X, `allowed_implication(G, X)`, and no
    ///    `causes_tc_contradiction(G, X, PERPENDICULAR)`, the PERPENDICULAR of G and X. Then, unless G and H have one
    ///    identity class: if G is perpendicular to X, G is a line, `allowed_implication(G, H)`, and no
    ///    `causes_tc_contradiction(G, H, IDENTICAL)`, the IDENTICAL of G and H and slot 58 of `d` with the status 15
    ///    (the prune of the star).
    /// 7. With a new d node and `collect_constraint_loops(1)`: the constraint loop "parallel_geometry_symmetry" of the
    ///    third star d node, the path of the direction (the component 1) from G to H, and the last new d node.
    ///
    /// # Panics
    ///
    /// For a SYMMETRIC with a specified alignment (the dimension flag 0x40): slot 184 of the SYMMETRIC d node and
    /// `DCM2_g_node_util::parallel_alignment` (0xa7c26a) come with task B.4. Also as the makes.
    pub(crate) fn parallel_geometry_symmetry(&mut self, d: Id<DNode>, list: Id<NodeList<DNode>>) -> u32 {
        let h1 = self.d_nodes[d].bonds[0];
        let (g, h, axis) = (self.bonds[h1].g_node, self.star_partner(h1), self.star_axis(d));
        if self.g_parallel(g, axis) || self.perpendicular(g, axis) {
            return 0;
        }
        let (fixed_g, fixed_h) = (self.fixed_set_node(g, None), self.fixed_set_node(h, None));
        if fixed_g.is_some() && fixed_h.is_some() {
            let globals = self.bond_globals();
            let (bg, bh) = (self.bond_geometry(g), self.bond_geometry(h));
            if !geometries_parallel(&bg, &bh, globals.angular, &globals.view)
                && !geometries_perpendicular(&bg, &bh, globals.angular, &globals.view)
            {
                return 0;
            }
        }
        let class = self.g_nodes[g].identity_class;
        let identical = class > 0 && class == self.g_nodes[h].identity_class;
        let distanced = !identical
            && self.geometry(g).kind == GeometryKind::LINE
            && self.ends_effectively_distanced(g, h, &mut Vec::new());
        let star = self.symmetry_star_of_d(d).expect("a star d node of a symmetry star");
        let origin = self.g_nodes[star]
            .star
            .as_ref()
            .expect("a star g node has its data")
            .origin;
        let make = if distanced {
            Make::Parallel
        } else {
            assert!(
                self.d_nodes[origin].data.flags & ALIGNMENT_SPECIFIED == 0,
                "slot 184 and DCM2_g_node_util::parallel_alignment (0xa7c26a) of a SYMMETRIC with a specified \
                 alignment in parallel_geometry_symmetry (0xa7c090) come with task B.4"
            );
            self.symmetric_ends_make(g, h, axis)
        };
        let made = match make {
            Make::Parallel => {
                if self.g_parallel(g, axis) || !self.allowed_implication(g, axis) {
                    return 0;
                }
                let p = self.partition_of(g);
                if self.causes_parallel_contradiction(p, g, axis) {
                    return 0;
                }
                self.make_triangle_constraint(g, axis, ConstraintKind::PARALLEL, list)
            }
            Make::Perpendicular => {
                let mut made = None;
                if !self.perpendicular(g, axis)
                    && self.allowed_implication(g, axis)
                    && !self.causes_perpendicular_contradiction(g, axis)
                {
                    made = Some(self.make_triangle_constraint(g, axis, ConstraintKind::PERPENDICULAR, list));
                }
                if !identical
                    && self.perpendicular(g, axis)
                    && self.geometry(g).kind == GeometryKind::LINE
                    && self.allowed_implication(g, h)
                {
                    let p = self.partition_of(g);
                    let tt = self.active_tt(p);
                    if !self.causes_identical_contradiction(g, h, tt) {
                        made = Some(self.make_identical(p, g, h, list));
                        self.prune_symmetry_star_d(d);
                    }
                }
                let Some(made) = made else {
                    return 0;
                };
                made
            }
        };
        let p = self.partition_of(g);
        if self.collect_constraint_loops(p, 1) {
            let mut members = vec![self.star_d_nodes(star)[2]];
            members.extend(self.equivalence_path(g, h, GComp::DIRECTION));
            members.push(made);
            self.partitions[p].plan.symmetry_identical_loops.push(members);
        }
        1
    }

    /// Step 4 of [`Self::parallel_geometry_symmetry`] (0xa7c4af thru 0xa7c587): the directions of G, H (slot 172),
    /// and X (slot 52, `line_direction(true, true)`), read in this sequence. O(1).
    fn symmetric_ends_make(&self, g: Id<GNode>, h: Id<GNode>, axis: Id<GNode>) -> Make {
        let view = self.bond_globals().view;
        let dg = self.bond_geometry(g).direction(&view);
        let dh = self.bond_geometry(h).direction(&view);
        let dx = self.bond_geometry(axis).line_direction(&view, true, true);
        let crosses = (dh.cross(dx) * dg.cross(dx)).abs();
        let dots = (dh.dot(dx) * dg.dot(dx)).abs();
        if jbe(crosses, dots) {
            Make::Parallel
        } else {
            Make::Perpendicular
        }
    }

    /// The static `effectively_distanced(a1, a2, flag)` (0xa7bf40): `true` if a chain of identities and DISTANCE d
    /// nodes joins the line `a1` to `a2` through lines. `flagged` holds the nodes with the flag. O(n + b) in the walk.
    ///
    /// 1. `a1` and `a2` with one identity class (+144, more than 0) give `true`.
    /// 2. Else `a1` gets the flag. The walk reads the first (active count, list +16) bonds of `a1` from the head. A
    ///    bond of an identity (bit 0 of d +296), or of a DISTANCE (the type 0) that is not an internal equal distance,
    ///    not directed (slot 82), and has no variable (+128), goes to the other node N. A line N with no flag gives
    ///    the recursion on N, and `true` stops the walk.
    fn ends_effectively_distanced(&self, a1: Id<GNode>, a2: Id<GNode>, flagged: &mut Vec<Id<GNode>>) -> bool {
        let class = self.g_nodes[a1].identity_class;
        if class > 0 && class == self.g_nodes[a2].identity_class {
            return true;
        }
        flagged.push(a1);
        for h in self.active_bonds(a1) {
            let d = self.bonds[h].d_node;
            let follow = self.d_nodes[d].flags & D_IDENTITY != 0
                || (self.d_nodes[d].kind == ConstraintKind::DISTANCE
                    && !self.an_internal_equal_distance(d)
                    && !self.d_directed(d)
                    && !self.dimension_has_variable(d));
            if !follow {
                continue;
            }
            let other = self.other_node(h);
            if !flagged.contains(&other)
                && self.geometry(other).kind == GeometryKind::LINE
                && self.ends_effectively_distanced(other, a2, flagged)
            {
                return true;
            }
        }
        false
    }
}
