//! Slot 89 of a `DCM2_normal_d_node`: `prepare_for_resolve(true, null, null)` (0x743750), which changes the NORMAL
//! into internal nodes before the resolve.
//!
//! For each end of the NORMAL, `construct_half` (0x7426a0) gives a line T through the foot point of the normal: a
//! line end is its own T. A circle end gets a new point P at the help point, a new line T through P along the tangent,
//! and three support d nodes: a COINCIDENT of the circle and P, a TANGENT of the circle and T (each with a
//! `DCM2_help_point_dimension` that holds the help point on the circle), and a COINCIDENT of P and T. Then the two T
//! lines get a PERPENDICULAR, the two foot points (P, or T for a line end) get a COINCIDENT, and the NORMAL gets the
//! status `REDUNDANT` with two passive bonds. The solve sees only the internal nodes.
//!
//! Measured with `gdb` in the wide session of the seed 19711 (a line and a circle, option 10290 at 1):
//! `get_help_points`, `normal_rotation` (1), `relax_normal_parameters` with `DCM2_gm_intersection_point` (1), the two
//! `construct_half`, `find_existing_point`, `find_existing_fixed_point`, `refine_construction_data` (0), then two
//! `DCM2_help_point_dimension` constructors and five `DCM2_normal_support_d_node` constructors.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::System;
use super::nodes::{DNode, GNode, Geometry};
use super::normal::{NormalIg, NormalPart};
use crate::measure::dimension_points::{HelpVector, gm_projected_point};
use crate::measure::turning_point::{TurningGlobals, TurningPoints, gm_normal_tp, gm_turning_point};
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::help_vector::VectorEnd;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_list};
use crate::model::status::NodeStatus;

/// The normal alignment `DCM_NORM_ALIGN_FREE` (3).
const NORM_ALIGN_FREE: i32 = 3;
/// The option key 10290: 1 for `DCM_OP_NORMAL_ROTATION`.
const NORMAL_OPTION: i32 = 10_290;

/// Return `true` for a circle (2) or a fixed-radius circle (12).
fn is_circle(kind: GeometryKind) -> bool {
    matches!(kind.0, 2 | 12)
}

/// `DCM2_circ_line_intersection(circle, line, h, out_c, out_l, null)` (0x5c53b0): the intersection of a circle and a
/// line nearest the help point `h` of the circle, or `None` if the line is farther than r + L from the centre. O(1).
///
/// With c the centre (slot 53), r the radius (slot 54), q the base point (slot 51), and d the unit direction (slot 52)
/// of the line, s = (c − q) × d. If |s| > L + r (`jbe` on `|s| <= L + r`), the result is `None`. If |s| > r − L, the
/// line is tangent: the point is c − s·(d.y, −d.x). Else f = c − s·(d.y, −d.x) and k = sqrt(r² − s²) give the two
/// points f + k·d and f − k·d. The point on the side of h along d ((h − c)·d and (p − c)·d of the same sign) is the
/// result: a product less than 0 gives f − k·d.
pub(crate) fn circ_line_intersection(c: Vec2, r: f64, q: Vec2, d: Vec2, h: Vec2, linear: f64) -> Option<Vec2> {
    let s = (c - q).cross(d);
    let m = s.abs();
    if !crate::branch::jbe(m, linear + r) {
        return None;
    }
    let n = Vec2::new(d.y, -d.x);
    if m > r - linear {
        return Some(c - n * s);
    }
    let k = d3u::maths::sqrt(r * r - s * s);
    let foot = c - n * s;
    let (plus, minus) = (foot + d * k, foot - d * k);
    let side = (h - c).dot(d);
    Some(if (plus - c).dot(d) * side < 0.0 { minus } else { plus })
}

/// The point and the line of one half of a normal: the results `a6` and `a7` of `construct_half` (0x7426a0).
struct Half {
    /// The new point P on a curve end, or `None` for a line end
    point: Option<Id<GNode>>,
    /// The line T: the end itself for a line, else the new tangent line
    line: Id<GNode>,
}

impl<F: Application> System<F> {
    /// Return the fields of the normal class of `d` for a change. O(1).
    ///
    /// # Panics
    ///
    /// If `d` is not a normal d node.
    fn normal_class_mut(&mut self, d: Id<DNode>) -> &mut super::normal::NormalClass {
        match &mut self.d_nodes[d].normal {
            Some(NormalPart::Normal(class)) => class,
            _ => panic!("the d node {d:?} is not a normal d node"),
        }
    }

    /// `DCM2_normal_d_node::normal_rotation()` (0x73eff0): `true` if option 10290 is 1, the node is not a system node
    /// (slot 129 with false), and the data flag 0x20 (the PGM frustum) is clear. O(1).
    pub(crate) fn normal_rotation(&self, d: Id<DNode>) -> bool {
        if self.globals.options.get(NORMAL_OPTION) != 1 || self.d_is_system(d) {
            return false;
        }
        self.d_nodes[d].data.flags & crate::model::dimension::flags::VALUE_ARGUMENT == 0
    }

    /// Return `true` if the d node is in the system dimension list of its partition: slot 129
    /// (`DCM2_d_node::system(false)`, 0x3fe2b0). O(1).
    fn d_is_system(&self, d: Id<DNode>) -> bool {
        let p = self.partition_of_d(d);
        self.d_nodes[d].links.list_field() == Some(self.partitions[p].system_dimensions)
    }

    /// `DCM2_normal_d_node::get_help_points(h1, h2, nr, true)` (0x73fa20) for a line and a circle, in each sequence:
    /// the foot points of the normal on the two ends. O(1).
    ///
    /// The help point of the circle end is `DCM2_dim_end::dm_help_point` of its end (the cached help point, projected
    /// onto the circle). The help point of the line end starts at the base point of the line (slot 169), and then
    /// gets the projection of the help point of the circle onto the line (`DCM2_gm_projected_point`). With
    /// `normal_rotation`, `relax_normal_parameters` (0x73d850) moves the two help points to the intersection of the
    /// line and the circle nearest the help point of the circle (`DCM2_circ_line_intersection`), or, with no
    /// intersection, to the turning points (`DCM2_gm_turning_point`). Without it, `DCM2_gm_normal_tp` (the p node side
    /// is 2) with the two geometries in the sequence of the bonds gives them. The nr information of a line and a circle
    /// has no discontinuity.
    ///
    /// # Panics
    ///
    /// For a circle end with no help point (task B.4).
    fn normal_help_points(&self, d: Id<DNode>) -> [Vec2; 2] {
        let [b1, b2] = self.d_nodes[d].bonds;
        let [g1, g2] = [b1, b2].map(|h| self.bonds[h].g_node);
        let circle_first = is_circle(self.geometry(g1).kind);
        let (circle_bond, line, circle) = if circle_first { (b1, g2, g1) } else { (b2, g1, g2) };
        let Some(hc) = self.circle_end_help_point(circle_bond) else {
            panic!("get_help_points (0x73fa20) of a circle end with no help point comes with task B.4");
        };
        let globals = self.bond_globals();
        let view = &globals.view;
        let (gl, gc) = (self.bond_geometry(line), self.bond_geometry(circle));
        let base = gl.value(view);
        let (projected, failed) = gm_projected_point(hc, &gl, view);
        let hl = if failed { base } else { projected };
        let turning = TurningGlobals {
            view,
            linear: globals.linear,
            flip: globals.circle_help_points,
        };
        if !self.normal_rotation(d) {
            // `DCM2_gm_normal_tp(g1, h1, g2, h2, h1, h2, nr)` with the geometries in the sequence of the bonds.
            let (mut h1, mut h2) = (HelpVector::default(), HelpVector::default());
            h1.new_vector(if circle_first { hc } else { hl });
            h2.new_vector(if circle_first { hl } else { hc });
            let (mut o1, mut o2) = (h1, h2);
            let (b1, b2) = if circle_first { (&gc, &gl) } else { (&gl, &gc) };
            let points = TurningPoints {
                h1: &h1,
                h2: &h2,
                out1: &mut o1,
                out2: &mut o2,
            };
            let _ = gm_normal_tp(b1, b2, points, turning);
            return [o1.vector(view.state, true), o2.vector(view.state, true)];
        }
        let (c, r) = (gc.value(view), gc.radius(view));
        let (q, dir) = (gl.line_base_point(view), gl.line_direction(view, true, true));
        let (hl, hc) = match circ_line_intersection(c, r, q, dir, hc, globals.linear) {
            Some(x) => (x, x),
            None => {
                let (mut h1, mut h2) = (HelpVector::default(), HelpVector::default());
                h1.new_vector(hl);
                h2.new_vector(hc);
                let (mut o1, mut o2) = (h1, h2);
                let points = TurningPoints {
                    h1: &h1,
                    h2: &h2,
                    out1: &mut o1,
                    out2: &mut o2,
                };
                let _ = gm_turning_point(&gl, &gc, points, turning);
                (o1.vector(view.state, true), o2.vector(view.state, true))
            }
        };
        if circle_first { [hc, hl] } else { [hl, hc] }
    }

    /// `DCM2_normal_d_node::prepare_for_resolve(true, null, null)` (slot 89, 0x743750) of the normal d node `d` of a
    /// line and a circle. O(b) in the bonds of the two ends.
    ///
    /// 1. A new support array of 8 null entries (+312). The help points of [`Self::normal_help_points`].
    /// 2. `construct_half` of the first end (with `a4` true), then of the second end ([`Self::construct_normal_half`]).
    /// 3. A PERPENDICULAR support d node of the two lines T1 and T2: slot 39, slot 51 (`initialise(0, 1, 0)`). With a
    ///    normal alignment that is not `DCM_NORM_ALIGN_FREE`, the pp alignment (+72) of the PERPENDICULAR is 5 for 1, 1
    ///    for 2, and 4 for 0, then `set_logicals_from_cached_pp_alignment`. It is the support 7.
    /// 4. The foot points F1 (P1, or T1 for a line end) and F2. If they have no identity class in common and F1 is not
    ///    coincident to F2 (`DCM2_g_node::coincident_to`), a COINCIDENT support d node of F1 and F2: slots 39 and 51. It
    ///    is the support 6.
    /// 5. `prune_with_t_nodes(1, REDUNDANT)` of the normal d node. With constraint loops of the kind 2
    ///    (`collect_constraint_loops(2)`), a `DCM2_constraint_loop` of the d stack.
    ///
    /// The new g nodes go to the head of `unknown_list` (+56), and the new d nodes to the head of
    /// `system_dimension_list` (+144).
    ///
    /// # Panics
    ///
    /// For two ends that are not a line and a circle (tasks B.3 and B.4), for two points P1 and P2
    /// (`replace_coincident`, 0x742530), for an identity COINCIDENT (`prune_identity_class`), and for the constraint
    /// loop of the kind 2 (task B.4). Also for the panics of the called functions.
    pub(crate) fn prepare_normal_for_resolve(&mut self, d: Id<DNode>) {
        let p = self.partition_of_d(d);
        let (unknown, list) = (self.partitions[p].unknown, self.partitions[p].system_dimensions);
        let [g1, g2] = self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node);
        let (k1, k2) = (self.geometry(g1).kind, self.geometry(g2).kind);
        assert!(
            (k1 == GeometryKind::LINE && is_circle(k2)) || (k2 == GeometryKind::LINE && is_circle(k1)),
            "DCM2_normal_d_node::prepare_for_resolve (0x743750) of the geometry types {} and {} comes with tasks B.3 \
             and B.4",
            k1.0,
            k2.0
        );
        self.normal_class_mut(d).supports = Some([None; 8]);
        let [h1, h2] = self.normal_help_points(d);
        let alignment = self.d_nodes[d].data.alignments[3];
        let mut stack = Vec::new();
        let first = self.construct_normal_half(d, g1, g2, h1, true, (unknown, list), &mut stack);
        let second = self.construct_normal_half(d, g2, g1, h2, false, (unknown, list), &mut stack);
        let perpendicular =
            self.new_normal_support(d, [first.line, second.line], ConstraintKind::PERPENDICULAR, list, None);
        self.just_constructed(perpendicular);
        self.initialise_new_d_node(perpendicular);
        if alignment != NORM_ALIGN_FREE {
            let pp = match alignment {
                1 => Some(5),
                2 => Some(1),
                0 => Some(4),
                _ => None,
            };
            if let Some(pp) = pp {
                self.d_nodes[perpendicular].data.alignments[0] = pp;
            }
            self.set_logicals_from_cached_pp_alignment(perpendicular);
        }
        self.set_normal_support(d, 7, perpendicular);
        stack.push(perpendicular);
        let f1 = first.point.unwrap_or(first.line);
        let f2 = second.point.unwrap_or(second.line);
        let class = self.g_nodes[f1].identity_class;
        let same_class = class > 0 && class == self.g_nodes[f2].identity_class;
        if !same_class && !self.coincident_to(f1, f2) {
            let coincident = self.new_normal_support(d, [f1, f2], ConstraintKind::COINCIDENT, list, None);
            self.just_constructed(coincident);
            self.initialise_new_d_node(coincident);
            stack.push(coincident);
            assert!(
                self.d_nodes[coincident].flags & 1 == 0,
                "prune_identity_class of the COINCIDENT of two foot points in DCM2_normal_d_node::prepare_for_resolve \
                 (0x743750) comes with task B.4"
            );
            self.set_normal_support(d, 6, coincident);
        }
        assert!(
            first.point.is_none() || second.point.is_none(),
            "DCM2_normal_d_node::replace_coincident (0x742530) comes with task B.4"
        );
        self.prune_with_t_nodes(d, NodeStatus::Redundant);
        assert!(
            !self.collect_constraint_loops(p, 2),
            "the constraint loop of normal_d_node::prepare_for_resolve (0x743750) comes with task B.4"
        );
    }

    /// Write the support `i` of the normal d node `d`. O(1).
    fn set_normal_support(&mut self, d: Id<DNode>, i: usize, s: Id<DNode>) {
        if let Some(supports) = self.normal_class_mut(d).supports.as_mut() {
            supports[i] = Some(s);
        }
    }

    /// The `DCM2_normal_support_d_node(dimension, g1, g2, list, kind, normal, null)` constructor (0x40dcd0): the v
    /// node constructor at the head of `list`, the two bonds, and `make_dimension_data`. +312 is the normal d node.
    /// O(1).
    ///
    /// With a help point h (a `DCM2_help_point_dimension` with the help point 1 on the circle g1), the data has the
    /// help vector of the circle end, whose source is h (`new_dd_from_hps` and `DCM2_encode_help_points`, which reads
    /// slot 20 of the dimension). Else the data has no help point: the two geometries of the supports are not curves,
    /// or the TANGENT and the COINCIDENT of a circle have the dimension.
    fn new_normal_support(
        &mut self,
        normal: Id<DNode>,
        ends: [Id<GNode>; 2],
        kind: ConstraintKind,
        list: Id<NodeList<DNode>>,
        help: Option<Vec2>,
    ) -> Id<DNode> {
        let [g1, g2] = ends;
        let s = self.construct_plain_d_node(g1, g2, kind, list);
        self.d_nodes[s].normal = Some(NormalPart::Support { normal });
        if let Some(h) = help {
            let kind = self.geometry(g1).kind;
            let mut source = VectorEnd::new(kind).expect("a circle has a help vector");
            source.new_vector(h);
            let data = &mut self.d_nodes[s].data;
            data.help_points[0] = true;
            data.vectors[0] = VectorEnd::new(kind);
            data.vector_source[0] = Some(source);
        }
        s
    }

    /// `DCM2_normal_d_node::construct_half(a1, a2, h, a4, a5, &P, &T, &fixed, U, D, stack)` (0x7426a0) for the end
    /// `a1` with the other end `a2` and the help point `h` of `a1`. O(b) in the bonds of `a1`.
    ///
    /// A line end (the type of its offset base is 1) is its own T, with no P. A circle end, with c its centre and
    /// t = `!D3U_normalise(h − c)` = (u.y, −u.x) the tangent (−t if the normal alignment is not
    /// `DCM_NORM_ALIGN_FREE`):
    ///
    /// 1. `find_existing_point` (0x741a20) and `find_existing_fixed_point` (0x73ea70) give null (refer to the panics),
    ///    and `refine_construction_data` (0x740c10) gives 0 for a circle.
    /// 2. The new point P at h (`DCM2_point`, the g node constructor with a6 = 1 at the head of `U`, `initialise`, the
    ///    depth +272 of `a1`, the object `DCM2_ig_normal_point` {normal, a4} at +336, and the identity class +2508 + 1).
    /// 3. The COINCIDENT support of `a1` and P with the help point h on `a1`: slots 39 and 51. It is the support 0 (`a4`)
    ///    or 1.
    /// 4. The new line T through h along t, with the object `DCM2_ig_normal_line` and the next identity class. With a
    ///    line `a2`: with `normal_rotation` and a resolving bias of `a2` of the kind 1 or 2 with the weight w, T gets
    ///    the bias {2, w − L} and the biased count (+160) increases by 1. Then in the solving mode 0 and with a bias of
    ///    `a1` of the kind 0 or 1 with the weight w, the count increases by 1 if T has no bias, and T gets {0, L + w}.
    /// 5. The TANGENT support of `a1` and T with the help point h: slots 39 and 51. With a normal alignment that is not
    ///    `DCM_NORM_ALIGN_FREE`, the tangent alignment (+80) becomes 0 and the flag word (+120) gets 0x40, 0x80, and
    ///    0x10, and the tangent alignment count (+176) increases by 1. It is the support 2 or 3, and it goes onto the d
    ///    stack.
    /// 6. A help vector (`am_i_a_vector`) skips the p node path: the COINCIDENT support of P and T, slots 39 and 51,
    ///    the support 4 or 5, and the d stack.
    ///
    /// # Panics
    ///
    /// For an end that is not a line or a circle (tasks B.3 and B.4), for an existing point of `find_existing_point`
    /// (task B.4), and for a p node of the end (task B.3).
    #[allow(clippy::too_many_arguments)]
    fn construct_normal_half(
        &mut self,
        d: Id<DNode>,
        a1: Id<GNode>,
        a2: Id<GNode>,
        h: Vec2,
        first: bool,
        lists: (Id<NodeList<GNode>>, Id<NodeList<DNode>>),
        stack: &mut Vec<Id<DNode>>,
    ) -> Half {
        let (unknown, list) = lists;
        let alignment = self.d_nodes[d].data.alignments[3];
        let base = self.offset_base(a1);
        if self.geometry(base).kind == GeometryKind::LINE {
            return Half { point: None, line: a1 };
        }
        assert!(
            is_circle(self.geometry(a1).kind),
            "construct_half (0x7426a0) of the type {} comes with tasks B.3 and B.4",
            self.geometry(a1).kind.0
        );
        assert!(
            self.d_nodes[d].flags & 0x10 == 0,
            "the p node of a circle end in construct_half (0x7426a0) comes with task B.3"
        );
        let view = self.bond_globals().view;
        let centre = self.bond_geometry(a1).value(&view);
        let u = (h - centre).normalised();
        let mut tangent = Vec2::new(u.y, -u.x);
        if alignment != NORM_ALIGN_FREE {
            tangent = Vec2::new(-tangent.x, -tangent.y);
        }
        self.assert_no_existing_normal_point(a1, a2);
        let p = self.partition_of(a1);
        let depth = self.g_nodes[a1].depth;
        let point = self.new_normal_point(h, depth, unknown);
        self.g_nodes[point].normal_ig = Some(NormalIg {
            d_node: d,
            first,
            line: false,
        });
        self.partitions[p].plan.identity_count += 1;
        self.g_nodes[point].identity_class = self.partitions[p].plan.identity_count;
        let on_circle = self.new_normal_support(d, [a1, point], ConstraintKind::COINCIDENT, list, Some(h));
        self.just_constructed(on_circle);
        self.initialise_new_d_node(on_circle);
        self.set_normal_support(d, usize::from(!first), on_circle);
        let line = self.new_internal_line(tangent, h, depth, unknown);
        self.g_nodes[line].normal_ig = Some(NormalIg {
            d_node: d,
            first,
            line: true,
        });
        self.partitions[p].plan.identity_count += 1;
        self.g_nodes[line].identity_class = self.partitions[p].plan.identity_count;
        if self.geometry(a2).kind == GeometryKind::LINE {
            self.normal_line_biases(d, a1, a2, line);
        }
        let tangency = self.new_normal_support(d, [a1, line], ConstraintKind::TANGENT, list, Some(h));
        self.just_constructed(tangency);
        self.initialise_new_d_node(tangency);
        if alignment != NORM_ALIGN_FREE {
            use crate::model::dimension::flags;
            let data = &mut self.d_nodes[tangency].data;
            data.alignments[2] = 0;
            data.flags |= flags::ALIGNMENT_SPECIFIED | flags::ALIGNMENT_LOCKED | flags::MEASURED_SIDE;
            self.partitions[p].global_data.alignments.tangent += 1;
        }
        self.set_normal_support(d, 2 + usize::from(!first), tangency);
        stack.push(tangency);
        let through = self.new_normal_support(d, [point, line], ConstraintKind::COINCIDENT, list, None);
        self.just_constructed(through);
        self.initialise_new_d_node(through);
        self.set_normal_support(d, 4 + usize::from(!first), through);
        stack.push(through);
        Half {
            point: Some(point),
            line,
        }
    }

    /// The resolving biases of the line T of `construct_half` (0x7426a0, decompiled lines 255 to 275) for a circle
    /// `a1` and a line `a2`. O(1).
    fn normal_line_biases(&mut self, d: Id<DNode>, a1: Id<GNode>, a2: Id<GNode>, line: Id<GNode>) {
        let p = self.partition_of(line);
        let linear = self.globals.resolutions.linear;
        let weight = |s: &Self, g: Id<GNode>| s.g_nodes[g].active_bias.map_or(0.0, |(_, w)| w);
        let kind = self.resolving_bias_kind(a2);
        if self.normal_rotation(d) && matches!(kind, 1 | 2) {
            let w = weight(self, a2) - linear;
            self.change_resolving_bias(line, 2, w);
            self.partitions[p].global_data.biased += 1;
        }
        let kind = self.resolving_bias_kind(a1);
        if self.partitions[p].mode == 0 && (0..=1).contains(&kind) {
            if self.resolving_bias_kind(line) == 1 {
                self.partitions[p].global_data.biased += 1;
            }
            let w = linear + weight(self, a1);
            self.change_resolving_bias(line, 0, w);
        }
    }

    /// `DCM2_g_node::change_resolving_bias(kind, w)` (0x5f6020) with `DCM2_resolving_bias::set` (0x8fc430): the working
    /// record gets {kind, w}. With no record, the kind 1 makes no record. O(1).
    fn change_resolving_bias(&mut self, g: Id<GNode>, kind: i32, w: f64) {
        let node = &mut self.g_nodes[g];
        if node.active_bias.is_some() || kind != 1 {
            node.active_bias = Some((kind, w));
        }
    }

    /// The guard of `DCM2_normal_d_node::find_existing_point(a1, a2, h, ...)` (0x741a20). O(b) in the bonds of `a1`.
    ///
    /// The function walks the active COINCIDENT bonds of `a1` (`store_all_active(6)`) from the top of the stack. A
    /// COINCIDENT d node to a point that is coincident to `a2` (`DCM2_g_node::coincident_to`) gets the tests of the
    /// help points, and can give that point.
    ///
    /// # Panics
    ///
    /// For such a point: the tests of the help points come with task B.4.
    fn assert_no_existing_normal_point(&self, a1: Id<GNode>, a2: Id<GNode>) {
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(a1, ConstraintKind::COINCIDENT, None, &mut bonds);
        let candidate = bonds.into_iter().rev().any(|h| {
            let other = self.other_node(h);
            self.geometry(other).kind == GeometryKind::POINT && self.coincident_to(other, a2)
        });
        assert!(
            !candidate,
            "an existing point of DCM2_normal_d_node::find_existing_point (0x741a20) comes with task B.4"
        );
    }

    /// The point P of `construct_half` (0x7426a0): `DCM2_point(h)`, the g node constructor (0x5e4ee0, a6 = 1) at the
    /// head of `U`, `DCM2_g_node::initialise`, and the depth (+272). `store_in_cache` has no positions cache in the
    /// port. O(1).
    fn new_normal_point(&mut self, position: Vec2, depth: i32, unknown: Id<NodeList<GNode>>) -> Id<GNode> {
        let mut geometry = Geometry::new(GeometryKind::POINT, AppPtr::NULL, true);
        geometry.internal = true;
        geometry.cached = Some(GeometryValue::Point { position });
        let bonds = self.bond_lists.insert(NodeList::new());
        let point = self.insert_g_node(geometry, bonds);
        move_to_list(&mut self.g_nodes, &mut self.g_lists, point, Some(unknown), None);
        self.set_creation_number(point);
        let p = self.owner[&unknown];
        self.initialise_g_node(p, point);
        self.g_nodes[point].depth = depth;
        point
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::list::nodes_of;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::enums::DType;

    #[test]
    fn the_normal_of_a_line_and_a_circle_becomes_seven_internal_nodes() {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Line([-3.0, 0.2], [1.0, 0.0])),
            (2, Shape::Circle([0.0, 0.0], 1.0)),
        ]);
        app.dimensions.insert(9, (DType::Normal, 0.0));
        app.dimension_points.borrow_mut().insert((9, 2), [0.9, 0.3]);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let _ = s.globals.options.set_key(NORMAL_OPTION, 1, || false);
        let line = s.add_g(AppPtr::from_addr(1)).expect("a line");
        let circle = s.add_g(AppPtr::from_addr(2)).expect("a circle");
        let d = s.add_d(AppPtr::from_addr(9), line, circle).expect("a NORMAL");
        let p = s.main;
        s.prepare_normal_for_resolve(d);
        let supports = s.normal_class(d).and_then(|c| c.supports).expect("a support array");
        let kinds = supports.map(|x| x.map(|x| s.d_nodes[x].kind.0));
        // A line end has no supports 0, 2, and 4.
        assert_eq!(kinds, [None, Some(6), None, Some(7), None, Some(6), Some(6), Some(5)]);
        assert!(supports.iter().flatten().all(|&x| s.normal_of_support(x) == Some(d)));
        // The NORMAL is REDUNDANT with two passive bonds.
        assert_eq!(s.d_nodes[d].s_status[0], NodeStatus::Redundant as i32);
        assert!(s.d_nodes[d].bonds.iter().all(|&h| s.bonds[h].passive));
        // The point P is at the intersection of the line and the circle on the side of the help point.
        let unknown = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[p].unknown);
        let [t, point] = [unknown[0], unknown[1]];
        let x = d3u::maths::sqrt(1.0 - 0.2 * 0.2);
        assert_eq!(
            s.geometry(point).cached,
            Some(GeometryValue::Point {
                position: Vec2::new(x, 0.2)
            })
        );
        assert_eq!(
            s.g_nodes[t].normal_ig.map(|ig| (ig.line, ig.first)),
            Some((true, false))
        );
        assert_eq!(
            s.d_nodes[supports[1].expect("the COINCIDENT")].data.help_points,
            [true, false]
        );
    }

    #[test]
    fn the_intersection_of_a_circle_and_a_line_is_on_the_side_of_the_help_point() {
        let c = Vec2::new(0.0, 0.0);
        let (q, d) = (Vec2::new(-5.0, 0.0), Vec2::new(1.0, 0.0));
        let near = circ_line_intersection(c, 1.0, q, d, Vec2::new(0.9, 0.1), 1.0e-8);
        assert_eq!(near, Some(Vec2::new(1.0, 0.0)));
        let far = circ_line_intersection(c, 1.0, q, d, Vec2::new(-0.9, 0.1), 1.0e-8);
        assert_eq!(far, Some(Vec2::new(-1.0, 0.0)));
        assert_eq!(circ_line_intersection(c, 1.0, Vec2::new(0.0, 2.0), d, c, 1.0e-8), None);
        // A tangent line gives the foot of the centre.
        let tangent = circ_line_intersection(c, 1.0, Vec2::new(0.0, 1.0), d, c, 1.0e-8);
        assert_eq!(tangent, Some(Vec2::new(0.0, 1.0)));
    }
}
