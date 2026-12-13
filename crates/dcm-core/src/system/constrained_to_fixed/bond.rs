//! The analysis of one bond in step 2 of `DCM2_prune_constrained_to_fixed`: `analyse_bond` (0x4efb40) and the
//! analyses of its d node types (`analyse_coincident`, 0x4e6da0, `analyse_tangent`, 0x4eaef0, and
//! `analyse_equal_distance`, 0x4dcd20), with the helpers that they share (`transform_stack`, 0x4d2640,
//! `satisfied_with_parameter_constraints`, 0x4d1cf0, `prune`, 0x4d8be0, and `analyse_symmetry_ladders`, 0x4d57e0).
//!
//! In each analysis, g is the own node of the bond and o the other node. A geometry with all its components fixed
//! ([`System::ctf_all_components_fixed`]) is "fixed" here. The results are the codes of [`BondResult`].

use super::equivalences::{Make, RIGID_DIMENSIONS};
use super::node::BondResult;
use super::{bond_type, not_ported};
use crate::construct::bond::BondData;
use crate::construct::circle_centre::t_c_cp_1d;
use crate::construct::points_lines::two_bonds::{t_1d_1a, t_l_l_d};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::model::status::{NodeStatus, TStatus};
use crate::model::transform::Transform2d;
use crate::numeric::identity::ParallelMode;
use crate::system::System;
use crate::system::nodes::{Bond, DNode, GNode};
use dcm_frustum::app::Application;

/// Bit 0 of the flag word +296 of a d node: an identity
const D_IDENTITY: u32 = 1;

/// The parametric curves and their offset curves (the types 4 thru 6 and 18 thru 21): a bond to such a node can have
/// a parameter node (`DCM2_g_node::parameter_node`), which the port does not have.
const fn parametric(kind: GeometryKind) -> bool {
    matches!(kind.0, 4..=6 | 18..=21)
}

impl<F: Application> System<F> {
    /// `DCM2_constrained_to_fixed::analyse_bond(h, identicals)` (0x4efb40): the analysis of the bond for its d node
    /// type. The switch compares the type as an unsigned value with 71: the other types give 0. O(b) in the bonds of
    /// the equivalence walks.
    ///
    /// - DISTANCE: [`Self::ctf_analyse_rigid_distance`] for a rigid d node (with the manager globals byte +235), else
    ///   [`Self::ctf_analyse_equal_distance`].
    /// - CONCENTRIC, PARALLEL, PERPENDICULAR, EQUAL_RADIUS, and the equal ellipse radii: 0 if g has a component of
    ///   the mask (3, 5, 5, 9, 0x11, 0x21) or o has none. Else the transform that moves g onto o
    ///   (`DCM2_t_make_concentric`, `DCM2_t_make_parallel` with the root of chirality 1,
    ///   `DCM2_t_make_perpendicular` with the root and "h is the first bond", `DCM2_t_make_radii_equal`) moves the
    ///   identicals (`transform_stack`), the equivalences of g move with g (`solve_equivalences_matching` with the
    ///   bond type and the component 2, 4, 4, 8, 16, 32), and the result is 1.
    /// - COINCIDENT: 0 for an identity (bit 0 of +296), else [`Self::ctf_analyse_coincident`].
    /// - TANGENT: [`Self::ctf_analyse_tangent`].
    /// - SYMMETRY and AXIS_SYMMETRY (the star d nodes of a symmetry star): [`Self::ctf_analyse_symmetry`] and
    ///   [`Self::ctf_analyse_axis_symmetry`].
    /// - The type 42 (a star d node of a pattern star): [`Self::ctf_analyse_pattern`].
    /// - The type 71 (a t star d node): [`Self::ctf_analyse_t_value`].
    ///
    /// # Panics
    ///
    /// At the entry of the analyses that the port does not have: `DCM2_t_make_major_radii_equal` and
    /// `DCM2_t_make_minor_radii_equal` (task K.3), and for the panics of the analyses.
    pub(super) fn ctf_analyse_bond(&mut self, h: Id<Bond>, identicals: &[Id<GNode>]) -> BondResult {
        let d = self.bonds[h].d_node;
        let (g, o) = (self.bonds[h].g_node, self.other_node(h));
        let (gn, on) = (self.g_nodes[g].number, self.g_nodes[o].number);
        let nothing = |mask: i32| gn & mask != 0 || on & mask == 0;
        let node = &self.d_nodes[d];
        let root = node.circle_roots[1];
        let first = node.bonds[0] == h;
        match u32::try_from(node.kind.0).unwrap_or(u32::MAX) {
            0 if RIGID_DIMENSIONS && node.rigid => self.ctf_analyse_rigid_distance(g, h, o, identicals),
            0 => self.ctf_analyse_equal_distance(g, h, o, identicals),
            1 => self.ctf_analyse_angle(g, h, o, identicals),
            2 if nothing(3) => BondResult::Nothing,
            2 => {
                let t = self.ctf_t_make_concentric(g, o);
                self.ctf_solve_bond(g, identicals, &t, bond_type::CONCENTRIC, Make::Concentric, 0, None)
            }
            4 | 5 if nothing(5) => BondResult::Nothing,
            4 => {
                let mut t = Transform2d::IDENTITY;
                self.t_make_parallel(g, o, ParallelMode::Root(root), &mut t);
                self.ctf_solve_bond(g, identicals, &t, bond_type::ANGLED, Make::Angled, 0, None)
            }
            5 => {
                let mut t = Transform2d::IDENTITY;
                self.ctf_t_make_perpendicular(g, o, root, first, &mut t);
                self.ctf_solve_bond(g, identicals, &t, bond_type::ANGLED, Make::Angled, 0, None)
            }
            6 if node.flags & D_IDENTITY != 0 => BondResult::Nothing,
            6 => self.ctf_analyse_coincident(g, h, o, identicals),
            7 => self.ctf_analyse_tangent(g, h, o, identicals),
            12 if nothing(9) => BondResult::Nothing,
            12 => {
                // `DCM2_t_make_radii_equal(g, o, T)` (0xb1f220): the offset 1 of T gets `r(o) − r(g)` (slot 54).
                let view = self.bond_globals().view;
                let (r2, r1) = (self.bond_geometry(o).radius(&view), self.bond_geometry(g).radius(&view));
                let mut t = Transform2d::IDENTITY;
                t.offset_1 += r2 - r1;
                self.ctf_solve_bond(g, identicals, &t, bond_type::RADII, Make::RadiiEqual, 0, None)
            }
            40 => self.ctf_analyse_symmetry(g, d, identicals),
            41 => self.ctf_analyse_axis_symmetry(g, d, identicals),
            42 => self.ctf_analyse_pattern(h, identicals),
            44 if nothing(0x11) => BondResult::Nothing,
            45 if nothing(0x21) => BondResult::Nothing,
            44 | 45 => not_ported(
                "DCM2_t_make_major_radii_equal and DCM2_t_make_minor_radii_equal in analyse_bond",
                0x4e_ff54,
            ),
            46 => self.ctf_analyse_parameter_value(g, h, o),
            71 => self.ctf_analyse_t_value(g, h),
            _ => BondResult::Nothing,
        }
    }

    /// `DCM2_constrained_to_fixed::analyse_t_value(g, h, o, stack)` (0x4efa40) of the bond `h` of `g` to a t star d
    /// node (the type 71). O(p²) in the degree of a spline for the satisfied test.
    ///
    /// 1. If one of the other two nodes of the star d node of `h` (`DCM2_star_d_node::other_two_nodes`) does not have
    ///    all its components fixed (`all_components_fixed`, 0x4d0a40), the result is 0.
    /// 2. A `g` without all its components fixed: a t node (slot 279) with `DCM2_t_node::solve_from_defining_bond`
    ///    (0xb00330) gets `fix_and_solve_parameter_value` and `mark_bond_components(star, 1)`, and the result is 1.
    ///    Each other `g` gives 0.
    /// 3. Else `DCM2_t_star::satisfied(0x40000)` (0xb2d7f0, [`Self::t_star_satisfied`]) of the star: 2 if satisfied,
    ///    else 5.
    ///
    /// Measured with `gdb` in the feat session of the seed 1: 301 calls, 328 calls of `DCM2_t_star::satisfied`, and no
    /// call of `solve_from_defining_bond`.
    ///
    /// # Panics
    ///
    /// For step 2 with a t node: `solve_from_defining_bond` (`compute_from_defining_bond`, 0xb00240, always gives
    /// `true`), `fix_and_solve_parameter_value`, and `mark_bond_components` have no port (task K.3).
    fn ctf_analyse_t_value(&mut self, g: Id<GNode>, h: Id<Bond>) -> BondResult {
        let d = self.bonds[h].d_node;
        let (a, b) = self.star_other_two_nodes(d);
        if !self.ctf_all_components_fixed(a) || !self.ctf_all_components_fixed(b) {
            return BondResult::Nothing;
        }
        if !self.ctf_all_components_fixed(g) {
            if self.g_nodes[g].t_node.is_some() {
                not_ported(
                    "solve_from_defining_bond, fix_and_solve_parameter_value, and mark_bond_components of a t node in \
                     analyse_t_value",
                    0x4e_fa40,
                );
            }
            return BondResult::Nothing;
        }
        if self.t_star_satisfied(d) {
            BondResult::Prune
        } else {
            BondResult::Inconsistent
        }
    }

    /// `DCM2_constrained_to_fixed::analyse_angle(g, h, o, identicals)` (0x4dd060) of the ANGLE d node D of the bond
    /// `h` of `g` to `o`. O(n + b).
    ///
    /// 1. If `g` has the direction or all its components (the mask 5), or `o` has neither, the result is 0.
    /// 2. The bond data `DCM2_bond_data(g, o, e, root, v)` (0x2bb550) has the dimension end e of `h`, the root
    ///    `circle_root(1)` of D, and the value v of the dimension data of D (`DCM2_dimension_data::value`).
    /// 3. `DCM2_t_l_l_a(bond, T, c)` (0xb23330) with the centre c = slot 51 of the geometry of `g`
    ///    (`line_base_point(true)`). A result that is not 0 gives `transform_stack(identicals, T)`,
    ///    `solve_equivalences_matching(g, 3, make_angled, 4)`, and `mark_single_bond_used(D)`, with the result 1.
    ///    Else the result is 5 (inconsistent). The port of `DCM2_t_l_l_a` always gives a result that is not 0.
    fn ctf_analyse_angle(&mut self, g: Id<GNode>, h: Id<Bond>, o: Id<GNode>, identicals: &[Id<GNode>]) -> BondResult {
        if self.g_nodes[g].number & 5 != 0 || self.g_nodes[o].number & 5 == 0 {
            return BondResult::Nothing;
        }
        let d = self.bonds[h].d_node;
        let node = &self.d_nodes[d];
        let globals = self.bond_globals();
        let moving = self.bond_geometry(g);
        let centre = moving.line_base_point(&globals.view);
        let b = BondData::with_root(
            Some(moving),
            Some(self.bond_geometry(o)),
            Some(node.data),
            node.bonds[0] == h,
            node.circle_roots[1],
            node.data.value(),
            globals,
        );
        let mut t = Transform2d::IDENTITY;
        let status = crate::construct::points_lines::t_l_l_a(&b, &mut t, Some(centre));
        if status == crate::model::status::TStatus::Failed {
            return BondResult::Inconsistent;
        }
        self.ctf_solve_bond(g, identicals, &t, bond_type::ANGLED, Make::Angled, 0, Some(d))
    }

    /// The common end of the analyses that solve g with one transform T: `transform_stack(identicals, T)`, then
    /// `solve_equivalences_matching(g, kind, make, component)`, then `mark_single_bond_used` of `used` (if any). The
    /// result is 1. `component` 0 takes the component of the bond type. O(n + b).
    #[allow(clippy::too_many_arguments)]
    fn ctf_solve_bond(
        &mut self,
        g: Id<GNode>,
        identicals: &[Id<GNode>],
        t: &Transform2d,
        kind: u32,
        make: Make,
        component: i32,
        used: Option<Id<DNode>>,
    ) -> BondResult {
        let component = if component != 0 {
            component
        } else {
            match kind {
                bond_type::CONCENTRIC => 2,
                bond_type::ANGLED => 4,
                bond_type::RADII => 8,
                _ => 0,
            }
        };
        self.ctf_transform_stack(identicals, t);
        self.ctf_matching_one(g, kind, make, component, None);
        if let Some(d) = used {
            self.ctf_mark_used(d);
        }
        BondResult::Solved
    }

    /// `DCM2_constrained_to_fixed::transform_stack(stack, T)` (0x4d2640): `DCM2_gm_transform(T, geometry)` for each
    /// node of the stack, from the top, after `transforming` ([`Self::ctf_transforming`]). O(n · f).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::ctf_transforming`].
    pub(super) fn ctf_transform_stack(&mut self, stack: &[Id<GNode>], t: &Transform2d) {
        for &g in stack.iter().rev() {
            self.ctf_transforming(g);
            self.gm_transform(g, t);
        }
    }

    /// `DCM2_constrained_to_fixed::analyse_coincident(g, h, o, identicals)` (0x4e6da0). O(n + b).
    ///
    /// 1. If o is not fixed: 0. If g is fixed: 2 if `satisfied_with_parameter_constraints(d)`, else 5.
    /// 2. A point g: 6. A line g with the direction or the full position (the components 5): `DCM2_t_1d_1a` with the
    ///    bond data (g, o) and (g, g) moves the line through the point, the equivalences follow with the bond type
    ///    of the identity and the component 64, and the result is 1. A circle g with the centre (the components 3):
    ///    `DCM2_t_c_cp_1d(g, bond data (g, o, end of h, root of chirality 1, 0))` gives the radius, the equivalences
    ///    follow with the equal radii and the component 8, and the result is 1. A line or a circle with none of
    ///    the components gives 6, and so do the parametric curves (the types 4 thru 6). An ellipse goes to
    ///    [`Self::ctf_coincident_ellipse`]. The other types give 0.
    /// 3. A failure of `DCM2_t_1d_1a` (0x4e71a2) or of `DCM2_t_c_cp_1d` (0x4e76c3) gives 5 with no change.
    ///
    /// # Panics
    ///
    /// For a point with "use best code" or a t node at the other bond (h +64 +80), and for a point on a parametric
    /// curve (`DCM2_h_node::has_fixed_parameter`): task K.3. Also for the equal ellipse radii of the walk of an
    /// ellipse (`make_major_radii_equal`).
    pub(super) fn ctf_analyse_coincident(
        &mut self,
        g: Id<GNode>,
        h: Id<Bond>,
        o: Id<GNode>,
        identicals: &[Id<GNode>],
    ) -> BondResult {
        let d = self.bonds[h].d_node;
        if !self.ctf_all_components_fixed(o) {
            return BondResult::Nothing;
        }
        if self.ctf_all_components_fixed(g) {
            return self.ctf_satisfied_result(d);
        }
        let number = self.g_nodes[g].number;
        match self.geometry(g).kind.0 {
            0 => {
                // With "use best code" (the byte +19), or a t node of the other bond (+80): a curve o (the type bits
                // 0xF0078) with a fixed and constant parameter moves the point, else the result is 6.
                let pair_t = self.bonds[h].pair.and_then(|pair| self.bonds[pair].t_node);
                if self.globals.use_best_code || pair_t.is_some() {
                    if self.geometry(o).type_bit & 0xF_0078 != 0 && self.ctf_pair_has_fixed_parameter(h) {
                        not_ported(
                            "a point on a curve with a constant fixed parameter in analyse_coincident with \
                             use_best_code",
                            0x4e_73f4,
                        );
                    }
                    return BondResult::Simultaneous;
                }
                // `DCM2_h_node::has_fixed_parameter` (0x859d90) of the other bond (h +64): with no t node (+80, which
                // the port does not have), `true` for a p node (+88) with the fixed state 0 (+248).
                if (4..=6).contains(&self.geometry(o).kind.0) && self.ctf_pair_has_fixed_parameter(h) {
                    not_ported(
                        "a point on a fixed curve with a fixed parameter in analyse_coincident",
                        0x4e_7234,
                    );
                }
                BondResult::Simultaneous
            }
            1 if number & 5 == 0 => BondResult::Simultaneous,
            1 => {
                let globals = self.bond_globals();
                let line = || Some(self.bond_geometry(g));
                let mut b = BondData::new(line(), Some(self.bond_geometry(o)), None, true, 0.0, None, globals);
                let a = BondData::new(line(), line(), None, true, 0.0, None, globals);
                let mut t = Transform2d::IDENTITY;
                if t_1d_1a(&mut b, &a, &mut t, None) == TStatus::Failed {
                    return BondResult::Inconsistent;
                }
                self.ctf_solve_bond(g, identicals, &t, bond_type::IDENTICAL, Make::Identical, 64, Some(d))
            }
            2 if number & 3 == 0 => BondResult::Simultaneous,
            2 => {
                let Some(t) = self.ctf_circle_radius_transform(g, h, o, 0.0) else {
                    return BondResult::Inconsistent;
                };
                self.ctf_solve_bond(g, identicals, &t, bond_type::RADII, Make::RadiiEqual, 8, Some(d))
            }
            3 => self.ctf_coincident_ellipse(g, h, o, identicals),
            4..=6 => BondResult::Simultaneous,
            _ => BondResult::Nothing,
        }
    }

    /// `DCM2_h_node::has_fixed_parameter()` (0x859d90) of the other bond of `h` (h +64): refer to
    /// [`Self::has_fixed_parameter`]. O(1).
    fn ctf_pair_has_fixed_parameter(&self, h: Id<Bond>) -> bool {
        self.bonds[h].pair.is_some_and(|pair| self.has_fixed_parameter(pair))
    }

    /// The ellipse case of `analyse_coincident` (LABEL_18, the decompiled lines 191 thru 319): the ellipse `g` that is
    /// not fixed and the fixed geometry o. O(b²) in the COINCIDENT bonds of o and of its lines, plus the walk.
    ///
    /// 1. With no centre of `g` (the components 3): 6.
    /// 2. r is the distance of the centre of `g` (slot 55) and o (slot 50), and a and b the major and minor radii (slots
    ///    57 and 58 with `true`). Then [`Self::ctf_p_defines_ellipse_radius`].
    /// 3. 10 (o is on the major axis): with the major radius (the components 0x11), 2 if L > |r − a| and 5 if not.
    ///    Else T with offset 1 `r − a`, `transform_stack(identicals, T)`, the equivalences with the equal major radii
    ///    and the component 16, `mark_single_bond_used(d)`, and 1.
    /// 4. 11 (o is on the minor axis): the same with the minor radius (0x21), b, offset 2, the equal minor radii, and the
    ///    component 32.
    /// 5. 0: 2 if `diametric_opposite_coi(g, h)`, else the d node gets bit 3 of +48 (the object has no occ stacks) and
    ///    the result is 6.
    fn ctf_coincident_ellipse(
        &mut self,
        g: Id<GNode>,
        h: Id<Bond>,
        o: Id<GNode>,
        identicals: &[Id<GNode>],
    ) -> BondResult {
        let d = self.bonds[h].d_node;
        let number = self.g_nodes[g].number;
        if number & 3 == 0 {
            return BondResult::Simultaneous;
        }
        let view = self.bond_globals().view;
        let ellipse = self.bond_geometry(g);
        let centre = ellipse.ellipse_centre(&view, true);
        let point = self.bond_geometry(o).value(&view);
        let r = (centre - point).length();
        let major = ellipse.ellipse_major_radius(&view, true);
        let minor = ellipse.ellipse_minor_radius(&view, true);
        let (difference, mask, kind, make, component) = match self.ctf_p_defines_ellipse_radius(g, o) {
            10 => (r - major, 0x11, bond_type::MAJOR_RADII, Make::MajorRadiiEqual, 16),
            11 => (r - minor, 0x21, bond_type::MINOR_RADII, Make::MinorRadiiEqual, 32),
            _ => {
                if self.ctf_diametric_opposite_coi(g, h) {
                    return BondResult::Prune;
                }
                self.d_nodes[d].number |= 8;
                self.ctf_push_v(crate::system::nodes::VNode::D(d));
                return BondResult::Simultaneous;
            }
        };
        if number & mask != 0 {
            // LABEL_87: `comisd` with `cmovbe`, thus 5 for a NaN.
            return if self.globals.resolutions.linear > difference.abs() {
                BondResult::Prune
            } else {
                BondResult::Inconsistent
            };
        }
        let mut t = Transform2d::IDENTITY;
        if kind == bond_type::MAJOR_RADII {
            t.offset_1 = difference;
        } else {
            t.offset_2 = difference;
        }
        self.ctf_solve_bond(g, identicals, &t, kind, make, component, Some(d))
    }

    /// The ellipse case of `analyse_tangent` (LABEL_42, 0x4eb0d0 thru 0x4eb5c0): the ellipse `g` that is not fixed,
    /// TANGENT to the fixed geometry o. O(b²) in the COINCIDENT bonds of the concentric point and of its lines.
    ///
    /// 1. With no centre of `g` (the components 3): 6.
    /// 2. A line o parallel to `g` (`DCM2_g_node::parallel`): r = |(c − b) × d| with c the centre of `g` (slot 55), b
    ///    and d the base point and the direction of o (slots 51 and 52), and m the minor radius of `g` (slot 58). With
    ///    the minor radius (the components 0x21): 2 if L > |r − m| (`comisd` with `jbe`, thus 5 for a NaN), else 5.
    ///    Else T with the offset 1 (the first double, also for the minor radius) r − m, `transform_stack(identicals,
    ///    T)`, the equivalences with the equal minor radii and the component 32, `mark_single_bond_used(d)`, and 1.
    /// 3. A line o perpendicular to `g`: the same with the major radius (slot 57, the components 0x11), the equal
    ///    major radii, and the component 16.
    /// 4. Else o must be a circle (the types 2 and 12), or an ellipse parallel or perpendicular to `g`, else 6. Then
    ///    the concentric point P of o (`concentric_point(false)`) must exist, else 6. With 10 of
    ///    [`Self::ctf_p_defines_ellipse_radius`] (`g`, P) and the major radius of `g`, or 11 and the minor radius, the
    ///    result is 2 if `satisfied_with_parameter_constraints(d)`, else 5. Each other case gives 6.
    fn ctf_tangent_ellipse(&mut self, g: Id<GNode>, h: Id<Bond>, o: Id<GNode>, identicals: &[Id<GNode>]) -> BondResult {
        let d = self.bonds[h].d_node;
        let number = self.g_nodes[g].number;
        if number & 3 == 0 {
            return BondResult::Simultaneous;
        }
        let kind = self.geometry(o).kind;
        if kind == GeometryKind::LINE {
            let parallel = self.g_parallel(g, o);
            if parallel || self.perpendicular(g, o) {
                let view = self.bond_globals().view;
                let ellipse = self.bond_geometry(g);
                let centre = ellipse.ellipse_centre(&view, true);
                let line = self.bond_geometry(o);
                let base = line.line_base_point(&view);
                let direction = line.line_direction(&view, true, true);
                let r = (centre - base).cross(direction).abs();
                let (radius, mask, kind, make, component) = if parallel {
                    let m = ellipse.ellipse_minor_radius(&view, true);
                    (m, 0x21, bond_type::MINOR_RADII, Make::MinorRadiiEqual, 32)
                } else {
                    let m = ellipse.ellipse_major_radius(&view, true);
                    (m, 0x11, bond_type::MAJOR_RADII, Make::MajorRadiiEqual, 16)
                };
                let difference = r - radius;
                if number & mask != 0 {
                    // LABEL_83: `comisd` with `jbe` to the result 5.
                    return if self.globals.resolutions.linear <= difference.abs() {
                        BondResult::Inconsistent
                    } else {
                        BondResult::Prune
                    };
                }
                let mut t = Transform2d::IDENTITY;
                t.offset_1 = difference;
                return self.ctf_solve_bond(g, identicals, &t, kind, make, component, Some(d));
            }
        }
        let circle = matches!(kind.0, 2 | 12);
        if !circle && (kind != GeometryKind::ELLIPSE || !(self.g_parallel(o, g) || self.perpendicular(o, g))) {
            return BondResult::Simultaneous;
        }
        let Some(point) = self.concentric_point(o, false) else {
            return BondResult::Simultaneous;
        };
        let defined = match self.ctf_p_defines_ellipse_radius(g, point) {
            10 => number & 0x11 != 0,
            11 => number & 0x21 != 0,
            _ => false,
        };
        if defined {
            self.ctf_satisfied_result(d)
        } else {
            BondResult::Simultaneous
        }
    }

    /// `DCM2_constrained_to_fixed::p_defines_ellipse_radius(e, p)` (0x4e6850): 10 if the point `p` is on the major
    /// axis of the ellipse `e`, 11 if it is on the minor axis, else 0. O(b²) in the COINCIDENT bonds.
    ///
    /// 1. Each active COINCIDENT bond of `p` (`store_all_active(6)`), from the top, to a line L that is parallel or
    ///    perpendicular to `e` (the parallel class +148, `DCM2_g_node::parallel` and `perpendicular`): each active
    ///    COINCIDENT bond of L, from the top, to a node X that is not in the identity class of `p` (+144, a class 0 or
    ///    less is no class) and is concentric with `e` (the concentric class +152) gives `11 − parallel(L, e)`.
    /// 2. Else with no direction of `e` (the components 5): 0.
    /// 3. Else c and u are the centre and the direction of `e` (slots 55 and 56), and q the position of `p` (slot 50).
    ///    L > the distance of q to `DCM2_line(c, u)` (`comisd` with `ja`) gives 10, else L > the distance of q to
    ///    `DCM2_line(c, (u.y, −u.x))` gives 11, else 0.
    fn ctf_p_defines_ellipse_radius(&self, e: Id<GNode>, p: Id<GNode>) -> i32 {
        let classes = |x: Id<GNode>| self.g_nodes[x].classes;
        let parallel = |a: Id<GNode>, b: Id<GNode>| classes(a)[0] != 0 && classes(b)[0] == classes(a)[0];
        let perpendicular =
            |a: Id<GNode>, b: Id<GNode>| classes(a)[0] != 0 && classes(b)[0].wrapping_add(classes(a)[0]) == 0;
        let concentric = |a: Id<GNode>, b: Id<GNode>| classes(a)[1] != 0 && classes(b)[1] == classes(a)[1];
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(p, ConstraintKind::COINCIDENT, None, &mut bonds);
        for &h in bonds.iter().rev() {
            let line = self.other_node(h);
            if self.geometry(line).kind != GeometryKind::LINE || !(parallel(line, e) || perpendicular(line, e)) {
                continue;
            }
            let mut others = Vec::new();
            self.store_active_bonds_of_kind(line, ConstraintKind::COINCIDENT, None, &mut others);
            for &k in others.iter().rev() {
                let x = self.other_node(k);
                let class = self.g_nodes[x].identity_class;
                if (class <= 0 || class != self.g_nodes[p].identity_class) && concentric(x, e) {
                    return 11 - i32::from(parallel(line, e));
                }
            }
        }
        if self.g_nodes[e].number & 5 == 0 {
            return 0;
        }
        let view = self.bond_globals().view;
        let ellipse = self.bond_geometry(e);
        let c = ellipse.ellipse_centre(&view, true);
        let u = ellipse.ellipse_direction(&view, true, true);
        let q = self.bond_geometry(p).value(&view);
        let line = |direction| {
            crate::construct::geometry::BondGeometry::new(
                GeometryKind::LINE,
                crate::model::geometry::GeometryValue::Line { point: c, direction },
            )
        };
        let l = self.globals.resolutions.linear;
        if l > crate::measure::geometries::gm_distance_to_point(q, &line(u), &view) {
            return 10;
        }
        let normal = d3u::geom::Vec2::new(u.y, -u.x);
        if l > crate::measure::geometries::gm_distance_to_point(q, &line(normal), &view) {
            11
        } else {
            0
        }
    }

    /// `DCM2_constrained_to_fixed::diametric_opposite_coi(e, h)` (0x4d7b80): `true` if a fixed point Q of an other
    /// active COINCIDENT bond of the ellipse `e` is diametrically opposite the other node P of `h`. O(b) in the
    /// COINCIDENT bonds of `e`.
    ///
    /// Each active COINCIDENT bond of `e` (`store_all_active(6)`), from the top, that is not `h`, has bit 3 of +48 of
    /// its d node, goes to a node Q that is not in the identity class of P, and has all the components of Q fixed: with
    /// u = `D3U_normalise(p − c)` and w = `D3U_normalise(q − c)` (the positions of P and Q with slot 50, and the centre
    /// of `e` with slot 55), the result is `true` if A > |u × w| and u % w < 0.
    fn ctf_diametric_opposite_coi(&self, e: Id<GNode>, h: Id<Bond>) -> bool {
        use crate::measure::derivative::normalise;
        let p = self.other_node(h);
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(e, ConstraintKind::COINCIDENT, None, &mut bonds);
        let view = self.bond_globals().view;
        let angular = self.globals.resolutions.angular;
        for &k in bonds.iter().rev() {
            if k == h || self.d_nodes[self.bonds[k].d_node].number & 8 == 0 {
                continue;
            }
            let q = self.other_node(k);
            let class = self.g_nodes[q].identity_class;
            if (class > 0 && self.g_nodes[p].identity_class == class) || !self.ctf_all_components_fixed(q) {
                continue;
            }
            let pp = self.bond_geometry(p).value(&view);
            let pq = self.bond_geometry(q).value(&view);
            let c = self.bond_geometry(e).ellipse_centre(&view, true);
            let u = normalise(pp - c);
            let w = normalise(pq - c);
            if angular > u.cross(w).abs() && u.dot(w) < 0.0 {
                return true;
            }
        }
        false
    }

    /// The transform of `DCM2_t_c_cp_1d(g, bond data (g, o, end of h, root of chirality 1, value), T)`: the radius
    /// of the circle g with its centre fixed. `None` for a failure, which the two callers (0x4e76c3 and 0x4eb0c1)
    /// change into the result 5. O(1).
    ///
    /// # Panics
    ///
    /// For the panics of [`t_c_cp_1d`].
    fn ctf_circle_radius_transform(&self, g: Id<GNode>, h: Id<Bond>, o: Id<GNode>, value: f64) -> Option<Transform2d> {
        let node = &self.d_nodes[self.bonds[h].d_node];
        let b = BondData::with_root(
            Some(self.bond_geometry(g)),
            Some(self.bond_geometry(o)),
            Some(node.data),
            node.bonds[0] == h,
            node.circle_roots[1],
            value,
            self.bond_globals(),
        );
        let mut t = Transform2d::IDENTITY;
        (t_c_cp_1d(&self.bond_geometry(g), g == o, &b, &mut t) != TStatus::Failed).then_some(t)
    }

    /// `DCM2_constrained_to_fixed::analyse_tangent(g, h, o, identicals)` (0x4eaef0). O(n + b).
    ///
    /// 1. If o is not fixed: 0. If g is fixed: 2 if `satisfied_with_parameter_constraints(d)`, else 5.
    /// 2. A line g with the components 5: `DCM2_rigid_set_g_compute(h, 0, false, true, T)` moves the line, the
    ///    equivalences follow with the identity and the component 64, and the result is 1 (5 for a failure). A line
    ///    with none of them gives 6. A circle g with the centre: as in [`Self::ctf_analyse_coincident`] (5 for a
    ///    failure of `DCM2_t_c_cp_1d`, 0x4eb0c1), else 6. An ellipse goes to [`Self::ctf_tangent_ellipse`]. The
    ///    parametric curves (the types 4 thru 6) give 6, and the other types 0.
    ///
    /// # Panics
    ///
    /// For a line with "use best code" or a t node at the other bond and a curve o (the type bits 0xF0078): task K.3.
    pub(super) fn ctf_analyse_tangent(
        &mut self,
        g: Id<GNode>,
        h: Id<Bond>,
        o: Id<GNode>,
        identicals: &[Id<GNode>],
    ) -> BondResult {
        let d = self.bonds[h].d_node;
        if !self.ctf_all_components_fixed(o) {
            return BondResult::Nothing;
        }
        if self.ctf_all_components_fixed(g) {
            return self.ctf_satisfied_result(d);
        }
        let number = self.g_nodes[g].number;
        match self.geometry(g).kind.0 {
            1 if number & 5 != 0 => {
                let mut t = Transform2d::IDENTITY;
                if self.rigid_set_g_compute(h, 0, false, true, &mut t) == TStatus::Failed {
                    return BondResult::Inconsistent;
                }
                self.ctf_solve_bond(g, identicals, &t, bond_type::IDENTICAL, Make::Identical, 64, Some(d))
            }
            1 => {
                if self.globals.use_best_code && self.geometry(o).type_bit & 0xF_0078 != 0 {
                    not_ported("the fixed parameter of a line on a curve in analyse_tangent", 0x4e_b3c0);
                }
                BondResult::Simultaneous
            }
            2 if number & 3 == 0 => BondResult::Simultaneous,
            2 => {
                let Some(t) = self.ctf_circle_radius_transform(g, h, o, 0.0) else {
                    return BondResult::Inconsistent;
                };
                self.ctf_solve_bond(g, identicals, &t, bond_type::RADII, Make::RadiiEqual, 8, Some(d))
            }
            3 => self.ctf_tangent_ellipse(g, h, o, identicals),
            4..=6 => BondResult::Simultaneous,
            _ => BondResult::Nothing,
        }
    }

    /// `DCM2_constrained_to_fixed::analyse_equal_distance(g, h, o, identicals)` (0x4dcd20): a DISTANCE with a class
    /// number (an equal distance). O(n + b).
    ///
    /// 1. If o is not fixed: 0. If the equal size of the d node (slot 274) has no fixed size (bit 0 or 7 of its +48):
    ///    0. If g is fixed: 2 if `satisfied_with_parameter_constraints(d)`, else 5.
    /// 2. A line g with the components 5 and a line o: `DCM2_t_l_l_d` with the bond data (g, o, end of h, root of
    ///    chirality 1, the size of the equal size, slot 377) moves the line, the equivalences follow with the
    ///    identity and the component 64, and the result is 1 (5 for a failure). Each other case gives 6.
    pub(super) fn ctf_analyse_equal_distance(
        &mut self,
        g: Id<GNode>,
        h: Id<Bond>,
        o: Id<GNode>,
        identicals: &[Id<GNode>],
    ) -> BondResult {
        let d = self.bonds[h].d_node;
        if !self.ctf_all_components_fixed(o) {
            return BondResult::Nothing;
        }
        let size = self
            .equal_size_of_d(d)
            .expect("analyse_equal_distance (0x4dcd20): a DISTANCE with a class number has an equal size");
        if self.g_nodes[size].number & 0x81 == 0 {
            return BondResult::Nothing;
        }
        if self.ctf_all_components_fixed(g) {
            return self.ctf_satisfied_result(d);
        }
        let line = GeometryKind::LINE;
        if self.geometry(g).kind != line || self.geometry(o).kind != line || self.g_nodes[g].number & 5 == 0 {
            return BondResult::Simultaneous;
        }
        let value = self.equal_scalar_size(size);
        let t = {
            let node = &self.d_nodes[d];
            let b = BondData::with_root(
                Some(self.bond_geometry(g)),
                Some(self.bond_geometry(o)),
                Some(node.data),
                node.bonds[0] == h,
                node.circle_roots[1],
                value,
                self.bond_globals(),
            );
            let mut t = Transform2d::IDENTITY;
            if t_l_l_d(&b, &mut t) == TStatus::Failed {
                return BondResult::Inconsistent;
            }
            t
        };
        self.ctf_solve_bond(g, identicals, &t, bond_type::IDENTICAL, Make::Identical, 64, Some(d))
    }

    /// `DCM2_constrained_to_fixed::analyse_rigid_distance(g, h, o, identicals)` (0x4dd630): a rigid DISTANCE (the
    /// rigidity bit 0 of +232, with the manager globals byte +235). O(n + b) for the transform of the identicals and
    /// the equivalence walk.
    ///
    /// 1. An o that is not fixed ([`Self::ctf_all_components_fixed`]) gives 0, and a fixed g gives 2 if
    ///    `satisfied_with_parameter_constraints(d)`, else 5.
    /// 2. Two lines, with a bit of the mask 5 in the number of g (+48): `DCM2_t_l_l_d` (0xb24a00) with the bond data
    ///    (g, o, end of h, root of chirality 1, the value of the dimension). On a success, `transform_stack`, the
    ///    equivalences of g move with g (`solve_equivalences_matching` with IDENTICAL, `make_identical`, and the
    ///    component 0x40), the d node gets its used mark, and the result is 1. A failure gives 5.
    /// 3. A g of the type 2 or 12 with an o of the type 2 or 12, and a bit of the mask 3 in the number of g:
    ///    `DCM2_t_c_cp_1d(o, bond data, T)` (0x2e4090), the centre of o with its radius. On a success,
    ///    `transform_stack`, `solve_equivalences_matching` with RADII, `make_radii_equal`, and the component 8, the
    ///    used mark, and the result 1. A failure gives 5.
    /// 4. Each other case gives 6 (simultaneous). The circle path of a g of the type 2 or 12 with an o of another
    ///    type gives 6 too.
    ///
    /// # Panics
    ///
    /// For the panics of `DCM2_t_l_l_d`, of `DCM2_t_c_cp_1d`, and of the satisfied test.
    fn ctf_analyse_rigid_distance(
        &mut self,
        g: Id<GNode>,
        h: Id<Bond>,
        o: Id<GNode>,
        identicals: &[Id<GNode>],
    ) -> BondResult {
        let d = self.bonds[h].d_node;
        if !self.ctf_all_components_fixed(o) {
            return BondResult::Nothing;
        }
        if self.ctf_all_components_fixed(g) {
            return self.ctf_satisfied_result(d);
        }
        let number = self.g_nodes[g].number;
        let (gk, ok) = (self.geometry(g).kind.0, self.geometry(o).kind.0);
        let lines = gk == 1 && ok == 1 && number & 5 != 0;
        let circles = matches!(gk, 2 | 12) && matches!(ok, 2 | 12) && number & 3 != 0;
        if !lines && !circles {
            return BondResult::Simultaneous;
        }
        let node = &self.d_nodes[d];
        let b = BondData::with_root(
            Some(self.bond_geometry(g)),
            Some(self.bond_geometry(o)),
            Some(node.data),
            node.bonds[0] == h,
            node.circle_roots[1],
            node.data.value(),
            self.bond_globals(),
        );
        let mut t = Transform2d::IDENTITY;
        if lines {
            if t_l_l_d(&b, &mut t) == TStatus::Failed {
                return BondResult::Inconsistent;
            }
            return self.ctf_solve_bond(g, identicals, &t, bond_type::IDENTICAL, Make::Identical, 64, Some(d));
        }
        if t_c_cp_1d(&self.bond_geometry(o), true, &b, &mut t) == TStatus::Failed {
            return BondResult::Inconsistent;
        }
        self.ctf_solve_bond(g, identicals, &t, bond_type::RADII, Make::RadiiEqual, 8, Some(d))
    }

    /// `DCM2_constrained_to_fixed::analyse_parameter_value(g, h, o)` (0x4d7e50): a PARAMETER_VALUE (46) between a
    /// fixed point or line g and a fixed parametric o (`an_alias_parametric`). O(p) in the p nodes of o.
    ///
    /// An internal equal parameter value gives 0, and so does a `DCM2_var_para_d_node` (slot 78, `var_para_d_node`, is
    /// `true`). Then 0 unless the two nodes are fixed, o is an alias parametric, and g is a point or
    /// a line. The p node of the other bond (`DCM2_g_node::parameter_node(o, h +64)`) must exist and be fixed (+248 is
    /// 0), and the d node of its bond (+120) must have no used mark. Then 0 if the d node is in parallel with a
    /// dependence, else 2 if `satisfied_with_parameter_constraints(d)` and 5 if not.
    ///
    /// # Panics
    ///
    /// At `DCM2_d_node::in_parallel_with_dependence` (0x408ab0) of a parametric end, which the port does not have:
    /// task K.3.
    fn ctf_analyse_parameter_value(&mut self, g: Id<GNode>, h: Id<Bond>, o: Id<GNode>) -> BondResult {
        let d = self.bonds[h].d_node;
        if self.d_nodes[d].equal.is_some() {
            // `an_internal_equal_parameter_value` (0x40caa0): the type 46 with an equal parameter handler.
            return BondResult::Nothing;
        }
        if self.var_para_pnode(d).is_some() {
            // Slot 78 (`var_para_d_node`, 0xb7fe40) gives `true`.
            return BondResult::Nothing;
        }
        if !self.ctf_all_components_fixed(g)
            || !self.ctf_all_components_fixed(o)
            || !self.an_alias_parametric(o)
            || u32::try_from(self.geometry(g).kind.0).unwrap_or(u32::MAX) > 1
        {
            return BondResult::Nothing;
        }
        let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
        let Some(p) = self.parameter_node_of_bond(o, pair) else {
            return BondResult::Nothing;
        };
        let node = &self.p_nodes.nodes[p];
        if node.fixed != crate::system::nodes::FixedState::FIXED
            || self.d_nodes[self.bonds[node.bond].d_node].number & 1 != 0
        {
            return BondResult::Nothing;
        }
        not_ported(
            "DCM2_d_node::in_parallel_with_dependence in analyse_parameter_value",
            0x4d_7f40,
        )
    }

    /// The result of a bond between two fixed geometries: 2 (prune) if `satisfied_with_parameter_constraints(d)`, else
    /// 5. O(1).
    fn ctf_satisfied_result(&self, d: Id<DNode>) -> BondResult {
        if self.ctf_satisfied_with_parameter_constraints(d) {
            BondResult::Prune
        } else {
            BondResult::Inconsistent
        }
    }

    /// `DCM2_constrained_to_fixed::satisfied_with_parameter_constraints(d)` (0x4d1cf0): slot 107 of the d node
    /// (`satisfied(null, null, null)`). The t nodes of the two bonds (+80) are null in the port. With t nodes the
    /// result is the satisfied value. Else the parameter nodes of the two ends (`DCM2_g_node::parameter_node`) must be
    /// satisfied too. O(1).
    ///
    /// # Panics
    ///
    /// For an end on a parametric curve, which can have a parameter node (task K.3), and for the panics of
    /// [`Self::d_node_satisfied`] and of [`Self::symmetry_star_satisfied`].
    pub(super) fn ctf_satisfied_with_parameter_constraints(&self, d: Id<DNode>) -> bool {
        // Slot 107 of a star d node of a symmetry star (the types 40 and 41) is the star case of the base function
        // (0x40f150), which the port has in `symmetry_star_satisfied`. The case 42 of a pattern star is in
        // `pattern_star_satisfied`.
        let satisfied = if self.symmetry_star_of_d(d).is_some() {
            self.symmetry_star_satisfied(d)
        } else if self.pattern_star_of_d(d).is_some() {
            self.pattern_star_satisfied(d)
        } else {
            self.d_node_satisfied(d)
        };
        if !satisfied {
            return false;
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        if self.use_t_nodes(self.partition_of(self.bonds[h1].g_node)) {
            return true;
        }
        if [h1, h2]
            .iter()
            .any(|&h| parametric(self.geometry(self.bonds[h].g_node).kind))
        {
            not_ported("the parameter node of satisfied_with_parameter_constraints", 0x4d_1dc1);
        }
        true
    }

    /// `DCM2_constrained_to_fixed::prune(d)` (0x4d8be0): a d node whose equivalence component
    /// (`equivalence_constraining(false)`) is 0 or 512 gets `prune_without_t_nodes(PRUNED)`. A star d node and a d
    /// node with an internal equal dimension get slot 58 (`prune(14)`). O(1), plus the moves of the bonds.
    ///
    /// # Panics
    ///
    /// For the type 71 (`DCM2_t_node::prune_t_star`), and for the panics of [`Self::prg_prune_d_node`]: task K.3.
    pub(super) fn ctf_prune(&mut self, d: Id<DNode>) {
        let component = self.equivalence_constraining(d, false).map_or(0, |c| c.0);
        if component & 0xFFFF_FDFF != 0 {
            return;
        }
        if self.d_nodes[d].kind.0 == 71 {
            not_ported("DCM2_t_node::prune_t_star in prune", 0x4d_8c30);
        }
        if self.star_of_d(d).is_some() || self.an_internal_equal_dimension(d) {
            self.prg_prune_d_node(d);
        } else {
            let _ = self.prune_without_t_nodes(d, NodeStatus::Pruned);
        }
    }

    /// `DCM2_constrained_to_fixed::analyse_symmetry_ladders(g, used)` (0x4d57e0): the bonds of g and of its
    /// identicals (`store_all_bonds(6, 7)`, [`Self::ctf_store_all_bonds`]), from the top. Each passive bond to a fixed
    /// node, with no t node at its two bonds (+80, null in the port), gives `DCM2_prune_repeated_constraint(d, used,
    /// false)` and `DCM2_prune_repeated_equal_distance(d, used)`. O(b · L).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::prune_repeated_constraint_of_used`] and of
    /// [`Self::prune_repeated_equal_distance_of_used`].
    pub(super) fn ctf_analyse_symmetry_ladders(&mut self, g: Id<GNode>, used: &[Id<DNode>]) {
        let mut bonds = Vec::new();
        self.ctf_store_all_bonds(g, None, &mut bonds);
        while let Some(h) = bonds.pop() {
            if !self.bonds[h].passive || !self.ctf_all_components_fixed(self.other_node(h)) {
                continue;
            }
            let d = self.bonds[h].d_node;
            self.prune_repeated_constraint_of_used(d, used);
            self.prune_repeated_equal_distance_of_used(d, used);
        }
    }

    /// `DCM2_g_node::store_all_bonds(COINCIDENT, TANGENT, stack, skip)` (0x5ecf80): each bond of `g` (active or
    /// passive, from the head) whose d node is not `skip` and not ignored (`DCM2_d_node::ignore`). An identity d node
    /// (bit 0 of +296) with an active bond gives the bonds of the other node, without that d node. Each other bond of a
    /// COINCIDENT or a TANGENT to a node of a different identity class (+144, if the class of `g` is more than 0) goes
    /// on the stack. O(n + b) in the identicals.
    fn ctf_store_all_bonds(&self, g: Id<GNode>, skip: Option<Id<DNode>>, out: &mut Vec<Id<Bond>>) {
        let class = self.g_nodes[g].identity_class;
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let d = self.bonds[h].d_node;
            if Some(d) == skip || self.d_ignore(d) {
                continue;
            }
            let node = &self.d_nodes[d];
            let first = node.bonds[0];
            let pair = self.bonds[first].pair.expect("a bond of a d node has a pair");
            let passive = self.bonds[first].passive && self.bonds[pair].passive;
            if node.flags & D_IDENTITY != 0 && !passive {
                self.ctf_store_all_bonds(self.other_node(h), Some(d), out);
            } else if (class <= 0 || class != self.g_nodes[self.other_node(h)].identity_class)
                && matches!(node.kind, ConstraintKind::COINCIDENT | ConstraintKind::TANGENT)
            {
                out.push(h);
            }
        }
    }
}
