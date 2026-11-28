//! The symmetry analyses of step 2 of `DCM2_prune_constrained_to_fixed`: `analyse_symmetry` (0x4ddc00) for a bond of
//! the type 40 (`SYMMETRY`, the star d node of an end of a symmetry star) and `analyse_axis_symmetry` (0x4dad80) for a
//! bond of the type 41 (`AXIS_SYMMETRY`, the star d node of the axis). The module also has the component marks
//! (`mark_centre_component_used`, 0x4d4320, and `mark_angle_component_used`, 0x4d46b0), the component prunes of
//! `analyse_node`, and the geometry of the symmetric moves and tests.
//!
//! A symmetry star has two components: the centre (slot 304 of its star d nodes, `active_centre_component`) and the
//! angle (slot 303, `active_angle_component`). The used marks of a star d node are bit 1 (the angle) and bit 2 (the
//! centre) of its integer +48. The analyses read the integers +48 of the nodes again after each move, because the walk
//! of the equivalences can change them.
//!
//! The component masks of the integer +48 of a g node: 3 (all, or the centre), 5 (all, or the direction), and 0x41
//! (all, or the full position of a line, the component 64).

use super::equivalences::Make;
use super::node::BondResult;
use super::{bond_type, not_ported};
use crate::branch;
use crate::construct::geometry::{BondGeometry, ViewContext};
use crate::construct::three_ended::{axis_angle_sym_pp, reflect_dir, t_make_angle_symmetric};
use crate::measure::derivative::normalise;
use crate::measure::dimension_points::gm_projected_point;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::transform::Transform2d;
use crate::system::System;
use crate::system::nodes::{DNode, FixedState, GNode};
use crate::system::rigid_star::{RigidStarData, gm_reflect};
use d3u::geom::Vec2;
use dcm_frustum::app::Application;

/// The component mask of a centre: all the components, or the centre
const CENTRE: i32 = 3;

/// The component mask of a direction: all the components, or the direction
const DIRECTION: i32 = 5;

/// The component mask of a full position: all the components, or the full position of a line (the component 64)
const POSITION: i32 = 0x41;

/// The used mark of the angle component of a star d node (bit 1 of +48)
const ANGLE_USED: i32 = 2;

/// The used mark of the centre component of a star d node (bit 2 of +48)
const CENTRE_USED: i32 = 4;

/// Bit 5 of the flag word +296 of a d node, which the alias parametric search of `analyse_symmetry` reads
const D_FLAG_20: u32 = 0x20;

/// The result 0 or 1 of a code path that gives `v17 | v76` (a move occurred)
const fn moved(moved: bool) -> BondResult {
    if moved { BondResult::Solved } else { BondResult::Nothing }
}

impl<F: Application> System<F> {
    /// `DCM2_constrained_to_fixed::analyse_symmetry(g, d, identicals)` (0x4ddc00): the analysis of a SYMMETRY bond of
    /// `g` (the star d node `d`). P is the star partner of `g` (slot 277) and X the axis (slot 287, the third node of
    /// the star). O(b) in the bonds of the walks.
    ///
    /// 1. If the first end of the star (gact, slot 282) is a parametric curve (the types 4 thru 6) and gact or goth is
    ///    a regenerated parametric: 0.
    /// 2. If the integer +48 of P is 0: 0 for a `g` that is not a point. For a point, the alias parametric search
    ///    ([`Self::ctf_symmetric_curve_search`]) stops by name if it finds a curve. Then 0.
    /// 3. If the integer +48 of X is 0, or no component of the star is active and not used: 0.
    /// 4. If `g` and P are fixed: if X is fixed and `g` is not an ellipse, 5 if not
    ///    `satisfied_with_parameter_constraints(d)`, else 4 if only the centre component is open, 3 if only the angle
    ///    component is open, and 2 if the two are open. An ellipse goes to [`Self::ctf_symmetry_ellipse`], a line to
    ///    [`Self::ctf_symmetry_line`], and the other types give 0.
    /// 5. Else: a point (or a circle with the centre of P) with a fixed X moves onto the reflection of P
    ///    (`DCM2_t_make_symmetric` with the root 0), the equivalences follow with the CONCENTRIC and the component 2,
    ///    the two components of `d` are used, and the result is 1. A line goes to [`Self::ctf_symmetry_line`], an
    ///    ellipse to [`Self::ctf_symmetry_ellipse`].
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node of a rigid star, and for the panics of the moves and of the search.
    pub(super) fn ctf_analyse_symmetry(&mut self, g: Id<GNode>, d: Id<DNode>, identicals: &[Id<GNode>]) -> BondResult {
        let star = self.ctf_star_of(d);
        let partner = self
            .star_partner_of(star, g)
            .expect("analyse_symmetry (0x4ddc00): an end of a symmetry star has a partner (slot 277)");
        let axis = self.star_third_node(star);
        if self.ctf_regenerated_parametric_ends(star) {
            return BondResult::Nothing;
        }
        if self.g_nodes[partner].number == 0 {
            if self.geometry(g).kind != GeometryKind::POINT {
                return BondResult::Nothing;
            }
            self.ctf_symmetric_curve_search(partner, axis);
            if self.g_nodes[partner].number == 0 {
                return BondResult::Nothing;
            }
        }
        if self.g_nodes[axis].number == 0 {
            return BondResult::Nothing;
        }
        // 0x4ddcf0 thru 0x4ddd52: `bl` (x) and `r14b` (y) have a different meaning in each case of the active
        // components. Then `bl + 2`, or 4 if `r14b` is set (0x4dddc3).
        let rigid = self.ctf_rigid_star_of(d);
        let number = self.d_nodes[d].number;
        let (angle_used, centre_used) = (number & ANGLE_USED != 0, number & CENTRE_USED != 0);
        let (x, y, all_used) = match (rigid.active_angle(), rigid.active_centre()) {
            (true, true) => (centre_used, angle_used, angle_used && centre_used),
            (true, false) => (true, angle_used, angle_used),
            (false, true) => (centre_used, true, centre_used),
            (false, false) => return BondResult::Nothing,
        };
        if all_used {
            return BondResult::Nothing;
        }
        let kind = self.geometry(g).kind;
        if self.ctf_all_components_fixed(g) && self.ctf_all_components_fixed(partner) {
            if self.ctf_all_components_fixed(axis) && kind != GeometryKind::ELLIPSE {
                return if !self.ctf_satisfied_with_parameter_constraints(d) {
                    BondResult::Inconsistent
                } else if y {
                    BondResult::CentreComponent
                } else if x {
                    BondResult::AngleComponent
                } else {
                    BondResult::Prune
                };
            }
            // 0x4de580 (the axis is not fixed) and 0x4ddf53 (the axis is fixed and `g` is an ellipse).
            return match kind {
                GeometryKind::LINE => self.ctf_symmetry_line(g, partner, axis, d, identicals),
                GeometryKind::ELLIPSE => self.ctf_symmetry_ellipse(g, partner, axis, d, identicals),
                _ => BondResult::Nothing,
            };
        }
        match kind {
            GeometryKind::LINE => self.ctf_symmetry_line(g, partner, axis, d, identicals),
            GeometryKind::ELLIPSE => self.ctf_symmetry_ellipse(g, partner, axis, d, identicals),
            GeometryKind::CIRCLE if self.g_nodes[partner].number & CENTRE == 0 => BondResult::Nothing,
            GeometryKind::POINT | GeometryKind::CIRCLE => {
                if !self.ctf_all_components_fixed(axis) {
                    return BondResult::Nothing;
                }
                let t = self.ctf_t_make_symmetric(g, partner, axis, 0);
                self.ctf_symmetric_move(g, identicals, &t, bond_type::CONCENTRIC, Make::Concentric, 2);
                self.ctf_mark_angle_component_used(d);
                self.ctf_mark_centre_component_used(d);
                BondResult::Solved
            }
            _ => BondResult::Nothing,
        }
    }

    /// The line case of [`Self::ctf_analyse_symmetry`] (0x4ddf20 thru 0x4de580, the decompiled lines 398 to 596): `g`
    /// and P are lines. The centre component moves the line onto the reflection of the base point of P
    /// (`DCM2_t_make_centre_symmetric`, the equivalences with the identity and the component 64), and the angle
    /// component turns it onto the reflected direction (`DCM2_t_make_angle_symmetric` with root 1 of the SYMMETRIC
    /// data, the equivalences with the ANGLED and the component 4). O(b) in the bonds of the walks.
    fn ctf_symmetry_line(
        &mut self,
        g: Id<GNode>,
        partner: Id<GNode>,
        axis: Id<GNode>,
        d: Id<DNode>,
        identicals: &[Id<GNode>],
    ) -> BondResult {
        let n = |s: &Self, x: Id<GNode>| s.g_nodes[x].number;
        let rigid = self.ctf_rigid_star_of(d);
        let number = self.d_nodes[d].number;
        if rigid.active_centre() && number & CENTRE_USED == 0 && rigid.active_angle() && number & ANGLE_USED == 0 {
            // `v17` (a centre move) and `v76` (an angle move).
            let mut centre_moved = false;
            let mut angle_moved = false;
            let position = if n(self, axis) & DIRECTION != 0 {
                if n(self, partner) & DIRECTION == 0 || n(self, g) & DIRECTION != 0 {
                    n(self, axis) & POSITION != 0
                } else {
                    self.ctf_symmetric_angle_move(g, partner, axis, d, identicals);
                    angle_moved = true;
                    n(self, axis) & POSITION != 0
                }
            } else if n(self, axis) & POSITION == 0 {
                return BondResult::Nothing;
            } else {
                true
            };
            // LABEL_90 (0x4de3d9).
            if position && n(self, partner) & POSITION != 0 {
                if n(self, g) & POSITION != 0 {
                    if !self.ctf_geometries_centre_symmetric(g, partner, axis) {
                        return BondResult::Inconsistent;
                    }
                    if n(self, axis) & DIRECTION == 0
                        || n(self, partner) & DIRECTION == 0
                        || n(self, g) & DIRECTION == 0
                        || angle_moved
                    {
                        return BondResult::CentreComponent;
                    }
                    return self.ctf_angle_symmetric_result(g, partner, axis);
                }
                let t = self.ctf_t_make_centre_symmetric(g, partner, axis);
                self.ctf_symmetric_move(g, identicals, &t, bond_type::IDENTICAL, Make::Identical, 64);
                self.ctf_mark_centre_component_used(d);
                centre_moved = true;
            }
            // LABEL_141 and LABEL_143.
            if n(self, axis) & DIRECTION == 0
                || n(self, partner) & DIRECTION == 0
                || n(self, g) & DIRECTION == 0
                || angle_moved
            {
                return moved(centre_moved || angle_moved);
            }
            return self.ctf_angle_symmetric_result(g, partner, axis);
        }
        // LABEL_100 (0x4de460).
        if rigid.active_angle() && number & ANGLE_USED == 0 {
            if n(self, axis) & DIRECTION == 0 || n(self, partner) & DIRECTION == 0 {
                return BondResult::Nothing;
            }
            if n(self, g) & DIRECTION != 0 {
                return self.ctf_angle_symmetric_result(g, partner, axis);
            }
            self.ctf_symmetric_angle_move(g, partner, axis, d, identicals);
            return BondResult::Solved;
        }
        if !rigid.active_centre()
            || number & CENTRE_USED != 0
            || n(self, axis) & POSITION == 0
            || n(self, partner) & POSITION == 0
        {
            return BondResult::Nothing;
        }
        if n(self, g) & POSITION != 0 {
            return self.ctf_centre_symmetric_result(g, partner, axis);
        }
        if n(self, g) & DIRECTION == 0 {
            return BondResult::Simultaneous;
        }
        let t = self.ctf_t_make_centre_symmetric(g, partner, axis);
        self.ctf_symmetric_move(g, identicals, &t, bond_type::IDENTICAL, Make::Identical, 64);
        self.ctf_mark_centre_component_used(d);
        BondResult::Solved
    }

    /// The ellipse case of [`Self::ctf_analyse_symmetry`] (LABEL_38, 0x4ddf53, the decompiled lines 165 to 331): the
    /// centre component moves the centre of `g` onto the reflection of the centre of P (the equivalences with the
    /// CONCENTRIC and the component 2), and the angle component turns `g` (the ANGLED and the component 4). O(b) in
    /// the bonds of the walks.
    fn ctf_symmetry_ellipse(
        &mut self,
        g: Id<GNode>,
        partner: Id<GNode>,
        axis: Id<GNode>,
        d: Id<DNode>,
        identicals: &[Id<GNode>],
    ) -> BondResult {
        let n = |s: &Self, x: Id<GNode>| s.g_nodes[x].number;
        let rigid = self.ctf_rigid_star_of(d);
        let number = self.d_nodes[d].number;
        if rigid.active_centre() && number & CENTRE_USED == 0 && rigid.active_angle() && number & ANGLE_USED == 0 {
            // `v76` (a centre move) and `v17` (an angle move).
            let mut centre_moved = false;
            let mut angle_moved = false;
            if n(self, axis) & POSITION != 0 && n(self, partner) & CENTRE != 0 && n(self, g) & CENTRE == 0 {
                let t = self.ctf_t_make_centre_symmetric(g, partner, axis);
                self.ctf_symmetric_move(g, identicals, &t, bond_type::CONCENTRIC, Make::Concentric, 2);
                self.ctf_mark_centre_component_used(d);
                centre_moved = true;
            }
            let centres = if n(self, axis) & DIRECTION != 0 {
                if n(self, partner) & DIRECTION != 0 && n(self, g) & DIRECTION == 0 {
                    self.ctf_symmetric_angle_move(g, partner, axis, d, identicals);
                    angle_moved = true;
                }
                n(self, axis) & CENTRE != 0 && n(self, partner) & CENTRE != 0
            } else if n(self, axis) & CENTRE == 0 || n(self, partner) & CENTRE == 0 {
                return moved(angle_moved || centre_moved);
            } else {
                true
            };
            // The decompiled line 254, then LABEL_52.
            if centres && n(self, g) & CENTRE != 0 && !centre_moved {
                if !self.ctf_geometries_centre_symmetric(g, partner, axis) {
                    return BondResult::Inconsistent;
                }
                if n(self, axis) & DIRECTION == 0
                    || n(self, partner) & DIRECTION == 0
                    || n(self, g) & DIRECTION == 0
                    || angle_moved
                {
                    return BondResult::CentreComponent;
                }
                return self.ctf_angle_symmetric_result(g, partner, axis);
            }
            if n(self, axis) & DIRECTION != 0
                && n(self, partner) & DIRECTION != 0
                && n(self, g) & DIRECTION != 0
                && !angle_moved
            {
                return self.ctf_angle_symmetric_result(g, partner, axis);
            }
            return moved(angle_moved || centre_moved);
        }
        // LABEL_69 (0x4de188).
        if rigid.active_angle() && number & ANGLE_USED == 0 {
            if n(self, axis) & DIRECTION == 0 || n(self, partner) & DIRECTION == 0 {
                return BondResult::Nothing;
            }
            if n(self, g) & DIRECTION != 0 {
                return self.ctf_angle_symmetric_result(g, partner, axis);
            }
            self.ctf_symmetric_angle_move(g, partner, axis, d, identicals);
            return BondResult::Solved;
        }
        if !rigid.active_centre()
            || number & CENTRE_USED != 0
            || n(self, axis) & POSITION == 0
            || n(self, partner) & CENTRE == 0
        {
            return BondResult::Nothing;
        }
        if n(self, g) & CENTRE != 0 {
            return self.ctf_centre_symmetric_result(g, partner, axis);
        }
        let t = self.ctf_t_make_centre_symmetric(g, partner, axis);
        self.ctf_symmetric_move(g, identicals, &t, bond_type::CONCENTRIC, Make::Concentric, 2);
        self.ctf_mark_centre_component_used(d);
        BondResult::Solved
    }

    /// The angle move of `analyse_symmetry`: `DCM2_t_make_angle_symmetric(g, P, X, root(1) of the SYMMETRIC data)`,
    /// `transform_stack`, the equivalences with the ANGLED and the component 4, and `mark_angle_component_used(d)`.
    /// O(b) in the bonds of the walk.
    fn ctf_symmetric_angle_move(
        &mut self,
        g: Id<GNode>,
        partner: Id<GNode>,
        axis: Id<GNode>,
        d: Id<DNode>,
        identicals: &[Id<GNode>],
    ) {
        let root = self.ctf_symmetric_root(d);
        let mut t = Transform2d::IDENTITY;
        t_make_angle_symmetric(
            &self.bond_geometry(g),
            &self.bond_geometry(partner),
            &self.bond_geometry(axis),
            root,
            &mut t,
            &self.bond_globals(),
        );
        self.ctf_symmetric_move(g, identicals, &t, bond_type::ANGLED, Make::Angled, 4);
        self.ctf_mark_angle_component_used(d);
    }

    /// LABEL_56: 3 if `DCM2_geometries_angle_symmetric(a, b, axis, A)`, else 5. O(1).
    fn ctf_angle_symmetric_result(&self, a: Id<GNode>, b: Id<GNode>, axis: Id<GNode>) -> BondResult {
        if self.ctf_geometries_angle_symmetric(a, b, axis) {
            BondResult::AngleComponent
        } else {
            BondResult::Inconsistent
        }
    }

    /// `5 − DCM2_geometries_centre_symmetric(a, b, axis, L, A)`: 4 if the centres are symmetric, else 5. O(1).
    fn ctf_centre_symmetric_result(&self, a: Id<GNode>, b: Id<GNode>, axis: Id<GNode>) -> BondResult {
        if self.ctf_geometries_centre_symmetric(a, b, axis) {
            BondResult::CentreComponent
        } else {
            BondResult::Inconsistent
        }
    }

    /// The alias parametric search of `analyse_symmetry` for a point whose partner P has no component (0x4dde02 thru
    /// 0x4de17e): each active COINCIDENT bond of P (`store_all_active(6)`, from the top) to an alias parametric curve
    /// C, with bit 5 of +296 of its d node and a fixed p node of the other bond (`DCM2_g_node::parameter_node`, +248
    /// is 0), gives the active SYMMETRY bonds of C (`store_all_active(40)`, from the top). A bond whose star partner
    /// (`DCM2_h_node::star_partner`) has a fixed set (`fixed_set(null, null)`) and whose axis has the identity class
    /// (+144, more than 0) of X stops the search: the original moves the point onto the curve at the fixed parameter.
    /// O(b²) in the bonds of P and of the curves.
    ///
    /// # Panics
    ///
    /// At the curve evaluation of such a bond (`DCM2_p_node::parameter_value` and geometry slot 61, 0x4de7b1), which
    /// the port does not have: task K.3.
    fn ctf_symmetric_curve_search(&self, partner: Id<GNode>, axis: Id<GNode>) {
        let mut coincidents = Vec::new();
        self.store_active_bonds_of_kind(partner, ConstraintKind::COINCIDENT, None, &mut coincidents);
        for &h in coincidents.iter().rev() {
            let curve = self.other_node(h);
            if !self.an_alias_parametric(curve) || self.d_nodes[self.bonds[h].d_node].flags & D_FLAG_20 == 0 {
                continue;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            let Some(p) = self.parameter_node_of_bond(curve, pair) else {
                continue;
            };
            if self.p_nodes.nodes[p].fixed != FixedState::FIXED {
                continue;
            }
            let mut symmetries = Vec::new();
            self.store_active_bonds_of_kind(curve, ConstraintKind::SYMMETRY, None, &mut symmetries);
            for &k in symmetries.iter().rev() {
                let star = self.ctf_star_of(self.bonds[k].d_node);
                let Some(other) = self.star_partner_of(star, self.bonds[k].g_node) else {
                    continue;
                };
                if self.fixed_set_node(other, None).is_none() {
                    continue;
                }
                let class = self.g_nodes[self.star_third_node(star)].identity_class;
                if class > 0 && class == self.g_nodes[axis].identity_class {
                    not_ported(
                        "the point at the fixed parameter of a symmetric alias parametric in analyse_symmetry",
                        0x4d_e7b1,
                    );
                }
            }
        }
    }

    /// `DCM2_constrained_to_fixed::analyse_axis_symmetry(axis, d, identicals)` (0x4dad80): the analysis of the
    /// AXIS_SYMMETRY bond of the axis `axis` (the star d node `d`). A and B are the two ends of the star (gact and
    /// goth, slots 282 and 283). O(b) in the bonds of the walks.
    ///
    /// 1. If A is a parametric curve (the types 4 thru 6) and A or B is a regenerated parametric: 0. If the integer +48
    ///    of A or of B is 0, or no component of the star is active and not used: 0.
    /// 2. If the axis is fixed and A and B have all their rigid components (`all_rigid_components_fixed`): 2 if
    ///    `satisfied_with_parameter_constraints(d)`, else 5.
    /// 3. A circle with no centre in A or in B gives 0. A point or a circle goes to
    ///    [`Self::ctf_axis_symmetry_points`], a line or an ellipse to [`Self::ctf_axis_symmetry_lines`]. Each other
    ///    type gives 0.
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node of a rigid star, and for the panics of the moves.
    pub(super) fn ctf_analyse_axis_symmetry(
        &mut self,
        axis: Id<GNode>,
        d: Id<DNode>,
        identicals: &[Id<GNode>],
    ) -> BondResult {
        let star = self.ctf_star_of(d);
        let (a, b) = (self.gact_node(star), self.goth_node(star));
        if self.ctf_regenerated_parametric_ends(star) {
            return BondResult::Nothing;
        }
        let rigid = self.ctf_rigid_star_of(d);
        let number = self.d_nodes[d].number;
        let angle_open = rigid.active_angle() && number & ANGLE_USED == 0;
        let centre_open = rigid.active_centre() && number & CENTRE_USED == 0;
        if self.g_nodes[a].number == 0 || self.g_nodes[b].number == 0 || (!angle_open && !centre_open) {
            return BondResult::Nothing;
        }
        if self.ctf_all_components_fixed(axis)
            && self.ctf_all_rigid_components_fixed(a)
            && self.ctf_all_rigid_components_fixed(b)
        {
            return if self.ctf_satisfied_with_parameter_constraints(d) {
                BondResult::Prune
            } else {
                BondResult::Inconsistent
            };
        }
        match self.geometry(a).kind {
            GeometryKind::CIRCLE if self.g_nodes[a].number & CENTRE == 0 || self.g_nodes[b].number & CENTRE == 0 => {
                BondResult::Nothing
            }
            GeometryKind::POINT | GeometryKind::CIRCLE => self.ctf_axis_symmetry_points(axis, a, b, d, identicals),
            GeometryKind::LINE | GeometryKind::ELLIPSE => self.ctf_axis_symmetry_lines(axis, a, b, d, identicals),
            _ => BondResult::Nothing,
        }
    }

    /// The point and circle case of [`Self::ctf_analyse_axis_symmetry`] (the decompiled lines 327 to 551): the angle
    /// component turns the axis onto the perpendicular bisector of A and B (`DCM2_t_make_axis_angle_symmetric`, the
    /// equivalences with the ANGLED and the component 4), and the centre component moves it through the middle of A
    /// and B (`DCM2_t_make_axis_centre_symmetric`, the identity and the component 64). O(b) in the bonds of the walks.
    fn ctf_axis_symmetry_points(
        &mut self,
        axis: Id<GNode>,
        a: Id<GNode>,
        b: Id<GNode>,
        d: Id<DNode>,
        identicals: &[Id<GNode>],
    ) -> BondResult {
        let n = |s: &Self, x: Id<GNode>| s.g_nodes[x].number;
        let rigid = self.ctf_rigid_star_of(d);
        let number = self.d_nodes[d].number;
        let angle_open = rigid.active_angle() && number & ANGLE_USED == 0;
        let centre_open = rigid.active_centre() && number & CENTRE_USED == 0;
        if angle_open && centre_open {
            // `v59` (the angles are symmetric), `v62` (slot 304, then 0 after the test), and `v9` (the result).
            let (angles, centre_flag, result) = if n(self, axis) & DIRECTION != 0 {
                if !self.ctf_geometries_angle_symmetric(a, b, axis) {
                    return BondResult::Inconsistent;
                }
                (true, false, BondResult::AngleComponent)
            } else {
                self.ctf_axis_angle_move(axis, a, b, d, identicals);
                (false, true, BondResult::CentreComponent)
            };
            if n(self, axis) & POSITION != 0 {
                return if self.ctf_geometries_centre_symmetric(a, b, axis) {
                    result
                } else {
                    BondResult::Inconsistent
                };
            }
            self.ctf_axis_centre_move(axis, a, b, d, identicals);
            if angles
                || (self.geometry(a).kind == GeometryKind::ELLIPSE
                    && centre_flag
                    && self.ctf_geometries_symmetric_ellipses(a, b, axis))
            {
                return BondResult::AngleComponent;
            }
            return BondResult::Solved;
        }
        if angle_open {
            if n(self, axis) & DIRECTION != 0 {
                return self.ctf_angle_symmetric_result(a, b, axis);
            }
            self.ctf_axis_angle_move(axis, a, b, d, identicals);
            return BondResult::Solved;
        }
        if centre_open {
            if n(self, axis) & POSITION != 0 {
                return self.ctf_centre_symmetric_result(a, b, axis);
            }
            self.ctf_axis_centre_move(axis, a, b, d, identicals);
            return BondResult::Solved;
        }
        BondResult::Nothing
    }

    /// The line and ellipse case of [`Self::ctf_analyse_axis_symmetry`] (LABEL_15, the decompiled lines 117 to 325),
    /// with the moves of [`Self::ctf_axis_symmetry_points`]. O(b) in the bonds of the walks.
    fn ctf_axis_symmetry_lines(
        &mut self,
        axis: Id<GNode>,
        a: Id<GNode>,
        b: Id<GNode>,
        d: Id<DNode>,
        identicals: &[Id<GNode>],
    ) -> BondResult {
        let n = |s: &Self, x: Id<GNode>| s.g_nodes[x].number;
        let rigid = self.ctf_rigid_star_of(d);
        let number = self.d_nodes[d].number;
        let angle_open = rigid.active_angle() && number & ANGLE_USED == 0;
        let centre_open = rigid.active_centre() && number & CENTRE_USED == 0;
        if angle_open && centre_open && self.ctf_all_components_fixed(a) && self.ctf_all_components_fixed(b) {
            // `v61`: the angles are symmetric.
            let angles = if n(self, axis) & DIRECTION != 0 {
                if !self.ctf_geometries_angle_symmetric(a, b, axis) {
                    return BondResult::Inconsistent;
                }
                true
            } else {
                self.ctf_axis_angle_move(axis, a, b, d, identicals);
                false
            };
            if n(self, axis) & POSITION != 0 {
                if !self.ctf_geometries_centre_symmetric(a, b, axis) {
                    return BondResult::Inconsistent;
                }
                return if angles {
                    BondResult::AngleComponent
                } else {
                    BondResult::CentreComponent
                };
            }
            self.ctf_axis_centre_move(axis, a, b, d, identicals);
            if angles {
                return BondResult::AngleComponent;
            }
            if self.geometry(a).kind == GeometryKind::ELLIPSE {
                return if self.ctf_geometries_symmetric_ellipses(a, b, axis) {
                    BondResult::AngleComponent
                } else {
                    BondResult::Inconsistent
                };
            }
            return BondResult::Solved;
        }
        // LABEL_74 (0x4db1f6).
        if angle_open && n(self, a) & DIRECTION != 0 && n(self, b) & DIRECTION != 0 {
            if n(self, axis) & DIRECTION != 0 {
                return self.ctf_angle_symmetric_result(a, b, axis);
            }
            self.ctf_axis_angle_move(axis, a, b, d, identicals);
            return BondResult::Solved;
        }
        if centre_open
            && ((n(self, a) & POSITION != 0 && n(self, b) & POSITION != 0)
                || (n(self, a) & CENTRE != 0 && n(self, b) & CENTRE != 0))
        {
            if n(self, axis) & POSITION != 0 {
                return self.ctf_centre_symmetric_result(a, b, axis);
            }
            self.ctf_axis_centre_move(axis, a, b, d, identicals);
            return BondResult::Solved;
        }
        BondResult::Nothing
    }

    /// The angle move of `analyse_axis_symmetry`: [`Self::ctf_t_make_axis_angle_symmetric`] with root 1 and the dword
    /// +108 of the SYMMETRIC data, `transform_stack`, the equivalences with the ANGLED and the component 4, and
    /// `mark_angle_component_used(d)`. O(b) in the bonds of the walk.
    fn ctf_axis_angle_move(
        &mut self,
        axis: Id<GNode>,
        a: Id<GNode>,
        b: Id<GNode>,
        d: Id<DNode>,
        identicals: &[Id<GNode>],
    ) {
        let owner = self.original_data_owner(d);
        let data = &self.d_nodes[owner].data;
        let (root, root_108) = (data.roots[1], data.dword_108);
        let t = self.ctf_t_make_axis_angle_symmetric(axis, a, b, root, root_108);
        self.ctf_symmetric_move(axis, identicals, &t, bond_type::ANGLED, Make::Angled, 4);
        self.ctf_mark_angle_component_used(d);
    }

    /// The centre move of `analyse_axis_symmetry`: [`Self::ctf_t_make_axis_centre_symmetric`], `transform_stack`, the
    /// equivalences with the identity and the component 64, and `mark_centre_component_used(d)`. O(b) in the bonds
    /// of the walk.
    fn ctf_axis_centre_move(
        &mut self,
        axis: Id<GNode>,
        a: Id<GNode>,
        b: Id<GNode>,
        d: Id<DNode>,
        identicals: &[Id<GNode>],
    ) {
        let t = self.ctf_t_make_axis_centre_symmetric(axis, a, b);
        self.ctf_symmetric_move(axis, identicals, &t, bond_type::IDENTICAL, Make::Identical, 64);
        self.ctf_mark_centre_component_used(d);
    }

    /// `transform_stack(identicals, T)`, then `solve_equivalences_matching(g, kind, make, component, null, null)`.
    /// O(n + b).
    fn ctf_symmetric_move(
        &mut self,
        g: Id<GNode>,
        identicals: &[Id<GNode>],
        t: &Transform2d,
        kind: u32,
        make: Make,
        component: i32,
    ) {
        self.ctf_transform_stack(identicals, t);
        self.ctf_matching_one(g, kind, make, component, None);
    }

    /// `true` if the first end of the star (gact) is a parametric curve (the types 4 thru 6) and gact or goth is a
    /// regenerated parametric (`a_regenerated_parametric(false)`). O(1).
    fn ctf_regenerated_parametric_ends(&self, star: Id<GNode>) -> bool {
        let (gact, goth) = (self.gact_node(star), self.goth_node(star));
        (4..=6).contains(&self.geometry(gact).kind.0)
            && (self.a_regenerated_parametric(gact, false) || self.a_regenerated_parametric(goth, false))
    }

    /// The star g node of a star d node (slot 279). O(1).
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node.
    fn ctf_star_of(&self, d: Id<DNode>) -> Id<GNode> {
        self.star_of_d(d)
            .expect("a SYMMETRY or AXIS_SYMMETRY d node of the analysis is a star d node (slot 279)")
    }

    /// The rigid star data of the star of `d` (slot 280, `DCM2_rigid_star_d_node::rigid_star_node`): the active
    /// components of slots 303 and 304, for a symmetry star and for a pattern star. O(1).
    ///
    /// # Panics
    ///
    /// If the star of `d` is not a rigid star.
    pub(super) fn ctf_rigid_star_of(&self, d: Id<DNode>) -> RigidStarData {
        self.g_nodes[self.ctf_star_of(d)]
            .rigid_star
            .expect("the star of a star d node of the analysis is a rigid star (slot 280)")
    }

    /// Root 1 of the dimension data of slot 299 (`symmetric_dimension_data`, the data of the SYMMETRIC d node for a
    /// star d node of a symmetry star): `DCM2_dimension_data::root(1)` (0x2c3e60), the integer +104. O(1).
    fn ctf_symmetric_root(&self, d: Id<DNode>) -> i32 {
        self.d_nodes[self.original_data_owner(d)].data.roots[1]
    }

    /// `DCM2_constrained_to_fixed::mark_centre_component_used(d)` (0x4d4320): bit 2 of the integer +48 of the three
    /// star d nodes of the star of `d` (+528, +536, +544). The object has no occ stacks (+48 is null). O(1).
    pub(super) fn ctf_mark_centre_component_used(&mut self, d: Id<DNode>) {
        for x in self.star_d_nodes(self.ctf_star_of(d)) {
            self.d_nodes[x].number |= CENTRE_USED;
        }
    }

    /// `DCM2_constrained_to_fixed::mark_angle_component_used(d)` (0x4d46b0): bit 1 of the integer +48 of the three star
    /// d nodes of the star of `d`. O(1).
    pub(super) fn ctf_mark_angle_component_used(&mut self, d: Id<DNode>) {
        for x in self.star_d_nodes(self.ctf_star_of(d)) {
            self.d_nodes[x].number |= ANGLE_USED;
        }
    }

    /// Slot 268 of a rigid star d node (`DCM2_rigid_star_d_node::prune_angle_component`, 0x9cb610): the prune of the
    /// angle component of its star ([`Self::prune_rigid_star_angle_component`]). O(1).
    pub(super) fn ctf_prune_angle_component(&mut self, d: Id<DNode>) {
        let star = self.ctf_star_of(d);
        self.prune_rigid_star_angle_component(star);
    }

    /// Slot 269 of a rigid star d node (`DCM2_rigid_star_d_node::prune_non_angle_component`, 0x9cb690):
    /// `DCM2_rigid_star_node::prune_non_angle_component()` (0x931de0) of its star. O(1).
    ///
    /// The type of gact (an unsigned compare) gives the rows: 2 for an ellipse, 1 for a point, a line, a circle, and a
    /// fixed radius circle (the types 0 thru 2 and 12). Each other type gives `true` with no change. The component
    /// +552 goes from 3 to 2. With the component 1, `prune_whole(PRUNED)` (slot 367) follows. With another component,
    /// the result is `false`. Then the rows (+248) of the three star d nodes decrease, and the result is `true`.
    ///
    /// # Panics
    ///
    /// For the component 1 (`prune_whole`): task B.4.
    pub(super) fn ctf_prune_non_angle_component(&mut self, d: Id<DNode>) -> bool {
        let star = self.ctf_star_of(d);
        let rows = match u32::try_from(self.geometry(self.gact_node(star)).kind.0).unwrap_or(u32::MAX) {
            3 => 2,
            0..=2 | 12 => 1,
            _ => return true,
        };
        let data = self.g_nodes[star]
            .rigid_star
            .as_mut()
            .expect("prune_non_angle_component (0x931de0) of a rigid star");
        match data.component {
            3 => data.component = 2,
            1 => not_ported("prune_whole (slot 367) of prune_non_angle_component", 0x93_1de0),
            _ => return false,
        }
        for x in self.star_d_nodes(star) {
            self.d_nodes[x].rows -= rows;
        }
        true
    }

    /// `DCM2_constrained_to_fixed::all_rigid_components_fixed(g)` (0x4d0f50): as
    /// [`Self::ctf_all_components_fixed`], but an ellipse needs the components 6 (the centre and the direction), a
    /// circle the centre (bit 1), a linear pattern the direction (4), and a circular pattern the centre (2). O(1).
    pub(super) fn ctf_all_rigid_components_fixed(&self, g: Id<GNode>) -> bool {
        let number = self.g_nodes[g].number;
        if number & 1 != 0 {
            return true;
        }
        match self.geometry(g).kind.0 {
            0 | 2 | 12 => number & 2 != 0,
            1 | 10 => number == 68,
            3 => number == 6,
            4..=9 => number == 1,
            16 => number == 4,
            17 => number == 2,
            27 => number & 0x80 != 0,
            _ => false,
        }
    }

    /// `DCM2_t_make_symmetric(a, b, axis, root, T)` (0xadccd0) with the circle case: T moves the circle `a` onto the
    /// reflection of `b` (as a point, [`Self::t_make_symmetric`]), then `DCM2_t_make_radii_equal(a, b, T)` (0xb1f220):
    /// the offset 1 of T gets `r(b) − r(a)` (slot 54, in this sequence, `then_offset_1` of an identity transform
    /// object). Each other type is [`Self::t_make_symmetric`]. O(1).
    fn ctf_t_make_symmetric(&self, a: Id<GNode>, b: Id<GNode>, axis: Id<GNode>, root: i32) -> Transform2d {
        let mut t = Transform2d::IDENTITY;
        if self.geometry(a).kind == GeometryKind::CIRCLE {
            let view = self.bond_globals().view;
            let (ga, gb) = (self.bond_geometry(a), self.bond_geometry(b));
            let reflected = gm_reflect(gb.value(&view), &self.bond_geometry(axis), &view);
            t.then_translate(reflected - ga.value(&view));
            let rb = gb.radius(&view);
            t.offset_1 += rb - ga.radius(&view);
        } else {
            self.t_make_symmetric(a, b, axis, root, &mut t);
        }
        t
    }

    /// `DCM2_t_make_centre_symmetric(a, b, axis, T)` (0xada480): T moves `a` onto the reflection of the position of
    /// `b` (slot 169) in the axis (`DCM2_gm_reflect`). A line `a` moves by `r − DCM2_gm_projected_point(r, a)`, and a
    /// point, a circle, an ellipse, and a fixed radius circle (the types 0, 2, 3, and 12, an unsigned compare) by `r −
    /// p` with p the position of `a`. Each other type gives the identity. O(1).
    fn ctf_t_make_centre_symmetric(&self, a: Id<GNode>, b: Id<GNode>, axis: Id<GNode>) -> Transform2d {
        let mut t = Transform2d::IDENTITY;
        let view = self.bond_globals().view;
        let kind = u32::try_from(self.geometry(a).kind.0).unwrap_or(u32::MAX);
        if kind != 1 && kind >= 4 && kind != 12 {
            return t;
        }
        let ga = self.bond_geometry(a);
        let reflected = gm_reflect(self.bond_geometry(b).value(&view), &self.bond_geometry(axis), &view);
        let p = if kind == 1 {
            gm_projected_point(reflected, &ga, &view).0
        } else {
            ga.value(&view)
        };
        t.then_translate(reflected - p);
        t
    }

    /// `DCM2_geometries_centre_symmetric(a, b, axis, L, A)` (0x5c84b0), the switch on the type of `a` (an unsigned
    /// compare with 12). O(1).
    ///
    /// - A point, a circle, or a fixed radius circle: with p the base point of the axis (slot 51), u its direction
    ///   (slot 52 with `(true, true)`), and the positions of `a` and `b` (slot 169, in this sequence): `L + L > |(b −
    ///   p) * u + (a − p) * u|` (the cross products, `comisd` with `seta`).
    /// - A line: [`crate::system::rigid_star::geometries_centre_symmetric_lines`].
    /// - An ellipse: with the centres of `b` and `a` (slot 55, in this sequence): `L + L > |r − c(b)|` with r the
    ///   reflection of the centre of `a`.
    /// - The types 5 and 6: `true`. Each other type: `false`.
    fn ctf_geometries_centre_symmetric(&self, a: Id<GNode>, b: Id<GNode>, axis: Id<GNode>) -> bool {
        let view = self.bond_globals().view;
        let linear = self.globals.resolutions.linear;
        let (ga, gb, gx) = (self.bond_geometry(a), self.bond_geometry(b), self.bond_geometry(axis));
        match self.geometry(a).kind.0 {
            0 | 2 | 12 => {
                let p = gx.line_base_point(&view);
                let u = gx.line_direction(&view, true, true);
                let first = (ga.value(&view) - p).cross(u);
                let second = (gb.value(&view) - p).cross(u);
                linear + linear > (second + first).abs()
            }
            1 => crate::system::rigid_star::geometries_centre_symmetric_lines(&ga, &gb, &gx, linear, &view),
            3 => {
                let cb = ellipse_centre(&gb, &view);
                let reflected = gm_reflect(ellipse_centre(&ga, &view), &gx, &view);
                linear + linear > (reflected - cb).length().abs()
            }
            5 | 6 => true,
            _ => false,
        }
    }

    /// `DCM2_geometries_angle_symmetric(a, b, axis, A)` (0x5c17a0), with the bit of the type of `a` (an unsigned
    /// compare with 12). The direction u of the axis (slot 172 with `(1, 1)`) is the first read. O(1).
    ///
    /// - A point, a circle, or a fixed radius circle (the mask 0x1005): with the positions of `b` and `a` (slot 169, in
    ///   this sequence) and v = a − b: `true` if the accuracy (g2 globals +88) is more than |v| (`comisd` with `ja`).
    ///   Else `A > |(v / |v|) % u|` (the scalar product, a division of each component).
    /// - The types 5 and 6 (the mask 0x60): `true`.
    /// - A line or an ellipse (the mask 0xA): [`crate::system::rigid_star::geometries_angle_symmetric_lines`].
    /// - Each other type: `false`.
    fn ctf_geometries_angle_symmetric(&self, a: Id<GNode>, b: Id<GNode>, axis: Id<GNode>) -> bool {
        let globals = self.bond_globals();
        let view = globals.view;
        let angular = self.globals.resolutions.angular;
        let (ga, gb, gx) = (self.bond_geometry(a), self.bond_geometry(b), self.bond_geometry(axis));
        match u32::try_from(self.geometry(a).kind.0).unwrap_or(u32::MAX) {
            0 | 2 | 12 => {
                let u = gx.direction(&view);
                let vb = gb.value(&view);
                let v = ga.value(&view) - vb;
                let length = v.length();
                if globals.accuracy > length {
                    return true;
                }
                let unit = Vec2::new(v.x / length, v.y / length);
                angular > unit.dot(u).abs()
            }
            5 | 6 => true,
            1 | 3 => crate::system::rigid_star::geometries_angle_symmetric_lines(&ga, &gb, &gx, angular, &view),
            _ => false,
        }
    }

    /// `DCM2_geometries_symmetric(a, b, axis, L, A)` (0x5c9eb0) of two ellipses, which `analyse_axis_symmetry` calls
    /// for an ellipse only.
    ///
    /// # Panics
    ///
    /// Always: the ellipse case of `DCM2_geometries_symmetric` comes with task K.3.
    fn ctf_geometries_symmetric_ellipses(&self, a: Id<GNode>, _b: Id<GNode>, _axis: Id<GNode>) -> bool {
        debug_assert_eq!(self.geometry(a).kind, GeometryKind::ELLIPSE);
        not_ported(
            "DCM2_geometries_symmetric of two ellipses in analyse_axis_symmetry",
            0x5c_9eb0,
        )
    }

    /// `DCM2_t_make_axis_angle_symmetric(axis, a, b, root, root_108, T)` (0xadb8d0): the switch on the type of `a` (an
    /// unsigned compare). A point or a circle: `t_make_axis_angle_sym_pp(axis, a, b, root_108)`
    /// ([`axis_angle_sym_pp`]). A line or an ellipse: `t_make_axis_angle_sym_ll(axis, a, b, root, 0)`
    /// ([`axis_angle_sym_ll`]). Each other type gives the identity. O(1).
    fn ctf_t_make_axis_angle_symmetric(
        &self,
        axis: Id<GNode>,
        a: Id<GNode>,
        b: Id<GNode>,
        root: i32,
        root_108: i32,
    ) -> Transform2d {
        let mut t = Transform2d::IDENTITY;
        let globals = self.bond_globals();
        let (gx, ga, gb) = (self.bond_geometry(axis), self.bond_geometry(a), self.bond_geometry(b));
        match u32::try_from(self.geometry(a).kind.0).unwrap_or(u32::MAX) {
            0 | 2 => {
                // `t_make_axis_angle_sym_pp` reads the direction of the axis before the two positions. A point and a
                // circle record no read, thus the sequence of the recorded reads of the axis does not change.
                let (p, q) = (ga.value(&globals.view), gb.value(&globals.view));
                axis_angle_sym_pp(&gx, p, q, root_108, &mut t, &globals);
            }
            1 | 3 => axis_angle_sym_ll(&gx, &ga, &gb, root, &mut t, &globals),
            _ => {}
        }
        t
    }

    /// `DCM2_t_make_axis_centre_symmetric(axis, a, b, root, T)` (0xada770): the switch on the type of `a` (an unsigned
    /// compare). A line: `t_make_axis_centre_sym_ll` ([`axis_centre_sym_ll`]). A point, a circle, or an ellipse:
    /// `t_make_axis_centre_sym_pp` ([`axis_centre_sym_pp`]). Each other type gives the identity. The root has no
    /// reader. O(1).
    fn ctf_t_make_axis_centre_symmetric(&self, axis: Id<GNode>, a: Id<GNode>, b: Id<GNode>) -> Transform2d {
        let mut t = Transform2d::IDENTITY;
        let globals = self.bond_globals();
        let (gx, ga, gb) = (self.bond_geometry(axis), self.bond_geometry(a), self.bond_geometry(b));
        match u32::try_from(self.geometry(a).kind.0).unwrap_or(u32::MAX) {
            1 => axis_centre_sym_ll(&gx, &ga, &gb, &mut t, &globals),
            0 | 2 | 3 => axis_centre_sym_pp(&gx, &ga, &gb, &mut t, &globals.view),
            _ => {}
        }
        t
    }
}

/// The centre of an ellipse in the present view: geometry slot 55 (`ellipse_centre(true)`). O(1).
fn ellipse_centre(g: &BondGeometry, view: &ViewContext) -> Vec2 {
    g.ellipse_centre(view, true)
}

/// `t_make_axis_angle_sym_ll(axis, a, b, root, 0, T)` (0xadb1a0): T turns the axis onto the bisector of the lines `a`
/// and `b`. O(1).
///
/// The reads: the directions of the axis, `a`, and `b` (slot 172 with `(1, 1)`), the directions of `a` and `b` again
/// (u and w), and the positions of `a` and `b` (slot 169, p and q). With k = u × w and A, E of the manager globals:
///
/// 1. If |k| ≤ A (`comisd` with `jbe`, thus a NaN is parallel): the point is the intersection of the axis and `a`
///    (`DCM2_lines_intersect`) and the direction is (−u.y, u.x) if u % w ≤ A (`jbe`), else u. With no intersection,
///    the point is the position of the axis and the direction is u.
/// 2. Else the point is `p + ((q − p) × w / k)·u`, and the direction is `D3U_normalise(m)` with m = (u + w)·0.5. If
///    E > u.x² and E > w.x²: m.y = (u.x² − w.x²)·0.25 for u.y < 0 < w.y, and (w.x² − u.x²)·0.25 for w.y < 0 < u.y.
/// 3. A temporary line L (`DCM2_line` with the point and the direction) reflects the direction of `b`
///    (`DCM2_gm_reflect_dir`, which reads slot 52 of L). If `(A > r % v) + 1` is not the root, with v the first
///    direction of `a`, the direction becomes (d.y, −d.x). Then it is inverted if A > d % x, with x the direction of
///    the axis.
/// 4. T turns around the point with the sine `d × x` and the cosine `d % x` (`then_rotate` with L, A, and E).
fn axis_angle_sym_ll(
    axis: &BondGeometry,
    a: &BondGeometry,
    b: &BondGeometry,
    root: i32,
    t: &mut Transform2d,
    g: &crate::construct::bond::BondGlobals,
) {
    let view = g.view;
    let x = axis.direction(&view);
    let v = a.direction(&view);
    let w0 = b.direction(&view);
    let u = a.direction(&view);
    let w = b.direction(&view);
    let p = a.value(&view);
    let q = b.value(&view);
    let k = u.cross(w);
    let (point, direction) = if branch::jbe(k.abs(), g.angular) {
        match crate::construct::midstar::lines_intersect(axis, a, &view) {
            Some(point) => {
                // `operator-` of (u.y, −u.x): the second component is −(−u.x), which has the bits of u.x.
                let direction = if branch::jbe(u.dot(w), g.angular) {
                    Vec2::new(-u.y, u.x)
                } else {
                    u
                };
                (point, direction)
            }
            None => (axis.value(&view), u),
        }
    } else {
        let s = (q - p).cross(w) / k;
        let point = p + Vec2::new(s * u.x, s * u.y);
        let mut m = (u + w) * 0.5;
        let (u2, w2) = (u.x * u.x, w.x * w.x);
        if g.epsilon > u2 && g.epsilon > w2 {
            if 0.0 > u.y && w.y > 0.0 {
                m.y = (u2 - w2) * 0.25;
            } else if u.y > 0.0 && 0.0 > w.y {
                m.y = (w2 - u2) * 0.25;
            }
        }
        (point, normalise(m))
    };
    let line = BondGeometry::new(GeometryKind::LINE, GeometryValue::Line { point, direction });
    let reflected = reflect_dir(w0, line.line_direction(&view, true, true));
    let mut d = direction;
    if i32::from(g.angular > reflected.dot(v)) + 1 != root {
        d = Vec2::new(d.y, -d.x);
    }
    if g.angular > d.dot(x) {
        d = Vec2::new(-d.x, -d.y);
    }
    let cosine = d.dot(x);
    let sine = d.cross(x);
    t.then_rotate_composed(point, sine, cosine, g.linear, g.angular, g.epsilon);
}

/// `t_make_axis_centre_sym_ll(axis, a, b, T)` (0xada150): T moves the axis through the intersection of the lines `a`
/// and `b`, or through their middle point. O(1).
///
/// The reads: the directions of `a` and `b` (slot 172, u and w) and the positions of `a` and `b` (slot 169, p and q).
/// With k = u × w: if |k| > A (`comisd` with `jbe`, thus a NaN does not intersect), m = `p + ((q − p) × w / k)·u`.
/// Else if `a` is not perpendicular to the axis (`DCM2_geometries_perpendicular(axis, a, L, A)`), m = (p + q)·0.5.
/// Else T does not change. Then T gets the translation `m − DCM2_gm_projected_point(m, axis)`.
fn axis_centre_sym_ll(
    axis: &BondGeometry,
    a: &BondGeometry,
    b: &BondGeometry,
    t: &mut Transform2d,
    g: &crate::construct::bond::BondGlobals,
) {
    let view = g.view;
    let u = a.direction(&view);
    let w = b.direction(&view);
    let p = a.value(&view);
    let q = b.value(&view);
    let k = u.cross(w);
    let m = if branch::jbe(k.abs(), g.angular) {
        if crate::system::failure::rig::geometries_perpendicular(axis, a, g.angular, &view) {
            return;
        }
        (p + q) * 0.5
    } else {
        let s = (q - p).cross(w) / k;
        p + Vec2::new(s * u.x, s * u.y)
    };
    let projected = gm_projected_point(m, axis, &view).0;
    t.then_translate(m - projected);
}

/// `t_make_axis_centre_sym_pp(axis, a, b, T)` (0xada080): T moves the axis through the middle m = (p + q)·0.5 of the
/// positions of `a` and `b` (slot 169, in this sequence): the translation `m − DCM2_gm_projected_point(m, axis)`.
/// O(1).
fn axis_centre_sym_pp(
    axis: &BondGeometry,
    a: &BondGeometry,
    b: &BondGeometry,
    t: &mut Transform2d,
    view: &ViewContext,
) {
    let (p, q) = (a.value(view), b.value(view));
    let m = (p + q) * 0.5;
    let projected = gm_projected_point(m, axis, view).0;
    t.then_translate(m - projected);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::view::ApplyState;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    /// The points 1 at `p1` and 2 at `p2`, the line 3 through `axis` with the direction `direction`, and a SYMMETRIC
    /// d node of the three with its symmetry star (`prepare_for_resolve`), in the apply state 1 of the analysis. The
    /// result is the system, the three g nodes, and the three star d nodes (on 1, on 2, and on the axis).
    fn symmetric_points(
        p1: [f64; 2],
        p2: [f64; 2],
        axis: [f64; 2],
        direction: [f64; 2],
    ) -> (System<TestApp>, [Id<GNode>; 3], [Id<DNode>; 3]) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point(p1));
        s.app.shapes.insert(2, Shape::Point(p2));
        s.app.shapes.insert(3, Shape::Line(axis, direction));
        s.app.dimensions.insert(10, (DType::Symmetric, 0.0));
        let g = [1, 2, 3].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"));
        let d = s
            .add_d3(AppPtr::from_addr(10), g[0], g[1], g[2])
            .expect("two points and an axis");
        s.prepare_symmetric_for_resolve(d, true);
        let star = s.d_nodes[d].star.expect("the SYMMETRIC d node has its star");
        s.globals.apply_state = ApplyState(1);
        let ds = s.star_d_nodes(star);
        (s, g, ds)
    }

    /// The position of the geometry of `g` in the present view.
    fn position(s: &System<TestApp>, g: Id<GNode>) -> Vec2 {
        s.bond_geometry(g).value(&s.bond_globals().view)
    }

    #[test]
    fn the_point_moves_onto_the_reflection_of_its_fixed_partner_and_uses_the_two_components() {
        let (mut s, [a, b, axis], ds) = symmetric_points([0.5, 1.0], [1.0, -1.5], [0.0, 0.0], [1.0, 0.0]);
        s.g_nodes[b].number = 1;
        s.g_nodes[axis].number = 1;
        assert_eq!(s.ctf_analyse_symmetry(a, ds[0], &[a]), BondResult::Solved);
        assert_eq!(position(&s, a), Vec2::new(1.0, 1.5));
        assert_eq!(
            s.g_nodes[a].number, 2,
            "the equivalences of the CONCENTRIC give the centre"
        );
        assert_eq!(
            ds.map(|x| s.d_nodes[x].number),
            [6, 6, 6],
            "the angle and the centre are used"
        );
        assert!(s.ctf_is_all_used(ds[0]));
        // The two components are used: a second analysis does nothing.
        assert_eq!(s.ctf_analyse_symmetry(a, ds[0], &[a]), BondResult::Nothing);
    }

    #[test]
    fn a_partner_with_no_component_gives_nothing() {
        let (mut s, [a, _, axis], ds) = symmetric_points([0.5, 1.0], [1.0, -1.5], [0.0, 0.0], [1.0, 0.0]);
        s.g_nodes[axis].number = 1;
        assert_eq!(s.ctf_analyse_symmetry(a, ds[0], &[a]), BondResult::Nothing);
        assert_eq!(position(&s, a), Vec2::new(0.5, 1.0));
    }

    #[test]
    fn two_fixed_mirror_points_prune_the_open_components() {
        let (mut s, [a, b, axis], ds) = symmetric_points([0.5, 1.0], [0.5, -1.0], [0.0, 0.0], [1.0, 0.0]);
        for g in [a, b, axis] {
            s.g_nodes[g].number = 1;
        }
        let result = |s: &mut System<TestApp>, used: i32| {
            for x in ds {
                s.d_nodes[x].number = used;
            }
            s.ctf_analyse_symmetry(a, ds[0], &[a])
        };
        assert_eq!(result(&mut s, 0), BondResult::Prune);
        assert_eq!(result(&mut s, ANGLE_USED), BondResult::CentreComponent);
        assert_eq!(result(&mut s, CENTRE_USED), BondResult::AngleComponent);
        assert_eq!(result(&mut s, ANGLE_USED | CENTRE_USED), BondResult::Nothing);
    }

    #[test]
    fn two_fixed_points_that_are_not_mirrors_are_inconsistent() {
        let (mut s, [a, b, axis], ds) = symmetric_points([0.5, 1.0], [0.5, -2.0], [0.0, 0.0], [1.0, 0.0]);
        for g in [a, b, axis] {
            s.g_nodes[g].number = 1;
        }
        assert_eq!(s.ctf_analyse_symmetry(a, ds[0], &[a]), BondResult::Inconsistent);
    }

    #[test]
    fn the_axis_of_two_fixed_points_moves_onto_their_bisector() {
        let (mut s, [a, b, axis], ds) = symmetric_points([0.0, 1.0], [0.0, -1.0], [0.0, 0.5], [1.0, 0.25]);
        s.g_nodes[a].number = 3;
        s.g_nodes[b].number = 3;
        assert_eq!(s.ctf_analyse_axis_symmetry(axis, ds[2], &[axis]), BondResult::Solved);
        assert_eq!(
            s.g_nodes[axis].number,
            4 | 64,
            "the direction and the full position of the line"
        );
        assert_eq!(ds.map(|x| s.d_nodes[x].number), [6, 6, 6]);
        assert!(s.ctf_geometries_angle_symmetric(a, b, axis));
        assert!(s.ctf_geometries_centre_symmetric(a, b, axis));
        // With all the components fixed, the satisfied star gives the prune.
        s.g_nodes[axis].number = 1;
        for x in ds {
            s.d_nodes[x].number = 0;
        }
        assert_eq!(s.ctf_analyse_axis_symmetry(axis, ds[2], &[axis]), BondResult::Prune);
    }

    #[test]
    fn the_centre_prune_keeps_the_angle_component_and_decreases_the_rows() {
        let (mut s, _, ds) = symmetric_points([0.5, 1.0], [0.5, -1.0], [0.0, 0.0], [1.0, 0.0]);
        let rows = ds.map(|x| s.d_nodes[x].rows);
        assert!(s.ctf_prune_non_angle_component(ds[0]));
        let rigid = s.ctf_rigid_star_of(ds[0]);
        assert!(rigid.active_angle() && !rigid.active_centre());
        assert_eq!(ds.map(|x| s.d_nodes[x].rows), rows.map(|r| r - 1));
        assert!(
            !s.ctf_prune_non_angle_component(ds[0]),
            "the component 2 has no centre to prune"
        );
    }

    #[test]
    fn the_rigid_components_of_an_ellipse_are_its_centre_and_its_direction() {
        let (mut s, [a, _, axis], _) = symmetric_points([0.5, 1.0], [0.5, -1.0], [0.0, 0.0], [1.0, 0.0]);
        s.g_nodes[a].number = 2;
        assert!(s.ctf_all_rigid_components_fixed(a));
        s.g_nodes[axis].number = 68;
        assert!(s.ctf_all_rigid_components_fixed(axis));
        s.g_nodes[axis].number = 4;
        assert!(!s.ctf_all_rigid_components_fixed(axis));
    }
}
