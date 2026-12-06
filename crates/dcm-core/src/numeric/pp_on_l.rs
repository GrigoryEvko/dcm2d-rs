//! `DCM2_pp_on_l_row` (vtable 0xdeab20, constructor 0x6dab10): the row of a distance between two points that are
//! coincident with one line. `DCM2_subdiagram::d_node_row` (0xab1720, case 0) makes this row with
//! `pp_on_l_row` (0x85e260) (task N.3, part s).
//!
//! # The measurement (with `gdb`)
//!
//! In the drag of the step 85 of `c8_rectangle`, the distances 10 (points 1 and 2 on the line 5) and 11 (points 2
//! and 3 on the line 6) are `DCM2_pp_on_l_row` rows. All other rows are `DCM2_dimension_row` rows. The minimum
//! distance of the drag is a minimum (slot 976), thus it gets a dimension row.
//!
//! - The first `pp_on_l_row` of each new v record finds the common line, writes it into the v record (+80), and
//!   calls `DCM2_r_p_pl` in the state 11. The root after `DCM2_r_p_pl` is 2 for the two distances. A v record with
//!   the line at +80 makes the row with no root step.
//! - The constructor gets the byte +104 = 0 and the root +108 = −1.
//! - The residual is the distance along the line, not the distance between the two points. At the start of the
//!   first `solve_constraints` (n = 7, m = 7), the residual of the distance 10 is `3f747e0b7cc27800` and the
//!   residual of the distance 11 is `bfa2ec35d2597d60`. The sum of squares is `3f63157d4b3db93b`.
//!
//! The slots of the vtable 0xdeab20 that are not the slots of `DCM2_dimension_row` (0xde8f90):
//!
//! - 35 `write_derivative` (0x70b710) and 38 `write_residual` (0x71ae90): [`System::pp_on_l_write_derivative`] and
//!   [`System::pp_on_l_write_residual`].
//! - 48 `solved`: the base `DCM2_matrix_row::solved` (0x6cf380). It compares each residual with the first
//!   tolerance. `DCM2_dimension_row::solved` (0x6cf3e0) does the same for a d node that is not an angle, thus the
//!   port uses `row_solved` for the two classes.
//! - 79 `solve_constraints_row` (0x6d33b0): the same steps as `DCM2_dimension_row::solve_constraints_row` (0x6d3330)
//!   for the d nodes of the port, thus the port uses `solve_constraints_row` for the two classes.
//! - 82 `my_dnode` (0x6e3280): the d node (+96), as the d node of a dimension row.
//! - 51 `set_overdefined` (0x6d3ea0): [`System::pp_on_l_set_overdefined`] stops with a panic.
//! - 36 and 37 (the second derivatives of `minimise`), 39, 46, 49, 52, 53, 55, 56, 59, 71, 73, and 75: the port has no
//!   call of these slots.

use std::collections::HashSet;

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::subdiagram::Subdiagram;
use crate::measure::derivative::{GeometryDerivatives, NumericGeometry, zero_derivatives};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::view::{ViewModelMode, view_state};
use crate::system::System;
use crate::system::equal_distance::EqualLink;
use crate::system::nodes::{Bond, DNode, GNode};

/// The type bits of the nodes that are not a geometry (0xA703800): `DCM2_g_node::creation_number` (0x5e5290) asks
/// slot 2480 for such a node.
const NOT_GEOMETRY_BITS: u32 = 0x0A70_3800;

/// The type of a symmetry star bond (40) and of a pattern star bond (42) of `find_constraint_repeated` (0xaa40d0).
const STAR_TYPES: [ConstraintKind; 2] = [ConstraintKind(40), ConstraintKind(42)];

/// The fields +72 to +108 of a `DCM2_pp_on_l_row`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct PpOnL {
    /// The first point (+72): the g node of the first bond of the d node
    pub p1: Id<GNode>,
    /// The second point (+80): the g node of the other bond
    pub p2: Id<GNode>,
    /// The common line (+88)
    pub line: Id<GNode>,
    /// The byte +104: `true` if a last-chance subdiagram gave the root +108
    pub last_chance: bool,
    /// The root +108: −1 without a last-chance subdiagram
    pub root: i32,
}

/// `DCM2_derivatives::dm_ppd_on_l_residual(g1, g2, line, data, root)` (0x3e3c00): the distance of the two points
/// along the line. O(1).
///
/// The value is `(p1 − p2) · d` with `d` the direction of the line (slot 416 with `(true, true)`). The root 2 changes
/// the sign, and the flag [`crate::model::dimension::flags::NEGATE_POINT_DISTANCE`] (+122 bit 0) changes it again.
#[must_use]
pub fn dm_ppd_on_l_residual(p1: Vec2, p2: Vec2, d: Vec2, root: i32, negate: bool) -> f64 {
    let mut r = (p1 - p2).dot(d);
    if root == 2 {
        r = -r;
    }
    if negate { -r } else { r }
}

/// `DCM2_derivatives::dm_ppd_on_l_derivatives(ng1, ng2, ng3, data)` (0x3e3770): the derivatives of the two points
/// and of the line. O(1).
///
/// 1. `zero_derivatives(L, A)` of the three geometries, with L and A of the manager globals of the first point.
/// 2. The signs `(s1, s2)` are `(1, −1)` for the root 1 (`root(1)`), else `(−1, 1)`. The flag
///    [`crate::model::dimension::flags::NEGATE_POINT_DISTANCE`] swaps them.
/// 3. With the direction `d` of the line: the first point gets `(d.x·s1, s1·d.y)`, and the second point gets
///    `(d.x·s2, s2·d.y)`.
/// 4. The line gets 0 for its offset. For its rotation it gets `((s2·v) · (d.y, −d.x)) / L_g`, with `v = p1 − p2`
///    and the angle scale `L_g` (+40) of the line.
#[must_use]
pub fn dm_ppd_on_l_derivatives(
    g: [&NumericGeometry; 3],
    [p1, p2, d]: [Vec2; 3],
    root: i32,
    negate: bool,
    linear: f64,
    angular: f64,
) -> [GeometryDerivatives; 3] {
    let mut result = g.map(|g| zero_derivatives(g, linear, angular));
    let (mut s1, mut s2) = if root == 1 { (1, -1) } else { (-1, 1) };
    if negate {
        core::mem::swap(&mut s1, &mut s2);
    }
    let (s1, s2) = (f64::from(s1), f64::from(s2));
    result[0].values[0] = d.x * s1;
    result[0].values[1] = s1 * d.y;
    result[1].values[0] = d.x * s2;
    result[1].values[1] = s2 * d.y;
    let v = p1 - p2;
    let normal = Vec2::new(d.y, -d.x);
    let scaled = Vec2::new(s2 * v.x, s2 * v.y);
    result[2].values[0] = 0.0;
    result[2].values[1] = scaled.dot(normal) / g[2].angle_scale;
    result
}

impl<F: Application> System<F> {
    /// The test of case 0 of `DCM2_subdiagram::d_node_row` (0xab1720) before `pp_on_l_row`: a d node that is not a
    /// minimum (slot 976), not an offset (+296 bit 2), a DISTANCE (+236), with two point ends and one constraint
    /// (`n_constraints`, +248). O(1).
    #[must_use]
    pub fn pp_on_l_candidate(&self, d: Id<DNode>) -> bool {
        let node = &self.d_nodes[d];
        if self.is_a_minimum(d) || node.flags & 4 != 0 || node.kind != ConstraintKind::DISTANCE || node.rows != 1 {
            return false;
        }
        self.d_ends(d)
            .iter()
            .all(|&g| self.geometry(g).kind == GeometryKind::POINT)
    }

    /// `DCM2_subdiagram::pp_on_l_row(d, first, list)` (0x85e260) for the v record `j`: the fields of the new row, or
    /// `None` if the row is a `DCM2_dimension_row`. O(b1 · b2) in the coincident bonds of the two points.
    ///
    /// 1. The line at +80 of the v record gives the row with no other step, unless slot 56 (`set_roots`) is true.
    ///    The base `set_roots` is `diagnostic_mode`, and `DCM2_last_chance_subdiag::set_roots` (0x67d260) gives 1.
    /// 2. Else [`Self::find_common_coi_line`]. No line, or a line with no record (+296), gives `None`.
    /// 3. The v record gets the line at +80. In the state 11 (`DCM2_temp_view_model_mode` with the mode 0 and the
    ///    reference 1), [`Self::r_p_pl`] writes the root, and `set_root(root(1), g2 +138, 0)` writes it again. With
    ///    `is_last_chance` (slot 112, 1 for a last chance), the row gets the byte +104 = 1 and the root +108 =
    ///    `root(1)` before `DCM2_r_p_pl`. The destructor of the row writes that root back
    ///    ([`Self::delete_rows`]). Else the byte +104 is 0 and the root +108 is −1.
    ///
    /// # Panics
    ///
    /// For an r node record, and for the panics of [`Self::find_common_coi_line`].
    pub fn pp_on_l_row(&mut self, s: &mut Subdiagram, j: usize) -> Option<PpOnL> {
        let d = s.v[j].d_node("DCM2_subdiagram::pp_on_l_row (0x85e260)");
        let [p1, p2] = self.d_ends(d);
        let row = |line, last_chance, root| PpOnL {
            p1,
            p2,
            line,
            last_chance,
            root,
        };
        let set_roots = s.last_chance || s.diagnostic;
        if let Some(line) = s.v[j].common_line
            && !set_roots
        {
            return Some(row(line, false, -1));
        }
        let line = self.find_common_coi_line(s, p1, p2)?;
        s.record_of(line)?;
        s.v[j].common_line = Some(line);
        let old = self.globals.apply_state;
        self.globals.apply_state = view_state(ViewModelMode(0), old, false, 0);
        let (last_chance, old_root) = if s.last_chance {
            (true, self.d_nodes[d].data.root(1))
        } else {
            (false, -1)
        };
        self.r_p_pl(d, p1, p2, line);
        let root_writes = self.globals.root_writes;
        let data = &mut self.d_nodes[d].data;
        let root = data.root(1);
        data.set_root(root, root_writes, 0);
        self.globals.apply_state = old;
        Some(row(line, last_chance, old_root))
    }

    /// Delete the rows of `s` (the list +304): `DCM2_pp_on_l_row::~DCM2_pp_on_l_row` (0x6d8b10) of a row with the
    /// byte +104 writes its root +108 back into the data of its d node (`set_root(root, g2 +138, 0)`). The other row
    /// classes change no state of the system. O(r) in the rows.
    pub fn delete_rows(&mut self, s: &mut Subdiagram) {
        let root_writes = self.globals.root_writes;
        // The dependence rows of the list +344 (the destructor 0x6d8cb0 erases the children). `resolve` (0x75ea10),
        // `tidy_up` (0x75bd90), and the destructor of the subdiagram erase them before the next rows.
        s.dependence_rows.clear();
        // The inequality rows of the list +328 go with the other rows.
        s.inequality_rows.clear();
        // `tidy_up` (0x75bd90) deletes the rows of the list +304 from its head, then the rows of the list +320.
        let variable_rows = std::mem::take(&mut s.variable_rows);
        let variable_rows = variable_rows.into_iter().rev().filter_map(|row| match row {
            super::row_lists::VariableRow::Matrix(row) => Some(*row),
            super::row_lists::VariableRow::Equation { .. } => None,
        });
        let rows: Vec<_> = s.rows.drain(..).rev().chain(variable_rows).collect();
        for row in rows {
            if let Some(pp) = row.pp_on_l
                && pp.last_chance
            {
                let d = row.d_node("DCM2_pp_on_l_row::~DCM2_pp_on_l_row (0x6d8b10)");
                self.d_nodes[d].data.set_root(pp.root, root_writes, 0);
            }
        }
    }

    /// `DCM2_r_p_pl(g1, g2, line, data)` (0xb23bc0): the root of a distance along a line. O(1).
    ///
    /// With `v = p1 − p2` (slot 1352 with `true`) and the direction `d` of the line (slot 416 with `(true, true)`),
    /// the root is 2 if `−L > v · d`, else 1 (L of the manager globals of `g1`). `set_root(root, g2 +138, 0)` writes
    /// it into the two roots of the data.
    pub fn r_p_pl(&mut self, d: Id<DNode>, p1: Id<GNode>, p2: Id<GNode>, line: Id<GNode>) {
        let view = self.bond_globals().view;
        let direction = self.bond_geometry(line).line_direction(&view, true, true);
        let v = self.bond_geometry(p1).value(&view) - self.bond_geometry(p2).value(&view);
        let x = v.dot(direction);
        let root = if -self.globals.resolutions.linear > x { 2 } else { 1 };
        let root_writes = self.globals.root_writes;
        self.d_nodes[d].data.set_root(root, root_writes, 0);
    }

    /// `DCM2_subdiagram::find_common_coi_line(a1, a2)` (0x85df90): a line of the subdiagram that is coincident with
    /// the two points. O(b1 · b2) in the coincident bonds of the two points.
    ///
    /// The bonds of each point come from [`Self::collect_coincidents_onto`], and each walk reads them from the top
    /// (the last push first).
    ///
    /// 1. For each bond of `a1` to a line (the type 1) with an identical record node L (`find_identical`): each bond
    ///    of `a2` whose other end has the identity class (+144 of `original`) of L, if more than 0, makes L a
    ///    candidate. So does a coincident of `a2` with L ([`Self::find_repeated_coincident`]). The candidate with
    ///    the largest creation number (slot 176) wins, and a tie keeps the first candidate.
    /// 2. With no candidate: the first bond of `a2` to a line with an identical record node L and a coincident of
    ///    `a1` with L gives L.
    ///
    /// # Panics
    ///
    /// For a copy geometry (`original`, slot 496), and for the panics of `find_identical` and
    /// [`Self::find_repeated_coincident`].
    #[must_use]
    pub fn find_common_coi_line(&self, s: &Subdiagram, a1: Id<GNode>, a2: Id<GNode>) -> Option<Id<GNode>> {
        let first = self.collect_coincidents_onto(s, a1);
        let second = self.collect_coincidents_onto(s, a2);
        let line_end = |h: Id<Bond>| {
            let other = self.bond_far_end(h);
            (self.geometry(other).kind == GeometryKind::LINE).then_some(other)
        };
        // v22 starts at −1, and `jle` keeps the first candidate of a tie.
        let (mut largest, mut best) = (-1, None);
        let mut consider = |identical: Id<GNode>| {
            let number = self.g_creation_number(identical);
            if number > largest {
                largest = number;
                best = Some(identical);
            }
        };
        for &h in first.iter().rev() {
            let Some(identical) = line_end(h).and_then(|line| self.find_identical(s, line)) else {
                continue;
            };
            for &h2 in second.iter().rev() {
                let class = self.original_class(self.bond_far_end(h2));
                if class > 0 && class == self.original_class(identical) {
                    consider(identical);
                }
            }
            if self.find_repeated_coincident(a2, identical) {
                consider(identical);
            }
        }
        if best.is_some() {
            return best;
        }
        second.iter().rev().find_map(|&h| {
            let identical = line_end(h).and_then(|line| self.find_identical(s, line))?;
            self.find_repeated_coincident(a1, identical).then_some(identical)
        })
    }

    /// `DCM2_subdiagram::find_repeated_constraint(a1, a2, COINCIDENT)` (0xaac540) with
    /// `find_constraint_repeated` (0xaa40d0): `true` if a COINCIDENT bond of `a1` goes to a node with the identity
    /// class (+144 of `original`) of `a2`, if more than 0. O(b) in the bonds of `a1`.
    ///
    /// The bonds come from `store_all_bonds(COINCIDENT)` ([`Self::store_all_bonds_of_kind`]). A bond whose d node
    /// `ignore` accepts does not count, nor does a pair of passive bonds (+52) without the bit 1 of +296. Then the
    /// walk goes through the stars ([`Self::constraint_repeated_walk`]). The new flag of the function stops a second
    /// walk of a node, and the second call of the original only clears it: that call makes no callback and its
    /// result is not read.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::constraint_repeated_walk`].
    #[must_use]
    pub fn find_repeated_coincident(&self, a1: Id<GNode>, a2: Id<GNode>) -> bool {
        self.constraint_repeated_walk(a1, a2, &mut HashSet::new())
    }

    /// The first call of `find_constraint_repeated(a1, a2, COINCIDENT, flag, false)` (0xaa40d0). `flagged` holds the
    /// nodes with the new flag. O(b) in the bonds of the nodes that the walk reaches.
    ///
    /// 1. A node `a1` with the flag gives `false`.
    /// 2. A COINCIDENT bond of `a1` (from the top) that counts, to a node with the identity class (+144 of
    ///    `original`) of `a2`, if more than 0, gives `true`. Then `a1` gets the flag.
    /// 3. For each star bond b of `a1` (the types 40 and 42, from the top) with the star partner P: the image I of
    ///    `a2` through b (`symmetric_to` or `patterned_to`) gives the walk on (P, I). A pattern star with no partner
    ///    is ignored.
    /// 4. For each star bond b of `a2` with the star partner P: if `a1` is its own image through b
    ///    (`self_symmetric` or `self_patterned`), the walk on (`a1`, P).
    ///
    /// The first walk that gives `true` gives the result.
    ///
    /// # Panics
    ///
    /// For a copy geometry with no split parent (`original`, slot 496), for a symmetry star bond with no star
    /// partner, and for the panics of the image functions.
    pub fn constraint_repeated_walk(&self, a1: Id<GNode>, a2: Id<GNode>, flagged: &mut HashSet<Id<GNode>>) -> bool {
        if flagged.contains(&a1) {
            return false;
        }
        let mut bonds = Vec::new();
        self.store_all_bonds_of_kind(a1, ConstraintKind::COINCIDENT, None, &mut bonds);
        // The original reads `original` of the far node, then of `a2`, for each bond that counts.
        let found = bonds.iter().rev().any(|&h| {
            let d = self.bonds[h].d_node;
            let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
            let passive = self.bonds[h].passive && self.bonds[pair].passive && self.d_nodes[d].flags & 2 == 0;
            !self.d_ignore(d) && !passive && {
                let far = self.original_class(self.bonds[pair].g_node);
                far > 0 && far == self.original_class(a2)
            }
        });
        if found {
            return true;
        }
        flagged.insert(a1);
        let stars = |g: Id<GNode>| {
            let mut stars = Vec::new();
            self.store_all_bonds_of_kinds(g, &STAR_TYPES, None, &mut stars);
            stars.reverse();
            stars
        };
        let partner_of = |b: Id<Bond>, partner: Option<Id<GNode>>| {
            partner.unwrap_or_else(|| {
                panic!(
                    "a symmetry star bond {b:?} with no star partner in find_constraint_repeated (0xaa40d0): the \
                     original reads the bonds of a null node"
                )
            })
        };
        for b in stars(a1) {
            let (star, partner) = self.star_and_partner(b);
            if self.star_kind(b) == STAR_TYPES[1].0 && partner.is_none() {
                continue;
            }
            if let Some(image) = self.star_image(b, star, partner, a2)
                && self.constraint_repeated_walk(partner_of(b, partner), image, flagged)
            {
                return true;
            }
        }
        for b in stars(a2) {
            let (star, partner) = self.star_and_partner(b);
            if self.star_kind(b) == STAR_TYPES[1].0 && partner.is_none() {
                continue;
            }
            if self.star_self_image(b, star, a1) && self.constraint_repeated_walk(a1, partner_of(b, partner), flagged) {
                return true;
            }
        }
        false
    }

    /// The identity class (+144) of `DCM2_g_node::original()` (slot 496, [`Self::split_original`]): the original of
    /// a split child, else the node itself. O(d) in the depth of the children.
    ///
    /// # Panics
    ///
    /// For a copy geometry that `split_original` does not take to a different node: slot 62 of a radius child is not
    /// in the port (task G.7).
    fn original_class(&self, g: Id<GNode>) -> i32 {
        let original = self.split_original(g);
        assert!(
            original != g || self.geometry(g).original.is_none(),
            "DCM2_g_node::original (slot 496) of a copy (find_common_coi_line, 0x85df90) with no split parent is not \
             in the slice"
        );
        self.g_nodes[original].identity_class
    }

    /// `DCM2_g_node::creation_number()` (slot 176, 0x5e5290): the creation number (+36) of the geometry of slot 160 of
    /// the geometry. O(1).
    ///
    /// Slot 160 of a geometry is `DCM2_geometry_freedom::geometry_freedom` (0x2741a0), which gives the geometry
    /// itself: `gdb` measured it for a copy geometry in the generated COMSOL model 14380. Thus a copy gives its own
    /// creation number. A node with a bit of 0xA703800 asks slot 310 (`variable_g`, slot 2480): a variable g node
    /// gives the creation number, and each other node gives 0, as `ctf_creation_number` of the constrained-to-fixed
    /// walk.
    pub(crate) fn g_creation_number(&self, g: Id<GNode>) -> i32 {
        let geometry = self.geometry(g);
        let node = &self.g_nodes[g];
        if geometry.type_bit & NOT_GEOMETRY_BITS == 0 || node.public_variable.is_some() || node.variable.is_some() {
            geometry.creation_number
        } else {
            0
        }
    }

    /// The other end of the bond `h`: the g node of the other bond (+64). O(1).
    fn bond_far_end(&self, h: Id<Bond>) -> Id<GNode> {
        let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
        self.bonds[pair].g_node
    }

    /// `DCM2_m_p_pl(p1, p2, line, data)` (0xb23c90) of the row: the measured distance of the two points along the
    /// line, which `DCM2_pp_on_l_row::measure_variable_g` (0x6d24d0) gives to the variable. O(1).
    ///
    /// With s = 1 if `root(1)` of the data is not 2, else s = −1: the value is `(s·(p1 − p2)) · d`, with d the
    /// direction of the line (slot 52 with `(true, true)`). The reads are in this order: the direction of the line,
    /// the second point, then the first point (slot 169, `value(true)`). The flag
    /// [`crate::model::dimension::flags::NEGATE_POINT_DISTANCE`] has no effect here.
    #[must_use]
    pub fn m_p_pl(&self, row: &super::process::MatrixRow, pp: &PpOnL) -> f64 {
        let d = row.d_node("DCM2_pp_on_l_row::measure_variable_g (0x6d24d0)");
        let sign = if self.d_nodes[d].data.root(1) == 2 { -1.0 } else { 1.0 };
        let view = self.bond_globals().view;
        let direction = self.bond_geometry(pp.line).line_direction(&view, true, true);
        let v2 = self.bond_geometry(pp.p2).value(&view);
        let v1 = self.bond_geometry(pp.p1).value(&view);
        let v = v1 - v2;
        Vec2::new(sign * v.x, sign * v.y).dot(direction)
    }

    /// `DCM2_pp_on_l_row::write_residual(r)` (slot 38, 0x71ae90): `r[row] = m − v`. O(1).
    ///
    /// m is [`dm_ppd_on_l_residual`] of the two points and the line in the present state, with `root(1)` of the data
    /// (slot 320). For an internal equal distance (`an_internal_equal_distance`: the type 0 and a handler +288), v is
    /// slot 377 (`size`) of the equal size of the d node (slot 274). Else v is the value of the data (slot 1360),
    /// because slot 656 (`defining`) of the d node is false.
    pub fn pp_on_l_write_residual(&self, row: &super::process::MatrixRow, pp: &PpOnL, r: &mut [f64]) {
        let d = row.d_node("DCM2_pp_on_l_row::write_residual (0x71ae90)");
        let node = &self.d_nodes[d];
        let target = match node.equal {
            Some(EqualLink::Handler { size, .. }) if node.kind == ConstraintKind::DISTANCE => {
                self.equal_scalar_size(size)
            }
            _ => node.data.value(),
        };
        let view = self.bond_globals().view;
        let direction = self.bond_geometry(pp.line).line_direction(&view, true, true);
        let [v1, v2] = [pp.p1, pp.p2].map(|g| self.bond_geometry(g).value(&view));
        let negate = node.data.flags & crate::model::dimension::flags::NEGATE_POINT_DISTANCE != 0;
        let m = dm_ppd_on_l_residual(v1, v2, direction, node.data.root(1), negate);
        let number = usize::try_from(row.numbers[0]).expect("the row has an active row number");
        r[number] = m - target;
    }

    /// `DCM2_pp_on_l_row::write_derivative(J, limits)` (slot 35, 0x70b710). O(k) in the freedoms of the three
    /// geometries.
    ///
    /// [`dm_ppd_on_l_derivatives`] of the numeric geometries of the two points and the line, then
    /// `write_derivative_terms` (0x708cb0) for the first point, the second point, and the line, in this order, at
    /// the first row number. Then `variable_g` and [`Self::write_variable_derivative`] (0x7098d0) at the same row,
    /// and last [`Self::write_equal_dist_and_angle_derivative`] (0x7099b0) of the d node.
    ///
    /// # Panics
    ///
    /// For a geometry in a numerical set (`convert_to_set_derivatives`).
    pub fn pp_on_l_write_derivative(
        &self,
        s: &Subdiagram,
        row: &super::process::MatrixRow,
        pp: &PpOnL,
        j: &mut dcm_matrix::Matrix,
        limits: &mut [f64],
    ) {
        let d = row.d_node("DCM2_pp_on_l_row::write_derivative (0x70b710)");
        let node = &self.d_nodes[d];
        let records = [pp.p1, pp.p2, pp.line].map(|g| {
            let record = Self::numeric_record(s, g).expect("each geometry of the row has a record");
            assert!(
                !(7..=10).contains(&self.geometry(record.node).kind.0),
                "convert_to_set_derivatives of DCM2_pp_on_l_row::write_derivative (0x70b710) is not in the slice"
            );
            record
        });
        let ng = records.map(|r| self.numeric_geometry(r));
        let position = |g: &NumericGeometry| match g.value {
            crate::model::geometry::GeometryValue::Point { position } => position,
            _ => panic!("the end of a DCM2_pp_on_l_row (0x70b710) is a point"),
        };
        let direction = match ng[2].value {
            crate::model::geometry::GeometryValue::Line { direction, .. } => direction,
            _ => panic!("the line of a DCM2_pp_on_l_row (0x70b710) is a line"),
        };
        let res = &self.globals.resolutions;
        let negate = node.data.flags & crate::model::dimension::flags::NEGATE_POINT_DISTANCE != 0;
        // `dm_ppd_on_l_derivatives` (0x3e3770, the decompiled line 71) reads slot 52 of the line first: a callback for
        // a part child.
        self.record_line_reads(pp.line, &[crate::system::no_cache::LineRead::Direction]);
        let derivatives = dm_ppd_on_l_derivatives(
            [&ng[0], &ng[1], &ng[2]],
            [position(&ng[0]), position(&ng[1]), direction],
            node.data.root(1),
            negate,
            res.linear,
            res.angular,
        );
        let number = usize::try_from(row.numbers[0]).expect("the row has an active row number");
        for (record, derivative) in records.iter().zip(&derivatives) {
            self.write_derivative_terms(s, record, number, derivative, j, limits);
        }
        self.write_variable_derivative(s, self.v_variable_g(row.d), number, j);
        self.write_equal_dist_and_angle_derivative(s, d, number, j);
    }

    /// `DCM2_pp_on_l_row::set_overdefined()` (slot 51, 0x6d3ea0) of the row of the d node `d`. O(b) in the
    /// COINCIDENT bonds of the concentric records.
    ///
    /// 1. The status 3 for the two ends and the d node, as `DCM2_dimension_row::set_overdefined` (0x6d60f0).
    /// 2. The COINCIDENT bonds onto the first point (+72, [`Self::collect_coincidents_onto`], from the top): the first
    ///    bond whose other node has the identity class (+144, more than 0) of the line (+88) gets the status 3 for
    ///    its d node and its two nodes. The other node and the two nodes are graph nodes (`DCM2_h_node::graph_node`:
    ///    the set of a member).
    /// 3. The same for the second point (+80), but the classes are those of `original` (slot 496) of the graph node
    ///    of the other node and of the line.
    ///
    /// # Panics
    ///
    /// For the panics of `original_class`.
    pub fn pp_on_l_set_overdefined(&mut self, s: &Subdiagram, d: Id<DNode>, pp: &PpOnL) {
        self.dimension_row_set_overdefined(s, d);
        let line = self.g_nodes[pp.line].identity_class;
        let first = self.collect_coincidents_onto(s, pp.p1).into_iter().rev().find(|&h| {
            let c = self.g_nodes[self.graph_node(self.bond_far_end(h))].identity_class;
            c > 0 && c == line
        });
        if let Some(h) = first {
            self.bond_set_overdefined(h);
        }
        let second = self.collect_coincidents_onto(s, pp.p2).into_iter().rev().find(|&h| {
            let c = self.original_class(self.graph_node(self.bond_far_end(h)));
            c > 0 && c == self.original_class(pp.line)
        });
        if let Some(h) = second {
            self.bond_set_overdefined(h);
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::numeric::subdiagram::tests::free_angle_lines;
    use crate::system::test_app::{Shape, TestApp};

    /// A vector from the bits of its two values.
    fn bits(x: u64, y: u64) -> Vec2 {
        Vec2::new(f64::from_bits(x), f64::from_bits(y))
    }

    /// The inputs of the port and the residuals of the original (measured with `gdb`) at the start of the first
    /// `solve_constraints` of the step 85 of `c8_rectangle`: the distance 10 (points 1 and 2 on the line 5) and the
    /// distance 11 (points 2 and 3 on the line 6), each with the root 2 and its jiggled value.
    #[test]
    fn the_residuals_of_the_two_distances_give_the_measured_bits() {
        let p2 = bits(0x4014_0a3d_70a3_d70a, 0x3f93_6ac1_2980_81f1);
        let p3 = bits(0x4013_e964_de7b_f6c6, 0x3fff_ca48_bc06_80f9);
        let line_5 = bits(0x3fef_ffd9_b247_1926, 0x3f78_c17f_4d07_c630);
        let line_6 = bits(0xbf78_c17f_4d07_c630, 0x3fef_ffd9_b247_1926);
        let distance_10 =
            dm_ppd_on_l_residual(Vec2::ZERO, p2, line_5, 2, false) - f64::from_bits(0x4014_0523_fbe3_367d);
        let distance_11 = dm_ppd_on_l_residual(p2, p3, line_6, 2, false) - f64::from_bits(0x4000_0a52_7ee9_02eb);
        assert_eq!(distance_10.to_bits(), 0x3f74_7e0b_7cc2_7800);
        assert_eq!(distance_11.to_bits(), 0xbfa2_ec35_d259_7d60);
        // The root 1 and the flag +122 each change the sign.
        let along = dm_ppd_on_l_residual(Vec2::ZERO, p2, line_5, 1, false);
        assert_eq!(along, -dm_ppd_on_l_residual(Vec2::ZERO, p2, line_5, 2, false));
        assert_eq!(along, dm_ppd_on_l_residual(Vec2::ZERO, p2, line_5, 2, true));
    }

    /// The root 2 gives the signs (−1, 1). The two points get ∓d, and the line gets 0 for its offset and the
    /// rotation term `((s2·(p1 − p2)) · (d.y, −d.x)) / L_g`. The flag +122 swaps the signs.
    #[test]
    fn the_derivatives_give_the_two_points_the_direction_and_the_line_its_rotation() {
        let point = |x: f64, y: f64| NumericGeometry {
            value: crate::model::geometry::GeometryValue::Point {
                position: Vec2::new(x, y),
            },
            fixed_radius: false,
            reference: Vec2::ZERO,
            angle_scale: 1.0,
            reversed: false,
        };
        let line = NumericGeometry {
            value: crate::model::geometry::GeometryValue::Line {
                point: Vec2::ZERO,
                direction: Vec2::new(0.6, 0.8),
            },
            angle_scale: 2.0,
            ..point(0.0, 0.0)
        };
        let (p1, p2, d) = (Vec2::new(1.0, 2.0), Vec2::new(4.0, 6.0), Vec2::new(0.6, 0.8));
        let g = [&point(1.0, 2.0), &point(4.0, 6.0), &line];
        let [a, b, l] = dm_ppd_on_l_derivatives(g, [p1, p2, d], 2, false, 1.0e-8, 1.0e-11);
        assert_eq!((a.values[0], a.values[1]), (-0.6, -0.8));
        assert_eq!((b.values[0], b.values[1]), (0.6, 0.8));
        // (p1 − p2) = (−3, −4), the normal (0.8, −0.6): (−3·0.8 + 4·0.6) / 2 = 0.
        assert_eq!(l.values[0], 0.0);
        assert_eq!(l.values[1], ((-3.0 * 0.8) + (4.0 * 0.6)) / 2.0);
        assert_eq!(l.step_limits[1], core::f64::consts::FRAC_PI_8 * 2.0);
        let [swapped, ..] = dm_ppd_on_l_derivatives(g, [p1, p2, d], 2, true, 1.0e-8, 1.0e-11);
        assert_eq!((swapped.values[0], swapped.values[1]), (0.6, 0.8));
    }

    /// The row of the distance 10 (the points 1 and 2 on the line 5) in the first Newton step of the first drag (step
    /// 87) of `c8_polygon`: the inputs of the port, the root 2, no flag +122, and the angle scale of the line 5.
    /// The original gives the same inputs (its outputs agree in bits).
    fn c8_polygon_row() -> ([NumericGeometry; 3], [Vec2; 3]) {
        let (p1, p2) = (Vec2::ZERO, bits(0x4018_0c49_ba5e_353f, 0x3f97_4ce7_cb67_0254));
        let d = bits(0x3fef_ffd9_b247_1926, 0x3f78_c17f_4d07_c55c);
        let ng = |value| NumericGeometry {
            value,
            fixed_radius: false,
            reference: Vec2::ZERO,
            angle_scale: f64::from_bits(0x3fee_8ec8_a4ae_acc4),
            reversed: false,
        };
        let point = |position| ng(crate::model::geometry::GeometryValue::Point { position });
        let line = ng(crate::model::geometry::GeometryValue::Line {
            point: Vec2::ZERO,
            direction: d,
        });
        ([point(p1), point(p2), line], [p1, p2, d])
    }

    /// The residual of the distance 10 of `c8_polygon`, measured with `gdb` at the store of
    /// `DCM2_pp_on_l_row::write_residual` (0x71af4d), with the target `DCM2_dimension_data::value` of the port.
    #[test]
    fn the_residual_of_the_pp_row_of_c8_polygon() {
        let (_, [p1, p2, d]) = c8_polygon_row();
        let r = dm_ppd_on_l_residual(p1, p2, d, 2, false) - f64::from_bits(0x4018_0631_7f58_9b5a);
        assert_eq!(r.to_bits(), 0x3f78_7dfc_a91b_1800);
    }

    /// The derivatives of the distance 10 of `c8_polygon`, measured with `gdb` at `write_derivative_terms`
    /// (0x708cb0), with the resolutions L and A of the manager globals (+88, +96) measured at 0x70a091.
    #[test]
    fn the_derivatives_of_the_pp_row_of_c8_polygon() {
        let (ng, vectors) = c8_polygon_row();
        let (linear, angular) = (
            f64::from_bits(0x3e45_798e_e230_8c3a),
            f64::from_bits(0x3da5_fd7f_e179_6496),
        );
        let [a, b, l] = dm_ppd_on_l_derivatives([&ng[0], &ng[1], &ng[2]], vectors, 2, false, linear, angular);
        let values = |v: &[f64]| v.iter().map(|x| x.to_bits()).collect::<Vec<_>>();
        assert_eq!(
            values(&a.values[..3]),
            [0xbfef_ffd9_b247_1926, 0xbf78_c17f_4d07_c55c, 0]
        );
        assert_eq!(
            values(&b.values[..3]),
            [0x3fef_ffd9_b247_1926, 0x3f78_c17f_4d07_c55c, 0]
        );
        assert_eq!(values(&l.values[..3]), [0, 0xbf8d_2103_9282_2984, 0]);
        assert_eq!(
            values(&l.step_limits[..2]),
            [0x408f_3fff_ffff_ffff, 0x3fd8_0000_0000_0000]
        );
    }

    /// The system, the subdiagram of the line 2, the nodes l1, l2, p3, and p4, and the d nodes.
    type Model = (System<TestApp>, Subdiagram, [Id<GNode>; 4], Vec<Id<DNode>>);

    /// The model of `free_angle_lines` after `init_numerics`: the distance 14 joins the two points 4 and 3, and the
    /// coincident 11 joins the point 3 to the line 2.
    fn model() -> Model {
        let (s, g, d) = free_angle_lines();
        let mut sub = Subdiagram::new(g[1], false);
        s.collect_members(&mut sub);
        s.estimate_size(&mut sub);
        s.init_numerics(&mut sub);
        (s, sub, g, d)
    }

    /// `DCM2_r_p_pl` gives the root 2 if `(p1 − p2) · d` is less than −L, else 1, and writes the two roots.
    #[test]
    fn r_p_pl_writes_the_root_of_the_side_along_the_line() {
        let (mut s, _, [_, l2, p3, p4], d) = model();
        // (p4 − p3) · d = (−1, −1) · (0.8, 0.6) = −1.4.
        s.r_p_pl(d[3], p4, p3, l2);
        assert_eq!(s.d_nodes[d[3]].data.roots, [2, 2]);
        s.r_p_pl(d[3], p3, p4, l2);
        assert_eq!(s.d_nodes[d[3]].data.roots, [1, 1]);
    }

    /// The distance 14 of two points is a candidate, and the distance 12 of a point and a line is not. The two points
    /// have no common line, thus `pp_on_l_row` gives a dimension row and does not change the root or the v record.
    /// With the identity classes, the coincident 11 of the point 3 goes to the class of the line 2.
    #[test]
    fn two_points_with_no_common_line_keep_the_dimension_row() {
        let (mut s, mut sub, [_, l2, p3, p4], d) = model();
        assert!(s.pp_on_l_candidate(d[3]));
        assert!(!s.pp_on_l_candidate(d[2]));
        assert!(!s.pp_on_l_candidate(d[1]));
        let j = sub
            .v
            .iter()
            .position(|v| v.node == crate::system::nodes::VNode::D(d[3]))
            .expect("the distance 14 has a v record");
        let roots = s.d_nodes[d[3]].data.roots;
        assert_eq!(s.find_common_coi_line(&sub, p4, p3), None);
        assert_eq!(s.pp_on_l_row(&mut sub, j), None);
        assert_eq!((s.d_nodes[d[3]].data.roots, sub.v[j].common_line), (roots, None));
        assert!(!s.find_repeated_coincident(p4, l2));
        s.g_nodes[l2].identity_class = 7;
        assert!(s.find_repeated_coincident(p3, l2));
        assert!(!s.find_repeated_coincident(p4, l2));
    }

    /// The points 1 and 2 are symmetric about the fixed line 3, and the point 2 is on the line 3. The point 1 has no
    /// COINCIDENT, but its SYMMETRY star bond takes the walk to (the point 2, the image of the line 3). The line 3 is
    /// its own image (the identity class of the axis), thus the COINCIDENT of the point 2 gives `true`.
    #[test]
    fn the_walk_goes_through_a_symmetry_star() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.extend([
            (1, Shape::Point([0.5, 1.0])),
            (2, Shape::Point([0.5, 0.0])),
            (3, Shape::Line([0.0, 0.0], [1.0, 0.0])),
        ]);
        s.app
            .dimensions
            .extend([(10, (DType::Coincident, 0.0)), (11, (DType::Symmetric, 0.0))]);
        let g: Vec<Id<GNode>> = (1..=3)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        s.add_d(AppPtr::from_addr(10), g[1], g[2]).expect("a coincident");
        let symmetric = s
            .add_d3(AppPtr::from_addr(11), g[0], g[1], g[2])
            .expect("two points and an axis");
        s.fix(g[2]);
        s.prepare_symmetric_for_resolve(symmetric, true);
        assert!(
            !s.find_repeated_coincident(g[0], g[2]),
            "the line has no identity class"
        );
        s.g_nodes[g[2]].identity_class = 3;
        assert!(s.find_repeated_coincident(g[1], g[2]), "the direct COINCIDENT");
        assert!(s.find_repeated_coincident(g[0], g[2]), "the walk through the star");
    }

    /// The distance 14 of the points 4 and 3 with the line 2 at +80 of its v record, after `process_for_resolve`:
    /// `pp_on_l_row` gives the row with no root step. On its row, the residual is the distance along the line 2
    /// minus 3.0, and the point 3 gets the direction of the line in J (the root 2 gives the signs (−1, 1)). The
    /// coincident 11 is a coincident onto the point 3.
    #[test]
    fn a_row_with_a_common_line_writes_the_residual_and_the_derivatives_along_the_line() {
        let (mut s, [_, l2, p3, p4], d) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        sub.params_374 = true;
        s.collect_members(&mut sub);
        s.estimate_size(&mut sub);
        assert!(s.process_for_resolve(&mut sub, false));
        let j = sub
            .v
            .iter()
            .position(|v| v.node == crate::system::nodes::VNode::D(d[3]))
            .expect("the distance 14 has a v record");
        s.r_p_pl(d[3], p4, p3, l2);
        sub.v[j].common_line = Some(l2);
        let pp = s.pp_on_l_row(&mut sub, j).expect("the line at +80 gives the row");
        assert_eq!(
            (pp.p1, pp.p2, pp.line, pp.last_chance, pp.root),
            (p4, p3, l2, false, -1)
        );
        assert_eq!(s.d_nodes[d[3]].data.roots, [2, 2]);
        let k = sub
            .rows
            .iter()
            .position(|row| row.v == j)
            .expect("the distance 14 has a row");
        sub.rows[k].pp_on_l = Some(pp);
        let number = usize::try_from(sub.rows[k].numbers[0]).expect("an active row");
        let side = usize::try_from(sub.side).expect("the side is not negative");
        let mut r = vec![0.0; side];
        let _ = s.residuals(&sub, &mut r);
        // (p4 − p3) · d = (−1, −1) · (0.8, 0.6) = −1.4, and the root 2 changes the sign.
        assert!((r[number] - (1.4 - 3.0)).abs() < 1.0e-12, "{}", r[number]);
        let mut jacobian = dcm_matrix::Matrix::zeros(side, side);
        let mut limits = vec![0.0; usize::try_from(sub.n).expect("n is not negative")];
        s.subdiagram_derivatives(&sub, &mut jacobian, &mut limits);
        let record = sub.g.iter().find(|x| x.node == p3).expect("the point 3 is a member");
        let entry = |c: usize| {
            let column = usize::try_from(record.columns[c]).expect("a free component");
            jacobian.get(number, column).expect("in J")
        };
        assert!((entry(0) - 0.8).abs() < 1.0e-12 && (entry(1) - 0.6).abs() < 1.0e-12);
        s.g_nodes[p3].classes[1] = 9;
        let onto = s.collect_coincidents_onto(&sub, p3);
        assert!(
            onto.iter()
                .any(|&h| s.bonds[h].d_node == d[1] && s.bonds[h].g_node == p3)
        );
        assert!(
            onto.iter()
                .all(|&h| s.d_nodes[s.bonds[h].d_node].kind == ConstraintKind::COINCIDENT)
        );
    }

    /// `set_overdefined` of the row of the distance 14 (the points 4 and 3 on the line 2): the distance gets the
    /// status 3. The COINCIDENT 11 onto the second point (3) goes to the class of the line, thus it also gets the
    /// status 3. Without the identity class of the line, the COINCIDENT keeps its status.
    #[test]
    fn set_overdefined_of_the_row_marks_the_coincident_onto_the_line() {
        let (mut s, sub, [_, l2, p3, p4], d) = model();
        let pp = PpOnL {
            p1: p4,
            p2: p3,
            line: l2,
            last_chance: false,
            root: -1,
        };
        let k = crate::system::edit::status_slot(s.globals.apply_state.0);
        let before = s.d_nodes[d[1]].s_status[k];
        assert_ne!(before, 3);
        s.pp_on_l_set_overdefined(&sub, d[3], &pp);
        assert_eq!((s.d_nodes[d[3]].s_status[k], s.d_nodes[d[1]].s_status[k]), (3, before));
        // The concentric class makes the point 3 its own concentric record for `collect_coincidents_onto`.
        s.g_nodes[p3].classes[1] = 9;
        s.g_nodes[l2].identity_class = 7;
        s.pp_on_l_set_overdefined(&sub, d[3], &pp);
        assert_eq!(s.d_nodes[d[1]].s_status[k], 3);
    }
}
