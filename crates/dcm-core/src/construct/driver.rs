//! The drivers of the geometry solver: `DCM2_geometry_solver::compute()` (0x590e60), `compute(T)` (0x590cc0), and
//! `root()` (0x58def0) (notes sections 54, 102, and 105).
//!
//! A driver selects the table of the count of bonds (+1640). The tables of one bond and of two rigid bonds are in
//! [`super::dispatch`]. The circle, ellipse, and variable-circle tables of other tasks stop with the name of their
//! function.

use super::dispatch::{GeometrySolver, SolverGeometry};
use crate::model::kinds::GeometryKind;
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;

/// Stop for a table of the solver that this port does not have yet.
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

impl GeometrySolver<'_> {
    /// The type of the geometry of the solver (+1672), or `None` for a null pointer.
    ///
    /// [`SolverGeometry::Moving`] reads the type of the geometry that moves in bond 0.
    pub(super) fn geometry_kind(&self) -> Option<GeometryKind> {
        match &self.geometry {
            SolverGeometry::None => None,
            SolverGeometry::Moving => self.bonds.first().and_then(|b| b.moving).map(|g| g.kind),
            SolverGeometry::Other(g) => Some(g.kind),
        }
    }

    /// Construct into a new identity transform and apply it to the geometry of the solver:
    /// `DCM2_geometry_solver::compute()` (0x590e60).
    ///
    /// The code clears the byte +1692 (the port does not keep it), and selects the table by the count of bonds:
    ///
    /// | Count | Table |
    /// |---|---|
    /// | 1 | `compute_from_one(T)` |
    /// | 2 | `compute_from_two(T)` (0x58ff30): the steps of `compute(T)` for two bonds ([`Self::compute`]) |
    /// | 3 | a variable circle (type 2): `variable_circle_compute_from_three`, 0 if the three bytes +129 are set. An ellipse (type 3): `ellipse_compute_from_three`. Else 0 |
    /// | 4 | an ellipse: `ellipse_compute_from_four`. Else 0 |
    /// | other | 0 |
    ///
    /// If the byte +1656 is set and the result is not 0, the code applies T to the geometry (geometry slot 38 with
    /// `false`). At the end, it deletes the preferred centre (+1680). The constructor `(int, DCM2_geometry *)`
    /// writes +1656 = 0. Thus T goes to the geometry only through the constructions that write the geometry
    /// themselves, for example two coincident points.
    ///
    /// # Panics
    ///
    /// For the tables of other tasks, and if +1656 is set and the solver has no geometry.
    pub fn compute_geometry(&mut self) -> TStatus {
        let mut t = Transform2d::IDENTITY;
        let status = match self.bonds.len() {
            1 => self.compute_from_one(&mut t),
            2 => self.compute_from_two(&mut t),
            3 => match self.geometry_kind() {
                Some(GeometryKind::CIRCLE) => {
                    if self.bonds[..3].iter().all(|b| b.to_centre) {
                        TStatus::Failed
                    } else {
                        self.variable_circle_compute_from_three(&mut t)
                    }
                }
                Some(GeometryKind::ELLIPSE) => self.ellipse_compute_from_three(&mut t),
                _ => TStatus::Failed,
            },
            4 if self.geometry_kind() == Some(GeometryKind::ELLIPSE) => {
                not_ported("ellipse_compute_from_four", 0x58_f970, "B.3")
            }
            _ => TStatus::Failed,
        };
        if self.apply && status != TStatus::Failed {
            self.apply_to_geometry(&t);
        }
        self.preferred_centre = None;
        status
    }

    /// Apply a transform to the geometry of the solver: geometry slot 38 with `false`.
    fn apply_to_geometry(&mut self, t: &Transform2d) {
        let view = *self.bonds[0].view();
        match &mut self.geometry {
            SolverGeometry::None => panic!("the solver applies a transform, but it has no geometry (+1672 is null)"),
            SolverGeometry::Moving => self.bonds[0]
                .moving
                .as_mut()
                .expect("the solver geometry is the geometry that moves, thus bond 0 has one")
                .apply_transform(t, &view),
            SolverGeometry::Other(g) => g.apply_transform(t, &view),
        }
    }

    /// Construct into the transform T: `DCM2_geometry_solver::compute(DCM2_transform_2d *T)` (0x590cc0).
    ///
    /// | Count | Table |
    /// |---|---|
    /// | 1 | `compute_from_one(T)` |
    /// | 2, no geometry | `compute_from_two_rigid(T, 0, 1)` |
    /// | 2, an ellipse | `ellipse_compute_from_two` |
    /// | 2, a circle | [`Self::variable_circle_compute_from_two`], unless +1656 is set, or the two bytes +129 are set, or a partner is a curve (alias 3) and the two counts +124 do not add to 3 |
    /// | 2, other geometries, and the circle cases that the last row excludes | if the byte +88 of bond 0 is set: bond 0 +64 := +72. Then, if the byte +88 of bond 1 is set: bond 1 +64 := +72 and `compute_from_two_rigid(T, 0, 1)`. Else 0 |
    /// | 3, 4 | as [`Self::compute_geometry`], into T |
    /// | other | 0 |
    ///
    /// # Panics
    ///
    /// For the tables of other tasks.
    pub fn compute(&mut self, t: &mut Transform2d) -> TStatus {
        match self.bonds.len() {
            1 => self.compute_from_one(t),
            2 => self.compute_from_two(t),
            3 => match self.geometry_kind() {
                Some(GeometryKind::CIRCLE) => {
                    if self.bonds[..3].iter().all(|b| b.to_centre) {
                        TStatus::Failed
                    } else {
                        self.variable_circle_compute_from_three(t)
                    }
                }
                Some(GeometryKind::ELLIPSE) => self.ellipse_compute_from_three(t),
                _ => TStatus::Failed,
            },
            4 if self.geometry_kind() == Some(GeometryKind::ELLIPSE) => {
                not_ported("ellipse_compute_from_four", 0x58_f970, "B.3")
            }
            _ => TStatus::Failed,
        }
    }

    /// The construction of two bonds into T: `DCM2_geometry_solver::compute_from_two(T)` (0x58ff30). `compute(T)`
    /// (0x590cc0) has the same steps inline for two bonds. O(1) plus the construction.
    ///
    /// | Geometry of the solver (+1672) | Table |
    /// |---|---|
    /// | none | `compute_from_two_rigid(T, 0, 1)` |
    /// | an ellipse | `ellipse_compute_from_two` |
    /// | a circle | [`Self::variable_circle_compute_from_two`], unless +1656 is set, or the two bytes +129 are set, or a partner is a curve (alias 3) and the two counts +124 do not add to 3 |
    /// | other geometries, and the circle cases that the last row excludes | [`Self::compute_values_then_two_rigid`] |
    ///
    /// # Panics
    ///
    /// For the tables of other tasks.
    fn compute_from_two(&mut self, t: &mut Transform2d) -> TStatus {
        let Some(kind) = self.geometry_kind() else {
            return self.compute_from_two_rigid(t, 0, 1);
        };
        if kind == GeometryKind::ELLIPSE {
            return self.ellipse_compute_from_two(t);
        }
        let (a, b) = (&self.bonds[0], &self.bonds[1]);
        let curve = GeometryKind(3);
        let excluded = self.apply
            || (a.to_centre && b.to_centre)
            || ((a.gm_alias_f() == curve || b.gm_alias_f() == curve)
                && a.n_constraints.wrapping_add(b.n_constraints) != 3);
        if kind == GeometryKind::CIRCLE && !excluded {
            return self.variable_circle_compute_from_two(t);
        }
        self.compute_values_then_two_rigid(t)
    }

    /// The tail of `compute(T)` for two bonds and a geometry (`LABEL_19` of 0x590cc0): the values of
    /// `effective_value` (+72) go to +64 of each bond, and only a bond with a valid value (+88) continues.
    fn compute_values_then_two_rigid(&mut self, t: &mut Transform2d) -> TStatus {
        if !self.bonds[0].value_valid {
            return TStatus::Failed;
        }
        self.bonds[0].value = self.bonds[0].effective_value;
        if !self.bonds[1].value_valid {
            return TStatus::Failed;
        }
        self.bonds[1].value = self.bonds[1].effective_value;
        self.compute_from_two_rigid(t, 0, 1)
    }

    /// The root of the bonds: `DCM2_geometry_solver::root()` (0x58def0).
    ///
    /// | Count | Root |
    /// |---|---|
    /// | 0 | 0 |
    /// | 1 | `root_from_one()` |
    /// | 2, +1656 set | no geometry: `root_from_two_rigid(0, 1)`. An ellipse: `ellipse_root_from_two`. Else `root_from_two_rigid(0, 1)` |
    /// | 2, +1656 clear | a circle: [`Self::variable_circle_root_from_two_non_rigid`]. An ellipse: `ellipse_root_from_two`. Else `root_from_two_rigid(0, 1)` |
    /// | 3 | a circle: `variable_circle_root_from_three`. An ellipse: `ellipse_root_from_three`. Else −1 |
    /// | other | −1 |
    ///
    /// The root functions write the roots into the copy of the dimension data in each bond. The caller writes
    /// the copies back to the d nodes.
    ///
    /// # Panics
    ///
    /// For two bonds with +1656 clear and no geometry: the original reads the type through a null pointer. Also
    /// for the root functions of other tasks.
    pub fn root(&mut self) -> i32 {
        match self.bonds.len() {
            0 => 0,
            1 => self.root_from_one(),
            2 => {
                let kind = self.geometry_kind();
                if !self.apply {
                    match kind {
                        None => panic!("root() of two bonds with +1656 clear reads the type of a null geometry"),
                        Some(GeometryKind::CIRCLE) => return self.variable_circle_root_from_two_non_rigid(),
                        _ => {}
                    }
                }
                if kind == Some(GeometryKind::ELLIPSE) {
                    return self.ellipse_root_from_two();
                }
                self.root_from_two_rigid(0, 1)
            }
            3 => match self.geometry_kind() {
                Some(GeometryKind::CIRCLE) => self.variable_circle_root_from_three(),
                Some(GeometryKind::ELLIPSE) => self.ellipse_root_from_three(),
                _ => -1,
            },
            _ => -1,
        }
    }

    /// The construction of an ellipse with three bonds into T: `DCM2_geometry_solver::ellipse_compute_from_three(T)`
    /// (0x58f690). O(k) in the iterations of the solve.
    ///
    /// With c1, c2, and c3 the classes of the three bonds (`classify_type`) and k = c3 + 8·(c2 + 8·c1), the cases 12,
    /// 33, 68, 96, 257, and 264 have one bond of each of the classes 4 (a CONCENTRIC), 0 (a DISTANCE), and 1 (an
    /// angle). With m the dword +224 of bond 0 and f the internal freedoms (+1660): m ≠ 0 and f & m ≠ 0 give
    /// `DCM2_t_e_conp_1dx_1a`, else f ≠ 3 gives `Failed`, else `DCM2_t_e_conp_1d_1a(CONCENTRIC, DISTANCE, angle, T)`
    /// ([`t_e_conp_1d_1a`](super::ellipse_scale::t_e_conp_1d_1a)). Each other k gives `Failed`.
    ///
    /// The port does not keep m: `DCM2_ellipse_set_g_g_g_compute` stops before the compute for an m that is not 0.
    ///
    /// # Panics
    ///
    /// For the panics of [`t_e_conp_1d_1a`](super::ellipse_scale::t_e_conp_1d_1a).
    fn ellipse_compute_from_three(&mut self, t: &mut Transform2d) -> TStatus {
        let classes = [0, 1, 2].map(|i| self.bonds[i].classify_type());
        if !matches!(
            classes[2] + 8 * (classes[1] + 8 * classes[0]),
            12 | 33 | 68 | 96 | 257 | 264
        ) {
            return TStatus::Failed;
        }
        if self.internal_freedoms != 3 {
            return TStatus::Failed;
        }
        let index = |class: i32| {
            classes
                .iter()
                .position(|&c| c == class)
                .expect("each case of the table has the three classes")
        };
        let (concentric, distance, angle) = (index(4), index(0), index(1));
        let mut b = self.bonds[distance];
        let status = super::ellipse_scale::t_e_conp_1d_1a(&self.bonds[concentric], &mut b, &self.bonds[angle], t);
        self.bonds[distance] = b;
        status
    }

    /// The root of an ellipse with three bonds: `DCM2_geometry_solver::ellipse_root_from_three()` (0x58daf0). O(1).
    ///
    /// With c1, c2, and c3 the classes of the three bonds (`classify_type`), a1, a2, and a3 the aliases of their
    /// partners (`gm_alias_f`), and k = c3 + 13·c2 + 169·c1: internal freedoms (+1660) other than 3 give −1. Else:
    ///
    /// | k | Root |
    /// |---|---|
    /// | 17 and 53 | 0. If a1 is an ellipse, the flag (+1648) becomes `false` |
    /// | 173 and 677 | 0. If a2 is an ellipse, the flag becomes `false` |
    /// | 221 and 689 | 0. If a3 is an ellipse, the flag becomes `false` |
    /// | other | −1 |
    fn ellipse_root_from_three(&mut self) -> i32 {
        let [c1, c2, c3] = [0, 1, 2].map(|i| self.bonds[i].classify_type());
        let aliases = [0, 1, 2].map(|i| self.bonds[i].gm_alias_f());
        if self.internal_freedoms != 3 {
            return -1;
        }
        let ellipse = match c3 + 13 * c2 + 169 * c1 {
            17 | 53 => aliases[0],
            173 | 677 => aliases[1],
            221 | 689 => aliases[2],
            _ => return -1,
        };
        if ellipse == GeometryKind::ELLIPSE
            && let Some(flag) = self.flag.as_mut()
        {
            *flag = false;
        }
        0
    }

    /// The construction of an ellipse with two bonds into T: `DCM2_geometry_solver::ellipse_compute_from_two(T)`
    /// (0x58f350). O(1), plus the constructions.
    ///
    /// With c1 and c2 the classes of the two bonds b0 and b1 (`classify_type`) and k = c2 + 13·c1:
    ///
    /// | k | Construction |
    /// |---|---|
    /// | 1 | `DCM2_t_1d_1a(b0, b1, T, null)` ([`t_1d_1a`](super::points_lines::two_bonds::t_1d_1a)) |
    /// | 13 | `DCM2_t_1d_1a(b1, b0, T, null)` |
    /// | 17 | `DCM2_t_pa_l_a(b0, T)` ([`t_pa_l_a`](super::line_curve::t_pa_l_a)), then the result of `DCM2_t_p_p_dd(b1, T)` ([`t_p_p_dd`](super::points_lines::t_p_p_dd)) |
    /// | 53 | `DCM2_t_pa_l_a(b1, T)`, then the result of `DCM2_t_p_p_dd(b0, T)` |
    /// | 18 | `DCM2_t_1gp_1a(b1, b0, T)` ([`t_1gp_1a`](super::pattern_star::t_1gp_1a)) |
    /// | 66 | `DCM2_t_1gp_1a(b0, b1, T)` |
    /// | 4, 52 | `DCM2_t_e_conp_1dx` or `DCM2_t_e_conp_1d`, by the dword +224 of the DISTANCE bond and the internal freedoms (+1660): [`Self::ellipse_concentric_distance`] |
    /// | 15, 27 | `DCM2_t_pa_l_a`, then `DCM2_t_make_centre_symmetric` |
    /// | 30, 54 | `DCM2_t_make_angle_symmetric`, then `DCM2_t_p_p_dd` |
    /// | 57, 69 | `DCM2_t_make_angle_cpatterned`, then `DCM2_t_p_p_dd` |
    /// | other | `Failed` (0) |
    ///
    /// A CONCENTRIC to a point partner and a PARALLEL to a line (the helpers of a dragged ellipse) give 17 or 53.
    ///
    /// # Panics
    ///
    /// For the cases 15, 27, 30, 54, 57, and 69 (task B.3), and for the panics of the constructions.
    fn ellipse_compute_from_two(&mut self, t: &mut Transform2d) -> TStatus {
        use super::line_curve::t_pa_l_a;
        use super::points_lines::t_p_p_dd;
        let k = self.bonds[1].classify_type() + 13 * self.bonds[0].classify_type();
        if k == 1 || k == 13 {
            let (b0, b1) = self.bonds.split_at_mut(1);
            let (d, a) = if k == 1 {
                (&mut b0[0], &b1[0])
            } else {
                (&mut b1[0], &b0[0])
            };
            return super::points_lines::two_bonds::t_1d_1a(d, a, t, None);
        }
        let (b0, b1) = (&self.bonds[0], &self.bonds[1]);
        match k {
            17 => {
                t_pa_l_a(b0, t);
                t_p_p_dd(b1, t)
            }
            53 => {
                t_pa_l_a(b1, t);
                t_p_p_dd(b0, t)
            }
            18 => super::pattern_star::t_1gp_1a(b1, b0, t),
            66 => super::pattern_star::t_1gp_1a(b0, b1, t),
            // The DISTANCE bond is bond 0 for the case 4 and bond 1 for the case 52.
            4 => self.ellipse_concentric_distance(1, 0, t),
            52 => self.ellipse_concentric_distance(0, 1, t),
            15 | 27 | 30 | 54 | 57 | 69 => {
                not_ported(&format!("the case {k} of ellipse_compute_from_two"), 0x58_f350, "B.3")
            }
            _ => TStatus::Failed,
        }
    }

    /// The cases 4 and 52 of `ellipse_compute_from_two` (0x58f350): the CONCENTRIC bond `concentric` and the DISTANCE
    /// bond `distance`. O(k) in the iterations of the solve.
    ///
    /// With m the dword +224 of the DISTANCE bond and f the internal freedoms (+1660): if m ≠ 0 and f & m ≠ 0,
    /// `DCM2_t_e_conp_1dx`. Else if f = 3, `DCM2_t_e_conp_1d` ([`t_e_conp_1d`](super::ellipse_scale::t_e_conp_1d)),
    /// else `Failed`. Only a bond with a line partner gets an m other than 0 (`ellipse_set_g_g_compute`), and the port
    /// does not keep m. Thus a line partner stops before the selection, and the other partners have m = 0.
    ///
    /// # Panics
    ///
    /// For a DISTANCE bond with a line partner (`DCM2_t_e_conp_1dx` with `t_er_l`, or `DCM2_t_e_conp_1d` with
    /// `t_e_l_scale`, task B.3), and for the panics of [`t_e_conp_1d`](super::ellipse_scale::t_e_conp_1d).
    fn ellipse_concentric_distance(&mut self, concentric: usize, distance: usize, t: &mut Transform2d) -> TStatus {
        if self.bonds[distance].gm_alias_f() == GeometryKind::LINE {
            not_ported(
                "DCM2_t_e_conp_1dx or DCM2_t_e_conp_1d of a line partner (the dword +224 of the bond)",
                0x58_f350,
                "B.3",
            );
        }
        if self.internal_freedoms != 3 {
            return TStatus::Failed;
        }
        let (first, second) = self.bonds.split_at_mut(1);
        let (a1, a2) = if concentric == 0 {
            (&first[0], &mut second[0])
        } else {
            (&second[0], &mut first[0])
        };
        super::ellipse_scale::t_e_conp_1d(a1, a2, t)
    }

    /// The root of an ellipse with two bonds: `DCM2_geometry_solver::ellipse_root_from_two()` (0x58ca90). O(1).
    ///
    /// With c1 and c2 the classes of the two bonds (`DCM2_bond_data::classify_type`, 0x2be3c0), a1 and a2 the
    /// aliases of their partners (`gm_alias_f`), and k = c2 + 13·c1:
    ///
    /// | k | Root |
    /// |---|---|
    /// | 1 and 4 | 0. If a1 is an ellipse, the flag (+1648) becomes `false` |
    /// | 13 | 0. If a2 is an ellipse, the flag becomes `false` |
    /// | 15 | −1 if bond 1 is an angle, else 0 |
    /// | 17, 18, 53, 57, 66, and 69 | 0 |
    /// | 27 | −1 if bond 0 is an angle, else 0 |
    /// | 30 | 0 if bond 0 is an angle, else −1 |
    /// | 52 | 0, and the flag becomes `false` |
    /// | 54 | 0 if bond 1 is an angle, else −1 |
    /// | other | −1 |
    ///
    /// The root writes no dimension data.
    fn ellipse_root_from_two(&mut self) -> i32 {
        let (c1, c2) = (self.bonds[0].classify_type(), self.bonds[1].classify_type());
        let (a1, a2) = (self.bonds[0].gm_alias_f(), self.bonds[1].gm_alias_f());
        let angle = |b: &super::bond::BondData<'_>| i32::from(b.angle());
        let k = c2 + 13 * c1;
        let clear_flag = |solver: &mut Self| {
            if let Some(flag) = solver.flag.as_mut() {
                *flag = false;
            }
        };
        match k {
            1 | 4 if a1 == GeometryKind::ELLIPSE => {
                clear_flag(self);
                0
            }
            13 if a2 == GeometryKind::ELLIPSE => {
                clear_flag(self);
                0
            }
            52 => {
                clear_flag(self);
                0
            }
            1 | 4 | 13 | 17 | 18 | 53 | 57 | 66 | 69 => 0,
            15 => -angle(&self.bonds[1]),
            27 => -angle(&self.bonds[0]),
            30 => angle(&self.bonds[0]) - 1,
            54 => angle(&self.bonds[1]) - 1,
            _ => -1,
        }
    }
}

#[cfg(test)]
mod tests {
    use d3u::geom::Vec2;

    use super::*;
    use crate::construct::bond::BondData;
    use crate::construct::bond::tests::globals;
    use crate::construct::geometry::BondGeometry;
    use crate::model::geometry::GeometryValue;

    fn point(x: f64, y: f64) -> BondGeometry<'static> {
        BondGeometry::new(
            GeometryKind::POINT,
            GeometryValue::Point {
                position: Vec2::new(x, y),
            },
        )
    }

    fn distance(moving: BondGeometry<'static>, fixed: BondGeometry<'static>, v: f64) -> BondData<'static> {
        BondData::new(Some(moving), Some(fixed), None, true, v, None, globals())
    }

    #[test]
    fn compute_with_one_bond_writes_t_and_not_the_geometry() {
        let mut s = GeometrySolver::new(vec![distance(point(3.0, 0.0), point(0.0, 0.0), 1.0)]);
        s.geometry = SolverGeometry::Moving;
        let mut t = Transform2d::IDENTITY;
        assert_eq!(s.compute(&mut t), TStatus::Exact);
        assert_eq!(t.translation(), Vec2::new(-2.0, 0.0));
        // +1656 is clear: compute() does not apply T, and the geometry keeps identity slots.
        assert_eq!(s.compute_geometry(), TStatus::Exact);
        assert_eq!(s.bonds[0].moving.map(|g| g.slots.slots[0]), Some(Transform2d::IDENTITY));
        // With +1656 set, the geometry gets T.
        s.apply = true;
        assert_eq!(s.compute_geometry(), TStatus::Exact);
        let slot = s.bonds[0].moving.map(|g| g.slots.slots[0].translation());
        assert_eq!(slot, Some(Vec2::new(-2.0, 0.0)));
    }

    #[test]
    fn the_counts_with_no_table_give_a_failure_or_the_root_minus_one() {
        let mut s = GeometrySolver::new(Vec::new());
        assert_eq!(s.root(), 0);
        let mut t = Transform2d::IDENTITY;
        assert_eq!(s.compute(&mut t), TStatus::Failed);
        assert_eq!(s.compute_geometry(), TStatus::Failed);
        let b = distance(point(3.0, 0.0), point(0.0, 0.0), 1.0);
        let mut s = GeometrySolver::new(vec![b, b, b]);
        assert_eq!(s.root(), -1);
        assert_eq!(s.compute(&mut t), TStatus::Failed);
    }

    #[test]
    fn the_root_of_one_bond_is_the_root_of_the_table() {
        let mut s = GeometrySolver::new(vec![distance(point(3.0, 0.0), point(0.0, 0.0), 1.0)]);
        assert_eq!(s.root(), s.clone().root_from_one());
    }
}
