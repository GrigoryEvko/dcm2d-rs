//! `DCM2_subdiagram::shared_line_angle_freedoms(d)` (0xaba6c0): the test that selects the form of the derivatives of
//! a distance or a coincident between two lines in `dm_derivatives` (0x3f48e0).
//!
//! If the test gives `true`, the derivatives of the two lines have no rotation term. If it gives `false`, the
//! derivatives include the rotation of each line around its reference point.

use dcm_frustum::app::Application;

use super::children::Record;
use super::process::angle_component;
use super::subdiagram::{NumericG, Subdiagram};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::system::System;
use crate::system::nodes::DNode;

/// The type bits of a set geometry (0x4000380, the geometry +28).
const SET_TYPE_BITS: u32 = 0x0400_0380;

/// The column of one component of a record: `DCM2_numeric_g::comp(i)` (0x74d390). O(1).
///
/// The original gives the address of the column `i` if `0 <= i < count` (+48). Else it gives the address of the
/// column 0.
///
/// # Panics
///
/// If the record has no columns. The original then reads the memory at the null pointer +16.
fn comp(r: &NumericG, i: i32) -> i32 {
    let index = usize::try_from(i).ok().filter(|&i| i < r.columns.len()).unwrap_or(0);
    *r.columns
        .get(index)
        .expect("DCM2_numeric_g::comp (0x74d390) of a record with no columns is not in the slice")
}

impl<F: Application> System<F> {
    /// `DCM2_subdiagram::shared_line_angle_freedoms(d)` (0xaba6c0). O(m) in the records of the subdiagram, for the
    /// two `use_numericg` lookups.
    ///
    /// 1. If one end of `d` (the g node of the first bond and the g node of its pair) is not a line (the type +24 of
    ///    the geometry is not 1), the result is `true`.
    /// 2. `use_numericg` (0xab0670) gives the record of each end.
    /// 3. If the d node is not rigid (+232 bit 0), the g node (+128) of each record has none of the type bits
    ///    0x4000380, and the byte +380 of the subdiagram is 0, the result is `true`.
    /// 4. Else, the result is `true` only if the two records have the same column for the angle component
    ///    (`DCM2_numeric_g::comp`).
    ///
    /// The byte +380 of the subdiagram is 0 in the port. Only `DCM2_subdiagram::check_derivatives` (0x2d9f80) sets
    /// it, and that function sets it to 0 again before it returns.
    pub(crate) fn shared_line_angle_freedoms(&self, s: &Subdiagram, d: Id<DNode>) -> bool {
        let [g1, g2] = self.d_ends(d);
        let line = |g| self.geometry(g).kind == GeometryKind::LINE;
        if !line(g1) || !line(g2) {
            return true;
        }
        let record = |g| match self.use_numericg(s, g) {
            Record::Member(i) => &s.g[i],
            Record::Fixed(j) => &s.fixed[j],
        };
        let (r1, r2) = (record(g1), record(g2));
        let set = |r: &NumericG| self.geometry(r.node).type_bit & SET_TYPE_BITS != 0;
        if !self.d_nodes[d].rigid && !set(r1) && !set(r2) {
            return true;
        }
        let first = comp(r1, angle_component(self.geometry(g1).kind));
        comp(r2, angle_component(self.geometry(g2).kind)) == first
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::arena::Arena;
    use crate::model::kinds::ConstraintKind;
    use crate::numeric::subdiagram::tests::free_angle_lines;
    use crate::system::nodes::GNode;

    /// A record of a node of an empty arena.
    fn record() -> NumericG {
        NumericG::new(Arena::<GNode>::new().next_id())
    }

    #[test]
    fn comp_gives_the_column_or_the_column_0() {
        let mut r = record();
        r.columns = vec![4, 7];
        assert_eq!((comp(&r, 1), comp(&r, 2), comp(&r, -1)), (7, 4, 4));
    }

    #[test]
    #[should_panic(expected = "DCM2_numeric_g::comp (0x74d390) of a record with no columns")]
    fn comp_of_a_record_with_no_columns_stops_the_port() {
        comp(&record(), 1);
    }

    /// The derivatives of the distance 12 between the lines 5 and 7 of `c8_polygon` in the first `dynamic_evaluate`
    /// (step 87), measured with `gdb` at the call of `dm_derivatives` (0x70a091) and at `write_derivative_terms`
    /// (0x708cb0): the data root 2, the circle root 1, `shared_line_angle_freedoms` 1, no reversed line, L_g with the
    /// bits 0x3fee8ec8a4aeacc4, and the resolutions L, A, and 10ε of the manager globals (+88, +96, +104).
    #[test]
    fn the_shared_form_of_the_line_distance_of_c8_polygon() {
        use crate::measure::derivative::{DerivativeContext, DerivativeRow, NumericGeometry, dm_derivatives};
        use crate::measure::roots::CircleRoot;
        use crate::model::geometry::GeometryValue;
        use d3u::geom::Vec2;
        let line = |y: f64| NumericGeometry {
            value: GeometryValue::Line {
                point: Vec2::new(0.0, y),
                direction: Vec2::new(1.0, 0.0),
            },
            fixed_radius: false,
            reference: Vec2::new(0.0, y),
            angle_scale: f64::from_bits(0x3fee_8ec8_a4ae_acc4),
            reversed: false,
        };
        let row = DerivativeRow {
            kind: ConstraintKind::DISTANCE,
            data_root: 2,
            circle_root: CircleRoot(1),
            component: 0,
            shared_line_angle_freedoms: true,
            concentric: false,
            internal_equal_distance: false,
        };
        let ctx = DerivativeContext {
            linear: f64::from_bits(0x3e45_798e_e230_8c3a),
            angular: f64::from_bits(0x3da5_fd7f_e179_6496),
            zero: f64::from_bits(0x3ce4_0000_0000_0000),
            angle_scale: 1.0,
            g2_byte_104: false,
        };
        let [d5, d7] = dm_derivatives(&line(0.0), &line(2.0), &row, &ctx, None);
        let bits = |v: &[f64]| v.iter().map(|x| x.to_bits()).collect::<Vec<_>>();
        assert_eq!(bits(&d5.values[..3]), [0xbff0_0000_0000_0000, 0, 0]);
        assert_eq!(bits(&d7.values[..3]), [0x3ff0_0000_0000_0000, 0, 0]);
        for d in [d5, d7] {
            assert_eq!(
                bits(&d.step_limits[..3]),
                [0x408f_3fff_ffff_ffff, 0x3fd8_0000_0000_0000, 0x408f_3fff_ffff_ffff]
            );
        }
    }

    #[test]
    fn two_lines_share_the_angle_freedoms_unless_a_rigid_d_node_has_two_columns() {
        let (mut s, [l1, l2, ..], d) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        for r in sub.g.iter_mut().chain(sub.fixed.iter_mut()) {
            r.columns = if r.node == l1 { vec![-1, -1] } else { vec![0, 1] };
        }
        // The angle 10 joins the two lines. The coincident 11 joins the point 3 and the line 2.
        let (angle, coincident) = (d[0], d[1]);
        assert!(s.shared_line_angle_freedoms(&sub, angle));
        assert!(s.shared_line_angle_freedoms(&sub, coincident));
        s.d_nodes[angle].rigid = true;
        assert!(
            !s.shared_line_angle_freedoms(&sub, angle),
            "the column −1 of the line 1 is not the column 1"
        );
        for r in sub.g.iter_mut().chain(sub.fixed.iter_mut()) {
            r.columns = vec![2, 3];
        }
        assert!(
            s.shared_line_angle_freedoms(&sub, angle),
            "the two lines have the column 3"
        );
        s.d_nodes[angle].rigid = false;
        s.geometry_mut(l1).type_bit |= 0x80;
        for r in sub.g.iter_mut().filter(|r| r.node == l2) {
            r.columns = vec![2, 5];
        }
        assert!(
            !s.shared_line_angle_freedoms(&sub, angle),
            "a set type bit of the line 1 compares the columns"
        );
    }
}
