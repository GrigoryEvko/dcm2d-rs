//! The solve of a 2D pattern (task B.4, part t): the jiggle of the two values, the computes of the 2D pattern node
//! and of its star, and the outputs.

use dcm_frustum::app::Application;

use crate::compute::ComputeArgs;
use crate::construct::bond::BondData;
use crate::construct::geometry::BondGeometry;
use crate::model::arena::Id;
use crate::model::list::nodes_of;
use crate::model::view::ApplyState;
use crate::system::System;
use crate::system::edit::status_slot;
use crate::system::nodes::{Bond, GNode};
use crate::system::star::StarKind;

/// The public status `G_OVER_DEFINED` that slot 68 gives for a step r node with the internal status 2.
const G_OVER_DEFINED: i32 = 3;

/// The internal status `COMPUTED` (13) that slot 29 writes at the end of the two computes.
const COMPUTED: i32 = 13;
/// The r node type `PATTERN_2D_VALUE_1` (28): its value goes into the first value of the 2D pattern.
const PATTERN_2D_VALUE_1: i32 = 28;

impl<F: Application> System<F> {
    /// Slot 185 (`compute`) of a 2D pattern node or of a 2D pattern star, or `None` for a different node. O(r) in
    /// the radius bonds of the node.
    ///
    /// - A 2D pattern node: [`Self::pattern_2d_node_compute`] (0x7a9080).
    /// - A 2D pattern star: [`Self::pattern_2d_star_compute`] (0x7a5bc0).
    pub(crate) fn pattern_2d_compute(&mut self, g: Id<GNode>, args: &ComputeArgs) -> Option<bool> {
        if self.g_nodes[g].pattern_2d.is_some() {
            return Some(self.pattern_2d_node_compute(g, args));
        }
        let star = self.g_nodes[g].star.as_ref().map(|data| data.kind);
        (star == Some(StarKind::Pattern2d)).then(|| self.pattern_2d_star_compute(g))
    }

    /// `DCM2_patt2d_g_node::compute(args)` (slot 185, 0x7a9080). The result is `true`. O(r) in the radius bonds.
    ///
    /// The function does not test the status, the fixed state, or the root of the node.
    ///
    /// 1. With no intermediate node (+544): for each of the first c radius bonds (+176, c = the count +16 of the
    ///    list) from the head, slot 158 of the r node (`DCM2_r_node::effective_value(&t, &v)`, 0x93e070) gives the
    ///    type t (the dimension data +8) and the value v. The result of slot 158 is always 1. For t = 28,
    ///    `DCM2_geometry::then_offset_1(v − w1, false)` with w1 = slot 88 (`patt2d_value1(true)`). For a different
    ///    t, `then_offset_2(v − w2, false)` with w2 = slot 89 (`patt2d_value2(true)`).
    /// 2. With the incremental byte (+2) of the arguments, a test of the offsets and of the transforms of the two
    ///    references can call `mark_incremental`.
    /// 3. Slot 29 `set_status(13, 0)`.
    ///
    /// # Panics
    ///
    /// For an intermediate node (+544): the values of slot 86 of the two intermediate nodes go into the two
    /// offsets (task B.4). If `g` is not a 2D pattern node.
    pub fn pattern_2d_node_compute(&mut self, g: Id<GNode>, args: &ComputeArgs) -> bool {
        let data = self.g_nodes[g]
            .pattern_2d
            .as_deref()
            .copied()
            .unwrap_or_else(|| panic!("compute (0x7a9080) of the g node {g:?}, which is not a 2D pattern node"));
        assert!(
            data.intermediates[0].is_none(),
            "the intermediate nodes (+544) of DCM2_patt2d_g_node::compute (0x7a9080) come with task B.4"
        );
        if let Some(list) = self.g_nodes[g].radius_bonds {
            let count = usize::try_from(self.g_nodes[g].radius_bond_counts.0[0]).unwrap_or(0);
            let view = self.bond_globals().view;
            for h in nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
                .into_iter()
                .take(count)
            {
                let r = &self.r_nodes[self.radius_bonds[h].r_node];
                let (kind, value) = (r.kind.0, r.data.value());
                let [w1, w2] = self.bond_geometry(g).patt2d_values(&view, true);
                if kind == PATTERN_2D_VALUE_1 {
                    self.then_offset_1(g, value - w1);
                } else {
                    self.then_offset_2(g, value - w2);
                }
            }
        }
        if args.incremental {
            // The decompiled lines 85 thru 120: the transform of the node with an offset that is not zero to L (the
            // manager globals +88), or a transform of a reference (+528, +536) that is not the identity to E and the
            // incremental accuracy (the g2 globals +96), marks the node.
            let linear = self.globals.resolutions.linear;
            let (epsilon, accuracy) = (self.globals.resolutions.relative, self.globals.incremental_accuracy);
            let t = self.geometry_transform(g);
            let moved = !t.am_i_zero_offset_1(linear)
                || !t.am_i_zero_offset_2(linear)
                || data
                    .references
                    .iter()
                    .any(|&r| !self.geometry_transform(r).am_i_identity(epsilon, accuracy));
            if moved {
                self.mark_incremental(g);
            }
        }
        self.set_node_status(g, COMPUTED);
        true
    }

    /// `DCM2_patt2d_star::compute(args)` (slot 185, 0x7a5bc0): only slot 29 `set_status(13, 0)` of the star. The
    /// result is `true`. O(1).
    ///
    /// Slot 29 of the two classes is the base `DCM2_g_node::set_status` (0x930f20): the relocations at 0xe01378 and
    /// 0xe01f00.
    pub fn pattern_2d_star_compute(&mut self, star: Id<GNode>) -> bool {
        self.set_node_status(star, COMPUTED);
        true
    }

    /// The case 25 of `DCM2_underdef_g_status_calc::calculate()` (0xb60640, decompiled lines 432 to 481) with the
    /// byte a5 (+60) clear: the under-defined bits of a 2D pattern node. O(1).
    ///
    /// The function reads slot 91 (`patt2d_directions(&u1, &u2, true)`) and slot 87 (`patt2d_values(&v1, &v2, true)`)
    /// in the state `at`, then in the current state s0, and puts s0 back. With a the angular threshold (+48) and d the
    /// distance threshold (+40) of the calc object:
    ///
    /// - 8 if `|u1' × u1| > a`, then 32 more if `|u2' × u2| > a` (`D3U_vec2::operator*`, the cross product)
    /// - 512 more if `|v1' − v1| > d`, and 1024 more if `|v2' − v2| > d`.
    ///
    /// Each compare is `comisd` with `ja`, thus a NaN gives no bit.
    ///
    /// # Panics
    ///
    /// If `g` is not a 2D pattern node.
    pub(crate) fn pattern_2d_underdefined_calculate(&mut self, g: Id<GNode>, d: f64, a: f64, at: ApplyState) -> i32 {
        let read = |s: &Self| {
            let view = s.bond_globals().view;
            let geometry = s.bond_geometry(g);
            (geometry.patt2d_directions(), geometry.patt2d_values(&view, true))
        };
        let s0 = self.globals.apply_state;
        self.globals.apply_state = at;
        let ([u1_at, u2_at], [v1_at, v2_at]) = read(self);
        self.globals.apply_state = s0;
        let ([u1, u2], [v1, v2]) = read(self);
        let mut bits = if u1_at.cross(u1).abs() > a { 8 } else { 0 };
        if u2_at.cross(u2).abs() > a {
            bits += 32;
        }
        if (v1_at - v1).abs() > d {
            bits += 512;
        }
        if (v2_at - v2).abs() > d {
            bits += 1024;
        }
        bits
    }

    /// The case 26 (PATTERNED_2D) of `DCM2_d_node::satisfied` (slot 107, 0x40f150) for two points. The
    /// `DCM2_patt2d_ext_d_node` uses the base function (the relocation at 0xe00b78). O(1).
    ///
    /// The jump table at 0x40f29d sends the type 26 to 0x40ffdd. With g1 and g2 the geometries of the two ends and P the
    /// 2D pattern (slot 217, `patt2d_g_node`):
    ///
    /// 1. The multipliers m1 and m2 of slot 26 of the data (`patt2d_multipliers(g1, g2)`, 0x380950). Then slot 95
    ///    (the value of the d node), which the type 26 does not use.
    /// 2. p1 and p2 are slot 169 (`value(true)`) of g1 and g2. v1 and v2 are slot 87 of P, and u1 and u2 are slot 91.
    /// 3. The expected position is `(p1 + (m1·v1)·u1) + (m2·v2)·u2`: the disassembly makes `(m2·v2)·u2` first, and
    ///    `operator*(double, D3U_vec2)` (0xb5f240) multiplies the two components.
    /// 4. A point gives `L > length(expected − p2)` (`comisd` with `seta`), with L the linear resolution.
    /// 5. A line (0x411e8a) reads d1 and d2, slot 172 (`direction(true, true)`) of g1 and g2. With A the angular
    ///    resolution, `|d1 × d2| ≥ A` gives `false` (`comisd` with `jbe`, thus also a NaN). Else the result is
    ///    `L > |(expected − p2) × d2|` (`comisd` with `seta`). Each `×` is `D3U_vec2::operator*(D3U_vec2)`, the cross
    ///    product. Measured path in `x2_comsol_pattern` (step 801): the lines of the copies of the triangle.
    ///
    /// # Panics
    ///
    /// For g1 of the types 4 to 6 (`parametric_patt2d_satisfied`, 0x7a9580), for an offset node, and for a g1 that is
    /// not a point or a line (the circle and ellipse cases at 0x412091 and 0x410285): task B.4.
    #[must_use]
    pub fn patterned_2d_satisfied(&self, d: crate::model::arena::Id<crate::system::nodes::DNode>) -> bool {
        use crate::model::kinds::GeometryKind;
        let [g1, g2] = self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node);
        let pattern = self
            .patterned_2d_d(d)
            .unwrap_or_else(|| panic!("satisfied (0x40f150) of the type 26 needs a PATTERNED_2D d node, not {d:?}"))
            .pattern;
        let kind = self.geometry(g1).kind;
        assert!(
            kind == GeometryKind::POINT || kind == GeometryKind::LINE,
            "satisfied (0x40f150) of a PATTERNED_2D d node of the geometry type {} comes with task B.4",
            kind.0
        );
        let [m1, m2] = self.signed_pattern_2d_multipliers(d, g1, g2);
        let view = self.bond_globals().view;
        // As `quiet_geometry` of `satisfied.rs`: `satisfied_reads` records the reads of a part child in the sequence
        // of the original, thus the measure does not record them again.
        let quiet = |g| BondGeometry {
            frustum: None,
            ..self.bond_geometry(g)
        };
        let (p1, p2) = (quiet(g1).value(&view), quiet(g2).value(&view));
        let geometry = self.bond_geometry(pattern);
        let [v1, v2] = geometry.patt2d_values(&view, true);
        let [u1, u2] = geometry.patt2d_directions();
        let second = u2 * (f64::from(m2) * v2);
        let first = u1 * (f64::from(m1) * v1);
        let expected = (p1 + first) + second;
        let r = self.globals.resolutions;
        if kind == GeometryKind::POINT {
            return r.linear > (expected - p2).length();
        }
        let (d1, d2) = (quiet(g1).direction(&view), quiet(g2).direction(&view));
        if crate::branch::jbe(r.angular, d1.cross(d2).abs()) {
            return false;
        }
        r.linear > (expected - p2).cross(d2).abs()
    }

    /// The case 62 (PATT2D_INT, a star d node of a 2D pattern star) of `DCM2_d_node::satisfied(1, 0, 0)` (slot 107,
    /// 0x40f150, decompiled lines 1651 thru 1720). O(1).
    ///
    /// E is the PATTERNED_2D d node of the star (slot 215 of the d node, then slot 144 of the star g node, +560). The
    /// geometries are the ends g1 and g2 of E, and P is the 2D pattern of E (slot 217, `patt2d_g_node`, +312). With the
    /// multipliers of slot 26 of the data of E (`patt2d_multipliers(g1, g2)`) and slot 95 of the star d node (no
    /// effect), the function goes to the measure of the case 26 (LABEL_109). Thus the result is
    /// [`Self::patterned_2d_satisfied`] of E. All the star d nodes of one star give the same result.
    ///
    /// Before that, a slot 122 (`is_a_minimum`) that gives `true` gives `true`, as for each star d node.
    ///
    /// # Panics
    ///
    /// For a first end of the star d node of the types 4 to 6 or an offset node: the original then calls
    /// `DCM2_patt2d_ext_d_node::parametric_patt2d_satisfied` (0x7a9580) of E, which comes with task B.4. Also as
    /// [`Self::patterned_2d_satisfied`].
    #[must_use]
    pub fn patt2d_star_satisfied(&self, d: crate::model::arena::Id<crate::system::nodes::DNode>) -> bool {
        if self.is_a_minimum(d) {
            return true;
        }
        let star = self
            .pattern_2d_star_of_d(d)
            .unwrap_or_else(|| panic!("satisfied (0x40f150) of the type 62 needs a star d node of a 2D pattern star"));
        let e = self.g_nodes[star]
            .star
            .as_ref()
            .expect("a 2D pattern star has its data")
            .origin;
        let first = self.bonds[self.d_nodes[d].bonds[0]].g_node;
        let kind = self.geometry(first).kind.0;
        assert!(
            !matches!(kind, 4..=6 | 18..=21),
            "DCM2_patt2d_ext_d_node::parametric_patt2d_satisfied (0x7a9580) in satisfied (0x40f150) of a star d node \
             of the type 62 comes with task B.4"
        );
        self.patterned_2d_satisfied(e)
    }

    /// The measure m of a step r node of the type 28 or 29 in `DCM2_r_node::satisfied` (slot 107, 0x93fc50, decompiled
    /// lines 94 to 102): slot 87 (`patt2d_values(&v1, &v2, true)`) of the geometry of its g node gives v1 for the type
    /// 28 and v2 for the type 29. O(1).
    ///
    /// # Panics
    ///
    /// If the g node of `r` is not a 2D pattern node.
    #[must_use]
    pub fn pattern_2d_step_measure(&self, r: crate::model::arena::Id<crate::system::nodes::RNode>) -> f64 {
        let node = &self.r_nodes[r];
        let view = self.bond_globals().view;
        let [v1, v2] = self.bond_geometry(node.g_node).patt2d_values(&view, true);
        if node.kind.0 == PATTERN_2D_VALUE_1 { v1 } else { v2 }
    }

    /// `DCM2_patt2d_g_node::set_output_status(s)` (slot 68, 0x7a6110). O(r) in the radius bonds.
    ///
    /// For each of the first c radius bonds (+176, c = the count +16 of the list) from the head: if the internal
    /// status of the r node (`DCM2_s_node::status`, 0x9d6f90) is 2, s becomes `G_OVER_DEFINED` (3) and the loop
    /// stops. Then slot 34 of the node data (`DCM2_g_node_data::set_output_status(s)`, 0x5de500).
    pub(crate) fn pattern_2d_set_output_status(&mut self, g: Id<GNode>, s: i32) {
        let mut status = s;
        if let Some(list) = self.g_nodes[g].radius_bonds {
            let count = usize::try_from(self.g_nodes[g].radius_bond_counts.0[0]).unwrap_or(0);
            let k = status_slot(self.globals.apply_state.0);
            let over = nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
                .into_iter()
                .take(count)
                .any(|h| self.r_nodes[self.radius_bonds[h].r_node].s_status[k] == 2);
            if over {
                status = G_OVER_DEFINED;
            }
        }
        self.node_data_set_output_status(g, status);
    }

    /// `DCM2_star_d_node::load_into_bond(b, h, null, with_value)` (slot 326, 0x682c30) of a star d node of a 2D
    /// pattern star. The result is the bond data and `true`. O(1).
    ///
    /// The data of the bond is a copy of the data of the PATTERNED_2D d node: slot 298
    /// (`DCM2_patt2d_star_d_node::original_dimension_data`, 0x7ae700) takes the star of the second bond, slot 144 of
    /// the star, then the d node +560 and its slot 40. With T the third node (the 2D pattern node), A the first end
    /// (`gact_node`), and O the second end (`goth_node`):
    ///
    /// - The star d node of T: `DCM2_bond_data(T, A, O, data)`. The order (+40) is `true`.
    /// - The star d node of an end E: `DCM2_bond_data(E, partner(E), T, data)`, with slot 277 (`star_partner`) for
    ///   the partner. The order is `true` if E is A.
    ///
    /// Then the rows go to +124, slot 304 (`active_centre_component`) to +121, slot 303 (`active_angle_component`) to
    /// +122, 0 to +241, the type 62 to +92, and 0.0 to +64. Slot 132 of the star is the base
    /// `DCM2_g_node::symmetry_star` (0x277350), thus +242 does not change. With `with_value`, slot 156
    /// (`DCM2_patt2d_star_d_node::effective_value`, 0x7a5c40) gives the type 62, the value 0.0, and `true`.
    ///
    /// The port also writes [`crate::construct::bond::BondData::pattern_2d_multipliers`]: slot 26 of the copy of the
    /// data, `patt2d_multipliers(partner, E)`, which `DCM2_t_p_p_patt2d` (0x7b7e00) reads.
    ///
    /// # Panics
    ///
    /// If the d node of `h` is not a star d node of a 2D pattern star.
    #[must_use]
    pub fn load_pattern_2d_star_into_bond(&self, h: Id<Bond>, with_value: bool) -> (BondData<'_>, bool) {
        let _ = with_value;
        let d = self.bonds[h].d_node;
        let node = &self.d_nodes[d];
        let star = self
            .pattern_2d_star_of_d(d)
            .expect("the star loader (0x682c30) of a 2D pattern star d node needs a 2D pattern star");
        let origin = self.g_nodes[star]
            .star
            .as_ref()
            .expect("a star g node has its data")
            .origin;
        let (first, second, third) = (self.gact_node(star), self.goth_node(star), self.star_third_node(star));
        let mine = self.bonds[node.bonds[0]].g_node;
        let data = self.d_nodes[origin].data;
        let globals = self.bond_globals();
        let geometry = |g: Id<GNode>| Some(self.bond_geometry(g));
        let mut b = if third == mine {
            BondData::new(
                geometry(third),
                geometry(first),
                Some(data),
                true,
                0.0,
                geometry(second),
                globals,
            )
        } else {
            let partner = self
                .star_partner_of(star, mine)
                .expect("an end of a 2D pattern star has a partner (slot 277)");
            let mut b = BondData::new(
                geometry(mine),
                geometry(partner),
                Some(data),
                true,
                0.0,
                geometry(third),
                globals,
            );
            b.order = first == mine;
            b.pattern_2d_multipliers = self.signed_pattern_2d_multipliers(origin, partner, mine);
            b
        };
        let rigid = self.g_nodes[star]
            .rigid_star
            .expect("a 2D pattern star is a rigid star");
        b.n_constraints = node.rows;
        b.distance_part = rigid.active_centre();
        b.angle_part = rigid.active_angle();
        b.offset_offset = false;
        b.kind = node.kind;
        b.value = 0.0;
        (b, true)
    }

    /// The type 25 case of `DCM2_gm_jiggle(geometry, factor, size, rotate, zero_offsets)` (0x5c25c0, decompiled lines
    /// 319 to 326) after the transform: the two offsets of the slot of the apply-transforms state change. O(1).
    ///
    /// 1. Slot 87 (`patt2d_values(&v1, &v2, true)`, 0x5b9720) gives v1 and v2.
    /// 2. a2 = v2 + o2 and a1 = v1 + o1.
    /// 3. `DCM2_geometry::then_offset_1(a1 − w1, false)` (0x5bad50), with w1 = slot 88 (`patt2d_value1(true)`,
    ///    0x5b8c00).
    /// 4. `DCM2_geometry::then_offset_2(a2 − w2, false)` (0x5baef0), with w2 = slot 89 (`patt2d_value2(true)`,
    ///    0x5b9780) after step 3.
    ///
    /// # Panics
    ///
    /// If `g` is not a 2D pattern node, and for the panics of [`Self::then_offset_1`].
    pub(crate) fn jiggle_pattern_2d_offsets(&mut self, g: Id<GNode>, offset_1: f64, offset_2: f64) {
        let view = self.bond_globals().view;
        let [v1, v2] = self.bond_geometry(g).patt2d_values(&view, true);
        let a2 = v2 + offset_2;
        let a1 = v1 + offset_1;
        let w1 = self.bond_geometry(g).patt2d_values(&view, true)[0];
        self.then_offset_1(g, a1 - w1);
        let w2 = self.bond_geometry(g).patt2d_values(&view, true)[1];
        self.then_offset_2(g, a2 - w2);
    }
}

#[cfg(test)]
mod tests {
    use crate::compute::ComputeArgs;
    use crate::model::view::ApplyState;
    use crate::system::edit::status_slot;
    use crate::system::patterns::pattern_2d::tests::patterned;
    use crate::system::test_app::Shape;
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    /// The loader of the star d node of the moving point 4: the partner is the point 3, the third end is the 2D
    /// pattern, and the multipliers are (1, 2) in the sequence of the PATTERNED_2D d node. The loader of the star d
    /// node of the 2D pattern node has the point 3 as partner and the point 4 as third end.
    #[test]
    fn the_loader_of_a_2d_pattern_star_d_node_gives_the_partner_the_pattern_and_the_multipliers() {
        let (mut s, g, d) = patterned();
        s.activate(d);
        let star = s.patterned_2d_d(d).and_then(|data| data.star).expect("the star");
        let [_, d2, d3] = s.star_d_nodes(star);
        let view = s.bond_globals().view;
        let value = |b: Option<crate::construct::geometry::BondGeometry>| b.map(|x| x.value(&view));
        let (b, ok) = s.load_into_bond(s.d_nodes[d2].bonds[0], true);
        assert!(ok);
        assert_eq!(value(b.moving), Some(s.bond_geometry(g[3]).value(&view)));
        assert_eq!(value(b.fixed), Some(s.bond_geometry(g[2]).value(&view)));
        assert_eq!(
            b.third.map(|x| x.kind),
            Some(crate::model::kinds::GeometryKind::PATTERN_2D)
        );
        assert_eq!(b.pattern_2d_multipliers, [1, 2]);
        assert_eq!((b.kind.0, b.value, b.order), (62, 0.0, false));
        let (b, _) = s.load_into_bond(s.d_nodes[d3].bonds[0], false);
        assert_eq!(
            b.moving.map(|x| x.kind),
            Some(crate::model::kinds::GeometryKind::PATTERN_2D)
        );
        assert_eq!(value(b.fixed), Some(s.bond_geometry(g[2]).value(&view)));
        assert_eq!(value(b.third), Some(s.bond_geometry(g[3]).value(&view)));
        assert_eq!((b.pattern_2d_multipliers, b.order), ([0, 0], true));
    }

    /// The jiggled pass (the state 5) of `p4_pattern_2d`, measured with `gdb` at 0x5c2b04, 0x5c2b4a, 0x5c2b73,
    /// 0x7a9205, and 0x7a92c8: the start values 2.25 and 0.875, the two offsets of the perturbation, the two changes
    /// of the jiggle, then the changes of the compute for the step of the type 29 (first) and of the type 28.
    #[test]
    fn the_jiggled_pass_of_p4_pattern_2d_gives_the_measured_bits() {
        let (mut s, g, d) = patterned();
        s.activate(d);
        s.patt2d_initialise_values(g[4], [2.25, 0.875]);
        s.globals.apply_state = ApplyState(5);
        let k = s.globals.apply_state.slot();
        let offsets = |s: &crate::system::System<crate::system::test_app::TestApp>| {
            let slot = &s.geometry(g[4]).slots.slots[k];
            (slot.offset_1, slot.offset_2)
        };
        assert_eq!(offsets(&s), (0.0, 0.0));
        let (o1, o2) = (
            f64::from_bits(0x3f47_504b_7250_ed05),
            f64::from_bits(0x3f42_e9ba_fe7e_0aff),
        );
        s.jiggle_pattern_2d_offsets(g[4], o1, o2);
        let (j1, j2) = offsets(&s);
        assert_eq!(
            (j1.to_bits(), j2.to_bits()),
            (0x3f47_504b_7250_f000, 0x3f42_e9ba_fe7e_0c00)
        );
        let list = s.g_nodes[g[4]].radius_bonds.expect("the radius bonds of the two steps");
        let steps = crate::model::list::nodes_of(&s.radius_bonds, &s.radius_bond_lists, list);
        let kinds: Vec<_> = steps
            .iter()
            .map(|&h| s.r_nodes[s.radius_bonds[h].r_node].kind.0)
            .collect();
        assert_eq!(kinds, [29, 28], "the step of the type 29 comes first");
        s.g_nodes[g[4]].radius_bond_counts.0[0] = 2;
        let args = ComputeArgs {
            normal_pass: false,
            transform_propagation: false,
            incremental: false,
            status_only: false,
        };
        assert!(s.pattern_2d_node_compute(g[4], &args));
        let (d1, d2) = (
            f64::from_bits(0xbfd0_0ba8_25b9_2878),
            f64::from_bits(0x3fbf_da2c_8a03_03e8),
        );
        assert_eq!(offsets(&s), (j1 + d1, j2 + d2));
        // The under-defined test (0xb60e7c) reads the values 2 and 1 with no rounding error in the state 5.
        let view = s.bond_globals().view;
        let values = s.bond_geometry(g[4]).patt2d_values(&view, true).map(f64::to_bits);
        assert_eq!(values, [0x4000_0000_0000_0000, 0x3ff0_0000_0000_0000]);
    }

    /// A change of the first value in the state `at` gives the bit 512, and a change of the second value adds 1024.
    /// The references do not turn, thus the bits 8 and 32 do not occur.
    #[test]
    fn the_under_defined_bits_of_a_2d_pattern_are_the_changes_of_the_two_values() {
        let (mut s, g, _) = patterned();
        s.patt2d_initialise_values(g[4], [2.0, 1.0]);
        let (s0, at) = (ApplyState(4), ApplyState(5));
        s.globals.apply_state = s0;
        let (d, a) = (1.0e-8, 1.0e-8);
        assert_eq!(s.pattern_2d_underdefined_calculate(g[4], d, a, at), 0);
        s.globals.apply_state = at;
        s.then_offset_1(g[4], 0.5);
        s.globals.apply_state = s0;
        assert_eq!(s.pattern_2d_underdefined_calculate(g[4], d, a, at), 512);
        assert_eq!(s.globals.apply_state, s0, "the state comes back");
        s.globals.apply_state = at;
        s.then_offset_2(g[4], -0.25);
        s.globals.apply_state = s0;
        assert_eq!(s.underdefined_calculate(g[4], d, a, at, false), 512 + 1024);
        assert_eq!(
            s.pattern_2d_underdefined_calculate(g[4], 1.0, a, at),
            0,
            "a large distance threshold"
        );
    }

    /// A step r node with the internal status 2 gives `G_OVER_DEFINED` (3) to the 2D pattern node. Else the node gets
    /// the status of the argument.
    #[test]
    fn the_output_status_of_a_2d_pattern_is_over_defined_for_a_step_with_the_status_2() {
        let (mut s, g, _) = patterned();
        let list = s.g_nodes[g[4]].radius_bonds.expect("the radius bonds of the two steps");
        let steps = crate::model::list::nodes_of(&s.radius_bonds, &s.radius_bond_lists, list);
        s.g_nodes[g[4]].radius_bond_counts.0[0] = 2;
        let k = status_slot(s.globals.apply_state.0);
        s.g_nodes[g[4]].status = 0;
        s.pattern_2d_set_output_status(g[4], 10);
        assert_eq!(s.g_nodes[g[4]].status, 10);
        let r = s.radius_bonds[steps[1]].r_node;
        s.r_nodes[r].s_status[k] = 2;
        s.pattern_2d_set_output_status(g[4], 10);
        assert_eq!(s.g_nodes[g[4]].status, 3);
        s.g_nodes[g[4]].status = 0;
        s.g_nodes[g[4]].radius_bond_counts.0[0] = 1;
        s.set_output_status(g[4], 10);
        assert_eq!(
            s.g_nodes[g[4]].status, 10,
            "the step with the status 2 is not in the active count"
        );
    }

    /// A PATTERNED_2D d node of the line 5 (along x through the origin) and the line 6 (along x through (5, 1)) with
    /// the multipliers (1, 2): the steps (2.0, 0.5) put the copy of the base point at (2, 1), on the line 6. A line 6
    /// at a different distance, or not parallel, is not satisfied.
    #[test]
    fn a_patterned_2d_dimension_of_two_lines_needs_a_parallel_line_through_the_copy() {
        let (mut s, g) = crate::system::patterns::pattern_2d::tests::system();
        s.app.shapes.insert(5, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s.app.shapes.insert(6, Shape::Line([5.0, 1.0], [1.0, 0.0]));
        s.app.dimensions.insert(20, (DType::Patterned2d, 0.0));
        s.app.multipliers_2d.insert(20, (1, 2));
        let [l5, l6] = [5, 6].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a line"));
        let node = s
            .add_pattern_2d(AppPtr::from_addr(10), g[0], g[1])
            .expect("a 2D pattern");
        let d = s
            .add_d3(AppPtr::from_addr(20), l5, l6, node)
            .expect("a PATTERNED_2D d node");
        s.patt2d_initialise_values(node, [2.0, 0.5]);
        assert!(s.patterned_2d_satisfied(d));
        s.patt2d_initialise_values(node, [2.0, 0.75]);
        assert!(!s.patterned_2d_satisfied(d), "the copy (2, 1.5) is not on the line 6");
        s.patt2d_initialise_values(node, [2.0, 0.5]);
        s.geometry_mut(l6).cached = Some(crate::model::geometry::GeometryValue::Line {
            point: d3u::geom::Vec2::new(5.0, 1.0),
            direction: d3u::geom::Vec2::new(0.6, 0.8),
        });
        assert!(!s.patterned_2d_satisfied(d), "the line 6 is not parallel");
    }

    /// The PATTERNED_2D d node is satisfied if the point 4 is at the point 3 plus the two steps, and the step r nodes
    /// measure the two values of slot 87.
    #[test]
    fn the_patterned_2d_dimension_and_its_steps_measure_the_two_values() {
        let (mut s, g, d) = patterned();
        s.patt2d_initialise_values(g[4], [2.0, 1.0]);
        assert!(!s.patterned_2d_satisfied(d), "(2, 2) is not the point (2.25, 1.75)");
        s.patt2d_initialise_values(g[4], [2.25, 0.875]);
        assert!(s.patterned_2d_satisfied(d));
        assert!(s.d_node_satisfied(d));
        let steps = s.g_nodes[g[4]].app_r_nodes.clone();
        let measures: Vec<_> = steps
            .iter()
            .map(|&r| (s.r_nodes[r].kind.0, s.pattern_2d_step_measure(r)))
            .collect();
        assert!(measures.contains(&(28, 2.25)) && measures.contains(&(29, 0.875)));
        assert!(
            steps.iter().all(|&r| !s.r_node_satisfied(r)),
            "the steps have the values 2 and 1"
        );
        s.patt2d_initialise_values(g[4], [2.0, 1.0]);
        assert!(steps.iter().all(|&r| s.r_node_satisfied(r)));
    }

    /// The compute of the 2D pattern node moves the two values to the values of the two steps (2 and 1) in the
    /// state, and the compute of the star writes only the status 13.
    #[test]
    fn the_compute_of_a_2d_pattern_takes_the_values_of_the_two_steps() {
        let (mut s, g, d) = patterned();
        s.activate(d);
        let star = s.patterned_2d_d(d).and_then(|data| data.star).expect("the star");
        s.patt2d_initialise_values(g[4], [2.25, 0.875]);
        s.globals.apply_state = ApplyState(5);
        let list = s.g_nodes[g[4]].radius_bonds.expect("the radius bonds of the two steps");
        let count = crate::model::list::nodes_of(&s.radius_bonds, &s.radius_bond_lists, list).len();
        s.g_nodes[g[4]].radius_bond_counts.0[0] = i32::try_from(count).expect("a small count");
        let args = ComputeArgs {
            normal_pass: true,
            transform_propagation: false,
            incremental: false,
            status_only: false,
        };
        assert_eq!(s.pattern_2d_compute(g[4], &args), Some(true));
        let view = s.bond_globals().view;
        assert_eq!(s.bond_geometry(g[4]).patt2d_values(&view, true), [2.0, 1.0]);
        assert_eq!(s.bond_geometry(g[4]).patt2d_values(&view, false), [2.25, 0.875]);
        let k = status_slot(s.globals.apply_state.0);
        assert_eq!(s.g_nodes[g[4]].s_status[k], 13);
        assert_eq!(s.pattern_2d_compute(star, &args), Some(true));
        assert_eq!(s.g_nodes[star].s_status[k], 13);
        assert_eq!(s.pattern_2d_compute(g[2], &args), None, "a point is not a 2D pattern");
    }

    /// The two offsets of the state go into the two transformed values, and a second jiggle adds to them.
    #[test]
    fn the_jiggle_of_a_2d_pattern_adds_the_two_offsets_to_the_two_values() {
        let (mut s, g, _) = patterned();
        s.patt2d_initialise_values(g[4], [2.0, 1.0]);
        s.globals.apply_state = ApplyState(5);
        s.jiggle_pattern_2d_offsets(g[4], 0.25, 0.125);
        let view = s.bond_globals().view;
        assert_eq!(s.bond_geometry(g[4]).patt2d_values(&view, true), [2.25, 1.125]);
        assert_eq!(s.bond_geometry(g[4]).patt2d_values(&view, false), [2.0, 1.0]);
        s.jiggle_pattern_2d_offsets(g[4], 0.5, -0.25);
        assert_eq!(s.bond_geometry(g[4]).patt2d_values(&view, true), [2.75, 0.875]);
        let k = s.globals.apply_state.slot();
        let slot = &s.geometry(g[4]).slots.slots[k];
        assert_eq!((slot.offset_1, slot.offset_2), (0.75, -0.125));
    }
}
