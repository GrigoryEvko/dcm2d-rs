//! The solve of a 2D pattern (task B.4, part t): the jiggle of the two values, the computes of the 2D pattern node
//! and of its star, and the outputs.

use dcm_frustum::app::Application;

use crate::compute::ComputeArgs;
use crate::model::arena::Id;
use crate::model::list::nodes_of;
use crate::system::System;
use crate::system::nodes::GNode;
use crate::system::star::StarKind;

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
    /// offsets (task B.4). For the incremental byte (task K.5). If `g` is not a 2D pattern node.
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
        assert!(
            !args.incremental,
            "mark_incremental of DCM2_patt2d_g_node::compute (0x7a9080) comes with task K.5"
        );
        self.set_g_status(g, COMPUTED);
        true
    }

    /// `DCM2_patt2d_star::compute(args)` (slot 185, 0x7a5bc0): only slot 29 `set_status(13, 0)` of the star. The
    /// result is `true`. O(1).
    pub fn pattern_2d_star_compute(&mut self, star: Id<GNode>) -> bool {
        self.set_g_status(star, COMPUTED);
        true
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
