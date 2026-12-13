//! The model box of option 1038100: `DCM2_model_box` (0x450 bytes, the constructor 0x6f5a10), a `DCM2_box` of the
//! dimension points and the positions of the constrained geometries.
//!
//! `DCM2_idimension_system::prepare_for_resolve` (0x64eaf0) makes the box after `prune_overconstrained` if option
//! 1038100 (`FX2D_BEHAVIOUR`) is on or the object +3280 is not null (always null in the port). The pointer goes to
//! the g2 globals +72 of the partition, and the old box is deleted. Only the destructor of the g2 globals deletes it
//! otherwise. Thus the box of a partition stays until its next `prepare_for_resolve`.
//!
//! The readers of the box (g2 globals +72): `DCM2_gm_jiggle` (0x5c25c0) sets the byte +19 of its perturbation
//! generator if the box has more than one point and its diagonal is more than the linear resolution. Then
//! `minimum_distance` (0xb2a110), `populate_data` (0xb2ae30), and `make_transform2` (0xb2a610) use
//! `sqrt(diagonal·L)` in place of `sqrt((Lg·L)/E)`. The small dimension jiggler (0x396650) reads the box at g2
//! globals +24, not this box.
//!
//! Measured with `gdb` on the original in the `feat` model of the seed 1699 (size 12): the box of the main partition
//! has 52 points before `add_lines` and 12 lines, thus 64 points. Each `DCM2_gm_jiggle` of the solve then sets the
//! byte +19 (refer to the unit tests for the bits).

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use crate::measure::correct_points::{PointTolerances, readout_dimension_points};
use crate::measure::dimension_points::{gm_near_point_with_globals, gm_projected_point, help_point_available};
use crate::measure::help_point::{HelpPoint, get_dimension_points};
use crate::model::arena::Id;
use crate::model::list::{NodeList, nodes_of};
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::type_classes::GComp;
use crate::system::{Partition, System};

/// The readout bit of the dimension data (byte +122, bit 0x40): `DCM2_readout_dimension_points` gives the points
const DATA_READOUT: u32 = 0x40_0000;

/// The type bits of `add_geometry_component` (0x6f56c0): the geometries of the mask 0xF047F add to the box
const BOX_TYPE_BITS: u32 = 0xF_047F;

/// Bit 0 of the d node flag word +296: an identity
const D_IDENTITY: u32 = 0x1;

/// Bit 2 of the d node flag word +296: a d node with an offset tree
const D_OFFSET_TREE: u32 = 0x4;

/// The component bit of a position (0x200) in `add_geometry_component`
const POSITION_BIT: u32 = 0x200;

/// The values of a `DCM2_box` (vtable 0xd8cdb0): the count of the points (+8), the minimum (+16), and the maximum
/// (+32). The constructor (0x2c2230) writes 0 and two zero vectors.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct ModelBox {
    /// The count of the points that `add` received (+8)
    pub count: i32,
    /// The minimum corner (+16)
    pub min: Vec2,
    /// The maximum corner (+32)
    pub max: Vec2,
}

impl ModelBox {
    /// `DCM2_box::add(p)` (0x2c22c0). O(1).
    ///
    /// The first point becomes the two corners. Then each coordinate becomes the minimum if it is less (`comisd`
    /// with `jbe`), else the maximum if it is more. A NaN coordinate of the point changes nothing, and a NaN corner
    /// stays.
    pub fn add(&mut self, p: Vec2) {
        if self.count == 0 {
            self.min = p;
            self.max = p;
        } else {
            if self.min.x > p.x {
                self.min.x = p.x;
            } else if p.x > self.max.x {
                self.max.x = p.x;
            }
            if self.min.y > p.y {
                self.min.y = p.y;
            } else if p.y > self.max.y {
                self.max.y = p.y;
            }
        }
        self.count += 1;
    }

    /// `DCM2_box::diagonal()` (0x2c2340): the length of `max − min` (`D3U_vec2::length`). O(1).
    #[must_use]
    pub fn diagonal(&self) -> f64 {
        (self.max - self.min).length()
    }

    /// The centre of `add_lines` (0x6f58f0): `(min + max)·0.5`. O(1).
    #[must_use]
    pub fn centre(&self) -> Vec2 {
        (self.min + self.max) * 0.5
    }
}

impl<F: Application> System<F> {
    /// `DCM2_model_box::DCM2_model_box(system)` (0x6f5a10): the box of the dimension list (+104) and then of the
    /// system dimension list (+144) of the partition `p` (`add_list`, 0x6f5830), then the lines (`add_lines`).
    /// O(n) in the d nodes.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::d_add_to_box`].
    #[must_use]
    pub(in crate::system) fn make_model_box(&self, p: Id<Partition>) -> ModelBox {
        let mut b = ModelBox::default();
        let mut lines = Vec::new();
        let partition = &self.partitions[p];
        for list in [partition.dimensions, partition.system_dimensions] {
            self.model_box_add_list(list, &mut b, &mut lines);
        }
        self.model_box_add_lines(&mut b, &lines);
        b
    }

    /// `DCM2_model_box::add_list(list)` (0x6f5830): each d node of `list` from the head that is not passive (slot
    /// 106, the base `DCM2_d_node::passive` of each class: the two bonds passive) gets slot 331 (`add_to_box(box,
    /// null)`), then `add_geometry_component` of its first bond (+120) and of the pair (+64). O(n).
    fn model_box_add_list(&self, list: Id<NodeList<DNode>>, b: &mut ModelBox, lines: &mut Vec<Id<GNode>>) {
        for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
            if self.d_passive(d) {
                continue;
            }
            let _ = self.d_add_to_box(d, b);
            let [h1, h2] = self.d_nodes[d].bonds;
            self.model_box_add_component(h1, b, lines);
            self.model_box_add_component(h2, b, lines);
        }
    }

    /// `DCM2_model_box::add_geometry_component(h)` (0x6f56c0) of the g node g of the bond `h`. O(1).
    ///
    /// A geometry with no type bit of 0xF047F adds nothing. With A = `applies_to(h)` and C the component of g
    /// (`DCM2_g_node::g_comp`): if A = C, the position bit 0x200 of A adds the position of g (slot 169,
    /// `value(true)`), and the line component 1025 pushes g onto the line stack (+1072). If A ≠ C, the position 512
    /// adds the position of g.
    fn model_box_add_component(&self, h: Id<Bond>, b: &mut ModelBox, lines: &mut Vec<Id<GNode>>) {
        let g = self.bonds[h].g_node;
        let geometry = self.geometry(g);
        if geometry.type_bit & BOX_TYPE_BITS == 0 {
            return;
        }
        let applies = self.applies_to(h);
        let add_position = if applies == GComp::of_kind(geometry.kind) {
            if applies == GComp::LINE {
                lines.push(g);
            }
            applies.0 & POSITION_BIT != 0
        } else {
            applies == GComp::POSITION
        };
        if add_position {
            let view = self.bond_globals().view;
            b.add(self.bond_geometry(g).value(&view));
        }
    }

    /// `DCM2_model_box::add_lines()` (0x6f58f0): each line of the stack, from the top (the newest push). O(l).
    ///
    /// With more than one point in the box, the centre c = `(min + max)·0.5` is fixed first, and each line adds the
    /// projection of c (`DCM2_gm_projected_point(c, g, null)`). Else each line adds its position (slot 169).
    fn model_box_add_lines(&self, b: &mut ModelBox, lines: &[Id<GNode>]) {
        if lines.is_empty() {
            return;
        }
        let globals = self.bond_globals();
        if b.count > 1 {
            let c = b.centre();
            for &g in lines.iter().rev() {
                let (q, _) = gm_projected_point(c, &self.bond_geometry(g), &globals);
                b.add(q);
            }
        } else {
            for &g in lines.iter().rev() {
                b.add(self.bond_geometry(g).value(&globals.view));
            }
        }
    }

    /// `DCM2_d_node::add_to_box(box, null)` (slot 331, 0x416770; each d node class of the port has it). The result
    /// is `true` if the d node added its points. O(1).
    ///
    /// - A DISTANCE (0) with an offset tree (bit 2 of +296) or a directed type (`directed_distance`, 0x408630) adds
    ///   nothing. Else a DISTANCE, a COINCIDENT (6), or a TANGENT (7) with no offset tree and no identity (bits 2 and
    ///   0 of +296) adds the two help vectors of `DCM2_dm_better_dimension_points` ([`Self::d_better_help_vectors`]),
    ///   the first end first.
    /// - The types 19 thru 22, 25, and 36 add nothing if one of the two g nodes is a t node (slot 279). Else slot 193
    ///   (`help_points`) gives the help points. The base function (0x402ef0, the class of CURVE_LENGTH) gives `false`
    ///   for an effective type that is not 0, thus for each of these types.
    /// - Each other type adds nothing.
    ///
    /// # Panics
    ///
    /// For `DCM2_equal_derivative_d_node::help_points` (0x45dcd0) of the types 19 thru 22 and 36 (task K.5), for a
    /// directed DISTANCE with a reference line, and for the panics of [`Self::d_better_help_vectors`].
    pub(in crate::system) fn d_add_to_box(&self, d: Id<DNode>, b: &mut ModelBox) -> bool {
        let node = &self.d_nodes[d];
        match node.kind.0 {
            0 if node.flags & D_OFFSET_TREE != 0 || self.d_directed_distance(d).0 != 0 => false,
            0 | 6 | 7 => {
                if node.flags & (D_OFFSET_TREE | D_IDENTITY) != 0 {
                    return false;
                }
                let [p1, p2] = self.d_better_help_vectors(d, "DCM2_d_node::add_to_box (0x416770)");
                b.add(p1);
                b.add(p2);
                true
            }
            19..=22 | 25 | 36 => {
                let [h1, h2] = node.bonds;
                let t_node = |h: Id<Bond>| self.g_nodes[self.bonds[h].g_node].t_node.is_some();
                if t_node(h1) || t_node(h2) {
                    return false;
                }
                assert!(
                    node.equal_derivative.is_none(),
                    "DCM2_equal_derivative_d_node::help_points (0x45dcd0) of DCM2_d_node::add_to_box (0x416770) comes \
                     with task K.5"
                );
                false
            }
            _ => false,
        }
    }

    /// The two help vectors of the d node `d` after `DCM2_dm_better_dimension_points(g1, g2, data, h1, h2, root,
    /// false, 0.0)` (0x38f8d0): the vectors (`DCM2_help_point::vector(true)`, 0x6198e0) of new help points
    /// (`DCM2_help_point(g, false)`, 0x61c740) of g1 and of g2. g1 is the geometry of the first bond (+120) and g2
    /// the other end, `data` the dimension data (slot 40), and `root` the circle root of the chirality 1
    /// (`DCM2_d_node::circle_root`, 0x405ba0, +244). The result is in the sequence (g1, g2). `caller` names the
    /// caller in the panics. O(1).
    ///
    /// `DCM2_dm_better_dimension_points` with the flag `a7` false:
    ///
    /// The help points have the help objects of the constructor 0x61c740 ([`HelpPoint::stack`]): a help parameter for
    /// a curve, a help vector for the types of the mask 0x21007, and none for the types 16 and 25.
    ///
    /// 1. With no help point for g1 and g2 (`DCM2_dimension_data::help_point_available`): `DCM2_gm_near_point(g2, g1)`
    ///    gives the point on g1 to h1 and the point on g2 to h2 (`new_vector`). The help parameter of an ellipse keeps
    ///    the parameter of the point, thus its vector is the point of the ellipse at that parameter. The help
    ///    parameter of a spline does not change (`DCM2_help_parameter::new_vector`, 0x61a140), thus its vector is the
    ///    point of the spline at the parameter 0.0.
    /// 2. With the readout bit of the data (byte +122, bit 0x40): `DCM2_readout_dimension_points` (0x38f7e0). A result
    ///    that is not 0 gives the points. The result 0 goes to `DCM2_get_improved_dimension_points` (0x38ed50).
    /// 3. Else `DCM2_get_dimension_points` (0x38dea0, [`get_dimension_points`]).
    ///
    /// Measured with `gdb` (a breakpoint on `DCM2_box::add`, 0x2c22c0) in the feat session of the seed 8: the five
    /// calls before the stop of the port, two points and the ellipse 3 with a help parameter and three lines and the
    /// ellipse, give the bits of the port, for example (`0x4068979DB22D0E56`, `0xC02DD6872B020C4A`) and
    /// (`0x406895E6EBEC77B8`, `0xC02DAA9FF15E0BC3`) for the first call.
    ///
    /// # Panics
    ///
    /// - For a null help object (the types 16, 25, and more than 21: the original calls a slot of a null pointer).
    /// - For the readout with a help parameter (task B.3), and for the result 0 of the readout:
    ///   `DCM2_get_improved_dimension_points` comes with task G.7.
    /// - As `gm_near_point`, `readout_dimension_points`, and [`get_dimension_points`].
    pub(crate) fn d_better_help_vectors(&self, d: Id<DNode>, caller: &str) -> [Vec2; 2] {
        let [first, second] = self.d_nodes[d].bonds;
        let (g1, g2) = (
            self.bond_geometry(self.bonds[first].g_node),
            self.bond_geometry(self.bonds[second].g_node),
        );
        let (mut h1, mut h2) = (HelpPoint::stack(g1.kind, false), HelpPoint::stack(g2.kind, false));
        let globals = self.bond_globals();
        let view = globals.view;
        let tol = PointTolerances {
            linear: self.globals.resolutions.linear,
            accuracy: globals.accuracy,
            prepare_undone: self.globals.prepare_undone,
            circle_help_points: globals.circle_help_points,
        };
        let data = self.d_nodes[d].data;
        let root = self.d_nodes[d].circle_roots[1];
        if !help_point_available(&data, g1.kind) && !help_point_available(&data, g2.kind) {
            let (p, q, _) = gm_near_point_with_globals(&g2, &g1, tol.linear, &globals);
            h1.new_vector(&g1, p, &globals);
            h2.new_vector(&g2, q, &globals);
            return [h1.vector(&g1, &globals), h2.vector(&g2, &globals)];
        }
        if data.flags & DATA_READOUT != 0 {
            let (HelpPoint::Vector(_), HelpPoint::Vector(_)) = (h1, h2) else {
                panic!(
                    "DCM2_readout_dimension_points (0x38f7e0) of the help parameters of the geometry types {} and {} \
                     in {caller} comes with task B.3",
                    g1.kind.0, g2.kind.0
                )
            };
            let Some((_, [p1, p2])) = readout_dimension_points(&g1, &g2, &data, root, &view, tol) else {
                panic!(
                    "DCM2_get_improved_dimension_points in DCM2_dm_better_dimension_points (0x38f8d0) of {caller} comes \
                     with task G.7"
                )
            };
            h1.new_vector(&g1, p1, &globals);
            h2.new_vector(&g2, p2, &globals);
        } else {
            get_dimension_points(&g1, &g2, &data, root, &mut h1, &mut h2, &globals, tol);
        }
        [h1.vector(&g1, &globals), h2.vector(&g2, &globals)]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The bits of a double.
    fn f(bits: u64) -> f64 {
        f64::from_bits(bits)
    }

    #[test]
    fn add_keeps_the_corners() {
        let mut b = ModelBox::default();
        b.add(Vec2::new(2.0, 3.0));
        assert_eq!((b.count, b.min, b.max), (1, Vec2::new(2.0, 3.0), Vec2::new(2.0, 3.0)));
        b.add(Vec2::new(1.0, 5.0));
        b.add(Vec2::new(4.0, -1.0));
        assert_eq!((b.count, b.min, b.max), (3, Vec2::new(1.0, -1.0), Vec2::new(4.0, 5.0)));
        // A NaN coordinate changes nothing, but it counts.
        b.add(Vec2::new(f64::NAN, 0.0));
        assert_eq!((b.count, b.min, b.max), (4, Vec2::new(1.0, -1.0), Vec2::new(4.0, 5.0)));
        assert_eq!(b.centre(), Vec2::new(2.5, 2.0));
    }

    #[test]
    fn the_minimum_distance_of_the_box_of_feat_1699() {
        // Measured with `gdb` in the `feat` model of the seed 1699 (size 12): the box at the entry of `add_lines` (52
        // points, 64 after the 12 lines, with the same corners), and the first `minimum_distance` of `DCM2_gm_jiggle`
        // with the byte +19 (L, Lg, and E of the globals, and the result at 0xb2a229).
        let b = ModelBox {
            count: 64,
            min: Vec2::new(f(0x405a_df8d_4fdf_3b65), f(0x401b_f0a3_d70a_3d71)),
            max: Vec2::new(f(0x405c_a47a_e147_ae14), f(0x4024_6b85_1eb8_51ec)),
        };
        let linear = f(0x3ddb_7cdf_d9d7_bdbb);
        assert!(b.diagonal() > linear, "the byte +19 is set");
        let generator = crate::system::jiggle::PerturbationGenerator {
            linear,
            angular: 1.0e-10,
            epsilon: f(0x3ce4_0000_0000_0000),
            linear_accuracy: f(0x3d76_607f_ffff_ffff),
            translate: true,
            rotate: true,
            box_rule: false,
            model_box_rule: true,
            model_box: Some(b),
            mode: 0,
            scale_mode: 0,
            size: 1.0,
        };
        assert_eq!(generator.minimum_distance().to_bits(), 0x3efd_3e05_30ff_ab8a);
        let plain = crate::system::jiggle::PerturbationGenerator {
            model_box_rule: false,
            ..generator
        };
        assert_ne!(plain.minimum_distance().to_bits(), 0x3efd_3e05_30ff_ab8a);
    }
}
