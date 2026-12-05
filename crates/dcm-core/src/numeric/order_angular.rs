//! The second loop of `DCM2_subdiagram::re_order_nodes()` (0xaa94b0, 0xaa95cc to 0xaa970d): the angular member with
//! the smallest angle goes to the record 1 (task N.3, part o).
//!
//! # The measurement (with `gdb`)
//!
//! `c8_over_defined_rectangle` calls `re_order_nodes` three times with no fixed neighbour and five members (the
//! points 1, 2, and 3, and the lines 5 and 6). In each call, the line 5 gives the angle 0 and the line 6 gives
//! π/2 (0x3ff921fb54442d19). After the line 5, the best value is 0 − E (0xbce4000000000000), thus the line 6 does
//! not change the index. The first call moves the line 5 from the record 3 to the record 1 (3 2 1 5 6 becomes
//! 3 5 1 2 6). The two other calls move it from the record 2 to the record 1, after the concentric loop.

use d3u::maths;
use dcm_frustum::app::Application;

use super::order::swap_nodes;
use super::subdiagram::Subdiagram;
use crate::branch;
use crate::system::System;

/// The type bits of a set (0x4000380): the loop walks the members of a set (slot 26).
const SET_TYPE_BITS: u32 = 0x0400_0380;

impl<F: Application> System<F> {
    /// The second loop of `re_order_nodes` (0xaa95cc to 0xaa970d): the angular member with the smallest angle goes
    /// to the record 1. O(n) in the members.
    ///
    /// The best value starts at the model size (manager globals +88 divided by +96), and the index at 1. For each
    /// member with `an_angular_geometry(false)` (0x5913e0), the angle is `|atan2(y, x)|` of the direction (slot 172
    /// with `(true, true)`). If the best value is not more than the angle (`comisd` with `jbe`, thus also for a NaN),
    /// the member does not change the index. Else the index becomes the member, and the best value becomes the angle
    /// minus the relative tolerance E (manager globals +104). Thus the first of two equal angles stays. If the index
    /// is more than 1, the node pointers (+128) of the record 1 and the record of the index change places.
    ///
    /// A set (the type bits 0x4000380) is not tested itself: each member of the set (slot 26, from the head) takes the
    /// place of the member in this test, and the index becomes the record of the set (0xaa95f0 thru 0xaa96e0). O(m) in
    /// the members of the sets.
    pub fn re_order_angular(&self, s: &mut Subdiagram) {
        let view = self.bond_globals().view;
        let r = self.globals.resolutions;
        let mut best = r.linear / r.angular;
        let mut index = 1;
        for (i, record) in s.g.iter().enumerate() {
            let candidates = if self.geometry(record.node).type_bit & SET_TYPE_BITS != 0 {
                self.set_members(record.node)
            } else {
                vec![record.node]
            };
            for g in candidates {
                if !self.an_angular_geometry(g) {
                    continue;
                }
                let d = self.bond_geometry(g).direction(&view);
                let angle = maths::atan2(d.y, d.x).abs();
                if branch::jbe(best, angle) {
                    continue;
                }
                index = i;
                best = angle - r.relative;
            }
        }
        if index > 1 {
            swap_nodes(s, 1, index);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::numeric::subdiagram::NumericG;
    use crate::numeric::subdiagram::tests::free_angle_lines;

    /// The members of the line 2 of `free_angle_lines` with no fixed neighbour: the point 3 (record 0) and the line
    /// 2 (record 1, the angle atan2(0.6, 0.8)). A record of the line 1 (the angle 0) goes to the end as the record 2.
    /// It has the smallest angle, thus it goes to the record 1. Only the node pointers change places.
    #[test]
    fn the_line_with_the_smallest_angle_goes_to_the_record_1() {
        let (s, [l1, l2, p3, _], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        sub.fixed.clear();
        assert_eq!(sub.g.iter().map(|r| r.node).collect::<Vec<_>>(), [p3, l2]);
        let before = sub.clone();
        s.re_order_angular(&mut sub);
        assert_eq!(sub, before, "the line 2 is the record 1");
        let mut line = NumericG::new(l1);
        line.index = 3;
        sub.g.push(line);
        s.re_order_angular(&mut sub);
        assert_eq!(sub.g.iter().map(|r| r.node).collect::<Vec<_>>(), [p3, l1, l2]);
        assert_eq!(sub.g[2].index, 3);
        // The line 2 now has a larger angle than the line 1 in the record 1: the order stays.
        let before = sub.clone();
        s.re_order_angular(&mut sub);
        assert_eq!(sub, before);
    }

    /// Two lines with the same angle: the first stays the best, because the best value becomes the angle minus E.
    #[test]
    fn the_first_of_two_equal_angles_stays() {
        let (s, [l1, l2, p3, _], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        sub.fixed.clear();
        sub.g.push(NumericG::new(l2));
        sub.g.push(NumericG::new(l1));
        sub.g.push(NumericG::new(l1));
        s.re_order_angular(&mut sub);
        assert_eq!(sub.g.iter().map(|r| r.node).collect::<Vec<_>>(), [p3, l1, l2, l2, l1]);
    }
}
