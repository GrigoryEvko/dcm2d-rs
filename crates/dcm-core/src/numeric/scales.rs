//! The size S of a subdiagram and its derivative scales: the end of `DCM2_subdiagram::estimate_size` (0xac2a30),
//! and `DCM2_derivative_scales::set` (0x361290).
//!
//! The first part of `estimate_size` (the box of the members and of the fixed neighbours) is
//! `System::estimate_size` in [`super::subdiagram`]. It gives the box that [`subdiagram_size`] receives.

use d3u::geom::Vec2;

use crate::branch::jbe;
use crate::manager::Resolutions;
use crate::system::prepare::Box2;

/// The factor of the first size (the double at 0xba8108): S0 = (linear / angular) × 0.36.
const FIRST_SIZE_FACTOR: f64 = 0.36;

/// The factor of the size limit (the double at 0xb89f20): (linear accuracy / E) × 0.2.
const LIMIT_FACTOR: f64 = 0.2;

/// 1/(2π) (the double at 0xba1730). The original writes these bits at subdiagram +400 for S = 1.0.
const INVERSE_TWO_PI: f64 = f64::from_bits(0x3fc4_5f30_6dc9_c883);

/// The factor of the second and third scales (the double at 0xb91270).
const SCALE_FACTOR: f64 = 0.01;

/// The factor of `D3U_box2::centre` (the double at 0xb89010).
const CENTRE_FACTOR: f64 = 0.5;

/// The sizes that `estimate_size` (0xac2a30) writes into the subdiagram. Each field gives its offset.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct SubdiagramSize {
    /// The size S (+240): the angle scale is S/(2π)
    pub size: f64,
    /// The size S_o of the box with the origin (+248): `initialise_accuracies` (0x75cae0) reads it
    pub size_origin: f64,
    /// The double +264: S0, or the largest side of the box if that side is more than the linear resolution.
    /// In `n3_angle_lines_numerical`, the fixed point 4 (0, 0) and the point 3 (1, 1) make the box. Thus the side is
    /// 1.0, as the original gives. The tail writes 0 at +256. `process_for_compute` (0xac8e20) also writes +256. A run
    /// under `gdb` gives 0.0 at +256 at the start of `solve_constraints` (0x765850) in the two numeric scenarios.
    pub box_side: f64,
    /// The centre of the box before the origin goes into it (+288): `D3U_box2::centre` (0xb5a740) gives
    /// ((xmax + xmin)·0.5, (ymax + ymin)·0.5). It stays (0, 0) with no box.
    pub centre: Vec2,
}

/// The tail of `estimate_size` (0xac2a30, from 0xac2cf0): the sizes from the box of the members.
///
/// 1. S0 = (linear / angular) × 0.36, and all three sizes start at S0.
/// 2. With no box, the sizes stay S0.
/// 3. Let v = (linear accuracy / E) × 0.2, with the linear accuracy of the g2 globals (+88). If the largest side of
///    the box is more than the linear resolution, S and +264 get that side. Else S becomes v if S > v.
/// 4. The box gets the origin. If its largest side is more than the linear resolution, S_o gets that side. Else S_o
///    becomes v if S_o > v.
///
/// The notes (section 61) give v with the linear resolution. The disassembly reads the linear accuracy of the g2
/// globals (`[rdx+58h]` with rdx = subdiagram +16).
#[must_use]
pub fn subdiagram_size(r: &Resolutions, linear_accuracy: f64, bbox: Box2) -> SubdiagramSize {
    let first = (r.linear / r.angular) * FIRST_SIZE_FACTOR;
    let mut out = SubdiagramSize {
        size: first,
        size_origin: first,
        box_side: first,
        centre: Vec2::new(0.0, 0.0),
    };
    if !bbox.set {
        return out;
    }
    let mut bbox = bbox;
    let limit = (linear_accuracy / r.relative) * LIMIT_FACTOR;
    // `comisd max_side, linear` with `ja`: the side is more than the linear resolution.
    if !jbe(bbox.max_side(), r.linear) {
        out.box_side = bbox.max_side();
        out.size = out.box_side;
    } else if !jbe(out.size, limit) {
        out.size = limit;
    }
    out.centre = Vec2::new(
        (bbox.xmax + bbox.xmin) * CENTRE_FACTOR,
        (bbox.ymax + bbox.ymin) * CENTRE_FACTOR,
    );
    bbox.add(Vec2::new(0.0, 0.0));
    if !jbe(bbox.max_side(), r.linear) {
        out.size_origin = bbox.max_side();
    } else if !jbe(out.size_origin, limit) {
        out.size_origin = limit;
    }
    out
}

/// `DCM2_derivative_scales` (+392 of a subdiagram): the set byte (+0) and five scales (+8 to +40).
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct DerivativeScales {
    /// The set byte (+0)
    pub set: bool,
    /// The five scales: S/(2π), 0.01·S², 0.01·S³, S, and S. The first is the angle scale (subdiagram +400).
    pub scales: [f64; 5],
}

impl DerivativeScales {
    /// The scales of a size S, as `estimate_size` gives them to `DCM2_derivative_scales::set` (0x361290). The order
    /// of the products is the order of the disassembly: (1/(2π))·S, (S·S)·0.01, and ((S·0.01)·S)·S.
    #[must_use]
    pub fn of_size(size: f64) -> Self {
        Self {
            set: true,
            scales: [
                INVERSE_TWO_PI * size,
                (size * size) * SCALE_FACTOR,
                ((size * SCALE_FACTOR) * size) * size,
                size,
                size,
            ],
        }
    }

    /// The angle scale (subdiagram +400): S/(2π).
    #[must_use]
    pub const fn angle_scale(&self) -> f64 {
        self.scales[0]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn resolutions() -> Resolutions {
        Resolutions::calculate(1.0e-8, 1000.0)
    }

    #[test]
    fn with_no_box_the_sizes_are_the_first_size() {
        let r = resolutions();
        let s = subdiagram_size(&r, 1.0, Box2::UNSET);
        let first = (r.linear / r.angular) * 0.36;
        assert_eq!(s.size.to_bits(), first.to_bits());
        assert_eq!((s.size_origin, s.box_side), (first, first));
    }

    /// The subdiagram of `n3_angle_lines_numerical`: the point (1, 1) is the box. The model box (0, 0) to (1, 1) gives
    /// the linear accuracy (1·E)·5, thus v is 1.0. The original gives S = S_o = 1.0 (`tests/subdiagram.rs` of
    /// `dcm-oracle`).
    #[test]
    fn a_box_of_one_point_gives_the_limit_of_the_linear_accuracy() {
        let r = resolutions();
        let mut bbox = Box2::UNSET;
        bbox.add(Vec2::new(1.0, 1.0));
        let accuracy = (1.0 * r.relative) * 5.0;
        let s = subdiagram_size(&r, accuracy, bbox);
        assert_eq!(s.size.to_bits(), 1.0_f64.to_bits());
        assert_eq!(s.size_origin.to_bits(), 1.0_f64.to_bits());
        assert_eq!(s.box_side, (r.linear / r.angular) * 0.36);
    }

    #[test]
    fn a_large_box_gives_its_side() {
        let r = resolutions();
        let mut bbox = Box2::UNSET;
        bbox.add(Vec2::new(2.0, 3.0));
        bbox.add(Vec2::new(7.0, 4.0));
        let s = subdiagram_size(&r, 1.0e-12, bbox);
        assert_eq!((s.size, s.box_side), (5.0, 5.0));
        // The origin makes the box (0, 0) to (7, 4).
        assert_eq!(s.size_origin, 7.0);
    }

    #[test]
    fn the_scales_of_the_size_one_are_the_scales_of_the_original() {
        let d = DerivativeScales::of_size(1.0);
        assert!(d.set);
        // The original writes these bits at +400 to +432 for S = 1.0.
        let bits = d.scales.map(f64::to_bits);
        assert_eq!(
            bits,
            [
                0x3fc4_5f30_6dc9_c883,
                0x3f84_7ae1_47ae_147b,
                0x3f84_7ae1_47ae_147b,
                0x3ff0_0000_0000_0000,
                0x3ff0_0000_0000_0000
            ]
        );
        assert_eq!(d.angle_scale(), INVERSE_TWO_PI);
        let d = DerivativeScales::of_size(360.0);
        assert_eq!(d.scales[1], (360.0 * 360.0) * 0.01);
        assert_eq!(d.scales[2], ((360.0 * 0.01) * 360.0) * 360.0);
    }
}
