//! The jiggle of the status pass (notes sections 58, 83, and 117.1).
//!
//! The jiggle moves each free geometry of the plan by a small and irregular transform, and the jiggled compute
//! then solves from these positions into the transform slot 2. The status pass compares slot 2 with the normal
//! compute in slot 0 (notes section 117). The jiggle uses no random numbers: the transform of a node depends only
//! on its position in the list, through the counter [`Jiggler`].
//!
//! The disassembly decides two conflicts of the notes (sections 58 and 83):
//!
//! - `jiggle_components` (0xb2a250): the translation is `((md·s)·1.23456789, ((3 − s)·md)·1.87654321)`, with md
//!   from `minimum_distance` (0xb2a28a thru 0xb2a2b3). The decompiled text loses md and gives `s·s`.
//! - `make_transform4` (0xb2ad40): the radius offset is `(size·(md·s))·1.92837465` (0xb2ad8d thru 0xb2adb2). The
//!   decompiled text gives `0.0·s`.

use std::collections::BTreeSet;

use d3u::geom::Vec2;
use d3u::maths;

use dcm_frustum::app::Application;

use super::e_node::{EClass, EType};
use super::failure::{FlaggedNodes, SeekFixed};
use super::model_box::ModelBox;
use super::nodes::{FixedState, GNode, VNode};
use super::prepare::maxsd;
use super::variable_solve::Cf;
use super::{Globals, Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::model::transform::Transform2d;
use crate::model::view::ApplyState;

/// The type bits of the nodes that are not geometry (0xA703800).
const NOT_GEOMETRY: u32 = 0x0A70_3800;
/// The type bits that `use_best_code` keeps from a jiggle (0xF0000).
const BEST_CODE_TYPES: u32 = 0x000F_0000;
/// The spread factor of the angle and the scale (the double at 0xb99a18).
const SPREAD: f64 = 21959.04834;
/// 2π (the double at 0xb88090, 0x401921fb54442d18): the same bits as `TAU`.
const TWO_PI: f64 = core::f64::consts::TAU;
/// The factor of the x translation (the double at 0xba9ad0).
const TRANSLATION_X: f64 = 1.234_567_89;
/// The factor of the y translation (the double at 0xba9ac8).
const TRANSLATION_Y: f64 = 1.876_543_21;
/// The factor of the angle (the double at 0xba9ad8).
const ANGLE: f64 = 1.192_837_465;
/// The factor of the scale (the double at 0xba9ae0).
const SCALE: f64 = 0.423_795_33;
/// The factor of the scale across the direction of `make_bi_aniso_transform` (the double at 0xba9af0).
const SCALE_ACROSS: f64 = 0.715_666_31;
/// The factor of the offset 1 of `make_transform4` (the double at 0xb9f268).
const OFFSET_1: f64 = 1.928_374_65;
/// The factor of the offset 2 of `make_transform4` (the double at 0xba9ae8).
const OFFSET_2: f64 = 1.564_378_219;
/// The period of the second jiggler (`second_jiggler`, 0x634bf0).
const SECOND_PERIOD: i32 = 11;
/// The internal status `RESOLVED`.
const RESOLVED: i32 = 11;

/// `cvttsd2si` to a 32-bit register: the truncation of `x`, or `i32::MIN` (the "integer indefinite" value) for a
/// NaN or a value outside the range of `i32`.
#[must_use]
pub(crate) fn cvttsd2si(x: f64) -> i32 {
    let t = x.trunc();
    if t.is_nan() || t < f64::from(i32::MIN) || t > f64::from(i32::MAX) {
        i32::MIN
    } else {
        // The value is an integer in the range of i32, thus the cast is exact.
        t as i32
    }
}

/// The counter of the jiggle: `DCM2_jiggler` (16 bytes).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Jiggler {
    /// The numerator n (+0)
    pub numerator: i32,
    /// The period d (+4): the denominator of the factor
    pub period: i32,
    /// The start value of n (+8)
    pub start: i32,
    /// The byte +12. The constructor writes 1, and no function of the jiggle reads it.
    pub flag: bool,
}

impl Jiggler {
    /// `DCM2_jiggler(int d)` (0x665b20): n and the start are 1. The period 0 becomes 10.
    #[must_use]
    pub const fn new(period: i32) -> Self {
        Self {
            numerator: 1,
            period: if period == 0 { 10 } else { period },
            start: 1,
            flag: true,
        }
    }

    /// `reset()` (0x665b50): n becomes the start value.
    pub fn reset(&mut self) {
        self.numerator = self.start;
    }

    /// `reset(int start)` (0x665b60): n and the start value become `start`.
    pub fn reset_to(&mut self, start: i32) {
        self.numerator = start;
        self.start = start;
    }

    /// `reset(int period, int value)` (0x665b70): the period becomes `period`, and n becomes `value % period`, or 1
    /// for the remainder 0. The start value does not change.
    ///
    /// # Panics
    ///
    /// For the period 0 (the original divides by 0).
    pub fn reset_period(&mut self, period: i32, value: i32) {
        self.period = period;
        let n = value.wrapping_rem(period);
        self.numerator = if n == 0 { 1 } else { n };
    }

    /// `new_jiggle_number(int period)` (0x665b40): n becomes 1 and the period becomes `period`.
    pub fn new_jiggle_number(&mut self, period: i32) {
        self.numerator = 1;
        self.period = period;
    }

    /// `factor()` (0x665b90): n / d.
    #[must_use]
    pub fn factor(&self) -> f64 {
        f64::from(self.numerator) / f64::from(self.period)
    }

    /// `inc_jiggle_factor()` (0x665bb0): n becomes n + 1, and n + 1 − d if n + 1 is more than d (a signed compare).
    pub fn inc_jiggle_factor(&mut self) {
        let next = self.numerator.wrapping_add(1);
        self.numerator = if next > self.period {
            next.wrapping_sub(self.period)
        } else {
            next
        };
    }
}

/// The perturbation generator: `DCM2_perturbation_generator` (40 bytes) with the globals that it reads.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct PerturbationGenerator {
    /// The linear resolution L (manager globals +88, through +0)
    pub linear: f64,
    /// The angular resolution A (manager globals +96)
    pub angular: f64,
    /// The relative tolerance E (manager globals +104)
    pub epsilon: f64,
    /// The linear accuracy Lg (g2 globals +88, through +8)
    pub linear_accuracy: f64,
    /// The byte +16: add the translation
    pub translate: bool,
    /// The byte +17: add the rotation
    pub rotate: bool,
    /// The byte +18: use the box at g2 globals +24 in `minimum_distance`
    pub box_rule: bool,
    /// The byte +19: use the model box at g2 globals +72 in `minimum_distance`
    pub model_box_rule: bool,
    /// The model box at g2 globals +72 (through +8): option 1038100 makes it (refer to [`super::model_box`])
    pub model_box: Option<ModelBox>,
    /// The mode (+20): the turn of the translation vector
    pub mode: i32,
    /// The scale mode (+24): 1 adds a scale
    pub scale_mode: i32,
    /// The size (+32): the factor of the angle and of the translation
    pub size: f64,
}

impl PerturbationGenerator {
    /// `DCM2_perturbation_generator(mg, g2, size, rotate)` (0xb2a060): the translation byte is 1, the rotation byte
    /// is `rotate`, and the bytes +18 thru +27 are 0.
    #[must_use]
    pub fn new(globals: &Globals, size: f64, rotate: bool) -> Self {
        let r = &globals.resolutions;
        Self {
            linear: r.linear,
            angular: r.angular,
            epsilon: r.relative,
            linear_accuracy: globals.linear_accuracy,
            translate: true,
            rotate,
            box_rule: false,
            model_box_rule: false,
            model_box: globals.x2d_model_box,
            mode: 0,
            scale_mode: 0,
            size,
        }
    }

    /// `DCM2_perturbation_generator(translate, rotate, scale_type, mg, g2)` (0xb2a090): the mode 0, the scale mode
    /// `scale_type`, the size 1.0, and the bytes +18 and +19 clear.
    #[must_use]
    pub fn with_flags(globals: &Globals, translate: bool, rotate: bool, scale_mode: i32) -> Self {
        Self {
            translate,
            rotate,
            scale_mode,
            ..Self::new(globals, 1.0, rotate)
        }
    }

    /// `DCM2_perturbation_generator(mg, g2, size)` (0xb2a030): the qword 257 at +16 sets the translation and the
    /// rotation bytes.
    #[must_use]
    pub fn with_size(globals: &Globals, size: f64) -> Self {
        Self::new(globals, size, true)
    }

    /// `minimum_distance()` (0xb2a110): md = sqrt((Lg·L)/E). O(1).
    ///
    /// With the byte +19 and a model box (g2 globals +72) of more than one point, md = sqrt(D·L) with D the diagonal
    /// of the box (`mulsd` of D by L). The `sqrtsd` path and the `sqrt` call of a negative value give the same value.
    ///
    /// # Panics
    ///
    /// For a mode more than 0 or the byte +18: the box at g2 globals +24. The callers of the port
    /// (`DCM2_gm_jiggle` and `jiggle_unresolved_list`) give the mode 0 and the byte +18 clear. The other callers come
    /// with task B.3.
    #[must_use]
    pub fn minimum_distance(&self) -> f64 {
        let md = maths::sqrt((self.linear_accuracy * self.linear) / self.epsilon);
        assert!(
            self.mode <= 0 && !self.box_rule,
            "the boxes of minimum_distance come with task B.3"
        );
        match self.model_box {
            Some(b) if self.model_box_rule && b.count > 1 => maths::sqrt(b.diagonal() * self.linear),
            _ => md,
        }
    }

    /// `jiggle_components(a, &vec, &angle, &scale)` (0xb2a250): the translation vector, the angle term, and the
    /// scale term for the factor `a`, with s = a + 1. O(1).
    ///
    /// The mode turns the vector: 2 gives (y, −x), 3 gives −v, and 4 gives −(y, −x).
    #[must_use]
    pub fn jiggle_components(&self, a: f64) -> (Vec2, f64, f64) {
        let s = a + 1.0;
        let l = self.linear;
        let md = self.minimum_distance();
        let mut v = Vec2::new((md * s) * TRANSLATION_X, ((3.0 - s) * md) * TRANSLATION_Y);
        match self.mode {
            2 => v = Vec2::new(v.y, -v.x),
            3 => v = -v,
            4 => v = -Vec2::new(v.y, -v.x),
            _ => {}
        }
        let angle = (s * (l / (SPREAD * l))) * ANGLE;
        let scale = ((l / ((SPREAD * l) * TWO_PI)) * s) * SCALE;
        (v, angle, scale)
    }

    /// `make_transform1(centre, a)` (0xb2a430): the identity, then a rotation by `angle·size` around `centre`
    /// (`then_rotate` with L, A, and E), then the translation `vec·size`. With the scale mode 1, the transform then
    /// scales by `1 + scale` around the origin (`then_scale(const double &)`, 0xb186d0). O(1).
    #[must_use]
    pub fn make_transform1(&self, centre: Vec2, a: f64) -> Transform2d {
        let (v, angle, scale) = self.jiggle_components(a);
        let mut t = Transform2d::IDENTITY;
        if self.rotate {
            let (sin, cos) = maths::sincos(angle * self.size);
            t.then_rotate_composed(centre, sin, cos, self.linear, self.angular, self.epsilon);
        }
        if self.translate {
            t.then_translate(v * self.size);
        }
        if self.scale_mode == 1 {
            t.then_scale_factor(scale + 1.0);
        }
        t
    }

    /// The terms of `make_uni_aniso_transform` (0xb2a8a0) and `make_bi_aniso_transform` (0xb2a9d0) for the factor
    /// `a`, with s = a + 1: the translation `vec·size` ([`Self::jiggle_components`] with the mode 0, as the original
    /// computes it in place), the angle `(((L/(K·L))·s)·1.192837465)·size`, and q = `(L/((L·K)·2π))·s`, with K =
    /// 21959.04834. The bytes +16 and +17 have no effect on these two makers. O(1).
    #[must_use]
    pub fn aniso_terms(&self, a: f64) -> (Vec2, f64, f64) {
        let s = a + 1.0;
        let l = self.linear;
        let md = self.minimum_distance();
        let v = Vec2::new((md * s) * TRANSLATION_X, ((3.0 - s) * md) * TRANSLATION_Y);
        let q = (l / ((l * SPREAD) * TWO_PI)) * s;
        let angle = (((l / (SPREAD * l)) * s) * ANGLE) * self.size;
        (v * self.size, angle, q)
    }

    /// `make_uni_aniso_transform(centre, a, direction)` (0xb2a8a0): the transform of
    /// [`Transform2d::anisotropic_about`] around `centre` with the scale `q·0.42379533 + 1` along `direction` and 1.0
    /// across it ([`Self::aniso_terms`]). O(1).
    #[must_use]
    pub fn make_uni_aniso_transform(&self, centre: Vec2, a: f64, direction: Vec2) -> Transform2d {
        let (t, angle, q) = self.aniso_terms(a);
        let lambda = (q * SCALE) + 1.0;
        Transform2d::anisotropic_about(centre, direction, lambda, 1.0, angle, t)
    }

    /// `make_bi_aniso_transform(centre, a, direction)` (0xb2a9d0): as [`Self::make_uni_aniso_transform`], with the
    /// scale `0.42379533·q + 1` along `direction` and `q·0.71566631 + 1` across it. O(1).
    #[must_use]
    pub fn make_bi_aniso_transform(&self, centre: Vec2, a: f64, direction: Vec2) -> Transform2d {
        let (t, angle, q) = self.aniso_terms(a);
        let lambda1 = (SCALE * q) + 1.0;
        let lambda2 = (q * SCALE_ACROSS) + 1.0;
        Transform2d::anisotropic_about(centre, direction, lambda1, lambda2, angle, t)
    }

    /// `make_transform3(geometry, a)` (0xb2ab30): [`Self::make_transform1`] around the origin. The geometry argument
    /// has no effect. O(1).
    #[must_use]
    pub fn make_transform3(&self, a: f64) -> Transform2d {
        self.make_transform1(Vec2::ZERO, a)
    }

    /// `make_transform4(geometry, a, &o1, &o2, null)` (0xb2ad40): the transform of [`Self::make_transform3`] and the
    /// two offsets `(size·(md·s))·1.92837465` and `((md·s)·size)·1.564378219`, with s = a + 1. O(1).
    #[must_use]
    pub fn make_transform4(&self, a: f64) -> (Transform2d, f64, f64) {
        let s = a + 1.0;
        let v = self.minimum_distance() * s;
        let offset_1 = (self.size * v) * OFFSET_1;
        let offset_2 = (v * self.size) * OFFSET_2;
        (self.make_transform1(Vec2::ZERO, a), offset_1, offset_2)
    }
}

/// `DCM2_transform_2d::then_offset_1(&delta, &E)` (0xb18ac0) on the transform `slot` with the relative tolerance E:
/// the offset 1 becomes `offset_1 + delta` for the identity scale or a scale that is not invertible to E (slot 19). A
/// scale of kind 2 that is not isotropic (slot 16) changes nothing. Else the offset becomes `delta / λ + offset_1`
/// with λ the slot 26. O(1).
pub(crate) fn then_offset_1_of(slot: &mut Transform2d, delta: f64, epsilon: f64) {
    let scale = slot.scale;
    if scale.kind() == 0 || !scale.is_invertible(epsilon) {
        slot.offset_1 += delta;
        return;
    }
    if scale.kind() > 1 && !scale.is_isotropic() {
        return;
    }
    // The original adds the offset to the quotient: the addition commutes, thus the bits are the same.
    slot.offset_1 += delta / scale.iso_scale();
}

impl<F: Application> System<F> {
    /// `DCM2_geometry::apply_transform(T, false)` (slot 38, 0x5b1990) in the apply-transforms state. The byte
    /// `renorm` (g2 globals +9) is 0: the constructor of the g2 globals writes it, and the slice has no other
    /// writer.
    pub(crate) fn apply_transform(&mut self, g: Id<GNode>, t: &Transform2d) {
        let state = self.globals.apply_state;
        let r = self.globals.resolutions;
        self.geometry_mut(g)
            .slots
            .apply(state, t, false, r.angular, r.relative, false);
    }

    /// `DCM2_transform_2d::then_offset_1(&delta, &E)` (0xb18ac0) on the slot of the apply-transforms state: the
    /// offset 1 becomes `offset_1 + delta` for the identity scale or a scale that is not invertible to E (slot 19).
    /// A scale of kind 2 that is not isotropic (slot 16) changes nothing. Else the offset becomes
    /// `delta / λ + offset_1` with λ the slot 26.
    pub(crate) fn then_offset_1(&mut self, g: Id<GNode>, delta: f64) {
        let k = self.globals.apply_state.slot();
        let epsilon = self.globals.resolutions.relative;
        then_offset_1_of(&mut self.geometry_mut(g).slots.slots[k], delta, epsilon);
    }

    /// `DCM2_transform_2d::then_offset_2(&delta, &E)` (0xb18b70) on the slot of the apply-transforms state: the
    /// offset 2 changes as the offset 1 of [`Self::then_offset_1`]. `DCM2_geometry::then_offset_2(delta, false)`
    /// (0x5baef0) calls it on the same slot.
    pub(crate) fn then_offset_2(&mut self, g: Id<GNode>, delta: f64) {
        let k = self.globals.apply_state.slot();
        let epsilon = self.globals.resolutions.relative;
        let slot = &mut self.geometry_mut(g).slots.slots[k];
        let scale = slot.scale;
        if scale.kind() == 0 || !scale.is_invertible(epsilon) {
            slot.offset_2 += delta;
            return;
        }
        if scale.kind() > 1 && !scale.is_isotropic() {
            return;
        }
        slot.offset_2 += delta / scale.iso_scale();
    }

    /// `DCM2_gm_jiggle(geometry, factor, size, rotate, zero_offsets)` (0x5c25c0) for a point, a line, a circle, an
    /// ellipse, or a pattern.
    ///
    /// The transform of [`PerturbationGenerator::make_transform4`] goes into the slot of the apply-transforms state,
    /// unless "use best code" (manager globals +19) is set and the type bit has a bit of 0xF0000. A circle then gets
    /// the offset 1 `(r + o1) − r`, with the radius r read two times after the transform. An offset curve (the types 18
    /// thru 21) gets the offset 1 `(d + o1) − d` in the same way, with d its distance (slot 129 with `true`). An ellipse
    /// gets its two offsets from `System::jiggle_ellipse_offsets`. The pattern types 16 and 17 get their offset from
    /// `System::jiggle_pattern_offset`, and the type 25 gets its two offsets from `System::jiggle_pattern_2d_offsets`.
    /// A model box at g2 globals +72 (option 1038100) with more than one point and a diagonal more than L (`comisd`
    /// with `ja`) sets the byte +19 of the generator ([`PerturbationGenerator::minimum_distance`]).
    ///
    /// # Panics
    ///
    /// For an offset curve with no offset data, and for the panics of the offsets of the other types.
    pub fn gm_jiggle(&mut self, g: Id<GNode>, factor: f64, size: f64, rotate: bool, zero_offsets: bool) {
        let mut generator = PerturbationGenerator::new(&self.globals, size, rotate);
        if let Some(b) = generator.model_box
            && b.count > 1
            && b.diagonal() > generator.linear
        {
            generator.model_box_rule = true;
        }
        let (t, mut offset_1, mut offset_2) = generator.make_transform4(factor);
        if zero_offsets {
            offset_1 = 0.0;
            offset_2 = 0.0;
        }
        let geometry = self.geometry(g);
        let kind = geometry.kind;
        if !self.globals.use_best_code || geometry.type_bit & BEST_CODE_TYPES == 0 {
            self.apply_transform(g, &t);
        }
        match kind.0 {
            2 => {
                let sum = self.circle_radius(g, true) + offset_1;
                let delta = sum - self.circle_radius(g, true);
                self.then_offset_1(g, delta);
            }
            3 => self.jiggle_ellipse_offsets(g, offset_1, offset_2),
            16 | 17 => self.jiggle_pattern_offset(g, offset_1),
            25 => self.jiggle_pattern_2d_offsets(g, offset_1, offset_2),
            18..=21 => {
                let sum = self.offset_distance(g, true) + offset_1;
                let delta = sum - self.offset_distance(g, true);
                self.then_offset_1(g, delta);
            }
            _ => {}
        }
    }

    /// `DCM2_g_node::jiggle(jiggler, size, rotate)` (slot 244, 0x591920): a geometry that is not fixed or frozen
    /// (+140 more than 1, unsigned) gets [`Self::gm_jiggle`] with the factor of the jiggler. Then the jiggler counts
    /// one more. The result is `true` if the node moved.
    pub fn jiggle_g_node(&mut self, g: Id<GNode>, jiggler: &mut Jiggler, size: f64, rotate: bool) -> bool {
        if self.g_nodes[g].pattern.is_some() {
            // Slot 244 of a pattern node is its own function (0x79f570).
            return self.jiggle_pattern_node(g, jiggler, size, rotate);
        }
        // Slot 244 of a public variable and of the variable of a chain is `DCM2_variable_g_node::jiggle` (0xb7eb30).
        if self.is_variable_g(g) {
            return self.variable_g_jiggle(g, jiggler, size, rotate);
        }
        if self.is_app_set(g) {
            // Slot 244 of a set g node is its own function (0x9638c0 and 0x7345c0).
            return self.jiggle_set(g, jiggler, size, rotate);
        }
        if self.is_external_equal_dist(g) {
            // Slot 244 of a `DCM2_external_equal_dist` is its own function (0x4bd9c0).
            return self.external_equal_dist_jiggle(g, jiggler, size, rotate);
        }
        let node = &self.g_nodes[g];
        if self.geometries[node.geometry].type_bit & NOT_GEOMETRY != 0 || (node.fixed.0 as u32) <= 1 {
            return false;
        }
        let factor = jiggler.factor();
        self.gm_jiggle(g, factor, size, rotate, false);
        jiggler.inc_jiggle_factor();
        true
    }

    /// `DCM2_external_equal_dist::jiggle(jiggler, size, rotate)` (slot 244, 0x4bd9c0) of the size `g` of an external
    /// equal distance. The result is `true` if the value moved. O(1).
    ///
    /// A fixed size (+140 = 0) does not move. Else the generator makes `make_transform1((0, 0), factor)`, the jiggler
    /// counts one more, and the scalar freedom gets `set_value(value(true) + x, false)`, with x the x of the
    /// translation. The base function (0x591920) does not move the size, because its geometry type has a bit of
    /// 0xA703800, and it does not count.
    ///
    /// Measured with `gdb` in the `wide` model of the seed 6287 (size 30): the jiggle of the resolved list gives the
    /// numerator 3 to the size 52, and the next geometry gets 4.
    pub fn external_equal_dist_jiggle(&mut self, g: Id<GNode>, jiggler: &mut Jiggler, size: f64, rotate: bool) -> bool {
        if self.g_nodes[g].fixed == FixedState::FIXED {
            return false;
        }
        let generator = PerturbationGenerator::new(&self.globals, size, rotate);
        let factor = jiggler.factor();
        let t = generator.make_transform1(Vec2::new(0.0, 0.0), factor);
        jiggler.inc_jiggle_factor();
        let state = self.globals.apply_state;
        let scalar = self.equal_size_mut(g);
        let value = scalar.value_in(state);
        scalar.set_value_in(state, value + t.tx);
        true
    }

    /// The active jiggler of a partition, as `jiggle_resolved_list` selects it: the member jiggler after a reset,
    /// or the second jiggler with no reset when the byte +2812 is set. `second_jiggler` makes the second jiggler at
    /// its first use.
    fn select_jiggler(&mut self, p: Id<Partition>) -> Jiggler {
        let partition = &mut self.partitions[p];
        if partition.second_jiggler_active {
            *partition.second_jiggler.get_or_insert(Jiggler::new(SECOND_PERIOD))
        } else {
            partition.jiggler.reset();
            partition.jiggler
        }
    }

    /// Write the jiggler back to the partition: the member jiggler, or the second jiggler with the byte +2812.
    fn store_jiggler(&mut self, p: Id<Partition>, jiggler: Jiggler) {
        let partition = &mut self.partitions[p];
        if partition.second_jiggler_active {
            partition.second_jiggler = Some(jiggler);
        } else {
            partition.jiggler = jiggler;
        }
    }

    /// `DCM2_idimension_system::jiggle_resolved_list(size, null)` (0x64be80). O(n) in the nodes and the bonds.
    ///
    /// First the pass that flags the lines parallel to a split child of a fixed line
    /// ([`Self::lines_parallel_to_fixed_parents`]). For each node of the resolved list from the head, the node gets
    /// the numerator of the jiggler at +48 (also a fixed node), then [`Self::jiggle_g_node`], with the rotation only
    /// for a node with no flag of the pass. Then `DCM2_jiggle_misc` and `reset_int` on the resolved and the unresolved
    /// list.
    ///
    /// Then [`Self::jiggle_off_inequality_limits`] on the resolved list.
    ///
    /// The step that has no effect in the slice:
    ///
    /// - Slot 281 (`value_g_node`, 0x2775e0) gives null.
    ///
    /// Then slot 116 (`DCM2_d_node::jiggle_help_points`, 0x416d00) of each d node with the status 11 of the dimension
    /// list (+104), and then of the system dimension list (+144). Measured with `gdb` in `x2_comsol_mirror`: each
    /// COINCIDENT with a help vector on the circle end adds 1 to the numerator of the jiggler. The d nodes of the system
    /// dimension list (the new PARALLEL and PERPENDICULAR d nodes of `preprocess_pp_aligned`) get slot 116 with no help
    /// object.
    ///
    /// # Panics
    ///
    /// For a help point bit with no help object, and for a help parameter on a geometry that is not an ellipse (tasks
    /// G.7 and B.3).
    pub fn jiggle_resolved_list(&mut self, p: Id<Partition>, size: f64) {
        self.jiggle_resolved_list_flagged(p, size, None);
    }

    /// `DCM2_jiggle_off_inequality_limits(list, global_data)` (0x665780) on the resolved list. O(n·t) in the nodes and
    /// the cf nodes.
    ///
    /// For each node of the list from the head that is an inequality variable
    /// ([`Self::inequality_variable`]) and not a rho variable (slot 312): v is the value of the present state, and
    /// slot 92 (`measured_value(&m, null, null)`) of the v node of the variable (`variable_v`) measures m. With no v
    /// node, or a measure that fails, the node goes on. Else the variable gets m (`set_value(m, false, false)`), the
    /// first active cf nodes (the count +16) are examined, and the variable gets v again. The auto-reset flag of the
    /// walk only prevents a second visit of the same variable, and slot 309 of a variable gives the node itself.
    ///
    /// Measured with `gdb` in the ineq session 2155: the variable of an ANGLE between a fixed line with no cache and a
    /// line sends one `line_direction` here in each jiggle of the resolved list.
    ///
    /// With m, the walk of the active cf nodes stops at the first e node (slot 4) whose e node (slot 69) is a linear
    /// expression (slot 155), an inequality (slot 160), and has the equation object of the type 4: its
    /// `at_or_outside_bounds` (0x65bce0, [`Self::at_or_outside_bounds`]) gives the result. With the result `true`, the
    /// geometries of the v node get `invert_transform` (0x6656e0, `invert_off_limit_transform`): for a d node
    /// (slot 3, `a_d_node`) the g node of its first bond and then the g node of its second bond, for an r node the g
    /// node of its radius bond.
    pub fn jiggle_off_inequality_limits(&mut self, list: Id<NodeList<GNode>>) {
        let mut flagged = BTreeSet::new();
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if !self.is_variable_g(g) || !flagged.insert(g) {
                continue;
            }
            if !self.inequality_variable(g) || self.g_nodes[g].rho_variable.is_some() {
                continue;
            }
            let state = self.globals.apply_state;
            let value = self.variable_g_value_in(g, state);
            let measured = match self.variable_v(g) {
                Some(VNode::D(d)) => match self.d_measured_value_in_present_state(d) {
                    (true, m) => Some(m),
                    (false, _) => None,
                },
                Some(v @ VNode::R(_)) => self.removed_measured_value(v),
                None => None,
            };
            let Some(m) = measured else {
                continue;
            };
            self.variable_g_set_value_with(g, m, false);
            let outside = self.active_cfs(g).into_iter().any(|cf| {
                matches!(cf, Cf::Equation(e) if self.e_nodes[e].class == EClass::LinearInequality
                    && self.e_nodes[e].equation.kind == EType::RIGID_LINEAR_INEQUALITY
                    && self.at_or_outside_bounds(e))
            });
            self.variable_g_set_value_with(g, value, false);
            if !outside {
                continue;
            }
            match self.variable_v(g) {
                Some(VNode::D(d)) => {
                    let [h1, h2] = self.d_nodes[d].bonds;
                    let (a, b) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
                    self.invert_off_limit_transform(a, &mut flagged);
                    self.invert_off_limit_transform(b, &mut flagged);
                }
                Some(VNode::R(r)) => {
                    let circle = self.radius_bond_owner(r);
                    self.invert_off_limit_transform(circle, &mut flagged);
                }
                None => {}
            }
        }
    }

    /// `invert_transform(g, flag)` (0x6656e0) of `DCM2_jiggle_off_inequality_limits`: the set of `g` (`my_set`), or
    /// `g`, with no flag and a fixed state (+140) more than 1 gets the flag and slot 19 of its node data
    /// (`DCM2_g_node_data::invert_transform`, 0x5de3c0): the inverse of the transform of the present state of its
    /// geometry, if the geometry has no type bit of 0xA703800. The node data of a spline or a conic adds its own
    /// steps. O(1) for a geometry, plus the spline or the conic.
    fn invert_off_limit_transform(&mut self, g: Id<GNode>, flagged: &mut BTreeSet<Id<GNode>>) {
        let node = self.my_set(g).unwrap_or(g);
        if self.g_nodes[node].fixed.0 <= FixedState::FROZEN.0 || !flagged.insert(node) {
            return;
        }
        self.invert_one_transform(node);
    }

    /// `DCM2_idimension_system::jiggled_geometries_compute()` (0x634b20): `true` if the apply state (the dword +0 of
    /// the g2 globals) is 2, 5, 6, 12, 13 (`CSWTCH_2262`, the same bytes as `CSWTCH_846`), or 7 thru 9. The state 10
    /// gives `false`. O(1).
    ///
    /// The function first asks slot 26 of the `DCM2_evaluation` object at the partition +3280. Its only writer
    /// `set_evaluator` (0x65dfd0) has no caller (notes section 21), thus the pointer is null and the test does not
    /// occur.
    #[must_use]
    pub fn jiggled_geometries_compute(&self) -> bool {
        let state = self.globals.apply_state;
        state.slot() == 2 || (7..=9).contains(&state.0)
    }

    /// `DCM2_idimension_system::jiggle_resolved_list(size, flag)` (0x64be80) with the flag argument `flag`, the g
    /// nodes that have the flag. O(n) in the nodes and the bonds.
    ///
    /// The steps of [`Self::jiggle_resolved_list`], with these changes for a flag that is not null (decompiled lines
    /// 116 thru 128 and 158 thru 241): only a node with the flag gets the numerator at +48 and the jiggle, and
    /// `DCM2_jiggle_misc` gets the flag. Only a d node with the flag gets slot 116. The flag pass of the parallel
    /// lines, the selection of the jiggler (also its reset), `reset_int`, and the loop of slot 281 do not read the
    /// flag. `DCM2_last_chance_subdiag::lc_modify_transforms` gives the flag only to g nodes, thus no d node has it.
    ///
    /// # Panics
    ///
    /// Where [`Self::jiggle_resolved_list`] panics.
    pub fn jiggle_resolved_list_flagged(&mut self, p: Id<Partition>, size: f64, flag: Option<&BTreeSet<Id<GNode>>>) {
        let resolved = self.partitions[p].resolved;
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, resolved);
        if nodes.is_empty() {
            return;
        }
        let flagged = self.lines_parallel_to_fixed_parents(&nodes);
        let mut jiggler = self.select_jiggler(p);
        for &g in &nodes {
            if flag.is_some_and(|f| !f.contains(&g)) {
                continue;
            }
            self.g_nodes[g].number = jiggler.numerator;
            self.jiggle_g_node(g, &mut jiggler, size, !flagged.contains(&g));
        }
        self.store_jiggler(p, jiggler);
        self.jiggle_misc(resolved, &jiggler, size, flag);
        self.jiggle_off_inequality_limits(resolved);
        let unresolved = self.partitions[p].unresolved;
        for list in [resolved, unresolved] {
            for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
                self.g_nodes[g].number = 0;
            }
        }
        let k = super::edit::status_slot(self.globals.apply_state.0);
        let (dimensions, system) = (self.partitions[p].dimensions, self.partitions[p].system_dimensions);
        // Slot 116 of each resolved d node with the size √((L·Lg)/ε₁₀)·size (decompiled lines 158 to 241).
        let r = &self.globals.resolutions;
        let help_size = maths::sqrt((r.linear * self.globals.linear_accuracy) / r.relative) * size;
        for list in [dimensions, system] {
            for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
                // A flag holds only g nodes, thus no d node has it.
                if flag.is_none() && self.d_nodes[d].s_status[k] == RESOLVED {
                    self.jiggle_help_points(d, &mut jiggler, help_size);
                    self.store_jiggler(p, jiggler);
                }
            }
        }
    }

    /// `DCM2_jiggle_misc(list, jiggler, size, null, mg, g2)` (0x664f50) for the nodes of the slice. O(n) in the
    /// nodes and their bonds.
    ///
    /// 1. The circles: w = `maxsd(Lg, L + L)` and m = `cvttsd2si(sqrt((L·Lg)/E) / (d·w))`, with d the period. A count
    ///    for each value of +48 starts at 0. For each free circle (type 2) with +48 = i not 0 and the count c of i
    ///    less than m (signed): if c > 0, the circle gets the transform with the offset 1 `c·w`, and c increases.
    ///    Else c becomes 1. Thus only a second circle with the same i moves.
    /// 2. A point with one bond: the point copies the jiggle of its partner line, if the line has one bond with
    ///    an angle constraint (`DCM2_d_node::angle(false)`, 0x3fe120) and the same +48. The bond of the point is
    ///    then the only bond of the line, and no point-line constraint of the slice is an angle. Thus this step does
    ///    not occur in the slice, but the port keeps it.
    /// 3. A line with a PARALLEL bond to a split child of a fixed or frozen line in the same list: the split child
    ///    gets a jiggle with no rotation (the private function `jiggle_misc_line`).
    /// 4. The other types: an equal size (slot 270 of a `DCM2_equal_dist` is not the base function) gets the equal
    ///    size branch (the private function `jiggle_misc_equal_size`). For the other g nodes slot 270 is the base
    ///    function. Then slot 310 (`variable_g`) of a variable g node gives the node, and the node gets the variable
    ///    branch (the private function `jiggle_misc_variable`). Slot 310 of the other g nodes gives null.
    ///
    /// The steps 2 thru 4 are one loop over the nodes, in the order of the list. With a flag `flag` (the fourth
    /// argument, decompiled line 164), the loop skips each node with no flag. The step 1 of the circles does not read
    /// the flag.
    ///
    /// # Panics
    ///
    /// For the stops of the equal size branch (task B.4).
    pub fn jiggle_misc(
        &mut self,
        list: Id<NodeList<GNode>>,
        jiggler: &Jiggler,
        size: f64,
        flag: Option<&BTreeSet<Id<GNode>>>,
    ) {
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, list);
        if nodes.is_empty() {
            return;
        }
        let r = self.globals.resolutions;
        let lg = self.globals.linear_accuracy;
        let period = jiggler.period;
        let w = maxsd(lg, r.linear + r.linear);
        let m = cvttsd2si(maths::sqrt((r.linear * lg) / r.relative) / (f64::from(period) * w));
        let mut counts = vec![0_i32; usize::try_from(period).unwrap_or(0)];
        for &g in &nodes {
            let node = &self.g_nodes[g];
            if self.geometries[node.geometry].kind != GeometryKind::CIRCLE
                || (node.fixed.0 as u32) <= 1
                || node.number == 0
            {
                continue;
            }
            let i = usize::try_from(node.number - 1).expect("the index of a jiggle is not negative");
            let c = counts[i];
            if c >= m {
                continue;
            }
            if c > 0 {
                let mut t = Transform2d::IDENTITY;
                t.offset_1 = f64::from(c) * w;
                self.apply_transform(g, &t);
                counts[i] += 1;
            } else {
                counts[i] = c + 1;
            }
        }
        let has_flag = |g: &Id<GNode>| flag.is_none_or(|f| f.contains(g));
        for &g in nodes.iter().filter(|g| has_flag(g)) {
            match self.geometry(g).kind {
                GeometryKind::POINT => self.jiggle_point_with_one_bond(g, jiggler, size),
                GeometryKind::LINE => self.jiggle_misc_line(g, jiggler, size),
                _ if self.is_equal_dist(g) => self.jiggle_misc_equal_size(g, jiggler, size),
                _ if self.is_variable_g(g) => self.jiggle_misc_variable(g, jiggler, size),
                _ => {}
            }
        }
    }

    /// The line branch of `DCM2_jiggle_misc` (0x664f50, decompiled lines 169 thru 202, the disassembly 0x6652c0 thru
    /// 0x6653ac) for the line `g`. O(b) in the bonds of the line.
    ///
    /// For each of the first n bonds from the head (n is the active count +16): a PARALLEL (the type +236 is 4) whose
    /// other end is a line in the same list (+8) asks slot 48 (`parent`, [`Self::split_parent`]) of the other end. A
    /// parent that is fixed or frozen (+140 at most 1, unsigned) gives the jiggle of the other end: a copy of the
    /// jiggler with `reset(+48 of g)` and `inc_jiggle_factor`, then `DCM2_gm_jiggle(other, factor, size, false,
    /// false)`.
    ///
    /// The jiggle of the other end does not read the fixed state of the other end, and it does not change the
    /// jiggler of the caller. The original reads the count n again after each test of a parent (0x6653a2). No step
    /// of the loop changes it.
    ///
    /// Measured with `gdb` in `x2_comsol_polygon` (step 538): the lines cn 30 and cn 23 have a PARALLEL to the split
    /// children cn 31 and cn 36, whose parent cn 1 has +140 = 2. Thus no jiggle.
    fn jiggle_misc_line(&mut self, g: Id<GNode>, jiggler: &Jiggler, size: f64) {
        let node = &self.g_nodes[g];
        let count = usize::try_from(node.bond_counts.0[0]).unwrap_or(0);
        let (list, number) = (node.links.list(), node.number);
        for h in nodes_of(&self.bonds, &self.bond_lists, node.bonds)
            .into_iter()
            .take(count)
        {
            if self.d_nodes[self.bonds[h].d_node].kind != ConstraintKind::PARALLEL {
                continue;
            }
            let other = self.other_node(h);
            if self.geometry(other).kind != GeometryKind::LINE || self.g_nodes[other].links.list() != list {
                continue;
            }
            let fixed_parent = self
                .split_parent(other)
                .is_some_and(|parent| (self.g_nodes[parent].fixed.0 as u32) <= 1);
            if fixed_parent {
                // 0x665354 thru 0x66539d: a copy of the jiggler, `reset(+48 of g)`, `inc_jiggle_factor`, `factor`.
                let mut copy = *jiggler;
                copy.reset_to(number);
                copy.inc_jiggle_factor();
                self.gm_jiggle(other, copy.factor(), size, false, false);
            }
        }
    }

    /// The equal size branch of `DCM2_jiggle_misc` (0x664f50, decompiled lines 204 thru 281, the disassembly
    /// 0x6654e4 thru 0x665620) for the equal size `g`. O(h + b) in the hes nodes and the bonds of `g`.
    ///
    /// Slot 270 of a `DCM2_equal_dist` (`equal_dist`, 0x47f780) gives the node itself, thus it is not the base
    /// function, and the branch asks `DCM2_equal_size::defining` (0x487770, [`Self::equal_size_defining`]). With no
    /// defining hes node, the node gets no jiggle. Else, with the d node of the hes node (`dimension_node`, 0x486490),
    /// the jiggle needs all of these conditions:
    ///
    /// 1. The two bonds of the d node are passive (+52 is not 0, 0x66551f and 0x66552e).
    /// 2. The two graph nodes (`DCM2_g_node::graph_node`, 0x5e52e0: the set of a set member, else the node) are
    ///    different (0x66555f). The conditions 3 thru 5 read the graph nodes.
    /// 3. The integer +48 of the first end is not 0, and the second end has the same integer (0x66556f, 0x665577).
    /// 4. The two ends are points (0x66558a, 0x66559c).
    /// 5. One of the two ends has no active bond, or each end has exactly one active bond and the partners of their
    ///    first bonds have the same identity class (+144) more than 0 (0x6655af thru 0x665610).
    ///
    /// Then (`LABEL_29`, 0x66516f) the second end gets the numerator of a copy of the jiggler, after
    /// `inc_jiggle_factor` if its integer is the numerator, and slot 244 (`jiggle(copy, true, size)`, 0x6651bb).
    ///
    /// Measured with `gdb` (breakpoints at 0x665502, 0x665516, 0x665565, 0x66557d, 0x6655a2, 0x66516f, and 0x6651bb):
    ///
    /// - In `x2_comsol_mirror`, in the sixth and the seventh `re_evaluate`, `defining` gives a hes node whose two
    ///   bonds are passive, and the integers of the two ends are 3 and 2, then 4 and 3. Thus the condition 3 stops the
    ///   branch. In the `re_evaluate` calls 8 thru 11, `defining` gives null.
    /// - In `b4_equal_distance`, `b4_comsol`, `b4e_comsol_equal_lengths`, `b4e_comsol_shared_end`, and
    ///   `j1_b4_journal`, in each of the two `re_evaluate` calls, the two bonds are passive, the two ends are points
    ///   with the integer 1, the first end has no active bond and the second end has one, and slot 244 of the second
    ///   end follows.
    /// - In the generated models of the seeds 4558 and 8447 (the profile `comsol`), the two ends are points with the
    ///   same integer and one active bond each, and no jiggle follows (the identity classes of the partners).
    ///
    /// The other parts of the condition 5 come from the disassembly: an active count that is not 1 on an end, while
    /// the other end has one or more, jumps to 0x6651c8 (0x6655c7 and 0x6655d0). Partners of one identity class more
    /// than 0 jump to `LABEL_29` (0x665613). The conditions 1 thru 4 jump to 0x6651c8 (the disassembly 0x66551f thru
    /// 0x66559c), which gives no jiggle, as a null `defining`.
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::equal_size_defining`].
    fn jiggle_misc_equal_size(&mut self, g: Id<GNode>, jiggler: &Jiggler, size: f64) {
        let Some(d) = self.equal_size_defining(g) else {
            return;
        };
        // Each of the conditions 1 thru 4 that fails jumps to 0x6651c8, the target of the null `defining`: no jiggle.
        let [h1, h2] = self.d_nodes[d].bonds;
        if !(self.bonds[h1].passive && self.bonds[h2].passive) {
            return;
        }
        let [a, b] = [h1, h2].map(|h| self.graph_node(self.bonds[h].g_node));
        if a == b {
            return;
        }
        let (na, nb) = (self.g_nodes[a].number, self.g_nodes[b].number);
        if na == 0 || na != nb {
            return;
        }
        if [a, b].iter().any(|&x| self.geometry(x).kind != GeometryKind::POINT) {
            return;
        }
        let counts = [a, b].map(|x| self.g_nodes[x].bond_counts.0[0]);
        if !counts.contains(&0) {
            // 0x6655c7 and 0x6655d0: an active count that is not 1 jumps to 0x6651c8.
            if counts != [1, 1] {
                return;
            }
            // The identity class (+144) of the partner of the head bond of each end (0x6655d9 thru 0x665610). A
            // class of 0 or less (`jle`), or two different classes, jump to 0x6651c8. Else `LABEL_29` follows.
            let class = [a, b].map(|x| {
                let head = *nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[x].bonds)
                    .first()
                    .expect("an end with an active bond has a bond");
                self.g_nodes[self.other_node(head)].identity_class
            });
            if class[0] <= 0 || class[0] != class[1] {
                return;
            }
        }
        self.jiggle_misc_second_end(b, jiggler, size);
    }

    /// The variable branch of `DCM2_jiggle_misc` (0x664f50, decompiled lines 283 thru 310) for the variable g node
    /// `g`. O(1), plus the jiggle.
    ///
    /// Slot 310 (`variable_g`) of a `DCM2_variable_g_node` gives the node. `cf_of_variable_v` (0xb7c300) gives the cf
    /// node (+128) of `variable_v` (0xb7c0c0), and the v node (+56) of that cf node must be a d node (slot 3,
    /// `a_d_node`). Then slot 65 (`actual_d_node`, the d node itself) gives the d node, and the graph nodes
    /// (`DCM2_g_node::graph_node`, 0x5e52e0) of its two ends (the g node of the first bond +120, then of its pair
    /// +64) must be different and have the same integer +48, not 0. Then `LABEL_29` jiggles the second end
    /// ([`Self::jiggle_misc_second_end`]).
    ///
    /// `variable_v` gives the v node of the cf node +528 of a public variable or of the variable of a chain: the walk
    /// of the cf list (+344) skips the e nodes and, after the active cf nodes, the v node of +528 itself, thus it
    /// comes back to that v node. The r node of a variable from `DCM_add_vr` is not a d node.
    ///
    /// Measured with `gdb` in the CAD model of the seed 31414: in the jiggled compute of the `DCM_re_evaluate(1)` at
    /// the step 4386, `LABEL_29` (0x66516f) runs for a `DCM2_variable_g_node`, and slot 244 of a point follows with
    /// the factor 0.9 (`DCM2_gm_jiggle` from `DCM2_jiggle_misc`).
    fn jiggle_misc_variable(&mut self, g: Id<GNode>, jiggler: &Jiggler, size: f64) {
        let Some((VNode::D(d), _)) = self.variable_g_v_node(g) else {
            return;
        };
        let [h1, h2] = self.d_nodes[d].bonds;
        let [a, b] = [h1, h2].map(|h| self.graph_node(self.bonds[h].g_node));
        if a == b {
            return;
        }
        let (na, nb) = (self.g_nodes[a].number, self.g_nodes[b].number);
        if na != nb || na == 0 {
            return;
        }
        self.jiggle_misc_second_end(b, jiggler, size);
    }

    /// `LABEL_29` of `DCM2_jiggle_misc` (0x66516f): a copy of the jiggler, after `inc_jiggle_factor` if the integer
    /// +48 of `b` is its numerator. Then `b` gets the numerator as its integer, and slot 244 (`jiggle(copy, true,
    /// size)`, 0x6651bb). O(1), plus the jiggle.
    fn jiggle_misc_second_end(&mut self, b: Id<GNode>, jiggler: &Jiggler, size: f64) {
        let mut copy = *jiggler;
        if self.g_nodes[b].number == copy.numerator {
            copy.inc_jiggle_factor();
        }
        self.g_nodes[b].number = copy.numerator;
        self.jiggle_g_node(b, &mut copy, size, true);
    }

    /// The point branch of `DCM2_jiggle_misc` (0x664f50, the decompiled lines 250 thru 300).
    fn jiggle_point_with_one_bond(&mut self, g: Id<GNode>, jiggler: &Jiggler, size: f64) {
        let Some((d, partner)) = self.single_bond(g) else {
            return;
        };
        let partner_is_line = self.geometry(partner).kind == GeometryKind::LINE;
        if self.d_nodes[d].kind == ConstraintKind::COINCIDENT {
            if !partner_is_line {
                return;
            }
            if self.symmetry_with_perpendicular_axis(g, partner) {
                self.gm_jiggle(g, 0.5, size, true, false);
            }
        }
        if !partner_is_line {
            return;
        }
        let Some((line_d, _)) = self.single_bond(partner) else {
            return;
        };
        let angle = matches!(self.d_nodes[line_d].kind.0, 1 | 4 | 5 | 63);
        let index = self.g_nodes[g].number;
        if !angle || index != self.g_nodes[partner].number {
            return;
        }
        let mut copy = *jiggler;
        if index == copy.numerator {
            copy.inc_jiggle_factor();
        }
        self.g_nodes[g].number = copy.numerator;
        self.jiggle_g_node(g, &mut copy, size, true);
    }

    /// The d node and the partner of the only bond of a node: `None` unless the active count (+16 of the bond list)
    /// is 1.
    fn single_bond(&self, g: Id<GNode>) -> Option<(Id<super::nodes::DNode>, Id<GNode>)> {
        let node = &self.g_nodes[g];
        if node.bond_counts.0[0] != 1 {
            return None;
        }
        let h = *nodes_of(&self.bonds, &self.bond_lists, node.bonds).first()?;
        let pair = self.bonds[h].pair?;
        Some((self.bonds[h].d_node, self.bonds[pair].g_node))
    }

    /// `symmetry_with_perpendicular_axis(point, line)` (0x664e90): `true` if a symmetry star d node of `point` has an
    /// axis that is perpendicular to `line`. O(b) in the bonds of the walk.
    ///
    /// The walk reads the bonds of `point` from the head. It skips a bond that is not passive (+52 is not 1), and a
    /// bond whose pair bond is passive (+52 of the pair is not 0). For a d node with the mask 1 at +296 (a
    /// coincidence), the walk recurses on the node of the pair bond. For a d node of the type 40, the result is
    /// `perpendicular(axis, line)` with the axis of slot 287 (`symmetry_axis`, the third node of the star), if it is
    /// `true`.
    ///
    /// Measured with `gdb` in `x2_comsol_mirror` (n = 5410, the jiggle of the step 1441): the point cn 4, with one
    /// COINCIDENT to the line cn 5, gets the jiggle of the factor 0.5 at 0x6653ec.
    ///
    /// # Panics
    ///
    /// For a d node of the type 40 that is not a star d node of a symmetry star.
    fn symmetry_with_perpendicular_axis(&self, point: Id<GNode>, line: Id<GNode>) -> bool {
        let node = &self.g_nodes[point];
        for h in nodes_of(&self.bonds, &self.bond_lists, node.bonds) {
            let Some(pair) = self.bonds[h].pair else {
                continue;
            };
            if !self.bonds[h].passive || self.bonds[pair].passive {
                continue;
            }
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].flags & 1 != 0 {
                // `g1_internal_equal_support_bond` reaches this recursion, and its log agrees with the record.
                if self.symmetry_with_perpendicular_axis(self.bonds[pair].g_node, line) {
                    return true;
                }
            } else if self.d_nodes[d].kind.0 == 40 {
                let star = self
                    .symmetry_star_of_d(d)
                    .expect("a d node of the type 40 is a star d node of a symmetry star");
                if self.perpendicular(self.star_third_node(star), line) {
                    return true;
                }
            }
        }
        false
    }

    /// `DCM2_idimension_system::jiggle_unresolved_list(size)` (0x648b70). The jiggler gets no reset. O((n + b) log n)
    /// in the nodes and the bonds of the partition.
    ///
    /// 1. One `DCM2_seek_fixed_data` for all the walks. For each node of the unresolved list from the head, with no
    ///    flag of the data and no type bit of 0xA703800: if slot 94 (`unmovable(null)`) gives `true`, the walk
    ///    [`Self::seek_fixed`] gives the flag of the data to each node that an active bond connects to the node. If
    ///    the count of the unmovable nodes (+32) is then 1, the original calls `DCM2_gm_rigid_body_freedoms` on the
    ///    geometry of the last unmovable node (+40) and does not use the result (0x648e63 thru 0x648e85).
    /// 2. A `DCM2_perturbation_generator(mg, g2, size)` (0xb2a030). For each node from the head with no flag of the
    ///    data, no jiggle flag, and no type bit of 0xA703800: [`PerturbationGenerator::make_transform3`] with the
    ///    factor of the active jiggler (the member jiggler +3232, or the second jiggler with the byte +2812), the
    ///    walk [`Self::transform_unresolved`] with the jiggle flag, and `inc_jiggle_factor`.
    /// 3. The flags of the visited nodes go back to 0. The port keeps the flags in local sets.
    ///
    /// Thus a node of the unresolved list moves only if no fixed node connects to it. A trace of the original under
    /// `gdb` measures the first loop in `k2c_over_defined` (the list 5, 2, 1, 4: one walk from the fixed line 5 flags
    /// all four nodes with the count 3), in `o4_tangent_circles` (the list 1, 2, 4: one walk from the fixed line 1 with
    /// the count 2), and in `k2_over_defined_point` (the list 2, 3, 1, 4: one walk from the fixed point 2 with the count
    /// 3). It measures no call of `make_transform3` (0xb2ab30) there. `c8_over_defined_rectangle` has a group with no
    /// fixed node.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::seek_fixed`], [`Self::transform_unresolved`], and
    /// [`PerturbationGenerator::make_transform3`].
    pub fn jiggle_unresolved_list(&mut self, p: Id<Partition>, size: f64) {
        let unresolved = self.partitions[p].unresolved;
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, unresolved);
        let mut seek = SeekFixed::default();
        for &g in &nodes {
            if seek.marked.contains(&g) || self.geometry(g).type_bit & NOT_GEOMETRY != 0 {
                continue;
            }
            if self.unmovable(g) {
                self.seek_fixed(g, &mut seek);
            }
        }
        let generator = PerturbationGenerator::with_size(&self.globals, size);
        let mut jiggled = FlaggedNodes::new();
        for &g in &nodes {
            if seek.marked.contains(&g) || jiggled.contains(&g) || self.geometry(g).type_bit & NOT_GEOMETRY != 0 {
                continue;
            }
            let mut jiggler = self.unresolved_jiggler(p);
            let t = generator.make_transform3(jiggler.factor());
            self.transform_unresolved(g, t, &mut jiggled);
            jiggler.inc_jiggle_factor();
            self.store_jiggler(p, jiggler);
        }
    }

    /// The active jiggler of `jiggle_unresolved_list` (0x648b70) with no reset: the member jiggler (+3232), or with
    /// the byte +2812 the second jiggler (+3248), which the function makes with the period 11 at its first use. O(1).
    fn unresolved_jiggler(&mut self, p: Id<Partition>) -> Jiggler {
        let partition = &mut self.partitions[p];
        if partition.second_jiggler_active {
            *partition.second_jiggler.get_or_insert(Jiggler::new(SECOND_PERIOD))
        } else {
            partition.jiggler
        }
    }

    /// `DCM2_idimension_system::jiggle_and_recompute(regenerate, second, check, stop)` (0x2db520). The result is the
    /// result of the jiggled compute. O(n) plus the compute.
    ///
    /// 1. With `second`: the byte +2812 = 1, and the second jiggler (`second_jiggler`, 0x634bf0, makes it at its
    ///    first use) gets `reset(11, +2808)` (0x665b70). `DCM_check_type` gives `second` (refer to
    ///    [`Self::set_second_jiggle_factor_start`]).
    /// 2. `reset_for_compute(false)`, [`Self::jiggle_resolved_list`] (1.0), [`Self::jiggle_unresolved_list`] (1.0),
    ///    and `compute_resolved(true, false, false)`. With `stop`, a failed reset or compute returns `false` at once,
    ///    and the byte +2812 stays 1.
    ///    A failed reset without `stop` jiggles with no compute.
    /// 3. With `check`: `check_constraints_satisfied(1, false, +2813)`.
    /// 4. With `regenerate`: the regeneration of the parametrics, the splines, and the conics in the state 0
    ///    (`jiggle_regenerate`).
    /// 5. With `second`: the byte +2812 = 0.
    pub fn jiggle_and_recompute(
        &mut self,
        p: Id<Partition>,
        regenerate: bool,
        second: bool,
        check: bool,
        stop: bool,
    ) -> bool {
        if second {
            let partition = &mut self.partitions[p];
            partition.second_jiggler_active = true;
            let start = partition.second_jiggle_start;
            partition
                .second_jiggler
                .get_or_insert(Jiggler::new(SECOND_PERIOD))
                .reset_period(SECOND_PERIOD, start);
        }
        let result = if self.reset_for_compute(p, false) {
            self.jiggle_resolved_list(p, 1.0);
            self.jiggle_unresolved_list(p, 1.0);
            let computed = self.compute_resolved(p, true, false, false);
            if !computed && stop {
                return false;
            }
            computed
        } else {
            if stop {
                return false;
            }
            self.jiggle_resolved_list(p, 1.0);
            self.jiggle_unresolved_list(p, 1.0);
            false
        };
        if check {
            let complete = self.partitions[p].compute_complete;
            self.check_constraints_satisfied(p, 1, false, complete);
        }
        if regenerate {
            self.jiggle_regenerate(p);
        }
        if second {
            self.partitions[p].second_jiggler_active = false;
        }
        result
    }

    /// The step `regenerate` of `jiggle_and_recompute` (0x2db520, the decompiled lines 37 thru 44): in the state 0 of
    /// a `DCM2_apply_transforms` (which writes the old state back at its end), `regenerate_all_parametrics` and
    /// [`Self::regenerate_all_splines_and_conics`] `(false, true)`. A regenerated spline sends `DCM_spline_changed`.
    /// The byte +139 of the g2 globals is 1 during the step if the last command is not 8 or 9: its reader
    /// `transform` (0x631560) does not run here. O(n) plus the regenerate.
    ///
    /// # Panics
    ///
    /// For a parametric curve in the global data (+20, `DCM2_g_node_list::regenerate_parametrics`, task B.3), and for
    /// the stops of [`Self::regenerate_all_splines_and_conics`].
    fn jiggle_regenerate(&mut self, p: Id<Partition>) {
        self.use_g2(p);
        let old = self.globals.apply_state;
        self.globals.apply_state = ApplyState(0);
        assert!(
            self.partitions[p].global_data.parametrics == 0,
            "DCM2_g_node_list::regenerate_parametrics in jiggle_and_recompute (0x2db520) comes with task B.3"
        );
        self.regenerate_all_splines_and_conics(p, false, true);
        self.globals.apply_state = old;
    }

    /// `DCM2_idimension_system::set_second_jiggle_factor_start(start, &out)` (0x2dd450): the dword +2808 becomes
    /// `start`, and the result (`out`) is `start + n` for the n nodes of the resolved list (+72), thus `start` for an
    /// empty list. O(n).
    ///
    /// Measured with `gdb` in the API seed 2020: the four partitions of the check of
    /// `DCM_enquire_transform_from_initial` get the starts 1, 5, 8, and 59 with resolved lists of 3, 2, and 50 nodes.
    pub fn set_second_jiggle_factor_start(&mut self, p: Id<Partition>, start: i32) -> i32 {
        let resolved = self.partitions[p].resolved;
        self.partitions[p].second_jiggle_start = start;
        let n = nodes_of(&self.g_nodes, &self.g_lists, resolved).len();
        // The original counts with an `int` (0x2dd465 thru 0x2dd47f): the counter starts at `start + 1`, and each
        // node writes the counter to the result before the increment. Thus the last node writes `start + n`.
        start.wrapping_add(i32::try_from(n).unwrap_or(i32::MAX))
    }

    /// `DCM2_idim_sys_manager::set_second_jiggle_factor_starts()` (0x68a950, inline in `check`, 0x690a0f thru
    /// 0x690a66): if the manager byte +1120 is 0, each partition of the manager list from its head gets
    /// [`Self::set_second_jiggle_factor_start`] with the start 1, then the last result plus 2. Then the byte is 1.
    /// O(n).
    pub fn set_second_jiggle_factor_starts(&mut self) {
        if self.second_jiggle_starts_set {
            return;
        }
        let mut start = 1;
        for p in self.partition_list.clone() {
            let last = self.set_second_jiggle_factor_start(p, start);
            start = last.wrapping_add(2);
        }
        self.second_jiggle_starts_set = true;
    }

    /// `DCM2_idimension_system::compute_jiggled_from_solved(a1)` (0x64b630) for the slice: the jiggled compute in the
    /// state 12 + a1, after the normal compute. The result is the result of `jiggle_and_recompute(false, false,
    /// true, true)`. The state goes back to its old value. O(n) plus the compute.
    ///
    /// The steps, in sequence:
    ///
    /// 1. In the state 0 (`DCM2_apply_transforms(0)`): `store_conic_and_spline_positions`.
    /// 2. The stack of the sizes of the equal distances (`stack_equal_dist_sizes`). The jiggled compute in the
    ///    state 12 + a1, then the old state again, and `set_size` of each size of the stack from the top.
    /// 3. `restore_conic_and_spline_positions`: the curve of each spline is the copy of the step 1 again.
    /// 4. `regenerate_parametrics_to_normal_compute` on the resolved, the unknown, and the unresolved list.
    /// 5. `store_conic_and_spline_positions` in the old state.
    /// 6. `restore_variable_dimensions` (0x8210e0).
    ///
    /// The steps 1, 3, and 5 need a spline or a conic in the global data. The steps that have no effect in the slice:
    /// `set_stored_inverted` and `restore_stored_inverted` of the circles (the port does not keep the inversion flags at
    /// geometry +376). `gdb` measured the steps 1 thru 5 of a spline in the CAD models of the seeds 11172, 7826, 868,
    /// 1186, and 1577 (refer to [`super::spline_reset`]).
    pub fn compute_jiggled_from_solved(&mut self, p: Id<Partition>, a1: bool) -> bool {
        let old = self.globals.apply_state;
        self.globals.apply_state = ApplyState(0);
        self.store_conic_and_spline_positions(p);
        let sizes = self.stack_equal_dist_sizes(p);
        self.globals.apply_state = ApplyState(12 + i32::from(a1));
        let result = self.jiggle_and_recompute(p, false, false, true, true);
        self.globals.apply_state = old;
        for &(g, size) in sizes.iter().rev() {
            self.equal_scalar_set_size(g, size);
        }
        self.restore_conic_and_spline_positions(p);
        self.regenerate_parametrics_to_normal_compute(p);
        self.store_conic_and_spline_positions(p);
        self.restore_variable_dimensions(p);
        result
    }

    /// The stack of the sizes of `compute_jiggled_from_solved` (0x64b630, decompiled lines 120 thru 270), in the
    /// sequence of the pushes. O(n) in the g nodes of the two lists.
    ///
    /// Each node of the resolved list (+72) and then of the unresolved list (+80), from the head, whose slot 270
    /// (`equal_dist`) is not null ([`Self::is_equal_dist`]; slot 271 `equal_angle` is the base function for each
    /// class) gives its equal scalar (slot 268, the node itself). With the byte +560 clear, the pair of the node and
    /// its size (slot 377, [`Self::equal_scalar_size`]) goes onto the stack. After the jiggled compute, each pair from
    /// the top gets `DCM2_equal_scalar::set_size` (slot 337, [`Self::equal_scalar_set_size`]) in the old state.
    /// Measured with `gdb` in the CAD model of the seed 22658 (size 30): the write of the scalar freedom in
    /// `set_size` is the last write before `DCM2_rig::rigid_set` reads the size in `set_not_consistent`.
    fn stack_equal_dist_sizes(&self, p: Id<Partition>) -> Vec<(Id<GNode>, f64)> {
        let q = &self.partitions[p];
        let mut stack = Vec::new();
        for list in [q.resolved, q.unresolved] {
            for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
                if self.is_equal_dist(g) && !self.equal_size(g).scalar_size {
                    stack.push((g, self.equal_scalar_size(g)));
                }
            }
        }
        stack
    }

    /// `DCM2_g_node_list::restore_variable_dimensions` (0x8210e0) of the lists +56, +72, and +80 of `p`, at the end of
    /// `compute_jiggled_from_solved` (0x64b630). O(n) in the g nodes of the lists.
    ///
    /// Each public variable of a d node writes its value in the present state into the dimension data of the d node
    /// (slot 936 of `variable_v`, `set_dimension_value(value, false)`). The value has no start sign. Thus a distance
    /// variable with the start sign 1 gets the positive value, which `set_value` (0xb7d820) wrote as the negative
    /// value (measured in `cb_variables` with a `gdb` break on `DCM2_dimension_data::set_value`, 0x3849a0). The
    /// variable of an r node writes its value into the dimension data of the r node (slot 117 of the r node,
    /// `DCM2_v_node::set_dimension_value`, 0xb85b00). `gdb` measured the write in the `ineq` session of the seed 156
    /// with a watchpoint on the value (+48) of the RADIUS with a variable: each compute of a solve writes the jiggled
    /// value, and this function writes the start value 1.35 again, which the transmit of the next `re_evaluate` shows.
    ///
    /// The variable of the terms of a p node has a PARAMETER_VALUE (46) d node: its slot 117 writes the value into the
    /// help parameter of the end of the bond of the free p node, not into the dimension data
    /// ([`Self::var_para_set_dimension_value`]). `gdb` measured the write in the `api` session of the seed 4601 with a
    /// watchpoint on the help parameter of the COINCIDENT 15: the solved value of the variable goes to slot 0 of the
    /// help parameter, and `dimension_parameter_update` then sends it.
    pub(crate) fn restore_variable_dimensions(&mut self, p: Id<Partition>) {
        let partition = &self.partitions[p];
        for list in [partition.unknown, partition.resolved, partition.unresolved] {
            for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
                let Some(public) = &self.g_nodes[g].public_variable else {
                    continue;
                };
                match public.dimension {
                    Some(VNode::D(d)) => {
                        let value = self.variable_g_value_in(g, self.globals.apply_state);
                        if self.var_para_pnode(d).is_some() {
                            self.var_para_set_dimension_value(d, value);
                        } else {
                            self.d_nodes[d].data.set_value(value);
                        }
                    }
                    Some(VNode::R(r)) => {
                        let value = self.variable_g_value_in(g, self.globals.apply_state);
                        self.r_nodes[r].data.set_value(value);
                    }
                    None => {}
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::view::ApplyState;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;

    /// The internal status 10 (`NOT_CHANGED`): `g_hit` of `DCM2_transform_unresolved_data` (0x26b630) accepts it.
    const NOT_CHANGED_STATUS: i32 = 10;

    /// `then_offset_1` (0xb18ac0) of the identity scale adds the offset to the offset 1, two times in sequence.
    #[test]
    fn then_offset_1_of_the_identity_adds_the_offset() {
        let mut t = Transform2d::IDENTITY;
        then_offset_1_of(&mut t, 0.25, 1e-15);
        then_offset_1_of(&mut t, 0.5, 1e-15);
        assert_eq!(t.offset_1.to_bits(), 0.75_f64.to_bits());
        assert_eq!(t.offset_2.to_bits(), 0.0_f64.to_bits());
    }

    fn system(shapes: &[(usize, Shape)]) -> (System<TestApp>, Vec<Id<GNode>>) {
        let mut app = TestApp::default();
        app.shapes.extend(shapes.iter().copied());
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let ids = shapes
            .iter()
            .map(|&(a, _)| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        s.app.take_log();
        (s, ids)
    }

    #[test]
    fn the_jiggler_counts_to_the_period_and_starts_again() {
        let mut j = Jiggler::new(0);
        assert_eq!((j.numerator, j.period, j.start), (1, 10, 1));
        assert_eq!(j.factor(), 0.1);
        for _ in 0..9 {
            j.inc_jiggle_factor();
        }
        assert_eq!((j.numerator, j.factor()), (10, 1.0));
        j.inc_jiggle_factor();
        assert_eq!(j.numerator, 1);
        j.numerator = 7;
        j.reset();
        assert_eq!(j.numerator, 1);
        assert_eq!(Jiggler::new(SECOND_PERIOD).factor(), 1.0 / 11.0);
        // reset(int) also moves the start. reset(int, int) gives value % period, and 1 for 0.
        j.reset_to(4);
        j.inc_jiggle_factor();
        j.reset();
        assert_eq!((j.numerator, j.start), (4, 4));
        j.reset_period(11, 25);
        assert_eq!((j.numerator, j.period, j.start), (3, 11, 4));
        j.reset_period(11, 22);
        assert_eq!(j.numerator, 1);
        j.new_jiggle_number(7);
        assert_eq!((j.numerator, j.period), (1, 7));
    }

    #[test]
    fn the_truncation_follows_cvttsd2si() {
        assert_eq!(cvttsd2si(10_607.9), 10_607);
        assert_eq!(cvttsd2si(-2.5), -2);
        assert_eq!(cvttsd2si(f64::NAN), i32::MIN);
        assert_eq!(cvttsd2si(3.0e9), i32::MIN);
    }

    fn generator() -> PerturbationGenerator {
        let mut g = PerturbationGenerator::new(&Globals::new(1.0e-8, 1000.0), 1.0, true);
        g.linear_accuracy = 1.110_223_024_625_156_5e-12;
        g
    }

    #[test]
    fn the_components_use_the_minimum_distance_in_the_translation() {
        let g = generator();
        let md = g.minimum_distance();
        assert_eq!(md, maths::sqrt((g.linear_accuracy * g.linear) / g.epsilon));
        let (v, angle, scale) = g.jiggle_components(0.1);
        let s = 0.1 + 1.0;
        assert_eq!(v, Vec2::new((md * s) * TRANSLATION_X, ((3.0 - s) * md) * TRANSLATION_Y));
        assert_eq!(angle, (s * (g.linear / (SPREAD * g.linear))) * ANGLE);
        assert_eq!(scale, ((g.linear / ((SPREAD * g.linear) * TWO_PI)) * s) * SCALE);
        // The interpretation F2 of the notes (s·s) gives other bits.
        assert_ne!(v.x, (s * s) * TRANSLATION_X);
        // A negative mode has no turn and no box rule.
        assert_eq!(PerturbationGenerator { mode: -1, ..g }.jiggle_components(0.1).0, v);
    }

    #[test]
    #[should_panic(expected = "task B.3")]
    fn a_mode_more_than_0_needs_the_boxes() {
        let _ = PerturbationGenerator { mode: 2, ..generator() }.jiggle_components(0.1);
    }

    #[test]
    fn the_factor_across_the_direction_has_the_bits_of_the_original() {
        assert_eq!(SCALE_ACROSS.to_bits(), 0x3fe6_e6bd_0889_9164);
    }

    #[test]
    fn the_aniso_transforms_move_the_centre_by_the_translation() {
        let g = PerturbationGenerator::with_flags(&Globals::new(1.0e-8, 1000.0), false, false, 2);
        let g = PerturbationGenerator {
            linear_accuracy: 1.110_223_024_625_156_5e-12,
            ..g
        };
        let centre = Vec2::new(3.0, -2.0);
        let e = Vec2::new(0.6, 0.8);
        let (t, angle, q) = g.aniso_terms(0.5);
        let uni = g.make_uni_aniso_transform(centre, 0.5, e);
        let bi = g.make_bi_aniso_transform(centre, 0.5, e);
        assert_eq!(
            uni.scale,
            crate::model::transform::Scale::Orth {
                lambda1: (q * SCALE) + 1.0,
                lambda2: 1.0,
                e
            }
        );
        assert_eq!(
            bi.scale,
            crate::model::transform::Scale::Orth {
                lambda1: (SCALE * q) + 1.0,
                lambda2: (q * SCALE_ACROSS) + 1.0,
                e
            }
        );
        assert_eq!((uni.s, uni.c), maths::sincos(angle));
        for tr in [uni, bi] {
            let moved = tr.apply(centre) - centre;
            assert!((moved - t).length() < 1.0e-15, "{moved:?} {t:?}");
        }
    }

    #[test]
    fn the_scale_mode_1_scales_the_rotation_around_the_origin() {
        let g = PerturbationGenerator::with_flags(&Globals::new(1.0e-8, 1000.0), false, true, 1);
        let g = PerturbationGenerator {
            linear_accuracy: 1.110_223_024_625_156_5e-12,
            ..g
        };
        let centre = Vec2::new(3.0, -2.0);
        let (_, angle, scale) = g.jiggle_components(0.5);
        let mut expected = Transform2d::IDENTITY;
        let (sin, cos) = maths::sincos(angle);
        expected.then_rotate_composed(centre, sin, cos, g.linear, g.angular, g.epsilon);
        expected.tx *= scale + 1.0;
        expected.ty *= scale + 1.0;
        expected.scale = crate::model::transform::Scale::Iso(scale + 1.0);
        assert_eq!(g.make_transform1(centre, 0.5), expected);
    }

    #[test]
    fn transform4_gives_the_offsets_and_a_rotation_then_a_translation() {
        let g = generator();
        let (t, o1, o2) = g.make_transform4(0.2);
        let v = g.minimum_distance() * 1.2;
        assert_eq!(o1, (1.0 * v) * OFFSET_1);
        assert_eq!(o2, (v * 1.0) * OFFSET_2);
        let (vec, angle, _) = g.jiggle_components(0.2);
        let mut expected = Transform2d::IDENTITY;
        let (sin, cos) = maths::sincos(angle);
        expected.then_rotate_composed(Vec2::ZERO, sin, cos, g.linear, g.angular, g.epsilon);
        expected.then_translate(vec);
        assert_eq!(t, expected);
        assert_eq!(g.make_transform3(0.2), expected);
        // Without the rotation byte, the transform is a translation only.
        let still = PerturbationGenerator { rotate: false, ..g };
        assert_eq!((still.make_transform3(0.2).c, still.make_transform3(0.2).s), (1.0, 0.0));
    }

    #[test]
    fn a_free_node_moves_into_the_slot_of_the_state_and_a_fixed_node_does_not() {
        let (mut s, ids) = system(&[
            (1, Shape::Point([1.0, 2.0])),
            (2, Shape::Circle([0.0, 0.0], 3.0)),
            (3, Shape::Point([5.0, 5.0])),
        ]);
        s.fix(ids[2]);
        s.app.take_log();
        s.globals.apply_state = ApplyState(12);
        let mut j = Jiggler::new(10);
        assert!(s.jiggle_g_node(ids[0], &mut j, 1.0, true));
        assert!(s.jiggle_g_node(ids[1], &mut j, 1.0, true));
        assert!(!s.jiggle_g_node(ids[2], &mut j, 1.0, true));
        assert_eq!(j.numerator, 3);
        let generator = PerturbationGenerator::new(&s.globals, 1.0, true);
        let (t1, ..) = generator.make_transform4(0.1);
        assert_eq!(s.geometry(ids[0]).slots.slots[2], t1);
        assert_eq!(s.geometry(ids[0]).slots.slots[0], Transform2d::IDENTITY);
        // The circle gets the transform of the factor 0.2 and the offset (r + o1) − r.
        let (t2, o1, _) = generator.make_transform4(0.2);
        let circle = s.geometry(ids[1]).slots.slots[2];
        assert_eq!((circle.c, circle.s, circle.tx, circle.ty), (t2.c, t2.s, t2.tx, t2.ty));
        assert_eq!(circle.offset_1, (3.0 + o1) - 3.0);
        assert_eq!(s.geometry(ids[2]).slots.slots[2], Transform2d::IDENTITY);
        assert!(s.app.take_log().is_empty());
    }

    /// Three lines: the fixed line 1, its split child 2, and the line 3 with a PARALLEL (10) to the line 2. The lines
    /// 2 and 3 are in the resolved list, the line 3 at the head. The result is the system and the three lines.
    fn split_child_of_a_fixed_line() -> (System<TestApp>, [Id<GNode>; 3]) {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Line([0.0, 0.0], [1.0, 0.0])),
            (2, Shape::Line([0.0, 0.0], [1.0, 0.0])),
            (3, Shape::Line([0.0, 1.0], [1.0, 0.0])),
        ]);
        app.dimensions.insert(10, (dcm_types::enums::DType::Parallel, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2, 3].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a line"));
        s.add_d(AppPtr::from_addr(10), g[1], g[2]).expect("a parallel");
        s.split_nodes.parent.insert(g[1], g[0]);
        s.g_nodes[g[0]].fixed = crate::system::nodes::FixedState(0);
        let main = s.main;
        let resolved = s.partitions[main].resolved;
        for x in [g[1], g[2]] {
            crate::model::list::move_to_list(&mut s.g_nodes, &mut s.g_lists, x, Some(resolved), None);
        }
        s.app.take_log();
        (s, g)
    }

    #[test]
    fn a_line_parallel_to_a_split_child_of_a_fixed_line_jiggles_with_no_rotation() {
        let (mut s, g) = split_child_of_a_fixed_line();
        // The bond of the line 3 is passive, thus the line step of `DCM2_jiggle_misc` does not read it. The walk of
        // the flag pass reads all bonds.
        let h = s.bond_lists[s.g_nodes[g[2]].bonds]
            .head()
            .expect("the bond of the line 3");
        s.passify_bond(h);
        s.globals.apply_state = ApplyState(12);
        s.jiggle_resolved_list(s.main, 1.0);
        for x in [g[1], g[2]] {
            let t = s.geometry(x).slots.slots[2];
            assert_eq!((t.c, t.s), (1.0, 0.0));
            assert_ne!((t.tx, t.ty), (0.0, 0.0));
        }
        // Without a fixed parent, the two lines turn.
        let (mut s, g) = split_child_of_a_fixed_line();
        let h = s.bond_lists[s.g_nodes[g[2]].bonds]
            .head()
            .expect("the bond of the line 3");
        s.passify_bond(h);
        s.g_nodes[g[0]].fixed = crate::system::nodes::FixedState(2);
        s.globals.apply_state = ApplyState(12);
        s.jiggle_resolved_list(s.main, 1.0);
        for x in [g[1], g[2]] {
            assert_ne!(s.geometry(x).slots.slots[2].c, 1.0);
        }
    }

    #[test]
    fn the_line_step_of_jiggle_misc_reads_the_parent_of_a_parallel_line() {
        // The parent of the split child is not fixed or frozen (+140 = 2): no jiggle, as measured in
        // `x2_comsol_polygon`.
        let jiggler = Jiggler::new(10);
        let (mut s, g) = split_child_of_a_fixed_line();
        s.globals.apply_state = ApplyState(12);
        s.g_nodes[g[0]].fixed = crate::system::nodes::FixedState(2);
        s.jiggle_misc_line(g[2], &jiggler, 1.0);
        // A line in another list gives no test.
        s.g_nodes[g[0]].fixed = crate::system::nodes::FixedState(0);
        let unknown = s.partitions[s.main].unknown;
        crate::model::list::move_to_list(&mut s.g_nodes, &mut s.g_lists, g[1], Some(unknown), None);
        s.jiggle_misc_line(g[2], &jiggler, 1.0);
        for x in g {
            assert_eq!(s.geometry(x).slots.slots[2], Transform2d::IDENTITY);
        }
    }

    #[test]
    fn a_parallel_to_a_split_child_of_a_fixed_line_jiggles_the_split_child() {
        let (mut s, g) = split_child_of_a_fixed_line();
        s.globals.apply_state = ApplyState(12);
        s.g_nodes[g[2]].number = 3;
        let jiggler = Jiggler::new(10);
        s.jiggle_misc_line(g[2], &jiggler, 1.0);
        // The copy of the jiggler starts at +48 = 3 of the line 3, and counts one more: the factor is 4/10.
        let (t, _, _) = PerturbationGenerator::new(&s.globals, 1.0, false).make_transform4(0.4);
        let child = s.geometry(g[1]).slots.slots[2];
        assert_eq!((child.c, child.s, child.tx, child.ty), (t.c, t.s, t.tx, t.ty));
        assert_eq!((child.c, child.s), (1.0, 0.0));
        for x in [g[0], g[2]] {
            assert_eq!(s.geometry(x).slots.slots[2], Transform2d::IDENTITY);
        }
    }

    #[test]
    fn the_resolved_list_resets_the_member_jiggler_and_keeps_the_count() {
        let (mut s, ids) = system(&[(1, Shape::Point([1.0, 2.0])), (2, Shape::Point([3.0, 0.0]))]);
        let main = s.main;
        let resolved = s.partitions[main].resolved;
        for &g in &ids {
            crate::model::list::move_to_list(&mut s.g_nodes, &mut s.g_lists, g, Some(resolved), None);
        }
        s.partitions[main].jiggler.numerator = 6;
        s.globals.apply_state = ApplyState(12);
        s.jiggle_resolved_list(main, 1.0);
        assert_eq!(s.partitions[main].jiggler.numerator, 3);
        assert!(ids.iter().all(|&g| s.g_nodes[g].number == 0));
        // The head of the list (the last move) gets the factor 0.1.
        let generator = PerturbationGenerator::new(&s.globals, 1.0, true);
        let head = nodes_of(&s.g_nodes, &s.g_lists, resolved)[0];
        assert_eq!(s.geometry(head).slots.slots[2], generator.make_transform3(0.1));
        // The second jiggler gets no reset.
        s.partitions[main].second_jiggler_active = true;
        s.jiggle_resolved_list(main, 1.0);
        assert_eq!(s.partitions[main].second_jiggler.map(|j| j.numerator), Some(3));
        assert_eq!(s.partitions[main].jiggler.numerator, 3);
        s.jiggle_unresolved_list(main, 1.0);
    }

    #[test]
    fn each_resolved_help_vector_of_the_two_dimension_lists_increments_the_jiggler() {
        let (mut s, ids) = system(&[(1, Shape::Point([1.0, 2.0])), (2, Shape::Point([3.0, 0.0]))]);
        s.app.dimensions.insert(10, (dcm_types::enums::DType::Distance, 3.0));
        let main = s.main;
        let resolved = s.partitions[main].resolved;
        for &g in &ids {
            crate::model::list::move_to_list(&mut s.g_nodes, &mut s.g_lists, g, Some(resolved), None);
        }
        let distance = s.add_d(AppPtr::from_addr(10), ids[0], ids[1]).expect("a distance");
        let system = s.partitions[main].system_dimensions;
        let parallel = s.make_constraint(ids[0], ids[1], crate::model::kinds::ConstraintKind::PARALLEL, system);
        let k = super::super::edit::status_slot(s.globals.apply_state.0);
        for d in [distance, parallel] {
            let data = &mut s.d_nodes[d].data;
            data.help_points[1] = true;
            data.vectors[1] = crate::model::help_vector::VectorEnd::new(GeometryKind::POINT);
            s.d_nodes[d].s_status[k] = RESOLVED;
        }
        s.jiggle_resolved_list(main, 1.0);
        // The two points give 3, and each help vector adds 1.
        assert_eq!(s.partitions[main].jiggler.numerator, 5);
        // A d node that is not resolved does not change the jiggler.
        s.d_nodes[parallel].s_status[k] = crate::model::status::NodeStatus::Unresolved as i32;
        s.jiggle_resolved_list(main, 1.0);
        assert_eq!(s.partitions[main].jiggler.numerator, 4);
    }

    /// The fixed point 1 and the free point 2 with a distance, and the free point 3 with no bond, in the unresolved list
    /// of the main partition in the state 12. The result is the system and the three g nodes.
    fn unresolved() -> (System<TestApp>, Vec<Id<GNode>>) {
        let (mut s, ids) = system(&[
            (1, Shape::Point([0.0, 0.0])),
            (2, Shape::Point([3.0, 0.0])),
            (3, Shape::Point([9.0, 0.0])),
        ]);
        s.app.dimensions.insert(10, (dcm_types::enums::DType::Distance, 3.0));
        s.add_d(AppPtr::from_addr(10), ids[0], ids[1])
            .expect("add_d gives a node");
        s.fix(ids[0]);
        let main = s.main;
        let list = s.partitions[main].unresolved;
        for &g in &ids {
            crate::model::list::move_to_list(&mut s.g_nodes, &mut s.g_lists, g, Some(list), None);
        }
        s.globals.apply_state = ApplyState(12);
        s.app.take_log();
        (s, ids)
    }

    #[test]
    fn a_fixed_node_keeps_its_group_in_the_unresolved_list() {
        let (mut s, ids) = unresolved();
        // Without the free point 3, each node connects to the fixed point 1, thus no node moves.
        let main = s.main;
        crate::model::list::move_to_list(&mut s.g_nodes, &mut s.g_lists, ids[2], None, None);
        s.partitions[main].jiggler.numerator = 4;
        s.jiggle_unresolved_list(main, 1.0);
        assert_eq!(s.partitions[main].jiggler.numerator, 4);
        assert!(
            ids.iter()
                .all(|&g| s.geometry(g).slots.slots[2] == Transform2d::IDENTITY)
        );
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn a_group_with_no_fixed_node_gets_the_transform_of_the_jiggler() {
        let (mut s, ids) = unresolved();
        let main = s.main;
        for &g in &ids {
            s.set_g_status(g, NOT_CHANGED_STATUS);
        }
        s.partitions[main].jiggler.numerator = 4;
        let factor = s.partitions[main].jiggler.factor();
        s.jiggle_unresolved_list(main, 1.0);
        // Only the free point 3 moves: the walk from the fixed point 1 flags the points 1 and 2.
        let generator = PerturbationGenerator::with_size(&s.globals, 1.0);
        assert_eq!(s.geometry(ids[2]).slots.slots[2], generator.make_transform3(factor));
        assert!(
            ids[..2]
                .iter()
                .all(|&g| s.geometry(g).slots.slots[2] == Transform2d::IDENTITY)
        );
        assert_eq!(
            s.partitions[main].jiggler.numerator, 5,
            "one walk increments the jiggler"
        );
        // The second jiggler starts with the period 11 and gets no reset.
        s.partitions[main].second_jiggler_active = true;
        s.jiggle_unresolved_list(main, 1.0);
        assert_eq!(s.partitions[main].second_jiggler.map(|j| j.numerator), Some(2));
        assert_eq!(s.partitions[main].jiggler.numerator, 5);
    }

    /// The jiggle of the unresolved list in the step 62 of `c8_over_defined_rectangle`, measured with `gdb`: the
    /// factor 0.4 at the call of `make_transform3` (0x648cec), and the transform at `transform_geometry` (0x591660)
    /// for the nodes 2, 6, 5, 1, and 3 (the port gives the same nodes in the same sequence). The inputs are the
    /// resolutions L, A, and E and the linear accuracy of the port at that call.
    #[test]
    fn the_jiggle_transform_of_c8_over_defined_rectangle() {
        let generator = PerturbationGenerator {
            linear: f64::from_bits(0x3e45_798e_e230_8c3a),
            angular: f64::from_bits(0x3da5_fd7f_e179_6496),
            epsilon: f64::from_bits(0x3ce4_0000_0000_0000),
            linear_accuracy: f64::from_bits(0x3d29_a000_0000_0001),
            translate: true,
            rotate: true,
            box_rule: false,
            model_box_rule: false,
            model_box: None,
            mode: 0,
            scale_mode: 0,
            size: 1.0,
        };
        let jiggler = Jiggler {
            numerator: 4,
            ..Jiggler::new(10)
        };
        assert_eq!(jiggler.factor().to_bits(), 0x3fd9_9999_9999_999a);
        let t = generator.make_transform3(jiggler.factor());
        assert_eq!(
            [t.c, t.s, t.tx, t.ty].map(f64::to_bits),
            [
                0x3fef_ffff_fe72_8f65,
                0x3f13_ef96_be0d_b8d2,
                0x3f49_a49f_b20b_a7a6,
                0x3f56_45d8_4072_8b3a
            ]
        );
    }

    #[test]
    fn the_transform_walk_flags_its_group_and_moves_the_free_nodes() {
        let (mut s, ids) = unresolved();
        let t = PerturbationGenerator::with_size(&s.globals, 1.0).make_transform3(0.5);
        // The status 16 of the fixture is more than 3 and is not 10: no node moves.
        let mut flag = FlaggedNodes::new();
        s.transform_unresolved(ids[1], t, &mut flag);
        assert_eq!(s.geometry(ids[1]).slots.slots[2], Transform2d::IDENTITY);
        for &g in &ids {
            s.set_g_status(g, NOT_CHANGED_STATUS);
        }
        let mut flag = FlaggedNodes::new();
        let visits = s.transform_unresolved(ids[1], t, &mut flag);
        assert_eq!(
            visits,
            [ids[1], ids[0]],
            "the walk goes through the distance to the fixed point 1"
        );
        assert_eq!(flag, ids[..2].iter().copied().collect::<FlaggedNodes>());
        assert_eq!(s.geometry(ids[1]).slots.slots[2], t, "the free point 2 moves");
        assert_eq!(
            s.geometry(ids[0]).slots.slots[2],
            Transform2d::IDENTITY,
            "the fixed point 1 does not move"
        );
        // A second walk from a flagged node does nothing.
        assert!(s.transform_unresolved(ids[0], t, &mut flag).len() == 1);
        assert_eq!(s.geometry(ids[1]).slots.slots[2], t);
    }

    #[test]
    fn a_second_circle_with_the_same_index_gets_an_offset() {
        let (mut s, ids) = system(&[(1, Shape::Circle([0.0, 0.0], 1.0)), (2, Shape::Circle([4.0, 0.0], 1.0))]);
        let main = s.main;
        let unknown = s.partitions[main].unknown;
        s.globals.apply_state = ApplyState(12);
        for &g in &ids {
            s.g_nodes[g].number = 4;
        }
        s.jiggle_misc(unknown, &Jiggler::new(10), 1.0, None);
        let r = s.globals.resolutions;
        let w = maxsd(s.globals.linear_accuracy, r.linear + r.linear);
        let order = nodes_of(&s.g_nodes, &s.g_lists, unknown);
        assert_eq!(s.geometry(order[0]).slots.slots[2].offset_1, 0.0);
        assert_eq!(s.geometry(order[1]).slots.slots[2].offset_1, w);
    }

    /// A passive bond of the symmetry star d node on the point, with an active pair bond, gives `true` for a line
    /// perpendicular to the axis, and `false` for a line parallel to the axis or for an active bond.
    #[test]
    fn a_symmetry_star_with_a_perpendicular_axis_is_found_through_a_passive_bond() {
        use dcm_types::enums::DType;
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([0.5, 1.0]));
        s.app.shapes.insert(2, Shape::Point([0.5, -1.0]));
        s.app.shapes.insert(3, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s.app.shapes.insert(4, Shape::Line([0.5, 0.0], [0.0, 1.0]));
        s.app.shapes.insert(5, Shape::Line([0.0, 2.0], [1.0, 0.0]));
        s.app.dimensions.insert(10, (DType::Symmetric, 0.0));
        let g: Vec<_> = (1..=5).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let d = s.add_d3(AppPtr::from_addr(10), g[0], g[1], g[2]).expect("a SYMMETRIC");
        s.activate(d);
        s.g_nodes[g[2]].classes[0] = 2;
        s.g_nodes[g[3]].classes[0] = -2;
        s.g_nodes[g[4]].classes[0] = 2;
        let h = nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[g[0]].bonds)
            .into_iter()
            .find(|&h| s.d_nodes[s.bonds[h].d_node].kind.0 == 40)
            .expect("the star d node of the point 1");
        assert!(!s.symmetry_with_perpendicular_axis(g[0], g[3]), "an active bond");
        s.bonds[h].passive = true;
        assert!(s.symmetry_with_perpendicular_axis(g[0], g[3]));
        assert!(!s.symmetry_with_perpendicular_axis(g[0], g[4]));
    }

    /// The resolved equal size of `equal_size::tests::resolved` with the jiggle integers `numbers` on the two ends of
    /// its defining hes node.
    fn resolved_with_numbers(numbers: [i32; 2]) -> (System<TestApp>, Id<GNode>) {
        let (mut s, size, internal) = crate::system::equal_size::tests::resolved();
        let ends = s.d_nodes[internal[0]].bonds.map(|h| s.bonds[h].g_node);
        for (end, n) in ends.into_iter().zip(numbers) {
            s.g_nodes[end].number = n;
        }
        (s, size)
    }

    /// The two ends of the defining hes node of the resolved equal size `size`.
    fn defining_ends(s: &System<TestApp>, size: Id<GNode>) -> [Id<GNode>; 2] {
        let d = s.equal_size_defining(size).expect("the defining hes node");
        s.d_nodes[d].bonds.map(|h| s.bonds[h].g_node)
    }

    /// The measured path of `x2_comsol_mirror`: the integers 3 and 2 (then 4 and 3) of the two ends stop the branch.
    /// With the root −1, `defining` gives null.
    #[test]
    fn the_equal_size_branch_stops_at_two_different_integers() {
        let jiggler = Jiggler::new(10);
        let (mut s, size) = resolved_with_numbers([3, 2]);
        s.jiggle_misc_equal_size(size, &jiggler, 1.0);
        let [_, b] = defining_ends(&s, size);
        assert_eq!(s.g_nodes[b].number, 2);
        let (mut s, size) = resolved_with_numbers([1, 1]);
        let [_, b] = defining_ends(&s, size);
        s.g_nodes[size].root_number = -1;
        s.jiggle_misc_equal_size(size, &jiggler, 1.0);
        assert_eq!(s.g_nodes[b].number, 1);
    }

    /// The measured path of the `b4` scenarios: two points with the integer 1, and the first end with no active bond.
    /// The second end gets the numerator 2 of the copy of the jiggler (the integer 1 is the numerator), and slot 244.
    #[test]
    fn the_equal_size_branch_gives_the_second_end_the_numerator_of_the_copy() {
        let jiggler = Jiggler::new(10);
        let (mut s, size) = resolved_with_numbers([1, 1]);
        let [a, b] = defining_ends(&s, size);
        s.g_nodes[a].bond_counts.0[0] = 0;
        s.jiggle_misc_equal_size(size, &jiggler, 1.0);
        assert_eq!(s.g_nodes[b].number, 2);
        assert_eq!(jiggler.numerator, 1, "the branch changes only the copy");
    }

    /// The two ends with one active bond each: the partners of the head bonds (the identity classes 0 of the model)
    /// stop the branch, as in the measured generated models. With one identity class more than 0 (0x665613), the
    /// second end gets the numerator 1 of the copy of the jiggler (the integer 2 is not the numerator).
    #[test]
    fn the_equal_size_branch_reads_the_identity_classes_of_the_partners() {
        let (mut s, size) = resolved_with_numbers([2, 2]);
        let ends = defining_ends(&s, size);
        for x in ends {
            s.g_nodes[x].bond_counts.0[0] = 1;
        }
        s.jiggle_misc_equal_size(size, &Jiggler::new(10), 1.0);
        assert_eq!(s.g_nodes[ends[1]].number, 2, "no jiggle");
        let partners = ends.map(|x| {
            let head = nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[x].bonds)[0];
            s.other_node(head)
        });
        s.g_nodes[partners[0]].identity_class = 3;
        s.jiggle_misc_equal_size(size, &Jiggler::new(10), 1.0);
        assert_eq!(s.g_nodes[ends[1]].number, 2, "two different classes give no jiggle");
        s.g_nodes[partners[1]].identity_class = 3;
        s.jiggle_misc_equal_size(size, &Jiggler::new(10), 1.0);
        assert_eq!(s.g_nodes[ends[1]].number, 1, "the jiggle of LABEL_29");
    }

    /// An end with two active bonds while the other end has one jumps to 0x6651c8 (0x6655c7): no jiggle.
    #[test]
    fn the_equal_size_branch_gives_no_jiggle_for_two_active_bonds_of_one_end() {
        let (mut s, size) = resolved_with_numbers([2, 2]);
        let [a, b] = defining_ends(&s, size);
        s.g_nodes[a].bond_counts.0[0] = 2;
        s.g_nodes[b].bond_counts.0[0] = 1;
        s.jiggle_misc_equal_size(size, &Jiggler::new(10), 1.0);
        assert_eq!(s.g_nodes[b].number, 2);
    }

    /// The integer 0 of the first end jumps to 0x6651c8: no jiggle, also with the same integer on the second end.
    #[test]
    fn the_equal_size_branch_gives_no_jiggle_for_the_integer_0() {
        let (mut s, size) = resolved_with_numbers([0, 0]);
        s.jiggle_misc_equal_size(size, &Jiggler::new(10), 1.0);
        let [_, b] = defining_ends(&s, size);
        assert_eq!(s.g_nodes[b].number, 0);
    }

    /// An active bond of the defining hes node (0x66551f) jumps to 0x6651c8: no jiggle, also with the integers 1
    /// and 1, which give the jiggle with two passive bonds.
    #[test]
    fn the_equal_size_branch_gives_no_jiggle_for_an_active_bond() {
        let (mut s, size) = resolved_with_numbers([1, 1]);
        let d = s.equal_size_defining(size).expect("the defining hes node");
        let h = s.d_nodes[d].bonds[0];
        s.bonds[h].passive = false;
        s.jiggle_misc_equal_size(size, &Jiggler::new(10), 1.0);
        let [_, b] = defining_ends(&s, size);
        assert_eq!(s.g_nodes[b].number, 1);
    }
}
