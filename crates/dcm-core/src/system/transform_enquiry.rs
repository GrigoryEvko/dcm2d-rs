//! The enquiries of the transform of a geometry and of the values of a pattern: `DCM2_idimension_system::transform`
//! (0x631560) and `transform_from_initial` (0x631de0), for `DCM_enquire_transform`, `DCM_enquire_transform2`,
//! `DCM_enquire_transform_from_initial`, and `DCM_enquire_transform_from_initial2`, and the manager functions
//! `pattern_value` (0x692400) and `pattern_2d_value` (0x692340).
//!
//! The manager functions (`DCM2_idim_sys_manager::transform` at 0x692a40 and `transform_from_initial` at 0x692a90)
//! call the partition function of the geometry (slot 224) with the flag `true`. The result is a set of bits:
//!
//! - 1: the transform moves the geometry (a rotation or a translation to the tolerances, or a scale)
//! - 2 and 4: the first and the second value (offset 1 and offset 2) are not zero
//! - 8: the third value (the scale) is not the identity
//! - 0x20: the geometry is inverted (bit 2 of +376), and 0x100: the last solve inverted it.

use dcm_frustum::app::Application;

use super::System;
use super::nodes::GNode;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::transform::Transform2d;
use crate::model::view::ApplyState;

/// The bit of the result for an inverted geometry (`DCM2_geometry::inverted`, 0x6637f0).
const INVERTED: i32 = 0x20;

/// The bit of the result for a geometry that the last solve inverted (`DCM2_geometry::just_inverted`, 0x663920).
const JUST_INVERTED: i32 = 0x100;

/// The geometry type that gives 1.0 for the two scale values (decompiled line 222 of 0x631560): `DCM_SET`.
const TYPE_10: GeometryKind = GeometryKind::SET;

/// The geometry type with a relative transform (`DCM2_geometry::relative_transform`).
const TYPE_26: GeometryKind = GeometryKind::RELATIVE_TRANSFORM;

/// The answer of a transform enquiry: the result bits, the 3×3 matrix, and the four values. The C function writes the
/// matrix and each value only for a pointer that is not null.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct TransformEnquiry {
    /// The result bits (refer to the module documentation)
    pub flags: i32,
    /// The matrix of the transform, in row order
    pub matrix: [[f64; 3]; 3],
    /// The two offsets and the two scale values
    pub values: [f64; 4],
}

impl Transform2d {
    /// `DCM2_transform_2d::output(m, _, _, tolR, tolL, o1, o2, l1, l2)` (0xb16d80) with the four value pointers that are
    /// not null in `asked`. O(1).
    ///
    /// The bits: 15 if the rotation or the translation is not the identity to the tolerances (`<=` compares, thus a
    /// NaN gives the other branch). Else 14 for a scale of the kind 0, and else 15 minus the scale test. Then bit 2
    /// (offset 1) and bit 4 (offset 2) clear for a value that is not asked or that is zero (`0.2·tolL > |o|`). Bit 8
    /// stays only if the scale is asked, the kind is not 0, and the scale is not the identity to `tol_r`. A scale of
    /// the kind 0 gives the two scale values 1.0.
    #[must_use]
    pub fn output_values(&self, tol_r: f64, tol_l: f64, asked: [bool; 4]) -> (i32, [f64; 4]) {
        let kind = self.scale.kind();
        let mut flags = if tol_r <= self.s.abs()
            || tol_r <= (self.c - 1.0).abs()
            || tol_l * tol_l <= (self.tx * self.tx) + (self.ty * self.ty)
        {
            15
        } else if kind == 0 {
            14
        } else {
            15 - i32::from(self.scale.is_identity(tol_r))
        };
        let (l1, l2) = if kind == 0 {
            (1.0, 1.0)
        } else {
            (self.scale.lambda1(), self.scale.lambda2())
        };
        let values = [self.offset_1, self.offset_2, l1, l2];
        for (bit, (asked, offset)) in [(2, (asked[0], self.offset_1)), (4, (asked[1], self.offset_2))] {
            if !asked || 0.2 * tol_l > offset.abs() {
                flags &= !bit;
            }
        }
        if !(asked[2] && kind != 0 && !self.scale.is_identity(tol_r)) {
            flags &= !8;
        }
        (flags, values)
    }
}

impl<F: Application> System<F> {
    /// `DCM_enquire_transform2(ds, g, mat, &v1, &v2, &v3, &v4)`: `DCM2_idimension_system::transform(true, g, …)`
    /// (0x631560) on the partition of `g`. `asked` tells which of the four value pointers are not null. O(1).
    ///
    /// 1. The g2 globals of the partition become active. In the state 0, the state is the last state (g2 +4) during
    ///    the call (`DCM2_apply_transforms`).
    /// 2. A node whose slot 268 (`equal_scalar`) is not null gives the matrix [1, 0, 0; 0, 1, 0; 0, 0, 0], the first
    ///    value is the transform of its scalar freedom (`DCM2_scalar_freedom::transform`, the object +208), and the
    ///    other values are 0.0. The result is 2 if that value is not zero to the linear accuracy, else 0. These nodes
    ///    are a public variable and an equal size with a scalar freedom (a `DCM2_equal_scalar`, for example the size
    ///    of the application of the type 11), but not a `DCM2_equal_der`.
    /// 3. Else the transform of the geometry in the state ([`crate::model::view::TransformSlots::read`]) gives the
    ///    matrix, the values, and the bits of [`Transform2d::output_values`] with the relative tolerance and the
    ///    linear accuracy. Then the inversion bits, and for the type 10 the two scale values 1.0 with no scale bits.
    ///
    /// With a transform substitution of `g` (the stack +2408 of the partition and the bit 2 of +490), the node of the
    /// steps 2 and 3 is the split child of [`Self::find_substitute`].
    ///
    /// The steps that do nothing in the port: the g2 byte +139 (0), the manager globals byte +33 (the positions cache of the PGM path), the dependee solver
    /// (+2864, only with dependence constraints, which stop in `prepare`), and the transform of the `DCM2_ds_data`
    /// object (+3256, null after the constructor 0x63ed40).
    ///
    /// # Panics
    ///
    /// For a geometry of the type 26: `DCM2_geometry::relative_transform` of the enquiry comes with task T.4.
    pub fn enquire_transform(&mut self, g: Id<GNode>, asked: [bool; 4]) -> TransformEnquiry {
        let p = self.partition_of(g);
        self.use_g2(p);
        let saved = self.globals.apply_state;
        if saved.0 == 0 {
            self.globals.apply_state = self.globals.last_apply_state;
        }
        let state = self.globals.apply_state;
        // The decompiled lines 64 thru 80: a split child on the substitution stack gives its transform.
        let g = self.find_substitute(p, g);
        let result = if let Some(transforms) = self.scalar_freedom_transforms(g) {
            self.variable_enquiry(crate::model::scalar_freedom::transform(&transforms, state))
        } else {
            let geometry = self.geometry(g);
            assert!(
                geometry.kind != TYPE_26,
                "the relative transform of the type 26 in DCM2_idimension_system::transform (0x631560) comes with task \
                 T.4"
            );
            let r = &self.globals.resolutions;
            let t = geometry.slots.read(state, r.angular, r.relative);
            let mut result = self.geometry_enquiry(g, &t, asked);
            if self.geometry(g).kind == TYPE_10 {
                for (k, bit) in [(2, 8), (3, 0x10)] {
                    if asked[k] {
                        result.flags &= !bit;
                        result.values[k] = 1.0;
                    }
                }
            }
            result
        };
        self.globals.apply_state = saved;
        result
    }

    /// `DCM_enquire_transform_from_initial2(ds, g, mat, &v1, &v2, &v3, &v4)`:
    /// `DCM2_idimension_system::transform_from_initial(true, g, …)` (0x631de0) on the partition of `g`. O(1).
    ///
    /// If `e_status` of the partition is 0 or 2 (no solve, or an undo to the initial state), the transform is the
    /// identity. Else, in the state 0 the state is the last state (g2 +4) during the call, and the transform is
    /// `DCM2_geometry::transform_from_start` (0x5b4a80): the slot of the state, with no composition. The bits and the
    /// values are as in [`Self::enquire_transform`], with no step for the type 10. After a solve, the node is the
    /// split child of [`Self::find_substitute`] if `g` has a transform substitution. After a solve, a node with a
    /// scalar freedom (slot 268, a public variable or a size) gives the answer of step 2 of
    /// [`Self::enquire_transform`] with `DCM2_scalar_freedom::transform_from_start` (0x59a7f0): the transform of the
    /// slot of the state, with no composition (measured in the wide model of the seed 12549, size 30: a size gives
    /// the matrix [1, 0, 0; 0, 1, 0; 0, 0, 0]).
    ///
    /// Before a solve, the original also reads the inversion bits (+376) of a size of the application, whose
    /// "geometry" (g node +208) is a `DCM2_scalar_freedom` of 136 bytes: undefined behaviour of the original. The port
    /// gives no inversion bits for it, a deliberate difference of mechanism (refer to `geometry_enquiry`).
    ///
    /// # Panics
    ///
    /// For a geometry of the type 26 (task T.4).
    pub fn enquire_transform_from_initial(&mut self, g: Id<GNode>, asked: [bool; 4]) -> TransformEnquiry {
        let p = self.partition_of(g);
        self.use_g2(p);
        assert!(
            self.geometry(g).kind != TYPE_26,
            "the relative transform of the type 26 in DCM2_idimension_system::transform_from_initial (0x631de0) comes \
             with task T.4"
        );
        let solved = self.partitions[p].e_status & !2 != 0;
        // The decompiled lines 90 thru 108: after a solve, a split child on the substitution stack gives its transform.
        let g = if solved { self.find_substitute(p, g) } else { g };
        let geometry = self.geometry(g);
        let t = if solved {
            let state = match self.globals.apply_state {
                ApplyState(0) => self.globals.last_apply_state,
                state => state,
            };
            if let Some(transforms) = self.scalar_freedom_transforms(g) {
                // `DCM2_scalar_freedom::transform_from_start` (0x59a7f0): the transform of the slot of the state.
                return self.variable_enquiry(transforms[state.slot()]);
            }
            geometry.slots.slots[state.slot()]
        } else {
            Transform2d::IDENTITY
        };
        self.geometry_enquiry(g, &t, asked)
    }

    /// `DCM_pattern_value(ds, g)` (0x39aa00): `dimension_system::pattern_value` (0x3a37b0) calls
    /// `DCM2_idim_sys_manager::pattern_value` (0x692400). O(1).
    ///
    /// A geometry that is not a linear or a circular pattern (the types 16 and 17) gives 0.0. Else, in the state of
    /// the g2 globals of the partition (the last state for the state 0), the result is slot 86 (`pattern_value`,
    /// 0x5b8bb0) times slot 96 (the sense: 1 for a linear pattern at 0x5b0600, +424 for a circular pattern at
    /// 0x5b08c0). Slot 86 gives the value +392, plus offset 1 of the state if it is not 0.0 when the argument is true
    /// and the state is not 0. The argument is true if the application supplies the value (slot 105,
    /// `app_supplies_value` at 0x34bf00, the byte +400), or if `update_some_caches_post_evaluation` (0x5a6a10) is
    /// false. That function gives true, because the manager globals byte +254 is 1 and +32 is 0 (measured, refer to
    /// `help_parameters.rs`).
    pub fn enquire_pattern_value(&mut self, g: Id<GNode>) -> f64 {
        let kind = self.geometry(g).kind;
        if !matches!(kind, GeometryKind::LINEAR_PATTERN | GeometryKind::CIRCULAR_PATTERN) {
            return 0.0;
        }
        let state = self.enquiry_state(g);
        let geometry = self.geometry(g);
        let data = geometry.pattern.expect("a pattern geometry has its pattern data");
        let value = if data.app_supplies && state.0 != 0 {
            let r = &self.globals.resolutions;
            let o1 = geometry.slots.read(state, r.angular, r.relative).offset_1;
            // `apply_tr_offset_1_to` (0x5b86d0) gives `o1 + r`: the order of the operands decides the payload of two
            // NaN values.
            if o1 != 0.0 { o1 + data.value } else { data.value }
        } else {
            data.value
        };
        let sense = if kind == GeometryKind::CIRCULAR_PATTERN {
            data.int_424
        } else {
            1
        };
        f64::from(sense) * value
    }

    /// `DCM_pattern_2d_value(ds, g, &v1, &v2)` (0x39a9f0): `dimension_system::pattern_2d_value` calls
    /// `DCM2_idim_sys_manager::pattern_2d_value` (0x692340). O(1).
    ///
    /// A geometry that is not a 2D pattern (the type 25) gives 0.0 and 0.0. Else, in the state of the g2 globals as
    /// for [`Self::enquire_pattern_value`], slot 87 (`patt2d_values`, 0x5b9720) gives the two values (+392, +400).
    /// With the argument true and a state that is not 0, offset 1 of the state goes into the first value and offset 2
    /// into the second value, each only if it is not 0.0. The argument is the byte +408 (slot 105 of the 2D pattern,
    /// `app_supplies_value` at 0x34bf10), as for [`Self::enquire_pattern_value`].
    pub fn enquire_pattern_2d_value(&mut self, g: Id<GNode>) -> [f64; 2] {
        if self.geometry(g).kind != GeometryKind::PATTERN_2D {
            return [0.0, 0.0];
        }
        let state = self.enquiry_state(g);
        let geometry = self.geometry(g);
        let data = geometry
            .pattern_2d
            .as_ref()
            .expect("a 2D pattern geometry has its pattern data");
        if !(data.app_supplies && state.0 != 0) {
            return data.values;
        }
        let r = &self.globals.resolutions;
        let t = geometry.slots.read(state, r.angular, r.relative);
        // `apply_tr_offset_1_to` (0x5b86d0) and `apply_tr_offset_2_to` (0x5b9560) give `o + v`.
        let add = |offset: f64, value: f64| if offset != 0.0 { offset + value } else { value };
        [add(t.offset_1, data.values[0]), add(t.offset_2, data.values[1])]
    }

    /// The state of `DCM2_apply_transforms(g2, state == 0, last)` on the g2 globals of the partition of `g`: the
    /// state of the g2 globals, or the last state if that state is 0. The g2 globals of the partition become active.
    fn enquiry_state(&mut self, g: Id<GNode>) -> ApplyState {
        let p = self.partition_of(g);
        self.use_g2(p);
        match self.globals.apply_state {
            ApplyState(0) => self.globals.last_apply_state,
            state => state,
        }
    }

    /// The five transforms of the scalar freedom (the object +208) of `g` if g node slot 268 (`equal_scalar`) is not
    /// null: a public variable, or an equal size with a scalar freedom (a `DCM2_equal_scalar`, not a
    /// `DCM2_equal_der`). `None` for the other nodes. O(1).
    fn scalar_freedom_transforms(&self, g: Id<GNode>) -> Option<[f64; 5]> {
        if let Some(variable) = self.g_nodes[g].public_variable.as_ref() {
            return Some(variable.transforms);
        }
        let equal = self.g_nodes[g].equal_size.as_deref()?;
        equal.vector.is_none().then_some(equal.transforms)
    }

    /// The answer of a node with a scalar freedom (slot 268 is not null) with the transform `value` of the scalar
    /// freedom (0x631560, the decompiled lines 88 thru 116, and 0x631de0, the same steps).
    fn variable_enquiry(&self, value: f64) -> TransformEnquiry {
        TransformEnquiry {
            flags: if value.abs() > self.globals.linear_accuracy {
                2
            } else {
                0
            },
            matrix: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 0.0]],
            values: [value, 0.0, 0.0, 0.0],
        }
    }

    /// The output of the transform `t` of the geometry `g` and its inversion bits, with the relative tolerance and the
    /// linear accuracy of the g2 globals.
    ///
    /// The inversion bits are `DCM2_geometry::inverted` (0x6637f0) and `just_inverted` (0x663920): bits of the dword
    /// +376 of the geometry. A deliberate difference of mechanism: the geometry of a size (the type 11) or of a number
    /// (the type 13) is a `DCM2_scalar_freedom`, and a scalar freedom is not an inverted geometry. Thus the port gives
    /// such a geometry no inversion bits. The original reads +376 of the object, but a `DCM2_scalar_freedom` has only
    /// 136 bytes, thus the original reads heap memory after its end. Measured with `gdb` in the `wide` seed 7804 at
    /// the call 0x631f5f of `transform_from_initial` (0x631de0): the vtable of `DCM2_scalar_freedom`, the type 11,
    /// `malloc_usable_size` 136, and the byte 0x64 at +376 (the `d` of a string), thus the original gives 288. The
    /// oracle lists that model as undefined behaviour of the original (`dcm_oracle::known::ORIGINAL_UB`).
    fn geometry_enquiry(&self, g: Id<GNode>, t: &Transform2d, asked: [bool; 4]) -> TransformEnquiry {
        let tol_r = self.globals.resolutions.relative;
        let (mut flags, values) = t.output_values(tol_r, self.globals.linear_accuracy, asked);
        let (matrix, ..) = t.output(tol_r, self.globals.linear_accuracy);
        let geometry = self.geometry(g);
        let scalar_freedom = matches!(geometry.kind, GeometryKind::DISTANCE_SIZE | GeometryKind::NUMBER);
        if scalar_freedom {
            return TransformEnquiry { flags, matrix, values };
        }
        let bits = geometry.inversion_376;
        if bits & 4 != 0 {
            flags |= INVERTED;
        }
        let last = if self.partitions[self.partition_of(g)].selector {
            (bits >> 1) & 1
        } else {
            bits & 1
        };
        if last ^ ((bits >> 2) & 1) != 0 {
            flags |= JUST_INVERTED;
        }
        TransformEnquiry { flags, matrix, values }
    }
}
