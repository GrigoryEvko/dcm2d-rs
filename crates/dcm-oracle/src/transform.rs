//! Call the methods of the internal transform `DCM2_transform_2d` of the original on objects of the original.
//!
//! A `DCM2_transform_2d` is 56 bytes: offset 1 (+0), offset 2 (+8), a pointer to a scale object (+16), c (+24),
//! s (+32), tx (+40), and ty (+48). The scale object has a vtable pointer (+0) and its kind (+8):
//!
//! - kind 0, `DCM2_identity_trf`: one object that `DCM2_identity_trf_single::get_id` (0x4ff1e0) makes and keeps.
//! - kind 1, `DCM2_iso_scale_transform_2d` (24 bytes): λ (+16).
//! - kind 2, `DCM2_orth_scale_transform_2d` (48 bytes): λ1 (+16), λ2 (+24), and the eigenvector (+32, +40).
//!
//! [`Transforms::make`] makes each scale object with the factory of the original
//! (`DCM2_scaling_factory::make_scaling`, 0xb16370), thus the vtables are correct. The drop of an
//! [`OriginalTransform`] calls the deleting destructor of a kind-1 or kind-2 object (vtable slot 1, measured in the
//! relocations of the vtables at 0xd9a188 and 0xd9a288). It does not delete the kind-0 object, which all transforms use.

use std::ffi::c_void;
use std::mem::MaybeUninit;

use crate::internal::Locator;
use crate::loader::{Error, Oracle};

/// The memory of a scale object of the original. A kind-1 object uses only the first value.
#[repr(C)]
#[derive(Debug)]
pub struct RawScale {
    /// The vtable pointer
    vptr: *const unsafe extern "C" fn(*mut RawScale),
    /// The kind: 0, 1, or 2
    kind: i32,
    /// The padding before the values
    _padding: i32,
    /// λ or λ1, λ2, ex, and ey
    values: [f64; 4],
}

/// The memory of a `DCM2_transform_2d`.
#[repr(C)]
#[derive(Debug)]
pub struct RawTransform {
    /// Offset 1 (+0)
    offset_1: f64,
    /// Offset 2 (+8)
    offset_2: f64,
    /// The scale object (+16)
    scale: *mut RawScale,
    /// c (+24)
    c: f64,
    /// s (+32)
    s: f64,
    /// tx (+40)
    tx: f64,
    /// ty (+48)
    ty: f64,
}

const _: () = assert!(size_of::<RawTransform>() == 56);
const _: () = assert!(size_of::<RawScale>() == 48);

/// The value of a scale object.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum ScaleValue {
    /// Kind 0
    Identity,
    /// Kind 1 with λ
    Iso(f64),
    /// Kind 2 with λ1, λ2, and the first eigenvector
    Orth {
        /// λ1
        lambda1: f64,
        /// λ2
        lambda2: f64,
        /// The first eigenvector
        e: [f64; 2],
    },
}

impl ScaleValue {
    /// Return the kind: 0, 1, or 2.
    #[must_use]
    pub const fn kind(&self) -> i32 {
        match self {
            Self::Identity => 0,
            Self::Iso(_) => 1,
            Self::Orth { .. } => 2,
        }
    }

    /// Return the memory of an equivalent scale object with no vtable, as the input of `make_scaling`.
    const fn prototype(&self) -> RawScale {
        let values = match *self {
            Self::Identity => [0.0; 4],
            Self::Iso(lambda) => [lambda, 0.0, 0.0, 0.0],
            Self::Orth { lambda1, lambda2, e } => [lambda1, lambda2, e[0], e[1]],
        };
        RawScale {
            vptr: std::ptr::null(),
            kind: self.kind(),
            _padding: 0,
            values,
        }
    }

    /// Read the value of a scale object.
    ///
    /// # Safety
    ///
    /// `scale` must point to an active scale object of the original.
    unsafe fn read(scale: *const RawScale) -> Result<Self, Error> {
        // SAFETY: the caller guarantees an active object. Each kind has at least the bytes that the match reads.
        let (kind, values) = unsafe { ((*scale).kind, (*scale).values) };
        match kind {
            0 => Ok(Self::Identity),
            1 => Ok(Self::Iso(values[0])),
            2 => Ok(Self::Orth {
                lambda1: values[0],
                lambda2: values[1],
                e: [values[2], values[3]],
            }),
            other => Err(Error::new(format!("a scale object has the unknown kind {other}"))),
        }
    }
}

/// The value of a transform: the seven fields and the scale.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct TransformValue {
    /// Offset 1
    pub offset_1: f64,
    /// Offset 2
    pub offset_2: f64,
    /// The scale
    pub scale: ScaleValue,
    /// c
    pub c: f64,
    /// s
    pub s: f64,
    /// tx
    pub tx: f64,
    /// ty
    pub ty: f64,
}

impl TransformValue {
    /// The identity with a kind-0 scale.
    pub const IDENTITY: Self = Self {
        offset_1: 0.0,
        offset_2: 0.0,
        scale: ScaleValue::Identity,
        c: 1.0,
        s: 0.0,
        tx: 0.0,
        ty: 0.0,
    };

    /// Read the value of a `DCM2_transform_2d` of the original, for example a transform slot of a geometry.
    ///
    /// # Safety
    ///
    /// `t` must point to an active `DCM2_transform_2d` of the original.
    ///
    /// # Errors
    ///
    /// If the scale object has an unknown kind.
    pub unsafe fn read(t: *const c_void) -> Result<Self, Error> {
        // SAFETY: the caller guarantees an active transform, thus its scale pointer points to an active object.
        let (r, scale) = unsafe {
            let r = t.cast::<RawTransform>().read();
            let scale = ScaleValue::read(r.scale)?;
            (r, scale)
        };
        Ok(Self {
            offset_1: r.offset_1,
            offset_2: r.offset_2,
            scale,
            c: r.c,
            s: r.s,
            tx: r.tx,
            ty: r.ty,
        })
    }

    /// Return the value of a transform of the port.
    #[must_use]
    pub const fn from_core(t: &dcm_core::model::transform::Transform2d) -> Self {
        use dcm_core::model::transform::Scale;
        let scale = match t.scale {
            Scale::Identity => ScaleValue::Identity,
            Scale::Iso(lambda) => ScaleValue::Iso(lambda),
            Scale::Orth { lambda1, lambda2, e } => ScaleValue::Orth {
                lambda1,
                lambda2,
                e: [e.x, e.y],
            },
        };
        Self {
            offset_1: t.offset_1,
            offset_2: t.offset_2,
            scale,
            c: t.c,
            s: t.s,
            tx: t.tx,
            ty: t.ty,
        }
    }
}

/// The output of `DCM2_transform_2d::output` (0xb16d80).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Output {
    /// The 3×3 matrix in row order
    pub matrix: [[f64; 3]; 3],
    /// The flags: 1 motion, 2 offset 1, 4 offset 2, 8 scale
    pub flags: i32,
    /// Offset 1, offset 2, λ1, and λ2
    pub values: [f64; 4],
}

/// The signature of `get_id`.
type GetId = unsafe extern "C" fn() -> *mut RawScale;
/// The signature of `make_scaling`.
type MakeScaling = unsafe extern "C" fn(*const RawScale) -> *mut RawScale;
/// The signature of `apply(DCM2_vec_2d *, double const &)`.
type ApplyTolerance = unsafe extern "C" fn(*const RawTransform, *mut [f64; 2], *const f64);
/// The signature of `apply(DCM2_vec_2d *)`.
type Apply = unsafe extern "C" fn(*const RawTransform, *mut [f64; 2]);
/// The signature of `apply(DCM2_transform_2d *, double const &, double const &, bool)`.
type Compose = unsafe extern "C" fn(*const RawTransform, *mut RawTransform, *const f64, *const f64, bool);
/// The signature of `inverse(double const &)`, with the result memory first.
type Inverse = unsafe extern "C" fn(*mut RawTransform, *const RawTransform, *const f64) -> *mut RawTransform;
/// The signature of `set_inverse(DCM2_transform_2d const *, double const &)`. The result is a C++ `bool` in `al`.
type SetInverse = unsafe extern "C" fn(*mut RawTransform, *const RawTransform, *const f64) -> u8;
/// The signature of `operator=(DCM2_transform_2d const &)`.
type Assign = unsafe extern "C" fn(*mut RawTransform, *const RawTransform) -> *mut RawTransform;
/// The signature of `set_average(T1, T2, tolL, a4, tolR, tolT)`.
type SetAverage = unsafe extern "C" fn(
    *mut RawTransform,
    *mut RawTransform,
    *mut RawTransform,
    *const f64,
    *const f64,
    *const f64,
    *const f64,
);
/// The signature of `then_rotate(P, u, v)`.
type ThenRotate = unsafe extern "C" fn(*mut RawTransform, *const [f64; 2], *const f64, *const f64);
/// The signature of `then_rotate(P, u, v, tol, t2, t3)`.
type ThenRotateTolerance = unsafe extern "C" fn(
    *mut RawTransform,
    *const [f64; 2],
    *const f64,
    *const f64,
    *const f64,
    *const f64,
    *const f64,
);
/// The signature of `then_rotate(a, tol, t2, t3)`.
type ThenRotateAngle = unsafe extern "C" fn(*mut RawTransform, *const f64, *const f64, *const f64, *const f64);
/// The signature of `output(m, a2, a3, tolR, tolL, o1, o2, l1, l2)`.
type OutputFn = unsafe extern "C" fn(
    *const RawTransform,
    *mut [[f64; 3]; 3],
    *const f64,
    *const f64,
    *const f64,
    *const f64,
    *mut f64,
    *mut f64,
    *mut f64,
    *mut f64,
) -> i32;
/// The signature of `set_transform(m, tolO, tolN, o1, o2, scale)`. The result is a C++ `bool` in `al`.
type SetTransform = unsafe extern "C" fn(
    *mut RawTransform,
    *const [[f64; 3]; 3],
    *const f64,
    *const f64,
    *const f64,
    *const f64,
    *const f64,
) -> u8;
/// The signature of `make_equal_to(D3U_trans2 const *)`.
type MakeEqualTo = unsafe extern "C" fn(*mut RawTransform, *const [f64; 7]);
/// The signature of `am_i_PI_flip(double)`.
type PiFlip = unsafe extern "C" fn(*const RawTransform, f64) -> u8;
/// The signature of `am_i_offset_and_scale_only(double const &, double const &)`.
type OffsetAndScaleOnly = unsafe extern "C" fn(*const RawTransform, *const f64, *const f64) -> u8;
/// The signature of `DCM2_orth_scale_transform_2d::then_scale(DCM2_scale_trf_base const *)`.
type ThenScale = unsafe extern "C" fn(*mut RawScale, *const RawScale);
/// The signature of `DCM2_orth_scale_transform_2d::rotate(double const &, double const &)`.
type Rotate = unsafe extern "C" fn(*mut RawScale, *const f64, *const f64);

/// The methods of `DCM2_transform_2d` and of its scale objects in the original.
#[derive(Clone, Copy, Debug)]
pub struct Transforms {
    /// `DCM2_identity_trf_single::get_id` (0x4ff1e0)
    get_id: GetId,
    /// `DCM2_scaling_factory::make_scaling` (0xb16370)
    make_scaling: MakeScaling,
    /// `apply(DCM2_vec_2d *, double const &)` (0xb18cd0)
    apply_tolerance: ApplyTolerance,
    /// `apply(DCM2_vec_2d *)` (0xb18e00)
    apply: Apply,
    /// `apply(DCM2_transform_2d *, double const &, double const &, bool)` (0xb194e0)
    compose: Compose,
    /// `inverse(double const &)` (0xb17120)
    inverse: Inverse,
    /// `set_inverse(DCM2_transform_2d const *, double const &)` (0xb17a40)
    set_inverse: SetInverse,
    /// `operator=(DCM2_transform_2d const &)` (0xb16d10)
    assign: Assign,
    /// `set_average` (0xb180b0)
    set_average: SetAverage,
    /// `then_rotate(P, u, v)` (0xb18430)
    then_rotate: ThenRotate,
    /// `then_rotate(P, u, v, tol, t2, t3)` (0xb199c0)
    then_rotate_tolerance: ThenRotateTolerance,
    /// `then_rotate(a, tol, t2, t3)` (0xb19bc0)
    then_rotate_angle: ThenRotateAngle,
    /// `output` (0xb16d80)
    output: OutputFn,
    /// `set_transform` (0xb17670)
    set_transform: SetTransform,
    /// `make_equal_to` (0xb1b0f0)
    make_equal_to: MakeEqualTo,
    /// `am_i_PI_flip` (0xb1a8d0)
    pi_flip: PiFlip,
    /// `am_i_offset_and_scale_only` (0xb1a580)
    offset_and_scale_only: OffsetAndScaleOnly,
    /// `DCM2_orth_scale_transform_2d::then_scale` (0xb15f50)
    orth_then_scale: ThenScale,
    /// `DCM2_orth_scale_transform_2d::rotate` (0xb15550)
    orth_rotate: Rotate,
}

/// A transform object of the original. The drop deletes its scale object, unless it is the one kind-0 object.
#[derive(Debug)]
pub struct OriginalTransform {
    /// The memory of the transform
    raw: RawTransform,
}

impl OriginalTransform {
    /// Return the address of the transform object, for a function of the original that writes it.
    #[must_use]
    pub fn as_mut_ptr(&mut self) -> *mut c_void {
        (&raw mut self.raw).cast()
    }

    /// Return the value of the transform.
    ///
    /// # Errors
    ///
    /// If the scale object has an unknown kind.
    pub fn value(&self) -> Result<TransformValue, Error> {
        // SAFETY: the scale pointer of an `OriginalTransform` always points to an active object of the original.
        unsafe { TransformValue::read((&raw const self.raw).cast()) }
    }
}

/// Delete a scale object of the original with its deleting destructor, unless it has kind 0.
///
/// # Safety
///
/// `scale` must point to an active scale object that no other value uses.
unsafe fn delete_scale(scale: *mut RawScale) {
    // SAFETY: the caller guarantees an active object. A kind-1 or kind-2 object comes from `operator new`, and its
    // vtable slot 1 is the deleting destructor (the relocations at 0xd9a1a0 and 0xd9a2a0).
    unsafe {
        if !scale.is_null() && (*scale).kind != 0 {
            let deleting = *(*scale).vptr.add(1);
            deleting(scale);
        }
    }
}

impl Drop for OriginalTransform {
    fn drop(&mut self) {
        // SAFETY: the transform owns its scale object.
        unsafe { delete_scale(self.raw.scale) };
    }
}

/// A scale object of the original that the caller owns. The drop deletes it, unless it has kind 0.
#[derive(Debug)]
pub struct OriginalScale {
    /// The object
    raw: *mut RawScale,
}

impl OriginalScale {
    /// Return the value of the scale.
    ///
    /// # Errors
    ///
    /// If the object has an unknown kind.
    pub fn value(&self) -> Result<ScaleValue, Error> {
        // SAFETY: the pointer of an `OriginalScale` always points to an active object of the original.
        unsafe { ScaleValue::read(self.raw) }
    }
}

impl Drop for OriginalScale {
    fn drop(&mut self) {
        // SAFETY: the value owns its object.
        unsafe { delete_scale(self.raw) };
    }
}

/// The mangled names of the wrapped functions.
mod names {
    /// `DCM2_identity_trf_single::get_id()`
    pub const GET_ID: &str = "_ZN24DCM2_identity_trf_single6get_idEv";
    /// `DCM2_scaling_factory::make_scaling(DCM2_scale_trf_base const*)`
    pub const MAKE_SCALING: &str = "_ZN20DCM2_scaling_factory12make_scalingEPK19DCM2_scale_trf_base";
    /// `DCM2_transform_2d::apply(DCM2_vec_2d*, double const&) const`
    pub const APPLY_TOLERANCE: &str = "_ZNK17DCM2_transform_2d5applyEP11DCM2_vec_2dRKd";
    /// `DCM2_transform_2d::apply(DCM2_vec_2d*) const`
    pub const APPLY: &str = "_ZNK17DCM2_transform_2d5applyEP11DCM2_vec_2d";
    /// `DCM2_transform_2d::apply(DCM2_transform_2d*, double const&, double const&, bool) const`
    pub const COMPOSE: &str = "_ZNK17DCM2_transform_2d5applyEPS_RKdS2_b";
    /// `DCM2_transform_2d::inverse(double const&) const`
    pub const INVERSE: &str = "_ZNK17DCM2_transform_2d7inverseERKd";
    /// `DCM2_transform_2d::set_inverse(DCM2_transform_2d const*, double const&)`
    pub const SET_INVERSE: &str = "_ZN17DCM2_transform_2d11set_inverseEPKS_RKd";
    /// `DCM2_transform_2d::operator=(DCM2_transform_2d const&)`
    pub const ASSIGN: &str = "_ZN17DCM2_transform_2daSERKS_";
    /// `DCM2_transform_2d::set_average(...)`
    pub const SET_AVERAGE: &str = "_ZN17DCM2_transform_2d11set_averageEPS_S0_RKdS2_S2_S2_";
    /// `DCM2_transform_2d::then_rotate(DCM2_vec_2d const&, double const&, double const&)`
    pub const THEN_ROTATE: &str = "_ZN17DCM2_transform_2d11then_rotateERK11DCM2_vec_2dRKdS4_";
    /// `DCM2_transform_2d::then_rotate(DCM2_vec_2d const&, double const& x5)`
    pub const THEN_ROTATE_TOLERANCE: &str = "_ZN17DCM2_transform_2d11then_rotateERK11DCM2_vec_2dRKdS4_S4_S4_S4_";
    /// `DCM2_transform_2d::then_rotate(double const& x4)`
    pub const THEN_ROTATE_ANGLE: &str = "_ZN17DCM2_transform_2d11then_rotateERKdS1_S1_S1_";
    /// `DCM2_transform_2d::output(...) const` with nine arguments
    pub const OUTPUT: &str = "_ZNK17DCM2_transform_2d6outputEPA3_dRKdS3_S3_S3_PdS4_S4_S4_";
    /// `DCM2_transform_2d::set_transform(...)`
    pub const SET_TRANSFORM: &str = "_ZN17DCM2_transform_2d13set_transformEPA3_dRKdS3_PdS4_S4_";
    /// `DCM2_transform_2d::make_equal_to(D3U_trans2 const*)`
    pub const MAKE_EQUAL_TO: &str = "_ZN17DCM2_transform_2d13make_equal_toEPK10D3U_trans2";
    /// `DCM2_transform_2d::am_i_PI_flip(double) const`
    pub const PI_FLIP: &str = "_ZNK17DCM2_transform_2d12am_i_PI_flipEd";
    /// `DCM2_transform_2d::am_i_offset_and_scale_only(double const&, double const&) const`
    pub const OFFSET_AND_SCALE_ONLY: &str = "_ZNK17DCM2_transform_2d26am_i_offset_and_scale_onlyERKdS1_";
    /// `DCM2_orth_scale_transform_2d::then_scale(DCM2_scale_trf_base const*)`
    pub const ORTH_THEN_SCALE: &str = "_ZN28DCM2_orth_scale_transform_2d10then_scaleEPK19DCM2_scale_trf_base";
    /// `DCM2_orth_scale_transform_2d::rotate(double const&, double const&)`
    pub const ORTH_ROTATE: &str = "_ZN28DCM2_orth_scale_transform_2d6rotateERKdS1_";
}

impl Transforms {
    /// Find the methods in the `.symtab` of the original.
    ///
    /// # Errors
    ///
    /// If a symbol is missing, or if the `.symtab` does not agree with the loaded code.
    pub fn load(oracle: &Oracle) -> Result<Self, Error> {
        let l = Locator::get(oracle)?;
        // SAFETY (each field): the signature of each type alias comes from the disassembly and the decompiled
        // code of the function, and the mangled name agrees with it.
        unsafe {
            Ok(Self {
                get_id: l.function(names::GET_ID)?,
                make_scaling: l.function(names::MAKE_SCALING)?,
                apply_tolerance: l.function(names::APPLY_TOLERANCE)?,
                apply: l.function(names::APPLY)?,
                compose: l.function(names::COMPOSE)?,
                inverse: l.function(names::INVERSE)?,
                set_inverse: l.function(names::SET_INVERSE)?,
                assign: l.function(names::ASSIGN)?,
                set_average: l.function(names::SET_AVERAGE)?,
                then_rotate: l.function(names::THEN_ROTATE)?,
                then_rotate_tolerance: l.function(names::THEN_ROTATE_TOLERANCE)?,
                then_rotate_angle: l.function(names::THEN_ROTATE_ANGLE)?,
                output: l.function(names::OUTPUT)?,
                set_transform: l.function(names::SET_TRANSFORM)?,
                make_equal_to: l.function(names::MAKE_EQUAL_TO)?,
                pi_flip: l.function(names::PI_FLIP)?,
                offset_and_scale_only: l.function(names::OFFSET_AND_SCALE_ONLY)?,
                orth_then_scale: l.function(names::ORTH_THEN_SCALE)?,
                orth_rotate: l.function(names::ORTH_ROTATE)?,
            })
        }
    }

    /// Make a scale object of the original: the one kind-0 object, or a new object from `make_scaling`.
    ///
    /// # Safety
    ///
    /// The `.symtab` must agree with the loaded code (refer to [`Locator::get`]).
    #[must_use]
    pub unsafe fn scale(&self, value: &ScaleValue) -> OriginalScale {
        let raw = if value.kind() == 0 {
            // SAFETY: `get_id` makes the one kind-0 object at its first call and returns it.
            unsafe { (self.get_id)() }
        } else {
            let prototype = value.prototype();
            // SAFETY: `make_scaling` reads only the kind (+8) and the values (+16 to +48) of its argument, and it
            // returns an object from `operator new`.
            unsafe { (self.make_scaling)(&raw const prototype) }
        };
        OriginalScale { raw }
    }

    /// Make a transform object of the original with the value `value`.
    ///
    /// # Safety
    ///
    /// The same as [`Transforms::scale`].
    #[must_use]
    pub unsafe fn make(&self, value: &TransformValue) -> OriginalTransform {
        // SAFETY: as the caller guarantees.
        let scale = unsafe { self.scale(&value.scale) };
        let raw = RawTransform {
            offset_1: value.offset_1,
            offset_2: value.offset_2,
            scale: scale.raw,
            c: value.c,
            s: value.s,
            tx: value.tx,
            ty: value.ty,
        };
        // The transform owns the object from now.
        std::mem::forget(scale);
        OriginalTransform { raw }
    }

    /// `apply(DCM2_vec_2d *, double const &)` (0xb18cd0): the point after the transform, with a tolerance.
    ///
    /// # Safety
    ///
    /// The same as [`Transforms::scale`].
    #[must_use]
    pub unsafe fn apply_with_tolerance(&self, t: &OriginalTransform, p: [f64; 2], tol: f64) -> [f64; 2] {
        let mut p = p;
        // SAFETY: the method reads the transform and its scale, and writes two values.
        unsafe { (self.apply_tolerance)(&raw const t.raw, &raw mut p, &raw const tol) };
        p
    }

    /// `apply(DCM2_vec_2d *)` (0xb18e00): the point after the transform, with no tolerance.
    ///
    /// # Safety
    ///
    /// The same as [`Transforms::scale`].
    #[must_use]
    pub unsafe fn apply(&self, t: &OriginalTransform, p: [f64; 2]) -> [f64; 2] {
        let mut p = p;
        // SAFETY: the method reads the transform and its scale, and writes two values.
        unsafe { (self.apply)(&raw const t.raw, &raw mut p) };
        p
    }

    /// `apply(B, tolA, tolE, renorm)` (0xb194e0): replace `b` with `a ∘ b`.
    ///
    /// # Safety
    ///
    /// The same as [`Transforms::scale`].
    pub unsafe fn compose(
        &self,
        a: &OriginalTransform,
        b: &mut OriginalTransform,
        tol_a: f64,
        tol_e: f64,
        renorm: bool,
    ) {
        // SAFETY: the method reads `a`, and it changes `b`. It replaces the scale object of `b` with objects of the
        // factory, and it deletes the objects that it replaces.
        unsafe {
            (self.compose)(
                &raw const a.raw,
                &raw mut b.raw,
                &raw const tol_a,
                &raw const tol_e,
                renorm,
            )
        };
    }

    /// `inverse(double const &)` (0xb17120).
    ///
    /// # Safety
    ///
    /// The same as [`Transforms::scale`].
    #[must_use]
    pub unsafe fn inverse(&self, t: &OriginalTransform, tol: f64) -> OriginalTransform {
        let mut result = MaybeUninit::<RawTransform>::uninit();
        // SAFETY: the method constructs a transform in the result memory, with a scale object that the result owns.
        unsafe {
            (self.inverse)(result.as_mut_ptr(), &raw const t.raw, &raw const tol);
            OriginalTransform {
                raw: result.assume_init(),
            }
        }
    }

    /// `set_inverse(a, tol)` (0xb17a40) on `target`. The result is the invertible test of the scale of `a`.
    ///
    /// # Safety
    ///
    /// The same as [`Transforms::scale`].
    pub unsafe fn set_inverse(&self, target: &mut OriginalTransform, a: &OriginalTransform, tol: f64) -> bool {
        // SAFETY: the method reads `a` and changes `target`. A kind-0 scale object of `target` is replaced with a
        // new object of the factory, which `target` then owns.
        unsafe { (self.set_inverse)(&raw mut target.raw, &raw const a.raw, &raw const tol) != 0 }
    }

    /// `operator=(src)` (0xb16d10) on `target`.
    ///
    /// # Safety
    ///
    /// The same as [`Transforms::scale`].
    pub unsafe fn assign(&self, target: &mut OriginalTransform, src: &OriginalTransform) {
        // SAFETY: the method reads `src` and changes `target`. A kind-0 scale object of `target` is replaced with a
        // new object of the factory, which `target` then owns.
        unsafe { (self.assign)(&raw mut target.raw, &raw const src.raw) };
    }

    /// `set_average(T1, T2, tolL, a4, tolR, tolT)` (0xb180b0) on `target`.
    ///
    /// # Safety
    ///
    /// The same as [`Transforms::scale`].
    pub unsafe fn set_average(
        &self,
        target: &mut OriginalTransform,
        t1: &mut OriginalTransform,
        t2: &mut OriginalTransform,
        tolerances: [f64; 4],
    ) {
        let [tol_l, a4, tol_r, tol_t] = tolerances;
        // SAFETY: the method changes `target` and reads `t1` and `t2`. The three are different objects.
        unsafe {
            (self.set_average)(
                &raw mut target.raw,
                &raw mut t1.raw,
                &raw mut t2.raw,
                &raw const tol_l,
                &raw const a4,
                &raw const tol_r,
                &raw const tol_t,
            );
        }
    }

    /// `then_rotate(P, u, v)` (0xb18430).
    ///
    /// # Safety
    ///
    /// The same as [`Transforms::scale`].
    pub unsafe fn then_rotate(&self, t: &mut OriginalTransform, p: [f64; 2], u: f64, v: f64) {
        // SAFETY: the method changes the four rigid values of the transform.
        unsafe { (self.then_rotate)(&raw mut t.raw, &raw const p, &raw const u, &raw const v) };
    }

    /// `then_rotate(P, u, v, tol, t2, t3)` (0xb199c0).
    ///
    /// # Safety
    ///
    /// The same as [`Transforms::scale`].
    pub unsafe fn then_rotate_with_tolerances(
        &self,
        t: &mut OriginalTransform,
        p: [f64; 2],
        u: f64,
        v: f64,
        tolerances: [f64; 3],
    ) {
        let [tol, t2, t3] = tolerances;
        // SAFETY: the method makes a local rotation and composes it onto the transform.
        unsafe {
            (self.then_rotate_tolerance)(
                &raw mut t.raw,
                &raw const p,
                &raw const u,
                &raw const v,
                &raw const tol,
                &raw const t2,
                &raw const t3,
            );
        }
    }

    /// `then_rotate(a, tol, t2, t3)` (0xb19bc0).
    ///
    /// # Safety
    ///
    /// The same as [`Transforms::scale`].
    pub unsafe fn then_rotate_angle(&self, t: &mut OriginalTransform, a: f64, tolerances: [f64; 3]) {
        let [tol, t2, t3] = tolerances;
        // SAFETY: the method calls `sincos` and the method with the tolerances.
        unsafe {
            (self.then_rotate_angle)(
                &raw mut t.raw,
                &raw const a,
                &raw const tol,
                &raw const t2,
                &raw const t3,
            )
        };
    }

    /// `output(m, a2, a3, tolR, tolL, o1, o2, l1, l2)` (0xb16d80) with all output pointers. The function does not
    /// read `a2` and `a3`.
    ///
    /// # Safety
    ///
    /// The same as [`Transforms::scale`].
    #[must_use]
    pub unsafe fn output(&self, t: &OriginalTransform, tol_r: f64, tol_l: f64) -> Output {
        let mut matrix = [[f64::NAN; 3]; 3];
        let mut values = [f64::NAN; 4];
        let unused = 0.0_f64;
        let [o1, o2, l1, l2] = values.each_mut().map(std::ptr::from_mut);
        // SAFETY: the method writes nine values into the matrix and one value through each pointer.
        let flags = unsafe {
            (self.output)(
                &raw const t.raw,
                &raw mut matrix,
                &raw const unused,
                &raw const unused,
                &raw const tol_r,
                &raw const tol_l,
                o1,
                o2,
                l1,
                l2,
            )
        };
        Output { matrix, flags, values }
    }

    /// `set_transform(m, tolO, tolN, o1, o2, scale)` (0xb17670). `None` gives a null pointer. `values` holds offset
    /// 1, offset 2, and the scale.
    ///
    /// # Safety
    ///
    /// The same as [`Transforms::scale`].
    pub unsafe fn set_transform(
        &self,
        t: &mut OriginalTransform,
        m: Option<&[[f64; 3]; 3]>,
        tol_o: f64,
        tol_n: f64,
        values: [Option<f64>; 3],
    ) -> bool {
        let pointer = |v: &Option<f64>| v.as_ref().map_or(std::ptr::null(), |v| v as *const f64);
        let matrix = m.map_or(std::ptr::null(), |m| m as *const [[f64; 3]; 3]);
        let [o1, o2, scale] = values.each_ref().map(pointer);
        // SAFETY: the method reads the matrix and the three values, and it skips each null pointer. The pointers
        // stay valid during the call, because `m` and `values` live until the end of this function.
        let result = unsafe {
            (self.set_transform)(
                &raw mut t.raw,
                matrix,
                &raw const tol_o,
                &raw const tol_n,
                o1,
                o2,
                scale,
            )
        };
        result != 0
    }

    /// `make_equal_to(D3U_trans2 const *)` (0xb1b0f0). `trans2` is offset 1, offset 2, the scale, c, s, tx, and ty.
    ///
    /// # Safety
    ///
    /// The same as [`Transforms::scale`].
    pub unsafe fn make_equal_to(&self, t: &mut OriginalTransform, trans2: &[f64; 7]) {
        // SAFETY: the method reads 56 bytes, and it can replace the scale object of the transform.
        unsafe { (self.make_equal_to)(&raw mut t.raw, trans2) };
    }

    /// `am_i_PI_flip(double)` (0xb1a8d0).
    ///
    /// # Safety
    ///
    /// The same as [`Transforms::scale`].
    #[must_use]
    pub unsafe fn am_i_pi_flip(&self, t: &OriginalTransform, tol: f64) -> bool {
        // SAFETY: the method reads c and s.
        unsafe { (self.pi_flip)(&raw const t.raw, tol) != 0 }
    }

    /// `am_i_offset_and_scale_only(double const &, double const &)` (0xb1a580).
    ///
    /// # Safety
    ///
    /// The same as [`Transforms::scale`].
    #[must_use]
    pub unsafe fn am_i_offset_and_scale_only(&self, t: &OriginalTransform, tol_r: f64, tol_l: f64) -> bool {
        // SAFETY: the method reads the transform and its scale.
        unsafe { (self.offset_and_scale_only)(&raw const t.raw, &raw const tol_r, &raw const tol_l) != 0 }
    }

    /// `DCM2_orth_scale_transform_2d::then_scale` (0xb15f50) on a kind-2 scale.
    ///
    /// # Safety
    ///
    /// The same as [`Transforms::scale`]. `scale` must have kind 2.
    pub unsafe fn orth_then_scale(&self, scale: &mut OriginalScale, other: &OriginalScale) {
        // SAFETY: the method reads the two objects through their vtables, and it changes the first one.
        unsafe { (self.orth_then_scale)(scale.raw, other.raw) };
    }

    /// `DCM2_orth_scale_transform_2d::rotate(c, s)` (0xb15550) on a kind-2 scale.
    ///
    /// # Safety
    ///
    /// The same as [`Transforms::scale`]. `scale` must have kind 2.
    pub unsafe fn orth_rotate(&self, scale: &mut OriginalScale, c: f64, s: f64) {
        // SAFETY: the method changes the eigenvector of the object.
        unsafe { (self.orth_rotate)(scale.raw, &raw const c, &raw const s) };
    }
}

/// The vtable pointer of a scale object, for a test of the factory.
///
/// # Safety
///
/// `scale` must be an active scale object.
#[must_use]
pub unsafe fn vtable_of(scale: &OriginalScale) -> *const c_void {
    // SAFETY: the caller guarantees an active object.
    unsafe { (*scale.raw).vptr.cast() }
}
