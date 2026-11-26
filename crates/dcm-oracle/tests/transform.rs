//! Compare the transform of `dcm-core` (`model/transform.rs`) with `DCM2_transform_2d` of the original, bit for bit.
//!
//! Each property test runs 10,000 cases with a constant seed. The inputs include values near the tolerance
//! limits, zero lengths, and -0.0. Each property has a second test that also gives NaN and infinite inputs. A
//! comparison uses the bits of each field. All NaN values are equal, unless `DCM_ORACLE_STRICT_NAN` is set.
//! The scale objects of the original come from its factory, thus their vtables are correct.
//!
//! An ignored test shows a difference between the original and the port. Its reason tells the cause. Run
//! these tests with `cargo test -p dcm-oracle --test transform -- --ignored`.

use core::f64::consts::PI;

use d3u::geom::{Trans2, Vec2};
use d3u::maths;
use dcm_core::model::transform::{Scale, Transform2d};
use dcm_oracle::transform::{OriginalTransform, ScaleValue, TransformValue, Transforms};
use dcm_oracle::{Oracle, acquire};
use proptest::prelude::*;
use proptest::test_runner::{Config, RngAlgorithm, TestRng, TestRunner};

/// The number of cases of each property test.
const CASES: u32 = 10_000;

/// The stack size of the thread of a property. The deep strategies of this file overflow the 2 MiB stack of a
/// test thread during the shrink of an input with an error.
const STACK: usize = 64 << 20;

/// Run a property with a constant seed and [`CASES`] cases, and panic with the smallest input that gives an error.
fn check<S: Strategy>(strategy: &S, test: impl Fn(S::Value) -> Result<(), TestCaseError>)
where
    S::Value: std::fmt::Debug,
{
    let config = Config {
        cases: CASES,
        failure_persistence: None,
        ..Config::default()
    };
    let mut runner = TestRunner::new_with_rng(config, TestRng::deterministic_rng(RngAlgorithm::ChaCha));
    if let Err(error) = runner.run(strategy, test) {
        panic!("{error}");
    }
}

/// Run `property` on a thread with a stack of [`STACK`] bytes, and give its panic to the caller.
fn on_large_stack(property: impl FnOnce() + Send) {
    let result = std::thread::scope(|scope| {
        std::thread::Builder::new()
            .stack_size(STACK)
            .spawn_scoped(scope, property)
            .expect("start the thread of the property")
            .join()
    });
    if let Err(payload) = result {
        std::panic::resume_unwind(payload);
    }
}

/// Open the original and find the methods of the transform, or `None` if the original is not available.
fn transforms() -> Option<(Oracle, Transforms)> {
    let oracle = acquire().expect("open the original library")?;
    let transforms = Transforms::load(&oracle).expect("find the methods of DCM2_transform_2d");
    Some((oracle, transforms))
}

/// Return `special` if `nan` is true, else `finite`.
const fn pick(nan: bool, special: f64, finite: f64) -> f64 {
    if nan { special } else { finite }
}

/// A `double`: usual values, small values, and special values with -0.0. With `nan`, also NaN and the two
/// infinities.
fn number(nan: bool) -> impl Strategy<Value = f64> + Clone {
    prop_oneof![
        6 => -10.0..10.0_f64,
        2 => -1.0e3..1.0e3_f64,
        1 => -1.0e-9..1.0e-9_f64,
        2 => prop_oneof![
            Just(0.0),
            Just(-0.0),
            Just(1.0),
            Just(-1.0),
            Just(pick(nan, f64::NAN, 2.5)),
            Just(pick(nan, f64::INFINITY, -2.5)),
            Just(pick(nan, f64::NEG_INFINITY, 1.0e-200)),
            Just(1.0e-300),
        ],
    ]
}

/// A small change near a tolerance limit, or zero.
fn delta() -> impl Strategy<Value = f64> {
    prop_oneof![
        Just(0.0),
        Just(-0.0),
        Just(1.0e-15),
        Just(-1.0e-15),
        Just(2.220_446_049_250_313e-15),
        Just(1.0e-12),
        Just(-1.0e-12),
        Just(1.0e-10),
        Just(-1.0e-10),
        Just(1.0e-8),
        -1.0e-6..1.0e-6_f64,
    ]
}

/// A tolerance: the usual values of the original, random small values, zero, and large values. With `nan`,
/// also NaN.
fn tolerance(nan: bool) -> impl Strategy<Value = f64> + Clone {
    prop_oneof![
        8 => prop_oneof![
            Just(0.0),
            Just(1.0e-15),
            Just(2.220_446_049_250_313e-15),
            Just(1.0e-12),
            Just(1.0e-11),
            Just(1.0e-10),
            Just(1.0e-8),
            1.0e-16..1.0e-6_f64,
        ],
        1 => prop_oneof![Just(if nan { f64::NAN } else { 1.0e-9 }), Just(0.5), Just(4.0)],
    ]
}

/// A unit direction from an angle, a scaled direction, a zero vector, or special values.
fn direction(nan: bool) -> impl Strategy<Value = [f64; 2]> + Clone {
    let angle = prop_oneof![-PI..PI, Just(0.0), Just(PI), Just(-PI), Just(PI / 2.0)];
    let factor = prop_oneof![
        6 => Just(1.0),
        1 => Just(0.0),
        1 => prop_oneof![Just(0.5), Just(2.0), Just(1.0 + 1.0e-12), Just(1.0 - 1.0e-15)],
    ];
    prop_oneof![
        8 => (angle, factor).prop_map(|(a, k)| [k * maths::cos(a), k * maths::sin(a)]),
        1 => prop_oneof![Just([1.0, -0.0]), Just([-0.0, 1.0]), Just([-0.0, -0.0])],
        1 => [number(nan), number(nan)],
    ]
}

/// A scale factor near 1 or a usual factor.
fn lambda(nan: bool) -> impl Strategy<Value = f64> + Clone {
    prop_oneof![
        3 => delta().prop_map(|d| 1.0 + d),
        2 => 0.1..5.0_f64,
        1 => number(nan),
    ]
}

/// A scale of a kind in `kinds`.
fn scale(kinds: &'static [i32], nan: bool) -> impl Strategy<Value = ScaleValue> + Clone {
    (
        prop::sample::select(kinds),
        lambda(nan),
        lambda(nan),
        direction(nan),
        any::<bool>(),
    )
        .prop_map(|(kind, l1, l2, e, iso)| match kind {
            0 => ScaleValue::Identity,
            1 => ScaleValue::Iso(l1),
            _ => ScaleValue::Orth {
                lambda1: l1,
                lambda2: if iso { l1 } else { l2 },
                e,
            },
        })
}

/// A transform with a scale of a kind in `kinds`. The rotation is often near the identity.
fn transform(kinds: &'static [i32], nan: bool) -> impl Strategy<Value = TransformValue> + Clone {
    let rotation = prop_oneof![
        3 => direction(nan),
        1 => (delta(), delta()).prop_map(|(dc, ds)| [1.0 + dc, ds]),
    ];
    let translation = prop_oneof![
        3 => [number(nan), number(nan)],
        1 => (delta(), delta()).prop_map(|(x, y)| [x, y]),
    ];
    (scale(kinds, nan), rotation, translation, [number(nan), number(nan)]).prop_map(|(scale, cs, t, offsets)| {
        TransformValue {
            offset_1: offsets[0],
            offset_2: offsets[1],
            scale,
            c: cs[0],
            s: cs[1],
            tx: t[0],
            ty: t[1],
        }
    })
}

/// All scale kinds.
const ALL: &[i32] = &[0, 1, 2];
/// The kinds that the port supports in `inverse`, `set_average`, and `copy_from`.
const ISOTROPIC: &[i32] = &[0, 1];

/// Convert a scale value of the oracle to the scale of the port.
fn to_scale(value: &ScaleValue) -> Scale {
    match *value {
        ScaleValue::Identity => Scale::Identity,
        ScaleValue::Iso(lambda) => Scale::Iso(lambda),
        ScaleValue::Orth { lambda1, lambda2, e } => Scale::Orth {
            lambda1,
            lambda2,
            e: Vec2::new(e[0], e[1]),
        },
    }
}

/// Convert a transform value of the oracle to the transform of the port.
fn to_core(value: &TransformValue) -> Transform2d {
    Transform2d {
        offset_1: value.offset_1,
        offset_2: value.offset_2,
        scale: to_scale(&value.scale),
        c: value.c,
        s: value.s,
        tx: value.tx,
        ty: value.ty,
    }
}

/// The environment variable that makes the comparisons also compare the sign and the payload of a NaN.
///
/// Without it, all NaN values are equal. LLVM does not keep the sign of a NaN through a negation that it folds
/// into a subtraction, thus the port cannot give the NaN bits of the original in all cases (refer to the report).
const STRICT_NAN_VARIABLE: &str = "DCM_ORACLE_STRICT_NAN";

/// Return the bits of a value. A NaN gives one canonical pattern unless [`STRICT_NAN_VARIABLE`] is set.
fn value_bits(value: f64) -> u64 {
    if value.is_nan() && std::env::var_os(STRICT_NAN_VARIABLE).is_none() {
        f64::NAN.to_bits()
    } else {
        value.to_bits()
    }
}

/// The bits of a scale: the kind, then the values.
fn scale_bits(scale: &Scale) -> Vec<u64> {
    match *scale {
        Scale::Identity => vec![0],
        Scale::Iso(lambda) => vec![1, value_bits(lambda)],
        Scale::Orth { lambda1, lambda2, e } => {
            vec![
                2,
                value_bits(lambda1),
                value_bits(lambda2),
                value_bits(e.x),
                value_bits(e.y),
            ]
        }
    }
}

/// The bits of a transform: the six values, then the scale.
fn bits(t: &Transform2d) -> Vec<u64> {
    let mut bits: Vec<u64> = [t.offset_1, t.offset_2, t.c, t.s, t.tx, t.ty].map(value_bits).to_vec();
    bits.extend(scale_bits(&t.scale));
    bits
}

/// Make the transform of the original with a value.
fn make(transforms: &Transforms, value: &TransformValue) -> OriginalTransform {
    // SAFETY: `Transforms::load` validated the addresses through `Locator::get`.
    unsafe { transforms.make(value) }
}

/// Read the value of a transform of the original as a transform of the port.
fn read(t: &OriginalTransform) -> Transform2d {
    to_core(&t.value().expect("read the transform of the original"))
}

/// Make sure that two transforms have the same bits.
fn assert_same(original: &Transform2d, port: &Transform2d) -> Result<(), TestCaseError> {
    prop_assert_eq!(bits(original), bits(port), "original {:?}, port {:?}", original, port);
    Ok(())
}

/// The bits of a point.
fn point_bits(p: [f64; 2]) -> [u64; 2] {
    [value_bits(p[0]), value_bits(p[1])]
}

/// The factory gives the vtables of the three scale classes, and the drop deletes the objects.
#[test]
fn the_factory_makes_the_correct_scale_objects() {
    let Some((oracle, transforms)) = transforms() else {
        return;
    };
    let locator = dcm_oracle::internal::Locator::get(&oracle).expect("find the symbols");
    for (value, vtable) in [
        (ScaleValue::Identity, 0xd8_a878),
        (ScaleValue::Iso(2.0), 0xd9_a198),
        (
            ScaleValue::Orth {
                lambda1: 2.0,
                lambda2: 3.0,
                e: [1.0, 0.0],
            },
            0xd9_a298,
        ),
    ] {
        // SAFETY: the addresses are validated, and the scale object is active in the loop body.
        unsafe {
            let scale = transforms.scale(&value);
            assert_eq!(scale.value().expect("read the scale"), value);
            assert_eq!(dcm_oracle::transform::vtable_of(&scale).addr(), locator.at(vtable));
        }
    }
}

/// `apply` with a tolerance (0xb18cd0) and without one (0xb18e00) agree with the port.
fn apply_property(nan: bool) {
    let Some((_oracle, transforms)) = transforms() else {
        return;
    };
    check(
        &(transform(ALL, nan), [number(nan), number(nan)], tolerance(nan)),
        |(value, p, tol)| {
            let t = make(&transforms, &value);
            let port = to_core(&value);
            // SAFETY: the addresses are validated.
            let (with, without) = unsafe { (transforms.apply_with_tolerance(&t, p, tol), transforms.apply(&t, p)) };
            let port_with = port.apply_with_tolerance(Vec2::new(p[0], p[1]), tol);
            let port_without = port.apply(Vec2::new(p[0], p[1]));
            prop_assert_eq!(
                point_bits(with),
                point_bits([port_with.x, port_with.y]),
                "with a tolerance"
            );
            prop_assert_eq!(
                point_bits(without),
                point_bits([port_without.x, port_without.y]),
                "without a tolerance"
            );
            Ok(())
        },
    );
}

/// The composition `apply(B, tolA, tolE, renorm)` (0xb194e0) agrees with `compose_onto` for all scale kinds.
fn composition_property(nan: bool) {
    let Some((_oracle, transforms)) = transforms() else {
        return;
    };
    check(
        &(
            transform(ALL, nan),
            transform(ALL, nan),
            tolerance(nan),
            tolerance(nan),
            any::<bool>(),
        ),
        |(a, b, tol_a, tol_e, renorm)| {
            let original_a = make(&transforms, &a);
            let mut original_b = make(&transforms, &b);
            // SAFETY: the addresses are validated.
            unsafe { transforms.compose(&original_a, &mut original_b, tol_a, tol_e, renorm) };
            let mut port_b = to_core(&b);
            to_core(&a).compose_onto(&mut port_b, tol_a, tol_e, renorm);
            assert_same(&read(&original_b), &port_b)
        },
    );
}

/// `inverse` (0xb17120) agrees for the scale kinds 0 and 1.
fn inverse_property(nan: bool) {
    let Some((_oracle, transforms)) = transforms() else {
        return;
    };
    check(&(transform(ISOTROPIC, nan), tolerance(nan)), |(value, tol)| {
        let t = make(&transforms, &value);
        // SAFETY: the addresses are validated.
        let inverse = unsafe { transforms.inverse(&t, tol) };
        assert_same(&read(&inverse), &to_core(&value).inverse(tol))
    });
}

/// `set_average` (0xb180b0) agrees for the scale kinds 0 and 1. The fourth tolerance of the original has no port.
fn set_average_property(nan: bool) {
    let Some((_oracle, transforms)) = transforms() else {
        return;
    };
    let near_identity = transform(ISOTROPIC, nan).prop_map(|mut t| {
        t.c = 1.0;
        t.s = 0.0;
        t.tx = 0.0;
        t.ty = 0.0;
        t
    });
    let either = prop_oneof![3 => transform(ISOTROPIC, nan), 1 => near_identity];
    check(
        &(
            transform(ISOTROPIC, nan),
            either.clone(),
            either,
            [tolerance(nan), tolerance(nan), tolerance(nan), tolerance(nan)],
        ),
        |(target, t1, t2, tolerances)| {
            let mut original = make(&transforms, &target);
            let (mut o1, mut o2) = (make(&transforms, &t1), make(&transforms, &t2));
            // SAFETY: the addresses are validated, and the three transforms are different objects.
            unsafe { transforms.set_average(&mut original, &mut o1, &mut o2, tolerances) };
            let mut port = to_core(&target);
            let [tol_l, _, tol_r, tol_t] = tolerances;
            port.set_average(&to_core(&t1), &to_core(&t2), tol_l, tol_r, tol_t);
            assert_same(&read(&original), &port)
        },
    );
}

/// `then_rotate(P, u, v)` (0xb18430) agrees.
fn then_rotate_property(nan: bool) {
    let Some((_oracle, transforms)) = transforms() else {
        return;
    };
    check(
        &(transform(ALL, nan), [number(nan), number(nan)], direction(nan)),
        |(value, p, uv)| {
            let mut original = make(&transforms, &value);
            // SAFETY: the addresses are validated.
            unsafe { transforms.then_rotate(&mut original, p, uv[0], uv[1]) };
            let mut port = to_core(&value);
            port.then_rotate(Vec2::new(p[0], p[1]), uv[0], uv[1]);
            assert_same(&read(&original), &port)
        },
    );
}

/// `then_rotate(P, u, v, tol, t2, t3)` (0xb199c0) agrees with `then_rotate_composed` for all scale kinds.
fn then_rotate_with_tolerances_property(nan: bool) {
    let Some((_oracle, transforms)) = transforms() else {
        return;
    };
    check(
        &(
            transform(ALL, nan),
            [number(nan), number(nan)],
            direction(nan),
            [tolerance(nan), tolerance(nan), tolerance(nan)],
        ),
        |(value, p, uv, [tol, t2, t3])| {
            let mut original = make(&transforms, &value);
            // SAFETY: the addresses are validated.
            unsafe { transforms.then_rotate_with_tolerances(&mut original, p, uv[0], uv[1], [tol, t2, t3]) };
            let mut port = to_core(&value);
            port.then_rotate_composed(Vec2::new(p[0], p[1]), uv[0], uv[1], tol, t2, t3);
            assert_same(&read(&original), &port)
        },
    );
}

/// `then_rotate(a, tol, t2, t3)` (0xb19bc0) agrees with `then_rotate_angle` for all scale kinds.
fn then_rotate_angle_property(nan: bool) {
    let Some((_oracle, transforms)) = transforms() else {
        return;
    };
    let angle = prop_oneof![3 => -4.0..4.0_f64, 1 => number(nan)];
    check(
        &(
            transform(ALL, nan),
            angle,
            [tolerance(nan), tolerance(nan), tolerance(nan)],
        ),
        |(value, a, [tol, t2, t3])| {
            let mut original = make(&transforms, &value);
            // SAFETY: the addresses are validated.
            unsafe { transforms.then_rotate_angle(&mut original, a, [tol, t2, t3]) };
            let mut port = to_core(&value);
            port.then_rotate_angle(a, tol, t2, t3);
            assert_same(&read(&original), &port)
        },
    );
}

/// `output` (0xb16d80) agrees: the matrix, the flags, the offsets, and the scale factors.
fn output_property(nan: bool) {
    let Some((_oracle, transforms)) = transforms() else {
        return;
    };
    check(
        &(transform(ALL, nan), tolerance(nan), tolerance(nan)),
        |(value, tol_r, tol_l)| {
            let t = make(&transforms, &value);
            // SAFETY: the addresses are validated.
            let original = unsafe { transforms.output(&t, tol_r, tol_l) };
            let (m, flags, o1, o2, l1, l2) = to_core(&value).output(tol_r, tol_l);
            let matrix_bits = |m: &[[f64; 3]; 3]| m.as_flattened().iter().map(|v| value_bits(*v)).collect::<Vec<_>>();
            prop_assert_eq!(matrix_bits(&original.matrix), matrix_bits(&m), "the matrix");
            prop_assert_eq!(original.flags, flags, "the flags");
            let values = [o1, o2, l1, l2].map(value_bits);
            prop_assert_eq!(original.values.map(value_bits), values, "the values");
            Ok(())
        },
    );
}

/// `set_transform` (0xb17670) with null offset and scale pointers agrees: the result and the transform.
fn set_transform_property(nan: bool) {
    let Some((_oracle, transforms)) = transforms() else {
        return;
    };
    let rigid = (direction(nan), [number(nan), number(nan)], delta(), delta())
        .prop_map(|(cs, t, d1, d2)| [[cs[0], cs[1], t[0]], [-cs[1] + d1, cs[0] + d2, t[1]], [0.0, 0.0, 1.0]]);
    let any_matrix = [
        [number(nan), number(nan), number(nan)],
        [number(nan), number(nan), number(nan)],
        [number(nan), number(nan), number(nan)],
    ];
    let matrix = prop_oneof![3 => rigid, 1 => any_matrix];
    check(
        &(transform(ALL, nan), matrix, tolerance(nan), tolerance(nan)),
        |(value, m, tol_o, tol_n)| {
            let mut original = make(&transforms, &value);
            // SAFETY: the addresses are validated.
            let original_rigid = unsafe { transforms.set_transform(&mut original, &m, tol_o, tol_n) };
            let mut port = to_core(&value);
            let port_rigid = port.set_transform(&m, tol_o, tol_n);
            prop_assert_eq!(original_rigid, port_rigid, "the result");
            assert_same(&read(&original), &port)
        },
    );
}

/// `make_equal_to` (0xb1b0f0) agrees for all scale kinds.
fn make_equal_to_property(nan: bool) {
    let Some((_oracle, transforms)) = transforms() else {
        return;
    };
    check(
        &(
            transform(ALL, nan),
            [number(nan), number(nan)],
            lambda(nan),
            direction(nan),
            [number(nan), number(nan)],
        ),
        |(value, offsets, scale, cs, t)| {
            let trans2 = [offsets[0], offsets[1], scale, cs[0], cs[1], t[0], t[1]];
            let mut original = make(&transforms, &value);
            // SAFETY: the addresses are validated.
            unsafe { transforms.make_equal_to(&mut original, &trans2) };
            let mut port = to_core(&value);
            port.make_equal_to(&Trans2 {
                offset_1: offsets[0],
                offset_2: offsets[1],
                scale,
                c: cs[0],
                s: cs[1],
                translation: Vec2::new(t[0], t[1]),
            });
            assert_same(&read(&original), &port)
        },
    );
}

/// `am_i_PI_flip` (0xb1a8d0) and `am_i_offset_and_scale_only` (0xb1a580) agree.
fn predicates_property(nan: bool) {
    let Some((_oracle, transforms)) = transforms() else {
        return;
    };
    let flip = prop_oneof![direction(nan), delta().prop_map(|d| [-1.0 + d, d])];
    check(
        &(transform(ALL, nan), flip, tolerance(nan), tolerance(nan)),
        |(mut value, cs, tol_r, tol_l)| {
            let t = make(&transforms, &value);
            let port = to_core(&value);
            // SAFETY: the addresses are validated.
            let only = unsafe { transforms.am_i_offset_and_scale_only(&t, tol_r, tol_l) };
            prop_assert_eq!(
                only,
                port.am_i_offset_and_scale_only(tol_r, tol_l),
                "am_i_offset_and_scale_only"
            );
            value.c = cs[0];
            value.s = cs[1];
            let t = make(&transforms, &value);
            // SAFETY: the addresses are validated.
            let flip = unsafe { transforms.am_i_pi_flip(&t, tol_r) };
            prop_assert_eq!(flip, to_core(&value).am_i_pi_flip(tol_r), "am_i_PI_flip");
            Ok(())
        },
    );
}

/// The kind-2 scale slots `then_scale` (0xb15f50) and `rotate` (0xb15550) agree.
fn orth_scale_slots_property(nan: bool) {
    let Some((_oracle, transforms)) = transforms() else {
        return;
    };
    check(
        &(scale(&[2], nan), scale(ALL, nan), direction(nan)),
        |(orth, other, cs)| {
            // SAFETY: the addresses are validated, and `orth` has kind 2.
            let (scaled, rotated) = unsafe {
                let mut scaled = transforms.scale(&orth);
                transforms.orth_then_scale(&mut scaled, &transforms.scale(&other));
                let mut rotated = transforms.scale(&orth);
                transforms.orth_rotate(&mut rotated, cs[0], cs[1]);
                (scaled.value().expect("read"), rotated.value().expect("read"))
            };
            let mut port_scaled = to_scale(&orth);
            port_scaled.then_scale(&to_scale(&other));
            prop_assert_eq!(scale_bits(&to_scale(&scaled)), scale_bits(&port_scaled), "then_scale");
            let mut port_rotated = to_scale(&orth);
            port_rotated.rotate(cs[0], cs[1]);
            prop_assert_eq!(scale_bits(&to_scale(&rotated)), scale_bits(&port_rotated), "rotate");
            Ok(())
        },
    );
}

/// The rotation of `then_rotate(P, u, v, tol, t2, t3)` (0xb199c0) as the machine code makes it: `c = v/n`,
/// `s = u/n`, and the translation `((1 − c)·Px − s·Py, (1 − c)·Py + s·Px)`, with `n = √(v² + u²)`. The code keeps the
/// identity only if `n² < tol²`, thus a NaN comparison gives the rotation.
fn direct_rotation(p: [f64; 2], u: f64, v: f64, tol: f64) -> Transform2d {
    let n2 = (v * v) + (u * u);
    if n2 < tol * tol {
        return Transform2d::IDENTITY;
    }
    let n = maths::sqrt(n2);
    let (c, s) = (v / n, u / n);
    Transform2d {
        c,
        s,
        tx: ((1.0 - c) * p[0]) - (s * p[1]),
        ty: ((1.0 - c) * p[1]) + (s * p[0]),
        ..Transform2d::IDENTITY
    }
}

/// `then_rotate(P, u, v, tol, t2, t3)` (0xb199c0) agrees with [`direct_rotation`] composed with `compose_onto` of the
/// port. This test shows that the direct rotation is the only cause of the ignored rotation tests with finite inputs.
fn then_rotate_with_direct_rotation_property(nan: bool) {
    let Some((_oracle, transforms)) = transforms() else {
        return;
    };
    check(
        &(
            transform(ALL, nan),
            [number(nan), number(nan)],
            direction(nan),
            [tolerance(nan), tolerance(nan), tolerance(nan)],
        ),
        |(value, p, uv, [tol, t2, t3])| {
            let mut original = make(&transforms, &value);
            // SAFETY: the addresses are validated.
            unsafe { transforms.then_rotate_with_tolerances(&mut original, p, uv[0], uv[1], [tol, t2, t3]) };
            let mut port = to_core(&value);
            direct_rotation(p, uv[0], uv[1], tol).compose_onto(&mut port, t2, t3, false);
            assert_same(&read(&original), &port)
        },
    );
}

/// Make two tests for one property: one with finite inputs, and one with NaN and infinite inputs.
macro_rules! tests {
    ($property:ident, $test:ident, $nan_test:ident $(, $reason:expr)?) => {
        #[doc = concat!("`", stringify!($property), "` with finite inputs.")]
        #[test]
        fn $test() {
            on_large_stack(|| $property(false));
        }

        #[doc = concat!("`", stringify!($property), "` with NaN and infinite inputs.")]
        #[test]
        $(#[ignore = $reason])?
        fn $nan_test() {
            on_large_stack(|| $property(true));
        }
    };
}

/// The reason of the tests that compare a NaN comparison.
macro_rules! nan_comparison {
    () => {
        "difference: for a NaN, the original takes the branch of `comisd` with `jbe` or `ja` that the port does not take"
    };
}

tests!(apply_property, apply_agrees, apply_agrees_with_nan);
tests!(
    composition_property,
    composition_agrees,
    composition_agrees_with_nan,
    nan_comparison!()
);
tests!(inverse_property, inverse_agrees, inverse_agrees_with_nan);
tests!(
    set_average_property,
    set_average_agrees,
    set_average_agrees_with_nan,
    nan_comparison!()
);
tests!(then_rotate_property, then_rotate_agrees, then_rotate_agrees_with_nan);

/// `then_rotate_with_tolerances_property` with finite inputs.
#[test]
#[ignore = "difference: the original makes the rotation (cb, sa, k) directly, and the port turns the identity, \
            which changes the sign of a zero"]
fn then_rotate_with_tolerances_agrees() {
    on_large_stack(|| then_rotate_with_tolerances_property(false));
}

/// `then_rotate_with_tolerances_property` with NaN and infinite inputs.
#[test]
#[ignore = nan_comparison!()]
fn then_rotate_with_tolerances_agrees_with_nan() {
    on_large_stack(|| then_rotate_with_tolerances_property(true));
}

/// `then_rotate_angle_property` with finite inputs.
#[test]
#[ignore = "difference: the original makes the rotation (cb, sa, k) directly, and the port turns the identity, \
            which changes the sign of a zero"]
fn then_rotate_angle_agrees() {
    on_large_stack(|| then_rotate_angle_property(false));
}

/// `then_rotate_angle_property` with NaN and infinite inputs.
#[test]
#[ignore = nan_comparison!()]
fn then_rotate_angle_agrees_with_nan() {
    on_large_stack(|| then_rotate_angle_property(true));
}

tests!(
    then_rotate_with_direct_rotation_property,
    then_rotate_with_direct_rotation_agrees,
    then_rotate_with_direct_rotation_agrees_with_nan
);
tests!(output_property, output_agrees, output_agrees_with_nan);
tests!(
    set_transform_property,
    set_transform_agrees,
    set_transform_agrees_with_nan,
    nan_comparison!()
);
tests!(
    make_equal_to_property,
    make_equal_to_agrees,
    make_equal_to_agrees_with_nan
);
tests!(predicates_property, predicates_agree, predicates_agree_with_nan);
tests!(
    orth_scale_slots_property,
    orth_scale_slots_agree,
    orth_scale_slots_agree_with_nan,
    nan_comparison!()
);
