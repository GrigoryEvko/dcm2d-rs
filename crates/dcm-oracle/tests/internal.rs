//! Compare local functions of the original library with the `d3u` crate, bit for bit (task O.3).
//!
//! Each property test runs 10,000 cases with a constant seed, thus each run tests the same inputs. The
//! inputs include zeros, subnormal values, and infinities. The bit tests use no NaN input, because
//! the payload of a NaN result depends on the operand sequence that a compiler selects. A different
//! test compares only `is_nan` for NaN inputs.

use d3u::geom::{Resolution, Vec2};
use d3u::maths;
use d3u::random::Ran;
use dcm_oracle::{Internals, MathsBinding, Oracle, acquire};
use proptest::num::f64 as float;
use proptest::prelude::*;
use proptest::strategy::ValueTree;
use proptest::test_runner::{Config, RngAlgorithm, TestRng, TestRunner};

/// The number of cases of each property test.
const CASES: u32 = 10_000;

/// A runner with a constant seed, [`CASES`] cases, and no regression files.
fn runner() -> TestRunner {
    let config = Config {
        cases: CASES,
        failure_persistence: None,
        ..Config::default()
    };
    TestRunner::new_with_rng(config, TestRng::deterministic_rng(RngAlgorithm::ChaCha))
}

/// Open the original and find its local functions, or `None` if the original is not available.
fn internals() -> Option<(Oracle, Internals)> {
    let oracle = acquire().expect("open the original library")?;
    let internals = Internals::load(&oracle).expect("find the local functions of the original");
    Some((oracle, internals))
}

/// A `double` that is not NaN: usual values, small values, and special values.
fn number() -> impl Strategy<Value = f64> {
    prop_oneof![
        4 => -1.0e3..1.0e3_f64,
        1 => -1.0e-6..1.0e-6_f64,
        3 => float::POSITIVE | float::NEGATIVE | float::NORMAL | float::SUBNORMAL | float::ZERO | float::INFINITE,
        1 => prop_oneof![Just(0.0), Just(-0.0), Just(1.0), Just(-1.0)],
    ]
}

/// A vector of two numbers.
fn vector() -> impl Strategy<Value = [f64; 2]> {
    [number(), number()]
}

/// A pair of unit directions that are almost parallel, almost normal, or random.
fn directions() -> impl Strategy<Value = ([f64; 2], [f64; 2])> {
    let angle = -std::f64::consts::PI..std::f64::consts::PI;
    let offset = prop_oneof![
        Just(0.0),
        Just(std::f64::consts::FRAC_PI_2),
        Just(std::f64::consts::PI),
        -std::f64::consts::PI..std::f64::consts::PI,
    ];
    (angle, offset, -1.0e-5..1.0e-5_f64).prop_map(|(a, offset, small)| {
        let b = a + offset + small;
        // The inputs only need to be near unit length. The maths library of the inputs does not change
        // the comparison, because the original and the port get the same inputs.
        ([maths::cos(a), maths::sin(a)], [maths::cos(b), maths::sin(b)])
    })
}

/// A resolution as the original stores it: linear, angular, and their squares.
fn resolution() -> impl Strategy<Value = ([f64; 4], Resolution)> {
    (1.0e-14..1.0e-2_f64, 1.0e-14..1.0e-2_f64).prop_map(|(linear, angular)| {
        let r = Resolution::new(linear, angular);
        ([r.linear, r.angular, r.linear_squared, r.angular_squared], r)
    })
}

/// Make a `d3u` vector from an array.
const fn v(a: [f64; 2]) -> Vec2 {
    Vec2::new(a[0], a[1])
}

/// Run a property, and panic with the minimal failing input.
fn check<S: Strategy>(strategy: &S, test: impl Fn(S::Value) -> Result<(), TestCaseError>)
where
    S::Value: std::fmt::Debug,
{
    if let Err(error) = runner().run(strategy, test) {
        panic!("{error}");
    }
}

/// The addresses from the `.symtab` call the correct code: two results that are easy to calculate.
#[test]
fn the_symbol_table_agrees_with_the_loaded_code() {
    let Some((oracle, internals)) = internals() else {
        return;
    };
    // SAFETY: `Internals::load` validated the addresses, and the file does not change during the test.
    unsafe {
        assert_eq!(internals.vec2_dot([1.0, 2.0], [3.0, 4.0]), 11.0);
        assert_eq!(internals.vec2_length([3.0, 4.0]), 5.0);
    }
    assert_ne!(oracle.base(), 0);
}

/// `operator%` and `operator*` of `D3U_vec2` agree with `Vec2::dot` and `Vec2::cross`.
#[test]
fn vec2_products_agree() {
    let Some((_oracle, internals)) = internals() else {
        return;
    };
    check(&(vector(), vector()), |(a, b)| {
        // SAFETY: `Internals::load` validated the addresses, and the file does not change during the test.
        let (dot, cross) = unsafe { (internals.vec2_dot(a, b), internals.vec2_cross(a, b)) };
        prop_assert_eq!(dot.to_bits(), v(a).dot(v(b)).to_bits(), "dot {:?} {:?}", a, b);
        prop_assert_eq!(cross.to_bits(), v(a).cross(v(b)).to_bits(), "cross {:?} {:?}", a, b);
        Ok(())
    });
}

/// `length`, `length_squared`, and `length_sqrd` of `D3U_vec2` agree with `Vec2`.
#[test]
fn vec2_lengths_agree() {
    let Some((_oracle, internals)) = internals() else {
        return;
    };
    check(&vector(), |a| {
        // SAFETY: `Internals::load` validated the addresses, and the file does not change during the test.
        let (length, squared, sqrd) = unsafe {
            (
                internals.vec2_length(a),
                internals.vec2_length_squared(a),
                internals.vec2_length_sqrd(a),
            )
        };
        prop_assert_eq!(length.to_bits(), v(a).length().to_bits(), "length {:?}", a);
        prop_assert_eq!(
            squared.to_bits(),
            v(a).length_squared().to_bits(),
            "length_squared {:?}",
            a
        );
        prop_assert_eq!(sqrd.to_bits(), v(a).length_squared().to_bits(), "length_sqrd {:?}", a);
        Ok(())
    });
}

/// `D3U_vec2::argument` agrees with `Vec2::argument` when the two use the `atan2` of `libm.so.6`.
///
/// With `DCM_ORACLE_MATHS=libimf`, the test writes the number of different results and gives no error.
#[test]
fn vec2_argument_agrees_with_the_same_maths_library() {
    let Some((oracle, internals)) = internals() else {
        return;
    };
    if oracle.paths().maths == MathsBinding::Libm {
        check(&vector(), |a| {
            // SAFETY: `Internals::load` validated the addresses, and the file does not change during the test.
            let argument = unsafe { internals.vec2_argument(a) };
            prop_assert_eq!(argument.to_bits(), v(a).argument().to_bits(), "argument {:?}", a);
            Ok(())
        });
        return;
    }
    // With libimf, `atan2` of the original is not the `atan2` of Rust. Count the differences only.
    let mut runner = runner();
    let mut differences: Vec<([f64; 2], f64, f64)> = Vec::new();
    for _ in 0..CASES {
        let a = vector().new_tree(&mut runner).expect("make an input").current();
        // SAFETY: `Internals::load` validated the addresses, and the file does not change during the test.
        let original = unsafe { internals.vec2_argument(a) };
        let ported = v(a).argument();
        if original.to_bits() != ported.to_bits() {
            differences.push((a, original, ported));
        }
    }
    eprintln!(
        "argument with libimf: {} of {CASES} inputs give a result that is different from d3u",
        differences.len()
    );
    for (a, original, ported) in differences.iter().take(5) {
        eprintln!(
            "  {a:?}: original {original:e} [{:016x}], d3u {ported:e} [{:016x}]",
            original.to_bits(),
            ported.to_bits()
        );
    }
}

/// `zero_length`, `is_parallel`, and `is_normal` agree with `Vec2` for random resolutions.
#[test]
fn resolution_tests_agree() {
    let Some((_oracle, internals)) = internals() else {
        return;
    };
    check(
        &(directions(), vector(), resolution(), any::<bool>()),
        |((a, b), p, (raw, res), strict)| {
            // SAFETY: `Internals::load` validated the addresses, and the file does not change during the test.
            let (zero, parallel, normal) = unsafe {
                (
                    internals.vec2_zero_length(p, raw),
                    internals.dir2_is_parallel(a, b, raw, strict),
                    internals.dir2_is_normal(a, b, raw),
                )
            };
            prop_assert_eq!(zero, v(p).is_zero_length(&res), "zero_length {:?} {:?}", p, res);
            prop_assert_eq!(
                parallel,
                v(a).is_parallel(v(b), &res, strict),
                "is_parallel {:?} {:?} {:?}",
                a,
                b,
                res
            );
            prop_assert_eq!(
                normal,
                v(a).is_normal(v(b), &res),
                "is_normal {:?} {:?} {:?}",
                a,
                b,
                res
            );
            Ok(())
        },
    );
}

/// The resolution tests at their limit: the square of the resolution is equal to the value.
///
/// Only these cases show the difference between `<` and `<=`. The original gives `true` for
/// `is_parallel` and `is_normal`, and `false` for `zero_length`.
#[test]
fn resolution_tests_agree_at_the_limit() {
    let Some((_oracle, internals)) = internals() else {
        return;
    };
    check(&(directions(), vector()), |((a, b), p)| {
        let cross = a[0] * b[1] - a[1] * b[0];
        let dot = a[0] * b[0] + a[1] * b[1];
        let length_squared = p[0] * p[0] + p[1] * p[1];
        let limit = |linear_squared: f64, angular_squared: f64| Resolution {
            linear: 0.0,
            angular: 0.0,
            linear_squared,
            angular_squared,
        };
        let parallel_limit = limit(0.0, cross * cross);
        let normal_limit = limit(0.0, dot * dot);
        let zero_limit = limit(length_squared, 0.0);
        let raw = |r: &Resolution| [r.linear, r.angular, r.linear_squared, r.angular_squared];
        // SAFETY: `Internals::load` validated the addresses, and the file does not change during the test.
        let (parallel, normal, zero) = unsafe {
            (
                internals.dir2_is_parallel(a, b, raw(&parallel_limit), false),
                internals.dir2_is_normal(a, b, raw(&normal_limit)),
                internals.vec2_zero_length(p, raw(&zero_limit)),
            )
        };
        prop_assert!(parallel && normal && !zero, "{:?} {:?} {:?}", a, b, p);
        prop_assert_eq!(parallel, v(a).is_parallel(v(b), &parallel_limit, false));
        prop_assert_eq!(normal, v(a).is_normal(v(b), &normal_limit));
        prop_assert_eq!(zero, v(p).is_zero_length(&zero_limit), "zero_length {:?}", p);
        Ok(())
    });
}

/// With NaN inputs, the original and `Vec2` give a NaN result for the same inputs.
#[test]
fn nan_inputs_give_nan_results() {
    let Some((_oracle, internals)) = internals() else {
        return;
    };
    let any = [float::ANY, float::ANY];
    check(&(any, [float::ANY, float::ANY]), |(a, b)| {
        // SAFETY: `Internals::load` validated the addresses, and the file does not change during the test.
        let (dot, cross, length) = unsafe {
            (
                internals.vec2_dot(a, b),
                internals.vec2_cross(a, b),
                internals.vec2_length(a),
            )
        };
        prop_assert_eq!(dot.is_nan(), v(a).dot(v(b)).is_nan());
        prop_assert_eq!(cross.is_nan(), v(a).cross(v(b)).is_nan());
        prop_assert_eq!(length.is_nan(), v(a).length().is_nan(), "length {:?}", a);
        Ok(())
    });
}

/// One operation on a random generator.
#[derive(Clone, Copy, Debug)]
enum Draw {
    /// `random_int64`
    Int64,
    /// `random_int32`
    Int32,
    /// `random_double`
    Double,
    /// `DCM2_rand` with this bound
    Rand(i32),
    /// `set_seed` with this seed
    Seed(u32),
}

/// The random generator of the original and `Ran` give the same values for the same sequence of operations.
#[test]
fn random_generators_agree() {
    let Some((_oracle, internals)) = internals() else {
        return;
    };
    let draw = prop_oneof![
        Just(Draw::Int64),
        Just(Draw::Int32),
        Just(Draw::Double),
        (1..=i32::MAX).prop_map(Draw::Rand),
        (1..=1000_i32).prop_map(Draw::Rand),
        any::<u32>().prop_map(Draw::Seed),
    ];
    check(&(any::<u32>(), prop::collection::vec(draw, 1..16)), |(seed, draws)| {
        // SAFETY: `Internals::load` validated the addresses, and the file does not change during the test.
        let mut state = unsafe { internals.generator_new(seed) };
        let mut ran = Ran::new(seed);
        for draw in draws {
            // SAFETY: as above. Each `Rand` divisor is 1 or more.
            unsafe {
                match draw {
                    Draw::Int64 => prop_assert_eq!(internals.random_int64(&mut state), ran.next_u64()),
                    Draw::Int32 => prop_assert_eq!(internals.random_int32(&mut state), ran.next_u32()),
                    Draw::Double => {
                        prop_assert_eq!(internals.random_double(&mut state).to_bits(), ran.next_f64().to_bits());
                    }
                    Draw::Rand(n) => prop_assert_eq!(internals.dcm2_rand(n, &mut state), ran.below(n)),
                    Draw::Seed(s) => {
                        internals.set_seed(&mut state, s);
                        ran.set_seed(s);
                    }
                }
            }
        }
        Ok(())
    });
}

/// The root number of three signs, as the disassembly of `DCM2_dm_build_circle_root` (0x2b6b00) shows.
fn build_circle_root_model(flag: bool, signs: [i32; 3]) -> i32 {
    const LOOKUP: [i32; 8] = [6, 2, 7, 5, 3, 8, 1, 4];
    let index = usize::from(signs[0] > 0) + 2 * usize::from(signs[1] > 0) + 4 * usize::from(signs[2] > 0);
    // `index` is less than 8, thus the conversion does not change the value.
    if flag { index as i32 | 0x40 } else { LOOKUP[index] }
}

/// The three signs of a root number, as the disassembly of `DCM2_dm_circle_signs` (0x2b5f60) shows.
fn circle_signs_model(root: i32) -> [i32; 3] {
    if root & 0x40 != 0 {
        let sign = |bit: i32| if root & bit != 0 { 1 } else { -1 };
        return [sign(1), sign(2), sign(4)];
    }
    match root {
        1 => [-1, 1, 1],
        2 => [1, -1, -1],
        3 => [-1, -1, 1],
        4 => [1, 1, 1],
        5 => [1, 1, -1],
        6 => [-1, -1, -1],
        7 => [-1, 1, -1],
        8 => [1, -1, 1],
        _ => [0, 0, 1],
    }
}

/// The two bits of a line-line root number, as the disassembly of `DCM2_dm_line_line_roots` (0x38cac0) shows.
fn line_line_roots_model(root: i32) -> [i32; 2] {
    // The code moves the bits with `shr`, a logical shift. Each result is 0 or 1, thus the casts keep the value.
    let bits = root.wrapping_sub(1) as u32;
    [(bits & 1) as i32, ((bits >> 1) & 1) as i32]
}

/// `DCM2_dm_build_circle_root` agrees with its model, and `DCM2_dm_circle_signs` gives the signs back.
#[test]
fn circle_root_numbers_go_and_come_back() {
    let Some((_oracle, internals)) = internals() else {
        return;
    };
    let sign = prop_oneof![Just(-1), Just(1), Just(0), any::<i32>()];
    check(&(any::<bool>(), [sign.clone(), sign.clone(), sign]), |(flag, signs)| {
        // SAFETY: `Internals::load` validated the addresses, and the file does not change during the test.
        let root = unsafe { internals.dm_build_circle_root(flag, signs) };
        prop_assert_eq!(root, build_circle_root_model(flag, signs));
        // SAFETY: as above.
        let back = unsafe { internals.dm_circle_signs(root) };
        prop_assert_eq!(back, signs.map(|s| if s > 0 { 1 } else { -1 }), "root {}", root);
        Ok(())
    });
}

/// `DCM2_dm_circle_signs` and `DCM2_dm_line_line_roots` agree with their models for all integers.
#[test]
fn root_number_decoders_agree_with_their_models() {
    let Some((_oracle, internals)) = internals() else {
        return;
    };
    let root = prop_oneof![-2..200_i32, any::<i32>()];
    check(&root, |root| {
        // SAFETY: `Internals::load` validated the addresses, and the file does not change during the test.
        let (signs, bits) = unsafe { (internals.dm_circle_signs(root), internals.dm_line_line_roots(root)) };
        prop_assert_eq!(signs, circle_signs_model(root), "circle_signs {}", root);
        prop_assert_eq!(bits, line_line_roots_model(root), "line_line_roots {}", root);
        Ok(())
    });
}
