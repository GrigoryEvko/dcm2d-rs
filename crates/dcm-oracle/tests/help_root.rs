//! Property tests of the help-point branch of the measured circle root against the original: the root of a measure
//! with a help point, `non_minimum_distance_root` (0x2b5db0).

use d3u::geom::Vec2;
use dcm_core::measure::help_root::non_minimum_distance_root;
use dcm_oracle::acquire;

/// The symbol of `non_minimum_distance_root` (0x2b5db0): a local function.
const NON_MINIMUM: &str = "_ZL25non_minimum_distance_rootRK11DCM2_vec_2dS1_S1_S1_ddPS_";

/// The signature of `non_minimum_distance_root(t1, t2, p1, p2, L, Lg, ref)`: the four vectors in `rdi`, `rsi`, `rdx`,
/// and `rcx`, the two doubles in `xmm0` and `xmm1`, the nullable reference vector in `r8`, and the root in `eax`
/// (0x2b5db0 thru 0x2b5ddc).
type NonMinimumFn = unsafe extern "C" fn(
    *const [f64; 2],
    *const [f64; 2],
    *const [f64; 2],
    *const [f64; 2],
    f64,
    f64,
    *const [f64; 2],
) -> i32;

/// The port of `non_minimum_distance_root` gives the same root as the original on a grid of help points and centres,
/// with no reference vector and with three reference vectors. The grid has coincident points and points nearer than
/// the two tolerances, thus each branch of `hp_ref_vector` and each code bit occurs. O(n⁴) in the points of the grid.
#[test]
fn the_root_of_a_measure_with_a_help_point_agrees_with_the_original() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    let locator = dcm_oracle::internal::Locator::get(&oracle).expect("read the symbols of the original");
    // SAFETY: the type is the signature of the disassembly (0x2b5db0).
    let theirs_fn = unsafe { locator.function::<NonMinimumFn>(NON_MINIMUM) }.expect("non_minimum_distance_root");
    let points = [
        [0.0, 0.0],
        [1.0, 0.0],
        [-1.0, 0.5],
        [2.0, 2.0],
        [0.0, 3.0e-9],
        [-0.5, 1.1],
    ];
    let references = [None, Some([1.0, 0.0]), Some([0.0, -1.0]), Some([f64::NAN, 0.0])];
    let (linear, accuracy) = (1.0e-8, 2.0e-9);
    let v = |p: [f64; 2]| Vec2::new(p[0], p[1]);
    let mut compared = 0;
    for a in points {
        for b in points {
            for c in points {
                for d in points {
                    for reference in references {
                        let pointer = reference.as_ref().map_or(core::ptr::null(), core::ptr::from_ref);
                        // SAFETY: the four inputs are arrays of two doubles, and the reference is null or an array of
                        // two doubles.
                        let theirs = unsafe {
                            theirs_fn(
                                &raw const a,
                                &raw const b,
                                &raw const c,
                                &raw const d,
                                linear,
                                accuracy,
                                pointer,
                            )
                        };
                        let ours =
                            non_minimum_distance_root(v(a), v(b), v(c), v(d), linear, accuracy, reference.map(v));
                        assert_eq!(ours.0, theirs, "{a:?} {b:?} {c:?} {d:?} reference {reference:?}");
                        compared += 1;
                    }
                }
            }
        }
    }
    assert_eq!(compared, 1296 * 4);
}
