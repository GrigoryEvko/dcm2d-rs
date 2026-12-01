//! The steps of the searches of one variable in `DCubed::dcm2::utility::v1` that need no subclass: the minimum of the
//! parabola of `line_search_minimum` and the bracket of `brent_stepper`.
//!
//! The comparisons follow the jumps of the original: `jb` after `comisd` is true for "less than" and for an unordered
//! pair (a NaN), and `jnb` is true only for an ordered "greater than or equal".

/// `comisd a, b` then `jb`: `a < b`, or a NaN.
fn below(a: f64, b: f64) -> bool {
    !matches!(
        a.partial_cmp(&b),
        Some(core::cmp::Ordering::Greater | core::cmp::Ordering::Equal)
    )
}

/// `line_search_minimum::quadratic_minimum(&x)` (0xb675b0): the abscissa of the minimum of the parabola through the
/// three points `(x[i], f[i])`, or `None` if the denominator is 0. The fields of the object: the points at +32, +40,
/// and +48, and the values at +80, +88, and +96. A NaN denominator gives a result, as `ucomisd` with `jp` does. O(1).
#[must_use]
pub fn quadratic_minimum(x: [f64; 3], f: [f64; 3]) -> Option<f64> {
    let a = x[2] - x[1];
    let b = x[2] - x[0];
    let fa = f[2] - f[0];
    let fb = f[2] - f[1];
    let denominator = a * fa - b * fb;
    if denominator == 0.0 {
        return None;
    }
    Some(x[2] - ((a * a) * fa - (b * b) * fb) * 0.5 / denominator)
}

/// The writes of `brent_stepper::current_bound(&low, &high)` (0xb66a40): the lower and the upper bound of the three
/// abscissas at +104, +112, and +120. A bound that the function does not write is `None`. The port follows the
/// branches of the disassembly, thus a NaN gives the bounds of the original. O(1).
#[must_use]
pub fn current_bound(v: [f64; 3]) -> (Option<f64>, Option<f64>) {
    /// The places of the code, by the address of their first instruction.
    #[derive(Clone, Copy)]
    enum At {
        L69,
        L6f,
        L7b,
        L90,
        La8,
        Lc0,
        Lc6,
        Ld0,
        Lf8,
    }
    let [x0, x1, x2] = v;
    let (mut low, mut high) = (None, None);
    let mut at = if below(x1, x0) || below(x2, x0) {
        At::L90
    } else {
        low = Some(x0);
        At::L69
    };
    loop {
        at = match at {
            At::L69 => {
                if x0 >= x1 {
                    At::Lc0
                } else {
                    At::L6f
                }
            }
            At::L6f => {
                if !below(x1, x0) && x1 >= x2 {
                    high = Some(x1);
                    return (low, high);
                }
                At::L7b
            }
            At::L7b => {
                if !below(x2, x0) && !below(x2, x1) {
                    high = Some(x2);
                }
                return (low, high);
            }
            At::L90 => {
                if below(x0, x1) {
                    At::Ld0
                } else if x2 >= x1 {
                    At::Lf8
                } else if below(x0, x2) {
                    At::L6f
                } else if below(x1, x2) {
                    At::Lc6
                } else {
                    At::La8
                }
            }
            At::La8 => {
                low = Some(x2);
                if below(x0, x1) { At::L6f } else { At::Lc0 }
            }
            At::Lc0 => {
                if below(x0, x2) {
                    At::L6f
                } else {
                    At::Lc6
                }
            }
            At::Lc6 => {
                high = Some(x0);
                return (low, high);
            }
            At::Ld0 => {
                if below(x0, x2) {
                    At::L69
                } else if x1 >= x2 {
                    At::La8
                } else if below(x0, x1) {
                    At::L6f
                } else {
                    At::Lc6
                }
            }
            At::Lf8 => {
                low = Some(x1);
                At::L69
            }
        };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_parabola_through_three_points_has_its_minimum() {
        // f(x) = (x - 1)² at 0, 0.5, and 2.
        assert_eq!(quadratic_minimum([0.0, 0.5, 2.0], [1.0, 0.25, 1.0]), Some(1.0));
        assert_eq!(quadratic_minimum([0.0, 1.0, 2.0], [1.0, 1.0, 1.0]), None);
    }

    #[test]
    fn the_bounds_are_the_least_and_the_greatest_abscissa() {
        for values in [
            [0.25, 0.5, 0.75],
            [0.75, 0.5, 0.25],
            [0.5, 0.25, 0.75],
            [0.5, 0.75, 0.25],
        ] {
            assert_eq!(current_bound(values), (Some(0.25), Some(0.75)), "{values:?}");
        }
        assert_eq!(current_bound([1.0, 1.0, 1.0]), (Some(1.0), Some(1.0)));
    }
}
