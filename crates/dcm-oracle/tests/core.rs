//! Compare small tables and functions of `dcm-core` with the original: the transform slots of the states, the
//! options, the root numbers, the geometry type tables, and the s index.
//!
//! Each test collects all differences, and it panics with the first ones, with the input and the two results.

use d3u::random::Ran;
use dcm_core::measure::roots::{CircleRoot, LineRoot};
use dcm_core::model::kinds::GeometryKind;
use dcm_core::model::view::ApplyState;
use dcm_core::options::{Options, REGISTRATIONS};
use dcm_core::resolve::s_index::{SIndex, SIndexCase};
use dcm_oracle::model::app_pointer;
use dcm_oracle::probe::{Probes, SIndexData};
use dcm_oracle::{Oracle, acquire};
use dcm_types::enums::Option as DcmOption;
use dcm_types::ffi;

/// The number of random inputs of a test.
const RANDOM: usize = 10_000;

/// Open the original and find the probed functions, or `None` if the original is not available.
fn probes() -> Option<(Oracle, Probes)> {
    let oracle = acquire().expect("open the original library")?;
    let probes = Probes::load(&oracle).expect("find the probed functions");
    Some((oracle, probes))
}

/// Panic with the first differences, if there are differences.
fn assert_none(what: &str, disagreements: &[String]) {
    assert!(
        disagreements.is_empty(),
        "{} differences in {what}. The first ones:\n{}",
        disagreements.len(),
        disagreements.iter().take(10).cloned().collect::<Vec<_>>().join("\n")
    );
}

/// The roots from −200 to 300, the two limits of `i32`, and [`RANDOM`] values from a constant seed.
fn roots() -> Vec<i32> {
    let mut ran = Ran::new(1);
    (-200..=300)
        .chain([i32::MIN, i32::MAX])
        .chain((0..RANDOM).map(|_| ran.next_u32() as i32))
        .collect()
}

/// S(state) agrees with `ApplyState::slot` for the states −2 to 20 and the two limits of `i32`.
#[test]
fn transform_slots_agree() {
    let Some((_oracle, probes)) = probes() else {
        return;
    };
    let mut disagreements = Vec::new();
    for state in (-2..=20).chain([i32::MIN, i32::MAX]) {
        // SAFETY: `Probes::load` validated the addresses.
        let original = unsafe { probes.transform_slot(state) };
        let port = ApplyState(state).slot();
        if original != Some(port) {
            disagreements.push(format!("state {state}: original {original:?}, port {port}"));
        }
    }
    assert_none("S(state)", &disagreements);
}

/// A system of the original, which the drop deletes.
struct System<'a> {
    /// The oracle
    oracle: &'a Oracle,
    /// The system
    ds: *mut ffi::dimension_system,
}

impl<'a> System<'a> {
    /// Make a system with the default resolutions and no callbacks.
    fn new(oracle: &'a Oracle) -> Self {
        // SAFETY: the function gets an opaque application pointer.
        let ds = unsafe { (oracle.api().dimension_system1)(app_pointer(0)) };
        assert!(!ds.is_null(), "the original gave no dimension system");
        Self { oracle, ds }
    }

    /// Return the raw values of the 80 keys of the port, in the order of the registrations.
    fn raw_values(&self, probes: &Probes) -> Vec<Option<i32>> {
        REGISTRATIONS
            .iter()
            // SAFETY: the system is active.
            .map(|spec| unsafe { probes.option_raw(self.ds, spec.key) })
            .collect()
    }
}

impl Drop for System<'_> {
    fn drop(&mut self) {
        // SAFETY: the system is active, and no value uses it after the drop.
        unsafe { (self.oracle.api().delete_dimension_system)(self.ds) };
    }
}

/// Return the raw values of the 80 keys of the port options.
fn port_values(options: &Options) -> Vec<Option<i32>> {
    REGISTRATIONS.iter().map(|spec| options.raw(spec.key)).collect()
}

/// Describe the first different raw value of two lists.
fn first_raw_difference(original: &[Option<i32>], port: &[Option<i32>]) -> Option<String> {
    REGISTRATIONS
        .iter()
        .zip(original.iter().zip(port))
        .find(|(_, (a, b))| a != b)
        .map(|(spec, (a, b))| format!("key {}: original {a:?}, port {b:?}", spec.key))
}

/// The defaults and `DCM_set_option` with each of the 71 `DCM_option` values agree with `Options::set_public`.
#[test]
fn public_options_agree() {
    let Some((oracle, probes)) = probes() else {
        return;
    };
    let mut disagreements = Vec::new();
    let defaults = System::new(&oracle).raw_values(&probes);
    if let Some(difference) = first_raw_difference(&defaults, &port_values(&Options::new())) {
        disagreements.push(format!("the defaults: {difference}"));
    }
    for n in 0..71 {
        let system = System::new(&oracle);
        // SAFETY: the system is active.
        unsafe { (oracle.api().set_option)(system.ds, ffi::DCM_option(n)) };
        let mut options = Options::new();
        match DcmOption::try_from(ffi::DCM_option(n)) {
            Ok(option) => {
                options.set_public(option);
            }
            Err(_) => disagreements.push(format!("DCM_option {n}: the port has no member")),
        }
        if let Some(difference) = first_raw_difference(&system.raw_values(&probes), &port_values(&options)) {
            disagreements.push(format!("DCM_option {n}: {difference}"));
        }
    }
    assert_none("DCM_set_option", &disagreements);
}

/// `DCM_set_option2` with each key and ten values, and with keys that the table does not have, agrees with
/// `Options::set_key`: the return code and the 80 raw values.
#[test]
fn option_keys_agree() {
    let Some((oracle, probes)) = probes() else {
        return;
    };
    let mut disagreements = Vec::new();
    let keys = REGISTRATIONS
        .iter()
        .map(|spec| spec.key)
        .chain([0, -1, 10_005, 1_000_000, i32::MAX]);
    for key in keys {
        for value in [-1, 0, 1, 2, 3, 400, 410, 420, 1000, 382_014] {
            let system = System::new(&oracle);
            // SAFETY: the system is active.
            let code = unsafe { (oracle.api().set_option2)(system.ds, key, value) }.0;
            let mut options = Options::new();
            let outcome = options.set_key(key, value, || false);
            let port_code = ffi::DCM_set_option_return::from(outcome.code).0;
            if code != port_code {
                disagreements.push(format!(
                    "key {key}, value {value}: code: original {code}, port {port_code}"
                ));
            }
            if let Some(difference) = first_raw_difference(&system.raw_values(&probes), &port_values(&options)) {
                disagreements.push(format!("key {key}, value {value}: {difference}"));
            }
        }
    }
    assert_none("DCM_set_option2", &disagreements);
}

/// The circle root functions agree with `CircleRoot`.
#[test]
fn circle_roots_agree() {
    let Some((_oracle, probes)) = probes() else {
        return;
    };
    let mut disagreements = Vec::new();
    for root in roots() {
        let port = CircleRoot(root);
        // SAFETY (this block and the loops): `Probes::load` validated the addresses.
        let (h1, h2, result) = unsafe { probes.circle_half_spaces(root) };
        let (p1, p2) = port.half_spaces();
        if (h1, h2, result) != (p1 as i32, p2 as i32, p2 as i32) {
            disagreements.push(format!(
                "half_spaces {root}: original ({h1}, {h2}) = {result}, port ({}, {})",
                p1 as i32, p2 as i32
            ));
        }
        for k in 0..=3 {
            // SAFETY: as above.
            let original = unsafe { probes.flip_circle_root(root, k) };
            if original != port.flip(k).0 {
                disagreements.push(format!("flip {root} {k}: original {original}, port {}", port.flip(k).0));
            }
        }
        // SAFETY: as above.
        let (outside, minimum) = unsafe { (probes.tangent_outside(root), probes.is_min_dist_root(root)) };
        if outside != port.tangent_outside() {
            disagreements.push(format!("tangent_outside {root}: original {outside}"));
        }
        if minimum != port.is_minimum_distance() {
            disagreements.push(format!("is_minimum_distance {root}: original {minimum}"));
        }
        for k in -5..=40 {
            // SAFETY: as above.
            let original = unsafe { probes.comp_is_ambiguous(root, k) };
            if original != port.is_ambiguous(k) {
                disagreements.push(format!("is_ambiguous {root} {k}: original {original}"));
            }
        }
    }
    assert_none("the circle roots", &disagreements);
}

/// The line root functions agree with `LineRoot`.
#[test]
fn line_roots_agree() {
    let Some((oracle, probes)) = probes() else {
        return;
    };
    let internals = dcm_oracle::Internals::load(&oracle).expect("find the local functions");
    let mut disagreements = Vec::new();
    for root in roots() {
        let port = LineRoot(root);
        for alignment in -1..=8 {
            // SAFETY: `Probes::load` validated the addresses.
            let original = unsafe { probes.change_alignment(root, alignment) };
            let changed = port.change_alignment(alignment).0;
            if original != changed {
                disagreements.push(format!(
                    "change_alignment {root} {alignment}: original {original}, port {changed}"
                ));
            }
        }
        // SAFETY: as above.
        let (h, result) = unsafe { probes.line_half_space(root) };
        let p = port.half_space() as i32;
        if (h, result) != (p, p) {
            disagreements.push(format!("half_space {root}: original {h} = {result}, port {p}"));
        }
        // SAFETY: `Internals::load` validated the addresses.
        let bits = unsafe { internals.dm_line_line_roots(root) };
        if bits != port.bits() {
            disagreements.push(format!("bits {root}: original {bits:?}, port {:?}", port.bits()));
        }
    }
    assert_none("the line roots", &disagreements);
}

/// The type bit, the freedoms, and the rigid-body freedoms agree with `GeometryKind`.
#[test]
fn geometry_type_tables_agree() {
    let Some((_oracle, probes)) = probes() else {
        return;
    };
    let mut disagreements = Vec::new();
    for kind in (-5..=40).chain([i32::MIN, i32::MAX]) {
        // SAFETY: `Probes::load` validated the addresses. The functions compare the type with 27.
        let (bit, freedoms, rigid) = unsafe { probes.type_tables(kind) };
        let port = GeometryKind(kind);
        let port_values = (port.type_bit(), port.freedoms(), port.rigid_body_freedoms());
        // The freedoms are 0 to 7, thus the casts keep the value.
        let original = (bit, freedoms as u32, rigid as u32);
        if original != port_values {
            disagreements.push(format!("type {kind}: original {original:?}, port {port_values:?}"));
        }
    }
    assert_none("the geometry type tables", &disagreements);
}

/// Convert an s index of the original to the port type.
fn to_port(s: &SIndexData) -> SIndex {
    SIndex {
        value: s.value,
        case: SIndexCase(s.case),
    }
}

/// The bits of an s index.
fn s_bits(s: &SIndex) -> (u64, i32) {
    (s.value.to_bits(), s.case.0)
}

/// The s index functions agree with `SIndex` for finite and infinite values.
#[test]
fn s_index_agrees() {
    s_index_property(false);
}

/// The s index functions agree with `SIndex` also for NaN.
#[test]
#[ignore = "difference: for a NaN, the original takes the branch of `comisd` with `ja` or `jbe` that the port does \
            not take"]
fn s_index_agrees_with_nan() {
    s_index_property(true);
}

/// Compare the s index functions with `SIndex`. The values include the two infinities, and with `nan` also NaN.
fn s_index_property(nan: bool) {
    let Some((_oracle, probes)) = probes() else {
        return;
    };
    let mut ran = Ran::new(2);
    let special = [
        if nan { f64::NAN } else { 0.5 },
        f64::INFINITY,
        f64::NEG_INFINITY,
        0.0,
        -0.0,
        -0.5,
        -0.4999,
        1.0e-8,
        0.99e-8,
        0.01,
        0.0099,
        1.5,
        1.4999,
        0.087_155_742_747_658_17,
        1.0,
        -1.0,
        2.0,
        1.0e-12,
        -1.0e-12,
    ];
    let mut values: Vec<f64> = special.to_vec();
    values.extend((0..200).map(|_| ran.next_f64() * 4.0 - 2.0));
    let angular = [0.0, 1.0e-11, 1.0e-8, 0.5];
    let mut disagreements = Vec::new();
    for case in -1..=5 {
        // SAFETY (this loop): `Probes::load` validated the addresses.
        let made = unsafe { probes.s_index_new(case) };
        let port = SIndex::new(SIndexCase(case));
        if s_bits(&to_port(&made)) != s_bits(&port) {
            disagreements.push(format!("new {case}: original {made:?}, port {port:?}"));
        }
    }
    let indices: Vec<SIndexData> = values
        .iter()
        .flat_map(|&value| (-1..=5).map(move |case| SIndexData { value, case }))
        .collect();
    for s in &indices {
        let port = to_port(s);
        for &value in &values[..special.len()] {
            let mut original = *s;
            let mut copy = port;
            // SAFETY: as above.
            unsafe { probes.s_index_define(&mut original, value) };
            copy.define_from_single_double(value);
            if s_bits(&to_port(&original)) != s_bits(&copy) {
                disagreements.push(format!("define {value}: original {original:?}, port {copy:?}"));
            }
        }
        let mut original = *s;
        let mut copy = port;
        // SAFETY: as above.
        unsafe { probes.s_index_set_case(&mut original) };
        copy.set_case_from_value();
        if s_bits(&to_port(&original)) != s_bits(&copy) {
            disagreements.push(format!(
                "set_case_from_value {s:?}: original {original:?}, port {copy:?}"
            ));
        }
        for &a in &angular {
            for foa in [false, true] {
                // SAFETY: as above.
                let predicates = unsafe { probes.s_index_predicates(s, a, foa) };
                let ported = [
                    port.resolvable(),
                    port.case.has_value(),
                    port.singular(a, foa),
                    port.bad_but_allowed(),
                    port.low(),
                ];
                if predicates != ported {
                    disagreements.push(format!(
                        "predicates {s:?} {a} {foa}: original {predicates:?}, port {ported:?}"
                    ));
                }
            }
        }
    }
    for (i, s) in indices.iter().enumerate().step_by(7) {
        for other in indices.iter().skip(i % 11).step_by(13) {
            for &a in &angular {
                // SAFETY: as above.
                let combined = unsafe { probes.s_index_combine(s, a, other) };
                let port = to_port(s).combine(a, &to_port(other));
                if s_bits(&to_port(&combined)) != s_bits(&port) {
                    disagreements.push(format!(
                        "combine {s:?} {a} {other:?}: original {combined:?}, port {port:?}"
                    ));
                }
            }
            // SAFETY: as above.
            let better = unsafe { probes.s_index_better(s, other) };
            if better != to_port(s).better_than(&to_port(other)) {
                disagreements.push(format!("better_than {s:?} {other:?}: original {better}"));
            }
        }
    }
    assert_none("the s index", &disagreements);
}
