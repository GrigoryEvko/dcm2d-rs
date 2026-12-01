//! Play the backdoors of the solve statuses and of the transformation achieved signature (task C.1fm) on the original,
//! on the port, and on the drop-in library, and compare the logs and the journals.
//!
//! Each scenario calls `DCM2_used_num_occ`, `DCM2_used_lc_solving`, `DCM2_get_transformation_achieved_signature`,
//! and the step `cpp_object solve_statuses` (the five functions with a `D3U_string`) after each solve. The scenarios
//! give values to most positions of the statuses: the 1D Newton solves, the numerical subdiagrams, the split markers,
//! the pre-resolved nodes, the failed computes in a jiggle state, the chains, a last chance solve, the partition values
//! of `DCM2_partition_solve_sigs`, and the signature of the drags. Most scenarios come from the generated models of the
//! profiles `cad` and `wide` (their seeds are in the names). If the original is missing, the test of the original
//! stops with no error.
//!
//! The runner gives `DCM2_diff_solve_statuses` two names, thus the compare has no difference. Two more tests give the
//! compare texts with differences, directly to the original and to the drop-in library, and compare the outputs with
//! `dcm_core::system::solve_statuses::diff`.

use core::ffi::{c_char, c_int, c_void};

use dcm_core::system::solve_statuses::{ENTRY_COUNT, diff, output_text};
use dcm_oracle::journal::normal_form;
use dcm_oracle::port::{PortRunner, without_registration};
use dcm_oracle::{DcmApi, Library, Paths, Runner, Scenario, acquire, first_difference};

/// The callbacks of the generated models of the profile `cad`.
const CAD_CALLBACKS: &str = r#""ellipse_center","ellipse_direction","ellipse_major_radius","ellipse_minor_radius","dimension_point_update","equal_distance_dimension_point","equal_distance_dimension_point_update","pattern_multiplier","pattern_value_update","dimension_parameter","dimension_parameters","dimension_parameter_update","dimension_parameters_update","ellipse_dimension_parameter","spline_changed","variable_start_value","variable_new_value","equation_type","equation_constant_value","equation_coefficient_value""#;

/// The callbacks of the generated models of the profile `wide`: those of `cad` and nine more.
const WIDE_CALLBACKS: &str = r#""directed_distance","normal_alignment","equal_derivative_alignment","size_start_value","equal_value_dimension_type","scaling_centre","scale_direction","winding_angle_start_value","winding_angle_new_value""#;

/// The four steps after each solve.
const AFTER: &str = r#"{"op":"backdoor","function":"_Z17DCM2_used_num_occPv"},{"op":"backdoor","function":"_Z20DCM2_used_lc_solvingPv"},{"op":"backdoor","function":"_Z42DCM2_get_transformation_achieved_signaturePvPiS0_S0_"},{"op":"cpp_object","class":"solve_statuses"}"#;

/// Each scenario: its name, `true` for the callbacks of `wide` (else of `cad`, or none for `None`), the geometry, the
/// dimensions and the patterns, and the steps. The text `AFTER` in the steps becomes the four steps of [`AFTER`].
const SCENARIOS: [(&str, Option<bool>, &str, &str); 9] = [
    (
        // A journal: the signature takes a line number and writes its comment line, the other backdoors take none.
        "c1fm_journal",
        None,
        r#"[{"id":1,"point":[0.0,0.0]},{"id":2,"point":[3.0,4.0]}]"#,
        r#""dimensions":[{"id":10,"type":"DCM_DISTANCE","value":4.0,"geometry":[1,2]}],"steps":[{"op":"journal","options":1},{"op":"add_all"},{"op":"fix","id":1},{"op":"re_evaluate"},AFTER,{"op":"status","id":2}]"#,
    ),
    (
        // A closed chain (`split_closed_chain`).
        "c1fm_k6_square",
        None,
        r#"[{"id":1,"point":[0.0,0.0]},{"id":2,"point":[2.0,0.1]},{"id":3,"point":[2.2,2.1]},{"id":4,"point":[0.1,1.9]}]"#,
        r#""dimensions":[{"id":10,"type":"DCM_DISTANCE","value":2.0,"geometry":[1,2]},{"id":11,"type":"DCM_DISTANCE","value":2.0,"geometry":[2,3]},{"id":12,"type":"DCM_DISTANCE","value":2.0,"geometry":[3,4]},{"id":13,"type":"DCM_DISTANCE","value":2.0,"geometry":[4,1]}],"steps":[{"op":"set_option","option":"DCM_OP_USE_WORST_PARTIAL_STATUS_ON"},{"op":"set_option","option":"DCM_OP_CHAIN_SOLVING_ON"},{"op":"set_option","option":"DCM_OP_ABORT_ON"},{"op":"set_option2","key":17703,"value":0},{"op":"set_option2","key":10440,"value":0},{"op":"add_all"},{"op":"fix","id":1},{"op":"reset","n":0},{"op":"re_evaluate"},AFTER,{"op":"snapshot"}]"#,
    ),
    (
        // The partition values of `DCM2_partition_solve_sigs`.
        "c1fm_cad_173_sigs",
        Some(false),
        r#"[{"id":1,"point":[3.0500000000000003,1.9500000000000002]},{"id":2,"circle":{"center":[3.0500000000000003,1.9500000000000002],"radius":1.2000000000000002}},{"id":4,"point":[3.7,2.85]}]"#,
        r#""dimensions":[{"id":3,"type":"DCM_CONCENTRIC","value":0.0,"geometry":[1,2]},{"id":5,"type":"DCM_COINCIDENT","value":0.0,"geometry":[4,2],"help_points":{"2":[3.7,2.85]}},{"id":6,"type":"DCM_RADIUS","value":1.1400000000000001,"geometry":[2],"answers":{"dimension_rigid":"DCM_DIMENSION_NON_RIGID"}}],"steps":[{"op":"backdoor","function":"_Z25DCM2_partition_solve_sigsPvi","args":[{"int":1}]},{"op":"add","id":1},{"op":"add","id":2},{"op":"add","id":3},{"op":"fix","id":1},{"op":"add","id":4},{"op":"add","id":5},{"op":"add","id":6},{"op":"evaluate"},AFTER,{"op":"status","id":1},{"op":"status","id":2},{"op":"status","id":4}]"#,
    ),
    (
        // The 1D Newton solves of an ellipse, and a numerical subdiagram.
        "c1fm_wide_663",
        Some(true),
        r#"[{"id":1,"point":[3.3260112814465694,1.4761201979662721]},{"id":2,"ellipse":{"center":[3.3260112814465694,1.4761201979662721],"direction":[-0.9998050942134694,-0.019742684336116898],"major_radius":0.6685248783678915,"minor_radius":0.30089538390684245}},{"id":4,"point":[3.398778274808513,1.847560494769345]}]"#,
        r#""dimensions":[{"id":3,"type":"DCM_CONCENTRIC","value":0.0,"geometry":[1,2]},{"id":5,"type":"DCM_COINCIDENT","value":0.0,"geometry":[4,2],"help_parameters":{"2":4.622389740106893}},{"id":6,"type":"DCM_MAJOR_RADIUS","value":0.65,"geometry":[2],"answers":{"dimension_rigid":"DCM_DIMENSION_NON_RIGID"}},{"id":7,"type":"DCM_DISTANCE","value":0.30000000000000004,"geometry":[1,4],"answers":{"dimension_rigid":"DCM_DIMENSION_NON_RIGID"}},{"id":8,"type":"DCM_MINOR_RADIUS","value":0.30000000000000004,"geometry":[2],"answers":{"dimension_rigid":"DCM_DIMENSION_NON_RIGID"}}],"steps":[{"op":"set_option","option":"DCM_OP_USE_WORST_PARTIAL_STATUS_ON"},{"op":"set_option","option":"DCM_OP_SOLVE_NON_ALGEBRAIC_ON"},{"op":"set_option","option":"DCM_OP_CHIRALITY_STRICT_ON"},{"op":"set_option","option":"DCM_OP_MANAGE_CHANGING_SOFT_REFERENCES_ON"},{"op":"add","id":1},{"op":"add","id":2},{"op":"add","id":3},{"op":"fix","id":1},{"op":"evaluate"},AFTER,{"op":"add","id":4},{"op":"add","id":5},{"op":"add","id":6},{"op":"re_evaluate","flag":1},AFTER,{"op":"add","id":7},{"op":"add","id":8},{"op":"reset","n":0},{"op":"re_evaluate","flag":1},AFTER,{"op":"measured_value","id":7},{"op":"last_evaluation_type"},{"op":"set_value","id":6,"value":0.65},{"op":"re_evaluate","flag":0},AFTER,{"op":"status","id":4},{"op":"erase","id":4},{"op":"add","id":4},{"op":"add","id":5},{"op":"add","id":7},{"op":"evaluate"},AFTER]"#,
    ),
    (
        // The pre-resolved nodes of the patterns.
        "c1fm_cad_531",
        Some(false),
        r#"[{"id":1,"point":[0.0,0.0]},{"id":2,"line":{"point":[0.0,0.0],"direction":[1.0,0.0]}},{"id":3,"line":{"point":[0.0,0.0],"direction":[0.0,1.0]}},{"id":4,"point":[2.3000000000000003,2.5]},{"id":5,"line":{"point":[2.3000000000000003,2.5],"direction":[-2.4000000000000004,0.0]}},{"id":7,"point":[-0.1,2.5]},{"id":12,"point":[-0.8,2.5]},{"id":17,"point":[-1.0,2.5]},{"id":21,"point":[-2.5,2.5]}],"patterns":[{"id":11,"type":"pattern","geometry":[5]},{"id":16,"type":"pattern","geometry":[5]},{"id":20,"type":"pattern","geometry":[5]}]"#,
        r#""dimensions":[{"id":6,"type":"DCM_COINCIDENT","value":0.0,"geometry":[4,5]},{"id":8,"type":"DCM_COINCIDENT","value":0.0,"geometry":[7,5]},{"id":9,"type":"DCM_DISTANCE","value":2.4000000000000004,"geometry":[4,7],"answers":{"dimension_rigid":"DCM_DIMENSION_NON_RIGID"}},{"id":10,"type":"DCM_PARALLEL","value":0.0,"geometry":[5,2],"answers":{"dimension_alignment":"DCM_ALIGNMENT_NOT_SPECIFIED"}},{"id":13,"type":"DCM_PATTERNED","value":0.0,"geometry":[7,12,11],"multipliers":[1]},{"id":14,"type":"DCM_PATTERN_VALUE","value":0.7000000000000001,"geometry":[11]},{"id":15,"type":"DCM_DISTANCE","value":2.45,"geometry":[1,5],"answers":{"dimension_rigid":"DCM_DIMENSION_NON_RIGID"}},{"id":18,"type":"DCM_PATTERNED","value":0.0,"geometry":[4,17,16],"multipliers":[3]},{"id":19,"type":"DCM_PATTERN_VALUE","value":1.1,"geometry":[16]},{"id":22,"type":"DCM_PATTERNED","value":0.0,"geometry":[17,21,20],"multipliers":[3]},{"id":23,"type":"DCM_PATTERN_VALUE","value":0.5,"geometry":[20]},{"id":24,"type":"DCM_DISTANCE","value":3.3000000000000003,"geometry":[1,4],"answers":{"dimension_rigid":"DCM_DIMENSION_NON_RIGID"}}],"steps":[{"op":"add","id":1},{"op":"add","id":2},{"op":"add","id":3},{"op":"fix","id":1},{"op":"fix","id":2},{"op":"fix","id":3},{"op":"add","id":4},{"op":"add","id":5},{"op":"add","id":6},{"op":"add","id":7},{"op":"add","id":8},{"op":"re_evaluate","flag":1},AFTER,{"op":"add","id":9},{"op":"add","id":10},{"op":"add","id":11},{"op":"add","id":12},{"op":"add","id":13},{"op":"add","id":14},{"op":"add","id":15},{"op":"add","id":16},{"op":"add","id":17},{"op":"add","id":18},{"op":"add","id":19},{"op":"re_evaluate","flag":0},AFTER,{"op":"add","id":20},{"op":"add","id":21},{"op":"add","id":22},{"op":"add","id":23},{"op":"reset","n":0},{"op":"evaluate"},AFTER,{"op":"add","id":24},{"op":"reset","n":0},{"op":"evaluate"},AFTER,{"op":"underdefined_status","id":17},{"op":"measured_value","id":24},{"op":"call","function":"DCM_underdefined_dof","args":[{"node":4}]},{"op":"call","function":"DCM_underdefined_dof","args":[{"node":7}]}]"#,
    ),
    (
        // The split markers.
        "c1fm_wide_1948",
        Some(true),
        r#"[{"id":1,"point":[1.5,2.75]},{"id":2,"line":{"point":[1.5,2.75],"direction":[0.0,-0.3999999999999999]}},{"id":4,"point":[1.5,2.35]},{"id":6,"point":[1.5,2.7]},{"id":7,"line":{"point":[1.5,2.7],"direction":[-0.95,-1.0]}},{"id":9,"point":[0.55,1.7000000000000002]}]"#,
        r#""dimensions":[{"id":3,"type":"DCM_COINCIDENT","value":0.0,"geometry":[1,2]},{"id":5,"type":"DCM_COINCIDENT","value":0.0,"geometry":[4,2]},{"id":8,"type":"DCM_COINCIDENT","value":0.0,"geometry":[6,7]},{"id":10,"type":"DCM_COINCIDENT","value":0.0,"geometry":[9,7]},{"id":11,"type":"DCM_COINCIDENT","value":0.0,"geometry":[1,6]},{"id":12,"type":"DCM_DISTANCE","value":1.4000000000000001,"geometry":[6,9],"answers":{"dimension_rigid":"DCM_DIMENSION_NON_RIGID"}},{"id":13,"type":"DCM_ANGLE","value":5.497787143782138,"geometry":[2,7],"answers":{"dimension_rigid":"DCM_DIMENSION_NON_RIGID"}},{"id":14,"type":"DCM_DISTANCE","value":0.29,"geometry":[4,7],"answers":{"dimension_rigid":"DCM_DIMENSION_NON_RIGID"}},{"id":15,"type":"DCM_DISTANCE","value":1.01,"geometry":[6,9],"answers":{"dimension_rigid":"DCM_DIMENSION_NON_RIGID"},"direction":[-1.0,0.0]}],"steps":[{"op":"set_option","option":"DCM_OP_USE_WORST_PARTIAL_STATUS_ON"},{"op":"add","id":1},{"op":"add","id":2},{"op":"add","id":3},{"op":"add","id":4},{"op":"add","id":5},{"op":"add","id":6},{"op":"add","id":7},{"op":"add","id":8},{"op":"add","id":9},{"op":"add","id":10},{"op":"add","id":11},{"op":"add","id":12},{"op":"add","id":13},{"op":"add","id":14},{"op":"add","id":15},{"op":"re_evaluate","flag":0},AFTER,{"op":"set_value","id":14,"value":0.25},{"op":"evaluate"},AFTER,{"op":"status","id":1},{"op":"status","id":2},{"op":"status","id":4},{"op":"status","id":6},{"op":"status","id":7},{"op":"status","id":9},{"op":"fix","id":4},{"op":"evaluate"},AFTER]"#,
    ),
    (
        // Two drags of a circle: the transformation achieved signature.
        "c1fm_wide_3801",
        Some(true),
        r#"[{"id":1,"point":[0.0,0.0]},{"id":2,"line":{"point":[0.0,0.0],"direction":[1.0,0.0]}},{"id":3,"line":{"point":[0.0,0.0],"direction":[0.0,1.0]}},{"id":4,"point":[-0.2800937734101425,2.5965201874127546]},{"id":5,"point":[-0.03267570571066753,0.1494970450057796]},{"id":6,"circle":{"center":[-0.03267570571066753,0.1494970450057796],"radius":0.4544737634161998}}]"#,
        r#""dimensions":[{"id":7,"type":"DCM_CONCENTRIC","value":0.0,"geometry":[5,6]},{"id":8,"type":"DCM_DISTANCE","value":2.24,"geometry":[4,6],"answers":{"dimension_rigid":"DCM_DIMENSION_NON_RIGID"},"help_points":{"6":[-0.0783943646459331,0.6016653829716802]}},{"id":9,"type":"DCM_COINCIDENT","value":0.0,"geometry":[1,5]}],"steps":[{"op":"set_option","option":"DCM_OP_USE_WORST_PARTIAL_STATUS_ON"},{"op":"set_option","option":"DCM_OP_STATUS_420"},{"op":"set_option","option":"DCM_OP_CHIRALITY_STRICT_ON"},{"op":"set_option","option":"DCM_OP_DRAG_CONSISTENT_BEHAVIOUR_ON"},{"op":"add","id":1},{"op":"add","id":2},{"op":"add","id":3},{"op":"fix","id":1},{"op":"fix","id":2},{"op":"fix","id":3},{"op":"add","id":4},{"op":"add","id":5},{"op":"add","id":6},{"op":"add","id":7},{"op":"add","id":8},{"op":"add","id":9},{"op":"evaluate"},AFTER,{"op":"dynamic_evaluate","drags":[{"id":6,"transformation":"DCM_DT_TRANSLATION","matrix":[[1.0,0.0,0.02669088002679136],[0.0,1.0,-0.01620240609083333],[0.0,0.0,1.0]],"value":0.0}],"option":"DCM_DRAG_POSSIBLE","mode":"DCM_STANDARD_SOLVE"},AFTER,{"op":"dynamic_evaluate","drags":[{"id":6,"transformation":"DCM_DT_TRANSLATION","matrix":[[1.0,0.0,0.060691139976570385],[0.0,1.0,-0.019381006741617808],[0.0,0.0,1.0]],"value":0.0}],"option":"DCM_DRAG_POSSIBLE","mode":"DCM_STANDARD_SOLVE"},AFTER]"#,
    ),
    (
        // The failed computes in a jiggle state.
        "c1fm_wide_4828",
        Some(true),
        r#"[{"id":1,"point":[3.5,2.8000000000000003]},{"id":2,"circle":{"center":[3.5,2.8000000000000003],"radius":0.65}},{"id":4,"point":[3.35,3.45]}]"#,
        r#""dimensions":[{"id":3,"type":"DCM_CONCENTRIC","value":0.0,"geometry":[1,2]},{"id":5,"type":"DCM_LOCK_WHOLE","value":0.0,"geometry":[2]},{"id":6,"type":"DCM_COINCIDENT","value":0.0,"geometry":[4,2],"help_points":{"2":[0.0,0.0]}},{"id":7,"type":"DCM_DISTANCE","value":0.63,"geometry":[1,4],"answers":{"dimension_rigid":"DCM_DIMENSION_NON_RIGID"},"direction":[0.0,1.0]}],"steps":[{"op":"set_option","option":"DCM_OP_PRE_RESOLVE_LEVEL_3"},{"op":"set_option","option":"DCM_OP_NORMAL_TRANSLATION"},{"op":"add","id":1},{"op":"add","id":2},{"op":"add","id":3},{"op":"evaluate"},AFTER,{"op":"add","id":4},{"op":"add","id":5},{"op":"evaluate"},AFTER,{"op":"add","id":6},{"op":"add","id":7},{"op":"re_evaluate","flag":1},AFTER,{"op":"status","id":1},{"op":"status","id":2},{"op":"status","id":4},{"op":"freeze","id":1},{"op":"evaluate"},AFTER,{"op":"status","id":1},{"op":"status","id":2},{"op":"status","id":4},{"op":"status","id":3},{"op":"status","id":5},{"op":"status","id":6},{"op":"status","id":7},{"op":"set_value","id":7,"value":0.8},{"op":"re_evaluate","flag":1},AFTER,{"op":"constraint_balance"},{"op":"fix","id":4},{"op":"re_evaluate","flag":1},AFTER,{"op":"call","function":"DCM_enquire_transform","args":[{"node":2}]}]"#,
    ),
    (
        // A last chance solve during the drags of a point.
        "c1fm_wide_4965",
        Some(true),
        r#"[{"id":1,"point":[0.0,0.0]},{"id":2,"line":{"point":[0.0,0.0],"direction":[1.0,0.0]}},{"id":3,"line":{"point":[0.0,0.0],"direction":[0.0,1.0]}},{"id":4,"point":[1.6808804386671594,2.7390844268797285]},{"id":5,"line":{"point":[1.6808804386671594,2.7390844268797285],"direction":[-0.9212633566864095,0.46313221085564127]}},{"id":7,"point":[0.75961708198075,3.20221663773537]}]"#,
        r#""dimensions":[{"id":6,"type":"DCM_COINCIDENT","value":0.0,"geometry":[4,5]},{"id":8,"type":"DCM_COINCIDENT","value":0.0,"geometry":[7,5]},{"id":9,"type":"DCM_DISTANCE","value":3.17,"geometry":[1,5],"answers":{"dimension_rigid":"DCM_DIMENSION_NON_RIGID"}},{"id":10,"type":"DCM_DISTANCE","value":1.1,"geometry":[4,7],"answers":{"dimension_rigid":"DCM_DIMENSION_NON_RIGID"}}],"steps":[{"op":"set_option","option":"DCM_OP_CHAIN_SOLVING_ON"},{"op":"set_option","option":"DCM_OP_ANALYSE_OVERDEFINED_ON"},{"op":"set_option","option":"DCM_OP_ALLOW_ZERO_RADIUS_ON"},{"op":"set_option","option":"DCM_OP_STATUS_400"},{"op":"add","id":1},{"op":"add","id":2},{"op":"add","id":3},{"op":"fix","id":1},{"op":"fix","id":2},{"op":"fix","id":3},{"op":"add","id":4},{"op":"add","id":5},{"op":"add","id":6},{"op":"add","id":7},{"op":"add","id":8},{"op":"add","id":9},{"op":"add","id":10},{"op":"re_evaluate","flag":1},AFTER,{"op":"dynamic_evaluate","drags":[{"id":7,"transformation":"DCM_DT_TRANSLATION","matrix":[[1.0,0.0,-0.029052984547876626],[0.0,1.0,-0.05676613699722383],[0.0,0.0,1.0]],"value":0.0}],"option":"DCM_DRAG_POSSIBLE","mode":"DCM_MINIMUM_MOVE_SOLVE"},AFTER,{"op":"dynamic_evaluate","drags":[{"id":7,"transformation":"DCM_DT_TRANSLATION","matrix":[[1.0,0.0,-0.009327840216787847],[0.0,1.0,-0.03265525931207341],[0.0,0.0,1.0]],"value":0.0}],"option":"DCM_DRAG_POSSIBLE","mode":"DCM_MINIMUM_MOVE_SOLVE"},AFTER,{"op":"dynamic_evaluate","drags":[{"id":7,"transformation":"DCM_DT_TRANSLATION","matrix":[[1.0,0.0,-0.021426561896960714],[0.0,1.0,-0.09496840395869949],[0.0,0.0,1.0]],"value":0.0}],"option":"DCM_DRAG_POSSIBLE","mode":"DCM_MINIMUM_MOVE_SOLVE"},AFTER,{"op":"undo_evaluation","mode":"DCM_UNDO_TO_PREVIOUS"},{"op":"status","id":5},{"op":"set_value","id":9,"value":2.6},{"op":"re_evaluate","flag":1},AFTER,{"op":"call","function":"DCM_check_type","args":[{"enum":"DCM_PARALLEL"},{"node":2},{"node":7},"null","null"]}]"#,
    ),
];

/// Return the scenario of a row of [`SCENARIOS`].
fn scenario(row: &(&str, Option<bool>, &str, &str)) -> Scenario {
    let (name, wide, geometry, rest) = *row;
    let callbacks = match wide {
        None => r#""abort_dcm""#.to_owned(),
        Some(false) => CAD_CALLBACKS.to_owned(),
        Some(true) => format!("{CAD_CALLBACKS},{WIDE_CALLBACKS}"),
    };
    let text = format!(
        r#"{{"name":"{name}","callbacks":[{callbacks}],"geometry":{geometry},{}}}"#,
        rest.replace("AFTER", AFTER)
    );
    Scenario::from_json(&text).unwrap_or_else(|error| panic!("{name}: an incorrect scenario: {error}"))
}

/// The port gives the log and the journals of the original.
#[test]
fn the_statuses_of_the_port_agree_with_the_original() {
    let paths = Paths::from_environment().expect("read the paths of the original");
    if let Some(missing) = paths.first_missing() {
        eprintln!("the test stops with no error, because {} is missing", missing.display());
        return;
    }
    let oracle = acquire().expect("open the original").expect("the original is there");
    for row in &SCENARIOS {
        let scenario = scenario(row);
        let name = &scenario.name;
        let port = PortRunner.run(&scenario).expect("run the scenario on the port");
        assert!(port.stop.is_none(), "{name}: the port stops: {:?}", port.stop);
        let (log, journals) = Runner::original(&oracle)
            .run_journals(&scenario)
            .expect("run the scenario on the original");
        assert_eq!(log.errors().count(), 0, "{name}: the log of the original has errors");
        if let Some(difference) = first_difference(&without_registration(&log), &port.log) {
            panic!("{name}: the port is different from the original:\n{difference}");
        }
        let theirs: Vec<String> = journals.iter().map(|text| normal_form(text)).collect();
        let ours: Vec<String> = port.journals.iter().map(|text| normal_form(text)).collect();
        assert_eq!(theirs.len(), ours.len(), "{name}: the number of journals");
        for (index, (theirs, ours)) in theirs.iter().zip(&ours).enumerate() {
            let line = theirs.lines().zip(ours.lines()).position(|(a, b)| a != b);
            assert!(
                line.is_none() && theirs.lines().count() == ours.lines().count(),
                "{name}: the journal {index} is different at the line {line:?}:\n{:?}\n{:?}",
                line.and_then(|n| theirs.lines().nth(n)),
                line.and_then(|n| ours.lines().nth(n))
            );
        }
        if !theirs.is_empty() {
            assert!(
                theirs[0].contains("Backdoor call"),
                "{name}: the journal of the original has the comment line of the signature"
            );
        }
    }
}

/// The drop-in `libdcu2d.so` gives the log and the journals of the port. Cargo writes the library of the
/// dev-dependency `dcm-cpp` into the directory of this test program, and nextest runs each test in its own process.
#[test]
fn the_statuses_of_the_drop_in_library_agree_with_the_port() {
    let program = std::env::current_exe().expect("find the path of the test program");
    let path = program
        .parent()
        .expect("the test program is in a directory")
        .join("libdcu2d.so");
    let library = Library::open(&path).unwrap_or_else(|error| panic!("cannot open {}: {error}", path.display()));
    let api = DcmApi::load(&library).expect("load the C functions of the drop-in library");
    for row in &SCENARIOS {
        let scenario = scenario(row);
        let name = &scenario.name;
        let (log, journals) = Runner::with_library(&api, "libdcu2d.so (dcm-cpp)", &library)
            .stop_at_stubs()
            .run_journals(&scenario)
            .expect("run the scenario on the drop-in library");
        assert_eq!(
            log.errors().count(),
            0,
            "{name}: the log of the drop-in library has errors"
        );
        let port = PortRunner.run(&scenario).expect("run the scenario on the port");
        if let Some(difference) = first_difference(&port.log, &without_registration(&log)) {
            panic!("{name}: the drop-in library is different from the port:\n{difference}");
        }
        let normal = |texts: &[String]| texts.iter().map(|text| normal_form(text)).collect::<Vec<_>>();
        assert!(
            normal(&journals) == normal(&port.journals),
            "{name}: the journals of the drop-in library and of the port are different"
        );
    }
    // The process ends with the library open. A close of the library is not necessary, and it runs no Rust code.
    std::mem::forget(library);
}

unsafe extern "C" {
    fn malloc(size: usize) -> *mut c_void;
    fn free(pointer: *mut c_void);
}

/// A `D3U_string`: the characters, the length, and the capacity.
#[repr(C)]
struct D3uString {
    /// The characters with a zero byte after them, or null
    data: *mut c_char,
    /// The length
    len: usize,
    /// The capacity
    cap: usize,
}

impl D3uString {
    /// A string with the characters of `text` in memory of `malloc`. An empty text gives a null buffer.
    fn new(text: &str) -> Self {
        if text.is_empty() {
            return Self {
                data: core::ptr::null_mut(),
                len: 0,
                cap: 0,
            };
        }
        // SAFETY: `malloc` has no precondition, the buffer has the length plus one byte, and the copy fills it.
        unsafe {
            let data = malloc(text.len() + 1).cast::<c_char>();
            assert!(!data.is_null(), "malloc gives memory");
            core::ptr::copy_nonoverlapping(text.as_ptr(), data.cast::<u8>(), text.len());
            *data.add(text.len()) = 0;
            Self {
                data,
                len: text.len(),
                cap: text.len(),
            }
        }
    }

    /// The characters of the string.
    fn text(&self) -> String {
        if self.data.is_null() {
            return String::new();
        }
        // SAFETY: the string has `len` characters at `data`.
        let bytes = unsafe { core::slice::from_raw_parts(self.data.cast::<u8>(), self.len) };
        String::from_utf8_lossy(bytes).into_owned()
    }
}

impl Drop for D3uString {
    fn drop(&mut self) {
        // SAFETY: the buffer is null or memory of `malloc` (also after a write of the library, which uses `operator
        // new[]` or `malloc`).
        unsafe { free(self.data.cast()) };
    }
}

/// The C signature of `DCM2_diff_solve_statuses`.
type DiffFunction = unsafe extern "C" fn(
    *mut c_void,
    *const D3uString,
    *const D3uString,
    *mut c_int,
    *mut c_int,
    *mut D3uString,
    *mut D3uString,
) -> c_int;

/// The C signature of `DCM2_solve_statuses_entry_string`.
type EntryFunction = unsafe extern "C" fn(*mut c_void, c_int, *mut D3uString) -> c_int;

/// Give the compare and the entry names of `library` texts with differences, and compare the outputs with the work of
/// `dcm_core`. A dimension system of `DCM_dimension_system3` gives the manager.
fn compare_texts(library: &Library) {
    type Raw = core::ptr::NonNull<c_void>;
    let symbol = |name: &core::ffi::CStr| library.symbol(name).unwrap_or_else(|error| panic!("{error}"));
    // SAFETY (of each transmute): the symbols have these C signatures.
    let (make, delete, compare, entry) = unsafe {
        (
            core::mem::transmute::<Raw, unsafe extern "C" fn(f64, f64, *mut c_void) -> *mut c_void>(symbol(
                c"DCM_dimension_system3",
            )),
            core::mem::transmute::<Raw, unsafe extern "C" fn(*mut c_void)>(symbol(c"DCM_delete_dimension_system")),
            core::mem::transmute::<Raw, DiffFunction>(symbol(
                c"_Z24DCM2_diff_solve_statusesPvRK10D3U_stringS2_PiS3_RS0_S4_",
            )),
            core::mem::transmute::<Raw, EntryFunction>(symbol(c"_Z32DCM2_solve_statuses_entry_stringPviR10D3U_string")),
        )
    };
    // SAFETY: the application pointer is opaque, and no callback runs.
    let ds = unsafe { make(1e-8, 1000.0, core::ptr::dangling_mut::<c_void>()) };
    assert!(!ds.is_null(), "the dimension system is made");
    let values: [i32; ENTRY_COUNT] = core::array::from_fn(|i| i32::try_from(i).unwrap_or(0) * 3 - 7);
    let mut changed = values;
    changed[1] = 40;
    changed[20] = -5;
    changed[22] = i32::MAX;
    changed[25] = 9;
    let a = output_text(&values);
    let b = output_text(&changed);
    let cases = [
        (a.clone(), b.clone(), "", ""),
        (b.clone(), a.clone(), "", "kept"),
        (a.clone(), a.clone(), "", ""),
        (a.clone(), b, "kept", ""),
        (
            "worst_nr1_steps 4, num_occ_used x".to_owned(),
            "worst_nr1_steps\t-12".to_owned(),
            "",
            "",
        ),
        ("average_nr1_steps".to_owned(), "1 average_nr1_steps".to_owned(), "", ""),
        (String::new(), "number of chains 99999999999".to_owned(), "", ""),
    ];
    for (s1, s2, msg, delta) in cases {
        let (t1, t2) = (D3uString::new(&s1), D3uString::new(&s2));
        let (mut m, mut d) = (D3uString::new(msg), D3uString::new(delta));
        let mut count: c_int = -7;
        let mut positions = [-7; 23];
        // SAFETY: the strings are live, and the positions have room for each position of the compare.
        let result = unsafe {
            compare(
                ds,
                &raw const t1,
                &raw const t2,
                &raw mut count,
                positions.as_mut_ptr(),
                &raw mut m,
                &raw mut d,
            )
        };
        let expected = diff(s1.as_bytes(), s2.as_bytes(), msg.is_empty(), delta.is_empty());
        let n = usize::try_from(count).expect("a count of 0 or more");
        assert_eq!(
            (result, &positions[..n]),
            (expected.result, expected.positions.as_slice()),
            "{s1:?} {s2:?}"
        );
        assert_eq!(
            m.text(),
            expected.message.unwrap_or_else(|| msg.to_owned()),
            "the message of {s1:?}"
        );
        assert_eq!(
            d.text(),
            expected.delta.unwrap_or_else(|| delta.to_owned()),
            "the delta of {s1:?}"
        );
    }
    for i in [-1, 0, 1, 12, 31, 32] {
        let mut s = D3uString::new("kept");
        // SAFETY: the string is live.
        let result = unsafe { entry(ds, i, &raw mut s) };
        let name = dcm_core::system::solve_statuses::entry_name(i);
        assert_eq!(
            (result, s.text()),
            (c_int::from(name.is_some()), name.unwrap_or("kept").to_owned())
        );
    }
    // SAFETY: the system is live.
    unsafe { delete(ds) };
}

/// The compare of the original gives the outputs of `dcm_core` for texts with differences.
#[test]
fn the_compare_of_the_original_agrees_with_the_core() {
    let paths = Paths::from_environment().expect("read the paths of the original");
    if let Some(missing) = paths.first_missing() {
        eprintln!("the test stops with no error, because {} is missing", missing.display());
        return;
    }
    let oracle = acquire().expect("open the original").expect("the original is there");
    compare_texts(oracle.library());
}

/// The compare of the drop-in library gives the outputs of `dcm_core` for texts with differences.
#[test]
fn the_compare_of_the_drop_in_library_agrees_with_the_core() {
    let program = std::env::current_exe().expect("find the path of the test program");
    let path = program
        .parent()
        .expect("the test program is in a directory")
        .join("libdcu2d.so");
    let library = Library::open(&path).unwrap_or_else(|error| panic!("cannot open {}: {error}", path.display()));
    compare_texts(&library);
    std::mem::forget(library);
}
