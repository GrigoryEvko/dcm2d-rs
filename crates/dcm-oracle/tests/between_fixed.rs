//! Measure the bond counters of the original after the between-fixed d nodes of `partition()` (task K.3).
//!
//! `partition()` (0x6ac5a0) makes a d node in `system_dimension_list` (+144) of main for some relations between two
//! fixed geometries. Each such d node adds one bond to each of its two g nodes. The d nodes stay in main until the
//! next `partition()` that divides main again, thus the hook before `DCM_delete_dimension_system` sees them.
//!
//! The unit tests of `dcm_core::system::partition` use the same numbers for the port.

use std::path::Path;

use dcm_oracle::measure::g_node_facts;
use dcm_oracle::{Runner, Scenario, acquire};

/// Play a scenario file on the original, and return the count at +20 of the bond list (+168) of each geometry, in
/// the order of the geometry ids of the file.
fn bond_counts(file: &str) -> Option<Vec<(u32, i32)>> {
    let oracle = acquire().expect("open the original library")?;
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("scenarios")
        .join(format!("{file}.json"));
    let scenario = Scenario::read(&path).expect("read the scenario");
    let ids: Vec<u32> = scenario.geometry.iter().map(|g| g.id).collect();
    let (_, counts) = Runner::original(&oracle)
        .run_with(&scenario, |hook| {
            ids.iter()
                .map(|&id| {
                    let g = hook.node(id).expect("the geometry is in the system");
                    // SAFETY: the node is an active g node of the run.
                    (id, unsafe { g_node_facts(g) }.bond_count)
                })
                .collect::<Vec<_>>()
        })
        .expect("run the scenario");
    Some(counts)
}

/// The measured bond counters: a between-fixed d node adds one bond to each fixed geometry of the relation.
///
/// - A fixed point on a fixed circle, at the centre of a fixed circle, or on a fixed line: one d node.
/// - `o4_angle_lines`: the fixed point 4 on the fixed line 1. `o4_twelve_geometries`: the fixed point 1 on the fixed
///   line 5. Each of the two geometries has one bond more than its application d nodes.
/// - Fixed geometries with no relation: no d node.
#[test]
fn the_between_fixed_d_nodes_add_bonds() {
    let cases: &[(&str, &[(u32, i32)])] = &[
        ("k3b_point_on_fixed_circle", &[(1, 2), (2, 2), (3, 1), (4, 1)]),
        ("k3b_point_at_fixed_centre", &[(1, 2), (2, 2), (3, 1), (4, 1)]),
        (
            "k3b_fixed_order",
            &[(1, 0), (2, 0), (3, 0), (4, 0), (5, 0), (6, 0), (7, 1), (8, 1)],
        ),
        ("o4_angle_lines", &[(1, 4), (2, 2), (3, 3), (4, 3)]),
        (
            "o4_twelve_geometries",
            &[
                (1, 5),
                (2, 3),
                (3, 2),
                (4, 3),
                (5, 6),
                (6, 4),
                (7, 4),
                (8, 5),
                (9, 2),
                (10, 1),
                (11, 1),
                (12, 2),
            ],
        ),
        ("r5b_point_on_line", &[(1, 1), (2, 1), (3, 1), (4, 1)]),
        ("r5b_concentric_free_radius", &[(1, 1), (2, 1), (3, 1), (4, 1)]),
    ];
    for &(file, expected) in cases {
        let Some(counts) = bond_counts(file) else {
            return;
        };
        assert_eq!(counts, expected, "{file}");
    }
}
