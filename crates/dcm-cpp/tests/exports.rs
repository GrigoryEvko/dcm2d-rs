//! The load check of the drop-in `libdcu2d.so`: its dynamic symbols and its dynamic section.
//!
//! The test reads the ELF files. It does not load a library. Two tests also read the COMSOL libraries and the original,
//! if they are at their paths. Set `DCM_COMSOL_LIB_DIR` and `DCM_ORACLE_LIB` for different paths.

use std::collections::BTreeSet;
use std::path::{Path, PathBuf};

use object::read::elf::{Dyn, ElfFile64, FileHeader};
use object::{Object, ObjectSymbol, elf};

/// The 50 symbols of `libdcu2d.so` that `libcsbasiccghandler.so`, `libcscghandlerimpl.so`, and `libcscgdrawedit.so`
/// of COMSOL 6.4 import (`nm -D --undefined-only`).
const COMSOL_IMPORTS: [&str; 50] = [
    "_ZN16dimension_system10add_copy_gEPvP6g_node",
    "_ZN16dimension_system10add_g_to_eEPvP6e_nodeP6g_node",
    "_ZN16dimension_system10add_p_to_eEPvP6e_nodeP6p_node",
    "_ZN16dimension_system10add_v_to_eEPvP6e_nodeP6v_node",
    "_ZN16dimension_system10set_optionE10DCM_option",
    "_ZN16dimension_system10set_optionEii",
    "_ZN16dimension_system11add_patternEPvP6g_node",
    "_ZN16dimension_system11re_evaluateEiPP6g_nodei16DCM_solving_mode",
    "_ZN16dimension_system12add_spline_gEPvP11DCM_bs_dataP13DCM_bs_status",
    "_ZN16dimension_system14add_pattern_2dEPvP6g_nodeS2_",
    "_ZN16dimension_system14help_parameterEP6g_nodeP6d_node",
    "_ZN16dimension_system14parameter_nodeEPvP6d_node18DCM_constraint_end",
    "_ZN16dimension_system14parameter_nodeEPvP6g_nodeP6d_node",
    "_ZN16dimension_system14replace_splineEP6g_nodeP11DCM_bs_data",
    "_ZN16dimension_system15help_parametersEP6d_nodePd",
    "_ZN16dimension_system15undo_evaluationE13DCM_undo_mode",
    "_ZN16dimension_system16dynamic_evaluateEiPP6g_nodePPA3_dPdP27DCM_dragging_transformationP19DCM_dragging_result19DCM_dragging_option16DCM_solving_mode",
    "_ZN16dimension_system16spline_evaluatorEP6g_nodedi22DCM_discontinuity_sidePd",
    "_ZN16dimension_system18constraint_balanceEPiS0_S0_",
    "_ZN16dimension_system22add_relative_transformEPv",
    "_ZN16dimension_system25enquire_frustum_functionsEP21DCM_frustum_functions",
    "_ZN16dimension_system26register_frustum_functionsEP21DCM_frustum_functions",
    "_ZN16dimension_system3fixEP6g_node",
    "_ZN16dimension_system3fixEP6p_node",
    "_ZN16dimension_system5add_dEPvP6g_nodeS2_",
    "_ZN16dimension_system5add_dEPvP6g_nodeS2_S2_",
    "_ZN16dimension_system5add_dEPvP6g_nodeS2_S2_S2_",
    "_ZN16dimension_system5add_dEPvP6p_nodeS2_",
    "_ZN16dimension_system5add_eEPv",
    "_ZN16dimension_system5add_gEPv",
    "_ZN16dimension_system5add_rEPvP6g_node",
    "_ZN16dimension_system5add_vEPv",
    "_ZN16dimension_system5add_vEPvP6d_node",
    "_ZN16dimension_system5add_vEPvP6r_node",
    "_ZN16dimension_system5eraseEP6d_node",
    "_ZN16dimension_system5eraseEP6e_node",
    "_ZN16dimension_system5eraseEP6g_node",
    "_ZN16dimension_system5eraseEP6p_node",
    "_ZN16dimension_system5eraseEP6r_node",
    "_ZN16dimension_system5eraseEP6v_node",
    "_ZN16dimension_system5resetEi",
    "_ZN16dimension_system5valueEP6v_node",
    "_ZN16dimension_system6statusEP6d_node",
    "_ZN16dimension_system6statusEP6e_node",
    "_ZN16dimension_system6statusEP6g_node",
    "_ZN16dimension_system6statusEP6p_node",
    "_ZN16dimension_system6statusEP6r_node",
    "_ZN16dimension_system6statusEP6v_node",
    "_ZN16dimension_systemC1EPvP20DCM_MEMORY_FUNCTIONS",
    "_ZN16dimension_systemD1Ev",
];

/// The three COMSOL libraries with `NEEDED libdcu2d.so`.
const COMSOL_LIBRARIES: [&str; 3] = ["libcsbasiccghandler.so", "libcscghandlerimpl.so", "libcscgdrawedit.so"];

/// The default directory of the COMSOL libraries.
const COMSOL_LIB_DIR: &str = "/home/grigory/comsol/comsol64/multiphysics/lib/glnxa64";

/// The default path of the original library, the same as in `dcm-oracle`.
const ORIGINAL: &str = "/home/grigory/ai_research/reversing/dcu2d/linux-78.3.0/input/libdcu2d.so";

/// Return the path of the drop-in library: Cargo writes the `cdylib` into the directory of this test program.
fn drop_in() -> PathBuf {
    let program = std::env::current_exe().expect("find the path of the test program");
    program
        .parent()
        .expect("the test program is in a directory")
        .join("libdcu2d.so")
}

/// Return the path in the variable `name`, or `default`.
fn path_from(name: &str, default: &str) -> PathBuf {
    std::env::var_os(name).map_or_else(|| PathBuf::from(default), PathBuf::from)
}

/// Read a file, or panic with its path.
fn read(path: &Path) -> Vec<u8> {
    std::fs::read(path).unwrap_or_else(|error| panic!("cannot read {}: {error}", path.display()))
}

/// Return the dynamic symbols of an ELF file that it defines (`defined == true`) or imports (`defined == false`).
/// O(symbols).
fn dynamic_symbols(path: &Path, defined: bool) -> BTreeSet<String> {
    let data = read(path);
    let file = ElfFile64::<object::Endianness>::parse(&*data)
        .unwrap_or_else(|error| panic!("{} is not a 64-bit ELF file: {error}", path.display()));
    file.dynamic_symbols()
        .filter(|symbol| symbol.is_global() && symbol.is_undefined() != defined)
        .filter_map(|symbol| symbol.name().ok().map(str::to_owned))
        .collect()
}

/// The drop-in library defines each of the 50 symbols that COMSOL imports.
#[test]
fn defines_each_comsol_import() {
    let defined = dynamic_symbols(&drop_in(), true);
    let missing: Vec<&str> = COMSOL_IMPORTS
        .iter()
        .copied()
        .filter(|name| !defined.contains(*name))
        .collect();
    assert!(missing.is_empty(), "the drop-in library does not define: {missing:?}");
}

/// The drop-in library also exports the C functions, the variable, and the backdoor of `dcm-capi`.
#[test]
fn exports_the_c_interface() {
    let defined = dynamic_symbols(&drop_in(), true);
    for name in [
        "DCM_dimension_system1",
        "DCM_delete_dimension_system",
        "DCM_re_evaluate",
        "DCM_add_e",
        "DCM_application_pointer",
        "_Z22DCM2_set_all_numericalPvi",
    ] {
        assert!(defined.contains(name), "the drop-in library does not export {name}");
    }
    let c_functions = defined.iter().filter(|name| name.starts_with("DCM_")).count();
    assert_eq!(
        c_functions, 212,
        "211 DCM_ functions and the variable DCM_application_pointer"
    );
}

/// The drop-in library has no `SONAME`, as the original has none. The application finds it by its file name.
#[test]
fn has_no_soname() {
    let path = drop_in();
    let data = read(&path);
    let header = elf::FileHeader64::<object::Endianness>::parse(&*data).expect("an ELF header");
    let endian = header.endian().expect("a known byte order");
    let sections = header.sections(endian, &*data).expect("the section table");
    let (entries, _) = sections
        .dynamic(endian, &*data)
        .expect("a correct dynamic section")
        .expect("a shared library has a dynamic section");
    assert!(
        entries.iter().all(|entry| entry.tag(endian) != elf::DT_SONAME),
        "{} has a SONAME",
        path.display()
    );
}

/// The imports of the COMSOL libraries from `libdcu2d.so` are the 50 symbols of [`COMSOL_IMPORTS`]. The test does
/// nothing if COMSOL is not at its path.
#[test]
fn comsol_imports_agree() {
    let dir = path_from("DCM_COMSOL_LIB_DIR", COMSOL_LIB_DIR);
    if !dir.join(COMSOL_LIBRARIES[0]).exists() {
        eprintln!("COMSOL is not at {}: the test does nothing", dir.display());
        return;
    }
    let imported: BTreeSet<String> = COMSOL_LIBRARIES
        .iter()
        .flat_map(|library| dynamic_symbols(&dir.join(library), false))
        .filter(|name| name.starts_with("_ZN16dimension_system") || name.starts_with("DCM"))
        .collect();
    let expected: BTreeSet<String> = COMSOL_IMPORTS.iter().map(|name| (*name).to_owned()).collect();
    assert_eq!(imported, expected);
}

/// The number of exported C++ functions of the original: the symbols `_Z...` of type `T` in `nm -D`.
const ORIGINAL_CPP_FUNCTIONS: usize = 354;

/// The C++ functions of the original that the drop-in library does not export yet, with the reason of each group.
const NOT_EXPORTED: &str = include_str!("not_exported.txt");

/// Return the symbols of [`NOT_EXPORTED`]: each line that is not empty and not a comment. O(lines).
fn not_exported() -> BTreeSet<&'static str> {
    NOT_EXPORTED
        .lines()
        .map(str::trim)
        .filter(|line| !line.is_empty() && !line.starts_with('#'))
        .collect()
}

/// Return the exported C++ functions of an ELF file: the global symbols `_Z...` that are defined, not weak, and code.
/// The weak symbols of the original are inline functions of templates, and the data symbols are type information and
/// virtual tables. O(symbols).
fn cpp_functions(path: &Path) -> BTreeSet<String> {
    let data = read(path);
    let file = ElfFile64::<object::Endianness>::parse(&*data)
        .unwrap_or_else(|error| panic!("{} is not a 64-bit ELF file: {error}", path.display()));
    file.dynamic_symbols()
        .filter(|symbol| symbol.is_global() && !symbol.is_undefined() && !symbol.is_weak())
        .filter(|symbol| symbol.kind() == object::SymbolKind::Text)
        .filter_map(|symbol| symbol.name().ok().map(str::to_owned))
        .filter(|name| name.starts_with("_Z"))
        .collect()
}

/// The drop-in library exports each C++ function of the original but the functions of `not_exported.txt`, and none of
/// those. Thus the list must only become shorter. With the original at its path, the test also compares the two sets
/// of symbols.
#[test]
fn exports_the_cpp_functions_of_the_original() {
    let missing = not_exported();
    let ours = cpp_functions(&drop_in());
    let exported: Vec<&String> = ours.iter().filter(|name| missing.contains(name.as_str())).collect();
    assert!(
        exported.is_empty(),
        "the drop-in library exports these functions: remove them from not_exported.txt: {exported:?}"
    );
    assert_eq!(
        ours.len() + missing.len(),
        ORIGINAL_CPP_FUNCTIONS,
        "{} exported C++ functions and {} lines of not_exported.txt",
        ours.len(),
        missing.len()
    );
    let original = path_from("DCM_ORACLE_LIB", ORIGINAL);
    if !original.exists() {
        eprintln!(
            "the original is not at {}: the test compares only the counts",
            original.display()
        );
        return;
    }
    let theirs = cpp_functions(&original);
    assert_eq!(theirs.len(), ORIGINAL_CPP_FUNCTIONS);
    let not_ours: BTreeSet<&str> = theirs
        .iter()
        .map(String::as_str)
        .filter(|name| !ours.contains(*name))
        .collect();
    assert_eq!(
        not_ours, missing,
        "the C++ functions that the drop-in library does not export"
    );
}

/// Each symbol of the drop-in library is also a symbol of the original. The test does nothing if the original is not
/// at its path.
#[test]
fn exports_only_symbols_of_the_original() {
    let original = path_from("DCM_ORACLE_LIB", ORIGINAL);
    if !original.exists() {
        eprintln!("the original is not at {}: the test does nothing", original.display());
        return;
    }
    let theirs = dynamic_symbols(&original, true);
    let ours = dynamic_symbols(&drop_in(), true);
    let foreign: Vec<&String> = ours.difference(&theirs).collect();
    assert!(foreign.is_empty(), "the original does not export: {foreign:?}");
}
