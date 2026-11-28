//! The functions of the original `libdcu2d.so`: their address ranges, their categories, and their families.
//!
//! The source is the features file of IDA (`dcu2d_features.json`) and the merge map (`dcu2d_merge_map.json`). The rules
//! of the category and of the family are the rules of the audit scripts `census.py` and `families.py`.

use serde::Deserialize;
use std::collections::HashMap;
use std::io::Write;
use std::path::Path;
use std::process::{Command, Stdio};

/// The start of the name of a function of the C runtime, not of DCM.
const RUNTIME_PREFIXES: [&str; 9] = [
    "_init",
    "_fini",
    ".init_proc",
    ".term_proc",
    "deregister_tm_clones",
    "register_tm_clones",
    "__do_global_dtors_aux",
    "frame_dummy",
    "_GLOBAL__sub_I_",
];
/// The parts of the name of a licence function, in lowercase.
const LICENCE_WORDS: [&str; 3] = ["dcm2_license", "file_construct_full", "dcm2_file_construct"];
/// The parts of the name of a function of the C++ library, before the first `(`.
const STL_WORDS: [&str; 7] = [
    "d3_stl2",
    "std::",
    "__gnu_cxx",
    "operator new",
    "operator delete",
    "__cxa",
    "_Unwind",
];
/// The parts of a name that make a function DCM logic, although it also contains one of [`STL_WORDS`].
const DCM_WORDS: [&str; 5] = ["DCM2_", "DCM_", "D3U_", "d3u", "dimension_system"];
/// The parts of the name of a container function, before the first `<`.
const CONTAINER_WORDS: [&str; 13] = [
    "X19vector",
    "X19list",
    "X19map",
    "X19set",
    "X19multimap",
    "X19multiset",
    "X19deque",
    "basic_string",
    "_Rb_tree",
    "allocator",
    "hashtable",
    "X18pair",
    "iterator",
];
/// The words that put a free function into the family of the prune and imply rules.
const RULE_WORDS: [&str; 6] = [
    "prune",
    "imply",
    "implied",
    "implies",
    "add_implied",
    "constraints_implied",
];

/// One function of the features file. The file has more fields; this type ignores them.
#[derive(Debug, Deserialize)]
pub struct Feature {
    /// The start address
    pub ea: u64,
    /// The symbol name, or the name that IDA gave
    pub name: String,
    /// The demangled name, if IDA gave one
    #[serde(default)]
    pub demangled: Option<String>,
    /// The address ranges of the code, as [start, end) pairs
    pub chunks: Vec<(u64, u64)>,
    /// The number of instructions
    pub insn: u64,
    /// The name of the segment
    pub seg: String,
    /// True if IDA marks the function as a thunk
    pub thunk: bool,
}

/// The top level of the features file.
#[derive(Deserialize)]
struct Features {
    /// The functions
    funcs: Vec<Feature>,
}

/// One entry of the merge map. The file has more fields; this type ignores them.
#[derive(Deserialize)]
struct MergeEntry {
    /// The start address in hex, with `0x`
    addr: String,
    /// The role: `function`, `import_thunk`, `jump_stub`, or `trivial`
    role: String,
}

/// The category of a function of the original.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Category {
    /// The logic of DCM
    Dcm,
    /// The C++ library and its containers
    Stl,
    /// A thunk, a stub, or code outside `.text`
    Thunk,
    /// The start and the end code of the C runtime
    Runtime,
    /// The licence code
    Licence,
}

impl Category {
    /// All categories, in the sequence of the report.
    pub const ALL: [Self; 5] = [Self::Dcm, Self::Stl, Self::Thunk, Self::Runtime, Self::Licence];

    /// Return the name of the category in the report.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Dcm => "dcm",
            Self::Stl => "stl",
            Self::Thunk => "thunk",
            Self::Runtime => "runtime",
            Self::Licence => "licence",
        }
    }
}

/// One function of the original, after a `.cold` fragment folds into its parent.
#[derive(Debug, Clone)]
pub struct Function {
    /// The start address
    pub ea: u64,
    /// The demangled name, or the raw name if it has no demangled form
    pub demangled: String,
    /// The category
    pub category: Category,
    /// The number of instructions, with the instructions of the `.cold` fragments
    pub insn: u64,
}

/// The functions of the original, with an index from an address to its function.
#[derive(Debug)]
pub struct Original {
    /// The functions, in the sequence of the features file
    pub functions: Vec<Function>,
    /// The chunk starts, in increasing order
    starts: Vec<u64>,
    /// The chunk ends, in the sequence of `starts`
    ends: Vec<u64>,
    /// The index in `functions` of the owner of each chunk, in the sequence of `starts`
    owners: Vec<usize>,
}

/// Return true if `text` contains one of `words`. O(len(text) * words).
fn contains_any(text: &str, words: &[&str]) -> bool {
    words.iter().any(|word| text.contains(word))
}

/// Return the category of one function, with the rules of `census.py`.
///
/// `role` comes from the merge map. The rules apply in a fixed sequence: thunk, runtime, licence, the C++ library,
/// and then DCM for all other functions.
pub fn category(name: &str, demangled: &str, seg: &str, role: &str, thunk: bool) -> Category {
    if seg != ".text" || thunk || role == "import_thunk" || role == "jump_stub" {
        return Category::Thunk;
    }
    if RUNTIME_PREFIXES.iter().any(|prefix| name.starts_with(prefix)) {
        return Category::Runtime;
    }
    if contains_any(&name.to_ascii_lowercase(), &LICENCE_WORDS)
        || contains_any(&demangled.to_ascii_lowercase(), &LICENCE_WORDS)
    {
        return Category::Licence;
    }
    let head = demangled.split('(').next().unwrap_or_default();
    let bare = head.split('<').next().unwrap_or_default();
    if (contains_any(head, &STL_WORDS) && !contains_any(bare, &DCM_WORDS)) || contains_any(bare, &CONTAINER_WORDS) {
        return Category::Stl;
    }
    Category::Dcm
}

/// Replace the text from the first `<` to the last `>` after it with `<>`, as `re.sub(r"<.*>", "<>", text)` does.
fn collapse_templates(text: &str) -> String {
    match (text.find('<'), text.rfind('>')) {
        (Some(open), Some(close)) if close > open => format!("{}<>{}", &text[..open], &text[close + 1..]),
        _ => text.to_owned(),
    }
}

/// Return the family of one function, with the rules of `families.py`.
///
/// The family of a method is `class C`, with `C` the last part of the class path. The family of a free function is
/// `free P_*` for the prefixes `r`, `t`, `s`, `dm`, and `DCM2_dm`, the family of the prune and imply rules, or else
/// `free` and the first two parts of the name between `_`.
pub fn family(demangled: &str) -> String {
    let head = collapse_templates(demangled.split('(').next().unwrap_or_default());
    if let Some((class, _)) = head.rsplit_once("::") {
        return format!("class {}", class.rsplit("::").next().unwrap_or_default());
    }
    for prefix in ["r", "t", "s", "dm", "DCM2_dm"] {
        if head.strip_prefix(prefix).is_some_and(|rest| rest.starts_with('_')) {
            return format!("free {prefix}_*");
        }
    }
    if contains_any(&head, &RULE_WORDS) {
        return "free *prune/imply* rules".to_owned();
    }
    format!("free {}", head.splitn(3, '_').take(2).collect::<Vec<_>>().join("_"))
}

/// Return the raw name that `c++filt` must demangle for one feature, or `None` if the feature has a demangled name.
///
/// A mangled name loses its suffix after the first `.`, for example `.cold`.
fn name_to_demangle(feature: &Feature) -> Option<String> {
    let has_demangled = feature.demangled.as_deref().is_some_and(|text| !text.is_empty());
    (!has_demangled && feature.name.starts_with("_Z"))
        .then(|| feature.name.split('.').next().unwrap_or_default().to_owned())
}

/// Demangle names with one call of `c++filt`. If `c++filt` is not available, return an empty map and warn. O(names).
fn demangle(names: &[String]) -> HashMap<String, String> {
    if names.is_empty() {
        return HashMap::new();
    }
    let run = || -> std::io::Result<String> {
        let mut child = Command::new("c++filt")
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()?;
        child
            .stdin
            .take()
            .expect("the stdin of c++filt is piped")
            .write_all(names.join("\n").as_bytes())?;
        let output = child.wait_with_output()?;
        Ok(String::from_utf8_lossy(&output.stdout).into_owned())
    };
    match run() {
        Ok(text) => names.iter().cloned().zip(text.lines().map(str::to_owned)).collect(),
        Err(error) => {
            eprintln!(
                "xtask: cannot run c++filt ({error}). {} names stay mangled",
                names.len()
            );
            HashMap::new()
        }
    }
}

impl Original {
    /// Read the features file and the merge map, and build the functions and the index.
    ///
    /// The complexity is O(F log F) for F features, and the size of the two files.
    ///
    /// # Errors
    ///
    /// If a file cannot be read or is not valid JSON, or an address of the merge map is not hex.
    pub fn load(features: &Path, merge_map: &Path) -> Result<Self, String> {
        let features: Features =
            serde_json::from_str(&fs_read(features)?).map_err(|e| format!("{}: {e}", features.display()))?;
        let entries: Vec<MergeEntry> =
            serde_json::from_str(&fs_read(merge_map)?).map_err(|e| format!("{}: {e}", merge_map.display()))?;
        let mut roles = HashMap::with_capacity(entries.len());
        for entry in entries {
            let hex = entry.addr.trim_start_matches("0x");
            let address = u64::from_str_radix(hex, 16)
                .map_err(|e| format!("{}: the address {:?} is not hex: {e}", merge_map.display(), entry.addr))?;
            roles.insert(address, entry.role);
        }
        let names: Vec<String> = features.funcs.iter().filter_map(name_to_demangle).collect();
        Ok(Self::build(features.funcs, &roles, &demangle(&names)))
    }

    /// Build the functions and the index from the features, the roles of the merge map, and the demangled names.
    ///
    /// A `.cold` fragment folds into the function with the same name before `.cold`: its chunks map to the parent, and
    /// its instructions add to the instructions of the parent. The complexity is O(F log F) for F features.
    pub fn build(features: Vec<Feature>, roles: &HashMap<u64, String>, demangled: &HashMap<String, String>) -> Self {
        let by_name: HashMap<&str, usize> = features.iter().enumerate().map(|(i, f)| (f.name.as_str(), i)).collect();
        let parent: HashMap<usize, usize> = features
            .iter()
            .enumerate()
            .filter_map(|(i, f)| {
                let (base, _) = f.name.split_once(".cold")?;
                by_name.get(base).map(|&p| (i, p))
            })
            .collect();
        let mut slot = vec![usize::MAX; features.len()];
        let mut functions = Vec::with_capacity(features.len());
        for (i, f) in features.iter().enumerate() {
            if parent.contains_key(&i) {
                continue;
            }
            let name = match f.demangled.as_deref() {
                Some(text) if !text.is_empty() => text.to_owned(),
                _ => name_to_demangle(f)
                    .and_then(|raw| demangled.get(&raw).cloned())
                    .unwrap_or_else(|| f.name.clone()),
            };
            let role = roles.get(&f.ea).map_or("function", String::as_str);
            slot[i] = functions.len();
            functions.push(Function {
                ea: f.ea,
                category: category(&f.name, &name, &f.seg, role, f.thunk),
                demangled: name,
                insn: f.insn,
            });
        }
        for (&child, &p) in &parent {
            functions[slot[p]].insn += features[child].insn;
        }
        let mut chunks: Vec<(u64, u64, usize)> = features
            .iter()
            .enumerate()
            .flat_map(|(i, f)| {
                let owner = slot[parent.get(&i).copied().unwrap_or(i)];
                f.chunks.iter().map(move |&(start, end)| (start, end, owner))
            })
            .collect();
        chunks.sort_unstable();
        Self {
            functions,
            starts: chunks.iter().map(|c| c.0).collect(),
            ends: chunks.iter().map(|c| c.1).collect(),
            owners: chunks.iter().map(|c| c.2).collect(),
        }
    }

    /// Return the index in [`Self::functions`] of the function that contains `address`, or `None` if no chunk
    /// contains it. O(log chunks).
    pub fn function_of(&self, address: u64) -> Option<usize> {
        let i = self.starts.partition_point(|&start| start <= address).checked_sub(1)?;
        (address < self.ends[i]).then_some(self.owners[i])
    }
}

/// Read a text file, with the path in the error message.
fn fs_read(path: &Path) -> Result<String, String> {
    std::fs::read_to_string(path).map_err(|e| format!("cannot read {}: {e}", path.display()))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Make a feature for the tests.
    fn feature(ea: u64, name: &str, chunks: &[(u64, u64)], insn: u64) -> Feature {
        Feature {
            ea,
            name: name.to_owned(),
            demangled: None,
            chunks: chunks.to_vec(),
            insn,
            seg: ".text".to_owned(),
            thunk: false,
        }
    }

    /// Each rule of the category gives its category, in the sequence of `census.py`.
    #[test]
    fn category_follows_the_rules_of_the_census() {
        assert_eq!(category("x", "x", ".plt", "function", false), Category::Thunk);
        assert_eq!(category("x", "x", ".text", "jump_stub", false), Category::Thunk);
        assert_eq!(category("x", "x", ".text", "function", true), Category::Thunk);
        assert_eq!(
            category("_init_x", "_init_x", ".text", "function", false),
            Category::Runtime
        );
        assert_eq!(
            category("_Zfoo", "DCM2_LICENSE_check()", ".text", "function", false),
            Category::Licence
        );
        let stl = "d3_stl2::X19vector<int>::push_back(int const&)";
        assert_eq!(category("_Z", stl, ".text", "function", false), Category::Stl);
        assert_eq!(
            category("_Z", "std::sort<DCM2_node>(int)", ".text", "function", false),
            Category::Stl
        );
        assert_eq!(
            category("_Z", "DCM2_x::std::y(int)", ".text", "function", false),
            Category::Dcm
        );
        assert_eq!(
            category("_Z", "dimension_system::solve(int)", ".text", "function", false),
            Category::Dcm
        );
    }

    /// Each rule of the family gives its family, in the sequence of `families.py`.
    #[test]
    fn family_follows_the_rules_of_the_families_script() {
        assert_eq!(family("dimension_system::solve(d_node*)"), "class dimension_system");
        assert_eq!(family("a::b<c::d>::e(int)"), "class b<>");
        assert_eq!(family("r_line_line(int)"), "free r_*");
        assert_eq!(family("DCM2_dm_thing(int)"), "free DCM2_dm_*");
        assert_eq!(family("DCM2_prune_rule_3(int)"), "free *prune/imply* rules");
        assert_eq!(family("DCM2_solve_all(int)"), "free DCM2_solve");
        assert_eq!(family("plain"), "free plain");
    }

    /// The chunks of a `.cold` fragment map to the parent, and the parent gets its instructions.
    #[test]
    fn a_cold_fragment_folds_into_its_parent() {
        let features = vec![
            feature(0x100, "_Z3foov", &[(0x100, 0x120)], 5),
            feature(0x900, "_Z3foov.cold", &[(0x900, 0x910)], 2),
            feature(0x200, "_Z3barv", &[(0x200, 0x210), (0x300, 0x308)], 3),
        ];
        let demangled = HashMap::from([
            ("_Z3foov".to_owned(), "foo()".to_owned()),
            ("_Z3barv".to_owned(), "bar()".to_owned()),
        ]);
        let original = Original::build(features, &HashMap::new(), &demangled);
        assert_eq!(original.functions.len(), 2);
        assert_eq!(original.functions[0].demangled, "foo()");
        assert_eq!(original.functions[0].insn, 7);
        assert_eq!(original.function_of(0x905), Some(0));
        assert_eq!(original.function_of(0x304), Some(1));
        assert_eq!(original.function_of(0x308), None);
        assert_eq!(original.function_of(0x50), None);
    }

    /// `c++filt` gets only the mangled names that have no demangled form, without the suffix after `.`.
    #[test]
    fn only_a_mangled_name_without_a_demangled_form_goes_to_cpp_filt() {
        let mut f = feature(1, "_Z3foov.cold", &[], 1);
        assert_eq!(name_to_demangle(&f).as_deref(), Some("_Z3foov"));
        f.demangled = Some("foo()".to_owned());
        assert_eq!(name_to_demangle(&f), None);
        assert_eq!(name_to_demangle(&feature(1, ".uname", &[], 1)), None);
    }

    /// No names give an empty map without a call of `c++filt`, and a mangled name gives its demangled form.
    #[test]
    fn demangle_gives_the_names_of_cpp_filt() {
        assert!(demangle(&[]).is_empty());
        let names = demangle(&["_Z3foov".to_owned()]);
        assert_eq!(names.get("_Z3foov").map(String::as_str), Some("foo()"));
    }

    /// The load reads the two files, applies the roles of the merge map, and demangles a name with no demangled form.
    #[test]
    fn load_reads_the_features_and_the_merge_map() {
        let dir = std::env::temp_dir().join(format!("xtask-original-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let features = r#"{"funcs": [
            {"ea": 256, "name": "_Z3foov", "chunks": [[256, 272]], "insn": 4, "seg": ".text", "thunk": false},
            {"ea": 512, "name": "stub", "demangled": "stub", "chunks": [[512, 516]], "insn": 1, "seg": ".text",
             "thunk": false, "size": 4}
        ], "file": "x"}"#;
        let merge = r#"[{"addr": "0x200", "role": "jump_stub", "name": "stub"}]"#;
        std::fs::write(dir.join("features.json"), features).unwrap();
        std::fs::write(dir.join("merge.json"), merge).unwrap();
        std::fs::write(dir.join("bad.json"), r#"[{"addr": "zz", "role": "function"}]"#).unwrap();
        let original = Original::load(&dir.join("features.json"), &dir.join("merge.json"));
        let bad = Original::load(&dir.join("features.json"), &dir.join("bad.json"));
        let missing = Original::load(&dir.join("missing.json"), &dir.join("merge.json"));
        std::fs::remove_dir_all(&dir).unwrap();
        let original = original.unwrap();
        let summary: Vec<(&str, Category)> = original
            .functions
            .iter()
            .map(|f| (f.demangled.as_str(), f.category))
            .collect();
        assert_eq!(summary, vec![("foo()", Category::Dcm), ("stub", Category::Thunk)]);
        assert!(bad.unwrap_err().contains("is not hex"));
        assert!(missing.unwrap_err().contains("cannot read"));
    }
}
