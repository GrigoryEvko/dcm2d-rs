//! The address mentions of the port: each `0x` address of the original in the Rust source, with its context.
//!
//! The rules are the rules of the audit script `census.py`:
//!
//! - The port names an original function by its address in hex: `0x` and 5 to 7 hex digits, as a whole word.
//! - A `///` block directly above a `fn` (attributes between them are permitted) claims a port of each function that it
//!   names. A blank line ends a block without a claim.
//! - The test part of a file starts at its first `#[cfg(test)]` line. A file in a `tests` directory, a `tests.rs`, or a
//!   `*_tests.rs` file is test code from its first line.
//! - The crate `dcm-oracle` and each `target` directory are not part of the port.

use super::original::Original;
use std::collections::BTreeSet;
use std::path::{Path, PathBuf};

/// The crates that are not part of the port.
const EXCLUDED_CRATES: [&str; 1] = ["dcm-oracle"];
/// The maximum number of file positions that the report keeps for one function.
const MAX_FILES: usize = 4;

/// The context of one address mention.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Context {
    /// A `///` block directly above a `fn`
    DocFn,
    /// A `///` block directly above a different item (a type, a constant, an `impl`, a module)
    DocItem,
    /// A `///` block above a different line, or a block that a blank line ends
    DocOther,
    /// A `//!` line
    ModuleDoc,
    /// A `//` comment
    Comment,
    /// Code outside a comment
    Code,
    /// Any line in the test part of a file
    Test,
}

impl Context {
    /// All contexts, in the sequence of the columns of the report.
    pub const ALL: [Self; 7] = [
        Self::DocFn,
        Self::DocItem,
        Self::DocOther,
        Self::ModuleDoc,
        Self::Comment,
        Self::Code,
        Self::Test,
    ];

    /// Return the name of the context in the report, as in the census of the audit.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::DocFn => "doc_fn",
            Self::DocItem => "doc_item",
            Self::DocOther => "doc_other",
            Self::ModuleDoc => "module_doc",
            Self::Comment => "comment",
            Self::Code => "code",
            Self::Test => "test",
        }
    }
}

/// One address mention of the port.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Mention {
    /// The address
    pub address: u64,
    /// The context
    pub context: Context,
    /// The path of the file, relative to the root of the workspace, with `/`
    pub file: String,
    /// The line number, from 1
    pub line: usize,
}

/// The strongest mention class of one function of the original. The sequence is from the strongest to the weakest.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Claim {
    /// A `///` block on a `fn` names the start address
    DocFnStart,
    /// A `///` block on a `fn` names an address inside the function, but not its start
    DocFnInside,
    /// A `///` block on a different item names the function
    DocItem,
    /// Only code names the function
    CodeOnly,
    /// Only test code names the function
    TestOnly,
    /// Only comments or other doc text name the function
    CommentOnly,
    /// The port does not name the function
    Absent,
}

impl Claim {
    /// All classes, in the sequence of the report.
    pub const ALL: [Self; 7] = [
        Self::DocFnStart,
        Self::DocFnInside,
        Self::DocItem,
        Self::CodeOnly,
        Self::TestOnly,
        Self::CommentOnly,
        Self::Absent,
    ];

    /// Return the name of the class in the report.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::DocFnStart => "doc_fn_start",
            Self::DocFnInside => "doc_fn_inside",
            Self::DocItem => "doc_item",
            Self::CodeOnly => "code_only",
            Self::TestOnly => "test_only",
            Self::CommentOnly => "comment_only",
            Self::Absent => "absent",
        }
    }

    /// Return the stratum of the audit: S1 for a claim of the start address, S3 for no mention, and S2 for the others.
    pub fn stratum(self) -> &'static str {
        match self {
            Self::DocFnStart => "S1",
            Self::Absent => "S3",
            _ => "S2",
        }
    }
}

/// The mentions of one function of the original.
#[derive(Clone, Debug, Default)]
pub struct FunctionMentions {
    /// The number of mentions in each context, in the sequence of [`Context::ALL`]
    pub counts: [usize; 7],
    /// True if a `///` block on a `fn` names the start address
    pub doc_fn_start: bool,
    /// The first file positions, as `file:line`, at most [`MAX_FILES`]
    pub files: BTreeSet<String>,
}

impl FunctionMentions {
    /// Return the count of one context.
    pub fn count(&self, context: Context) -> usize {
        self.counts[context as usize]
    }

    /// Return the strongest mention class.
    pub fn claim(&self) -> Claim {
        let comments = self.count(Context::DocOther) + self.count(Context::ModuleDoc) + self.count(Context::Comment);
        if self.doc_fn_start {
            Claim::DocFnStart
        } else if self.count(Context::DocFn) > 0 {
            Claim::DocFnInside
        } else if self.count(Context::DocItem) > 0 {
            Claim::DocItem
        } else if self.count(Context::Code) > 0 {
            Claim::CodeOnly
        } else if self.count(Context::Test) > 0 {
            Claim::TestOnly
        } else if comments > 0 {
            Claim::CommentOnly
        } else {
            Claim::Absent
        }
    }
}

/// Return true if `c` is a word character of a regular expression: a letter, a digit, or `_`.
fn is_word(c: char) -> bool {
    c.is_alphanumeric() || c == '_'
}

/// Return the addresses in one line: `0x` and 5 to 7 hex digits, as a whole word (`\b0x[0-9a-fA-F]{5,7}\b`).
///
/// The complexity is O(len(line)).
pub fn addresses(line: &str) -> Vec<u64> {
    let mut found = Vec::new();
    for (i, _) in line.match_indices("0x") {
        if line[..i].chars().next_back().is_some_and(is_word) {
            continue;
        }
        let digits = &line[i + 2..];
        let length = digits.bytes().take_while(u8::is_ascii_hexdigit).count();
        if !(5..=7).contains(&length) || digits[length..].chars().next().is_some_and(is_word) {
            continue;
        }
        found.push(u64::from_str_radix(&digits[..length], 16).expect("5 to 7 hex digits fit a u64"));
    }
    found
}

/// Remove `keyword` and the whitespace after it from the start of `text`. Return `None` if `text` does not start with
/// `keyword` and at least one whitespace character.
fn strip_keyword<'a>(text: &'a str, keyword: &str) -> Option<&'a str> {
    let rest = text.strip_prefix(keyword)?;
    rest.starts_with(char::is_whitespace).then(|| rest.trim_start())
}

/// Remove the leading whitespace and a visibility (`pub` or `pub(...)`, and whitespace) from the start of `line`.
fn strip_visibility(line: &str) -> &str {
    let line = line.trim_start();
    let Some(rest) = line.strip_prefix("pub") else {
        return line;
    };
    let rest = match rest.strip_prefix('(') {
        Some(inner) => match inner.find(')') {
            Some(close) => &inner[close + 1..],
            None => return line,
        },
        None => rest,
    };
    if rest.starts_with(char::is_whitespace) {
        rest.trim_start()
    } else {
        line
    }
}

/// Return true if `line` starts a `fn` item, with an optional visibility and the qualifiers `const`, `unsafe`,
/// `extern "C"`, and `async`.
pub fn is_fn_item(line: &str) -> bool {
    let mut rest = strip_visibility(line);
    loop {
        let next = strip_keyword(rest, "const")
            .or_else(|| strip_keyword(rest, "unsafe"))
            .or_else(|| strip_keyword(rest, "async"))
            .or_else(|| strip_keyword(rest, "extern").and_then(|r| strip_keyword(r, "\"C\"")));
        match next {
            Some(r) => rest = r,
            None => break,
        }
    }
    strip_keyword(rest, "fn").is_some()
}

/// Return true if `line` starts an item that is not a `fn`: `struct`, `enum`, `const`, `static`, `impl`, `mod`, `type`,
/// `trait`, `union`, or `macro_rules!`, with an optional visibility.
///
/// The keyword must end at a word boundary (`\b`). Thus `macro_rules!` matches only if a word character follows it
/// directly, as in the audit script.
pub fn is_other_item(line: &str) -> bool {
    let rest = strip_visibility(line);
    let keywords = [
        "struct",
        "enum",
        "const",
        "static",
        "impl",
        "mod",
        "type",
        "trait",
        "union",
        "macro_rules!",
    ];
    keywords.iter().any(|keyword| {
        rest.strip_prefix(keyword).is_some_and(|after| {
            let last = keyword.chars().next_back().is_some_and(is_word);
            let next = after.chars().next().is_some_and(is_word);
            last != next
        })
    })
}

/// Return true if the whole file at `file` (relative, with `/`) is test code.
fn is_test_file(file: &str) -> bool {
    let name = file.rsplit('/').next().unwrap_or(file);
    file.contains("/tests/") || name == "tests.rs" || name.ends_with("_tests.rs")
}

/// Add the mentions of one `///` block to `mentions`, with the context `kind`, and empty the block.
fn flush(block: &mut Vec<(usize, &str)>, kind: Context, file: &str, in_test: bool, mentions: &mut Vec<Mention>) {
    for (line, text) in block.drain(..) {
        for address in addresses(text) {
            let context = if in_test { Context::Test } else { kind };
            mentions.push(Mention {
                address,
                context,
                file: file.to_owned(),
                line,
            });
        }
    }
}

/// Return the context of a line that is not part of a `///` block.
fn line_context(line: &str, stripped: &str) -> Context {
    if stripped.starts_with("//!") {
        return Context::ModuleDoc;
    }
    if stripped.starts_with("//") {
        return Context::Comment;
    }
    match line.split_once("//") {
        Some((before, after)) if !addresses(after).is_empty() && addresses(before).is_empty() => Context::Comment,
        _ => Context::Code,
    }
}

/// Add the mentions of one source file to `mentions`. `file` is the path relative to the root, with `/`.
///
/// The complexity is O(len(text)).
pub fn scan_file(file: &str, text: &str, mentions: &mut Vec<Mention>) {
    let mut in_test = is_test_file(file);
    let mut block: Vec<(usize, &str)> = Vec::new();
    for (index, line) in text.split('\n').enumerate() {
        let number = index + 1;
        let stripped = line.trim();
        if stripped.starts_with("#[cfg(test)]") {
            in_test = true;
        }
        if stripped.starts_with("///") {
            block.push((number, line));
            continue;
        }
        if !block.is_empty() && (stripped.starts_with("#[") || stripped.is_empty()) {
            if stripped.is_empty() {
                flush(&mut block, Context::DocOther, file, in_test, mentions);
            }
            continue;
        }
        if !block.is_empty() {
            let kind = if is_fn_item(line) {
                Context::DocFn
            } else if is_other_item(line) {
                Context::DocItem
            } else {
                Context::DocOther
            };
            flush(&mut block, kind, file, in_test, mentions);
        }
        let context = if in_test {
            Context::Test
        } else {
            line_context(line, stripped)
        };
        for address in addresses(line) {
            mentions.push(Mention {
                address,
                context,
                file: file.to_owned(),
                line: number,
            });
        }
    }
    flush(&mut block, Context::DocOther, file, in_test, mentions);
}

/// Add the `.rs` files under `dir` to `files`, recursively, without symbolic links. O(entries).
fn rust_files(dir: &Path, files: &mut Vec<PathBuf>) -> Result<(), String> {
    let entries = std::fs::read_dir(dir).map_err(|e| format!("cannot read the directory {}: {e}", dir.display()))?;
    for entry in entries {
        let entry = entry.map_err(|e| format!("cannot read the directory {}: {e}", dir.display()))?;
        let kind = entry
            .file_type()
            .map_err(|e| format!("cannot read {}: {e}", entry.path().display()))?;
        let path = entry.path();
        if kind.is_dir() {
            rust_files(&path, files)?;
        } else if kind.is_file() && path.extension().is_some_and(|e| e == "rs") {
            files.push(path);
        }
    }
    Ok(())
}

/// Return the relative paths, with `/`, of the source files of the port under `root/crates`, in sorted sequence.
///
/// The files of [`EXCLUDED_CRATES`] and of each `target` directory are not part of the port. O(files).
///
/// # Errors
///
/// If a directory cannot be read.
pub fn port_files(root: &Path) -> Result<Vec<String>, String> {
    let mut files = Vec::new();
    rust_files(&root.join("crates"), &mut files)?;
    files.sort();
    Ok(files
        .iter()
        .filter_map(|path| path.strip_prefix(root).ok())
        .map(|path| path.to_string_lossy().replace('\\', "/"))
        .filter(|file| {
            !EXCLUDED_CRATES
                .iter()
                .any(|name| file.contains(&format!("crates/{name}/")))
                && !file.contains("/target/")
        })
        .collect())
}

/// Return the mentions of all source files of the port. The complexity is O(total size of the files).
///
/// # Errors
///
/// If a directory or a file cannot be read.
pub fn scan_port(root: &Path) -> Result<Vec<Mention>, String> {
    let mut mentions = Vec::new();
    for file in port_files(root)? {
        let text = std::fs::read_to_string(root.join(&file)).map_err(|e| format!("cannot read {file}: {e}"))?;
        scan_file(&file, &text, &mut mentions);
    }
    Ok(mentions)
}

/// Return the mentions of each function of `original`, and the number of mentions outside all functions.
///
/// The complexity is O(M log F) for M mentions and F chunks.
pub fn by_function(original: &Original, mentions: &[Mention]) -> (Vec<FunctionMentions>, usize) {
    let mut result = vec![FunctionMentions::default(); original.functions.len()];
    let mut outside = 0;
    for mention in mentions {
        let Some(index) = original.function_of(mention.address) else {
            outside += 1;
            continue;
        };
        let entry = &mut result[index];
        entry.counts[mention.context as usize] += 1;
        if mention.context == Context::DocFn && mention.address == original.functions[index].ea {
            entry.doc_fn_start = true;
        }
        if entry.files.len() < MAX_FILES {
            entry.files.insert(format!("{}:{}", mention.file, mention.line));
        }
    }
    (result, outside)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Return the (address, context, line) triples of one file text.
    fn scan(file: &str, text: &str) -> Vec<(u64, Context, usize)> {
        let mut mentions = Vec::new();
        scan_file(file, text, &mut mentions);
        mentions.iter().map(|m| (m.address, m.context, m.line)).collect()
    }

    /// The address must be a whole word with 5 to 7 hex digits.
    #[test]
    fn addresses_are_whole_words_of_five_to_seven_digits() {
        assert_eq!(addresses("call 0x2a3b4c and (0x12345)"), vec![0x2a_3b4c, 0x12345]);
        assert_eq!(
            addresses("0x1234 0x12345678 a0x12345 0x12345_ 0x12345g"),
            Vec::<u64>::new()
        );
        assert_eq!(addresses("0x0x12345"), Vec::<u64>::new());
        assert_eq!(addresses("[0x1234567]"), vec![0x123_4567]);
    }

    /// The `fn` items have an optional visibility and qualifiers, and the other items need a word boundary.
    #[test]
    fn items_follow_the_patterns_of_the_census() {
        assert!(is_fn_item("    pub(crate) const unsafe extern \"C\" fn f() {"));
        assert!(is_fn_item("fn f()"));
        assert!(!is_fn_item("pub (crate) fn f()"));
        assert!(!is_fn_item("pub(crate)fn f()"));
        assert!(!is_fn_item("fn(u32)"));
        assert!(is_other_item("pub struct S;"));
        assert!(is_other_item("impl<T> X for T"));
        assert!(!is_other_item("implement"));
        assert!(!is_other_item("macro_rules! m {"));
        assert!(is_other_item("macro_rules!m {"));
    }

    /// Each kind of line gives its context, and a blank line ends a `///` block without a claim.
    #[test]
    fn scan_file_gives_the_context_of_each_mention() {
        let text = "\
//! Module 0x100000.
/// Port of 0x200000.
#[inline]
pub fn f() {} // 0x300000
/// Type 0x400000.
pub struct S;
/// Lost 0x500000.

let x = 0x600000; // 0x700000
#[cfg(test)]
// 0x800000
";
        assert_eq!(
            scan("crates/a/src/lib.rs", text),
            vec![
                (0x10_0000, Context::ModuleDoc, 1),
                (0x20_0000, Context::DocFn, 2),
                (0x30_0000, Context::Comment, 4),
                (0x40_0000, Context::DocItem, 5),
                (0x50_0000, Context::DocOther, 7),
                (0x60_0000, Context::Code, 9),
                (0x70_0000, Context::Code, 9),
                (0x80_0000, Context::Test, 11),
            ]
        );
        assert_eq!(
            scan("crates/a/tests/t.rs", "f(0x123456);"),
            vec![(0x12_3456, Context::Test, 1)]
        );
    }

    /// A `///` mention of the start address gives `doc_fn_start`, and a mention inside gives `doc_fn_inside`.
    #[test]
    fn claims_rank_the_mentions() {
        let mut m = FunctionMentions::default();
        assert_eq!(m.claim(), Claim::Absent);
        m.counts[Context::Comment as usize] = 1;
        assert_eq!(m.claim(), Claim::CommentOnly);
        m.counts[Context::Test as usize] = 1;
        assert_eq!(m.claim(), Claim::TestOnly);
        m.counts[Context::DocFn as usize] = 1;
        assert_eq!(m.claim(), Claim::DocFnInside);
        m.doc_fn_start = true;
        assert_eq!(m.claim(), Claim::DocFnStart);
        assert_eq!((Claim::DocFnStart.stratum(), Claim::CodeOnly.stratum()), ("S1", "S2"));
        assert_eq!(
            (Context::DocFn.as_str(), Context::ModuleDoc.as_str()),
            ("doc_fn", "module_doc")
        );
    }

    /// The port files exclude the oracle crate, and they include the `lib.rs` of `dcm-core`.
    #[test]
    fn port_files_exclude_the_oracle() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR"))
            .parent()
            .expect("the workspace root");
        let files = port_files(root).expect("the crates directory");
        assert!(files.iter().all(|f| !f.starts_with("crates/dcm-oracle/")));
        assert!(files.iter().any(|f| f == "crates/dcm-core/src/lib.rs"));
        let dcm = files.iter().position(|f| f.starts_with("crates/dcm/"));
        let core = files.iter().position(|f| f.starts_with("crates/dcm-core/"));
        assert!(
            dcm < core,
            "the sequence compares the path components, as the sort of Python paths does"
        );
    }

    /// The scan of the port finds mentions, and none of them is in the oracle crate.
    #[test]
    fn scan_port_finds_mentions_outside_the_oracle() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR"))
            .parent()
            .expect("the workspace root");
        let mentions = scan_port(root).expect("the crates directory");
        assert!(mentions.iter().any(|m| m.context == Context::DocFn));
        assert!(mentions.iter().all(|m| !m.file.starts_with("crates/dcm-oracle/")));
    }

    /// A `///` mention of the start gives `doc_fn_start`, a mention inside gives `doc_fn_inside`, the files stop at
    /// four, and a mention outside all functions counts as outside.
    #[test]
    fn by_function_joins_the_mentions_with_the_functions() {
        let feature = |ea: u64, name: &str| super::super::original::Feature {
            ea,
            name: name.to_owned(),
            demangled: Some(name.to_owned()),
            chunks: vec![(ea, ea + 0x100)],
            insn: 10,
            seg: ".text".to_owned(),
            thunk: false,
        };
        let original = Original::build(
            vec![feature(0x10_0000, "f"), feature(0x20_0000, "g")],
            &std::collections::HashMap::new(),
            &std::collections::HashMap::new(),
        );
        let mention = |address, context, line| Mention {
            address,
            context,
            file: "a.rs".to_owned(),
            line,
        };
        let mut mentions: Vec<Mention> = (1..=6).map(|line| mention(0x10_0000, Context::DocFn, line)).collect();
        mentions.push(mention(0x20_0010, Context::DocFn, 7));
        mentions.push(mention(0x30_0000, Context::Code, 8));
        let (result, outside) = by_function(&original, &mentions);
        assert_eq!(
            (result[0].claim(), result[1].claim(), outside),
            (Claim::DocFnStart, Claim::DocFnInside, 1)
        );
        assert_eq!(result[0].count(Context::DocFn), 6);
        assert_eq!(result[0].files.len(), 4);
    }
}
