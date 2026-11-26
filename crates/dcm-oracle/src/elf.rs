//! Read the symbol table and the dynamic relocations of the original library file.
//!
//! The original library has a `.symtab` with the local functions, for example `D3U_vec2::length`.
//! The value of a symbol is its offset from the load address, because the first `PT_LOAD` segment
//! of the file starts at address 0. [`crate::internal`] adds the load address from `dladdr`.

use std::collections::HashMap;
use std::path::Path;

use object::read::elf::ElfFile64;
use object::{Object, ObjectSymbol, ObjectSymbolTable, RelocationTarget};

use crate::loader::Error;

/// Read the file and parse it as a 64-bit ELF file.
fn parse<'data>(path: &Path, data: &'data [u8]) -> Result<ElfFile64<'data>, Error> {
    ElfFile64::parse(data).map_err(|error| {
        Error::new(format!(
            "cannot parse {} as a 64-bit ELF file ({error}). Give the path of the Linux libdcu2d.so",
            path.display()
        ))
    })
}

/// Read a file into memory.
fn read(path: &Path) -> Result<Vec<u8>, Error> {
    std::fs::read(path).map_err(|error| Error::new(format!("cannot read {}: {error}", path.display())))
}

/// The defined symbols of the `.symtab` of a file, by name.
#[derive(Clone, Debug, Default)]
pub struct Symbols {
    /// The different values of each symbol name
    values: HashMap<String, Vec<u64>>,
}

impl Symbols {
    /// Read the `.symtab` of a file. O(n) in the number of symbols.
    ///
    /// # Errors
    ///
    /// If the function cannot read or parse the file, or if the file has no `.symtab`.
    pub fn read(path: &Path) -> Result<Self, Error> {
        let data = read(path)?;
        let file = parse(path, &data)?;
        let mut values: HashMap<String, Vec<u64>> = HashMap::new();
        for symbol in file
            .symbols()
            .filter(|symbol| !symbol.is_undefined() && symbol.address() != 0)
        {
            if let Ok(name) = symbol.name() {
                let entry = values.entry(name.to_owned()).or_default();
                if !entry.contains(&symbol.address()) {
                    entry.push(symbol.address());
                }
            }
        }
        if values.is_empty() {
            return Err(Error::new(format!(
                "{} has no .symtab. Use the original file, not a stripped copy",
                path.display()
            )));
        }
        Ok(Self { values })
    }

    /// Return the value of the symbol `name`: its offset from the load address.
    ///
    /// # Errors
    ///
    /// If the `.symtab` has no symbol `name`, or if it has two symbols `name` with different values.
    pub fn value(&self, name: &str) -> Result<u64, Error> {
        match self.values.get(name).map(Vec::as_slice) {
            Some([value]) => Ok(*value),
            Some(many) if many.len() > 1 => Err(Error::new(format!(
                "the .symtab has {} symbols {name} with different values {many:x?}. Select one by its address",
                many.len()
            ))),
            _ => Err(Error::new(format!(
                "the .symtab has no symbol {name}. Find the mangled name with `nm` on the original library"
            ))),
        }
    }
}

/// Return the GOT offset of each dynamic relocation that has a symbol in `names`.
///
/// The result has the sequence of `names`. A name with no relocation is not in the result.
///
/// # Errors
///
/// If the function cannot read or parse the file.
pub fn got_slots(path: &Path, names: &[&str]) -> Result<Vec<(String, u64)>, Error> {
    let data = read(path)?;
    let file = parse(path, &data)?;
    let (Some(relocations), Some(table)) = (file.dynamic_relocations(), file.dynamic_symbol_table()) else {
        return Ok(Vec::new());
    };
    let mut found: HashMap<&str, u64> = HashMap::new();
    for (offset, relocation) in relocations {
        let RelocationTarget::Symbol(index) = relocation.target() else {
            continue;
        };
        let Ok(name) = table.symbol_by_index(index).and_then(|symbol| symbol.name()) else {
            continue;
        };
        if let Some(wanted) = names.iter().find(|wanted| **wanted == name) {
            found.entry(wanted).or_insert(offset);
        }
    }
    Ok(names
        .iter()
        .filter_map(|name| found.get(name).map(|offset| ((*name).to_owned(), *offset)))
        .collect())
}
