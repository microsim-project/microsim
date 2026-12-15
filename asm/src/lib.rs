//! Assembly in tests, assembled by the platform's own toolchain.
//!
//! [`avr_asm!`] takes AVR assembly and gives the ELF file avr-gcc makes of
//! it, and [`thumb_asm!`] does the same for Thumb with arm-none-eabi-gcc:
//!
//! ```ignore
//! let elf: &[u8] = avr_asm!("
//!     ldi r16, 0xFF
//!     out DDRB, r16
//! done:
//!     rjmp done
//! ");
//! ```
//!
//! # The cache
//!
//! Tests must build without the toolchain, so each crate keeps what the
//! macros assembled for it in `tests/asm`, one ELF file per program. A file
//! is named by a hash of the macro, its options and the assembly. The
//! toolchain's version is not part of the hash, so a cached file stays in
//! use when the toolchain changes.
//!
//! What a macro does when the cache has no file for its program depends on
//! the environment variable `MICROSIM_ASM`:
//!
//! - unset: it assembles the program and embeds the result, without writing
//!   to the cache. rust-analyzer expands macros while the text is typed, and
//!   would otherwise leave a file for every keystroke.
//! - `update`: it assembles the program and writes the result to the cache.
//! - `offline`: it fails, as it does without the toolchain.
//!
//! `scripts/asm-cache.sh` rebuilds every crate's cache from scratch, which
//! also removes the files no test uses any more.

use std::io::ErrorKind;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::{env, fs};

use proc_macro2::{Literal, TokenStream};
use quote::quote;
use syn::parse::{Parse, ParseStream};
use syn::{Error, Ident, LitStr, Token};

/// AVR assembly, assembled by avr-gcc into an ELF file.
///
/// Takes the assembly as a string, after an optional `mcu = "..."` that
/// names the chip, `atmega328p` by default. Gives the ELF file as
/// `&'static [u8]`, linked at address zero without start files or
/// libraries.
///
/// The assembly goes through the C preprocessor, with avr-libc's
/// `<avr/io.h>` included and `__SFR_OFFSET` set to zero. A register's name
/// then gives the address the instructions take: its I/O address if it has
/// one, its data address otherwise. `out PORTB, r16` and `sts CLKPR, r16`
/// both work, as in the datasheets' code examples.
///
/// In an operand, `.` is the address after the instruction, as in
/// avr-gcc's output: `rjmp .-2` jumps to itself, and `rjmp .` goes on to
/// the next instruction. A label says what is meant.
///
/// Assembler warnings are errors.
#[proc_macro]
pub fn avr_asm(input: proc_macro::TokenStream) -> proc_macro::TokenStream {
    let input = syn::parse_macro_input!(input as Input);
    let result = input.options("avr_asm", &[("mcu", "atmega328p")]).and_then(|options| {
        let [mcu] = options;
        let toolchain = Toolchain {
            name: "avr_asm",
            gcc: "avr-gcc",
            flags: vec![format!("-mmcu={mcu}")],
            prelude: "#define __SFR_OFFSET 0\n#include <avr/io.h>\n",
        };
        expand(&toolchain, &input.source)
    });
    result.unwrap_or_else(Error::into_compile_error).into()
}

/// Where [`thumb_asm!`] links a program: the start of flash on the STM32
/// and on the bare Cortex-M machine.
const THUMB_BASE: u32 = 0x0800_0000;

/// Thumb assembly, assembled by arm-none-eabi-gcc into an ELF file.
///
/// Takes the assembly as a string, after an optional `cpu = "..."` that
/// names the core, `cortex-m0plus` by default. Gives the ELF file as
/// `&'static [u8]`, linked at 0x0800_0000 without start files or
/// libraries.
///
/// The assembly is in the unified syntax and goes through the C
/// preprocessor. In an operand, `.` is the address of the instruction:
/// `b .` branches to itself. A label in data, such as a vector table's
/// `.word reset`, has bit 0 set for Thumb code only if `.thumb_func` comes
/// before it.
///
/// A PC-relative load needs `.p2align 2`, or gas warns that the section may
/// not be aligned enough for it. gas then pads the program to a whole word
/// with `mov r8, r8`.
///
/// For ARMv6-M, gas assembles `nop` as `mov r8, r8`, 0x46C0, not as the NOP
/// hint 0xBF00 of DDI 0419E section A6.7.47. `.inst.n 0xbf00` gives the
/// hint.
///
/// Assembler and linker warnings are errors.
#[proc_macro]
pub fn thumb_asm(input: proc_macro::TokenStream) -> proc_macro::TokenStream {
    let input = syn::parse_macro_input!(input as Input);
    let result = input.options("thumb_asm", &[("cpu", "cortex-m0plus")]).and_then(|options| {
        let [cpu] = options;
        let toolchain = Toolchain {
            name: "thumb_asm",
            gcc: "arm-none-eabi-gcc",
            flags: vec![
                format!("-mcpu={cpu}"),
                "-mthumb".into(),
                // For the link only. gcc ignores them when it assembles.
                "-Wl,--fatal-warnings".into(),
                // Without page alignment, which would pad the file to 4 KiB.
                "-Wl,--nmagic".into(),
                format!("-Wl,-Ttext={THUMB_BASE:#x}"),
                format!("-Wl,-e,{THUMB_BASE:#x}"),
            ],
            prelude: ".syntax unified\n.thumb\n",
        };
        expand(&toolchain, &input.source)
    });
    result.unwrap_or_else(Error::into_compile_error).into()
}

/// A macro's input: options as `name = "value",`, then the assembly.
struct Input {
    options: Vec<(Ident, LitStr)>,
    source: LitStr,
}

impl Parse for Input {
    fn parse(input: ParseStream) -> syn::Result<Self> {
        let mut options = Vec::new();
        while input.peek(Ident) {
            let name = input.parse()?;
            input.parse::<Token![=]>()?;
            options.push((name, input.parse()?));
            input.parse::<Token![,]>()?;
        }
        let source = input.parse()?;
        if !input.is_empty() {
            input.parse::<Token![,]>()?;
        }
        Ok(Input { options, source })
    }
}

impl Input {
    /// The value of each option in `known`, given as its name and default.
    /// An option not in `known` is an error.
    fn options<const N: usize>(
        &self,
        macro_name: &str,
        known: &[(&str, &str); N],
    ) -> syn::Result<[String; N]> {
        let mut values = known.map(|(_, default)| default.to_string());
        for (name, value) in &self.options {
            let Some(index) = known.iter().position(|(known, _)| name == known) else {
                let message = format!("{macro_name}! has no option `{name}`");
                return Err(Error::new(name.span(), message));
            };
            values[index] = value.value();
        }
        Ok(values)
    }
}

/// How a macro assembles: the compiler driver, its options, and the text
/// put before the assembly.
struct Toolchain {
    name: &'static str,
    gcc: &'static str,
    flags: Vec<String>,
    prelude: &'static str,
}

impl Toolchain {
    /// The name of the cache file for `source`.
    fn key(&self, source: &str) -> String {
        let mut parts = vec![self.name, self.gcc, self.prelude, source];
        parts.extend(self.flags.iter().map(String::as_str));
        let mut bytes = Vec::new();
        for part in parts {
            bytes.extend(part.as_bytes());
            bytes.push(0);
        }
        format!("{:032x}", fnv1a_128(&bytes))
    }

    /// Assemble and link `source`, and return the ELF file.
    ///
    /// The object file has a fixed name. gcc would otherwise pick a
    /// temporary one, which the ELF file keeps as a symbol, and the result
    /// would differ from run to run.
    fn assemble(&self, source: &str, key: &str) -> Result<Vec<u8>, String> {
        static RUNS: AtomicUsize = AtomicUsize::new(0);
        let run = RUNS.fetch_add(1, Ordering::Relaxed);
        let dir = env::temp_dir().join(format!("microsim-asm-{}-{run}-{key}", std::process::id()));
        fs::create_dir_all(&dir).map_err(|e| format!("cannot create {}: {e}", dir.display()))?;
        let result = self.assemble_in(&dir, source);
        // Only a temporary directory is left behind if this fails.
        let _ = fs::remove_dir_all(&dir);
        result
    }

    fn assemble_in(&self, dir: &Path, source: &str) -> Result<Vec<u8>, String> {
        let text = format!("{}#line 1 \"{}\"\n{source}\n", self.prelude, self.name);
        fs::write(dir.join("prog.S"), text).map_err(|e| e.to_string())?;
        let gcc = |args: &[&str]| -> Result<(), String> {
            let output = Command::new(self.gcc)
                .args(&self.flags)
                .args(args)
                .current_dir(dir)
                .output()
                .map_err(|e| match e.kind() {
                    ErrorKind::NotFound => format!(
                        "the cache has no entry for this assembly, and {} is not installed to \
                         assemble it",
                        self.gcc
                    ),
                    _ => format!("cannot run {}: {e}", self.gcc),
                })?;
            if !output.status.success() {
                return Err(String::from_utf8_lossy(&output.stderr).trim_end().to_string());
            }
            Ok(())
        };
        gcc(&["-x", "assembler-with-cpp", "-Wa,--fatal-warnings", "-c", "-o", "prog.o", "prog.S"])?;
        gcc(&["-nostartfiles", "-nostdlib", "-o", "prog.elf", "prog.o"])?;
        fs::read(dir.join("prog.elf")).map_err(|e| e.to_string())
    }
}

/// What a macro does on a cache miss, from `MICROSIM_ASM`.
#[derive(PartialEq)]
enum Mode {
    Assemble,
    Update,
    Offline,
}

fn mode() -> Result<Mode, String> {
    match env::var("MICROSIM_ASM") {
        Err(env::VarError::NotPresent) => Ok(Mode::Assemble),
        Ok(value) if value.is_empty() => Ok(Mode::Assemble),
        Ok(value) if value == "update" => Ok(Mode::Update),
        Ok(value) if value == "offline" => Ok(Mode::Offline),
        _ => Err("MICROSIM_ASM must be unset, `update` or `offline`".into()),
    }
}

/// The cache of the crate being built.
fn cache_dir() -> Result<PathBuf, String> {
    let manifest = env::var("CARGO_MANIFEST_DIR")
        .map_err(|_| "CARGO_MANIFEST_DIR is not set, so there is no cache to use")?;
    Ok(Path::new(&manifest).join("tests").join("asm"))
}

fn expand(toolchain: &Toolchain, source: &LitStr) -> syn::Result<TokenStream> {
    let error = |message: String| Error::new(source.span(), message);
    let text = source.value();
    let key = toolchain.key(&text);
    let dir = cache_dir().map_err(error)?;
    let path = dir.join(format!("{key}.elf"));
    let mode = mode().map_err(error)?;

    let include = |path: &Path| {
        let path = path.to_str().expect("the cache's path is UTF-8");
        quote!(::core::include_bytes!(#path))
    };
    let elf = if path.exists() {
        include(&path)
    } else if mode == Mode::Offline {
        return Err(error(format!(
            "the cache has no entry for this assembly, {}. Build with the toolchain installed \
             and MICROSIM_ASM=update to add it",
            path.display()
        )));
    } else {
        let elf = toolchain.assemble(&text, &key).map_err(error)?;
        if mode == Mode::Update {
            fs::create_dir_all(&dir)
                .and_then(|()| fs::write(&path, &elf))
                .map_err(|e| error(format!("cannot write {}: {e}", path.display())))?;
            include(&path)
        } else {
            let bytes = Literal::byte_string(&elf);
            quote!(#bytes)
        }
    };
    Ok(quote! {{
        // Expand again when MICROSIM_ASM changes: rustc tracks the
        // variables `option_env!` reads.
        const _: ::core::option::Option<&str> = ::core::option_env!("MICROSIM_ASM");
        const ELF: &[u8] = #elf;
        ELF
    }})
}

/// The 128-bit FNV-1a hash, with the offset basis and prime of
/// draft-eastlake-fnv.
///
/// A cryptographic hash is not needed: the inputs are our own tests.
fn fnv1a_128(bytes: &[u8]) -> u128 {
    const OFFSET_BASIS: u128 = 0x6c62272e07bb014262b821756295c58d;
    const PRIME: u128 = 0x0000000001000000000000000000013B;
    bytes.iter().fold(OFFSET_BASIS, |hash, &byte| (hash ^ u128::from(byte)).wrapping_mul(PRIME))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn toolchain() -> Toolchain {
        Toolchain { name: "test_asm", gcc: "gcc", flags: vec!["-a".into()], prelude: "" }
    }

    /// The hash of nothing is the offset basis, and the hash of "a" is the
    /// reference implementation's.
    #[test]
    fn fnv1a_128_matches_the_reference_values() {
        assert_eq!(fnv1a_128(b""), 0x6c62272e07bb014262b821756295c58d);
        assert_eq!(fnv1a_128(b"a"), 0xd228cb696f1a8caf78912b704e4a8964);
    }

    /// Cached files are named by the key, so it must not change between
    /// versions of this crate without a reason. The value is FNV-1a over
    /// the macro, the driver, the prelude, the source and the flags, each
    /// ended by a zero byte.
    #[test]
    fn the_key_of_a_program_is_stable() {
        assert_eq!(toolchain().key("nop"), "8faffbe9c4464f0b69f3c9618215eaf1");
    }

    #[test]
    fn the_key_changes_with_the_source_the_options_and_the_macro() {
        let base = toolchain().key("nop");
        assert_ne!(toolchain().key("nop "), base);
        assert_ne!(Toolchain { flags: vec!["-b".into()], ..toolchain() }.key("nop"), base);
        assert_ne!(Toolchain { name: "other_asm", ..toolchain() }.key("nop"), base);
        assert_ne!(Toolchain { prelude: "#x\n", ..toolchain() }.key("nop"), base);
        assert_ne!(Toolchain { gcc: "cc", ..toolchain() }.key("nop"), base);
    }

    /// The parts are separated, so moving text from one to the next
    /// changes the key.
    #[test]
    fn the_key_tells_where_one_part_ends() {
        let split = |prelude, source| Toolchain { prelude, ..toolchain() }.key(source);
        assert_ne!(split("ab", "c"), split("a", "bc"));
    }
}
