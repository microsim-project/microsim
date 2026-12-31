//! Assembly in tests, assembled by the platform's own toolchain.
//!
//! [`avr_asm!`] takes AVR assembly and gives the ELF file avr-gcc makes of
//! it, and [`thumb_asm!`] does the same for Thumb with arm-none-eabi-gcc
//! and [`riscv_asm!`] for RV32 with riscv32-none-elf-gcc.
//! [`msp430_asm!`] does the same for the MSP430 with msp430-elf-gcc.
//! [`w65c02_asm!`] takes W65C02S assembly and gives Intel HEX, made with
//! cc65's ca65 and ld65, and [`stm8_asm!`] does the same for the STM8 with
//! SDCC's sdasstm8 and sdldstm8:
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
//! [`pio_asm!`] takes a program of the RP2040's or the RP2350's PIO, and
//! gives its instructions and configuration, made with the Pico SDK's
//! pioasm.
//!
//! # The cache
//!
//! Tests must build without the toolchain, so each crate keeps what the
//! macros assembled for it in `tests/asm`, one file per program: an ELF
//! file, Intel HEX for [`w65c02_asm!`] and [`stm8_asm!`], or pioasm's JSON
//! for [`pio_asm!`]. A file is named by a hash of the macro, its options
//! and the assembly. The toolchain's version is not part of the hash, so a
//! cached file stays in use when the toolchain changes.
//!
//! What a macro does when the cache has no file for its program depends on
//! the environment variable `MICROSIM_ASM`:
//!
//! - unset: it assembles the program and embeds the result, without writing to
//!   the cache. rust-analyzer expands macros while the text is typed, and would
//!   otherwise leave a file for every keystroke.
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
use serde_json::Value;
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
            also: &[],
            flags: vec![format!("-mmcu={mcu}")],
            prelude: "#define __SFR_OFFSET 0\n#include <avr/io.h>\n",
            link: Link::Gcc,
        };
        expand(&toolchain, &input.source)
    });
    result.unwrap_or_else(Error::into_compile_error).into()
}

/// Where [`thumb_asm!`] links a program unless it is told: the start of flash
/// on the STM32 and on the bare Cortex-M machine.
const THUMB_BASE: &str = "0x8000000";

/// Thumb assembly, assembled by arm-none-eabi-gcc into an ELF file.
///
/// Takes the assembly as a string, after an optional `cpu = "..."` that
/// names the core, `cortex-m0plus` by default, and an optional `base = "..."`,
/// the address to link it at, `0x8000000` by default. Gives the ELF file as
/// `&'static [u8]`, linked without start files or libraries.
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
    let result = input
        .options("thumb_asm", &[("cpu", "cortex-m0plus"), ("base", THUMB_BASE)])
        .and_then(|options| {
            let [cpu, base] = options;
            let toolchain = Toolchain {
                name: "thumb_asm",
                gcc: "arm-none-eabi-gcc",
                also: &[],
                flags: vec![
                    format!("-mcpu={cpu}"),
                    "-mthumb".into(),
                    // For the link only. gcc ignores them when it assembles.
                    "-Wl,--fatal-warnings".into(),
                    // Without page alignment, which would pad the file to 4
                    // KiB.
                    "-Wl,--nmagic".into(),
                    format!("-Wl,-Ttext={base}"),
                    format!("-Wl,-e,{base}"),
                ],
                prelude: ".syntax unified\n.thumb\n",
                link: Link::Gcc,
            };
            expand(&toolchain, &input.source)
        });
    result.unwrap_or_else(Error::into_compile_error).into()
}

/// Where [`riscv_asm!`] links a program unless it is told: the start of the
/// bare RISC-V machine's flash.
const RISCV_BASE: &str = "0x0";

/// The extensions of the RP2350's Hazard3 cores, as GCC 14 and later name
/// them.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.1.2.
const RP2350_MARCH: &str = "rv32ima_zicsr_zifencei_zba_zbb_zbs_zbkb_zca_zcb_zcmp";

/// RISC-V assembly, assembled by riscv32-none-elf-gcc into an ELF file.
///
/// Where riscv32-none-elf-gcc is not installed, Fedora's
/// riscv32-linux-gnu-gcc does the same.
///
/// Takes the assembly as a string, after an optional `march = "..."` that
/// names the extensions, those of the RP2350's Hazard3 by default:
/// `rv32ima_zicsr_zifencei_zba_zbb_zbs_zbkb_zca_zcb_zcmp`, and an optional
/// `base = "..."`, the address to link it at, `0x0` by default. The ABI is
/// ilp32, or ilp32e for RV32E, whose `march` starts with `rv32e`. Gives the ELF
/// file as `&'static [u8]`, linked without start files or libraries.
///
/// The assembly goes through the C preprocessor. In an operand, `.` is the
/// address of the instruction: `j .` jumps to itself.
///
/// With Zca in `march`, as by default, gas compresses every instruction it
/// can: `addi a0, a0, 1` becomes C.ADDI. `.option norvc` stops that for
/// the lines after it, and `march = "rv32i"` for the whole program.
///
/// The linker does not relax, so the code is what the assembly says:
/// `call` stays AUIPC and JALR, and is not shortened to JAL.
///
/// Assembler and linker warnings are errors.
#[proc_macro]
pub fn riscv_asm(input: proc_macro::TokenStream) -> proc_macro::TokenStream {
    let input = syn::parse_macro_input!(input as Input);
    let options = input.options("riscv_asm", &[("march", RP2350_MARCH), ("base", RISCV_BASE)]);
    let result = options.and_then(|options| {
        let [march, base] = options;
        let abi = if march.starts_with("rv32e") { "ilp32e" } else { "ilp32" };
        let toolchain = Toolchain {
            name: "riscv_asm",
            gcc: "riscv32-none-elf-gcc",
            // Fedora's toolchain, which gives the same files.
            also: &["riscv32-linux-gnu-gcc"],
            flags: vec![
                format!("-march={march}"),
                format!("-mabi={abi}"),
                "-mno-relax".into(),
                // For the link only. gcc ignores them when it assembles.
                "-Wl,--fatal-warnings".into(),
                // Without page alignment, which would pad the file to 4 KiB.
                "-Wl,--nmagic".into(),
                // Linux toolchains add a build ID, in a segment of its own.
                "-Wl,--build-id=none".into(),
                format!("-Wl,-Ttext={base}"),
                format!("-Wl,-e,{base}"),
            ],
            prelude: "",
            link: Link::Gcc,
        };
        expand(&toolchain, &input.source)
    });
    result.unwrap_or_else(Error::into_compile_error).into()
}

/// Where [`msp430_asm!`] puts a program by default: the start of the
/// MSP430G2553's flash.
///
/// SLAS735J table 8.
const MSP430_BASE: u32 = 0xC000;

/// Where [`msp430_asm!`] puts the section `.vectors`: vector 0, the lowest.
///
/// SLAU144K section 2.2.4, table 2-1.
const MSP430_VECTORS: u32 = 0xFFC0;

/// Where [`msp430_asm!`] puts the section `.vectors` for CPUX, of which
/// there are 64.
///
/// SLAU445I section 1.3.6.
const MSP430X_VECTORS: u32 = 0xFF80;

/// Where [`msp430_asm!`] puts the reset vector.
///
/// SLAU144K section 2.1.2.
const MSP430_RESET_VECTOR: u32 = 0xFFFE;

/// Where [`msp430_asm!`] puts the section `.upper` for CPUX: above the
/// lower 64 KB.
///
/// SLAU445I section 4.4.2.2.
const MSP430X_UPPER: u32 = 0x1_0000;

/// MSP430 assembly, assembled by msp430-elf-gcc into an ELF file.
///
/// Takes the assembly as a string, after optional `cpu = "..."`, the CPU,
/// `msp430` by default or `msp430x`, and `base = "..."`, where the program
/// starts, `0xc000` by default. Gives the ELF file as `&'static [u8]`,
/// linked without start files or libraries.
///
/// The program starts at the base, and the reset vector at 0FFFEh points
/// there. The section `.vectors` goes at 0FFC0h, for the vectors below
/// reset's: vector n is at offset 2n, 0FFC0h + 2n, which `.org` reaches.
/// For `msp430x`, the section `.vectors` goes at 0FF80h, `.upper` at
/// 10000h, above the lower 64 KB, and the program is of the large code model,
/// so that GDB takes its addresses as 20 bits.
///
/// ```ignore
/// let elf = msp430_asm!("
///     mov #0x1234, r5
///     jmp .
///     .section .vectors, \"a\"
///     .org 2 * 26
///     .word handler
/// ");
/// ```
///
/// The assembly goes through the C preprocessor. In an operand, `.` is the
/// address of the instruction: `jmp .` jumps to itself. gas
/// uses the constant generator where it can: `mov #1, r5` is one word.
///
/// Assembler and linker warnings are errors.
#[proc_macro]
pub fn msp430_asm(input: proc_macro::TokenStream) -> proc_macro::TokenStream {
    let input = syn::parse_macro_input!(input as Input);
    let default = format!("{MSP430_BASE:#x}");
    let options = input.options("msp430_asm", &[("cpu", "msp430"), ("base", default.as_str())]);
    let result = options.and_then(|options| {
        let [cpu, base] = options;
        let parsed = base.strip_prefix("0x").and_then(|hex| u32::from_str_radix(hex, 16).ok());
        let vectors = if cpu == "msp430x" { MSP430X_VECTORS } else { MSP430_VECTORS };
        let Some(base) = parsed.filter(|&base| base < vectors && base % 2 == 0) else {
            let message = format!(
                "msp430_asm! takes an even base in hexadecimal, such as \"0xc000\", below \
                 {vectors:#x}, not \"{base}\""
            );
            return Err(Error::new(input.source.span(), message));
        };
        let mut flags = vec![
            format!("-mcpu={cpu}"),
            // Tests change GIE on purpose, without the NOPs that gas asks
            // for after it.
            "-Wa,-mY".into(),
            // For the link only. gcc ignores them when it assembles.
            "-Wl,--fatal-warnings".into(),
            // Without page alignment, which would pad the file.
            "-Wl,--nmagic".into(),
            format!("-Wl,-e,{base:#x}"),
        ];
        // Only for CPUX, so that the MSP430's programs keep their keys.
        let upper = match cpu.as_str() {
            "msp430x" => {
                flags.push("-mlarge".into());
                // gcc links the large code model with --gc-sections, which
                // drops all of a program without start files.
                flags.push("-Wl,--no-gc-sections".into());
                format!("\t.upper {MSP430X_UPPER:#x} : {{ *(.upper .upper.*) }}\n")
            }
            _ => String::new(),
        };
        let toolchain = Toolchain {
            name: "msp430_asm",
            gcc: "msp430-elf-gcc",
            also: &[],
            flags,
            prelude: "\t.section .resetvec, \"a\"\n\t.word __msp430_asm_start\n\
                      \t.text\n__msp430_asm_start:\n",
            // The default script's regions would refuse a base below 8000h
            // and vectors below 0FFE0h.
            link: Link::GccScript {
                script: format!(
                    "SECTIONS {{\n\
                     \t.text {base:#x} : {{ *(.text .text.*) }}\n\
                     \t.rodata : {{ *(.rodata .rodata.*) }}\n\
                     \t.vectors {vectors:#x} : {{ *(.vectors) }}\n\
                     \t.resetvec {MSP430_RESET_VECTOR:#x} : {{ *(.resetvec) }}\n\
                     {upper}\
                     }}\n"
                ),
            },
        };
        expand(&toolchain, &input.source)
    });
    result.unwrap_or_else(Error::into_compile_error).into()
}

/// Where [`w65c02_asm!`] puts the vectors: NMIB, RESB and BRK/IRQB.
/// W65C02S datasheet of 2022-04-08, table 3-1.
const W65C02_VECTORS: u16 = 0xFFFA;

/// W65C02S assembly, assembled by cc65's ca65 and ld65 into Intel HEX.
///
/// Takes the assembly as a string, after an optional `base = "..."` that
/// says where the program starts, `0x8000` by default. Gives Intel HEX as
/// `&'static str`, a record for each 16 bytes, which
/// `microsim_loader::ihex_parse` reads.
///
/// The assembly is in ca65's syntax, with `--cpu 65C02`, which takes every
/// instruction of the W65C02S, WAI, STP and the bit instructions included.
/// The code and the read-only data, segments `CODE` and `RODATA`, go from
/// the base up. The segment `VECTORS` goes at 0xFFFA, for the vectors of
/// NMIB, RESB and BRK/IRQB in that order:
///
/// ```ignore
/// let hex = w65c02_asm!("
/// reset:
///     lda #$2A
///     stp
/// .segment \"VECTORS\"
///     .word reset, reset, reset
/// ");
/// ```
///
/// ca65 takes an operand under 0x100 as a zero page address, even when
/// written with four digits: `lda $0012` is `A5 12`. `lda a:$12` is the
/// absolute form, `AD 12 00`. Only what the program puts somewhere is in
/// the output: memory it leaves alone has no record.
///
/// Assembler and linker warnings are errors.
#[proc_macro]
pub fn w65c02_asm(input: proc_macro::TokenStream) -> proc_macro::TokenStream {
    let input = syn::parse_macro_input!(input as Input);
    let result = input.options("w65c02_asm", &[("base", "0x8000")]).and_then(|options| {
        let [base] = options;
        let parsed = base.strip_prefix("0x").and_then(|hex| u16::from_str_radix(hex, 16).ok());
        let Some(base) = parsed.filter(|&base| base < W65C02_VECTORS) else {
            let message = format!(
                "w65c02_asm! takes a base in hexadecimal, such as \"0x8000\", below \
                 {W65C02_VECTORS:#06x}, not \"{base}\""
            );
            return Err(Error::new(input.source.span(), message));
        };
        let toolchain = Toolchain {
            name: "w65c02_asm",
            gcc: "ca65",
            also: &[],
            flags: vec!["--cpu".into(), "65C02".into()],
            prelude: "",
            link: Link::Ld65 { config: ld65_config(base) },
        };
        expand(&toolchain, &input.source)
    });
    result.unwrap_or_else(Error::into_compile_error).into()
}

/// Where [`stm8_asm!`] puts a program by default: the start of flash, where
/// the vector table is.
///
/// PM0044 rev 3 section 4.1, DS7147 rev 10 table 7.
const STM8_BASE: u32 = 0x8000;

/// STM8 assembly, assembled by SDCC's sdasstm8 and sdldstm8 into Intel HEX.
///
/// Takes the assembly as a string, after an optional `base = "..."` that
/// says where the program starts, `0x8000` by default, the start of flash.
/// Gives Intel HEX as `&'static str`, which `microsim_loader::ihex_parse`
/// reads.
///
/// The assembly is in sdas's syntax and goes in the area `CODE`, which is
/// linked at the base. The vector table is at the start of flash, so a
/// program at the default base starts with its vectors: `int start` is the
/// reset vector, 0x82 and the 24-bit address.
///
/// ```ignore
/// let hex = stm8_asm!("
///     int start
/// start:
///     ld a, #0x2A
///     jra start
/// ");
/// ```
///
/// sdas takes an operand under 0x100 as a short address, as PM0044 calls
/// it: `ld a, 0x0010` is `B6 10`, the short direct form. `.` is the address
/// of the instruction, so `jra .` jumps to itself. An immediate that does
/// not fit is cut down without an error: `ld a, #0x1FF` is `A6 FF`. Only
/// what the program puts somewhere is in the output: `.ds` reserves space
/// without a record.
///
/// Assembler and linker errors fail the macro, and so does an undefined
/// symbol.
#[proc_macro]
pub fn stm8_asm(input: proc_macro::TokenStream) -> proc_macro::TokenStream {
    let input = syn::parse_macro_input!(input as Input);
    let default = format!("{STM8_BASE:#x}");
    let result = input.options("stm8_asm", &[("base", default.as_str())]).and_then(|options| {
        let [base] = options;
        let parsed = base.strip_prefix("0x").and_then(|hex| u32::from_str_radix(hex, 16).ok());
        // The program space is 16 Mbyte. PM0044 rev 3 section 4.1.
        let Some(base) = parsed.filter(|&base| base < 0x100_0000) else {
            let message = format!(
                "stm8_asm! takes a base in hexadecimal, such as \"0x8000\", below 0x1000000, \
                 not \"{base}\""
            );
            return Err(Error::new(input.source.span(), message));
        };
        let toolchain = Toolchain {
            name: "stm8_asm",
            gcc: "sdasstm8",
            also: &[],
            flags: vec![],
            prelude: "\t.area CODE\n",
            link: Link::Sdld { base },
        };
        expand(&toolchain, &input.source)
    });
    result.unwrap_or_else(Error::into_compile_error).into()
}

/// PIO assembly, assembled by the Pico SDK's pioasm.
///
/// Takes the assembly of one program as a string, without its `.program`
/// line, after an optional `version = "..."` that names the PIO version,
/// `0` for the RP2040's PIO by default and `1` for the RP2350's. Gives the
/// program as a struct with these fields, named after the registers they go
/// in:
///
/// - `instructions: [u16; N]`, for INSTR_MEM0 onwards.
/// - `origin: Option<u8>`, the address `.origin` puts the program at.
/// - `wrap_bottom: u8` and `wrap_top: u8`, for EXECCTRL, from `.wrap_target`
///   and `.wrap`: the program's first and last instruction without them.
/// - `sideset_count: u8`, for PINCTRL, from `.side_set`: the bits of the delay
///   field side-set takes, its enable bit included.
/// - `side_en: bool` and `side_pindir: bool`, for EXECCTRL, from `.side_set`
///   with `opt` and with `pindirs`.
///
/// ```ignore
/// let program = pio_asm!("
///     .side_set 1 opt
/// .wrap_target
///     set pins, 1 side 0 [3]
///     set pins, 0
/// .wrap
/// ");
/// ```
///
/// A jump's address is from the start of the program, as INSTR_MEM0 is with
/// the program there: a program loaded elsewhere has its jumps moved, as
/// the SDK does. `.define PUBLIC` and `public` labels give nothing. `.in`,
/// `.out`, `.set`, `.fifo`, `.mov_status` and `.clock_div` set registers
/// this macro does not give, and fail it.
///
/// RP2040 datasheet 4c5ccacb2c2f, section 3.3, and section 3.7, EXECCTRL
/// and PINCTRL.
#[proc_macro]
pub fn pio_asm(input: proc_macro::TokenStream) -> proc_macro::TokenStream {
    let input = syn::parse_macro_input!(input as Input);
    let result = input.options("pio_asm", &[("version", "0")]).and_then(|options| {
        let [version] = options;
        if version != "0" && version != "1" {
            let message = format!("pio_asm! takes the version \"0\" or \"1\", not \"{version}\"");
            return Err(Error::new(input.source.span(), message));
        }
        let toolchain = Toolchain {
            name: "pio_asm",
            gcc: "pioasm",
            also: &[],
            flags: vec!["-v".into(), version, "-o".into(), "json".into()],
            prelude: ".program pio_asm\n",
            link: Link::Pioasm,
        };
        expand(&toolchain, &input.source)
    });
    result.unwrap_or_else(Error::into_compile_error).into()
}

/// A program as [`pio_asm!`] gives it, read from pioasm's JSON.
#[derive(Debug, PartialEq)]
struct PioProgram {
    instructions: Vec<u16>,
    origin: Option<u8>,
    wrap_bottom: u8,
    wrap_top: u8,
    sideset_count: u8,
    side_en: bool,
    side_pindir: bool,
}

impl PioProgram {
    /// The program in the JSON pioasm writes with `-o json`.
    fn parse(json: &[u8]) -> Result<Self, String> {
        let malformed = |what: &str| format!("pioasm wrote JSON this macro cannot read: {what}");
        let root: Value = serde_json::from_slice(json).map_err(|e| malformed(&e.to_string()))?;
        let [program] = root["programs"].as_array().map(Vec::as_slice).unwrap_or_default() else {
            return Err("pio_asm! takes one program, without a `.program` line".into());
        };
        let unsupported = ["in", "out", "setCount", "fifoConfig", "movStatus", "clockDiv"];
        if let Some(key) = unsupported.iter().find(|key| !program[**key].is_null()) {
            return Err(format!("pio_asm! does not give the configuration `{key}` sets"));
        }
        let byte = |key: &str| {
            let value = program[key].as_i64().ok_or_else(|| malformed(key))?;
            u8::try_from(value).map_err(|_| malformed(key))
        };
        let instructions =
            program["instructions"].as_array().ok_or_else(|| malformed("instructions"))?;
        let instructions = instructions
            .iter()
            .map(|instruction| {
                let hex = instruction["hex"].as_str().ok_or_else(|| malformed("hex"))?;
                u16::from_str_radix(hex, 16).map_err(|_| malformed(hex))
            })
            .collect::<Result<_, _>>()?;
        let origin = match program["origin"].as_i64().ok_or_else(|| malformed("origin"))? {
            -1 => None,
            _ => Some(byte("origin")?),
        };
        // Null without `.side_set`.
        let side_set = &program["sideset"];
        let (sideset_count, side_en, side_pindir) = if side_set.is_null() {
            (0, false, false)
        } else {
            let flag = |key: &str| side_set[key].as_bool().ok_or_else(|| malformed(key));
            let count = side_set["size"].as_u64().ok_or_else(|| malformed("size"))?;
            let count = u8::try_from(count).map_err(|_| malformed("size"))?;
            (count, flag("optional")?, flag("pindirs")?)
        };
        Ok(PioProgram {
            instructions,
            origin,
            wrap_bottom: byte("wrapTarget")?,
            wrap_top: byte("wrap")?,
            sideset_count,
            side_en,
            side_pindir,
        })
    }

    /// The expression a macro gives for the program: a struct of a type of
    /// its own.
    fn tokens(&self) -> TokenStream {
        let PioProgram {
            instructions,
            origin,
            wrap_bottom,
            wrap_top,
            sideset_count,
            side_en,
            side_pindir,
        } = self;
        let n = instructions.len();
        let origin = match origin {
            Some(origin) => quote!(::core::option::Option::Some(#origin)),
            None => quote!(::core::option::Option::None),
        };
        quote! {{
            // A program pio_asm! assembled.
            #[allow(dead_code, reason = "a program need not use every field")]
            struct PioProgram {
                instructions: [u16; #n],
                origin: ::core::option::Option<u8>,
                wrap_bottom: u8,
                wrap_top: u8,
                sideset_count: u8,
                side_en: bool,
                side_pindir: bool,
            }
            PioProgram {
                instructions: [#(#instructions),*],
                origin: #origin,
                wrap_bottom: #wrap_bottom,
                wrap_top: #wrap_top,
                sideset_count: #sideset_count,
                side_en: #side_en,
                side_pindir: #side_pindir,
            }
        }}
    }
}

/// The configuration ld65 links a [`w65c02_asm!`] program with: the code
/// from `base` up to the vectors, and the vectors, in the "atari" format,
/// which gives each block its addresses.
fn ld65_config(base: u16) -> String {
    let vectors = W65C02_VECTORS;
    let size = vectors - base;
    format!(
        "MEMORY {{
    MAIN: start = ${base:04X}, size = ${size:04X}, file = %O;
    VECTORS: start = ${vectors:04X}, size = 6, file = %O;
}}
FILES {{ %O: format = atari; }}
SEGMENTS {{
    CODE: load = MAIN, type = ro, optional = yes;
    RODATA: load = MAIN, type = ro, optional = yes;
    VECTORS: load = VECTORS, type = ro, optional = yes;
}}
"
    )
}

/// Intel HEX of a file in the "atari" format ld65 writes: 0xFFFF, then
/// blocks, each its first and last address, little-endian, and its bytes.
/// A block may start with 0xFFFF again.
fn atari_to_ihex(bytes: &[u8]) -> Result<String, String> {
    let malformed = || "ld65 wrote a file this macro cannot read".to_string();
    let word = |at: usize| -> Result<u16, String> {
        let pair = bytes.get(at..at + 2).ok_or_else(malformed)?;
        Ok(u16::from_le_bytes([pair[0], pair[1]]))
    };
    if word(0)? != 0xFFFF {
        return Err(malformed());
    }
    let mut text = String::new();
    let mut at = 2;
    while at < bytes.len() {
        if word(at)? == 0xFFFF {
            at += 2;
        }
        let (first, last) = (word(at)?, word(at + 2)?);
        let len = usize::from(last.checked_sub(first).ok_or_else(malformed)?) + 1;
        let data = bytes.get(at + 4..at + 4 + len).ok_or_else(malformed)?;
        for (n, chunk) in data.chunks(16).enumerate() {
            let addr = first as usize + n * 16;
            text += &ihex_record(addr as u16, 0, chunk);
        }
        at += 4 + len;
    }
    text += &ihex_record(0, 1, &[]);
    Ok(text)
}

/// One record of Intel HEX, with its line ending.
fn ihex_record(addr: u16, kind: u8, data: &[u8]) -> String {
    let [high, low] = addr.to_be_bytes();
    let mut bytes = vec![data.len() as u8, high, low, kind];
    bytes.extend(data);
    let sum = bytes.iter().fold(0u8, |sum, &byte| sum.wrapping_add(byte));
    bytes.push(sum.wrapping_neg());
    let hex: String = bytes.iter().map(|byte| format!("{byte:02X}")).collect();
    format!(":{hex}\n")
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

/// How a macro assembles: the assembler or compiler driver, its options,
/// the text put before the assembly, and how the result is linked.
struct Toolchain {
    name: &'static str,
    /// The program that assembles: gcc, ca65 for [`Link::Ld65`], or
    /// sdasstm8 for [`Link::Sdld`].
    gcc: &'static str,
    /// Other names of a program that does the same as `gcc`, tried in turn
    /// when it is not installed.
    ///
    /// The key names only `gcc`, so the cache does not depend on which one
    /// ran.
    also: &'static [&'static str],
    flags: Vec<String>,
    prelude: &'static str,
    link: Link,
}

/// How a program is linked, which also decides what a macro gives.
enum Link {
    /// By the same gcc, into an ELF file.
    Gcc,
    /// By the same gcc with this linker script, into an ELF file.
    GccScript { script: String },
    /// By ld65 with this configuration, into Intel HEX.
    Ld65 { config: String },
    /// By sdldstm8, with the area `CODE` at `base`, into Intel HEX.
    Sdld { base: u32 },
    /// Not at all: pioasm gives JSON, which the macro reads.
    Pioasm,
}

impl Toolchain {
    /// The name of the cache file for `source`.
    fn key(&self, source: &str) -> String {
        let base;
        let mut parts = vec![self.name, self.gcc, self.prelude, source];
        parts.extend(self.flags.iter().map(String::as_str));
        match &self.link {
            Link::Gcc | Link::Pioasm => {}
            Link::Ld65 { config } | Link::GccScript { script: config } => parts.push(config),
            Link::Sdld { base: addr } => {
                base = format!("{addr:#x}");
                parts.push(&base);
            }
        }
        let mut bytes = Vec::new();
        for part in parts {
            bytes.extend(part.as_bytes());
            bytes.push(0);
        }
        format!("{:032x}", fnv1a_128(&bytes))
    }

    /// Whether it gives text, Intel HEX or JSON, rather than an ELF file.
    fn gives_text(&self) -> bool {
        !matches!(self.link, Link::Gcc | Link::GccScript { .. })
    }

    /// The extension of its cache files.
    fn extension(&self) -> &'static str {
        match self.link {
            Link::Gcc | Link::GccScript { .. } => "elf",
            Link::Ld65 { .. } | Link::Sdld { .. } => "hex",
            Link::Pioasm => "json",
        }
    }

    /// Assemble and link `source`, and return the ELF file or the Intel
    /// HEX.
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

    /// The names of the program that assembles, in the order they are
    /// tried.
    fn programs(&self) -> Vec<&'static str> {
        [self.gcc].into_iter().chain(self.also.iter().copied()).collect()
    }

    fn assemble_in(&self, dir: &Path, source: &str) -> Result<Vec<u8>, String> {
        match &self.link {
            Link::Gcc => self.assemble_with_gcc(dir, source, None),
            Link::GccScript { script } => self.assemble_with_gcc(dir, source, Some(script)),
            Link::Ld65 { config } => self.assemble_with_cc65(dir, source, config),
            Link::Sdld { base } => self.assemble_with_sdas(dir, source, *base),
            Link::Pioasm => self.assemble_with_pioasm(dir, source),
        }
    }

    fn assemble_with_gcc(
        &self,
        dir: &Path,
        source: &str,
        script: Option<&str>,
    ) -> Result<Vec<u8>, String> {
        let text = format!("{}#line 1 \"{}\"\n{source}\n", self.prelude, self.name);
        fs::write(dir.join("prog.S"), text).map_err(|e| e.to_string())?;
        let gcc = |args: &[&str]| run(dir, &self.programs(), &self.flags, args).map(drop);
        gcc(&["-x", "assembler-with-cpp", "-Wa,--fatal-warnings", "-c", "-o", "prog.o", "prog.S"])?;
        let mut link = vec!["-nostartfiles", "-nostdlib", "-o", "prog.elf", "prog.o"];
        if let Some(script) = script {
            fs::write(dir.join("prog.ld"), script).map_err(|e| e.to_string())?;
            link.extend(["-T", "prog.ld"]);
        }
        gcc(&link)?;
        fs::read(dir.join("prog.elf")).map_err(|e| e.to_string())
    }

    /// ca65 has no option that makes warnings errors, so a warning in its
    /// output, or in ld65's, fails the macro.
    fn assemble_with_cc65(
        &self,
        dir: &Path,
        source: &str,
        config: &str,
    ) -> Result<Vec<u8>, String> {
        let file = format!("{}.s", self.name);
        fs::write(dir.join(&file), format!("{}{source}\n", self.prelude))
            .and_then(|()| fs::write(dir.join("prog.cfg"), config))
            .map_err(|e| e.to_string())?;
        let warned =
            |stderr: String| if stderr.contains("Warning:") { Err(stderr) } else { Ok(()) };
        warned(run(dir, &self.programs(), &self.flags, &["-o", "prog.o", &file])?)?;
        warned(run(dir, &["ld65"], &[], &["-C", "prog.cfg", "-o", "prog.xex", "prog.o"])?)?;
        let xex = fs::read(dir.join("prog.xex")).map_err(|e| e.to_string())?;
        atari_to_ihex(&xex).map(String::into_bytes)
    }

    /// sdasstm8 and sdldstm8 exit with an error on an error, an undefined
    /// symbol included, and write nothing to stderr otherwise.
    fn assemble_with_sdas(&self, dir: &Path, source: &str, base: u32) -> Result<Vec<u8>, String> {
        let file = format!("{}.s", self.name);
        fs::write(dir.join(&file), format!("{}{source}\n", self.prelude))
            .map_err(|e| e.to_string())?;
        run(dir, &self.programs(), &self.flags, &["-o", "prog.rel", &file])?;
        let area = format!("CODE={base:#x}");
        let link = ["-n", "-i", "-b", &area, "prog.ihx", "prog.rel"];
        run(dir, &["sdldstm8"], &[], &link)?;
        fs::read(dir.join("prog.ihx")).map_err(|e| e.to_string())
    }

    /// pioasm exits with an error on an error, and the JSON it writes is
    /// read here too, so that the cache only has programs the macro takes.
    fn assemble_with_pioasm(&self, dir: &Path, source: &str) -> Result<Vec<u8>, String> {
        let file = format!("{}.pio", self.name);
        fs::write(dir.join(&file), format!("{}{source}\n", self.prelude))
            .map_err(|e| e.to_string())?;
        run(dir, &self.programs(), &self.flags, &[&file, "prog.json"])?;
        let json = fs::read(dir.join("prog.json")).map_err(|e| e.to_string())?;
        PioProgram::parse(&json)?;
        Ok(json)
    }
}

/// Run a program of a toolchain in `dir`, and return what it wrote to
/// stderr.
///
/// `programs` are the names the program may have, tried in turn until one
/// is installed. A program that fails gives what it wrote as the error.
fn run(dir: &Path, programs: &[&str], flags: &[String], args: &[&str]) -> Result<String, String> {
    for program in programs {
        let output = match Command::new(program).args(flags).args(args).current_dir(dir).output() {
            Ok(output) => output,
            Err(e) if e.kind() == ErrorKind::NotFound => continue,
            Err(e) => return Err(format!("cannot run {program}: {e}")),
        };
        let stderr = String::from_utf8_lossy(&output.stderr).trim_end().to_string();
        return if output.status.success() { Ok(stderr) } else { Err(stderr) };
    }
    Err(format!(
        "the cache has no entry for this assembly, and {} is not installed to assemble it",
        programs.join(" or ")
    ))
}

/// What a macro does on a cache miss, from `MICROSIM_ASM`.
#[derive(PartialEq)]
enum Mode {
    Assemble,
    Update,
    Offline,
}

fn mode() -> Result<Mode, String> {
    #[expect(clippy::disallowed_methods, reason = "MICROSIM_ASM chooses how the macro assembles")]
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
    #[expect(clippy::disallowed_methods, reason = "Cargo names the crate being built")]
    let manifest = env::var("CARGO_MANIFEST_DIR")
        .map_err(|_| "CARGO_MANIFEST_DIR is not set, so there is no cache to use")?;
    Ok(Path::new(&manifest).join("tests").join("asm"))
}

/// Where a macro found its program.
enum Found {
    /// In the cache, in this file.
    Cached(String),
    /// Nowhere: the toolchain assembled it.
    Assembled(Vec<u8>),
}

fn expand(toolchain: &Toolchain, source: &LitStr) -> syn::Result<TokenStream> {
    let error = |message: String| Error::new(source.span(), message);
    let text = source.value();
    let key = toolchain.key(&text);
    let dir = cache_dir().map_err(error)?;
    let path = dir.join(format!("{key}.{}", toolchain.extension()));
    let mode = mode().map_err(error)?;
    let cached =
        |path: &Path| Found::Cached(path.to_str().expect("the cache's path is UTF-8").to_string());

    let found = if path.exists() {
        cached(&path)
    } else if mode == Mode::Offline {
        return Err(error(format!(
            "the cache has no entry for this assembly, {}. Build with the toolchain installed \
             and MICROSIM_ASM=update to add it",
            path.display()
        )));
    } else {
        let output = toolchain.assemble(&text, &key).map_err(error)?;
        if mode == Mode::Update {
            fs::create_dir_all(&dir)
                .and_then(|()| fs::write(&path, &output))
                .map_err(|e| error(format!("cannot write {}: {e}", path.display())))?;
            cached(&path)
        } else {
            Found::Assembled(output)
        }
    };

    let program = if let Link::Pioasm = toolchain.link {
        let (json, track) = match found {
            Found::Cached(path) => {
                let json =
                    fs::read(&path).map_err(|e| error(format!("cannot read {path}: {e}")))?;
                // The macro reads the file itself, so it includes it as well,
                // to expand again when it changes.
                (
                    json,
                    Some(quote!(
                        const _: &str = ::core::include_str!(#path);
                    )),
                )
            }
            Found::Assembled(json) => (json, None),
        };
        let program = PioProgram::parse(&json).map_err(error)?.tokens();
        quote!({ #track #program })
    } else {
        let text_output = toolchain.gives_text();
        let output = match found {
            Found::Cached(path) if text_output => quote!(::core::include_str!(#path)),
            Found::Cached(path) => quote!(::core::include_bytes!(#path)),
            Found::Assembled(output) if text_output => {
                let text = std::str::from_utf8(&output).expect("Intel HEX is ASCII");
                let text = Literal::string(text);
                quote!(#text)
            }
            Found::Assembled(output) => {
                let bytes = Literal::byte_string(&output);
                quote!(#bytes)
            }
        };
        let ty = if text_output { quote!(&str) } else { quote!(&[u8]) };
        quote!({
            const OUTPUT: #ty = #output;
            OUTPUT
        })
    };
    Ok(quote! {{
        // Expand again when MICROSIM_ASM changes: rustc tracks the
        // variables `option_env!` reads.
        const _: ::core::option::Option<&str> = ::core::option_env!("MICROSIM_ASM");
        #program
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
        Toolchain {
            name: "test_asm",
            gcc: "gcc",
            also: &[],
            flags: vec!["-a".into()],
            prelude: "",
            link: Link::Gcc,
        }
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

    /// Every name of the driver gives the same files, so the cache is the
    /// same whichever one is installed.
    #[test]
    fn the_key_does_not_depend_on_the_other_names_of_the_driver() {
        let also = Toolchain { also: &["other-gcc"], ..toolchain() };
        assert_eq!(also.key("nop"), toolchain().key("nop"));
    }

    #[test]
    fn the_key_changes_with_the_linker_configuration() {
        let ld65 =
            |config: &str| Toolchain { link: Link::Ld65 { config: config.into() }, ..toolchain() };
        assert_ne!(ld65("a").key("nop"), ld65("b").key("nop"));
        assert_ne!(ld65("").key("nop"), toolchain().key("nop"));
    }

    #[test]
    fn the_key_changes_with_the_base_sdld_links_at() {
        let sdld = |base| Toolchain { link: Link::Sdld { base }, ..toolchain() };
        assert_ne!(sdld(0x8000).key("nop"), sdld(0x9000).key("nop"));
        assert_ne!(sdld(0x8000).key("nop"), toolchain().key("nop"));
    }

    /// Each block becomes records of up to 16 bytes at its addresses, and
    /// the file ends with an end-of-file record. A checksum makes the bytes
    /// of a record add up to zero.
    #[test]
    fn atari_blocks_become_intel_hex_records() {
        let mut xex = vec![0xFF, 0xFF, 0x00, 0x80, 0x10, 0x80];
        xex.extend(0..17);
        xex.extend([0xFF, 0xFF, 0xFA, 0xFF, 0xFB, 0xFF, 0x34, 0x12]);
        assert_eq!(
            atari_to_ihex(&xex).unwrap(),
            ":10800000000102030405060708090A0B0C0D0E0FF8\n\
             :01801000105F\n\
             :02FFFA003412BF\n\
             :00000001FF\n"
        );
    }

    /// A program as pioasm 2.3.1 writes it, with `extra` in its object.
    fn pio_json(extra: &str) -> String {
        format!(
            r#"{{"pioASMVersion": "2.3.1", "publicSymbols": {{}}, "programs": [{{
                "name": "pio_asm", "pioVersion": 0, "wrapTarget": 1, "wrap": 2,
                "origin": -1, "in": null, "out": null, "setCount": null,
                "sideset": {{"size": 2, "optional": true, "pindirs": false}},
                "movStatus": null, "fifoConfig": null, "clockDiv": null,
                "instructions": [{{"hex": "F301"}}, {{"hex": "A02B"}}, {{"hex": "0042"}}]
                {extra}
            }}]}}"#
        )
    }

    #[test]
    fn pioasm_json_gives_the_program() {
        assert_eq!(
            PioProgram::parse(pio_json("").as_bytes()).unwrap(),
            PioProgram {
                instructions: vec![0xF301, 0xA02B, 0x0042],
                origin: None,
                wrap_bottom: 1,
                wrap_top: 2,
                sideset_count: 2,
                side_en: true,
                side_pindir: false,
            }
        );
    }

    #[test]
    fn pioasm_json_without_side_set_gives_none() {
        let json = pio_json(r#", "sideset": null"#);
        let program = PioProgram::parse(json.as_bytes()).unwrap();
        assert_eq!(
            (program.sideset_count, program.side_en, program.side_pindir),
            (0, false, false)
        );
    }

    /// serde_json takes the last of two keys that are the same.
    #[test]
    fn pioasm_json_gives_the_origin_if_there_is_one() {
        let program = PioProgram::parse(pio_json(r#", "origin": 7"#).as_bytes()).unwrap();
        assert_eq!(program.origin, Some(7));
    }

    #[test]
    fn configuration_the_macro_does_not_give_is_an_error() {
        let error = PioProgram::parse(pio_json(r#", "clockDiv": 2.5"#).as_bytes()).unwrap_err();
        assert!(error.contains("clockDiv"), "{error}");
    }

    #[test]
    fn more_than_one_program_is_an_error() {
        let one = pio_json("");
        let program = &one[one.find("{\n").unwrap()..one.rfind(']').unwrap()];
        let two = one.replace(program, &format!("{program}, {program}"));
        let error = PioProgram::parse(two.as_bytes()).unwrap_err();
        assert!(error.contains("one program"), "{error}");
    }

    #[test]
    fn json_without_a_field_is_an_error() {
        let json = pio_json("").replace(r#""wrap": 2,"#, "");
        assert!(PioProgram::parse(json.as_bytes()).is_err());
    }

    #[test]
    fn a_truncated_atari_file_is_an_error() {
        assert!(atari_to_ihex(&[0xFF, 0xFF, 0x00, 0x80, 0x01, 0x80, 0xEA]).is_err());
        assert!(atari_to_ihex(&[0x00, 0x80]).is_err());
    }
}
