//! The descriptions against TI's msp430-gcc support files, the witness. Every
//! difference is a mistake in one of the two, and is listed here with the
//! section of the document that decides which.
//!
//! The files are TI's, under its BSD licence, and not in the repository. The
//! tests are ignored, and need `MSP430_SUPPORT_FILES` to name a directory
//! with each chip's header, `_symbols.ld` and linker script, as the `include`
//! directory of TI's `msp430-gcc-support-files-1.207.zip` has them. `nix
//! develop` sets it, and CI downloads the archive.
//!
//! The registers' bits are checked by the runs of bits in TI's header, which
//! the line before them, or a table for each chip, ties to registers. A mask
//! is that of all the runs of a register.
//!
//! What the files do not describe as the descriptions do is left out rather
//! than listed:
//!
//! - Registers that TI's header declares within a memory of the description,
//!   such as the MSP430G2553's calibration constants in its information memory,
//!   which the description has as memory.
//! - The registers of the MSP430FR2433's device descriptors, peripheral TLV,
//!   SLASE59F table 6-22, which TI's files give no registers.
//! - The reset vector, which is no peripheral's interrupt. It is checked on its
//!   own.

use std::path::PathBuf;

use microsim_desc::Chip;
use microsim_msp430_gcc::Device;

/// TI's files of `chip`, such as `"msp430g2553"`. Panics, saying how to get
/// them, if `MSP430_SUPPORT_FILES` is not set: a test that skips would pass
/// without checking anything.
fn support_files(chip: &str) -> Device {
    let Some(dir) = std::env::var_os("MSP430_SUPPORT_FILES") else {
        panic!(
            "MSP430_SUPPORT_FILES is not set. It names the include directory of TI's \
             msp430-gcc-support-files archive, which nix develop sets"
        )
    };
    microsim_msp430_gcc::load(&PathBuf::from(dir), chip).unwrap_or_else(|error| panic!("{error}"))
}

/// Where the description's vector n is: at `base` + 2n.
struct Vectors {
    base: u32,
}

/// Every way the description and TI's files differ, one line each. `runs`
/// ties runs of TI's bits to registers, see [`bits`].
fn differences(chip: &Chip, theirs: &Device, vectors: &Vectors, runs: Runs) -> Vec<String> {
    let mut differences = registers(chip, theirs);
    differences.extend(bits(chip, theirs, runs));
    differences.extend(interrupts(chip, theirs, vectors));
    differences.extend(memories(chip, theirs));
    differences
}

/// The registers' differences: by address, name and size.
fn registers(chip: &Chip, theirs: &Device) -> Vec<String> {
    let mut differences = Vec::new();
    let ours: Vec<_> = chip
        .peripherals
        .iter()
        .filter(|peripheral| peripheral.name != "TLV")
        .flat_map(|peripheral| peripheral.registers.iter().map(move |r| (peripheral, r)))
        .collect();
    for (peripheral, register) in &ours {
        let name = format!("{}.{}", peripheral.name, register.name);
        let at: Vec<_> =
            theirs.registers.iter().filter(|r| r.address == register.address).collect();
        let their = at
            .iter()
            .find(|their| their.name == register.name)
            .or_else(|| at.iter().find(|their| their.size == register.size))
            .or_else(|| at.first());
        let Some(their) = their else {
            differences.push(format!("{name} at {:#06X}: not in TI's", register.address));
            continue;
        };
        if their.name != register.name {
            differences.push(format!("{name}: TI's {}", their.name));
        }
        if their.size != register.size {
            differences.push(format!("{name}: {} bits, TI's {}", register.size, their.size));
        }
    }
    let in_memory = |address: u32| {
        chip.memories.iter().any(|memory| {
            memory.size.is_some_and(|size| (memory.start..memory.start + size).contains(&address))
        })
    };
    for their in &theirs.registers {
        let described = ours.iter().any(|(_, register)| register.address == their.address);
        if !described && !in_memory(their.address) {
            differences.push(format!("{} at {:#06X}: only in TI's", their.name, their.address));
        }
    }
    differences
}

/// The registers of a run of TI's bits, by its first bit, where the line
/// before it does not name them: none for a run of no register of the
/// description's.
type Runs<'a> = &'a [(&'a str, &'a [&'a str])];

/// Whether `name` is of the register `pattern` names, in which a lowercase `x`
/// stands for any one character, as in TI's `TAxCCTLx`.
fn is_named(name: &str, pattern: &str) -> bool {
    name.len() == pattern.len()
        && name.chars().zip(pattern.chars()).all(|(n, p)| p == 'x' || n == p)
}

/// The bits' differences: each register's bits against those of TI's runs
/// that its name, as the first word of the line before them, or `runs` ties to
/// it. A run that neither ties to a register is a difference too.
fn bits(chip: &Chip, theirs: &Device, runs: Runs) -> Vec<String> {
    let mut differences = Vec::new();
    let ours: Vec<_> = chip
        .peripherals
        .iter()
        .flat_map(|peripheral| peripheral.registers.iter().map(move |r| (peripheral, r)))
        .collect();
    let mut masks = vec![None::<u32>; ours.len()];
    for run in &theirs.bits {
        let first = &run.bits[0].0;
        let patterns: Vec<&str> = match runs.iter().find(|(bit, _)| bit == first) {
            Some((_, registers)) => registers.to_vec(),
            None => run.heading.split_whitespace().take(1).collect(),
        };
        let mut tied = false;
        for (k, (_, register)) in ours.iter().enumerate() {
            if patterns.iter().any(|pattern| is_named(&register.name, pattern)) {
                *masks[k].get_or_insert(0) |= run.mask();
                tied = true;
            }
        }
        let listed = runs.iter().any(|(bit, _)| bit == first);
        if !tied && !listed {
            differences
                .push(format!("TI's bits from {first} after {:?}: no register", run.heading));
        }
    }
    for ((peripheral, register), mask) in ours.iter().zip(masks) {
        let Some(mask) = mask else { continue };
        let name = format!("{}.{}", peripheral.name, register.name);
        match register.bits {
            None => differences.push(format!("{name}: no bits, TI's {mask:#06X}")),
            Some(bits) if bits != mask => {
                differences.push(format!("{name}: bits {bits:#06X}, TI's {mask:#06X}"));
            }
            Some(_) => {}
        }
    }
    differences
}

/// The interrupts' differences: by the address of their vectors.
fn interrupts(chip: &Chip, theirs: &Device, vectors: &Vectors) -> Vec<String> {
    let mut differences = Vec::new();
    let ours: Vec<_> = chip
        .peripherals
        .iter()
        .flat_map(|p| p.interrupts.iter().map(move |i| (p, i)))
        .map(|(p, i)| (format!("{}.{}", p.name, i.name), vectors.base + 2 * i.number))
        .collect();
    let theirs: Vec<_> = theirs.vectors.iter().filter(|v| v.name != "RESET_VECTOR").collect();
    for (name, address) in &ours {
        if !theirs.iter().any(|vector| vector.address == *address) {
            differences.push(format!("{name} at {address:#06X}: no vector of TI's"));
        }
    }
    for vector in theirs {
        if !ours.iter().any(|(_, address)| *address == vector.address) {
            differences.push(format!("{} at {:#06X}: only in TI's", vector.name, vector.address));
        }
    }
    differences
}

/// The memories' differences: each starts where a region of TI's starts, and
/// ends where it ends. TI's ROM leaves out the signatures and the vectors at
/// its end, which the description's main memory has up to 0FFFFh.
fn memories(chip: &Chip, theirs: &Device) -> Vec<String> {
    let mut differences = Vec::new();
    let region_end = |name: &str| {
        let region = theirs.memories.iter().find(|region| region.name == name);
        region.map(|region| region.origin + region.length)
    };
    for memory in &chip.memories {
        let end = memory.size.map(|size| memory.start + size);
        let Some(region) = theirs.memories.iter().find(|region| region.origin == memory.start)
        else {
            differences
                .push(format!("memory {} at {:#06X}: not in TI's", memory.name, memory.start));
            continue;
        };
        let their_end = match &region.name[..] {
            "ROM" => region_end("RESETVEC"),
            _ => Some(region.origin + region.length),
        };
        if their_end != end {
            differences.push(format!(
                "memory {}: ends at {end:X?}, TI's {} at {their_end:X?}",
                memory.name, region.name
            ));
        }
    }
    differences
}

/// The reset vector is the description's highest, `number`: "the highest
/// priority". TI's at RESETVEC must be at its address.
fn assert_reset_vector(theirs: &Device, vectors: &Vectors, number: u32) {
    let reset = theirs.vectors.iter().find(|vector| vector.name == "RESET_VECTOR").unwrap();
    assert_eq!(reset.address, vectors.base + 2 * number);
}

/// SLAU144K section 2.2.4 and table 2-1: vector n is at 0FFC0h + 2n, and 31
/// is reset.
const G2553_VECTORS: Vectors = Vectors { base: 0xFFC0 };

/// The registers of the runs of bits in TI's header for the MSP430G2553 that
/// follow no line that names them. The runs of USCI's control registers and of
/// UCAxSTAT are for each of its modes, and the description's masks have the
/// bits of all.
const G2553_RUNS: Runs = &[
    // The bits by number, and those of the CPU's status register.
    ("BIT0", &[]),
    ("C", &[]),
    ("MOD0", &["DCOCTL"]),
    ("RSEL0", &["BCSCTL1"]),
    ("DIVS0", &["BCSCTL2"]),
    ("LFXT1OF", &["BCSCTL3"]),
    ("CAIFG", &["CACTL1"]),
    ("CAOUT", &["CACTL2"]),
    ("CAPD0", &["CAPD"]),
    ("ERASE", &["FCTL1"]),
    ("FN0", &["FCTL2"]),
    ("FN2", &["FCTL2"]),
    ("FN3", &["FCTL2"]),
    ("FN4", &["FCTL2"]),
    ("FN5", &["FCTL2"]),
    ("BUSY", &["FCTL3"]),
    ("TASSEL1", &["TAxCTL"]),
    ("CM1", &["TAxCCTLx"]),
    ("UCPEN", &["UCA0CTL0", "UCB0CTL0"]),
    ("UCCKPH", &["UCA0CTL0", "UCB0CTL0"]),
    ("UCA10", &["UCB0CTL0"]),
    ("UCSSEL1", &["UCA0CTL1"]),
    ("UCTR", &["UCB0CTL1"]),
    ("UCBRF3", &["UCA0MCTL"]),
    ("UCLISTEN", &["UCA0STAT", "UCB0STAT"]),
    ("UCNACKIE", &["UCB0I2CIE"]),
    ("UCSCLLOW", &["UCB0STAT"]),
    ("UCIRTXPL5", &["UCA0IRTCTL"]),
    ("UCIRRXFL5", &["UCA0IRRCTL"]),
    ("UCDELIM1", &["UCA0ABCTL"]),
    ("UCGCEN", &["UCB0I2COA"]),
    ("UCSA9", &["UCB0I2CSA"]),
    ("WDTIS0", &["WDTCTL"]),
    // The offsets of the calibration data in the information memory.
    ("CAL_ADC_25T85", &[]),
    ("CAL_DCO_16MHZ", &[]),
    ("TAG_DCO_30", &[]),
];

/// Where the MSP430G2553's description and TI's files differ, and why the
/// description is right.
const G2553_DIFFERENCES: &[&str] = &[
    // SLAS735J table 15 has ADC10AE1 at 04Bh, which TI's header leaves out.
    "ADC10.ADC10AE1 at 0x004B: not in TI's",
    // SLAU144K figure 5-12 names DCOR, which TI's header leaves out. Section
    // 1.5 says that where ROSC is not supported "Software should not set the
    // LSB of the BCSCTL2 register", which does not take the bit away.
    "BCS.BCSCTL2: bits 0x00FF, TI's 0x00FE",
    // SLAU144K figures 7-13 to 7-15 name FRKEY and FWKEY over bits 15 to 8,
    // and figure 10-2 WDTPW, which TI's header gives as values.
    "FLASH.FCTL1: bits 0xFFC6, TI's 0x00C6",
    "FLASH.FCTL2: bits 0xFFFF, TI's 0x00FF",
    "FLASH.FCTL3: bits 0xFFFF, TI's 0x00FF",
    // SLAU144K figure 17-18 has UCSSELx and UCSWRST, which TI's header
    // defines once, under UCA0CTL1.
    "USCI_B0.UCB0CTL1: bits 0x00DF, TI's 0x001E",
    "WDT.WDTCTL: bits 0xFFFF, TI's 0x00FF",
    // SLAS735J table 5 gives 0FFE0h no source. TI's header gives it the
    // dummy TRAPINT_VECTOR, which SLAZ440K USCI29 calls: the description
    // faults there, see the crate's i2c module.
    "TRAPINT_VECTOR at 0xFFE0: only in TI's",
];

#[test]
#[ignore = "needs TI's support files in MSP430_SUPPORT_FILES"]
fn the_msp430g2553_differs_from_ti_s_files_only_where_the_documents_say() {
    let chip = microsim_msp430::msp430g2553::device();
    let theirs = support_files("msp430g2553");
    let differences = differences(chip, &theirs, &G2553_VECTORS, G2553_RUNS);
    assert_eq!(differences, G2553_DIFFERENCES);
    assert_reset_vector(&theirs, &G2553_VECTORS, 31);
}

/// SLAU445I section 1.3.6: vector n is at 0FF80h + 2n, and 63 is reset.
const FR2433_VECTORS: Vectors = Vectors { base: 0xFF80 };

/// The registers of the runs of bits in TI's header for the MSP430FR2433 that
/// follow no line that names them.
const FR2433_RUNS: Runs = &[
    // The bits by number, and those of the CPU's status register.
    ("BIT0", &[]),
    ("C", &[]),
    ("ADCRES", &["ADCCTL2"]),
    ("MODCLKREQEN", &["CSCTL8"]),
    ("RTCIF", &["RTCCTL"]),
    ("UCTXIFG", &["UCAxIFG", "UCBxIFG"]),
    // The values of UCxIV, and the tags of the TLV.
    ("USCI_UART_UCRXIFG", &[]),
    ("USCI_SPI_UCRXIFG", &[]),
    ("USCI_I2C_UCALIFG", &[]),
    ("TLV_LDTAG", &[]),
];

/// Where the MSP430FR2433's description and TI's files differ, and why the
/// description is right.
const FR2433_DIFFERENCES: &[&str] = &[
    // SLASE59F tables 6-32 and 6-33 have PxSELC, which TI's header leaves
    // out. The document's revision history says they were added in it.
    "P1.P1SELC at 0x0216: not in TI's",
    "P2.P2SELC at 0x0217: not in TI's",
    "P3.P3SELC at 0x0236: not in TI's",
    // SLAU445I table 22-7 has UCAxSTATW and UCAxABCTL as words, which TI's
    // header declares as bytes.
    "eUSCI_A0.UCA0STATW: 16 bits, TI's 8",
    "eUSCI_A0.UCA0ABCTL: 16 bits, TI's 8",
    "eUSCI_A1.UCA1STATW: 16 bits, TI's 8",
    "eUSCI_A1.UCA1ABCTL: 16 bits, TI's 8",
    // SLASE59F table 6-26 has no PMMIE on this chip, which SLAU445I section
    // 2.3 gives the family.
    "PMMIE at 0x012E: only in TI's",
    // SLASE59F table 6-27 has SYSBERRIV, which SLAU445I does not describe:
    // the description leaves it out, so that an access faults.
    "SYSBERRIV at 0x0158: only in TI's",
    // SLAU445I figure 3-15 names bit 2 REFOREADY, which TI's header leaves
    // out.
    "CS.CSCTL7: bits 0x3F57, TI's 0x3F53",
    // SLAU445I figures 6-3, 2-4, 1-35 and 12-2 name FRCTLPW, PMMPW, FRWPPW and
    // WDTPW over bits 15 to 8, which TI's header gives as values.
    "FRCTL.FRCTL0: bits 0xFF70, TI's 0x0070",
    // SLAU445I figure 6-4 has bit 3 reserved, which TI's header defines as
    // ACCTEIE, "RESERVED".
    "FRCTL.GCCTL0: bits 0x00E6, TI's 0x00EE",
    "PMM.PMMCTL0: bits 0xFF5C, TI's 0x005C",
    // SLAU445I figure 2-6 names REFBGEN, REFGEN and REFVSEL, which TI's
    // header gives as values or leaves out.
    "PMM.PMMCTL2: bits 0x3BFB, TI's 0x3B0B",
    // SLAU445I figure 1-20 names bit 4 SYSFLTE, which TI's header leaves out.
    "SFR.SFRRPCR: bits 0x001F, TI's 0x000F",
    "SYS.SYSCFG0: bits 0xFF03, TI's 0x0003",
    "WDT.WDTCTL: bits 0xFFFF, TI's 0x00FF",
    // SLAU445I figures 23-13 and 24-17, and 23-15 and 24-20, give UCBxCTLW0
    // and UCBxSTATW bits that they share with eUSCI_A, which TI's header
    // defines once, under UCAxCTLW0 and UCAxSTATW.
    "eUSCI_B0.UCB0CTLW0: bits 0xFFFF, TI's 0xE83E",
    "eUSCI_B0.UCB0STATW: bits 0xFFF1, TI's 0xFF70",
];

#[test]
#[ignore = "needs TI's support files in MSP430_SUPPORT_FILES"]
fn the_msp430fr2433_differs_from_ti_s_files_only_where_the_documents_say() {
    let chip = microsim_msp430::msp430fr2433::device();
    let theirs = support_files("msp430fr2433");
    let differences = differences(chip, &theirs, &FR2433_VECTORS, FR2433_RUNS);
    assert_eq!(differences, FR2433_DIFFERENCES);
    assert_reset_vector(&theirs, &FR2433_VECTORS, 63);
}
