//! The MSP430FR2433 through its bus: its memories, its peripherals without
//! models, its SFRs, SYS, PMM and backup memory, and its resets.
//!
//! Programs are written with `msp430_asm!` for CPUX, at 0C400h, the start of
//! the FR2433's FRAM, with the reset vector pointing there.

use microsim_asm::msp430_asm;
use microsim_core::param::Param;
use microsim_core::sim::Stop;
use microsim_core::{ComponentFault, Fault, FindingKind, PeripheralFault};
use microsim_loader::{EM_MSP430, Segment, parse_elf};

use super::{Config, Standalone};
use crate::msp430fr2433::device;

/// The most cycles a test program runs: less than the watchdog takes to
/// time out after a reset.
pub(crate) const MAX_CYCLES: u64 = 10_000;

/// The part that the tests build, in the LaunchPad's package.
pub(crate) const PART: &str = "MSP430FR2433IRGE";

/// The FR2433, running its first instruction at power-on.
pub(crate) fn config() -> Config {
    Config::new(device()).part(PART).params(Param::Typical).skip_start_up()
}

/// The FR2433 built from `config`, with `elf` loaded.
pub(crate) fn load(config: Config, elf: &[u8]) -> Standalone {
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&parse_elf(elf, EM_MSP430).unwrap()).unwrap();
    mcu
}

/// The fault of U1, the chip under test.
pub(crate) fn of_u1(fault: Fault) -> ComponentFault {
    let Fault::Component { component, fault } = fault else { panic!("not U1's: {fault}") };
    assert_eq!(component.reference, "U1");
    fault
}

/// The fault that the program `elf` stops with.
pub(crate) fn fault(elf: &[u8]) -> ComponentFault {
    of_u1(load(config(), elf).run(MAX_CYCLES).unwrap_err())
}

/// `fault` in `peripheral`, as the chip names it.
pub(crate) fn named(peripheral: &str, fault: PeripheralFault) -> ComponentFault {
    ComponentFault::Peripheral { peripheral: peripheral.into(), fault }
}

/// The chip after it ran `elf` to its end, the `jmp .` it loops on.
pub(crate) fn run(elf: &[u8]) -> Standalone {
    let mut mcu = load(config(), elf);
    let stop = mcu.run(MAX_CYCLES);
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
    let pc = mcu.cpu.cpu.registers().pc();
    assert_eq!(mcu.mem.peek(pc), Some(0xFF), "a JMP . at {pc:#06x}");
    assert_eq!(mcu.mem.peek(pc + 1), Some(0x3F), "a JMP . at {pc:#06x}");
    mcu
}

/// Register `n` of the core.
pub(crate) fn r(mcu: &Standalone, n: usize) -> u32 {
    mcu.cpu.cpu.registers().r[n]
}

// ---- memories ----

/// 4 KB of RAM from 2000h to 2FFFh, and the FRAM's main memory from 0C400h.
/// SLASE59F table 6-23.
#[test]
fn firmware_runs_from_fram_and_keeps_its_data_in_ram() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x3000, sp
         mov #0x1234, &0x2000
         mov #0x5678, &0x2ffe
         jmp ."
    ));
    let bytes = [0x2000, 0x2001, 0x2FFE, 0x2FFF].map(|addr| mcu.mem.peek(addr));
    assert_eq!(bytes, [Some(0x34), Some(0x12), Some(0x78), Some(0x56)]);
    assert_eq!(mcu.mem.peek(0x3000), None);
}

/// SRAM powers up holding no known value.
#[test]
fn a_read_of_ram_that_nothing_has_written_is_a_finding() {
    let elf = msp430_asm!(cpu = "msp430x", base = "0xc400", "mov &0x2000, r5\n jmp .");
    let ComponentFault::Finding { kind, by, .. } = fault(elf) else { panic!("no finding") };
    assert_eq!((kind, by), (FindingKind::UnwrittenMemory, "the MSP430 core"));
}

/// The boot loader's memory, BSL1 at 1000h to 17FFh, SLASE59F table 6-23,
/// is left out.
#[test]
fn an_access_to_the_boot_loader_s_memory_faults() {
    let elf = msp430_asm!(cpu = "msp430x", base = "0xc400", "mov &0x1000, r5\n jmp .");
    assert_eq!(fault(elf), super::BOOT_LOADER_ACCESS);
}

/// The device descriptors, 1A00h to 1AFFh, hold values that differ from
/// unit to unit, SLASE59F table 6-22, and are left out: a read of the first
/// byte faults, as does a fetch from the last word, rather than being vacant
/// memory.
#[test]
fn an_access_to_the_device_descriptors_faults() {
    let read = msp430_asm!(cpu = "msp430x", base = "0xc400", "mov.b &0x1a00, r5\n jmp .");
    assert_eq!(fault(read), super::DESCRIPTOR_ACCESS);
    let fetched = msp430_asm!(cpu = "msp430x", base = "0xc400", "br #0x1afe");
    assert_eq!(fault(fetched), super::DESCRIPTOR_ACCESS);
}

/// "A device that is unprogrammed or blank is defined as having its reset
/// vector value, at memory address FFFEh, equal to FFFFh. Upon system reset of
/// a blank device, the device automatically enters operating mode LPM4",
/// SLAU445I section 1.2.1. SLAZ664S BSL18 says that an empty reset vector
/// "should invoke the BSL, but it does not on affected devices", revision A
/// only: on A the chip sleeps, and on C, which invokes the boot loader, it
/// faults, as that has no model.
#[test]
fn a_blank_chip_enters_lpm4_only_on_revision_a() {
    let blank = |config: Config| {
        let mut mcu = Standalone::new(config).unwrap();
        mcu.load(&[Segment { addr: 0xFFFE, data: vec![0xFF, 0xFF] }]).unwrap();
        (mcu.run(MAX_CYCLES), mcu.cpu.cpu.registers().sr())
    };
    let (stop, sr) = blank(config().revision("A").unwrap());
    assert!(stop.is_ok(), "{stop:?}");
    assert_eq!(sr, 0x00F0);
    let (stop, _) = blank(config().revision("C").unwrap());
    assert_eq!(of_u1(stop.unwrap_err()), super::BLANK_BOOTS);
}

/// The chip is of its latest revision, C, unless it is built as another.
/// SLAZ664S section 5.3 gives revision A the hardware revision 10h and B and
/// C 11h, which the description lists C alone with, as B has C's errata.
#[test]
fn the_chip_is_of_revision_c_unless_built_as_a() {
    let revision =
        |config: Config| config.revision.map(|revision| (revision.name, revision.number));
    assert_eq!(revision(config()), Some(("C".to_owned(), 0x11)));
    assert_eq!(revision(config().revision("A").unwrap()), Some(("A".to_owned(), 0x10)));
    let refused = config().revision("B").unwrap_err();
    assert_eq!(refused, "the MSP430FR2433 has no revision B, only A, C");
}

// ---- peripherals ----

/// The CRC module, at 01C0h, SLASE59F table 6-30, has no model yet.
#[test]
fn touching_a_peripheral_without_a_model_faults_naming_its_register() {
    let elf = msp430_asm!(cpu = "msp430x", base = "0xc400", "mov #1, &0x01c0\n jmp .");
    let register = Some("CRCDI".to_owned());
    assert_eq!(fault(elf), named("CRC", PeripheralFault::NoModel { register, offset: 0 }));
}

// ---- resets ----

/// After power-on, the chip is held in reset for tWAKE-UP-RESET, typically
/// 1 ms, SLASE59F table 5-3: 1049 cycles of MCLK at 1048576 Hz. Loading the
/// PC from the reset vector takes 4 more, SLAU445I table 4-8.
#[test]
fn power_on_holds_the_chip_in_reset_for_twake_up_reset() {
    let config = Config::new(device()).part(PART).params(Param::Typical);
    let mut mcu = load(config, msp430_asm!(cpu = "msp430x", base = "0xc400", "mov #1, r5\n jmp ."));
    mcu.run(1_049 + 4).unwrap();
    assert_eq!(r(&mcu, 5), 0);
    mcu.run(2).unwrap();
    assert_eq!(r(&mcu, 5), 1);
}

/// After power-on, SYSRSTIV gives 02h, a brownout, and then 00h, as reading
/// it clears the highest pending flag. SLAU445I section 1.3.7, SLASE59F table
/// 6-9.
#[test]
fn sysrstiv_gives_the_brownout_of_power_on_once() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov &0x015e, r5
         mov &0x015e, r6
         jmp ."
    ));
    assert_eq!((r(&mcu, 5), r(&mcu, 6)), (0x02, 0x00));
}

/// "Writing to the SYSRSTIV ... register automatically resets all pending
/// interrupt flags of the group", SLAU445I section 1.3.7.
#[test]
fn a_write_to_sysrstiv_clears_its_flags() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0, &0x015e
         mov &0x015e, r5
         jmp ."
    ));
    assert_eq!(r(&mcu, 5), 0x00);
}

/// PMMSWBOR triggers a BOR, SLAU445I section 2.3.1, which SYSRSTIV gives as
/// 06h and PMMIFG as PMMBORIFG, until SYSRSTIV is read, SLAU445I section
/// 2.3.5 and SLASE59F table 6-9. A BOR sets LOCKLPM5 again, figure 2-9.
#[test]
fn pmmswbor_resets_the_chip_with_a_bor() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov &0x012a, r6
         mov &0x015e, r5
         mov &0x012a, r7
         mov &0x0130, r8
         cmp #2, r5
         jne done
         bic #1, &0x0130
         mov.b #0xa5, &0x0121
         bis.b #0x04, &0x0120
     done:
         jmp ."
    ));
    let flags = [5, 6, 7, 8].map(|n| r(&mcu, n));
    assert_eq!(flags, [0x06, 0x0100, 0x0000, 0x0011]);
}

/// A BOR holds the chip in reset for tWAKE-UP-RESET, "Wake-up time from RST
/// or BOR event to active mode", SLASE59F table 5-3.
#[test]
fn a_bor_holds_the_chip_in_reset_for_twake_up_reset() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov &0x015e, r5
         cmp #2, r5
         jne done
         mov.b #0xa5, &0x0121
         bis.b #0x04, &0x0120
     done:
         jmp ."
    );
    let mut mcu = load(config(), elf);
    mcu.run(1_000).unwrap();
    assert_eq!(r(&mcu, 5), 0);
    mcu.run(200).unwrap();
    assert_eq!(r(&mcu, 5), 0x06);
}

/// PMMSWPOR triggers a POR, SLAU445I section 2.3.1, which SYSRSTIV gives as
/// 14h and PMMIFG as PMMPORIFG. A POR keeps LOCKLPM5, which only a BOR sets,
/// figure 2-9.
#[test]
fn pmmswpor_resets_the_chip_with_a_por() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov &0x012a, r6
         mov &0x015e, r5
         mov &0x0130, r8
         cmp #2, r5
         jne done
         bic #1, &0x0130
         mov.b #0xa5, &0x0121
         bis.b #0x08, &0x0120
     done:
         jmp ."
    ));
    assert_eq!([5, 6, 8].map(|n| r(&mcu, n)), [0x14, 0x0400, 0x0010]);
}

/// "Word access to PMMCTL0 with a wrong password causes a PUC", SLAU445I
/// section 2.3, which SYSRSTIV gives as 20h, SLASE59F table 6-9.
#[test]
fn a_word_with_a_wrong_password_to_pmmctl0_causes_a_puc() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov &0x015e, r5
         cmp #2, r5
         jne done
         mov #0x0040, &0x0120
     done:
         jmp ."
    ));
    assert_eq!(r(&mcu, 5), 0x20);
}

/// "Write access is disabled by writing a wrong password in byte mode to the
/// PMMCTL0 upper byte", which is no violation, and "Write access to a register
/// other than PMMCTL0 while write access is not enabled causes a PUC",
/// SLAU445I section 2.3. A PUC keeps the backup memory, SLAU445I section 7.1.
#[test]
fn a_write_to_a_locked_pmm_register_causes_a_puc() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov &0x015e, r5
         cmp #2, r5
         jne done
         mov.b #0xa5, &0x0121
         mov.b #0x00, &0x0121
         mov #0x1234, &0x0660
         mov #0, &0x012a
     done:
         mov &0x0660, r9
         jmp ."
    ));
    assert_eq!([5, 9].map(|n| r(&mcu, n)), [0x20, 0x1234]);
}

/// An instruction fetched from the peripherals' addresses causes a PUC,
/// SLAU445I section 1.2, which SYSRSTIV gives as 1Eh, SLASE59F table 6-9.
#[test]
fn a_fetch_from_the_peripherals_causes_a_puc() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov &0x015e, r5
         cmp #2, r5
         jne done
         br #0x0200
     done:
         jmp ."
    ));
    assert_eq!(r(&mcu, 5), 0x1E);
}

/// A PUC keeps the flags that SYSRSTIV has yet to give, which it gives
/// highest first: the brownout, 02h, before the fetch, 1Eh. SLAU445I section
/// 1.3.7, SLASE59F table 6-9. It keeps LOCKLPM5 too, which only a BOR sets,
/// SLAU445I figure 2-9.
#[test]
fn a_puc_keeps_the_flags_that_sysrstiv_has_yet_to_give() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "bit #1, &0x0130
         jz again
         bic #1, &0x0130
         br #0x0200
     again:
         mov &0x015e, r5
         mov &0x015e, r6
         mov &0x015e, r7
         jmp ."
    ));
    assert_eq!([5, 6, 7].map(|n| r(&mcu, n)), [0x02, 0x1E, 0x00]);
}

// ---- PMM ----

/// LOCKLPM5 is set after power-on, which holds the pins, and firmware
/// clears it without the PMM's password. SLAU445I section 2.3 and figure
/// 2-9, SLASE59F section 6.10.3.
#[test]
fn firmware_clears_locklpm5_to_unlock_the_pins() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov &0x0130, r5
         bic #1, &0x0130
         mov &0x0130, r6
         jmp ."
    ));
    assert_eq!([5, 6].map(|n| r(&mcu, n)), [0x0011, 0x0010]);
}

/// PMMCTL0 reads 9640h after reset, PMMCTL1 9600h. SLAU445I table 2-1.
#[test]
fn the_pmm_s_registers_read_their_reset_values() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov &0x0120, r5
         mov &0x0122, r6
         mov &0x012a, r7
         jmp ."
    ));
    assert_eq!([5, 6, 7].map(|n| r(&mcu, n)), [0x9640, 0x9600, 0x0000]);
}

/// "Regulator is turned off when going to LPM3 or LPM4. System enters LPM3.5
/// or LPM4.5", SLAU445I table 2-2, which have no model.
#[test]
fn entering_lpmx_5_faults() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov.b #0xa5, &0x0121
         bis.b #0x10, &0x0120
         bis #0xf0, sr
         jmp ."
    );
    let what = "LPM3.5 and LPM4.5";
    assert_eq!(fault(elf), named("PMM", PeripheralFault::Unmodelled { what }));
}

// ---- SFR, SYS and BAKMEM ----

/// SFRIFG1 is 0082h after reset, JMBOUTIFG and OFIFG set, and SFRRPCR 001Ch.
/// SLAU445I table 1-8.
#[test]
fn the_sfrs_read_their_reset_values() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov &0x0100, r5
         mov &0x0102, r6
         mov &0x0104, r7
         jmp ."
    ));
    assert_eq!([5, 6, 7].map(|n| r(&mcu, n)), [0x0000, 0x0082, 0x001C]);
}

/// JMBOUTIFG is set when a debugger has read the outgoing messages,
/// SLAU445I section 1.10.4, and the JTAG mailbox has no debugger: firmware
/// that sets it faults.
#[test]
fn setting_jmboutifg_in_firmware_faults() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "bic.b #0x80, &0x0102
         bis.b #0x80, &0x0102
         jmp ."
    );
    let what = "JMBINIFG or JMBOUTIFG set by firmware, as the JTAG mailbox has no debugger";
    assert_eq!(fault(elf), named("SFR", PeripheralFault::Unmodelled { what }));
}

/// SYSCFG0 reads 9603h after reset, PFWP and DFWP set, and a word with its
/// password 0A5h writes the bits. SLAU445I section 1.16.2.1.
#[test]
fn syscfg0_takes_its_bits_with_its_password() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov &0x0160, r5
         mov #0xa502, &0x0160
         mov &0x0160, r6
         jmp ."
    ));
    assert_eq!([5, 6].map(|n| r(&mcu, n)), [0x9603, 0x9602]);
}

/// "The password must be written with the FRAM protection bits in a word in
/// a single operation", SLAU445I table 1-29, note 2: what else happens is
/// not said.
#[test]
fn a_write_to_syscfg0_without_its_password_faults() {
    let elf = msp430_asm!(cpu = "msp430x", base = "0xc400", "mov #0x9600, &0x0160\n jmp .");
    let what = "a write to SYSCFG0 without its password in the same word";
    assert_eq!(fault(elf), named("SYS", PeripheralFault::Undefined { what }));
}

/// The backup memory's words are "Undefined" after reset, SLAU445I table
/// 7-1.
#[test]
fn a_read_of_backup_memory_that_nothing_has_written_faults() {
    let elf = msp430_asm!(cpu = "msp430x", base = "0xc400", "mov &0x0660, r5\n jmp .");
    let ComponentFault::Peripheral { peripheral, fault } = fault(elf) else { panic!("no fault") };
    assert_eq!(peripheral, "BAKMEM");
    assert!(matches!(fault, PeripheralFault::Undefined { .. }), "{fault:?}");
}
