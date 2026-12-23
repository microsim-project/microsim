//! The device descriptors of the MSP430FR2433 at 1A00h, through firmware.
//! SLAU445I section 1.13, SLASE59F tables 6-21 and 6-22.

use microsim_asm::msp430_asm;
use microsim_core::{ComponentFault, PeripheralFault};

use crate::fr2xx::chip::tests::{MAX_CYCLES, config, fault, load, named, of_u1, r, run};
use crate::fr2xx::tlv::{AdcCalibration, Descriptors, ReferenceCalibration};

/// Whether `fault` is the descriptors' undefined behaviour `what`.
fn undefined(fault: &ComponentFault, what: &'static str) {
    assert_eq!(*fault, named("TLV", PeripheralFault::Undefined { what }));
}

/// The fields that every unit has: an Info length and a CRC length of 06h,
/// the device ID 8240h, the die record's tag 08h and length 0Ah, and the
/// reference and DCO calibration's tag 12h and length 04h. SLASE59F tables
/// 6-21 and 6-22.
#[test]
fn the_fixed_fields_hold_what_slase59f_gives() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov.b &0x1a00, r4
         mov.b &0x1a01, r5
         mov &0x1a04, r6
         mov.b &0x1a05, r7
         mov &0x1a08, r8
         mov &0x1a1e, r9
         jmp ."
    ));
    let read = [4, 5, 6, 7, 8, 9].map(|n| r(&mcu, n));
    assert_eq!(read, [0x06, 0x06, 0x8240, 0x82, 0x0A08, 0x0412]);
}

/// The hardware revision is 10h for revision A and 11h for revisions B and
/// C. SLAZ664S section 5.3.
#[test]
fn the_hardware_revision_is_the_silicon_revision_s() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov.b &0x1a06, r5
         jmp ."
    );
    let revision = |name| {
        let mut mcu = load(config().revision(name).unwrap(), elf);
        mcu.run(MAX_CYCLES).unwrap();
        r(&mcu, 5)
    };
    assert_eq!([revision("A"), revision("C")], [0x10, 0x11]);
}

/// The values per unit are those the chip is built with. The ADC
/// calibration's tag is ADCCAL, 11h, SLAU445I table 1-6, with the length of
/// its four words, SLASE59F table 6-22.
#[test]
fn the_values_per_unit_are_those_the_chip_is_built_with() {
    let unit = Descriptors {
        crc: Some(0x1234),
        firmware_revision: Some(0x21),
        lot_wafer_id: Some(0x5678_9ABC),
        die_x: Some(0x0011),
        die_y: Some(0x0022),
        test_result: Some(0x0033),
        adc: Some(AdcCalibration { gain_factor: 0x8001, offset: 0xFFFE, t30: 0x0187, t85: 0x01D0 }),
        reference: Some(ReferenceCalibration { factor: 0x7FF0, dco_16mhz: 0x00F5 }),
    };
    let mut mcu = load(
        config().descriptors(unit),
        msp430_asm!(
            cpu = "msp430x",
            base = "0xc400",
            "mov &0x1a02, r4
             mov.b &0x1a07, r5
             mov &0x1a0a, r6
             mov &0x1a0c, r7
             mov &0x1a0e, r8
             mov &0x1a10, r9
             mov &0x1a12, r10
             mov &0x1a14, r11
             mov &0x1a16, r12
             mov &0x1a18, r13
             mov &0x1a1a, r14
             mov &0x1a1c, r15
             mov &0x1a20, r4
             mov &0x1a22, r5
             jmp ."
        ),
    );
    mcu.run(MAX_CYCLES).unwrap();
    let read = [6, 7, 8, 9, 10, 11, 12, 13, 14, 15].map(|n| r(&mcu, n));
    let expected = [0x9ABC, 0x5678, 0x0011, 0x0022, 0x0033, 0x0811, 0x8001, 0xFFFE, 0x0187, 0x01D0];
    assert_eq!(read, expected);
    assert_eq!([r(&mcu, 4), r(&mcu, 5)], [0x7FF0, 0x00F5]);
}

/// The CRC value and the firmware revision are those the chip is built with
/// too.
#[test]
fn the_crc_value_and_firmware_revision_are_those_the_chip_is_built_with() {
    let unit =
        Descriptors { crc: Some(0x1234), firmware_revision: Some(0x21), ..Default::default() };
    let mut mcu = load(
        config().descriptors(unit),
        msp430_asm!(
            cpu = "msp430x",
            base = "0xc400",
            "mov &0x1a02, r4
             mov.b &0x1a07, r5
             jmp ."
        ),
    );
    mcu.run(MAX_CYCLES).unwrap();
    assert_eq!([r(&mcu, 4), r(&mcu, 5)], [0x1234, 0x21]);
}

/// A value per unit that the chip is not built with holds nothing known.
#[test]
fn a_value_per_unit_the_chip_is_not_built_with_is_undefined() {
    let fault = fault(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov &0x1a16, r5
         jmp ."
    ));
    let what = "a value of the device descriptors that differs from unit to unit, which the chip \
                was built without";
    undefined(&fault, what);
}

/// SLASE59F table 6-22 gives the descriptors up to 1A23h, of the 256 bytes
/// that the Info length gives them, SLAU445I equation 1.
#[test]
fn a_byte_past_the_last_descriptor_is_undefined() {
    let what = "a byte of the device descriptors that SLASE59F table 6-22 does not give";
    let first = msp430_asm!(cpu = "msp430x", base = "0xc400", "mov.b &0x1a24, r5\n jmp .");
    undefined(&fault(first), what);
    let last = msp430_asm!(cpu = "msp430x", base = "0xc400", "mov &0x1afe, r5\n jmp .");
    undefined(&fault(last), what);
}

/// SLASE59F table 6-23 does not say what memory holds the descriptors, nor
/// whether it can be written.
#[test]
fn a_write_to_the_descriptors_is_undefined() {
    let fault = fault(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov.b #0, &0x1a00
         jmp ."
    ));
    undefined(
        &fault,
        "a write to the device descriptors, which SLASE59F does not say can be written",
    );
}

/// The descriptors hold data, and a fetch from them is not modelled.
#[test]
fn a_fetch_from_the_descriptors_faults() {
    let elf = msp430_asm!(cpu = "msp430x", base = "0xc400", "br #0x1a00");
    let fault = of_u1(load(config(), elf).run(MAX_CYCLES).unwrap_err());
    let what = "a fetch from the device descriptors (TLV), which hold data";
    assert_eq!(fault, ComponentFault::Unmodelled { what });
}
