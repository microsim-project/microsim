//! What VREF's registers do. What the references are used for is in the tests
//! of the ADCs, the DACs and the comparators. Section numbers are
//! DS40002204A's.

use microsim_asm::avr_asm;

use crate::xt::testing::{Bench, assert_fault};

const CTRLA: u32 = 0xA0;
const CTRLB: u32 = 0xA1;
const CTRLC: u32 = 0xA2;
const CTRLD: u32 = 0xA3;
const DAC0_CTRLA: u32 = 0x6A0;
const DAC0_DATA: u32 = 0x6A1;

const IDLE: &[u8] = avr_asm!(mcu = "attiny1614", "rjmp .-2");

/// Whether DAC0's output on PA6 has a voltage that somebody knows, as it does
/// once its reference has started.
fn has_started(mcu: &Bench) -> bool {
    mcu.nets().voltage(mcu.pad("PA6").unwrap(), mcu.rails.gnd).is_some()
}

/// Sections 18.5.1 to 18.5.4.
#[test]
fn the_registers_keep_the_bits_that_they_have() {
    let mut mcu = Bench::new(IDLE);
    for (register, value, kept) in
        [(CTRLA, 0xCB, 0x43), (CTRLB, 0xFF, 0x3B), (CTRLC, 0xBC, 0x34), (CTRLD, 0xFA, 0x02)]
    {
        mcu.put(register, value).unwrap();
        assert_eq!(mcu.get(register), kept, "{register:#x}");
    }
}

/// Section 18.5.1: 5 to 7 are reserved.
#[test]
fn a_reserved_voltage_faults() {
    let mut mcu = Bench::new(IDLE);
    for (register, value) in [(CTRLA, 0x50), (CTRLA, 0x05), (CTRLC, 0x60), (CTRLD, 0x07)] {
        let fault = mcu.put(register, value).unwrap_err();
        assert_fault(&fault, "VREF", "a reserved voltage of a reference");
    }
}

/// Section 18.3.1: a reference starts as something requests it, unless
/// CTRLB has it on already. Table 36-22: that takes 25 us, here 84 cycles.
#[test]
fn a_forced_reference_has_started_as_it_is_used() {
    for forced in [0, 1] {
        let mut mcu = Bench::new(IDLE);
        mcu.put(CTRLB, forced).unwrap();
        mcu.run_for(90);
        mcu.put(DAC0_DATA, 1).unwrap();
        mcu.put(DAC0_CTRLA, 0x41).unwrap();
        mcu.run_for(4);
        assert_eq!(has_started(&mcu), forced == 1);
        mcu.run_for(90);
        assert!(has_started(&mcu));
    }
}

/// The datasheet does not say that a reference keeps running as its level
/// changes, so the model has it start again.
#[test]
fn a_reference_starts_again_with_another_level() {
    let mut mcu = Bench::new(IDLE);
    mcu.put(DAC0_DATA, 1).unwrap();
    mcu.put(DAC0_CTRLA, 0x41).unwrap();
    mcu.run_for(90);
    assert!(has_started(&mcu));
    mcu.put(CTRLA, 1).unwrap();
    mcu.run_for(4);
    assert!(!has_started(&mcu));
    mcu.run_for(90);
    assert!(has_started(&mcu));
}
