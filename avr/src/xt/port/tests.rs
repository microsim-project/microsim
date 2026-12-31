//! The ports at the pins of an ATtiny1614. Section numbers are DS40002204A's.

use microsim_asm::avr_asm;
use microsim_core::ComponentFault;
use microsim_core::finding::FindingKind;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, Level};

use crate::xt::testing::{Bench, assert_fault, config};

/// PORTA's registers. Table 7-1.
const DIR: u32 = 0x0400;
const OUT: u32 = 0x0404;
const IN: u32 = 0x0408;
const INTFLAGS: u32 = 0x0409;
const PINCTRL: u32 = 0x0410;

const IDLE: &[u8] = avr_asm!(mcu = "attiny1614", "rjmp .-2");

/// A chip that never idles, with PINnCTRL of the pins 1 and 2, which are low,
/// at `pinctrl`.
fn sensing(pinctrl: u8) -> Bench {
    let mut mcu = Bench::new(avr_asm!(mcu = "attiny1614", "loop: sts 0x3800, r0\n rjmp loop"));
    mcu.pin("PA1", Drive::Low);
    mcu.pin("PA2", Drive::Low);
    mcu.run_for(20);
    mcu.put(PINCTRL + 1, pinctrl).unwrap();
    mcu.put(PINCTRL + 2, pinctrl).unwrap();
    mcu.run_for(20);
    mcu
}

/// The flags of PORTA once `mcu` has run for `cycles`, which clears them.
fn flags(mcu: &mut Bench, cycles: u64) -> u8 {
    mcu.run_for(cycles);
    let flags = mcu.get(INTFLAGS);
    mcu.put(INTFLAGS, 0xFF).unwrap();
    flags
}

/// Figure 16-1: a pin goes through a synchroniser of two flip-flops. OUT runs
/// in cycle n and changes the pin at its end, and the third IN after it is the
/// first to read that.
///
/// Microchip's simulator reads it with the fourth only. No hardware has settled
/// it yet.
#[test]
fn in_reads_a_pin_three_cycles_after_out_wrote_it() {
    let mut mcu = Bench::new(avr_asm!(
        mcu = "attiny1614",
        "ldi r16, 2\n out VPORTA_DIR, r16\n nop\n nop\n nop\n nop\n out VPORTA_OUT, r16\n\
         in r20, VPORTA_IN\n in r21, VPORTA_IN\n in r22, VPORTA_IN\n in r23, VPORTA_IN\n rjmp .-2"
    ));
    mcu.halt();
    assert_eq!([20, 21, 22, 23].map(|register| mcu.r(register) & 2), [0, 0, 2, 2]);
}

/// Section 16.5: DIRSET, DIRCLR and DIRTGL, and the same for OUT, change the
/// bits that are written as 1, and all four read as the register.
#[test]
fn the_set_clear_and_toggle_registers_change_the_bits_written_as_1() {
    let mut mcu = Bench::new(IDLE);
    for base in [DIR, OUT] {
        mcu.put(base, 0b1010_0000).unwrap();
        mcu.put(base + 1, 0b0001_0000).unwrap();
        mcu.put(base + 2, 0b1000_0000).unwrap();
        mcu.put(base + 3, 0b0011_0000).unwrap();
        for offset in 0..4 {
            assert_eq!(mcu.get(base + offset), 0b0000_0000);
        }
        mcu.put(base + 3, 0b0100_0000).unwrap();
        assert_eq!(mcu.get(base), 0b0100_0000);
    }
}

/// Section 16.5.9: "Writing a '1' to bit n in this bit field will toggle the
/// corresponding bit in PORTx.OUT." SBI does it for one bit alone.
#[test]
fn a_write_of_in_toggles_out() {
    let mut mcu = Bench::new(avr_asm!(
        mcu = "attiny1614",
        "ldi r16, 0x82\n out VPORTA_OUT, r16\n ldi r16, 0x42\n out VPORTA_IN, r16\n\
         sbi VPORTA_IN, 3\n cbi VPORTA_IN, 6\n in r20, VPORTA_OUT\n rjmp .-2"
    ));
    mcu.halt();
    assert_eq!(mcu.r(20), 0b1100_1000);
}

/// Section 16.3.2: DIR makes a pin an output that OUT drives. Section 16.5.11:
/// the pull-up is on for an input with PULLUPEN alone, and INVEN inverts both
/// ways.
#[test]
fn a_pin_drives_as_its_registers_say() {
    let mut mcu = Bench::new(IDLE);
    assert_eq!(mcu.level("PA3"), Level::Floating);
    let set = |mcu: &mut Bench, addr, value| {
        mcu.put(addr, value).unwrap();
        mcu.run_to(mcu.cycles() + 10);
        (mcu.level("PA3"), mcu.get(IN) & 8)
    };
    assert_eq!(set(&mut mcu, PINCTRL + 3, 0x08), (Level::High, 8));
    assert_eq!(set(&mut mcu, DIR, 8), (Level::Low, 0));
    assert_eq!(set(&mut mcu, OUT, 8), (Level::High, 8));
    assert_eq!(set(&mut mcu, PINCTRL + 3, 0x80), (Level::Low, 8));
    assert_eq!(set(&mut mcu, OUT, 0), (Level::High, 0));
}

/// Section 16.5.11: what each setting of ISC takes of a rise and a fall.
#[test]
fn the_input_sense_selects_the_edges_that_set_the_flag() {
    for (isc, rise, fall) in [(0, 0, 0), (1, 2, 2), (2, 2, 0), (3, 0, 2), (4, 0, 0)] {
        let mut mcu = sensing(isc);
        assert_eq!(flags(&mut mcu, 10), 0, "ISC {isc}");
        mcu.pin("PA1", Drive::High);
        assert_eq!(flags(&mut mcu, 10), rise, "ISC {isc}");
        mcu.pin("PA1", Drive::Low);
        assert_eq!(flags(&mut mcu, 10), fall, "ISC {isc}");
    }
}

/// Section 16.5.11: ISC = 5 senses the low level, and its flag comes back while
/// the pin stays low.
#[test]
fn the_level_sense_sets_its_flag_while_the_pin_is_low() {
    let mut mcu = sensing(5);
    assert_eq!(flags(&mut mcu, 0), 0b110);
    assert_eq!(flags(&mut mcu, 10), 0b110);
    mcu.pin("PA1", Drive::High);
    mcu.run_for(10);
    flags(&mut mcu, 0);
    assert_eq!(flags(&mut mcu, 10), 0b100);
}

/// Section 16.5.11: ISC = 6 and 7 are reserved.
#[test]
fn a_reserved_input_sense_faults() {
    let mut mcu = Bench::new(IDLE);
    assert_fault(&mcu.put(PINCTRL + 1, 6).unwrap_err(), "PORTA", "reserved input sense");
}

/// Section 16.5.9: "If the digital input buffer is disabled, the input is not
/// sampled, and the bit value will not change."
#[test]
fn a_disabled_input_keeps_its_bit_of_in() {
    let mut mcu = sensing(0);
    mcu.pin("PA1", Drive::High);
    mcu.run_for(10);
    mcu.put(PINCTRL + 1, 4).unwrap();
    mcu.pin("PA1", Drive::Low);
    mcu.run_for(10);
    assert_eq!(mcu.get(IN) & 2, 2);
    mcu.put(PINCTRL + 1, 0).unwrap();
    mcu.run_for(10);
    assert_eq!(mcu.get(IN) & 2, 0);
}

/// Section 16.3.2.2: "Toggling the INVEN bit causes an edge on the pin", which
/// is "seen by interrupts".
#[test]
fn inverting_a_pin_is_an_edge_of_it() {
    let mut mcu = sensing(2);
    mcu.put(PINCTRL + 1, 0x82).unwrap();
    assert_eq!(flags(&mut mcu, 10), 0b010);
}

/// Table 16-3: without a clock edge in it, a pulse sets the flag of a fully
/// asynchronous pin, such as PA2 (table 5-1 note 2), and may not set that of
/// another.
#[test]
fn a_pulse_shorter_than_a_cycle_is_seen_by_the_asynchronous_pins() {
    let pulse = |mcu: &mut Bench, pin: &str| {
        let start = mcu.time_of_cycle(mcu.cycles() + 10) + Time::from_ns(50);
        mcu.pin_from(pin, Drive::High, start);
        mcu.pin_from(pin, Drive::Low, start + Time::from_ns(100));
    };
    let mut mcu = sensing(2);
    pulse(&mut mcu, "PA2");
    assert_eq!(flags(&mut mcu, 20), 0b100);
    let mut mcu = sensing(2);
    pulse(&mut mcu, "PA1");
    let ComponentFault::Finding { kind, .. } = mcu.fault() else { panic!("not a finding") };
    assert_eq!(kind, FindingKind::PulseDuration);
}

/// Table 16-3: "No new interrupt for three CLK_PER cycles" after the previous
/// one.
#[test]
fn a_second_edge_within_three_cycles_sets_no_flag() {
    for (gap, expected) in [(3, 0), (4, 2)] {
        let mut mcu = sensing(1);
        let edge = mcu.cycles() + 10;
        mcu.pin_at("PA1", Drive::High, edge);
        mcu.pin_at("PA1", Drive::Low, edge + gap);
        // Another chip in the same state finds when the first flag comes.
        let first = (1..).find(|&after| {
            mcu.run_to(edge + after);
            mcu.get(INTFLAGS) != 0
        });
        assert!(first.is_some_and(|after| after <= 5));
        mcu.put(INTFLAGS, 0xFF).unwrap();
        assert_eq!(flags(&mut mcu, 10), expected, "{gap} cycles");
    }
}

/// A pin that floats reads as noise, which counts if something on the board is
/// on it. Of the pins that nothing is connected to, no program asks.
#[test]
fn a_floating_pin_with_something_on_it_is_a_finding() {
    let program = avr_asm!(mcu = "attiny1614", "nop\n nop\n nop\n in r16, VPORTA_IN\n rjmp .-2");
    Bench::new(program).halt();
    let mut mcu = Bench::new(program);
    mcu.pin("PA4", Drive::HighZ);
    let ComponentFault::Finding { kind, .. } = mcu.fault() else { panic!("not a finding") };
    assert_eq!(kind, FindingKind::FloatingInput);
}

// ---- sleep ----

/// A chip in standby with the PINnCTRL of r0 for PA1, which is low. The handler
/// sets PB0, and PB1 is set after SLEEP.
fn asleep(pinctrl: u8) -> Bench {
    let mut mcu = Bench::new(avr_asm!(
        mcu = "attiny1614",
        "
            jmp start
            .org 12
            jmp handler
            .org 0x80
        start:
            sts PORTA_PIN1CTRL, r0
            ldi r16, 3
            out VPORTB_DIR, r16
            sts SLPCTRL_CTRLA, r16
            sei
            sleep
            sbi VPORTB_OUT, 1
            rjmp .-2
        handler:
            sbi VPORTB_OUT, 0
            sts PORTA_PIN1CTRL, r1
            ldi r16, 0xFF
            out VPORTA_INTFLAGS, r16
            reti
        "
    ));
    let id = mcu.id;
    mcu.sim.get_mut(id).cpu.cpu.r[0] = pinctrl;
    mcu.pin("PA1", Drive::Low);
    mcu.run_to(500);
    assert!(mcu.sleeps());
    mcu
}

/// Table 16-3: with CLK_PER stopped, a partially asynchronous pin wakes the
/// chip "Only from BOTHEDGES or LEVEL".
#[test]
fn a_partially_asynchronous_pin_wakes_the_chip_for_both_edges_but_not_for_one() {
    let mut mcu = asleep(1);
    mcu.pin("PA1", Drive::High);
    mcu.run_for(500);
    assert_eq!((mcu.level("PB0"), mcu.level("PB1")), (Level::High, Level::High));
    let mut mcu = asleep(2);
    mcu.pin("PA1", Drive::High);
    mcu.run_for(500);
    assert!(mcu.sleeps());
}

/// Table 16-3 note 1: "If the level disappears, the MCU can wake up without any
/// interrupt generated." The oscillator takes 8 us to start.
#[test]
fn a_level_that_disappears_wakes_the_chip_without_an_interrupt() {
    let mut mcu = asleep(1);
    mcu.pin("PA1", Drive::High);
    let after = mcu.now() + Time::from_us(2);
    mcu.pin_from("PA1", Drive::Low, after);
    mcu.run_for(500);
    assert_eq!((mcu.level("PB0"), mcu.level("PB1")), (Level::Low, Level::High));
}

// ---- PA0 ----

/// Section 6.10.4.5: as a pin of the port, PA0's "output driver is disabled for
/// 768 OSC32K cycles after a system Reset", 23.4 ms.
#[test]
fn pa0_as_a_port_pin_drives_only_768_cycles_of_the_slow_oscillator_after_a_reset() {
    let program = avr_asm!(mcu = "attiny1614", "sbi VPORTA_DIR, 0\n rjmp .-2");
    let mut mcu = Bench::with(config().fuse("RSTPINCFG", 0), program);
    assert!(mcu.run_until(Time::from_ms(100)).is_ok());
    assert_eq!(mcu.level("PA0"), Level::Low);
    // 768 cycles of 32768 Hz.
    let off = Time::from_ps(23_437_500_000);
    let after = mcu.changed("PA0");
    assert!(after >= off && after < off + Time::from_us(1), "{after:?}");
}

/// Table 5-1: PA0 is the UPDI pin as shipped, whose pull-up is on (section
/// 33.3.1). DIR and OUT do nothing to it.
#[test]
fn pa0_as_the_updi_pin_is_pulled_up_and_faults_when_it_goes_low() {
    let mut mcu = Bench::new(avr_asm!(mcu = "attiny1614", "sbi VPORTA_DIR, 0\n rjmp .-2"));
    mcu.halt();
    assert_eq!(mcu.level("PA0"), Level::High);
    mcu.pin("PA0", Drive::Low);
    assert_fault(&mcu.fault(), "PORTA", "UPDI");
}
