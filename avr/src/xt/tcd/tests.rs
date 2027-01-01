//! What TCD0 of an ATtiny1614 does with its registers, clocks, pins, events and
//! interrupts. The test bench writes its registers, as the program would.
//! Section numbers are DS40002204A's.
//!
//! The chip runs at 20 MHz here unless a test says otherwise, so that a cycle
//! of CLK_PER is one of CLK_TCD. Its idle program is a loop of two cycles, so
//! the test bench has an access at every second.

use microsim_asm::avr_asm;
use microsim_core::ComponentFault;
use microsim_core::finding::FindingKind;
use microsim_core::sim::net::Drive::{High, Low};
use microsim_core::sim::net::Level;
use microsim_core::sim::{Stop, Time};

use super::*;
use crate::xt::errata::Erratum;
use crate::xt::testing::{Bench, assert_fault, config};

const TCD: u32 = 0xA80;
const CMPACLR: u32 = 0x2A;
const CMPBSET: u32 = 0x2C;
const CMPBCLR: u32 = 0x2E;
const CAPTUREB: u32 = 0x24;

const MCLKCTRLA: u32 = 0x60;
const MCLKCTRLB: u32 = 0x61;
const MCLKSTATUS: u32 = 0x63;
const ASYNCCH0: u32 = 0x182;
const ASYNCUSER0: u32 = 0x192;
/// The user EVOUT0, on PA2, and TCD0's two.
const EVOUT0: u32 = ASYNCUSER0 + 8;
const TCD0_EV: [u32; 2] = [ASYNCUSER0 + 6, ASYNCUSER0 + 7];
const PORTMUX_CTRLA: u32 = 0x200;
const PORTA_DIR: u32 = 0x400;

const CLK_PER: u8 = 3 << 5;
const TWO_RAMP: u8 = 1;
const FOUR_RAMP: u8 = 2;
const DUAL_SLOPE: u8 = 3;
/// WOA and WOB are on their pins, and low when stopped.
const OUTPUTS: u8 = 0b11 << 4;
const RISING: u8 = EDGE | TRIGEI;

const WOA: &str = "PA4";
const WOB: &str = "PA5";
const EVENT: &str = "PA1";

const IDLE: &[u8] = avr_asm!(mcu = "attiny1614", "rjmp .-2");

/// The compare values of a one ramp cycle of 20 counts, with WOA on for 5 and
/// WOB for 6.
const VALUES: [u16; 4] = [2, 7, 13, 19];

fn put(mcu: &mut Bench, register: u32, value: u8) {
    mcu.put(TCD + register, value).unwrap();
}

fn get(mcu: &mut Bench, register: u32) -> u8 {
    mcu.get(TCD + register)
}

fn put16(mcu: &mut Bench, register: u32, value: u16) {
    let [low, high] = value.to_le_bytes();
    put(mcu, register, low);
    put(mcu, register + 1, high);
}

fn get16(mcu: &mut Bench, register: u32) -> u16 {
    u16::from_le_bytes([get(mcu, register), get(mcu, register + 1)])
}

/// Set the compare values.
fn compare(mcu: &mut Bench, values: [u16; 4]) {
    for (register, value) in (CMPASET..).step_by(2).zip(values) {
        put16(mcu, register, value);
    }
}

/// A chip of `config` that runs `program` at 20 MHz, whose TCD0 has the values
/// `values`, its outputs on pins and what `registers` say, and is not on yet.
/// The event of PA1, which is low, is on channel 0.
fn with(config: super::super::chip::Config, program: &[u8], registers: &[(u32, u8)]) -> Bench {
    let mut mcu = Bench::with(config, program);
    mcu.pin(EVENT, Low);
    mcu.put(MCLKCTRLB, 0).unwrap();
    mcu.put(ASYNCCH0, 0x0B).unwrap();
    compare(&mut mcu, VALUES);
    put(&mut mcu, FAULTCTRL, OUTPUTS);
    for &(register, value) in registers {
        put(&mut mcu, register, value);
    }
    mcu.run_for(10);
    mcu
}

fn bench(registers: &[(u32, u8)]) -> Bench {
    with(config(), IDLE, registers)
}

/// Write ENABLE and the rest of `ctrla`, and return the cycle.
fn start(mcu: &mut Bench, ctrla: u8) -> u64 {
    put(mcu, CTRLA, ctrla | ENABLE);
    mcu.cycles()
}

/// The first count of the counter, from [`start`], with neither prescaler.
const STARTS: u64 = 6;

/// When the pin `name` changed since the cycle `start`, in cycles from there.
fn edges(mcu: &Bench, name: &str, start: u64) -> Vec<u64> {
    let edges = mcu.edges(name).into_iter();
    edges.filter_map(|edge| edge.checked_sub(start)).filter(|&edge| edge > 0).collect()
}

/// Run for `time`.
fn pass(mcu: &mut Bench, time: Time) {
    let deadline = mcu.sim.now() + time;
    assert_eq!(mcu.advance_to(deadline), Ok(Stop::Deadline));
}

/// The same as [`edges`], in nanoseconds.
fn nanoseconds(mcu: &Bench, name: &str, start: Time) -> Vec<u64> {
    let history = mcu.nets().history(mcu.pad(name).unwrap());
    let edges = history.iter().filter(|&&(at, _)| at > start);
    edges.map(|&(at, _)| (at - start).as_ps() / 1000).collect()
}

#[track_caller]
fn assert_erratum(fault: &ComponentFault, text: &str) {
    let ComponentFault::Finding { kind, by, .. } = fault else { panic!("not a finding: {fault}") };
    assert_eq!(*kind, FindingKind::Erratum);
    assert!(by.contains(text), "{by}");
}

#[track_caller]
fn assert_busy(result: Result<(), ComponentFault>) {
    let fault = result.unwrap_err();
    let ComponentFault::Finding { kind, .. } = fault else { panic!("not a finding: {fault}") };
    assert_eq!(kind, FindingKind::Busy);
}

// ---- registers ----

/// Section 22.5: the bits that each has, before the TCD is on.
#[test]
fn the_registers_hold_their_bits() {
    let mut mcu = Bench::new(IDLE);
    for (register, bits) in [
        (CTRLB, 0x03),
        (CTRLC, 0xCB),
        (CTRLD, 0xFF),
        (EVCTRLA, 0x15),
        (EVCTRLB, 0x15),
        (INTCTRL, 0x0D),
        (FAULTCTRL, 0xFF),
        (DLYCTRL, 0x3C),
        (DLYVAL, 0xFF),
        (DITCTRL, 0x03),
        (DITVAL, 0x0F),
        (DBGCTRL, 0x05),
        (CTRLE, 0),
        (INTFLAGS, 0),
        (CAPTUREA, 0),
        // Read-only but for PWMACTx, which a one clears.
        (STATUS, ENRDY | CMDRDY),
    ] {
        let value = match register {
            EVCTRLA | EVCTRLB => 0x3F,
            DLYCTRL => 0xFC,
            _ => 0xFF,
        };
        put(&mut mcu, register, value);
        assert_eq!(get(&mut mcu, register), bits, "{register:#x}");
    }
    put(&mut mcu, CTRLA, 0x76);
    assert_eq!(get(&mut mcu, CTRLA), 0x76);
    put16(&mut mcu, CMPBCLR, 0xFFFF);
    assert_eq!(get16(&mut mcu, CMPBCLR), 0xFFF);
}

/// Sections 22.5.1, 22.5.6, 22.5.11 and 22.5.14.
#[test]
fn a_reserved_setting_faults() {
    for (register, value, text) in [
        (CTRLA, 3 << 3, "prescaler"),
        (CTRLA, 1 << 5 | ENABLE, "reserved clock"),
        (CTRLA, 2 << 5 | ENABLE, "EXTCLK"),
        (EVCTRLA, 3 << 6, "event configuration"),
        (EVCTRLB, 3 << 6, "event configuration"),
        (INPUTCTRLA, 11, "input mode"),
        (INPUTCTRLB, 15, "input mode"),
        (DLYCTRL, 3, "delay"),
    ] {
        let fault = bench(&[]).put(TCD + register, value).unwrap_err();
        assert_fault(&fault, "TCD0", text);
    }
}

/// Section 22.3.3.1: "static registers cannot be updated while TCD is enabled",
/// nor can the other bits of CTRLA (section 22.5.1).
#[test]
fn the_static_registers_are_kept_while_it_is_on() {
    let mut mcu = bench(&[]);
    start(&mut mcu, 0);
    mcu.run_for(20);
    for register in
        [CTRLB, CTRLC, CTRLD, EVCTRLA, EVCTRLB, INPUTCTRLA, INPUTCTRLB, FAULTCTRL, CTRLA]
    {
        let before = get(&mut mcu, register);
        put(&mut mcu, register, before ^ 0x02);
        assert_eq!(get(&mut mcu, register), before, "{register:#x}");
    }
    // They change again once it is off.
    put(&mut mcu, CTRLA, 0);
    mcu.run_for(20);
    put(&mut mcu, CTRLD, 0x12);
    assert_eq!(get(&mut mcu, CTRLD), 0x12);
}

// ---- synchronisation ----

/// Section 22.3.3.1: ENRDY is 0 until ENABLE has reached the counter, and
/// ENABLE must not be written before that. Its delay is that of Microchip's
/// simulator.
#[test]
fn enrdy_says_when_enable_is_synchronised() {
    let mut mcu = bench(&[]);
    assert_eq!(get(&mut mcu, STATUS), ENRDY | CMDRDY);
    let start = start(&mut mcu, 0);
    assert_eq!(get(&mut mcu, STATUS), CMDRDY);
    assert_busy(mcu.put(TCD + CTRLA, 0));
    mcu.sim.allow(FindingKind::Busy);
    mcu.run_to(start + STARTS);
    assert_eq!(get(&mut mcu, STATUS), CMDRDY);
    mcu.run_to(start + STARTS + 2);
    assert_eq!(get(&mut mcu, STATUS), ENRDY | CMDRDY);
    assert_eq!(get(&mut mcu, CTRLA), ENABLE);
    // And as it goes off.
    let mut mcu = bench(&[]);
    self::start(&mut mcu, 0);
    mcu.run_for(12);
    put(&mut mcu, CTRLA, 0);
    assert_eq!((get(&mut mcu, STATUS) & ENRDY, get(&mut mcu, CTRLA)), (0, 0));
    assert_busy(mcu.put(TCD + CTRLB, 1));
    mcu.sim.allow(FindingKind::Busy);
    put(&mut mcu, CTRLA, ENABLE);
    assert_eq!((get(&mut mcu, CTRLA), get(&mut mcu, CTRLB)), (0, 0));
    mcu.run_for(8);
    assert_eq!(get(&mut mcu, STATUS) & ENRDY, ENRDY);
}

/// Section 22.3.3.1: SYNC has the counter take the double-buffered registers in
/// at once.
#[test]
fn sync_loads_the_buffered_registers() {
    let mut mcu = bench(&[]);
    let start = start(&mut mcu, 0);
    let zero = start + STARTS;
    mcu.run_to(zero + 20);
    put16(&mut mcu, CMPACLR, 10);
    // Nothing changes without a command.
    mcu.run_to(zero + 40);
    assert_eq!(edges(&mcu, WOA, zero), [2, 7, 22, 27]);
    put(&mut mcu, CTRLE, SYNC);
    assert_eq!(get(&mut mcu, STATUS) & CMDRDY, 0);
    assert_busy(mcu.put(TCD + CMPASET, 2));
    mcu.sim.allow(FindingKind::Busy);
    mcu.run_to(zero + 46);
    assert_eq!(get(&mut mcu, STATUS) & CMDRDY, CMDRDY);
    mcu.run_to(zero + 60);
    assert_eq!(edges(&mcu, WOA, zero), [2, 7, 22, 27, 42, 50]);
}

/// Section 22.5.5: SYNCEOC does so at the end of the TCD cycle.
#[test]
fn synceoc_loads_them_at_the_end_of_the_cycle() {
    let mut mcu = bench(&[]);
    let zero = start(&mut mcu, 0) + STARTS;
    mcu.run_to(zero + 20);
    put16(&mut mcu, CMPACLR, 10);
    put(&mut mcu, CTRLE, SYNCEOC);
    mcu.run_to(zero + 40);
    assert_eq!(get(&mut mcu, STATUS) & CMDRDY, 0);
    mcu.run_to(zero + 42);
    assert_eq!(get(&mut mcu, STATUS) & CMDRDY, CMDRDY);
    mcu.run_to(zero + 60);
    assert_eq!(edges(&mcu, WOA, zero), [2, 7, 22, 27, 42, 50]);
}

/// Section 22.5.3: with AUPDATE a write of CMPBCLRH does what SYNCEOC does. On
/// silicon revision A it does not (DS80000886C section 2.9.2).
#[test]
fn aupdate_loads_them_after_cmpbclr() {
    let mut mcu = bench(&[(CTRLC, AUPDATE)]);
    let zero = start(&mut mcu, 0) + STARTS;
    mcu.run_to(zero + 10);
    put16(&mut mcu, CMPACLR, 10);
    assert_eq!(get(&mut mcu, STATUS) & CMDRDY, CMDRDY);
    put16(&mut mcu, CMPBCLR, 24);
    assert_eq!(get(&mut mcu, STATUS) & CMDRDY, 0);
    mcu.run_to(zero + 50);
    assert_eq!(edges(&mcu, WOA, zero), [2, 7, 22, 30, 47]);

    let mut mcu = with(config().revision("A").unwrap(), IDLE, &[(CTRLC, AUPDATE)]);
    start(&mut mcu, 0);
    mcu.run_for(20);
    put(&mut mcu, CMPBCLR, 24);
    assert_erratum(&mcu.put(TCD + CMPBCLR_HIGH, 0).unwrap_err(), "AUPDATE");
}

/// Section 22.5.3: with FIFTY a value is written to both registers of a kind.
#[test]
fn fifty_writes_both_compare_registers() {
    let mut mcu = bench(&[(CTRLC, FIFTY)]);
    put16(&mut mcu, CMPBSET, 0x123);
    put16(&mut mcu, CMPBCLR, 0x456);
    assert_eq!((get16(&mut mcu, CMPASET), get16(&mut mcu, CMPACLR)), (0x123, 0x456));
    put16(&mut mcu, CMPASET, 0x12);
    assert_eq!(get16(&mut mcu, CMPBSET), 0x123);
}

/// Section 22.5.5: RESTART starts the counter anew.
#[test]
fn restart_starts_the_counter_anew() {
    let mut mcu = bench(&[]);
    let zero = start(&mut mcu, 0) + STARTS;
    mcu.run_to(zero + 12);
    put(&mut mcu, CTRLE, RESTART);
    mcu.run_to(zero + 20);
    // It is at 0 again 4 cycles after the write, which takes WOB off.
    assert_eq!(edges(&mcu, WOA, zero), [2, 7, 18]);
    assert_eq!(edges(&mcu, WOB, zero), [13, 16]);
}

/// Section 22.3.3.3: "the TCD will automatically be disabled at the end of the
/// TCD cycle".
#[test]
fn diseoc_disables_it_at_the_end_of_the_cycle() {
    let mut mcu = bench(&[]);
    let zero = start(&mut mcu, 0) + STARTS;
    mcu.run_to(zero + 22);
    put(&mut mcu, CTRLE, DISEOC);
    mcu.run_to(zero + 38);
    assert_eq!((get(&mut mcu, CTRLA), get(&mut mcu, STATUS) & ENRDY), (ENABLE, 0));
    mcu.run_to(zero + 80);
    assert_eq!((get(&mut mcu, CTRLA), get(&mut mcu, STATUS) & ENRDY), (0, ENRDY));
    assert_eq!(edges(&mcu, WOB, zero), [13, 19, 33, 39]);
}

/// Section 22.3.3.3: ENABLE "disables the TCD instantly when synchronized".
#[test]
fn a_disabled_tcd_stops_within_the_cycle() {
    let mut mcu = bench(&[]);
    let zero = start(&mut mcu, 0) + STARTS;
    mcu.run_to(zero + 10);
    put(&mut mcu, CTRLA, 0);
    mcu.run_to(zero + 60);
    assert_eq!(edges(&mcu, WOA, zero), [2, 7]);
    assert_eq!(edges(&mcu, WOB, zero), [13, 14]);
    // Commands do nothing now.
    put(&mut mcu, CTRLE, RESTART);
    assert_eq!(get(&mut mcu, STATUS) & CMDRDY, CMDRDY);
}

// ---- clocks ----

/// Section 22.3.2: the counter runs from OSC20M whatever CLK_PER is, or from
/// CLK_PER, each divided.
#[test]
fn the_clock_is_osc20m_or_clk_per() {
    // CLK_PER has 300 ns here.
    for (ctrla, tick) in [
        (0, 50),
        (1 << 1, 100),
        (2 << 1, 200),
        (3 << 1, 400),
        (1 << 3, 200),
        (2 << 3, 1600),
        (1 << 3 | 1 << 1, 400),
        (CLK_PER, 300),
        (CLK_PER | 1 << 1, 600),
    ] {
        let mut mcu = bench(&[]);
        mcu.put(MCLKCTRLB, 8 << 1 | 1).unwrap();
        mcu.run_for(10);
        let start = start(&mut mcu, ctrla);
        let start = mcu.time_of_cycle(start);
        mcu.run_for(3000);
        let edges = nanoseconds(&mcu, WOA, start);
        assert_eq!((edges[1] - edges[0], edges[2] - edges[0]), (5 * tick, 20 * tick), "{ctrla:#x}");
        let edges = nanoseconds(&mcu, WOB, start);
        assert_eq!((edges[1] - edges[0], edges[2] - edges[0]), (6 * tick, 20 * tick), "{ctrla:#x}");
    }
}

/// Section 22.3.3.1: with a slower CLK_PER the flags follow the counter by two
/// of its edges.
#[test]
fn the_flags_follow_at_the_second_edge_of_clk_per() {
    let mut mcu = bench(&[]);
    mcu.put(MCLKCTRLB, 8 << 1 | 1).unwrap();
    mcu.run_for(10);
    let start = start(&mut mcu, 0);
    // The counter starts after 300 ns, the first of the 300 ns cycles, and the
    // TCD cycle ends 1000 ns later. The edges after that are the fifth and the
    // sixth.
    mcu.run_to(start + 4);
    assert_eq!(get(&mut mcu, INTFLAGS), 0);
    mcu.run_to(start + 6);
    assert_eq!(get(&mut mcu, INTFLAGS), OVF);
}

/// Section 10.3.1: a clock source is on while a peripheral requests it, and
/// section 10.2.1: CLK_TCD "will be requested when the TCD is enabled". Section
/// 10.5.4: OSC20MS says that it is stable.
#[test]
fn osc20m_starts_for_the_tcd() {
    let mut mcu = bench(&[]);
    mcu.put(MCLKCTRLA, 1).unwrap();
    pass(&mut mcu, Time::from_ms(2));
    assert_eq!(mcu.get(MCLKSTATUS), 1 << 5);
    let at = mcu.cycles();
    let enabled = mcu.time_of_cycle(at);
    start(&mut mcu, 0);
    pass(&mut mcu, Time::from_ms(1));
    assert_eq!(mcu.get(MCLKSTATUS), 1 << 5 | 1 << 4);
    let edges = nanoseconds(&mcu, WOA, enabled);
    // tSTART(OSC20M) is typically 8 us, and six cycles are 300 ns.
    assert_eq!(edges[..3], [8_000 + 300 + 2 * 50, 8_000 + 300 + 7 * 50, 8_000 + 300 + 22 * 50]);
    put(&mut mcu, CTRLA, 0);
    pass(&mut mcu, Time::from_ms(1));
    assert_eq!(mcu.get(MCLKSTATUS), 1 << 5);
}

/// Section 10.3.1: OSC20M goes on for the TCD as the main clock switches.
#[test]
fn the_tcd_keeps_osc20m_on() {
    let mut mcu = bench(&[]);
    start(&mut mcu, 0);
    mcu.put(MCLKCTRLA, 1).unwrap();
    pass(&mut mcu, Time::from_ms(2));
    assert_eq!(mcu.get(MCLKSTATUS), 1 << 5 | 1 << 4);
    let edges = nanoseconds(&mcu, WOA, mcu.sim.now() - Time::from_us(100));
    assert!(edges.windows(3).all(|edges| edges[2] - edges[0] == 1000));
    assert!(edges.len() >= 199, "{}", edges.len());
}

// ---- interrupts ----

/// Table 22-10: OVF as a TCD cycle finishes, and the flag is cleared with a
/// one.
#[test]
fn ovf_is_set_at_the_end_of_each_cycle() {
    let mut mcu = bench(&[]);
    let zero = start(&mut mcu, 0) + STARTS;
    mcu.run_to(zero + 20);
    assert_eq!(get(&mut mcu, INTFLAGS), 0);
    mcu.run_to(zero + 22);
    assert_eq!(get(&mut mcu, INTFLAGS), OVF);
    put(&mut mcu, INTFLAGS, OVF);
    assert_eq!(get(&mut mcu, INTFLAGS), 0);
    mcu.run_to(zero + 42);
    assert_eq!(get(&mut mcu, INTFLAGS), OVF);
}

/// Table 13-1: vectors 15 and 16.
#[test]
fn both_interrupts_have_a_vector() {
    let program = avr_asm!(
        mcu = "attiny1614",
        "rjmp start\n .org 0x3C\n rjmp ovf\n .org 0x40\n rjmp trig
        ovf: inc r20\n ldi r16, 1\n sts 0xA8D, r16\n reti
        trig: inc r21\n ldi r16, 0x0C\n sts 0xA8D, r16\n reti
        start: clr r20\n clr r21\n sei\n rjmp .-2"
    );
    let registers = [(EVCTRLA, RISING), (INTCTRL, OVF | TRIGA)];
    let mut mcu = with(config(), program, &registers);
    mcu.put(TCD0_EV[0], 3).unwrap();
    compare(&mut mcu, [20, 40, 60, 99]);
    let zero = start(&mut mcu, 0) + STARTS;
    mcu.pin_at(EVENT, High, zero + 150);
    mcu.run_to(zero + 450);
    assert_eq!((mcu.r(20), mcu.r(21)), (4, 1));
}

/// Section 22.5.10: PWMACTx tells that the output toggled since it was cleared.
#[test]
fn pwmact_tells_that_an_output_changed() {
    let mut mcu = bench(&[]);
    let zero = start(&mut mcu, 0) + STARTS;
    mcu.run_to(zero + 2);
    assert_eq!(get(&mut mcu, STATUS) & PWMACT, 0);
    mcu.run_to(zero + 4);
    assert_eq!(get(&mut mcu, STATUS) & PWMACT, PWMACTA);
    mcu.run_to(zero + 16);
    assert_eq!(get(&mut mcu, STATUS) & PWMACT, PWMACT);
    put(&mut mcu, STATUS, PWMACT);
    assert_eq!(get(&mut mcu, STATUS) & PWMACT, 0);
}

// ---- outputs ----

/// Section 22.5.13: CMPxEN has each output on its pin, and before the TCD is on
/// it is CMPx.
#[test]
fn faultctrl_has_the_outputs_on_pins() {
    let mut mcu = Bench::new(IDLE);
    compare(&mut mcu, VALUES);
    assert_eq!([mcu.level(WOA), mcu.level(WOB)], [Level::Floating; 2]);
    put(&mut mcu, FAULTCTRL, 1 << 4 | 1);
    mcu.run_for(1);
    assert_eq!([mcu.level(WOA), mcu.level(WOB)], [Level::High, Level::Floating]);
    put(&mut mcu, FAULTCTRL, OUTPUTS | 0b10);
    mcu.run_for(1);
    assert_eq!([mcu.level(WOA), mcu.level(WOB)], [Level::Low, Level::High]);
}

/// Section 22.5.13: "the content is kept but during the reset sequence loaded
/// from the TCD Configuration Fuse".
#[test]
fn faultctrl_starts_from_its_fuse() {
    let mut mcu = Bench::with(config().fuse("TCD0CFG", 0x32), IDLE);
    mcu.run_for(1);
    assert_eq!(get(&mut mcu, FAULTCTRL), 0x32);
    assert_eq!([mcu.level(WOA), mcu.level(WOB)], [Level::Low, Level::High]);
    put(&mut mcu, FAULTCTRL, 0);
    // SWRE.
    mcu.put(0x41, 1).unwrap();
    mcu.run_for(10);
    assert_eq!(get(&mut mcu, FAULTCTRL), 0x32);
    assert_eq!([mcu.level(WOA), mcu.level(WOB)], [Level::Low, Level::High]);
}

/// Table 22-11.
#[test]
fn faultctrl_is_protected() {
    let mut mcu = Bench::new(avr_asm!(
        mcu = "attiny1614",
        "ldi r16, 0x31\n sts 0xA92, r16\n lds r20, 0xA92
        ldi r17, 0xD8\n out 0x34, r17\n sts 0xA92, r16\n lds r21, 0xA92\n cli\n rjmp .-2"
    ));
    mcu.halt();
    assert_eq!((mcu.r(20), mcu.r(21)), (0, 0x31));
}

/// Table 22-13: in one ramp mode the values are those of on time A, dead time
/// A, on time B and dead time B, from bit 0 on.
#[test]
fn cmpovr_sets_the_levels_in_one_ramp() {
    // WOA is inverted, and WOB is high throughout.
    let mut mcu = bench(&[(CTRLC, CMPOVR), (CTRLD, 0b1100 << 4 | 0b0010), (FAULTCTRL, 0x33)]);
    let zero = start(&mut mcu, 0) + STARTS;
    mcu.run_to(zero + 40);
    assert_eq!(edges(&mcu, WOA, zero), [2, 7, 22, 27]);
    assert_eq!(mcu.level(WOA), Level::High);
    assert_eq!(edges(&mcu, WOB, zero), []);
    assert_eq!(mcu.level(WOB), Level::High);
}

/// Table 22-12: in two and four ramp mode a bit for each state of the cycle.
#[test]
fn cmpovr_sets_the_levels_in_two_and_four_ramps() {
    for (ctrlb, values, states) in [
        // The ends of the four states.
        (TWO_RAMP, [2, 7, 3, 11], [2, 7, 11, 19]),
        (FOUR_RAMP, [2, 4, 3, 5], [2, 7, 11, 17]),
    ] {
        let period = if ctrlb == TWO_RAMP { 20 } else { 18 };
        for state in 0..4 {
            let registers = [(CTRLB, ctrlb), (CTRLC, CMPOVR), (CTRLD, 1 << (4 + state))];
            let mut mcu = bench(&registers);
            compare(&mut mcu, values);
            let zero = start(&mut mcu, 0) + STARTS;
            mcu.run_to(zero + period);
            // Dead time A starts as the last ramp ends.
            let expected = match state {
                0 => vec![2, states[3]],
                state => vec![states[state - 1], states[state]],
            };
            assert_eq!(edges(&mcu, WOB, zero), expected, "{ctrlb} {state}");
            assert_eq!(edges(&mcu, WOA, zero), []);
        }
    }
}

/// The documents do not say what it does there.
#[test]
fn cmpovr_faults_in_dual_slope_mode() {
    let mut mcu = bench(&[(CTRLB, DUAL_SLOPE), (CTRLC, CMPOVR)]);
    assert_fault(&mcu.put(TCD + CTRLA, ENABLE).unwrap_err(), "TCD0", "CMPOVR in dual slope");
}

/// Section 22.3.3.2.4: the waveform on the pins, of 2 x 9 + 1 counts.
#[test]
fn dual_slope_mode_is_on_the_pins() {
    let mut mcu = bench(&[(CTRLB, DUAL_SLOPE)]);
    compare(&mut mcu, [3, 0, 6, 9]);
    let zero = start(&mut mcu, 0) + STARTS;
    mcu.run_to(zero + 38);
    assert_eq!(edges(&mcu, WOA, zero), [6, 12, 25, 31]);
    assert_eq!(edges(&mcu, WOB, zero), [15, 22, 34]);
}

/// Section 28.5.4: a LUT can have WOA and WOB, also without CMPxEN.
#[test]
fn the_ccl_can_have_the_outputs() {
    for (input, expected) in [(0, [2, 7, 22, 27]), (1, [13, 19, 33, 39])] {
        let mut mcu = bench(&[(FAULTCTRL, 0)]);
        // LUT0 passes the input on, to PA4.
        mcu.put(0x1C0 + 6, 0x9 << (4 * input)).unwrap();
        mcu.put(0x1C0 + 8, [0b1010_1010, 0b1100_1100][input]).unwrap();
        mcu.put(0x1C0 + 5, 1 << 3 | 1).unwrap();
        mcu.put(0x1C0, 1).unwrap();
        mcu.run_for(10);
        let zero = start(&mut mcu, 0) + STARTS;
        mcu.run_to(zero + 40);
        assert_eq!(edges(&mcu, WOA, zero), expected);
    }
}

// ---- events ----

/// Section 22.3.3.4.5: PA1 stops WOA through the event system, high or low.
/// Section 22.5.6: EDGE.
#[test]
fn an_input_event_stops_the_outputs() {
    for (evctrl, active) in [(RISING, High), (TRIGEI, Low)] {
        let inactive = if active == High { Low } else { High };
        let mut mcu = bench(&[(EVCTRLA, evctrl), (INPUTCTRLA, 4)]);
        mcu.pin(EVENT, inactive);
        mcu.put(TCD0_EV[0], 3).unwrap();
        mcu.run_for(10);
        let zero = start(&mut mcu, 0) + STARTS;
        mcu.pin_at(EVENT, active, zero + 20);
        mcu.pin_at(EVENT, inactive, zero + 60);
        mcu.run_to(zero + 100);
        assert_eq!(edges(&mcu, WOA, zero), [2, 7, 22, 23, 63, 67, 82, 87]);
        assert_ne!(get(&mut mcu, INTFLAGS) & TRIGA, 0);
    }
}

/// Section 22.3.3.4: without TRIGEI an event does nothing.
#[test]
fn an_input_needs_trigei() {
    let mut mcu = bench(&[(EVCTRLA, EDGE), (INPUTCTRLA, 4)]);
    mcu.put(TCD0_EV[0], 3).unwrap();
    mcu.pin(EVENT, High);
    let zero = start(&mut mcu, 0) + STARTS;
    mcu.run_to(zero + 30);
    assert_eq!(edges(&mcu, WOA, zero), [2, 7, 22, 27]);
    assert_eq!(get(&mut mcu, INTFLAGS), OVF);
}

/// Section 22.5.6: ACTION captures the counter with the event. Section
/// 22.5.19: the captures are of 12 bits.
#[test]
fn an_event_captures_the_counter() {
    let mut mcu = bench(&[(EVCTRLB, RISING | ACTION)]);
    compare(&mut mcu, [1, 2, 3, 999]);
    mcu.put(TCD0_EV[1], 3).unwrap();
    let zero = start(&mut mcu, 0) + STARTS;
    mcu.pin_at(EVENT, High, zero + 300);
    mcu.run_to(zero + 310);
    assert_eq!(get(&mut mcu, INTFLAGS), TRIGA << 1);
    // One that comes before the last is read is lost.
    mcu.pin(EVENT, Low);
    mcu.run_for(10);
    mcu.pin(EVENT, High);
    mcu.run_for(10);
    let first = get16(&mut mcu, CAPTUREB);
    assert!((302..=304).contains(&first), "{first}");
    mcu.pin(EVENT, Low);
    mcu.run_to(zero + 400);
    mcu.pin(EVENT, High);
    mcu.run_for(10);
    let second = get16(&mut mcu, CAPTUREB);
    assert_eq!(second - first, 100);
    assert_eq!(get16(&mut mcu, CAPTUREA), 0);
}

/// Section 22.5.5: SCAPTUREx captures by software.
#[test]
fn software_captures_the_counter() {
    let mut mcu = bench(&[]);
    compare(&mut mcu, [1, 2, 3, 999]);
    let zero = start(&mut mcu, 0) + STARTS;
    mcu.run_to(zero + 500);
    put(&mut mcu, CTRLE, SCAPTUREA);
    assert_eq!(get(&mut mcu, STATUS) & CMDRDY, 0);
    mcu.run_for(10);
    assert_eq!(get(&mut mcu, STATUS) & CMDRDY, CMDRDY);
    put(&mut mcu, CTRLE, SCAPTUREB);
    mcu.run_for(10);
    assert_eq!((get16(&mut mcu, CAPTUREA), get16(&mut mcu, CAPTUREB)), (504, 514));
    assert_eq!(get(&mut mcu, INTFLAGS), 0);
}

/// Section 22.3.3.4.3: with ASYNCON the output stops with the event, between
/// the edges of the clock.
#[test]
fn an_asynchronous_event_stops_the_output_at_once() {
    let mut mcu = bench(&[(EVCTRLA, ASYNCON | RISING), (INPUTCTRLA, 10)]);
    compare(&mut mcu, [2, 90, 95, 99]);
    mcu.put(TCD0_EV[0], 3).unwrap();
    let zero = start(&mut mcu, 0) + STARTS;
    let event = mcu.time_of_cycle(zero + 40) + Time::from_ns(13);
    mcu.pin_from(EVENT, High, event);
    mcu.run_to(zero + 50);
    assert_eq!((mcu.level(WOA), mcu.changed(WOA)), (Level::Low, event));
}

/// Table 22-5, and what the documents leave open.
#[test]
fn a_setup_without_a_defined_effect_faults() {
    let on_a = |mode| [(EVCTRLA, RISING), (INPUTCTRLA, mode)];
    for (registers, values, text) in [
        (&[&on_a(2)[..], &[(CTRLB, 0)]].concat(), VALUES, "table 22-5"),
        (&[&on_a(8)[..], &[(CTRLB, DUAL_SLOPE)]].concat(), VALUES, "table 22-5"),
        (&on_a(1).to_vec(), [7, 2, 13, 19], "out of order"),
        (&[&on_a(4)[..], &[(FAULTCTRL, 0x11)]].concat(), VALUES, "wrong polarity"),
        (&[&on_a(4)[..], &[(FAULTCTRL, 0x22)]].concat(), VALUES, "wrong polarity"),
        (&[&on_a(10)[..], &[(CTRLC, CMPOVR), (CTRLD, 2)]].concat(), VALUES, "wrong polarity"),
        (&vec![(CTRLB, DUAL_SLOPE)], [0, 0, 5, 9], "CMPASET of 0"),
        (&vec![(CTRLB, DUAL_SLOPE), (DITVAL, 1)], VALUES, "dithering"),
        (
            &vec![(EVCTRLA, ASYNCON | RISING), (INPUTCTRLA, 10), (DLYCTRL, 1), (DLYVAL, 3)],
            VALUES,
            "blanking",
        ),
    ] {
        let mut mcu = bench(registers);
        compare(&mut mcu, values);
        assert_fault(&mcu.put(TCD + CTRLA, ENABLE).unwrap_err(), "TCD0", text);
    }
    // One of WOA has nothing to do with WOB.
    let mut mcu = bench(&[&on_a(10)[..], &[(FAULTCTRL, 0x32)]].concat());
    start(&mut mcu, 0);
}

/// Section 22.3.4: PROGEV, a delay after the match that DLYTRIG selects, to
/// PA2. "Use the delayed event functionality with a minimum of one cycle delay"
/// (DS80000886C section 2.9.1).
#[test]
fn progev_is_an_event() {
    // CMPASET, and 2 x 3 cycles.
    let mut mcu = bench(&[(DLYCTRL, 1 << DLYPRESC_SHIFT | 2), (DLYVAL, 3)]);
    mcu.put(ASYNCCH0, 7).unwrap();
    mcu.put(EVOUT0, 3).unwrap();
    mcu.put(PORTMUX_CTRLA, 1).unwrap();
    mcu.put(PORTA_DIR, 1 << 2).unwrap();
    mcu.run_for(10);
    let zero = start(&mut mcu, 0) + STARTS;
    mcu.run_to(zero + 40);
    assert_eq!(edges(&mcu, "PA2", zero), [8, 9, 28, 29]);
}

/// DS80000886C section 2.9.1: the events of the TCD can come falsely.
#[test]
fn an_event_without_a_delay_is_a_finding() {
    for (event, dlyctrl, dlyval) in [(4, 0, 0), (5, 2, 5), (6, 0, 0), (7, 2, 0), (7, 1, 5)] {
        let mut mcu = bench(&[(DLYCTRL, dlyctrl), (DLYVAL, dlyval)]);
        mcu.put(ASYNCCH0, event).unwrap();
        start(&mut mcu, 0);
        assert_erratum(&mcu.fault(), "without a delay");
        // The event is there all the same, for a cycle.
        mcu.sim.allow(FindingKind::Erratum);
        mcu.run_for(50);
    }
    let mut mcu = bench(&[]);
    mcu.put(ASYNCCH0, 7).unwrap();
    start(&mut mcu, 0);
    assert_fault(&mcu.fault(), "TCD0", "PROGEV without the delay");
}

/// Section 22.3.4, for the chips whose document has no erratum of it, such as
/// DS80000887C.
#[test]
fn without_the_erratum_an_event_needs_no_delay() {
    let mut mcu = with(config().without(Erratum::TcdFalseEvents), IDLE, &[]);
    mcu.put(ASYNCCH0, 5).unwrap();
    start(&mut mcu, 0);
    mcu.run_for(50);
}

/// DS80000886C sections 2.9.3 and 2.9.4.
#[test]
fn input_events_that_silicon_gets_wrong_are_findings() {
    for (registers, ctrla, values, text) in [
        (
            vec![(EVCTRLB, ASYNCON | RISING), (INPUTCTRLB, 10)],
            1 << 3,
            VALUES,
            "a counter prescaler",
        ),
        (vec![(EVCTRLA, RISING), (INPUTCTRLA, 7)], 0, [0, 7, 13, 19], "input mode 7"),
        (
            vec![(EVCTRLA, RISING), (INPUTCTRLA, 7), (CTRLB, DUAL_SLOPE)],
            0,
            [2, 7, 13, 19],
            "input mode 7",
        ),
    ] {
        let mut mcu = bench(&registers);
        compare(&mut mcu, values);
        assert_erratum(&mcu.put(TCD + CTRLA, ctrla | ENABLE).unwrap_err(), text);
    }
}

// ---- sleep and reset ----

/// Section 22.3.6: it "operates in Idle sleep mode and is stopped when entering
/// Standby and Power-Down sleep modes".
#[test]
fn it_stands_still_in_standby_mode() {
    let program = avr_asm!(
        mcu = "attiny1614",
        "ldi r18, 40\n 1: dec r18\n brne 1b\n sbis 0x1D, 0\n rjmp .-4
        lds r16, 0x1C\n sts 0x50, r16\n sleep\n rjmp .-2"
    );
    for (mode, changes) in [(1, true), (3, false), (5, false)] {
        let mut mcu = with(config(), program, &[]);
        start(&mut mcu, 0);
        mcu.run_for(40);
        mcu.put(0x1C, mode).unwrap();
        mcu.put(0x1D, 1).unwrap();
        mcu.run_for(400);
        assert!(mcu.sleeps());
        let before = mcu.edges(WOA).len();
        mcu.run_for(100);
        assert_eq!(mcu.edges(WOA).len() != before, changes, "{mode}");
    }
}

/// An asynchronous event would stop an output in a mode in which the TCD stands
/// still. No document says whether it does.
#[test]
fn an_asynchronous_event_in_standby_mode_faults() {
    let program = avr_asm!(
        mcu = "attiny1614",
        "ldi r18, 40\n 1: dec r18\n brne 1b\n sbis 0x1D, 0\n rjmp .-4
        lds r16, 0x1C\n sts 0x50, r16\n sleep\n rjmp .-2"
    );
    let registers = [(EVCTRLA, ASYNCON | RISING), (INPUTCTRLA, 4)];
    let mut mcu = with(config(), program, &registers);
    mcu.put(TCD0_EV[0], 3).unwrap();
    start(&mut mcu, 0);
    mcu.put(0x1C, 3).unwrap();
    mcu.put(0x1D, 1).unwrap();
    mcu.run_for(400);
    assert!(mcu.sleeps());
    mcu.pin(EVENT, High);
    assert_fault(&mcu.fault(), "TCD0", "asynchronous event for the TCD in a sleep mode");
}

/// Every reset has it off, with its registers at their reset values.
#[test]
fn a_reset_turns_it_off() {
    let mut mcu = bench(&[(CTRLC, FIFTY), (INTCTRL, OVF), (DITVAL, 3)]);
    start(&mut mcu, 0);
    mcu.run_for(100);
    mcu.put(0x41, 1).unwrap();
    mcu.run_for(10);
    for &ModelledRegister { name, offset, .. } in REGISTERS {
        let reset = if offset == STATUS { ENRDY | CMDRDY } else { 0 };
        assert_eq!(get(&mut mcu, offset), reset, "{name}");
    }
    assert_eq!(mcu.level(WOA), Level::Floating);
}
