//! Timer/Counter2's asynchronous operation on the ATmega2560, from DS40002211A
//! section 20.8 and ASSR in section 20.10.6.
//!
//! The chip runs NOPs, a cycle each, and the tests access the registers
//! between them, as a debugger does.

use microsim_core::chip::oscillator::{Pins, crystal_add};
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Crystal, Edges, Wave};
use microsim_core::units::{Capacitance, Frequency};
use microsim_core::{Fault, FindingKind, PeripheralFault};
use microsim_parts::clock::oscillator;

use crate::asm::Asm;
use crate::chip::Standalone;
use crate::testing::{Board, build_for, in_peripheral, in_u1};
use crate::timer::{SYNCHRONISED_AFTER, edge_seeing};
use crate::{atmega328p, atmega2560};

// The registers, as the ATmega2560 has them (DS40002211A chapter 33).
const PING: u16 = 0x32;
const DDRG: u16 = 0x33;
const PORTG: u16 = 0x34;
const TIFR2: u16 = 0x37;
const GTCCR: u16 = 0x43;
const PRR0: u16 = 0x64;
const TIMSK2: u16 = 0x70;
const TCCR2A: u16 = 0xB0;
const TCCR2B: u16 = 0xB1;
const TCNT2: u16 = 0xB2;
const OCR2A: u16 = 0xB3;
const OCR2B: u16 = 0xB4;
const ASSR: u16 = 0xB6;

// ASSR's bits (section 20.10.6).
const EXCLK: u8 = 1 << 6;
const AS2: u8 = 1 << 5;
const TCN2UB: u8 = 1 << 4;
const OCR2AUB: u8 = 1 << 3;
const TCR2BUB: u8 = 1 << 0;
const BUSY: u8 = 0x1F;

// TIFR2's flags (section 20.10.8), and the CS2 of clkT2S/1 (table 20-9).
const TOV2: u8 = 1 << 0;
const OCF2A: u8 = 1 << 1;
const UNDIVIDED: u8 = 1;

/// The watch crystal's frequency, for which section 20.8 has the oscillator
/// optimised.
const WATCH_HZ: u64 = 32_768;

/// An ATmega2560 on a crystal of 16 MHz, with the fuses set to run from it
/// undivided.
fn board() -> Board {
    Board::new(atmega2560::device())
        .crystal(16_000_000)
        .fuse("CKSEL", 0b1111)
        .fuse("SUT", 0b11)
        .unprogram("CKDIV8")
        .unprogram("JTAGEN")
        .skip_start_up()
}

/// A chip of `board` that runs NOPs, up to 100 000 or as many as its flash
/// holds, then halts.
fn chip(board: Board) -> Standalone {
    let words = (board.config.device.flash_words as usize - 2).min(100_000);
    chip_running(board, |asm: &mut Asm| {
        for _ in 0..words {
            asm.nop();
        }
        asm.halt();
    })
}

/// A chip of `board` that runs `program`. Its pins' findings do not stop it.
fn chip_running(board: Board, program: impl FnOnce(&mut Asm)) -> Standalone {
    let mut mcu = build_for(board, program);
    mcu.sim.allow(FindingKind::FloatingInput);
    mcu
}

/// A chip that runs NOPs with a clock of `hz` on TOSC1, PG4.
fn with_clock(hz: u64) -> Standalone {
    clock_on_tosc1(chip(board()), hz)
}

/// `mcu` with a clock of `hz` on TOSC1, PG4.
fn clock_on_tosc1(mut mcu: Standalone, hz: u64) -> Standalone {
    let pg4 = mcu.pad("PG4").unwrap();
    let mut x2 = mcu.sim.component_build("X2", None).on(mcu.rails);
    oscillator::add(&mut x2, pg4, Frequency::from_hz(hz));
    mcu
}

/// A chip with a watch crystal between TOSC1 and TOSC2, PG4 and PG3, and its
/// load capacitors.
fn with_crystal() -> Standalone {
    let mut mcu = chip(board());
    let (input, output) = (mcu.pad("PG4").unwrap(), mcu.pad("PG3").unwrap());
    let pins = Pins { input, output, ground: mcu.rails.gnd };
    let mut y2 = mcu.sim.component_build("Y2", None);
    let crystal = Crystal::new(Frequency::from_hz(WATCH_HZ));
    crystal_add(&mut y2, pins, crystal, Capacitance::from_pf(12));
    mcu
}

fn get(mcu: &mut Standalone, addr: u16) -> Result<u8, Fault> {
    Ok(mcu.read(u32::from(addr), Size::Byte)? as u8)
}

fn set(mcu: &mut Standalone, addr: u16, value: u8) -> Result<(), Fault> {
    mcu.write(u32::from(addr), Size::Byte, u32::from(value))
}

#[track_caller]
fn read(mcu: &mut Standalone, addr: u16) -> u8 {
    get(mcu, addr).unwrap()
}

#[track_caller]
fn write(mcu: &mut Standalone, addr: u16, value: u8) {
    set(mcu, addr, value).unwrap();
}

fn in_tc2(fault: PeripheralFault) -> Fault {
    in_u1("ATmega2560-16AU", in_peripheral("TC2", fault))
}

fn undefined(what: &'static str) -> Fault {
    in_tc2(PeripheralFault::Undefined { what })
}

fn unmodelled(what: &'static str) -> Fault {
    in_tc2(PeripheralFault::Unmodelled { what })
}

/// The rising edges of the clock on TOSC1.
fn tosc1(mcu: &Standalone) -> Edges {
    match mcu.nets().wave(mcu.pad("PG4").unwrap()) {
        Wave::Clock { clock, .. } => clock.rises(),
        wave => panic!("TOSC1 carries {wave:?}"),
    }
}

/// The time of the core's cycle now.
fn now(mcu: &Standalone) -> Time {
    mcu.time_of_cycle(mcu.cycles())
}

/// The cycle that sees the `n`-th rise of `rises` after `time`.
fn seeing(mcu: &Standalone, rises: Edges, time: Time, n: u64) -> u64 {
    edge_seeing(mcu.chip.clock(), rises.nth_after(time, n).unwrap())
}

/// Step until `done` holds of what `addr` reads, and return the cycle then.
fn until(mcu: &mut Standalone, addr: u16, done: impl Fn(u8) -> bool) -> u64 {
    for _ in 0..50_000 {
        if done(read(mcu, addr)) {
            return mcu.cycles();
        }
        mcu.step().unwrap();
    }
    panic!("{addr:#x} never changed as it should");
}

/// Step to `cycle`.
fn step_to(mcu: &mut Standalone, cycle: u64) {
    while mcu.cycles() < cycle {
        mcu.step().unwrap();
    }
    assert_eq!(mcu.cycles(), cycle);
}

/// Select the clock on TOSC1, EXCLK first, as section 20.10.6 asks.
fn clock_select(mcu: &mut Standalone) {
    write(mcu, ASSR, EXCLK);
    write(mcu, ASSR, EXCLK | AS2);
}

/// The rest of section 20.8's safe procedure after the switch: write
/// TCNT2, OCR2x and TCCR2x, the last with `tccr2b`, wait for their busy
/// flags and clear the interrupt flags.
fn start(mcu: &mut Standalone, ocr2a: u8, tccr2b: u8) {
    write(mcu, TCNT2, 0);
    write(mcu, OCR2A, ocr2a);
    write(mcu, OCR2B, 0);
    write(mcu, TCCR2A, 0);
    write(mcu, TCCR2B, tccr2b);
    until(mcu, ASSR, |assr| assr & BUSY == 0);
    write(mcu, TIFR2, 0x07);
}

/// A chip whose Timer/Counter2 counts a clock of the watch crystal's frequency
/// on TOSC1 undivided, with `ocr2a`.
fn counting(ocr2a: u8) -> Standalone {
    let mut mcu = with_clock(WATCH_HZ);
    clock_select(&mut mcu);
    start(&mut mcu, ocr2a, UNDIVIDED);
    mcu
}

/// Section 20.8: a write of TCCR2x is "latched after two positive edges on
/// TOSC1", and ASSR's busy flag of the register is set until then.
#[test]
fn a_write_of_tccr2b_latches_at_the_second_rise_of_tosc1() {
    let mut mcu = with_clock(WATCH_HZ);
    clock_select(&mut mcu);
    let rises = tosc1(&mcu);
    let written = now(&mcu);
    write(&mut mcu, TCCR2B, UNDIVIDED);
    assert_eq!(read(&mut mcu, ASSR), EXCLK | AS2 | TCR2BUB);
    let latched = until(&mut mcu, ASSR, |assr| assr & TCR2BUB == 0);
    assert_eq!(latched, seeing(&mcu, rises, written, 2));
}

/// Section 20.8: each of TCNT2, OCR2x and TCCR2x has "their individual
/// temporary register, which means that, for example, writing to TCNT2 does
/// not disturb an OCR2x write in progress".
#[test]
fn writes_of_tcnt2_and_ocr2a_wait_side_by_side() {
    let mut mcu = with_clock(WATCH_HZ);
    clock_select(&mut mcu);
    write(&mut mcu, TCNT2, 0x12);
    write(&mut mcu, OCR2A, 0x34);
    assert_eq!(read(&mut mcu, ASSR) & BUSY, TCN2UB | OCR2AUB);
    until(&mut mcu, ASSR, |assr| assr & BUSY == 0);
    assert_eq!((read(&mut mcu, TCNT2), read(&mut mcu, OCR2A)), (0x12, 0x34));
}

/// Section 20.10.6: "The user should not write a new value before the
/// contents of the temporary register have been transferred", as a write
/// while the busy flag is set "might get corrupted".
#[test]
fn a_second_write_before_the_latch_faults() {
    let mut mcu = with_clock(WATCH_HZ);
    clock_select(&mut mcu);
    write(&mut mcu, OCR2A, 1);
    let what =
        "a write of a register of the Timer/Counter while its update busy flag is set (ASSR)";
    assert_eq!(set(&mut mcu, OCR2A, 2), Err(undefined(what)));
}

/// Section 20.10.6: reading OCR2x or TCCR2x "will result in reading the
/// temporary register", which holds what was written while it waits.
#[test]
fn ocr2a_reads_its_temporary_register_while_the_write_waits() {
    let mut mcu = counting(0);
    write(&mut mcu, OCR2A, 0x56);
    write(&mut mcu, TCCR2A, 0x02);
    assert_eq!(read(&mut mcu, ASSR) & BUSY, OCR2AUB | 1 << 1);
    assert_eq!((read(&mut mcu, OCR2A), read(&mut mcu, TCCR2A)), (0x56, 0x02));
}

/// Figure 20-12: AS2 clocks the prescaler from TOSC1, and CS2 = 1 counts its
/// every rise. Section 20.8: TCNT2 is read "through a register synchronized
/// to the internal I/O clock domain", in which "synchronization takes place
/// for every rising TOSC1 edge". The CPU sees a count
/// [`SYNCHRONISED_AFTER`] cycles after the edge that sees the rise.
#[test]
fn tcnt2_counts_the_rises_of_tosc1_and_reads_them_late() {
    let mut mcu = counting(0);
    let rises = tosc1(&mcu);
    let from = read(&mut mcu, TCNT2);
    for n in 1..=4 {
        let seen = seeing(&mcu, rises, now(&mcu), 1);
        step_to(&mut mcu, seen + SYNCHRONISED_AFTER - 1);
        assert_eq!(read(&mut mcu, TCNT2), from.wrapping_add(n - 1));
        mcu.step().unwrap();
        assert_eq!(read(&mut mcu, TCNT2), from.wrapping_add(n));
    }
}

/// Section 20.8: "the synchronization of the Interrupt Flags for the
/// asynchronous timer takes three processor cycles plus one timer cycle. The
/// timer is therefore advanced by at least one before the processor can read
/// the timer value causing the setting of the Interrupt Flag."
#[test]
fn ocf2a_reads_set_three_cycles_after_its_rise_with_the_count_past_the_match() {
    let mut mcu = counting(5);
    let rises = tosc1(&mcu);
    let set = until(&mut mcu, TIFR2, |tifr| tifr & OCF2A != 0);
    let seen = (1..).map(|n| seeing(&mcu, rises, Time::ZERO, n));
    assert_eq!(seen.take_while(|&at| at <= set).last(), Some(set - SYNCHRONISED_AFTER));
    assert_eq!(read(&mut mcu, TCNT2), 6);
}

/// A counter that passes OCR2A sets OCF2A, which the next test leaves out.
#[test]
fn a_counter_that_passes_ocr2a_sets_ocf2a() {
    let mut mcu = counting(0x10);
    until(&mut mcu, TCNT2, |tcnt| tcnt == 0x0F);
    until(&mut mcu, TCNT2, |tcnt| tcnt == 0x14);
    assert_eq!(read(&mut mcu, TIFR2) & OCF2A, OCF2A);
}

/// Section 20.8: "the Output Compare function is disabled during writing to
/// OCR2x or TCNT2". The counter passes the old OCR2A while a new one waits.
#[test]
fn a_counter_that_passes_ocr2a_while_a_write_of_it_waits_sets_no_flag() {
    let mut mcu = counting(0x10);
    until(&mut mcu, TCNT2, |tcnt| tcnt == 0x0F);
    write(&mut mcu, OCR2A, 0x80);
    until(&mut mcu, TCNT2, |tcnt| tcnt == 0x14);
    assert_eq!(read(&mut mcu, TIFR2) & OCF2A, 0);
}

/// TOV2 is set as the counter wraps from MAX, here 0xFF (table 20-8).
#[test]
fn tov2_is_set_as_tcnt2_wraps() {
    let mut mcu = with_clock(WATCH_HZ);
    clock_select(&mut mcu);
    write(&mut mcu, TCNT2, 0xFD);
    write(&mut mcu, OCR2A, 0);
    write(&mut mcu, OCR2B, 0);
    write(&mut mcu, TCCR2A, 0);
    write(&mut mcu, TCCR2B, UNDIVIDED);
    until(&mut mcu, ASSR, |assr| assr & BUSY == 0);
    write(&mut mcu, TIFR2, 0x07);
    until(&mut mcu, TIFR2, |tifr| tifr & TOV2 != 0);
    assert_eq!(read(&mut mcu, TCNT2), 0);
}

/// A crystal between TOSC1 and TOSC2 clocks the timer with AS2 alone: "a
/// crystal can then be connected between the TOSC1 and TOSC2 pins to serve
/// as an independent clock source for Timer/Counter2" (section 20.9).
#[test]
fn a_watch_crystal_counts_timer2_with_as2() {
    let mut mcu = with_crystal();
    write(&mut mcu, ASSR, AS2);
    start(&mut mcu, 0, UNDIVIDED);
    let from = read(&mut mcu, TCNT2);
    // 100 periods of the crystal, of 488.28 cycles each.
    mcu.run(48_828).unwrap();
    let counted = read(&mut mcu, TCNT2).wrapping_sub(from);
    assert!((99..=101).contains(&counted), "{counted}");
}

/// Section 20.8: switching AS2 "might" corrupt TCNT2, OCR2x and TCCR2x, so
/// that a read of one before it is written faults.
#[test]
fn a_register_that_a_switch_of_as2_may_have_corrupted_faults_until_written() {
    let mut mcu = with_clock(WATCH_HZ);
    clock_select(&mut mcu);
    let what = "a read of a register of the Timer/Counter that a switch of ASn may have corrupted, \
                before it is written (ASSR)";
    assert_eq!(get(&mut mcu, OCR2A), Err(undefined(what)));
    write(&mut mcu, OCR2A, 7);
    assert_eq!(get(&mut mcu, OCR2A), Ok(7));
}

/// Section 20.8's safe procedure writes all of TCNT2, OCR2x and TCCR2x before
/// it relies on them.
#[test]
fn starting_timer2_before_its_registers_are_written_after_the_switch_faults() {
    let mut mcu = with_clock(WATCH_HZ);
    clock_select(&mut mcu);
    write(&mut mcu, TCCR2B, UNDIVIDED);
    let what = "starting the Timer/Counter after a switch of ASn before TCNTn, OCRnx and TCCRnx are \
                written (ASSR)";
    let mut fault = None;
    for _ in 0..2000 {
        if let Err(error) = mcu.step() {
            fault = Some(error);
            break;
        }
    }
    assert_eq!(fault, Some(undefined(what)));
}

/// Section 20.8: the switch may set the interrupt flags, which the safe
/// procedure clears before it enables an interrupt.
#[test]
fn tifr2_faults_after_the_switch_until_its_flags_are_cleared() {
    let mut mcu = with_clock(WATCH_HZ);
    clock_select(&mut mcu);
    let what = "a read of TIFRn after a switch of ASn, before its flags are cleared (ASSR)";
    assert_eq!(get(&mut mcu, TIFR2), Err(undefined(what)));
    let what = "enabling an interrupt of the Timer/Counter after a switch of ASn, before its flag is \
                cleared (ASSR, TIMSKn)";
    assert_eq!(set(&mut mcu, TIMSK2, TOV2), Err(undefined(what)));
    write(&mut mcu, TIFR2, 0x07);
    assert_eq!(get(&mut mcu, TIFR2), Ok(0));
    assert_eq!(set(&mut mcu, TIMSK2, TOV2), Ok(()));
}

/// Section 20.8's safe procedure disables Timer/Counter2's interrupts before
/// it switches AS2.
#[test]
fn switching_as2_with_an_interrupt_enabled_faults() {
    let mut mcu = with_clock(WATCH_HZ);
    write(&mut mcu, TIMSK2, TOV2);
    write(&mut mcu, ASSR, EXCLK);
    let what =
        "a switch of the Timer/Counter's clock with its interrupts enabled (ASSR ASn, TIMSKn)";
    assert_eq!(set(&mut mcu, ASSR, EXCLK | AS2), Err(undefined(what)));
}

/// Section 20.10.6: "Writing to EXCLK should be done before asynchronous
/// operation is selected."
#[test]
fn setting_exclk_together_with_as2_faults() {
    let mut mcu = with_clock(WATCH_HZ);
    let what = "a change of EXCLK with ASn set, or as it is set (ASSR)";
    assert_eq!(set(&mut mcu, ASSR, EXCLK | AS2), Err(undefined(what)));
}

/// Section 20.8: "The CPU main clock frequency must be more than four times
/// the Oscillator frequency."
#[test]
fn a_clock_on_tosc1_of_a_quarter_of_the_cpus_faults() {
    let mut mcu = with_clock(4_000_000);
    write(&mut mcu, ASSR, EXCLK);
    let what = "the Timer/Counter's oscillator with the CPU's clock not above four times its \
                frequency (ASSR ASn)";
    assert_eq!(set(&mut mcu, ASSR, EXCLK | AS2), Err(undefined(what)));
}

/// EXCLK takes a clock on TOSC1, which a board without one does not give.
#[test]
fn exclk_without_a_clock_on_tosc1_faults() {
    let mut mcu = chip(board());
    write(&mut mcu, ASSR, EXCLK);
    let what = "the Timer/Counter's asynchronous operation without a clock on TOSC1 (ASSR EXCLK)";
    assert_eq!(set(&mut mcu, ASSR, EXCLK | AS2), Err(undefined(what)));
}

/// AS2 without EXCLK takes a crystal between TOSC1 and TOSC2.
#[test]
fn as2_without_a_crystal_faults() {
    let mut mcu = chip(board());
    let what = "the Timer/Counter's asynchronous operation without a crystal between TOSC1 and TOSC2 \
                (ASSR ASn)";
    assert_eq!(set(&mut mcu, ASSR, AS2), Err(undefined(what)));
}

/// Tables 13-22 and 13-23: AS2 takes PG3 and PG4 from the port, without
/// their pull-ups. With EXCLK, PG4 still reads TOSC1 in PING, and PG3
/// stays the port's.
#[test]
fn exclk_takes_pg4_from_the_port_and_ping_reads_tosc1() {
    let mut mcu = with_clock(WATCH_HZ);
    clock_select(&mut mcu);
    // The port would drive PG4 low.
    write(&mut mcu, DDRG, 1 << 4 | 1 << 3);
    write(&mut mcu, PORTG, 0);
    let levels: Vec<bool> = (0..1000)
        .map(|_| {
            mcu.step().unwrap();
            read(&mut mcu, PING) & 1 << 4 != 0
        })
        .collect();
    assert!(levels.contains(&true) && levels.contains(&false));
    assert_eq!(read(&mut mcu, PING) & 1 << 3, 0);
}

/// Tables 13-22 and 13-23: with a crystal, AS2 takes PG3 and PG4 from the
/// port, and PING reads 0 for both, as the oscillator has them.
#[test]
fn as2_takes_pg3_and_pg4_from_the_port_and_ping_reads_them_as_0() {
    let mut mcu = with_crystal();
    write(&mut mcu, ASSR, AS2);
    write(&mut mcu, DDRG, 1 << 4 | 1 << 3);
    write(&mut mcu, PORTG, 1 << 4 | 1 << 3);
    assert_eq!(read(&mut mcu, PING) & (1 << 4 | 1 << 3), 0);
}

/// DS40002211A section 11.10.2: PRTIM2 "shuts down the Timer/Counter2 module
/// in synchronous mode (AS2 is 0)". What it does with AS2 set it does not say.
#[test]
fn prtim2_with_timer2_asynchronous_faults() {
    let mut mcu = counting(0);
    let what = "PRTIMn with the Timer/Counter asynchronous (PRR, ASSR ASn)";
    write(&mut mcu, PRR0, 1 << 6);
    assert_eq!(mcu.step(), Err(undefined(what)));
}

/// Section 21.4.1: in asynchronous mode PSRASY "will remain one until the
/// prescaler has been reset", which happens on TOSC1 at a time the datasheet
/// does not give.
#[test]
fn psrasy_with_timer2_asynchronous_faults() {
    let mut mcu = counting(0);
    let what = "a prescaler reset or TSM with the Timer/Counter asynchronous, whose prescaler they reset after \
                edges of TOSC1 (GTCCR, ASSR ASn)";
    write(&mut mcu, GTCCR, 1 << 1);
    assert_eq!(mcu.step(), Err(unmodelled(what)));
}

/// DS40002061B section 18.11.8 and table 14-3: on the ATmega328P, TOSC1 and
/// TOSC2 are XTAL1 and XTAL2, which a chip on a crystal uses for its own
/// clock.
#[test]
fn as2_on_an_atmega328p_that_runs_from_a_crystal_faults() {
    let mut mcu = chip(crate::testing::crystal(16_000_000));
    let what = "the Timer/Counter's asynchronous operation on a chip that runs from XTAL1 and XTAL2, \
                which are TOSC1 and TOSC2 (ASSR, CKSEL)";
    let fault = in_u1("ATmega328P-AU", in_peripheral("TC2", PeripheralFault::Undefined { what }));
    assert_eq!(set(&mut mcu, ASSR, AS2), Err(fault));
}

/// DS40002061B section 18.9: the ATmega328P on its RC oscillator counts a
/// watch crystal on TOSC1 and TOSC2, PB6 and PB7.
#[test]
fn an_atmega328p_on_its_rc_oscillator_counts_a_watch_crystal() {
    let mut mcu = chip(Board::new(atmega328p::device()).unprogram("CKDIV8").skip_start_up());
    let (input, output) = (mcu.pad("PB6").unwrap(), mcu.pad("PB7").unwrap());
    let pins = Pins { input, output, ground: mcu.rails.gnd };
    let mut y2 = mcu.sim.component_build("Y2", None);
    let crystal = Crystal::new(Frequency::from_hz(WATCH_HZ));
    crystal_add(&mut y2, pins, crystal, Capacitance::from_pf(12));
    // The ATmega328P's ASSR is at 0xB6 too.
    write(&mut mcu, ASSR, AS2);
    start(&mut mcu, 0, UNDIVIDED);
    let from = read(&mut mcu, TCNT2);
    mcu.run(20 * 244).unwrap();
    let counted = read(&mut mcu, TCNT2).wrapping_sub(from);
    assert!((19..=21).contains(&counted), "{counted}");
}

/// Section 20.8 disables the compare function while a write of OCR2A waits,
/// and in CTC mode OCR2A is TOP (table 20-8). Whether the counter then clears
/// at the old TOP the datasheet does not say.
#[test]
fn reaching_top_in_ocr2a_while_a_write_of_it_waits_faults() {
    let mut mcu = with_clock(WATCH_HZ);
    clock_select(&mut mcu);
    write(&mut mcu, TCNT2, 0);
    write(&mut mcu, OCR2A, 5);
    write(&mut mcu, OCR2B, 0);
    write(&mut mcu, TCCR2A, 1 << 1);
    write(&mut mcu, TCCR2B, UNDIVIDED);
    until(&mut mcu, ASSR, |assr| assr & BUSY == 0);
    write(&mut mcu, TIFR2, 0x07);
    until(&mut mcu, TCNT2, |tcnt| tcnt == 4);
    write(&mut mcu, OCR2A, 0x40);
    let what = "the Timer/Counter reaching TOP in OCRnA while a write of OCRnA or TCNTn waits for \
                TOSC1 (ASSR)";
    let fault = (0..2000).find_map(|_| mcu.step().err());
    assert_eq!(fault, Some(undefined(what)));
}

mod sleep;
