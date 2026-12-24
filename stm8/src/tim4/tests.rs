//! TIM4 on an STM8S103F3 at the 2 MHz of reset, where a cycle of fMASTER
//! lasts 0.5 µs. Most tests set it up through the debugger, at the core's
//! cycle, while the core sleeps.

use microsim_asm::stm8_asm;
use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_core::sim::Stop;
use microsim_core::sim::net::Level;
use microsim_core::{ComponentFault, FindingKind, PeripheralFault};
use microsim_loader::parse_ihex;

use crate::chip::{Config, Standalone};
use crate::halt::tests::{in_chip, in_u1, named, of_u1};
use crate::{stm8s103, stm8s105};

const CR1: u32 = 0x5340;
const IER: u32 = 0x5343;
const SR: u32 = 0x5344;
const EGR: u32 = 0x5345;
const CNTR: u32 = 0x5346;
const PSCR: u32 = 0x5347;
const ARR: u32 = 0x5348;
const CLK_PCKENR1: u32 = 0x50C7;

// TIM4_CR1's bits. RM0016 rev 14, section 19.6.1.
const ARPE: u32 = 1 << 7;
const OPM: u32 = 1 << 3;
const URS: u32 = 1 << 2;
const UDIS: u32 = 1 << 1;
const CEN: u32 = 1 << 0;

/// The most cycles a test program runs.
const MAX_CYCLES: u64 = 10_000;

/// An STM8S103F3 running `hex` from power-on.
fn chip(hex: &str) -> Standalone {
    let config = Config::new(stm8s103::device()).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&parse_ihex(hex).unwrap()).unwrap();
    mcu
}

/// A chip whose core sleeps in WFI, so that it can stop at any cycle.
fn idle() -> Standalone {
    let mut mcu = chip(stm8_asm!("wfi"));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    mcu
}

fn write(mcu: &mut Standalone, addr: u32, value: u32) {
    mcu.write(addr, Size::Byte, value).unwrap();
}

fn read(mcu: &mut Standalone, addr: u32) -> u32 {
    mcu.read(addr, Size::Byte).unwrap()
}

/// Run until `cycles` cycles after `from`.
fn run_to(mcu: &mut Standalone, from: u64, cycles: u64) {
    let deadline = mcu.time_of_cycle(from + cycles);
    assert_eq!(mcu.advance_to(deadline), Ok(Stop::Deadline));
    assert_eq!(mcu.cycles(), from + cycles);
}

/// Start the counter, and give the cycle at which it was started.
fn start(mcu: &mut Standalone, cr1: u32) -> u64 {
    let cycle = mcu.cycles();
    write(mcu, CR1, cr1 | CEN);
    cycle
}

/// RM0016 rev 14 section 17.3: "The actual counter enable signal CNT_EN
/// is set 1 clock cycle after CEN", and section 19.5: with PSC = 0 the
/// counter counts fMASTER.
#[test]
fn the_counter_steps_each_cycle_from_the_one_after_cen() {
    let mut mcu = idle();
    let cen = start(&mut mcu, 0);
    assert_eq!(read(&mut mcu, CNTR), 0);
    run_to(&mut mcu, cen, 1);
    assert_eq!(read(&mut mcu, CNTR), 1);
    run_to(&mut mcu, cen, 10);
    assert_eq!(read(&mut mcu, CNTR), 10);
}

/// RM0016 rev 14 section 17.3.4: the counter "counts from 0 to a
/// user-defined compare value (content of the TIM1_ARR register). It then
/// restarts from 0 and generates a counter overflow event", and section
/// 19.6.5: UIF is set "At overflow if UDIS = 0".
#[test]
fn the_counter_overflows_from_arr_to_0_and_sets_uif() {
    let mut mcu = idle();
    write(&mut mcu, ARR, 9);
    let cen = start(&mut mcu, 0);
    run_to(&mut mcu, cen, 9);
    assert_eq!((read(&mut mcu, CNTR), read(&mut mcu, SR)), (9, 0));
    run_to(&mut mcu, cen, 10);
    assert_eq!((read(&mut mcu, CNTR), read(&mut mcu, SR)), (0, 1));
    run_to(&mut mcu, cen, 23);
    assert_eq!(read(&mut mcu, CNTR), 3);
}

/// RM0016 rev 14 section 19.5: fCK_CNT = fCK_PSC / 2^PSC, and section
/// 19.6.8: PSC "is loaded into the active prescaler register at each UEV
/// (including when the counter is cleared through the UG bit".
#[test]
fn the_prescaler_divides_by_2_to_the_psc_from_the_next_update_event() {
    let mut mcu = idle();
    write(&mut mcu, PSCR, 3);
    let cen = start(&mut mcu, 0);
    run_to(&mut mcu, cen, 16);
    assert_eq!(read(&mut mcu, CNTR), 16);
    write(&mut mcu, EGR, 1);
    assert_eq!(read(&mut mcu, CNTR), 0);
    run_to(&mut mcu, cen, 16 + 8 * 5);
    assert_eq!(read(&mut mcu, CNTR), 5);
    assert_eq!(read(&mut mcu, PSCR), 3);
}

/// RM0016 rev 14 section 19.6.6: UG "Re-initializes the counter and
/// generates an update of the registers", and section 19.6.5: it sets UIF
/// "if URS = 0 and UDIS = 0". UIF is rc_w0.
#[test]
fn ug_clears_the_counter_and_sets_uif_unless_urs() {
    let mut mcu = idle();
    let cen = start(&mut mcu, 0);
    run_to(&mut mcu, cen, 5);
    write(&mut mcu, EGR, 1);
    assert_eq!((read(&mut mcu, CNTR), read(&mut mcu, SR)), (0, 1));
    write(&mut mcu, SR, 0xFF);
    assert_eq!(read(&mut mcu, SR), 1);
    write(&mut mcu, SR, 0xFE);
    assert_eq!(read(&mut mcu, SR), 0);
    write(&mut mcu, CR1, URS | CEN);
    write(&mut mcu, EGR, 1);
    assert_eq!(read(&mut mcu, SR), 0);
    assert_eq!(read(&mut mcu, EGR), 0);
}

/// RM0016 rev 14 section 19.6.1: with UDIS, "A UEV is not generated".
#[test]
fn udis_keeps_the_overflow_from_setting_uif() {
    let mut mcu = idle();
    write(&mut mcu, ARR, 9);
    let cen = start(&mut mcu, UDIS);
    run_to(&mut mcu, cen, 12);
    assert_eq!((read(&mut mcu, CNTR), read(&mut mcu, SR)), (2, 0));
}

/// RM0016 rev 14 section 17.3: with ARPE, a value written to the
/// auto-reload register "is kept in the preload register and transferred
/// into the shadow register at the next update event".
#[test]
fn arr_with_preload_waits_for_the_update_event() {
    let mut mcu = idle();
    write(&mut mcu, CR1, ARPE);
    write(&mut mcu, ARR, 9);
    assert_eq!(read(&mut mcu, ARR), 9);
    let cen = start(&mut mcu, ARPE);
    run_to(&mut mcu, cen, 20);
    assert_eq!(read(&mut mcu, CNTR), 20);
    run_to(&mut mcu, cen, 256);
    assert_eq!((read(&mut mcu, CNTR), read(&mut mcu, SR)), (0, 1));
    run_to(&mut mcu, cen, 266);
    assert_eq!(read(&mut mcu, CNTR), 0);
}

/// RM0016 rev 14 section 19.6.1: CEN enables the counter, and section
/// 19.5: the prescaler is a counter of its own, which keeps its count.
#[test]
fn a_stopped_counter_keeps_its_count_and_its_prescaler() {
    let mut mcu = idle();
    write(&mut mcu, PSCR, 2);
    write(&mut mcu, EGR, 1);
    let cen = start(&mut mcu, 0);
    run_to(&mut mcu, cen, 10);
    write(&mut mcu, CR1, 0);
    assert_eq!(read(&mut mcu, CNTR), 2);
    run_to(&mut mcu, cen, 100);
    assert_eq!(read(&mut mcu, CNTR), 2);
    // Two cycles of the prescaler were left.
    let again = start(&mut mcu, 0);
    run_to(&mut mcu, again, 1);
    assert_eq!(read(&mut mcu, CNTR), 2);
    run_to(&mut mcu, again, 2);
    assert_eq!(read(&mut mcu, CNTR), 3);
}

/// DS6120 rev 15 table 10: TIM4's update interrupt is IRQ 23, its vector at
/// 0x8064. Its handler toggles PD5, so that the pin shows the overflows:
/// (124 + 1) × 2^7 cycles of 0.5 µs are 8 ms, RM0016 rev 14 section 19.5.
#[test]
fn the_update_interrupt_comes_every_arr_plus_1_ticks() {
    let mut mcu = chip(stm8_asm!(
        "int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int tim4\n\
         start: mov 0x5011, #0x20\n mov 0x5012, #0x22\n mov 0x5347, #7\n\
         mov 0x5348, #124\n mov 0x5345, #1\n clr 0x5344\n mov 0x5343, #1\n\
         mov 0x5340, #1\n rim\n jra .\n\
         tim4: bcpl 0x500F, #5\n bres 0x5344, #0\n iret"
    ));
    let deadline = mcu.time_of_cycle(0) + microsim_core::sim::Time::from_ms(50);
    assert_eq!(mcu.run_until(deadline), Ok(Stop::Deadline));
    let pd5 = mcu.pin("PD5").unwrap();
    let changes = mcu.nets().history(pd5).to_vec();
    // Low as an output, then the toggles.
    assert_eq!(changes[1].1, Level::Low, "{changes:?}");
    let toggles = &changes[2..];
    assert_eq!(toggles.len(), 6, "{changes:?}");
    for pair in toggles.windows(2) {
        assert_eq!(pair[1].0.as_ps() - pair[0].0.as_ps(), 8_000_000_000, "{changes:?}");
        assert_ne!(pair[0].1, pair[1].1);
    }
}

/// RM0016 rev 14 section 9.5: CLK_PCKENR1 bit 4 gates TIM4's fMASTER,
/// table 17. What its registers do without a clock is not described.
#[test]
fn tim4_with_its_clock_gated_off_faults() {
    let mut mcu = idle();
    write(&mut mcu, CLK_PCKENR1, 0xEF);
    assert_eq!(
        mcu.read(CNTR, Size::Byte),
        Err(in_u1(named(
            "TIM4",
            PeripheralFault::Unmodelled { what: "TIM4 with its clock gated off in CLK_PCKENR1" }
        )))
    );
}

/// RM0016 rev 14 section 9.5: "you have to disable properly the peripheral
/// using the appropriate bit, before stopping the corresponding clock".
/// Closing the gate of a counter that runs is a finding, and of a stopped
/// one is not.
#[test]
fn gating_off_the_clock_of_a_running_tim4_is_a_finding() {
    let mut mcu = idle();
    start(&mut mcu, 0);
    let Err(ComponentFault::Finding { kind, by, .. }) =
        mcu.write(CLK_PCKENR1, Size::Byte, 0xEF).map_err(of_u1)
    else {
        panic!("no finding");
    };
    assert_eq!((kind, by), (FindingKind::ClockStopped, "TIM4"));

    let mut mcu = idle();
    start(&mut mcu, 0);
    write(&mut mcu, CR1, 0);
    write(&mut mcu, CLK_PCKENR1, 0xEF);
}

/// RM0016 rev 14 section 9.5: a write that closes the gates of two
/// peripherals at work, TIM4 and UART1, is a finding about each, which
/// names it.
#[test]
fn gating_off_two_running_peripherals_names_each() {
    const UART1_BRR1: u32 = 0x5232;
    const UART1_CR2: u32 = 0x5235;
    const TEN: u32 = 1 << 3;
    let mut mcu = idle();
    mcu.sim.allow(FindingKind::ClockStopped);
    start(&mut mcu, 0);
    write(&mut mcu, UART1_BRR1, 0x0D);
    write(&mut mcu, UART1_CR2, TEN);
    write(&mut mcu, CLK_PCKENR1, 0xE7);
    let named: Vec<_> =
        mcu.sim.findings().iter().map(|finding| (finding.kind, finding.by)).collect();
    assert_eq!(named, [(FindingKind::ClockStopped, "UART1"), (FindingKind::ClockStopped, "TIM4")]);
}

/// RM0016 rev 14 section 9.5: clearing PCKEN14 stops fMASTER to TIM4, and
/// setting it starts it again. The counter holds behind the closed gate,
/// and counts on once it opens, each from the chip's next edge.
#[test]
fn tim4_holds_its_count_behind_a_closed_gate() {
    let mut mcu = idle();
    mcu.sim.allow(FindingKind::ClockStopped);
    let cen = start(&mut mcu, 0);
    run_to(&mut mcu, cen, 10);
    write(&mut mcu, CLK_PCKENR1, 0xEF);
    run_to(&mut mcu, cen, 30);
    write(&mut mcu, CLK_PCKENR1, 0xFF);
    assert_eq!(read(&mut mcu, CNTR), 10);
    run_to(&mut mcu, cen, 35);
    assert_eq!(read(&mut mcu, CNTR), 15);
}

/// What the model leaves out faults. RM0016 rev 14 sections 19.6.1 to
/// 19.6.9 give the reserved bits.
#[test]
fn what_is_not_modelled_faults() {
    let unmodelled = |what| Err(in_u1(named("TIM4", PeripheralFault::Unmodelled { what })));
    let mut mcu = idle();
    assert_eq!(mcu.write(CR1, Size::Byte, OPM), unmodelled("TIM4 one-pulse mode (OPM)"));
    assert_eq!(
        mcu.write(ARR, Size::Byte, 0),
        unmodelled("a TIM4 auto-reload value of 0, which RM0016 does not describe")
    );
    write(&mut mcu, ARR, 9);
    assert_eq!(mcu.write(CNTR, Size::Byte, 10), unmodelled("TIM4_CNTR set above TIM4_ARR"));
    write(&mut mcu, CNTR, 9);
    assert_eq!(
        mcu.write(ARR, Size::Byte, 8),
        unmodelled("TIM4_ARR set below TIM4_CNTR without preload")
    );
    for (addr, value, what) in [
        (CR1, 0x10, "setting a reserved bit of TIM4_CR1"),
        (IER, 0x02, "setting a reserved bit of TIM4_IER"),
        (EGR, 0x02, "setting a reserved bit of TIM4_EGR"),
        (PSCR, 0x08, "setting a reserved bit of TIM4_PSCR"),
    ] {
        assert_eq!(mcu.write(addr, Size::Byte, value), unmodelled(what));
    }
}

/// An STM8S105C6, whose TIM4 is in the compact layout, sleeping in WFI.
fn idle_stm8s105() -> Standalone {
    let config = Config::new(stm8s105::device()).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&parse_ihex(stm8_asm!("wfi")).unwrap()).unwrap();
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    mcu
}

/// RM0016 rev 14 section 19.6.10: "In some STM8S and STM8AF devices, TIM4
/// register locations at offset 0x01 and 0x02 are reserved. In this case the
/// TIM4_IER and subsequent registers in the TIM4 block are offset by 2 more
/// bytes." Table 43 gives the offsets without them, which DS5855 rev 16 table 8
/// has: TIM4_IER to TIM4_ARR at 0x5341 to 0x5346.
#[test]
fn in_the_compact_layout_the_registers_after_cr1_are_two_bytes_lower() {
    let mut mcu = idle_stm8s105();
    let (ier, sr, egr, cntr, pscr, arr) = (0x5341, 0x5342, 0x5343, 0x5344, 0x5345, 0x5346);
    assert_eq!(read(&mut mcu, arr), 0xFF);
    write(&mut mcu, ier, 1);
    write(&mut mcu, pscr, 1);
    write(&mut mcu, arr, 4);
    write(&mut mcu, egr, 1);
    assert_eq!((read(&mut mcu, ier), read(&mut mcu, pscr), read(&mut mcu, sr)), (1, 1, 1));
    write(&mut mcu, sr, 0);
    let cen = start(&mut mcu, 0);
    run_to(&mut mcu, cen, 2 * 3);
    assert_eq!(read(&mut mcu, cntr), 3);
    run_to(&mut mcu, cen, 2 * 5);
    assert_eq!((read(&mut mcu, cntr), read(&mut mcu, sr)), (0, 1));
    assert_eq!(
        mcu.read(0x5347, Size::Byte),
        Err(in_chip(stm8s105::PART, ComponentFault::BadDataAddress { addr: 0x5347 }))
    );
}
