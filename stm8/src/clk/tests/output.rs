//! The clock output on CLK_CCO: PC4 on the STM8S103F3 (DS6120 rev 15 table 6).
//! The chip runs an endless loop, and the test writes its registers, as a
//! debugger would. It starts on the HSI over 8, 2 MHz.

use microsim_core::sim::net::Wave;

use super::*;
use crate::chip::Mcu;

const ICKR_ADDR: u32 = 0x50C0;
const CKDIVR_ADDR: u32 = 0x50C6;
const CCOR_ADDR: u32 = 0x50C9;
const PC_CR1: u32 = 0x500D;
const PC4: u32 = 1 << 4;

const MHZ: u64 = 1_000_000;

const fn us(us: u64) -> Time {
    Time::from_us(us)
}

fn write(mcu: &mut Standalone, addr: u32, value: u32) {
    mcu.write(addr, Size::Byte, value).unwrap();
}

/// CLK_CCOR with CCOSEL `select` and CCOEN set.
fn on(select: u32) -> u32 {
    select << 1 | 1
}

/// An STM8S103F3 with an 8 MHz crystal and PC4 push-pull or pulled up, after
/// 10 µs.
fn output_chip() -> Standalone {
    let mut mcu = chip(stm8_asm!("jra ."));
    write(&mut mcu, PC_CR1, PC4);
    run(&mut mcu, us(10));
    mcu
}

/// Let `time` pass.
fn wait(mcu: &mut Standalone, time: Time) {
    let until = mcu.now() + time;
    run(mcu, until);
}

/// The clock on `pin`, if it carries one, as its frequency over its divider.
fn clock_on(mcu: &Standalone, pin: &str) -> Option<(u64, u32)> {
    let clock = mcu.nets().wave(mcu.pin(pin).unwrap()).clock()?;
    Some((clock.frequency().as_hz(), clock.divider()))
}

/// The rising edges of PC4 from `from` to `to`.
fn rises(mcu: &Standalone, from: Time, to: Time) -> Vec<Time> {
    let changes = mcu.nets().changes_in(mcu.pin("PC4").unwrap(), from..to);
    changes.filter(|change| change.to == Level::High).map(|change| change.time).collect()
}

/// RM0016 rev 14 section 9.9.10 lists CCOSEL's values. fCPU is fMASTER
/// here, 2 MHz, and fHSIDIV is too.
#[test]
fn ccosel_selects_the_clock_on_the_pin() {
    let expected = [
        (0b0000, 2 * MHZ),
        (0b0010, 8 * MHZ),
        (0b0100, 2 * MHZ),
        (0b0101, MHZ),
        (0b0110, MHZ / 2),
        (0b0111, MHZ / 4),
        (0b1000, MHZ / 8),
        (0b1001, MHZ / 16),
        (0b1010, MHZ / 32),
        (0b1011, 16 * MHZ),
        (0b1100, 2 * MHZ),
        (0b1101, 2 * MHZ),
        (0b1110, 2 * MHZ),
        (0b1111, 2 * MHZ),
    ];
    for (select, hz) in expected {
        let mut mcu = output_chip();
        write(&mut mcu, CCOR_ADDR, on(select));
        wait(&mut mcu, Time::from_ms(2));
        let from = mcu.now();
        wait(&mut mcu, Time::from_ms(1));
        let edges = rises(&mcu, from, from + Time::from_ms(1)).len() as u64;
        assert!(edges.abs_diff(hz / 1_000) <= 1, "{select:#06b}: {edges} edges in 1 ms");
    }
}

/// RM0016 rev 14 section 9.9.10: 0001 is fLSI, 128 kHz (DS6120 rev 15 table
/// 35). Section 9.9.1: LSIEN is set by hardware "When LSI is selected as the
/// active CCO source", and "cannot be cleared" then.
#[test]
fn the_lsi_is_output_and_kept_on() {
    let mut mcu = output_chip();
    write(&mut mcu, CCOR_ADDR, on(0b0001));
    write(&mut mcu, ICKR_ADDR, 0x01);
    wait(&mut mcu, Time::from_ms(1));
    assert_eq!(read(&mut mcu, ICKR_ADDR), 0x1B);
    assert_eq!(clock_on(&mcu, "PC4"), Some((128_000, 1)));
    let from = mcu.now();
    wait(&mut mcu, Time::from_ms(10));
    assert_eq!(rises(&mcu, from, from + Time::from_ms(10)).len(), 1_280);
}

/// RM0016 rev 14 section 9.9.10: 0011 is reserved.
#[test]
fn the_reserved_value_of_ccosel_is_undefined_once_the_output_is_on() {
    let mut mcu = output_chip();
    write(&mut mcu, CCOR_ADDR, 0b0011 << 1);
    let what = "the clock output with the reserved value 0b0011 of CLK_CCOR.CCOSEL";
    assert_eq!(refused(&mut mcu, CCOR_ADDR, on(0b0011)), undefined(what));
}

/// The chip's fault as `value` is written to `addr`.
fn refused(mcu: &mut Standalone, addr: u32, value: u32) -> ComponentFault {
    halt::tests::of_u1(mcu.write(addr, Size::Byte, value).unwrap_err())
}

fn undefined(what: &'static str) -> ComponentFault {
    named("CLK", PeripheralFault::Undefined { what })
}

/// The edges of fMASTER and fCPU are the chip's own, of fCPU also with CPUDIV,
/// here 4.
#[test]
fn fmaster_and_fcpu_are_output_with_the_chips_edges() {
    let mut mcu = output_chip();
    write(&mut mcu, CCOR_ADDR, on(0b1100));
    wait(&mut mcu, us(10));
    let from = mcu.now();
    wait(&mut mcu, us(10));
    let cycle = mcu.chip.clock().edge_at_or_after(from);
    let edges = rises(&mcu, from, from + us(5));
    let cycles: Vec<_> = (cycle..cycle + 10).map(|cycle| mcu.time_of_cycle(cycle)).collect();
    assert_eq!(edges, cycles);

    let mut mcu = output_chip();
    write(&mut mcu, CKDIVR_ADDR, 0x1A);
    write(&mut mcu, CCOR_ADDR, on(0b0100));
    wait(&mut mcu, us(20));
    assert_eq!(clock_on(&mcu, "PC4"), Some((2 * MHZ, 4)));
    let clock = mcu.chip.shared::<Shared>().cpu_clock.clone();
    for rise in rises(&mcu, us(20), us(30)) {
        let cycle = mcu.chip.clock().edge_at_or_after(rise);
        assert_eq!((mcu.time_of_cycle(cycle), clock.next_edge(cycle)), (rise, cycle));
    }
}

/// RM0016 rev 14 section 9.7: "The CCO automatically activates the target
/// oscillator if needed. The CCORDY bit is set when the chosen clock is ready",
/// and CCOBSY as the output is enabled. Section 9.9.10: they are bits 5 and 6.
#[test]
fn ccordy_rises_with_the_hse_that_the_output_starts() {
    let mut mcu = output_chip();
    write(&mut mcu, CCOR_ADDR, on(0b0010));
    let ready = mcu.now() + TYPICAL_START_UP + STABILISATION;
    assert_eq!(read(&mut mcu, ECKR_ADDR), 0x01);
    run(&mut mcu, ready - us(5));
    assert_eq!(read(&mut mcu, CCOR_ADDR), 0x40 | on(0b0010));
    assert_eq!(clock_on(&mcu, "PC4"), None);
    run(&mut mcu, ready + us(5));
    assert_eq!(read(&mut mcu, CCOR_ADDR), 0x60 | on(0b0010));
    assert_eq!(clock_on(&mcu, "PC4"), Some((8 * MHZ, 1)));
    // Section 9.9.2: HSEEN "cannot be cleared when HSE is selected [...] as the
    // active CCO source".
    write(&mut mcu, ECKR_ADDR, 0x00);
    assert_eq!(read(&mut mcu, ECKR_ADDR), 0x03);
    write(&mut mcu, CCOR_ADDR, 0x00);
    wait(&mut mcu, us(5));
    write(&mut mcu, ECKR_ADDR, 0x00);
    assert_eq!(read(&mut mcu, ECKR_ADDR), 0x00);
}

/// RM0016 rev 14 section 9.7: "Both CCOBSY and CCORDY remain at 1 till the
/// shut down is completed", which is "relatively long" with a clock that is
/// slow compared to fCPU, here fCPU over 64, with a period of 32 µs.
#[test]
fn the_output_ends_its_high_half_before_it_is_off() {
    let mut mcu = output_chip();
    write(&mut mcu, CCOR_ADDR, on(0b1010));
    wait(&mut mcu, us(100));
    let last = *rises(&mcu, Time::ZERO, mcu.now()).last().unwrap();
    let next = last + us(32);
    run(&mut mcu, next + us(4));
    write(&mut mcu, CCOR_ADDR, 0b1010 << 1);
    assert_eq!(read(&mut mcu, CCOR_ADDR), 0x60 | 0b1010 << 1);
    run(&mut mcu, next + us(14));
    assert_eq!(read(&mut mcu, CCOR_ADDR), 0x60 | 0b1010 << 1);
    run(&mut mcu, next + us(18));
    assert_eq!(read(&mut mcu, CCOR_ADDR), 0b1010 << 1);
    // The port has its pin again, an input that is pulled up, which it takes at
    // the end of the high half that began at `next`.
    let pc4 = mcu.pin("PC4").unwrap();
    assert_eq!(mcu.nets().wave(pc4), Wave::Steady(Level::High));
    assert_eq!(mcu.nets().stretch_at(pc4, next + us(18)).0, next);
}

/// RM0016 rev 14 section 9.7: "As long as the CCOBSY bit is set, the CCOSEL
/// bits are write protected."
#[test]
fn ccosel_is_write_protected_while_the_output_starts() {
    let mut mcu = output_chip();
    write(&mut mcu, CCOR_ADDR, on(0b0010));
    write(&mut mcu, CCOR_ADDR, on(0b1100));
    assert_eq!(read(&mut mcu, CCOR_ADDR), 0x40 | on(0b0010));
}

/// RM0016 rev 14 section 9.7 has CCOBSY set, and so CCOSEL protected, until the
/// shut down is completed, and section 9.9.10 only until the clock is enabled.
#[test]
fn another_ccosel_while_the_clock_is_output_faults() {
    let mut mcu = output_chip();
    write(&mut mcu, CCOR_ADDR, on(0b1100));
    wait(&mut mcu, us(5));
    let what = "changing CLK_CCOR.CCOSEL while the clock is output, on which RM0016 rev 14 \
                sections 9.7 and 9.9.10 disagree";
    assert_eq!(refused(&mut mcu, CCOR_ADDR, on(0b1011)), unmodelled_in("CLK", what));
    // Clearing CCOEN with it is how the register is put back.
    let mut mcu = output_chip();
    write(&mut mcu, CCOR_ADDR, on(0b1100));
    wait(&mut mcu, us(5));
    write(&mut mcu, CCOR_ADDR, 0x00);
    wait(&mut mcu, us(5));
    assert_eq!(clock_on(&mcu, "PC4"), None);
}

/// No high or low half is shorter than one of the faster clock's, as HSIDIV
/// takes fMASTER from 2 to 16 MHz and back.
#[test]
fn the_output_follows_hsidiv_without_a_short_pulse() {
    for select in [0b0000, 0b0100, 0b1100] {
        let mut mcu = output_chip();
        write(&mut mcu, CCOR_ADDR, on(select));
        wait(&mut mcu, us(10));
        write(&mut mcu, CKDIVR_ADDR, 0x00);
        wait(&mut mcu, us(10));
        let faster = clock_on(&mcu, "PC4").unwrap();
        assert_eq!(faster, (16 * MHZ, 1), "{select:#06b}");
        write(&mut mcu, CKDIVR_ADDR, 0x18);
        wait(&mut mcu, us(10));
        let slower = clock_on(&mcu, "PC4").unwrap();
        assert_eq!(slower.0 / u64::from(slower.1), 2 * MHZ, "{select:#06b}");
        let changes = mcu.nets().changes_in(mcu.pin("PC4").unwrap(), us(12)..us(38));
        let times: Vec<_> = changes.map(|change| change.time).collect();
        let shortest = times.windows(2).map(|pair| pair[1] - pair[0]).min();
        assert_eq!(shortest, Some(Time::from_ps(31_250)), "{select:#06b}");
    }
}

/// fMASTER is the HSE after the switch, on whose edges the output goes on.
#[test]
fn fmaster_is_output_across_a_switch_of_the_master_clock() {
    let mut mcu = chip(AUTOMATIC);
    write(&mut mcu, PC_CR1, PC4);
    write(&mut mcu, CCOR_ADDR, on(0b1100));
    run(&mut mcu, Time::from_ms(1));
    assert_eq!(clock_on(&mcu, "PC4"), Some((2 * MHZ, 1)));
    run(&mut mcu, Time::from_ms(2));
    assert_eq!(clock_on(&mcu, "PC4"), Some((8 * MHZ, 1)));
    let rise = rises(&mcu, us(1_990), us(1_999))[0];
    let cycle = mcu.chip.clock().edge_at_or_after(rise);
    assert_eq!(mcu.time_of_cycle(cycle), rise);
}

/// RM0016 rev 14 section 9.7: the pin "must be set at 1 in the corresponding
/// Px_CR1 register".
#[test]
fn the_clock_output_on_a_pin_with_cr1_clear_is_undefined() {
    let mut mcu = chip(stm8_asm!("jra ."));
    mcu.write(CCOR_ADDR, Size::Byte, on(0b1100)).unwrap();
    let what = "a clock output on a pin whose Px_CR1 bit is clear";
    let fault = named("PC", PeripheralFault::Undefined { what });
    assert_eq!(fault_by(&mut mcu, us(10)), fault);
}

/// DS5839 rev 13 tables 6 and 13: CLK_CCO is on PE0 of the STM8S207, and on
/// PD0 with AFR2 set.
#[test]
fn the_clock_output_follows_the_remapping() {
    const OPT2: u32 = 0x4803;
    const PD_CR1: u32 = 0x5012;
    const PE_CR1: u32 = 0x5017;
    for (afr, pin, other) in [(0, "PE0", "PD0"), (1 << 2, "PD0", "PE0")] {
        let mut mcu = bare_chip(stm8s207::device(), stm8_asm!("jra ."));
        program_option(&mut mcu, OPT2, afr);
        mcu.reset(Reset::External).unwrap();
        write(&mut mcu, PD_CR1, 1);
        write(&mut mcu, PE_CR1, 1);
        write(&mut mcu, CCOR_ADDR, on(0b0101));
        wait(&mut mcu, us(20));
        assert_eq!(clock_on(&mcu, pin), Some((2 * MHZ, 2)));
        assert_eq!(clock_on(&mcu, other), None);
    }
}

/// RM0016 rev 14 section 10.2.2 stops the master clock, and says nothing of the
/// output.
#[test]
fn halt_mode_with_the_clock_output_on_faults() {
    let mut mcu = chip(HALTING_ON_THE_HSE);
    write(&mut mcu, PC_CR1, PC4);
    write(&mut mcu, CCOR_ADDR, on(0b1100));
    let what = "Halt or Active-halt mode with the clock output on (CLK_CCOR.CCOEN), which RM0016 \
                rev 14 does not describe";
    assert_eq!(fault_by(&mut mcu, Time::from_ms(5)), unmodelled_in("CLK", what));
}

/// RM0016 rev 14 section 9.9.10: CCOR resets to 0x00.
#[test]
fn a_reset_ends_the_clock_output() {
    let mut mcu = output_chip();
    write(&mut mcu, CCOR_ADDR, on(0b1100));
    wait(&mut mcu, us(5));
    mcu.reset(Reset::External).unwrap();
    wait(&mut mcu, us(5));
    assert_eq!(read(&mut mcu, CCOR_ADDR), 0x00);
    assert_eq!(clock_on(&mcu, "PC4"), None);
}

/// U1's CLK_CCO is on U2's OSCIN, which runs from it with OPT4's EXTCLK set.
/// U2 has fMASTER's edges, 2 MHz, and then runs at half of that, as U1's fCPU
/// over 2.
#[test]
fn one_chip_runs_from_the_clock_output_of_another() {
    for (select, hz) in [(0b1100, 2 * MHZ), (0b0101, MHZ)] {
        let mut mcu = output_chip();
        write(&mut mcu, CCOR_ADDR, on(select));
        wait(&mut mcu, us(10));
        let (u1, wire, rails) = (mcu.id, mcu.pin("PC4").unwrap(), mcu.rails);
        let config = Config::new(stm8s103::device()).params(Param::Typical).skip_start_up();
        let u2 = Mcu::builder("U2", config).connect("PA1", wire).rails(rails);
        let u2 = u2.load(&parse_ihex(AUTOMATIC).unwrap());
        mcu.id = u2.build(&mut mcu.sim).unwrap();
        program_option(&mut mcu, 0x4807, 0x08);
        mcu.reset(Reset::External).unwrap();
        wait(&mut mcu, Time::from_ms(1));
        assert_eq!(read(&mut mcu, CMSR_ADDR), 0xB4);
        assert_eq!(mcu.chip.clock().hz(), hz);
        let time = mcu.time_of_cycle(mcu.cycles());
        mcu.id = u1;
        let cycle = mcu.chip.clock().edge_at_or_after(time);
        assert_eq!(mcu.time_of_cycle(cycle), time);
    }
}
