//! TIM1's complementary outputs, dead time and break on an STM8S207MB, at
//! the 2 MHz of reset. CH1 is on PC1, CH1N on PH7, which only the LQFP80
//! has, and BKIN on PE3 (DS5839 rev 13 table 6). The tests set TIM1 up through
//! the debugger, at the core's cycle, while the core sleeps, and watch the
//! outputs at the pins.

use std::sync::OnceLock;

use microsim_asm::stm8_asm;
use microsim_core::PeripheralFault;
use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level};
use microsim_core::sim::{Stop, Time};
use microsim_loader::ihex_parse;

use crate::chip::{Config, Standalone};
use crate::halt::tests::{in_chip, named};
use crate::{Description, stm8s207};

/// The STM8S207MB, in an LQFP80.
fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| stm8s207::part("STM8S207MBT").unwrap())
}

/// TIM1's registers. DS5839 rev 13 table 9, RM0016 rev 14 table 39.
const CR1: u32 = 0x5250;
const IER: u32 = 0x5254;
const SR1: u32 = 0x5255;
const EGR: u32 = 0x5257;
const CCMR1: u32 = 0x5258;
const CCER1: u32 = 0x525C;
const ARRH: u32 = 0x5262;
const CCR1H: u32 = 0x5265;
const BKR: u32 = 0x526D;
const DTR: u32 = 0x526E;
const OISR: u32 = 0x526F;
const PC_CR1: u32 = 0x500D;
const PH_CR1: u32 = 0x5026;

/// TIM1's update, overflow, underflow, trigger and break interrupt. DS5839
/// rev 13 table 11.
const UPDATE_IRQ: u32 = 11;

// TIM1_CR1's bits. Section 17.7.1.
const ARPE: u32 = 1 << 7;
const CEN: u32 = 1 << 0;
// TIM1_SR1's, TIM1_IER's and TIM1_EGR's bits. Sections 17.7.5 to 17.7.8.
const UG: u32 = 1 << 0;
const BIF: u32 = 1 << 7;
const BIE: u32 = 1 << 7;
const BG: u32 = 1 << 7;
// TIM1_CCMRi in output mode: OCiM in bits 6:4, and OCiPE. Section 17.7.9.
const FORCE_INACTIVE: u32 = 0b100 << 4;
const FORCE_ACTIVE: u32 = 0b101 << 4;
const PWM1: u32 = 0b110 << 4;
const OCPE: u32 = 1 << 3;
// TIM1_CCER1's bits for channel 1. Section 17.7.13.
const CC1E: u32 = 1 << 0;
const CC1NE: u32 = 1 << 2;
// TIM1_BKR's bits. Section 17.7.30.
const MOE: u32 = 1 << 7;
const AOE: u32 = 1 << 6;
const BKP: u32 = 1 << 5;
const BKE: u32 = 1 << 4;
const OSSR: u32 = 1 << 3;
const OSSI: u32 = 1 << 2;
// TIM1_OISR's bits for channel 1. Section 17.7.32.
const OIS1: u32 = 1 << 0;
const OIS1N: u32 = 1 << 1;

/// The most cycles a test program runs.
const MAX_CYCLES: u64 = 10_000;

/// An STM8S207MB whose core sleeps in WFI, so that it can stop at any cycle,
/// with PC1 and PH7 push-pull while outputs and pulled up while inputs.
fn idle() -> Standalone {
    let config = Config::new(device()).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&ihex_parse(stm8_asm!("wfi")).unwrap()).unwrap();
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    write(&mut mcu, PC_CR1, 0x02);
    write(&mut mcu, PH_CR1, 0x80);
    mcu
}

fn write(mcu: &mut Standalone, addr: u32, value: u32) {
    mcu.write(addr, Size::Byte, value).unwrap();
}

fn read(mcu: &mut Standalone, addr: u32) -> u32 {
    mcu.read(addr, Size::Byte).unwrap()
}

/// Write a 16-bit register, the high byte first.
fn write16(mcu: &mut Standalone, high: u32, value: u32) {
    write(mcu, high, value >> 8);
    write(mcu, high + 1, value & 0xFF);
}

/// Run until `cycles` cycles after `from`.
fn run_to(mcu: &mut Standalone, from: u64, cycles: u64) {
    let deadline = mcu.time_of_cycle(from + cycles);
    assert_eq!(mcu.advance_to(deadline), Ok(Stop::Deadline));
}

/// The changes of `pin` after cycle `from`, by cycle after it.
fn changes(mcu: &Standalone, pin: &str, from: u64) -> Vec<(u64, Level)> {
    let net = mcu.pad(pin).unwrap();
    let clock = mcu.chip.clock();
    let start = mcu.time_of_cycle(from);
    let history = mcu.nets().history(net).iter().filter(|&&(time, _)| time > start);
    history.map(|&(time, level)| (clock.edge_at_or_after(time) - from, level)).collect()
}

/// The levels of OC1 and OC1N's pins, PC1 and PH7.
fn outputs(mcu: &Standalone) -> (Level, Level) {
    let level = |pin| mcu.nets().level(mcu.pad(pin).unwrap());
    (level("PC1"), level("PH7"))
}

/// Run a cycle, and give the levels of OC1 and OC1N then.
fn step(mcu: &mut Standalone) -> (Level, Level) {
    let now = mcu.cycles();
    run_to(mcu, now, 1);
    outputs(mcu)
}

/// A driver on BKIN's pin, PE3, which it drives high from now.
fn break_input(mcu: &mut Standalone) -> DriverId {
    let pe3 = mcu.pad("PE3").unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let driver = mcu.nets_mut().driver_add(pe3, bench, Electrical::PLACEHOLDER);
    drive(mcu, driver, Drive::High);
    driver
}

/// Drive `drive` with `driver` from the current cycle on.
fn drive(mcu: &mut Standalone, driver: DriverId, drive: Drive) {
    let now = mcu.time_of_cycle(mcu.cycles());
    mcu.driver_schedule(driver, drive, now);
}

/// Run channel 1 in PWM mode 1 with ARR = 19 and CCR1 = `ccr`, both outputs
/// enabled with the dead time of `dtr`, from 40 cycles before the cycle
/// that it gives.
fn complementary_pwm(mcu: &mut Standalone, ccr: u32, dtr: u32) -> u64 {
    write16(mcu, ARRH, 19);
    write16(mcu, CCR1H, ccr);
    write(mcu, CCMR1, PWM1 | OCPE);
    write(mcu, CCER1, CC1E | CC1NE);
    write(mcu, DTR, dtr);
    write(mcu, EGR, UG);
    write(mcu, BKR, MOE);
    let cen = mcu.cycles();
    write(mcu, CR1, ARPE | CEN);
    run_to(mcu, cen, 40);
    mcu.cycles()
}

/// RM0016 rev 14 section 17.5.7 and figure 73: with both outputs enabled,
/// OCi is OCiREF and OCiN its complement, each with its rising edge delayed
/// by the dead time, here 3 cycles: OC1 falls with OCiREF, and OC1N rises 3
/// cycles later.
#[test]
fn the_dead_time_delays_the_rising_edge_of_each_output() {
    let mut mcu = idle();
    let from = complementary_pwm(&mut mcu, 10, 3);
    run_to(&mut mcu, from, 41);
    let oc1 = changes(&mcu, "PC1", from);
    let fall = oc1.iter().find(|&&(_, level)| level == Level::Low).unwrap().0;
    let oc1: Vec<_> = oc1.into_iter().filter(|&(at, _)| at >= fall).collect();
    let oc1n: Vec<_> =
        changes(&mcu, "PH7", from).into_iter().filter(|&(at, _)| at > fall).collect();
    assert_eq!(oc1, [(fall, Level::Low), (fall + 13, Level::High), (fall + 20, Level::Low)]);
    assert_eq!(
        oc1n[..3],
        [(fall + 3, Level::High), (fall + 10, Level::Low), (fall + 23, Level::High)]
    );
}

/// RM0016 rev 14 figures 74 and 75: a pulse of OCiREF, or of its complement,
/// shorter than the dead time does not come out. CCR1 = 2 and a dead time of
/// 5 hold OC1 low, and OC1N low for 2 + 5 cycles a period. CCR1 = 18 does
/// the same with the outputs swapped.
#[test]
fn a_pulse_shorter_than_the_dead_time_is_lost() {
    for (ccr, pulse, held) in [(2, "PH7", "PC1"), (18, "PC1", "PH7")] {
        let mut mcu = idle();
        let from = complementary_pwm(&mut mcu, ccr, 5);
        run_to(&mut mcu, from, 45);
        assert_eq!(changes(&mcu, held, from), [], "CCR1 {ccr}");
        let pulses = changes(&mcu, pulse, from);
        let first = pulses.iter().position(|&(_, level)| level == Level::Low).unwrap();
        let low = pulses[first].0;
        let expected = [(low, Level::Low), (low + 7, Level::High), (low + 20, Level::Low)];
        assert_eq!(pulses[first..first + 3], expected, "CCR1 {ccr}");
    }
}

/// RM0016 rev 14 table 38, with MOE set: a channel with neither output
/// enabled leaves both pins to their ports, and so does OSSR then. With one
/// output enabled the other is disabled, or with OSSR set at its inactive
/// level, the "off state". OCiN alone is OCiREF, "not complemented"
/// (section 17.5.7, note). Disabled, the pins are pulled up.
#[test]
fn table_38_with_moe_set() {
    use Level::{High, Low};
    for (ccmr, ccer, ossr, expected) in [
        (FORCE_ACTIVE, 0, 0, (High, High)),
        (FORCE_INACTIVE, 0, OSSR, (High, High)),
        (FORCE_INACTIVE, CC1E, 0, (Low, High)),
        (FORCE_INACTIVE, CC1E, OSSR, (Low, Low)),
        (FORCE_ACTIVE, CC1NE, 0, (High, High)),
        (FORCE_ACTIVE, CC1NE, OSSR, (Low, High)),
        (FORCE_INACTIVE, CC1NE, 0, (High, Low)),
        (FORCE_ACTIVE, CC1E | CC1NE, 0, (High, Low)),
        (FORCE_INACTIVE, CC1E | CC1NE, 0, (Low, High)),
    ] {
        let mut mcu = idle();
        write(&mut mcu, CCMR1, ccmr);
        write(&mut mcu, CCER1, ccer);
        write(&mut mcu, BKR, MOE | ossr);
        assert_eq!(step(&mut mcu), expected, "CCMR1 {ccmr:#x}, CCER1 {ccer:#x}, OSSR {ossr}");
    }
}

/// RM0016 rev 14 table 38 and section 17.5.8: with MOE clear and OSSI clear
/// the outputs are disabled. With OSSI set, they go to their inactive levels
/// at once, then after the dead time to the levels of OISi and OISiN, even
/// OC1N with CC1NE clear (figure 78). The dead time is "a bit longer than
/// usual (around two 2 ck_tim clock cycles)" for the resynchronisation of
/// MOE: here 4 + 2 cycles.
#[test]
fn clearing_moe_takes_the_idle_levels_after_the_dead_time_with_ossi() {
    use Level::{High, Low};
    let mut mcu = idle();
    write(&mut mcu, CCMR1, FORCE_ACTIVE);
    write(&mut mcu, CCER1, CC1E | CC1NE);
    write(&mut mcu, BKR, MOE);
    assert_eq!(step(&mut mcu), (High, Low));
    write(&mut mcu, BKR, 0);
    assert_eq!(step(&mut mcu), (High, High), "both disabled, pulled up");

    for (ccer, ois, idle_levels) in
        [(CC1E | CC1NE, OIS1, (High, Low)), (CC1E, OIS1N, (Low, High)), (CC1NE, OIS1, (High, Low))]
    {
        let mut mcu = idle();
        write(&mut mcu, CCMR1, FORCE_ACTIVE);
        write(&mut mcu, CCER1, ccer);
        write(&mut mcu, DTR, 4);
        write(&mut mcu, OISR, ois);
        write(&mut mcu, BKR, MOE | OSSI);
        let now = mcu.cycles();
        run_to(&mut mcu, now, 10);
        write(&mut mcu, BKR, OSSI);
        let levels: Vec<_> = (0..7).map(|_| step(&mut mcu)).collect();
        assert_eq!(levels[..5], [(Low, Low); 5], "CCER1 {ccer:#x}: inactive first");
        assert_eq!(levels[5..], [idle_levels; 2], "CCER1 {ccer:#x}: then idle");
    }
}

/// RM0016 rev 14 section 17.5.8: the break acts "even if no clock is
/// provided to the timer", which the model does not: closing TIM1's gate,
/// PCKEN17, with BKE set faults.
#[test]
fn gating_off_tim1s_clock_with_its_break_enabled_faults() {
    let mut mcu = idle();
    break_input(&mut mcu);
    write(&mut mcu, BKR, BKE);
    let what = "stopping TIM1's clock with its break enabled (BKE)";
    assert_eq!(
        mcu.write(0x50C7, Size::Byte, 0x7F),
        Err(in_chip("STM8S207MBT", named("CLK", PeripheralFault::Unmodelled { what })))
    );
}

/// RM0016 rev 14 section 17.5.8: with BKE set, the break input at its active
/// level, low with BKP clear, clears MOE and sets BIF, which requests the
/// update interrupt with BIE (DS5839 rev 13 table 11). While it stays
/// active, "the MOE bit cannot be set ... In the meantime, the status flag
/// BIF cannot be cleared." Without OSSI the outputs are then disabled.
#[test]
fn the_break_input_clears_moe_while_it_is_active() {
    use Level::{High, Low};
    let mut mcu = idle();
    let bkin = break_input(&mut mcu);
    write(&mut mcu, CCMR1, FORCE_ACTIVE);
    write(&mut mcu, CCER1, CC1E | CC1NE);
    write(&mut mcu, IER, BIE);
    write(&mut mcu, BKR, MOE | BKE);
    assert_eq!(step(&mut mcu), (High, Low));
    assert_eq!(read(&mut mcu, SR1), 0);

    drive(&mut mcu, bkin, Drive::Low);
    assert_eq!(step(&mut mcu), (High, High), "disabled, pulled up");
    assert_eq!(read(&mut mcu, SR1), BIF);
    assert_eq!(read(&mut mcu, BKR), BKE);
    assert_ne!(mcu.chip.io.interrupts(mcu.cycles() + 1).low() & 1 << UPDATE_IRQ, 0);
    // The core, in WFI, would take it.
    write(&mut mcu, IER, 0);

    write(&mut mcu, BKR, MOE | BKE);
    write(&mut mcu, SR1, 0);
    assert_eq!((read(&mut mcu, BKR), read(&mut mcu, SR1)), (BKE, BIF), "held");
    assert_eq!(step(&mut mcu), (High, High));

    drive(&mut mcu, bkin, Drive::High);
    step(&mut mcu);
    write(&mut mcu, SR1, 0);
    write(&mut mcu, BKR, MOE | BKE);
    assert_eq!((read(&mut mcu, BKR), read(&mut mcu, SR1)), (MOE | BKE, 0));
    assert_eq!(step(&mut mcu), (High, Low));
}

/// RM0016 rev 14 section 17.7.30: BKP set makes the break input active
/// high, and BKE clear leaves it alone. The break acts on the level, so that
/// setting BKE with the input active breaks at once (section 17.5.8).
#[test]
fn bkp_selects_the_break_inputs_active_level() {
    let mut mcu = idle();
    let bkin = break_input(&mut mcu);
    write(&mut mcu, BKR, MOE);
    step(&mut mcu);
    assert_eq!((read(&mut mcu, BKR), read(&mut mcu, SR1)), (MOE, 0), "BKE clear");
    write(&mut mcu, BKR, MOE | BKE | BKP);
    assert_eq!((read(&mut mcu, BKR), read(&mut mcu, SR1)), (BKE | BKP, BIF), "high is active");

    drive(&mut mcu, bkin, Drive::Low);
    step(&mut mcu);
    write(&mut mcu, SR1, 0);
    write(&mut mcu, BKR, MOE | BKE | BKP);
    step(&mut mcu);
    assert_eq!((read(&mut mcu, BKR), read(&mut mcu, SR1)), (MOE | BKE | BKP, 0));
}

/// RM0016 rev 14 sections 17.5.8 and 17.7.30: with AOE, "the MOE bit is
/// automatically set again at the next UEV", here the overflow of ARR = 9,
/// once the break input is inactive. BG breaks as the input does: "The MOE
/// bit is cleared and BIF flag is set" (section 17.7.8).
#[test]
fn aoe_sets_moe_again_at_the_next_update_event() {
    let mut mcu = idle();
    let bkin = break_input(&mut mcu);
    write16(&mut mcu, ARRH, 9);
    write(&mut mcu, BKR, MOE | AOE | BKE);
    let cen = mcu.cycles();
    write(&mut mcu, CR1, CEN);
    run_to(&mut mcu, cen, 2);
    write(&mut mcu, EGR, BG);
    assert_eq!((read(&mut mcu, BKR), read(&mut mcu, SR1)), (AOE | BKE, BIF));
    run_to(&mut mcu, cen, 9);
    assert_eq!(read(&mut mcu, BKR), AOE | BKE, "before the overflow");
    run_to(&mut mcu, cen, 10);
    assert_eq!(read(&mut mcu, BKR), MOE | AOE | BKE, "at the overflow");

    drive(&mut mcu, bkin, Drive::Low);
    run_to(&mut mcu, cen, 25);
    assert_eq!(read(&mut mcu, BKR), AOE | BKE, "not while the input is active");
    drive(&mut mcu, bkin, Drive::High);
    run_to(&mut mcu, cen, 29);
    assert_eq!(read(&mut mcu, BKR), AOE | BKE);
    run_to(&mut mcu, cen, 30);
    assert_eq!(read(&mut mcu, BKR), MOE | AOE | BKE);
}

/// RM0016 rev 14 section 17.7.30, LOCK: "The LOCK bits can be written only
/// once after reset. Once the TIM1_BKR register has been written, their
/// content is frozen until the next reset." A first write of LOCK other than
/// 0 faults, as the lock is not modelled. A later one leaves it at 0.
#[test]
fn lock_is_taken_from_the_first_write_of_bkr() {
    let mut mcu = idle();
    assert_eq!(
        mcu.write(BKR, Size::Byte, 0x01),
        Err(in_chip(
            "STM8S207MBT",
            named("TIM1", PeripheralFault::Unmodelled { what: "TIM1's write protection (LOCK)" })
        ))
    );
    let mut mcu = idle();
    write(&mut mcu, BKR, MOE);
    write(&mut mcu, BKR, MOE | 0x03);
    assert_eq!(read(&mut mcu, BKR), MOE);
    write(&mut mcu, DTR, 0x10);
    assert_eq!(read(&mut mcu, DTR), 0x10, "not locked");
}

/// RM0016 rev 14 section 17.5.8: "OCi and OCiN cannot be driven to their
/// active level together", and table 38 assumes "that OISi and OISiN do not
/// correspond with OCi and OCiN in active state". Idle levels that do, with
/// MOE clear and OSSI set, fault.
#[test]
fn idle_levels_active_on_both_outputs_fault() {
    let mut mcu = idle();
    write(&mut mcu, CCER1, CC1E | CC1NE);
    write(&mut mcu, BKR, OSSI);
    assert_eq!(
        mcu.write(OISR, Size::Byte, OIS1 | OIS1N),
        Err(in_chip(
            "STM8S207MBT",
            named(
                "TIM1",
                PeripheralFault::Unmodelled {
                    what: "TIM1's OISi and OISiN both at the active level with OSSI"
                }
            )
        ))
    );
}

/// Drives complementary PWM on CH1 and CH1N with ARR = 19, CCR1 = 10 and a
/// dead time of 3 cycles, with the break input enabled, active low, and
/// sleeps.
const COMPLEMENTARY_PWM: &str = stm8_asm!(
    "
        int start
    start:
        mov 0x500D, #0x02   ; PC_CR1: PC1 push-pull
        mov 0x5026, #0x80   ; PH_CR1: PH7 push-pull
        mov 0x5017, #0x08   ; PE_CR1: PE3 pulled up
        mov 0x5262, #0x00   ; TIM1_ARRH
        mov 0x5263, #0x13   ; TIM1_ARRL: 19
        mov 0x5265, #0x00   ; TIM1_CCR1H
        mov 0x5266, #0x0A   ; TIM1_CCR1L: 10
        mov 0x5258, #0x68   ; TIM1_CCMR1: PWM mode 1, preload
        mov 0x525C, #0x05   ; TIM1_CCER1: CC1E, CC1NE
        mov 0x526E, #0x03   ; TIM1_DTR: 3 cycles
        mov 0x526D, #0x90   ; TIM1_BKR: MOE, BKE
        mov 0x5250, #0x81   ; TIM1_CR1: ARPE, CEN
    sleep:
        wfi
        jra sleep
    "
);

/// Firmware drives complementary PWM with dead time, and a break input
/// stops it: OC1 and OC1N are never high together, each rises 3 cycles
/// after the other falls, and once BKIN is pulled low both are disabled and
/// pulled up at once, with BIF set. RM0016 rev 14 sections 17.5.7 and
/// 17.5.8.
#[test]
fn firmware_drives_complementary_pwm_that_a_break_stops() {
    let config = Config::new(device()).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&ihex_parse(COMPLEMENTARY_PWM).unwrap()).unwrap();
    let pe3 = mcu.pad("PE3").unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let bkin = mcu.nets_mut().driver_add(pe3, bench, Electrical::PLACEHOLDER);
    mcu.driver_schedule(bkin, Drive::Low, Time::from_us(200));
    assert_eq!(mcu.advance_to(Time::from_us(250)), Ok(Stop::Deadline));
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());

    // From 50 µs, once the PWM runs, to the break at 200 µs, 100 cycles
    // before the end.
    let pwm = 100;
    let broke = mcu.cycles() - 100;
    let mut oc1 = changes(&mcu, "PC1", pwm);
    let mut oc1n = changes(&mcu, "PH7", pwm);
    let after = |edges: &mut Vec<(u64, Level)>| {
        let split = edges.partition_point(|&(at, _)| at + pwm < broke);
        edges.split_off(split)
    };
    let (oc1_after, oc1n_after) = (after(&mut oc1), after(&mut oc1n));
    assert!(oc1.len() >= 8 && oc1n.len() >= 8, "{oc1:?} {oc1n:?}");
    for (falls, rises) in [(&oc1, &oc1n), (&oc1n, &oc1)] {
        for &(at, _) in falls.iter().filter(|&&(_, level)| level == Level::Low) {
            let rise = rises.iter().find(|&&(r, _)| r > at).filter(|&&(r, _)| r + pwm < broke);
            if let Some(&(r, level)) = rise {
                assert_eq!((r - at, level), (3, Level::High), "{oc1:?} {oc1n:?}");
            }
        }
    }
    let mut both = oc1.iter().chain(&oc1n).map(|&(at, _)| at).collect::<Vec<_>>();
    both.sort();
    let level_at = |edges: &[(u64, Level)], at| {
        edges.iter().take_while(|&&(e, _)| e <= at).last().map(|&(_, level)| level)
    };
    for at in both {
        let levels = (level_at(&oc1, at), level_at(&oc1n, at));
        assert_ne!(levels, (Some(Level::High), Some(Level::High)), "at {at}");
    }
    let stopped = |edges: &[(u64, Level)]| edges.iter().all(|&(_, level)| level == Level::High);
    assert!(stopped(&oc1_after) && stopped(&oc1n_after), "{oc1_after:?} {oc1n_after:?}");
    assert_eq!(outputs(&mcu), (Level::High, Level::High));
    assert_eq!(read(&mut mcu, SR1) & BIF, BIF);
    assert_eq!(read(&mut mcu, BKR), BKE);
}
