//! Halt mode on an STM8S103F3 at the 2 MHz of reset. The programs run from
//! 0x8000, where reset goes, with a vector table for port D's interrupt,
//! IRQ 6, which a falling edge on PD3 raises, with PD3 pulled up. Its
//! handler counts at 0x0000 and marks the moment it runs on PD2, a
//! push-pull output, as is PD4, on which a program may mark a moment of its
//! own.

use microsim_asm::stm8_asm;
use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level};
use microsim_core::sim::{Stop, Time};
use microsim_core::{Component, ComponentFault, ComponentId, Fault, FindingKind, PeripheralFault};
use microsim_loader::ihex_parse;

use super::{ACTIVE_HALT_NAME, HALT_NAME};
use crate::chip::{Config, Standalone, wake_lines};
use crate::rst::IWDGF;
use crate::{Description, stm8s003, stm8s103, stm8s105, stm8s207};

/// The time of PD3's falling edge in the tests.
pub(crate) const EDGE: Time = Time::from_ms(1);

/// The longest the handler takes from its vector to marking PD2, at 0.5 µs
/// a cycle.
pub(crate) const SLACK: Time = Time::from_us(5);

/// A chip of `device` running `hex`, starting at once. The program pulls
/// PD3 up.
fn chip_of(device: &'static Description, hex: &str) -> Standalone {
    let config = Config::new(device).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&ihex_parse(hex).unwrap()).unwrap();
    mcu
}

/// A driver on the chip's pin `name`, as something on the board.
pub(crate) fn driver(mcu: &mut Standalone, bench: ComponentId, name: &str) -> DriverId {
    let net = mcu.pad(name).unwrap();
    mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER)
}

/// An STM8S103F3 running `hex`, as [`chip_of`].
fn chip(hex: &str) -> Standalone {
    chip_of(stm8s103::device(), hex)
}

/// Run `mcu` to `time`.
pub(crate) fn run(mcu: &mut Standalone, time: Time) {
    assert_eq!(mcu.advance_to(time), Ok(Stop::Deadline));
}

/// Drive PD3 low at [`EDGE`], with the driver that it gives.
pub(crate) fn fall_at_edge(mcu: &mut Standalone, bench: ComponentId) -> DriverId {
    let pd3 = driver(mcu, bench, "PD3");
    mcu.driver_schedule(pd3, Drive::Low, EDGE);
    pd3
}

/// When the pin `name` went high, if it did.
pub(crate) fn marked(mcu: &Standalone, name: &str) -> Option<Time> {
    let pin = mcu.pad(name).unwrap();
    let history = mcu.nets().history(pin);
    history.iter().find(|&&(_, level)| level == Level::High).map(|&(time, _)| time)
}

pub(crate) fn read(mcu: &mut Standalone, addr: u32) -> u32 {
    mcu.read(addr, Size::Byte).unwrap()
}

/// The fault that `mcu` stops with by `time`, which must be one of U1, the
/// chip under test.
pub(crate) fn fault_by(mcu: &mut Standalone, time: Time) -> ComponentFault {
    of_u1(mcu.advance_to(time).unwrap_err())
}

/// The fault of U1, the chip under test, that `fault` is.
pub(crate) fn of_u1(fault: Fault) -> ComponentFault {
    let Fault::Component { component, fault } = fault else { panic!("not U1's: {fault}") };
    assert_eq!(component.reference, "U1");
    fault
}

/// `fault` in U1, the chip `part` under test, such as [`stm8s105::PART`].
pub(crate) fn in_chip(part: &str, fault: ComponentFault) -> Fault {
    let component = Component { reference: "U1".into(), value: Some(part.into()) };
    Fault::Component { component, fault }
}

/// `fault` in U1, the STM8S103F3 under test.
pub(crate) fn in_u1(fault: ComponentFault) -> Fault {
    in_chip(stm8s103::PART, fault)
}

/// A fault that a peripheral of the model meets, naming it.
pub(crate) fn unmodelled_in(peripheral: &str, what: &'static str) -> ComponentFault {
    named(peripheral, PeripheralFault::Unmodelled { what })
}

/// `fault` in `peripheral`, as the chip names it.
pub(crate) fn named(peripheral: &str, fault: PeripheralFault) -> ComponentFault {
    ComponentFault::Peripheral { peripheral: peripheral.into(), fault }
}

/// RM0016 rev 14 section 10.2.2: in Halt mode "the master clock is
/// stopped", and an external interrupt wakes the chip. Section 6.4: with
/// CFG_GCR.AL clear, the handler's IRET goes back to the program after
/// HALT.
#[test]
fn halt_sleeps_until_an_external_interrupt_wakes_the_chip() {
    let mut mcu = chip(stm8_asm!(
        "int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int pd\n\
         start: mov 0x0000, #0\n mov 0x50A0, #0x80\n mov 0x5011, #0x14\n\
         mov 0x5012, #0x1E\n mov 0x5013, #0x08\n\
         halt\n mov 0x0001, #0x42\n loop: jra loop\n\
         pd: bset 0x500F, #2\n inc 0x0000\n iret"
    ));
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    fall_at_edge(&mut mcu, bench);
    run(&mut mcu, EDGE);
    assert_eq!((read(&mut mcu, 0x0000), read(&mut mcu, 0x0001)), (0, 0));
    run(&mut mcu, Time::from_ms(2));
    assert_eq!((read(&mut mcu, 0x0000), read(&mut mcu, 0x0001)), (1, 0x42));
}

/// DS6120 rev 15 table 29: tWU(H) is 54 µs typical with the flash in
/// power-down mode, as FLASH_CR1.HALT clear has it (RM0016 rev 14 section
/// 4.8.1), "measured from interrupt event to interrupt vector fetch".
#[test]
fn the_chip_wakes_t_wu_h_after_the_edge_with_the_flash_powered_down() {
    let mut mcu = chip(stm8_asm!(
        "int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int pd\n\
         start: mov 0x0000, #0\n mov 0x50A0, #0x80\n mov 0x5011, #0x14\n\
         mov 0x5012, #0x1E\n mov 0x5013, #0x08\n\
         halt\n loop: jra loop\n\
         pd: bset 0x500F, #2\n inc 0x0000\n iret"
    ));
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    fall_at_edge(&mut mcu, bench);
    run(&mut mcu, Time::from_ms(2));
    let woken = marked(&mcu, "PD2").unwrap() - EDGE;
    let t_wu = Time::from_us(54);
    assert!(woken >= t_wu && woken <= t_wu + SLACK, "{woken}");
}

/// DS6120 rev 15 table 29: tWU(H) is 52 µs typical with the flash in
/// operating mode, as FLASH_CR1.HALT set has it.
#[test]
fn the_chip_wakes_t_wu_h_after_the_edge_with_the_flash_operating() {
    let mut mcu = chip(stm8_asm!(
        "int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int pd\n\
         start: mov 0x0000, #0\n mov 0x50A0, #0x80\n mov 0x5011, #0x14\n\
         mov 0x5012, #0x1E\n mov 0x5013, #0x08\n\
         mov 0x505A, #0x08\n halt\n loop: jra loop\n\
         pd: bset 0x500F, #2\n inc 0x0000\n iret"
    ));
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    fall_at_edge(&mut mcu, bench);
    run(&mut mcu, Time::from_ms(2));
    let woken = marked(&mcu, "PD2").unwrap() - EDGE;
    let t_wu = Time::from_us(52);
    assert!(woken >= t_wu && woken <= t_wu + SLACK, "{woken}");
}

/// RM0016 rev 14 section 6.3: with an interrupt that "occurs while the
/// HALT instruction is executing", "the HALT instruction is completed" and
/// the chip wakes after tWU(H). One latched while the core masked
/// interrupts does so as HALT sets level 0, tWU(H) after HALT, which saves
/// the context first, ends.
#[test]
fn a_waking_interrupt_pending_at_halt_wakes_the_chip_after_t_wu_h() {
    let mut mcu = chip(stm8_asm!(
        "int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int pd\n\
         start: mov 0x0000, #0\n mov 0x50A0, #0x80\n mov 0x5011, #0x14\n\
         mov 0x5012, #0x1E\n mov 0x5013, #0x08\n\
         ldw x, #1000\n wait: decw x\n jrne wait\n bset 0x500F, #4\n halt\n loop: jra loop\n\
         pd: bset 0x500F, #2\n inc 0x0000\n iret"
    ));
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    fall_at_edge(&mut mcu, bench);
    run(&mut mcu, Time::from_ms(4));
    let halted = marked(&mcu, "PD4").unwrap();
    assert!(halted > EDGE, "{halted}");
    let woken = marked(&mcu, "PD2").unwrap() - halted;
    let t_wu = Time::from_us(54);
    assert!(woken >= t_wu && woken <= t_wu + SLACK + SLACK, "{woken}");
    assert_eq!(read(&mut mcu, 0x0000), 1);
}

/// RM0016 rev 14 section 6.4: with CFG_GCR.AL set, "an IRET instruction
/// causes the CPU to go back to WFI/Halt mode", and the chip halts again.
#[test]
fn with_al_set_the_chip_halts_again_after_the_handler() {
    let mut mcu = chip(stm8_asm!(
        "int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int pd\n\
         start: mov 0x0000, #0\n mov 0x50A0, #0x80\n mov 0x5011, #0x14\n\
         mov 0x5012, #0x1E\n mov 0x5013, #0x08\n\
         mov 0x7F60, #0x02\n halt\n mov 0x0001, #0x42\n loop: jra loop\n\
         pd: bset 0x500F, #2\n inc 0x0000\n iret"
    ));
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let pd3 = fall_at_edge(&mut mcu, bench);
    mcu.driver_schedule(pd3, Drive::HighZ, Time::from_ms(2));
    mcu.driver_schedule(pd3, Drive::Low, Time::from_ms(3));
    run(&mut mcu, Time::from_ms(4));
    assert_eq!((read(&mut mcu, 0x0000), read(&mut mcu, 0x0001)), (2, 0));
}

/// RM0016 rev 14 table 20 note 2: "If activated, BEEP or IWDG stay
/// switched on", and section 14.2 gives the timeout with IWDG_PR and
/// IWDG_RLR as after reset as 2 × 4 × 256 LSI periods, 16 ms at 128 kHz.
#[test]
fn the_iwdg_runs_on_and_resets_the_chip_in_halt_mode() {
    let mut mcu = chip(stm8_asm!(
        "int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int pd\n\
         start: mov 0x0000, #0\n mov 0x50A0, #0x80\n mov 0x5011, #0x14\n\
         mov 0x5012, #0x1E\n mov 0x5013, #0x08\n\
         mov 0x50E0, #0xCC\n halt\n loop: jra loop\n\
         pd: bset 0x500F, #2\n inc 0x0000\n iret"
    ));
    run(&mut mcu, Time::from_ms(15));
    assert_eq!(read(&mut mcu, 0x50B3) & u32::from(IWDGF), 0);
    run(&mut mcu, Time::from_ms(17));
    assert_ne!(read(&mut mcu, 0x50B3) & u32::from(IWDGF), 0);
}

/// RM0016 rev 14 section 6.3: "Only external and other specific
/// interrupts allow the processor to exit from Halt". TIM4's update, which
/// cannot (DS6120 rev 15 table 10), pending as the core halts, would wake
/// it by the same section, which is not modelled.
#[test]
fn halt_with_an_interrupt_pending_that_cannot_wake_the_chip_faults() {
    let mut mcu = chip(stm8_asm!(
        "int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int pd\n\
         start: mov 0x0000, #0\n mov 0x50A0, #0x80\n mov 0x5011, #0x14\n\
         mov 0x5012, #0x1E\n mov 0x5013, #0x08\n\
         mov 0x5343, #0x01\n mov 0x5348, #0x10\n mov 0x5340, #0x01\n\
         ldw x, #100\n wait: decw x\n jrne wait\n mov 0x5340, #0x00\n halt\n loop: jra loop\n\
         pd: bset 0x500F, #2\n inc 0x0000\n iret"
    ));
    let fault = ComponentFault::Unmodelled {
        what: "HALT with an interrupt pending that cannot wake the chip from Halt mode, which \
               RM0016 rev 14 section 6.3 has wake it",
    };
    assert_eq!(fault_by(&mut mcu, Time::from_ms(1)), fault);
}

/// RM0016 rev 14 section 10.2.2: Halt mode stops fMASTER, and with it the
/// peripherals it clocks. A peripheral that does what the model cannot stop
/// faults. Each program sets one going and halts.
#[test]
fn halt_while_a_peripheral_does_what_the_model_cannot_stop_faults() {
    let halts = |device, hex| fault_by(&mut chip_of(device, hex), Time::from_ms(1));
    // TIM2 capturing on channel 1, from PD4 pulled up, which would miss its
    // input's edges.
    let capturing = stm8_asm!("mov 0x5012, #0x12\n mov 0x5307, #0x01\n mov 0x530A, #0x01\n halt");
    let what = "stopping the clock of a timer with a channel that captures";
    assert_eq!(halts(stm8s103::device(), capturing), unmodelled_in("TIM2", what));
    // The SPI as a slave with software NSS, which section 20.3.10 table 45
    // has go on detecting SCK.
    let slave = stm8_asm!("mov 0x5201, #0x02\n mov 0x5200, #0x40\n halt");
    let what = "stopping the SPI's clock in slave mode";
    assert_eq!(halts(stm8s103::device(), slave), unmodelled_in("SPI", what));
    // The I2C enabled, for 100 kHz at 2 MHz, with SCL and SDA floating
    // without pull-ups, a finding allowed here.
    let i2c = stm8_asm!(
        "mov 0x5212, #0x02\n mov 0x521B, #0x0A\n mov 0x521D, #0x03\n mov 0x5210, #0x01\n halt"
    );
    let what = "Halt mode with the I2C enabled and idle, which RM0016 rev 14 table 48 has wake \
                the chip on its address as a slave";
    let mut mcu = chip_of(stm8s103::device(), i2c);
    mcu.sim.allow(FindingKind::FloatingInput);
    assert_eq!(fault_by(&mut mcu, Time::from_ms(1)), unmodelled_in("I2C", what));
    // The FLASH programming the data EEPROM, while the STM8S105 reads on.
    let programming = stm8_asm!("mov 0x5064, #0xAE\n mov 0x5064, #0x56\n mov 0x4000, #0x55\n halt");
    let fault = unmodelled_in("FLASH", "Halt mode while a memory is programmed");
    assert_eq!(halts(stm8s105::device(), programming), fault);
}

/// RM0016 rev 14 section 10.2.2: "In this mode the master clock is stopped.
/// This means that the CPU and all the peripherals clocked by fMASTER or by
/// derived clocks are disabled." TIM4, counting fMASTER from CEN, holds its
/// count until the chip wakes, and then counts on.
#[test]
fn halt_mode_holds_tim4s_count_until_the_chip_wakes() {
    let mut mcu = chip(stm8_asm!(
        "int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int pd\n\
         start: mov 0x0000, #0\n mov 0x50A0, #0x80\n mov 0x5011, #0x14\n\
         mov 0x5012, #0x1E\n mov 0x5013, #0x08\n\
         mov 0x5340, #0x01\n halt\n loop: jra loop\n\
         pd: bset 0x500F, #2\n inc 0x0000\n iret"
    ));
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    fall_at_edge(&mut mcu, bench);
    // TIM4_CNTR, which wraps every 256 cycles, or 128 µs.
    run(&mut mcu, Time::from_us(500));
    let held = read(&mut mcu, 0x5346);
    run(&mut mcu, Time::from_us(900));
    assert_eq!(read(&mut mcu, 0x5346), held);
    run(&mut mcu, EDGE + Time::from_us(100));
    assert_eq!(read(&mut mcu, 0x0000), 1, "the chip woke");
    let counting = read(&mut mcu, 0x5346);
    run(&mut mcu, EDGE + Time::from_us(105));
    assert_eq!(read(&mut mcu, 0x5346), (counting + 10) % 256);
}

/// RM0016 rev 14 section 22.5 table 59: "In Halt mode, the UART stops
/// transmitting/receiving until Halt mode is exited". A frame being sent
/// holds where it was, and goes on once the chip wakes: here the idle frame
/// that TEN sends first, so that the byte after it starts only after the
/// wakeup.
#[test]
fn halt_mode_holds_a_frame_being_sent_until_the_chip_wakes() {
    let mut mcu = chip(stm8_asm!(
        "int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int pd\n\
         start: mov 0x0000, #0\n mov 0x50A0, #0x80\n mov 0x5011, #0x14\n\
         mov 0x5012, #0x3E\n mov 0x5013, #0x08\n\
         mov 0x5233, #0x00\n mov 0x5232, #0x0D\n mov 0x5235, #0x08\n mov 0x5231, #0x55\n\
         halt\n loop: jra loop\n\
         pd: bset 0x500F, #2\n inc 0x0000\n iret"
    ));
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    fall_at_edge(&mut mcu, bench);
    run(&mut mcu, Time::from_ms(4));
    assert_eq!(read(&mut mcu, 0x0000), 1, "the chip woke");
    let pd5 = mcu.pad("PD5").unwrap();
    let changes: Vec<_> = mcu
        .nets()
        .history(pd5)
        .iter()
        .skip_while(|&&(_, level)| level != Level::Low)
        .copied()
        .collect();
    // The idle frame of 11 bits of 104 µs, which started as the chip
    // halted, ends 1144 µs of fMASTER later: after the wakeup, as tWU(H)
    // after EDGE. Then the 10 bits of 0x55 alternate.
    assert_eq!(changes.len(), 10, "{changes:?}");
    assert!(changes[0].0 > EDGE + Time::from_us(1144), "{changes:?}");
    for (pair, bit) in changes.windows(2).zip(0..) {
        assert_eq!(pair[1].0 - pair[0].0, Time::from_us(104), "bit {bit}");
        assert_ne!(pair[0].1, pair[1].1);
    }
}

/// `mcu`, with PD3 falling at 20 ms, run until 25 ms: more than three steps
/// of the WWDG's counter at 6.144 ms (RM0016 rev 14 section 15.9.1).
fn woken_at_20_ms(mut mcu: Standalone) -> Standalone {
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let pd3 = driver(&mut mcu, bench, "PD3");
    mcu.driver_schedule(pd3, Drive::Low, Time::from_ms(20));
    run(&mut mcu, Time::from_ms(25));
    assert!(marked(&mcu, "PD2").unwrap() > Time::from_ms(20), "the chip woke at the edge");
    mcu
}

/// RM0016 rev 14 section 15.5 table 31: in Halt mode with WWDG_HALT clear,
/// "No watchdog reset is generated", and "The watchdog counter is
/// decremented once and then stops counting", until the chip wakes. The
/// watchdog, started at 0x7F, reads 0x7E as the chip wakes after 20 ms.
#[test]
fn halt_mode_takes_one_from_the_wwdgs_counter_and_holds_it() {
    let mut mcu = woken_at_20_ms(chip(stm8_asm!(
        "int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int pd\n\
         start: mov 0x0000, #0\n mov 0x50A0, #0x80\n mov 0x5011, #0x14\n\
         mov 0x5012, #0x1E\n mov 0x5013, #0x08\n\
         mov 0x50D1, #0xFF\n halt\n ld a, 0x50D1\n ld 0x0001, a\n loop: jra loop\n\
         pd: bset 0x500F, #2\n inc 0x0000\n iret"
    )));
    assert_eq!(mcu.mem.peek(0x0001), Some(0xFE), "WDGA and 0x7E");
    assert_eq!(read(&mut mcu, 0x50B3), 0, "no reset");
}

/// RM0016 rev 14 section 15.5 table 31: in Active-halt mode "The watchdog
/// counter is not decremented. It stops counting". The AWU, at 64 ms (an
/// APRDIV of 64 and AWUTB 8, table 25), lets the chip enter Active-halt
/// mode (section 10.2.3), and PD3 wakes it first.
#[test]
fn active_halt_mode_holds_the_wwdgs_counter() {
    let mut mcu = woken_at_20_ms(chip(stm8_asm!(
        "int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int pd\n\
         start: mov 0x0000, #0\n mov 0x50A0, #0x80\n mov 0x5011, #0x14\n\
         mov 0x5012, #0x1E\n mov 0x5013, #0x08\n\
         mov 0x50F1, #0x3E\n mov 0x50F2, #0x08\n mov 0x50F0, #0x10\n mov 0x50D1, #0xFF\n\
         halt\n ld a, 0x50D1\n ld 0x0001, a\n loop: jra loop\n\
         pd: bset 0x500F, #2\n inc 0x0000\n iret"
    )));
    assert_eq!(mcu.mem.peek(0x0001), Some(0xFF), "WDGA and 0x7F");
    assert_eq!(read(&mut mcu, 0x50B3), 0, "no reset");
}

/// RM0016 rev 14 section 15.9.1: the counter steps "every 12288 fCPU
/// cycles", and section 9.9.6: CPUDIV = 1 halves fCPU. Halt mode stops
/// fCPU, so a change of CPUDIV after it holds for the counter from the
/// change, not 20 ms later. The step after the change, at 1 MHz, comes
/// about 12 ms after it.
#[test]
fn the_wwdg_counts_fcpu_from_a_change_of_cpudiv_after_halt_mode() {
    let mut mcu = woken_at_20_ms(chip(stm8_asm!(
        "int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int pd\n\
         start: mov 0x0000, #0\n mov 0x50A0, #0x80\n mov 0x5011, #0x14\n\
         mov 0x5012, #0x1E\n mov 0x5013, #0x08\n\
         halt\n ld a, 0x50D1\n ld 0x0001, a\n mov 0x50C6, #0x19\n loop: jra loop\n\
         pd: bset 0x500F, #2\n inc 0x0000\n iret"
    )));
    let woken = mcu.mem.peek(0x0001).unwrap();
    let wake = marked(&mcu, "PD2").unwrap();
    run(&mut mcu, wake + Time::from_ms(10));
    assert_eq!(read(&mut mcu, 0x50D1), u32::from(woken));
    run(&mut mcu, wake + Time::from_ms(14));
    assert_eq!(read(&mut mcu, 0x50D1), u32::from(woken) - 1);
}

/// Sends a START as I2C master at 100 kHz (FREQR 2, CCR 10 and TRISE 3), and
/// after SB the address 0x60 to write, 0xC0, marks PD4 and halts. The
/// address's first bit, a 1, leaves SDA to the pull-up.
const I2C_HALTS: &str = stm8_asm!(
    "int start\n int start\n int start\n int start\n int start\n int start\n\
     int start\n int start\n int pd\n\
     start: mov 0x0000, #0\n mov 0x50A0, #0x80\n mov 0x5011, #0x14\n\
     mov 0x5012, #0x1E\n mov 0x5013, #0x08\n\
     mov 0x5212, #0x02\n mov 0x521B, #0x0A\n mov 0x521D, #0x03\n mov 0x5210, #0x01\n\
     bset 0x5211, #0\n sb: btjf 0x5217, #0, sb\n mov 0x5216, #0xC0\n\
     bset 0x500F, #4\n halt\n loop: jra loop\n\
     pd: bset 0x500F, #2\n inc 0x0000\n iret"
);

/// An STM8S103F3 running `hex`, with SCL and SDA, PB4 and PB5, pulled up on
/// the board, and PD3 falling at [`EDGE`]. Gives the board's component.
fn i2c_board(hex: &str) -> (Standalone, ComponentId) {
    let mut mcu = chip(hex);
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    for pin in ["PB4", "PB5"] {
        let pull = driver(&mut mcu, bench, pin);
        mcu.drive(pull, Drive::PullUp);
    }
    fall_at_edge(&mut mcu, bench);
    (mcu, bench)
}

/// RM0016 rev 14 section 21.5 table 48: "It is forbidden to enter Halt mode
/// while a communication is on going", and in master mode "Communication is
/// frozen until the CPU is woken up". HALT while the address goes out is a
/// finding. SCL stops until the chip wakes, and then the address goes on.
#[test]
fn halt_during_an_i2c_transfer_is_a_finding_and_freezes_it() {
    let (mut mcu, _) = i2c_board(I2C_HALTS);
    mcu.sim.allow(FindingKind::ClockStopped);
    run(&mut mcu, Time::from_ms(2));
    let findings = mcu.sim.findings();
    assert_eq!(findings.len(), 1, "{findings:?}");
    assert_eq!((findings[0].kind, findings[0].by), (FindingKind::ClockStopped, "I2C"));
    let (halted, woken) = (marked(&mcu, "PD4").unwrap(), marked(&mcu, "PD2").unwrap());
    let scl = mcu.nets().history(mcu.pad("PB4").unwrap());
    let edges = |from: Time, to: Time| scl.iter().filter(|&&(t, _)| t > from && t < to).count();
    assert_eq!(edges(halted + Time::from_us(20), woken - SLACK), 0, "frozen");
    assert!(edges(woken, Time::from_ms(2)) > 0, "the address goes on");
}

/// The I2C catches up with the bus from what its pins did, which a frozen
/// transfer would miss: a change of the lines while it is frozen faults as
/// the chip wakes. Another device pulls SDA low from 500 to 700 µs.
#[test]
fn the_i2c_bus_changing_while_halt_mode_froze_a_transfer_faults() {
    let (mut mcu, bench) = i2c_board(I2C_HALTS);
    mcu.sim.allow(FindingKind::ClockStopped);
    let sda = driver(&mut mcu, bench, "PB5");
    mcu.driver_schedule(sda, Drive::Low, Time::from_us(500));
    mcu.driver_schedule(sda, Drive::HighZ, Time::from_us(700));
    let what = "the I2C bus changing while Halt mode froze a transfer";
    assert_eq!(fault_by(&mut mcu, Time::from_ms(2)), unmodelled_in("I2C", what));
}

/// RM0016 rev 14 section 21.5 table 48: in master mode, "Wakeup from Halt
/// flag and interrupt are generated if ITEVTEN=1 and there is a HALT
/// instruction", which the model does not cover.
#[test]
fn halt_as_an_i2c_master_with_itevten_faults() {
    let (mut mcu, _) = i2c_board(stm8_asm!(
        "mov 0x5212, #0x02\n mov 0x521B, #0x0A\n mov 0x521D, #0x03\n mov 0x5210, #0x01\n\
         bset 0x5211, #0\n sb: btjf 0x5217, #0, sb\n mov 0x5216, #0x40\n\
         mov 0x521A, #0x02\n halt\n loop: jra loop"
    ));
    mcu.sim.allow(FindingKind::ClockStopped);
    let what = "Halt mode with an I2C master's ITEVTEN set, which RM0016 rev 14 table 48 has set \
                WUFH and wake the chip";
    assert_eq!(fault_by(&mut mcu, Time::from_ms(1)), unmodelled_in("I2C", what));
}

/// Send `byte` on RX with `rx` from `from`, as 8N1 at 104 µs a bit: BRR1
/// 0x0D at the 2 MHz of reset.
fn send(mcu: &mut Standalone, rx: DriverId, byte: u8, from: Time) {
    let bit = Time::from_us(104);
    let bits = std::iter::once(false).chain((0..8).map(|index| byte >> index & 1 != 0));
    for (index, high) in bits.chain([true]).enumerate() {
        let drive = if high { Drive::High } else { Drive::Low };
        mcu.driver_schedule(rx, drive, from + bit * index as u64);
    }
}

/// RM0016 rev 14 section 22.5 table 59: "In Halt mode, the UART stops
/// transmitting/receiving until Halt mode is exited". A frame that comes
/// and goes while the chip halts is lost, and the receiver takes the next
/// one once the chip wakes.
#[test]
fn a_uart_loses_a_frame_that_comes_while_the_chip_halts() {
    let mut mcu = chip(stm8_asm!(
        "int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int pd\n\
         start: mov 0x0000, #0\n mov 0x50A0, #0x80\n mov 0x5011, #0x14\n\
         mov 0x5012, #0x1E\n mov 0x5013, #0x08\n\
         mov 0x5233, #0x00\n mov 0x5232, #0x0D\n mov 0x5235, #0x04\n halt\n loop: jra loop\n\
         pd: bset 0x500F, #2\n inc 0x0000\n iret"
    ));
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let rx = driver(&mut mcu, bench, "PD6");
    mcu.drive(rx, Drive::High);
    send(&mut mcu, rx, 0x55, Time::from_us(200));
    let pd3 = driver(&mut mcu, bench, "PD3");
    mcu.driver_schedule(pd3, Drive::Low, Time::from_us(1500));
    run(&mut mcu, Time::from_us(1600));
    assert_eq!(read(&mut mcu, 0x0000), 1, "the chip woke");
    // UART1_SR: RXNE is bit 5. RM0016 rev 14 section 22.7.1.
    assert_eq!(read(&mut mcu, 0x5230) & 0x20, 0, "the frame in Halt mode is lost");
    send(&mut mcu, rx, 0xA5, Time::from_ms(2));
    run(&mut mcu, Time::from_us(3500));
    assert_eq!(read(&mut mcu, 0x5230) & 0x20, 0x20);
    assert_eq!(read(&mut mcu, 0x5231), 0xA5);
}

/// The footnote "Except PA1" to port A's interrupt in DS6120 rev 15 table
/// 10, for Halt and Active-halt mode, where DS7147 rev 10 table 11 has it
/// for Active-halt mode alone.
#[test]
fn halt_with_pa1s_interrupt_enabled_faults() {
    for device in [stm8s103::device(), stm8s003::device()] {
        let mut mcu = chip_of(
            device,
            stm8_asm!(
                "int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int pd\n\
         start: mov 0x0000, #0\n mov 0x50A0, #0x80\n mov 0x5011, #0x14\n\
         mov 0x5012, #0x1E\n mov 0x5013, #0x08\n\
         mov 0x5003, #0x02\n mov 0x5004, #0x02\n halt\n loop: jra loop\n\
         pd: bset 0x500F, #2\n inc 0x0000\n iret"
            ),
        );
        let what = "Halt mode with the external interrupt of PA1 enabled, which the datasheets' \
                    interrupt tables except from waking the chip";
        assert_eq!(fault_by(&mut mcu, Time::from_ms(1)), unmodelled_in("PA", what));
    }
}

/// The interrupts with "Wakeup from halt mode" and "Wakeup from
/// active-halt mode" in the interrupt tables: DS6120 rev 15 table 10,
/// DS7147 rev 10 table 11, DS5855 rev 16 table 10 and DS5839 rev 13 table
/// 11. Each gives the external interrupts of ports A to E, IRQ 3 to 7, SPI,
/// IRQ 10, and I2C, IRQ 19, and Active-halt mode the AWU, IRQ 1, too. The
/// STM8S207's beCAN RX is not described.
#[test]
fn the_interrupts_that_wake_the_chip_are_the_datasheets() {
    let halt = 0b1111_1000 | 1 << 10 | 1 << 19;
    for device in [stm8s003::device(), stm8s103::device(), stm8s105::device(), stm8s207::device()] {
        assert_eq!(wake_lines(device, HALT_NAME), halt, "{}", device.name);
        assert_eq!(wake_lines(device, ACTIVE_HALT_NAME), halt | 1 << 1, "{}", device.name);
    }
}
