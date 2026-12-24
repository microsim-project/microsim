//! The ports of the MSP430G2553, at its pins. SLAU144K chapter 8.
//!
//! P1's registers are P1IN at 020h to P1REN at 027h, and P1SEL2 at 041h.
//! P2's are at 028h to 02Fh, and P2SEL2 at 042h. P3's are P3IN at 018h to
//! P3SEL at 01Bh, P3REN at 010h and P3SEL2 at 043h. SLAU144K table 8-2. The
//! programs stop the watchdog first.

use microsim_asm::msp430_asm;
use microsim_core::chip::BuildError;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, SourceId};
use microsim_core::sim::{Stop, Time};
use microsim_core::{ComponentFault, FindingKind, PeripheralFault};

use crate::chip::tests::{
    MAX_CYCLES, chip, config, fault, finish, of_u1, place_crystal, r, run, standalone,
    watch_crystal,
};
use crate::chip::{Config, Standalone};
use crate::msp430g2553::device;
use crate::sfr::{IFG1, Shared, ifg1};

/// The level of the chip's pin `name`.
fn level(mcu: &Standalone, name: &str) -> Level {
    mcu.nets().level(mcu.pin(name).unwrap())
}

/// The chip with `elf` loaded, and a watch crystal between P2.6 and P2.7 that
/// starts up in 1 ms.
fn on_crystal(elf: &[u8]) -> Standalone {
    let mut mcu = chip(elf);
    place_crystal(&mut mcu, watch_crystal(Time::from_ms(1)));
    mcu
}

/// A driver on the chip's pin `name`, as something on the board.
fn driver(mcu: &mut Standalone, name: &str) -> DriverId {
    let net = mcu.pin(name).unwrap();
    let bench = mcu.sim.add_component("bench", None);
    mcu.sim.set_rails(bench, mcu.rails);
    mcu.nets_mut().add_driver(net, bench, Electrical::PLACEHOLDER)
}

/// The finding that `elf` stops with, its kind, net and what noticed it.
fn finding(elf: &[u8]) -> (FindingKind, Option<String>, &'static str) {
    let ComponentFault::Finding { kind, net, by, .. } = fault(elf) else { panic!("no finding") };
    (kind, net, by)
}

/// The port's fault that `elf` stops with.
fn port_fault(elf: &[u8]) -> PeripheralFault {
    let ComponentFault::Peripheral { fault, .. } = fault(elf) else { panic!("not a port's") };
    fault
}

/// SLAS735J table 2: the 20-pin packages bond P1 and P2, and the 28-pin
/// TSSOP P3 too, and all of them RST/NMI.
#[test]
fn the_chip_has_a_pin_for_each_pad_its_package_bonds() {
    let mcu = chip(msp430_asm!("jmp ."));
    let pins: Vec<_> = mcu.pins().map(|(name, _)| name.to_owned()).collect();
    let ports = |ports: &[u8]| -> Vec<String> {
        let bits = ports.iter().flat_map(|port| (0..8).map(move |bit| format!("P{port}.{bit}")));
        bits.chain(["RST".to_owned()]).collect()
    };
    assert_eq!(pins, ports(&[1, 2]));
    let mcu = standalone(config().part("MSP430G2553IPW28")).unwrap();
    let pins: Vec<_> = mcu.pins().map(|(name, _)| name.to_owned()).collect();
    assert_eq!(pins, ports(&[1, 2, 3]));
}

/// The part decides the package, so a chip is built with one.
#[test]
fn a_chip_is_built_with_one_of_its_parts() {
    let why = |config: Config| match standalone(config) {
        Err(BuildError::Config { why, .. }) => why,
        other => panic!("{:?}", other.err()),
    };
    let without = why(Config::new(device()));
    assert!(without.contains("Config::part, one of MSP430G2553IN20"), "{without}");
    assert_eq!(why(config().part("MSP430G2553")), "it has no part MSP430G2553");
}

/// "After a PUC, PxDIR is reset to 00h": every pin is an input, and floats
/// without its pull resistor, as PxREN is 00h. SLAU144K table 8-2.
#[test]
fn the_pins_float_after_reset() {
    let mut mcu = chip(msp430_asm!("mov #0x5a80, &0x0120\n jmp ."));
    finish(&mut mcu);
    assert_eq!(level(&mcu, "P1.0"), Level::Floating);
    assert_eq!(level(&mcu, "P2.5"), Level::Floating);
}

/// An output drives PxOUT, SLAU144K sections 8.2.2 and 8.2.3: the
/// LaunchPad's LED on P1.0 blinks, about every 3 ms at 1 MHz.
#[test]
fn an_output_blinks_a_led() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0, &0x0021
         bis.b #1, &0x0022
     again:
         xor.b #1, &0x0021
         mov #1000, r4
     wait:
         dec r4
         jnz wait
         jmp again"
    ));
    let mut seen = Vec::new();
    for ms in [1, 4, 7, 10] {
        let stop = mcu.advance_to(Time::from_us(ms * 1000 + 500));
        assert_eq!(stop, Ok(Stop::Deadline));
        seen.push(level(&mcu, "P1.0"));
    }
    assert_eq!(seen, [Level::High, Level::Low, Level::High, Level::Low]);
}

/// "If the pin's pullup or pulldown resistor is enabled, the corresponding
/// bit in the PxOUT register selects pullup or pulldown." The LaunchPad's
/// button on P1.3 pulls the pin low when it is pressed. SLAU144K sections
/// 8.2.1, 8.2.2 and 8.2.4.
#[test]
fn an_input_reads_a_button_through_its_pullup() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x08, &0x0021
         mov.b #0x08, &0x0027
     again:
         mov.b &0x0020, r5
         jmp again"
    ));
    let button = driver(&mut mcu, "P1.3");
    assert_eq!(mcu.run(1000), Ok(Stop::Deadline));
    assert_eq!((level(&mcu, "P1.3"), r(&mcu, 5) & 0x08), (Level::High, 0x08));
    mcu.drive(button, Drive::Low);
    assert_eq!(mcu.run(1000), Ok(Stop::Deadline));
    assert_eq!((level(&mcu, "P1.3"), r(&mcu, 5) & 0x08), (Level::Low, 0));
}

/// PxOUT = 0 with PxREN set selects the pulldown. SLAU144K section 8.2.2.
#[test]
fn a_pulldown_holds_an_input_low() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0, &0x0021
         mov.b #0x01, &0x0027
         jmp ."
    ));
    finish(&mut mcu);
    assert_eq!(level(&mcu, "P1.0"), Level::Low);
}

/// "Bit = 1: The PxIFGx flag is set with a high-to-low transition", and 0
/// with a low-to-high one, and the flag with PxIE and GIE set requests P1's
/// interrupt at 0FFE4h, vector 18. Toggling P1IES in the handler takes
/// both edges. SLAU144K section 8.2.7, SLAS735J table 5.
#[test]
fn a_button_interrupts_on_either_edge() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x0400, sp
         mov #0x5a80, &0x0120
         mov.b #0x08, &0x0021
         mov.b #0x08, &0x0027
         mov.b #0x08, &0x0024
         clr.b &0x0023
         mov.b #0x08, &0x0025
         clr r15
         eint
         jmp .
     isr:
         inc r15
         xor.b #0x08, &0x0024
         bic.b #0x08, &0x0023
         reti
         .section .vectors, \"a\"
         .space 2 * 18
         .word isr
         "
    ));
    let button = driver(&mut mcu, "P1.3");
    for (ms, drive) in [(1, Drive::Low), (2, Drive::HighZ), (3, Drive::Low)] {
        mcu.schedule_drive(button, drive, Time::from_ms(ms));
    }
    let stop = mcu.advance_to(Time::from_us(1500));
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
    assert_eq!(r(&mcu, 15), 1);
    let stop = mcu.advance_to(Time::from_ms(4));
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
    assert_eq!(r(&mcu, 15), 3);
}

/// "Software can also set each PxIFG flag, providing a way to generate a
/// software initiated interrupt." SLAU144K section 8.2.7.1. The pin is
/// pulled down, as its interrupt is enabled.
#[test]
fn setting_a_flag_in_software_interrupts() {
    let mcu = run(msp430_asm!(
        "mov #0x0400, sp
         mov #0x5a80, &0x0120
         clr r15
         mov.b #0, &0x0029
         mov.b #0x01, &0x002f
         mov.b #0x01, &0x002d
         eint
         bis.b #0x01, &0x002b
         jmp .
     isr:
         inc r15
         bic.b #0x01, &0x002b
         reti
         .section .vectors, \"a\"
         .space 2 * 19
         .word isr
         "
    ));
    assert_eq!(r(&mcu, 15), 1);
}

/// "Writing to P1IES, or P2IES can result in setting the corresponding
/// interrupt flags": a change from 1 to 0 with PxIN = 1 "may" set PxIFG.
/// SLAU144K section 8.2.7.2.
#[test]
fn a_write_to_pxies_that_may_set_the_flag_faults() {
    let fault = port_fault(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x08, &0x0021
         mov.b #0x08, &0x0027
         mov.b #0x08, &0x0024
         mov.b #0x00, &0x0024
         jmp ."
    ));
    assert!(matches!(fault, PeripheralFault::Undefined { what } if what.contains("may set")));
}

/// PxOUT is "Unchanged" by a reset, so it holds no defined value after
/// power-on. SLAU144K table 8-2.
#[test]
fn reading_pxout_before_writing_it_is_a_finding() {
    let (kind, net, by) = finding(msp430_asm!("mov #0x5a80, &0x0120\n mov.b &0x0021, r5\n jmp ."));
    assert_eq!((kind, net, by), (FindingKind::UndefinedRegister, None, "a port's PxOUT or PxIES"));
}

/// An output whose PxOUT bit holds no defined value drives a level that
/// nobody knows.
#[test]
fn an_output_without_a_written_pxout_drives_an_unknown_level() {
    let mut mcu = chip(msp430_asm!("mov #0x5a80, &0x0120\n bis.b #1, &0x0022\n jmp ."));
    finish(&mut mcu);
    assert_eq!(level(&mcu, "P1.0"), Level::Unknown);
}

/// A floating input that something on the board is connected to reads as
/// noise on hardware, and so does one with its interrupt enabled.
#[test]
fn reading_a_floating_pin_is_a_finding() {
    let (kind, net, by) = finding(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x08, &0x0024
         mov.b #0x08, &0x0025
         jmp ."
    ));
    let at =
        (FindingKind::FloatingInput, Some("P1.3".to_owned()), "a port's interrupt edge select");
    assert_eq!((kind, net, by), at);
    let mut mcu = chip(msp430_asm!("mov #0x5a80, &0x0120\n mov.b &0x0020, r5\n jmp ."));
    driver(&mut mcu, "P1.0");
    let Err(error) = mcu.run(MAX_CYCLES) else { panic!("no finding") };
    let ComponentFault::Finding { kind, net, .. } = of_u1(error) else {
        panic!("no finding");
    };
    assert_eq!((kind, net.as_deref()), (FindingKind::FloatingInput, Some("P1.0")));
}

/// The 20-pin packages do not bond P3, SLAS735J table 23's title: its
/// inputs float inside the chip, unless they are outputs or pulled, as
/// SLAU144K section 8.2.8 asks of unused pins.
#[test]
fn an_unbonded_input_floats_and_an_unbonded_output_reads_pxout() {
    let (kind, net, by) = finding(msp430_asm!("mov #0x5a80, &0x0120\n mov.b &0x0018, r5\n jmp ."));
    assert_eq!((kind, net, by), (FindingKind::FloatingInput, None, "a port's input register"));
    let mcu = run(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x5a, &0x0019
         mov.b #0xff, &0x001a
         mov.b &0x0018, r5
         jmp ."
    ));
    assert_eq!(r(&mcu, 5), 0x5A);
}

/// P1SEL.0 gives P1.0 to Timer0_A3's TACLK as an input, which has no
/// model, and with P1DIR.0 set to ACLK as an output, which has none
/// either. P1SEL2.0 alone gives it to the pin oscillator. SLAS735J table
/// 16.
#[test]
fn selecting_a_function_without_a_model_faults() {
    let unmodelled = |elf| matches!(port_fault(elf), PeripheralFault::Unmodelled { .. });
    assert!(unmodelled(msp430_asm!("mov #0x5a80, &0x0120\n bis.b #1, &0x0026\n jmp .")));
    assert!(unmodelled(msp430_asm!(
        "mov #0x5a80, &0x0120\n bis.b #1, &0x0022\n bis.b #1, &0x0026\n jmp ."
    )));
    assert!(unmodelled(msp430_asm!("mov #0x5a80, &0x0120\n bis.b #1, &0x0041\n jmp .")));
}

/// P2.0 has no function with P2SEL and P2SEL2 both set. SLAS735J table 20.
#[test]
fn selecting_a_function_that_the_tables_do_not_give_faults() {
    let fault = port_fault(msp430_asm!(
        "mov #0x5a80, &0x0120\n bis.b #1, &0x002e\n bis.b #1, &0x0042\n jmp ."
    ));
    assert!(matches!(fault, PeripheralFault::Undefined { .. }), "{fault:?}");
}

/// P1SEL.5 alone gives P1.5 Timer0_A3's TA0 as an output, with P1DIR.5
/// set, and nothing with it clear: as firmware sets P1SEL before P1SEL2 to
/// give P1.5 to USCI, the pin is an input that nothing takes. SLAS735J
/// table 19.
#[test]
fn psel_alone_with_pxdir_clear_leaves_a_pin_without_a_function_an_input() {
    let mcu = run(msp430_asm!("mov #0x5a80, &0x0120\n bis.b #0x20, &0x0026\n jmp ."));
    assert_eq!(level(&mcu, "P1.5"), Level::Floating);
}

/// P2.6 and P2.7 are XIN and XOUT only together, and P2.7 is the port's
/// with P2SEL.7 alone, as XOUT has no other function. SLAS735J table 22.
#[test]
fn p2_7_with_p2sel_7_alone_is_the_port_s() {
    let mcu = run(msp430_asm!(
        "mov #0x5a80, &0x0120
         bic.b #0x40, &0x002e
         mov.b #0x80, &0x0029
         bis.b #0x80, &0x002a
         jmp ."
    ));
    assert_eq!(level(&mcu, "P2.7"), Level::High);
}

/// P2SEL is C0h after a PUC, which gives P2.6 and P2.7 to the crystal, and
/// clears with a write. SLAU144K table 8-2.
#[test]
fn p2sel_gives_p2_6_and_p2_7_to_the_crystal_after_a_puc() {
    let mcu = run(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b &0x002e, r4
         bic.b #0xc0, &0x002e
         mov.b &0x002e, r5
         jmp ."
    ));
    assert_eq!((r(&mcu, 4), r(&mcu, 5)), (0xC0, 0x00));
}

/// SLAS735J's pin schematic of P2.6 switches LFXT1 off from its pins when
/// P2SEL takes them for the port: the crystal stops, and LFXT1OF and OFIFG
/// are set again.
#[test]
fn taking_xin_and_xout_for_the_port_disconnects_the_crystal() {
    let mut mcu = on_crystal(msp430_asm!(
        "mov #0x5a80, &0x0120
     again:
         bic.b #2, &0x0002
         bit.b #2, &0x0002
         jnz again
         bic.b #0xc0, &0x002e
         bic.b #2, &0x0002
         mov.b &0x0053, r6
         jmp ."
    ));
    finish(&mut mcu);
    let ofifg = mcu.chip.shared::<Shared>().sfr[IFG1] & ifg1::OFIFG != 0;
    assert_eq!((ofifg, r(&mcu, 6) & 0x01), (true, 0x01));
}

/// P2SEL gives P2.6 and P2.7 to the crystal whatever the port did with them
/// before, SLAS735J tables 21 and 22, and LFXT1OF is "automatically cleared"
/// once the crystal has started, SLAU144K section 5.2.7.
#[test]
fn the_crystal_starts_on_pins_that_the_port_drove() {
    let mut mcu = on_crystal(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x40, &0x0029
         clr.b &0x002e
         mov.b #0xc0, &0x002a
         mov.b &0x0053, r5
         mov.b #0xc0, &0x002e
     again:
         mov.b &0x0053, r6
         bit.b #1, r6
         jnz again
         jmp ."
    ));
    finish(&mut mcu);
    assert_eq!((r(&mcu, 5) & 0x01, r(&mcu, 6) & 0x01), (0x01, 0x00));
    let ms = mcu.time_of_cycle(mcu.cycles());
    assert!(ms >= Time::from_ms(1), "{ms}");
}

/// P2SEL is C0h after a PUC, SLAU144K table 8-2, so a PUC gives the crystal
/// the pins that the port drove. A write without the watchdog's password
/// causes one, section 10.2.
#[test]
fn a_puc_starts_the_crystal_on_pins_that_the_port_drove() {
    let mut mcu = on_crystal(msp430_asm!(
        "mov #0x5a80, &0x0120
         inc &0x0200
         cmp #1, &0x0200
         jne again
         mov.b #0x40, &0x0029
         clr.b &0x002e
         mov.b #0xc0, &0x002a
         mov #0, &0x0120
     again:
         mov.b &0x0053, r6
         bit.b #1, r6
         jnz again
         jmp ."
    ));
    mcu.write(0x0200, Size::Half, 0).unwrap();
    finish(&mut mcu);
    assert_eq!((mcu.read(0x0200, Size::Half), r(&mcu, 6) & 0x01), (Ok(2), 0x00));
}

/// "Each bit in each PxIN register reflects the value of the input signal at
/// the corresponding I/O pin", SLAU144K section 8.2.1, so firmware that looks
/// at P2.0 reads the crystal's pins with it. They have no logic level.
#[test]
fn reading_p2in_with_a_crystal_on_two_of_its_pins_gives_the_others() {
    let mut mcu = on_crystal(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b &0x0028, r5
         bic.b #0xc0, &0x002e
         mov.b &0x0028, r6
         jmp ."
    ));
    let button = driver(&mut mcu, "P2.0");
    mcu.drive(button, Drive::High);
    finish(&mut mcu);
    assert_eq!((r(&mcu, 5), r(&mcu, 6)), (0x01, 0x01));
}

/// While the port drives a pin of the crystal's, the level that the pin takes
/// matters, and it is not modelled.
#[test]
fn reading_a_pin_that_the_port_drives_against_a_crystal_faults() {
    let mut mcu = on_crystal(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0x40, &0x0029
         clr.b &0x002e
         mov.b #0x40, &0x002a
         nop
         mov.b &0x0028, r5
         jmp ."
    ));
    let fault = of_u1(mcu.run(MAX_CYCLES).unwrap_err());
    let ComponentFault::Unsolved { net, parts, .. } = fault else { panic!("{fault}") };
    assert_eq!((&net[..], &parts[0].reference[..]), ("P2.6", "Y1"));
}

/// PxOUT selects the pull of an input, and what an output drives with its
/// resistor enabled SLAU144K section 8.2.2 does not settle.
#[test]
fn an_output_with_its_pull_resistor_enabled_faults() {
    let fault = port_fault(msp430_asm!(
        "mov #0x5a80, &0x0120
         mov.b #0, &0x0021
         bis.b #1, &0x0027
         bis.b #1, &0x0022
         jmp ."
    ));
    assert!(matches!(fault, PeripheralFault::Unmodelled { .. }), "{fault:?}");
}

/// "PxDIR: 00h with PUC", but PxOUT is "Unchanged". A write without the
/// watchdog's password causes a PUC. SLAU144K table 8-2 and section 10.2.
#[test]
fn a_puc_keeps_pxout_and_makes_every_pin_an_input() {
    let mut mcu = chip(msp430_asm!(
        "mov #0x5a80, &0x0120
         inc &0x0200
         cmp #1, &0x0200
         jne second
         mov.b #0x01, &0x0021
         mov.b #0x01, &0x0022
         mov #0, &0x0120
     second:
         mov.b &0x0021, r5
         mov.b &0x0022, r6
         jmp ."
    ));
    mcu.write(0x0200, Size::Half, 0).unwrap();
    finish(&mut mcu);
    assert_eq!((r(&mcu, 5), r(&mcu, 6)), (0x01, 0x00));
    assert_eq!(level(&mcu, "P1.0"), Level::Floating);
}

/// The ports' registers are bytes.
#[test]
fn a_word_access_to_a_port_faults() {
    let fault = port_fault(msp430_asm!("mov #0x5a80, &0x0120\n mov &0x0020, r5\n jmp ."));
    assert!(matches!(fault, PeripheralFault::Undefined { .. }), "{fault:?}");
}

/// The chip on `volts`, running `elf`, with a source holding P1.0 at
/// `pin` volts above GND.
fn held(elf: &[u8], volts: f64, pin: f64) -> (Standalone, SourceId) {
    let mut mcu = chip(elf);
    mcu.set_volts(volts);
    let (net, gnd) = (mcu.pin("P1.0").unwrap(), mcu.rails.gnd);
    let source = mcu.sim.add_source(net, gnd, pin);
    (mcu, source)
}

/// P1IN of the chip on 3 V, with P1.0 at `volts`.
fn p1in_at(volts: f64) -> u16 {
    let elf = msp430_asm!("mov #0x5a80, &0x0120\n mov.b &0x0020, r5\n jmp .");
    let (mut mcu, _) = held(elf, 3.0, volts);
    finish(&mut mcu);
    r(&mcu, 5)
}

/// SLAS735J "Schmitt-Trigger Inputs, Ports Px" gives VIT- as 0.25 VCC to
/// 0.55 VCC and VIT+ as 0.45 VCC to 0.75 VCC: a pin is sure to read low up
/// to 0.25 VCC and high from 0.75 VCC.
#[test]
fn a_pin_reads_low_up_to_a_quarter_of_vcc_and_high_from_three_quarters() {
    assert_eq!(p1in_at(0.0) & 1, 0);
    assert_eq!(p1in_at(0.75) & 1, 0);
    assert_eq!(p1in_at(2.25) & 1, 1);
    assert_eq!(p1in_at(3.0) & 1, 1);
}

/// A 1.8 V output into the chip on 3.6 V is half of VCC, between VIT- at
/// its lowest and VIT+ at its highest, where SLAS735J's "Schmitt-Trigger
/// Inputs, Ports Px" does not say what the pin reads.
#[test]
fn an_output_of_a_lower_supply_is_a_finding() {
    let elf = msp430_asm!("mov #0x5a80, &0x0120\n mov.b &0x0020, r5\n jmp .");
    let (mut mcu, _) = held(elf, 3.6, 1.8);
    let ComponentFault::Finding { kind, net, by, .. } = of_u1(mcu.run(MAX_CYCLES).unwrap_err())
    else {
        panic!("no finding");
    };
    let expected = (FindingKind::UnknownInput, Some("P1.0".into()), "a port's input register");
    assert_eq!((kind, net, by), expected);
}

/// A source holds a pin against its pulldown: the pin reads by the
/// source's voltage, 3 V of the chip's 3.6 V. SLAU144K section 8.2.4.
#[test]
fn a_pin_that_a_source_holds_reads_by_its_voltage_against_the_pull() {
    let (mut mcu, _) = held(
        msp430_asm!(
            "mov #0x5a80, &0x0120
             mov.b #0x00, &0x0021
             mov.b #0x01, &0x0027
             mov.b &0x0020, r5
             jmp ."
        ),
        3.6,
        3.0,
    );
    finish(&mut mcu);
    assert_eq!(r(&mcu, 5) & 1, 1);
}

/// A voltage that rises from below VIT- past VIT+ sets PxIFG, with PxIES
/// clear for the rising edge, and one that rises only to between the
/// thresholds does not. SLAU144K section 8.2.7.
#[test]
fn a_voltage_rising_past_vit_plus_sets_pxifg() {
    let elf = msp430_asm!(
        "mov #0x5a80, &0x0120
         clr.b &0x0024
         clr.b &0x0023
     wait:
         bit.b #0x01, &0x0023
         jz wait
         mov #1, r5
         jmp ."
    );
    let (mut mcu, source) = held(elf, 3.0, 0.5);
    let at = |mcu: &mut Standalone, us| {
        let stop = mcu.advance_to(Time::from_us(us));
        assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
    };
    at(&mut mcu, 100);
    mcu.sim.set_source(source, 1.5);
    at(&mut mcu, 200);
    assert_eq!(r(&mcu, 5), 0);
    mcu.sim.set_source(source, 0.5);
    at(&mut mcu, 250);
    mcu.sim.set_source(source, 2.5);
    at(&mut mcu, 300);
    assert_eq!(r(&mcu, 5), 1);
}
