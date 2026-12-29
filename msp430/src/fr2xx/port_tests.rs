//! The ports of the MSP430FR2433, at its pins. SLAU445I chapter 8.
//!
//! P1's registers are P1IN at 0200h, P1OUT at 0202h, P1DIR at 0204h, P1REN
//! at 0206h, P1SEL0 at 020Ah, P1SEL1 at 020Ch, P1IV at 020Eh, P1SELC at
//! 0216h, P1IES at 0218h, P1IE at 021Ah and P1IFG at 021Ch. P2's are each
//! one byte above, but for P2IV at 021Eh, and P3's start at 0220h. SLASE59F
//! table 6-33. PM5CTL0 is at 0130h, with LOCKLPM5 as bit 0. The programs
//! stop the watchdog first, and clear LOCKLPM5 where they use the pins.

use microsim_asm::msp430_asm;
use microsim_core::chip::BuildError;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, SourceId};
use microsim_core::sim::{Stop, Time};
use microsim_core::{ComponentFault, FindingKind, PeripheralFault};

use crate::fr2xx::chip::tests::{MAX_CYCLES, config, load, of_u1, r};
use crate::fr2xx::chip::{Config, Standalone};
use crate::msp430fr2433::device;

/// The chip with `elf` loaded.
fn chip(elf: &[u8]) -> Standalone {
    load(config(), elf)
}

/// Run `mcu` for the tests' cycles, to the `jmp .` it ends on.
fn finish(mcu: &mut Standalone) {
    let stop = mcu.run(MAX_CYCLES);
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
}

/// The chip after it ran `elf`.
fn run(elf: &[u8]) -> Standalone {
    let mut mcu = chip(elf);
    finish(&mut mcu);
    mcu
}

/// Run `mcu` until `us` microseconds after power-on.
fn run_to(mcu: &mut Standalone, us: u64) {
    let stop = mcu.advance_to(Time::from_us(us));
    assert!(matches!(stop, Ok(Stop::Deadline | Stop::Halted)), "{stop:?}");
}

/// The level of the chip's pin `name`.
fn level(mcu: &Standalone, name: &str) -> Level {
    mcu.nets().level(mcu.pad(name).unwrap())
}

/// A driver on the chip's pin `name`, as something on the board.
fn driver(mcu: &mut Standalone, name: &str) -> DriverId {
    let net = mcu.pad(name).unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER)
}

/// The fault that `elf` stops with.
fn fault(elf: &[u8]) -> ComponentFault {
    of_u1(chip(elf).run(MAX_CYCLES).unwrap_err())
}

/// The port's fault that `elf` stops with.
fn port_fault(elf: &[u8]) -> PeripheralFault {
    let ComponentFault::Peripheral { fault, .. } = fault(elf) else { panic!("not a port's") };
    fault
}

// ---- pins ----

/// SLASE59F table 4-1: the RGE package bonds P1, P2 and P3.0 to P3.2, and
/// RST/NMI. P2.3, P2.7, P3.0 and P3.2 are a port's bits and nothing else,
/// table 4-2.
#[test]
fn the_chip_has_a_pin_for_each_pad_of_a_port_its_package_bonds_and_rst() {
    let mcu = chip(msp430_asm!(cpu = "msp430x", base = "0xc400", "jmp ."));
    let pins: Vec<_> = mcu.pads().map(|(name, _)| name.to_owned()).collect();
    let bits = |port: u8, count: u8| (0..count).map(move |bit| format!("P{port}.{bit}"));
    let ports = bits(1, 8).chain(bits(2, 8)).chain(bits(3, 3));
    let expected: Vec<_> = ports.chain(["RST".to_owned()]).collect();
    assert_eq!(pins, expected);
}

/// The part decides the package, so a chip is built with one.
#[test]
fn a_chip_is_built_with_one_of_its_parts() {
    let why = |config: Config| match Standalone::new(config) {
        Err(BuildError::Config { why, .. }) => why,
        other => panic!("{:?}", other.err()),
    };
    let without = why(Config::new(device()));
    assert!(without.contains("Config::part, one of MSP430FR2433IRGE"), "{without}");
    assert_eq!(why(config().part("MSP430FR2433")), "it has no part MSP430FR2433");
}

// ---- LOCKLPM5 ----

/// "After a BOR reset, all port pins are high-impedance ... until then, the
/// I/Os remain in their high-impedance state", until firmware clears
/// LOCKLPM5. SLAU445I section 8.3.1.
#[test]
fn an_output_drives_its_pin_once_locklpm5_is_cleared() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov.b #0x01, &0x0202
         mov.b #0x01, &0x0204
         mov #100, r4
     wait:
         dec r4
         jnz wait
         bic #1, &0x0130
         jmp ."
    ));
    run_to(&mut mcu, 100);
    assert_eq!(level(&mcu, "P1.0"), Level::Floating);
    run_to(&mut mcu, 1000);
    assert_eq!(level(&mcu, "P1.0"), Level::High);
}

/// While LOCKLPM5 holds the pins their Schmitt triggers are disabled,
/// SLAU445I section 8.3.1, so what PxIN reads is not defined.
#[test]
fn reading_pxin_while_locklpm5_holds_the_pins_faults() {
    let fault = port_fault(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov.b &0x0200, r5
         jmp ."
    ));
    assert!(matches!(fault, PeripheralFault::Undefined { what } if what.contains("LOCKLPM5")));
}

/// The Schmitt triggers are disabled while LOCKLPM5 holds the pins,
/// SLAU445I section 8.3.1, so an edge then sets no PxIFG.
#[test]
fn an_edge_while_locklpm5_holds_the_pins_sets_no_flag() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         clr.b &0x0218
         clr.b &0x021c
         mov #300, r4
     wait:
         dec r4
         jnz wait
         bic #1, &0x0130
         mov.b &0x021c, r5
         jmp ."
    ));
    let pin = driver(&mut mcu, "P1.3");
    mcu.drive(pin, Drive::Low);
    mcu.driver_schedule(pin, Drive::High, Time::from_us(100));
    finish(&mut mcu);
    assert_eq!(r(&mcu, 5), 0);
}

/// A BOR sets LOCKLPM5, SLAU445I figure 2-9, which leaves the pins
/// high-impedance, here after PMMSWBOR. SYSRSTIV gives 02h after power-on
/// and 06h after PMMSWBOR, SLASE59F table 6-9.
#[test]
fn a_bor_leaves_the_pins_high_impedance() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov.b #0x01, &0x0202
         mov.b #0x01, &0x0204
         cmp #0x02, &0x015e
         jne second
         bic #1, &0x0130
         mov.b #0xa5, &0x0121
         bis.b #0x04, &0x0120
     second:
         jmp ."
    ));
    run_to(&mut mcu, 10_000);
    assert_eq!(level(&mcu, "P1.0"), Level::Floating);
}

/// "A POR and a PUC keep" LOCKLPM5: after a PUC, here by a wrong password to
/// WDTCTL, an output drives its pin without firmware clearing LOCKLPM5
/// again. SYSRSTIV gives 18h for the PUC, SLASE59F table 6-9.
#[test]
fn a_puc_leaves_the_pins_unlocked() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         cmp #0x02, &0x015e
         jne second
         bic #1, &0x0130
         mov #0, &0x01cc
     second:
         mov.b #0x01, &0x0202
         mov.b #0x01, &0x0204
         jmp ."
    ));
    finish(&mut mcu);
    assert_eq!(level(&mcu, "P1.0"), Level::High);
}

// ---- inputs and outputs ----

/// An output drives PxOUT, SLAU445I sections 8.2.2 and 8.2.3: the
/// LaunchPad's LED1 on P1.0 blinks, about every 3 ms at 1 MHz.
#[test]
fn an_output_blinks_a_led() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov.b #0, &0x0202
         bis.b #1, &0x0204
         bic #1, &0x0130
     again:
         xor.b #1, &0x0202
         mov #1000, r4
     wait:
         dec r4
         jnz wait
         jmp again"
    ));
    let mut seen = Vec::new();
    for ms in [1, 4, 7, 10] {
        run_to(&mut mcu, ms * 1000 + 500);
        seen.push(level(&mcu, "P1.0"));
    }
    assert_eq!(seen, [Level::High, Level::Low, Level::High, Level::Low]);
}

/// "If the pin is configured as I/O function, input direction and the
/// pullup or pulldown resistor are enabled; the corresponding bit in the
/// PxOUT register selects pullup or pulldown." The LaunchPad's button S1 on
/// P2.3, a pad that is a port's bit and nothing else, pulls the pin low when
/// it is pressed. SLAU445I sections 8.2.1, 8.2.2 and 8.2.4.
#[test]
fn an_input_reads_a_button_through_its_pullup() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov.b #0x08, &0x0203
         mov.b #0x08, &0x0207
         bic #1, &0x0130
     again:
         mov.b &0x0201, r5
         jmp again"
    ));
    let button = driver(&mut mcu, "P2.3");
    assert_eq!(mcu.run(1000), Ok(Stop::Deadline));
    assert_eq!((level(&mcu, "P2.3"), r(&mcu, 5) & 0x08), (Level::High, 0x08));
    mcu.drive(button, Drive::Low);
    assert_eq!(mcu.run(1000), Ok(Stop::Deadline));
    assert_eq!((level(&mcu, "P2.3"), r(&mcu, 5) & 0x08), (Level::Low, 0));
}

/// PxOUT = 0 with PxREN set selects the pulldown, SLAU445I table 8-1.
#[test]
fn a_pulldown_holds_an_input_low() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov.b #0, &0x0222
         mov.b #0x04, &0x0226
         bic #1, &0x0130
         jmp ."
    ));
    assert_eq!(level(&mcu, "P3.2"), Level::Low);
}

/// PxOUT is "Undefined" after a reset, SLAU445I table 8-10, a PUC too:
/// reading it before a write is a finding.
#[test]
fn reading_pxout_after_a_puc_before_writing_it_is_a_finding() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         cmp #0x02, &0x015e
         jne second
         mov.b #0x01, &0x0202
         mov #0, &0x01cc
     second:
         mov.b &0x0202, r5
         jmp ."
    );
    let ComponentFault::Finding { kind, by, .. } = fault(elf) else { panic!("no finding") };
    assert_eq!((kind, by), (FindingKind::UndefinedRegister, "a port's PxOUT or PxIES"));
}

/// A floating input that something on the board is connected to reads as
/// noise on hardware.
#[test]
fn reading_a_floating_pin_is_a_finding() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bic #1, &0x0130
         mov.b &0x0200, r5
         jmp ."
    );
    let mut mcu = chip(elf);
    driver(&mut mcu, "P1.6");
    let ComponentFault::Finding { kind, net, .. } = of_u1(mcu.run(MAX_CYCLES).unwrap_err()) else {
        panic!("no finding");
    };
    assert_eq!((kind, net), (FindingKind::FloatingInput, Some("P1.6".into())));
}

/// The ports' registers but PxIV are bytes, SLAU445I section 8.2.6. A word
/// access to P1's, which would reach P2's too, faults.
#[test]
fn a_word_access_to_a_port_s_byte_register_faults() {
    let fault = port_fault(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0x0204, r5
         jmp ."
    ));
    assert!(matches!(fault, PeripheralFault::Undefined { .. }), "{fault:?}");
}

/// The chip on 3 V, running `elf`, with a source holding P1.0 at `volts`
/// above GND.
fn held(elf: &[u8], volts: f64) -> (Standalone, SourceId) {
    let mut mcu = chip(elf);
    mcu.volts_set(3.0);
    let (net, gnd) = (mcu.pad("P1.0").unwrap(), mcu.rails.gnd);
    let source = mcu.sim.source_add(net, gnd, volts);
    (mcu, source)
}

/// P1IN of the chip on 3 V, with P1.0 at `volts`.
fn p1in_at(volts: f64) -> u32 {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bic #1, &0x0130
         mov.b &0x0200, r5
         jmp ."
    );
    let (mut mcu, _) = held(elf, volts);
    finish(&mut mcu);
    r(&mcu, 5)
}

/// SLASE59F table 5-10 gives VIT- as 0.75 V to 1.65 V and VIT+ as 1.35 V to
/// 2.25 V at 3 V: a pin is sure to read low up to 0.25 VCC and high from
/// 0.75 VCC, and between is a finding.
#[test]
fn a_pin_reads_low_up_to_a_quarter_of_vcc_and_high_from_three_quarters() {
    assert_eq!(p1in_at(0.0) & 1, 0);
    assert_eq!(p1in_at(0.75) & 1, 0);
    assert_eq!(p1in_at(2.25) & 1, 1);
    assert_eq!(p1in_at(3.0) & 1, 1);
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bic #1, &0x0130
         mov.b &0x0200, r5
         jmp ."
    );
    let (mut mcu, _) = held(elf, 1.5);
    let ComponentFault::Finding { kind, .. } = of_u1(mcu.run(MAX_CYCLES).unwrap_err()) else {
        panic!("no finding");
    };
    assert_eq!(kind, FindingKind::UnknownInput);
}

// ---- interrupts ----

/// "Bit = 1: PxIFG flag is set with a high-to-low transition", and 0 with a
/// low-to-high one, and the flag with PxIE and GIE set requests P2's
/// interrupt, vector 45 at 0FFDAh. Toggling P2IES in the handler takes both
/// edges of the LaunchPad's button S2 on P2.7. SLAU445I section 8.2.6,
/// SLASE59F table 6-4.
#[test]
fn a_button_interrupts_on_either_edge() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x3000, sp
         mov #0x5a80, &0x01cc
         mov.b #0x80, &0x0203
         mov.b #0x80, &0x0207
         mov.b #0x80, &0x0219
         bic #1, &0x0130
         clr.b &0x021d
         mov.b #0x80, &0x021b
         clr r15
         eint
         jmp .
     isr:
         inc r15
         xor.b #0x80, &0x0219
         bic.b #0x80, &0x021d
         reti
         .section .vectors, \"a\"
         .space 2 * 45
         .word isr
         "
    ));
    let button = driver(&mut mcu, "P2.7");
    for (ms, drive) in [(1, Drive::Low), (2, Drive::HighZ), (3, Drive::Low)] {
        mcu.driver_schedule(button, drive, Time::from_ms(ms));
    }
    run_to(&mut mcu, 1500);
    assert_eq!(r(&mcu, 15), 1);
    run_to(&mut mcu, 4000);
    assert_eq!(r(&mcu, 15), 3);
}

/// "Writing to P1IES or P2IES for each corresponding I/O can result in
/// setting the corresponding interrupt flags": a change from 1 to 0 with
/// PxIN = 1 "may" set PxIFG. SLAU445I section 8.2.6.2.
#[test]
fn a_write_to_pxies_that_may_set_the_flag_faults() {
    let fault = port_fault(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov.b #0x08, &0x0202
         mov.b #0x08, &0x0206
         mov.b #0x08, &0x0218
         bic #1, &0x0130
         mov.b #0x00, &0x0218
         jmp ."
    ));
    assert!(matches!(fault, PeripheralFault::Undefined { what } if what.contains("may set")));
}

/// "The highest priority enabled interrupt generates a number in the PxIV
/// register", PxIFG.0 highest, and "Disabled Px interrupts do not affect the
/// PxIV value". "Any access (read or write) of the lower byte of the PxIV
/// register, either word or byte access, automatically resets the highest
/// pending interrupt flag." SLAU445I section 8.2.6 and table 8-5. Software
/// sets the flags of P1.0, P1.1 and P1.3, with the interrupts of P1.1 and
/// P1.3 enabled. The pins are pulled down.
#[test]
fn pxiv_gives_and_clears_the_highest_pending_enabled_flag() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov.b #0, &0x0202
         mov.b #0x0b, &0x0206
         clr.b &0x0218
         bic #1, &0x0130
         mov.b #0x0b, &0x021c
         mov.b #0x0a, &0x021a
         mov &0x020e, r5
         mov.b &0x020e, r6
         mov &0x020e, r7
         mov.b &0x021c, r8
         jmp ."
    ));
    assert_eq!([5, 6, 7, 8].map(|n| r(&mcu, n)), [0x04, 0x08, 0x00, 0x01]);
}

/// A write to PxIV's lower byte is an access too, which clears the flag it
/// gives, and a read of its upper byte reads 0 and clears nothing, SLAU445I
/// section 8.2.6 and figure 8-1.
#[test]
fn a_write_to_pxiv_clears_the_highest_pending_flag() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov.b #0, &0x0202
         mov.b #0x06, &0x0206
         clr.b &0x0218
         bic #1, &0x0130
         mov.b #0x06, &0x021c
         mov.b #0x06, &0x021a
         mov.b &0x020f, r5
         mov #0, &0x020e
         mov.b &0x021c, r6
         jmp ."
    ));
    assert_eq!([5, 6].map(|n| r(&mcu, n)), [0x00, 0x04]);
}

// ---- functions ----

/// "Each set bit of the PxSELC register complements the corresponding
/// respective bit of the PxSEL1 and PxSEL0 registers": both at once, here
/// to P1.0's tertiary function, which SLASE59F table 6-17 does not give.
/// SLAU445I section 8.2.5.
#[test]
fn pxselc_complements_pxsel0_and_pxsel1_together() {
    let fault = port_fault(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bic #1, &0x0130
         mov.b #0x01, &0x0216
         jmp ."
    ));
    let PeripheralFault::Undefined { what } = fault else { panic!("{fault:?}") };
    assert!(what.contains("no function"), "{what}");
}

/// "The PxSELC register always reads 0", SLAU445I section 8.2.5.
#[test]
fn pxselc_reads_0() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov.b #0xff, r5
         mov.b &0x0216, r5
         jmp ."
    ));
    assert_eq!(r(&mcu, 5), 0);
}

/// PxSEL1 alone selects a pin's secondary function, SLAU445I table 8-3,
/// here P1.3's MCLK as an output, with P1DIR.3 set, SLASE59F table 6-17,
/// which has no model.
#[test]
fn selecting_a_function_without_a_model_faults() {
    let fault = port_fault(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bic #1, &0x0130
         bis.b #0x08, &0x0204
         bis.b #0x08, &0x020c
         jmp ."
    ));
    let PeripheralFault::Unmodelled { what } = fault else { panic!("{fault:?}") };
    assert!(what.contains("a function that PxSEL"), "{what}");
}

/// "Initialize Ports ... Clear LOCKLPM5", SLAU445I section 8.3.1: a function
/// selected while LOCKLPM5 holds the pins drives its pin once it is
/// cleared, here TA0.1 on P1.1, which P1SEL1.1 and P1DIR.1 select, with
/// TA0CCTL1's OUT set in output mode 0. SLASE59F table 6-17.
#[test]
fn a_function_selected_while_locklpm5_holds_the_pins_takes_them_as_it_is_cleared() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         bis.b #0x02, &0x020c
         bis.b #0x02, &0x0204
         mov #0x0004, &0x0384
         mov #100, r4
     wait:
         dec r4
         jnz wait
         bic #1, &0x0130
         jmp ."
    ));
    run_to(&mut mcu, 100);
    assert_eq!(level(&mcu, "P1.1"), Level::Floating);
    run_to(&mut mcu, 1000);
    assert_eq!(level(&mcu, "P1.1"), Level::High);
}

// ---- analog inputs ----

/// "Setting the ADCPCTLx bit in SYSCFG2 register disables both the output
/// driver and input Schmitt trigger", SLASE59F table 6-17, note 2: P1.0 is A0,
/// ADCPCTL0, and P1.7 is A7. SYSCFG2 is at 0164h, SLASE59F table 6-27, and
/// keeps what is written to ADCPCTLx. R5 has it.
#[test]
fn adcpctlx_makes_its_pin_analog() {
    let mut mcu = chip(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov.b #0x81, &0x0202
         mov.b #0x81, &0x0204
         bic #1, &0x0130
         mov #100, r4
     wait:
         dec r4
         jnz wait
         mov #0x0081, &0x0164
         mov &0x0164, r5
         jmp ."
    ));
    run_to(&mut mcu, 200);
    assert_eq!([level(&mcu, "P1.0"), level(&mcu, "P1.7")], [Level::High; 2]);
    finish(&mut mcu);
    assert_eq!([level(&mcu, "P1.0"), level(&mcu, "P1.7")], [Level::Floating; 2]);
    assert_eq!(r(&mcu, 5), 0x0081);
}

/// SYSCFG2's bits are `-0`, SLAU445I figure 21-34: a PUC clears ADCPCTLx, and
/// the pin is a digital output again. The PUC comes from a write of WDTCTL
/// without its password, SYSRSTIV 18h.
#[test]
fn a_puc_clears_adcpctlx() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x5a80, &0x01cc
         mov &0x015e, r5
         cmp #0x18, r5
         jeq after
         mov #0x0001, &0x0164
         mov #0, &0x01cc
     after:
         mov &0x0164, r6
         mov.b #0x01, &0x0202
         mov.b #0x01, &0x0204
         bic #1, &0x0130
         jmp ."
    ));
    assert_eq!([r(&mcu, 5), r(&mcu, 6)], [0x18, 0]);
    assert_eq!(level(&mcu, "P1.0"), Level::High);
}

/// The FR2433 has no pins for A8 and A9, SLASE59F table 6-15, and no LCD.
#[test]
fn adcpctlx_without_a_pin_and_lcdpctl_are_undefined() {
    let a8 = msp430_asm!(cpu = "msp430x", base = "0xc400", "mov #0x0100, &0x0164\n jmp .");
    let what = "ADCPCTLx in SYSCFG2 of an ADC input that no pin of the chip carries";
    assert_eq!(port_fault(a8), PeripheralFault::Undefined { what });
    let lcd = msp430_asm!(cpu = "msp430x", base = "0xc400", "mov #0x1000, &0x0164\n jmp .");
    let what = "LCDPCTL in SYSCFG2, of an LCD that the chip does not have";
    assert_eq!(port_fault(lcd), PeripheralFault::Undefined { what });
}
