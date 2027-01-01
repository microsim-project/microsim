//! The ATtiny104 at its pins, from doc42505D, and where it differs the
//! ATtiny102. What they have in common with the ATtiny10 is tested there, such
//! as the cycles of the reduced core.

use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Element, Level};
use microsim_core::sim::{Sim, Time};
use microsim_core::units::Resistance;
use microsim_core::{ComponentFault, Fault, FindingKind, PeripheralFault};

use super::*;
use crate::asm::Asm;
use crate::cpu::Reduced;
use crate::device::{Model, Pin, SignalPin, Timer16Pins};
use crate::testing::{Board, in_peripheral, in_u1, reduced_build_for, run_to_halt, step_to};
use crate::{adc, attiny102, attiny102_family, exint, timer16, usart, wdt};

mod serial;
mod timer;
mod vlm;

// The registers' addresses in the I/O space, which is data memory too, chapter
// 24.
const PINA: u16 = 0x00;
const DDRA: u16 = 0x01;
const PORTA: u16 = 0x02;
const PUEA: u16 = 0x03;
const PINB: u16 = 0x04;
const DDRB: u16 = 0x05;
const PORTB: u16 = 0x06;
const PUEB: u16 = 0x07;
const PCMSK0: u16 = 0x0F;
const PCMSK1: u16 = 0x10;
const PCIFR: u16 = 0x11;
const PCICR: u16 = 0x12;
const EIMSK: u16 = 0x13;
const EIFR: u16 = 0x14;
const EICRA: u16 = 0x15;
const PORTCR: u16 = 0x16;
const TIMSK0: u16 = 0x2B;
const TCCR0B: u16 = 0x2D;
const WDTCSR: u16 = 0x31;
const NVMCSR: u16 = 0x32;
const NVMCMD: u16 = 0x33;
const PRR: u16 = 0x35;
const CLKPSR: u16 = 0x36;
const CLKMSR: u16 = 0x37;
const OSCCAL: u16 = 0x39;
const SMCR: u16 = 0x3A;
const RSTFLR: u16 = 0x3B;
const CCP: u16 = 0x3C;
const SPL: u16 = 0x3D;
const SPH: u16 = 0x3E;

/// The signature of section 8.12.1.
const SIGNATURE: u8 = 0xD8;

// SMCR's, section 11.6.1, with SM2:0 of each mode of table 11-2.
const SE: u8 = 1 << 0;
const ADC_NOISE_REDUCTION: u8 = 0b001 << 1;
const POWER_DOWN: u8 = 0b010 << 1;
const STANDBY: u8 = 0b100 << 1;

const MODES: [u8; 4] = [0, ADC_NOISE_REDUCTION, POWER_DOWN, STANDBY];

// WDTCSR's, section 12.6.1.
const WDIE: u8 = 1 << 6;
const WDE: u8 = 1 << 3;

// RSTFLR's, section 12.6.3.
const WDRF: u8 = 1 << 3;
const EXTRF: u8 = 1 << 1;
const PORF: u8 = 1 << 0;

/// Where the programs of [`interrupted`] have the handler that every vector
/// but reset's jumps to. It counts in r20.
const HANDLER: u16 = 20;

/// The cycles of the system clock, at 1 MHz, in a microsecond.
const US: Time = Time::from_us(1);

/// An ATtiny104 at 1 MHz from its RC oscillator divided by 8, as it starts.
/// That and the watchdog oscillator run at their nominal frequencies.
fn board() -> Board {
    started().skip_start_up()
}

/// One with the same oscillators and its start-up time.
fn started() -> Board {
    Board::new(device()).param("fWDT", Param::Typical).unwrap()
}

/// The fault a run stops with where U1, the ATtiny104 under test, faults with
/// `fault`.
fn in_attiny104(fault: ComponentFault) -> Fault {
    in_u1(PART, fault)
}

/// The fault of its peripheral `peripheral` for `what`, which the datasheet
/// does not define.
fn undefined(peripheral: &str, what: &'static str) -> Fault {
    in_attiny104(in_peripheral(peripheral, PeripheralFault::Undefined { what }))
}

/// Write the byte `value` to the register `io`, with r16.
fn store(a: &mut Asm, io: u16, value: u8) {
    a.ldi(16, value).out(io, 16);
}

/// `LD Rd, Z` of the data address `addr`, with DS40002198B's opcode.
fn load(a: &mut Asm, d: u16, addr: u16) {
    let [low, high] = addr.to_le_bytes();
    a.ldi(30, low).ldi(31, high).word(0x8000 | d << 4);
}

fn nops(a: &mut Asm, count: usize) {
    (0..count).for_each(|_| _ = a.nop());
}

/// Run on without end.
fn forever(a: &mut Asm) {
    let here = a.here();
    a.nop().rjmp(here);
}

/// A chip on `board` that runs NOPs.
fn idle(board: Board) -> Standalone {
    reduced_build_for(board, forever)
}

/// Why the chip of `board` cannot be built.
fn refusal(board: Board) -> String {
    board.core_build::<Reduced>(Sim::new()).err().expect("it is refused").to_string()
}

/// The registers after the program that `program` writes and ends.
fn ran(board: Board, program: impl FnOnce(&mut Asm)) -> [u8; 32] {
    let mut mcu = reduced_build_for(board, |a| {
        program(a);
        a.halt();
    });
    run_to_halt(&mut mcu);
    mcu.cpu.r
}

/// A chip on `board` with a vector table, table 13-1: a word for each of the 16
/// vectors. After reset it runs `main`, which has to end the program.
fn interrupted(board: Board, main: impl FnOnce(&mut Asm)) -> Standalone {
    reduced_build_for(board, |a| {
        a.rjmp(HANDLER + 2);
        while a.here() < 16 {
            a.rjmp(HANDLER);
        }
        while a.here() < HANDLER {
            a.nop();
        }
        a.subi(20, 0xFF).reti();
        main(a);
    })
}

fn write(mcu: &mut Standalone, addr: u16, value: u8) -> Result<(), Fault> {
    mcu.write(u32::from(addr), Size::Byte, u32::from(value))
}

fn set(mcu: &mut Standalone, addr: u16, value: u8) {
    write(mcu, addr, value).unwrap();
}

/// The same behind the signature in CCP.
fn unlock_set(mcu: &mut Standalone, addr: u16, value: u8) -> Result<(), Fault> {
    set(mcu, CCP, SIGNATURE);
    write(mcu, addr, value)
}

fn get(mcu: &mut Standalone, addr: u16) -> u8 {
    mcu.read(u32::from(addr), Size::Byte).unwrap() as u8
}

/// A driver on `pin`, at `drive`.
fn driver(mcu: &mut Standalone, pin: &str, drive: Drive) -> DriverId {
    let net = mcu.pad(pin).unwrap();
    let mut part = mcu.sim.component_build("SW1", None).on(mcu.rails);
    let driver = part.driver_add(net, Electrical::PLACEHOLDER);
    mcu.drive(driver, drive);
    driver
}

/// A wire between two pins.
fn wire(mcu: &mut Standalone, pins: [&str; 2]) {
    let ends = pins.map(|pin| mcu.pad(pin).unwrap());
    let resistance = Resistance::from_ohms(100);
    let mut wire = mcu.sim.component_build("R1", None);
    wire.element_add(Element::Resistor { ends, resistance });
}

fn level(mcu: &Standalone, name: &str) -> Level {
    mcu.nets().level(mcu.pad(name).unwrap())
}

fn pa(bit: u8) -> Pin {
    Pin { port: 'A', bit }
}

fn pb(bit: u8) -> Pin {
    Pin { port: 'B', bit }
}

/// The ATtiny102, whose package is smaller.
fn attiny102_board() -> Board {
    Board::new(attiny102::device()).param("fWDT", Param::Typical).unwrap().skip_start_up()
}

/// Chapter 3 has the parts, and figure 9-1 the memories. There is no EEPROM.
#[test]
fn every_part_is_built_from_its_description() {
    for (chip, parts) in
        [(attiny102_family::attiny102().unwrap(), 8), (attiny102_family::attiny104().unwrap(), 4)]
    {
        assert_eq!(chip.parts.len(), parts);
        for part in &chip.parts {
            let device = &*Box::leak(Box::new(Device::new(&chip, &part.name).unwrap()));
            assert_eq!(device.flash_words as usize, FLASH_WORDS, "{}", part.name);
            assert_eq!((device.ram_start, device.ram_end), (RAM_START, RAM_END));
            assert!(!device.has_eeprom());
            reduced_build_for(Board::from(Config::new(device)), forever).run(10).unwrap();
        }
    }
}

/// Table 13-1 has the vectors, counted from 0 here as the core counts them, and
/// table 6-1 the pins.
#[test]
fn the_models_have_the_attiny104s_vectors_and_pins() {
    let device = device();
    let model = |name: &str| {
        let planned = device.models.iter().find(|planned| planned.name == name);
        &planned.unwrap_or_else(|| panic!("no {name}")).model
    };
    let Model::Exint { vectors, int, pcint, general, .. } = model("EXINT") else { panic!() };
    let mut expected = exint::Vectors { int: [None; 8], pcint: [Some(2), Some(3), None, None] };
    expected.int[0] = Some(1);
    assert_eq!(*vectors, expected);
    assert_eq!((int[0], *general), (Some(pb(1)), false));
    let port_a = (0..8).map(|bit| (u32::from(bit), pa(bit)));
    let port_b = (0..4).map(|bit| (8 + u32::from(bit), pb(bit)));
    assert_eq!(*pcint, Vec::from_iter(port_a.chain(port_b)));

    let Model::Timer16 { vectors, channels, icp, t, outputs, alternative, outranks, .. } =
        model("TC0")
    else {
        panic!()
    };
    let expected = timer16::Vectors { capt: 4, compa: 6, compb: 7, compc: None, ovf: 5 };
    assert_eq!(*vectors, expected);
    assert_eq!((*channels, *icp, *t, *outranks), (2, pb(2), Some(pa(0)), true));
    assert_eq!(*outputs, [Some(pb(1)), Some(pa(1)), None]);
    let others = Timer16Pins { icp: pa(4), t: pb(3), outputs: [pa(3), pa(5)] };
    assert_eq!(*alternative, Some(others));

    let Model::Wdt { vector, kind, .. } = model("WDT") else { panic!() };
    assert_eq!((*vector, *kind), (9, wdt::Kind::ProtectedDisable));
    let Model::Vlm { vector } = model("VLM") else { panic!() };
    assert_eq!(*vector, 10);

    let Model::Usart { vectors, start, txd, rxd, xck, bit_access, .. } = model("USART0") else {
        panic!()
    };
    assert_eq!(*vectors, usart::Vectors { rx: 13, udre: 14, tx: 15 });
    assert_eq!((*start, *bit_access), (Some(12), false));
    assert_eq!([*txd, *rxd, *xck], [pb(2), pb(3), pb(1)]);

    let Model::Adc { vector, kind, inputs, comparator, ain, aco, .. } = model("ADC") else {
        panic!()
    };
    assert_eq!((*vector, *kind, *comparator), (11, adc::Kind::Attiny102, 8));
    let channels = [pa(0), pa(1), pa(5), pa(6), pb(0), pb(1), pb(2), pb(3)];
    assert_eq!(*inputs, channels.map(|pin| Some(SignalPin::Port(pin))));
    assert_eq!((&ain[..], *aco), (&channels[..2], Some(pb(3))));

    assert_eq!(device.reset_pin, Some(SignalPin::Port(pa(2))));
    assert_eq!((device.xtal1, device.xtal2), (SignalPin::Port(pa(0)), None));
}

/// Figure 5-1: the 8-pin packages have PA0 to PA2 and PB1 to PB3. The bits of
/// the others are there, as the registers' sections make no difference between
/// the chips.
#[test]
fn the_attiny102_has_no_pin_for_pa3_to_pa7_and_pb0() {
    let chip = attiny102_family::attiny102().unwrap();
    for package in &chip.packages {
        let mut pins: Vec<_> = package.pins.iter().flat_map(|(_, pads)| pads).collect();
        pins.sort_unstable();
        assert_eq!(pins, ["PA0", "PA1", "PA2", "PB1", "PB2", "PB3"], "{}", package.name);
    }
    let mut mcu = idle(attiny102_board().program("RSTDISBL"));
    set(&mut mcu, DDRA, 0xFF);
    assert_eq!(get(&mut mcu, DDRA), 0xFF);
}

/// Section 8.12.2 and figure 9-1: SP has 16 bits and starts at RAMEND.
#[test]
fn the_stack_starts_at_the_end_of_sram() {
    let r = ran(board(), |a| {
        a.input(16, SPL).input(17, SPH).push(16).input(18, SPL);
    });
    assert_eq!([r[16], r[17], r[18]], [0x5F, 0x00, 0x5E]);
}

/// Section 9.2 and figure 9-1: the data space has the lock bits, the
/// configuration, the calibration, the signature of table 20-7 and flash.
/// Section 20.3.4.1: a serial number of 10 bytes follows the signature, from
/// offset 0x06, though figure 9-1 ends that section at 0x3FC3.
#[test]
fn the_data_space_has_the_non_volatile_memories() {
    let chips = [(attiny102::device(), 0x0C), (device(), 0x0B)];
    for (device, signature) in chips {
        let config = Config::new(device).unique_id(b"0123456789").unwrap();
        let board = Board::from(config).skip_start_up().calibration(0x5A).program("RSTDISBL");
        let mut mcu = reduced_build_for(board, |a| {
            for (d, addr) in (16..).zip([
                0x3F00, 0x3F40, 0x3F80, 0x3FC0, 0x3FC1, 0x3FC2, 0x3FC6, 0x3FCF, 0x43FE, 0x43FF,
            ]) {
                load(a, d, addr);
            }
            a.halt();
        });
        mcu.mem.flash_load(0x03FE, &[0x34, 0x12]).unwrap();
        run_to_halt(&mut mcu);
        let expected = [0xFF, 0xFE, 0x5A, 0x1E, 0x90, signature, b'0', b'9', 0x34, 0x12];
        assert_eq!(mcu.cpu.r[16..26], expected, "{}", device.part);
    }
}

/// Sections 20.3.1 to 20.3.4.1 have the other bytes reserved, and figure 9-1
/// has nothing in the gaps.
#[test]
fn a_read_of_the_reserved_non_volatile_memory_faults() {
    let read = |addr| {
        let mut mcu = reduced_build_for(board(), |a| {
            load(a, 16, addr);
            a.halt();
        });
        mcu.run(20)
    };
    let what = "a read of a reserved byte of the non-volatile memory";
    for addr in [0x3F01, 0x3F41, 0x3F81, 0x3FC3, 0x3FC5] {
        let fault = in_attiny104(ComponentFault::Unmodelled { what });
        assert_eq!(read(addr), Err(fault), "{addr:#x}");
    }
    for addr in [0x0060, 0x3EFF, 0x3FD0, 0x4400] {
        let fault = in_attiny104(ComponentFault::BadDataAddress { addr: addr.into() });
        assert_eq!(read(addr), Err(fault), "{addr:#x}");
    }
}

/// How long a chip on `board` takes to start.
fn start_up(board: Board) -> Time {
    let mut mcu = reduced_build_for(board, |a| {
        a.halt();
    });
    run_to_halt(&mut mcu);
    // But for the two cycles of the program.
    mcu.now() - US * 2
}

/// Tables 10-2 and 10-3: 64 ms of the 128 kHz oscillator, or 8 ms with "the
/// fast start-up time option" that chapter 3 has for the parts with an F, 6
/// cycles of the RC oscillator and 21 of the system clock, which is that
/// divided by 8.
#[test]
fn the_chip_starts_in_64_ms_or_in_8_ms() {
    let cycles = Time::from_ns(6 * 125) + US * 21;
    let fast = [attiny102::part("ATtiny102F-M7R"), part("ATtiny104F-SSNR")];
    let [small, large] = fast.map(|part| &*Box::leak(Box::new(part.unwrap())));
    for (device, ms) in [(device(), 64), (attiny102::device(), 64), (small, 8), (large, 8)] {
        let took = start_up(Board::new(device).params(Param::Typical));
        let expected = Time::from_ms(ms) + cycles;
        assert!((expected..expected + US).contains(&took), "{}: {took:?}", device.part);
    }
}

/// Sections 10.7.1 and 10.7.3: CLKMSR and CLKPSR are written within four cycles
/// of the signature in CCP. Before that and after it the write changes nothing.
#[test]
fn ccp_opens_the_clocks_registers_for_four_cycles() {
    for (register, value, reset) in [(CLKPSR, 0, 3), (CLKMSR, 1, 0)] {
        let after = |signature, cycles| {
            let r = ran(board(), |a| {
                a.ldi(17, value).ldi(16, signature).out(CCP, 16);
                nops(a, cycles);
                a.out(register, 17);
                nops(a, 20);
                a.input(20, register);
            });
            r[20]
        };
        assert_eq!([0, 3, 4].map(|cycles| after(SIGNATURE, cycles)), [value, value, reset]);
        assert_eq!(after(0, 0), reset);
    }
}

/// Section 20.5: self-programming starts with 0xE7 in CCP and then writes flash
/// through the data space. The datasheet has no time for an erase or a write.
#[test]
fn self_programming_faults() {
    let mut mcu = idle(board());
    let what = "self-programming (CCP 0xE7)";
    let fault = in_peripheral("CCP", PeripheralFault::Unmodelled { what });
    assert_eq!(write(&mut mcu, CCP, 0xE7), Err(in_attiny104(fault)));

    // `ST Z, r16`.
    let mut mcu = reduced_build_for(board(), |a| {
        a.ldi(30, 0x00).ldi(31, 0x43).word(0x8300).halt();
    });
    let what = "self-programming, a write of the flash in data memory";
    assert_eq!(mcu.run(20), Err(in_attiny104(ComponentFault::Unmodelled { what })));
}

/// Table 10-6: CLKPS divides the clock by 1 to 256. The other values are
/// reserved.
#[test]
fn clkps_divides_the_clock_as_in_table_10_6() {
    for clkps in 0..=8 {
        let mut mcu = idle(board());
        unlock_set(&mut mcu, CLKPSR, clkps).unwrap();
        mcu.run(4).unwrap();
        assert_eq!(mcu.chip.clock().hz(), 8_000_000 >> clkps, "{clkps}");
    }
    let mut mcu = idle(board());
    let result = unlock_set(&mut mcu, CLKPSR, 9).and_then(|()| mcu.run(4));
    assert!(result.is_err());
}

/// Table 10-5: CLKMS selects the RC oscillator, the watchdog's or the external
/// clock on CLKI, which is PA0 (table 6-1). 11 is reserved.
#[test]
fn clkms_selects_the_clocks_of_table_10_5() {
    let selected = |clkms| {
        let mut mcu = idle(board().external_clock(12_000_000));
        unlock_set(&mut mcu, CLKMSR, clkms).unwrap();
        mcu.run(20).unwrap();
        mcu.chip.clock().hz()
    };
    assert_eq!([0b00, 0b01, 0b10].map(selected), [1_000_000, 16_000, 1_500_000]);
    let mut mcu = idle(board());
    let result = unlock_set(&mut mcu, CLKMSR, 0b11).and_then(|()| mcu.run(20));
    assert!(result.is_err());
}

/// Tables 10-1 and 22-3: an external clock of up to 12 MHz, from 4.5 V.
#[test]
fn an_external_clock_goes_up_to_12_mhz() {
    let run = |hz| {
        let mut mcu = idle(board().external_clock(hz));
        unlock_set(&mut mcu, CLKMSR, 0b10).and_then(|()| mcu.run(20))
    };
    assert!(run(12_000_000).is_ok());
    assert!(run(12_000_001).is_err());
}

/// Section 10.7.2: the factory's calibration is in OSCCAL after reset, and "the
/// lowest oscillator frequency is reached by programming these bits to zero".
/// Figure 23-40 has 5.5 MHz for 0x00 and 16.7 MHz for 0xFF.
#[test]
fn osccal_tunes_the_rc_oscillator() {
    let mut mcu = idle(board().calibration(0x80));
    assert_eq!(get(&mut mcu, OSCCAL), 0x80);
    mcu.sim.allow(FindingKind::ClockStep);
    let hz = [0x00, 0x80, 0xFF].map(|osccal| {
        set(&mut mcu, OSCCAL, osccal);
        mcu.run(4).unwrap();
        mcu.chip.clock().hz()
    });
    assert!(hz[0] < 600_000 && hz[1] == 1_000_000 && hz[2] > 1_500_000, "{hz:?}");
}

/// Table 20-5: CKOUT has the system clock on PB1, which has no model.
#[test]
fn the_clock_output_is_refused() {
    let error = refusal(board().program("CKOUT"));
    assert!(error.contains("clock output"), "{error}");
}

/// Section 12.6.3: a power-on reset sets PORF, and the external and the
/// watchdog's reset EXTRF and WDRF. A zero clears a flag.
#[test]
fn rstflr_has_the_source_of_the_reset() {
    let mut mcu = idle(board());
    assert_eq!(get(&mut mcu, RSTFLR), PORF);
    set(&mut mcu, RSTFLR, 0);
    assert_eq!(get(&mut mcu, RSTFLR), 0);

    let reset = driver(&mut mcu, "PA2", Drive::High);
    mcu.run(4).unwrap();
    mcu.drive(reset, Drive::Low);
    mcu.advance_to(mcu.now() + US * 10).unwrap();
    assert!(mcu.chip.held_in_reset());
    mcu.drive(reset, Drive::High);
    mcu.advance_to(mcu.now() + Time::from_ms(130)).unwrap();
    assert_eq!(get(&mut mcu, RSTFLR), EXTRF);

    set(&mut mcu, RSTFLR, 0);
    set(&mut mcu, WDTCSR, WDE);
    mcu.advance_to(mcu.now() + Time::from_ms(17)).unwrap();
    mcu.advance_to(mcu.now() + Time::from_ms(130)).unwrap();
    assert_eq!(get(&mut mcu, RSTFLR), WDRF);
}

/// Table 20-5: RSTDISBL has PA2 be an I/O pin, whose level does not reset the
/// chip.
#[test]
fn rstdisbl_makes_reset_an_io_pin() {
    let mut mcu = idle(board().program("RSTDISBL"));
    let pin = driver(&mut mcu, "PA2", Drive::Low);
    mcu.advance_to(mcu.now() + US * 20).unwrap();
    assert!(!mcu.chip.held_in_reset());
    assert_eq!(get(&mut mcu, PINA) & 1 << 2, 0);
    mcu.drive(pin, Drive::High);
    mcu.run(4).unwrap();
    assert_eq!(get(&mut mcu, PINA) & 1 << 2, 1 << 2);
}

/// Table 22-1, note 6: the RESET pin "has a weak drive strength as compared to
/// regular I/O pins".
#[test]
fn the_reset_pin_drives_weakly() {
    let mut mcu = idle(board().program("RSTDISBL"));
    set(&mut mcu, DDRA, 0b1100);
    let rails = mcu.rails;
    let mut low = |pin: &str| {
        let net = mcu.pad(pin).unwrap();
        let mut load = mcu.sim.component_build("R", None).on(rails);
        let resistance = Resistance::from_ohms(2_000);
        load.element_add(Element::Resistor { ends: [net, rails.vcc], resistance });
        mcu.run(10).unwrap();
        mcu.sim.voltage(net, rails.gnd).unwrap()
    };
    let (standard, reset) = (low("PA3"), low("PA2"));
    assert!(standard > 0.0 && reset > 2.0 * standard, "{standard} V, {reset} V");
}

/// Section 14.1: PORTx drives the pins that DDRx has as outputs. Sections
/// 14.5.5 to 14.5.8: port B has four pins, and its registers' other bits read
/// as zero.
#[test]
fn the_ports_drive_their_pins() {
    let mut mcu = idle(board().program("RSTDISBL"));
    for (addr, value) in [(DDRA, 0xFF), (PORTA, 0b1010_0110), (DDRB, 0xFF), (PORTB, 0b1010_0110)] {
        set(&mut mcu, addr, value);
    }
    mcu.run(4).unwrap();
    for (port, pins) in [('A', 8), ('B', 4)] {
        for bit in 0..pins {
            let expected = if 0b1010_0110 & 1 << bit != 0 { Level::High } else { Level::Low };
            assert_eq!(level(&mcu, &format!("P{port}{bit}")), expected, "P{port}{bit}");
        }
    }
    for addr in [PUEA, PUEB] {
        set(&mut mcu, addr, 0xFF);
    }
    let registers = [DDRA, PORTA, PINA, PUEA].map(|addr| get(&mut mcu, addr));
    assert_eq!(registers, [0xFF, 0xA6, 0xA6, 0xFF]);
    let registers = [DDRB, PORTB, PINB, PUEB].map(|addr| get(&mut mcu, addr));
    assert_eq!(registers, [0x0F, 0x06, 0x06, 0x0F]);
}

/// Table 14-1: PUExn alone has the pull-up of an input, whatever PORTxn is.
#[test]
fn puex_has_the_pull_ups_and_not_portx() {
    let mut mcu = idle(board());
    for (port, pue) in [(PORTA, PUEA), (PORTB, PUEB)] {
        set(&mut mcu, port, 0b0010);
        set(&mut mcu, pue, 0b1001);
    }
    mcu.run(4).unwrap();
    for port in ['A', 'B'] {
        let levels = [0, 1, 3].map(|bit| level(&mcu, &format!("P{port}{bit}")));
        assert_eq!(levels, [Level::High, Level::Floating, Level::High], "port {port}");
    }
}

/// Section 14.5.9: BBMA and BBMB are bits 0 and 1 of PORTCR. Each has a
/// tri-state period of one system clock cycle before a pin of its port drives.
#[test]
fn break_before_make_floats_the_pins_of_each_port_for_a_cycle() {
    let floats_for = |portcr: u8| {
        let mut mcu = reduced_build_for(board(), |a| {
            store(a, PORTCR, portcr);
            for addr in [PORTA, PUEA, PORTB, PUEB] {
                store(a, addr, 1);
            }
            nops(a, 5);
            for addr in [DDRA, DDRB] {
                store(a, addr, 1);
            }
            nops(a, 5);
            a.input(20, PORTCR).halt();
        });
        run_to_halt(&mut mcu);
        assert_eq!(mcu.cpu.r[20], portcr & 0b11);
        ["PA0", "PB0"].map(|name| {
            let history = mcu.nets().history(mcu.pad(name).unwrap());
            // The first level is the one before the program.
            let pairs = history[1..].windows(2);
            let floating = pairs.filter(|w| w[0].1 == Level::Floating);
            floating.map(|w| w[1].0 - w[0].0).collect::<Vec<_>>()
        })
    };
    assert_eq!(floats_for(0b01), [vec![US], vec![]]);
    assert_eq!(floats_for(0b10), [vec![], vec![US]]);
    assert_eq!(floats_for(0xFF), [vec![US], vec![US]]);
}

/// Sections 11.6.1, 11.6.2 and 13.4.1 to 13.4.7 have the bits of SMCR, PRR and
/// the external interrupts' registers. The others read as zero.
#[test]
fn the_control_registers_have_the_bits_of_their_sections() {
    let mut mcu = idle(board());
    for pin in (0..8).map(|n| format!("PA{n}")).chain((0..4).map(|n| format!("PB{n}"))) {
        driver(&mut mcu, &pin, Drive::High);
    }
    for (addr, bits) in [
        (SMCR, 0x0F),
        (PRR, 0x07),
        (EICRA, 0x03),
        (EIMSK, 0x01),
        (PCICR, 0x03),
        (PCMSK0, 0xFF),
        (PCMSK1, 0x0F),
    ] {
        assert_eq!(get(&mut mcu, addr), 0, "{addr:#x}");
        set(&mut mcu, addr, 0xFF);
        assert_eq!(get(&mut mcu, addr), bits, "{addr:#x}");
        set(&mut mcu, addr, 0);
    }
}

/// A chip that sleeps with `smcr` in SMCR, and the pin `wake`, which is high.
/// `setup` enables an interrupt.
fn asleep(smcr: u8, wake: &str, setup: impl FnOnce(&mut Asm)) -> (Standalone, DriverId) {
    let mut mcu = interrupted(board(), |a| {
        setup(a);
        store(a, SMCR, smcr);
        a.sei().sleep().halt();
    });
    let pin = driver(&mut mcu, wake, Drive::High);
    mcu.start().unwrap();
    assert_eq!(mcu.advance_to(mcu.time_of_cycle(200)), Ok(Stop::Deadline));
    assert!(mcu.cpu.sleeping);
    (mcu, pin)
}

/// Whether such a chip takes the interrupt in the 100 ms after the pin falls.
fn woken(smcr: u8, wake: &str, setup: impl FnOnce(&mut Asm)) -> bool {
    let (mut mcu, pin) = asleep(smcr, wake, setup);
    mcu.drive(pin, Drive::Low);
    let late = mcu.now() + Time::from_ms(100);
    mcu.advance_to(late).unwrap();
    assert_eq!(mcu.cpu.sleeping, mcu.cpu.r[20] == 0);
    !mcu.cpu.sleeping
}

/// Table 11-1 and its note 1: a pin change and a low level on INT0 wake the
/// chip from every sleep mode, and an edge on INT0 only from idle mode.
#[test]
fn the_external_interrupts_wake_the_chip_as_in_table_11_1() {
    for mode in MODES {
        for (pin, mask, bit, enable) in [("PA7", PCMSK0, 7, 1), ("PB2", PCMSK1, 2, 2)] {
            let wakes = woken(SE | mode, pin, |a| {
                store(a, mask, 1 << bit);
                store(a, PCICR, enable);
            });
            assert!(wakes, "{pin}, {mode:#x}");
        }
        let falling = woken(SE | mode, "PB1", |a| {
            store(a, EICRA, 0b10);
            store(a, EIMSK, 1);
        });
        assert_eq!(falling, mode == 0, "{mode:#x}");
        // A level has to be held until the chip is awake.
        let (mut mcu, pin) = asleep(SE | mode, "PB1", |a| store(a, EIMSK, 1));
        mcu.drive(pin, Drive::Low);
        step_to(&mut mcu, HANDLER);
    }
}

/// Table 11-1: Timer/Counter0 wakes the chip from idle mode alone, and the
/// watchdog from every mode.
#[test]
fn the_watchdog_and_the_timer_wake_the_chip_as_in_table_11_1() {
    for mode in MODES {
        let wakes = |setup: fn(&mut Asm)| {
            let mut mcu = interrupted(board(), |a| {
                setup(a);
                store(a, SMCR, SE | mode);
                a.sei().sleep().cli().halt();
            });
            mcu.advance_to(Time::from_ms(80)).unwrap();
            mcu.cpu.r[20] != 0
        };
        assert!(wakes(|a| store(a, WDTCSR, WDIE)), "{mode:#x}");
        let timer = wakes(|a| {
            store(a, TIMSK0, 1);
            store(a, TCCR0B, 1);
        });
        assert_eq!(timer, mode == 0, "{mode:#x}");
    }
}

/// Table 11-2: SM2:0 of 011, 101, 110 and 111 are reserved.
#[test]
fn the_reserved_sleep_modes_fault() {
    for sm in [0b011, 0b101, 0b110, 0b111] {
        let mut mcu = reduced_build_for(board(), |a| {
            store(a, SMCR, SE | sm << 1);
            a.sleep().halt();
        });
        let what = "SLEEP with a reserved sleep mode (SMCR SM2:0)";
        assert_eq!(mcu.run(100), Err(undefined("SYSTEM", what)), "{sm:03b}");
    }
}

/// Table 10-4: from power-down the oscillator starts in 6 of its cycles.
/// Section 10.6.3: from the other modes "no oscillator start-up time is
/// introduced".
#[test]
fn only_power_down_has_a_start_up_time() {
    let took = |mode| {
        let (mut mcu, pin) = asleep(SE | mode, "PA0", |a| {
            store(a, PCMSK0, 1);
            store(a, PCICR, 1);
        });
        let at = mcu.now();
        mcu.drive(pin, Drive::Low);
        step_to(&mut mcu, 2);
        (mcu.now() - at).as_ps() / 1_000
    };
    let (standby, down) = (took(STANDBY), took(POWER_DOWN));
    assert!((standby + 500..=standby + 2_000).contains(&down), "{standby} ns, {down} ns");
}

/// Section 13.4.1: ISC0 of 01 has any edge set INTF0, 10 a falling one and 11 a
/// rising one. Section 13.4.3: the flag "is always cleared when INT0 is
/// configured as a level interrupt".
#[test]
fn eicra_selects_the_edges_of_int0() {
    for (isc, flags) in
        [(0b00, [false; 2]), (0b01, [true; 2]), (0b10, [true, false]), (0b11, [false, true])]
    {
        let mut mcu = idle(board());
        let pin = driver(&mut mcu, "PB1", Drive::High);
        set(&mut mcu, EICRA, isc);
        mcu.run(10).unwrap();
        set(&mut mcu, EIFR, 1);
        let seen = [Drive::Low, Drive::High].map(|drive| {
            mcu.drive(pin, drive);
            mcu.run(10).unwrap();
            let flag = get(&mut mcu, EIFR) == 1;
            set(&mut mcu, EIFR, 1);
            flag
        });
        assert_eq!(seen, flags, "{isc:02b}");
    }
}

/// Sections 13.4.4 to 13.4.7: a change of a pin that PCMSK0 or 1 has sets PCIF0
/// or 1, and its interrupt takes vector 3 or 4.
#[test]
fn a_pin_change_sets_its_groups_flag() {
    for (name, mask, bit, flag, vector) in [
        ("PA0", PCMSK0, 0, 1, 2),
        ("PA7", PCMSK0, 7, 1, 2),
        ("PB0", PCMSK1, 0, 2, 3),
        ("PB3", PCMSK1, 3, 2, 3),
    ] {
        let mut mcu = interrupted(board(), |a| {
            a.sei();
            forever(a);
        });
        let pin = driver(&mut mcu, name, Drive::High);
        set(&mut mcu, mask, 1 << bit);
        mcu.run(10).unwrap();
        set(&mut mcu, PCIFR, 0xFF);
        mcu.drive(pin, Drive::Low);
        mcu.run(10).unwrap();
        assert_eq!(get(&mut mcu, PCIFR), flag, "{name}");
        set(&mut mcu, PCICR, flag);
        step_to(&mut mcu, vector);
        assert_eq!(get(&mut mcu, PCIFR), 0, "{name}");
    }
}

/// Table 12-3: WDP3:0 select 2K cycles of the 128 kHz oscillator, 16 ms, up to
/// 1024K, 8 s. Table 13-1: the interrupt takes vector 10.
#[test]
fn the_watchdog_times_out_after_16_ms_to_8_s() {
    for wdp in 0..=9 {
        let mut mcu = interrupted(board(), |a| {
            store(a, WDTCSR, WDIE | (wdp & 8) << 2 | wdp & 7);
            store(a, SMCR, SE | POWER_DOWN);
            a.sei().sleep();
            forever(a);
        });
        step_to(&mut mcu, 9);
        let took = mcu.now();
        let expected = Time::from_ms(16 << wdp);
        // And the cycles of 1 µs before the write and to the vector.
        assert!((expected..expected + US * 100).contains(&took), "WDP {wdp}: {took:?}");
    }
}

/// Table 12-1 and section 12.5.2: at safety level 1 clearing WDE takes the
/// signature and changing the time-out does not. At level 2, with WDTON
/// programmed, the watchdog is always on and the time-out takes it too.
#[test]
fn the_signature_protects_wde_and_with_wdton_the_time_out() {
    let mut mcu = idle(board());
    set(&mut mcu, WDTCSR, WDE | 0b101);
    set(&mut mcu, WDTCSR, 0b100);
    assert_eq!(get(&mut mcu, WDTCSR), WDE | 0b100);
    unlock_set(&mut mcu, WDTCSR, 0).unwrap();
    assert_eq!(get(&mut mcu, WDTCSR), 0);

    let mut mcu = idle(board().program("WDTON"));
    set(&mut mcu, WDTCSR, WDE | 0b101);
    assert_eq!(get(&mut mcu, WDTCSR), WDE);
    unlock_set(&mut mcu, WDTCSR, 0b101).unwrap();
    assert_eq!(get(&mut mcu, WDTCSR), WDE | 0b101);
}

/// Sections 20.7.1 and 20.7.2: NVMCSR and NVMCMD are for an external programmer
/// and self-programming. The register summary, chapter 24, has nothing at 0x18
/// and 0x38.
#[test]
fn registers_without_a_model_fault() {
    let reserved = "a reserved I/O register";
    for (addr, name) in [(NVMCSR, "NVMCSR"), (NVMCMD, "NVMCMD"), (0x18, reserved), (0x38, reserved)]
    {
        let mut mcu = idle(board());
        let result = mcu.read(u32::from(addr), Size::Byte);
        let fault = in_attiny104(ComponentFault::Unmodelled { what: name });
        assert_eq!(result, Err(fault));
    }
}
