//! The ATtiny40 at its pins, from doc8263B. What it has in common with the
//! ATtiny10 is tested there, such as the cycles of the reduced core. The ADC
//! and the comparator are in `adc/tests/attiny40.rs`.

use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Element, Level};
use microsim_core::sim::{Sim, Time};
use microsim_core::units::Resistance;
use microsim_core::{ComponentFault, Fault, FindingKind, PeripheralFault};

use super::*;
use crate::asm::Asm;
use crate::cpu::Reduced;
use crate::device::{Model, Pin, SignalPin};
use crate::testing::{Board, in_peripheral, in_u1, reduced_build_for, run_to_halt, step_to};
use crate::{adc, exint, timer8, timer8_16, wdt};

mod serial;

// The registers' addresses in the I/O space, which is data memory too, chapter
// 22.
const PINA: u16 = 0x00;
const DDRA: u16 = 0x01;
const PORTA: u16 = 0x02;
const PUEA: u16 = 0x03;
const PINB: u16 = 0x04;
const DDRB: u16 = 0x05;
const PORTB: u16 = 0x06;
const PUEB: u16 = 0x07;
const PORTCR: u16 = 0x08;
const PCMSK0: u16 = 0x09;
const PCMSK1: u16 = 0x0A;
const GIFR: u16 = 0x0B;
const GIMSK: u16 = 0x0C;
const ADMUX: u16 = 0x10;
const OCR0B: u16 = 0x15;
const OCR0A: u16 = 0x16;
const TCNT0: u16 = 0x17;
const TCCR0B: u16 = 0x18;
const TCCR0A: u16 = 0x19;
const PCMSK2: u16 = 0x1A;
const PINC: u16 = 0x1B;
const DDRC: u16 = 0x1C;
const PORTC: u16 = 0x1D;
const PUEC: u16 = 0x1E;
const RAMDR: u16 = 0x1F;
const RAMAR: u16 = 0x20;
const OCR1B: u16 = 0x21;
const OCR1A: u16 = 0x22;
const TCNT1L: u16 = 0x23;
const TCCR1A: u16 = 0x24;
const TIFR: u16 = 0x25;
const TIMSK: u16 = 0x26;
const TCNT1H: u16 = 0x27;
const TWSCRB: u16 = 0x2C;
const TWSCRA: u16 = 0x2D;
const SPDR: u16 = 0x2E;
const SPCR: u16 = 0x30;
const WDTCSR: u16 = 0x31;
const NVMCSR: u16 = 0x32;
const NVMCMD: u16 = 0x33;
const PRR: u16 = 0x35;
const CLKPSR: u16 = 0x36;
const CLKMSR: u16 = 0x37;
const OSCCAL: u16 = 0x39;
const MCUCR: u16 = 0x3A;
const RSTFLR: u16 = 0x3B;
const CCP: u16 = 0x3C;
const SPL: u16 = 0x3D;
const SPH: u16 = 0x3E;

/// The signature of section 4.8.1.
const SIGNATURE: u8 = 0xD8;

// MCUCR's, sections 7.5.1 and 9.3.1, with SM2:0 of each mode of table 7-2.
const SE: u8 = 1 << 0;
const ADC_NOISE_REDUCTION: u8 = 0b001 << 1;
const POWER_DOWN: u8 = 0b010 << 1;
const STANDBY: u8 = 0b100 << 1;
const BODS: u8 = 1 << 4;

const MODES: [u8; 4] = [0, ADC_NOISE_REDUCTION, POWER_DOWN, STANDBY];

// GIMSK's and GIFR's, sections 9.3.2 and 9.3.3.
const PCIE2: u8 = 1 << 6;
const PCIE1: u8 = 1 << 5;
const PCIE0: u8 = 1 << 4;
const INT0: u8 = 1 << 0;

// WDTCSR's, section 8.5.1.
const WDIE: u8 = 1 << 6;
const WDE: u8 = 1 << 3;

// RSTFLR's, section 8.5.2.
const WDRF: u8 = 1 << 3;
const BORF: u8 = 1 << 2;
const EXTRF: u8 = 1 << 1;
const PORF: u8 = 1 << 0;

/// Where the programs of [`interrupted`] have the handler that every vector
/// but reset's jumps to. It counts in r20.
const HANDLER: u16 = 20;

/// The cycles of the system clock, at 1 MHz, in a microsecond.
const US: Time = Time::from_us(1);

/// An ATtiny40 at 1 MHz from its RC oscillator divided by 8, as it starts.
/// That and the watchdog oscillator run at their nominal frequencies.
fn board() -> Board {
    started().skip_start_up()
}

/// One with the same oscillators and its start-up time.
fn started() -> Board {
    Board::new(device()).param("fWDT", Param::Typical).unwrap()
}

/// The fault a run stops with where U1, the ATtiny40 under test, faults with
/// `fault`.
fn in_attiny40(fault: ComponentFault) -> Fault {
    in_u1(PART, fault)
}

/// The fault of its peripheral `peripheral` for `what`, which the datasheet
/// does not define.
fn undefined(peripheral: &str, what: &'static str) -> Fault {
    in_attiny40(in_peripheral(peripheral, PeripheralFault::Undefined { what }))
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

/// A chip on `board` with a vector table, table 9-1: a word for each of the 18
/// vectors. After reset it runs `main`, which has to end the program.
fn interrupted(board: Board, main: impl FnOnce(&mut Asm)) -> Standalone {
    reduced_build_for(board, |a| {
        a.rjmp(HANDLER + 2);
        while a.here() < 18 {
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

fn pc(bit: u8) -> Pin {
    Pin { port: 'C', bit }
}

/// Chapter 24 has the parts, and figure 5-1 the memories. There is no EEPROM.
#[test]
fn every_part_is_built_from_its_description() {
    let chip = description().unwrap();
    assert_eq!(chip.parts.len(), 3);
    for part in &chip.parts {
        let device = Device::new(&chip, &part.name).unwrap();
        assert_eq!(device.flash_words as usize, FLASH_WORDS, "{}", part.name);
        assert_eq!((device.ram_start, device.ram_end), (RAM_START, RAM_END));
        assert!(!device.has_eeprom());
    }
}

/// Table 9-1 has the vectors, counted from 0 here as the core counts them, and
/// tables 10-3, 10-7 and 10-10 the pins.
#[test]
fn the_models_have_the_attiny40s_vectors_and_pins() {
    let device = device();
    let model = |name: &str| {
        let planned = device.models.iter().find(|planned| planned.name == name);
        &planned.unwrap_or_else(|| panic!("no {name}")).model
    };
    let Model::Exint { vectors, int, pcint, general, .. } = model("EXINT") else { panic!() };
    let mut expected = exint::Vectors { int: [None; 8], pcint: [Some(2), Some(3), Some(4), None] };
    expected.int[0] = Some(1);
    assert_eq!(*vectors, expected);
    assert_eq!((int[0], *general), (Some(pc(2)), true));
    let port_a = (0..8).map(|bit| (u32::from(bit), pa(bit)));
    let port_b = (0..4).map(|bit| (8 + u32::from(bit), pb(bit)));
    let port_c = (0..6).map(|bit| (16 + u32::from(bit), pc(bit)));
    assert_eq!(*pcint, Vec::from_iter(port_a.chain(port_b).chain(port_c)));

    let Model::Wdt { vector, kind, .. } = model("WDT") else { panic!() };
    assert_eq!((*vector, *kind), (5, wdt::Kind::ProtectedDisable));

    let Model::Timer8Or16 { kind, vectors, icp, t, .. } = model("TC1") else { panic!() };
    assert_eq!(*vectors, timer8_16::Vectors { capt: 6, compa: 7, compb: 8, ovf: 9 });
    assert_eq!((*kind, *icp, *t), (timer8_16::Kind::Attiny40, pc(1), Some(pc(1))));

    let Model::Timer8 { vectors, t, outputs, .. } = model("TC0") else { panic!() };
    assert_eq!(*vectors, timer8::Vectors { compa: 10, compb: Some(11), ovf: 12 });
    assert_eq!((*t, *outputs), (Some(pa(4)), [Some(pc(0)), Some(pa(5))]));

    let Model::TwiSlave { vector, scl, sda, .. } = model("TWI") else { panic!() };
    assert_eq!((*vector, *scl, *sda), (15, pc(1), pc(4)));

    let Model::Spi { vector, ss, sck, mosi, miso, .. } = model("SPI") else { panic!() };
    assert_eq!((*vector, [*ss, *sck, *mosi, *miso]), (16, [pc(0), pc(1), pc(4), pc(2)]));

    let Model::Adc { vector, comparator, inputs, ain, kind, aref, .. } = model("ADC") else {
        panic!()
    };
    assert_eq!((*vector, *comparator, *kind), (14, 13, adc::Kind::Attiny40));
    let channels = (0..8).map(pa).chain((0..4).map(pb));
    assert_eq!(*inputs, Vec::from_iter(channels.map(|pin| Some(SignalPin::Port(pin)))));
    assert_eq!((&ain[..], *aref), (&[pa(1), pa(2)][..], None));

    assert_eq!(device.reset_pin, Some(SignalPin::Port(pc(3))));
    assert_eq!((device.xtal1, device.xtal2), (SignalPin::Port(pc(5)), None));
}

/// Section 4.8.2: the stack pointer "is implemented as two 8-bit registers in
/// the I/O space", which start at RAMEND. The table there has SPH's bits as
/// read only, while section 4.8 has the program set the stack pointer. In
/// Microchip's simulator core the program can write them, as here.
#[test]
fn the_stack_pointer_has_16_bits() {
    let r = ran(board(), |a| {
        a.input(16, SPL).input(17, SPH);
        a.ldi(18, 0x00).ldi(19, 0x01).out(SPH, 19).out(SPL, 18).push(16).input(20, SPL);
        a.input(21, SPH);
    });
    assert_eq!([r[16], r[17], r[20], r[21]], [0x3F, 0x01, 0xFF, 0x00]);
}

/// Table 5-1: RAMAR has the address of the data space from 0x40 on, and that of
/// the last 64 bytes of SRAM from 0x00 on, which are at 0x0100 there.
#[test]
fn ramdr_is_the_byte_of_sram_that_ramar_selects() {
    for (physical, address) in [(0x40, 0x0040), (0xFF, 0x00FF), (0x00, 0x0100), (0x3F, 0x013F)] {
        let mut mcu = reduced_build_for(board(), |a| {
            store(a, RAMAR, physical);
            store(a, RAMDR, 0xA5);
            a.input(20, RAMAR).input(21, RAMDR);
            load(a, 22, address);
            a.halt();
        });
        run_to_halt(&mut mcu);
        assert_eq!(mcu.mem.peek(address), Some(0xA5), "{physical:#x}");
        assert_eq!(mcu.cpu.r[20..23], [physical, 0xA5, 0xA5], "{physical:#x}");
    }
}

/// Section 5.3: in registers up to 0x1F, "the value of single bits can be
/// checked by using the SBIS and SBIC instructions", and RAMDR is the last of
/// them.
#[test]
fn sbic_tests_a_bit_of_sram_through_ramdr() {
    let mut mcu = reduced_build_for(board(), |a| {
        store(a, RAMAR, 0x80);
        store(a, RAMDR, 0b1000_1110);
        // SBIC, with DS40002198B's opcode.
        let sbic = |bit| 0x9900 | RAMDR << 3 | bit;
        a.ldi(20, 1).word(sbic(7)).subi(20, 0xFF).word(sbic(0)).subi(20, 0xFF).halt();
    });
    run_to_halt(&mut mcu);
    assert_eq!(mcu.cpu.r[20], 2);
}

/// Section 5.3: registers up to 0x1F "are directly bit-accessible using the SBI
/// and CBI instructions", which "will only operate on the specified bit". In
/// Microchip's simulator core both replace the whole byte of SRAM, with a one
/// in the specified bit alone.
#[test]
fn sbi_and_cbi_on_ramdr_are_undefined() {
    for access in [(|a| _ = a.sbi(RAMDR, 7)) as fn(&mut Asm), |a| _ = a.cbi(RAMDR, 0)] {
        let mut mcu = reduced_build_for(board(), |a| {
            store(a, RAMAR, 0x80);
            store(a, RAMDR, 0x0F);
            access(a);
            a.halt();
        });
        let what = "SBI or CBI on RAMDR, which may change other bits of the byte too";
        assert_eq!(mcu.run(10), Err(undefined("RAM", what)));
        assert_eq!(mcu.mem.peek(0x80), Some(0x0F));
    }
}

/// Section 5.2.3: an access of RAMDR is made "within the same instruction
/// cycle" as that of the register.
#[test]
fn an_access_of_ramdr_takes_a_cycle() {
    let mut mcu = reduced_build_for(board(), |a| {
        a.ldi(16, 0x40).out(RAMAR, 16).out(RAMDR, 16).input(17, RAMDR).halt();
    });
    for cycles in 1..=4 {
        mcu.step().unwrap();
        assert_eq!(mcu.cycles(), cycles);
    }
}

/// Section 5.4.1: "The initial value of RAMAR is undefined and a proper value
/// must be therefore written before the RAM may be accessed."
#[test]
fn ramdr_before_ramar_is_undefined_and_a_read_of_ramar_a_finding() {
    for access in [
        (|a| _ = a.input(16, RAMDR)) as fn(&mut Asm),
        |a| _ = a.out(RAMDR, 16),
        |a| _ = a.sbi(RAMDR, 0),
    ] {
        let mut mcu = reduced_build_for(board(), |a| {
            access(a);
            a.halt();
        });
        let what = "an access of RAMDR before RAMAR is written after a reset";
        assert_eq!(mcu.run(10), Err(undefined("RAM", what)));
    }
    let mut mcu = idle(board());
    mcu.sim.allow(FindingKind::UndefinedRegister);
    get(&mut mcu, RAMAR);
    let kinds: Vec<_> = mcu.sim.findings().iter().map(|finding| finding.kind).collect();
    assert_eq!(kinds, [FindingKind::UndefinedRegister]);
    set(&mut mcu, RAMAR, 0x40);
    assert_eq!(get(&mut mcu, RAMAR), 0x40);
    assert_eq!(mcu.sim.findings().len(), 1);
}

/// Only the program reaches SRAM through RAMDR. A test reaches it directly.
#[test]
fn a_test_bench_cannot_access_ramdr() {
    let mut mcu = idle(board());
    set(&mut mcu, RAMAR, 0x40);
    assert!(mcu.read(RAMDR.into(), Size::Byte).is_err());
    assert!(write(&mut mcu, RAMDR, 1).is_err());
}

/// Section 5.2 and figure 5-1: the data space has the lock bits, the
/// configuration, the calibration, the signature of table 19-7 and flash. The
/// figure has flash end at 0x47FF, but sections 5.1 and 19.3.2 have 4 KiB of
/// it.
#[test]
fn the_data_space_has_the_non_volatile_memories() {
    let board = board().calibration(0x5A).program("RSTDISBL");
    let mut mcu = reduced_build_for(board, |a| {
        for (d, addr) in [
            (16, 0x3F00),
            (17, 0x3F40),
            (18, 0x3F80),
            (19, 0x3FC0),
            (20, 0x3FC1),
            (21, 0x3FC2),
            (22, 0x4FFE),
            (23, 0x4FFF),
        ] {
            load(a, d, addr);
        }
        a.halt();
    });
    mcu.mem.flash_load(0x0FFE, &[0x34, 0x12]).unwrap();
    run_to_halt(&mut mcu);
    assert_eq!(mcu.cpu.r[16..24], [0xFF, 0xFE, 0x5A, 0x1E, 0x92, 0x0E, 0x34, 0x12]);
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

/// Table 6-1: 64 ms of the 128 kHz oscillator, 6 cycles of the RC oscillator
/// and 21 of the system clock, which is that divided by 8. Its note 2: "When
/// the Brown-out Detection is enabled, the reset start-up time is 128 ms after
/// powering up the device."
#[test]
fn the_chip_starts_in_64_ms_or_in_128_ms_with_the_brown_out_detector() {
    let cycles = Time::from_ns(6 * 125) + US * 21;
    for (bodlevel, ms) in [(0b111, 64), (0b110, 128), (0b101, 128), (0b100, 128)] {
        let took = start_up(started().fuse("BODLEVEL", bodlevel));
        let expected = Time::from_ms(ms) + cycles;
        assert!((expected..expected + US).contains(&took), "{bodlevel:03b}: {took:?}");
    }
}

/// Table 6-4: CLKPS divides the clock by 1 to 256. The other values are
/// reserved.
#[test]
fn clkps_divides_the_clock_as_in_table_6_4() {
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

/// Table 6-3: CLKMS selects the RC oscillator, the watchdog's or the external
/// clock on CLKI, which is PC5 (table 10-10). 11 is reserved.
#[test]
fn clkms_selects_the_clocks_of_table_6_3() {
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

/// Table 20-3: an external clock of up to 12 MHz, from 4.5 V.
#[test]
fn an_external_clock_goes_up_to_12_mhz() {
    let run = |hz| {
        let mut mcu = idle(board().external_clock(hz));
        unlock_set(&mut mcu, CLKMSR, 0b10).and_then(|()| mcu.run(20))
    };
    assert!(run(12_000_000).is_ok());
    assert!(run(12_000_001).is_err());
}

/// Section 6.5.3: the factory's calibration is in OSCCAL after reset. "A
/// setting of 0x00 gives the lowest frequency, and a setting of 0xFF gives the
/// highest". Figure 21-57 has 3.45 MHz and 13.4 MHz for them.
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
    assert!(hz[0] < 600_000 && hz[1] == 1_000_000 && hz[2] > 1_600_000, "{hz:?}");
}

/// Table 19-5: CKOUT has the system clock on PC2, which has no model.
#[test]
fn the_clock_output_is_refused() {
    let error = refusal(board().program("CKOUT"));
    assert!(error.contains("clock output"), "{error}");
}

/// Section 8.2: a power-on reset sets PORF, and the external and the watchdog's
/// reset EXTRF and WDRF. Section 8.5.2: a zero clears a flag.
#[test]
fn rstflr_has_the_source_of_the_reset() {
    let mut mcu = idle(board());
    assert_eq!(get(&mut mcu, RSTFLR), PORF);
    set(&mut mcu, RSTFLR, 0);
    assert_eq!(get(&mut mcu, RSTFLR), 0);

    let reset = driver(&mut mcu, "PC3", Drive::High);
    mcu.run(4).unwrap();
    mcu.drive(reset, Drive::Low);
    mcu.advance_to(mcu.now() + US * 10).unwrap();
    assert!(mcu.chip.held_in_reset());
    mcu.drive(reset, Drive::High);
    mcu.advance_to(mcu.now() + Time::from_ms(66)).unwrap();
    assert_eq!(get(&mut mcu, RSTFLR), EXTRF);

    set(&mut mcu, RSTFLR, 0);
    set(&mut mcu, WDTCSR, WDE);
    mcu.advance_to(mcu.now() + Time::from_ms(17)).unwrap();
    mcu.advance_to(mcu.now() + Time::from_ms(66)).unwrap();
    assert_eq!(get(&mut mcu, RSTFLR), WDRF);
}

/// A chip whose brown-out detector is at `bodlevel`, on 5 V.
fn watched(bodlevel: u8) -> Standalone {
    let mut mcu = idle(board().params(Param::Typical).fuse("BODLEVEL", bodlevel));
    on_any_supply(&mut mcu);
    mcu
}

/// Have `mcu` on 5 V, and let it run on a supply too low for it.
fn on_any_supply(mcu: &mut Standalone) {
    for kind in [FindingKind::SupplyRange, FindingKind::SpeedGrade, FindingKind::UnknownInput] {
        mcu.sim.allow(kind);
    }
    mcu.volts_set(5.0);
}

/// Put `mcu` on `volts` for a millisecond. Whether it is held in reset then.
fn held_at(mcu: &mut Standalone, volts: f64) -> bool {
    mcu.advance_to(mcu.now() + US * 100).unwrap();
    mcu.volts_set(volts);
    mcu.advance_to(mcu.now() + Time::from_ms(1)).unwrap();
    mcu.chip.held_in_reset()
}

/// Table 20-6: BODLEVEL 110 has the detector reset the chip below 1.8 V, 101
/// below 2.7 V and 100 below 4.3 V. 111 disables it. Section 8.5.2: the reset
/// sets BORF.
///
/// Section 8.2.4: the detection level is "VBOT+ = VBOT + VHYST/2 and VBOT- =
/// VBOT - VHYST/2". Figures 21-44 to 21-46 have the two of each level 70, 67
/// and 27 mV apart.
#[test]
fn bodlevel_selects_the_level_of_the_brown_out_detector_and_its_hysteresis() {
    for (bodlevel, vbot, vhyst) in [(0b110, 1.8, 0.027), (0b101, 2.7, 0.067), (0b100, 4.3, 0.070)] {
        let (low, high) = (vbot - vhyst / 2.0, vbot + vhyst / 2.0);
        let mut mcu = watched(bodlevel);
        assert!(!held_at(&mut mcu, low + 0.002), "{bodlevel:03b}");
        assert!(held_at(&mut mcu, low - 0.002), "{bodlevel:03b}");
        assert!(held_at(&mut mcu, high - 0.002), "{bodlevel:03b}");
        mcu.volts_set(high + 0.002);
        mcu.advance_to(mcu.now() + Time::from_ms(140)).unwrap();
        assert!(!mcu.chip.held_in_reset(), "{bodlevel:03b}");
        assert_eq!(get(&mut mcu, RSTFLR) & BORF, BORF, "{bodlevel:03b}");
        assert!(!held_at(&mut watched(0b111), low - 0.002), "{bodlevel:03b} disabled");
    }
}

/// Table 20-6: the values without a level are reserved.
#[test]
fn the_reserved_bodlevels_are_refused() {
    for bodlevel in 0b000..=0b011 {
        let error = refusal(board().fuse("BODLEVEL", bodlevel));
        assert!(error.contains("reserved"), "{bodlevel:03b}: {error}");
    }
}

/// Section 7.5.1: BODS is set within four cycles of the signature in CCP, and
/// clearing it "does not require protected sequence". CCP protects none of the
/// other bits of MCUCR (section 4.8.1, note 2).
#[test]
fn bods_is_set_within_four_cycles_of_the_signature() {
    let after = |signature, cycles| {
        let r = ran(board(), |a| {
            a.ldi(17, BODS | POWER_DOWN).ldi(16, signature).out(CCP, 16);
            nops(a, cycles);
            a.out(MCUCR, 17).input(20, MCUCR);
        });
        r[20]
    };
    let set = BODS | POWER_DOWN;
    assert_eq!([0, 3, 4].map(|cycles| after(SIGNATURE, cycles)), [set, set, POWER_DOWN]);
    assert_eq!(after(0, 0), POWER_DOWN);

    let mut mcu = idle(board());
    unlock_set(&mut mcu, MCUCR, BODS).unwrap();
    mcu.run(100).unwrap();
    // It stays, without the sequence of the ATmega328P's BODSE.
    assert_eq!(get(&mut mcu, MCUCR), BODS);
    set_and_read(&mut mcu, BODS, BODS);
    set_and_read(&mut mcu, 0, 0);
}

fn set_and_read(mcu: &mut Standalone, value: u8, expected: u8) {
    set(mcu, MCUCR, value);
    assert_eq!(get(mcu, MCUCR), expected);
}

/// Section 7.2: "Writing this bit to one turns off BOD in Power-Down and
/// Stand-By, while writing a zero keeps the BOD active."
#[test]
fn bods_turns_the_detector_off_in_power_down_and_standby() {
    let resets = |mode, bods| {
        let bod = board().params(Param::Typical).fuse("BODLEVEL", 0b101);
        let (mut mcu, _) = asleep_with(bod, SE | mode | bods, "PA0", |_| {});
        on_any_supply(&mut mcu);
        held_at(&mut mcu, 2.4)
    };
    for mode in MODES {
        assert!(resets(mode, 0), "{mode:#x}");
        let stays = mode == 0 || mode == ADC_NOISE_REDUCTION;
        assert_eq!(resets(mode, BODS), stays, "{mode:#x}");
    }
}

/// Table 19-5: RSTDISBL has PC3 be an I/O pin, whose level does not reset the
/// chip.
#[test]
fn rstdisbl_makes_reset_an_io_pin() {
    let mut mcu = idle(board().program("RSTDISBL"));
    let pin = driver(&mut mcu, "PC3", Drive::Low);
    mcu.advance_to(mcu.now() + US * 20).unwrap();
    assert!(!mcu.chip.held_in_reset());
    assert_eq!(get(&mut mcu, PINC) & 1 << 3, 0);
    mcu.drive(pin, Drive::High);
    mcu.run(4).unwrap();
    assert_eq!(get(&mut mcu, PINC) & 1 << 3, 1 << 3);
}

/// Table 20-1, note 6: the RESET pin "has a weak drive strength as compared to
/// regular I/O pins".
#[test]
fn the_reset_pin_drives_weakly() {
    let mut mcu = idle(board().program("RSTDISBL"));
    set(&mut mcu, DDRC, 0b1001);
    let rails = mcu.rails;
    let mut low = |pin: &str| {
        let net = mcu.pad(pin).unwrap();
        let mut load = mcu.sim.component_build("R", None).on(rails);
        let resistance = Resistance::from_ohms(1_000);
        load.element_add(Element::Resistor { ends: [net, rails.vcc], resistance });
        mcu.run(10).unwrap();
        mcu.sim.voltage(net, rails.gnd).unwrap()
    };
    let (standard, reset) = (low("PC0"), low("PC3"));
    assert!(standard > 0.0 && reset > 2.0 * standard, "{standard} V, {reset} V");
}

/// Section 10.1: PORTx drives the pins that DDRx has as outputs. Sections
/// 10.4.6 to 10.4.13: port B has four pins and port C six, and their registers'
/// other bits read as zero.
#[test]
fn the_ports_drive_their_pins() {
    let mut mcu = idle(board().program("RSTDISBL"));
    for (letter, pins, [pin, ddr, port, pue]) in [
        ('A', 8, [PINA, DDRA, PORTA, PUEA]),
        ('B', 4, [PINB, DDRB, PORTB, PUEB]),
        ('C', 6, [PINC, DDRC, PORTC, PUEC]),
    ] {
        for (addr, value) in [(ddr, 0xFF), (port, 0b1010_0110), (pue, 0xFF)] {
            set(&mut mcu, addr, value);
        }
        mcu.run(4).unwrap();
        for bit in 0..pins {
            let expected = if 0b1010_0110 & 1 << bit != 0 { Level::High } else { Level::Low };
            assert_eq!(level(&mcu, &format!("P{letter}{bit}")), expected, "P{letter}{bit}");
        }
        let all = (0xFF_u16 >> (8 - pins)) as u8;
        let registers = [ddr, port, pin, pue].map(|addr| get(&mut mcu, addr));
        assert_eq!(registers, [all, 0xA6 & all, 0xA6 & all, all], "port {letter}");
    }
}

/// Table 10-1: PUExn alone has the pull-up of an input, whatever PORTxn is.
#[test]
fn puex_has_the_pull_ups_and_not_portx() {
    let mut mcu = idle(board());
    for (port, pue) in [(PORTA, PUEA), (PORTB, PUEB), (PORTC, PUEC)] {
        set(&mut mcu, port, 0b011);
        set(&mut mcu, pue, 0b101);
    }
    mcu.run(4).unwrap();
    for port in ['A', 'B', 'C'] {
        let levels = [0, 1, 2].map(|bit| level(&mcu, &format!("P{port}{bit}")));
        assert_eq!(levels, [Level::High, Level::Floating, Level::High], "port {port}");
    }
}

/// Section 10.4.1: BBMA, BBMB and BBMC are bits 0 to 2 of PORTCR. Section
/// 10.2.3: each has "an immediate tri-state period lasting one system clock
/// cycle" before a pin of its port drives.
#[test]
fn break_before_make_floats_the_pins_of_each_port_for_a_cycle() {
    let floats_for = |portcr: u8| {
        let mut mcu = reduced_build_for(board(), |a| {
            store(a, PORTCR, portcr);
            for addr in [PORTA, PUEA, PORTB, PUEB, PORTC, PUEC] {
                store(a, addr, 1);
            }
            nops(a, 5);
            for addr in [DDRA, DDRB, DDRC] {
                store(a, addr, 1);
            }
            nops(a, 5);
            a.input(20, PORTCR).halt();
        });
        run_to_halt(&mut mcu);
        assert_eq!(mcu.cpu.r[20], portcr & 0b1111_0111);
        ["PA0", "PB0", "PC0"].map(|name| {
            let history = mcu.nets().history(mcu.pad(name).unwrap());
            // The first level is the one before the program.
            let pairs = history[1..].windows(2);
            let floating = pairs.filter(|w| w[0].1 == Level::Floating);
            floating.map(|w| w[1].0 - w[0].0).collect::<Vec<_>>()
        })
    };
    assert_eq!(floats_for(0b001), [vec![US], vec![], vec![]]);
    assert_eq!(floats_for(0b010), [vec![], vec![US], vec![]]);
    assert_eq!(floats_for(0b100), [vec![], vec![], vec![US]]);
    assert_eq!(floats_for(0x0F), [vec![US], vec![US], vec![US]]);
}

/// Sections 7.5.1 and 9.3.1 have the bits of MCUCR, of which BODS is behind the
/// signature, section 7.5.2 those of PRR, and sections 9.3.2 and 9.3.4 to
/// 9.3.6 those of GIMSK, PCMSK2, PCMSK1 and PCMSK0. The others are reserved
/// "and will always read zero".
#[test]
fn the_control_registers_have_the_bits_of_their_sections() {
    let mut mcu = idle(board());
    for (port, pins) in [('A', 8), ('B', 4), ('C', 6)] {
        for bit in 0..pins {
            driver(&mut mcu, &format!("P{port}{bit}"), Drive::High);
        }
    }
    for (addr, bits) in
        [(MCUCR, 0xCF), (PRR, 0x1F), (GIMSK, 0x71), (PCMSK2, 0x3F), (PCMSK1, 0x0F), (PCMSK0, 0xFF)]
    {
        assert_eq!(get(&mut mcu, addr), 0, "{addr:#x}");
        set(&mut mcu, addr, 0xFF);
        assert_eq!(get(&mut mcu, addr), bits, "{addr:#x}");
        set(&mut mcu, addr, 0);
    }
}

/// Section 7.5.2: the bits of PRR stop the clocks of their peripherals, whose
/// "associated registers can not be read or written" (section 7.3).
#[test]
fn prr_shuts_each_peripheral_down() {
    let registers = [(4, TWSCRA), (3, SPCR), (2, TCNT1L), (1, TCNT0), (0, ADMUX)];
    for (bit, _) in registers {
        for (other, addr) in registers {
            let mut mcu = reduced_build_for(board(), |a| {
                store(a, PRR, 1 << bit);
                a.input(20, addr).halt();
            });
            assert_eq!(mcu.run(100).is_err(), bit == other, "PRR bit {bit}, {addr:#x}");
        }
    }
}

/// A chip that sleeps with `mcucr` in MCUCR, and the pin `wake`, which is high.
/// `setup` enables an interrupt.
fn asleep(mcucr: u8, wake: &str, setup: impl FnOnce(&mut Asm)) -> (Standalone, DriverId) {
    asleep_with(board(), mcucr, wake, setup)
}

fn asleep_with(
    board: Board,
    mcucr: u8,
    wake: &str,
    setup: impl FnOnce(&mut Asm),
) -> (Standalone, DriverId) {
    let mut mcu = interrupted(board, |a| {
        setup(a);
        store(a, CCP, SIGNATURE);
        store(a, MCUCR, mcucr);
        a.sei().sleep().halt();
    });
    let pin = driver(&mut mcu, wake, Drive::High);
    mcu.start().unwrap();
    assert_eq!(mcu.advance_to(mcu.time_of_cycle(200)), Ok(Stop::Deadline));
    assert!(mcu.cpu.sleeping);
    (mcu, pin)
}

/// Whether such a chip takes the interrupt in the 100 ms after the pin falls.
fn woken(mcucr: u8, wake: &str, setup: impl FnOnce(&mut Asm)) -> bool {
    let (mut mcu, pin) = asleep(mcucr, wake, setup);
    mcu.drive(pin, Drive::Low);
    let late = mcu.now() + Time::from_ms(100);
    mcu.advance_to(late).unwrap();
    assert_eq!(mcu.cpu.sleeping, mcu.cpu.r[20] == 0);
    !mcu.cpu.sleeping
}

/// Table 7-1 and its note 1: a pin change and a low level on INT0 wake the chip
/// from every sleep mode, and an edge on INT0 only from idle mode.
#[test]
fn the_external_interrupts_wake_the_chip_as_in_table_7_1() {
    for mode in MODES {
        for (pin, mask, bit, enable) in
            [("PA7", PCMSK0, 7, PCIE0), ("PB1", PCMSK1, 1, PCIE1), ("PC5", PCMSK2, 5, PCIE2)]
        {
            let wakes = woken(SE | mode, pin, |a| {
                store(a, mask, 1 << bit);
                store(a, GIMSK, enable);
            });
            assert!(wakes, "{pin}, {mode:#x}");
        }
        let falling = 0b10 << 6;
        let wakes = woken(SE | mode | falling, "PC2", |a| store(a, GIMSK, INT0));
        assert_eq!(wakes, mode == 0, "{mode:#x}");
        // A level has to be held until the chip is awake.
        let (mut mcu, pin) = asleep(SE | mode, "PC2", |a| store(a, GIMSK, INT0));
        mcu.drive(pin, Drive::Low);
        step_to(&mut mcu, HANDLER);
    }
}

/// Table 7-1: Timer/Counter0 wakes the chip from idle mode alone, and the
/// watchdog from every mode.
#[test]
fn the_watchdog_and_the_timer_wake_the_chip_as_in_table_7_1() {
    for mode in MODES {
        let wakes = |setup: fn(&mut Asm)| {
            let mut mcu = interrupted(board(), |a| {
                setup(a);
                store(a, MCUCR, SE | mode);
                a.sei().sleep().cli().halt();
            });
            mcu.advance_to(Time::from_ms(40)).unwrap();
            mcu.cpu.r[20] != 0
        };
        assert!(wakes(|a| store(a, WDTCSR, WDIE)), "{mode:#x}");
        let timer = wakes(|a| {
            store(a, TIMSK, 1);
            store(a, TCCR0B, 1);
        });
        assert_eq!(timer, mode == 0, "{mode:#x}");
    }
}

/// Table 6-2: from power-down the oscillator starts in 6 of its cycles. Section
/// 7.1.4: in standby mode it runs on, and "doesn't need to be started up".
#[test]
fn only_power_down_has_a_start_up_time() {
    let took = |mode| {
        let (mut mcu, pin) = asleep(SE | mode, "PA0", |a| {
            store(a, PCMSK0, 1);
            store(a, GIMSK, PCIE0);
        });
        let at = mcu.now();
        mcu.drive(pin, Drive::Low);
        step_to(&mut mcu, 2);
        (mcu.now() - at).as_ps() / 1_000
    };
    let (standby, down) = (took(STANDBY), took(POWER_DOWN));
    assert!((standby + 500..=standby + 2_000).contains(&down), "{standby} ns, {down} ns");
}

/// Table 9-2: ISC01 and ISC00, bits 7 and 6 of MCUCR, of 01 have any edge set
/// INTF0, 10 a falling one and 11 a rising one. Section 9.3.3: "This flag is
/// always cleared when INT0 is configured as a level interrupt."
#[test]
fn isc0_in_mcucr_selects_the_edges_of_int0() {
    for (isc, flags) in
        [(0b00, [false; 2]), (0b01, [true; 2]), (0b10, [true, false]), (0b11, [false, true])]
    {
        let mut mcu = idle(board());
        let pin = driver(&mut mcu, "PC2", Drive::High);
        set(&mut mcu, MCUCR, isc << 6);
        mcu.run(10).unwrap();
        set(&mut mcu, GIFR, 0xFF);
        let seen = [Drive::Low, Drive::High].map(|drive| {
            mcu.drive(pin, drive);
            mcu.run(10).unwrap();
            let flag = get(&mut mcu, GIFR) == INT0;
            set(&mut mcu, GIFR, 0xFF);
            flag
        });
        assert_eq!(seen, flags, "{isc:02b}");
    }
}

/// Sections 9.3.3 to 9.3.6: a change of a pin that PCMSK0, 1 or 2 has sets
/// PCIF0, 1 or 2, bits 4 to 6 of GIFR, and its interrupt takes vector 3, 4 or
/// 5.
#[test]
fn a_pin_change_sets_its_groups_flag_in_gifr() {
    for (name, mask, bit, flag, vector) in [
        ("PA0", PCMSK0, 0, PCIE0, 2),
        ("PA7", PCMSK0, 7, PCIE0, 2),
        ("PB0", PCMSK1, 0, PCIE1, 3),
        ("PB3", PCMSK1, 3, PCIE1, 3),
        ("PC0", PCMSK2, 0, PCIE2, 4),
        ("PC5", PCMSK2, 5, PCIE2, 4),
    ] {
        let mut mcu = interrupted(board(), |a| {
            a.sei();
            forever(a);
        });
        let pin = driver(&mut mcu, name, Drive::High);
        set(&mut mcu, mask, 1 << bit);
        mcu.run(10).unwrap();
        set(&mut mcu, GIFR, 0xFF);
        mcu.drive(pin, Drive::Low);
        mcu.run(10).unwrap();
        assert_eq!(get(&mut mcu, GIFR), flag, "{name}");
        set(&mut mcu, GIMSK, flag);
        step_to(&mut mcu, vector);
        assert_eq!(get(&mut mcu, GIFR), 0, "{name}");
    }
}

/// Table 8-3: WDP3:0 select 2K cycles of the 128 kHz oscillator, 16 ms, up to
/// 1024K, 8 s. Table 9-1: the interrupt takes vector 6.
#[test]
fn the_watchdog_times_out_after_16_ms_to_8_s() {
    for wdp in 0..=9 {
        let mut mcu = interrupted(board(), |a| {
            store(a, WDTCSR, WDIE | (wdp & 8) << 2 | wdp & 7);
            store(a, MCUCR, SE | POWER_DOWN);
            a.sei().sleep();
            forever(a);
        });
        step_to(&mut mcu, 5);
        let took = mcu.now();
        let expected = Time::from_ms(16 << wdp);
        // And the cycles of 1 µs before the write and to the vector.
        assert!((expected..expected + US * 100).contains(&took), "WDP {wdp}: {took:?}");
    }
}

/// Table 8-1 and section 8.3.1: at safety level 1 clearing WDE takes the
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

/// Tables 10-3 and 10-10: OC0A is PC0 and OC0B PA5. Tables 11-2 and 11-5: COM
/// of 11 sets the pin on a compare match.
#[test]
fn the_compare_matches_drive_their_pins() {
    for (pin, port, direction, bit, com) in
        [("PC0", PORTC, DDRC, 0, 0b1100_0000), ("PA5", PORTA, DDRA, 5, 0b0011_0000)]
    {
        let mut mcu = idle(board());
        set(&mut mcu, direction, 1 << bit);
        set(&mut mcu, port, 0);
        for compare in [OCR0A, OCR0B] {
            set(&mut mcu, compare, 50);
        }
        set(&mut mcu, TCCR0A, com);
        set(&mut mcu, TCCR0B, 1);
        mcu.run(20).unwrap();
        assert_eq!(level(&mcu, pin), Level::Low, "{pin}");
        mcu.run(100).unwrap();
        assert_eq!(level(&mcu, pin), Level::High, "{pin}");
    }
}

/// Tables 10-3 and 10-10: T0 is PA4 and T1 PC1. Tables 11-9 and 12-4: CS of 110
/// counts the falling edges.
#[test]
fn the_timers_count_the_edges_on_pa4_and_pc1() {
    for (pin, control, count) in [("PA4", TCCR0B, TCNT0), ("PC1", TCCR1A, TCNT1L)] {
        let mut mcu = idle(board());
        let clock = driver(&mut mcu, pin, Drive::High);
        set(&mut mcu, control, 0b110);
        mcu.run(10).unwrap();
        for _ in 0..4 {
            for drive in [Drive::Low, Drive::High] {
                mcu.drive(clock, drive);
                mcu.run(10).unwrap();
            }
        }
        assert_eq!(get(&mut mcu, count), 4, "{pin}");
    }
}

/// Table 10-10: ICP1 is PC1, whose falling edge captures Timer/Counter1 in
/// OCR1A with ICEN1 set (section 12.5). Table 9-1: it takes vector 7. Sections
/// 12.10.6 and 12.10.7: ICIE1 and ICF1 are bit 7.
#[test]
fn an_edge_on_pc1_captures_timer_1() {
    let mut mcu = interrupted(board(), |a| {
        store(a, TIMSK, 1 << 7);
        store(a, TCCR1A, 1 << 6 | 1);
        a.sei();
        forever(a);
    });
    let icp1 = driver(&mut mcu, "PC1", Drive::High);
    mcu.run(60).unwrap();
    mcu.drive(icp1, Drive::Low);
    step_to(&mut mcu, 6);
    let low = get(&mut mcu, OCR1A);
    assert!((20..120).contains(&low), "{low}");
    assert_eq!(get(&mut mcu, TIFR) & 1 << 7, 0);
}

/// Sections 11.9.6, 11.9.7, 12.10.6 and 12.10.7 have the bits of TIMSK and
/// TIFR, and table 9-1 the vectors of their interrupts. Section 12.6: in 8 bits
/// Timer/Counter1 has a compare match A and B.
#[test]
fn each_interrupt_of_the_timers_takes_its_vector() {
    for (bit, vector, control) in [
        (5, 8, TCCR1A),
        (4, 7, TCCR1A),
        (3, 9, TCCR1A),
        (2, 11, TCCR0B),
        (1, 10, TCCR0B),
        (0, 12, TCCR0B),
    ] {
        let mut mcu = interrupted(board(), |a| {
            for compare in [OCR0A, OCR0B, OCR1A, OCR1B] {
                store(a, compare, 50);
            }
            store(a, TIMSK, 1 << bit);
            store(a, control, 1);
            a.sei();
            forever(a);
        });
        step_to(&mut mcu, vector);
        assert_eq!(get(&mut mcu, TIFR) & 1 << bit, 0, "{bit}");
    }
}

/// Section 12.9: with TCW1 Timer/Counter1 has 16 bits, whose bytes go through a
/// temporary register. The high byte is written first, and read last.
#[test]
fn timer_1_has_16_bits_with_tcw1() {
    let mut mcu = idle(board());
    set(&mut mcu, TCCR1A, 1 << 7);
    set(&mut mcu, TCNT1H, 0x12);
    set(&mut mcu, TCNT1L, 0xFE);
    set(&mut mcu, TCCR1A, 1 << 7 | 1);
    mcu.run(10).unwrap();
    let count = u16::from_le_bytes([TCNT1L, TCNT1H].map(|addr| get(&mut mcu, addr)));
    assert!((0x1304..0x1318).contains(&count), "{count:#x}");
}

/// Section 13.3.1: with TSM of TCCR0B the prescaler's reset, PSR, is held, and
/// with it both timers.
#[test]
fn tsm_in_tccr0b_halts_both_timers() {
    let mut mcu = idle(board());
    set(&mut mcu, TCCR0B, 0b0011_0010);
    set(&mut mcu, TCCR1A, 0b010);
    let counts = |mcu: &mut Standalone| [TCNT0, TCNT1L].map(|addr| get(mcu, addr));
    mcu.run(80).unwrap();
    assert_eq!(counts(&mut mcu), [0; 2]);
    set(&mut mcu, TCCR0B, 0b010);
    mcu.run(80).unwrap();
    let [first, second] = counts(&mut mcu);
    assert!(first >= 9);
    assert_eq!(second, first);
}

/// Sections 19.7.1 and 19.7.2: NVMCMD and NVMCSR are for an external
/// programmer. 0x34 and 0x38 are reserved (chapter 22).
#[test]
fn registers_without_a_model_fault() {
    let reserved = "a reserved I/O register";
    for (addr, name) in [(NVMCSR, "NVMCSR"), (NVMCMD, "NVMCMD"), (0x34, reserved), (0x38, reserved)]
    {
        let mut mcu = idle(board());
        let result = mcu.read(u32::from(addr), Size::Byte);
        let fault = in_attiny40(ComponentFault::Unmodelled { what: name });
        assert_eq!(result, Err(fault));
    }
}
