//! The ATtiny4, 5, 9 and 10 at their pins, from DS40002060A. The ATtiny10
//! stands for all four where they do not differ.

use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level};
use microsim_core::{ComponentFault, Fault, FindingKind};

use super::*;
use crate::asm::Asm;
use crate::device::{Model, Pin, SignalPin};
use crate::testing::{Board, in_u1, reduced_build_for, run_to_halt, step_to};
use crate::{adc, attiny4, attiny4_family as family, attiny5, attiny9, exint, timer16, wdt};

mod comparator;
mod vlm;

// The registers' addresses in the I/O space, which is data memory too, chapter
// 19.
const PINB: u16 = 0x00;
const DDRB: u16 = 0x01;
const PORTB: u16 = 0x02;
const PUEB: u16 = 0x03;
const PORTCR: u16 = 0x0C;
const PCMSK: u16 = 0x10;
const PCIFR: u16 = 0x11;
const PCICR: u16 = 0x12;
const EIMSK: u16 = 0x13;
const EIFR: u16 = 0x14;
const EICRA: u16 = 0x15;
const ICR0L: u16 = 0x22;
const OCR0BL: u16 = 0x24;
const OCR0AL: u16 = 0x26;
const TCNT0L: u16 = 0x28;
const TCNT0H: u16 = 0x29;
const TIFR0: u16 = 0x2A;
const TIMSK0: u16 = 0x2B;
const TCCR0B: u16 = 0x2D;
const TCCR0A: u16 = 0x2E;
const GTCCR: u16 = 0x2F;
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

/// The signature of section 5.8.1.
const SIGNATURE: u8 = 0xD8;

/// SE of SMCR, and SM2:0 of each mode, section 8.4.1 and table 8-2.
const SE: u8 = 1 << 0;
const ADC_NOISE_REDUCTION: u8 = 0b001 << 1;
const POWER_DOWN: u8 = 0b010 << 1;
const STANDBY: u8 = 0b100 << 1;

// WDTCSR's, section 9.4.1.
const WDIE: u8 = 1 << 6;
const WDE: u8 = 1 << 3;

// RSTFLR's, section 9.4.3.
const WDRF: u8 = 1 << 3;
const EXTRF: u8 = 1 << 1;
const PORF: u8 = 1 << 0;

/// Where the programs of [`interrupted`] have the handler that every vector
/// but reset's jumps to. It counts in r20.
const HANDLER: u16 = 16;

/// The cycles of the system clock, at 1 MHz, in a microsecond.
const US: Time = Time::from_us(1);

/// An ATtiny10 at 1 MHz from its RC oscillator divided by 8, as it starts.
/// That and the watchdog oscillator run at their nominal frequencies.
fn board() -> Board {
    started(device()).skip_start_up()
}

/// A `device` with the same oscillators and its start-up time.
fn started(device: &'static Device) -> Board {
    Board::new(device).param("fWDT", Param::Typical).unwrap()
}

/// The fault a run stops with where U1, the ATtiny10 under test, faults with
/// `fault`.
fn in_attiny10(fault: ComponentFault) -> Fault {
    in_u1(PART, fault)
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

/// `ST Z, Rr` to the data address `addr`.
fn save(a: &mut Asm, addr: u16, r: u16) {
    let [low, high] = addr.to_le_bytes();
    a.ldi(30, low).ldi(31, high).word(0x8200 | r << 4);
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

/// The registers after the program that `program` writes and ends.
fn ran(board: Board, program: impl FnOnce(&mut Asm)) -> [u8; 32] {
    let mut mcu = reduced_build_for(board, |a| {
        program(a);
        a.halt();
    });
    run_to_halt(&mut mcu);
    mcu.cpu.r
}

/// A chip on `board` with a vector table, table 10-1: a word for each of the 11
/// vectors. After reset it runs `main`, which has to end the program.
fn interrupted(board: Board, main: impl FnOnce(&mut Asm)) -> Standalone {
    reduced_build_for(board, |a| {
        a.rjmp(HANDLER + 2);
        while a.here() < 11 {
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

fn level(mcu: &Standalone, name: &str) -> Level {
    mcu.nets().level(mcu.pad(name).unwrap())
}

fn pb(bit: u8) -> Pin {
    Pin { port: 'B', bit }
}

/// Section 2.4 has the parts, and section 4.1 the memories: 512 bytes of flash
/// on the ATtiny4 and 5, and 1024 on the ATtiny9 and 10, with 32 bytes of SRAM.
/// None has an EEPROM.
#[test]
fn every_part_is_built_from_its_description() {
    for (chip, words) in [
        (family::attiny4(), 256),
        (family::attiny5(), 256),
        (family::attiny9(), 512),
        (family::attiny10(), 512),
    ] {
        let chip = chip.unwrap();
        assert_eq!(chip.parts.len(), 3);
        for part in &chip.parts {
            let device = Device::new(&chip, &part.name).unwrap();
            assert_eq!(device.flash_words, words, "{}", part.name);
            assert_eq!((device.ram_start, device.ram_end), (RAM_START, RAM_END));
            assert!(!device.has_eeprom());
        }
    }
    assert_eq!((FLASH_WORDS, attiny9::FLASH_WORDS), (512, 512));
    assert_eq!((attiny4::FLASH_WORDS, attiny5::FLASH_WORDS), (256, 256));
}

/// 8127D, appendix A of the datasheet for up to 125 °C: table 1-1 has VOL and
/// VOH at 5 V, and tables 1-5 and 1-6 the thresholds. DS40002060A tables 17-1,
/// 17-5 and 17-6 have those of the other parts.
#[test]
fn the_parts_for_up_to_125_degrees_have_limits_of_their_own() {
    let chips = [family::attiny4(), family::attiny5(), family::attiny9(), family::attiny10()];
    for chip in chips.map(Result::unwrap) {
        let limits = |ending: &str| {
            let device = Device::new(&chip, &format!("{}-{ending}", chip.name)).unwrap();
            let highest = |symbol: &str| {
                let found = device.parameters.iter().find(|parameter| parameter.symbol == symbol);
                found.unwrap().voltage().unwrap().maximum.unwrap().as_volts()
            };
            let symbols = ["VPOT(rising)", "VPOT(falling)", "VLM1L", "VLM1H", "VLM2", "VLM3"];
            let output = device.outputs.of("PB0").unwrap().levels[1];
            let levels = [output.low, output.high.unwrap()].map(|level| level.at.at(5.0));
            (symbols.map(highest), levels)
        };
        let usual = ([1.6, 1.6, 1.6, 1.8, 2.7, 4.5], [0.6, 4.3]);
        assert_eq!((limits("TSHR"), limits("MAHR")), (usual, usual));
        let hot = ([1.7, 1.7, 1.7, 1.9, 2.7, 4.5], [0.7, 4.2]);
        assert_eq!(limits("TS8R"), hot, "{}", chip.name);
    }
}

/// Table 10-1 has the vectors, counted from 0 here as the core counts them, and
/// section 11.3.1 the pins.
#[test]
fn the_models_have_the_attiny10s_vectors_and_pins() {
    let device = device();
    let model = |name: &str| {
        let planned = device.models.iter().find(|planned| planned.name == name);
        &planned.unwrap_or_else(|| panic!("no {name}")).model
    };
    let Model::Exint { vectors, int, pcint, general, .. } = model("EXINT") else { panic!() };
    let mut expected = exint::Vectors { int: [None; 8], pcint: [Some(2), None, None, None] };
    expected.int[0] = Some(1);
    assert_eq!(*vectors, expected);
    assert_eq!((int[0], *general), (Some(pb(2)), false));
    assert_eq!(*pcint, [0, 1, 2, 3].map(|bit| (u32::from(bit), pb(bit))));

    let Model::Timer16 { vectors, channels, icp, t, outputs, .. } = model("TC0") else { panic!() };
    let expected = timer16::Vectors { capt: 3, compa: 5, compb: 6, compc: None, ovf: 4 };
    assert_eq!(*vectors, expected);
    assert_eq!((*channels, *icp, *t), (2, pb(1), Some(pb(2))));
    assert_eq!(*outputs, [Some(pb(0)), Some(pb(1)), None]);

    let Model::Wdt { vector, kind, .. } = model("WDT") else { panic!() };
    assert_eq!((*vector, *kind), (8, wdt::Kind::ProtectedDisable));

    let Model::Vlm { vector } = model("VLM") else { panic!() };
    assert_eq!(*vector, 9);

    let Model::Adc { vector, comparator, inputs, ain, kind, .. } = model("ADC") else { panic!() };
    assert_eq!((*vector, *comparator, *kind), (10, 7, adc::Kind::Attiny10));
    let expected = [0, 1, 2, 3].map(|bit| Some(SignalPin::Port(pb(bit))));
    assert_eq!((&inputs[..], &ain[..]), (&expected[..], &[pb(0), pb(1)][..]));

    assert_eq!(device.reset_pin, Some(SignalPin::Port(pb(3))));
    assert_eq!((device.xtal1, device.xtal2), (SignalPin::Port(pb(1)), None));
}

/// Why an ATtiny10 of an altered chip file cannot be built.
fn unsupported(from: &str, to: &str) -> String {
    let text = family::ATTINY10;
    assert_eq!(text.matches(from).count(), 1, "{from}");
    match Device::new(&family::chip(&text.replace(from, to)).unwrap(), PART) {
        Err(Error::Unsupported(why)) => why,
        other => panic!("{other:?}"),
    }
}

/// Section 16.3.3: there is one configuration byte, without the fuses that
/// select a clock, as CLKMSR does.
#[test]
fn a_chip_with_clkmsr_has_no_fuses_for_its_clock() {
    let why = unsupported("CKOUT = 2,", "CKDIV8 = 2,");
    assert!(why.contains("CKDIV8"), "{why}");
}

/// Figure 6-1: the data space has all of the flash, whatever its size.
#[test]
fn the_flash_in_the_data_space_has_the_flashs_size() {
    let flash = "mapped_flash = { space = \"data\", start = 0x4000, size = 0x0400";
    let why = unsupported(flash, &flash.replace("0x0400", "0x0200"));
    assert!(why.contains("mapped_flash"), "{why}");
}

/// Each instruction set has a core of its own.
#[test]
fn a_chip_is_only_built_with_the_core_of_its_instruction_set() {
    let reduced = Board::new(device()).starts_at();
    let runs = "it runs AVRrc, and this core AVRe and AVRe+";
    assert_eq!(reduced, Err(runs.to_string()));
    let config = Config::new(crate::atmega328p::device());
    let Err(error) = Standalone::new(config) else { panic!("built") };
    assert!(error.to_string().contains("it runs AVRe+, and this core AVRrc"), "{error}");
}

/// DS40002198B section 5.1: AVRrc has neither ADIW and SBIW nor LPM, nor the
/// two-word instructions.
#[test]
fn an_instruction_the_reduced_core_lacks_faults() {
    for opcode in [0x9600, 0x9700, 0x95C8, 0x940C, 0x9000] {
        let mut mcu = reduced_build_for(board(), |a| {
            a.word(opcode).word(0);
        });
        let fault = ComponentFault::InvalidOpcode { pc: 0, opcode: opcode.into() };
        assert_eq!(mcu.run(10), Err(in_attiny10(fault)));
    }
}

/// Section 5.8.2 and figure 6-1: SP starts at RAMEND.
#[test]
fn the_stack_starts_at_the_end_of_sram() {
    let r = ran(board(), |a| {
        a.input(16, SPL).input(17, SPH);
    });
    assert_eq!(u16::from_le_bytes([r[16], r[17]]), RAM_END);
}

/// Section 6.2 and figure 6-1: the data space has the lock bits, the
/// configuration, the calibration, the signature of table 16-8 and flash.
#[test]
fn the_data_space_has_the_non_volatile_memories() {
    for (device, signature, flash_end) in [
        (attiny4::device(), 0x8F0A, 0x41FF),
        (attiny5::device(), 0x8F09, 0x41FF),
        (attiny9::device(), 0x9008, 0x43FF),
        (device(), 0x9003, 0x43FF),
    ] {
        let board = started(device).skip_start_up().calibration(0x5A).program("RSTDISBL");
        let mut mcu = reduced_build_for(board, |a| {
            for (d, addr) in [
                (16, 0x3F00),
                (17, 0x3F40),
                (18, 0x3F80),
                (19, 0x3FC0),
                (20, 0x3FC1),
                (21, 0x3FC2),
                (22, 0x4000),
                (23, flash_end - 1),
                (24, flash_end),
            ] {
                load(a, d, addr);
            }
            a.halt();
        });
        let end = u32::from(flash_end - 0x4000) - 1;
        mcu.mem.flash_load(end, &[0x34, 0x12]).unwrap();
        run_to_halt(&mut mcu);
        let [high, low] = u16::to_be_bytes(signature);
        // The first instruction is LDI r30, 0x00.
        let expected = [0xFF, 0xFE, 0x5A, 0x1E, high, low, 0xE0, 0x34, 0x12];
        assert_eq!(mcu.cpu.r[16..25], expected, "{}", device.part);
    }
}

/// Sections 16.3.1 to 16.3.5 have the second byte of each word reserved but for
/// flash's and the device ID's. Figure 6-1 has nothing in the gaps.
#[test]
fn a_read_of_the_reserved_non_volatile_memory_faults() {
    let read = |addr| {
        let mut mcu = reduced_build_for(board().calibration(0), |a| {
            load(a, 16, addr);
            a.halt();
        });
        mcu.run(20)
    };
    let what = "a read of a reserved byte of the non-volatile memory";
    for addr in [0x3F01, 0x3F41, 0x3F81, 0x3FC3] {
        let fault = in_attiny10(ComponentFault::Unmodelled { what });
        assert_eq!(read(addr), Err(fault), "{addr:#x}");
    }
    for addr in [0x0060, 0x3EFF, 0x3F02, 0x3FC4, 0x4400] {
        let fault = in_attiny10(ComponentFault::BadDataAddress { addr: addr.into() });
        assert_eq!(read(addr), Err(fault), "{addr:#x}");
    }
}

/// Section 16.2: "The CPU execution is here delayed by one system clock cycle."
#[test]
fn a_load_from_the_non_volatile_memory_takes_a_cycle_more() {
    let cycles = |addr| {
        let mut mcu = reduced_build_for(board(), |a| {
            load(a, 16, addr);
            a.halt();
        });
        run_to_halt(&mut mcu)
    };
    let sram = cycles(0x40);
    assert_eq!([0x4000, 0x3F00, 0x3FC0].map(cycles), [sram + 1; 3]);
}

/// Chapter 20 has LD through X take 1 cycle from SRAM and 2 from flash, through
/// X+ 2 from either and through -X 2 and 3. DS40002198B table 5-4 has "2/3" for
/// X+. Microchip's simulator core has 2 from flash.
// TODO: measure on hardware.
#[test]
fn a_load_that_increments_its_pointer_takes_no_cycle_more_from_flash() {
    let cycles = |op, addr: u16| {
        let run = |op: u16| {
            let mut mcu = reduced_build_for(board(), |a| {
                let [low, high] = addr.to_le_bytes();
                a.ldi(26, low).ldi(27, high).word(op).halt();
            });
            run_to_halt(&mut mcu)
        };
        // A NOP takes a cycle.
        run(op) + 1 - run(0)
    };
    let loads = [0x910C, 0x910D, 0x910E];
    assert_eq!(loads.map(|op| cycles(op, 0x0042)), [1, 2, 2]);
    assert_eq!(loads.map(|op| cycles(op, 0x4002)), [2, 2, 3]);
}

/// Section 16.2: "Internal write or erase operations of the NVM will not be
/// successful."
#[test]
fn a_write_to_the_non_volatile_memory_faults() {
    for addr in [0x3F00, 0x3F40, 0x4000] {
        let mut mcu = reduced_build_for(board(), |a| {
            save(a, addr, 16);
            a.halt();
        });
        let what = "a write to the non-volatile memory, which the program cannot make";
        let fault = in_attiny10(ComponentFault::Undefined { what });
        assert_eq!(mcu.run(20), Err(fault));
    }
}

/// Table 7-1 and its note: 64 ms of the 128 kHz oscillator, 6 cycles of the RC
/// oscillator and 21 of the system clock, which is that divided by 8.
#[test]
fn the_chip_starts_in_64_ms_and_the_cycles_of_table_7_1() {
    let mut mcu = reduced_build_for(started(device()), |a| {
        a.halt();
    });
    run_to_halt(&mut mcu);
    let start_up = Time::from_ms(64) + Time::from_ns(6 * 125) + US * 21;
    let took = mcu.now();
    // And the two cycles of the program.
    assert!((start_up + US * 2..start_up + US * 3).contains(&took), "{took:?}");
    assert_eq!(mcu.chip.clock().hz(), 1_000_000);
}

/// Sections 7.5.1 and 7.5.3: CLKPSR and CLKMSR are written within four cycles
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

/// Table 7-4: CLKPS divides the clock by 1 to 256.
#[test]
fn clkps_divides_the_clock_as_in_table_7_4() {
    for clkps in 0..=8 {
        let mut mcu = idle(board());
        unlock_set(&mut mcu, CLKPSR, clkps).unwrap();
        mcu.run(4).unwrap();
        assert_eq!(mcu.chip.clock().hz(), 8_000_000 >> clkps, "{clkps}");
    }
    for clkps in 9..=15 {
        let mut mcu = idle(board());
        let result = unlock_set(&mut mcu, CLKPSR, clkps).and_then(|()| mcu.run(4).map(drop));
        assert!(result.is_err(), "{clkps}");
    }
}

/// Table 7-3: CLKMS selects the RC oscillator, the watchdog's or the external
/// clock on CLKI, which is PB1 (section 11.3.1). 11 is reserved.
#[test]
fn clkms_selects_the_clocks_of_table_7_3() {
    let selected = |clkms| {
        let mut mcu = idle(board().external_clock(12_000_000));
        unlock_set(&mut mcu, CLKMSR, clkms).unwrap();
        mcu.run(20).unwrap();
        assert_eq!(get(&mut mcu, CLKMSR), clkms);
        mcu.chip.clock().hz()
    };
    assert_eq!([0b00, 0b01, 0b10].map(selected), [1_000_000, 16_000, 1_500_000]);
    let mut mcu = idle(board());
    let result = unlock_set(&mut mcu, CLKMSR, 0b11).and_then(|()| mcu.run(20).map(drop));
    assert!(result.is_err());
}

/// Section 7.5.2: the factory's calibration is in OSCCAL after reset. "A
/// setting of 0x00 gives the lowest frequency, and a setting of 0xFF gives the
/// highest".
#[test]
fn osccal_tunes_the_rc_oscillator() {
    let mut mcu = idle(board().calibration(0x80));
    assert_eq!(get(&mut mcu, OSCCAL), 0x80);
    mcu.sim.allow(FindingKind::ClockStep);
    let hz = [0x00, 0x40, 0x80, 0xC0, 0xFF].map(|osccal| {
        set(&mut mcu, OSCCAL, osccal);
        mcu.run(4).unwrap();
        mcu.chip.clock().hz()
    });
    assert!(hz.is_sorted() && hz[0] < 600_000 && hz[4] > 1_700_000, "{hz:?}");
    assert_eq!(hz[2], 1_000_000);
}

/// Figure 17-1 and table 17-3: an external clock of up to 12 MHz, from 4.5 V.
#[test]
fn an_external_clock_goes_up_to_12_mhz() {
    let run = |hz| {
        let mut mcu = idle(board().external_clock(hz));
        unlock_set(&mut mcu, CLKMSR, 0b10).and_then(|()| mcu.run(20))
    };
    assert!(run(12_000_000).is_ok());
    assert!(run(12_000_001).is_err());
}

/// Sections 7.4.1 and 9.2: a power-on reset sets PORF, and the external and the
/// watchdog's reset EXTRF and WDRF. Section 9.4.3: a zero clears a flag.
#[test]
fn rstflr_has_the_source_of_the_reset() {
    let mut mcu = idle(board());
    assert_eq!(get(&mut mcu, RSTFLR), PORF);
    set(&mut mcu, RSTFLR, 0);
    assert_eq!(get(&mut mcu, RSTFLR), 0);

    let reset = driver(&mut mcu, "PB3", Drive::High);
    mcu.run(4).unwrap();
    mcu.drive(reset, Drive::Low);
    mcu.advance_to(mcu.now() + US * 10).unwrap();
    assert!(mcu.chip.held_in_reset());
    mcu.drive(reset, Drive::High);
    mcu.advance_to(mcu.now() + Time::from_ms(100)).unwrap();
    assert_eq!(get(&mut mcu, RSTFLR), EXTRF);

    set(&mut mcu, RSTFLR, 0);
    set(&mut mcu, WDTCSR, WDE);
    mcu.advance_to(mcu.now() + Time::from_ms(17)).unwrap();
    mcu.advance_to(mcu.now() + Time::from_ms(66)).unwrap();
    assert_eq!(get(&mut mcu, RSTFLR), WDRF);
    // Section 9.4.1: "WDE is always set when WDRF is set."
    assert_eq!(get(&mut mcu, WDTCSR) & WDE, WDE);
}

/// Table 16-6: RSTDISBL has PB3 be an I/O pin, whose level does not reset the
/// chip.
#[test]
fn rstdisbl_makes_reset_an_io_pin() {
    let mut mcu = idle(board().program("RSTDISBL"));
    let pin = driver(&mut mcu, "PB3", Drive::Low);
    mcu.advance_to(mcu.now() + US * 20).unwrap();
    assert!(!mcu.chip.held_in_reset());
    assert_eq!(get(&mut mcu, PINB) & 1 << 3, 0);
    mcu.drive(pin, Drive::High);
    mcu.run(4).unwrap();
    assert_eq!(get(&mut mcu, PINB) & 1 << 3, 1 << 3);
}

/// Section 11.2.1: PORTB drives the pins that DDRB has as outputs. Sections
/// 11.4.2 to 11.4.5: the port has four pins, and the registers' other bits read
/// as zero.
#[test]
fn portb_drives_its_pins() {
    let mut mcu = idle(board().program("RSTDISBL"));
    set(&mut mcu, DDRB, 0xFF);
    set(&mut mcu, PORTB, 0b1010_0110);
    mcu.run(4).unwrap();
    let levels = ["PB0", "PB1", "PB2", "PB3"].map(|pin| level(&mcu, pin));
    assert_eq!(levels, [Level::Low, Level::High, Level::High, Level::Low]);
    set(&mut mcu, PUEB, 0xFF);
    let registers = [DDRB, PORTB, PINB, PUEB].map(|addr| get(&mut mcu, addr));
    assert_eq!(registers, [0x0F, 0x06, 0x06, 0x0F]);
}

/// Table 11-1: PUEBn alone has the pull-up of an input, whatever PORTBn is.
#[test]
fn pueb_has_the_pull_ups_and_not_portb() {
    let mut mcu = idle(board());
    set(&mut mcu, PORTB, 0b011);
    set(&mut mcu, PUEB, 0b110);
    mcu.run(4).unwrap();
    let levels = ["PB0", "PB1", "PB2"].map(|pin| level(&mcu, pin));
    assert_eq!(levels, [Level::Floating, Level::High, Level::High]);
}

/// Section 11.4.1: with BBMB set a pin is an input for a cycle as it turns from
/// an input to an output.
#[test]
fn bbmb_is_the_one_bit_of_portcr() {
    let mut mcu = idle(board());
    set(&mut mcu, PORTCR, 0xFF);
    assert_eq!(get(&mut mcu, PORTCR), 1 << 1);
}

/// Sections 8.4.1, 8.4.2, 10.3.2, 10.3.4 and 10.3.6 have the bits of SMCR, PRR,
/// EIMSK, PCICR and PCMSK. The others are reserved "and will always read zero".
#[test]
fn the_control_registers_have_the_bits_of_their_sections() {
    let mut mcu = idle(board());
    for pin in ["PB0", "PB1", "PB2", "PB3"] {
        driver(&mut mcu, pin, Drive::High);
    }
    for (addr, bits) in
        [(SMCR, 0x0F), (PRR, 0b11), (EIMSK, 1), (PCICR, 1), (PCMSK, 0x0F), (EICRA, 0b11)]
    {
        assert_eq!(get(&mut mcu, addr), 0, "{addr:#x}");
        set(&mut mcu, addr, 0xFF);
        assert_eq!(get(&mut mcu, addr), bits, "{addr:#x}");
        set(&mut mcu, addr, 0);
    }
}

/// Section 8.2: with PRTIM0 set, Timer/Counter0's "associated registers can not
/// be read or written".
#[test]
fn prr_shuts_the_timer_down() {
    let mut mcu = reduced_build_for(board(), |a| {
        store(a, PRR, 1);
        a.input(20, TCNT0L).halt();
    });
    assert!(mcu.run(100).is_err());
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

const MODES: [u8; 4] = [0, ADC_NOISE_REDUCTION, POWER_DOWN, STANDBY];

/// Table 8-1 and its note 2: a pin change and a low level on INT0 wake the chip
/// from every sleep mode, and an edge on INT0 only from idle mode.
#[test]
fn the_external_interrupts_wake_the_chip_as_in_table_8_1() {
    for mode in MODES {
        let wakes = woken(SE | mode, "PB0", |a| {
            store(a, PCMSK, 1);
            store(a, PCICR, 1);
        });
        assert!(wakes, "{mode:#x}");
        let falling = woken(SE | mode, "PB2", |a| {
            store(a, EICRA, 0b10);
            store(a, EIMSK, 1);
        });
        assert_eq!(falling, mode == 0, "{mode:#x}");
        // A level has to be held until the chip is awake.
        let (mut mcu, pin) = asleep(SE | mode, "PB2", |a| store(a, EIMSK, 1));
        mcu.drive(pin, Drive::Low);
        step_to(&mut mcu, HANDLER);
    }
}

/// Table 8-1: Timer/Counter0 wakes the chip from idle mode alone, and the
/// watchdog from every mode.
#[test]
fn the_watchdog_and_the_timer_wake_the_chip_as_in_table_8_1() {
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

/// Table 8-2: SM2:0 of 011, 101, 110 and 111 are reserved.
#[test]
fn the_reserved_sleep_modes_fault() {
    for sm in [0b011, 0b101, 0b110, 0b111] {
        let mut mcu = reduced_build_for(board(), |a| {
            store(a, SMCR, SE | sm << 1);
            a.sleep().halt();
        });
        assert!(mcu.run(100).is_err(), "{sm:03b}");
    }
}

/// Table 7-2: from power-down the oscillator starts in 6 of its cycles. Section
/// 7.4.3: from the other modes "no oscillator start-up time is introduced".
#[test]
fn only_power_down_has_a_start_up_time() {
    let took = |mode| {
        let (mut mcu, pin) = asleep(SE | mode, "PB0", |a| {
            store(a, PCMSK, 1);
            store(a, PCICR, 1);
        });
        // The oscillator's cycles count with the system clock undivided.
        let at = mcu.now();
        mcu.drive(pin, Drive::Low);
        step_to(&mut mcu, 2);
        (mcu.now() - at).as_ps() / 1_000
    };
    let standby = took(STANDBY);
    let down = took(POWER_DOWN);
    assert!((standby + 500..=standby + 2_000).contains(&down), "{standby} ns, {down} ns");
    assert!(standby < 16_000, "{standby} ns");
}

/// Sections 10.2.2, 10.3.4 to 10.3.6: a change of a pin sets PCIF0.
#[test]
fn a_pin_change_sets_pcif0() {
    for (bit, name) in [(0, "PB0"), (1, "PB1"), (2, "PB2")] {
        let mut mcu = idle(board());
        let pin = driver(&mut mcu, name, Drive::High);
        set(&mut mcu, PCMSK, 1 << bit);
        mcu.run(10).unwrap();
        set(&mut mcu, PCIFR, 0xFF);
        mcu.drive(pin, Drive::Low);
        mcu.run(10).unwrap();
        assert_eq!(get(&mut mcu, PCIFR), 1, "{name}");
    }
}

/// Table 10-2: ISC01 and ISC00 of 01 have any edge set INTF0, 10 a falling one
/// and 11 a rising one.
#[test]
fn eicra_selects_the_edges_of_int0() {
    for (isc, flags) in [(0b01, [true, true]), (0b10, [true, false]), (0b11, [false, true])] {
        let mut mcu = idle(board());
        let pin = driver(&mut mcu, "PB2", Drive::High);
        set(&mut mcu, EICRA, isc);
        mcu.run(10).unwrap();
        set(&mut mcu, EIFR, 0xFF);
        let seen = [Drive::Low, Drive::High].map(|drive| {
            mcu.drive(pin, drive);
            mcu.run(10).unwrap();
            let flag = get(&mut mcu, EIFR) == 1;
            set(&mut mcu, EIFR, 0xFF);
            flag
        });
        assert_eq!(seen, flags, "{isc:02b}");
    }
}

/// Table 9-3: WDP3:0 select 2048 cycles of the 128 kHz oscillator, 16 ms, up to
/// 1024K, 8 s. Table 10-1: the interrupt takes vector 9.
#[test]
fn the_watchdog_times_out_after_16_ms_to_8_s() {
    for wdp in 0..=9 {
        let mut mcu = interrupted(board(), |a| {
            store(a, WDTCSR, WDIE | (wdp & 8) << 2 | wdp & 7);
            store(a, SMCR, SE | POWER_DOWN);
            a.sei().sleep();
            forever(a);
        });
        step_to(&mut mcu, 8);
        let took = mcu.now();
        let expected = Time::from_ms(16 << wdp);
        // And the cycles of 1 µs before the write and to the vector.
        assert!((expected..expected + US * 100).contains(&took), "WDP {wdp}: {took:?}");
    }
}

/// Table 9-1 and section 9.3.1.1, safety level 1: WDE is set and the time-out
/// changed "without any restriction", and clearing WDE takes the signature.
#[test]
fn clearing_wde_takes_the_signature_and_changing_the_time_out_does_not() {
    let mut mcu = idle(board());
    set(&mut mcu, WDTCSR, WDE);
    set(&mut mcu, WDTCSR, WDE | 0b101);
    assert_eq!(get(&mut mcu, WDTCSR), WDE | 0b101);
    set(&mut mcu, WDTCSR, 0b101);
    assert_eq!(get(&mut mcu, WDTCSR), WDE | 0b101);
    unlock_set(&mut mcu, WDTCSR, 0).unwrap();
    assert_eq!(get(&mut mcu, WDTCSR), 0);
}

/// Table 9-1 and section 9.3.1.2, safety level 2: with WDTON programmed the
/// watchdog is always on, and changing its time-out takes the signature.
#[test]
fn with_wdton_the_time_out_takes_the_signature() {
    let mut mcu = idle(board().program("WDTON"));
    assert_eq!(get(&mut mcu, WDTCSR), WDE);
    set(&mut mcu, WDTCSR, WDE | 0b101);
    assert_eq!(get(&mut mcu, WDTCSR), WDE);
    // "The value written to WDE is irrelevant."
    unlock_set(&mut mcu, WDTCSR, 0b101).unwrap();
    assert_eq!(get(&mut mcu, WDTCSR), WDE | 0b101);
}

/// Sections 12.2.1 and 12.4: Timer/Counter0 has 16 bits, whose bytes go through
/// a temporary register. The high byte is written first, and read last.
#[test]
fn timer_0_has_16_bits() {
    let mut mcu = idle(board());
    set(&mut mcu, TCNT0H, 0x12);
    set(&mut mcu, TCNT0L, 0xFE);
    let two = |mcu: &mut Standalone| [TCNT0L, TCNT0H].map(|addr| get(mcu, addr));
    assert_eq!(two(&mut mcu), [0xFE, 0x12]);
    set(&mut mcu, TCCR0B, 1);
    mcu.run(10).unwrap();
    let count = u16::from_le_bytes(two(&mut mcu));
    assert!((0x1304..0x1318).contains(&count), "{count:#x}");
}

/// Section 11.3.1: OC0A is PB0 and OC0B is PB1. Table 12-2: COM0x1:0 of 10
/// clear the pin on a compare match, and of 11 set it.
#[test]
fn the_compare_matches_drive_pb0_and_pb1() {
    let mut mcu = idle(board());
    set(&mut mcu, DDRB, 0b011);
    set(&mut mcu, PORTB, 0b001);
    set(&mut mcu, OCR0AL, 50);
    set(&mut mcu, OCR0BL, 50);
    set(&mut mcu, TCCR0A, 0b1011_0000);
    set(&mut mcu, TCCR0B, 1);
    mcu.run(200).unwrap();
    assert_eq!([level(&mcu, "PB0"), level(&mcu, "PB1")], [Level::Low, Level::High]);
}

/// Section 11.3.1: T0 is PB2. Table 12-6: CS02:0 of 110 count its falling
/// edges.
#[test]
fn timer_0_counts_the_edges_on_pb2() {
    let mut mcu = idle(board());
    let clock = driver(&mut mcu, "PB2", Drive::High);
    set(&mut mcu, TCCR0B, 0b110);
    mcu.run(10).unwrap();
    for _ in 0..4 {
        for drive in [Drive::Low, Drive::High] {
            mcu.drive(clock, drive);
            mcu.run(10).unwrap();
        }
    }
    assert_eq!(get(&mut mcu, TCNT0L), 4);
}

/// Section 11.3.1: ICP0 is PB1, whose falling edge captures Timer/Counter0.
/// Table 10-1: it takes vector 4.
#[test]
fn an_edge_on_pb1_captures_timer_0() {
    let mut mcu = interrupted(board(), |a| {
        store(a, TIMSK0, 1 << 5);
        store(a, TCCR0B, 1);
        a.sei();
        forever(a);
    });
    let icp0 = driver(&mut mcu, "PB1", Drive::High);
    mcu.run(60).unwrap();
    mcu.drive(icp0, Drive::Low);
    step_to(&mut mcu, 3);
    let low = get(&mut mcu, ICR0L);
    assert!((20..120).contains(&low), "{low}");
    assert_eq!(get(&mut mcu, TIFR0) & 1 << 5, 0);
}

/// Section 12.11.10: with TSM the prescaler's reset, PSR, is held, and with it
/// the timer.
#[test]
fn tsm_in_gtccr_halts_the_timer() {
    let mut mcu = idle(board());
    set(&mut mcu, GTCCR, 0b1000_0001);
    set(&mut mcu, TCCR0B, 0b010);
    mcu.run(80).unwrap();
    assert_eq!(get(&mut mcu, TCNT0L), 0);
    set(&mut mcu, GTCCR, 0);
    mcu.run(80).unwrap();
    assert!(get(&mut mcu, TCNT0L) >= 9);
}

/// Sections 16.7.1 and 16.7.2: NVMCMD and NVMCSR are for an external
/// programmer.
#[test]
fn registers_without_a_model_fault() {
    for (addr, name) in [(NVMCSR, "NVMCSR"), (NVMCMD, "NVMCMD"), (0x04, "a reserved I/O register")]
    {
        let mut mcu = idle(board());
        let result = mcu.read(u32::from(addr), Size::Byte);
        let fault = in_attiny10(ComponentFault::Unmodelled { what: name });
        assert_eq!(result, Err(fault));
    }
}
