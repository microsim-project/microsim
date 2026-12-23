//! The ADC of the ATmega2560, from DS40002211A chapter 26, on a 16 MHz
//! crystal with VCC, and so AVCC, at 5 V.
//!
//! The programs take what they write from registers that the tests set:
//! ADCSRA from r16, ADMUX from r17, ADCSRB from r18 and SMCR from r21. They
//! read the result into r25:r24, ADCH and ADCL.

use microsim_asm::avr_asm;
use microsim_core::Fault;
use microsim_core::sim::net::SourceId;
use microsim_core::units::Voltage;

use super::*;
use crate::atmega2560::{Standalone, device};
use crate::mega::Stop;
use crate::testing::{Board, in_peripheral, in_u1, label, load_elf_for};

mod atmega48;

const VCC: f64 = 5.0;

/// ADMUX's REFS for AREF, AVCC, 1.1 V and 2.56 V (table 26-3).
const AREF: u8 = 0b00 << 6;
const AVCC: u8 = 0b01 << 6;
const VINT1: u8 = 0b10 << 6;
const VINT2: u8 = 0b11 << 6;

/// MUX4:0 for the bandgap reference and GND (table 26-4).
const VBG: u8 = 0b1_1110;
const GND: u8 = 0b1_1111;

/// ADPS for a division by 2, 4, 16 and 128 (table 26-5).
const BY_2: u8 = 0b001;
const BY_4: u8 = 0b010;
const BY_16: u8 = 0b100;
const BY_128: u8 = 0b111;

/// SMCR for ADC noise reduction mode (table 11-2), with SE.
const NOISE_REDUCTION: u8 = 0b001 << 1 | 1;

/// SMCR for idle mode (table 11-2), with SE.
const IDLE: u8 = 1;

/// Write ADCSRB, ADMUX and ADCSRA, wait for ADSC to clear, and read the
/// result.
const CONVERT: &[u8] = avr_asm!(
    mcu = "atmega2560",
    "
        sts ADCSRB, r18
        sts ADMUX, r17
        sts ADCSRA, r16
    written:
        lds r19, ADCSRA
        sbrc r19, ADSC
        rjmp written
        lds r24, ADCL
        lds r25, ADCH
    read:
        .rept 100
        nop
        .endr
    halt:
        rjmp halt
    "
);

/// Write ADCSRB, ADMUX and ADCSRA, and run on.
const RUN: &[u8] = avr_asm!(
    mcu = "atmega2560",
    "
        sts ADCSRB, r18
        sts ADMUX, r17
        sts ADCSRA, r16
    written:
        .rept 4000
        nop
        .endr
    halt:
        rjmp halt
    "
);

/// Convert, read ADCL alone, convert again, and read ADCH, then ADCL into
/// r23 and ADCH into r22.
const LOCK: &[u8] = avr_asm!(
    mcu = "atmega2560",
    "
        sts ADMUX, r17
        sts ADCSRA, r16
    first:
        lds r19, ADCSRA
        sbrc r19, ADSC
        rjmp first
        lds r24, ADCL
    converted:
        sts ADCSRA, r16
    second:
        lds r19, ADCSRA
        sbrc r19, ADSC
        rjmp second
        lds r25, ADCH
        lds r23, ADCL
        lds r22, ADCH
    halt:
        rjmp halt
    "
);

/// Convert, then set ADLAR from r19, and read the result.
const ADJUST: &[u8] = avr_asm!(
    mcu = "atmega2560",
    "
        sts ADMUX, r17
        sts ADCSRA, r16
    wait:
        lds r20, ADCSRA
        sbrc r20, ADSC
        rjmp wait
        sts ADMUX, r19
        lds r24, ADCL
        lds r25, ADCH
    halt:
        rjmp halt
    "
);

/// Start a conversion, write ADCSRA from r19 soon after, read it into r24,
/// and run on past the time the conversion would have taken.
const DISABLE: &[u8] = avr_asm!(
    mcu = "atmega2560",
    "
        sts ADMUX, r17
        sts ADCSRA, r16
        .rept 10
        nop
        .endr
        sts ADCSRA, r19
        lds r24, ADCSRA
        .rept 4000
        nop
        .endr
    halt:
        rjmp halt
    "
);

/// Write ADMUX and ADCSRA, then after r20 times 3 cycles ADCSRA from r19.
const ADSC_AFTER: &[u8] = avr_asm!(
    mcu = "atmega2560",
    "
        sts ADMUX, r17
        sts ADCSRA, r16
    wait:
        dec r20
        brne wait
        sts ADCSRA, r19
    written:
        .rept 1000
        nop
        .endr
    halt:
        rjmp halt
    "
);

/// Write ADCSRB and ADMUX, enable the interrupts, write ADCSRA, then SMCR,
/// and SLEEP. The ADC's interrupt counts in r20 and reads the result.
const INTERRUPT: &[u8] = avr_asm!(
    mcu = "atmega2560",
    "
        jmp main
        .org 4 * ADC_vect_num, 0xff
        jmp isr
        .org _VECTORS_SIZE, 0xff
    main:
        sts ADCSRB, r18
        sts ADMUX, r17
        sei
        sts ADCSRA, r16
        out SMCR, r21
        sleep
    woken:
        .rept 4000
        nop
        .endr
    halt:
        rjmp halt
    isr:
        lds r24, ADCL
        lds r25, ADCH
        inc r20
        reti
    "
);

/// The parameters pinned to their typical values, with tBG at its maximum.
/// tACID's 500 ns are 8 cycles of the chip's clock.
fn board() -> Board {
    Board::new(device())
        .crystal(16_000_000)
        .fuse("CKSEL", 0b1111)
        .fuse("SUT", 0b11)
        .unprogram("CKDIV8")
        .unprogram("JTAGEN")
        .skip_start_up()
        .param("VINT1", Voltage::from_mv(1100))
        .unwrap()
        .param("VINT2", Voltage::from_mv(2560))
        .unwrap()
        .param("VBG", Voltage::from_mv(1100))
        .unwrap()
        .param("tBG", Time::from_us(70))
        .unwrap()
        .param("tACID", Time::from_ns(500))
        .unwrap()
}

/// A chip of `board` that runs `program`, which writes `adcsra`, `admux`
/// and `adcsrb`. The ADC's findings do not stop it, so that the tests can
/// look at them.
fn chip(board: Board, program: &[u8], adcsra: u8, admux: u8, adcsrb: u8) -> Standalone {
    let mut mcu = load_elf_for(board, program);
    mcu.set_volts(VCC);
    for kind in [
        FindingKind::ClockFrequency,
        FindingKind::SetupTime,
        FindingKind::FloatingInput,
        FindingKind::UndefinedRegister,
    ] {
        mcu.sim.allow(kind);
    }
    (mcu.cpu.r[16], mcu.cpu.r[17], mcu.cpu.r[18]) = (adcsra, admux, adcsrb);
    mcu
}

/// A source that holds `pin` at `volts` above GND.
fn hold(mcu: &mut Standalone, pin: &str, volts: f64) -> SourceId {
    let (net, gnd) = (mcu.pin(pin).unwrap(), mcu.rails.gnd);
    mcu.sim.add_source(net, gnd, volts)
}

/// The pin of ADC0 to ADC15 (table 26-4, with tables 13-18 and 13-30).
fn pin_of(channel: u8) -> String {
    if channel < 8 { format!("PF{channel}") } else { format!("PK{}", channel - 8) }
}

/// The ADC's registers, as they are now.
fn adc<T>(mcu: &Standalone, read: impl FnOnce(&Regs) -> T) -> T {
    let id = mcu.chip.io.peripherals.find("ADC").unwrap();
    mcu.chip.io.peripherals.typed::<Adc>(id).regs(read)
}

/// Step until the program counter is at the label `name` of `program`, and
/// return the cycles then.
fn step_to(mcu: &mut Standalone, program: &[u8], name: &str) -> u64 {
    let pc = u32::from(label(program, name));
    for _ in 0..100_000 {
        if mcu.cpu.pc == pc {
            return mcu.cycles();
        }
        mcu.step().unwrap();
    }
    panic!("never reached {name}");
}

/// Step until ADIF is set, and return the cycles then.
fn until_adif(mcu: &mut Standalone) -> u64 {
    for _ in 0..100_000 {
        if adc(mcu, |regs| regs.adif) {
            return mcu.cycles();
        }
        mcu.step().unwrap();
    }
    panic!("ADIF never set");
}

/// The edge of the write that set ADEN.
fn enabled_at(mcu: &Standalone) -> u64 {
    adc(mcu, |regs| regs.enabled_at.unwrap())
}

/// The result in ADCH and ADCL, as the program read it.
fn read(mcu: &Standalone) -> u16 {
    u16::from(mcu.cpu.r[25]) << 8 | u16::from(mcu.cpu.r[24])
}

/// The result of a conversion of the pin of `channel` at `volts`, with
/// `admux`, which selects the reference and maybe the channel.
fn convert(channel: u8, volts: f64, admux: u8) -> u16 {
    let adcsrb = if channel < 8 { 0 } else { MUX5 };
    let mut mcu = chip(board(), CONVERT, ADEN | ADSC | BY_128, admux, adcsrb);
    hold(&mut mcu, &pin_of(channel), volts);
    step_to(&mut mcu, CONVERT, "read");
    read(&mcu)
}

fn in_adc(fault: PeripheralFault) -> Fault {
    in_u1("ATmega2560", in_peripheral("ADC", fault))
}

/// Run until the chip stops, and return the fault it stopped for.
fn fault_of(mut mcu: Standalone) -> Fault {
    mcu.run(100_000).unwrap_err()
}

fn kinds(mcu: &Standalone) -> Vec<FindingKind> {
    mcu.sim.findings().iter().map(|finding| finding.kind).collect()
}

// ---- results ----

/// Section 26.7: "ADC = VIN · 1024 / VREF". Section 26.5.2: "Single ended
/// channels that exceed VREF will result in codes close to 0x3FF."
#[test]
fn a_result_is_the_input_in_1024ths_of_the_reference() {
    for (volts, expected) in [(0.0, 0), (1.0, 204), (2.5, 512), (4.99, 1021), (5.0, 1023)] {
        assert_eq!(convert(0, volts, AVCC), expected, "{volts} V");
    }
}

/// Table 26-4, with tables 13-18 and 13-30: ADC0 to ADC7 are on PF0 to PF7,
/// and with MUX5 ADC8 to ADC15 on PK0 to PK7.
#[test]
fn each_channel_converts_its_own_pin() {
    for channel in 0..16u8 {
        let adcsrb = if channel < 8 { 0 } else { MUX5 };
        let mut mcu = chip(board(), CONVERT, ADEN | ADSC | BY_128, AVCC | (channel % 8), adcsrb);
        for other in 0..16u8 {
            hold(&mut mcu, &pin_of(other), if other == channel { 2.5 } else { 1.0 });
        }
        step_to(&mut mcu, CONVERT, "read");
        assert_eq!(read(&mcu), 512, "ADC{channel}");
    }
}

/// Table 26-3: the internal references of 1.1 V and 2.56 V, VINT1 and VINT2
/// of table 31-9.
#[test]
fn the_internal_references_are_vint1_and_vint2() {
    assert_eq!(convert(0, 0.551, VINT1), 512);
    assert_eq!(convert(0, 1.281, VINT2), 512);
    assert_eq!(convert(0, 2.0, VINT1), 1023);
}

/// Table 26-4: MUX5:0 at 011110 converts the bandgap reference, VBG of table
/// 31-3, and at 011111 GND.
#[test]
fn the_bandgap_and_gnd_are_channels_of_their_own() {
    assert_eq!(convert(0, 2.5, AVCC | VBG), 225);
    assert_eq!(convert(0, 2.5, AVCC | GND), 0);
    assert_eq!(convert(0, 2.5, VINT2 | VBG), 440);
}

/// Section 26.8.4: with ADLAR the result is at the top of ADCH and ADCL.
#[test]
fn adlar_presents_the_result_left_adjusted() {
    assert_eq!(convert(0, 4.0, AVCC), 819);
    assert_eq!(convert(0, 4.0, AVCC | ADLAR), 819 << 6);
}

/// Section 26.8.1: "Changing the ADLAR bit will affect the ADC Data
/// Register immediately, regardless of any ongoing conversions."
#[test]
fn adlar_changes_how_the_result_reads_at_once() {
    let mut mcu = chip(board(), ADJUST, ADEN | ADSC | BY_128, AVCC, 0);
    mcu.cpu.r[19] = AVCC | ADLAR;
    hold(&mut mcu, "PF0", 4.0);
    step_to(&mut mcu, ADJUST, "halt");
    assert_eq!(read(&mcu), 819 << 6);
}

/// Section 26.2: "Once ADCL is read, ADC access to Data Registers is
/// blocked. This means that if ADCL has been read, and a conversion completes
/// before ADCH is read, neither register is updated and the result from the
/// conversion is lost. When ADCH is read, ADC access to the ADCH and ADCL
/// Registers is re-enabled." ADIF is set all the same.
#[test]
fn reading_adcl_keeps_the_result_until_adch_is_read() {
    let mut mcu = chip(board(), LOCK, ADEN | ADSC | BY_128, AVCC, 0);
    let source = hold(&mut mcu, "PF0", 1.0);
    step_to(&mut mcu, LOCK, "converted");
    mcu.sim.set_source(source, 4.0);
    step_to(&mut mcu, LOCK, "halt");
    let r = &mcu.cpu.r;
    // The first result, 204, in ADCL and then ADCH, and the second, 819,
    // lost.
    assert_eq!((r[24], r[25]), (204, 0));
    assert_eq!((r[23], r[22]), (204, 0));
    assert!(adc(&mcu, |regs| regs.adif));
}

/// Section 26.5.2: "Single ended channels that exceed VREF will result in
/// codes close to 0x3FF." A pin above VCC is held there by the source.
#[test]
fn an_input_above_the_reference_reads_as_0x3ff() {
    assert_eq!(convert(0, 3.0, VINT2), 0x3FF);
}

/// A floating pin is a finding, and its result has no defined value: a read
/// of ADCL and ADCH reports that.
#[test]
fn a_conversion_of_a_floating_pin_is_a_finding() {
    let mut mcu = chip(board(), CONVERT, ADEN | ADSC | BY_128, AVCC, 0);
    step_to(&mut mcu, CONVERT, "read");
    assert_eq!(
        kinds(&mcu),
        [
            FindingKind::FloatingInput,
            FindingKind::UndefinedRegister,
            FindingKind::UndefinedRegister
        ]
    );
}

// ---- timing ----

/// Section 26.4: "The first conversion after the ADC is switched on [...]
/// takes 25 ADC clock cycles", from "the following rising edge of the ADC
/// clock cycle" after ADSC. Where the edges fall the datasheet does not say.
/// On an Arduino Mega 2560 (`tests/firmware/analog.c`) the first is half a
/// division after ADEN, and the CPU sees ADIF 3 cycles after the last edge.
#[test]
fn the_first_conversion_takes_25_cycles_of_the_adcs_clock() {
    for (adps, division) in [(BY_2, 2), (BY_4, 4), (BY_16, 16), (BY_128, 128)] {
        let mut mcu = chip(board(), RUN, ADEN | ADSC | adps, AVCC, 0);
        hold(&mut mcu, "PF0", 1.0);
        let adif = until_adif(&mut mcu);
        assert_eq!(adif - enabled_at(&mcu), division / 2 + 25 * division + 3, "ADPS {adps}");
    }
}

/// Section 26.4: "A normal conversion takes 13 ADC clock cycles", from the
/// first rising edge of the ADC's clock after ADSC. On an Arduino Mega 2560
/// (`tests/firmware/analog.c`) that is the first at or after the write, and
/// the CPU sees ADIF 3 cycles after the last edge.
#[test]
fn a_later_conversion_takes_13_cycles_of_the_adcs_clock() {
    let mut mcu = chip(board(), LOCK, ADEN | ADSC | ADIF | BY_16, AVCC, 0);
    hold(&mut mcu, "PF0", 1.0);
    step_to(&mut mcu, LOCK, "converted");
    let written = step_to(&mut mcu, LOCK, "second");
    let adif = until_adif(&mut mcu);
    assert_eq!((adif - 3 - enabled_at(&mcu)) % 16, 8, "on an edge of the ADC's clock");
    // The write is at the edge that ends STS, the label's.
    let after = adif - 3 - written;
    assert!((13 * 16..14 * 16).contains(&after), "{after} cycles after the write");
}

/// The edges of the ADC's clock are half a division after the write of
/// ADEN, a division apart, and a conversion starts at the first at or after
/// the write of ADSC, as on an Arduino Mega 2560 (`tests/firmware/analog.c`).
#[test]
fn a_conversion_starts_at_the_first_edge_at_or_after_adsc() {
    let mut delays = Vec::new();
    for loops in 1..=16 {
        let mut mcu = chip(board(), ADSC_AFTER, ADEN | BY_16, AVCC, 0);
        mcu.cpu.r[19] = ADEN | ADSC | BY_16;
        mcu.cpu.r[20] = loops;
        hold(&mut mcu, "PF0", 1.0);
        // The write is at the edge that ends STS, the label's.
        let written = step_to(&mut mcu, ADSC_AFTER, "written");
        let delay = written - enabled_at(&mcu);
        let wait = (8 - delay as i64).rem_euclid(16) as u64;
        assert_eq!(until_adif(&mut mcu) - written, wait + 25 * 16 + 3, "ADSC {delay} after ADEN");
        delays.push(delay % 16);
    }
    delays.sort_unstable();
    assert_eq!(delays, Vec::from_iter(0..16), "each phase of the ADC's clock");
}

/// Table 26-5: ADPS 0 divides by 2, as ADPS 1 does.
#[test]
fn adps_0_divides_by_2() {
    let mut mcu = chip(board(), RUN, ADEN | ADSC, AVCC, 0);
    hold(&mut mcu, "PF0", 1.0);
    let adif = until_adif(&mut mcu);
    assert_eq!(adif - enabled_at(&mcu), 1 + 25 * 2 + 3);
}

/// Table 26-1: the first conversion samples 13.5 cycles of the ADC's clock
/// after it starts.
#[test]
fn the_first_conversion_samples_13_5_cycles_after_it_starts() {
    for (late, expected) in [(false, 819), (true, 204)] {
        let mut mcu = chip(board(), RUN, ADEN | ADSC | BY_128, AVCC, 0);
        let source = hold(&mut mcu, "PF0", 1.0);
        step_to(&mut mcu, RUN, "written");
        let sample = enabled_at(&mcu) + 64 + 13 * 128 + 64;
        let change = if late { sample + 1 } else { sample - 1 };
        while mcu.cycles() < change {
            mcu.step().unwrap();
        }
        mcu.sim.set_source(source, 4.0);
        until_adif(&mut mcu);
        assert_eq!(adc(&mcu, |regs| regs.result), Some(expected), "late {late}");
    }
}

/// Section 26.8.3: "ADSC will read as one as long as a conversion is in
/// progress. When the conversion is complete, it returns to zero."
#[test]
fn adsc_reads_as_set_until_the_conversion_is_over() {
    let mut mcu = chip(board(), CONVERT, ADEN | ADSC | BY_2, AVCC, 0);
    hold(&mut mcu, "PF0", 1.0);
    let read = step_to(&mut mcu, CONVERT, "read");
    let adif = adc(&mcu, |regs| regs.enabled_at.unwrap()) + 1 + 25 * 2 + 3;
    // The loop reads ADCSRA every five cycles, and the reads of ADCL and
    // ADCH after it take six.
    assert!((adif..=adif + 5 + 6).contains(&read), "read at {read}, ADIF at {adif}");
}

/// Section 26.4: "In Free Running mode, a new conversion will be started
/// immediately after the conversion completes, while ADSC remains high."
#[test]
fn free_running_mode_converts_on_and_on() {
    let mut mcu = chip(board(), RUN, ADEN | ADSC | ADATE | BY_16, AVCC, 0);
    let source = hold(&mut mcu, "PF0", 1.0);
    let first = until_adif(&mut mcu);
    assert_eq!(adc(&mcu, |regs| regs.result), Some(204));
    mcu.sim.set_source(source, 4.0);
    while adc(&mcu, |regs| regs.result) != Some(819) {
        mcu.step().unwrap();
    }
    assert_eq!(mcu.cycles() - first, 13 * 16);
    assert_eq!(adc(&mcu, |regs| regs.read_adcsra() & ADSC), ADSC);
}

// ---- the interrupt ----

/// Section 26.8.3: the interrupt is executed if ADIE and the I-bit are set,
/// and "ADIF is cleared by hardware when executing the corresponding
/// interrupt handling vector".
#[test]
fn the_interrupt_reads_the_result_and_clears_adif() {
    let mut mcu = chip(board(), INTERRUPT, ADEN | ADSC | ADIE | BY_128, AVCC, 0);
    hold(&mut mcu, "PF0", 2.5);
    step_to(&mut mcu, INTERRUPT, "halt");
    assert_eq!((mcu.cpu.r[20], read(&mcu)), (1, 512));
    assert!(!adc(&mcu, |regs| regs.adif));
}

/// Section 26.6: in ADC noise reduction mode, "The ADC will start a
/// conversion once the CPU has been halted", and its interrupt wakes the
/// CPU (table 11-1).
#[test]
fn adc_noise_reduction_mode_starts_a_conversion_that_wakes_the_chip() {
    let mut mcu = chip(board(), INTERRUPT, ADEN | ADIE | BY_128, AVCC, 0);
    mcu.cpu.r[21] = NOISE_REDUCTION;
    hold(&mut mcu, "PF0", 2.5);
    step_to(&mut mcu, INTERRUPT, "halt");
    assert_eq!((mcu.cpu.r[20], read(&mcu)), (1, 512));
}

/// Section 26.6 asks for ADIE before ADC noise reduction mode, but does not
/// say what happens without it. On an Arduino Mega 2560
/// (`tests/firmware/analog.c`) the ADC converts all the same.
#[test]
fn adc_noise_reduction_mode_converts_without_adie() {
    let mut mcu = chip(board(), INTERRUPT, ADEN | BY_128, AVCC, 0);
    mcu.cpu.r[21] = NOISE_REDUCTION;
    hold(&mut mcu, "PF0", 2.5);
    until_adif(&mut mcu);
    assert_eq!(adc(&mcu, |regs| regs.result), Some(512));
    assert_eq!(mcu.cpu.r[20], 0);
}

/// Section 26.6 asks for single conversion mode, and does not say what ADC
/// noise reduction mode does in free running mode.
#[test]
fn adc_noise_reduction_mode_in_free_running_mode_faults() {
    let mut mcu = chip(board(), INTERRUPT, ADEN | ADSC | ADATE | ADIE | BY_128, AVCC, 0);
    mcu.cpu.r[21] = NOISE_REDUCTION;
    hold(&mut mcu, "PF0", 2.5);
    let what = "ADC noise reduction mode with the ADC busy or auto triggered";
    assert_eq!(fault_of(mcu), in_adc(PeripheralFault::Undefined { what }));
}

/// Section 26.6: "The noise canceler can be used with ADC Noise Reduction
/// and Idle mode." In idle mode too the ADC starts a conversion as the CPU
/// halts, and its interrupt wakes the chip, as an ATmega2560 on an Elegoo
/// Mega 2560 board does (`tests/firmware/analog.c`).
#[test]
fn idle_mode_starts_a_conversion_that_wakes_the_chip() {
    let mut mcu = chip(board(), INTERRUPT, ADEN | ADIE | BY_128, AVCC, 0);
    mcu.cpu.r[21] = IDLE;
    hold(&mut mcu, "PF0", 2.5);
    step_to(&mut mcu, INTERRUPT, "halt");
    assert_eq!((mcu.cpu.r[20], read(&mcu)), (1, 512));
}

/// Section 26.6 asks for the ADC not busy before idle mode too, and does not
/// say whether the noise canceler starts another conversion after the one
/// that runs.
#[test]
fn idle_mode_during_a_conversion_faults() {
    let mut mcu = chip(board(), INTERRUPT, ADEN | ADSC | ADIE | BY_128, AVCC, 0);
    mcu.cpu.r[21] = IDLE;
    hold(&mut mcu, "PF0", 2.5);
    let what = "idle mode with the ADC busy or auto triggered";
    assert_eq!(fault_of(mcu), in_adc(PeripheralFault::Undefined { what }));
}

/// Idle mode with the ADC disabled starts nothing.
#[test]
fn idle_mode_with_the_adc_disabled_starts_no_conversion() {
    let mut mcu = chip(board(), INTERRUPT, ADIE | BY_128, AVCC, 0);
    mcu.cpu.r[21] = IDLE;
    hold(&mut mcu, "PF0", 2.5);
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    assert!(mcu.cpu.sleeping);
    assert_eq!((mcu.cpu.r[20], adc(&mcu, |regs| regs.adif)), (0, false));
}

// ---- findings ----

/// Section 12.3.1: with the brown-out detector disabled, "after setting the
/// ACBG bit or enabling the ADC, the user must always allow the reference to
/// start up before the output from the Analog Comparator or ADC is used". It
/// takes tBG, table 31-3. AVCC needs no bandgap.
#[test]
fn a_conversion_within_tbg_of_enabling_the_bandgap_is_a_finding() {
    // 16 MHz / 16 is 1 MHz: the first conversion samples 14.5 us after ADEN.
    for (admux, findings) in [(AVCC, 0), (VINT1, 1), (AVCC | VBG, 1)] {
        let mut mcu = chip(board(), CONVERT, ADEN | ADSC | BY_16, admux, 0);
        hold(&mut mcu, "PF0", 0.5);
        step_to(&mut mcu, CONVERT, "read");
        assert_eq!(kinds(&mcu), vec![FindingKind::SetupTime; findings], "ADMUX {admux:#x}");
    }
}

/// Section 12.3.1: the bandgap reference is on while the brown-out detector
/// is enabled (BODLEVEL, table 31-6), so it has started long before.
#[test]
fn the_bandgap_is_on_with_the_brown_out_detector() {
    let mut mcu = chip(board().fuse("BODLEVEL", 0b101), CONVERT, ADEN | ADSC | BY_16, VINT1, 0);
    hold(&mut mcu, "PF0", 0.5);
    step_to(&mut mcu, CONVERT, "read");
    assert_eq!(kinds(&mcu), []);
}

/// Table 31-9: the ADC's clock runs at up to 1000 kHz.
#[test]
fn an_adc_clock_above_1000_khz_is_a_finding() {
    for (adps, findings) in [(BY_16, 0), (0b011, 1)] {
        let mut mcu = chip(board(), CONVERT, ADEN | ADSC | adps, AVCC, 0);
        hold(&mut mcu, "PF0", 0.5);
        step_to(&mut mcu, CONVERT, "read");
        assert_eq!(kinds(&mcu), vec![FindingKind::ClockFrequency; findings], "ADPS {adps}");
    }
}

// ---- what faults ----

/// Section 26.4.1: the differential channels have no model.
#[test]
fn a_differential_channel_faults() {
    let mcu = chip(board(), RUN, ADEN | ADSC | BY_128, AVCC | 0b0_1001, 0);
    let what = "the ADC's differential channels (MUX5:0)";
    assert_eq!(fault_of(mcu), in_adc(PeripheralFault::Unmodelled { what }));
}

/// Table 26-4: MUX5:0 at 111110 and 111111 are reserved.
#[test]
fn a_reserved_channel_faults() {
    let mcu = chip(board(), RUN, ADEN | ADSC | BY_128, AVCC | 0b1_1110, MUX5);
    let what = "an ADC conversion of a reserved channel (MUX5:0)";
    assert_eq!(fault_of(mcu), in_adc(PeripheralFault::Undefined { what }));
}

/// Table 26-3: AREF as the reference has no model.
#[test]
fn aref_as_the_reference_faults() {
    let mcu = chip(board(), RUN, ADEN | ADSC | BY_128, AREF, 0);
    let what = "AREF as the ADC's reference (REFS)";
    assert_eq!(fault_of(mcu), in_adc(PeripheralFault::Unmodelled { what }));
}

/// Table 26-6: auto triggering from anything but ADIF has no model.
#[test]
fn auto_triggering_from_a_timer_faults() {
    let mcu = chip(board(), RUN, ADEN | ADATE | BY_128, AVCC, 0b100);
    let what = "auto triggering the ADC from Timer/Counter0's overflow (ADTS)";
    assert_eq!(fault_of(mcu), in_adc(PeripheralFault::Unmodelled { what }));
}

/// Sections 26.8.6 and 26.8.7: disabling the digital inputs has no model.
#[test]
fn disabling_a_digital_input_faults() {
    let mut mcu = load_elf_for(
        board(),
        avr_asm!(
            mcu = "atmega2560",
            "
            ldi r16, 1
            sts DIDR0, r16
        halt:
            rjmp halt
            "
        ),
    );
    mcu.set_volts(VCC);
    let what = "disabling the digital inputs of the ADC's pins (DIDR0)";
    assert_eq!(fault_of(mcu), in_adc(PeripheralFault::Unmodelled { what }));
}

/// Section 26.8.3 does not say what ADSC does with ADEN clear. On an Arduino
/// Mega 2560 (`tests/firmware/analog.c`) it does nothing: ADSC reads as
/// clear, and a later write of ADEN starts no conversion.
#[test]
fn adsc_with_aden_clear_does_nothing() {
    let mut mcu = chip(board(), DISABLE, ADSC | BY_128, AVCC, 0);
    mcu.cpu.r[19] = ADEN | BY_128;
    hold(&mut mcu, "PF0", 1.0);
    step_to(&mut mcu, DISABLE, "halt");
    assert_eq!(mcu.cpu.r[24], ADEN | BY_128);
    assert_eq!(adc(&mcu, |regs| (regs.adif, regs.result)), (false, Some(0)));
}

/// Section 26.8.3: "Turning the ADC off while a conversion is in progress,
/// will terminate this conversion."
#[test]
fn clearing_aden_ends_a_conversion() {
    let mut mcu = chip(board(), DISABLE, ADEN | ADSC | BY_128, AVCC, 0);
    mcu.cpu.r[19] = BY_128;
    hold(&mut mcu, "PF0", 1.0);
    step_to(&mut mcu, DISABLE, "halt");
    assert_eq!(mcu.cpu.r[24], BY_128);
    assert_eq!(adc(&mcu, |regs| (regs.adif, regs.result)), (false, Some(0)));
}

// ---- the analog comparator ----

/// ACSR's bits (DS40002211A section 25.2.2).
const ACD: u8 = 1 << 7;
const ACBG: u8 = 1 << 6;
const ACO: u8 = 1 << 5;
const ACI: u8 = 1 << 4;
const ACIE: u8 = 1 << 3;
const ACIC: u8 = 1 << 2;
/// ACIS for the falling and the rising edge (table 25-2).
const FALLING: u8 = 0b10;
const RISING: u8 = 0b11;
/// ADCSRB's ACME.
const ACME: u8 = 1 << 6;

/// Write ADCSRB, ADMUX and ADCSRA, then ACSR from r19, and read ACSR into r24
/// a little later. The comparator's interrupt counts in r20 and reads ACSR
/// into r25.
const COMPARE: &[u8] = avr_asm!(
    mcu = "atmega2560",
    "
        jmp main
        .org 4 * ANALOG_COMP_vect_num, 0xff
        jmp isr
        .org _VECTORS_SIZE, 0xff
    main:
        sts ADCSRB, r18
        sts ADMUX, r17
        sts ADCSRA, r16
        sei
        out ACSR, r19
        .rept 20
        nop
        .endr
        in r24, ACSR
    compared:
        .rept 4000
        nop
        .endr
    halt:
        rjmp halt
    isr:
        in r25, ACSR
        inc r20
        reti
    "
);

/// A chip that runs [`COMPARE`] with ACSR at `acsr`, AIN0 at `ain0` volts and
/// AIN1 at `ain1`, if they are given.
fn comparing(board: Board, acsr: u8, ain0: Option<f64>, ain1: Option<f64>) -> Standalone {
    let mut mcu = chip(board, COMPARE, 0, 0, 0);
    mcu.cpu.r[19] = acsr;
    for (pin, volts) in [("PE2", ain0), ("PE3", ain1)] {
        if let Some(volts) = volts {
            hold(&mut mcu, pin, volts);
        }
    }
    mcu
}

/// ACSR as the program read it after writing it.
fn acsr_read(mut mcu: Standalone) -> u8 {
    step_to(&mut mcu, COMPARE, "compared");
    mcu.cpu.r[24]
}

/// Chapter 25: "When the voltage on the positive pin AIN0 is higher than the
/// voltage on the negative pin AIN1, the Analog Comparator output, ACO, is
/// set."
#[test]
fn aco_is_set_while_ain0_is_above_ain1() {
    assert_eq!(acsr_read(comparing(board(), 0, Some(2.0), Some(1.0))) & ACO, ACO);
    assert_eq!(acsr_read(comparing(board(), 0, Some(1.0), Some(2.0))) & ACO, 0);
}

/// Section 25.2.2: with ACBG "a fixed bandgap reference voltage replaces the
/// positive input". It is VBG, of table 31-3. The brown-out detector keeps it
/// on, so that it has started.
#[test]
fn acbg_compares_the_bandgap_with_ain1() {
    let bod = || board().fuse("BODLEVEL", 0b101);
    assert_eq!(acsr_read(comparing(bod(), ACBG, Some(0.0), Some(1.0))) & ACO, ACO);
    assert_eq!(acsr_read(comparing(bod(), ACBG, Some(5.0), Some(1.2))) & ACO, 0);
}

/// Table 25-1: with ACME set and ADEN clear, MUX5 and MUX2:0 select the
/// negative input from ADC0 to ADC15. With ADEN set it is AIN1 again.
#[test]
fn acme_has_the_adcs_multiplexer_select_the_negative_input() {
    for (adcsra, adcsrb, admux, aco) in [
        (0, ACME, 2, ACO),
        (0, ACME, 0b11_010, ACO),
        (0, ACME | MUX5, 2, 0),
        (ADEN | BY_128, ACME, 2, 0),
        (0, 0, 2, 0),
    ] {
        let mut mcu = chip(board(), COMPARE, adcsra, admux, adcsrb);
        hold(&mut mcu, "PE2", 2.0);
        hold(&mut mcu, "PE3", 3.0);
        hold(&mut mcu, "PF2", 1.0);
        hold(&mut mcu, "PK2", 3.0);
        assert_eq!(acsr_read(mcu) & ACO, aco, "ADCSRA {adcsra:#x} ADCSRB {adcsrb:#x}");
    }
}

/// Pins that nothing is on float, and the comparison is low, without a
/// finding: firmware that reads ACSR for its other bits sees ACO.
#[test]
fn unconnected_inputs_compare_low_without_a_finding() {
    let mcu = comparing(board(), 0, None, None);
    let findings = mcu.sim.findings().len();
    assert_eq!(acsr_read(mcu) & ACO, 0);
    assert_eq!(findings, 0);
}

/// Write ACSR from r19, and 40 cycles later from r18, then read it into r24
/// 40 cycles after that.
const ACD_TWICE: &[u8] = avr_asm!(
    mcu = "atmega2560",
    "
        out ACSR, r19
    first:
        .rept 40
        nop
        .endr
        out ACSR, r18
        .rept 40
        nop
        .endr
        in r24, ACSR
    halt:
        rjmp halt
    "
);

/// ACSR as the comparator has it now.
fn acsr(mcu: &Standalone) -> u8 {
    adc(mcu, |regs| regs.comparator.bits())
}

/// Step `cycles` cycles, and return the cycles at which `bit` of ACSR changed
/// first, counted from now.
fn changes(mcu: &mut Standalone, bit: u8, cycles: u64) -> Option<u64> {
    let (from, was) = (mcu.cycles(), acsr(mcu) & bit);
    while mcu.cycles() < from + cycles {
        mcu.step().unwrap();
        if acsr(mcu) & bit != was {
            return Some(mcu.cycles() - from);
        }
    }
    None
}

/// Section 25.2.2: ACD switches the comparator off. On an Elegoo Mega 2560
/// (`tests/firmware/analog.c`) ACO still reads as set straight after, and as
/// clear with ACI set a millisecond later. The model lets the comparison fall
/// as any change of it: tACID and the synchroniser later, and ACI a cycle
/// after.
#[test]
fn setting_acd_lets_aco_fall_and_sets_aci() {
    let mut mcu = load_elf_for(board(), ACD_TWICE);
    mcu.set_volts(VCC);
    hold(&mut mcu, "PE2", 2.0);
    hold(&mut mcu, "PE3", 1.0);
    (mcu.cpu.r[19], mcu.cpu.r[18]) = (ACD, ACD);
    step_to(&mut mcu, ACD_TWICE, "first");
    assert_eq!(acsr(&mcu), ACD | ACO, "as ACD is set");
    step_to(&mut mcu, ACD_TWICE, "halt");
    assert_eq!(mcu.cpu.r[24], ACD | ACI);
}

/// Clearing ACD lets the comparison through again, tACID and the
/// synchroniser later, and ACO's rise sets ACI as ACIS selects.
// TODO: measure on hardware whether clearing ACD sets ACI.
#[test]
fn clearing_acd_lets_the_comparison_through_again() {
    let mut mcu = load_elf_for(board(), ACD_TWICE);
    mcu.set_volts(VCC);
    hold(&mut mcu, "PE2", 2.0);
    hold(&mut mcu, "PE3", 1.0);
    // ACD, then ACD clear with ACI written to clear it.
    (mcu.cpu.r[19], mcu.cpu.r[18]) = (ACD, ACI);
    step_to(&mut mcu, ACD_TWICE, "halt");
    assert_eq!(mcu.cpu.r[24], ACO | ACI);
}

/// Section 25.2.2: ACO is "synchronized and then directly connected to ACO.
/// The synchronization introduces a delay of 1 - 2 clock cycles." The
/// comparison reaches the synchroniser tACID after the inputs cross (section
/// 31.1), here 8 cycles: ACO follows at the second edge at or after that.
#[test]
fn aco_follows_the_inputs_tacid_and_one_to_two_cycles_later() {
    let mut mcu = comparing(board(), 0, Some(2.0), None);
    let ain1 = hold(&mut mcu, "PE3", 1.0);
    step_to(&mut mcu, COMPARE, "compared");
    assert_eq!(acsr(&mcu) & ACO, ACO);
    mcu.sim.set_source(ain1, 3.0);
    let delay = changes(&mut mcu, ACO, 20).expect("ACO follows");
    assert!((8 + 1..=8 + 2).contains(&delay), "ACO followed {delay} cycles later");
}

/// On an Elegoo Mega 2560 (`tests/firmware/analog.c`) ACI is set a cycle
/// after ACO changes.
#[test]
fn aci_is_set_the_cycle_after_aco_changes() {
    let mut mcu = comparing(board(), 0, Some(2.0), None);
    let ain1 = hold(&mut mcu, "PE3", 1.0);
    step_to(&mut mcu, COMPARE, "compared");
    assert_eq!(acsr(&mcu) & (ACO | ACI), ACO);
    mcu.sim.set_source(ain1, 3.0);
    let from = mcu.cycles();
    changes(&mut mcu, ACO, 20).expect("ACO follows");
    let aco = mcu.cycles() - from;
    assert_eq!(acsr(&mcu) & ACI, 0, "ACI with ACO");
    let aci = changes(&mut mcu, ACI, 20).expect("ACI follows") + aco;
    assert_eq!(aci, aco + 1);
}

/// Table 25-2: ACI is set on a toggle of the output, on its falling edge or
/// on its rising edge, as ACIS selects, and its interrupt then runs. Entering
/// it clears ACI (section 25.2.2).
#[test]
fn aci_is_set_by_the_edges_that_acis_selects() {
    for (acis, interrupts) in [(0, [1, 2]), (FALLING, [1, 1]), (RISING, [0, 1])] {
        let mut mcu = comparing(board(), ACIE | acis, Some(2.0), None);
        let ain1 = hold(&mut mcu, "PE3", 1.0);
        step_to(&mut mcu, COMPARE, "compared");
        let mut counted = Vec::new();
        for volts in [3.0, 1.0] {
            mcu.sim.set_source(ain1, volts);
            for _ in 0..100 {
                mcu.step().unwrap();
            }
            counted.push(mcu.cpu.r[20]);
        }
        assert_eq!(counted, interrupts, "ACIS {acis}");
        assert_eq!(adc(&mcu, |regs| regs.comparator.bits() & ACI), 0, "ACIS {acis}");
    }
}

/// Section 12.3.1: "after setting the ACBG bit [...] the user must always
/// allow the reference to start up before the output from the Analog
/// Comparator [...] is used". The program reads ACO 22 cycles, 1.4 us, after
/// it sets ACBG, well within tBG.
#[test]
fn reading_aco_within_tbg_of_acbg_is_a_finding() {
    let mcu = comparing(board(), ACBG, Some(0.0), Some(1.0));
    let mut mcu = mcu;
    step_to(&mut mcu, COMPARE, "compared");
    assert_eq!(kinds(&mcu), [FindingKind::SetupTime]);
}

/// Section 25.2.2: ACIC connects the comparator to Timer/Counter1's input
/// capture, which has no model.
#[test]
fn acic_faults() {
    let what = "the analog comparator as Timer/Counter1's input capture (ACIC)";
    let mcu = comparing(board(), ACIC, Some(2.0), Some(1.0));
    assert_eq!(fault_of(mcu), in_adc(PeripheralFault::Unmodelled { what }));
}

/// Table 25-2: ACIS 01 is reserved.
#[test]
fn the_reserved_acis_faults() {
    let what = "the analog comparator's reserved ACIS 01";
    let mcu = comparing(board(), 0b01, Some(2.0), Some(1.0));
    assert_eq!(fault_of(mcu), in_adc(PeripheralFault::Undefined { what }));
}

/// Section 25.2.2: "When changing the ACIS1/ACIS0 bits, the Analog
/// Comparator Interrupt must be disabled by clearing its Interrupt Enable
/// bit in the ACSR Register. Otherwise an interrupt can occur when the bits
/// are changed."
#[test]
fn changing_acis_with_acie_set_faults() {
    let mut mcu = load_elf_for(
        board(),
        avr_asm!(
            mcu = "atmega2560",
            "
            ldi r16, 1 << ACIE
            out ACSR, r16
            ldi r16, (1 << ACIE) | (1 << ACIS1)
            out ACSR, r16
        halt:
            rjmp halt
            "
        ),
    );
    mcu.set_volts(VCC);
    let what = "a change of the analog comparator's ACD or ACIS with ACIE set";
    assert_eq!(fault_of(mcu), in_adc(PeripheralFault::Undefined { what }));
}

/// Section 25.2.3: disabling the digital inputs has no model.
#[test]
fn disabling_the_digital_inputs_of_ain0_and_ain1_faults() {
    let mut mcu = load_elf_for(
        board(),
        avr_asm!(
            mcu = "atmega2560",
            "
            ldi r16, 1 << AIN0D
            sts DIDR1, r16
        halt:
            rjmp halt
            "
        ),
    );
    mcu.set_volts(VCC);
    let what = "disabling the digital inputs of AIN0 and AIN1 (DIDR1)";
    assert_eq!(fault_of(mcu), in_adc(PeripheralFault::Unmodelled { what }));
}
