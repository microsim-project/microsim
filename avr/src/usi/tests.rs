//! The USI at the pins of an ATtiny84A at 8 MHz: DS40002269A chapter 14, whose
//! sections are cited.
//!
//! Table 10-3 has its pins: PA6 is DI and SDA, PA5 DO, and PA4 USCK and SCL.
//! The cycles that its logic takes are compared with Microchip's core in
//! `tools/mchp/tests/attiny84a.rs`.

use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level};
use microsim_core::{Fault, FindingKind, PeripheralFault};

use super::*;
use crate::asm::Asm;
use crate::attiny84a::{PART, Standalone, device};
use crate::testing::{Board, build_for, in_peripheral, in_u1};

mod attiny861a;

const DIDR0: u16 = 0x21;
const PRR: u16 = 0x20;
const PINA: u16 = 0x39;
const DDRA: u16 = 0x3A;
const PORTA: u16 = 0x3B;
const TCCR0A: u16 = 0x50;
const TCCR0B: u16 = 0x53;
const MCUCR: u16 = 0x55;
const OCR0A: u16 = 0x56;
const TCCR1A: u16 = 0x4F;

/// PRUSI, section 7.5.2.
const PRUSI: u8 = 1 << 1;

// PORTA's bits.
const DI: u8 = 1 << 6;
const SDA: u8 = DI;
const DO: u8 = 1 << 5;
const USCK: u8 = 1 << 4;
const SCL: u8 = USCK;

/// USICR for three-wire mode, and for the two-wire modes without and with the
/// hold after an overflow.
const THREE_WIRE: u8 = USIWM0;
const TWO_WIRE: u8 = USIWM1 | USICS1;
const TWO_WIRE_HOLD: u8 = TWO_WIRE | USIWM0;
const FLAGS: u8 = USISIF | USIOIF | USIPF;

/// More cycles than a change of a pin takes to reach the registers.
const SETTLED: u64 = 4;

/// MCUCR for power-down mode, table 7-2, and for idle mode.
const POWER_DOWN: u8 = 1 << 5 | 0b10 << 3;
const IDLE: u8 = 1 << 5;

fn board() -> Board {
    Board::new(device()).unprogram("CKDIV8").skip_start_up()
}

/// A chip that runs NOPs.
fn idle() -> Standalone {
    build_for(board(), |a: &mut Asm| {
        (0..1000).for_each(|_| _ = a.nop());
        a.rjmp(0);
    })
}

fn set(mcu: &mut Standalone, addr: u16, value: u8) {
    mcu.write(u32::from(addr), Size::Byte, u32::from(value)).unwrap();
}

fn get(mcu: &mut Standalone, addr: u16) -> u8 {
    mcu.read(u32::from(addr), Size::Byte).unwrap() as u8
}

fn run_for(mcu: &mut Standalone, cycles: u64) {
    let end = mcu.cycles() + cycles;
    while mcu.cycles() < end {
        mcu.step().unwrap();
    }
}

fn driver(mcu: &mut Standalone, pin: &str, drive: Drive) -> DriverId {
    let net = mcu.pad(pin).unwrap();
    let mut part = mcu.sim.component_build("MASTER", None).on(mcu.rails);
    let driver = part.driver_add(net, Electrical::PLACEHOLDER);
    mcu.drive(driver, drive);
    driver
}

fn level(mcu: &Standalone, pin: &str) -> Level {
    mcu.nets().level(mcu.pad(pin).unwrap())
}

fn bit(high: bool) -> Drive {
    if high { Drive::High } else { Drive::Low }
}

/// Drive a line, and let the USI see it.
fn drive(mcu: &mut Standalone, driver: DriverId, drive: Drive) {
    mcu.drive(driver, drive);
    run_for(mcu, SETTLED);
}

fn kinds(mcu: &Standalone) -> Vec<FindingKind> {
    mcu.sim.findings().iter().map(|finding| finding.kind).collect()
}

fn in_usi(fault: PeripheralFault) -> Fault {
    in_u1(PART, in_peripheral("USI", fault))
}

/// A two-wire bus with pull-ups, and a master on it, which lets both lines go.
struct Bus {
    mcu: Standalone,
    sda: DriverId,
    scl: DriverId,
}

impl Bus {
    /// The chip has SDA and SCL as outputs that are let go, and `usicr`.
    fn new(usicr: u8) -> Bus {
        let mut mcu = idle();
        for pin in ["PA6", "PA4"] {
            driver(&mut mcu, pin, Drive::PullUp);
        }
        let [sda, scl] = ["PA6", "PA4"].map(|pin| driver(&mut mcu, pin, Drive::HighZ));
        run_for(&mut mcu, SETTLED);
        set(&mut mcu, USIDR, 0xFF);
        set(&mut mcu, USICR, usicr);
        set(&mut mcu, PORTA, SDA | SCL);
        set(&mut mcu, DDRA, SDA | SCL);
        run_for(&mut mcu, SETTLED);
        set(&mut mcu, USISR, FLAGS);
        Bus { mcu, sda, scl }
    }

    fn sda(&mut self, high: bool) {
        drive(&mut self.mcu, self.sda, if high { Drive::HighZ } else { Drive::Low });
    }

    fn scl(&mut self, high: bool) {
        drive(&mut self.mcu, self.scl, if high { Drive::HighZ } else { Drive::Low });
    }

    fn start(&mut self) {
        self.sda(false);
        self.scl(false);
    }

    /// Send `value`'s `bits` low bits, each with a pulse of SCL.
    fn send(&mut self, value: u8, bits: u8) {
        for index in (0..bits).rev() {
            self.sda(value & 1 << index != 0);
            self.scl(true);
            self.scl(false);
        }
    }

    fn flags(&mut self) -> u8 {
        get(&mut self.mcu, USISR) & FLAGS
    }
}

// ---- three-wire mode ----

/// Section 14.3.1 and figure 14-3: with USICS0 clear DI is sampled at the
/// rising edges of USCK and DO changes at the falling ones, and with it set the
/// other way round. After 8 clocks the data in both registers "has been
/// interchanged", and after 16 edges the counter overflows. Section 14.5.4:
/// USIBR has the data.
#[test]
fn a_slave_exchanges_a_byte_with_its_master() {
    for (cs0, idles) in [(0, false), (USICS0, true)] {
        let mut mcu = idle();
        let usck = driver(&mut mcu, "PA4", bit(idles));
        let di = driver(&mut mcu, "PA6", Drive::Low);
        set(&mut mcu, DDRA, DO);
        set(&mut mcu, USICR, THREE_WIRE | USICS1 | cs0);
        set(&mut mcu, USIDR, 0xA5);
        set(&mut mcu, USISR, FLAGS);
        let mut received = 0;
        for index in (0..8).rev() {
            assert_eq!(get(&mut mcu, USISR), (2 * (7 - index)) | flag(index < 7));
            drive(&mut mcu, di, bit(0x3C & 1 << index != 0));
            let before = level(&mcu, "PA5");
            drive(&mut mcu, usck, bit(!idles));
            assert_eq!(level(&mcu, "PA5"), before, "DO holds after the sample");
            received = received << 1 | u8::from(before == Level::High);
            mcu.drive(usck, bit(idles));
            run_for(&mut mcu, 1);
            let next = if 0xA5 << (8 - index) & 0x80 != 0 { Level::High } else { Level::Low };
            if index > 0 {
                assert_eq!(level(&mcu, "PA5"), next, "DO changes at the edge");
            }
            run_for(&mut mcu, SETTLED);
        }
        assert_eq!((received, get(&mut mcu, USIDR)), (0xA5, 0x3C));
        assert_eq!(get(&mut mcu, USISR), USISIF | USIOIF);
        assert_eq!(get(&mut mcu, USIBR), 0x3C);
        assert_eq!(kinds(&mcu), []);
    }
}

/// USISIF if `set`, which any edge of USCK sets outside the two-wire modes.
fn flag(set: bool) -> u8 {
    if set { USISIF } else { 0 }
}

/// Section 14.3.2: "SPI Master Operation Example". The slave on the bench sends
/// 0x96, changing DI at falling edges.
#[test]
fn the_datasheets_master_exchanges_a_byte() {
    let mut mcu = build_for(board(), |a| {
        a.ldi(16, DO | USCK).sts(DDRA, 16);
        a.ldi(16, 0xC3).sts(USIDR, 16);
        a.ldi(16, USIOIF).sts(USISR, 16);
        a.ldi(17, THREE_WIRE | USICS1 | USICLK | USITC);
        let next = a.here();
        a.sts(USICR, 17).lds(16, USISR);
        // SBRS r16, 6.
        a.word(0xFF06).rjmp(next);
        a.lds(20, USIDR).halt();
    });
    let di = driver(&mut mcu, "PA6", Drive::High);
    let (mut sent, mut edges, mut before) = (0u8, 0, Level::Low);
    for _ in 0..400 {
        mcu.step().unwrap();
        let now = level(&mcu, "PA4");
        if now == before || now == Level::Floating {
            continue;
        }
        before = now;
        edges += 1;
        if now == Level::High {
            sent = sent << 1 | u8::from(level(&mcu, "PA5") == Level::High);
        } else {
            mcu.drive(di, bit(0x96u32 << (edges / 2) & 0x80 != 0));
        }
    }
    assert_eq!((edges, sent, mcu.cpu.r[20]), (16, 0xC3, 0x96));
}

/// Section 14.5.1: "Data and clock inputs are not affected by the mode
/// selected", so the register and the counter work "even when outputs are
/// disabled".
#[test]
fn usck_clocks_the_usi_without_a_wire_mode() {
    let mut mcu = idle();
    let usck = driver(&mut mcu, "PA4", Drive::Low);
    driver(&mut mcu, "PA6", Drive::High);
    run_for(&mut mcu, SETTLED);
    set(&mut mcu, DDRA, DO);
    set(&mut mcu, USICR, USICS1);
    set(&mut mcu, USIDR, 0x80);
    assert_eq!(level(&mcu, "PA5"), Level::Low, "PORTA5, not DO");
    drive(&mut mcu, usck, Drive::High);
    drive(&mut mcu, usck, Drive::Low);
    assert_eq!((get(&mut mcu, USIDR), get(&mut mcu, USISR)), (0x01, USISIF | 2));
}

/// Table 14-1: DO overrides PORTA5, while DDRA5 "still controls the data
/// direction", and "when the port pin is set as input the pin pull-up is
/// controlled by the PORTA bit". Table 10-5: DO goes over OC1B too.
#[test]
fn do_overrides_the_port_and_oc1b_but_not_the_direction() {
    let mut mcu = idle();
    let (low, high) = (Level::Low, Level::High);
    set(&mut mcu, DDRA, DO);
    // COM1B 11, and FOC1B in TCCR1C, set OC1B.
    set(&mut mcu, TCCR1A, 0b11 << 4);
    set(&mut mcu, 0x42, 1 << 6);
    run_for(&mut mcu, SETTLED);
    assert_eq!(level(&mcu, "PA5"), high, "OC1B");
    set(&mut mcu, USICR, THREE_WIRE);
    assert_eq!(level(&mcu, "PA5"), low, "bit 7 of USIDR");
    set(&mut mcu, USIDR, 0x80);
    assert_eq!(level(&mcu, "PA5"), high);
    set(&mut mcu, DDRA, 0);
    assert_eq!(level(&mcu, "PA5"), Level::Floating);
    set(&mut mcu, PORTA, DO);
    assert_eq!(level(&mcu, "PA5"), high, "the pull-up");
}

/// Section 14.5.3: the output latch is "constantly open when an internal clock
/// source is used", and with USCK as the clock "during the first half of a
/// serial clock cycle", so before the edge that samples.
#[test]
fn the_latch_is_open_until_the_edge_that_samples() {
    let mut mcu = idle();
    let usck = driver(&mut mcu, "PA4", Drive::Low);
    driver(&mut mcu, "PA6", Drive::Low);
    set(&mut mcu, DDRA, DO);
    let mut shows = |cs: u8, clock: Drive| {
        set(&mut mcu, USICR, THREE_WIRE);
        set(&mut mcu, USIDR, 0);
        drive(&mut mcu, usck, clock);
        set(&mut mcu, USICR, THREE_WIRE | cs);
        set(&mut mcu, USIDR, 0x80);
        level(&mcu, "PA5") == Level::High
    };
    for cs in [0, USICS0] {
        assert!(shows(cs, Drive::Low) && shows(cs, Drive::High), "{cs:#x}");
    }
    assert_eq!([Drive::Low, Drive::High].map(|clock| shows(USICS1, clock)), [true, false]);
    let falling = USICS1 | USICS0;
    assert_eq!([Drive::Low, Drive::High].map(|clock| shows(falling, clock)), [false, true]);
}

// ---- the clocks ----

/// Table 14-2: with USICS 00 a write of 1 to USICLK clocks both the register
/// and the counter. Section 14.5.1: "The bit will be read as zero."
#[test]
fn usiclk_strobes_the_register_and_the_counter() {
    let mut mcu = idle();
    driver(&mut mcu, "PA6", Drive::High);
    run_for(&mut mcu, SETTLED);
    set(&mut mcu, USICR, USICLK);
    set(&mut mcu, USICR, USICLK);
    set(&mut mcu, USICR, 0);
    let registers = [USICR, USIDR, USISR].map(|register| get(&mut mcu, register));
    assert_eq!(registers, [0, 0b11, 2]);
}

/// Table 14-2: with USICS1 and USICLK set the counter counts the strobes of
/// USITC, and not the edges, which go on shifting. Neither bit reads as set.
#[test]
fn usiclk_with_usck_as_the_clock_has_usitc_count() {
    let mut mcu = idle();
    let usck = driver(&mut mcu, "PA4", Drive::Low);
    driver(&mut mcu, "PA6", Drive::High);
    run_for(&mut mcu, SETTLED);
    set(&mut mcu, USICR, USICS1 | USICLK);
    assert_eq!(get(&mut mcu, USICR), USICS1);
    drive(&mut mcu, usck, Drive::High);
    drive(&mut mcu, usck, Drive::Low);
    assert_eq!((get(&mut mcu, USIDR), get(&mut mcu, USISR) & 0xF), (1, 0));
    set(&mut mcu, USICR, USICS1 | USICLK | USITC);
    assert_eq!((get(&mut mcu, USIDR), get(&mut mcu, USISR) & 0xF), (1, 1));
    // Without USICLK, USITC only toggles the port.
    set(&mut mcu, USICR, USICS1 | USITC);
    assert_eq!(get(&mut mcu, USISR) & 0xF, 1);
}

/// Section 14.5.1: USITC toggles USCK "either from 0 to 1, or from 1 to 0", and
/// "is independent of the setting in the Data Direction Register".
#[test]
fn usitc_toggles_porta4_whatever_ddra4_says() {
    let mut mcu = idle();
    for (ddra, porta, pin) in [(0, USCK, Level::High), (USCK, 0, Level::Low)] {
        set(&mut mcu, DDRA, ddra);
        set(&mut mcu, USICR, USITC);
        assert_eq!((get(&mut mcu, PORTA), level(&mcu, "PA4")), (porta, pin));
        assert_eq!(get(&mut mcu, USICR), 0);
    }
}

/// Section 14.4.3: with Timer/Counter0's compare match as the clock, the two
/// are a 12-bit counter. Every match clocks, though OCF0A stays set.
#[test]
fn the_compare_match_of_timer_0_clocks_the_usi() {
    let mut mcu = idle();
    driver(&mut mcu, "PA6", Drive::High);
    set(&mut mcu, OCR0A, 9);
    set(&mut mcu, TCCR0A, 0b10);
    set(&mut mcu, USICR, USICS0);
    set(&mut mcu, TCCR0B, 1);
    run_for(&mut mcu, 45);
    assert_eq!((get(&mut mcu, USIDR), get(&mut mcu, USISR)), (0b1111, 4));
    run_for(&mut mcu, 120);
    assert_eq!((get(&mut mcu, USIDR), get(&mut mcu, USISR)), (0xFF, USIOIF));
    // The matches go on without it.
    set(&mut mcu, USICR, 0);
    run_for(&mut mcu, 50);
    assert_eq!(get(&mut mcu, USISR), USIOIF);
}

/// Section 14.5.3: "If a serial clock occurs at the same cycle the register is
/// written, the register will contain the value written and no shift is
/// performed." In the cycle before it is shifted, and the clock counts all the
/// same.
#[test]
fn a_write_of_usidr_wins_over_a_shift_of_the_same_cycle() {
    // OUT to USIDR, a number of cycles after PORTA4 rises.
    let after = |nops: usize| {
        let mut mcu = build_for(board(), |a| {
            a.ldi(16, USCK).out(0x1A, 16).ldi(17, USICS1).out(0x0D, 17);
            a.ldi(18, 0x55).out(0x1B, 16);
            (0..nops).for_each(|_| _ = a.nop());
            a.out(0x0F, 18).nop().nop().nop().lds(20, USIDR).lds(21, USISR).halt();
        });
        mcu.run(100).unwrap();
        (mcu.cpu.r[20], mcu.cpu.r[21])
    };
    assert_eq!([after(0), after(1), after(2)].map(|(usidr, _)| usidr), [0xAA, 0x55, 0x55]);
    assert_eq!(after(1).1, USISIF | 1);
}

/// Section 14.3.6: "Maximum frequency for SCL and SCK is fCK / 2."
#[test]
fn usck_faster_than_half_the_clock_is_a_finding() {
    for (cycles, found) in [(8, 0), (7, 1)] {
        let mut mcu = idle();
        mcu.sim.allow(FindingKind::ClockFrequency);
        let usck = driver(&mut mcu, "PA4", Drive::Low);
        set(&mut mcu, USICR, USICS1);
        let from = mcu.time_of_cycle(mcu.cycles() + 10);
        // A cycle at 8 MHz is 125 ns.
        let half = Time::from_ps(125_000 / 8 * cycles);
        mcu.driver_schedule(usck, Drive::High, from);
        mcu.driver_schedule(usck, Drive::Low, from + half);
        run_for(&mut mcu, 20);
        assert_eq!(kinds(&mcu).len(), found, "{cycles} eighths of a cycle");
    }
}

/// A floating DI that a part is connected to goes in as 0, and is a finding.
#[test]
fn a_floating_di_is_a_finding() {
    let mut mcu = idle();
    mcu.sim.allow(FindingKind::FloatingInput);
    set(&mut mcu, USICR, USICLK);
    assert_eq!(kinds(&mcu), [], "nothing is connected");
    driver(&mut mcu, "PA6", Drive::HighZ);
    set(&mut mcu, USICR, USICLK);
    assert_eq!(kinds(&mcu), [FindingKind::FloatingInput]);
}

/// USITC with USICLK counts the last clock before its edge has shifted USIDR,
/// and the datasheet does not say which of the two "completes" the transfer for
/// USIBR.
#[test]
fn usibr_faults_if_the_last_shift_came_after_the_count() {
    let usicr = USICS1 | USICLK | USITC;
    // USICS0 has the falling edge shift, which is the 16th.
    for (usicr, late) in [(usicr, false), (usicr | USICS0, true)] {
        let mut mcu = idle();
        set(&mut mcu, DDRA, USCK);
        for _ in 0..16 {
            set(&mut mcu, USICR, usicr);
            run_for(&mut mcu, SETTLED);
        }
        assert_eq!(get(&mut mcu, USISR) & !USISIF, USIOIF);
        let what = "reading USIBR after USITC counted the last clock before its edge of USCK had \
                    shifted USIDR (USICR USICLK)";
        let fault = Err(in_usi(PeripheralFault::Undefined { what }));
        let read = mcu.read(USIBR.into(), Size::Byte);
        assert_eq!(read, if late { fault } else { Ok(0) }, "{usicr:#x}");
    }
}

// ---- the two-wire modes ----

/// Section 14.3.5 and figure 14-6: SDA falling with SCL high sets USISIF, and
/// SCL is held low from its next falling edge until USISIF is cleared.
#[test]
fn a_start_condition_sets_usisif_and_holds_scl() {
    let mut bus = Bus::new(TWO_WIRE);
    bus.sda(false);
    assert_eq!(bus.flags(), USISIF);
    assert_eq!(level(&bus.mcu, "PA4"), Level::High, "the master's to pull low");
    bus.scl(false);
    bus.scl(true);
    assert_eq!(level(&bus.mcu, "PA4"), Level::Low, "held");
    set(&mut bus.mcu, USISR, USISIF);
    assert_eq!(level(&bus.mcu, "PA4"), Level::High, "released");
    assert_eq!(kinds(&bus.mcu), []);
}

/// SDA changes while SCL is low between bits, which is no condition.
#[test]
fn sda_changing_with_scl_low_is_no_condition() {
    let mut bus = Bus::new(TWO_WIRE);
    bus.scl(false);
    bus.sda(false);
    bus.sda(true);
    assert_eq!(bus.flags(), 0);
}

/// Section 14.5.2: a stop condition sets USIPF, "in two-wire mode".
#[test]
fn a_stop_condition_sets_usipf() {
    let mut bus = Bus::new(TWO_WIRE);
    bus.start();
    set(&mut bus.mcu, USISR, USISIF);
    bus.scl(true);
    bus.sda(true);
    assert_eq!(bus.flags(), USIPF);
    set(&mut bus.mcu, USISR, USIPF);
    assert_eq!(bus.flags(), 0);
}

/// Figure 14-5 as the slave has it: the address comes in after the start
/// condition, the counter overflows at the ninth falling edge of SCL and, with
/// USIWM0, holds it. The slave acknowledges by a 0 in USIDR and a count from
/// 14.
#[test]
fn a_slave_takes_its_address_and_acknowledges_it() {
    for (usicr, holds) in [(TWO_WIRE_HOLD, true), (TWO_WIRE, false)] {
        let mut bus = Bus::new(usicr);
        bus.start();
        set(&mut bus.mcu, USISR, FLAGS);
        bus.send(0xA6, 8);
        assert_eq!((bus.flags(), get(&mut bus.mcu, USIDR)), (USIOIF, 0xA6));
        assert_eq!(get(&mut bus.mcu, USIBR), 0xA6);
        bus.sda(true);
        bus.scl(true);
        assert_eq!(level(&bus.mcu, "PA4") == Level::Low, holds, "{usicr:#x}");
        if !holds {
            continue;
        }
        bus.scl(false);
        set(&mut bus.mcu, USIDR, 0);
        set(&mut bus.mcu, USISR, USIOIF | 14);
        assert_eq!(level(&bus.mcu, "PA6"), Level::Low, "the acknowledge");
        bus.scl(true);
        assert_eq!(level(&bus.mcu, "PA4"), Level::High, "released");
        bus.scl(false);
        assert_eq!(bus.flags(), USIOIF, "after the ninth clock");
        assert_eq!(kinds(&bus.mcu), []);
    }
}

/// Table 14-1: an output of SDA or SCL is low if its PORTA bit or the USI is,
/// and is not driven otherwise. Neither pin has its pull-up, and an input is
/// not driven at all.
#[test]
fn the_two_wire_pins_only_pull_low() {
    let mut mcu = idle();
    set(&mut mcu, USICR, USIWM1);
    let mut pins = |ddra: u8, porta: u8, usidr: u8| {
        set(&mut mcu, DDRA, ddra);
        set(&mut mcu, PORTA, porta);
        set(&mut mcu, USIDR, usidr);
        [level(&mcu, "PA6"), level(&mcu, "PA4")]
    };
    let (low, free) = (Level::Low, Level::Floating);
    assert_eq!(pins(SDA | SCL, SDA | SCL, 0x80), [free, free]);
    assert_eq!(pins(SDA | SCL, SDA | SCL, 0x00), [low, free]);
    assert_eq!(pins(SDA | SCL, 0, 0x80), [low, low]);
    assert_eq!(pins(0, 0, 0x00), [free, free]);
    assert_eq!(pins(0, SDA | SCL, 0x80), [free, free], "no pull-ups");
}

/// Tables 10-4 and 14-1: the two-wire modes take PA6 from OC1A where DDRA6
/// makes it an output.
#[test]
fn sda_goes_over_oc1a() {
    let mut mcu = idle();
    set(&mut mcu, DDRA, SDA);
    set(&mut mcu, PORTA, SDA);
    // COM1A 11, and FOC1A in TCCR1C, set OC1A.
    set(&mut mcu, TCCR1A, 0b11 << 6);
    set(&mut mcu, 0x42, 1 << 7);
    run_for(&mut mcu, SETTLED);
    assert_eq!(level(&mcu, "PA6"), Level::High);
    set(&mut mcu, USICR, USIWM1);
    assert_eq!(level(&mcu, "PA6"), Level::Low, "bit 7 of USIDR");
}

/// Section 14.5.2: USIDC is set while bit 7 of USIDR "differs from the physical
/// pin value", in the two-wire modes.
#[test]
fn usidc_tells_of_another_master_on_sda() {
    let mut bus = Bus::new(TWO_WIRE);
    assert_eq!(get(&mut bus.mcu, USISR) & USIDC, 0);
    bus.sda(false);
    assert_eq!(get(&mut bus.mcu, USISR) & USIDC, USIDC);
    set(&mut bus.mcu, DDRA, 0);
    set(&mut bus.mcu, USICR, THREE_WIRE);
    assert_eq!(get(&mut bus.mcu, USISR) & USIDC, 0);
}

// ---- the flags and interrupts ----

/// Section 14.5.2: "When three-wire mode or output disable mode has been
/// selected any edge on the SCK pin will set the flag."
#[test]
fn any_edge_of_usck_sets_usisif_outside_the_two_wire_modes() {
    for usicr in [0, THREE_WIRE] {
        let mut mcu = idle();
        let usck = driver(&mut mcu, "PA4", Drive::Low);
        run_for(&mut mcu, SETTLED);
        set(&mut mcu, USICR, usicr);
        for edge in [Drive::High, Drive::Low] {
            assert_eq!(get(&mut mcu, USISR), 0);
            drive(&mut mcu, usck, edge);
            assert_eq!(get(&mut mcu, USISR), USISIF);
            set(&mut mcu, USISR, USISIF);
        }
    }
}

/// Note 3 of chapter 22: SBI and CBI "will only operation the specified bit".
#[test]
fn sbi_and_cbi_reach_one_bit_alone() {
    // USISR and USICR after one of the two, with USIOIF set and the count at 0.
    let after = |write: fn(&mut Asm)| {
        let mut mcu = build_for(board(), |a| {
            a.ldi(16, 15).sts(USISR, 16).ldi(16, USICLK).sts(USICR, 16);
            write(a);
            a.lds(20, USISR).lds(21, USICR).halt();
        });
        mcu.run(100).unwrap();
        (mcu.cpu.r[20], mcu.cpu.r[21])
    };
    // The I/O addresses of USICR and USISR.
    const CR: u16 = 0x0D;
    const SR: u16 = 0x0E;
    assert_eq!(after(|a| _ = a.sbi(SR, 0)), (USIOIF | 1, 0));
    assert_eq!(after(|a| _ = a.cbi(SR, 6)), (USIOIF, 0), "a 0 clears nothing");
    assert_eq!(after(|a| _ = a.sbi(SR, 6)), (0, 0));
    assert_eq!(after(|a| _ = a.sbi(CR, 1)), (USIOIF | 1, 0), "a strobe");
    assert_eq!(after(|a| _ = a.sbi(CR, 6)), (USIOIF, USIOIE));
}

/// Where the programs of [`handled`] have the handler of both vectors.
const HANDLER: u16 = 24;

/// A chip whose USI interrupts, vectors 16 and 17 of table 9-1, counted from 1,
/// count in r20 and r21, and after 3 of them disable themselves. `setup` comes
/// before SEI and, if `sleep` is given, a SLEEP with it in MCUCR.
fn handled(sleep: Option<u8>, setup: impl FnOnce(&mut Asm)) -> Standalone {
    build_for(board(), |a| {
        a.rjmp(HANDLER + 8);
        while a.here() < 15 {
            a.halt();
        }
        a.rjmp(HANDLER).rjmp(HANDLER + 1);
        while a.here() < HANDLER {
            a.nop();
        }
        a.subi(20, 0xFF).subi(21, 0xFF).cpi(21, 3).brbc(1, HANDLER + 7);
        a.ldi(17, USIWM1).sts(USICR, 17);
        assert_eq!(a.here(), HANDLER + 7);
        a.reti();
        setup(a);
        if let Some(mcucr) = sleep {
            a.ldi(16, mcucr).sts(MCUCR, 16);
        }
        a.sei();
        if sleep.is_some() {
            a.sleep();
        }
        a.halt();
    })
}

/// Section 14.5.2: the flags are "only cleared" by writing a one to them, so
/// their interrupts come again until the program does.
#[test]
fn the_interrupts_come_again_until_their_flags_are_cleared() {
    let mut mcu = handled(None, |a| {
        a.ldi(16, 15).sts(USISR, 16).ldi(16, USIOIE | USICLK).sts(USICR, 16);
    });
    mcu.run(1000).unwrap();
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (0, 3));
    assert_eq!(get(&mut mcu, USISR), USIOIF);
}

/// Sections 14.3.5 and 14.5.2: a start condition wakes the chip "from all sleep
/// modes", and SCL is held until the program clears USISIF.
#[test]
fn a_start_condition_wakes_the_chip_from_power_down() {
    let mut mcu = handled(Some(POWER_DOWN), |a| {
        a.ldi(16, 0xFF).sts(USIDR, 16).ldi(16, SDA | SCL).sts(PORTA, 16).sts(DDRA, 16);
        a.ldi(16, USISIE | TWO_WIRE).sts(USICR, 16).ldi(16, FLAGS).sts(USISR, 16);
    });
    for pin in ["PA6", "PA4"] {
        driver(&mut mcu, pin, Drive::PullUp);
    }
    let [sda, scl] = ["PA6", "PA4"].map(|pin| driver(&mut mcu, pin, Drive::HighZ));
    mcu.start().unwrap();
    let start = Time::from_ms(1);
    mcu.advance_to(start).unwrap();
    assert!(mcu.cpu.sleeping);
    mcu.drive(sda, Drive::Low);
    mcu.driver_schedule(scl, Drive::Low, start + Time::from_us(5));
    mcu.driver_schedule(scl, Drive::HighZ, start + Time::from_us(10));
    mcu.advance_to(start + Time::from_ms(1)).unwrap();
    assert_eq!((mcu.cpu.r[20], mcu.cpu.sleeping), (3, false));
    assert_eq!(level(&mcu, "PA4"), Level::Low, "held");
}

/// Section 14.5.2: "A counter overflow interrupt will wakeup the processor from
/// Idle sleep mode", which leaves clkI/O running.
#[test]
fn an_overflow_wakes_the_chip_from_idle_mode() {
    let mut mcu = handled(Some(IDLE), |a| {
        a.ldi(16, 15).sts(USISR, 16).ldi(16, USIOIE | USICS1).sts(USICR, 16);
    });
    let usck = driver(&mut mcu, "PA4", Drive::Low);
    mcu.start().unwrap();
    mcu.advance_to(Time::from_ms(1)).unwrap();
    assert!(mcu.cpu.sleeping);
    mcu.drive(usck, Drive::High);
    mcu.advance_to(Time::from_ms(2)).unwrap();
    assert_eq!((mcu.cpu.r[21], mcu.cpu.sleeping), (3, false));
}

/// Section 7.1: clkI/O stops in power-down mode, so the clocks of a byte are
/// lost. That is a finding. The pin change interrupt of PB0 wakes the chip.
#[test]
fn clocks_in_power_down_are_lost_and_a_finding() {
    let mut mcu = build_for(board(), |a| {
        a.rjmp(20);
        while a.here() < 20 {
            a.reti();
        }
        a.ldi(16, USICS1).sts(USICR, 16);
        a.ldi(16, 1).sts(0x40, 16).ldi(16, 1 << 5).sts(0x5B, 16);
        a.ldi(16, POWER_DOWN).sts(MCUCR, 16).sei().sleep();
        a.ldi(16, 0).sts(0x5B, 16).lds(20, USISR).halt();
    });
    mcu.sim.allow(FindingKind::ClockStopped);
    let usck = driver(&mut mcu, "PA4", Drive::Low);
    let wake = driver(&mut mcu, "PB0", Drive::Low);
    mcu.start().unwrap();
    for (us, drive) in [(1000, Drive::High), (1010, Drive::Low), (1020, Drive::High)] {
        mcu.driver_schedule(usck, drive, Time::from_us(us));
    }
    mcu.driver_schedule(wake, Drive::High, Time::from_us(1100));
    mcu.advance_to(Time::from_ms(50)).unwrap();
    assert_eq!(kinds(&mcu), [FindingKind::ClockStopped]);
    // Its level has changed, which is one edge once clkI/O runs.
    assert_eq!(mcu.cpu.r[20], USISIF | 1);
}

/// A chip in power-down mode in two-wire mode with `usicr`, which a pin change
/// of PB0 wakes after two clocks on SCL.
fn asleep_on_a_bus(usicr: u8) -> Standalone {
    let mut mcu = build_for(board(), |a| {
        a.rjmp(20);
        while a.here() < 20 {
            a.reti();
        }
        a.ldi(16, SDA | SCL).sts(PORTA, 16).sts(DDRA, 16).ldi(16, 0xFF).sts(USIDR, 16);
        a.ldi(16, usicr).sts(USICR, 16).ldi(16, FLAGS).sts(USISR, 16);
        a.ldi(16, 1).sts(0x40, 16).ldi(16, 1 << 5).sts(0x5B, 16);
        a.ldi(16, POWER_DOWN).sts(MCUCR, 16).sei().sleep();
        a.ldi(16, 0).sts(0x5B, 16).halt();
    });
    mcu.sim.allow(FindingKind::ClockStopped);
    for pin in ["PA6", "PA4"] {
        driver(&mut mcu, pin, Drive::PullUp);
    }
    let scl = driver(&mut mcu, "PA4", Drive::HighZ);
    let wake = driver(&mut mcu, "PB0", Drive::Low);
    mcu.start().unwrap();
    for (us, drive) in
        [(1000, Drive::Low), (1010, Drive::HighZ), (1020, Drive::Low), (1030, Drive::HighZ)]
    {
        mcu.driver_schedule(scl, drive, Time::from_us(us));
    }
    mcu.driver_schedule(wake, Drive::High, Time::from_us(1100));
    mcu.advance_to(Time::from_ms(50)).unwrap();
    assert!(!mcu.cpu.sleeping);
    mcu
}

/// Section 14.3.4 step 4: a slave that is not addressed "waits for a new start
/// condition", and step 2 has it reset the counter after one. So the clocks of
/// a transfer between others are nothing to it. With the overflow interrupt
/// on it counts them, and losing them is a finding.
#[test]
fn a_two_wire_slave_that_waits_for_a_start_sleeps_through_the_clocks_of_others() {
    assert_eq!(kinds(&asleep_on_a_bus(TWO_WIRE | USISIE)), []);
    for usicr in [TWO_WIRE, TWO_WIRE_HOLD | USIOIE | USISIE] {
        assert_eq!(kinds(&asleep_on_a_bus(usicr)), [FindingKind::ClockStopped], "{usicr:#04x}");
    }
}

/// Section 14.5.2 has the start condition interrupt wake the chip from all
/// sleep modes, and any edge of USCK set its flag outside the two-wire modes,
/// but section 14.3.5 enables the detector only in those.
#[test]
fn an_edge_of_usck_in_power_down_with_usisie_faults_outside_the_two_wire_modes() {
    let mut mcu = handled(Some(POWER_DOWN), |a| {
        a.ldi(16, USISIE | THREE_WIRE).sts(USICR, 16);
    });
    let usck = driver(&mut mcu, "PA4", Drive::Low);
    mcu.start().unwrap();
    mcu.advance_to(Time::from_ms(1)).unwrap();
    mcu.drive(usck, Drive::High);
    let what = "an edge of USCK outside the two-wire modes with USISIE set, in a sleep mode that \
                stops clkI/O";
    let fault = in_usi(PeripheralFault::Undefined { what });
    assert_eq!(mcu.advance_to(Time::from_ms(2)), Err(fault));
}

/// Tables 10-4 and 10-5: USISIE keeps the digital inputs of PA4 and PA6 on,
/// which ADC4D and ADC6D in DIDR0 disable otherwise.
#[test]
fn usisie_keeps_the_inputs_of_sda_and_scl_on() {
    let mut mcu = idle();
    for pin in ["PA4", "PA6"] {
        driver(&mut mcu, pin, Drive::High);
    }
    set(&mut mcu, DIDR0, USCK | DI);
    run_for(&mut mcu, SETTLED);
    assert_eq!(get(&mut mcu, PINA) & (USCK | DI), 0);
    set(&mut mcu, USICR, USISIE);
    run_for(&mut mcu, SETTLED);
    assert_eq!(get(&mut mcu, PINA) & (USCK | DI), USCK | DI);
}

// ---- the power reduction ----

/// Section 7.5.2: PRUSI stops the clock of the USI, whose registers are as they
/// were once it is cleared. A USI that something else clocks is not modelled
/// then.
#[test]
fn prusi_freezes_the_usi() {
    let mut mcu = idle();
    let usck = driver(&mut mcu, "PA4", Drive::Low);
    run_for(&mut mcu, SETTLED);
    set(&mut mcu, USIDR, 0x5A);
    set(&mut mcu, USISR, 3);
    set(&mut mcu, PRR, PRUSI);
    drive(&mut mcu, usck, Drive::High);
    set(&mut mcu, PRR, 0);
    run_for(&mut mcu, SETTLED);
    assert_eq!((get(&mut mcu, USIDR), get(&mut mcu, USISR)), (0x5A, 3));

    let what = "stopping the clock of a USI in a two-wire mode or with a clock selected that is \
                not the software's (PRR PRUSI, USICR USIWM1, USICS1:0)";
    let fault = in_usi(PeripheralFault::Unmodelled { what });
    for usicr in [USIWM1, USICS1, USICS0] {
        let mut mcu = idle();
        set(&mut mcu, USICR, usicr);
        let stopped = mcu.write(PRR.into(), Size::Byte, PRUSI.into());
        assert_eq!(stopped.and_then(|()| mcu.step().map(drop)), Err(fault.clone()), "{usicr:#x}");
    }
}

/// Sections 14.5.1 to 14.5.4: every register starts at 0, after a reset too.
#[test]
fn a_reset_clears_the_registers_and_frees_the_pins() {
    let mut mcu = idle();
    set(&mut mcu, DDRA, SDA);
    set(&mut mcu, PORTA, SDA);
    set(&mut mcu, USICR, USIWM1 | USIOIE);
    set(&mut mcu, USISR, 7);
    assert_eq!(level(&mcu, "PA6"), Level::Low);
    let reset = driver(&mut mcu, "PB3", Drive::Low);
    mcu.advance_to(mcu.now() + Time::from_us(10)).unwrap();
    mcu.drive(reset, Drive::High);
    mcu.advance_to(mcu.now() + Time::from_ms(100)).unwrap();
    assert_eq!([USICR, USISR, USIDR, USIBR].map(|register| get(&mut mcu, register)), [0; 4]);
    set(&mut mcu, DDRA, SDA);
    set(&mut mcu, PORTA, SDA);
    assert_eq!(level(&mcu, "PA6"), Level::High, "the port's again");
}
