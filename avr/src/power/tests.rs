//! The power reduction registers, from the sections that `power.rs` names.

use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::net::{Drive, Electrical, Level};
use microsim_core::{ComponentFault, FindingKind, PeripheralFault};

use super::*;
use crate::asm::Asm;
use crate::chip::{Standalone, Stop};
use crate::device::Device;
use crate::testing::{Board, build, build_for, crystal, crystal_for, in_peripheral, in_u1};
use crate::{
    adc, atmega16u2, atmega32u4, atmega168p, atmega2560, comparator, exint, pll, spi, system,
    timer8, timer10, timer16, twi, usart, usb,
};

// The bits of PRR and PRR0.
const PRADC: u8 = 1 << 0;
const PRUSART0: u8 = 1 << 1;
const PRSPI: u8 = 1 << 2;
const PRTIM1: u8 = 1 << 3;
const PRTIM0: u8 = 1 << 5;
const PRTIM2: u8 = 1 << 6;
const PRTWI: u8 = 1 << 7;

fn mega328p() -> Board {
    crystal(16_000_000)
}

fn mega168p() -> Board {
    crystal_for(atmega168p::device(), 16_000_000)
}

fn mega2560() -> Board {
    crystal_for(atmega2560::device(), 16_000_000).unprogram("JTAGEN")
}

fn mega32u4() -> Board {
    let config = Board::new(atmega32u4::device()).crystal(16_000_000).fuse("CKSEL", 0b1111);
    let config = config.fuse("SUT", 0b01).unprogram("CKDIV8").unprogram("JTAGEN");
    config.unprogram("HWBE").skip_start_up()
}

fn mega16u2() -> Board {
    Board::new(atmega16u2::device()).crystal(8_000_000).unprogram("CKDIV8").skip_start_up()
}

/// Write `value` to the register at `addr`, through r16.
fn set(a: &mut Asm, addr: u16, value: u8) {
    a.ldi(16, value).sts(addr, 16);
}

fn nops(a: &mut Asm, count: u32) {
    (0..count).for_each(|_| _ = a.nop());
}

/// What a chip of `config` faults with as it runs what `program` writes.
fn fault_of(config: Board, program: impl FnOnce(&mut Asm)) -> ComponentFault {
    let device: &'static Device = config.config.device;
    let mut mcu = build_for(config, |a| {
        program(a);
        a.halt();
    });
    match mcu.run(100_000) {
        Err(microsim_core::Fault::Component { fault, component }) => {
            assert_eq!(component.value.as_deref(), Some(&device.part[..]));
            fault
        }
        other => panic!("no fault: {other:?}"),
    }
}

fn undefined(peripheral: &str, what: &'static str) -> ComponentFault {
    in_peripheral(peripheral, PeripheralFault::Undefined { what })
}

fn unmodelled(peripheral: &str, what: &'static str) -> ComponentFault {
    in_peripheral(peripheral, PeripheralFault::Unmodelled { what })
}

/// The bits of the registers' figures, and the others "will always read as
/// zero". Atmel-7766J section 7.9.3 has PRTIM4 as read-only in its figure, and
/// as a bit to write in its text, which the model follows. Atmel-7799E section
/// 9.10.2 has bits 7, 6 and 0 of PRR0 as R/W in its figure, and as reserved in
/// its text.
#[test]
fn the_registers_keep_the_bits_they_have_and_read_the_others_as_zero() {
    for (config, prr0, prr1) in [
        (mega328p(), 0b1110_1111, None),
        (mega168p(), 0b1110_1111, None),
        (mega2560(), 0b1110_1111, Some(0b0011_1111)),
        (mega32u4(), 0b1010_1101, Some(0b1001_1001)),
        (mega16u2(), 0b0010_1100, Some(0b1000_0001)),
    ] {
        let name = &config.config.device.name;
        let mut mcu = build_for(config, |a| {
            a.lds(20, PRR0).ldi(16, 0xFF).sts(PRR0, 16).lds(21, PRR0);
            if prr1.is_some() {
                a.lds(22, PRR1).sts(PRR1, 16).lds(23, PRR1).lds(24, PRR0);
            }
            a.halt();
        });
        assert_eq!(mcu.run(100), Ok(Stop::Halted), "{name}");
        assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (0, prr0), "{name}");
        if let Some(prr1) = prr1 {
            assert_eq!([22, 23, 24].map(|r| mcu.cpu.r[r]), [0, prr1, prr0], "{name}");
        }
    }
}

/// DS40002061B chapter 31 has 0x65 as reserved.
#[test]
fn the_atmega328p_has_no_prr1() {
    let fault = fault_of(mega328p(), |a| set(a, PRR1, 0));
    assert_eq!(fault, ComponentFault::Unmodelled { what: "a reserved I/O register" });
}

/// A timer, with the addresses of TCCRnB and TCNTn, and its bit in PRR0 or
/// PRR1.
#[derive(Clone, Copy)]
struct Timer {
    tccrb: u16,
    tcnt: u16,
    prr: u16,
    bit: u8,
}

/// Each chip with each of its timers.
fn timers() -> Vec<(Board, Timer)> {
    let timer = |tccrb, tcnt, prr, bit| Timer { tccrb, tcnt, prr, bit };
    // The addresses of the ATmega328P's, which the others have too.
    let tc0 = timer(timer8::TCCR0B, timer8::TCNT0, PRR0, 5);
    let tc1 = timer(timer16::TCCR1B, timer16::TCNT1L, PRR0, 3);
    let tc2 = timer(0xB1, 0xB2, PRR0, 6);
    let tc3 = timer(0x91, 0x94, PRR1, 3);
    // Timer/Counter4 of the ATmega2560, and of the ATmega32U4.
    let tc4 = timer(0xA1, 0xA4, PRR1, 4);
    let tc4_10_bits = timer(timer10::TCCR4B, timer10::TCNT4, PRR1, 4);
    let tc5 = timer(0x121, 0x124, PRR1, 5);
    let chips = [
        (mega328p(), vec![tc0, tc1, tc2]),
        (mega168p(), vec![tc0, tc1, tc2]),
        (mega2560(), vec![tc0, tc1, tc2, tc3, tc4, tc5]),
        (mega32u4(), vec![tc0, tc1, tc3, tc4_10_bits]),
        (mega16u2(), vec![tc0, tc1]),
    ];
    let each = |(config, timers): (Board, Vec<Timer>)| {
        timers.into_iter().map(move |timer| (config.clone(), timer))
    };
    chips.into_iter().flat_map(each).collect()
}

/// "When the Timer/Counter1 is enabled, operation will continue like before
/// the shutdown" (DS40002061B section 10.11.3). The clock stops from the edge
/// after the write that sets the bit and runs from the edge after the one that
/// clears it.
#[test]
fn a_timer_stands_while_its_bit_is_set_and_goes_on_from_there() {
    for (config, Timer { tccrb, tcnt, prr, bit }) in timers() {
        let count = |value: u8, stopped: u32| {
            let mut mcu = build_for(config.clone(), |a| {
                set(a, tccrb, 1);
                a.ldi(17, value).ldi(18, 0);
                a.sts(prr, 17);
                nops(a, stopped);
                a.sts(prr, 18).lds(20, tcnt).halt();
            });
            assert_eq!(mcu.run(1000), Ok(Stop::Halted));
            mcu.cpu.r[20]
        };
        let what = format!("{} {tcnt:#x}", config.config.device.name);
        // The second write ends 2 cycles and the NOPs after the first.
        for stopped in [0, 1, 50] {
            let (ran, stood) = (count(0, stopped), count(1 << bit, stopped));
            assert_eq!(u32::from(ran - stood), stopped + 2, "{what}, {stopped} NOPs");
        }
    }
}

/// The other bits leave a timer running.
#[test]
fn a_bit_stops_only_its_own_peripheral() {
    let mut mcu = build(|a| {
        set(a, timer8::TCCR0B, 1);
        set(a, PRR0, !PRTIM0);
        nops(a, 20);
        a.lds(20, timer8::TCNT0).halt();
    });
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    // The LDS reads in its second cycle, 3 for the write of PRR before it.
    assert_eq!(mcu.cpu.r[20], 20 + 3 + 1);
}

/// Have OCnA, on bit `pin` of the port with its DDRx at `ddr`, toggle at every
/// second count of an 8-bit timer at clk/8, whose TCCRnA is at `tccra`: COMnA0,
/// and CTC mode up to an OCRnA of 1.
fn toggle(a: &mut Asm, tccra: u16, ddr: u16, pin: u8) {
    set(a, ddr, 1 << pin);
    set(a, tccra, 1 << 6 | 1 << 1);
    set(a, tccra + 3, 1);
    set(a, tccra + 1, 0b010);
}

/// The cycles at which the pin `pin` changed, after it was first driven.
fn changes(mcu: &Standalone, pin: &str) -> Vec<u64> {
    let history = mcu.nets().history(mcu.pad(pin).unwrap()).iter();
    let driven = history.filter(|(_, level)| [Level::High, Level::Low].contains(level));
    driven.map(|(time, _)| time.as_ps() / 62_500).skip(1).collect()
}

/// The cycles at which OC0A or OC2A changes, as [`toggle`] has it, with the
/// timer stopped for 43 cycles by `bit`.
fn toggles(tccra: u16, bit: u8, (ddr, pin, name): (u16, u8, &str)) -> Vec<u64> {
    let mut mcu = build(|a| {
        toggle(a, tccra, ddr, pin);
        a.ldi(17, bit).ldi(18, 0);
        nops(a, 100);
        a.sts(PRR0, 17);
        nops(a, 41);
        a.sts(PRR0, 18);
        nops(a, 100);
        a.halt();
    });
    // The pin goes on toggling, so the chip never halts.
    assert_eq!(mcu.run(260), Ok(Stop::Deadline));
    changes(&mcu, name)
}

const PD6: (u16, u8, &str) = (0x2A, 6, "PD6");
const PB3: (u16, u8, &str) = (0x24, 3, "PB3");

/// The longest time between two of the changes, and whether they are all in
/// step with a clock of 8 cycles.
fn gap(changes: &[u64]) -> (u64, bool) {
    let gaps = changes.windows(2).map(|pair| pair[1] - pair[0]);
    let phase = changes[0] % 8;
    (gaps.max().unwrap(), changes.iter().all(|change| change % 8 == phase))
}

/// The prescaler of Timer/Counter0 is Timer/Counter1's too, and "free running"
/// (DS40002061B section 17.2), so it counts on: the timer
/// misses the 5 or 6 of its edges that come in the 43 cycles.
#[test]
fn the_prescaler_that_timers_share_counts_on_while_one_is_stopped() {
    let changes = toggles(timer8::TCCR0A, PRTIM0, PD6);
    let (longest, in_step) = gap(&changes);
    assert!(in_step && [16 + 40, 16 + 48].contains(&longest), "{changes:?}");
}

/// Timer/Counter2 has a prescaler of its own (DS40002061B section 18.10), which
/// is frozen with it.
#[test]
fn the_prescaler_of_timer2_stands_with_it() {
    assert_eq!(gap(&toggles(0xB0, PRTIM2, PB3)), (16 + 43, false));
}

/// "Initial Value 0" (DS40002061B section 10.11.3): the timer runs again after
/// a reset, from the prescaler as it is.
#[test]
fn a_reset_clears_the_registers_and_starts_the_clocks() {
    let mut mcu = build(|a| {
        a.lds(20, PRR0);
        toggle(a, timer8::TCCR0A, PD6.0, PD6.1);
        nops(a, 100);
        set(a, PRR0, PRTIM0);
        nops(a, 41);
        a.lds(21, PRR0).halt();
    });
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (0, PRTIM0));
    let before = changes(&mcu, "PD6");
    mcu.reset(Reset::External).unwrap();
    assert_eq!(mcu.read(u32::from(PRR0), Size::Byte), Ok(0));
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (0, PRTIM0));
    let after = changes(&mcu, "PD6");
    assert!(after.len() > before.len() + 4, "{after:?}");
    // The reset lets go of the pin, and the timer drives it low again.
    let counted = after[before.len()..].windows(2).filter(|pair| pair[1] - pair[0] == 16);
    assert!(counted.clone().count() >= 4);
    assert!(counted.flatten().all(|change| change % 8 == before[0] % 8), "{after:?}");
}

/// "The I/O registers can not be read or written" (DS40002061B section 10.9).
/// The datasheets do not say what an access does.
#[test]
fn an_access_to_a_register_of_a_stopped_peripheral_is_undefined() {
    let refused = |peripheral| undefined(peripheral, STOPPED_ACCESS);
    let stopped = |bits: u8, access: fn(&mut Asm)| {
        fault_of(mega328p(), move |a| {
            set(a, PRR0, bits);
            access(a);
        })
    };
    assert_eq!(stopped(PRTIM0, |a| _ = a.lds(20, timer8::TCNT0)), refused("TC0"));
    assert_eq!(stopped(PRTIM0, |a| _ = a.sts(timer8::TCNT0, 16)), refused("TC0"));
    // TIFR0, of which SBI writes one bit.
    assert_eq!(stopped(PRTIM0, |a| _ = a.sbi(0x15, 0)), refused("TC0"));
    // Both bytes of a register of two.
    assert_eq!(stopped(PRTIM1, |a| _ = a.lds(20, timer16::TCNT1H)), refused("TC1"));
    assert_eq!(stopped(PRTIM2, |a| _ = a.lds(20, 0xB2)), refused("TC2"));
    assert_eq!(stopped(PRUSART0, |a| _ = a.lds(20, usart::UCSR0A)), refused("USART0"));
    assert_eq!(stopped(PRSPI, |a| _ = a.lds(20, spi::SPSR)), refused("SPI"));
    assert_eq!(stopped(PRTWI, |a| _ = a.lds(20, twi::TWCR)), refused("TWI"));
    assert_eq!(stopped(PRADC, |a| _ = a.lds(20, adc::ADCSRA)), refused("ADC"));
    let usb = |config: Board| {
        fault_of(config, |a| {
            set(a, PRR1, 1 << 7);
            a.lds(20, usb::USBCON);
        })
    };
    assert_eq!(usb(mega32u4()), refused("USB_DEVICE"));
    assert_eq!(usb(mega16u2()), refused("USB_DEVICE"));
}

/// Once the bit is clear again, they can be.
#[test]
fn the_registers_can_be_accessed_again_once_the_bit_is_clear() {
    let mut mcu = build(|a| {
        set(a, timer8::OCR0A, 0x5A);
        set(a, PRR0, 0xEF);
        set(a, PRR0, 0);
        a.lds(20, timer8::OCR0A);
        for register in [timer16::TCNT1L, 0xB2, usart::UCSR0A, spi::SPSR, twi::TWCR, adc::ADCSRA] {
            a.lds(21, register);
        }
        a.halt();
    });
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20], 0x5A);
}

/// A debugger sees "the current state of the peripheral", which "is frozen".
#[test]
fn a_debugger_reads_the_registers_of_a_stopped_peripheral() {
    let mut mcu = build(|a| {
        set(a, timer8::TCCR0B, 1);
        set(a, PRR0, PRTIM0);
        nops(a, 50);
        a.halt();
    });
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    // The LDI and the STS after the one that starts it.
    assert_eq!(mcu.read(u32::from(timer8::TCNT0), Size::Byte), Ok(3));
}

/// The datasheets do not say whether an interrupt that was requested as the
/// clock stopped is taken, and what clears its flag then.
#[test]
fn an_interrupt_of_a_stopped_peripheral_is_undefined() {
    let overflow = |program: fn(&mut Asm)| {
        move |a: &mut Asm| {
            set(a, timer8::TCNT0, 0xFF);
            set(a, timer8::TIMSK0, 1);
            set(a, timer8::TCCR0B, 1);
            nops(a, 4);
            set(a, PRR0, PRTIM0);
            program(a);
        }
    };
    let taken = overflow(|a| _ = a.sei().nop().nop());
    assert_eq!(fault_of(mega328p(), taken), undefined("TC0", STOPPED_INTERRUPT));
    // With interrupts disabled, it waits.
    let mut mcu = build(|a| {
        overflow(|_| {})(a);
        a.halt();
    });
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
}

/// "Module shutdown can be used in Idle mode and Active mode ... In all other
/// sleep modes, the clock is already stopped" (DS40002061B section 10.9): it
/// stays stopped in either, and after.
#[test]
fn a_stopped_timer_stays_stopped_in_sleep_and_after() {
    for sm in [0b000, 0b010] {
        let mut mcu = build(|a| {
            a.jmp(8);
            // INT0's vector, whose handler turns it off.
            a.jmp(4);
            a.out(0x1D, 1).reti().nop().nop();
            assert_eq!(a.here(), 8);
            set(a, timer8::TCCR0B, 1);
            set(a, PRR0, PRTIM0);
            set(a, exint::EIMSK, 1);
            set(a, system::SMCR, sm << 1 | 1);
            a.sei().sleep();
            nops(a, 50);
            a.halt();
        });
        // The low level of INT0 wakes the chip.
        let pd2 = mcu.pad("PD2").unwrap();
        let mut button = mcu.sim.component_build("SW1", None).on(mcu.rails);
        let button = button.driver_add(pd2, Electrical::PLACEHOLDER);
        mcu.drive(button, Drive::High);
        mcu.run(500).unwrap();
        assert!(mcu.cpu.sleeping, "SM2:0 = {sm:#b}");
        mcu.drive(button, Drive::Low);
        assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
        assert!(!mcu.cpu.sleeping);
        assert_eq!(mcu.read(u32::from(timer8::TCNT0), Size::Byte), Ok(3), "SM2:0 = {sm:#b}");
    }
}

/// The datasheets do not say what becomes of the edges on Tn meanwhile.
#[test]
fn stopping_a_timer_that_counts_tn_is_undefined() {
    let what = "stopping the clock of a timer that counts Tn (PRR, TCCRnB CSn)";
    for (tccrb, bit, name) in [(timer8::TCCR0B, PRTIM0, "TC0"), (timer16::TCCR1B, PRTIM1, "TC1")] {
        let mut mcu = build(|a| {
            set(a, tccrb, 0b111);
            set(a, PRR0, bit);
            a.halt();
        });
        for pin in ["PD4", "PD5"] {
            let net = mcu.pad(pin).unwrap();
            let mut part = mcu.sim.component_build("X2", None).on(mcu.rails);
            let driver = part.driver_add(net, Electrical::PLACEHOLDER);
            mcu.drive(driver, Drive::Low);
        }
        let fault = in_u1("ATmega328P-AU", undefined(name, what));
        assert_eq!(mcu.run(1000), Err(fault));
    }
}

/// Timer/Counter4 has the PLL's clock then, not clkI/O.
#[test]
fn stopping_timer4_while_it_runs_from_the_pll_is_unmodelled() {
    let fault = fault_of(mega32u4(), |a| {
        // PLLTM = 01 and PDIV as after a reset, then PINDIV and PLLE.
        set(a, pll::PLLFRQ, 0b0001_0100);
        set(a, pll::PLLCSR, 1 << 4 | 1 << 1);
        let poll = a.here();
        a.lds(17, pll::PLLCSR).word(0xFF10).rjmp(poll);
        set(a, timer10::TCCR4B, 1);
        set(a, PRR1, 1 << 4);
    });
    let what = "stopping the clock of Timer/Counter4 while it runs from the PLL (PRR1, PLLFRQ \
                PLLTM)";
    assert_eq!(fault, unmodelled("TC4", what));
}

/// The findings of a run of what `program` writes, and the cycles at which
/// `pin` changed.
fn frozen(
    pin: &str,
    program: impl FnOnce(&mut Asm),
) -> (Vec<(FindingKind, &'static str)>, Vec<u64>) {
    let mut mcu = build(|a| {
        program(a);
        a.halt();
    });
    // What the SPI reads.
    let miso = mcu.pad("PB4").unwrap();
    let mut part = mcu.sim.component_build("X2", None).on(mcu.rails);
    let driver = part.driver_add(miso, Electrical::PLACEHOLDER);
    mcu.drive(driver, Drive::High);
    mcu.sim.allow(FindingKind::ClockStopped);
    assert_eq!(mcu.run(2000), Ok(Stop::Halted));
    let findings = mcu.sim.findings().iter().map(|finding| (finding.kind, finding.by));
    (findings.collect(), changes(&mcu, pin))
}

/// "Resources used by the peripheral when stopping the clock will remain
/// occupied, hence the peripheral should in most cases be disabled before"
/// (DS40002061B section 10.9). A USART that sends 0x55, at 32 cycles a bit,
/// stands in the middle of a bit for the 42 cycles between the writes, holds
/// TXD, and then goes on.
#[test]
fn stopping_an_enabled_usart_is_a_finding_and_freezes_its_frame() {
    let send = |stop: u8| {
        frozen("PD1", |a| {
            set(a, usart::UBRR0L, 1);
            set(a, usart::UCSR0B, usart::TXEN);
            a.ldi(17, stop).ldi(18, 0);
            set(a, usart::UDR0, 0x55);
            nops(a, 32 * 3 + 10);
            a.sts(PRR0, 17);
            nops(a, 40);
            a.sts(PRR0, 18);
            nops(a, 32 * 10);
        })
    };
    let (none, whole) = send(0);
    let (findings, frozen) = send(PRUSART0);
    assert_eq!(none, []);
    assert_eq!(findings, [(FindingKind::ClockStopped, "an enabled USART")]);
    assert_eq!(whole.len(), frozen.len());
    let longer: Vec<u64> = whole.iter().zip(&frozen).map(|(was, is)| is - was).collect();
    let stopped = longer.iter().position(|&by| by != 0).expect("a bit is longer");
    assert!(stopped >= 3 && longer[stopped..].iter().all(|&by| by == 42), "{longer:?}");
}

/// As for the USART, with a master at 32 cycles a bit.
#[test]
fn stopping_the_spi_as_a_master_is_a_finding_and_freezes_its_byte() {
    let send = |stop: u8| {
        frozen("PB5", |a| {
            // SCK, MOSI and SS are outputs. SPR = 01 and SPE, MSTR.
            set(a, 0x24, 0b0010_1100);
            set(a, spi::SPCR, 1 << 6 | 1 << 4 | 0b01);
            a.ldi(17, stop).ldi(18, 0);
            set(a, spi::SPDR, 0x55);
            nops(a, 50);
            a.sts(PRR0, 17);
            nops(a, 40);
            a.sts(PRR0, 18);
            nops(a, 200);
        })
    };
    let (none, whole) = send(0);
    let (findings, frozen) = send(PRSPI);
    assert_eq!(none, []);
    assert_eq!(findings, [(FindingKind::ClockStopped, "an enabled SPI")]);
    assert_eq!((whole.len(), frozen.len()), (16, 16));
    let longer: Vec<u64> = whole.iter().zip(&frozen).map(|(was, is)| is - was).collect();
    let stopped = longer.iter().position(|&by| by != 0).expect("a bit is longer");
    assert!(stopped > 0 && longer[stopped..].iter().all(|&by| by == 42), "{longer:?}");
}

/// Disabled first, as the datasheets ask, neither is a finding, and nor are the
/// others.
#[test]
fn stopping_disabled_peripherals_is_no_finding() {
    let mut mcu = build(|a| {
        for register in [usart::UCSR0B, spi::SPCR, twi::TWCR, adc::ADCSRA] {
            set(a, register, 0);
        }
        set(a, PRR0, 0xEF);
        a.halt();
    });
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    assert_eq!(mcu.sim.findings(), []);
}

/// What the models do not follow without their clock: a master on the bus of a
/// slave goes on, and so do the TWI's bus and the USB's host.
#[test]
fn stopping_what_follows_a_bus_while_it_is_enabled_is_unmodelled() {
    let slave = fault_of(mega328p(), |a| {
        a.sbi(0x05, 2); // the pull-up of SS
        set(a, spi::SPCR, 1 << 6);
        set(a, PRR0, PRSPI);
    });
    let what = "stopping the clock of the SPI as a slave (PRR PRSPI, SPCR SPE, MSTR)";
    assert_eq!(slave, unmodelled("SPI", what));
    let twi = fault_of(mega328p(), |a| {
        a.sbi(0x08, 4).sbi(0x08, 5); // the pull-ups of SDA and SCL
        set(a, twi::TWCR, 1 << 2);
        set(a, PRR0, PRTWI);
    });
    let what = "stopping the clock of the TWI while it is enabled (PRR PRTWI, TWCR TWEN)";
    assert_eq!(twi, unmodelled("TWI", what));
    let usb = fault_of(mega32u4(), |a| {
        set(a, usb::USBCON, 1 << 7);
        set(a, PRR1, 1 << 7);
    });
    let what = "stopping the clock of the USB controller while it is enabled (PRR1 PRUSB, USBCON \
                USBE)";
    assert_eq!(usb, unmodelled("USB_DEVICE", what));
}

/// DS40002061B section 10.11.3: "The ADC must be disabled before shut down."
#[test]
fn shutting_down_an_enabled_adc_is_undefined() {
    for config in [mega328p(), mega168p(), mega2560()] {
        let fault = fault_of(config, |a| {
            set(a, adc::ADCSRA, 1 << 7);
            set(a, PRR0, PRADC);
        });
        let what = "shutting the ADC down while it is enabled (PRADC, ADCSRA ADEN)";
        assert_eq!(fault, undefined("ADC", what));
    }
}

/// "The analog comparator cannot use the ADC input MUX when the ADC is shut
/// down." The rest of it goes on: AIN0, on PD6, is above AIN1, on PD7.
#[test]
fn the_comparator_works_without_the_adc_but_for_its_multiplexer() {
    let fault = fault_of(mega328p(), |a| {
        set(a, adc::ADCSRB, 1 << 6);
        set(a, PRR0, PRADC);
    });
    let what = "shutting the ADC down with its multiplexer on the comparator (ACME, ACNMUX)";
    assert_eq!(fault, undefined("ADC", what));
    let aco = |above: bool| {
        let mut mcu = build(|a| {
            set(a, PRR0, PRADC);
            nops(a, 50);
            a.lds(20, comparator::ACSR).halt();
        });
        for (pin, high) in [("PD6", above), ("PD7", !above)] {
            let net = mcu.pad(pin).unwrap();
            let mut part = mcu.sim.component_build("X2", None).on(mcu.rails);
            let driver = part.driver_add(net, Electrical::PLACEHOLDER);
            mcu.drive(driver, if high { Drive::High } else { Drive::Low });
        }
        assert_eq!(mcu.run(1000), Ok(Stop::Halted));
        mcu.cpu.r[20] & 1 << 5 != 0
    };
    assert_eq!((aco(true), aco(false)), (true, false));
}
