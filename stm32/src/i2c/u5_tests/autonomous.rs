//! Tests of the triggers, of the DMA requests for control events, and of the
//! bits of I2C_CR1 that the STM32U5 adds.
//!
//! The sections and tables cited are those of RM0456 rev 7, unless they name
//! another document.

use microsim_core::sim::net::{Drive, Electrical, Element};
use microsim_core::units::Resistance;

use super::*;
use crate::comp::tests::output_set_of;
use crate::stm32u585;
use crate::trigger::tests::rtc_start;

/// EXTI_EXTICR1 and up: section 23.6.8.
const EXTICR: u32 = 0x4602_2060;
/// A byte to the expander.
const WRITE: u32 = PCF8574 | 1 << 16;

/// I2C_AUTOCR with TRIGEN and the trigger `id`.
const fn trigger(id: u32) -> u32 {
    TRIGEN | id << 16
}

/// Put EXTI's `line` on port B, or on port C from line 8 on, whose pin is an
/// input at `high`.
fn pin(b: &mut Bench, line: u32, high: bool) -> DriverId {
    let (port, gpio, name) = if line < 8 { (1, GPIOB, 'B') } else { (2, GPIOC, 'C') };
    let moder = b.peek(gpio) & !(0b11 << (2 * line));
    b.poke(gpio, moder).poke(EXTICR + 4 * (line / 4), port << (8 * (line % 4)));
    let net = b.mcu.pad(&format!("P{name}{line}")).unwrap();
    let driver = driver(b, net);
    drive(b, driver, high);
    b.wait(4);
    driver
}

fn driver(b: &mut Bench, net: NetId) -> DriverId {
    let bench = b.mcu.sim.component_add("trigger", None);
    b.mcu.sim.rails_set(bench, b.mcu.rails);
    b.mcu.sim.build(bench).driver_add(net, Electrical::PLACEHOLDER)
}

fn drive(b: &mut Bench, driver: DriverId, high: bool) {
    b.mcu.sim.drive(driver, if high { Drive::High } else { Drive::Low });
}

/// I2C1 with a byte to send at the trigger that `autocr` selects.
fn armed(b: &mut Bench, autocr: u32) {
    b.set(reg::CR2, WRITE | AUTOEND).set(reg::AUTOCR, autocr).set(reg::CR1, PE);
}

impl Bench {
    fn stops(&mut self, cycles: u64) -> String {
        let time = self.mcu.time_of_cycle(self.mcu.cycles() + cycles);
        match self.mcu.advance_to(time).unwrap_err() {
            Fault::Component {
                fault:
                    ComponentFault::Peripheral { fault: PeripheralFault::Unmodelled { what }, .. },
                ..
            } => what.into(),
            fault => panic!("{fault:?}"),
        }
    }

    fn started(&mut self) -> bool {
        self.get(reg::CR2) & START != 0
    }
}

/// Each edge that TRIGPOL selects launches the transfer that I2C_CR2 defines.
///
/// Section 65.9.12: "When a trigger is detected, a START condition is sent and
/// the transfer is launched as defined in I2C_CR2", and "0: Trigger active on
/// rising edge", "1: Trigger active on falling edge".
#[test]
fn a_trigger_launches_a_transfer() {
    for falling in [false, true] {
        let mut b = bench(&I2C1);
        let line = pin(&mut b, 5, falling);
        armed(&mut b, trigger(4) | if falling { TRIGPOL } else { 0 });
        for byte in [0x5A, 0xC3] {
            b.wait(100);
            assert!(!b.started() && b.get(reg::ISR) & BUSY == 0);
            drive(&mut b, line, !falling);
            b.wait(3);
            assert!(b.started());
            b.until(TXIS);
            b.set(reg::TXDR, byte).until(STOPF);
            b.set(reg::ICR, STOPCF).wait(100);
            assert_eq!(u32::from(port(b.mcu.nets(), &b.p)), byte);
            drive(&mut b, line, falling);
        }
        b.clean();
    }
}

/// A chip that has both `i2c` and COMP2.
fn with_comp2(i2c: &Instance) -> &'static Description {
    let found = (i2c.device)();
    if found.peripheral("USART2").is_some() { found } else { stm32u585::device() }
}

/// Each input of the multiplexer is on what the tables say.
///
/// Tables 657 and 658.
#[test]
fn trigsel_selects_the_trigger() {
    let instances = [
        (I2C1, "LPTIM2_CH1", 9),
        (I2C2, "LPTIM2_CH1", 9),
        (I2C3, "LPTIM3_CH1", 8),
        (I2C4, "LPTIM2_CH1", 9),
        (I2C5, "LPTIM2_CH1", 9),
        (I2C6, "LPTIM2_CH1", 9),
    ];
    for (i2c, lptim, exti) in instances {
        for (net, id) in [("LPTIM1_CH1", 6), (lptim, 7)] {
            let mut b = bench(&i2c);
            // The LPTIMs are off, so nothing else drives it.
            let net = b.mcu.nets().find(net).unwrap();
            let driver = driver(&mut b, net);
            drive(&mut b, driver, false);
            b.wait(2);
            armed(&mut b, trigger(id));
            drive(&mut b, driver, true);
            b.wait(3);
            assert!(b.started(), "{:#x} {id}", i2c.base);
        }
        for (number, id) in [(1, 8), (2, 9)] {
            let mut b = bench_on(with_comp2(&i2c), &i2c);
            output_set_of(&mut b.mcu, number, false);
            armed(&mut b, trigger(id));
            output_set_of(&mut b.mcu, number, true);
            b.wait(3);
            assert!(b.started(), "{:#x} COMP{number}", i2c.base);
        }
        for (id, before, after) in [(10, 100, 1_100), (11, 1, 3)] {
            let mut b = bench(&i2c);
            rtc_start(&mut b.mcu);
            armed(&mut b, trigger(id));
            let start = b.mcu.sim.now();
            assert_eq!(b.mcu.advance_to(start + Time::from_ms(before)), Ok(Stop::Deadline));
            assert_eq!(b.get(reg::ISR) & BUSY, 0, "{:#x} {id}", i2c.base);
            assert_eq!(b.mcu.advance_to(start + Time::from_ms(after)), Ok(Stop::Deadline));
            assert_eq!(b.get(reg::ISR) & BUSY, BUSY, "{:#x} {id}", i2c.base);
        }
        for (id, line) in [(4, 5), (5, exti)] {
            let mut b = bench(&i2c);
            let line = pin(&mut b, line, false);
            armed(&mut b, trigger(id));
            drive(&mut b, line, true);
            b.wait(3);
            assert!(b.started(), "{:#x} {id}", i2c.base);
        }
    }
}

/// The transfer complete event of a channel launches a transfer.
///
/// Tables 657 and 658: triggers 0 to 3 are `gpdma1_ch0_tc` to `gpdma1_ch3_tc`,
/// and I2C3's `lpdma1_ch0_tc` to `lpdma1_ch3_tc`.
#[test]
fn a_dma_channel_launches_a_transfer_as_it_completes() {
    for (i2c, base, memory) in
        [(I2C1, GPDMA1, 0x2000_1000), (I2C2, GPDMA1, 0x2000_1000), (I2C3, LPDMA1, 0x2800_0000)]
    {
        for id in 0..4 {
            let mut b = bench(&i2c);
            b.or(AHB1ENR, 1 << 0).or(AHB3ENR, 1 << 9);
            armed(&mut b, trigger(id));
            for (x, started) in [((id + 1) % 4, false), (id, true)] {
                let base = base + dma_reg::STRIDE * x;
                b.channel(base, 0, dma::SWREQ, memory, memory + 0x100);
                b.wait(60);
                assert_eq!(b.get(reg::ISR) & BUSY != 0, started, "{:#x} {id} {x}", i2c.base);
            }
        }
    }
}

/// PE protects TRIGSEL and TRIGPOL, and TRIGEN can change. A trigger without
/// PE or TRIGEN launches nothing.
///
/// Section 65.4.16, "Clear the TRIGEN bit of the I2C_AUTOCR register", in the
/// steps to take the control back.
#[test]
fn a_trigger_needs_pe_and_trigen() {
    let mut b = bench(&I2C1);
    let line = pin(&mut b, 5, false);
    armed(&mut b, 4 << 16);
    let autocr = I2C1.base + reg::AUTOCR;
    let kept = "changing TRIGPOL or TRIGSEL of I2C_AUTOCR while PE is set";
    for value in [0, 4 << 16 | TRIGPOL] {
        assert_eq!(b.refused(autocr, value), kept);
    }
    let toggle = |b: &mut Bench| {
        drive(b, line, true);
        b.wait(10);
        let started = b.started();
        drive(b, line, false);
        b.wait(10);
        started
    };
    assert!(!toggle(&mut b), "TRIGEN is clear");
    b.set(reg::AUTOCR, trigger(4)).set(reg::CR1, 0);
    assert_eq!(b.get(reg::AUTOCR), trigger(4));
    assert!(!toggle(&mut b), "PE is clear");
    b.set(reg::CR1, PE).wait(10);
    assert!(!b.started(), "the edge came before PE");
    b.set(reg::AUTOCR, 4 << 16);
    assert!(!toggle(&mut b), "TRIGEN is clear again");
    b.set(reg::AUTOCR, trigger(4));
    assert!(toggle(&mut b));
}

/// A trigger during a transfer is refused, as are those that have no model.
#[test]
fn what_no_trigger_can_do_is_refused() {
    let mut b = bench(&I2C1);
    let line = pin(&mut b, 5, false);
    armed(&mut b, trigger(4));
    drive(&mut b, line, true);
    b.until(TXIS);
    drive(&mut b, line, false);
    b.wait(10);
    drive(&mut b, line, true);
    b.wait(10).set(reg::TXDR, 0);
    let busy = "a trigger of an I2C while a transfer is under way (I2C_AUTOCR TRIGEN)";
    assert_eq!(b.stops(1000), busy);
    for id in [9, 12, 13, 14, 15] {
        let mut b = bench(&I2C1);
        b.set(reg::AUTOCR, trigger(id));
        let what = "a trigger that is reserved or has no model (TRIGSEL)";
        assert_eq!(b.refused(I2C1.base + reg::CR1, PE), what, "{id}");
    }
}

/// While the I2C waits for a trigger, its line keeps its pin and RCC may not
/// stop its clock, for which section 65.4.16 has it ask at the trigger. Then a
/// reset by RCC lets go of both.
#[test]
fn an_i2c_that_waits_for_its_trigger_keeps_its_line_and_its_clock() {
    let mut b = bench(&I2C1);
    pin(&mut b, 5, false);
    armed(&mut b, trigger(4));
    let kept = "changing EXTI_EXTICRx for a line that triggers a DMA or another peripheral";
    assert_eq!(b.refused(EXTICR + 4, 0), kept);
    let enr = b.peek(APB1ENR1);
    let clock = "stopping the clock of an I2C that waits for its trigger";
    assert_eq!(b.refused(APB1ENR1, enr & !I2C1.enable.1), clock);
    let rstr = APB1ENR1 - 0x28;
    b.poke(rstr, 1 << 21).poke(rstr, 0).poke(EXTICR + 4, 0).poke(APB1ENR1, enr & !I2C1.enable.1);
}

// ---- control events ----

/// TC with TCDMAEN requests a write of I2C_CR2, whose START and STOP together
/// send a STOP and then a START, and whose START alone a repeated START. TCR
/// with TCRDMAEN requests the number of bytes to go on with.
///
/// Section 65.7.3. Tables 137 and 148: 14, 17, 20, 23, 117 and 120 are
/// `i2c1_evc_dma` to `i2c6_evc_dma` of the GPDMA, and 6 `i2c3_evc_dma` of the
/// LPDMA.
#[test]
fn the_dma_writes_the_next_command_at_a_control_event() {
    let cases = [
        (I2C1, GPDMA1, 14, 0x2000_1000),
        (I2C2, GPDMA1, 17, 0x2000_1000),
        (I2C3, GPDMA1, 20, 0x2000_1000),
        (I2C4, GPDMA1, 23, 0x2000_1000),
        (I2C5, GPDMA1, 117, 0x2000_1000),
        (I2C6, GPDMA1, 120, 0x2000_1000),
        (I2C3, LPDMA1, 6, 0x2800_0000),
    ];
    for (i2c, base, request, memory) in cases {
        // The first command, what the DMA writes, whether it sends a STOP, and
        // whether an address follows.
        for (first, next, stops, addressed) in [
            (WRITE, WRITE | START | STOP | AUTOEND, true, true),
            (WRITE, WRITE | START | AUTOEND, false, true),
            (WRITE | RELOAD, WRITE | AUTOEND, false, false),
        ] {
            let mut b = bench(&i2c);
            b.or(AHB1ENR, 1 << 0).or(AHB3ENR, 1 << 9).poke(memory, next);
            let request = request | if base == GPDMA1 { dma::DREQ } else { 0 };
            b.poke(base + dma_reg::TR1, 0x0002_0002).poke(base + dma_reg::TR2, request);
            b.poke(base + dma_reg::SAR, memory).poke(base + dma_reg::DAR, i2c.base + reg::CR2);
            b.poke(base + dma_reg::BR1, 4).poke(base + dma_reg::CR, dma::EN);
            let enable = if first & RELOAD != 0 { TCRDMAEN } else { TCDMAEN };
            b.set(reg::AUTOCR, enable).set(reg::CR1, PE);
            b.set(reg::CR2, first | START).until(TXIS);
            let sent = scl_falls(&b);
            b.set(reg::TXDR, 0x0F);
            b.wait(100).until(TXIS);
            assert_eq!(b.get(reg::ISR) & STOPF != 0, stops, "{next:#x}");
            assert_eq!(port(b.mcu.nets(), &b.p), 0x0F);
            // A START, and nine clocks for the byte and for the address.
            let falls = 9 + if addressed { 10 } else { 0 };
            assert_eq!(scl_falls(&b) - sent, falls, "{next:#x}");
            b.set(reg::ICR, STOPCF).set(reg::TXDR, 0xF0).until(STOPF);
            b.wait(100);
            assert_eq!(port(b.mcu.nets(), &b.p), 0xF0);
            assert_ne!(b.peek(base + dma_reg::SR) & dma::TCF, 0);
            b.clean();
        }
    }
}

/// How often SCL has fallen.
fn scl_falls(b: &Bench) -> usize {
    b.mcu.nets().history(b.scl).iter().filter(|edge| edge.1 == Level::Low).count()
}

/// Without the enable of its event, TC or TCR request nothing, and START with
/// STOP is refused but after TC.
#[test]
fn a_control_event_needs_its_enable() {
    for (first, enable, flag) in [(WRITE, TCRDMAEN, TC), (WRITE | RELOAD, TCDMAEN, TCR)] {
        let mut b = bench(&I2C1);
        b.set(reg::AUTOCR, enable).set(reg::CR1, PE).set(reg::CR2, first | START).until(TXIS);
        let both = "setting START and STOP together";
        if flag == TCR {
            assert_eq!(b.refused(I2C1.base + reg::CR2, first | START | STOP), both);
            continue;
        }
        b.set(reg::TXDR, 0).until(flag);
        let net = b.mcu.nets().find("I2C1_EVC_DMA").unwrap();
        b.wait(10);
        assert_eq!(b.mcu.nets().level(net), Level::Low);
        b.set(reg::AUTOCR, TCDMAEN | TCRDMAEN).wait(2);
        assert_eq!(b.mcu.nets().level(net), Level::High);
    }
    let mut b = bench(&I2C1);
    b.set(reg::AUTOCR, TCDMAEN).set(reg::CR1, PE).set(reg::CR2, WRITE | RELOAD | START);
    b.until(TXIS);
    b.set(reg::TXDR, 0).until(TCR);
    let net = b.mcu.nets().find("I2C1_EVC_DMA").unwrap();
    b.wait(10);
    assert_eq!(b.mcu.nets().level(net), Level::Low);
}

// ---- I2C_CR1 ----

/// FMP has the pins that are the I2C's drive low through 20 ohms, and not 50.
///
/// Section 65.9.1. DS14216 rev 5 table 96: VOLFM+ is 0.4 V with 20 mA from 2.7
/// V, where a standard output has 0.4 V with 8 mA.
#[test]
fn fmp_has_the_i2cs_pins_drive_in_fast_mode_plus() {
    for i2c in ALL {
        let mut b = bench(&i2c);
        let rails = b.mcu.rails;
        let resistance = Resistance::from_ohms(1_000);
        let mut r1 = b.mcu.sim.component_build("R1", None).on(rails);
        r1.element_add(Element::Resistor { ends: [b.scl, rails.vcc], resistance });
        b.set(reg::CR1, PE).set(reg::CR2, WRITE | START).until(TXIS);
        for (fmp, ohms) in [(0, 50.0), (FMP, 20.0), (0, 50.0)] {
            b.set(reg::CR1, PE | fmp).wait(4);
            let above = |net| b.mcu.sim.voltage(net, rails.gnd).unwrap();
            let (at, vdd) = (above(b.scl), above(rails.vcc));
            let found = 1_000.0 * at / (vdd - at);
            // The board has a weak pull-up too.
            assert!((ohms..1.05 * ohms).contains(&found), "{:#x}: {found}", i2c.base);
        }
    }
}

/// A controller on the bus of I2C1 that the test drives, with SCL low and high
/// for 40 cycles each.
struct Controller {
    scl: DriverId,
    sda: DriverId,
}

impl Controller {
    fn line(b: &mut Bench, line: DriverId, high: bool) {
        b.mcu.sim.drive(line, if high { Drive::HighZ } else { Drive::Low });
        b.wait(20);
    }

    /// One clock from SCL low, with SDA at `bit`. Returns whether SDA was high,
    /// or None if the target holds SCL low.
    fn clock(&self, b: &mut Bench, bit: bool) -> Option<bool> {
        Self::line(b, self.sda, bit);
        Self::line(b, self.scl, true);
        if b.mcu.nets().level(b.scl) != Level::High {
            return None;
        }
        b.wait(20);
        let sda = b.mcu.pad("PB7").unwrap();
        let read = b.mcu.nets().level(sda) == Level::High;
        Self::line(b, self.scl, false);
        Some(read)
    }

    /// Send `byte` from SCL low, but for the ninth clock.
    fn send(&self, b: &mut Bench, byte: u8) {
        for index in (0..8).rev() {
            assert!(self.clock(b, byte >> index & 1 != 0).is_some());
        }
    }
}

/// With ADDRACLR a target acknowledges its address without ADDRCF, and with
/// STOPFACLR a STOP leaves STOPF clear.
///
/// Section 65.9.1: "ADDR flag remains cleared by hardware" and "STOPF flag
/// remains cleared by hardware".
#[test]
fn addraclr_and_stopfaclr_keep_the_targets_flags_clear() {
    for (cr1, held, stopf) in
        [(0, true, STOPF), (ADDRACLR, false, STOPF), (ADDRACLR | STOPFACLR, false, 0)]
    {
        let mut b = bench(&I2C1);
        b.set(reg::OAR1, OA_EN | 0x42 << 1).set(reg::CR1, PE | cr1);
        let [scl, sda] = ["PB6", "PB7"].map(|pad| {
            let net = b.mcu.pad(pad).unwrap();
            driver(&mut b, net)
        });
        let c = Controller { scl, sda };
        b.wait(20);
        Controller::line(&mut b, sda, false);
        Controller::line(&mut b, scl, false);
        c.send(&mut b, 0x42 << 1);
        assert_eq!(b.get(reg::ISR) & (ADDR | ADDCODE), u32::from(held) << 3 | 0x42 << 17);
        if held {
            assert_eq!(c.clock(&mut b, true), None);
            // Setting ADDRACLR clears it too.
            b.set(reg::CR1, PE | ADDRACLR).wait(40);
            assert_eq!(b.mcu.nets().level(b.scl), Level::High);
            Controller::line(&mut b, scl, false);
        } else {
            assert_eq!(c.clock(&mut b, true), Some(false), "an ACK");
        }
        c.send(&mut b, 0x96);
        assert_eq!(c.clock(&mut b, true), Some(false), "an ACK");
        Controller::line(&mut b, sda, false);
        Controller::line(&mut b, scl, true);
        Controller::line(&mut b, sda, true);
        assert_eq!(b.get(reg::ISR) & (ADDR | STOPF | RXNE | BUSY), stopf | RXNE);
        assert_eq!(b.get(reg::RXDR), 0x96);
        b.set(reg::CR1, PE | STOPFACLR);
        assert_eq!(b.get(reg::ISR) & STOPF, 0);
        b.clean();
    }
}

/// STOPFACLR keeps STOPF clear in a controller too.
#[test]
fn stopfaclr_keeps_the_controllers_stopf_clear() {
    let mut b = bench(&I2C1);
    b.set(reg::CR1, PE | STOPFACLR).set(reg::TXDR, 0x5A);
    b.set(reg::CR2, WRITE | AUTOEND | START).wait(2000);
    assert_eq!(b.get(reg::ISR), TXE);
    assert_eq!(port(b.mcu.nets(), &b.p), 0x5A);
}
