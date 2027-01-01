//! Tests of the triggers that set CSTART, with SPI1 and SPI3 as controllers.
//!
//! The sections and tables cited are those of RM0456 rev 7. PB4 is on
//! EXTI's line 4, and PC8 and PC9 on lines 8 and 9.

use super::dma::{DESTINATION, GPDMA1, Item, LP_DESTINATION, LP_SOURCE, LPDMA1, SOURCE};
use super::*;
use crate::comp::tests::output_set_of;
use crate::dma::u5 as dma;
use crate::stm32u585;
use crate::trigger::tests::rtc_start;

const AHB3ENR: u32 = 0x4602_0C94;
const GPIOB: u32 = 0x4202_0400;
/// EXTI_EXTICR1 and up: section 23.6.8.
const EXTICR: u32 = 0x4602_2060;

/// SPI_AUTOCR with TRIGEN and the trigger `id`.
const fn trigger(id: u32) -> u32 {
    TRIGEN | id << 16
}

/// SPI1 with a frame to send at the trigger that `autocr` selects.
fn armed(b: &mut Bench, autocr: u32) {
    b.configure(BYTES, CONTROLLER, 1).set(reg::AUTOCR, autocr).enable(0).send(Size::Byte, 0xA5);
}

/// Put EXTI's `line` on port B, or on port C from line 8 on, whose pin is an
/// input at `high`.
fn pin(b: &mut Bench, line: u32, high: bool) -> DriverId {
    let (port, name) = if line < 8 { (1, 'B') } else { (2, 'C') };
    let gpio = GPIOA + 0x400 * port;
    b.or(AHB2ENR1, 1 << port);
    let moder = b.peek(gpio) & !(0b11 << (2 * line));
    // Without the pull-up that PB4 has after a reset.
    b.poke(gpio, moder).poke(gpio + 0x0C, 0);
    b.poke(EXTICR + 4 * (line / 4), port << (8 * (line % 4)));
    let net = b.mcu.pad(&format!("P{name}{line}")).unwrap();
    let driver = b.driver(net);
    b.mcu.sim.drive(driver, if high { Drive::High } else { Drive::Low });
    b.wait(4);
    driver
}

/// The edge that TRIGPOL selects sets CSTART, and the transfer goes on until
/// EOT, which clears it.
///
/// Section 68.4.15: "The CSTART bit can be written either by software or by
/// hardware when a synchronous trigger is detected". Section 68.8.8: "0:
/// trigger is active on raising edge", "1: trigger is active on falling edge".
#[test]
fn a_trigger_starts_a_transfer() {
    for falling in [false, true] {
        let mut b = bench();
        let line = pin(&mut b, 4, !falling);
        armed(&mut b, trigger(4) | if falling { TRIGPOL } else { 0 });
        let from = b.now();
        b.wait(10).mcu.sim.drive(line, if falling { Drive::High } else { Drive::Low });
        b.wait(100);
        assert_eq!(b.edges(b.sck, from), [], "the other edge does nothing");
        assert_eq!(b.get(reg::CR1), SSI | SPE);
        let edge = b.now() + 10;
        b.drive_at(line, !falling, edge);
        b.at(edge + 2);
        assert_eq!(b.get(reg::CR1), SSI | SPE | CSTART);
        let end = b.until(EOT);
        assert_eq!(b.get(reg::CR1), SSI | SPE);
        assert_eq!(b.receive(Size::Byte), 0xA5);
        let sck = b.edges(b.sck, from);
        assert_eq!(sck.len(), 15, "the last edge follows EOT");
        assert!((edge..=edge + 6).contains(&(sck[0].0 - HALF)), "{edge} {sck:?}");
        assert!(end > edge + 15 * HALF);
        b.clean();
    }
}

/// A trigger before the data starts the transfer, which waits for them.
///
/// Section 68.4.15: "In the case of master transmitter, the TxFIFO must be
/// filled by data, too."
#[test]
fn a_triggered_transfer_waits_for_its_data() {
    let mut b = bench();
    let line = pin(&mut b, 4, false);
    b.configure(BYTES, CONTROLLER, 1).set(reg::AUTOCR, trigger(4)).enable(0);
    b.mcu.sim.drive(line, Drive::High);
    b.wait(50);
    assert_eq!(b.get(reg::CR1), SSI | SPE | CSTART);
    assert_eq!(b.level(b.sck), Level::Low);
    b.send(Size::Byte, 0x3C).until(EOT);
    assert_eq!(b.receive(Size::Byte), 0x3C);
}

/// Each input of the multiplexer is on what the tables say.
///
/// Tables 699 and 700.
#[test]
fn trigsel_selects_the_trigger() {
    for (spi, lptim) in [(SPI1, "LPTIM2_CH1"), (SPI3, "LPTIM3_CH1")] {
        for (net, id) in [("LPTIM1_CH1", 6), (lptim, 7)] {
            let mut b = bench();
            b.spi = spi;
            b.or(APB3ENR, 1 << 5);
            let net = b.mcu.nets().find(net).unwrap();
            // The LPTIMs are off, so nothing else drives it.
            let driver = b.driver(net);
            b.mcu.sim.drive(driver, Drive::Low);
            b.wait(2).configure(BYTES, CONTROLLER, 1).set(reg::AUTOCR, trigger(id)).enable(0);
            b.mcu.sim.drive(driver, Drive::High);
            b.wait(3);
            assert_eq!(b.get(reg::CR1), SSI | SPE | CSTART, "{spi:#x} {id}");
        }
        for (number, id) in [(1, 8), (2, 9)] {
            let mut b = looped(asleep_on(stm32u585::device()));
            b.spi = spi;
            b.or(APB3ENR, 1 << 5);
            output_set_of(&mut b.mcu, number, false);
            b.wait(2).configure(BYTES, CONTROLLER, 1).set(reg::AUTOCR, trigger(id)).enable(0);
            output_set_of(&mut b.mcu, number, true);
            b.wait(3);
            assert_eq!(b.get(reg::CR1), SSI | SPE | CSTART, "{spi:#x} COMP{number}");
        }
        for (id, before, after) in [(10, 100, 1_100), (11, 1, 3)] {
            let mut b = bench();
            b.spi = spi;
            rtc_start(&mut b.mcu);
            b.configure(BYTES, CONTROLLER, 1).set(reg::AUTOCR, trigger(id)).enable(0);
            pass(&mut b.mcu, Time::from_ms(before));
            assert_eq!(b.get(reg::CR1), SSI | SPE, "{spi:#x} {id}");
            pass(&mut b.mcu, Time::from_ms(after - before));
            assert_eq!(b.get(reg::CR1), SSI | SPE | CSTART, "{spi:#x} {id}");
        }
        for (id, line) in [(4, 4), (5, if spi == SPI1 { 9 } else { 8 })] {
            let mut b = bench();
            b.spi = spi;
            let driver = pin(&mut b, line, false);
            b.configure(BYTES, CONTROLLER, 1).set(reg::AUTOCR, trigger(id)).enable(0);
            b.mcu.sim.drive(driver, Drive::High);
            b.wait(5);
            assert_eq!(b.get(reg::CR1), SSI | SPE | CSTART, "{spi:#x} {id}");
        }
    }
}

/// The transfer complete event of a channel starts SPI1 or SPI3.
///
/// Tables 699 and 700: triggers 0 to 3 are `gpdma1_ch0_tc` to `gpdma1_ch3_tc`,
/// and SPI3's `lpdma1_ch0_tc` to `lpdma1_ch3_tc`.
#[test]
fn a_dma_channel_starts_a_transfer_as_it_completes() {
    let dmas = [(SPI1, GPDMA1, SOURCE, DESTINATION), (SPI3, LPDMA1, LP_SOURCE, LP_DESTINATION)];
    for (spi, dma, from, to) in dmas {
        for id in 0..4 {
            let mut b = bench();
            b.spi = spi;
            b.or(AHB1ENR, 1).or(AHB3ENR, 1 << 9 | 1 << 31);
            b.configure(BYTES, CONTROLLER, 1).set(reg::AUTOCR, trigger(id)).enable(0);
            let item = Item { tr1: 0x000A_000A, request: dma::SWREQ, from, to, bytes: 4 };
            b.channel(dma, (id + 1) % 4, &item);
            b.wait(100);
            assert_eq!(b.get(reg::CR1), SSI | SPE, "another channel's");
            b.channel(dma, id, &item);
            b.wait(100);
            assert_eq!(b.get(reg::CR1), SSI | SPE | CSTART, "{spi:#x} {id}");
        }
    }
}

/// SPE protects TRIGPOL and TRIGSEL, and TRIGEN can change without a trigger's
/// edge.
///
/// Section 68.8.8.
#[test]
fn trigen_may_change_while_spe_is_set() {
    let mut b = bench();
    let line = pin(&mut b, 4, false);
    armed(&mut b, 4 << 16);
    b.set(reg::AUTOCR, TRIGPOL | 5 << 16);
    assert_eq!(b.get(reg::AUTOCR), 4 << 16);
    b.mcu.sim.drive(line, Drive::High);
    b.wait(20);
    assert_eq!(b.get(reg::CR1), SSI | SPE, "TRIGEN is clear");
    b.set(reg::AUTOCR, trigger(4)).wait(20);
    assert_eq!(b.get(reg::CR1), SSI | SPE, "the edge came before TRIGEN");
    b.set(reg::AUTOCR, 0);
    assert_eq!(b.get(reg::AUTOCR), 4 << 16);
    b.mcu.sim.drive(line, Drive::Low);
    b.wait(20).mcu.sim.drive(line, Drive::High);
    b.wait(20);
    assert_eq!(b.get(reg::CR1), SSI | SPE);
}

/// A trigger with SPE clear sets no CSTART, which SPI_CR1 has "if SPI is
/// enabled only" (section 68.8.1).
#[test]
fn a_trigger_needs_spe() {
    let mut b = bench();
    let line = pin(&mut b, 4, false);
    armed(&mut b, trigger(4));
    b.disable().mcu.sim.drive(line, Drive::High);
    b.wait(20);
    assert_eq!(b.get(reg::CR1), SSI);
    b.enable(0).wait(20);
    assert_eq!(b.get(reg::CR1), SSI | SPE);
    // A mode fault clears SPE too.
    b.mcu.sim.drive(line, Drive::Low);
    b.wait(20).set(reg::CR1, SPE);
    assert!(b.has(MODF));
    b.mcu.sim.drive(line, Drive::High);
    b.wait(20);
    assert_eq!(b.get(reg::CR1), 0);
}

/// A trigger during a transfer does nothing, and one after it needs SPE cleared
/// and set, as software's CSTART does.
#[test]
fn a_trigger_after_a_transfer_is_refused() {
    let again = "setting an SPI's CSTART after a transfer without clearing SUSP and SPE";
    for suspend in [false, true] {
        let mut b = bench();
        let line = pin(&mut b, 4, false);
        armed(&mut b, trigger(4));
        b.mcu.sim.drive(line, Drive::High);
        b.wait(20).mcu.sim.drive(line, Drive::Low);
        b.wait(20).mcu.sim.drive(line, Drive::High);
        if suspend {
            let cr1 = b.get(reg::CR1);
            b.wait(5).set(reg::CR1, cr1 | CSUSP);
        }
        b.until(EOT | SUSP);
        b.wait(20).mcu.sim.drive(line, Drive::Low);
        b.wait(20);
        b.mcu.sim.drive(line, Drive::High);
        let until = b.now() + 20;
        assert_eq!(what(b.stops(until)), again);
        let mut b = bench();
        let line = pin(&mut b, 4, false);
        armed(&mut b, trigger(4));
        for data in [0xA5, 0x3C] {
            b.mcu.sim.drive(line, Drive::High);
            b.until(EOT);
            assert_eq!(b.receive(Size::Byte), data);
            b.wait(20).mcu.sim.drive(line, Drive::Low);
            b.wait(20).set(reg::IFCR, EOT | TXTF).disable().enable(0).send(Size::Byte, 0x3C);
        }
    }
}

/// While the SPI waits for a line's pin, EXTI_EXTICRx keeps that. A pin that
/// floats is a finding, and one in analog mode gives no trigger.
#[test]
fn a_line_keeps_its_pin_while_the_spi_waits_for_it() {
    let mut b = bench();
    let line = pin(&mut b, 4, false);
    armed(&mut b, trigger(4));
    b.poke(EXTICR + 4, 1 | 1 << 8);
    let kept = "changing EXTI_EXTICRx for a line that triggers a DMA or another peripheral";
    assert_eq!(what(b.mcu.write(EXTICR + 4, Size::Word, 0).unwrap_err()), kept);
    b.disable().poke(EXTICR + 4, 0).poke(EXTICR + 4, 1).enable(0);
    // A reset by RCC lets go of the line too: section 11.8.21.
    b.or(0x4602_0C7C, SPI1EN).poke(EXTICR + 4, 0).poke(EXTICR + 4, 1).poke(0x4602_0C7C, 0);
    armed(&mut b, trigger(4));
    b.mcu.sim.drive(line, Drive::HighZ);
    let until = b.now() + 20;
    let (kind, by) = finding(b.stops(until));
    assert_eq!((kind, by.as_str()), (FindingKind::FloatingInput, "an SPI's trigger"));

    let mut b = bench();
    let line = pin(&mut b, 4, false);
    armed(&mut b, trigger(4));
    b.or(GPIOB, 0b11 << 8).mcu.sim.drive(line, Drive::High);
    let until = b.now() + 20;
    let analog = "a trigger on an EXTI line whose pin is in analog mode or not a GPIO";
    assert_eq!(what(b.stops(until)), analog);
}

/// The STM32U545 has no COMP2, the reserved triggers have no model, and a
/// target has no CSTART: section 68.8.1 calls it the "master transfer start".
#[test]
fn what_no_trigger_can_do_is_refused() {
    let mut b = bench();
    b.configure(BYTES, CONTROLLER, 1);
    for id in [9, 12, 13, 14, 15] {
        b.disable().set(reg::AUTOCR, trigger(id));
        let what = b.refused(reg::CR1, SSI | SPE);
        assert_eq!(what, "a trigger that is reserved or has no model (TRIGSEL)", "{id}");
    }
    b.disable().set(reg::CFG2, SSM).set(reg::AUTOCR, trigger(6));
    let what_target = "the trigger of an SPI target (SPI_AUTOCR TRIGEN)";
    assert_eq!(b.refused(reg::CR1, SSI | SPE), what_target);
}

/// The model of the SPI does not ask for its clock at a trigger, so its clock
/// has to stay while it waits for one, and may stop once it is over.
///
/// Section 68.4.15.
#[test]
fn the_clock_stays_while_the_spi_waits_for_its_trigger() {
    let mut b = bench();
    let line = pin(&mut b, 4, false);
    armed(&mut b, trigger(4));
    b.mcu.sim.drive(line, Drive::High);
    b.until(EOT);
    b.wait(20);
    let enr = b.peek(APB2ENR);
    b.poke(APB2ENR, enr & !SPI1EN).poke(APB2ENR, enr).wait(4);
    b.disable().enable(0);
    let what_clock = "stopping the clock of an SPI that waits for its trigger";
    assert_eq!(what(b.mcu.write(APB2ENR, Size::Word, enr & !SPI1EN).unwrap_err()), what_clock);
}
