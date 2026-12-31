//! Tests of the operating modes: RM0456 rev 7 sections 70.3.4, 70.4.4 and
//! 70.4.6.

use super::*;
use crate::rcc::u5::PLL2ON;
use crate::rcc::u5::hse_tests::range_set;
use crate::rcc::u5::pll::{FROM_MSIS, PEN, QEN};

/// In bus monitoring mode, "the FDCAN is able to receive valid data frames",
/// but "sends only recessive bits", and FDCAN_TXBRP "is held in reset state".
#[test]
fn bus_monitoring_only_listens() {
    let mut b = bench();
    b.set(reg::CCCR, INIT | CCE | MON).start(MON).send(std(1, &[])).pass(90);
    let from = Time::from_us(0);
    let quiet = b.edges(from).len();
    b.set(reg::TXBAR, 1);
    assert_eq!(b.get(reg::TXBRP), 0);
    b.pass(400);
    // Nobody acknowledges the frame, so that it comes again and again.
    let station = b.station.clone();
    let is_unheard = |(_, event): &(_, _)| {
        matches!(event, Event::Error { kind: ErrorKind::Acknowledgement, .. })
    };
    assert!(station.lock().unwrap().events.iter().any(is_unheard));
    assert_eq!(b.edges(from).len(), quiet);
    // An error does not make it drive the bus either.
    b.hold(14).pass(100);
    assert_eq!(b.edges(from).len(), quiet);
}

/// A request from before does not outlive the mode.
#[test]
fn bus_monitoring_drops_the_requests() {
    let mut b = bench();
    b.set(reg::CCCR, INIT | CCE | MON | TEST)
        .set(reg::TEST, LBCK)
        .set(reg::CCCR, INIT | MON | TEST);
    b.set(reg::TXBAR, 1).set(reg::CCCR, MON);
    assert_eq!((b.get(reg::TXBRP), b.get(reg::TEST)), (0, RX));
}

/// Restricted operation: it gives "acknowledge to valid frames", but in "case
/// of an error condition", "it does not send dominant bits. Instead, it waits
/// for the occurrence of a bus-idle condition". The counters are "frozen while
/// the error logging" is active.
#[test]
fn restricted_operation_acknowledges_and_signals_no_errors() {
    let mut b = bench();
    b.set(reg::CCCR, INIT | CCE | ASM).start(ASM).send(std(1, &[7])).pass(200);
    assert_eq!(b.get(reg::RXF0S) & 0xF, 1);
    assert!(b.station.lock().unwrap().queue.is_empty());
    let from = b.mcu.now();
    b.hold(14).pass(14);
    assert_eq!((b.get(reg::PSR) & 0x1F, b.get(reg::ECR)), (1, 1 << 16));
    b.pass(100);
    assert_eq!(b.edges(from), []);
    // It takes the next frame, and another mode once ASM is cleared.
    b.send(std(2, &[])).pass(200);
    assert_eq!(b.get(reg::RXF0S) & 0xF, 2);
    b.fill(0, &std(3, &[]), 0).set(reg::CCCR, 0).set(reg::TXBAR, 1).pass(200);
    assert_eq!(b.received(), [std(3, &[])]);

    // Section 70.3.4 has the node not send frames, and 70.4.6 has it "able to
    // transmit and receive data and remote frames".
    let mut b = bench();
    b.set(reg::CCCR, INIT | CCE | ASM).start(ASM).set(reg::TXBAR, 1);
    let sent = what(b.stops(10));
    assert_eq!(sent, "a transmission of an FDCAN in restricted operation mode");
    // "The restricted operation mode must not be combined with the loop-back
    // mode".
    let mut b = bench();
    b.set(reg::CCCR, INIT | CCE | ASM | TEST).set(reg::TEST, LBCK);
    let combined = "an FDCAN in restricted operation mode and a loop-back mode";
    assert_eq!(b.refused(reg::CCCR, ASM | TEST), combined);
}

/// Table 720 and figure 886: "In loop-back mode, the FDCAN treats its own
/// transmitted messages as received messages". External loop-back drives the
/// pin and ignores the bus, internal loop-back does not drive it.
#[test]
fn loop_back_receives_what_it_sends() {
    for (mode, is_driven) in [(0, true), (MON, false)] {
        let mut b = bench();
        // Nobody acknowledges, and another drives the bus.
        b.station.lock().unwrap().mode.silent = true;
        b.set(reg::CCCR, INIT | CCE | TEST | mode).set(reg::TEST, LBCK);
        assert_eq!(b.get(reg::TEST), LBCK | RX);
        b.fill(0, &std(0x123, &[0xA5]), EFC).start(TEST | mode).set(reg::TXBAR, 1);
        let from = b.mcu.now();
        b.pass(20).hold(20).pass(180);
        assert_eq!(b.element(FIFO_0, 0)[..3], [0x123 << 18, 1 << 31 | 1 << 16, 0xA5]);
        assert_eq!((b.get(reg::RXF0S) & 0xF, b.get(reg::TXBTO)), (1, 1));
        assert_eq!((b.get(reg::TXEFS) & 0xF, b.get(reg::ECR)), (1, 0));
        assert_eq!(!b.edges(from).is_empty(), is_driven);
        // A frame of another node is not heard.
        b.send(std(1, &[])).pass(100);
        assert_eq!(b.get(reg::RXF0S) & 0xF, 1);
    }
}

/// Section 70.4.4: "Write access to this register is enabled by setting the
/// TEST bit", and its "functions are set to their reset values when this bit is
/// cleared". RX is "the actual value of FDCANx_RX".
#[test]
fn the_test_register_needs_test() {
    let mut b = bench();
    b.set(reg::TEST, LBCK);
    assert_eq!(b.get(reg::TEST), RX);
    b.set(reg::CCCR, INIT | CCE | TEST).set(reg::TEST, LBCK);
    assert_eq!(b.get(reg::TEST), LBCK | RX);
    b.set(reg::CCCR, INIT);
    assert_eq!(b.get(reg::TEST), RX);
    b.hold(10).pass(2);
    assert_eq!(b.get(reg::TEST), 0);

    let mut b = bench();
    b.set(reg::CCCR, INIT | CCE | TEST);
    assert!(b.refused(reg::TEST, 0b01 << 5).contains("the sample point"));
    let mut b = bench();
    b.set(reg::CCCR, INIT | CCE | TEST).start(TEST);
    assert!(b.refused(reg::TEST, LBCK).contains("a change of the loop-back mode"));
    let mut b = bench();
    b.set(reg::CCCR, INIT | CCE | TEST).set(reg::TEST, LBCK).start(TEST);
    assert!(b.refused(reg::CCCR, 0).contains("a change of the loop-back mode"));
}

/// Section 70.4.4: "10: Dominant (0) level at pin FDCANx_TX", "11: Recessive
/// (1)", and at 00 "TX is controlled by the CAN core". With INIT set nothing
/// but this drives the pin.
#[test]
fn the_test_register_drives_the_pin() {
    let mut b = bench();
    let tx = b.mcu.pad("PA12").unwrap();
    b.set(reg::CCCR, INIT | CCE | TEST).pass(1);
    for (value, level) in [
        (0b10, Level::Low),
        (0b11, Level::High),
        (0b10, Level::Low),
        (0b00, Level::High),
        (0b10, Level::Low),
    ] {
        b.set(reg::TEST, value << 5).pass(1);
        assert_eq!(b.mcu.nets().level(tx), level, "{value:#b}");
        let rx = if level == Level::High { RX } else { 0 };
        assert_eq!(b.get(reg::TEST), value << 5 | rx);
    }
    // Clearing INIT leaves it, and clearing TEST lets go, at the end of a bit.
    let from = b.mcu.now();
    b.set(reg::CCCR, TEST).pass(10).set(reg::CCCR, INIT | TEST).pass(10).set(reg::CCCR, TEST);
    b.pass(10);
    assert_eq!(b.edges(from), []);
    b.set(reg::CCCR, 0).pass(3);
    assert_eq!(b.mcu.nets().level(tx), Level::High);
    b.pass(100).send(std(1, &[])).pass(200);
    assert_eq!(b.get(reg::RXF0S) & 0xF, 1);
    // So does a reset, of the FDCAN alone.
    b.stop(0).set(reg::CCCR, INIT | CCE | TEST).set(reg::TEST, 0b10 << 5).pass(1);
    assert_eq!(b.mcu.nets().level(tx), Level::Low);
    b.poke(RCC + 0x78, FDCAN1EN).poke(RCC + 0x78, 0).pass(1);
    assert_eq!(b.mcu.nets().level(tx), Level::High);
}

/// Section 70.4.4: "The software control for FDCAN_TX pin interferes with all
/// CAN protocol functions."
#[test]
fn a_forced_pin_interferes_with_the_protocol() {
    // Recessive, so that its frame has a bit error at SOF.
    let mut b = bench();
    b.set(reg::CCCR, INIT | CCE | TEST).fill(0, &std(1, &[]), 0).start(TEST);
    b.set(reg::TEST, 0b11 << 5).set(reg::TXBAR, 1).pass(5);
    // LEC: "Bit0Error".
    assert_eq!(b.get(reg::PSR) & 7, 5);
    assert!(b.received().is_empty());
    b.set(reg::CCCR, INIT | TEST).set(reg::TEST, 0).set(reg::CCCR, TEST).pass(400);
    assert_eq!(b.received(), [std(1, &[])]);
    // Dominant on the idle bus. The node takes that for a SOF, which starts its
    // bits anew within 0.5 µs, and lets go after the first, of 2 µs.
    let from = b.mcu.now();
    b.set(reg::TEST, 0b10 << 5).pass(1).set(reg::TEST, 0).pass(3);
    // It goes low at `from`, and high at the end of a bit.
    let edges = b.edges(from);
    assert_eq!(edges.len(), 1, "{edges:?}");
    let low = edges[0] - from;
    assert!(low > Time::from_us(2) && low < Time::from_us(3), "{low:?}");
}

/// Section 70.3.4: "When all pending transmission requests have completed, the
/// FDCAN waits until the bus-idle state is detected", and sets INIT and CSA. "A
/// write access to the INIT bit has no effect" until CSR is cleared.
#[test]
fn a_clock_stop_request_waits_for_the_bus() {
    let mut b = bench();
    b.fill(0, &std(1, &[]), 0).fill(1, &std(2, &[]), 0).start(0);
    b.set(reg::TXBAR, 0b11).pass(20).set(reg::CCCR, CSR);
    b.pass(100);
    assert_eq!(b.get(reg::CCCR), CSR);
    b.pass(200);
    assert_eq!((b.get(reg::CCCR), b.received().len()), (CSR | CSA | INIT, 2));
    b.set(reg::CCCR, CSR);
    assert_eq!(b.get(reg::CCCR), CSR | CSA | INIT);
    // Its clock may stop.
    b.poke(RCC + APB1ENR2, 0).pass(10).poke(RCC + APB1ENR2, FDCAN1EN);
    b.set(reg::CCCR, INIT);
    assert_eq!(b.get(reg::CCCR), INIT);
    b.start(0).send(std(3, &[])).pass(20).set(reg::CCCR, CSR).pass(40);
    assert_eq!(b.get(reg::CCCR), CSR, "a frame arrives");
    b.pass(140);
    assert_eq!((b.get(reg::CCCR), b.get(reg::RXF0S) & 0xF), (CSR | CSA | INIT, 1));
    // In loop-back mode the traffic of others does not matter.
    let mut b = bench();
    b.set(reg::CCCR, INIT | CCE | TEST).set(reg::TEST, LBCK).start(TEST);
    b.hold(10).pass(2).set(reg::CCCR, TEST | CSR).pass(4);
    assert_eq!(b.get(reg::CCCR), INIT | TEST | CSR | CSA);
    // With INIT set, it is at once, and CSR takes no setting.
    let mut b = bench();
    b.set(reg::CCCR, INIT | CSR);
    assert_eq!(b.get(reg::CCCR), INIT | CSR | CSA);
}

/// What the model leaves out.
#[test]
fn edge_filtering_and_reserved_bits_are_refused() {
    let mut b = bench();
    assert!(b.refused(reg::CCCR, INIT | CCE | EFBI).contains("edge filtering"));
    let mut b = bench();
    assert_eq!(b.refused(reg::CCCR, INIT | 1 << 10), RESERVED);
    let mut b = bench();
    assert_eq!(b.refused(reg::IR, 1 << 24), RESERVED);
    let mut b = bench();
    assert_eq!(b.refused(reg::TEST, 1), RESERVED);
    for offset in [reg::TXBAR, reg::TXBCR] {
        let mut b = bench();
        assert_eq!(b.refused(offset, 1 << 3), RESERVED);
    }
    let mut b = bench();
    // Embassy's driver sets those of FDCAN_TXBTIE. Its example for the CAN of
    // the STM32U5 says that it was tested on a NUCLEO-U545RE-Q.
    assert_eq!(b.set(reg::TXBTIE, u32::MAX).get(reg::TXBTIE), 0b111);
}

/// INIT "stops" the transfers at once, and what has not been sent goes out once
/// it is cleared.
#[test]
fn init_breaks_a_frame_off() {
    let mut b = bench();
    b.fill(0, &std(0, &[0; 8]), 0).start(0).set(reg::TXBAR, 1).pass(6);
    assert_eq!(b.mcu.nets().level(b.bus), Level::Low);
    b.set(reg::CCCR, INIT).pass(1);
    assert_eq!(b.mcu.nets().level(b.bus), Level::High);
    assert_eq!(b.get(reg::TXBRP), 1);
    b.pass(100).set(reg::CCCR, 0).pass(400);
    assert_eq!(b.received(), [std(0, &[0; 8])]);
}

/// Section 11.8.46: FDCAN1SEL at 10 has it run from the output P of PLL2.
#[test]
fn the_bit_timing_follows_the_kernel_clock() {
    let mut b = unclocked();
    range_set(&mut b.mcu, 3);
    // 4 MHz × 40 is 160 MHz, of which P is a 40th, and Q a 20th.
    b.poke(RCC + rcc::PLL2CFGR, FROM_MSIS | PEN | QEN);
    b.poke(RCC + rcc::PLL2DIVR, 7 << 24 | 19 << 16 | 39 << 9 | 39);
    b.or(RCC + rcc::CR, PLL2ON).pass(100);
    b.or(RCC + rcc::CCIPR1, 0b10 << 24).poke(RCC + APB1ENR2, FDCAN1EN);
    b.set(reg::CCCR, INIT | CCE).set(reg::NBTP, NBTP).start(0);
    b.send(std(0x123, &[1, 2])).pass(200);
    assert_eq!((b.get(reg::RXF0S) & 0xF, b.get(reg::ECR)), (1, 0));
}
