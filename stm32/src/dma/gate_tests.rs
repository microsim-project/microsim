//! Tests of what the DMA does without its clock, once RCC_AHBENR has stopped
//! it. RM0490 rev 6 section 5.3.1: "The HCLK and PCLK to individual peripherals
//! and memories can be stopped (clock gating) at any time to reduce the power
//! consumption".

use microsim_core::{ComponentFault, Fault, FindingKind};

use super::tests::{
    Bench, DESTINATION, DMA1EN, E, FLASHEN, RCC_AHBENR, SOURCE, WORDS, bench, bench_on,
};
use super::*;
use crate::Family;
use crate::stm32c031::device;
use crate::testing::in_u1;

/// Stop or start the DMA's clock after the edge of `cycle`.
fn clock(b: &mut Bench, on: bool, cycle: u64) -> Result<(), Fault> {
    let enables = if on { DMA1EN | FLASHEN } else { FLASHEN };
    b.at(cycle).mcu.write(RCC_AHBENR, Size::Word, enables)
}

/// A transfer stands still without the clock, wherever in an item that stops,
/// and goes on where it was. That is a finding.
///
/// An item takes five cycles, so the last of four is written at E + 19.
#[test]
fn a_transfer_stands_still_without_the_clock() {
    let block: Vec<u8> = (1..=16).collect();
    for stop in E..E + 19 {
        let mut b = bench();
        b.mcu.sim.allow(FindingKind::ClockStopped);
        b.fill(SOURCE, &block).at(E).copy(1, SOURCE, DESTINATION, 4, WORDS);
        clock(&mut b, false, stop).unwrap();
        b.at(stop + 1);
        let copied = b.bytes(DESTINATION, 16);
        b.at(stop + 99);
        assert_eq!(b.bytes(DESTINATION, 16), copied, "{stop}");
        clock(&mut b, true, stop + 100).unwrap();
        assert_eq!(b.at(E + 118).ndt(1), 1, "{stop}");
        assert_eq!(b.at(E + 119).ndt(1), 0, "{stop}");
        assert_eq!(b.bytes(DESTINATION, 16), block, "{stop}");
        let findings: Vec<_> = b.mcu.sim.findings().iter().map(|f| (f.kind, f.by)).collect();
        assert_eq!(findings, [(FindingKind::ClockStopped, "a DMA")], "{stop}");
    }
}

/// A channel that is enabled with nothing left to transfer does not need the
/// clock.
#[test]
fn a_dma_that_is_done_may_lose_its_clock() {
    let mut b = bench();
    b.at(E).copy(1, SOURCE, DESTINATION, 1, WORDS);
    clock(&mut b, false, E + 20).unwrap();
    clock(&mut b, true, E + 30).unwrap();
    assert_eq!(b.at(E + 32).ndt(1), 0);
    assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
}

/// A family whose DMA has no clock domain, so that nothing would stop it, has
/// RCC refuse instead.
#[test]
fn a_gate_without_a_domain_stays_open_while_its_peripheral_works() {
    let family = Family { freezes: |_| false, ..Family::C0 };
    let device = Description { family, ..device().clone() };
    let mut b = bench_on(Box::leak(Box::new(device)));
    b.at(E).copy(1, SOURCE, DESTINATION, 4, WORDS);
    let fault =
        PeripheralFault::Unmodelled { what: "stopping the clock of a peripheral that is running" };
    let refusal = in_u1(ComponentFault::Peripheral { peripheral: "RCC".into(), fault });
    assert_eq!(clock(&mut b, false, E + 5), Err(refusal));
    assert_eq!(clock(&mut b, false, E + 20), Ok(()));
}
