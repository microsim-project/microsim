//! Tests of what SPI1 does without its clock, once RCC_APBENR2 has stopped it.
//! RM0490 rev 6 section 5.3.1: "The HCLK and PCLK to individual peripherals and
//! memories can be stopped (clock gating) at any time to reduce the power
//! consumption".

use super::target::pair;
use super::*;

const RCC_CFGR: u32 = 0x4002_1008;
const RCC_APBRSTR2: u32 = 0x4002_1030;
const SPI1_BIT: u32 = 1 << 12;

/// Stop or start SPI1's clock after the edge of `cycle`.
fn gate(b: &mut Bench, on: bool, cycle: u64) -> Result<(), Fault> {
    b.at(cycle).mcu.write(RCC_APBENR2, Size::Word, if on { SPI1_BIT } else { 0 })
}

/// RCC refusing to stop the clock.
fn kept(what: &'static str) -> Result<(), Fault> {
    Err(in_u1(ComponentFault::Peripheral {
        peripheral: "RCC".into(),
        fault: PeripheralFault::Unmodelled { what },
    }))
}

/// SCK stands still without the clock, and the frame goes on where it was, in
/// both phases. That is a finding.
#[test]
fn a_controllers_frame_stands_still_without_the_clock() {
    // Before and at an edge of SCK, whose capture is read a cycle later.
    for (cpha, after) in [(0, 18), (0, 20), (CPHA, 24)] {
        let mut b = bench();
        b.mcu.sim.allow(FindingKind::ClockStopped);
        b.set(reg::CR2, BYTES).set(reg::CR1, CONTROLLER | cpha | SPE);
        let written = b.now();
        b.send(0xA5);
        let stop = written + 1 + after;
        gate(&mut b, false, stop).unwrap();
        gate(&mut b, true, stop + 1000).unwrap();
        b.until(RXNE, true);
        let late = |cycle| if cycle > stop { cycle + 1000 } else { cycle };
        let edges = clock(written + 1, HALF, 8, Level::Low);
        let expected: Vec<_> = edges.into_iter().map(|(at, level)| (late(at), level)).collect();
        assert_eq!(b.edges(b.sck, written), expected, "{cpha} {after}");
        assert_eq!(b.receive(), 0xA5, "{cpha} {after}");
        let findings = b.mcu.sim.findings();
        assert_eq!(findings.len(), 1);
        assert_eq!((findings[0].kind, findings[0].by), (FindingKind::ClockStopped, BY));
    }
}

/// A controller without a frame may lose its clock with SPE set, and sends once
/// it is back.
#[test]
fn an_idle_controller_may_lose_its_clock() {
    let mut b = bench();
    b.set(reg::CR2, BYTES).set(reg::CR1, CONTROLLER | SPE).send(0x3C);
    b.until(RXNE, true);
    let stop = b.until(BSY, false);
    gate(&mut b, false, stop).unwrap();
    gate(&mut b, true, stop + 100).unwrap();
    assert_eq!(b.at(stop + 102).receive(), 0x3C);
    b.send(0xA5).until(RXNE, true);
    assert_eq!(b.receive(), 0xA5);
    assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
}

/// What an enabled target does with an SCK that runs without its clock is not
/// modelled.
#[test]
fn an_enabled_target_keeps_its_clock() {
    let mut b = pair(0, BYTES).b;
    let now = b.now();
    let refusal = kept("stopping the clock of an SPI target with SPE set");
    assert_eq!(gate(&mut b, false, now + 10), refusal);
    b.set(reg::CR1, 0);
    assert_eq!(gate(&mut b, false, now + 20), Ok(()));
}

/// The gate is after the APB prescaler (RM0490 rev 6 figure 9), whose phase a
/// busy controller would have to keep.
#[test]
fn a_busy_controller_on_a_divided_clock_keeps_it() {
    let mut b = bench();
    b.mcu.write(RCC_CFGR, Size::Word, 0b100 << 12).unwrap();
    b.set(reg::CR2, BYTES).set(reg::CR1, CONTROLLER | SPE).send(0x3C);
    let refusal = kept("stopping the clock of a busy SPI with an APB prescaler above 1");
    let now = b.now();
    assert_eq!(gate(&mut b, false, now + 10), refusal);
    let idle = b.until(BSY, false);
    assert_eq!(gate(&mut b, false, idle), Ok(()));
}

/// A reset of the SPI alone lets go of the clock tree, whether it was busy or
/// not.
#[test]
fn a_reset_spi_lets_go_of_its_clocks() {
    for busy in [false, true] {
        let mut b = bench();
        b.set(reg::CR2, BYTES).set(reg::CR1, CONTROLLER | SPE);
        if busy {
            b.send(0x3C);
        }
        let now = b.now();
        b.at(now + 10);
        for value in [SPI1_BIT, 0] {
            b.mcu.write(RCC_APBRSTR2, Size::Word, value).unwrap();
        }
        assert_eq!(b.mcu.write(RCC_CFGR, Size::Word, 0b100 << 12), Ok(()));
        assert_eq!(gate(&mut b, false, now + 20), Ok(()));
        assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
    }
}
