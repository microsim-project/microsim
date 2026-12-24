//! What SPI1 does without its clock, once RCC_APBENR2 has stopped it. RM
//! section 6.5: "the AHB clock (HCLK) and APB clock (PCLK) for individual
//! peripherals and memories can be stopped at any time to reduce power
//! consumption".

use super::*;

const RCC_CFGR: u32 = 0x4002_1008;

/// Stop or start SPI1's clock after the edge of `cycle`. Returns the text of
/// the fault that this raises.
fn gate(b: &mut Bench, on: bool, cycle: u64) -> Result<(), String> {
    let enables = if on { 1 << 12 } else { 0 };
    b.at(cycle).mcu.write(RCC_APBENR2, Size::Word, enables).map_err(|fault| fault.to_string())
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
        let findings: Vec<_> = b.mcu.sim.findings().iter().map(|f| (f.kind, f.by)).collect();
        assert_eq!(findings, [(FindingKind::ClockStopped, "an SPI controller")]);
    }
}

/// A controller without a frame may lose its clock with SPE set. A target, and
/// a busy controller on a divided PCLK, keep it.
#[test]
fn an_spi_loses_its_clock_only_where_that_is_modelled() {
    let mut b = bench();
    b.set(reg::CR2, BYTES).set(reg::CR1, CONTROLLER | SPE);
    let now = b.now();
    assert_eq!(gate(&mut b, false, now), Ok(()));
    gate(&mut b, true, now + 10).unwrap();
    b.at(now + 12).send(0xA5).until(RXNE, true);
    assert_eq!(b.receive(), 0xA5);
    assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());

    let mut b = bench();
    b.set(reg::CR1, SSM | SSI | SPE);
    let now = b.now();
    let text = gate(&mut b, false, now + 10).unwrap_err();
    assert!(text.contains("an SPI target with SPE set"), "{text}");

    let mut b = bench();
    b.mcu.write(RCC_CFGR, Size::Word, 0b100 << 12).unwrap();
    b.set(reg::CR2, BYTES).set(reg::CR1, CONTROLLER | SPE).send(0xA5);
    let now = b.now();
    let text = gate(&mut b, false, now + 10).unwrap_err();
    assert!(text.contains("a busy SPI with an APB prescaler above 1"), "{text}");
}
