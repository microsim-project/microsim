//! What a USART does without its clock, once RCC_APBENR2 has stopped it. RM
//! section 6.5: "the AHB clock (HCLK) and APB clock (PCLK) for individual
//! peripherals and memories can be stopped at any time to reduce power
//! consumption".

use super::*;

const RCC_CFGR: u32 = 0x4002_1008;
const RCC_APBENR2: u32 = 0x4002_1040;

/// Stop or start USART1's clock after the edge of `cycle`. Returns the text of
/// the fault that this raises.
fn clock(b: &mut Bench, on: bool, cycle: u64) -> Result<(), String> {
    let enables = if on { 1 << 14 } else { 0 };
    b.at(cycle).mcu.write(RCC_APBENR2, Size::Word, enables).map_err(|fault| fault.to_string())
}

/// TX holds its level without the clock, and the frame goes on where it was.
/// That is a finding.
#[test]
fn a_frame_stands_still_without_the_clock() {
    let mut b = bench();
    b.mcu.sim.allow(FindingKind::ClockStopped);
    b.enable(100, TE);
    b.at(300).sr();
    b.set(reg::DR, 0x41);
    clock(&mut b, false, 330).unwrap();
    clock(&mut b, true, 1000).unwrap();
    let late = |cycle| if cycle > 330 { cycle + 670 } else { cycle };
    b.at(late(460) - 1);
    assert_eq!(b.sr() & TC, 0);
    b.at(late(460));
    assert_eq!(b.sr() & TC, TC);
    let mut expected = vec![(100, Level::High)];
    expected.extend(frame(300, 0x41, 8).into_iter().map(|(cycle, level)| (late(cycle), level)));
    assert_eq!(b.tx_history(), expected);
    let findings: Vec<_> = b.mcu.sim.findings().iter().map(|f| (f.kind, f.by)).collect();
    assert_eq!(findings, [(FindingKind::ClockStopped, "a USART")]);
}

/// A transmitter with nothing to send may lose its clock, and sends once it is
/// back.
#[test]
fn an_idle_transmitter_may_lose_its_clock() {
    let mut b = bench();
    b.enable(100, TE);
    clock(&mut b, false, 300).unwrap();
    clock(&mut b, true, 1000).unwrap();
    b.at(1100).set(reg::DR, 0x42).at(1300);
    assert!(b.tx_history().ends_with(&frame(1100, 0x42, 8)));
    assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
}

/// What the receiver and the watch on CTS do with a change that they cannot see
/// is not modelled, nor is the phase of a divided PCLK.
#[test]
fn a_usart_that_watches_a_pin_or_divides_pclk_keeps_its_clock() {
    let mut b = bench();
    b.enable(100, RE);
    let text = clock(&mut b, false, 300).unwrap_err();
    assert!(text.contains("a USART with its receiver on"), "{text}");
    b.set(reg::CR1, 0).set(reg::CR3, CTSE).set(reg::CR1, UE);
    let text = clock(&mut b, false, 310).unwrap_err();
    assert!(text.contains("a USART with CTSE set"), "{text}");
    b.set(reg::CR1, 0);
    assert_eq!(clock(&mut b, false, 320), Ok(()));

    let mut b = bench();
    b.mcu.write(RCC_CFGR, Size::Word, 0b100 << 12).unwrap();
    b.enable(100, TE);
    let text = clock(&mut b, false, 110).unwrap_err();
    assert!(text.contains("at work with an APB prescaler above 1"), "{text}");
    assert_eq!(clock(&mut b, false, 500), Ok(()));
}
