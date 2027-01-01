//! The errata of ES0499 rev 12.

use super::*;

/// Section 2.25.2: a register of another endpoint is accessed "between the CSR
/// accesses for the last two 32-bit pushes" of a packet that is not the last
/// one of its transfer.
#[test]
fn an_access_before_the_last_word_of_a_packet_is_a_finding() {
    for (bytes, words, offset, is_hit) in [
        (128, 15, ins(2, reg::INT), true),
        (128, 15, outs(0, 0), true),
        (128, 15, ins(1, reg::DTXFSTS), false),
        (128, 15, reg::GINTSTS, false),
        (128, 14, ins(2, reg::INT), false),
        (128, 16, ins(2, reg::INT), false),
        (64, 15, ins(2, reg::INT), false),
    ] {
        let mut b = Bench::ready();
        b.mcu.sim.allow(FindingKind::Erratum);
        b.in_open(1, BULK).set(ins(1, reg::TSIZ), size(bytes / 64, bytes));
        b.add(ins(1, 0), EPENA).push(1, &vec![0; 4 * words]);
        b.read(offset);
        let findings = b.mcu.sim.findings();
        assert_eq!(findings.len(), usize::from(is_hit), "{bytes} {words} {offset:#x}");
        assert!(findings.iter().all(|finding| finding.by.contains("2.25.2")));
    }
}

/// Section 2.25.5: CIDSCHG is set "After a reset (from the RCC or from
/// OTG_GRSTCTL.CSRST)".
#[test]
fn a_reset_sets_cidschg() {
    let mut b = Bench::new();
    assert_eq!(b.read(reg::GINTSTS) & CIDSCHG, CIDSCHG);
    b.set(reg::GINTSTS, CIDSCHG);
    assert_eq!(b.read(reg::GINTSTS) & CIDSCHG, 0);
    b.set(reg::GRSTCTL, CSRST);
    assert_eq!(b.read(reg::GINTSTS) & CIDSCHG, CIDSCHG);
}

/// Section 2.2.15, which is of revision X alone: "OTG_FS is fully reset when
/// both OTGRST and DCMI_PSSIRST bits are set".
#[test]
fn a_reset_by_one_of_two_bits_is_a_finding_on_revision_x() {
    const DCMI: u32 = 1 << 12;
    for (revision, bits, in_use, is_hit) in [
        ("X", OTG_BIT, true, true),
        ("X", DCMI, true, true),
        ("X", DCMI, false, false),
        ("X", OTG_BIT | DCMI, true, false),
        ("W", OTG_BIT, true, false),
        ("U", DCMI, true, false),
    ] {
        let mut b = Bench::of(config().revision(revision).unwrap());
        b.mcu.sim.allow(FindingKind::Erratum);
        if !in_use {
            b.modify(RCC + rcc::AHB2ENR1, OTG_BIT, 0);
        }
        b.mcu.sim.findings();
        b.modify(RCC + rcc::AHB2RSTR1, 0, bits);
        let findings = b.mcu.sim.findings();
        let hits = findings.iter().filter(|finding| finding.by.contains("2.2.15"));
        assert_eq!(hits.count(), usize::from(is_hit), "{revision} {bits:#x} {in_use}");
    }
}

/// Section 2.25.3: "Potential unexpected transfer on the USB bus instead of a
/// zero-length packet", when the endpoint is enabled "two AHB clock cycles
/// before the end of the token is received from the host".
#[test]
fn enabling_an_empty_packet_at_the_end_of_a_token_is_a_finding() {
    /// The cycle of the chip's 16 MHz.
    const CYCLE: Time = Time::from_ps(62_500);
    let start = || {
        let mut b = Bench::ready();
        b.mcu.sim.allow(FindingKind::Erratum);
        b.in_open(1, BULK).set(ins(1, reg::TSIZ), size(1, 0));
        let host = b.host.clone();
        let mut part = b.mcu.sim.component_build("a script", None);
        let _ = part.spawn(async move |_| {
            let mut host = host;
            host.r#in(&mut Pipe::new(0, 1)).await
        });
        b
    };
    // Without a transfer the token gets a NAK, which shows when it ends.
    let mut b = start();
    while b.read(ins(1, reg::INT)) & NAK == 0 {
        b.pass(CYCLE);
    }
    let end = b.mcu.now();
    for (cycles, is_hit) in [(1, true), (8, false)] {
        let mut b = start();
        b.pass(end - CYCLE * cycles - b.mcu.now()).add(ins(1, 0), EPENA | CNAK);
        b.pass(Time::from_us(20));
        assert_eq!(b.read(ins(1, reg::INT)) & XFRC, XFRC);
        let findings = b.mcu.sim.findings();
        assert_eq!(findings.len(), usize::from(is_hit), "{cycles} {findings:?}");
        assert!(findings.iter().all(|finding| finding.by.contains("2.25.3")));
    }
}
