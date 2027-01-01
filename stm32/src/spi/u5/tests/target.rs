//! Tests of SPI1 as a target, with a controller that the test bench plays on
//! NSS, SCK and MOSI. Its SCK runs at fPCLK / 8 unless a test says otherwise.

use super::*;
use crate::u5::Line;

/// The bench with SPI1 as a target and the controller's pins, NSS high.
pub struct Pair {
    pub b: Bench,
    pub nss: DriverId,
    pub sck: DriverId,
    pub mosi: DriverId,
    cfg2: u32,
    half: u64,
}

/// SPI1 with `cfg1`, `cfg2` and `tsize`, SPE set, and SCK idle as CPOL has it.
pub fn pair(cfg1: u32, cfg2: u32, tsize: u32) -> Pair {
    pair_on(asleep(), cfg1, cfg2, tsize)
}

fn pair_on(mcu: Standalone, cfg1: u32, cfg2: u32, tsize: u32) -> Pair {
    let mut b = board(mcu);
    let [nss, sck, mosi] = [b.nss, b.sck, b.mosi].map(|net| b.driver(net));
    b.mcu.sim.drive(nss, Drive::High);
    b.mcu.sim.drive(sck, if cfg2 & CPOL != 0 { Drive::High } else { Drive::Low });
    b.wait(2).configure(cfg1, cfg2, tsize).enable(0);
    Pair { b, nss, sck, mosi, cfg2, half: HALF }
}

impl Pair {
    /// Have NSS fall in 2 cycles, and return the cycle.
    fn select(&mut self) -> u64 {
        let cycle = self.b.now() + 2;
        self.b.drive_at(self.nss, false, cycle);
        cycle
    }

    /// Have the controller send `bits` from the cycle `start` on, and return
    /// the cycles of the edges of SCK that capture them.
    fn clock(&mut self, start: u64, bits: &[u8]) -> Vec<u64> {
        let (idle, cpha) = (self.cfg2 & CPOL != 0, self.cfg2 & CPHA != 0);
        let half = self.half;
        let mut captures = Vec::new();
        for (&bit, start) in bits.iter().zip((start..).step_by(2 * half as usize)) {
            let (leading, trailing) = (start + half, start + 2 * half);
            self.b.drive_at(self.mosi, bit == 1, if cpha { leading } else { start });
            self.b.drive_at(self.sck, !idle, leading);
            self.b.drive_at(self.sck, idle, trailing);
            captures.push(if cpha { trailing } else { leading });
        }
        captures
    }

    /// Have the controller send `bytes`, after what is under way.
    fn exchange(&mut self, bytes: &[u32]) -> Vec<u64> {
        let start = self.b.now() + 4;
        let bits: Vec<u8> = bytes.iter().flat_map(|&byte| bits(byte, 8)).collect();
        let captures = self.clock(start, &bits);
        self.b.at(captures.last().unwrap() + 2 * self.half);
        captures
    }

    /// What the controller finds on MISO at the edges `captures`.
    pub fn miso(&self, captures: &[u64]) -> Vec<Level> {
        let nets = self.b.mcu.nets();
        let time = |&cycle| self.b.mcu.time_of_cycle(cycle);
        captures.iter().map(|cycle| nets.level_before(self.b.miso, time(cycle))).collect()
    }
}

/// The levels of the bits of `bytes`.
pub fn levels(bytes: &[u32]) -> Vec<Level> {
    let bits = bytes.iter().flat_map(|&byte| bits(byte, 8));
    bits.map(|bit| if bit == 1 { Level::High } else { Level::Low }).collect()
}

/// A target exchanges frames in each mode, has each in RxFIFO at the edge that
/// captures its last bit, and sets EOT after TSIZE of them.
///
/// RM0456 rev 7 sections 68.4.4 and 68.8.6.
#[test]
fn a_target_exchanges_bytes_in_each_mode() {
    for mode in [0, CPHA, CPOL, CPOL | CPHA] {
        let mut p = pair(BYTES, mode, 2);
        p.b.send(Size::Half, 0x0FA5);
        let start = p.select() + 8;
        let captures = p.clock(start, &[bits(0x3C, 8), bits(0xC5, 8)].concat());
        assert_eq!(p.b.until(RXP), captures[7], "{mode:#x}");
        assert_eq!(p.b.get(reg::SR) & EOT, 0);
        assert_eq!(p.b.until(EOT), captures[15], "{mode:#x}");
        assert_eq!(p.b.receive(Size::Half), 0xC53C);
        assert_eq!(p.miso(&captures), levels(&[0xA5, 0x0F]), "{mode:#x}");
        p.b.at(captures[15] + 2 * HALF);
        p.b.clean();
    }
}

/// MISO is driven while NSS is active, from the edge of HCLK that sees it.
///
/// RM0456 rev 7 section 68.4.7: "the slave is selected while the NSS line is at
/// its active level". DS14216 rev 5 table 136: ta(SO) is up to 34 ns, and
/// tdis(SO) up to 16 ns, both under a cycle of 4 MHz.
#[test]
fn miso_is_driven_while_nss_is_active() {
    let mut p = pair(BYTES, 0, 0);
    p.b.send(Size::Byte, 0x80);
    assert_eq!(p.b.level(p.b.miso), Level::Floating);
    let low = p.select();
    p.b.drive_at(p.nss, true, low + 20);
    p.b.at(low + 30);
    let edges = p.b.edges(p.b.miso, low - 1);
    assert_eq!(edges, [(low, Level::High), (low + 20, Level::Floating)]);
    p.b.clean();
}

/// With SPE set while NSS is active, a target waits for the next time that it
/// becomes active, but not with SSI.
///
/// RM0456 rev 7 section 68.4.11: "They are ignored until the slave detects a
/// start of the NSS signal (its transition from nonactive to active level)",
/// and "There is no such protection at the slave select software management."
#[test]
fn a_target_waits_for_the_start_of_nss() {
    let mut p = pair(BYTES, 0, 0);
    p.b.disable();
    p.select();
    p.b.wait(5).enable(0).send(Size::Byte, 0x11);
    p.exchange(&[0xFF]);
    assert_eq!(p.b.get(reg::SR) & RXP, 0);
    assert_eq!(p.b.level(p.b.miso), Level::Floating);
    p.b.drive_at(p.nss, true, p.b.now() + 2);
    p.b.wait(5);
    p.select();
    let captures = p.exchange(&[0x22]);
    assert_eq!(p.miso(&captures), levels(&[0x11]));
    assert_eq!(p.b.receive(Size::Byte), 0x22);

    let mut p = pair(BYTES, SSM, 0);
    p.b.set(reg::CR1, SPE).send(Size::Byte, 0x33);
    let captures = p.exchange(&[0x44]);
    assert_eq!(p.miso(&captures), levels(&[0x33]));
    assert_eq!(p.b.receive(Size::Byte), 0x44);
    p.b.set(reg::CR1, SPE | SSI);
    p.b.wait(1);
    assert_eq!(p.b.level(p.b.miso), Level::Floating);
}

/// SSIOP has a high NSS select the target.
///
/// RM0456 rev 7 section 68.8.4: "1: high level is active for NSS signal".
#[test]
fn ssiop_makes_a_high_nss_active() {
    let mut p = pair(BYTES, SSIOP, 0);
    p.select();
    p.b.wait(5).send(Size::Byte, 0x55);
    p.b.drive_at(p.nss, true, p.b.now() + 2);
    let captures = p.exchange(&[0x66]);
    assert_eq!(p.miso(&captures), levels(&[0x55]));
    assert_eq!(p.b.receive(Size::Byte), 0x66);
}

/// An underrun without UDRCFG sends one frame that nobody knows, and then
/// SPI_UDRDR until UDR is cleared.
///
/// RM0456 rev 7 section 68.5.2: "single additional dummy (accidental) data is
/// always inserted between the last valid data and the constant pattern defined
/// at the UDRDR register". "The standard transmission is reenabled once the
/// software clears the UDR flag".
#[test]
fn an_underrun_sends_udrdr() {
    let mut p = pair(BYTES, 0, 0);
    p.b.disable().set(reg::UDRDR, 0x1234_56C3).enable(0).set(reg::IER, UDR);
    p.b.send(Size::Byte, 0x11);
    p.select();
    let first = p.exchange(&[1]);
    assert_eq!(p.b.get(reg::SR) & UDR, 0);
    let captures = p.exchange(&[2, 3, 4]);
    assert!(p.b.has(UDR) && p.b.interrupt());
    assert_eq!(p.miso(&first), levels(&[0x11]));
    let sent = [vec![Level::Unknown; 8], levels(&[0xC3, 0xC3])].concat();
    assert_eq!(p.miso(&captures), sent);
    // With UDR set, TxFIFO waits.
    p.b.send(Size::Byte, 0x77);
    let captures = p.exchange(&[5]);
    assert_eq!(p.miso(&captures), levels(&[0xC3]));
    p.b.set(reg::IFCR, UDR).wait(1);
    let captures = p.exchange(&[6]);
    assert_eq!(p.miso(&captures), levels(&[0x77]));
    assert_eq!(p.b.get(reg::SR) & UDR, 0);
    assert_eq!((p.b.receive(Size::Word), p.b.receive(Size::Half)), (0x0403_0201, 0x0605));
    p.b.clean();
}

/// An underrun with UDRCFG sends what came in last, or zeros if nothing does.
///
/// RM0456 rev 7 section 68.8.3: "Slave repeats the last received data from
/// master. When slave is configured at transmit only mode (COMM[1:0] = 01), all
/// zeros pattern is repeated."
#[test]
fn an_underrun_with_udrcfg_repeats_the_data() {
    for (cfg2, sent) in [(0, [0x11, 0xA1, 0xA2]), (comm(0b01), [0x11, 0, 0])] {
        let mut p = pair(BYTES | UDRCFG, cfg2, 0);
        p.b.send(Size::Byte, 0x11);
        p.select();
        let captures = p.exchange(&[0xA1, 0xA2, 0xA3]);
        assert_eq!(p.miso(&captures), levels(&sent));
        assert!(p.b.has(UDR));
    }
}

/// A target that only receives leaves MISO alone and has no underrun, and in
/// half-duplex mode it uses MISO for both directions.
///
/// RM0456 rev 7 sections 68.4.4 and 68.4.14: "If the SPI is programmed in
/// receive-only mode, UDR is never set."
#[test]
fn comm_and_hddir_give_the_direction_of_a_target() {
    let mut p = pair(BYTES, comm(0b10), 0);
    p.select();
    p.exchange(&[0x9A]);
    assert_eq!(p.b.get(reg::SR) & UDR, 0);
    assert_eq!(p.b.level(p.b.miso), Level::Floating);
    assert_eq!(p.b.receive(Size::Byte), 0x9A);

    let mut p = pair(BYTES, comm(0b11), 0);
    p.mosi = p.b.driver(p.b.miso);
    p.select();
    p.exchange(&[0x6B]);
    assert_eq!(p.b.receive(Size::Byte), 0x6B);

    let mut p = pair(BYTES, comm(0b11), 0);
    p.b.disable().enable(HDDIR).send(Size::Byte, 0x5C);
    p.select();
    let captures = p.exchange(&[0]);
    assert_eq!(p.miso(&captures), levels(&[0x5C]));
    assert_eq!(p.b.get(reg::SR) & RXP, 0);
}

/// A target sends the CRC after TSIZE frames and checks the controller's.
///
/// RM0456 rev 7 section 68.5.3. The CRCs of 01h and 02h with 107h are 07h and
/// 0Eh.
#[test]
fn a_target_sends_and_checks_the_crc() {
    for (crc, is_wrong) in [(0x0E, false), (0x0F, true)] {
        let mut p = pair(BYTES | CRCEN, 0, 1);
        p.b.send(Size::Byte, 0x01);
        p.select();
        let captures = p.exchange(&[0x02, crc]);
        assert_eq!(p.miso(&captures), levels(&[0x01, 0x07]));
        assert_eq!(p.b.get(reg::SR) & (EOT | CRCE | UDR), if is_wrong { EOT | CRCE } else { EOT });
        assert_eq!(p.b.receive(Size::Half), 0x02);
    }
}

/// Each underrun sends a dummy frame of its own.
///
/// RM0456 rev 7 section 68.5.2: the dummy "is always inserted".
#[test]
fn a_second_underrun_sends_another_dummy() {
    let mut p = pair(BYTES, 0, 0);
    p.b.disable().set(reg::UDRDR, 0xC3).enable(0);
    p.select();
    p.exchange(&[1, 2]);
    p.b.set(reg::IFCR, UDR).send(Size::Byte, 0x77).wait(1);
    let captures = p.exchange(&[3, 4, 5]);
    let sent = [levels(&[0x77]), vec![Level::Unknown; 8], levels(&[0xC3])].concat();
    assert_eq!(p.miso(&captures), sent);
}

/// After the last of TSIZE frames MISO keeps the last bit.
///
/// No document says so. The model has nothing else to send.
#[test]
fn miso_keeps_the_last_bit_of_a_transfer() {
    let mut p = pair(BYTES, 0, 1);
    p.b.send(Size::Byte, 0x01);
    p.select();
    p.exchange(&[0]);
    p.b.wait(5);
    assert_eq!(p.b.level(p.b.miso), Level::High);
}

/// SCK floating while the target is selected is a finding, and the level that
/// it takes after that is no edge.
#[test]
fn a_floating_sck_is_a_finding() {
    for is_allowed in [false, true] {
        let mut p = pair(BYTES, comm(0b10), 0);
        p.b.mcu.sim.drive(p.sck, Drive::HighZ);
        p.b.wait(4);
        if is_allowed {
            p.b.mcu.sim.allow(FindingKind::FloatingInput);
        }
        let low = p.select();
        if !is_allowed {
            let (kind, by) = finding(p.b.stops(low + 5));
            assert_eq!((kind, &*by), (FindingKind::FloatingInput, BY_TARGET));
            continue;
        }
        p.b.drive_at(p.sck, false, low + 10);
        p.b.at(low + 20);
        p.exchange(&[0x4D]);
        assert_eq!(p.b.receive(Size::Byte), 0x4D);
    }
}

/// A floating NSS is one finding, however often the target looks at it.
#[test]
fn a_floating_nss_is_one_finding() {
    let mut p = pair(BYTES, comm(0b10), 0);
    p.b.mcu.sim.allow(FindingKind::FloatingInput);
    p.b.mcu.sim.drive(p.nss, Drive::HighZ);
    p.exchange(&[1]);
    assert_eq!(p.b.mcu.sim.findings().len(), 1);
}

/// An edge of SCK in the instant at which the target already looked counts.
#[test]
fn an_sck_that_rises_as_the_target_looks_counts() {
    let mut p = pair(BYTES, comm(0b10), 0);
    p.b.mcu.sim.drive(p.mosi, Drive::Low);
    p.select();
    p.b.wait(5);
    for _ in 0..8 {
        // The write wakes the target.
        p.b.set(reg::IFCR, 0).wait(1);
        p.b.mcu.sim.drive(p.sck, Drive::High);
        p.b.wait(HALF).set(reg::IFCR, 0).wait(1);
        p.b.mcu.sim.drive(p.sck, Drive::Low);
        p.b.wait(HALF);
    }
    assert!(p.b.has(RXP));
}

/// What the model or the manual rules out for a target is refused.
#[test]
fn a_target_refuses_what_is_not_known() {
    // NSS in the middle of a frame.
    let mut p = pair(BYTES, comm(0b10), 0);
    let start = p.select() + 4;
    p.clock(start, &bits(0, 4));
    p.b.drive_at(p.nss, true, start + 9 * HALF);
    let refused = what(p.b.stops(start + 20 * HALF));
    assert_eq!(refused, "an SPI target deselected in the middle of a frame");
    // More frames than TSIZE.
    let mut p = pair(BYTES, comm(0b10), 1);
    let start = p.select() + 4;
    p.clock(start, &bits(0, 9));
    let refused = what(p.b.stops(start + 20 * HALF));
    assert_eq!(refused, "an SCK that goes on after the TSIZE frames of an SPI target");
    // SCK faster than the model can follow.
    for (half, is_fast) in [(2, false), (1, true)] {
        let mut p = pair(BYTES, comm(0b10), 1);
        p.half = half;
        let start = p.select() + 4;
        p.clock(start, &bits(0x96, 8));
        if is_fast {
            let refused = what(p.b.stops(start + 20 * HALF));
            assert_eq!(
                refused,
                "an SPI target with an SCK faster than a quarter of the clock it runs on"
            );
        } else {
            p.b.at(start + 20 * HALF);
            assert_eq!(p.b.receive(Size::Byte), 0x96);
        }
    }
    let mut p = pair(BYTES, comm(0b10), 1);
    p.b.mcu.sim.drive(p.mosi, Drive::Low);
    let start = p.select() + 4;
    for bit in 0..8 {
        p.b.drive_at(p.sck, true, start + 3 * bit);
        p.b.drive_at(p.sck, false, start + 3 * bit + 1);
    }
    let refused = what(p.b.stops(start + 20 * HALF));
    assert_eq!(refused, "an SPI target with an SCK faster than a quarter of the clock it runs on");
    // SCK off its idle level.
    let mut p = pair(BYTES, comm(0b10), 0);
    p.b.drive_at(p.sck, true, p.b.now() + 1);
    p.b.wait(4);
    let start = p.select() + 4;
    p.b.drive_at(p.sck, false, start);
    let refused = what(p.b.stops(start + 20 * HALF));
    assert_eq!(refused, "a frame to an SPI target that starts with SCK off its idle level");
    // Its clock.
    let mut p = pair(BYTES, 0, 0);
    let enr = p.b.peek(APB2ENR);
    let refused = what(p.b.mcu.write(APB2ENR, Size::Word, enr & !SPI1EN).unwrap_err());
    assert_eq!(refused, "stopping the clock of an SPI target with SPE set");
}

/// SPE cleared after EOT and before the last edge of SCK cuts MISO short.
///
/// ES0587 rev 6 section 2.18.7.
#[test]
fn a_targets_spe_cleared_right_after_eot_is_a_finding() {
    let mut p = pair(BYTES, 0, 1);
    p.b.send(Size::Byte, 0);
    let start = p.select() + 4;
    p.clock(start, &bits(0, 8));
    p.b.until(EOT);
    let (kind, by) = finding(p.b.write(reg::CR1, SSI).unwrap_err());
    assert_eq!(kind, FindingKind::Erratum);
    assert!(by.contains("2.18.7"), "{by}");
}

/// An SCK of 40 MHz is a finding for a target that sends, and none for one that
/// receives.
///
/// DS14216 rev 5 table 136: 100 MHz in "Slave receiver mode", and in "Slave
/// mode transmitter/full duplex" 35.5 MHz from 2.7 V and 37 MHz below.
#[test]
fn a_target_that_sends_has_a_slower_sck() {
    for (cfg2, is_finding) in [(0, true), (comm(0b10), false)] {
        let mut p = pair_on(to_160_mhz(asleep()), BYTES, cfg2, 1);
        p.half = 2;
        if is_finding {
            p.b.send(Size::Byte, 0);
        }
        let start = p.select() + 4;
        p.clock(start, &bits(0, 8));
        if is_finding {
            let (kind, by) = finding(p.b.stops(start + 100));
            assert_eq!((kind, &*by), (FindingKind::ClockFrequency, BY_TARGET));
        } else {
            p.b.at(start + 100).clean();
        }
    }
    // DS13086 rev 10 table 150, and DS13633 rev 3 table 149.
    for (line, limits) in [
        (Line::U545, [37_000_000, 35_500_000]),
        (Line::U585, [41_500_000, 38_500_000]),
        (Line::U595, [37_000_000, 35_500_000]),
    ] {
        let limit = |vdd| super::super::target::fastest(Some(vdd), line);
        assert_eq!([2_699_999, 2_700_000].map(limit), limits, "{line:?}");
    }
}
