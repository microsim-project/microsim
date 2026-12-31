//! OCTOSPI1 with a W956A8MBYA, a HyperRAM.
//!
//! Sections and tables without another document are those of RM0456 rev 7.
//! Those of the HyperRAM are in Winbond's W956D8MBYA / W956A8MBYA datasheet,
//! revision A01-006.

use microsim_parts::memory::w956x8mbya::{self, HyperRam, Refresh, Timing};

use super::psram::{fast, kernel_set};
use super::*;

/// OCTOSPI_DCR1's MTYP, section 28.7.2: the memory and the registers.
const MEMORY: u32 = 0b100 << 24;
const REGISTERS: u32 = 0b101 << 24;

/// OCTOSPI_CCR as ST's HAL_OSPI_HyperbusCmd sets it.
const FORMAT: u32 = 4 << 8 | ADDTR | 0b11 << 12 | 4 << 24 | DDTR | DQSE;

/// OCTOSPI_HLCR for the HyperRAM after a reset: 7 cycles of access time, and 4
/// of recovery, as tRWR is 40 ns.
const HLCR: u32 = 4 << 16 | 7 << 8;

/// The addresses of the HyperRAM's registers in bytes, from its table 5.
const ID0: u32 = 0;
const ID1: u32 = 2;
const CR0: u32 = 0x1000;
const CR1: u32 = 0x1002;

/// The HyperRAM's Configuration Register 0 with the variable latency.
const VARIABLE: u16 = 0x8F27;

/// The HyperRAM's longest delays, but for tDSS. OCTOSPI1 needs the data 0.25 ns
/// before the strobe (DS14216 rev 5 table 130), which takes the delay block.
// TODO: use the longest tDSS once the delay block has a model.
const TIMING: Timing =
    Timing { strobe_to_data: Time::ZERO, refresh: Refresh::Never, ..Timing::STANDARD };

struct Board {
    b: Bench,
    ram: HyperRam,
    dqs: NetId,
}

/// The board with CLK at 50 MHz, after the HyperRAM's power-up.
fn hyperram(timing: Timing) -> Board {
    let mut b = bare(fast());
    let high = ["PC1", "PC2", "PC3", "PC0"].map(|pin| b.mcu.pad(pin).unwrap());
    let dqs = b.mcu.pad("PA1").unwrap();
    let pins = w956x8mbya::Pins {
        cs: b.ncs,
        ck: b.clk,
        dq: [b.io, high].concat().try_into().unwrap(),
        rwds: dqs,
        reset: b.mcu.sim.net_add("RESET"),
    };
    let rails = b.mcu.rails;
    let u3 = b.mcu.sim.component_add("U3", Some("W956A8MBYA"));
    b.mcu.sim.rails_set(u3, rails);
    let ram = w956x8mbya::add(&mut b.mcu.sim.build(u3), pins, timing);
    b.upper_connect();
    kernel_set(&mut b);
    // 8 Mbytes.
    b.set(reg::DCR1, 22 << 16 | MEMORY).set(reg::DCR2, 1).set(reg::CR, EN);
    b.set(reg::HLCR, HLCR).set(reg::CCR, FORMAT).set(reg::TCR, DHQC);
    b.set(reg::WCCR, FORMAT);
    b.pass(Time::from_us(150));
    Board { b, ram, dqs }
}

impl Board {
    /// Use the memory type `kind`, with `hlcr`.
    fn space(&mut self, kind: u32, hlcr: u32) -> &mut Self {
        self.b.set(reg::DCR1, 22 << 16 | kind).set(reg::HLCR, hlcr);
        self
    }

    fn write(&mut self, address: u32, bytes: &[u8]) {
        self.b.mode(INDIRECT_WRITE).set(reg::DLR, bytes.len() as u32 - 1).set(reg::AR, address);
        for &byte in bytes {
            self.b.until(FTF).data_send(&[byte]);
        }
        self.b.complete();
    }

    fn read_start(&mut self, address: u32, count: usize) {
        self.b.mode(INDIRECT_READ).set(reg::DLR, count as u32 - 1).set(reg::AR, address);
    }

    fn read(&mut self, address: u32, count: usize) -> Vec<u8> {
        self.read_start(address, count);
        let bytes = self.b.data_take(count);
        self.b.complete();
        bytes
    }

    /// Read a register, whose high byte comes first.
    fn register(&mut self, address: u32) -> u16 {
        self.space(REGISTERS, HLCR);
        let bytes = self.read(address, 2);
        self.space(MEMORY, HLCR);
        u16::from_be_bytes(bytes.try_into().unwrap())
    }

    /// Write a register, without a latency.
    fn register_write(&mut self, address: u32, value: u16) {
        self.space(REGISTERS, HLCR | WZL).write(address, &value.to_be_bytes());
        self.space(MEMORY, HLCR);
    }

    fn held(&mut self, address: usize, count: usize) -> Vec<Option<u8>> {
        self.ram.memory(&mut self.b.mcu.sim, address, count)
    }

    /// The bytes on the lines at the edges of CLK after `from`, and the level
    /// of DQS.
    fn edges(&self, from: Time) -> Vec<(Option<u8>, Level)> {
        let nets = self.b.mcu.nets();
        let high = ["PC1", "PC2", "PC3", "PC0"].map(|pin| self.b.mcu.pad(pin).unwrap());
        let lines = [self.b.io, high].concat();
        let edges = nets.history(self.b.clk).iter().filter(|&&(time, _)| time > from);
        edges
            .map(|&(time, _)| {
                let byte = lines.iter().rev().try_fold(0, |byte: u8, &line| {
                    Some(byte << 1 | u8::from(nets.level_at(line, time).bit()?))
                });
                (byte, nets.level_at(self.dqs, time))
            })
            .collect()
    }

    /// The cycles of CLK, 20 ns each, that NCS was low for in each command
    /// after `from`.
    fn selected(&self, from: Time) -> Vec<u64> {
        let edges = self.b.mcu.nets().history(self.b.ncs).iter().filter(|edge| edge.0 > from);
        let times: Vec<Time> = edges.map(|&(time, _)| time).collect();
        let (pairs, _) = times.as_chunks::<2>();
        pairs.iter().map(|[low, high]| (*high - *low).as_ps() / 20_000).collect()
    }
}

fn known(bytes: &[u8]) -> Vec<Option<u8>> {
    bytes.iter().copied().map(Some).collect()
}

fn counted(count: usize) -> Vec<u8> {
    (0..count).map(|n| (n * 7 + 3) as u8).collect()
}

/// Table 254, and figure 156, whose command and address for a linear read from
/// the word 123457h is A0 02 46 8A 80 07. Its 80h is in the reserved bits 15 to
/// 3, which the figure alone sets: they are 0 here, as the HyperRAM's table 2
/// asks for.
#[test]
fn a_transaction_begins_with_the_command_and_address() {
    let mut r = hyperram(TIMING);
    let from = r.b.now();
    r.write(2 * 0x12_3457, &[1, 2]);
    let bytes: Vec<_> = r.edges(from).into_iter().take(6).map(|(byte, _)| byte).collect();
    assert_eq!(bytes, known(&[0x20, 0x02, 0x46, 0x8A, 0x00, 0x07]));
    let from = r.b.now();
    r.read(2 * 0x12_3457, 2);
    let bytes: Vec<_> = r.edges(from).into_iter().take(6).map(|(byte, _)| byte).collect();
    assert_eq!(bytes, known(&[0xA0, 0x02, 0x46, 0x8A, 0x00, 0x07]));
}

/// The HyperRAM's tables 6 to 8 and 11, with MTYP at 101 for its registers.
/// Figure 155: a register write has no latency.
#[test]
fn the_registers_of_a_hyperram_are_read_and_written() {
    let mut r = hyperram(TIMING);
    let read = [ID0, ID1, CR0, CR1].map(|address| r.register(address));
    assert_eq!(read, [0x0C86, 0x0001, 0x8F2F, 0xFFC1]);
    r.register_write(CR0, VARIABLE);
    assert_eq!(r.register(CR0), VARIABLE);
    // Section 28.7.27: WZL is for writes alone.
    assert_eq!(r.space(REGISTERS, HLCR | WZL).read(CR0, 2), VARIABLE.to_be_bytes());
    r.b.clean();
}

/// Section 28.4.6: "DQS is used by the device during the command/address phase,
/// to request an additional latency". This one asks for it now and then.
#[test]
fn a_hyperram_holds_what_is_written_in_indirect_mode() {
    let mut r = hyperram(Timing { refresh: Refresh::Random, ..TIMING });
    r.register_write(CR0, VARIABLE);
    for n in 0..12 {
        let address = 0x12_3450 + 16 * n;
        let bytes: Vec<u8> = (0..16).map(|at| (address + 7 * at) as u8).collect();
        r.write(address, &bytes);
        assert_eq!(r.held(address as usize, 16), known(&bytes));
        assert_eq!(r.read(address, 16), bytes);
    }
    r.b.clean();
}

/// Figures 151 to 154: after three cycles for the command and address, the
/// first data come with the cycle after the latency, which begins a cycle
/// earlier. With LM the state of DQS "is not taken into account".
#[test]
fn the_latency_comes_once_or_twice() {
    for (refresh, lm, latency) in
        [(Refresh::Never, 0, 7), (Refresh::Always, 0, 14), (Refresh::Always, LM, 14)]
    {
        let mut r = hyperram(Timing { refresh, ..TIMING });
        r.register_write(CR0, VARIABLE);
        r.space(MEMORY, HLCR | lm);
        let from = r.b.now();
        r.write(0x100, &[0xA5, 0x5A]);
        let edges = r.edges(from);
        // The first data are at the edges after two cycles and the latency.
        assert_eq!(edges.len(), 2 * (2 + latency + 1), "{refresh:?}");
        let data = &edges[2 * (2 + latency)..];
        assert_eq!(data, [(Some(0xA5), Level::Low), (Some(0x5A), Level::Low)]);
        // Figure 152: DQS is low before that, from the last cycle on.
        assert_eq!(edges[2 * (2 + latency) - 1].1, Level::Low);
        assert_eq!(edges[2 * (2 + latency) - 3].1, Level::Floating);
        assert_eq!(r.read(0x100, 2), [0xA5, 0x5A]);
        r.b.clean();
    }
}

/// With LM the interface waits for longer than the HyperRAM, which has the
/// variable latency and so takes what is on the lines before.
#[test]
fn a_fixed_latency_ignores_dqs() {
    let mut r = hyperram(TIMING);
    r.register_write(CR0, VARIABLE);
    r.space(MEMORY, HLCR | LM);
    r.b.mcu.sim.allow(FindingKind::FloatingInput);
    let from = r.b.now();
    r.write(0x100, &[1, 2]);
    assert_eq!(r.edges(from).len(), 2 * 17);
}

/// The interface samples DQS for the latency, which nothing drives here.
#[test]
fn a_floating_dqs_is_a_finding() {
    let mut b = bare(fast());
    b.upper_connect();
    kernel_set(&mut b);
    b.set(reg::DCR1, 22 << 16 | MEMORY).set(reg::DCR2, 1).set(reg::CR, EN);
    b.set(reg::HLCR, HLCR).set(reg::CCR, FORMAT).set(reg::TCR, DHQC);
    b.mode(INDIRECT_WRITE).set(reg::DLR, 1).set(reg::AR, 0).data_send(&[1, 2]);
    let (kind, by) = finding(b.stops(Time::from_us(2)));
    assert_eq!((kind, by.as_str()), (FindingKind::FloatingInput, BY));
}

/// Table 256: a write of a HyperRAM has no constraint on the address and the
/// number of bytes. DQS is high for a byte that is left out (figure 152).
#[test]
fn single_bytes_are_masked_in_a_write() {
    let mut r = hyperram(TIMING);
    r.write(0x100, &[1, 2, 3, 4, 5, 6]);
    r.write(0x101, &[0xAA, 0xBB, 0xCC]);
    assert_eq!(r.held(0x100, 6), known(&[1, 0xAA, 0xBB, 0xCC, 5, 6]));
    // A read is from an even address on, and of an even number of bytes.
    assert_eq!(r.read(0x101, 2), [1, 0xAA]);
    r.b.clean();
}

/// Section 28.7.27: TRWR is "expressed in number of communication clock
/// cycles". It is from NCS rising to the second falling edge of CLK (figure
/// 152), two and a half cycles after NCS falls.
#[test]
fn the_recovery_time_holds_ncs_high() {
    for (trwr, high) in [(0, 1), (3, 1), (4, 2), (9, 7)] {
        let mut r = hyperram(TIMING);
        r.b.mcu.sim.allow(FindingKind::PulseDuration);
        r.space(MEMORY, trwr << 16 | 7 << 8);
        r.b.set(reg::DCR3, 4 << 16);
        let from = r.b.now();
        r.write(0, &counted(32));
        let edges = r.b.mcu.nets().history(r.b.ncs);
        let times: Vec<Time> = edges.iter().map(|edge| edge.0).filter(|&at| at > from).collect();
        assert_eq!((times[2] - times[1]).as_ps() / 20_000, high, "TRWR {trwr}");
    }
}

/// The registers have the recovery time too.
#[test]
fn the_recovery_time_is_between_register_accesses_too() {
    let mut r = hyperram(TIMING);
    r.space(REGISTERS, 9 << 16 | 7 << 8).b.set(reg::DCR3, 1 << 16).set(reg::DCR4, 0);
    let from = r.b.now();
    r.read(CR0, 4);
    let edges = r.b.mcu.nets().history(r.b.ncs);
    let times: Vec<Time> = edges.iter().map(|edge| edge.0).filter(|&at| at > from).collect();
    assert_eq!((times[2] - times[1]).as_ps() / 20_000, 7);
}

/// Section 28.7.5: "The NCS is released every REFRESH + 1 clock cycles for
/// writes, and REFRESH + 4 clock cycles for reads." The transfer goes on in
/// another command, with the address that follows (section 28.4.7).
#[test]
fn refresh_limits_how_long_ncs_is_low() {
    let mut r = hyperram(TIMING);
    r.b.set(reg::DCR4, 29);
    let bytes = counted(64);
    let from = r.b.now();
    r.write(0x40, &bytes);
    // 16 cycles before the data, and one between the last edge and NCS.
    let writes = r.selected(from);
    assert_eq!(writes.len(), 3);
    assert!(writes[..2].iter().all(|&cycles| cycles == 31), "{writes:?}");
    assert_eq!(r.held(0x40, 64), known(&bytes));
    let from = r.b.now();
    assert_eq!(r.read(0x40, 64), bytes);
    let reads = r.selected(from);
    assert!(reads.len() > 1 && reads.iter().all(|&cycles| cycles <= 34), "{reads:?}");
    assert!(reads[0] > 32, "{reads:?}");
    r.b.clean();
}

/// Data that come just before the end of a stalled command go out in the next
/// one if they do not fit.
#[test]
fn a_stalled_transaction_ends_for_the_refresh_whenever_it_goes_on() {
    for late in 0..60 {
        let mut r = hyperram(TIMING);
        r.b.set(reg::DCR4, 60);
        let from = r.b.now();
        r.b.mode(INDIRECT_WRITE).set(reg::DLR, 3).set(reg::AR, 0).data_send(&[1, 2]);
        r.b.pass(Time::from_ns(1_060 + 5 * late)).data_send(&[3, 4]).complete();
        let writes = r.selected(from);
        // A stalled command has no cycle between its last edge and NCS.
        assert!(writes.iter().all(|&cycles| cycles <= 62), "{late}: {writes:?}");
        assert_eq!(r.held(0, 4), known(&[1, 2, 3, 4]), "{late}");
        r.b.clean();
    }
}

/// The same in the window.
#[test]
fn a_stalled_write_in_the_window_ends_for_the_refresh_whenever_it_goes_on() {
    for late in 0..60 {
        let mut r = hyperram(TIMING);
        r.b.set(reg::DCR4, 60).set(reg::CR, EN | MEMORY_MAPPED << 28);
        let from = r.b.now();
        r.b.mcu.write(WINDOW, Size::Half, 0x0201).unwrap();
        r.b.pass(Time::from_ns(1_060 + 5 * late));
        r.b.mcu.write(WINDOW + 2, Size::Half, 0x0403).unwrap();
        r.b.pass(Time::from_us(3));
        let writes = r.selected(from);
        assert!(writes.iter().all(|&cycles| cycles <= 62), "{late}: {writes:?}");
        assert_eq!(r.held(0, 4), known(&[1, 2, 3, 4]), "{late}");
        r.b.clean();
    }
}

/// In the window, the second byte of two that never comes is not waited
/// for beyond the refresh.
#[test]
fn a_lone_byte_in_the_window_goes_out_before_the_refresh() {
    let mut r = hyperram(TIMING);
    r.write(0x20, &[1, 2]);
    r.b.set(reg::DCR4, 150).set(reg::CR, EN | MEMORY_MAPPED << 28);
    r.b.mcu.write(WINDOW + 0x20, Size::Byte, 0xEE).unwrap();
    r.b.pass(Time::from_us(10));
    assert_eq!(r.held(0x20, 2), known(&[0xEE, 2]));
    r.b.clean();
}

/// Section 28.4.7: REFRESH "allows an external RAM to perform its internal
/// refresh operation regularly". The HyperRAM's table 24 has CS# low for 4 µs
/// at most, and the FIFO is full for longer.
#[test]
fn refresh_ends_a_stalled_transaction() {
    let mut r = hyperram(TIMING);
    let bytes = counted(48);
    r.write(0, &bytes);
    r.b.set(reg::DCR4, 150);
    let from = r.b.now();
    r.read_start(0, 48);
    r.b.pass(Time::from_us(10));
    let count = r.selected(from).len();
    assert!(count >= 2, "{count}");
    let read = r.b.data_take(48);
    assert_eq!(read, bytes);
    r.b.complete();
    r.b.clean();
}

/// Without it the HyperRAM misses its refresh.
#[test]
fn a_stalled_transaction_keeps_a_hyperram_from_its_refresh() {
    let mut r = hyperram(TIMING);
    r.write(0, &counted(48));
    r.read_start(0, 48);
    let (kind, by) = finding(r.b.stops(Time::from_us(10)));
    assert_eq!(kind, FindingKind::Protocol);
    assert!(by.contains("tCSM"), "{by}");
}

/// Section 28.4.7: "The refresh value must be greater than the minimal
/// transaction size in terms of number of cycles including the
/// command/address/alternate/dummy phases."
#[test]
fn a_refresh_that_is_too_short_is_undefined() {
    let mut r = hyperram(TIMING);
    r.b.set(reg::DCR4, 10);
    r.read_start(0, 2);
    assert!(what(r.b.stops(Time::from_us(10))).contains("REFRESH"));
    // And in the window.
    let mut r = hyperram(TIMING);
    r.b.set(reg::DCR4, 10).set(reg::CR, EN | MEMORY_MAPPED << 28);
    r.b.reads_start(Size::Word, &[0]);
    assert!(what(r.b.stops(Time::from_us(10))).contains("REFRESH"));
}

/// Section 28.4.16: the core reads and writes the HyperRAM in its window. The
/// commands end for its refresh.
#[test]
fn the_core_reads_a_hyperram_in_its_window() {
    let mut r = hyperram(Timing { refresh: Refresh::Random, ..TIMING });
    r.register_write(CR0, VARIABLE);
    let bytes = counted(128);
    r.write(0x40_0000, &bytes);
    r.b.set(reg::DCR4, 150).set(reg::CR, EN | MEMORY_MAPPED << 28);
    let word = |at: usize| u32::from_le_bytes(bytes[at..at + 4].try_into().unwrap());
    let addresses = [0x40_0000, 0x40_0004, 0x40_0020, 0x40_0008];
    let expected = [word(0), word(4), word(32), word(8)];
    assert_eq!(r.b.reads(Size::Word, &addresses), expected);
    r.b.pass(Time::from_us(10));
    r.b.mcu.write(WINDOW + 0x40_0011, Size::Byte, 0xEE).unwrap();
    r.b.mcu.write(WINDOW + 0x40_0012, Size::Word, 0x4433_2211).unwrap();
    r.b.pass(Time::from_us(20));
    let held = [bytes[16], 0xEE, 0x11, 0x22, 0x33, 0x44, bytes[22]];
    assert_eq!(r.held(0x40_0010, 7), known(&held));
    r.b.clean();
}

/// The registers can be read in the window too: "The memory-mapped accesses in
/// this mode must be noncacheable" (section 28.7.2).
#[test]
fn the_registers_are_in_the_window_with_their_memory_type() {
    let mut r = hyperram(TIMING);
    r.space(REGISTERS, HLCR).b.set(reg::DCR4, 150).set(reg::CR, EN | MEMORY_MAPPED << 28);
    assert_eq!(r.b.reads(Size::Half, &[CR0]), [0x2F8F]);
    r.b.clean();
}

/// What a write of OCTOSPI_AR refuses, for a read with `ccr` and `hlcr` in
/// `mode`.
fn read_refused(ccr: u32, hlcr: u32, mode: u32) -> String {
    let mut r = hyperram(TIMING);
    r.b.set(reg::CCR, ccr).set(reg::HLCR, hlcr).mode(mode).set(reg::DLR, 1);
    r.b.refused(reg::AR, 0)
}

/// ES0587 rev 6 section 2.3.5: with fewer than six cycles in TACC, "a deadlock
/// occurs during read operations". Section 28.4.10: automatic status-polling is
/// "not exploitable" on HyperBus.
#[test]
fn what_hyperbus_cannot_do_is_refused() {
    let short = 4 << 16 | 5 << 8;
    assert!(read_refused(FORMAT, short, INDIRECT_READ).contains("section 2.3.5"));
    assert!(read_refused(FORMAT, HLCR, POLLING).contains("polling"));
    for ccr in [FORMAT & !DDTR, FORMAT & !ADDTR, FORMAT & !(1 << 24 | 4 << 24) | 1 << 24] {
        assert!(read_refused(ccr, HLCR, INDIRECT_READ).contains("eight lines"), "{ccr:#x}");
    }
    assert!(read_refused(FORMAT | 1, HLCR, INDIRECT_READ).contains("alone"));
    assert!(read_refused(FORMAT | 1 << 16, HLCR, INDIRECT_READ).contains("alone"));
    assert!(read_refused(FORMAT & !DQSE, HLCR, INDIRECT_READ).contains("DQSE"));
    let mut r = hyperram(TIMING);
    r.b.set(reg::HLCR, 0).mode(INDIRECT_WRITE).set(reg::DLR, 0).set(reg::AR, 0);
    let fault = r.b.mcu.write(OCTOSPI1 + reg::DR, Size::Byte, 0).unwrap_err();
    assert!(what(fault).contains("TACC of 0"));
}

/// A write may have an access time below six cycles, which the erratum has for
/// reads alone.
#[test]
fn a_write_may_have_a_short_latency() {
    let mut r = hyperram(TIMING);
    // Four cycles, for up to 100 MHz, twice.
    r.register_write(CR0, 0x8FFF);
    r.space(MEMORY, 4 << 16 | 4 << 8).write(0x20, &[1, 2, 3]);
    assert_eq!(r.held(0x20, 4), [Some(1), Some(2), Some(3), None]);
    r.b.clean();
}

/// Table 256 for a memory "without WDM", which a write without a latency is:
/// the address is even, and so is the number of bytes. In the window an odd one
/// has no mask.
#[test]
fn a_write_without_a_latency_has_no_mask() {
    let mut r = hyperram(TIMING);
    r.space(REGISTERS, HLCR | WZL).b.set(reg::CR, EN | MEMORY_MAPPED << 28);
    r.b.mcu.write(WINDOW + CR0 + 1, Size::Byte, 0).unwrap();
    assert!(what(r.b.stops(Time::from_us(2))).contains("WZL"));
}

/// Section 28.4.7: "Wrap is supported only in memory-read direction and only
/// for data size = 4 bytes", which a refill of DCACHE1 is.
#[test]
fn a_wrap_size_only_matters_to_the_data_cache() {
    let mut r = hyperram(TIMING);
    let bytes = counted(128);
    r.write(0, &bytes);
    r.b.set(reg::DCR2, 0b010 << 16 | 1).set(reg::DCR4, 150);
    r.b.set(reg::CR, EN | MEMORY_MAPPED << 28);
    let word = |at: usize| u32::from_le_bytes(bytes[at..at + 4].try_into().unwrap());
    assert_eq!(r.b.reads(Size::Word, &[4, 8]), [word(4), word(8)]);
    // RCC_AHB1ENR's DCACHE1EN, and DCACHE_CR's EN (sections 11.8.29 and 9.7.1).
    r.b.or(0x4602_0C88, 1 << 30).pass(Time::from_us(10)).or(0x4003_1400, 1);
    // Another bus master has no cache before it.
    assert_eq!(r.b.peek(WINDOW + 12), word(12));
    r.b.reads_start(Size::Word, &[12]);
    assert!(what(r.b.stops(Time::from_us(10))).contains("WRAPSIZE"));
}
