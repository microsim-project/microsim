//! Tests of FDCAN1 on a whole STM32U545, on a bus with another node.
//!
//! FDCAN1 is on PA12 (TX) and PA11 (RX), with AF9 (DS14216 rev 5 table 28), and
//! on the bus through a transceiver of 200 ns. Its kernel clock is a clock of 4
//! MHz on the HSE's pin, and HCLK is 4 MHz too, as after a reset. The bus runs
//! at 500 kbit/s, so a bit takes 2 µs. The test reads and writes registers as a
//! debugger would.

use std::collections::VecDeque;
use std::sync::{Arc, Mutex};

use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level};
use microsim_core::sim::{Clock, Signal, Time};
use microsim_core::{ComponentFault, Fault, FindingKind};
use microsim_proto::can::{
    self, BitTiming, Counters, CrcField, Event, Flexible, Frame, Host, Id, Mode, Node,
};

use super::*;
use crate::octospi::tests::what;
use crate::rcc::u5::hse_tests::with_clock;
use crate::rcc::u5::kernels::tests::{APB1ENR2, FDCAN1EN};
use crate::rcc::u5::tests::pass;
use crate::rcc::u5::{HSEBYP, HSEON, reg as rcc};
use crate::stm32u545::Standalone;

mod errors;
mod flexible;
mod modes;
mod program;
mod receive;
mod time;
mod transmit;

const FDCAN1: u32 = 0x4000_A400;
const RCC: u32 = 0x4602_0C00;
const GPIOA: u32 = 0x4202_0000;

/// 8 time quanta of 250 ns to a bit, which is sampled after 6.
const NBTP: u32 = 1 << 25 | 4 << 8 | 1;

/// Where the message RAM has its sections (section 70.3.6 figure 888).
const STANDARD_FILTERS: u32 = 0x4000_AC00;
const EXTENDED_FILTERS: u32 = 0x4000_AC70;
const FIFO_0: u32 = 0x4000_ACB0;
const FIFO_1: u32 = 0x4000_AD88;
const EVENTS: u32 = 0x4000_AE60;
const BUFFERS_AT: u32 = 0x4000_AE78;

/// The bytes of an element of an Rx FIFO or a Tx buffer.
const SIZE_OF_ELEMENT: u32 = 72;

/// EFC in a Tx buffer.
const EFC: u32 = 1 << 23;

/// What the other node on the bus does, and hears.
#[derive(Default)]
struct Station {
    queue: VecDeque<Frame>,
    mode: Mode,
    events: Vec<(Time, Event)>,
}

struct Other {
    cx: microsim_core::sim::TaskCx,
    station: Arc<Mutex<Station>>,
    queued: Signal,
}

impl Host for Other {
    fn frame(&mut self) -> Option<Frame> {
        self.station.lock().unwrap().queue.front().copied()
    }

    async fn changed(&mut self) {
        self.queued.wait().await;
    }

    fn mode(&self) -> Mode {
        self.station.lock().unwrap().mode
    }

    fn event(&mut self, event: Event) {
        let mut station = self.station.lock().unwrap();
        if event == Event::Transmitted {
            station.queue.pop_front();
        }
        station.events.push((self.cx.now(), event));
    }
}

struct Bench {
    mcu: Standalone,
    bus: NetId,
    /// Drives the bus from outside.
    driver: DriverId,
    station: Arc<Mutex<Station>>,
    queued: Signal,
}

/// The board, with FDCAN1 clocked and on its pins, and its message RAM cleared,
/// as ST's HAL does. INIT and CCE are set, and the bit timing is that of the
/// bus.
fn bench() -> Bench {
    ready(unclocked())
}

fn ready(mut b: Bench) -> Bench {
    b.poke(RCC + APB1ENR2, FDCAN1EN);
    b.set(reg::CCCR, INIT | CCE).set(reg::NBTP, NBTP);
    (RAM..RAM + memory::SIZE).step_by(4).for_each(|addr| _ = b.poke(addr, 0));
    b
}

/// The same, with the clock of FDCAN1 off.
fn unclocked() -> Bench {
    connected(Time::from_ns(200), None)
}

/// The same, with a transceiver of `delay` and another node with `flexible`.
fn connected(delay: Time, flexible: Option<Flexible>) -> Bench {
    let (mut mcu, _) = with_clock(4_000_000);
    let pins = Pins { tx: mcu.pad("PA12").unwrap(), rx: mcu.pad("PA11").unwrap() };
    let rails = mcu.rails;
    let bus = mcu.sim.net_add("CAN");
    let mut builder = mcu.sim.component_build("U3", None).on(rails);
    let pull = builder.driver_add(bus, Electrical::PLACEHOLDER);
    builder.drive(pull, Drive::PullUp);
    let driver = builder.driver_add(bus, Electrical::PLACEHOLDER);
    can::transceiver(&mut builder, pins, bus, delay);
    let mut builder = mcu.sim.component_build("U4", None).on(rails);
    let connection = Connection::on_bus(&mut builder, bus, "the other node");
    let station = Arc::new(Mutex::new(Station::default()));
    let queued = builder.signal();
    let host = station.clone();
    builder.spawn(move |cx| async move {
        let host = Other { cx, station: host, queued };
        let clock = Clock::starting(10_000_000, cx.now());
        let timing = BitTiming { prescaler: 1, before_sample: 15, after_sample: 4, jump_width: 4 };
        let node = Node::new(cx, connection, clock, timing, Counters::default(), host);
        match flexible {
            Some(flexible) => node.with_flexible(flexible).run().await,
            None => node.run().await,
        }
    });
    let mut b = Bench { mcu, bus, driver, station, queued };
    b.or(RCC + rcc::CR, HSEBYP).or(RCC + rcc::CR, HSEON).pass(10);
    b.or(RCC + rcc::AHB2ENR1, 1).poke(GPIOA + 0x24, 0x9_9000);
    let moder = b.peek(GPIOA);
    b.poke(GPIOA, moder & !(0b1111 << 22) | 0b1010 << 22);
    b
}

/// The kind of the finding that stopped the run, and what it says.
fn finding(fault: Fault) -> (FindingKind, String) {
    match fault {
        Fault::Component { fault: ComponentFault::Finding { kind, by, .. }, .. } => {
            (kind, by.to_string())
        }
        fault => panic!("{fault:?}"),
    }
}

impl Bench {
    fn poke(&mut self, addr: u32, value: u32) -> &mut Self {
        self.mcu.write(addr, Size::Word, value).unwrap();
        self
    }

    fn peek(&mut self, addr: u32) -> u32 {
        self.mcu.read(addr, Size::Word).unwrap()
    }

    fn or(&mut self, addr: u32, bits: u32) -> &mut Self {
        let value = self.peek(addr);
        self.poke(addr, value | bits)
    }

    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.poke(FDCAN1 + offset, value)
    }

    fn get(&mut self, offset: u32) -> u32 {
        self.peek(FDCAN1 + offset)
    }

    /// What the model refuses in writing `value` to a register.
    fn refused(&mut self, offset: u32, value: u32) -> String {
        what(self.mcu.write(FDCAN1 + offset, Size::Word, value).unwrap_err())
    }

    /// Let `us` microseconds pass.
    #[track_caller]
    fn pass(&mut self, us: u64) -> &mut Self {
        pass(&mut self.mcu, Time::from_us(us));
        self
    }

    /// The fault that stops the run within `us` microseconds.
    fn stops(&mut self, us: u64) -> Fault {
        let until = self.mcu.now() + Time::from_us(us);
        self.mcu.advance_to(until).unwrap_err()
    }

    /// Clear INIT and CCE, with `cccr` in FDCAN_CCCR, and wait until the
    /// controller takes part.
    #[track_caller]
    fn start(&mut self, cccr: u32) -> &mut Self {
        self.set(reg::CCCR, cccr).pass(30)
    }

    /// Set INIT and CCE, and `cccr`.
    fn stop(&mut self, cccr: u32) -> &mut Self {
        self.set(reg::CCCR, INIT).set(reg::CCCR, INIT | CCE | cccr)
    }

    /// Write a frame to the Tx buffer `buffer`, with `flags` in its second word
    /// besides FDF and BRS.
    fn fill(&mut self, buffer: u32, frame: &Frame, flags: u32) -> &mut Self {
        let at = BUFFERS_AT + SIZE_OF_ELEMENT * buffer;
        let id = match frame.id() {
            Id::Standard(id) => u32::from(id) << 18,
            Id::Extended(id) => 1 << 30 | id,
        };
        let esi = u32::from(frame.is_sender_passive()) << 31;
        self.poke(at, esi | id | u32::from(frame.is_remote()) << 29);
        let format = u32::from(frame.is_flexible()) << 21 | u32::from(frame.switches_rate()) << 20;
        self.poke(at + 4, u32::from(frame.code()) << 16 | format | flags);
        for (addr, bytes) in (at + 8..).step_by(4).zip(frame.bytes().chunks(4)) {
            let mut data = [0; 4];
            data[..bytes.len()].copy_from_slice(bytes);
            self.poke(addr, u32::from_le_bytes(data));
        }
        self
    }

    /// Have the other node send `frame`.
    fn send(&mut self, frame: Frame) -> &mut Self {
        self.station.lock().unwrap().queue.push_back(frame);
        self.mcu.sim.raise(self.queued);
        self
    }

    /// What the other node has received.
    fn received(&self) -> Vec<Frame> {
        let station = self.station.lock().unwrap();
        let events = station.events.iter();
        events
            .filter_map(|(_, event)| match event {
                Event::Received(frame) => Some(*frame),
                _ => None,
            })
            .collect()
    }

    /// The four words of the element `index` of an Rx FIFO.
    fn element(&mut self, fifo: u32, index: u32) -> [u32; 4] {
        [0, 4, 8, 12].map(|word| self.peek(fifo + SIZE_OF_ELEMENT * index + word))
    }

    /// Have the bus dominant from now on for `us` microseconds.
    fn hold(&mut self, us: u64) -> &mut Self {
        let now = self.mcu.now();
        self.mcu.sim.driver_schedule(self.driver, Drive::Low, now);
        self.mcu.sim.driver_schedule(self.driver, Drive::HighZ, now + Time::from_us(us));
        self
    }

    /// Which of the lines IT0 and IT1 request an interrupt.
    fn lines(&mut self) -> [bool; 2] {
        let lines = *self.mcu.chip.io.interrupts(self.mcu.cycles());
        // Table 186.
        [39, 40].map(|line| lines.contains(line))
    }

    /// The times at which PA12 goes low and high after `from`.
    fn edges(&self, from: Time) -> Vec<Time> {
        let tx = self.mcu.pad("PA12").unwrap();
        let history = self.mcu.nets().history(tx).iter();
        history.filter(|edge| edge.0 > from).map(|edge| edge.0).collect()
    }
}

fn std(id: u16, data: &[u8]) -> Frame {
    Frame::data(Id::Standard(id), data)
}

fn ext(id: u32, data: &[u8]) -> Frame {
    Frame::data(Id::Extended(id), data)
}

/// RM0456 rev 7 sections 70.4.1 and 70.4.2.
#[test]
fn the_registers_name_the_core() {
    let mut b = bench();
    assert_eq!((b.get(reg::CREL), b.get(reg::ENDN)), (0x3214_1218, 0x8765_4321));
    b.set(reg::CREL, 0).set(reg::ENDN, 0);
    assert_eq!((b.get(reg::CREL), b.get(reg::ENDN)), (0x3214_1218, 0x8765_4321));
}

/// RM0456 rev 7 section 70.4.6: which bits of FDCAN_CCCR need others to change.
#[test]
fn the_settings_take_init_and_cce() {
    let mut b = bench();
    b.set(reg::CCCR, 0);
    for (first, value, expected) in [
        (&[INIT][..], INIT, INIT),
        // CCE only once INIT is set.
        (&[0], INIT | CCE, INIT),
        (&[INIT], INIT | CCE, INIT | CCE),
        (&[INIT], INIT | SETTINGS & !(FDOE | EFBI) | MODES, INIT),
        (
            &[INIT, INIT | CCE],
            INIT | CCE | SETTINGS & !(FDOE | EFBI) | MODES,
            INIT | CCE | SETTINGS & !(FDOE | EFBI) | MODES,
        ),
        // The modes can be cleared at any time, and the settings not.
        (&[INIT, INIT | CCE | DAR | ASM | MON | TEST, INIT | DAR | MON], INIT, INIT | DAR),
        // CCE goes with INIT, and may be written with it.
        (&[INIT, INIT | CCE], CCE | DAR, DAR),
    ] {
        b.stop(0);
        first.iter().for_each(|&value| _ = b.set(reg::CCCR, value));
        b.set(reg::CCCR, value);
        assert_eq!(b.get(reg::CCCR), expected, "{first:x?} {value:#x}");
    }
}

/// Sections 70.4.3 to 70.4.37: the registers that are "only writable if the CCE
/// and INIT bits of the FDCAN_CCCR are set", and those that always are.
#[test]
fn the_protected_registers_take_init_and_cce() {
    for &Stored { offset, bits, reset, protected } in STORED {
        // Not the timestamps of TIM3.
        let value = if offset == reg::TSCC { bits & !0b10 } else { bits };
        let expected = if offset == reg::RWD { 0xFFFF } else { value };
        let old = if offset == reg::NBTP { NBTP } else { reset };
        let mut b = bench();
        b.set(reg::CCCR, INIT).set(offset, value);
        assert_eq!(b.get(offset), if protected { old } else { value }, "{offset:#x}");
        b.set(reg::CCCR, INIT | CCE).set(offset, value);
        assert_eq!(b.get(offset), expected, "{offset:#x}");
        if bits != u32::MAX && ![reg::RWD, reg::TXBTIE].contains(&offset) {
            assert_eq!(b.refused(offset, u32::MAX), RESERVED, "{offset:#x}");
        }
    }
}

/// Section 70.4.7: a time quantum is NBRP + 1 cycles of the kernel clock, and a
/// bit 3 more than NTSEG1 and NTSEG2 time quanta. Section 70.4.37: PDIV divides
/// the kernel clock by 1, or by twice its value.
#[test]
fn nbtp_and_ckdiv_time_the_bits() {
    let nbtp = |nbrp: u32, seg1: u32, seg2: u32| nbrp << 16 | seg1 << 8 | seg2;
    for (nbtp, pdiv, ns) in [
        (nbtp(0, 4, 1), 0, 2_000),
        (nbtp(0, 0, 1), 0, 1_000),
        (nbtp(2, 4, 1), 0, 6_000),
        (nbtp(0, 4, 1), 1, 4_000),
        (nbtp(1, 11, 2), 2, 32_000),
        (nbtp(0, 4, 1), 15, 60_000),
        (nbtp(0, 255, 127), 0, 385 * 250),
    ] {
        let mut b = bench();
        b.set(reg::NBTP, nbtp).set(reg::CKDIV, pdiv).set(reg::CCCR, INIT | CCE | TEST);
        b.set(reg::TEST, LBCK).fill(0, &std(0, &[]), 0).start(TEST);
        b.pass(12 * ns / 1000).set(reg::TXBAR, 1);
        let from = b.mcu.now();
        b.pass(20 * ns / 1000);
        // SOF and four bits of the identifier, and a stuff bit.
        let edges = b.edges(from);
        assert_eq!((edges[1] - edges[0]).as_ps(), 5 * ns * 1000, "{nbtp:#x} {pdiv}");
        assert_eq!((edges[2] - edges[1]).as_ps(), ns * 1000, "{nbtp:#x} {pdiv}");
    }
    let mut b = bench();
    b.set(reg::NBTP, 0);
    assert!(b.refused(reg::CCCR, 0).contains("a bit time of less than 4 time quanta"));
}

/// Section 70.3.3: "The FDCAN requires that the CAN time quanta clock is always
/// below or equal to the APB clock".
#[test]
fn the_time_quanta_clock_is_at_most_the_apb_clock() {
    let mut b = bench();
    // RCC_CFGR2's PPRE1 (section 11.8.8): HCLK over 2.
    b.poke(RCC + rcc::CFGR2, 0b100 << 4);
    let what = "an FDCAN with a time quanta clock above its APB clock";
    assert_eq!(b.refused(reg::CCCR, 0), what);
    let mut b = bench();
    b.poke(RCC + rcc::CFGR2, 0b100 << 4).set(reg::CKDIV, 1).set(reg::CCCR, 0);
    assert_eq!(b.get(reg::CCCR), 0);
}

/// Section 70.3.6: the message RAM has 212 words. "it addresses 32-bit words
/// (aligned), not a single byte." ST's HAL reads the data by bytes.
#[test]
fn the_message_ram_has_212_words() {
    let mut b = unclocked();
    let off = "an FDCAN with its clock disabled in RCC";
    assert_eq!(what(b.mcu.read(RAM, Size::Word).unwrap_err()), off);
    assert_eq!(what(b.mcu.read(FDCAN1, Size::Word).unwrap_err()), off);
    let mut b = bench();
    b.poke(RAM, 0x1234_5678).poke(RAM + 0x34C, 0x9ABC_DEF0);
    assert_eq!((b.peek(RAM), b.peek(RAM + 0x34C)), (0x1234_5678, 0x9ABC_DEF0));
    assert_eq!(b.mcu.read(RAM + 1, Size::Byte), Ok(0x56));
    assert_eq!(b.mcu.read(RAM + 2, Size::Half), Ok(0x1234));
    let beyond = b.mcu.read(RAM + 0x350, Size::Word).unwrap_err();
    assert!(what(beyond).contains("beyond the message RAM"));
    let narrow = b.mcu.read(FDCAN1, Size::Half).unwrap_err();
    assert!(what(narrow).contains("not of a word"));
}

/// Section 2.1.12: a narrow access to an APB register "is transformed into a
/// 32-bit access: the bridge duplicates the 8- or 16-bit data to feed the
/// 32-bit vector." GCC makes a memset by bytes of the loop with which ST's HAL
/// clears the message RAM.
#[test]
fn a_narrow_write_to_the_message_ram_fills_its_word() {
    let mut b = bench();
    b.poke(RAM + 4, 0x1234_5678).poke(RAM + 8, 0x1234_5678);
    b.mcu.write(RAM + 5, Size::Byte, 0xB0).unwrap();
    assert_eq!((b.peek(RAM + 4), b.peek(RAM + 8)), (0xB0B0_B0B0, 0x1234_5678));
    b.mcu.write(RAM + 6, Size::Half, 0xB1B0).unwrap();
    assert_eq!(b.peek(RAM + 4), 0xB1B0_B1B0);
}

/// It powers up with nothing known in it, for the core and for the controller.
#[test]
fn the_message_ram_powers_up_unknown() {
    let mut b = unclocked();
    b.poke(RCC + APB1ENR2, FDCAN1EN);
    let read = finding(b.mcu.read(RAM, Size::Word).unwrap_err());
    assert_eq!(read, (FindingKind::UnwrittenMemory, "the message RAM of the FDCAN1".into()));

    let mut b = unclocked();
    b.poke(RCC + APB1ENR2, FDCAN1EN);
    b.set(reg::CCCR, INIT | CCE).set(reg::NBTP, NBTP).start(0);
    let sent = finding(b.mcu.write(FDCAN1 + reg::TXBAR, Size::Word, 1).unwrap_err());
    assert_eq!(sent, (FindingKind::UnwrittenMemory, "an FDCAN's Tx buffer".into()));

    let mut b = unclocked();
    b.poke(RCC + APB1ENR2, FDCAN1EN);
    b.set(reg::CCCR, INIT | CCE).set(reg::NBTP, NBTP).set(reg::RXGFC, 1 << 16);
    b.start(0).send(std(1, &[]));
    let filtered = finding(b.stops(200));
    assert_eq!(filtered, (FindingKind::UnwrittenMemory, "an FDCAN's acceptance filter".into()));
}

/// Sections 70.4.17 and 70.4.18: each group of flags requests the interrupt of
/// one of the two lines, if that is enabled.
#[test]
fn the_flags_request_the_line_of_their_group() {
    let mut b = bench();
    b.set(reg::TXBTIE, 1).fill(0, &std(1, &[]), 0).start(0).set(reg::TXBAR, 1).pass(200);
    assert_eq!(b.get(reg::IR), TC | TFE);
    // TC is in SMSG, and TFE in TFERR.
    for (ie, ils, ile, expected) in [
        (0, 0, 0b11, [false, false]),
        (TC, 0, 0, [false, false]),
        (TC, 0, 0b01, [true, false]),
        (TC, 0, 0b10, [false, false]),
        (TC, 1 << 2, 0b10, [false, true]),
        (TC, !(1 << 2) & 0x7F, 0b11, [true, false]),
        (TFE, 1 << 3, 0b11, [false, true]),
        (TC | TFE, 1 << 3, 0b11, [true, true]),
    ] {
        b.set(reg::IE, ie).set(reg::ILS, ils).set(reg::ILE, ile);
        assert_eq!(b.lines(), expected, "{ie:#x} {ils:#x} {ile}");
    }
    b.set(reg::IR, TC);
    assert_eq!((b.lines(), b.get(reg::IR)), ([false, true], TFE));
    // The groups of section 70.4.17 have every flag once.
    assert_eq!(GROUPS.iter().sum::<u32>(), FLAGS);
    let first = [RF0N, 1 << 3, HPM, TFE, TSW, ELO, EW];
    assert_eq!(GROUPS.map(|flags| 1 << flags.trailing_zeros()), first);
}

/// The clock may not stop while the controller takes part. RCC_APB1RSTR2's
/// FDCAN1RST puts the registers back, but not the message RAM.
#[test]
fn a_reset_in_rcc_takes_it_off_the_bus() {
    let mut b = bench();
    b.fill(0, &std(0, &[0; 8]), 0).start(0);
    let refusal = "stopping the clock of an FDCAN with FDCAN_CCCR's INIT clear";
    let stopped = b.mcu.write(RCC + APB1ENR2, Size::Word, 0).unwrap_err();
    assert_eq!(what(stopped), refusal);
    let mut b = bench();
    b.fill(0, &std(0, &[0; 8]), 0).start(0).set(reg::TXBAR, 1).pass(6);
    assert_eq!(b.mcu.nets().level(b.bus), Level::Low);
    // RCC_APB1RSTR2 (section 11.8.26).
    b.poke(RCC + 0x78, FDCAN1EN).poke(RCC + 0x78, 0).pass(4);
    assert_eq!(b.mcu.nets().level(b.bus), Level::High);
    assert_eq!((b.get(reg::CCCR), b.get(reg::NBTP)), (INIT, 0x0600_0A03));
    assert_eq!(b.peek(BUFFERS_AT + 4), 8 << 16);
    // With INIT set, its clock may stop.
    b.poke(RCC + APB1ENR2, 0);
}
