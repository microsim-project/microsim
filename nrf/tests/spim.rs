//! The SPIMs. 4413_417 v1.11 section 6.25.

use microsim_core::sim::net::{Drive, Level};
use microsim_nrf::nrf52840::Standalone;
use microsim_parts::memory::w25q16jv::{self, Part, Timing};

use crate::chip::{Bus, bench, idle, level, program, skip, trace, until, wire, word};

const SPIM0: u32 = 0x4000_3000;
const SPIM1: u32 = 0x4000_4000;
const SPIM2: u32 = 0x4002_3000;
const SPIM3: u32 = 0x4002_F000;

const START: u32 = 0x010;
const STOP: u32 = 0x014;
const SUSPEND: u32 = 0x01C;
const RESUME: u32 = 0x020;
const STOPPED: u32 = 0x104;
const ENDRX: u32 = 0x110;
const END: u32 = 0x118;
const ENDTX: u32 = 0x120;
const STARTED: u32 = 0x14C;
const SHORTS: u32 = 0x200;
const INTENSET: u32 = 0x304;
const STALLSTAT: u32 = 0x400;
const ENABLE: u32 = 0x500;
const PSEL_SCK: u32 = 0x508;
const PSEL_MOSI: u32 = 0x50C;
const PSEL_MISO: u32 = 0x510;
const PSEL_CSN: u32 = 0x514;
const FREQUENCY: u32 = 0x524;
const RXD_PTR: u32 = 0x534;
const RXD_MAXCNT: u32 = 0x538;
const RXD_AMOUNT: u32 = 0x53C;
const TXD_PTR: u32 = 0x544;
const TXD_MAXCNT: u32 = 0x548;
const TXD_AMOUNT: u32 = 0x54C;
const TXD_LIST: u32 = 0x550;
const CONFIG: u32 = 0x554;
const RXDELAY: u32 = 0x560;
const CSNDUR: u32 = 0x564;
const CSNPOL: u32 = 0x568;
const PSELDCX: u32 = 0x56C;
const DCXCNT: u32 = 0x570;
const ORC: u32 = 0x5C0;

/// ENABLE.
const SPIM: u32 = 7;

/// CONFIG.
const LSB_FIRST: u32 = 1;
const CPHA: u32 = 1 << 1;
const CPOL: u32 = 1 << 2;

const M8: u32 = 0x8000_0000;
/// The cycles of a byte at 8 MHz.
const BYTE: u64 = 64;
/// tSPIM,START, 1 µs.
const DELAY: u64 = 64;
/// The same on SPIM3, as on an nRF52840-QIAA-D: there CSN fell 0.44 µs earlier
/// than the document's microsecond, and END came as much earlier.
const DELAY_3: u64 = 36;

const P0: u32 = 0x5000_0000;
const SCK: &str = "P0.13";
const MOSI: &str = "P0.14";
const MISO: &str = "P0.15";
const CSN: &str = "P0.16";
const DCX: &str = "P0.17";

/// Where the tests have their buffers.
const TX: u32 = 0x2000_0100;
const RX: u32 = 0x2000_0200;

/// A chip whose SPIM at `base` has its pins and `settings`, and is enabled at
/// 8 MHz, unless they say otherwise.
fn enabled(base: u32, settings: &[(u32, u32)]) -> Standalone {
    let mut mcu = idle();
    // An input with a pull-down.
    mcu.set(P0 + 0x700 + 4 * 15, 1 << 2);
    let pins = [(PSEL_SCK, 13), (PSEL_MOSI, 14), (PSEL_MISO, 15), (FREQUENCY, M8)];
    for &(register, value) in pins.iter().chain(settings).chain(&[(ENABLE, SPIM)]) {
        mcu.set(base + register, value);
    }
    until(&mut mcu, 1000);
    mcu
}

/// Set the buffers, `tx` with what to send and `rx` bytes to receive, and
/// start. Returns the cycle at which the first byte starts without a CSN.
fn start(mcu: &mut Standalone, base: u32, tx: &[u8], rx: u32) -> u64 {
    for (n, bytes) in tx.chunks(4).enumerate() {
        let mut word = [0; 4];
        word[..bytes.len()].copy_from_slice(bytes);
        program(mcu, TX + 4 * n as u32, u32::from_le_bytes(word));
    }
    for (register, value) in
        [(TXD_PTR, TX), (TXD_MAXCNT, tx.len() as u32), (RXD_PTR, RX), (RXD_MAXCNT, rx)]
    {
        mcu.set(base + register, value);
    }
    let first = mcu.cycles() + if base == SPIM3 { DELAY_3 } else { DELAY };
    mcu.set(base + START, 1);
    first
}

/// The cycle at which the event at `event` comes, of the next 20000.
fn event_cycle(mcu: &mut Standalone, event: u32) -> u64 {
    (0..20_000).find(|_| {
        let came = mcu.get(event) == 1;
        if !came {
            skip(mcu, 1);
        }
        came
    });
    assert_eq!(mcu.get(event), 1, "{event:#x}");
    mcu.cycles()
}

/// Section 6.25.7.1: "Time from START task to transmission started" is 1 µs. On
/// an nRF52840-QIAA-D it is less on SPIM3.
/// Table 45 and the description of CONFIG: with CPOL of 0 SCK is active high,
/// and with CPHA of 0 data is sampled at the leading edge. The most significant
/// bit is first.
///
/// Figure 166: MOSI changes half a period before the edge that samples it.
#[test]
fn a_transaction_starts_after_a_microsecond_and_shifts_out_the_msb_first() {
    for base in [SPIM0, SPIM1, SPIM2, SPIM3] {
        let mut mcu = enabled(base, &[]);
        let first = start(&mut mcu, base, &[0b1010_0110], 0);
        let delay = first - mcu.cycles();
        let low = "0".repeat(delay as usize);
        assert_eq!(trace(&mut mcu, [SCK, MOSI], delay), [low.clone(), low]);
        assert_eq!(mcu.cycles(), first - 1);
        skip(&mut mcu, if base == SPIM3 { 3 } else { 1 });
        let [sck, mosi] = trace(&mut mcu, [SCK, MOSI], BYTE);
        assert_eq!(sck, "00001111".repeat(8), "{base:#x}");
        let bits = "10100110".chars().map(|bit| bit.to_string().repeat(8));
        assert_eq!(mosi, bits.collect::<String>(), "{base:#x}");
        skip(&mut mcu, 4);
        assert_eq!((level(&mcu, SCK), mcu.get(base + END)), (Level::Low, 1));
    }
}

/// Table 45: the four modes. SCK idles at CPOL, and with CPHA of 1 "sample on
/// trailing edge of clock, shift serial data on leading edge".
#[test]
fn sck_follows_the_mode() {
    for (config, idle, wave) in [
        (0, Level::Low, "00001111"),
        (CPHA, Level::Low, "11110000"),
        (CPOL, Level::High, "11110000"),
        (CPOL | CPHA, Level::High, "00001111"),
    ] {
        let mut mcu = enabled(SPIM0, &[(CONFIG, config)]);
        assert_eq!(level(&mcu, SCK), idle);
        let first = start(&mut mcu, SPIM0, &[0], 0);
        until(&mut mcu, first);
        assert_eq!(trace(&mut mcu, [SCK], BYTE), [wave.repeat(8)], "{config}");
        skip(&mut mcu, 1);
        assert_eq!(level(&mcu, SCK), idle);
    }
}

/// ORDER of CONFIG: "Least significant bit shifted out first". It holds for
/// what is received too.
#[test]
fn the_order_of_the_bits_can_be_reversed() {
    let mut mcu = enabled(SPIM0, &[(CONFIG, LSB_FIRST)]);
    wire(&mut mcu, MOSI, MISO);
    let first = start(&mut mcu, SPIM0, &[0b0000_1011], 1);
    until(&mut mcu, first);
    let [mosi] = trace(&mut mcu, [MOSI], BYTE);
    assert_eq!(mosi.chars().step_by(8).collect::<String>(), "11010000");
    skip(&mut mcu, 1);
    assert_eq!(word(&mcu, RX), 0b0000_1011);
}

/// Section 6.25.6.19 has the rates. 16 and 32 Mbps are "not supported" by
/// SPIM0 to SPIM2 (section 6.25.6).
#[test]
fn frequency_sets_the_rate() {
    for (value, byte) in [
        (0x0200_0000, 4096),
        (0x0400_0000, 2048),
        (0x0800_0000, 1024),
        (0x1000_0000, 512),
        (0x2000_0000, 256),
        (0x4000_0000, 128),
        (M8, 64),
        (0x0A00_0000, 32),
        (0x1400_0000, 16),
    ] {
        let mut mcu = enabled(SPIM3, &[(FREQUENCY, value), (RXDELAY, 0), (CSNDUR, 0)]);
        let first = start(&mut mcu, SPIM3, &[1, 2, 3], 0);
        assert_eq!(event_cycle(&mut mcu, SPIM3 + END), first + 3 * byte, "{value:#x}");
        let mut mcu = enabled(SPIM0, &[(FREQUENCY, value)]);
        let started = mcu.try_set(SPIM0 + START, 1);
        assert_eq!(started.is_ok(), byte >= 64, "{value:#x}");
    }
}

/// Section 6.25.1: "The ENDTX is generated when all bytes in buffer TXD.PTR are
/// transmitted", "the contents of register ORC will be transmitted after the
/// last byte in the transmit buffer", and ENDRX "when buffer RXD.PTR is full".
/// "The END event will be generated after both".
#[test]
fn orc_is_sent_while_there_is_more_to_receive() {
    let mut mcu = enabled(SPIM0, &[(ORC, 0x5A)]);
    wire(&mut mcu, MOSI, MISO);
    let first = start(&mut mcu, SPIM0, &[0x12, 0x34], 4);
    assert_eq!(event_cycle(&mut mcu, SPIM0 + ENDTX), first + 2 * BYTE);
    assert_eq!((mcu.get(SPIM0 + ENDRX), mcu.get(SPIM0 + END)), (0, 0));
    assert_eq!(event_cycle(&mut mcu, SPIM0 + ENDRX), first + 4 * BYTE);
    assert_eq!(mcu.get(SPIM0 + END), 1);
    assert_eq!(word(&mcu, RX), 0x5A5A_3412);
    assert_eq!((mcu.get(SPIM0 + TXD_AMOUNT), mcu.get(SPIM0 + RXD_AMOUNT)), (2, 4));
}

/// Section 6.25.4: "If TXD.MAXCNT is larger than RXD.MAXCNT, the additional
/// received bytes will be discarded."
#[test]
fn bytes_beyond_the_receive_buffer_are_discarded() {
    let mut mcu = enabled(SPIM0, &[]);
    wire(&mut mcu, MOSI, MISO);
    program(&mut mcu, RX, 0xEEEE_EEEE);
    let first = start(&mut mcu, SPIM0, &[1, 2, 3, 4], 2);
    assert_eq!(event_cycle(&mut mcu, SPIM0 + ENDRX), first + 2 * BYTE);
    assert_eq!(event_cycle(&mut mcu, SPIM0 + END), first + 4 * BYTE);
    assert_eq!(word(&mcu, RX), 0xEEEE_0201);
    assert_eq!((mcu.get(SPIM0 + TXD_AMOUNT), mcu.get(SPIM0 + RXD_AMOUNT)), (4, 2));
}

/// Section 6.25.4: PTR and MAXCNT "can be updated and prepared for the next
/// transmission immediately after having received the STARTED event."
#[test]
fn the_buffers_can_be_changed_once_started() {
    let mut mcu = enabled(SPIM0, &[(SHORTS, 0)]);
    wire(&mut mcu, MOSI, MISO);
    start(&mut mcu, SPIM0, &[0x11], 1);
    assert_eq!(mcu.get(SPIM0 + STARTED), 1);
    mcu.set(SPIM0 + TXD_PTR, TX + 0x40);
    mcu.set(SPIM0 + RXD_PTR, RX + 0x40);
    event_cycle(&mut mcu, SPIM0 + END);
    assert_eq!(word(&mcu, RX), 0x11);
}

/// Section 6.25.1: "If the STOP task is triggered in the middle of a
/// transaction, SPIM will complete the transmission/reception of the current
/// byte before stopping." ENDTX and ENDRX come "even if" the buffers have not
/// ended.
#[test]
fn stop_ends_the_transaction_with_the_current_byte() {
    let mut mcu = enabled(SPIM0, &[]);
    wire(&mut mcu, MOSI, MISO);
    let first = start(&mut mcu, SPIM0, &[1, 2, 3, 4], 4);
    until(&mut mcu, first + BYTE + 10);
    mcu.set(SPIM0 + STOP, 1);
    assert_eq!(event_cycle(&mut mcu, SPIM0 + STOPPED), first + 2 * BYTE);
    for event in [ENDTX, ENDRX, END] {
        assert_eq!(mcu.get(SPIM0 + event), 1);
    }
    assert_eq!((mcu.get(SPIM0 + TXD_AMOUNT), mcu.get(SPIM0 + RXD_AMOUNT)), (2, 2));
    assert_eq!(word(&mcu, RX), 0x0201);
}

/// Section 6.25.1: "The STOPPED event is generated even if the STOP task is
/// triggered while there is no ongoing transaction."
#[test]
fn stop_without_a_transaction_gives_stopped() {
    let mut mcu = enabled(SPIM0, &[]);
    mcu.set(SPIM0 + STOP, 1);
    skip(&mut mcu, 2);
    assert_eq!((mcu.get(SPIM0 + STOPPED), mcu.get(SPIM0 + END)), (1, 0));
}

/// Section 6.25.1: "When the SUSPEND task is triggered, the SPI master will
/// complete transmitting and receiving the current ongoing byte before it is
/// suspended."
#[test]
fn suspend_waits_for_resume_after_the_current_byte() {
    let mut mcu = enabled(SPIM0, &[]);
    let first = start(&mut mcu, SPIM0, &[1, 2, 3], 0);
    until(&mut mcu, first + 10);
    mcu.set(SPIM0 + SUSPEND, 1);
    until(&mut mcu, first + BYTE + 1);
    assert_eq!(trace(&mut mcu, [SCK], 500), ["0".repeat(500)]);
    let resumed = mcu.cycles();
    mcu.set(SPIM0 + RESUME, 1);
    assert_eq!(event_cycle(&mut mcu, SPIM0 + END), resumed + 2 * BYTE);
}

/// A suspended transaction can be stopped.
#[test]
fn stop_ends_a_suspended_transaction() {
    let mut mcu = enabled(SPIM0, &[]);
    let first = start(&mut mcu, SPIM0, &[1, 2, 3], 0);
    mcu.set(SPIM0 + SUSPEND, 1);
    until(&mut mcu, first + 500);
    mcu.set(SPIM0 + STOP, 1);
    event_cycle(&mut mcu, SPIM0 + STOPPED);
    assert_eq!(mcu.get(SPIM0 + TXD_AMOUNT), 0);
}

/// 4413_679 v1.4 section 3.25, erratum 193: after a SUSPEND of SPIM3 in the
/// last byte, "EVENTS_END is not generated and SPIM3 stops working."
#[test]
fn suspending_spim3_in_its_last_byte_is_a_fault() {
    for (base, ok) in [(SPIM2, true), (SPIM3, false)] {
        let mut mcu = enabled(base, &[]);
        let first = start(&mut mcu, base, &[1, 2], 0);
        until(&mut mcu, first + BYTE + 10);
        assert_eq!(mcu.try_set(base + SUSPEND, 1).is_ok(), ok, "{base:#x}");
    }
}

/// Section 6.25.6.10: the shortcut END_START. With LIST of TXD, each
/// transaction sends the next buffer: the array list is "organized as a linear
/// array where items are located one after the other in RAM" (section 4.6.2).
#[test]
fn transactions_can_repeat_with_an_array_list() {
    let mut mcu = enabled(SPIM0, &[(TXD_LIST, 1), (SHORTS, 1 << 17)]);
    program(&mut mcu, TX, 0x4433_2211);
    mcu.set(SPIM0 + TXD_PTR, TX);
    mcu.set(SPIM0 + TXD_MAXCNT, 1);
    let first = mcu.cycles() + DELAY;
    mcu.set(SPIM0 + START, 1);
    for (n, byte) in [0x11, 0x22, 0x33].into_iter().enumerate() {
        until(&mut mcu, first + n as u64 * (BYTE + DELAY));
        let [mosi] = trace(&mut mcu, [MOSI], BYTE);
        let bits: String = mosi.chars().step_by(8).collect();
        assert_eq!(bits, format!("{byte:08b}"));
    }
}

/// The bits of INTENSET are those of the events. Section 4.2.4: SPIM0 has ID 3,
/// and SPIM3 ID 47.
#[test]
fn an_event_requests_the_interrupt() {
    for (base, irq) in [(SPIM0, 3), (SPIM1, 4), (SPIM2, 35), (SPIM3, 47)] {
        let mut mcu = enabled(base, &[(INTENSET, 1 << 6)]);
        start(&mut mcu, base, &[1], 0);
        assert!(!mcu.requested(irq), "{irq}");
        event_cycle(&mut mcu, base + END);
        assert!(mcu.requested(irq), "{irq}");
    }
}

/// Section 6.25.6.24: CSNDUR is the "minimum duration between edge of CSN and
/// edge of SCK at the start and the end of a transaction", in cycles of 64 MHz.
/// Section 6.25.6.25: CSN is active low, or active high with CSNPOL of 1.
#[test]
fn spim3_selects_the_slave_for_the_transaction() {
    for polarity in [0, 1] {
        let mut mcu = enabled(SPIM3, &[(PSEL_CSN, 16), (CSNPOL, polarity), (CSNDUR, 20)]);
        let [active, inactive] = if polarity == 0 { ["0", "1"] } else { ["1", "0"] };
        let first = start(&mut mcu, SPIM3, &[0xFF], 0);
        until(&mut mcu, first - 10);
        let [csn, sck] = trace(&mut mcu, [CSN, SCK], 10 + 20 + BYTE + 20 + 10);
        let selected = 20 + BYTE as usize + 20;
        assert_eq!(csn, inactive.repeat(10) + &active.repeat(selected) + &inactive.repeat(10));
        assert_eq!(sck.find('1'), Some(10 + 20 + 4));
        assert_eq!(sck.rfind('1'), Some(10 + 20 + BYTE as usize - 1));
    }
}

/// Section 6.25.6.24: "If END-START shortcut is used, minimum duration CSN will
/// stay high between transactions."
#[test]
fn csn_stays_high_for_csndur_between_repeated_transactions() {
    let settings = [(PSEL_CSN, 16), (CSNDUR, 200), (SHORTS, 1 << 17)];
    let mut mcu = enabled(SPIM3, &settings);
    let first = start(&mut mcu, SPIM3, &[0], 0);
    until(&mut mcu, first + 200 + BYTE + 200);
    let [csn] = trace(&mut mcu, [CSN], 300);
    assert_eq!(csn, "1".repeat(200) + &"0".repeat(100));
}

/// Section 6.25.2 and figure 165: "The D/CX line is set low during transmission
/// of command bytes and high during transmission of data bytes." Section
/// 6.25.6.27: "Value 0xF indicates that all bytes are command bytes."
#[test]
fn dcx_tells_commands_from_data() {
    for (count, wave) in [(0, "1111"), (1, "0111"), (3, "0001"), (15, "0000")] {
        let mut mcu = enabled(SPIM3, &[(PSELDCX, 17), (DCXCNT, count)]);
        assert_eq!(level(&mcu, DCX), Level::High);
        let first = start(&mut mcu, SPIM3, &[1, 2, 3, 4], 0) + 2;
        let bytes = (0..4).map(|byte| {
            until(&mut mcu, first + byte * BYTE + 10);
            if level(&mcu, DCX) == Level::High { '1' } else { '0' }
        });
        assert_eq!(bytes.collect::<String>(), wave);
        assert!(mcu.try_set(SPIM3 + DCXCNT, 1).is_err());
    }
}

/// Section 6.25.6.23: RXDELAY "specifies the number of 64 MHz clock cycles
/// delay from the sampling edge of SCK until the input serial data is sampled."
///
/// MISO has the middle of each bit wrong here, and is right two cycles later.
#[test]
fn rxdelay_moves_when_miso_is_read() {
    for (delay, byte) in [(0, 0x00), (1, 0x00), (2, 0xFF), (3, 0xFF)] {
        let mut mcu = enabled(SPIM3, &[(RXDELAY, delay), (CSNDUR, 0)]);
        let driver = bench(&mut mcu, MISO);
        mcu.sim.drive(driver, Drive::Low);
        let first = start(&mut mcu, SPIM3, &[0], 1);
        for bit in 0..8 {
            let middle = first + 8 * bit + 4;
            for (cycle, drive) in [(middle + 2, Drive::High), (middle + 4, Drive::Low)] {
                let at = mcu.time_of_cycle(cycle) - microsim_core::sim::Time::from_ns(5);
                mcu.driver_schedule(driver, drive, at);
            }
        }
        event_cycle(&mut mcu, SPIM3 + END);
        assert_eq!(word(&mcu, RX) & 0xFF, byte, "{delay}");
    }
}

/// At 32 Mbps a bit takes two cycles, and the default RXDELAY of two reads it
/// in the next one.
#[test]
fn spim3_receives_at_32_mbps() {
    let mut mcu = enabled(SPIM3, &[(FREQUENCY, 0x1400_0000), (RXDELAY, 1)]);
    wire(&mut mcu, MOSI, MISO);
    start(&mut mcu, SPIM3, &[0xA5, 0x3C, 0x81], 3);
    event_cycle(&mut mcu, SPIM3 + END);
    assert_eq!(word(&mcu, RX), 0x81_3CA5);
}

/// 4413_679 v1.4 section 3.17, erratum 174: "EVENTS_ENDRX and EVENTS_ENDTX of
/// SPIM3 have their connections to the PPI swapped."
#[test]
fn spim3_has_endrx_and_endtx_swapped_at_the_ppi() {
    const PPI: u32 = 0x4001_F000;
    const EGU0: u32 = 0x4001_4000;
    for (base, event) in [(SPIM2, ENDRX), (SPIM3, ENDTX)] {
        let mut mcu = enabled(base, &[]);
        mcu.set(PPI + 0x510, base + event);
        mcu.set(PPI + 0x514, EGU0);
        mcu.set(PPI + 0x504, 1);
        start(&mut mcu, base, &[1, 2], 1);
        let end = event_cycle(&mut mcu, base + ENDRX);
        until(&mut mcu, end + 5);
        assert_eq!(mcu.get(EGU0 + 0x100), 1, "{base:#x}");
        assert_eq!(mcu.get(base + ENDTX), 0);
    }
}

/// 4413_679 v1.4 section 3.27, erratum 195: the workaround writes 1 to
/// 0x4002F004 "after disabling the SPIM3".
#[test]
fn the_workaround_for_erratum_195_is_let_through() {
    let mut mcu = enabled(SPIM3, &[]);
    assert!(mcu.try_set(SPIM3 + 0x004, 1).is_err());
    mcu.set(SPIM3 + ENABLE, 0);
    mcu.set(SPIM3 + 0x004, 1);
}

/// The JEDEC ID of a flash chip, whose select is a pin of the GPIO.
#[test]
fn a_flash_chip_answers_with_its_id() {
    for base in [SPIM0, SPIM3] {
        let mut mcu = enabled(base, &[]);
        mcu.set(P0 + 0x508, 1 << 16);
        mcu.set(P0 + 0x518, 1 << 16);
        let [cs, clk, di, r#do, wp, hold] =
            [CSN, SCK, MOSI, MISO, "P0.20", "P0.21"].map(|pad| mcu.pad(pad).unwrap());
        for pin in [20, 21] {
            mcu.set(P0 + 0x700 + 4 * pin, 3 << 2);
        }
        let pins = w25q16jv::Pins { cs, clk, di, r#do, wp, hold };
        let rails = mcu.rails;
        let mut board = mcu.sim.component_build("U2", Some("W25Q16JV")).on(rails);
        w25q16jv::add(&mut board, pins, Part::Iq, Timing::MAX_3V0, &[]);
        skip(&mut mcu, 100);
        mcu.set(P0 + 0x50C, 1 << 16);
        start(&mut mcu, base, &[0x9F], 4);
        event_cycle(&mut mcu, base + END);
        mcu.set(P0 + 0x508, 1 << 16);
        assert_eq!(word(&mcu, RX) >> 8, 0x15_40EF, "{base:#x}");
    }
}

/// Section 6.25.6: SPIM0 to SPIM2 have no CSNPOL, D/CX, IFTIMING or CSN. On an
/// nRF52840-QIAA-D RXDELAY, CSNDUR and PSELDCX of SPIM0 read as 0 after a write
/// of 5. nrfx's driver writes CSNPOL too.
#[test]
fn only_spim3_has_its_registers() {
    let mut mcu = idle();
    for register in [RXDELAY, CSNDUR, CSNPOL, PSELDCX] {
        mcu.set(SPIM0 + register, 1);
        mcu.set(SPIM3 + register, 1);
        assert_eq!([SPIM0, SPIM3].map(|base| mcu.get(base + register)), [0, 1]);
    }
    assert!(mcu.try_get(SPIM0 + DCXCNT).is_err());
}

/// nrfx's driver writes the slaves of the RAM that the buffer is in to this
/// register, against erratum 198, and then what it read before. No document has
/// it. On an nRF52840-QIAA-D it read as 0.
#[test]
fn the_workaround_for_erratum_198_is_let_through() {
    const UNDOCUMENTED: u32 = 0x4000_0E00;
    let mut mcu = idle();
    assert_eq!(mcu.get(UNDOCUMENTED), 0);
    mcu.set(UNDOCUMENTED, 3);
    assert!(mcu.try_get(UNDOCUMENTED).is_err());
    mcu.set(UNDOCUMENTED, 0);
    assert_eq!(mcu.get(UNDOCUMENTED), 0);
}

/// The document does not define it. nRF52840-QIAA-D: after the END of a
/// transaction that was suspended in its last byte a RESUME did nothing.
#[test]
fn a_resume_without_a_suspend_does_nothing() {
    let mut mcu = enabled(SPIM0, &[]);
    mcu.set(SPIM0 + RESUME, 1);
    let first = start(&mut mcu, SPIM0, &[1], 0);
    mcu.set(SPIM0 + RESUME, 1);
    assert_eq!(event_cycle(&mut mcu, SPIM0 + END), first + BYTE);
}

/// What the document does not define.
#[test]
fn what_the_document_leaves_open_is_a_fault() {
    let mut mcu = idle();
    assert!(mcu.try_set(SPIM0 + START, 1).is_err());
    assert!(mcu.try_set(SPIM0 + ENABLE, 3).is_err());
    assert!(mcu.try_get(SPIM3 + STALLSTAT).is_err());
    let refused = |settings: &[(u32, u32)], writes: &[(u32, u32)]| {
        let mut mcu = enabled(SPIM0, settings);
        let mut writes = writes.iter();
        assert!(writes.any(|&(register, value)| mcu.try_set(SPIM0 + register, value).is_err()));
        assert_eq!(writes.count(), 0);
    };
    refused(&[(TXD_MAXCNT, 1)], &[(START, 1)]);
    refused(&[], &[(TXD_MAXCNT, 0x1_0000)]);
    refused(&[(CONFIG, 8)], &[(START, 1)]);
    refused(&[], &[(PSEL_SCK, 1)]);
    refused(&[], &[(SUSPEND, 1)]);

    refused(&[], &[(START, 1), (START, 1)]);
    refused(&[], &[(START, 1), (ENABLE, 0)]);
    refused(&[], &[(START, 1), (FREQUENCY, M8)]);
    refused(&[(PSEL_MISO, u32::MAX), (RXD_PTR, RX), (RXD_MAXCNT, 1)], &[(START, 1)]);
}
