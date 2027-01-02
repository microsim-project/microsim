//! What the auto-baud modes of an ATtiny1614's USART take from the line, and of
//! an ATtiny1627's for what is different on the tinyAVR 2-series. Section
//! numbers are DS40002204A's. BAUD is 640 before a sync field, which is 160
//! cycles for a bit.

use microsim_asm::avr_asm;
use microsim_core::param::Param;
use microsim_core::sim::net::Drive::{High, Low};

use crate::attiny3217;
use crate::xt::chip::Config;
use crate::xt::errata::Erratum;
use crate::xt::testing::{Bench, SLEEPER, assert_fault, config, config_two};

const RXDATAL: u32 = 0x800;
const RXDATAH: u32 = 0x801;
const TXDATAL: u32 = 0x802;
const STATUS: u32 = 0x804;
const CTRLA: u32 = 0x805;
const CTRLB: u32 = 0x806;
const CTRLC: u32 = 0x807;
const BAUD: u32 = 0x808;
const CTRLD: u32 = 0x80A;

const RXCIF: u8 = 1 << 7;
const DREIF: u8 = 1 << 5;
const ISFIF: u8 = 1 << 3;
const BDF: u8 = 1 << 1;
const WFB: u8 = 1 << 0;
const FERR: u8 = 1 << 2;
const PERR: u8 = 1 << 1;

const RXEN: u8 = 1 << 7;
const TXEN: u8 = 1 << 6;
const CLK2X: u8 = 1 << 1;
const GENAUTO: u8 = 2 << 1;
const LINAUTO: u8 = 3 << 1;

const RXD: &str = "PB3";

/// The cycles of a bit before a sync field, and of a break.
const BIT: u64 = 160;
const BREAK: u64 = 13 * BIT;

/// An idle chip that receives in the mode `rxmode`.
fn bench(config: Config, rxmode: u8) -> Bench {
    let mut mcu = Bench::with(config, SLEEPER);
    mcu.pin(RXD, High);
    mcu.run_for(10);
    mcu.put_word(BAUD, 640);
    mcu.put(CTRLB, RXEN | rxmode).unwrap();
    mcu.run_for(400);
    mcu
}

/// Have RXD low and high for the cycles of `holds`, in turn.
fn hold(mcu: &mut Bench, holds: &[u64]) {
    for (at, &cycles) in holds.iter().enumerate() {
        mcu.pin(RXD, if at % 2 == 0 { Low } else { High });
        mcu.run_for(cycles);
    }
}

/// Send the frame of `data` with bits of `bit` cycles.
fn send(mcu: &mut Bench, bit: u64, data: u8) {
    for n in 0..10 {
        let high = (u16::from(data) << 1 | 1 << 9) >> n & 1 != 0;
        mcu.pin(RXD, if high { High } else { Low });
        mcu.run_for(bit);
    }
}

/// Send a break, and the sync field with bits of `bit` cycles.
fn synchronise(mcu: &mut Bench, bit: u64) {
    hold(mcu, &[BREAK, 2 * BIT]);
    send(mcu, bit, 0x55);
}

/// RXDATAH and RXDATAL.
fn data(mcu: &mut Bench) -> (u8, u8) {
    (mcu.get(RXDATAH), mcu.get(RXDATAL))
}

/// The cycles after the sync field began at which STATUS gets `flag`, while it
/// has bits of `bit` cycles.
fn flag_after(mcu: &mut Bench, flag: u8) -> Option<u64> {
    let start = mcu.cycles();
    hold(mcu, &[BIT]);
    for at in 1..11 {
        mcu.pin(RXD, if at % 2 == 0 && at < 9 { Low } else { High });
        for _ in 0..BIT {
            if mcu.get(STATUS) & flag != 0 {
                return Some(mcu.cycles() - start);
            }
            mcu.run_for(1);
        }
    }
    None
}

/// Section 24.3.3.2.5: the cycles of the eight bits of the sync field are "in
/// effect the new BAUD register value", which has 16 samples of BAUD / 64
/// cycles for a bit. Section 24.5.5: BDF is set after it, and "automatically
/// cleared when the next data are received".
#[test]
fn a_sync_field_sets_the_baud_rate() {
    for bit in [16, 25, 80, 160, 1000] {
        let mut mcu = bench(config(), GENAUTO);
        synchronise(&mut mcu, bit);
        assert_eq!((mcu.get(STATUS), mcu.get_word(BAUD)), (DREIF | BDF, 4 * bit as u16));
        send(&mut mcu, bit, 0xA3);
        assert_eq!(mcu.get(STATUS), DREIF | RXCIF);
        assert_eq!(data(&mut mcu), (RXCIF, 0xA3), "bits of {bit} cycles");
    }
}

/// BDF is set at the last falling edge in GENAUTO mode, and after the last bit
/// in LINAUTO mode, as in Microchip's simulator. A 1 clears it: section 24.5.5.
#[test]
fn the_break_is_detected_after_the_sync_field() {
    for (rxmode, bits) in [(GENAUTO, 8), (LINAUTO, 9)] {
        let mut mcu = bench(config(), rxmode);
        hold(&mut mcu, &[BREAK, 2 * BIT]);
        let after = flag_after(&mut mcu, BDF).unwrap();
        assert!((1..8).contains(&(after - bits * BIT)), "{after}");
        mcu.put(STATUS, BDF).unwrap();
        assert_eq!(mcu.get(STATUS), DREIF);
    }
}

/// Section 24.3.3.2.5: a valid BAUD is "0x0064 - 0xFFFF". Section 24.3.2.2.1
/// has 64 as the least, and so has Microchip's simulator here, so that 0x0064
/// is taken for a slip. Section 24.5.5: ISFIF is set if there is none, and the
/// baud rate stays.
#[test]
fn a_sync_field_too_fast_or_too_slow_is_inconsistent() {
    for (bit, baud) in [(15, None), (16, Some(64)), (16_383, Some(65_532)), (16_400, None)] {
        let mut mcu = bench(config(), GENAUTO);
        synchronise(&mut mcu, bit);
        let (flag, expected) = baud.map_or((ISFIF, 640), |baud| (BDF, baud));
        assert_eq!((mcu.get(STATUS), mcu.get_word(BAUD)), (DREIF | flag, expected), "{bit}");
    }
}

/// Section 24.5.5: "The break detector has a fixed threshold of 11 bits low".
/// Section 24.3.3.2.5 has "12 or more consecutive low cycles" instead. It is 11
/// bits in Microchip's simulator, whatever the format. A shorter one is a frame
/// with an error.
#[test]
fn a_break_is_low_for_eleven_bits() {
    for (rxmode, ctrlc) in [(GENAUTO, 0x03), (LINAUTO, 0x03), (GENAUTO, 0x02), (GENAUTO, 0x0B)] {
        for (low, is_break) in [(11 * BIT - 20, false), (11 * BIT + 20, true)] {
            let mut mcu = bench(config(), rxmode);
            mcu.put(CTRLC, ctrlc).unwrap();
            hold(&mut mcu, &[low, 2 * BIT]);
            let high = if rxmode == LINAUTO { 1 } else { 0 };
            if is_break {
                assert_eq!(mcu.get(STATUS), DREIF);
            } else {
                assert_eq!(data(&mut mcu), (RXCIF | FERR | high, 0));
            }
            send(&mut mcu, BIT, 0x55);
            let flags = mcu.get(STATUS) & (BDF | RXCIF);
            assert_eq!(flags, if is_break { BDF } else { RXCIF });
        }
    }
}

/// A break can begin within a frame, which then has an error, as in Microchip's
/// simulator.
#[test]
fn a_break_within_a_frame_is_detected() {
    let mut mcu = bench(config(), GENAUTO);
    hold(&mut mcu, &[BIT, BIT, 9 * BIT]);
    assert_eq!(data(&mut mcu), (RXCIF | FERR, 0x01));
    hold(&mut mcu, &[3 * BIT, 2 * BIT]);
    send(&mut mcu, 100, 0x55);
    assert_eq!((mcu.get(STATUS), mcu.get_word(BAUD)), (DREIF | BDF, 400));
}

/// The frames that come without a break are received as in normal mode, as in
/// Microchip's simulator.
#[test]
fn frames_without_a_break_are_received() {
    let mut mcu = bench(config(), GENAUTO);
    send(&mut mcu, BIT, 0x55);
    send(&mut mcu, BIT, 0xA3);
    assert_eq!([data(&mut mcu), data(&mut mcu)], [(RXCIF, 0x55), (RXCIF, 0xA3)]);
}

/// Section 24.5.5: WFB has "the next low and high transition on the RxD line"
/// as a break, and "will always read '0'".
#[test]
fn a_wait_for_a_break_takes_one_of_any_length() {
    for low in [20, BREAK] {
        let mut mcu = bench(config(), GENAUTO);
        mcu.put(STATUS, WFB).unwrap();
        assert_eq!(mcu.get(STATUS), DREIF);
        mcu.run_for(100);
        hold(&mut mcu, &[low, 20]);
        send(&mut mcu, 20, 0x55);
        assert_eq!((mcu.get(STATUS), mcu.get_word(BAUD)), (DREIF | BDF, 80));
        send(&mut mcu, 20, 0xA3);
        assert_eq!(data(&mut mcu), (RXCIF, 0xA3));
        // It is for one break alone.
        hold(&mut mcu, &[20, 180]);
        assert_eq!(data(&mut mcu), (RXCIF, 0xFF));
    }
}

/// Section 24.5.2 of DS40002234B, and of DS40002205A: bit 8 is "cleared if the
/// received data are in the protected identifier field and is otherwise set".
#[test]
fn lin_mode_tells_the_identifier_from_the_response() {
    let mut mcu = bench(config(), LINAUTO);
    synchronise(&mut mcu, BIT);
    send(&mut mcu, BIT, 0xA3);
    send(&mut mcu, BIT, 0x11);
    assert_eq!([data(&mut mcu), data(&mut mcu)], [(RXCIF, 0xA3), (RXCIF | 1, 0x11)]);
}

/// Section 24.3.4.1: with parity on, P0 and P1 of the identifier are checked,
/// whichever parity is chosen, and nothing else is.
#[test]
fn lin_mode_checks_the_parity_of_the_identifier_alone() {
    // P0 is the exclusive-or of ID0, 1, 2 and 4, and P1 is not that of ID1, 3,
    // 4 and 5.
    for (identifier, is_right) in
        [(0x80, true), (0xC1, true), (0x42, true), (0x7D, true), (0x00, false), (0xC2, false)]
    {
        for ctrlc in [0x23, 0x33] {
            let mut mcu = bench(config(), LINAUTO);
            mcu.put(CTRLC, ctrlc).unwrap();
            synchronise(&mut mcu, BIT);
            for _ in 0..2 {
                // With a parity bit of 1, as of the stop bit.
                send(&mut mcu, BIT, identifier);
                mcu.run_for(BIT);
            }
            let error = if is_right { 0 } else { PERR };
            assert_eq!(data(&mut mcu), (RXCIF | error, identifier));
            assert_eq!(data(&mut mcu), (RXCIF | 1, identifier));
        }
    }
}

/// Section 24.3.3.2.5: "If the received synchronization field character is not
/// 0x55, ISFIF is set, and the baud rate is unchanged."
#[test]
fn another_character_than_0x55_is_inconsistent_in_lin_mode() {
    let mut mcu = bench(config(), LINAUTO);
    hold(&mut mcu, &[BREAK, 2 * BIT]);
    send(&mut mcu, BIT, 0xA3);
    assert_eq!((mcu.get(STATUS), mcu.get_word(BAUD)), (DREIF | ISFIF, 640));
    // In generic mode, "any SYNC character that gives a valid BAUD rate will be
    // accepted": section 24.5.7. The fourth falling edge after the start bit of
    // 0xA3 is in the next character.
    let mut generic = bench(config(), GENAUTO);
    hold(&mut generic, &[BREAK, 2 * BIT]);
    send(&mut generic, BIT, 0xA3);
    send(&mut generic, BIT, 0xA3);
    assert_eq!((generic.get(STATUS), generic.get_word(BAUD)), (DREIF | BDF, 1040));
}

/// Section 24.5.6: ABEIE has ISFIF request the interrupt RXC.
#[test]
fn an_inconsistent_sync_field_requests_an_interrupt() {
    for (enable, count) in [(0, 0), (1 << 2, 1)] {
        let mut mcu = Bench::new(avr_asm!(
            mcu = "attiny1614",
            "
            .org 0
                jmp main
            .org 108
                inc r20
                ldi r16, 8
                sts 0x804, r16
                reti
            main:
                sei
                rjmp .-2
            "
        ));
        mcu.pin(RXD, High);
        mcu.run_for(20);
        mcu.put_word(BAUD, 640);
        mcu.set(&[(CTRLA, enable), (CTRLB, RXEN | LINAUTO)]);
        hold(&mut mcu, &[BREAK, 2 * BIT]);
        send(&mut mcu, BIT, 0xA3);
        assert_eq!(mcu.r(20), count);
    }
}

/// Whether a sync field with low bits of `low` cycles and high ones of `high`
/// is consistent in LINAUTO mode.
fn is_consistent(mut mcu: Bench, low: u64, high: u64) -> bool {
    hold(&mut mcu, &[BREAK, 2 * BIT]);
    hold(&mut mcu, &[low, high, low, high, low, high, low, high, low, 1600]);
    let flags = mcu.get(STATUS) & (BDF | ISFIF);
    assert!([BDF, ISFIF].contains(&flags), "{flags:#x}");
    flags == BDF
}

/// Section 24.5.7: "every two bits falls within 32 ±6 baud samples", which are
/// 10 cycles here. DS40002234B section 24.5.11: ABW chooses the window.
///
/// Microchip's simulator refuses the most of each window already, which the
/// documents have in it.
#[test]
fn the_window_of_the_sync_field_is_chosen() {
    for (abw, samples) in [(0, 6), (1, 5), (2, 7), (3, 8)] {
        for (pair, is_right) in [
            (320 - 10 * samples, true),
            (320 - 10 * samples - 2, false),
            (320 + 10 * samples, true),
            (320 + 10 * samples + 2, false),
        ] {
            let mut mcu = bench(config_two(), LINAUTO);
            mcu.put(CTRLD, abw << 6).unwrap();
            assert_eq!(is_consistent(mcu, pair / 2, pair / 2), is_right, "ABW {abw}, {pair}");
        }
    }
}

/// DS80000886C section 2.11.2: "the USART validates each bit to be within ±15%
/// instead of the time between falling edges". The ATtiny3217 has the erratum
/// at revision A and not at C: DS80000887C section 2.10.4.
///
/// Microchip's simulator takes bits from 12.5 to 18 of 16 samples, where ±15%
/// is from 13.6 to 18.4.
#[test]
fn with_the_erratum_each_bit_of_the_sync_field_is_measured() {
    let of = |revision| {
        let config = Config::new(attiny3217::device()).revision(revision).unwrap();
        bench(config.params(Param::Typical).skip_start_up(), LINAUTO)
    };
    for (low, is_right) in [(136, true), (184, true), (134, false), (186, false), (110, false)] {
        assert_eq!(is_consistent(bench(config(), LINAUTO), low, 320 - low), is_right, "{low}");
        assert_eq!(is_consistent(of("A"), low, 320 - low), is_right, "{low}");
        assert!(is_consistent(of("C"), low, 320 - low), "{low}");
        let without = config().without(Erratum::UsartSyncField);
        assert!(is_consistent(bench(without, LINAUTO), low, 320 - low), "{low}");
    }
}

/// A break in place of the sync field, or within it, is taken for one in
/// LINAUTO mode, as in Microchip's simulator. In GENAUTO mode it is part of the
/// sync field.
#[test]
fn another_break_starts_the_sync_field_anew_in_lin_mode() {
    for before in [&[BREAK, 2 * BIT][..], &[BREAK, 2 * BIT, BIT, BIT]] {
        let mut mcu = bench(config_two(), LINAUTO);
        hold(&mut mcu, before);
        synchronise(&mut mcu, 150);
        assert_eq!((mcu.get(STATUS), mcu.get_word(BAUD)), (DREIF | BDF, 600));
    }
}

/// Section 24.5.5: a 1 for ISFIF "will clear the flag and bring the USART back
/// to Idle state". In Microchip's simulator it then takes a break, and no frame
/// without one, which is not documented.
#[test]
fn a_cleared_error_has_the_receiver_wait_for_a_break() {
    let mut mcu = bench(config(), LINAUTO);
    synchronise(&mut mcu, 200);
    send(&mut mcu, BIT, 0xA3);
    synchronise(&mut mcu, BIT);
    assert_eq!(mcu.get(STATUS), DREIF | ISFIF);
    mcu.put(STATUS, ISFIF).unwrap();
    send(&mut mcu, BIT, 0xA3);
    assert_eq!(mcu.get(STATUS), DREIF);
    synchronise(&mut mcu, BIT);
    assert_eq!(mcu.get(STATUS), DREIF | BDF);
    send(&mut mcu, BIT, 0xA3);
    assert_eq!(data(&mut mcu), (RXCIF, 0xA3));
}

/// DS80000902F section 2.8.3: "Clearing the flag does not re-enable the USART
/// Receiver", but disabling and enabling it does. In Microchip's simulator a
/// break does too once the flag is cleared.
#[test]
fn with_the_erratum_the_receiver_is_deaf_after_an_error() {
    for rxmode in [GENAUTO, LINAUTO] {
        let mut mcu = bench(config_two(), rxmode);
        synchronise(&mut mcu, 15);
        mcu.run_for(400);
        assert_eq!(mcu.get(STATUS), DREIF | ISFIF);
        mcu.put(STATUS, ISFIF).unwrap();
        synchronise(&mut mcu, BIT);
        send(&mut mcu, BIT, 0xA3);
        assert_eq!(mcu.get(STATUS), DREIF);
        mcu.set(&[(CTRLB, rxmode), (CTRLB, RXEN | rxmode)]);
        send(&mut mcu, BIT, 0xA3);
        assert_eq!(mcu.get(STATUS), DREIF | RXCIF);
        assert_eq!(mcu.get(RXDATAL), 0xA3);
    }
}

/// Section 24.5.7: "disabling the receiver will reset the auto-baud detection
/// logic".
#[test]
fn disabling_the_receiver_ends_a_sync_field() {
    for rxmode in [GENAUTO, LINAUTO] {
        let mut mcu = bench(config(), rxmode);
        hold(&mut mcu, &[BREAK, 2 * BIT, BIT, BIT]);
        mcu.set(&[(CTRLB, rxmode), (CTRLB, RXEN | rxmode)]);
        send(&mut mcu, BIT, 0x55);
        assert_eq!((mcu.get(STATUS), mcu.get(RXDATAL)), (DREIF | RXCIF, 0x55));
    }
}

/// Sections 24.3.3.2.5 and 24.5.7: WFB is for GENAUTO mode, and the auto-baud
/// modes for asynchronous mode.
#[test]
fn what_does_not_go_together_faults() {
    for (ctrlb, text) in [
        (RXEN, "a wait for a break other than in generic"),
        (RXEN | CLK2X, "a wait for a break other than in generic"),
        (RXEN | LINAUTO, "a wait for a break other than in generic"),
        (GENAUTO, "a wait for a break while the receiver is off"),
    ] {
        let mut mcu = bench(config(), 0);
        mcu.put(CTRLB, ctrlb).unwrap();
        assert_fault(&mcu.put(STATUS, WFB).unwrap_err(), "USART0", text);
    }
    for ctrlc in [0x43, 0x83, 0xC0] {
        for rxmode in [GENAUTO, LINAUTO] {
            let mut mcu = bench(config(), rxmode);
            let fault = mcu.put(CTRLC, ctrlc).unwrap_err();
            assert_fault(&fault, "USART0", "an auto-baud mode other than in asynchronous mode");
        }
    }
    let mut mcu = bench(config(), GENAUTO);
    mcu.put(CTRLB, RXEN | TXEN | GENAUTO).unwrap();
    hold(&mut mcu, &[BREAK, 2 * BIT]);
    hold(&mut mcu, &[100, 100, 100, 100, 100, 100, 100, 90]);
    mcu.put(TXDATAL, 0).unwrap();
    mcu.pin(RXD, Low);
    assert_fault(&mcu.fault(), "USART0", "a sync field that changes the baud rate while");
}
