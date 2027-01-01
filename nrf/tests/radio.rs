//! The RADIO. 4413_417 v1.11 section 6.20.

use microsim_core::peripheral::Reset;
use microsim_core::sim::air::{Carrier, Modulation, Transmission};
use microsim_core::sim::{Id, Time};
use microsim_core::units::Frequency;
use microsim_core::{Finding, FindingKind};
use microsim_devices::radio::{Bits, Radio};
use microsim_loader::Segment;
use microsim_nrf::nrf52840::{Config, Mcu, Standalone, device};

use crate::chip::{Bus, bytes, bytes_set, crystal_place, idle, skip, until, wait};

const RADIO: u32 = 0x4000_1000;
const TXEN: u32 = RADIO;
const RXEN: u32 = RADIO + 0x004;
const START: u32 = RADIO + 0x008;
const STOP: u32 = RADIO + 0x00C;
const DISABLE: u32 = RADIO + 0x010;
const READY: u32 = RADIO + 0x100;
const ADDRESS: u32 = RADIO + 0x104;
const PAYLOAD: u32 = RADIO + 0x108;
const END: u32 = RADIO + 0x10C;
const DISABLED: u32 = RADIO + 0x110;
const CRCOK: u32 = RADIO + 0x130;
const CRCERROR: u32 = RADIO + 0x134;
const TXREADY: u32 = RADIO + 0x154;
const RXREADY: u32 = RADIO + 0x158;
const PHYEND: u32 = RADIO + 0x16C;
const SHORTS: u32 = RADIO + 0x200;
const INTENSET: u32 = RADIO + 0x304;
const CRCSTATUS: u32 = RADIO + 0x400;
const RXMATCH: u32 = RADIO + 0x408;
const RXCRC: u32 = RADIO + 0x40C;
const PDUSTAT: u32 = RADIO + 0x414;
const PACKETPTR: u32 = RADIO + 0x504;
const FREQUENCY: u32 = RADIO + 0x508;
const TXPOWER: u32 = RADIO + 0x50C;
const MODE: u32 = RADIO + 0x510;
const PCNF0: u32 = RADIO + 0x514;
const PCNF1: u32 = RADIO + 0x518;
const BASE0: u32 = RADIO + 0x51C;
const BASE1: u32 = RADIO + 0x520;
const PREFIX0: u32 = RADIO + 0x524;
const TXADDRESS: u32 = RADIO + 0x52C;
const RXADDRESSES: u32 = RADIO + 0x530;
const CRCCNF: u32 = RADIO + 0x534;
const CRCPOLY: u32 = RADIO + 0x538;
const CRCINIT: u32 = RADIO + 0x53C;
const STATE: u32 = RADIO + 0x550;
const DATAWHITEIV: u32 = RADIO + 0x554;
const MODECNF0: u32 = RADIO + 0x650;
const POWER: u32 = RADIO + 0xFFC;

const HFCLKSTART: u32 = 0x4000_0000;
const HFCLKSTOP: u32 = 0x4000_0004;
const HFCLKSTARTED: u32 = 0x4000_0100;

/// The values of STATE (section 6.20.14.62).
const DISABLED_STATE: u32 = 0;
const RX_RU: u32 = 1;
const RX_IDLE: u32 = 2;
const RX: u32 = 3;
const TX_RU: u32 = 9;
const TX_IDLE: u32 = 10;
const TX: u32 = 11;
const TX_DISABLE: u32 = 12;

/// SHORTS.
const READY_START: u32 = 1;
const END_DISABLE: u32 = 1 << 1;
const DISABLED_TXEN: u32 = 1 << 2;
const END_START: u32 = 1 << 5;

/// The modes of section 6.20.14.48.
const NRF_1M: u32 = 0;
const NRF_2M: u32 = 1;
const BLE_1M: u32 = 3;
const BLE_2M: u32 = 4;

/// Where the packets are.
const PACKET: u32 = 0x2000_1000;

/// The cycles of a microsecond, which is a bit at 1 Mbit/s.
const US: u64 = 64;

/// The advertising packet of a test: S0, LENGTH and the payload.
const SENT: [u8; 10] = [0x42, 8, 1, 2, 3, 4, 5, 6, 0xAA, 0x55];

/// How many bits of `SENT` there are up to the address, the payload and the
/// CRC, with the preamble of 8 bits.
const TO_ADDRESS: u64 = 40;
const TO_PAYLOAD: u64 = TO_ADDRESS + 80;
const TO_END: u64 = TO_PAYLOAD + 24;

/// Put a 32 MHz crystal on the board of `mcu`, and run from it.
fn hfxo_run(mcu: &mut Standalone) {
    crystal_place(mcu, ["XC1", "XC2"], 32_000_000, None);
    mcu.set(HFCLKSTART, 1);
    wait(mcu, Time::from_ms(5));
    assert_eq!(mcu.get(HFCLKSTARTED), 1);
}

/// Set the RADIO up for the advertising channel 37 of Bluetooth Low Energy, as
/// 2402 MHz, with the packets at [`PACKET`]. The values are those of the
/// Bluetooth Core Specification.
fn ble_set(mcu: &mut Standalone) {
    for (register, value) in [
        (MODE, BLE_1M),
        (FREQUENCY, 2),
        // S0 of a byte and a LENGTH of 8 bits.
        (PCNF0, 8 | 1 << 8),
        // Up to 37 bytes, a base address of 3, and whitening.
        (PCNF1, 37 | 3 << 16 | 1 << 25),
        (BASE0, 0x89BE_D600),
        (PREFIX0, 0x8E),
        (TXADDRESS, 0),
        (RXADDRESSES, 1),
        (CRCCNF, 3 | 1 << 8),
        (CRCPOLY, 0x65B),
        (CRCINIT, 0x55_5555),
        (DATAWHITEIV, 37),
        (PACKETPTR, PACKET),
    ] {
        mcu.set(register, value);
    }
}

/// A chip with its HFXO running, set up by [`ble_set`].
fn chip() -> Standalone {
    let mut mcu = idle();
    hfxo_run(&mut mcu);
    ble_set(&mut mcu);
    mcu
}

/// One that is ready to send `SENT`.
fn sender() -> Standalone {
    let mut mcu = chip();
    bytes_set(&mut mcu, PACKET, &SENT);
    mcu.set(TXEN, 1);
    skip(&mut mcu, 140 * US);
    assert_eq!(mcu.get(STATE), TX_IDLE);
    mcu
}

/// One that is set up by `set` besides, and then waits for a packet.
fn receiver_of(set: impl FnOnce(&mut Standalone)) -> Standalone {
    let mut mcu = chip();
    set(&mut mcu);
    mcu.set(SHORTS, READY_START);
    mcu.set(RXEN, 1);
    skip(&mut mcu, 140 * US);
    assert_eq!(mcu.get(STATE), RX);
    mcu
}

fn receiver() -> Standalone {
    receiver_of(|_| ())
}

/// ADDRESS, PAYLOAD, END, CRCOK and CRCERROR.
fn events(mcu: &mut Standalone) -> [u32; 5] {
    [ADDRESS, PAYLOAD, END, CRCOK, CRCERROR].map(|event| mcu.get(event))
}

const WHOLE: [u32; 5] = [1, 1, 1, 1, 0];
const BROKEN: [u32; 5] = [1, 1, 1, 0, 1];
const NONE: [u32; 5] = [0; 5];

const CARRIER: Carrier = Carrier {
    frequency: Frequency::from_mhz(2_402),
    power: 0,
    modulation: Modulation::Gfsk { deviation: Frequency::from_khz(250) },
    rate: Frequency::from_mhz(1),
};

/// A bit of the whitening of `state`, by figure 114: position 6 is the highest
/// bit here.
fn whitening(state: &mut u8) -> bool {
    let out = *state >> 6 & 1;
    *state = *state << 1 & 0x7F | out;
    *state ^= out << 4;
    out == 1
}

/// The bits of `fields` and their CRC as the Bluetooth Core Specification has
/// them on channel 37, after the preamble and the access address.
fn ble_bits(fields: &[u8]) -> Bits {
    let bits = Bits::new().low_first(0xAA, 8).low_first(0x8E89_BED6, 32);
    let data = fields.iter().fold(Bits::new(), |bits, &byte| bits.low_first(byte.into(), 8));
    let mut crc = 0x55_5555_u32;
    for &bit in &data.0 {
        let feeds_back = (crc >> 23 & 1 == 1) != bit;
        crc = crc << 1 & 0xFF_FFFF;
        if feeds_back {
            crc ^= 0x65B;
        }
    }
    // Position 0 is 1, and then comes the channel, the highest bit first.
    let mut state = 1;
    for bit in (0..6).rev() {
        state |= (37 >> bit & 1) << (6 - bit);
    }
    let whitened = data.high_first(crc.into(), 24).0;
    let whitened = whitened.into_iter().map(|bit| bit != whitening(&mut state));
    Bits(bits.0.into_iter().chain(whitened).collect())
}

/// All bits of `sent`.
fn bits_of(sent: &Transmission) -> Bits {
    Bits(sent.runs.iter().flat_map(|run| (0..run.count()).map(|bit| run.bit(bit))).collect())
}

/// The findings of `mcu` of this `kind`.
fn findings(mcu: &Standalone, kind: FindingKind) -> Vec<&'static str> {
    let of_kind = |finding: &&Finding| finding.kind == kind;
    mcu.sim.findings().iter().filter(of_kind).map(|finding| finding.by).collect()
}

/// Send `bits` on `carrier` from another radio, 10 µs from now, and run until
/// 20 µs after the last.
fn hear(mcu: &mut Standalone, carrier: Carrier, bits: &Bits) -> Radio {
    let radio = Radio::new(&mut mcu.sim, "TX");
    hear_from(mcu, radio, carrier, bits);
    radio
}

fn hear_from(mcu: &mut Standalone, radio: Radio, carrier: Carrier, bits: &Bits) {
    let at = mcu.now() + Time::from_us(10);
    radio.send(&mut mcu.sim, at, carrier, bits);
    wait(mcu, Time::from_us(30 + bits.0.len() as u64));
}

/// Section 6.20.6 and figure 117, and section 6.20.15.8: READY comes tTXEN
/// after TXEN, 140 µs, or 40 µs with the fast ramp-up.
#[test]
fn ramping_up_to_send_takes_140_us_or_40() {
    for (modecnf0, us) in [(0x200, 140), (0x201, 40)] {
        let mut mcu = chip();
        mcu.set(MODECNF0, modecnf0);
        assert_eq!(mcu.get(STATE), DISABLED_STATE);
        let start = mcu.cycles();
        mcu.set(TXEN, 1);
        until(&mut mcu, start + us * US - 1);
        assert_eq!([mcu.get(STATE), mcu.get(READY)], [TX_RU, 0]);
        assert_eq!(mcu.sim.air().transmissions(), []);
        until(&mut mcu, start + us * US);
        assert_eq!([STATE, READY, TXREADY, RXREADY].map(|at| mcu.get(at)), [TX_IDLE, 1, 1, 0]);
    }
}

/// Section 6.20.7 and figure 120, and section 6.20.15.8.
#[test]
fn ramping_up_to_receive_takes_140_us_or_40() {
    for (modecnf0, us) in [(0x200, 140), (0x201, 40)] {
        let mut mcu = chip();
        mcu.set(MODECNF0, modecnf0);
        let start = mcu.cycles();
        mcu.set(RXEN, 1);
        until(&mut mcu, start + us * US - 1);
        assert_eq!([mcu.get(STATE), mcu.get(READY)], [RX_RU, 0]);
        until(&mut mcu, start + us * US);
        assert_eq!([STATE, READY, TXREADY, RXREADY].map(|at| mcu.get(at)), [RX_IDLE, 1, 0, 1]);
    }
}

/// Section 6.20.15.8: tTXDIS is 6 µs at 1 Mbit/s and 4 µs at 2 Mbit/s. The
/// carrier is on until DISABLED (figure 117).
#[test]
fn disabling_the_transmitter_takes_6_us_or_4() {
    for (mode, us) in [(BLE_1M, 6), (NRF_1M, 6), (BLE_2M, 4), (NRF_2M, 4)] {
        let mut mcu = chip();
        mcu.set(MODE, mode);
        mcu.set(TXEN, 1);
        skip(&mut mcu, 140 * US);
        let start = mcu.cycles();
        mcu.set(DISABLE, 1);
        until(&mut mcu, start + us * US - 1);
        assert_eq!([mcu.get(STATE), mcu.get(DISABLED)], [TX_DISABLE, 0]);
        assert_eq!(mcu.sim.air().transmissions()[0].end, None);
        until(&mut mcu, start + us * US);
        assert_eq!([mcu.get(STATE), mcu.get(DISABLED)], [DISABLED_STATE, 1]);
        skip(&mut mcu, 1);
        let end = mcu.time_of_cycle(start + us * US);
        assert_eq!(mcu.sim.air().transmissions()[0].end, Some(end));
    }
}

/// Section 6.20.15.8: tRXDIS is 0.
#[test]
fn disabling_the_receiver_takes_no_time() {
    let mut mcu = receiver();
    mcu.set(DISABLE, 1);
    assert_eq!([mcu.get(STATE), mcu.get(DISABLED)], [DISABLED_STATE, 1]);
}

/// Sections 6.20.1, 6.20.3 and 6.20.4, against the bits that the Bluetooth Core
/// Specification gives for the packet.
#[test]
fn a_packet_of_bluetooth_is_on_the_air_as_its_specification_says() {
    let mut mcu = sender();
    mcu.set(START, 1);
    skip(&mut mcu, 200 * US);
    let [sent] = mcu.sim.air().transmissions() else { panic!("one was sent") };
    assert_eq!(sent.carrier, CARRIER);
    assert_eq!(bits_of(sent), ble_bits(&SENT));
    assert_eq!(sent.runs.len(), 1);
}

/// Figure 117: ADDRESS, PAYLOAD and END come after the last bits of what they
/// name. Then the RADIO is idle.
#[test]
fn the_events_of_a_sender_follow_its_bits() {
    let mut mcu = sender();
    let start = mcu.cycles();
    mcu.set(START, 1);
    assert_eq!(mcu.get(STATE), TX);
    for (bits, after) in
        [(TO_ADDRESS, [1, 0, 0, 0, 0]), (TO_PAYLOAD, [1, 1, 0, 0, 0]), (TO_END, [1, 1, 1, 0, 0])]
    {
        let before = events(&mut mcu);
        until(&mut mcu, start + bits * US - 1);
        assert_eq!(events(&mut mcu), before, "{bits}");
        until(&mut mcu, start + bits * US);
        assert_eq!(events(&mut mcu), after, "{bits}");
    }
    assert_eq!([mcu.get(STATE), mcu.get(PHYEND)], [TX_IDLE, 0]);
}

/// Section 6.20.14.48: a bit takes half a microsecond at 2 Mbit/s. The preamble
/// of Ble_2Mbit has 16 bits (section 6.20.1).
#[test]
fn a_packet_at_2_mbit_takes_half_the_time() {
    let mut mcu = chip();
    bytes_set(&mut mcu, PACKET, &SENT);
    mcu.set(MODE, BLE_2M);
    mcu.set(PCNF0, 8 | 1 << 8 | 1 << 24);
    mcu.set(SHORTS, READY_START);
    mcu.set(TXEN, 1);
    skip(&mut mcu, 140 * US);
    let start = mcu.cycles();
    until(&mut mcu, start + (TO_END + 8) * US / 2 - 1);
    assert_eq!(mcu.get(END), 0);
    until(&mut mcu, start + (TO_END + 8) * US / 2 + 1);
    assert_eq!(mcu.get(END), 1);
    let sent = &mcu.sim.air().transmissions()[0];
    let modulation = Modulation::Gfsk { deviation: Frequency::from_khz(500) };
    assert_eq!(sent.carrier, Carrier { modulation, rate: Frequency::from_mhz(2), ..CARRIER });
    let all = bits_of(sent);
    assert_eq!(all.bytes(0)[..2], [0xAA, 0xAA]);
    assert_eq!(all.0[16..], ble_bits(&SENT).0[8..]);
}

/// Sections 6.20.14.46 and 6.20.14.47.
#[test]
fn the_carrier_has_the_frequency_and_the_power_of_the_registers() {
    for (frequency, mhz, txpower, dbm) in [
        (0, 2_400, 8, 8),
        (100, 2_500, 0xFC, -4),
        (0x100, 2_360, 0xD8, -40),
        // Deprecated, and -40 dBm in spite of its value.
        (0x164, 2_460, 0xE2, -40),
    ] {
        let mut mcu = chip();
        mcu.set(FREQUENCY, frequency);
        mcu.set(TXPOWER, txpower);
        mcu.set(TXEN, 1);
        skip(&mut mcu, 141 * US);
        let carrier = mcu.sim.air().transmissions()[0].carrier;
        assert_eq!((carrier.frequency, carrier.power), (Frequency::from_mhz(mhz), dbm));
    }
}

/// Section 6.20.6 and figure 118: with READY_START and END_DISABLE "no delay is
/// introduced".
#[test]
fn shortcuts_send_a_packet_without_a_delay() {
    let mut mcu = chip();
    bytes_set(&mut mcu, PACKET, &SENT);
    mcu.set(SHORTS, READY_START | END_DISABLE);
    mcu.set(INTENSET, 1 << 4);
    let start = mcu.cycles();
    mcu.set(TXEN, 1);
    let end = start + (140 + TO_END + 6) * US;
    until(&mut mcu, end - 1);
    assert_eq!([mcu.get(END), mcu.get(DISABLED)], [1, 0]);
    until(&mut mcu, end);
    assert_eq!(mcu.get(DISABLED), 1);
    assert!(mcu.requested(1));
}

/// Section 6.20.6 and figure 119: "The RADIO is able to send multiple packets
/// one after the other without having to disable and re-enable the RADIO". The
/// PACKETPTR of each is the one at its START.
#[test]
fn packets_can_follow_each_other_on_one_carrier() {
    let mut mcu = sender();
    let other = [0x40, 1, 0x99];
    bytes_set(&mut mcu, PACKET + 64, &other);
    mcu.set(SHORTS, END_START);
    mcu.set(START, 1);
    mcu.set(PACKETPTR, PACKET + 64);
    skip(&mut mcu, TO_END * US + 1);
    mcu.set(SHORTS, 0);
    skip(&mut mcu, 200 * US);
    let [sent] = mcu.sim.air().transmissions() else { panic!("there is one carrier") };
    let both = ble_bits(&SENT).0.into_iter().chain(ble_bits(&other).0);
    assert_eq!(bits_of(sent), Bits(both.collect()));
    assert_eq!(mcu.get(STATE), TX_IDLE);
}

/// Section 6.20.7.
#[test]
fn a_packet_is_received_into_the_ram() {
    let mut mcu = receiver();
    hear(&mut mcu, CARRIER, &ble_bits(&SENT));
    assert_eq!(events(&mut mcu), WHOLE);
    assert_eq!(bytes(&mcu, PACKET, 11), [&SENT[..], &[0]].concat());
    assert_eq!([STATE, CRCSTATUS, RXMATCH, PDUSTAT].map(|at| mcu.get(at)), [RX_IDLE, 1, 0, 0]);
    assert!(mcu.sim.findings().is_empty());
}

/// Figure 120: the events follow the bits that they name.
#[test]
fn the_events_of_a_receiver_follow_the_bits() {
    let mut mcu = receiver();
    let radio = Radio::new(&mut mcu.sim, "TX");
    let start = mcu.cycles() + 10 * US;
    let at = mcu.time_of_cycle(start);
    radio.send(&mut mcu.sim, at, CARRIER, &ble_bits(&SENT));
    for (bits, after) in
        [(TO_ADDRESS, [1, 0, 0, 0, 0]), (TO_PAYLOAD, [1, 1, 0, 0, 0]), (TO_END, WHOLE)]
    {
        let before = events(&mut mcu);
        until(&mut mcu, start + bits * US - 1);
        assert_eq!(events(&mut mcu), before, "{bits}");
        until(&mut mcu, start + bits * US + 1);
        assert_eq!(events(&mut mcu), after, "{bits}");
    }
}

/// Section 6.20.4: "A received CRC can however be read by the CPU via the RXCRC
/// register independent of whether or not it has passed the CRC check."
#[test]
fn a_wrong_bit_is_a_crc_error() {
    let mut mcu = receiver();
    let mut bits = ble_bits(&SENT);
    hear(&mut mcu, CARRIER, &bits);
    let crc = mcu.get(RXCRC);
    for event in [ADDRESS, PAYLOAD, END, CRCOK] {
        mcu.set(event, 0);
    }
    mcu.set(START, 1);
    // The lowest bit of the third byte of the payload.
    bits.0[40 + 32] ^= true;
    hear(&mut mcu, CARRIER, &bits);
    assert_eq!(events(&mut mcu), BROKEN);
    assert_eq!([mcu.get(CRCSTATUS), mcu.get(RXCRC)], [0, crc]);
    assert_eq!(bytes(&mcu, PACKET, 5), [0x42, 8, 1, 2, 2]);
}

/// Section 6.20.5: "the addresses enabled in the RXADDRESSES register are being
/// monitored", and RXMATCH is the one of the packet.
#[test]
fn only_the_enabled_addresses_are_received() {
    for (enabled, expected) in [(1 << 2, WHOLE), (1 << 1, NONE)] {
        let mut mcu = receiver_of(|mcu| {
            mcu.set(BASE1, 0x89BE_D600);
            mcu.set(PREFIX0, 0x008E_1122);
            mcu.set(RXADDRESSES, enabled);
        });
        hear(&mut mcu, CARRIER, &ble_bits(&SENT));
        assert_eq!(events(&mut mcu), expected);
        assert_eq!(mcu.get(RXMATCH), if expected == WHOLE { 2 } else { 0 });
    }
}

#[test]
fn another_channel_and_another_rate_are_not_heard() {
    for carrier in [
        Carrier { frequency: Frequency::from_mhz(2_404), ..CARRIER },
        Carrier { rate: Frequency::from_mhz(2), ..CARRIER },
    ] {
        let mut mcu = receiver();
        hear(&mut mcu, carrier, &ble_bits(&SENT));
        assert_eq!(events(&mut mcu), NONE);
        assert_eq!(mcu.get(STATE), RX);
    }
}

/// Section 6.20.15.5: the sensitivity at 1 Mbit/s of Bluetooth is -95 dBm.
/// Within the ±4 dB of a sender's power above it, the packet comes by luck.
#[test]
fn a_signal_is_received_down_to_the_sensitivity() {
    for (loss, expected, count) in [(91, WHOLE, 0), (92, WHOLE, 1), (95, WHOLE, 1), (96, NONE, 0)] {
        let mut mcu = receiver();
        mcu.sim.allow(FindingKind::Reception);
        let radio = Radio::new(&mut mcu.sim, "TX");
        let me = mcu.sim.component_of(mcu.id.device());
        mcu.sim.air_loss_set(radio.component(), me, loss);
        hear_from(&mut mcu, radio, CARRIER, &ble_bits(&SENT));
        assert_eq!(events(&mut mcu), expected, "{loss}");
        assert_eq!(findings(&mcu, FindingKind::Reception).len(), count, "{loss}");
    }
}

/// Section 6.20.15.5: in Nordic's modes, "When ADDR[1...7] are used for
/// receiver address correlation, the typical sensitivity for this mode is
/// degraded by 3 dB." It is -93 dBm otherwise.
#[test]
fn the_other_addresses_need_a_stronger_signal_in_nordics_modes() {
    let modulation = Modulation::Gfsk { deviation: Frequency::from_khz(170) };
    for (enabled, power, expected) in
        [(1, -93, WHOLE), (1, -94, NONE), (2, -90, WHOLE), (2, -91, NONE)]
    {
        let mut mcu = receiver_of(|mcu| {
            mcu.set(MODE, NRF_1M);
            mcu.set(BASE1, 0x89BE_D600);
            mcu.set(PREFIX0, 0x8E8E);
            mcu.sim.allow(FindingKind::Reception);
            mcu.set(RXADDRESSES, enabled);
        });
        // 50 dB are lost on the way.
        hear(&mut mcu, Carrier { power: power + 50, modulation, ..CARRIER }, &ble_bits(&SENT));
        assert_eq!(events(&mut mcu), expected, "{enabled} {power}");
    }
}

/// Section 6.20.7: the packet has to have a "valid preamble".
#[test]
fn a_receiver_that_starts_within_the_preamble_receives_by_luck() {
    let mut mcu = chip();
    mcu.sim.allow(FindingKind::Reception);
    mcu.set(RXEN, 1);
    skip(&mut mcu, 140 * US);
    let radio = Radio::new(&mut mcu.sim, "TX");
    let at = mcu.now() + Time::from_us(10);
    radio.send(&mut mcu.sim, at, CARRIER, &ble_bits(&SENT));
    wait(&mut mcu, Time::from_us(13));
    mcu.set(START, 1);
    wait(&mut mcu, Time::from_us(200));
    assert_eq!(events(&mut mcu), WHOLE);
    assert_eq!(findings(&mcu, FindingKind::Reception), ["the RADIO, without the whole preamble,"]);
}

/// One that starts later does not hear the whole address.
#[test]
fn a_receiver_that_starts_within_the_address_receives_nothing() {
    let mut mcu = chip();
    mcu.set(RXEN, 1);
    skip(&mut mcu, 140 * US);
    let radio = Radio::new(&mut mcu.sim, "TX");
    let at = mcu.now() + Time::from_us(10);
    radio.send(&mut mcu.sim, at, CARRIER, &ble_bits(&SENT));
    wait(&mut mcu, Time::from_us(20));
    mcu.set(START, 1);
    wait(&mut mcu, Time::from_us(200));
    assert_eq!(events(&mut mcu), NONE);
}

/// What the receiver takes after the end of the signal is random, but the same
/// in each run.
#[test]
fn a_signal_that_ends_early_is_a_crc_error() {
    let run = || {
        let mut mcu = receiver();
        let bits = Bits(ble_bits(&SENT).0[..40 + 24].to_vec());
        hear(&mut mcu, CARRIER, &bits);
        skip(&mut mcu, 200 * US);
        assert_eq!(events(&mut mcu), BROKEN);
        bytes(&mcu, PACKET, 10)
    };
    let first = run();
    assert_eq!(first[..3], SENT[..3]);
    assert_ne!(first[3..], SENT[3..]);
    assert_eq!(run(), first);
}

#[test]
fn two_signals_at_once_are_a_fault() {
    let mut mcu = receiver();
    let at = mcu.now() + Time::from_us(50);
    Radio::new(&mut mcu.sim, "TX2").send(&mut mcu.sim, at, CARRIER, &Bits(vec![true; 8]));
    let radio = Radio::new(&mut mcu.sim, "TX");
    radio.send(&mut mcu.sim, at - Time::from_us(40), CARRIER, &ble_bits(&SENT));
    let text = mcu.advance_to(at + Time::from_us(200)).unwrap_err().to_string();
    assert!(text.contains("receiving while two radios send"), "{text}");
}

/// Section 6.20.14.50: "If the packet payload is larger than MAXLEN, the radio
/// will truncate the payload to MAXLEN." What follows is not the CRC.
#[test]
fn a_payload_longer_than_maxlen_is_cut() {
    let mut mcu = receiver_of(|mcu| mcu.set(PCNF1, 4 | 3 << 16 | 1 << 25));
    hear(&mut mcu, CARRIER, &ble_bits(&SENT));
    assert_eq!(events(&mut mcu), BROKEN);
    assert_eq!(mcu.get(PDUSTAT), 1);
    assert_eq!(bytes(&mcu, PACKET, 7), [&SENT[..6], &[0]].concat());
}

/// Put another chip into the simulation of `mcu`, and have `mcu` be that one.
/// Returns the first.
fn another(mcu: &mut Standalone) -> Id<Mcu> {
    // WFI, and a branch back to it.
    let words = [0x2004_0000_u32, 9, 0xE7FD_BF30];
    let data = words.iter().flat_map(|word| word.to_le_bytes()).collect();
    let chip = Mcu::builder("U2", Config::new(device()).part("nRF52840-QIAA-F"));
    let chip = chip.rails(mcu.rails).load(&[Segment { addr: 0, data }]);
    let id = chip.build(&mut mcu.sim).unwrap();
    wait(mcu, Time::from_us(20));
    std::mem::replace(&mut mcu.id, id)
}

/// Section 6.20.7 receives what section 6.20.6 sends, in all the modes, with
/// fields of other sizes, the bits the other way round, and the address in the
/// CRC.
#[test]
fn two_chips_exchange_a_packet() {
    for mode in [NRF_1M, NRF_2M, BLE_1M, BLE_2M] {
        let set = |mcu: &mut Standalone| {
            hfxo_run(mcu);
            for (register, value) in [
                (MODE, mode),
                (FREQUENCY, 40),
                // No S0, a LENGTH of 6 bits and an S1 of 3.
                (PCNF0, 6 | 3 << 16 | u32::from(mode == BLE_2M) << 24),
                // A static length of 2 and the most significant bit first.
                (PCNF1, 32 | 2 << 8 | 4 << 16 | 1 << 24),
                (BASE0, 0xE7E7_E7E7),
                (PREFIX0, 0xE7),
                (RXADDRESSES, 1),
                (CRCCNF, 2),
                (CRCPOLY, 0x1021),
                (CRCINIT, 0xFFFF),
                (PACKETPTR, PACKET),
                (SHORTS, READY_START),
            ] {
                mcu.set(register, value);
            }
        };
        let mut mcu = idle();
        set(&mut mcu);
        let sender = another(&mut mcu);
        set(&mut mcu);
        mcu.set(RXEN, 1);
        let receiver = std::mem::replace(&mut mcu.id, sender);
        bytes_set(&mut mcu, PACKET, &[3, 5, 11, 22, 33, 44, 55]);
        wait(&mut mcu, Time::from_us(5));
        mcu.set(TXEN, 1);
        wait(&mut mcu, Time::from_us(400));
        assert_eq!(mcu.get(END), 1);
        mcu.id = receiver;
        assert_eq!(events(&mut mcu), WHOLE, "{mode}");
        assert_eq!(bytes(&mcu, PACKET, 8), [3, 5, 11, 22, 33, 44, 55, 0], "{mode}");
        assert!(mcu.sim.findings().is_empty());
    }
}

/// Figure 116: STOP goes back to the idle state.
#[test]
fn a_stop_ends_the_packet_without_events() {
    let mut mcu = sender();
    mcu.set(START, 1);
    skip(&mut mcu, 50 * US);
    mcu.set(STOP, 1);
    assert_eq!(mcu.get(STATE), TX_IDLE);
    skip(&mut mcu, 200 * US);
    assert_eq!(events(&mut mcu), [1, 0, 0, 0, 0]);
    mcu.set(START, 1);
    skip(&mut mcu, 200 * US);
    assert_eq!(mcu.get(END), 1);

    let mut mcu = receiver();
    mcu.set(STOP, 1);
    assert_eq!(mcu.get(STATE), RX_IDLE);
    hear(&mut mcu, CARRIER, &ble_bits(&SENT));
    assert_eq!(events(&mut mcu), NONE);
}

/// Section 6.20.5: "If a task is triggered from the wrong state [...] this may
/// lead to incorrect behaviour."
#[test]
fn a_task_in_the_wrong_state_is_a_fault() {
    for task in [START, STOP, DISABLE] {
        assert!(chip().try_set(task, 1).is_err(), "{task:#x}");
    }
    let mut mcu = sender();
    assert!(mcu.try_set(STOP, 1).is_err());
    mcu.set(START, 1);
    for task in [START, TXEN, RXEN] {
        assert!(mcu.try_set(task, 1).is_err(), "{task:#x}");
    }
}

/// Section 5.4.1: "The HFXO must be running to use the RADIO".
#[test]
fn the_radio_needs_the_hfxo() {
    for task in [TXEN, RXEN] {
        let mut mcu = idle();
        ble_set(&mut mcu);
        assert!(mcu.try_set(task, 1).is_err());
    }
    let mut mcu = sender();
    mcu.set(HFCLKSTOP, 1);
    assert!(mcu.try_set(START, 1).is_err());
}

/// 4413_679 v1.4 section 3.31, erratum 204: "Always use DISABLE when switching
/// from TX to RX."
#[test]
fn going_from_tx_to_rx_without_disable_is_a_finding() {
    let mut mcu = sender();
    mcu.sim.allow(FindingKind::Erratum);
    mcu.set(RXEN, 1);
    skip(&mut mcu, 140 * US);
    assert_eq!(mcu.get(STATE), RX_IDLE);
    assert!(mcu.sim.air().transmissions()[0].end.is_some());
    assert_eq!(findings(&mcu, FindingKind::Erratum).len(), 1);

    let mut mcu = sender();
    mcu.set(SHORTS, DISABLED_TXEN);
    mcu.set(DISABLE, 1);
    skip(&mut mcu, 150 * US);
    assert_eq!(mcu.get(STATE), TX_IDLE);
    assert!(findings(&mcu, FindingKind::Erratum).is_empty());
}

/// 4413_679 v1.4 section 3.50, erratum 245: "CRC failures are reported though
/// received packet contents are good."
#[test]
fn receiving_with_whitening_and_the_address_in_the_crc_is_a_fault() {
    let mut mcu = chip();
    mcu.set(CRCCNF, 3);
    mcu.set(RXEN, 1);
    skip(&mut mcu, 140 * US);
    assert!(mcu.try_set(START, 1).is_err());
}

/// 4413_679 v1.4 section 3.52, erratum 248: "Treat MODECNF0.DTX field as write
/// only."
#[test]
fn reading_modecnf0_is_a_finding() {
    let mut mcu = chip();
    mcu.sim.allow(FindingKind::Erratum);
    mcu.get(MODECNF0);
    assert_eq!(findings(&mcu, FindingKind::Erratum).len(), 1);
}

/// Section 6.20.9: "The MODE register is double-buffered and sampled at the
/// TXEN or RXEN task", and section 6.20.14.45 has PACKETPTR be that of "the
/// next transmission or reception". The rest cannot change during a packet.
#[test]
fn the_configuration_cannot_change_during_a_packet() {
    let mut mcu = sender();
    mcu.set(MODE, NRF_2M);
    mcu.set(START, 1);
    mcu.set(PACKETPTR, 0);
    for (register, value) in
        [(PCNF1, 0), (CRCINIT, 0), (FREQUENCY, 3), (TXPOWER, 4), (DATAWHITEIV, 1)]
    {
        assert!(mcu.try_set(register, value).is_err(), "{register:#x}");
    }
    skip(&mut mcu, 200 * US);
    let sent = &mcu.sim.air().transmissions()[0];
    assert_eq!((sent.carrier, bits_of(sent)), (CARRIER, ble_bits(&SENT)));
}

/// Section 6.20.14.63: bit 6 "will always be read back and used by the device
/// as '1'".
#[test]
fn bit_6_of_the_whitening_is_always_set() {
    let mut mcu = idle();
    assert_eq!(mcu.get(DATAWHITEIV), 0x40);
    mcu.set(DATAWHITEIV, 5);
    assert_eq!(mcu.get(DATAWHITEIV), 0x45);
}

/// What the registers do not define, and what has no model.
#[test]
fn values_without_a_meaning_are_faults() {
    for (register, value) in [
        (FREQUENCY, 101),
        (TXPOWER, 1),
        (TXPOWER, 9),
        (MODE, 2),
        (MODE, 7),
        (PCNF0, 1 << 4),
        (PCNF1, 1 << 19),
        (TXADDRESS, 8),
        (RXADDRESSES, 1 << 8),
        (CRCCNF, 4),
        (CRCPOLY, 1 << 24),
        (MODECNF0, 0x300),
        (STATE, 0),
        (POWER, 2),
    ] {
        assert!(chip().try_set(register, value).is_err(), "{register:#x} {value:#x}");
    }
    for mode in [5, 6, 15] {
        let mut mcu = chip();
        mcu.set(MODE, mode);
        assert!(mcu.try_set(TXEN, 1).is_err(), "{mode}");
    }
}

/// Section 6.20.1: EasyDMA takes the packet from the RAM.
#[test]
fn a_packet_outside_the_ram_is_a_fault() {
    let mut mcu = sender();
    mcu.set(PACKETPTR, 0x2003_FFFF);
    mcu.set(START, 1);
    let end = mcu.now() + Time::from_us(200);
    assert!(mcu.advance_to(end).is_err());
}

/// Section 6.20.14.89: "The peripheral and its registers will be reset to its
/// initial state by switching the peripheral off and then back on again."
#[test]
fn switching_the_power_off_resets_the_radio() {
    let mut mcu = sender();
    mcu.set(INTENSET, 1);
    mcu.set(START, 1);
    skip(&mut mcu, 20 * US);
    mcu.set(POWER, 0);
    assert!(mcu.try_get(STATE).is_err());
    assert!(mcu.try_set(TXEN, 1).is_err());
    mcu.set(POWER, 1);
    skip(&mut mcu, 200 * US);
    let registers = [STATE, READY, END, INTENSET, PCNF0, FREQUENCY, DATAWHITEIV, POWER];
    assert_eq!(registers.map(|at| mcu.get(at)), [0, 0, 0, 0, 0, 2, 0x40, 1]);
    assert!(mcu.sim.air().transmissions()[0].end.is_some());
}

#[test]
fn a_reset_takes_the_radio_off_the_air() {
    let mut mcu = sender();
    mcu.set(START, 1);
    skip(&mut mcu, 20 * US);
    mcu.reset(Reset::Software).unwrap();
    skip(&mut mcu, 200 * US);
    assert!(mcu.sim.air().transmissions()[0].end.is_some());
    assert_eq!([mcu.get(STATE), mcu.get(END), mcu.get(PCNF1)], [0, 0, 0]);
}
