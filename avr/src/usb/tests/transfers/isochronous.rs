//! Isochronous endpoints, Atmel-7766J sections 22.15 and 22.16.

use microsim_core::FindingKind;

use super::DataPid::{Data0, Data1};
use super::*;

const IN: u8 = EPTYPE_ISOCHRONOUS | UECFG0X_EPDIR;
const OUT: u8 = EPTYPE_ISOCHRONOUS;

/// An endpoint that has two banks on both chips.
const N: u8 = 3;

/// The flags of an OUT endpoint whose bank has a packet to read.
const FULL: u8 = UEINTX_RXOUTI | UEINTX_FIFOCON | UEINTX_RWAL;

/// The device of `kind` with endpoint [`N`] an isochronous one of 8 bytes in
/// `banks`, as `uecfg0` configures it, and a host that runs `steps` with it.
fn bus(kind: Kind, uecfg0: u8, banks: u8, steps: Vec<Step>) -> Bus {
    let mut bus = Bus::at(kind, 0, steps.into_iter().map(|step| (N, step)).collect());
    bus.activate(N, uecfg0, 0, banks);
    bus.set(UEIENX, UEIENX_FLERRE | UEINTX_STALLEDI);
    bus
}

/// Take the packet in the bank and free it.
fn receive(bus: &mut Bus) -> Vec<u8> {
    bus.clear(UEINTX_RXOUTI);
    let count = bus.get(UEBCLX);
    let data = bus.read(count.into());
    bus.clear(UEINTX_FIFOCON);
    data
}

/// USB 2.0 section 8.5.5: isochronous transactions have no handshake, and a
/// device sends DATA0 only. So a packet frees its bank without an ACK, and
/// DTSEQ, "the Toggle that will be used for the next packet to be sent"
/// (section 22.18.2), stays 0. TXINI is set "when the current bank becomes
/// free" (section 22.14).
#[test]
fn an_isochronous_in_sends_each_packet_once_as_data0() {
    for kind in KINDS {
        let mut bus = bus(kind, IN, 1, vec![Step::IsochronousIn; 2]);
        for data in [[1, 2, 3], [4, 5, 6]] {
            bus.write(&data);
            bus.clear(UEINTX_TXINI | UEINTX_KILLBK);
            bus.clear(UEINTX_FIFOCON | UEINTX_KILLBK);
            assert_eq!(bus.get(UESTA0X), UESTA0X_CFGOK | 1, "{kind:?}");
            assert_eq!(bus.step(), Ok(data.to_vec()), "{kind:?}");
            assert_eq!(bus.get(UESTA0X), UESTA0X_CFGOK, "{kind:?}");
            let free = UEINTX_TXINI | UEINTX_FIFOCON | UEINTX_RWAL;
            assert_eq!(bus.get(UEINTX), free, "{kind:?}");
        }
    }
}

/// Section 22.15.1: "An underflow can occur during IN stage if the host
/// attempts to read a bank which is empty. In this situation, the UNDERFI
/// interrupt is triggered", which FLERRE enables (figure 22-5). The model sends
/// an empty packet, as USB 2.0 section 5.6.4 has it. NAKINI is not set, as
/// there is no NAK.
#[test]
fn an_isochronous_in_without_a_packet_sets_underfi() {
    for kind in KINDS {
        let mut bus = bus(kind, IN, 1, vec![Step::IsochronousIn]);
        bus.write(&[1]);
        assert_eq!(bus.step(), Ok(vec![]), "{kind:?}");
        assert_eq!(bus.get(UESTA0X), UESTA0X_CFGOK | UESTA0X_UNDERFI, "{kind:?}");
        assert_eq!(bus.get(UEINTX) & UEINTX_NAKINI, 0, "{kind:?}");
        assert_eq!(bus.get(UEINT), 1 << N, "{kind:?}");
        bus.set(UESTA0X, UESTA0X_UNDERFI);
        assert_eq!(bus.get(UEINT), 1 << N, "{kind:?}: setting by software has no effect");
        bus.set(UESTA0X, 0);
        assert_eq!((bus.get(UESTA0X), bus.get(UEINT)), (UESTA0X_CFGOK, 0), "{kind:?}");
        assert_eq!(bus.get(UEBCLX), 1, "{kind:?}: the bank stays with the CPU");
    }
}

/// USB 2.0 section 8.5.5: a device takes both DATA0 and DATA1, and does not
/// answer. Section 22.18.2: DTSEQ is "the last data toggle received on the
/// current bank".
#[test]
fn an_isochronous_out_takes_either_toggle_in_both_banks() {
    for kind in KINDS {
        let steps = vec![
            Step::IsochronousOut(Data1, vec![1, 2, 3]),
            Step::IsochronousOut(Data1, vec![4]),
            Step::IsochronousOut(Data0, vec![5]),
        ];
        let mut bus = bus(kind, OUT, 2, steps);
        bus.step().unwrap();
        bus.step().unwrap();
        assert_eq!(bus.get(UEINTX), FULL, "{kind:?}");
        assert_eq!(bus.get(UESTA0X), UESTA0X_CFGOK | 1 << 2 | 2, "{kind:?}");
        assert_eq!(receive(&mut bus), [1, 2, 3], "{kind:?}");
        assert_eq!(receive(&mut bus), [4], "{kind:?}");
        bus.step().unwrap();
        assert_eq!(bus.get(UESTA0X), UESTA0X_CFGOK | 1, "{kind:?}");
        assert_eq!(receive(&mut bus), [5], "{kind:?}");
        assert_eq!(bus.get(UEINT), 0, "{kind:?}");
    }
}

/// Section 22.15.1: "An underflow can also occur during OUT stage if the host
/// send a packet while the banks are already full", and "The packet is lost."
#[test]
fn an_isochronous_out_with_the_banks_full_sets_underfi_and_loses_the_packet() {
    for kind in KINDS {
        let steps = [1, 2].map(|byte| Step::IsochronousOut(Data0, vec![byte])).to_vec();
        let mut bus = bus(kind, OUT, 1, steps);
        bus.step().unwrap();
        assert_eq!(bus.get(UEINT), 0, "{kind:?}");
        bus.step().unwrap();
        assert_eq!(bus.get(UESTA0X), UESTA0X_CFGOK | UESTA0X_UNDERFI | 1, "{kind:?}");
        assert_eq!(bus.get(UEINT), 1 << N, "{kind:?}");
        assert_eq!(bus.get(UEINTX), FULL, "{kind:?}: no NAKOUTI");
        assert_eq!(receive(&mut bus), [1], "{kind:?}");
        assert_eq!(bus.get(UEINTX), 0, "{kind:?}");
    }
}

/// Section 22.15.2: with a CRC error "the STALLEDI interrupt is triggered. This
/// does not prevent the RXOUTI interrupt from being triggered." The model has
/// the bank hold the data as it came. The error is a finding too.
#[test]
fn an_isochronous_out_with_a_crc_error_sets_stalledi_and_rxouti() {
    for kind in KINDS {
        let mut bus = bus(kind, OUT, 1, vec![Step::Corrupted(vec![1, 2])]);
        bus.mcu.sim.allow(FindingKind::Protocol);
        bus.step().unwrap();
        assert_eq!(bus.get(UEINTX), FULL | UEINTX_STALLEDI, "{kind:?}");
        assert_eq!(bus.get(UEINT), 1 << N, "{kind:?}");
        bus.clear(UEINTX_STALLEDI);
        assert_eq!(bus.get(UEINT), 0, "{kind:?}");
        assert_eq!(receive(&mut bus), [1, 2], "{kind:?}");
        assert_eq!(bus.mcu.sim.findings().len(), 1, "{kind:?}");
    }
}

/// Section 22.16: "In Control, Isochronous, Bulk or Interrupt Endpoint, an
/// overflow can occur during OUT stage, if the host attempts to write in a bank
/// that is too small for the packet", which sets OVERFI and RXOUTI. "The bank
/// is filled with the first bytes of the packet."
#[test]
fn an_isochronous_packet_longer_than_the_bank_sets_overfi() {
    for kind in KINDS {
        let long = Step::IsochronousOut(Data0, (0..10).collect());
        let mut bus = bus(kind, OUT, 1, vec![long]);
        bus.step().unwrap();
        assert_eq!(bus.get(UESTA0X), UESTA0X_CFGOK | UESTA0X_OVERFI | 1, "{kind:?}");
        assert_eq!(bus.get(UEINTX), UEINTX_RXOUTI | UEINTX_FIFOCON, "{kind:?}");
        assert_eq!(bus.get(UEINT), 1 << N, "{kind:?}");
        assert_eq!(receive(&mut bus), Vec::from_iter(0..8), "{kind:?}");
    }
}

/// Section 22.1: endpoint 1 of the ATmega32U4 has a FIFO "up to 256 bytes in
/// ping-pong mode", more than a bulk packet of full speed has. UEBCHX and
/// UEBCLX count its bytes.
#[test]
fn endpoint_1_of_the_atmega32u4_takes_isochronous_packets_of_256_bytes() {
    let sent: Vec<u8> = (0..=255).collect();
    let step = Step::IsochronousOut(Data0, sent.clone());
    let mut bus = Bus::at(Kind::WithVbus, 0, vec![(1, step)]);
    bus.activate(1, OUT, 0b101, 2);
    to(&mut bus.mcu, Time::from_us(3300)).unwrap();
    assert_eq!((bus.get(UEBCHX), bus.get(UEBCLX)), (1, 0));
    assert_eq!(bus.read(256), sent);
    assert_eq!(bus.get(UEINTX), UEINTX_RXOUTI | UEINTX_FIFOCON);
}

/// The datasheets say what a CRC error does, and not what another does, such as
/// in the check field of the PID.
#[test]
fn isochronous_data_with_another_error_faults() {
    for kind in KINDS {
        let mut mcu = attached(kind, |_, mut host| async move {
            let token = Packet::Token { pid: TokenPid::Out, address: 0, endpoint: N };
            host.bytes_send(&token.to_bytes()).await;
            // A PID whose check field is wrong.
            host.bytes_send(&[0xC2, 1, 2, 3]).await;
        });
        mcu.sim.allow(FindingKind::Protocol);
        let mut bus = Bus { mcu, outcomes: Arc::default(), run: 0 };
        bus.activate(N, OUT, 0, 1);
        let what = "data for a USB isochronous endpoint with an error other than of its CRC";
        let expected = fault(kind, "USB BUS", PeripheralFault::Undefined { what });
        assert_eq!(to(&mut bus.mcu, Time::from_ms(4)), expected);
    }
}
