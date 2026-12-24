//! Control transfers.

use super::DataPid::{Data0, Data1};
use super::*;
use crate::system;

/// GET_DESCRIPTOR of the device descriptor, 18 bytes (USB 2.0 section 9.4.3).
const READ: [u8; 8] = [0x80, 6, 0, 1, 0, 0, 18, 0];

/// SET_DESCRIPTOR, with 12 bytes to the device (USB 2.0 section 9.4.8).
const WRITE: [u8; 8] = [0x00, 7, 0, 1, 0, 0, 12, 0];

/// SET_ADDRESS to 5 (USB 2.0 section 9.4.6).
const SET_ADDRESS: [u8; 8] = [0x00, 5, 5, 0, 0, 0, 0, 0];

fn nothing() -> Outcome {
    Ok(Vec::new())
}

fn status_out() -> Step {
    Step::Out(Data1, Vec::new())
}

/// Section 22.12: "When a new setup packet is received, the RXSTPI interrupt is
/// triggered (if enabled). The RXOUTI interrupt is not triggered." RXSTPI is
/// cleared "to acknowledge the packet and to clear the endpoint bank", and
/// TXINI is set "when the bank is ready to accept a new IN packet". Section
/// 22.18.2: CTRLDIR "gives the direction of the following packet", 1 for IN,
/// and DTSEQ the toggle of the data, DATA0 for a SETUP (USB 2.0 section 8.5.3)
/// and DATA1 for the first data after it.
#[test]
fn a_setup_is_received_with_rxstpi() {
    for kind in KINDS {
        for (request, to_host) in [(READ, true), (WRITE, false)] {
            let mut bus = Bus::control(kind, 8, vec![Step::Setup(request)]);
            bus.set(UEIENX, UEINTX_RXSTPI);
            assert_eq!(bus.get(UEINT), 0, "{kind:?}");
            assert_eq!(bus.step(), nothing(), "{kind:?}");
            assert_eq!(bus.get(UEINTX), UEINTX_RXSTPI, "{kind:?}");
            assert_eq!(bus.get(UEINT), 1, "{kind:?}");
            assert_eq!(bus.get(UESTA1X), if to_host { UESTA1X_CTRLDIR } else { 0 }, "{kind:?}");
            let dtseq = if to_host { 0b01 << 2 } else { 0 };
            assert_eq!(bus.get(UESTA0X), UESTA0X_CFGOK | dtseq | 1, "{kind:?}");
            assert_eq!(bus.get(UEBCLX), 8, "{kind:?}");
            assert_eq!(bus.read(3), request[..3], "{kind:?}");
            assert_eq!(bus.get(UEBCLX), 5, "{kind:?}");
            assert_eq!(bus.read(5), request[3..], "{kind:?}");
            bus.clear(UEINTX_RXSTPI);
            assert_eq!(bus.get(UEINTX), UEINTX_TXINI, "{kind:?}");
            assert_eq!((bus.get(UEINT), bus.get(UEBCLX)), (0, 0), "{kind:?}");
        }
    }
}

/// Figure 22-5: RXSTPI with RXSTPE set requests the USB Endpoint interrupt,
/// which the CPU takes.
#[test]
fn a_setup_interrupts_the_cpu() {
    for kind in KINDS {
        let mut bus = Bus::control(kind, 8, vec![Step::Setup(READ), Step::Setup(READ)]);
        bus.step().unwrap();
        let requested = |bus: &mut Bus| !bus.mcu.chip.io.interrupts(1 << 40).is_empty();
        assert!(!requested(&mut bus), "{kind:?}");
        bus.set(UEIENX, UEINTX_RXSTPI);
        bus.step().unwrap();
        assert!(requested(&mut bus), "{kind:?}");
        bus.clear(UEINTX_RXSTPI);
        assert!(!requested(&mut bus), "{kind:?}");
    }
}

/// Section 22.12.2, a control read: each packet is sent as TXINI is cleared,
/// which is set again once the host has it. "A NAK handshake is always
/// generated at the first status stage command", and the status then sets
/// RXOUTI and TXINI. USB 2.0 section 8.5.3: the data starts with DATA1, and the
/// status is DATA1.
#[test]
fn a_control_read_sends_the_data_and_receives_the_status() {
    for kind in KINDS {
        let steps = vec![
            Step::Setup(READ),
            Step::In(Data1),
            Step::In(Data1),
            Step::In(Data0),
            status_out(),
            status_out(),
        ];
        let mut bus = Bus::control(kind, 8, steps);
        bus.step().unwrap();
        bus.clear(UEINTX_RXSTPI);
        // Nothing to send yet.
        assert_eq!(bus.step(), Err(Failure::Nak), "{kind:?}");
        assert_eq!(bus.get(UEINTX), UEINTX_TXINI | UEINTX_NAKINI, "{kind:?}");
        bus.clear(UEINTX_NAKINI);

        bus.write(&[1, 2, 3, 4, 5, 6, 7, 8]);
        bus.clear(UEINTX_TXINI);
        assert_eq!(bus.get(UEINTX), 0, "{kind:?}");
        assert_eq!(bus.get(UESTA0X), UESTA0X_CFGOK | 0b01 << 2 | 1, "{kind:?}");
        assert_eq!(bus.step(), Ok(vec![1, 2, 3, 4, 5, 6, 7, 8]), "{kind:?}");
        assert_eq!(bus.get(UEINTX), UEINTX_TXINI, "{kind:?}");
        assert_eq!(bus.get(UESTA0X), UESTA0X_CFGOK, "{kind:?}: DATA0 is next");

        bus.write(&[9]);
        bus.clear(UEINTX_TXINI);
        assert_eq!(bus.step(), Ok(vec![9]), "{kind:?}");

        assert_eq!(bus.step(), Err(Failure::Nak), "{kind:?}");
        assert_eq!(bus.get(UEINTX), UEINTX_TXINI | UEINTX_NAKOUTI, "{kind:?}");
        assert_eq!(bus.step(), nothing(), "{kind:?}");
        assert_eq!(bus.get(UEINTX), UEINTX_TXINI | UEINTX_NAKOUTI | UEINTX_RXOUTI, "{kind:?}");
        assert_eq!(bus.get(UEBCLX), 0, "{kind:?}");
    }
}

/// Section 22.12.2: "When the controller detect the status stage, all the data
/// written by the CPU are erased, and clearing TXINI has no effects." The host
/// ends the data stage while a packet waits to be sent, or while the CPU writes
/// one, as a host does that asked for more than it needs.
#[test]
fn an_early_status_stage_erases_the_data() {
    for kind in KINDS {
        for handed_over in [false, true] {
            let steps =
                vec![Step::Setup(READ), status_out(), Step::In(Data1), status_out(), status_out()];
            let mut bus = Bus::control(kind, 8, steps);
            bus.step().unwrap();
            bus.clear(UEINTX_RXSTPI);
            bus.write(&[1, 2, 3]);
            if handed_over {
                bus.clear(UEINTX_TXINI);
            }
            assert_eq!(bus.step(), Err(Failure::Nak), "{kind:?}");
            assert_eq!(bus.get(UEBCLX), 0, "{kind:?}");
            assert_eq!(bus.get(UESTA0X) & 0b11, 0, "{kind:?}");
            // The CPU writes on, and hands the packet over.
            bus.write(&[4]);
            bus.clear(UEINTX_TXINI);
            assert_eq!(bus.get(UEINTX) & UEINTX_TXINI, 0, "{kind:?}");
            assert_eq!(bus.step(), Err(Failure::Nak), "{kind:?}: nothing is sent");
            assert_eq!(bus.step(), nothing(), "{kind:?}");
            let flags = UEINTX_TXINI | UEINTX_RXOUTI;
            assert_eq!(bus.get(UEINTX) & flags, flags, "{kind:?}");
            // Section 22.12.2: "The OUT retry is always ack'ed."
            bus.clear(UEINTX_RXOUTI);
            assert_eq!(bus.step(), nothing(), "{kind:?}");
            assert_eq!(bus.get(UEINTX) & UEINTX_RXOUTI, 0, "{kind:?}");
        }
    }
}

/// Section 22.12.1, a control write: RXOUTI is set with each packet and cleared
/// "to clear the endpoint bank", and the status is sent as TXINI is cleared.
/// NAKINI "tells that all the bytes have been sent by the host, and the
/// transaction is now in the status stage". A packet while the bank is full
/// gets a NAK, which sets NAKOUTI (section 22.18.2).
#[test]
fn a_control_write_receives_the_data_and_sends_the_status() {
    for kind in KINDS {
        let (first, second) = (vec![1, 2, 3, 4, 5, 6, 7, 8], vec![9, 10, 11, 12]);
        let steps = vec![
            Step::Setup(WRITE),
            Step::Out(Data1, first.clone()),
            Step::Out(Data1, first.clone()),
            Step::Out(Data0, second.clone()),
            Step::Out(Data0, second.clone()),
            Step::In(Data1),
            Step::In(Data1),
        ];
        let mut bus = Bus::control(kind, 8, steps);
        bus.step().unwrap();
        // The SETUP is still in the bank.
        assert_eq!(bus.step(), Err(Failure::Nak), "{kind:?}");
        assert_eq!(bus.get(UEINTX), UEINTX_RXSTPI | UEINTX_NAKOUTI, "{kind:?}");
        bus.clear(UEINTX_RXSTPI | UEINTX_NAKOUTI);
        assert_eq!(bus.step(), nothing(), "{kind:?}");
        assert_eq!(bus.get(UEINTX), UEINTX_RXOUTI | UEINTX_TXINI, "{kind:?}");
        assert_eq!(bus.get(UESTA0X), UESTA0X_CFGOK | 0b01 << 2 | 1, "{kind:?}");
        assert_eq!(bus.step(), Err(Failure::Nak), "{kind:?}: the bank is not free");
        assert_eq!(bus.read(8), first, "{kind:?}");
        bus.clear(UEINTX_RXOUTI | UEINTX_NAKOUTI);
        assert_eq!(bus.step(), nothing(), "{kind:?}");
        assert_eq!(bus.get(UEBCLX), 4, "{kind:?}");
        assert_eq!(bus.read(4), second, "{kind:?}");
        bus.clear(UEINTX_RXOUTI);

        assert_eq!(bus.step(), Err(Failure::Nak), "{kind:?}");
        assert_eq!(bus.get(UEINTX), UEINTX_TXINI | UEINTX_NAKINI, "{kind:?}");
        bus.clear(UEINTX_TXINI | UEINTX_NAKINI);
        assert_eq!(bus.step(), nothing(), "{kind:?}");
        assert_eq!(bus.get(UEINTX), UEINTX_TXINI, "{kind:?}");
    }
}

/// Section 22.12.1: "If the firmware knows the exact number of descriptor bytes
/// that must be read, it can then anticipate on the status stage and send a ZLP
/// for the next IN token".
#[test]
fn the_status_of_a_control_write_can_be_sent_ahead_of_its_data() {
    for kind in KINDS {
        let steps = vec![
            Step::Setup(WRITE),
            Step::Out(Data1, vec![1, 2]),
            Step::In(Data1),
            Step::Setup(READ),
        ];
        let mut bus = Bus::control(kind, 8, steps);
        bus.step().unwrap();
        bus.clear(UEINTX_RXSTPI);
        bus.clear(UEINTX_TXINI);
        assert_eq!(bus.step(), nothing(), "{kind:?}");
        assert_eq!(bus.get(UEINTX), UEINTX_RXOUTI, "{kind:?}");
        assert_eq!(bus.step(), nothing(), "{kind:?}");
        assert_eq!(bus.read(2), [1, 2], "{kind:?}");
    }
}

/// Section 22.11: with STALLRQ set, requests "will be handshak'ed with a STALL
/// until the STALLRQC bit is set", each of which sets STALLEDI. "The incoming
/// packets will be discarded". Section 22.11.1: a SETUP is acknowledged all the
/// same, and clears STALLRQ and the flags.
#[test]
fn stallrq_stalls_a_control_endpoint_until_the_next_setup() {
    for kind in KINDS {
        let out = Step::Out(Data1, vec![1]);
        let steps = vec![Step::Setup(WRITE), out, Step::In(Data1), Step::Setup(READ)];
        let mut bus = Bus::control(kind, 8, steps);
        bus.step().unwrap();
        bus.clear(UEINTX_RXSTPI);
        bus.set(UECONX, UECONX_EPEN | UECONX_STALLRQ);
        assert_eq!(bus.step(), Err(Failure::Stall), "{kind:?}");
        assert_eq!(bus.get(UEINTX), UEINTX_TXINI | UEINTX_STALLEDI, "{kind:?}");
        bus.clear(UEINTX_STALLEDI);
        assert_eq!(bus.step(), Err(Failure::Stall), "{kind:?}");
        assert_eq!(bus.get(UEINTX), UEINTX_TXINI | UEINTX_STALLEDI, "{kind:?}");
        assert_eq!(bus.step(), nothing(), "{kind:?}");
        assert_eq!(bus.get(UECONX), UECONX_EPEN, "{kind:?}");
        assert_eq!(bus.get(UEINTX), UEINTX_RXSTPI, "{kind:?}");
        assert_eq!(bus.read(8), READ, "{kind:?}");
    }
}

/// Section 22.11.1: "The firmware sets the STALL request just after receiving
/// the status. All extra status will be automatically STALL'ed until the next
/// SETUP request."
#[test]
fn an_extra_status_is_stalled() {
    for kind in KINDS {
        let steps = vec![Step::Setup(READ), status_out(), status_out(), status_out()];
        let mut bus = Bus::control(kind, 8, steps);
        bus.step().unwrap();
        bus.clear(UEINTX_RXSTPI);
        assert_eq!(bus.step(), Err(Failure::Nak), "{kind:?}");
        assert_eq!(bus.step(), nothing(), "{kind:?}");
        bus.clear(UEINTX_RXOUTI);
        bus.set(UECONX, UECONX_EPEN | UECONX_STALLRQ);
        assert_eq!(bus.step(), Err(Failure::Stall), "{kind:?}");
    }
}

/// Section 22.11.2: "The Retry mechanism has priority over the STALL
/// handshake." Data that the host did not acknowledge goes again with the same
/// toggle, and data that the host sends again is acknowledged and dropped (USB
/// 2.0 sections 8.6.3 and 8.6.4).
#[test]
fn a_retry_goes_before_a_stall() {
    for kind in KINDS {
        let steps = vec![Step::Setup(READ), Step::InLost, Step::In(Data1), Step::In(Data0)];
        let mut bus = Bus::control(kind, 8, steps);
        bus.step().unwrap();
        bus.clear(UEINTX_RXSTPI);
        bus.write(&[1, 2]);
        bus.clear(UEINTX_TXINI);
        assert_eq!(bus.step(), Ok(vec![1, 2]), "{kind:?}");
        assert_eq!(bus.get(UEINTX), 0, "{kind:?}: the bank is not free");
        bus.set(UECONX, UECONX_EPEN | UECONX_STALLRQ);
        assert_eq!(bus.step(), Ok(vec![1, 2]), "{kind:?}");
        assert_eq!(bus.step(), Err(Failure::Stall), "{kind:?}");

        let out = Step::Out(Data1, vec![1]);
        let mut bus = Bus::control(kind, 8, vec![Step::Setup(WRITE), out.clone(), out]);
        bus.step().unwrap();
        bus.clear(UEINTX_RXSTPI);
        bus.step().unwrap();
        bus.clear(UEINTX_RXOUTI);
        bus.set(UECONX, UECONX_EPEN | UECONX_STALLRQ);
        assert_eq!(bus.step(), nothing(), "{kind:?}");
        assert_eq!(bus.get(UEINTX), UEINTX_TXINI, "{kind:?}");
    }
}

/// Section 22.16: "In Control, Isochronous, Bulk or Interrupt Endpoint, an
/// overflow can occur during OUT stage, if the host attempts to write in a bank
/// that is too small for the packet. In this situation, the OVERFI interrupt is
/// triggered (if enabled). The packet is acknowledged and the RXOUTI interrupt
/// is also triggered (if enabled). The bank is filled with the first bytes of
/// the packet." Section 22.18.2: FLERRE enables OVERFI, which is cleared by
/// software.
#[test]
fn a_packet_longer_than_the_bank_sets_overfi() {
    for kind in KINDS {
        let steps = vec![Step::Setup(WRITE), Step::Out(Data1, (0..12).collect())];
        let mut bus = Bus::control(kind, 8, steps);
        bus.step().unwrap();
        bus.clear(UEINTX_RXSTPI);
        bus.set(UEIENX, UEIENX_FLERRE);
        assert_eq!(bus.step(), nothing(), "{kind:?}");
        assert_eq!(bus.get(UEINTX), UEINTX_RXOUTI | UEINTX_TXINI, "{kind:?}");
        assert_eq!(bus.get(UESTA0X) & UESTA0X_OVERFI, UESTA0X_OVERFI, "{kind:?}");
        assert_eq!(bus.get(UEINT), 1, "{kind:?}");
        assert_eq!(bus.get(UEBCLX), 8, "{kind:?}");
        assert_eq!(bus.read(8), (0..8).collect::<Vec<u8>>(), "{kind:?}");
        bus.set(UESTA0X, UESTA0X_OVERFI);
        assert_eq!(bus.get(UESTA0X) & UESTA0X_OVERFI, UESTA0X_OVERFI, "{kind:?}");
        bus.set(UESTA0X, 0);
        assert_eq!(bus.get(UESTA0X) & UESTA0X_OVERFI, 0, "{kind:?}");
        assert_eq!(bus.get(UEINT), 0, "{kind:?}");
    }
}

/// A control endpoint has one bank for both directions (section 22.18.2). What
/// writing it does while it holds a packet from the host is not said: a fault.
#[test]
fn writing_a_bank_that_holds_a_packet_faults() {
    for kind in KINDS {
        let mut bus = Bus::control(kind, 8, vec![Step::Setup(READ)]);
        bus.step().unwrap();
        let what = "writing UEDATX while the USB control endpoint's bank holds a packet (UEINTX \
                    RXSTPI, RXOUTI)";
        let expected = fault(kind, "USB_DEVICE", PeripheralFault::Undefined { what });
        assert_eq!(bus.mcu.write(UEDATX.into(), Size::Byte, 0), expected, "{kind:?}");
    }
}

/// Section 22.7: the device "responds at address 0", acknowledges SET_ADDRESS
/// there, and "the firmware can enable the USB device address by setting ADDEN.
/// The only accepted address by the controller is the one stored in UADD."
#[test]
fn the_device_answers_at_uadd_once_adden_is_set() {
    for kind in KINDS {
        for address in [0, 5] {
            let steps = vec![Step::Setup(SET_ADDRESS), Step::Setup(READ)];
            let mut bus = Bus::at(kind, address, steps.into_iter().map(|step| (0, step)).collect());
            bus.activate(0, 0, 0, 1);
            bus.set(UDADDR, 5);
            let answers = |yes| if yes { nothing() } else { Err(Failure::Timeout) };
            assert_eq!(bus.step(), answers(address == 0), "{kind:?}");
            bus.set(UDADDR, UDADDR_ADDEN | 5);
            assert_eq!(bus.step(), answers(address == 5), "{kind:?}");
        }
    }
}

/// Section 22.6: "As long as the endpoint is not correctly configured (CFGOK
/// cleared), the hardware does not acknowledge the packets sent by the host."
/// So neither does one that is held in reset, nor one that the chip does not
/// have.
#[test]
fn an_endpoint_that_is_not_active_does_not_answer() {
    for kind in KINDS {
        let steps = [Step::Setup(READ), Step::Out(Data0, vec![1]), Step::In(Data0)];
        for n in [0, 1, 7] {
            let mut bus = Bus::at(kind, 0, steps.iter().map(|step| (n, step.clone())).collect());
            if n == 0 {
                bus.activate(0, 0, 0, 1);
                bus.set(UERST, 1);
            }
            for step in &steps {
                assert_eq!(bus.step(), Err(Failure::Timeout), "{kind:?}: {n}, {step:?}");
            }
            assert_eq!(bus.get(UEINTX), 0, "{kind:?}");
        }
    }
}

/// USB 2.0 section 8.5.3: a SETUP is always DATA0. The datasheets do not say
/// what the controller does with another: the model has a finding, and does not
/// answer.
#[test]
fn a_setup_with_the_wrong_data_is_a_finding() {
    for kind in KINDS {
        let mut mcu = attached(kind, |_, mut host| async move {
            let (pid, address) = (TokenPid::Setup, 0);
            host.transceiver().send(&Packet::Token { pid, address, endpoint: 0 }).await;
            let data = Packet::Data { pid: Data1, data: READ.to_vec() };
            host.transceiver().send_next(&data).await;
            assert_eq!(host.receive().await, None);
        });
        for (addr, value) in [(UECONX, UECONX_EPEN), (UECFG1X, UECFG1X_ALLOC)] {
            set(&mut mcu, addr, value);
        }
        mcu.sim.allow(FindingKind::Protocol);
        to(&mut mcu, Time::from_ms(4)).unwrap();
        let by: Vec<_> = mcu.sim.findings().iter().map(|finding| finding.by).collect();
        assert_eq!(by, ["USB, a SETUP whose data is not eight bytes of DATA0"], "{kind:?}");
        assert_eq!(get(&mut mcu, UEINTX), UEINTX_TXINI, "{kind:?}");
    }
}

/// A host whose IN of 64 bytes the device answers from 3 ms on, for 45 µs.
fn sending(kind: Kind) -> Standalone {
    let mut mcu = attached(kind, |_, mut host| async move {
        let (pid, address) = (TokenPid::In, 0);
        host.transceiver().send(&Packet::Token { pid, address, endpoint: 0 }).await;
    });
    for (addr, value) in [(UECONX, UECONX_EPEN), (UECFG1X, 0b011 << 4 | UECFG1X_ALLOC)] {
        set(&mut mcu, addr, value);
    }
    for _ in 0..64 {
        set(&mut mcu, UEDATX, 0);
    }
    set(&mut mcu, UEINTX, 0);
    to(&mut mcu, Time::from_us(3_020)).unwrap();
    mcu
}

/// Section 22.9: the device is detached at any time by DETACH, and section
/// 21.6.2 by clearing USBE. It lets go of the bus then, also in the middle of a
/// packet.
#[test]
fn a_device_that_detaches_lets_go_of_the_bus() {
    for kind in KINDS {
        for (addr, value) in [(UDCON, UDCON_DETACH), (USBCON, USBCON_FRZCLK)] {
            let mut mcu = sending(kind);
            let dp = mcu.pad("DP").unwrap();
            let changes = |mcu: &Standalone| {
                let since = (Bound::Excluded(Time::from_us(3_021)), Bound::Unbounded);
                mcu.nets().changes_in(dp, since).count()
            };
            set(&mut mcu, addr, value);
            to(&mut mcu, Time::from_us(3_040)).unwrap();
            assert_eq!(mcu.nets().level(dp), Level::Floating, "{kind:?}");
            assert_eq!(changes(&mcu), 0, "{kind:?}");
        }
    }
}

/// The datasheets do not say what becomes of a packet that the device sends as
/// the firmware freezes its clock: a fault.
#[test]
fn freezing_the_clock_in_the_middle_of_a_packet_faults() {
    for kind in KINDS {
        let mut mcu = sending(kind);
        let what = "freezing the USB controller's clock while it sends a packet (USBCON FRZCLK)";
        let expected = fault(kind, "USB_DEVICE", PeripheralFault::Undefined { what });
        let frozen = u32::from(awake(kind) | USBCON_FRZCLK);
        assert_eq!(mcu.write(USBCON.into(), Size::Byte, frozen), expected, "{kind:?}");
    }
}

/// Nor what becomes of it as a sleep mode stops the clock.
#[test]
fn a_sleep_that_stops_the_clock_in_the_middle_of_a_packet_faults() {
    for kind in KINDS {
        let mut mcu = sending(kind);
        mcu.sim.allow(FindingKind::ClockStopped);
        // SM2:0 of 010, power-down, and SE.
        set(&mut mcu, system::SMCR, 0b0101);
        mcu.cpu.pc = 1;
        let what = "a sleep mode that stops the USB controller's clock while it sends a packet";
        let expected = fault(kind, "USB_DEVICE", PeripheralFault::Undefined { what });
        assert_eq!(to(&mut mcu, Time::from_us(3_022)), expected);
    }
}
