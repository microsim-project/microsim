//! Bulk and interrupt IN endpoints.

use super::DataPid::{Data0, Data1};
use super::*;

const BULK_IN: u8 = 0b10 << 6 | UECFG0X_EPDIR;
const INTERRUPT_IN: u8 = 0b11 << 6 | UECFG0X_EPDIR;

/// An endpoint that has two banks on both chips.
const N: u8 = 3;

/// The device of `kind` with endpoint [`N`] an IN endpoint of 8 bytes in
/// `banks`, as `uecfg0` configures it, and a host that runs `steps` with it.
fn bus(kind: Kind, uecfg0: u8, banks: u8, steps: Vec<Step>) -> Bus {
    let mut bus = Bus::at(kind, 0, steps.into_iter().map(|step| (N, step)).collect());
    bus.activate(N, uecfg0, 0, banks);
    bus
}

impl Bus {
    /// Write a packet and hand it over, as section 22.14.1 has the CPU do.
    fn send(&mut self, data: &[u8]) {
        self.clear(UEINTX_TXINI | UEINTX_KILLBK);
        self.write(data);
        self.clear(UEINTX_FIFOCON | UEINTX_KILLBK);
    }
}

/// Section 22.14: "The TXINI bit is set by hardware when the current bank
/// becomes free", which with one bank is once the host has acknowledged the
/// packet, and "The FIFOCON bit is set at the same time." Section 22.18.2:
/// DTSEQ "indicates the Toggle that will be used for the next packet to be
/// sent", which starts at DATA0 and changes with each (USB 2.0 section 8.6.2).
#[test]
fn an_in_endpoint_sends_its_bank_and_offers_it_again() {
    for kind in KINDS {
        for uecfg0 in [BULK_IN, INTERRUPT_IN] {
            let steps = vec![Step::In(Data0), Step::In(Data1), Step::In(Data0)];
            let mut bus = bus(kind, uecfg0, 1, steps);
            bus.set(UEIENX, UEINTX_TXINI);
            let packets: [&[u8]; 3] = [&[1, 2, 3], &[4, 5, 6, 7, 8, 9, 10, 11], &[]];
            for (toggle, packet) in [0, 1, 0].into_iter().zip(packets) {
                assert_eq!(bus.get(UEINTX), UEINTX_TXINI | UEINTX_FIFOCON | UEINTX_RWAL);
                assert_eq!(bus.get(UEINT), 1 << N);
                bus.send(packet);
                assert_eq!(bus.get(UEINTX), 0, "{kind:?}");
                assert_eq!(bus.get(UEINT), 0, "{kind:?}");
                assert_eq!(bus.get(UESTA0X), UESTA0X_CFGOK | toggle << 2 | 1, "{kind:?}");
                assert_eq!(bus.step(), Ok(packet.to_vec()), "{kind:?}");
                assert_eq!(bus.get(UESTA0X), UESTA0X_CFGOK | (toggle ^ 1) << 2, "{kind:?}");
            }
        }
    }
}

/// Section 22.18.2: NAKINI is set "when a NAK handshake has been sent in
/// response of a IN request from the host", and NAKINE enables its interrupt.
/// The bank that the CPU has not handed over is not sent.
#[test]
fn an_in_endpoint_without_a_packet_to_send_naks() {
    for kind in KINDS {
        let mut bus = bus(kind, BULK_IN, 1, vec![Step::In(Data0)]);
        bus.set(UEIENX, UEINTX_NAKINI);
        bus.write(&[1, 2]);
        assert_eq!(bus.step(), Err(Failure::Nak), "{kind:?}");
        let flags = UEINTX_TXINI | UEINTX_FIFOCON | UEINTX_RWAL | UEINTX_NAKINI;
        assert_eq!(bus.get(UEINTX), flags, "{kind:?}");
        assert_eq!(bus.get(UEINT), 1 << N, "{kind:?}");
        assert_eq!(bus.get(UEBCLX), 2, "{kind:?}");
        bus.clear(UEINTX_NAKINI | UEINTX_KILLBK);
        assert_eq!(bus.get(UEINT), 0, "{kind:?}");
    }
}

/// Section 22.14.1: "If the endpoint uses two banks, the second one can be read
/// by the HOST while the current is being written by the CPU." The banks go in
/// the order in which they were written. TXINI is not set again until the
/// "current bank becomes free".
#[test]
fn two_banks_are_sent_in_order() {
    for kind in KINDS {
        let steps = vec![Step::In(Data0), Step::In(Data1), Step::In(Data0)];
        let mut bus = bus(kind, BULK_IN, 2, steps);
        bus.send(&[1]);
        assert_eq!((bus.get(UESTA0X) & 0b11, bus.get(UESTA1X)), (1, 1), "{kind:?}");
        bus.send(&[2]);
        assert_eq!((bus.get(UESTA0X) & 0b11, bus.get(UESTA1X)), (2, 0), "{kind:?}");
        assert_eq!(bus.get(UEINTX), 0, "{kind:?}");

        assert_eq!(bus.step(), Ok(vec![1]), "{kind:?}");
        assert_eq!(bus.get(UESTA0X) & 0b11, 1, "{kind:?}");
        assert_eq!(bus.get(UEINTX), UEINTX_TXINI | UEINTX_FIFOCON | UEINTX_RWAL, "{kind:?}");
        bus.send(&[3]);
        assert_eq!(bus.step(), Ok(vec![2]), "{kind:?}");
        assert_eq!(bus.step(), Ok(vec![3]), "{kind:?}");
        assert_eq!(bus.get(UESTA0X) & 0b11, 0, "{kind:?}");
    }
}

/// USB 2.0 section 8.6.4: a packet that the host did not acknowledge goes again
/// with the same toggle. Until then its bank is not free.
#[test]
fn a_packet_that_the_host_did_not_acknowledge_goes_again() {
    for kind in KINDS {
        let steps = vec![Step::InLost, Step::InLost, Step::In(Data0), Step::In(Data1)];
        let mut bus = bus(kind, BULK_IN, 1, steps);
        bus.send(&[1, 2]);
        for _ in 0..2 {
            assert_eq!(bus.step(), Ok(vec![1, 2]), "{kind:?}");
            assert_eq!((bus.get(UEINTX), bus.get(UESTA0X) & 0b11), (0, 1), "{kind:?}");
        }
        assert_eq!(bus.step(), Ok(vec![1, 2]), "{kind:?}");
        bus.send(&[3]);
        assert_eq!(bus.step(), Ok(vec![3]), "{kind:?}");
    }
}

/// Section 22.11: "All following requests will be handshak'ed with a STALL
/// until the STALLRQC bit is set", and each sets STALLEDI. "The host will then
/// send a command to reset the STALL: the firmware just has to set the STALLRQC
/// bit and to reset the endpoint." Section 22.3: that "may be associated with a
/// clear of the data toggle command (RSTDT bit) as an answer to the
/// CLEAR_FEATURE USB command".
#[test]
fn an_in_endpoint_stalls_until_stallrqc_is_set() {
    for kind in KINDS {
        let steps = vec![Step::In(Data0), Step::In(Data1), Step::In(Data1), Step::In(Data0)];
        let mut bus = bus(kind, BULK_IN, 1, steps);
        bus.send(&[1]);
        bus.step().unwrap();
        bus.send(&[2]);
        bus.set(UECONX, UECONX_EPEN | UECONX_STALLRQ);
        for _ in 0..2 {
            assert_eq!(bus.step(), Err(Failure::Stall), "{kind:?}");
            assert_eq!(bus.get(UEINTX), UEINTX_STALLEDI, "{kind:?}");
            bus.clear(UEINTX_STALLEDI | UEINTX_KILLBK);
        }
        bus.set(UECONX, UECONX_EPEN | UECONX_STALLRQC | UECONX_RSTDT);
        bus.set(UERST, 1 << N);
        bus.set(UERST, 0);
        bus.send(&[3]);
        assert_eq!(bus.step(), Ok(vec![3]), "{kind:?}");
    }
}

/// Section 22.3: an endpoint reset clears the banks, and "The data toggle field
/// remains unchanged." Section 22.6: a clear of EPEN "resets the data toggle
/// field".
#[test]
fn only_clearing_epen_resets_the_toggle() {
    for kind in KINDS {
        for (by_epen, toggle) in [(false, Data1), (true, Data0)] {
            let steps = vec![Step::In(Data0), Step::In(Data1), Step::In(toggle)];
            let mut bus = bus(kind, BULK_IN, 1, steps);
            bus.send(&[1]);
            bus.step().unwrap();
            bus.send(&[2]);
            if by_epen {
                bus.set(UECONX, 0);
                bus.set(UECONX, UECONX_EPEN);
            } else {
                bus.set(UERST, 1 << N);
                bus.set(UERST, 0);
            }
            assert_eq!(bus.step(), Err(Failure::Nak), "{kind:?}: the bank was cleared");
            bus.send(&[3]);
            assert_eq!(bus.step(), Ok(vec![3]), "{kind:?}");
        }
    }
}

/// Section 22.18.2: KILLBK is "to kill the last written bank". The datasheet
/// does not say what it does to a bank that the device has sent and the host
/// has not acknowledged: a fault.
#[test]
fn killbk_kills_a_bank_that_was_not_sent() {
    for kind in KINDS {
        let mut bus = bus(kind, BULK_IN, 2, vec![Step::InLost, Step::In(Data0), Step::In(Data1)]);
        bus.send(&[1]);
        bus.send(&[2]);
        bus.step().unwrap();
        bus.set(UEINTX, UEINTX_KILLBK);
        assert_eq!(bus.get(UESTA0X) & 0b11, 1, "{kind:?}");
        let what = "killing a bank of a USB IN endpoint that is being sent (UEINTX KILLBK)";
        let expected = fault(kind, "USB_DEVICE", PeripheralFault::Undefined { what });
        let killed = bus.mcu.write(UEINTX.into(), Size::Byte, UEINTX_KILLBK.into());
        assert_eq!(killed, expected, "{kind:?}");
        assert_eq!(bus.step(), Ok(vec![1]), "{kind:?}");
        assert_eq!(bus.step(), Err(Failure::Nak), "{kind:?}");
    }
}

/// USB 2.0 section 8.4.6.4: a function ignores a SETUP to an endpoint that is
/// not a control endpoint. An endpoint has one direction (section 5.3.1), so
/// one for IN takes no OUT. The datasheets do not say so of the controller.
#[test]
fn an_in_endpoint_does_not_answer_a_setup_or_an_out() {
    for kind in KINDS {
        let steps = vec![Step::Setup([0; 8]), Step::Out(Data0, vec![1])];
        let mut bus = bus(kind, BULK_IN, 1, steps);
        for _ in 0..2 {
            assert_eq!(bus.step(), Err(Failure::Timeout), "{kind:?}");
            assert_eq!(bus.get(UEINTX), UEINTX_TXINI | UEINTX_FIFOCON | UEINTX_RWAL, "{kind:?}");
        }
    }
}
