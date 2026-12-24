//! Bulk and interrupt OUT endpoints.

use super::DataPid::{Data0, Data1};
use super::*;

const BULK_OUT: u8 = 0b10 << 6;
const INTERRUPT_OUT: u8 = 0b11 << 6;

/// An endpoint that has two banks on both chips.
const N: u8 = 3;

/// The flags of an OUT endpoint whose bank has a packet to read.
const FULL: u8 = UEINTX_RXOUTI | UEINTX_FIFOCON | UEINTX_RWAL;

/// The device of `kind` with endpoint [`N`] an OUT endpoint of 8 bytes in
/// `banks`, as `uecfg0` configures it, and a host that runs `steps` with it.
fn bus(kind: Kind, uecfg0: u8, banks: u8, steps: Vec<Step>) -> Bus {
    let mut bus = Bus::at(kind, 0, steps.into_iter().map(|step| (N, step)).collect());
    bus.activate(N, uecfg0, 0, banks);
    bus
}

impl Bus {
    /// Take the packet in the bank and free it, as section 22.13.2 has the CPU
    /// do.
    fn receive(&mut self) -> Vec<u8> {
        self.clear(UEINTX_RXOUTI);
        let count = self.get(UEBCLX);
        let data = self.read(count.into());
        self.clear(UEINTX_FIFOCON);
        data
    }
}

/// Section 22.13.1: "Each time the current bank is full, the RXOUTI and the
/// FIFOCON bits are set", which RXOUTE makes an interrupt. RWAL is "cleared by
/// hardware when the bank is empty". Section 22.18.2: DTSEQ is "the last data
/// toggle received on the current bank", and NAKOUTI is set as a packet gets a
/// NAK, here as the one bank is not free.
#[test]
fn an_out_endpoint_receives_a_packet_and_frees_its_bank() {
    for kind in KINDS {
        for uecfg0 in [BULK_OUT, INTERRUPT_OUT] {
            let steps = vec![
                Step::Out(Data0, vec![1, 2, 3]),
                Step::Out(Data1, vec![4]),
                Step::Out(Data1, vec![4]),
            ];
            let mut bus = bus(kind, uecfg0, 1, steps);
            bus.set(UEIENX, UEINTX_RXOUTI);
            assert_eq!(bus.step(), Ok(vec![]), "{kind:?}");
            assert_eq!(bus.get(UEINTX), FULL, "{kind:?}");
            assert_eq!(bus.get(UEINT), 1 << N, "{kind:?}");
            assert_eq!(bus.get(UESTA0X), UESTA0X_CFGOK | 1, "{kind:?}");
            bus.clear(UEINTX_RXOUTI);
            assert_eq!(bus.get(UEINT), 0, "{kind:?}");
            assert_eq!(bus.get(UEBCLX), 3, "{kind:?}");
            assert_eq!(bus.read(1), [1], "{kind:?}");
            assert_eq!(bus.get(UEBCLX), 2, "{kind:?}");
            assert_eq!(bus.step(), Err(Failure::Nak), "{kind:?}");
            let read = UEINTX_FIFOCON | UEINTX_NAKOUTI;
            assert_eq!(bus.get(UEINTX), read | UEINTX_RWAL, "{kind:?}");
            assert_eq!(bus.read(2), [2, 3], "{kind:?}");
            assert_eq!(bus.get(UEINTX), read, "{kind:?}");
            bus.clear(UEINTX_FIFOCON | UEINTX_NAKOUTI);
            assert_eq!((bus.get(UEINTX), bus.get(UESTA0X)), (0, UESTA0X_CFGOK), "{kind:?}");
            assert_eq!(bus.step(), Ok(vec![]), "{kind:?}");
            assert_eq!(bus.get(UESTA0X), UESTA0X_CFGOK | 0b01 << 2 | 1, "{kind:?}");
            assert_eq!(bus.receive(), [4], "{kind:?}");
        }
    }
}

/// Section 22.13.2: "If the endpoint uses 2 banks, the second one can be filled
/// by the HOST while the current one is being read by the CPU. Then, when the
/// CPU clear FIFOCON, the next bank may be already ready and RXOUTI is set
/// immediately."
#[test]
fn two_banks_are_received_in_order() {
    for kind in KINDS {
        let steps = vec![
            Step::Out(Data0, vec![1]),
            Step::Out(Data1, vec![2, 3]),
            Step::Out(Data0, vec![4]),
            Step::Out(Data0, vec![4]),
        ];
        let mut bus = bus(kind, BULK_OUT, 2, steps);
        bus.step().unwrap();
        bus.clear(UEINTX_RXOUTI);
        assert_eq!(bus.step(), Ok(vec![]), "{kind:?}");
        assert_eq!(bus.get(UEINTX), UEINTX_FIFOCON | UEINTX_RWAL, "{kind:?}: of the first bank");
        assert_eq!((bus.get(UESTA0X), bus.get(UESTA1X)), (UESTA0X_CFGOK | 2, 0), "{kind:?}");
        assert_eq!(bus.step(), Err(Failure::Nak), "{kind:?}");
        bus.clear(UEINTX_NAKOUTI);
        assert_eq!(bus.read(1), [1], "{kind:?}");
        bus.clear(UEINTX_FIFOCON);
        assert_eq!(bus.get(UEINTX), FULL, "{kind:?}");
        let second = UESTA0X_CFGOK | 0b01 << 2 | 1;
        assert_eq!((bus.get(UESTA0X), bus.get(UESTA1X)), (second, 1), "{kind:?}");
        assert_eq!(bus.step(), Ok(vec![]), "{kind:?}");
        assert_eq!(bus.receive(), [2, 3], "{kind:?}");
        assert_eq!(bus.receive(), [4], "{kind:?}");
        assert_eq!((bus.get(UEINTX), bus.get(UESTA1X)), (0, 1), "{kind:?}");
    }
}

/// USB 2.0 section 8.6.3: data with the toggle of the last packet is that
/// packet again. It is acknowledged and dropped, also while no bank is free.
#[test]
fn a_repeated_packet_is_acknowledged_and_dropped() {
    for kind in KINDS {
        let out = |toggle| Step::Out(toggle, vec![1]);
        let steps = vec![out(Data0), out(Data0), out(Data1), out(Data1)];
        let mut bus = bus(kind, BULK_OUT, 1, steps);
        bus.step().unwrap();
        assert_eq!(bus.step(), Ok(vec![]), "{kind:?}");
        assert_eq!(bus.get(UEINTX), FULL, "{kind:?}");
        bus.receive();
        assert_eq!(bus.get(UEINTX), 0, "{kind:?}");
        bus.step().unwrap();
        bus.receive();
        assert_eq!(bus.step(), Ok(vec![]), "{kind:?}");
        assert_eq!(bus.get(UEINTX), 0, "{kind:?}");
    }
}

/// Section 22.11: with STALLRQ set, "The incoming packets will be discarded
/// (RXOUTI and RWAL will not be set)", and STALLEDI is. RSTDT has "the next
/// received packet" be DATA0 again (section 22.18.2).
#[test]
fn an_out_endpoint_stalls_until_stallrqc_is_set() {
    for kind in KINDS {
        let out = |toggle| Step::Out(toggle, vec![1]);
        let mut bus = bus(kind, BULK_OUT, 1, vec![out(Data0), out(Data1), out(Data0)]);
        bus.step().unwrap();
        bus.receive();
        bus.set(UECONX, UECONX_EPEN | UECONX_STALLRQ);
        assert_eq!(bus.step(), Err(Failure::Stall), "{kind:?}");
        assert_eq!(bus.get(UEINTX), UEINTX_STALLEDI, "{kind:?}");
        bus.clear(UEINTX_STALLEDI);
        bus.set(UECONX, UECONX_EPEN | UECONX_STALLRQC | UECONX_RSTDT);
        assert_eq!(bus.step(), Ok(vec![]), "{kind:?}");
        assert_eq!(bus.receive(), [1], "{kind:?}");
    }
}

/// Section 22.18.2: RXOUTI signals "that the current bank contains a new
/// packet", and RWAL that it "is not empty", which it is after a packet without
/// data.
#[test]
fn an_empty_packet_sets_rxouti_but_not_rwal() {
    for kind in KINDS {
        let mut bus = bus(kind, BULK_OUT, 1, vec![Step::Out(Data0, vec![])]);
        bus.step().unwrap();
        assert_eq!(bus.get(UEINTX), UEINTX_RXOUTI | UEINTX_FIFOCON, "{kind:?}");
        assert_eq!((bus.get(UEBCLX), bus.get(UESTA0X) & 0b11), (0, 1), "{kind:?}");
    }
}

/// Section 22.16: a packet too long for the bank sets OVERFI, "The packet is
/// acknowledged", and "The bank is filled with the first bytes of the packet."
/// Section 22.18.2: RWAL is never set "in case of error".
#[test]
fn a_packet_longer_than_the_bank_is_cut_short() {
    for kind in KINDS {
        let mut bus = bus(kind, BULK_OUT, 1, vec![Step::Out(Data0, (0..10).collect())]);
        assert_eq!(bus.step(), Ok(vec![]), "{kind:?}");
        assert_eq!(bus.get(UEINTX), UEINTX_RXOUTI | UEINTX_FIFOCON, "{kind:?}");
        assert_eq!(bus.get(UESTA0X), UESTA0X_CFGOK | UESTA0X_OVERFI | 1, "{kind:?}");
        bus.set(UESTA0X, 0);
        assert_eq!(bus.get(UEINTX), FULL, "{kind:?}");
        assert_eq!(bus.receive(), (0..8).collect::<Vec<u8>>(), "{kind:?}");
    }
}

/// Section 22.13.1: "RXOUTI shall always be cleared before clearing FIFOCON."
/// What not doing so does is not said: a fault. A write that clears both is
/// taken as clearing RXOUTI first. What the CPU has not read of the bank is
/// lost, as FIFOCON is "to free the current bank" (section 22.18.2).
#[test]
fn clearing_fifocon_before_rxouti_faults() {
    for kind in KINDS {
        let out = |toggle, byte| Step::Out(toggle, vec![byte]);
        let mut bus = bus(kind, BULK_OUT, 1, vec![out(Data0, 1), out(Data1, 2)]);
        bus.step().unwrap();
        let what = "clearing FIFOCON before RXOUTI (UEINTX)";
        let expected = fault(kind, "USB_DEVICE", PeripheralFault::Undefined { what });
        let cleared = bus.mcu.write(UEINTX.into(), Size::Byte, (!UEINTX_FIFOCON).into());
        assert_eq!(cleared, expected, "{kind:?}");
        bus.clear(UEINTX_RXOUTI | UEINTX_FIFOCON);
        assert_eq!(bus.get(UEINTX), 0, "{kind:?}");
        bus.step().unwrap();
        assert_eq!(bus.receive(), [2], "{kind:?}");
    }
}

/// As in the other direction, an OUT endpoint takes neither a SETUP nor an IN.
#[test]
fn an_out_endpoint_does_not_answer_a_setup_or_an_in() {
    for kind in KINDS {
        let mut bus = bus(kind, BULK_OUT, 1, vec![Step::Setup([0; 8]), Step::In(Data0)]);
        for _ in 0..2 {
            assert_eq!(bus.step(), Err(Failure::Timeout), "{kind:?}");
            assert_eq!(bus.get(UEINTX), 0, "{kind:?}");
        }
    }
}

/// Atmel-7766J section 21.9: two endpoints can "use a common area. The data of
/// those endpoints are potentially lost." Here endpoint 2, allocated last,
/// slides endpoint 3 into endpoint 4. A packet that overwrites data of the
/// other faults, and one that does not is received.
#[test]
fn a_packet_that_overwrites_the_data_of_an_overlapping_endpoint_faults() {
    const BULK_IN: u8 = BULK_OUT | 1;
    for kind in KINDS {
        for (written, overwrites) in [(56, false), (57, true)] {
            let mut bus = Bus::at(kind, 0, vec![(4, Step::Out(Data0, vec![7]))]);
            bus.activate(0, 0, 0, 1);
            bus.activate(3, BULK_IN, 3, 1);
            bus.activate(4, BULK_OUT, 3, 1);
            bus.activate(2, BULK_IN, 0, 1);
            bus.set(UENUM, 3);
            bus.write(&vec![0; written]);
            let what = "overwriting the data of a USB endpoint whose memory overlaps another's \
                        (UECFG1X ALLOC)";
            let outcome = bus.try_step().map(|_| ());
            let expected = if overwrites {
                fault(kind, "USB BUS", PeripheralFault::Undefined { what })
            } else {
                Ok(())
            };
            assert_eq!(outcome, expected, "{kind:?}: {written}");
        }
    }
}
