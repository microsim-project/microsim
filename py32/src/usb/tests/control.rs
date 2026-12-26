//! Endpoint 0: RM section 34.4.7.

use super::super::control::*;
use super::*;

/// GET_DESCRIPTOR for 18 bytes of the device descriptor, SET_ADDRESS to 3, and
/// a request of a class with 70 bytes for the device (USB 2.0 section 9.4).
const READ: [u8; 8] = [0x80, 6, 0, 1, 0, 0, 18, 0];
const NO_DATA: [u8; 8] = [0, 5, 3, 0, 0, 0, 0, 0];
const WRITE: [u8; 8] = [0x21, 9, 0, 2, 0, 0, 70, 0];

/// Endpoint 0 as the host has it after a SETUP.
fn data1() -> Endpoint {
    Endpoint { toggle: DataPid::Data1, ..Endpoint::new(0, 0) }
}

/// Take the request that has come.
fn take(bus: &mut Bus, request: [u8; 8]) {
    assert_eq!((bus.get(INT_IN), bus.get(CSR0), bus.get(COUNT0)), (1, OUT_PKT_RDY, 8));
    assert_eq!(bus.unload(0, 8), request);
}

/// RM section 34.4.7.1: the second interrupt "simply acknowledges the
/// successful completion of the request". Section 34.5.1: Update is "cleared
/// when the address takes effect (at the end of the transfer)".
#[test]
fn a_request_without_data_ends_with_its_status_stage() {
    let mut bus = Bus::attached();
    bus.setup(NO_DATA);
    take(&mut bus, NO_DATA);
    assert_eq!(bus.r#in(&mut data1()), Err(Failure::Nak), "not taken yet");
    bus.set(ADDR, 3);
    assert_eq!(bus.get(ADDR), 1 << 7 | 3);
    bus.set(CSR0, SERVICED_OUT_PKT_RDY | DATA_END);
    assert_eq!((bus.get(CSR0), bus.get(INT_IN)), (0, 0));
    assert_eq!(bus.r#in(&mut data1()), Ok(vec![]));
    bus.wait(Time::from_us(2));
    assert_eq!((bus.get(CSR0), bus.get(INT_IN), bus.get(ADDR)), (0, 1, 3));
    let result = bus.run(async |mut host| host.setup(&mut Endpoint::new(3, 0), READ).await);
    assert_eq!(result, Ok(()));
}

/// RM section 34.4.7.1 has firmware set DataEnd with ServicedOutPktRdy. Without
/// it, by section 34.4.7.4, SetupEnd tells that the host has gone on to the
/// status stage, which is how the Rust crate musb learns that it may take the
/// address of SET_ADDRESS.
#[test]
fn a_request_without_data_that_ends_before_dataend_sets_setupend() {
    let mut bus = Bus::attached();
    bus.setup(NO_DATA);
    take(&mut bus, NO_DATA);
    bus.set(CSR0, SERVICED_OUT_PKT_RDY);
    assert_eq!(bus.r#in(&mut data1()), Ok(vec![]));
    bus.wait(Time::from_us(2));
    assert_eq!((bus.get(CSR0), bus.get(INT_IN)), (SETUP_END, 1));
    bus.set(CSR0, SERVICED_SETUP_END);
    assert_eq!(bus.get(CSR0), 0);
}

/// Puya's driver writes ADD in the interrupt that follows the status stage.
#[test]
fn an_address_written_between_transfers_acts_at_once() {
    let mut bus = Bus::attached();
    bus.set(ADDR, 3);
    assert_eq!(bus.get(ADDR), 3);
    let result = bus.run(async |mut host| host.setup(&mut Endpoint::new(3, 0), READ).await);
    assert_eq!(result, Ok(()));
}

/// RM section 34.4.7.3: an interrupt after each packet, and another after the
/// status stage.
#[test]
fn a_read_request_sends_what_the_fifo_holds() {
    let mut bus = Bus::attached();
    let mut endpoint = data1();
    bus.setup(READ);
    take(&mut bus, READ);
    bus.set(CSR0, SERVICED_OUT_PKT_RDY);
    assert_eq!(bus.r#in(&mut endpoint), Err(Failure::Nak), "no data yet");
    for (part, control) in [(&[7; 16][..], 0), (&[8, 9], DATA_END)] {
        bus.load(0, part);
        bus.set(CSR0, IN_PKT_RDY | control);
        assert_eq!((bus.get(CSR0), bus.get(INT_IN)), (IN_PKT_RDY, 0));
        assert_eq!(bus.r#in(&mut endpoint), Ok(part.to_vec()));
        bus.wait(Time::from_us(2));
        assert_eq!((bus.get(CSR0), bus.get(INT_IN)), (0, 1));
    }
    assert_eq!(bus.out(&mut data1(), &[]), Ok(()));
    assert_eq!((bus.get(CSR0), bus.get(INT_IN)), (0, 1));
}

/// RM section 34.4.7.2.
#[test]
fn a_write_request_gives_its_packets_to_the_fifo() {
    let mut bus = Bus::attached();
    let mut endpoint = data1();
    bus.setup(WRITE);
    take(&mut bus, WRITE);
    assert_eq!(bus.out(&mut endpoint, &[1; 64]), Err(Failure::Nak), "not taken yet");
    bus.set(CSR0, SERVICED_OUT_PKT_RDY);
    for (data, control) in [(&[1; 64][..], 0), (&[2; 6], DATA_END)] {
        assert_eq!(bus.out(&mut endpoint, data), Ok(()));
        assert_eq!((bus.get(INT_IN), bus.get(CSR0)), (1, OUT_PKT_RDY));
        assert_eq!(usize::from(bus.get(COUNT0)), data.len());
        assert_eq!(bus.unload(0, data.len()), data);
        bus.set(CSR0, SERVICED_OUT_PKT_RDY | control);
    }
    assert_eq!(bus.r#in(&mut data1()), Ok(vec![]));
    bus.wait(Time::from_us(2));
    assert_eq!((bus.get(CSR0), bus.get(INT_IN)), (0, 1));
}

/// RM section 34.4.7.1: a request that firmware does not know gets a STALL. RM
/// section 34.5.5: SendStall is cleared then, and SentStall set.
#[test]
fn send_stall_ends_a_request_with_a_stall() {
    let mut bus = Bus::attached();
    for request in [NO_DATA, READ, WRITE] {
        bus.setup(request);
        take(&mut bus, request);
        bus.set(CSR0, SERVICED_OUT_PKT_RDY | SEND_STALL);
        let result = match request {
            WRITE => bus.out(&mut data1(), &[1; 64]),
            _ => bus.r#in(&mut data1()).map(|_| ()),
        };
        assert_eq!(result, Err(Failure::Stall));
        bus.wait(Time::from_us(2));
        assert_eq!((bus.get(CSR0), bus.get(INT_IN)), (SENT_STALL, 1));
        bus.set(CSR0, 0);
        assert_eq!(bus.get(CSR0), 0);
    }
}

/// RM section 34.4.7.4 lists what the device answers with a STALL by itself:
/// more data than DataEnd has, either way, and data in the status stage of a
/// read request.
#[test]
fn a_host_that_breaks_the_protocol_gets_a_stall() {
    let mut bus = Bus::attached();
    // An OUT after DataEnd.
    bus.setup(WRITE);
    bus.set(CSR0, SERVICED_OUT_PKT_RDY | DATA_END);
    assert_eq!(bus.out(&mut data1(), &[1]), Err(Failure::Stall));
    assert_eq!(bus.get(CSR0), SENT_STALL);
    // An IN after the last packet, and data in the status stage.
    for is_in in [true, false] {
        bus.set(CSR0, 0);
        bus.setup(READ);
        bus.set(CSR0, SERVICED_OUT_PKT_RDY);
        bus.load(0, &[1]);
        bus.set(CSR0, IN_PKT_RDY | DATA_END);
        let mut endpoint = data1();
        assert_eq!(bus.r#in(&mut endpoint), Ok(vec![1]));
        let result = match is_in {
            true => bus.r#in(&mut endpoint).map(|_| ()),
            false => bus.out(&mut data1(), &[1]),
        };
        assert_eq!(result, Err(Failure::Stall));
        assert_eq!(bus.get(CSR0), SENT_STALL);
    }
}

/// RM section 34.4.7.4: "If the host enters the state phase before transmitting
/// all of the requested data [...] then the SetupEnd bit will be set and an
/// Endpoint 0 interrupt will be generated." Section 34.5.5: it "clears the
/// FIFO", and ServicedSetupEnd clears it.
#[test]
fn an_early_status_stage_sets_setup_end() {
    let mut bus = Bus::attached();
    // A read with a packet that was not sent, and one with nothing to send yet.
    for loads in [true, false] {
        bus.setup(READ);
        bus.set(CSR0, SERVICED_OUT_PKT_RDY);
        if loads {
            bus.load(0, &[1]);
            bus.set(CSR0, IN_PKT_RDY);
        }
        bus.get(INT_IN);
        assert_eq!(bus.out(&mut data1(), &[]), Ok(()));
        assert_eq!((bus.get(CSR0), bus.get(INT_IN)), (SETUP_END, 1));
        bus.set(CSR0, SERVICED_SETUP_END);
        assert_eq!(bus.get(CSR0), 0);
    }
    // A write with only the first of its packets.
    let mut endpoint = data1();
    bus.setup(WRITE);
    bus.set(CSR0, SERVICED_OUT_PKT_RDY);
    assert_eq!(bus.out(&mut endpoint, &[1; 64]), Ok(()));
    bus.set(CSR0, SERVICED_OUT_PKT_RDY);
    assert_eq!(bus.r#in(&mut data1()), Ok(vec![]));
    bus.wait(Time::from_us(2));
    assert_eq!(bus.get(CSR0), SETUP_END);
}

/// The same section: "If the OutPktRdy bit is set, this indicates that the host
/// has sent another" SETUP.
#[test]
fn a_setup_within_a_transfer_sets_setup_end_too() {
    let mut bus = Bus::attached();
    bus.setup(READ);
    bus.set(CSR0, SERVICED_OUT_PKT_RDY);
    bus.load(0, &[1]);
    bus.set(CSR0, IN_PKT_RDY);
    bus.get(INT_IN);
    bus.setup(NO_DATA);
    assert_eq!((bus.get(CSR0), bus.get(INT_IN)), (SETUP_END | OUT_PKT_RDY, 1));
    assert_eq!(bus.unload(0, 8), NO_DATA);
}

/// USB 2.0 section 8.6.3: data that comes again with the same toggle is
/// acknowledged, and dropped.
#[test]
fn a_repeated_packet_is_dropped() {
    let mut bus = Bus::attached();
    bus.setup(WRITE);
    bus.set(CSR0, SERVICED_OUT_PKT_RDY);
    assert_eq!(bus.out(&mut data1(), &[1; 64]), Ok(()));
    bus.set(CSR0, SERVICED_OUT_PKT_RDY);
    assert_eq!(bus.out(&mut data1(), &[1; 64]), Ok(()));
    assert_eq!(bus.get(CSR0), 0);
}

#[test]
fn the_fifo_holds_the_64_bytes_of_a_packet() {
    let mut bus = Bus::attached();
    bus.setup(READ);
    let fault = bus.refused(reg::FIFO, 1);
    assert!(fault.contains("holds a received packet"), "{fault}");
    bus.unload(0, 8);
    let fault = bus.unreadable(reg::FIFO);
    assert!(fault.contains("past the received data"), "{fault}");
    bus.set(CSR0, SERVICED_OUT_PKT_RDY);
    bus.load(0, &[1; 64]);
    let fault = bus.refused(reg::FIFO, 1);
    assert!(fault.contains("without room"), "{fault}");
}
