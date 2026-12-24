//! Tests of a USB function inside a chip, in a peripheral with a clock of its
//! own. They cite the USB 2.0 specification of 27 April 2000.

#[path = "../../core/tests/support/toy.rs"]
#[expect(dead_code, reason = "these tests use only part of the toy core")]
mod toy;

use std::collections::BTreeMap;
use std::sync::{Arc, Mutex, OnceLock};

use microsim_core::chip::{Chip, SharedState, Standalone};
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{AddressMap, BusCx, MemoryMapped, PeripheralId, Peripherals, Size};
use microsim_core::sim::net::{Drive, Electrical};
use microsim_core::sim::{Builder, Stop, Task, Time};
use microsim_core::{ComponentFault, Fault, FindingKind, PeripheralFault};
use microsim_proto::usb::packet::{DataPid, TokenPid};
use microsim_proto::usb::transaction::{Endpoint, Failure, Function, Host, InReply, OutReply};
use microsim_proto::usb::{Connection, Pins};
use toy::{Config, Toy};

/// The frequency of the CPU's clock, whose edges are not those of the bits.
const CPU_HZ: u64 = 16_000_000;

/// The frequency of the USB controller's clock: four cycles to a bit.
const USB_HZ: u64 = 48_000_000;

/// When the host starts, between two edges of either clock.
const START: Time = Time::from_ps(1_007_000);

/// When a test stops: after the host's reset of 50 ms, and long after the
/// transactions that follow it.
const END: Time = Time::from_ms(60);

const ADDRESS: u8 = 3;

/// A GET_DESCRIPTOR request for the device descriptor (section 9.4.3).
const REQUEST: [u8; 8] = [0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 0x40, 0x00];

/// What the function took: the token's PID and endpoint, and the data.
type Taken = Vec<(TokenPid, u8, Option<Vec<u8>>)>;

/// The registers of the USB controller, of which it has none.
#[derive(Clone)]
struct Controller;

impl MemoryMapped for Controller {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(0)
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

impl Registers for Controller {}

/// Data as long as a packet carries, with runs of ones to stuff.
fn data() -> Vec<u8> {
    (0..64).map(|byte| if byte % 3 == 0 { 0xff } else { byte }).collect()
}

/// A function at [`ADDRESS`] that takes every SETUP and OUT, and answers an IN
/// with [`data`] on endpoint 1 and with a NAK on the others.
async fn answer(cx: Cx<Controller>, connection: Connection, taken: Arc<Mutex<Taken>>) {
    let mut function = Function::connect(cx, connection);
    loop {
        let Ok((pid, endpoint)) = function.token().await else {
            function.set_address(ADDRESS);
            continue;
        };
        let data = match pid {
            TokenPid::Setup => function.setup(endpoint).await,
            TokenPid::Out => function.out(endpoint, OutReply::Accept).await,
            TokenPid::In => {
                let reply = if endpoint == 1 { InReply::Data(data()) } else { InReply::Nak };
                function.r#in(endpoint, reply).await;
                None
            }
        };
        taken.lock().unwrap().push((pid, endpoint, data));
    }
}

/// A chip with a USB function in an oscillator of `usb_hz`, or on the CPU's
/// clock if `None`, and the bus that its pins are on, held idle. Also returns
/// what the function takes.
fn chip(usb_hz: Option<u64>) -> (Standalone<Toy>, Pins, Arc<Mutex<Taken>>) {
    let bus = Arc::new(OnceLock::new());
    let taken = Arc::<Mutex<Taken>>::default();
    let (built, kept) = (bus.clone(), taken.clone());
    let peripherals = Box::new(move |b: &mut Builder| {
        let pins = Pins { dp: b.add_net("D+"), dm: b.add_net("D-") };
        built.set(pins).expect("built once");
        for (net, pull) in [(pins.dp, Drive::PullUp), (pins.dm, Drive::PullDown)] {
            let driver = b.add_driver(net, Electrical::PLACEHOLDER);
            b.drive(driver, pull);
        }
        let connection = Connection::new(b, pins, "a USB controller");
        let behaviour = move |cx| answer(cx, connection, kept.clone());
        let mut peripherals = Peripherals::new();
        peripherals.push("USB", Async::new(Controller, behaviour));
        (peripherals, AddressMap::new())
    });
    let setup = Box::new(move |chip: &mut Chip| {
        if let Some(hz) = usb_hz {
            let clock = chip.add_oscillator(hz, true);
            chip.place(PeripheralId::from_index(0), clock);
        }
    });
    let config = Config {
        rate: CPU_HZ.into(),
        ops: Vec::new(),
        peripherals,
        shared: SharedState::default(),
        pins: BTreeMap::new(),
        supplies: Vec::new(),
        setup,
    };
    let chip = Standalone::new(config).expect("the chip builds");
    let pins = *bus.get().expect("the chip is built");
    (chip, pins, taken)
}

/// What the host saw of a SETUP, an OUT and an IN on endpoint 1 and of an IN on
/// endpoint 2.
type Seen =
    (Result<(), Failure>, Result<(), Failure>, Result<Vec<u8>, Failure>, Result<Vec<u8>, Failure>);

/// A host that resets the function and then starts the transactions of
/// [`Seen`].
fn host(chip: &mut Standalone<Toy>, pins: Pins) -> Task<Seen> {
    let rails = chip.rails;
    let mut bench = chip.sim.build_component("U2", None).on(rails);
    let mut host = Host::new(&mut bench, pins, "a USB host");
    bench.spawn(move |cx| async move {
        cx.until(START).await;
        host.reset().await;
        let (mut one, mut two) = (Endpoint::new(ADDRESS, 1), Endpoint::new(ADDRESS, 2));
        let setup = host.setup(&mut one, REQUEST).await;
        let out = host.out(&mut one, &data()).await;
        // A SETUP sets both of the function's toggles to DATA1, and the host
        // keeps the endpoint's two directions as one.
        one.toggle = DataPid::Data1;
        let taken = host.r#in(&mut one).await;
        let nakked = host.r#in(&mut two).await;
        (setup, out, taken, nakked)
    })
}

/// A function in a controller's clock of 48 MHz takes part in transactions with
/// a host that is on no clock of the chip. The host finds nothing wrong with
/// the timing of what it sends: the jitter and data rate of section 7.1.13.1.1
/// and table 7-9, and the response within 7.5 bit times of section 7.1.18.1.
#[test]
fn a_function_in_a_chip_answers_a_host_from_its_own_clock() {
    let (mut chip, pins, taken) = chip(Some(USB_HZ));
    let host = host(&mut chip, pins);
    assert_eq!(chip.advance_to(END), Ok(Stop::Deadline));
    let seen = chip.sim.take_result(&host).expect("the host is done");
    assert_eq!(seen, (Ok(()), Ok(()), Ok(data()), Err(Failure::Nak)));
    let expected = [
        (TokenPid::Setup, 1, Some(REQUEST.to_vec())),
        (TokenPid::Out, 1, Some(data())),
        (TokenPid::In, 1, None),
        (TokenPid::In, 2, None),
    ];
    assert_eq!(*taken.lock().unwrap(), expected);
}

/// On a CPU's clock of 16 MHz, a function sees the bus change up to 62.5 ns
/// late. It sees less than the two bit times of section 7.1.18.1, 166.7 ns,
/// between two packets that the host sends just so far apart, which is a
/// finding.
#[test]
fn a_function_on_the_cpus_clock_is_a_finding() {
    let (mut chip, pins, _) = chip(None);
    host(&mut chip, pins);
    let Err(Fault::Component { fault: ComponentFault::Finding { kind, by, .. }, .. }) =
        chip.advance_to(END)
    else {
        panic!("no finding");
    };
    assert_eq!((kind, by), (FindingKind::Protocol, "USB TIPD, the inter-packet delay"));
}
