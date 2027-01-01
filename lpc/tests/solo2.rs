//! The firmware of a security key, Solo 2, on an LPCXpresso55S69 board: an
//! application in Rust on `lpc55-hal`, with its file system in the flash.
//! `solo2/build.sh` builds it.

use microsim_core::FindingKind;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::net::{Drive, Level, NetId};
use microsim_core::sim::{Task, TaskCx, Time};
use microsim_devices::usb::Host;
use microsim_proto::usb::transaction::Endpoint;
use p256::ecdsa::signature::Verifier;
use p256::ecdsa::{Signature, VerifyingKey};

use crate::bench::Bench;

/// The commands of CTAPHID, with the bit of a first packet (CTAP 2.1, section
/// 11.2.9).
const INIT: u8 = 0x86;
const CBOR: u8 = 0x90;
const KEEPALIVE: u8 = 0xBB;

/// The commands of the authenticator (section 6).
const MAKE_CREDENTIAL: u8 = 1;
const GET_ASSERTION: u8 = 2;

const BROADCAST: [u8; 4] = [0xFF; 4];

/// What the host has the key sign, in place of a hash.
const CLIENT_DATA: [u8; 32] = *b"the hash of the data of a client";

/// A value of CBOR, of the kinds that the key answers with.
#[derive(Clone, Debug, PartialEq)]
enum Value {
    Number(i64),
    Bytes(Vec<u8>),
    Text(String),
    Array(Vec<Value>),
    Map(Vec<(Value, Value)>),
    Simple(u8),
}

impl Value {
    /// Take a value off the start of `data` (RFC 8949, section 3).
    fn take(data: &mut &[u8]) -> Value {
        let first = bytes(data, 1)[0];
        let length = match first & 0x1F {
            small @ 0..24 => u64::from(small),
            size @ 24..28 => {
                bytes(data, 1 << (size - 24)).iter().fold(0, |n, &byte| n << 8 | u64::from(byte))
            }
            other => panic!("a length of {other}"),
        };
        let count = length as usize;
        match first >> 5 {
            0 => Value::Number(length as i64),
            1 => Value::Number(-1 - length as i64),
            2 => Value::Bytes(bytes(data, count)),
            3 => Value::Text(String::from_utf8(bytes(data, count)).unwrap()),
            4 => Value::Array((0..count).map(|_| Value::take(data)).collect()),
            5 => Value::Map((0..count).map(|_| (Value::take(data), Value::take(data))).collect()),
            7 => Value::Simple(count as u8),
            other => panic!("a value of kind {other}"),
        }
    }

    /// What a map has under the number `key`.
    fn at(&self, key: i64) -> &Value {
        self.find(&Value::Number(key))
    }

    fn named(&self, key: &str) -> &Value {
        self.find(&Value::Text(key.into()))
    }

    fn find(&self, key: &Value) -> &Value {
        let Value::Map(entries) = self else { panic!("{self:?} is not a map") };
        let entry = entries.iter().find(|(name, _)| name == key);
        &entry.unwrap_or_else(|| panic!("no {key:?} in {self:?}")).1
    }

    fn data(&self) -> &[u8] {
        let Value::Bytes(data) = self else { panic!("{self:?} is not bytes") };
        data
    }
}

fn bytes(data: &mut &[u8], count: usize) -> Vec<u8> {
    let (taken, rest) = data.split_at(count);
    *data = rest;
    taken.to_vec()
}

/// A request in CBOR: the command, and a map whose start is `map`.
fn request(command: u8, map: &[&[u8]]) -> Vec<u8> {
    [&[command][..], &map.concat()].concat()
}

/// The host's end of CTAPHID.
struct Key {
    host: Host,
    to: Endpoint,
    from: Endpoint,
    channel: [u8; 4],
}

impl Key {
    /// Enumerate the key and have it give the host a channel.
    async fn open(mut host: Host) -> Key {
        let found = host.enumerate(5).await.unwrap();
        assert_eq!((found.device.vendor, found.device.product), (0x1209, 0xBEEE));
        assert_eq!(found.strings[&1], "SoloKeys");
        let mut control = found.control;
        host.configuration_set(&mut control, 1).await.unwrap();
        let [to, from] = [(); 2].map(|()| Endpoint::new(5, 2));
        let mut key = Key { host, to, from, channel: BROADCAST };
        let answer = key.ask(INIT, b"microsim").await;
        assert_eq!(&answer[..8], b"microsim");
        key.channel = answer[8..12].try_into().unwrap();
        key
    }

    /// Send a message and return the answer, in packets of 64 bytes (section
    /// 11.2.4).
    async fn ask(&mut self, command: u8, message: &[u8]) -> Vec<u8> {
        let (first, rest) = message.split_at(message.len().min(57));
        let length = (message.len() as u16).to_be_bytes();
        self.send(&[&[command][..], &length, first].concat()).await;
        for (sequence, part) in rest.chunks(59).enumerate() {
            self.send(&[&[sequence as u8][..], part].concat()).await;
        }
        let start = loop {
            let packet = self.receive().await;
            if packet[0] != KEEPALIVE {
                break packet;
            }
        };
        assert_eq!(start[0], command, "{start:02x?}");
        let length = usize::from(u16::from_be_bytes([start[1], start[2]]));
        let mut answer = start[3..].to_vec();
        for sequence in 0.. {
            if answer.len() >= length {
                break;
            }
            let packet = self.receive().await;
            assert_eq!(packet[0], sequence);
            answer.extend(&packet[1..]);
        }
        answer.truncate(length);
        answer
    }

    /// Ask the authenticator and return the map that it answers with.
    async fn call(&mut self, message: &[u8]) -> Value {
        let answer = self.ask(CBOR, message).await;
        assert_eq!(answer[0], 0, "the status of command {}", message[0]);
        Value::take(&mut &answer[1..])
    }

    async fn send(&mut self, content: &[u8]) {
        let mut packet = [&self.channel[..], content].concat();
        packet.resize(64, 0);
        self.host.interrupt_out(&mut self.to, 4, &packet).await.unwrap();
    }

    async fn receive(&mut self) -> Vec<u8> {
        let packet = self.host.interrupt_in(&mut self.from, 4).await.unwrap();
        assert_eq!(packet[..4], self.channel);
        packet[4..].to_vec()
    }

    /// Have the key make a credential that it keeps, and return its
    /// identifier and its public key.
    async fn register(&mut self) -> (Vec<u8>, VerifyingKey) {
        // The map of section 6.1: the hash, the site, the user, ES256 as the
        // algorithm, and the option "rk" for a credential in the flash.
        let answer = self
            .call(&request(
                MAKE_CREDENTIAL,
                &[
                    b"\xA5\x01\x58\x20",
                    &CLIENT_DATA,
                    b"\x02\xA1\x62id\x6Bexample.org",
                    b"\x03\xA2\x62id\x44user\x64name\x64User",
                    b"\x04\x81\xA2\x63alg\x26\x64type\x6Apublic-key",
                    b"\x07\xA1\x62rk\xF5",
                ],
            ))
            .await;
        assert_eq!(*answer.at(1), Value::Text("packed".into()));
        let data = answer.at(2).data();
        // A user was present, and there is a credential (WebAuthn, section
        // 6.1). Its identifier's length follows the AAGUID.
        assert_eq!(data[32], 0x41);
        let length = usize::from(u16::from_be_bytes([data[53], data[54]]));
        let id = data[55..55 + length].to_vec();
        let public = Value::take(&mut &data[55 + length..]);
        let point = [&[4][..], public.at(-2).data(), public.at(-3).data()].concat();
        let public = VerifyingKey::from_sec1_bytes(&point).unwrap();
        // The key has no certificate, and signs with the credential's own key.
        verify(&public, data, answer.at(3).named("sig").data());
        (id, public)
    }

    /// Have the key sign with the credential that it keeps, `id`, and return
    /// its count of signatures.
    async fn sign(&mut self, (id, public): &(Vec<u8>, VerifyingKey)) -> u32 {
        let site = b"\xA2\x01\x6Bexample.org\x02\x58\x20";
        let answer = self.call(&request(GET_ASSERTION, &[site, &CLIENT_DATA])).await;
        assert_eq!(answer.at(1).named("id").data(), id);
        assert_eq!(answer.at(4).named("id").data(), b"user");
        let data = answer.at(2).data();
        verify(public, data, answer.at(3).data());
        u32::from_be_bytes(data[33..37].try_into().unwrap())
    }
}

/// Check the signature of the authenticator's data and the client's.
fn verify(public: &VerifyingKey, data: &[u8], signature: &[u8]) {
    let signature = Signature::from_der(signature).unwrap();
    public.verify(&[data, &CLIENT_DATA].concat(), &signature).unwrap();
}

/// Run `b` until `task` is done, for 2 s at most.
fn finish<T: 'static>(b: &mut Bench, task: &Task<T>) -> T {
    for _ in 0..200 {
        b.wait(Time::from_ms(10)).unwrap();
        if let Some(result) = b.0.sim.result_take(task) {
            return result;
        }
    }
    panic!("the host is not done at {:?}", b.0.now());
}

/// Wait until the key has its pull-up on, and open it.
async fn attached(cx: TaskCx, host: Host, dp: NetId) -> Key {
    while cx.level(dp) != Level::High {
        cx.delay(Time::from_ms(1)).await;
    }
    Key::open(host).await
}

/// The key formats its flash, updates the CFPA, makes a credential and signs
/// with it. It still has all three after its supply was off.
#[test]
#[ignore = "takes two minutes, as the firmware waits in loops"]
fn the_firmware_of_solo_2_registers_and_signs() {
    let mut b = Bench::running(include_bytes!("solo2/solo2.elf"));
    b.crystal_add("XTAL32M", 16_000_000, Some(Time::from_us(300)));
    // The pull-ups of the board's buttons and of its I2C bus.
    for pad in ["PIO1_9", "PIO1_18", "PIO0_13", "PIO0_14", "PIO0_25"] {
        let pull = b.driver_add(pad);
        b.drive(pull, Drive::PullUp);
    }
    // What `lpc55-hal` does against the manual.
    let found = [
        (FindingKind::SpeedGrade, "a system clock too fast for the flash's access time (FLASHTIM)"),
        (
            FindingKind::Busy,
            "a write to CTRL of the RTC that clears SWRESET and changes other bits",
        ),
    ];
    for (kind, _) in found {
        b.0.sim.allow(kind);
    }
    let dp = b.0.pad("USB1_DP").unwrap();
    let (host, _) = b.usb1_host();

    let mut script = b.0.sim.component_build("the host's script", None);
    let first = script.spawn(move |cx| async move {
        let mut key = attached(cx, host, dp).await;
        let credential = key.register().await;
        let count = key.sign(&credential).await;
        (key.host, credential, count)
    });
    drop(script);
    let (host, credential, count) = finish(&mut b, &first);
    assert_eq!(b.findings(), found);
    assert_eq!(cfpa_versions(&b), [1, 0, 0]);

    b.0.reset(Reset::PowerOn).unwrap();
    let mut script = b.0.sim.component_build("the host's second script", None);
    let second = script.spawn(move |cx| async move {
        // The reset has taken the pull-up off by then.
        cx.delay(Time::from_ms(1)).await;
        attached(cx, host, dp).await.sign(&credential).await
    });
    drop(script);
    assert!(finish(&mut b, &second) > count);
    assert_eq!(b.findings(), [found, found].concat());
    let [scratch, ping, pong] = cfpa_versions(&b);
    assert_eq!((scratch, ping.max(pong)), (1, 1), "the boot ROM took the scratch page");
}

/// The versions of the scratch, ping and pong pages of the CFPA (UM11126,
/// table 272).
fn cfpa_versions(b: &Bench) -> [u32; 3] {
    [0x9_DE00, 0x9_E000, 0x9_E200].map(|page| b.0.mem.peek(page + 4, Size::Word).unwrap())
}
