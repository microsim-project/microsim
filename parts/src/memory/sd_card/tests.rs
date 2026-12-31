//! Tests cite the SD Association's Physical Layer Simplified Specification,
//! version 9.10, by section, table and figure.

use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, SourceId};
use microsim_core::sim::{Sim, Time};
use microsim_core::{ComponentFault, Fault, FindingKind};
use microsim_proto::sd::{crc7, crc16};

use super::{
    BLOCK, Pins, SDHC_MIN, SDSC_MAX, SDXC_MIN, SdCard, Timing, add, add_with_serial_number,
};

mod checks;
mod protection;
mod reads;
mod registers;
mod sd_mode;
mod spi_mode;
mod standard;
mod writes;

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

const fn ms(ms: u64) -> Time {
    Time::from_ms(ms)
}

/// The arguments of CMD8, 2.7 V to 3.6 V with a pattern, and of ACMD41 with HCS
/// and all voltages.
const CONDITION: u32 = 0x1AA;
const HIGH_CAPACITY: u32 = 0x40FF_8000;

/// The bits of the card status: table 4-42.
const OUT_OF_RANGE: u32 = 1 << 31;
const ADDRESS_ERROR: u32 = 1 << 30;
const BLOCK_LEN_ERROR: u32 = 1 << 29;
const ERASE_SEQ_ERROR: u32 = 1 << 28;
const ERASE_PARAM: u32 = 1 << 27;
const WP_VIOLATION: u32 = 1 << 26;
const CARD_IS_LOCKED: u32 = 1 << 25;
const LOCK_UNLOCK_FAILED: u32 = 1 << 24;
const COM_CRC_ERROR: u32 = 1 << 23;
const ILLEGAL_COMMAND: u32 = 1 << 22;
const CSD_OVERWRITE: u32 = 1 << 16;
const WP_ERASE_SKIP: u32 = 1 << 15;
const ERASE_RESET: u32 = 1 << 13;
const READY_FOR_DATA: u32 = 1 << 8;
const APP_CMD: u32 = 1 << 5;
const STAND_BY: u32 = 3 << 9 | READY_FOR_DATA;
const TRANSFER: u32 = 4 << 9 | READY_FOR_DATA;
const SENDING: u32 = 5 << 9 | READY_FOR_DATA;
const RECEIVING: u32 = 6 << 9;
const PROGRAMMING: u32 = 7 << 9;
const DISCONNECTED: u32 = 8 << 9;

/// The byte `n` of the block `address` of the image.
fn image_byte(address: usize, n: usize) -> u8 {
    (address * 31 + n * 7 + (n >> 8)) as u8
}

fn image_block(address: usize) -> Vec<u8> {
    (0..BLOCK).map(|n| image_byte(address, n)).collect()
}

/// A block to write.
fn pattern(seed: u8) -> Vec<u8> {
    (0..BLOCK).map(|n| (n as u8).wrapping_mul(5) ^ seed).collect()
}

fn token(index: u8, argument: u32) -> [u8; 6] {
    let [a, b, c, d] = argument.to_be_bytes();
    sealed([0x40 | index, a, b, c, d])
}

fn sealed(content: [u8; 5]) -> [u8; 6] {
    let [index, a, b, c, d] = content;
    let bits = content.iter().fold(0, |bits, &byte| bits << 8 | u128::from(byte));
    [index, a, b, c, d, crc7(bits, 40) << 1 | 1]
}

/// An SDHC or SDSC card with an image of four blocks, and a host that clocks
/// it.
///
/// Its board pulls CMD and the data lines up.
struct Rig {
    sim: Sim,
    card: SdCard,
    /// CCS, once the card is ready.
    capacity: u32,
    pins: Pins,
    supply: SourceId,
    clk: DriverId,
    cmd: DriverId,
    dat: [DriverId; 4],
    /// The board's pull-up on DAT3.
    pull_up: DriverId,
    /// Half a period of CLK.
    half: Time,
    /// How many data lines it uses.
    width: usize,
    address: u32,
    /// What stopped the run.
    fault: Option<ComponentFault>,
}

impl Drop for Rig {
    fn drop(&mut self) {
        if !std::thread::panicking() {
            assert_eq!(self.fault, None, "the run stopped");
        }
    }
}

impl Rig {
    /// A card whose power just came on.
    fn cold_with(blocks: u32, timing: Timing) -> Rig {
        let mut sim = Sim::new();
        let rails = sim.rails_add("VDD", "VSS");
        let supply = sim.source_add(rails.vcc, rails.gnd, 3.3);
        let mut net = |name: &str| sim.net_add(name);
        let pins = Pins {
            clk: net("CLK"),
            cmd: net("CMD"),
            dat: std::array::from_fn(|line| net(&format!("DAT{line}"))),
        };
        let j1 = sim.component_add("J1", Some("SDHC"));
        sim.rails_set(j1, rails);
        let mut part = sim.build(j1);
        part.power_from(rails.vcc, rails.gnd);
        let image: Vec<u8> = (0..4).flat_map(image_block).collect();
        let card = add_with_serial_number(&mut part, pins, blocks, timing, &image, 0x1234_5678);
        let on = sim.supply_add("bench VCC", "bench GND", 3.3);
        let bench = sim.component_add("bench", None);
        let mut builder = sim.build(bench).on(on);
        let mut driver = |net| builder.driver_add(net, Electrical::PLACEHOLDER);
        let (clk, cmd, dat) = (driver(pins.clk), driver(pins.cmd), pins.dat.map(&mut driver));
        let pulls = [pins.cmd, pins.dat[0], pins.dat[1], pins.dat[2], pins.dat[3]].map(driver);
        for pull in pulls {
            sim.drive(pull, Drive::PullUp);
        }
        sim.drive(clk, Drive::Low);
        Rig {
            sim,
            card,
            capacity: if blocks > SDSC_MAX { 1 << 30 } else { 0 },
            pins,
            supply,
            clk,
            cmd,
            dat,
            pull_up: pulls[4],
            half: ns(1250),
            width: 1,
            address: 0,
            fault: None,
        }
    }

    fn cold() -> Rig {
        Rig::cold_with(SDHC_MIN, Timing::TYPICAL)
    }

    /// A card that is ready for its first command.
    fn new() -> Rig {
        let mut rig = Rig::cold();
        rig.warm_up();
        rig
    }

    fn warm_up(&mut self) {
        self.half = ns(1250);
        self.width = 1;
        self.wait(ms(1));
        self.clocks(74);
    }

    /// Take a card whose power just came on to the transfer state.
    fn start(&mut self) {
        self.warm_up();
        self.identify();
        self.command(7, self.address).unwrap();
    }

    /// Reset the card with CMD0, and take it to the transfer state again.
    fn restart(&mut self) {
        self.half = ns(1250);
        self.command(0, 0);
        self.start();
    }

    /// Turn the power off and on.
    fn power_cycle(&mut self) {
        self.sim.source_set(self.supply, 0.0);
        self.wait(ms(10));
        self.sim.source_set(self.supply, 3.3);
    }

    /// The CSD by CMD9, for which the card is not selected meanwhile.
    fn csd(&mut self) -> Vec<u8> {
        self.command(7, 0);
        let csd = self.command(9, self.address).unwrap()[1..].to_vec();
        self.command(7, self.address).unwrap();
        csd
    }

    /// A card that has its address, in the stand-by state, and a clock of 25
    /// MHz.
    fn standing_by() -> Rig {
        let mut rig = Rig::new();
        rig.identify();
        rig
    }

    /// A card that is selected, in the transfer state.
    fn selected() -> Rig {
        let mut rig = Rig::standing_by();
        assert_eq!(rig.r1(7, rig.address), STAND_BY);
        rig
    }

    /// The same with four data lines.
    fn wide() -> Rig {
        let mut rig = Rig::selected();
        assert_eq!(rig.app(6, 0b10), TRANSFER | APP_CMD);
        rig.width = 4;
        rig
    }

    /// The same card in SPI mode, after its CMD0 and with CS low.
    fn on_spi() -> Rig {
        let mut rig = Rig::new();
        rig.select();
        assert_eq!(rig.ask(0, 0), 0x01);
        rig
    }

    /// The same, initialised, and with a clock of 25 MHz.
    fn on_spi_ready() -> Rig {
        let mut rig = Rig::on_spi();
        assert_eq!(rig.ask(8, CONDITION), 0x01);
        rig.bytes(4);
        assert_eq!(rig.ask_app(41, 1 << 30), 0x01);
        rig.wait(Timing::TYPICAL.initialisation);
        assert_eq!(rig.ask_app(41, 1 << 30), 0x00);
        rig.half = ns(20);
        rig
    }

    /// This rig, whose run goes on after a finding.
    fn lenient(mut self) -> Rig {
        for kind in [
            FindingKind::ClockFrequency,
            FindingKind::Protocol,
            FindingKind::Busy,
            FindingKind::FloatingInput,
        ] {
            self.sim.allow(kind);
        }
        self
    }

    /// The findings so far: of which kind, and about what.
    fn findings(&self) -> Vec<(FindingKind, &'static str)> {
        self.sim.findings().iter().map(|found| (found.kind, found.by)).collect()
    }

    /// Let time go by without a clock. Nothing happens after a fault.
    fn wait(&mut self, span: Time) {
        if self.fault.is_some() {
            return;
        }
        match self.sim.run_until(self.sim.now() + span) {
            Ok(_) => {}
            Err(Fault::Component { component, fault }) => {
                assert_eq!(component.reference, "J1");
                self.fault = Some(fault);
            }
            Err(fault) => panic!("{fault}"),
        }
    }

    /// What the card says is undefined.
    fn undefined(&mut self) -> &'static str {
        match self.fault.take() {
            Some(ComponentFault::Undefined { what }) => what,
            other => panic!("{other:?}"),
        }
    }

    /// What the card says has no model.
    fn unmodelled(&mut self) -> &'static str {
        match self.fault.take() {
            Some(ComponentFault::Unmodelled { what }) => what,
            other => panic!("{other:?}"),
        }
    }

    /// One clock with `cmd`, and `dat` on the data lines that the rig uses.
    /// Returns the levels before its rising edge.
    fn clock_with(&mut self, cmd: Option<bool>, dat: Option<u8>) -> (Level, [Level; 4]) {
        let drive = |bit: Option<bool>| match bit {
            Some(true) => Drive::High,
            Some(false) => Drive::Low,
            None => Drive::HighZ,
        };
        self.sim.drive(self.clk, Drive::Low);
        self.sim.drive(self.cmd, drive(cmd));
        for line in 0..self.width {
            self.sim.drive(self.dat[line], drive(dat.map(|dat| dat >> line & 1 != 0)));
        }
        self.wait(self.half);
        let cmd = self.sim.nets().level(self.pins.cmd);
        let dat = self.pins.dat.map(|net| self.sim.nets().level(net));
        self.sim.drive(self.clk, Drive::High);
        self.wait(self.half);
        self.sim.drive(self.clk, Drive::Low);
        (cmd, dat)
    }

    fn clocks(&mut self, count: usize) {
        for _ in 0..count {
            self.clock_with(None, None);
        }
    }

    /// Send `bytes` on CMD.
    fn send(&mut self, bytes: &[u8]) {
        for byte in bytes {
            for bit in (0..8).rev() {
                self.clock_with(Some(byte >> bit & 1 != 0), None);
            }
        }
    }

    /// The response of `count` bytes, if one starts within 64 clocks, and the
    /// clocks before it.
    fn response(&mut self, count: usize) -> Option<(usize, Vec<u8>)> {
        let gap = (0..64).find(|_| self.clock_with(None, None).0 == Level::Low)?;
        let mut bits = vec![0];
        for _ in 1..8 * count {
            bits.push(u8::from(self.clock_with(None, None).0.bit().unwrap()));
        }
        self.clocks(8);
        let bytes = bits.chunks(8).map(|bits| bits.iter().fold(0, |byte, bit| byte << 1 | bit));
        Some((gap, bytes.collect()))
    }

    /// Send a command and take the response, if one comes.
    fn command(&mut self, index: u8, argument: u32) -> Option<Vec<u8>> {
        self.send(&token(index, argument));
        let count = if matches!(index, 2 | 9 | 10) { 17 } else { 6 };
        Some(self.response(count)?.1)
    }

    /// The argument of the response to a command, which has the command's index
    /// and a CRC.
    fn argument(&mut self, index: u8, argument: u32) -> u32 {
        let response = self.command(index, argument).expect("a response");
        let content = response[..5].try_into().unwrap();
        assert_eq!(response[0], index);
        assert_eq!(response, sealed(content));
        u32::from_be_bytes(response[1..5].try_into().unwrap())
    }

    /// The card status of R1.
    fn r1(&mut self, index: u8, argument: u32) -> u32 {
        self.argument(index, argument)
    }

    /// The card status in the response to an application-specific command.
    fn app(&mut self, index: u8, argument: u32) -> u32 {
        assert_ne!(self.r1(55, self.address) & APP_CMD, 0);
        self.r1(index, argument)
    }

    /// The status by CMD13.
    fn status(&mut self) -> u32 {
        self.r1(13, self.address)
    }

    /// The OCR by ACMD41 with `argument`: section 4.9.4.
    fn conditions(&mut self, argument: u32) -> Option<u32> {
        self.command(55, 0)?;
        let response = self.command(41, argument)?;
        assert_eq!((response[0], response[5]), (0x3F, 0xFF));
        Some(u32::from_be_bytes(response[1..5].try_into().unwrap()))
    }

    /// Take the card from the idle state to the ready state.
    fn initialise(&mut self) {
        assert_eq!(self.argument(8, CONDITION), CONDITION);
        assert_eq!(self.conditions(HIGH_CAPACITY), Some(0x00FF_8000));
        self.wait(Timing::TYPICAL.initialisation);
        assert_eq!(self.conditions(HIGH_CAPACITY), Some(0x80FF_8000 | self.capacity));
    }

    /// The initialisation and identification of figure 4-2.
    fn identify(&mut self) {
        self.initialise();
        self.command(2, 0).unwrap();
        self.address = self.argument(3, 0) & 0xFFFF_0000;
        self.half = ns(20);
    }

    /// The next block of `count` bytes on the data lines, once the card has had
    /// its access time.
    fn block(&mut self, count: usize) -> Vec<u8> {
        self.wait(Timing::TYPICAL.access);
        self.block_now(count).expect("a block")
    }

    /// The next block, if one starts within 64 clocks. Its CRCs are right.
    fn block_now(&mut self, count: usize) -> Option<Vec<u8>> {
        let width = self.width;
        let levels = |rig: &mut Rig| {
            let dat = rig.clock_with(None, None).1;
            dat[..width]
                .iter()
                .rev()
                .fold(0, |bits, level| bits << 1 | u8::from(level.bit().unwrap()))
        };
        (0..64).find(|_| levels(self) == 0)?;
        let data: Vec<u8> = (0..8 * count / width).map(|_| levels(self)).collect();
        for bit in (0..16).rev() {
            assert_eq!(levels(self), crc_bits(&data, width, bit));
        }
        assert_eq!(levels(self), (1 << width) - 1);
        // Section 4.4: "8 clocks after the end bit of the last data block".
        self.clocks(8);
        Some(
            data.chunks(8 / width)
                .map(|bits| bits.iter().fold(0, |byte, bits| byte << width | bits))
                .collect(),
        )
    }

    /// Send a block, with a wrong CRC if `is_wrong`. Returns the CRC status, if
    /// one starts within 8 clocks, and leaves the clock where it ends.
    fn block_send(&mut self, block: &[u8], is_wrong: bool) -> Option<u8> {
        self.block_send_with(block, is_wrong, 0b1111)
    }

    /// The same with `end` for the end bits.
    fn block_send_with(&mut self, block: &[u8], is_wrong: bool, end: u8) -> Option<u8> {
        let width = self.width;
        let all = (1 << width) - 1;
        let mut data = vec![];
        for byte in block {
            data.extend((0..8 / width).rev().map(|n| byte >> (n * width) & all));
        }
        self.clock_with(None, Some(0));
        for &bits in &data {
            self.clock_with(None, Some(bits));
        }
        for bit in (0..16).rev() {
            let bits = crc_bits(&data, width, bit) ^ u8::from(is_wrong && bit == 0);
            self.clock_with(None, Some(bits));
        }
        self.clock_with(None, Some(end & all));
        (0..8).find(|_| self.clock_with(None, None).1[0] == Level::Low)?;
        let bits = [(); 4].map(|()| u8::from(self.clock_with(None, None).1[0].bit().unwrap()));
        assert_eq!(bits[3], 1, "the end bit");
        Some(bits[0] << 2 | bits[1] << 1 | bits[2])
    }

    /// Whether DAT0 is low in the next clock.
    fn is_busy(&mut self) -> bool {
        self.clock_with(None, None).1[0] == Level::Low
    }

    /// What the card has in its memory.
    fn memory(&mut self, address: u32) -> Vec<u8> {
        self.card.block(&mut self.sim, address).to_vec()
    }

    /// CS low.
    fn select(&mut self) {
        self.sim.drive(self.dat[3], Drive::Low);
        self.wait(ns(100));
    }

    /// CS high.
    fn deselect(&mut self) {
        self.wait(ns(100));
        self.sim.drive(self.dat[3], Drive::High);
        self.wait(ns(100));
    }

    /// Exchange a byte on DI and DO.
    fn exchange(&mut self, byte: u8) -> u8 {
        (0..8).rev().fold(0, |read, bit| {
            let (_, dat) = self.clock_with(Some(byte >> bit & 1 != 0), None);
            read << 1 | u8::from(dat[0].bit().unwrap())
        })
    }

    /// The next bytes on DO.
    fn bytes(&mut self, count: usize) -> Vec<u8> {
        (0..count).map(|_| self.exchange(0xFF)).collect()
    }

    /// Send the bytes of a command on DI, and return R1.
    fn ask_with(&mut self, command: &[u8]) -> u8 {
        for &byte in command {
            self.exchange(byte);
        }
        // Section 7.3.2.1: "the MSB is always set to zero".
        (0..9).map(|_| self.exchange(0xFF)).find(|byte| byte >> 7 == 0).expect("a response")
    }

    /// Send a command on DI, and return R1.
    fn ask(&mut self, index: u8, argument: u32) -> u8 {
        self.ask_with(&token(index, argument))
    }

    fn ask_app(&mut self, index: u8, argument: u32) -> u8 {
        assert_eq!(self.ask(55, 0) & !1, 0);
        self.ask(index, argument)
    }

    /// The next data block of `count` bytes on DO, once the card has had its
    /// access time. Its CRC is right.
    fn data(&mut self, count: usize) -> Vec<u8> {
        self.wait(Timing::TYPICAL.access);
        self.data_now(count)
    }

    fn data_now(&mut self, count: usize) -> Vec<u8> {
        let token = (0..9).map(|_| self.exchange(0xFF)).find(|&byte| byte != 0xFF);
        assert_eq!(token, Some(0xFE));
        let data = self.bytes(count);
        assert_eq!(self.bytes(2), byte_crc(&data));
        data
    }

    /// Send a data block on DI after `token`, and return the data response.
    fn data_send(&mut self, token: u8, block: &[u8]) -> u8 {
        self.exchange(0xFF);
        self.exchange(token);
        for &byte in block.iter().chain(&byte_crc(block)) {
            self.exchange(byte);
        }
        self.exchange(0xFF) & 0x1F
    }
}

/// The bit `bit` of the CRC of each line after `data`.
fn crc_bits(data: &[u8], width: usize, bit: u32) -> u8 {
    let crc = |line: usize| data.iter().fold(0, |crc, bits| crc16(crc, bits >> line & 1 != 0));
    (0..width).fold(0, |bits, line| bits | ((crc(line) >> bit & 1) as u8) << line)
}

fn byte_crc(data: &[u8]) -> [u8; 2] {
    let bits = data.iter().flat_map(|byte| (0..8).rev().map(move |bit| byte >> bit & 1 != 0));
    bits.fold(0, crc16).to_be_bytes()
}
