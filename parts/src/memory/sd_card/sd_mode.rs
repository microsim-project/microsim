//! The SD mode of the bus: commands and responses on CMD, and data on one or
//! four lines. Section 4 of the specification.

use std::collections::VecDeque;

use microsim_core::ComponentFault;
use microsim_proto::sd::{crc7, crc16};

use super::card::status::*;
use super::card::{Card, Refusal, is_app_command, is_for_locked, refusal};
use super::{Lines, registers};

/// How many clocks after the end of a command its response starts. The
/// specification leaves the diagrams of section 4.12 out.
const RESPONSE_GAP: usize = 5;
/// How many clocks after a block its CRC status starts. The same section would
/// say.
const STATUS_GAP: usize = 2;

/// The state of the card, by its number in CURRENT_STATE: table 4-42.
#[derive(Clone, Copy, Debug, PartialEq)]
enum CardState {
    Idle = 0,
    Ready,
    Identification,
    StandBy,
    Transfer,
    SendingData,
    ReceivingData,
    Programming,
    Disconnect,
    Inactive,
}
use CardState::*;

/// What the card drives on the data lines in a clock: which lines, and their
/// levels.
#[derive(Clone, Copy, Debug)]
struct Data {
    lines: u8,
    levels: u8,
}

/// What came of a command.
#[derive(Clone, Copy)]
enum Response {
    None,
    /// R1, with the errors of the command.
    Status(u32),
    /// R2, the CID or the CSD.
    Register([u8; 16]),
    /// R3, the OCR.
    Conditions(u32),
    /// R6, the new address.
    Address,
    /// R7, the voltage.
    Voltage(u32),
}

pub(super) struct SdMode {
    state: CardState,
    address: u16,
    /// Whether the next command is application-specific.
    is_app: bool,
    /// The errors to tell in the next response that has them.
    errors: u32,
    /// How many data lines there are: 1 or 4.
    width: usize,
    /// The bits of a command so far, and how many.
    command: (u64, u32),
    /// What to drive on CMD in the next clocks.
    response: VecDeque<Option<bool>>,
    is_responding: bool,
    /// What to drive on the data lines in the next clocks.
    data: VecDeque<Option<Data>>,
    /// The data is a block that is read, rather than the status of one written.
    is_block: bool,
    is_driving: bool,
    /// The bits of the data lines in each clock of a block that is written, if
    /// it has started.
    block: Option<Vec<u8>>,
}

impl SdMode {
    pub fn new() -> SdMode {
        SdMode {
            state: Idle,
            address: 0,
            is_app: false,
            errors: 0,
            width: 1,
            command: (0, 0),
            response: VecDeque::new(),
            is_responding: false,
            data: VecDeque::new(),
            is_block: false,
            is_driving: false,
            block: None,
        }
    }

    /// Whether the card is in the card identification mode of table 4-1.
    pub fn is_identifying(&self) -> bool {
        matches!(self.state, Idle | Ready | Identification)
    }

    /// The host has CLK rise. Returns whether that ends a CMD0 with CS low,
    /// which puts the card into SPI mode.
    pub fn clock_rise(&mut self, card: &mut Card, lines: &Lines) -> bool {
        if self.state == Inactive {
            return false;
        }
        if self.state == ReceivingData && !self.is_driving && self.data.is_empty() {
            self.data_receive(card, lines);
        }
        if self.is_responding {
            return false;
        }
        let bit = lines.cmd.sample().unwrap_or(true);
        let (bits, count) = self.command;
        if count == 0 && bit {
            return false;
        }
        if count == 0 {
            card.command_check(lines.cmd);
        }
        self.command = (bits << 1 | u64::from(bit), count + 1);
        if self.command.1 < 48 {
            return false;
        }
        let token = std::mem::take(&mut self.command).0;
        self.command_take(card, lines, token)
    }

    /// The edge of CLK after which the card changes its outputs.
    pub fn outputs_change(&mut self, card: &mut Card, lines: &mut Lines) {
        let bit = self.response.pop_front().flatten();
        self.is_responding = bit.is_some();
        match bit {
            Some(bit) => lines.cmd_out.set(bit),
            None => lines.cmd_out.release(),
        }

        if self.data.is_empty() && std::mem::take(&mut self.is_block) && card.block_sent() {
            self.state = Transfer;
        }
        if self.data.is_empty() {
            match card.read_poll() {
                Some(Ok(block)) => self.block_send(&block),
                // Section 4.3.3: the card waits in the state for CMD12.
                Some(Err(errors)) => self.errors |= errors,
                None => {}
            }
        }
        // "The host shall provide a clock edge for the card to turn off its
        // busy signal" (section 4.4).
        let is_busy = matches!(self.state, Programming | ReceivingData) && card.is_busy();
        let busy = is_busy.then_some(Data { lines: 1, levels: 0 });
        let data = if self.data.is_empty() { busy } else { self.data.pop_front().flatten() };
        self.is_driving = data.is_some();
        let Data { lines: driven, levels } = data.unwrap_or(Data { lines: 0, levels: 0 });
        for (line, out) in lines.dat_out.iter_mut().enumerate() {
            if driven >> line & 1 != 0 {
                out.set(levels >> line & 1 != 0);
            } else {
                out.release();
            }
        }
    }

    /// Send a block of data: a start bit, the data with the most significant
    /// bit on the highest line first, a CRC16 for each line, and an end bit
    /// (section 4.3.3).
    fn block_send(&mut self, block: &[u8]) {
        let all = (1 << self.width) - 1;
        let bits = lines_split(block, self.width);
        let crcs = lines_crc(&bits, self.width);
        let clocks = [0].into_iter().chain(bits).chain(crcs).chain([all]);
        self.data.extend(clocks.map(|levels| Some(Data { lines: all, levels })));
        self.is_block = true;
    }

    /// Take the data lines at a clock while the card waits for a block or takes
    /// one.
    fn data_receive(&mut self, card: &mut Card, lines: &Lines) {
        let Some(write) = card.write.filter(|write| !write.has_failed) else {
            // "All further transmitted blocks [...] will be ignored."
            return;
        };
        let levels = lines.dat[..self.width]
            .iter()
            .enumerate()
            .fold(0, |levels, (line, dat)| levels | u8::from(dat.sample().unwrap_or(true)) << line);
        let Some(block) = &mut self.block else {
            if levels & 1 == 0 {
                self.block = Some(vec![]);
            }
            return;
        };
        block.push(levels);
        let length = 8 * card.write_length() / self.width;
        if block.len() < length + 16 + 1 {
            return;
        }
        let block = self.block.take().unwrap_or_default();
        let all = (1 << self.width) - 1;
        let (bits, rest) = block.split_at(length);
        let (crcs, end) = rest.split_at(16);
        let is_right = lines_crc(bits, self.width) == crcs && end == [all];
        let result = card.block_write(is_right.then(|| lines_join(bits, self.width)).as_deref());
        // Section 4.3.4. A block beyond the memory gets no CRC status.
        let token = match result {
            Ok(()) | Err(Refusal::Protected) => Some([0, 0, 1, 0, 1]),
            Err(Refusal::OutOfRange) => None,
            Err(Refusal::WrongCrc) => Some([0, 1, 0, 1, 1]),
        };
        if let Some(token) = token {
            self.data.extend([None; STATUS_GAP]);
            self.data.extend(token.map(|levels| Some(Data { lines: 1, levels })));
        }
        if !write.is_multiple {
            self.state = if result.is_ok() { Programming } else { Transfer };
        }
    }

    /// The state after what the card did by itself: "operation complete" of
    /// table 4-35.
    fn state_settle(&mut self, card: &Card) {
        self.state = match self.state {
            Programming if !card.is_busy() => Transfer,
            Disconnect if !card.is_busy() => StandBy,
            state => state,
        };
    }

    /// Take the 48 bits of a command. Returns whether it puts the card into SPI
    /// mode.
    fn command_take(&mut self, card: &mut Card, lines: &Lines, token: u64) -> bool {
        if token >> 46 & 1 == 0 {
            let what = "an SD card on a bus where another drives CMD";
            card.cx.fault(ComponentFault::Unmodelled { what });
            return false;
        }
        let is_app = std::mem::take(&mut self.is_app);
        let is_right = token as u8 == crc7(u128::from(token >> 8), 40) << 1 | 1;
        if !is_right {
            // Section 4.6.1: "the card does not respond and the command is not
            // executed".
            self.errors |= COM_CRC_ERROR;
            return false;
        }
        let (index, argument) = ((token >> 40) as u8 & 0x3F, (token >> 8) as u32);
        if index == 0 {
            card.reset();
            *self = SdMode::new();
            // Section 7.2.1: "It will enter SPI mode if the CS signal is
            // asserted (negative) during the reception of the reset command".
            return !lines.dat[3].is_high();
        }
        let is_addressed = (argument >> 16) as u16 == self.address;
        if matches!(index, 9 | 10 | 15 | 55) && !is_addressed
            || index == 13 && !is_app && !is_addressed
        {
            return false;
        }
        self.state_settle(card);
        self.errors |= card.found_take() | card.sequence_check(index, is_app);
        let is_app = is_app && is_app_command(index);
        let is_locked = card.is_locked();
        if is_locked && !is_for_locked(index, is_app)
            || !self.is_legal(card, index, is_app, is_addressed)
        {
            // Section 4.6.1: it "shall not response and shall set the
            // ILLEGAL_COMMAND error bit".
            self.errors |= ILLEGAL_COMMAND;
            return false;
        }
        if let Some(what) = refusal(index, is_app) {
            card.cx.fault(ComponentFault::Unmodelled { what });
            return false;
        }
        let ready = if card.is_busy() { 0 } else { READY_FOR_DATA };
        let locked = if is_locked { CARD_IS_LOCKED } else { 0 };
        let found = (self.state as u32) << 9 | ready | locked;
        let response = if is_app {
            self.app_command(card, lines, index, argument)
        } else {
            self.command(card, index, argument, is_addressed)
        };
        self.respond(index, is_app, found, response);
        false
    }

    /// Whether table 4-35 has the command `index` in the state the card is in.
    /// The commands that are optional and that the card does not have are not.
    fn is_legal(&self, card: &Card, index: u8, is_app: bool, is_addressed: bool) -> bool {
        let state = self.state;
        if is_app {
            return state == if index == 41 { Idle } else { Transfer };
        }
        match index {
            8 => state == Idle,
            2 => state == Ready,
            3 => matches!(state, Identification | StandBy),
            4 | 9 | 10 => state == StandBy,
            7 if is_addressed => matches!(state, StandBy | Disconnect),
            7 => matches!(state, StandBy | Transfer | SendingData | Programming),
            12 => matches!(state, SendingData | ReceivingData),
            13 | 15 => !self.is_identifying(),
            55 => !matches!(state, Ready | Identification),
            6 | 16..=18 | 24 | 25 | 27 | 32 | 33 | 38 | 42 | 56 => state == Transfer,
            28..=30 => state == Transfer && !card.is_high_capacity(),
            _ => false,
        }
    }

    fn command(
        &mut self,
        card: &mut Card,
        index: u8,
        argument: u32,
        is_addressed: bool,
    ) -> Response {
        match index {
            2 => {
                self.state = Identification;
                Response::Register(card.cid())
            }
            3 => {
                // "A new relative card address", of which 0 is reserved.
                self.address = self.address.wrapping_add(0x1234).max(1);
                self.state = StandBy;
                Response::Address
            }
            6 => {
                card.switch(argument);
                self.state = SendingData;
                Response::Status(0)
            }
            7 if is_addressed => {
                self.state = if self.state == Disconnect { Programming } else { Transfer };
                Response::Status(0)
            }
            7 => {
                self.read_stop(card);
                self.state = if self.state == Programming { Disconnect } else { StandBy };
                Response::None
            }
            8 => card.condition_check(argument).map_or(Response::None, Response::Voltage),
            9 => Response::Register(card.csd()),
            10 => Response::Register(card.cid()),
            12 => {
                if self.state == ReceivingData {
                    self.block = None;
                    card.write_stop();
                    self.state = Programming;
                } else {
                    self.read_stop(card);
                    self.state = Transfer;
                }
                Response::Status(0)
            }
            15 => {
                // Section 4.3: it terminates programming as CMD0 does.
                card.reset();
                *self = SdMode { state: Inactive, ..SdMode::new() };
                Response::None
            }
            16..=42 => Response::Status(self.data_command(card, index, argument)),
            55 => {
                self.is_app = true;
                Response::Status(0)
            }
            // It sets the DSR, which the CSD says the card has not.
            4 => Response::None,
            // CMD13.
            _ => Response::Status(0),
        }
    }

    /// The commands for the data and what protects them, CMD16 to CMD42. The
    /// error bits of the status.
    fn data_command(&mut self, card: &mut Card, index: u8, argument: u32) -> u32 {
        let (errors, next) = match index {
            16 => return card.length_set(argument),
            17 | 18 => (card.read_start(argument, index == 18), SendingData),
            24 | 25 => (card.write_start(argument, index == 25), ReceivingData),
            27 => {
                card.csd_write_start();
                (0, ReceivingData)
            }
            28 | 29 => (card.group_protect(argument, index == 28), Programming),
            30 => (card.protection_read(argument), SendingData),
            32 => return card.erase_from(argument),
            33 => return card.erase_to(argument),
            38 => (card.erase(), Programming),
            // CMD42.
            _ => {
                card.lock_start();
                (0, ReceivingData)
            }
        };
        if errors == 0 {
            self.state = next;
        }
        errors
    }

    fn app_command(
        &mut self,
        card: &mut Card,
        lines: &Lines,
        index: u8,
        argument: u32,
    ) -> Response {
        match index {
            6 => match argument & 0b11 {
                0b00 => self.width = 1,
                0b10 => self.width = 4,
                _ => card.undefined("a reserved bus width in ACMD6 of an SD card"),
            },
            13 => {
                card.register_read(&card.sd_status(self.width), card.timing.access);
                self.state = SendingData;
            }
            22 => {
                card.written_read();
                self.state = SendingData;
            }
            41 => {
                let window = argument & 0x00FF_FFFF;
                // "By setting the OCR to zero in the argument of ACMD41, the
                // host can query" (section 4.2.2).
                if window == 0 && !card.is_initialising() {
                    return Response::Conditions(registers::ocr(false, false));
                }
                if window & registers::VOLTAGES == 0 && !card.is_initialising() {
                    self.state = Inactive;
                    return Response::None;
                }
                let is_ready = card.initialise(argument >> 30 & 1 != 0);
                if is_ready {
                    self.state = Ready;
                }
                return Response::Conditions(registers::ocr(is_ready, card.is_high_capacity()));
            }
            42 => lines.pull_up_set(argument & 1 != 0),
            51 => {
                card.register_read(&registers::SCR, card.timing.access);
                self.state = SendingData;
            }
            // ACMD23 announces a number of blocks, which changes nothing.
            _ => {}
        }
        Response::Status(0)
    }

    /// End a read: "the data transfer stops after the end bit of the stop
    /// command".
    fn read_stop(&mut self, card: &mut Card) {
        card.read_stop();
        self.data.clear();
        self.is_block = false;
    }

    /// Send the response of the command `index`, before which the card status
    /// had the state in `found`: section 4.9.
    fn respond(&mut self, index: u8, is_app: bool, found: u32, response: Response) {
        let mut errors = self.errors;
        // Errors of the command before are over with a valid one, and the
        // others when they were told: table 4-42.
        self.errors &= !(COM_CRC_ERROR | ILLEGAL_COMMAND);
        let expects_app = if is_app || self.is_app { APP_CMD } else { 0 };
        let status = found | expects_app;
        let argument = match response {
            Response::None => return,
            Response::Register(register) => {
                let bytes = [0x3F].into_iter().chain(register);
                return self.response_send(bytes);
            }
            Response::Conditions(ocr) => {
                let [a, b, c, d] = ocr.to_be_bytes();
                return self.response_send([0x3F, a, b, c, d, 0xFF]);
            }
            Response::Voltage(voltage) => voltage,
            Response::Status(new) => {
                errors |= new;
                self.errors = 0;
                errors | status
            }
            Response::Address => {
                // Table 4-39: bits 23, 22, 19 and 12 to 0 of the status.
                let told = errors >> 8 & (0b11 << 14);
                u32::from(self.address) << 16 | told | status & 0x1FFF
            }
        };
        let content = u64::from(index) << 32 | u64::from(argument);
        let token = content << 8 | u64::from(crc7(content.into(), 40)) << 1 | 1;
        self.response_send(token.to_be_bytes().into_iter().skip(2));
    }

    fn response_send(&mut self, bytes: impl IntoIterator<Item = u8>) {
        self.response.extend([None; RESPONSE_GAP]);
        let bits = bytes.into_iter().flat_map(|byte| (0..8).rev().map(move |bit| byte >> bit & 1));
        self.response.extend(bits.map(|bit| Some(bit != 0)));
    }
}

/// The levels of `width` lines in each clock of `bytes`. The most significant
/// bit is on the highest line of the first clock.
fn lines_split(bytes: &[u8], width: usize) -> Vec<u8> {
    let all = (1 << width) - 1;
    let clocks = |byte: &u8| {
        let byte = *byte;
        (0..8 / width).rev().map(move |clock| byte >> (clock * width) & all)
    };
    bytes.iter().flat_map(clocks).collect()
}

/// The block whose bits the lines had in each clock.
fn lines_join(bits: &[u8], width: usize) -> Vec<u8> {
    let byte = |clocks: &[u8]| clocks.iter().fold(0, |byte, levels| byte << width | levels);
    bits.chunks(8 / width).map(byte).collect()
}

/// The levels of the lines in the 16 clocks of their CRCs after `bits`.
fn lines_crc(bits: &[u8], width: usize) -> Vec<u8> {
    let crc = |line: usize| bits.iter().fold(0, |crc, bits| crc16(crc, bits >> line & 1 != 0));
    let crcs: Vec<u16> = (0..width).map(crc).collect();
    let levels = |bit: u32| {
        let lines = crcs.iter().enumerate();
        lines.fold(0, |levels, (line, crc)| levels | ((crc >> bit & 1) as u8) << line)
    };
    (0..16).rev().map(levels).collect()
}
