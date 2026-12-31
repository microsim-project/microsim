//! The SPI mode of the bus: bytes on DI and DO while CS is low. Section 7 of
//! the specification.

use std::collections::VecDeque;

use microsim_core::sim::Time;
use microsim_core::{ComponentFault, Finding};
use microsim_proto::sd::{crc7, crc16};

use super::card::status::*;
use super::card::{Card, Refusal, is_app_command, is_for_locked, refusal};
use super::{Lines, registers};

/// What the card sends while it has nothing to say.
const NOTHING: u8 = 0xFF;
/// The busy token.
const BUSY: u8 = 0;

/// The bits of R1: figure 7-9.
const IN_IDLE_STATE: u8 = 1 << 0;
const R1_ERASE_RESET: u8 = 1 << 1;
const R1_ILLEGAL_COMMAND: u8 = 1 << 2;
const R1_CRC_ERROR: u8 = 1 << 3;
const R1_ERASE_SEQUENCE_ERROR: u8 = 1 << 4;
const R1_ADDRESS_ERROR: u8 = 1 << 5;
const R1_PARAMETER_ERROR: u8 = 1 << 6;

/// The bits of the second byte of R2: figure 7-10. Its "out of range" is that
/// of a data error token too, four bits lower.
const R2_LOCKED: u8 = 1 << 0;
const R2_ERASE_SKIP_OR_LOCK_FAILED: u8 = 1 << 1;
const R2_WP_VIOLATION: u8 = 1 << 5;
const R2_ERASE_PARAM: u8 = 1 << 6;
const R2_OUT_OF_RANGE: u8 = 1 << 7;
const ERROR_OUT_OF_RANGE: u8 = 1 << 3;
/// "Error", for what has no bit of its own in the data error token.
const ERROR: u8 = 1 << 0;

/// Section 7.3.3.2.
const START_BLOCK: u8 = 0xFE;
const START_BLOCK_OF_MANY: u8 = 0xFC;
const STOP_TRAN: u8 = 0xFD;

/// Section 7.3.3.1, with the bits that are "x" at 1.
const DATA_ACCEPTED: u8 = 0b1110_0101;
const DATA_CRC_ERROR: u8 = 0b1110_1011;
const DATA_WRITE_ERROR: u8 = 0b1110_1101;

/// A block of data that the card sends.
struct Block {
    /// With its token and its CRC.
    bytes: Vec<u8>,
    /// How many were taken to be sent.
    sent: usize,
}

pub(super) struct SpiMode {
    is_idle: bool,
    has_crc: bool,
    is_app: bool,
    /// The errors to tell in the next R2.
    errors: u32,
    is_selected: bool,
    /// The bits of the byte on DI so far, and how many.
    input: (u8, u32),
    /// The byte on DO, and whether it belongs to a response or a block.
    output: u8,
    is_sending: bool,
    /// The rest of a response.
    response: VecDeque<u8>,
    block_out: Option<Block>,
    command: Vec<u8>,
    /// The bytes of a block that is written, after its token.
    block_in: Option<Vec<u8>>,
}

impl SpiMode {
    /// The mode after the CMD0 that came in SD mode, with CS low.
    pub fn new() -> SpiMode {
        SpiMode {
            is_idle: true,
            has_crc: false,
            is_app: false,
            errors: 0,
            is_selected: true,
            input: (0, 0),
            output: NOTHING,
            is_sending: false,
            response: [IN_IDLE_STATE].into(),
            block_out: None,
            command: vec![],
            block_in: None,
        }
    }

    pub fn is_selected(&self) -> bool {
        self.is_selected
    }

    pub fn is_idle(&self) -> bool {
        self.is_idle
    }

    /// CS falls. "The card starts to count SPI bus clock cycle at the assertion
    /// of the CS signal." It goes on with the byte that comes next.
    pub fn select(&mut self, card: &mut Card, lines: &mut Lines) {
        self.is_selected = true;
        self.input = (0, 0);
        if !self.is_sending {
            self.output = self.output_next(card);
        }
        self.outputs_change(lines);
    }

    /// CS rises, and the card releases DO.
    pub fn deselect(&mut self, card: &Card, lines: &mut Lines) {
        self.is_selected = false;
        lines.dat_out[0].release();
        if !self.command.is_empty() {
            card.undefined("what an SD card does after CS rises within a command");
        }
        if self.input.1 != 0 && (self.is_sending || self.block_in.is_some()) {
            card.undefined("what an SD card does after CS rises within a byte");
        }
    }

    /// The host has CLK rise while CS is low.
    pub fn clock_rise(&mut self, card: &mut Card, lines: &Lines) {
        let bit = lines.cmd.sample().unwrap_or(true);
        let (bits, count) = self.input;
        self.input = (bits << 1 | u8::from(bit), count + 1);
        if count + 1 < 8 {
            return;
        }
        let byte = std::mem::take(&mut self.input).0;
        self.byte_take(card, lines, byte);
        self.output = self.output_next(card);
    }

    /// The edge of CLK after which the card changes its output, the most
    /// significant bit first.
    pub fn outputs_change(&mut self, lines: &mut Lines) {
        lines.dat_out[0].set(self.output >> (7 - self.input.1) & 1 != 0);
    }

    /// The byte that the card sends next.
    fn output_next(&mut self, card: &mut Card) -> u8 {
        self.is_sending = true;
        if let Some(byte) = self.response.pop_front() {
            return byte;
        }
        if self.block_out.as_ref().is_some_and(|block| block.sent == block.bytes.len()) {
            self.block_out = None;
            card.block_sent();
        }
        if self.block_out.is_none() {
            match card.read_poll() {
                Some(Ok(data)) => {
                    let bytes = [&[START_BLOCK], &data[..], &block_crc(&data)].concat();
                    self.block_out = Some(Block { bytes, sent: 0 });
                }
                // Section 7.3.4: an error that the host reads is cleared
                // "regardless of the response format".
                Some(Err(OUT_OF_RANGE)) => return ERROR_OUT_OF_RANGE,
                Some(Err(_)) => return ERROR,
                None => {}
            }
        }
        if let Some(block) = &mut self.block_out {
            block.sent += 1;
            return block.bytes[block.sent - 1];
        }
        self.is_sending = false;
        if card.is_busy() { BUSY } else { NOTHING }
    }

    /// Take a byte from DI.
    fn byte_take(&mut self, card: &mut Card, lines: &Lines, byte: u8) {
        if !self.command.is_empty() {
            self.command.push(byte);
            if self.command.len() == 6 {
                let command = std::mem::take(&mut self.command);
                self.command_take(card, lines, &command);
            }
            return;
        }
        if let Some(block) = &mut self.block_in {
            block.push(byte);
            if block.len() == card.write_length() + 2 {
                let block = self.block_in.take().unwrap_or_default();
                self.block_take(card, &block);
            }
            return;
        }
        let is_command = byte >> 6 == 0b01;
        if card.is_busy() && byte != NOTHING {
            // Section 7.2.4: "The DataOut line will be forced back to low and
            // all commands will be rejected."
            card.cx.report(Finding::busy(card.cx.now(), "a command or data"));
        } else if is_command {
            // Section 7.2.8: a response to another command "may disturb the
            // data transfer".
            if card.is_reading() && byte & 0x3F != 12 {
                card.undefined("what an SD card sends for a command other than CMD12 in a read");
            }
            self.command.push(byte);
        } else if card.write.is_some() && byte != NOTHING {
            self.token_take(card, byte);
        }
    }

    /// Take a token for a write.
    fn token_take(&mut self, card: &mut Card, token: u8) {
        let Some(write) = card.write else { return };
        match token {
            STOP_TRAN if write.is_multiple => {
                card.write_stop();
                self.response.push_back(NOTHING);
            }
            START_BLOCK_OF_MANY if write.is_multiple && !write.has_failed => {
                self.block_in = Some(vec![]);
            }
            START_BLOCK if !write.is_multiple => self.block_in = Some(vec![]),
            START_BLOCK_OF_MANY if write.is_multiple => {
                card.undefined("what an SD card does with a block after one it rejected");
            }
            _ => card.undefined("what an SD card does with another token than the write takes"),
        }
    }

    /// Take a block with its CRC, and answer with a data response token.
    fn block_take(&mut self, card: &mut Card, block: &[u8]) {
        let (data, crc) = block.split_at(block.len() - 2);
        let is_right = !self.has_crc || block_crc(data) == crc;
        let result = card.block_write(is_right.then_some(data));
        self.response.push_back(match result {
            Ok(()) => DATA_ACCEPTED,
            Err(Refusal::WrongCrc) => DATA_CRC_ERROR,
            Err(_) => DATA_WRITE_ERROR,
        });
    }

    fn command_take(&mut self, card: &mut Card, lines: &Lines, command: &[u8]) {
        let index = command[0] & 0x3F;
        let argument = u32::from_be_bytes([command[1], command[2], command[3], command[4]]);
        let is_app = std::mem::take(&mut self.is_app) && is_app_command(index);
        // "The CMD8 CRC verification is always enabled" (section 7.2.2).
        if self.has_crc || (index == 8 && !is_app) {
            let bits = command[..5].iter().fold(0, |bits, &byte| bits << 8 | u128::from(byte));
            if command[5] != crc7(bits, 40) << 1 | 1 {
                return self.respond(COM_CRC_ERROR, &[]);
            }
        }
        if index == 0 {
            // The option of CMD59 stays: "CRC check for all commands including
            // CMD0 will be done according to CMD59 setting".
            card.reset();
            *self = SpiMode { has_crc: self.has_crc, response: VecDeque::new(), ..SpiMode::new() };
            return self.respond(0, &[]);
        }
        let reset = card.sequence_check(index, is_app);
        if card.is_locked() && !is_for_locked(index, is_app) || !self.is_legal(card, index, is_app)
        {
            return self.respond(reset | ILLEGAL_COMMAND, &[]);
        }
        let what = match index {
            1 => Some("CMD1 of an SD card, the initialisation of a MultiMediaCard"),
            _ => refusal(index, is_app),
        };
        if let Some(what) = what {
            return card.cx.fault(ComponentFault::Unmodelled { what });
        }
        if is_app {
            self.app_command(card, lines, reset, index, argument);
        } else {
            self.command(card, reset, index, argument);
        }
    }

    /// Whether the card takes the command `index` now.
    ///
    /// Table 7-3 and table 7-4 have the commands of SPI mode, of which a card
    /// of high capacity has not CMD28 to CMD30. Section 7.2.7 has those of the
    /// idle state.
    fn is_legal(&self, card: &Card, index: u8, is_app: bool) -> bool {
        if self.is_idle {
            return match index {
                41 => is_app,
                // Section 7.2.7: "once the card has accepted valid ACMD41, it
                // will be able to also accept CMD1".
                1 => card.is_initialising(),
                8 | 55 | 58 | 59 => !is_app,
                _ => false,
            };
        }
        if card.write.is_some() {
            return matches!(index, 12 | 13);
        }
        match index {
            _ if is_app => !matches!(index, 6 | 41 | 53 | 54),
            12 => card.is_reading(),
            6 | 9 | 10 | 13 | 16..=18 | 24 | 25 | 27 | 32 | 33 | 38 | 42 | 55 | 56 | 58 | 59 => {
                true
            }
            28..=30 => !card.is_high_capacity(),
            _ => false,
        }
    }

    fn command(&mut self, card: &mut Card, reset: u32, index: u8, argument: u32) {
        let mut rest = vec![];
        let errors = match index {
            6 => {
                card.switch(argument);
                0
            }
            8 => {
                // Table 7-5: without the voltage "0" and the pattern.
                let voltage = card.condition_check(argument).unwrap_or(argument & 0xFF);
                rest = voltage.to_be_bytes().to_vec();
                0
            }
            9 | 10 => {
                let register = if index == 9 { card.csd() } else { card.cid() };
                // Section 7.2.6: it comes as fast as a response.
                card.register_read(&register, Time::ZERO);
                rest = vec![NOTHING];
                0
            }
            12 if card.write.is_some() => {
                card.write_stop();
                0
            }
            12 => {
                card.read_stop();
                self.block_out = None;
                0
            }
            13 => {
                rest = vec![self.errors_take(card)];
                0
            }
            16 => card.length_set(argument),
            17 | 18 => card.read_start(argument, index == 18),
            24 | 25 => card.write_start(argument, index == 25),
            27 => {
                card.csd_write_start();
                0
            }
            28 | 29 => card.group_protect(argument, index == 28),
            30 => card.protection_read(argument),
            32 => card.erase_from(argument),
            33 => card.erase_to(argument),
            38 => card.erase(),
            42 => {
                card.lock_start();
                0
            }
            55 => {
                self.is_app = true;
                0
            }
            58 => {
                rest =
                    registers::ocr(!self.is_idle, card.is_high_capacity()).to_be_bytes().to_vec();
                0
            }
            _ => {
                self.has_crc = argument & 1 != 0;
                0
            }
        };
        self.errors |= errors;
        self.respond(reset | errors, &rest);
    }

    fn app_command(
        &mut self,
        card: &mut Card,
        lines: &Lines,
        reset: u32,
        index: u8,
        argument: u32,
    ) {
        let mut rest = vec![];
        match index {
            13 => {
                card.register_read(&card.sd_status(1), card.timing.access);
                // Table 7-4: its response is R2.
                rest = vec![self.errors_take(card)];
            }
            22 => card.written_read(),
            41 => self.is_idle = !card.initialise(argument >> 30 & 1 != 0),
            42 => lines.pull_up_set(argument & 1 != 0),
            51 => card.register_read(&registers::SCR, card.timing.access),
            // ACMD23 announces a number of blocks, which changes nothing.
            _ => {}
        }
        self.respond(reset, &rest);
    }

    /// The second byte of R2, which clears the errors.
    fn errors_take(&mut self, card: &mut Card) -> u8 {
        let errors = std::mem::take(&mut self.errors) | card.found_take();
        let bit = |error, bit| if errors & error != 0 { bit } else { 0 };
        bit(OUT_OF_RANGE | CSD_OVERWRITE, R2_OUT_OF_RANGE)
            | bit(ERASE_PARAM, R2_ERASE_PARAM)
            | bit(WP_VIOLATION, R2_WP_VIOLATION)
            | bit(WP_ERASE_SKIP | LOCK_UNLOCK_FAILED, R2_ERASE_SKIP_OR_LOCK_FAILED)
            | if card.is_locked() { R2_LOCKED } else { 0 }
    }

    /// Respond with R1, which has `errors`, and `rest`.
    fn respond(&mut self, errors: u32, rest: &[u8]) {
        let bit = |error, bit| if errors & error != 0 { bit } else { 0 };
        let r1 = if self.is_idle { IN_IDLE_STATE } else { 0 }
            | bit(ERASE_RESET, R1_ERASE_RESET)
            | bit(ILLEGAL_COMMAND, R1_ILLEGAL_COMMAND)
            | bit(COM_CRC_ERROR, R1_CRC_ERROR)
            | bit(ERASE_SEQ_ERROR, R1_ERASE_SEQUENCE_ERROR)
            | bit(ADDRESS_ERROR, R1_ADDRESS_ERROR)
            | bit(OUT_OF_RANGE | BLOCK_LEN_ERROR, R1_PARAMETER_ERROR);
        self.response = [NOTHING, r1].into();
        self.response.extend(rest);
    }
}

/// The CRC16 of a block of data.
fn block_crc(data: &[u8]) -> [u8; 2] {
    let bits = data.iter().flat_map(|byte| (0..8).rev().map(move |bit| byte >> bit & 1 != 0));
    bits.fold(0, crc16).to_be_bytes()
}
