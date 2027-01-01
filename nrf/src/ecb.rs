//! ECB, which encrypts a block with AES-128.
//!
//! 4413_417 v1.11 section 6.7. STARTECB reads the key and the cleartext, and
//! the ciphertext is in the RAM when ENDECB comes, tECB later. The bytes are in
//! the order of FIPS 197, as Zephyr's `ecb_encrypt_be` has them.
//!
//! The CCM and the AAR take the AES core from the ECB: see [`crate::aes`]. The
//! ciphertext in the RAM stays as it is if the encryption is aborted.
//!
//! STOPECB does nothing if nothing is encrypted. "ERRORECB" is only "triggered"
//! if "a running ECB operation is aborted".
//!
//! A STARTECB during an encryption does nothing, as on an nRF52840-QIAA-D,
//! where section 6.7.4.1 has an ERRORECB for it. It gives one while the CCM or
//! the AAR has the AES core.

use microsim_core::peripheral::BusCx;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::{first, join};

use crate::Shared;
use crate::aes::{array_read, buffer_check, bytes_write, encrypt};
use crate::interface::{self, Block, Io, Model, Refused};
use crate::nvmc::Area;

const STARTECB: u32 = 0x000;
const STOPECB: u32 = 0x004;
const ENDECB: u32 = 0x100;
const ERRORECB: u32 = 0x104;
const ECBDATAPTR: u32 = 0x504;

/// The data structure: the key, the cleartext and the ciphertext.
const CLEARTEXT: u32 = 16;
const CIPHERTEXT: u32 = 32;
const DATA_SIZE: u32 = 48;

/// tECB, which is 7.2 µs at most (section 6.7.5.1) and was 6.3 µs on an
/// nRF52840-QIAA-D.
const ENCRYPTION: u64 = 404;

/// An encryption.
#[derive(Clone, Copy, PartialEq, Eq)]
struct Encryption {
    /// Which one since the reset, to tell it from the one before.
    number: u64,
    /// The address of its data.
    data: u32,
    /// The cycle at which it ends.
    end: u64,
}

#[derive(Clone)]
pub(crate) struct Ecb {
    ram: Area,
    ecbdataptr: u32,
    running: Option<Encryption>,
    /// How many encryptions were started.
    started: u64,
}

impl Ecb {
    pub fn new(ram: Area) -> Ecb {
        Ecb { ram, ecbdataptr: 0, running: None, started: 0 }
    }

    /// Whether the AES core works for the CCM or the AAR.
    fn is_taken(bus: &BusCx) -> bool {
        bus.shared::<Shared>().aes.is_claimed
    }

    fn start(&mut self, io: &mut Io) -> Result<(), Refused> {
        if self.running.is_some() {
            return Ok(());
        }
        // "If a crypto operation is already running in the AES core, the
        // STARTECB task will not start a new encryption and an ERRORECB event
        // will be triggered."
        if Ecb::is_taken(io.bus) {
            io.event(ERRORECB);
            return Ok(());
        }
        buffer_check(self.ram, self.ecbdataptr, DATA_SIZE)?;
        self.started += 1;
        let end = io.bus.cycle + ENCRYPTION;
        self.running = Some(Encryption { number: self.started, data: self.ecbdataptr, end });
        Ok(())
    }

    fn abort(&mut self, io: &mut Io) {
        if self.running.take().is_some() {
            io.event(ERRORECB);
        }
    }
}

impl Model for Ecb {
    fn task(&mut self, task: u32, io: &mut Io) -> Result<(), Refused> {
        match task {
            STARTECB => self.start(io)?,
            STOPECB => self.abort(io),
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    fn wake(&mut self, io: &mut Io) -> Result<(), Refused> {
        if Ecb::is_taken(io.bus) {
            self.abort(io);
        }
        Ok(())
    }

    fn read(&mut self, offset: u32, _: &mut Io) -> Result<u32, Refused> {
        match offset {
            ECBDATAPTR => Ok(self.ecbdataptr),
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, _: &mut Io) -> Result<(), Refused> {
        match offset {
            ECBDATAPTR => self.ecbdataptr = value,
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    fn is_transferring(&self) -> bool {
        self.running.is_some()
    }
}

type EcbCx = Cx<Block<Ecb>>;

/// What the ECB does over time: the interface, and the encryptions.
pub(crate) async fn run(cx: EcbCx) {
    join(encryptions_run(&cx), interface::run(cx)).await;
}

async fn encryptions_run(cx: &EcbCx) {
    loop {
        let Some(encryption) = cx.regs(|block| block.model.running) else {
            cx.written().await;
            continue;
        };
        let key = array_read(cx, encryption.data).await;
        let cleartext = array_read(cx, encryption.data + CLEARTEXT).await;
        let is_running = || cx.regs(|block| block.model.running == Some(encryption));
        while is_running() && cx.now() < encryption.end {
            first([cx.until(encryption.end), cx.written()]).await;
        }
        if !is_running() {
            continue;
        }
        bytes_write(cx, encryption.data + CIPHERTEXT, &encrypt(&key, cleartext)).await;
        cx.access(|block, bus| {
            block.drive(bus, |ecb, io| {
                if ecb.running.take_if(|running| *running == encryption).is_some() {
                    io.event(ENDECB);
                }
                Ok(())
            });
        });
    }
}
