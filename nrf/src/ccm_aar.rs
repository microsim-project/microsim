//! The CCM and the AAR, which share an ID and its registers.
//!
//! ENABLE says which of them it is, and what each does is in [`crate::ccm`] and
//! [`crate::aar`]. What a register's value means depends on that, so that the
//! values are only checked by the task that uses them. A task takes the values
//! as they are when it is triggered.
//!
//! # What is a fault
//!
//! What the document does not define: a task of one that is not enabled or that
//! has not ended the one before, disabling one before that, and one that
//! becomes the other while enabled. So is a STOP before the end, of which the
//! document does not say what events come and what is in the RAM. One after the
//! end does nothing.
// TODO: check on hardware what a STOP and disabling do before the end.

use microsim_core::peripheral::task::Cx;
use microsim_core::peripheral::{BusCx, Reset, Signal};
use microsim_core::sim::join;

use crate::Shared;
use crate::aar::{self, Resolution};
use crate::ccm::{self, Crypt, Generation, Keystream};
use crate::interface::{self, Block, Io, Model, Refused, Short, WAKE};
use crate::nvmc::Area;

/// STOP of both.
const STOP: u32 = 0x008;
/// STATUS and MICSTATUS.
const STATUS: u32 = 0x400;
const ENABLE: u32 = 0x500;
const NIRK_MODE: u32 = 0x504;
const IRKPTR_CNFPTR: u32 = 0x508;
const INPTR: u32 = 0x50C;
const ADDRPTR_OUTPTR: u32 = 0x510;
const SCRATCHPTR: u32 = 0x514;
const MAXPACKETSIZE: u32 = 0x518;
const RATEOVERRIDE: u32 = 0x51C;

/// The cycles of a microsecond.
pub(crate) const US: u64 = 64;

/// Which of them is enabled, with the values that ENABLE has for them.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Enabled {
    Neither = 0,
    Ccm = 2,
    Aar = 3,
}

/// What a task has begun.
#[derive(Clone, Copy)]
pub(crate) enum Operation {
    Resolve(Resolution),
    Generate(Generation),
    Crypt(Crypt),
}

#[derive(Clone)]
pub(crate) struct CcmAar {
    ram: Area,
    /// The address of the ECB, which uses the AES core too.
    ecb: u32,
    enabled: Enabled,
    pub status: u32,
    pub nirk_mode: u32,
    pub irkptr_cnfptr: u32,
    pub inptr: u32,
    pub addrptr_outptr: u32,
    pub scratchptr: u32,
    pub maxpacketsize: u32,
    rateoverride: u32,
    /// The operation that has not ended, and the cycle of its task.
    operation: Option<(Operation, u64)>,
    /// The keystream that no packet has used.
    pub keystream: Option<Keystream>,
}

impl CcmAar {
    pub fn new(ram: Area, ecb: u32) -> CcmAar {
        CcmAar {
            ram,
            ecb,
            enabled: Enabled::Neither,
            status: 0,
            nirk_mode: 1,
            irkptr_cnfptr: 0,
            inptr: 0,
            addrptr_outptr: 0,
            scratchptr: 0,
            maxpacketsize: 0xFB,
            rateoverride: 0,
            operation: None,
            keystream: None,
        }
    }

    fn enable(&mut self, value: u32) -> Result<(), Refused> {
        let enabled = match value {
            0 => Enabled::Neither,
            2 => Enabled::Ccm,
            3 => Enabled::Aar,
            _ => return Err(Refused::Undefined("a reserved value of ENABLE")),
        };
        if enabled == self.enabled {
            return Ok(());
        }
        if self.operation.is_some() {
            return Err(Refused::Undefined("disabling the CCM or the AAR before it has ended"));
        }
        if self.enabled != Enabled::Neither && enabled != Enabled::Neither {
            return Err(Refused::Undefined("a CCM that becomes an AAR, or the other way round"));
        }
        self.enabled = enabled;
        self.keystream = None;
        Ok(())
    }

    /// The operation that `task` begins, if it begins one.
    fn operation(&mut self, task: u32) -> Result<Option<Operation>, Refused> {
        Ok(Some(match (self.enabled, task) {
            (Enabled::Neither, _) => {
                return Err(Refused::Undefined("a task of a CCM or an AAR that is not enabled"));
            }
            (_, STOP) if self.operation.is_some() => {
                return Err(Refused::Undefined("a STOP of the CCM or the AAR before it has ended"));
            }
            (_, STOP) => return Ok(None),
            (Enabled::Ccm, ccm::RATEOVERRIDE) => {
                return Err(Refused::Unmodelled("the CCM's RATEOVERRIDE"));
            }
            _ if self.operation.is_some() => {
                return Err(Refused::Undefined("a task of the CCM or the AAR before it has ended"));
            }
            (Enabled::Aar, aar::START) => Operation::Resolve(Resolution::new(self, self.ram)?),
            (Enabled::Ccm, ccm::KSGEN) => Operation::Generate(Generation::new(self, self.ram)?),
            (Enabled::Ccm, ccm::CRYPT) => Operation::Crypt(Crypt::new(self, self.ram)?),
            _ => return Err(Refused::Undefined("a task of the CCM while the AAR is enabled")),
        }))
    }
}

impl Model for CcmAar {
    const SHORTS: &'static [Short] = &[(0, ccm::ENDKSGEN, ccm::CRYPT)];

    fn task(&mut self, task: u32, io: &mut Io) -> Result<(), Refused> {
        let Some(operation) = self.operation(task)? else { return Ok(()) };
        self.operation = Some((operation, io.bus.cycle));
        io.bus.shared_mut::<Shared>().aes.is_claimed = true;
        // An encryption of the ECB is aborted.
        io.bus.peripheral_signal(self.ecb, Signal { number: WAKE, data: [self.ecb, 0] });
        Ok(())
    }

    fn read(&mut self, offset: u32, _: &mut Io) -> Result<u32, Refused> {
        Ok(match offset {
            STATUS => self.status,
            ENABLE => self.enabled as u32,
            NIRK_MODE => self.nirk_mode,
            IRKPTR_CNFPTR => self.irkptr_cnfptr,
            INPTR => self.inptr,
            ADDRPTR_OUTPTR => self.addrptr_outptr,
            SCRATCHPTR => self.scratchptr,
            MAXPACKETSIZE => self.maxpacketsize,
            RATEOVERRIDE => self.rateoverride,
            _ => return Err(Refused::NoModel),
        })
    }

    fn write(&mut self, offset: u32, value: u32, _: &mut Io) -> Result<(), Refused> {
        match offset {
            STATUS => {
                return Err(Refused::Undefined("a write of a status, which can only be read"));
            }
            ENABLE => self.enable(value)?,
            NIRK_MODE => self.nirk_mode = value,
            IRKPTR_CNFPTR => self.irkptr_cnfptr = value,
            INPTR => self.inptr = value,
            ADDRPTR_OUTPTR => self.addrptr_outptr = value,
            SCRATCHPTR => self.scratchptr = value,
            MAXPACKETSIZE => self.maxpacketsize = value,
            RATEOVERRIDE if value > 3 => {
                return Err(Refused::Undefined("a reserved value of RATEOVERRIDE"));
            }
            RATEOVERRIDE => self.rateoverride = value,
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    fn is_transferring(&self) -> bool {
        self.operation.is_some()
    }

    fn reset(&mut self, initial: &Self, _: Reset, bus: &mut BusCx) {
        self.clone_from(initial);
        bus.shared_mut::<Shared>().aes.is_claimed = false;
    }
}

pub(crate) type CcmAarCx = Cx<Block<CcmAar>>;

/// What the CCM and the AAR do over time: the interface, and the operations.
pub(crate) async fn run(cx: CcmAarCx) {
    join(operations_run(&cx), interface::run(cx)).await;
}

async fn operations_run(cx: &CcmAarCx) {
    loop {
        let Some((operation, start)) = cx.regs(|block| block.model.operation) else {
            cx.written().await;
            continue;
        };
        match operation {
            Operation::Resolve(resolution) => aar::resolve(cx, resolution, start).await,
            Operation::Generate(generation) => ccm::generate(cx, generation, start).await,
            Operation::Crypt(crypt) => ccm::crypt(cx, crypt, start).await,
        }
    }
}

/// End the operation, with the results and events of `finish`.
pub(crate) fn end(cx: &CcmAarCx, finish: impl FnOnce(&mut CcmAar, &mut Io)) {
    cx.access(|block, bus| {
        block.drive(bus, |registers, io| {
            registers.operation = None;
            io.bus.shared_mut::<Shared>().aes.is_claimed = false;
            finish(registers, io);
            Ok(())
        });
    });
}

/// Stop the run, as the operation cannot do what is asked.
pub(crate) fn refuse(cx: &CcmAarCx, refused: Refused) {
    cx.access(|block, bus| {
        block.drive(bus, |registers, _| {
            registers.operation = None;
            Err(refused)
        });
    });
}
