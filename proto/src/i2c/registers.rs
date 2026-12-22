//! Parts whose transfers read and write registers through a pointer.
//!
//! Most I²C parts take a write as the register's address and then data,
//! and a read as data from the register the pointer is at. [`serve`] runs
//! the transfers. The part says what each register does and how the
//! pointer moves through [`RegisterMap`]. There is no register file to
//! fall back on: a part's `read` and `write` fault on a register it does
//! not define.

use microsim_core::ComponentFault;
use microsim_core::sim::TaskCx;

use super::Target;

/// A byte read from a register.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Byte {
    pub value: u8,
    /// The bits whose level nobody knows, driven so on SDA.
    pub unknown: u8,
}

impl From<u8> for Byte {
    fn from(value: u8) -> Byte {
        Byte { value, unknown: 0 }
    }
}

/// What a part does with its registers. An error stops the run.
pub trait RegisterMap {
    /// The fault of a read before anything has set the pointer.
    const UNSET_POINTER: ComponentFault;

    /// What the part does at a START or repeated START on the bus, if
    /// anything.
    fn started(&mut self) {}

    /// Whether the part answers to a 7-bit address.
    fn answers_to(&mut self, address: u8) -> Result<bool, ComponentFault>;

    /// The register the pointer is at, if anything has set it.
    fn pointer(&self) -> Option<u8>;

    fn set_pointer(&mut self, pointer: Option<u8>);

    /// Where the pointer goes after an access to `register`.
    fn next(&self, register: u8) -> u8;

    /// Write a register, at the eighth clock of the byte.
    fn write(&mut self, register: u8, value: u8) -> Result<(), ComponentFault>;

    /// Read a register, just before its first bit is sent.
    fn read(&mut self, register: u8) -> Result<Byte, ComponentFault>;

    /// What reading a register does once its last bit is sent, if
    /// anything.
    fn read_over(&mut self, _register: u8) -> Result<(), ComponentFault> {
        Ok(())
    }
}

/// Take part in the transfers on the bus, for ever.
pub async fn serve(cx: TaskCx, bus: &mut Target, map: &mut impl RegisterMap) {
    loop {
        bus.start().await;
        map.started();
        if let Err(fault) = transfer(bus, map).await {
            cx.fault(fault);
        }
    }
}

/// One transfer, from just after its START to the START or STOP that ends
/// it.
async fn transfer(bus: &mut Target, map: &mut impl RegisterMap) -> Result<(), ComponentFault> {
    let Ok(control) = bus.receive().await else { return Ok(()) };
    if !map.answers_to(control >> 1)? || bus.respond(true).await.is_err() {
        return Ok(());
    }
    if control & 1 == 0 { write(bus, map).await } else { read(bus, map).await }
}

/// A write: the register's address, then data for as long as the
/// controller sends it. A byte that a START or STOP cuts short is not
/// written.
async fn write(bus: &mut Target, map: &mut impl RegisterMap) -> Result<(), ComponentFault> {
    let Ok(register) = bus.receive().await else { return Ok(()) };
    map.set_pointer(Some(register));
    if bus.respond(true).await.is_err() {
        return Ok(());
    }
    loop {
        let Ok(value) = bus.receive().await else { return Ok(()) };
        let register = map.pointer().expect("a write sets the pointer");
        map.write(register, value)?;
        if bus.respond(true).await.is_err() {
            return Ok(());
        }
        map.set_pointer(Some(map.next(register)));
    }
}

/// A read: data from the pointer on, for as long as the controller
/// acknowledges it.
async fn read<M: RegisterMap>(bus: &mut Target, map: &mut M) -> Result<(), ComponentFault> {
    loop {
        let Some(register) = map.pointer() else { return Err(M::UNSET_POINTER) };
        let byte = map.read(register)?;
        match bus.transmit(byte.value, byte.unknown).await {
            Ok(()) => map.read_over(register)?,
            // Nothing of the byte was sent.
            Err(interrupted) if interrupted.bits == 0 => return Ok(()),
            // Part of it was: where the pointer is, nobody says.
            Err(_) => {
                map.set_pointer(None);
                return Ok(());
            }
        }
        map.set_pointer(Some(map.next(register)));
        if bus.acknowledged().await != Ok(true) {
            return Ok(());
        }
    }
}
