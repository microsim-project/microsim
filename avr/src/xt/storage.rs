//! Registers that hold what is written to them, for the core or for other
//! peripherals to read: the general purpose I/O registers and the port
//! multiplexer.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

use super::description::{Description, ModelledRegister};
use super::errata::{Errata, Erratum};
use super::pins::{Shared, Told};

/// The general purpose I/O registers, which do nothing. DS40002204A section
/// 6.8.
pub const GPIOR: &[ModelledRegister] = &[
    ModelledRegister { name: "GPIOR0", offset: 0, reset: Some(0) },
    ModelledRegister { name: "GPIOR1", offset: 1, reset: Some(0) },
    ModelledRegister { name: "GPIOR2", offset: 2, reset: Some(0) },
    ModelledRegister { name: "GPIOR3", offset: 3, reset: Some(0) },
];

/// The port multiplexer, which says which pins a peripheral has. DS40002204A
/// section 15.2.
pub const PORTMUX: &[ModelledRegister] = &[
    ModelledRegister { name: "CTRLA", offset: 0, reset: Some(0) },
    ModelledRegister { name: "CTRLB", offset: 1, reset: Some(0) },
    ModelledRegister { name: "CTRLC", offset: 2, reset: Some(0) },
    ModelledRegister { name: "CTRLD", offset: 3, reset: Some(0) },
];

/// Registers that hold what is written to them.
#[derive(Clone, Debug)]
pub struct Storage {
    base: u32,
    /// The bits of each register that there are. The others read as 0.
    bits: Vec<u8>,
    values: Vec<u8>,
    /// Where the ports are that the port multiplexer tells.
    ports: Vec<u16>,
}

impl Storage {
    /// GPIOR0 to GPIOR3, from `base`.
    pub fn gpior(base: u16) -> Storage {
        Storage::new(base, &[0xFF; 4])
    }

    /// The port multiplexer at `base` of `device`, with `errata`. DS40002204A
    /// sections 15.3.1 to 15.3.4. CTRLD has a bit for each TCB.
    ///
    /// CTRLC has none for WO4 and WO5 by DS40002287A section 15.3.3, whose
    /// chips have the erratum, or have no pins for them. CTRLB has none for the
    /// TWI on the chips of the 0-series, which have no TCD either: DS40002312A
    /// section 15.3.2.
    pub fn portmux(base: u16, device: &Description, errata: Errata) -> Storage {
        let timers = device.peripherals.iter().filter(|other| other.kind == "tcb").count();
        let mut functions = device.pads.iter().flat_map(|pad| &pad.functions);
        let has_six = functions.any(|(signal, _)| signal == "TCA0.WO5")
            && !errata.has(Erratum::PortmuxWaveforms);
        let ctrlb = if device.peripheral("tcd").is_some() { 0x15 } else { 0x05 };
        let bits = [0x37, ctrlb, if has_six { 0x3F } else { 0x0F }, (1 << timers) - 1];
        Storage { ports: device.port_bases(), ..Storage::new(base, &bits) }
    }

    fn new(base: u16, bits: &[u8]) -> Storage {
        let values = vec![0; bits.len()];
        Storage { base: base.into(), bits: bits.to_vec(), values, ports: Vec::new() }
    }
}

impl MemoryMapped for Storage {
    fn read(&mut self, addr: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(self.values[(addr - self.base) as usize].into())
    }

    fn write(
        &mut self,
        addr: u32,
        _: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let register = (addr - self.base) as usize;
        let value = value as u8 & self.bits[register];
        if std::mem::replace(&mut self.values[register], value) != value && !self.ports.is_empty() {
            let registers = [0, 1, 2, 3].map(|register| self.values[register]);
            let multiplexer = u32::from_le_bytes(registers);
            cx.shared_mut::<Shared>().multiplexer = multiplexer;
            for &port in &self.ports {
                Told::Multiplexer(multiplexer).tell(port, cx);
            }
        }
        Ok(())
    }
}

impl Peripheral for Storage {
    fn poll(&mut self, _: &mut BusCx) {}

    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.values.fill(0);
        Ok(())
    }
}
