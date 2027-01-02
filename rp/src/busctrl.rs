//! The priorities and performance counters of the bus fabric: RP2040 datasheet
//! sections 2.1.1.1 and 2.1.1.2.
//!
//! What they set and count is in the chip's crossbar: see
//! [`microsim_core::chip::crossbar`]. BUS_PRIORITY decides who is first at a
//! port that several masters ask for. An access is contested if it got its port
//! later than it asked for it.
//!
//! Each of the four counters can count the accesses to a port of the crossbar,
//! or the contested ones. The instructions that the cores fetch from the ROM,
//! the SRAM and the flash count as well.
//!
//! Not modelled, and a fault, are:
//!
//! - selecting the events 20 to 30, which table 4 does not have. Event 31,
//!   which is selected after reset, is taken to be none.
//! - reading a count of the accesses to the flash after one that the flash chip
//!   had to answer. A master that waits for that is not on the crossbar, which
//!   misses its fetches and who waited for it.
// TODO: check on hardware whether BUS_PRIORITY_ACK is ever seen at 0, such as
// before the first write or while a port has no access, whether event 31 counts
// nothing, whether the write that selects an event or clears a counter counts
// itself, and how many accesses an atomic one is. The model: always 1, nothing,
// no, and one.

use std::cell::Cell;

use microsim_core::peripheral::BusCx;

use crate::Shared;
use crate::bus::{Block, Modelled, Refused};

const BUS_PRIORITY: u32 = 0x000;
const BUS_PRIORITY_ACK: u32 = 0x004;
/// PERFCTR0 and PERFSEL0. Those of the other counters follow, eight bytes
/// apart.
const PERFCTR0: u32 = 0x008;
const PERFSEL0: u32 = 0x00C;
const PERFSEL3: u32 = 0x024;

/// The registers the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "BUS_PRIORITY", offset: BUS_PRIORITY, reset: Some(0) },
    // Table 7 has a reset value of 0, which is that of before the arbiters
    // have registered the priorities.
    Modelled { name: "BUS_PRIORITY_ACK", offset: BUS_PRIORITY_ACK, reset: None },
    Modelled { name: "PERFCTR0", offset: 0x008, reset: Some(0) },
    Modelled { name: "PERFSEL0", offset: 0x00C, reset: Some(0x1F) },
    Modelled { name: "PERFCTR1", offset: 0x010, reset: Some(0) },
    Modelled { name: "PERFSEL1", offset: 0x014, reset: Some(0x1F) },
    Modelled { name: "PERFCTR2", offset: 0x018, reset: Some(0) },
    Modelled { name: "PERFSEL2", offset: 0x01C, reset: Some(0x1F) },
    Modelled { name: "PERFCTR3", offset: 0x020, reset: Some(0) },
    Modelled { name: "PERFSEL3", offset: 0x024, reset: Some(0x1F) },
];

/// DMA_W, DMA_R, PROC1 and PROC0 (table 6). The other bits are reserved.
const PRIORITIES: u32 = 1 << 12 | 1 << 8 | 1 << 4 | 1 << 0;
/// "Each is a 24-bit saturating counter."
const MOST: u32 = 0xFF_FFFF;
/// The bits of PERFSELx (table 9), which are all set after reset.
const EVENTS: u32 = 0x1F;

// The events of table 4 that are counted where the registers are. Those of
// port n, of the others, are 2n for an access that was contested and 2n + 1 for
// any.
const APB: u32 = 1;
const FASTPERI: u32 = 3;
const FLASH_CONTESTED: u32 = 16;
const FLASH: u32 = 17;
const NONE: u32 = 0x1F;
/// The first event that table 4 does not have.
const RESERVED: u32 = 20;

/// How many accesses the ports of the crossbar with registers have had.
///
/// The cells let an access be counted without a change of what the peripherals
/// share, which would poll them.
#[derive(Clone, Default)]
pub(crate) struct Accesses {
    apb: Cell<u64>,
    fastperi: Cell<u64>,
    /// The reads of the flash chip for the XIP window.
    misses: Cell<u64>,
}

impl Accesses {
    /// Count an access to `address`, by the address map of section 2.2.1. The
    /// SIO is on no port, and the registers of the XIP block are on the
    /// flash's.
    pub(crate) fn count(&self, address: u32) {
        let port = match address >> 28 {
            0x4 => &self.apb,
            0x5 => &self.fastperi,
            _ => return,
        };
        port.set(port.get() + 1);
    }
}

impl Accesses {
    /// Count a read of the flash chip for the XIP window.
    pub(crate) fn miss(&self) {
        self.misses.set(self.misses.get() + 1);
    }
}

/// How often `event` has come.
fn count(event: u32, cx: &mut BusCx) -> u64 {
    match event {
        APB => cx.shared::<Shared>().accesses.apb.get(),
        FASTPERI => cx.shared::<Shared>().accesses.fastperi.get(),
        0..RESERVED => cx.crossbar().map_or(0, |crossbar| {
            let (all, contested) = crossbar.counted(event as usize / 2);
            if event.is_multiple_of(2) { contested } else { all }
        }),
        _ => 0,
    }
}

/// How often the flash chip was read for the XIP window.
fn misses(cx: &BusCx) -> u64 {
    cx.shared::<Shared>().accesses.misses.get()
}

/// PERFCTRx, with its PERFSELx.
#[derive(Clone, Copy)]
struct Counter {
    event: u32,
    /// The count when the event was selected, or when it was cleared since.
    counted: u32,
    /// How often the event had come by then, and the flash chip was read.
    from: u64,
    misses: u64,
}

impl Counter {
    /// What the counter reads as, once its event has come `count` times.
    fn value(&self, count: u64) -> u32 {
        let since = count.saturating_sub(self.from);
        let value = u64::from(self.counted) + since;
        value.min(u64::from(MOST)) as u32
    }
}

pub(crate) struct Busctrl {
    priority: u32,
    counters: [Counter; 4],
}

impl Default for Busctrl {
    fn default() -> Self {
        Busctrl {
            priority: 0,
            counters: [Counter { event: NONE, counted: 0, from: 0, misses: 0 }; 4],
        }
    }
}

/// Which counter the register at `offset` is of, and that of its registers for
/// counter 0.
fn counter(offset: u32) -> (usize, u32) {
    let at = offset - PERFCTR0;
    ((at / 8) as usize, PERFCTR0 + at % 8)
}

impl Busctrl {
    /// Tell the crossbar what the registers say.
    fn tell(&self, cx: &mut BusCx) {
        let Some(crossbar) = cx.crossbar() else { return };
        let has = |master: u32| self.priority >> (4 * master) & 1 != 0;
        // PROC0, PROC1, DMA_R and DMA_W, as the crossbar numbers them.
        crossbar.priorities_set([has(0), has(1), has(2), has(3)]);
        let events = self.counters.iter().map(|counter| counter.event);
        let mut others = events.filter(|event| ![APB, FASTPERI, NONE].contains(event));
        crossbar.counting_set(others.next().is_some());
    }
}

impl Block for Busctrl {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        match offset {
            BUS_PRIORITY => Ok(self.priority),
            // "Goes to 1 once all arbiters have registered the new global
            // priority levels", which is "almost immediately" (table 7).
            BUS_PRIORITY_ACK => Ok(1),
            PERFCTR0..=PERFSEL3 => {
                let (number, register) = counter(offset);
                let counter = self.counters[number];
                match register {
                    PERFSEL0 => Ok(counter.event),
                    _ if matches!(counter.event, FLASH_CONTESTED | FLASH)
                        && counter.misses != misses(cx) =>
                    {
                        let what =
                            "a count of the accesses to the flash after the flash chip was read";
                        Err(Refused::Unmodelled(what))
                    }
                    _ => Ok(counter.value(count(counter.event, cx))),
                }
            }
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        match offset {
            BUS_PRIORITY => {
                self.priority = value & PRIORITIES;
                self.tell(cx);
            }
            // Read-only in table 7, which does not say what a write does.
            BUS_PRIORITY_ACK => {
                return Err(Refused::Unmodelled("a write to the read-only BUS_PRIORITY_ACK"));
            }
            PERFCTR0..=PERFSEL3 => {
                let (number, register) = counter(offset);
                let Counter { event: was, .. } = self.counters[number];
                let (event, counted) = match (register, value & EVENTS) {
                    // "Write any value to clear" (table 8).
                    (PERFCTR0, _) => (was, 0),
                    (_, event @ (0..RESERVED | NONE)) => {
                        (event, self.counters[number].value(count(was, cx)))
                    }
                    _ => return Err(Refused::Unmodelled("a count of an event that is reserved")),
                };
                self.counters[number] =
                    Counter { event, counted, from: count(event, cx), misses: misses(cx) };
                self.tell(cx);
            }
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    /// Any write clears a counter.
    fn clears(&self, offset: u32) -> u32 {
        match offset {
            PERFCTR0..=PERFSEL3 if counter(offset).1 == PERFCTR0 => !0,
            _ => 0,
        }
    }

    fn reset(&mut self) {
        *self = Busctrl::default();
    }

    fn reset_alone(&mut self, cx: &mut BusCx) {
        self.reset();
        self.tell(cx);
    }
}

#[cfg(all(test, feature = "rp2040"))]
mod tests {
    use microsim_arm::mcu::Standalone;
    use microsim_asm::thumb_asm;
    use microsim_core::peripheral::{Reset, Size};
    use microsim_core::{ComponentFault, Fault, PeripheralFault};

    use super::*;
    use crate::tests::{chip_running, code, in_u1, release};

    const BUSCTRL: u32 = 0x4003_0000;
    const RESET_SET: u32 = 0x4000_C000 + 0x2000;

    /// A chip with BUSCTRL out of reset.
    fn chip() -> Standalone {
        let mut chip = crate::tests::chip();
        release(&mut chip, "BUSCTRL");
        chip
    }

    fn read(chip: &mut Standalone, register: u32) -> u32 {
        chip.read(BUSCTRL + register, Size::Word).unwrap()
    }

    fn write(chip: &mut Standalone, register: u32, value: u32) {
        chip.write(BUSCTRL + register, Size::Word, value).unwrap();
    }

    fn unmodelled(what: &'static str) -> Fault {
        in_u1(ComponentFault::Peripheral {
            peripheral: "BUSCTRL".into(),
            fault: PeripheralFault::Unmodelled { what },
        })
    }

    /// After reset every master has low priority, and no counter counts.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f tables 5, 6 and 8 to 15:
    /// BUS_PRIORITY and the counters reset to 0, and PERFSEL0 to PERFSEL3 to
    /// 0x1f.
    #[test]
    fn after_reset_no_counter_counts() {
        let mut chip = chip();
        assert_eq!(read(&mut chip, 0x00), 0);
        for number in 0..4 {
            assert_eq!(read(&mut chip, 0x0C + 8 * number), 0x1F);
            assert_eq!(read(&mut chip, 0x08 + 8 * number), 0);
        }
    }

    /// BUS_PRIORITY has a bit for each of the four masters, and the arbiters
    /// acknowledge it at once.
    ///
    /// Table 6: DMA_W is bit 12, DMA_R bit 8, PROC1 bit 4 and PROC0 bit 0, and
    /// the others are reserved. Table 7: BUS_PRIORITY_ACK goes to 1 "once all
    /// arbiters have registered the new global priority levels", "almost
    /// immediately".
    #[test]
    fn each_master_has_a_priority_that_is_acknowledged() {
        let mut chip = chip();
        write(&mut chip, 0x00, 0xFFFF_FFFF);
        assert_eq!(read(&mut chip, 0x00), 0x1111);
        assert_eq!(read(&mut chip, 0x04), 1);
        // The atomic clear.
        write(&mut chip, 0x3000, 0x0011);
        assert_eq!(read(&mut chip, 0x00), 0x1100);
        assert_eq!(
            chip.write(BUSCTRL + 0x04, Size::Word, 1),
            Err(unmodelled("a write to the read-only BUS_PRIORITY_ACK"))
        );
    }

    /// Each counter counts the accesses to the port that its PERFSEL selects.
    ///
    /// Table 4: event 1 is the "Completion of an access to the APB arbiter",
    /// "which is upstream of all APB peripherals", and event 3 that of one to
    /// the FASTPERI arbiter, "which is upstream of PIOs, DMA config port, USB".
    /// A read of a counter completes after it, so it is in the next count only.
    #[test]
    fn a_counter_counts_the_accesses_to_the_port_that_is_selected() {
        const DPSRAM: u32 = 0x5010_0000;
        let mut chip = chip();
        for name in ["SYSINFO", "DMA", "PIO0", "USBCTRL"] {
            release(&mut chip, name);
        }
        write(&mut chip, 0x24, 3);
        write(&mut chip, 0x1C, 1);
        let apb = read(&mut chip, 0x18);
        assert_eq!(read(&mut chip, 0x18), apb + 1);
        // CHIP_ID, and then the pins, the SRAM and the ROM, which are on other
        // ports or none.
        for address in [0x4000_0000, 0xD000_0010, 0x2000_0000, 0x0000_0000] {
            chip.read(address, Size::Word).unwrap();
        }
        assert_eq!(read(&mut chip, 0x18), apb + 3);

        assert_eq!(read(&mut chip, 0x20), 0);
        // The DMA's INTE0, PIO0's CTRL, and the USB controller's DPSRAM and
        // ADDR_ENDP.
        for address in [0x5000_0404, 0x5020_0000, DPSRAM, 0x5011_0000] {
            chip.read(address, Size::Word).unwrap();
            chip.write(address, Size::Word, 0).unwrap();
        }
        chip.write(DPSRAM + 1, Size::Byte, 0).unwrap();
        assert_eq!(read(&mut chip, 0x20), 9);
    }

    /// The accesses of the DMA count as those of the cores do.
    ///
    /// Section 2.1.1.2: the counters "count accesses to the main AHB-Lite
    /// crossbar arbiters", and section 2.1: the DMA's read port and write port
    /// are masters of the crossbar.
    #[test]
    fn the_accesses_of_the_dma_count() {
        // nop, and a branch back to it, so that time passes.
        let mut chip = chip_running(&[0xC0, 0x46, 0xFD, 0xE7]);
        for name in ["BUSCTRL", "SYSINFO", "DMA"] {
            release(&mut chip, name);
        }
        // Channel 0 reads CHIP_ID five times. CTRL_TRIG: TREQ_SEL permanent,
        // INCR_WRITE, DATA_SIZE word, EN.
        for (offset, value) in [(0x0, 0x4000_0000), (0x4, 0x2000_0000), (0x8, 5)] {
            chip.write(0x5000_0000 + offset, Size::Word, value).unwrap();
        }
        write(&mut chip, 0x0C, 1);
        chip.write(0x5000_000C, Size::Word, 0x3F << 15 | 1 << 5 | 2 << 2 | 1).unwrap();
        chip.run(40).unwrap();
        assert_eq!(read(&mut chip, 0x08), 5);
    }

    /// Any write clears a counter, and a new event is counted on top.
    ///
    /// Table 8: "Write any value to clear."
    #[test]
    fn any_write_clears_a_counter() {
        let mut chip = chip();
        write(&mut chip, 0x0C, 1);
        for _ in 0..5 {
            read(&mut chip, 0x00);
        }
        write(&mut chip, 0x0C, 3);
        // The write that selects the other event is an access as well.
        assert_eq!(read(&mut chip, 0x08), 6);
        for clear in [0x08, 0x3008] {
            write(&mut chip, 0x0C, 1);
            assert_ne!(read(&mut chip, 0x08), 0);
            write(&mut chip, clear, 0);
            assert_eq!(read(&mut chip, 0x08), 0);
        }
    }

    /// A counter stays at its highest value.
    ///
    /// Section 2.1.1.2: "Each is a 24-bit saturating counter."
    #[test]
    fn a_counter_saturates_at_24_bits() {
        let counter = Counter { event: APB, counted: 0xFF_FFFE, from: 7, misses: 0 };
        assert_eq!([7, 8, 9].map(|count| counter.value(count)), [0xFF_FFFE, 0xFF_FFFF, 0xFF_FFFF]);
    }

    /// Firmware finds how many accesses its own code makes.
    ///
    /// Section 2.1.1.2: "Counter values can be read from BUSCTRL_PERFCTRx, and
    /// cleared by writing any value", and tables 1 and 4 for event 1.
    #[test]
    fn firmware_counts_the_accesses_of_a_loop() {
        let mut chip = chip_running(&code(thumb_asm!(
            "
                ldr r0, =0x4000F000     @ RESETS, clearing
                movs r1, #2             @ BUSCTRL
                str r1, [r0]
                ldr r0, =0x40030000
                movs r1, #1
                str r1, [r0, #0x0C]     @ PERFSEL0
                str r1, [r0, #0x08]     @ PERFCTR0
                movs r3, #100
            1:  ldr r4, [r0]            @ BUS_PRIORITY
                subs r3, r3, #1
                bne 1b
                ldr r5, [r0, #0x08]
                b .
            "
        )));
        chip.run(2000).unwrap();
        assert_eq!(chip.cpu.r[5], 100);
    }

    /// Selecting an event that the model does not count is a fault.
    ///
    /// Table 4: 20 to 30 are not in it.
    #[test]
    fn counts_of_reserved_events_are_not_modelled() {
        for event in 20..31 {
            let what = "a count of an event that is reserved";
            assert_eq!(chip().write(BUSCTRL + 0x0C, Size::Word, event), Err(unmodelled(what)));
        }
    }

    /// RESETS and a reset of the chip return the registers to their reset
    /// values.
    ///
    /// Table 203: BUSCTRL is bit 1 of RESET.
    #[test]
    fn a_reset_returns_the_registers_to_their_reset_values() {
        for chips in [false, true] {
            let mut chip = chip();
            write(&mut chip, 0x00, 0x1111);
            write(&mut chip, 0x0C, 1);
            assert_eq!(read(&mut chip, 0x08), 0);
            assert_eq!(read(&mut chip, 0x08), 1);
            if chips {
                chip.reset(Reset::External).unwrap();
            } else {
                chip.write(RESET_SET, Size::Word, 1 << 1).unwrap();
            }
            release(&mut chip, "BUSCTRL");
            assert_eq!([0x00, 0x08, 0x0C].map(|at| read(&mut chip, at)), [0, 0, 0x1F]);
        }
    }
}
