//! The control registers of the XIP cache: RP2040 datasheet section
//! 2.6.3. The datasheet calls the block XIP, and the chip's description
//! XIP_CTRL.
//!
//! The registers enable the cache and flush it. The cache itself is with
//! the XIP address window, in [`crate::xip`]. A flush takes time, during
//! which a read of FLUSH stalls the processor.
//!
//! Powering the cache down, the status register, the counters and the
//! stream have no model.
// TODO: check on hardware how long a flush takes. The datasheet has "just
// over 1024 clock cycles", and the model 1024.

use microsim_core::peripheral::{BusCx, Reset};

use crate::Shared;
use crate::bus::{Block, Modelled, Refused};

const CTRL: u32 = 0x000;
const FLUSH: u32 = 0x004;

/// EN: "When 1, enable the cache" (table 156).
const EN: u32 = 1 << 0;
/// ERR_BADWRITE: whether a write to an alias of the XIP window other
/// than the first is a bus fault or ignored.
const ERR_BADWRITE: u32 = 1 << 1;
/// POWER_DOWN: "When 1, the cache memories are powered down."
const POWER_DOWN: u32 = 1 << 3;

/// The cycles a flush takes: "just over 1024 clock cycles" (section
/// 2.6.3.2).
const FLUSH_CYCLES: u64 = 1024;

/// The registers the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "CTRL", offset: CTRL, reset: Some(EN | ERR_BADWRITE) },
    Modelled { name: "FLUSH", offset: FLUSH, reset: Some(0) },
];

/// What the registers have for the cache, which the chip's peripherals
/// share.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Cache {
    /// EN.
    pub enabled: bool,
    /// The cycle at which the last flush is over. The flush emptied the
    /// cache when it began.
    pub flushed: u64,
}

impl Default for Cache {
    /// As after power-on. Cache flushes are triggered "automatically when
    /// the XIP block is brought out of reset" (section 2.6.3.2).
    fn default() -> Self {
        Cache { enabled: true, flushed: FLUSH_CYCLES }
    }
}

pub(crate) struct XipCtrl {
    ctrl: u32,
}

impl Default for XipCtrl {
    fn default() -> Self {
        XipCtrl { ctrl: EN | ERR_BADWRITE }
    }
}

impl Block for XipCtrl {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        match offset {
            CTRL => Ok(self.ctrl),
            // "Reading will hold the bus (stall the processor) until the
            // flush completes" (table 157).
            FLUSH => {
                let flushed = cx.shared::<Shared>().cache.flushed;
                cx.core_halt(flushed.saturating_sub(cx.cycle));
                Ok(0)
            }
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        match offset {
            CTRL if value & POWER_DOWN != 0 => {
                Err(Refused::Unmodelled("powering the XIP cache down"))
            }
            CTRL => {
                self.ctrl = value & (EN | ERR_BADWRITE);
                cx.shared_mut::<Shared>().cache.enabled = value & EN != 0;
                Ok(())
            }
            // "Write 1 to flush the cache" (table 157).
            FLUSH => {
                if value & 1 != 0 {
                    cx.shared_mut::<Shared>().cache.flushed = cx.cycle + FLUSH_CYCLES;
                }
                Ok(())
            }
            _ => Err(Refused::NoModel),
        }
    }

    /// RESETS has no reset for the block.
    fn reset(&mut self) {}

    fn chip_reset(&mut self, _: Reset, cx: &mut BusCx) {
        *self = XipCtrl::default();
        let flushed = cx.cycle + FLUSH_CYCLES;
        cx.shared_mut::<Shared>().cache = Cache { flushed, ..Cache::default() };
    }
}

#[cfg(all(test, feature = "rp2040"))]
mod tests {
    use microsim_core::peripheral::{Reset, Size};
    use microsim_core::{ComponentFault, PeripheralFault};

    use crate::tests::{chip_running, in_u1};

    const CTRL: u32 = 0x1400_0000;
    const FLUSH: u32 = 0x1400_0004;

    /// Flush the cache, and read FLUSH:
    ///
    /// ```text
    ///     ldr r0, =0x14000004
    ///     movs r1, #1
    ///     str r1, [r0]
    ///     ldr r2, [r0]
    ///     b .
    /// ```
    const FLUSHES: [u8; 16] = [
        0x02, 0x48, 0x01, 0x21, 0x01, 0x60, 0x02, 0x68, 0xFE, 0xE7, 0x00, 0x00, 0x04, 0x00, 0x00,
        0x14,
    ];

    /// CTRL resets with the cache enabled and bad writes faulting, and holds
    /// what is written to those bits.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f table 156: EN and ERR_BADWRITE, bits
    /// 0 and 1 of CTRL, reset to 1. Bits 31 to 4 and 2 are reserved. Section
    /// 2.1.2: "Addr + 0x2000 : atomic bitmask set on write".
    #[test]
    fn the_cache_control_holds_its_enable_and_the_error_on_bad_writes() {
        let mut chip = chip_running(&[]);
        assert_eq!(chip.read(CTRL, Size::Word), Ok(0b11));
        chip.write(CTRL, Size::Word, 0xFFFF_FFF4).unwrap();
        assert_eq!(chip.read(CTRL, Size::Word), Ok(0));
        // As the boot ROM enables the cache: through the alias that sets
        // bits.
        chip.write(CTRL + 0x2000, Size::Word, 1).unwrap();
        assert_eq!(chip.read(CTRL, Size::Word), Ok(1));
    }

    /// Setting POWER_DOWN in CTRL faults.
    ///
    /// Table 156: POWER_DOWN is bit 3 of CTRL.
    #[test]
    fn powering_the_cache_down_is_not_modelled() {
        let mut chip = chip_running(&[]);
        let what = "powering the XIP cache down";
        assert_eq!(
            chip.write(CTRL, Size::Word, 1 << 3),
            Err(in_u1(ComponentFault::Peripheral {
                peripheral: "XIP_CTRL".into(),
                fault: PeripheralFault::Unmodelled { what }
            }))
        );
    }

    /// A read of FLUSH during a flush stalls the processor until the flush is
    /// over, and not otherwise.
    ///
    /// Section 2.6.3.2: a flush "takes just over 1024 clock cycles". Table 157:
    /// "Reading will hold the bus (stall the processor) until the flush
    /// completes." Not settled: the datasheet says just over 1024 cycles, the
    /// model takes 1024.
    #[test]
    fn a_read_of_flush_stalls_the_processor_until_the_flush_is_over() {
        let mut chip = chip_running(&FLUSHES);
        for _ in 0..3 {
            chip.step().unwrap();
        }
        let written = chip.cycles();
        chip.step().unwrap();
        // The stall ends with the instruction that reads.
        let stalled = chip.cycles() - written;
        assert!((1024..1028).contains(&stalled), "{stalled} cycles");
        // No flush is under way now, so a read does not stall.
        chip.reset(Reset::External).unwrap();
        chip.run(3000).unwrap();
        assert_eq!(chip.read(FLUSH, Size::Word), Ok(0));
    }

    /// The cache is flushed when the chip comes out of reset, so a read of
    /// FLUSH then stalls.
    ///
    /// Section 2.6.3.2: "Cache flushes are triggered either manually by writing
    /// 1 to FLUSH, or automatically when the XIP block is brought out of
    /// reset."
    #[test]
    fn the_cache_is_flushed_when_the_chip_comes_out_of_reset() {
        // As `FLUSHES`, but it writes 0, which flushes nothing.
        let mut reads = FLUSHES;
        reads[2] = 0;
        let mut chip = chip_running(&reads);
        for _ in 0..4 {
            chip.step().unwrap();
        }
        let stalled = chip.cycles();
        assert!((1024..1028).contains(&stalled), "{stalled} cycles");
        chip.reset(Reset::External).unwrap();
        let reset = chip.cycles();
        for _ in 0..4 {
            chip.step().unwrap();
        }
        let stalled = chip.cycles() - reset;
        assert!((1024..1028).contains(&stalled), "{stalled} cycles");
    }
}
