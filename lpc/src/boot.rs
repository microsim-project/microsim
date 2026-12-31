//! What the boot ROM decides before it starts the program, which is all of it
//! that has a model.
//!
//! UM11126 rev 2.8 chapters 6 and 7. The ROM reads the header of the image in
//! flash, whose words are in reserved slots of the vector table (table 177),
//! and starts the image or goes into in-system programming. Here the program
//! runs at once, and its header is read then. What the ROM would not start, or
//! would start otherwise than the chip is built, stops the run. So do the
//! settings of the protected flash region that change the start: see
//! [`crate::pfr`].
//!
//! A reset by the program is one of the whole chip, and takes a cycle.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};

use crate::{SECURE, pfr};

/// Offsets in the image: the first stack pointer, the reset vector and the
/// type (table 177).
const STACK: u32 = 0x00;
const START: u32 = 0x04;
pub(crate) const TYPE: u32 = 0x24;

/// The fields of the type (table 188).
const TZM_DISABLED: u32 = 1 << 14;
const TZM_PRESET: u32 = 1 << 13;
const KIND: u32 = 0xFF;
const PLAIN: u32 = 0;
const SIGNED: u32 = 4;
const CRC: u32 = 5;

/// ES_LPC55S6x rev 2.9 section 5.2, erratum ROM.7: the ROM takes no image whose
/// stack is at this address or above.
const STACK_END: u32 = 0x2004_0000;

/// Whether an image of type `word` is a TrustZone disabled one, which starts in
/// Non-secure state (UM11126 section 7.5.3.1.1).
pub(crate) fn is_trust_zone_disabled(word: u32) -> bool {
    word & TZM_DISABLED != 0
}

#[derive(Clone)]
pub(crate) struct Boot {
    flash: u32,
    /// Where the protected flash region is.
    pfr: u32,
    /// The chip is built for a TrustZone enabled image.
    trust_zone: bool,
}

impl MemoryMapped for Boot {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        unreachable!("the boot has no registers")
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        unreachable!("the boot has no registers")
    }
}

impl Registers for Boot {}

/// The boot of a chip whose flash is at `flash` and its protected flash region
/// at `pfr`.
pub(crate) fn new(flash: u32, pfr: u32, trust_zone: bool) -> Async<Boot> {
    Async::new(Boot { flash, pfr, trust_zone }, run)
}

async fn run(cx: Cx<Boot>) {
    let Boot { flash, pfr, trust_zone } = cx.regs(|boot| boot.clone());
    let mut header = [0; 3];
    for (word, offset) in header.iter_mut().zip([STACK, START, TYPE]) {
        // An erased page is a bus error.
        *word = cx.bus_read(flash + offset, Size::Word).await.unwrap_or(u32::MAX);
    }
    let mut settings = [None; pfr::SETTINGS.len()];
    for (word, setting) in settings.iter_mut().zip(pfr::SETTINGS) {
        *word = cx.bus_read(pfr + setting.offset, Size::Word).await.ok();
    }
    if let Err(fault) = check(header, trust_zone).and_then(|()| pfr::check(settings)) {
        cx.fault(fault);
        return;
    }
    if cx.running_since().is_none() {
        cx.clocks(1).await;
        cx.access(|_, bus| bus.reset_release());
    }
}

/// Whether the ROM starts the image whose header this is, on a chip that is
/// built for one with TrustZone enabled or not.
fn check([stack, start, kind]: [u32; 3], trust_zone: bool) -> Result<(), PeripheralFault> {
    let unmodelled = |what| Err(PeripheralFault::Unmodelled { what });
    if [stack, start, kind] == [u32::MAX; 3] {
        return unmodelled("in-system programming, as the flash has no image");
    }
    match kind & KIND {
        PLAIN => {}
        SIGNED => return unmodelled("starting a signed image"),
        CRC => return unmodelled("starting an image with a CRC"),
        _ => return Err(PeripheralFault::Undefined { what: "a reserved image type" }),
    }
    if kind & !(TZM_DISABLED | TZM_PRESET | KIND) != 0 {
        return Err(PeripheralFault::Undefined { what: "an image type with reserved bits set" });
    }
    if kind & TZM_PRESET != 0 {
        return unmodelled("an image that presets TrustZone");
    }
    if stack & !SECURE >= STACK_END {
        return unmodelled(
            "in-system programming, as the image's stack is at 0x20040000 or above (erratum ROM.7)",
        );
    }
    match (is_trust_zone_disabled(kind), trust_zone) {
        (true, true) => unmodelled(
            "starting a TrustZone disabled image on a chip that is not built for one with \
             Config::trust_zone",
        ),
        (false, false) => unmodelled(
            "starting a TrustZone enabled image on a chip that is built for a disabled one with \
             Config::trust_zone",
        ),
        _ => Ok(()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const RESERVED: PeripheralFault = PeripheralFault::Undefined { what: "a reserved image type" };

    /// UM11126 rev 2.8 table 188: type 0 is a plain image, and bit 14 set makes
    /// it a TrustZone disabled one.
    #[test]
    fn a_plain_image_starts_in_the_state_the_chip_is_built_for() {
        assert_eq!(check([0x2000_1000, 0x101, 0], true), Ok(()));
        assert_eq!(check([0x3000_1000, 0x1000_0101, 0], true), Ok(()));
        assert_eq!(check([0x2000_1000, 0x101, 0x4000], false), Ok(()));
        assert!(check([0x2000_1000, 0x101, 0x4000], true).is_err());
        assert!(check([0x2000_1000, 0x101, 0], false).is_err());
    }

    /// UM11126 rev 2.8 table 188: "Other values are reserved", and bits 12:8
    /// and 31:15 are too. Table 177 lists 1, 2 and 0x8001 as well.
    #[test]
    fn an_image_of_a_reserved_type_does_not_start() {
        for kind in [1, 2, 3, 6, 0xFF, 0x8001] {
            assert_eq!(check([0x2000_1000, 0x101, kind], true), Err(RESERVED), "{kind:#x}");
        }
        let bits = PeripheralFault::Undefined { what: "an image type with reserved bits set" };
        for kind in [0x100, 0x8000, 0x1_0000, 0x8000_0000] {
            assert_eq!(check([0x2000_1000, 0x101, kind], true), Err(bits.clone()), "{kind:#x}");
        }
    }

    /// UM11126 rev 2.8 table 188: 4 is signed, 5 has a CRC, and bit 13 has the
    /// ROM set TrustZone up.
    #[test]
    fn an_image_that_the_rom_does_more_for_does_not_start() {
        for (kind, what) in [
            (4, "starting a signed image"),
            (5, "starting an image with a CRC"),
            (0x2000, "an image that presets TrustZone"),
        ] {
            let fault = PeripheralFault::Unmodelled { what };
            assert_eq!(check([0x2000_1000, 0x101, kind], true), Err(fault));
        }
    }

    /// ES_LPC55S6x rev 2.9 section 5.2, ROM.7: "ROM fails to check image if
    /// image stack address is >= 0x20040000 and will enter ISP mode."
    #[test]
    fn an_image_with_its_stack_at_0x2004_0000_does_not_start() {
        assert_eq!(check([0x2003_FFF8, 0x101, 0], true), Ok(()));
        for stack in [0x2004_0000, 0x3004_0000, 0x2004_4000] {
            assert!(check([stack, 0x101, 0], true).is_err(), "{stack:#x}");
        }
    }
}
