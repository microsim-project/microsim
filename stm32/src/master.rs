//! The accesses of a peripheral that is a master on the bus to the data
//! memories: RM0456 rev 7 sections 2.1.6, 2.1.7, 2.1.9 and 2.1.10.

use std::ops::Range;

use microsim_core::peripheral::Size;
use microsim_core::peripheral::task::Cx;

use crate::gtzc::{self, Source};
use crate::{Shared, gfxmmu, trustzone};

/// Where the bus of an SDMMC's IDMA, of the OTG_HS, of the GFXMMU or of the
/// LTDC goes, whose bus has the GFXMMU too:
/// "internal flash memory, internal SRAMs (SRAM1, SRAM2, SRAM3, SRAM5, and
/// SRAM6) and external memories through FSMC, HSPI1, or OCTOSPIs".
const TARGETS: [Range<u32>; 3] =
    [0x0800_0000..0x0A00_0000, 0x2000_0000..0x2400_0000, 0x6000_0000..0xB000_0000];

/// The address outside the secure aliases, which a chip with TrustZone on has.
fn target_of<R: 'static>(address: u32, cx: &Cx<R>) -> u32 {
    let has_aliases = cx.access(|_, bus| bus.shared::<Shared>().u5.gtzc.has_trustzone());
    if has_aliases { trustzone::canonical(address) } else { address }
}

/// Read, or write `value`, as the peripheral that is `source` to the GTZC.
/// Returns what was read, or `None` for an error on the bus.
pub(crate) async fn data_access<R: 'static>(
    cx: &Cx<R>,
    source: Source,
    address: u32,
    size: Size,
    value: Option<u32>,
) -> Option<u32> {
    let target = target_of(address, cx);
    let is_reached = TARGETS.iter().any(|range| range.contains(&target))
        || source == gtzc::LTDC && gfxmmu::is_virtual(target);
    if !is_reached {
        return None;
    }
    // Section 3.5.4: the GTZC gives a master the rights of its registers.
    let rights = cx.access(|_, bus| bus.shared::<Shared>().u5.gtzc.master(source));
    match value {
        Some(value) => cx.bus_write_as(rights, address, size, value).await.ok().map(|()| 0),
        None => cx.bus_read_as(rights, address, size).await.ok(),
    }
}
