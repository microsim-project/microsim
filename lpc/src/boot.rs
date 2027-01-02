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
//! Of an image with a CRC, the CRC is checked. The manual says "CRC32" without
//! which one. NXP's SPSDK calculates CRC-32/MPEG-2, and so does the boot here.
//!
//! An image with a CRC can have a TrustZone preset at its end, with which the
//! ROM sets TrustZone up before the program starts (section 7.5.3.2). The code
//! that does so on revision 1B is in `rom/rom.c` of this crate. In what order
//! it writes the registers is a choice of this model.
//!
//! A reset by the program is one of the whole chip, and takes a cycle. So does
//! the start after RESETN has risen: see [`crate::reset_pin`]. CPU0
//! waits for a CRC, a cycle for each 1 kB, and for the code that applies a
//! preset.
//!
//! A new version of the CFPA in its scratch page is copied before all that, for
//! which CPU0 waits as long as the flash takes (section 10.2.2).
//!
//! If the protected flash region has a key store, the ROM starts the PUF with
//! its activation code (section 7.2.6.2), and the program finds the PUF
//! started. Here that takes the program no time. The key codes of the store are
//! for the ROM, which loads none of them here, and for the program.
//!
//! # Not modelled
//!
//! A fault:
//!
//! - a signed image
//! - a preset of a plain image, as the manual has the length of such an image
//!   as 0, and so does SPSDK, which leaves open where its end is
//! - a preset on revision 0A, and one with a vector table other than the
//!   image's, a lock of the secure AHB controller or a value for a register
//!   that the manual does not have
//! - a key store whose activation code is another chip's
// TODO: measure on hardware:
// - the CRC, and where a plain image has its preset
// - whether the start goes by the preset's vector table or the image's
// - how the ROM locks the secure AHB controller, which has two registers for
//   that, either of which locks both
// - whether the rules of the ROM matter while the checking is off
// - whether the PUF of a chip with a key store is as START leaves it, and how
//   long the program waits for that

use std::ops::RangeInclusive;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Signal, Size};

use crate::flash::{self, PAGE};
use crate::puf::ACTIVATION_WORDS;
use crate::reset_pin::ResetPin;
use crate::{SECURE, Shared, pfr, security};

/// Offsets in the image: the first stack pointer, the reset vector, the length
/// of the image, its type, its CRC and its address (table 177).
const STACK: u32 = 0x00;
const START: u32 = 0x04;
const LENGTH: u32 = 0x20;
pub(crate) const TYPE: u32 = 0x24;
const CHECKSUM: u32 = 0x28;
const ADDRESS: u32 = 0x34;
/// Where the last of them ends.
const HEADER_END: u32 = 0x38;

/// The fields of the type (table 188).
const TZM_DISABLED: u32 = 1 << 14;
const TZM_PRESET: u32 = 1 << 13;
const KIND: u32 = 0xFF;
const PLAIN: u32 = 0;
const SIGNED: u32 = 4;
const CRC: u32 = 5;

/// The bytes of a word of the flash controller's addresses, and how many cycles
/// pass between looks at whether a command of it is done.
const FLASH_WORD: u32 = 16;
const POLL: u64 = 10;

/// From an event in deep power-down mode to the program, in cycles of 12 MHz:
/// 4.6 ms (data sheet table 28). That is from RESETN to a pin that the program
/// sets.
const POWER_DOWN_WAKE: u64 = 55_200;

const UPDATE_FAILED: PeripheralFault =
    PeripheralFault::Undefined { what: "an update of the CFPA that fails" };

/// The words of [`pfr::SETTINGS`].
type Settings = [Option<u32>; pfr::SETTINGS.len()];

/// CPU0's number among the chip's cores.
const CPU0: usize = 0;

/// ES_LPC55S6x rev 2.9 section 5.2, erratum ROM.7: the ROM takes no image whose
/// stack is at this address or above.
const STACK_END: u32 = 0x2004_0000;

/// The words of a preset, `tzm_secure_config_t` (section 7.5.3.2.1), which is
/// the end of the image.
const PRESET_WORDS: usize = 116;
const PRESET_SIZE: u32 = PRESET_WORDS as u32 * 4;

/// The offsets in it that are checked here.
const PRESET_VTOR: usize = 0x000;
const PRESET_MPU_CTRL: usize = 0x014;
const PRESET_MPU_REGIONS: usize = 0x020;
const PRESET_ROM_RULES: usize = 0x100;
const PRESET_MISC_CTRL_DP: usize = 0x1C4;
const PRESET_MISC_CTRL: usize = 0x1C8;
const PRESET_SETTINGS: usize = 0x1CC;

/// Its words for registers that the manual does not have, and the values that
/// SPSDK gives them: `apb_grp0_mem_rule3`, `sec_gp_reg2` and `sec_gp_reg3`.
const PRESET_NOWHERE: [(usize, u32); 3] = [(0x160, 0), (0x1A0, !0), (0x1A4, !0)];

/// The ROM, which a preset has to leave to Secure privileged code (section
/// 7.5.3.2.1).
const ROM: RangeInclusive<u32> = 0x1300_0000..=0x1301_FFFF;

/// The key store in the protected flash region: its header, which says that
/// there is an activation code, and where in it that is (table 179).
const KEY_STORE: u32 = 0x800;
const KEY_STORE_VALID: u32 = 0x9595_9595;
const ACTIVATION_CODE: u32 = 8;

/// How many bytes of the CRC are read in a cycle.
const CRC_STEP: u32 = 0x400;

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
    /// The vector table of the code that applies a preset, if the chip has it.
    preset: Option<u32>,
    /// Where the PUF and the flash controller are.
    puf: u32,
    controller: u32,
    /// RESETN, which the start waits for.
    reset_pin: ResetPin,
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
/// at `pfr`, and which applies a preset by the program with its vector table at
/// `preset`. Its PUF is at `puf` and its flash controller at `controller`, and
/// it waits for `reset_pin`.
pub(crate) fn new(
    [flash, pfr, puf, controller]: [u32; 4],
    trust_zone: bool,
    preset: Option<u32>,
    reset_pin: ResetPin,
) -> Async<Boot> {
    Async::new(Boot { flash, pfr, trust_zone, preset, puf, controller, reset_pin }, run)
}

async fn run(cx: Cx<Boot>) {
    let (reset_pin, [is_off, is_cold]) = cx.access(|boot, cx| {
        let shared = cx.shared::<Shared>();
        (boot.reset_pin, [shared.power_down.is_some(), shared.is_cold])
    });
    if is_off {
        // What wakes the chip resets it again.
        return;
    }
    reset_pin.released(&cx).await;
    if is_cold {
        cx.clocks(POWER_DOWN_WAKE).await;
    }
    if let Err(fault) = start(&cx).await {
        cx.fault(fault);
    }
}

/// Start the image in flash, or return why the ROM or the model does not.
async fn start(cx: &Cx<Boot>) -> Result<(), PeripheralFault> {
    let boot = cx.regs(|boot| boot.clone());
    let is_reset = cx.running_since().is_none();
    let mut settings = boot.settings_read(cx).await;
    let update = pfr::update(settings);
    if let Some(update) = &update {
        cx.access(|_, bus| bus.core_reset(CPU0, true));
        boot.cfpa_update(cx, update).await?;
        settings = boot.settings_read(cx).await;
    }
    let kind = boot.image_check(cx, settings).await?;
    boot.puf_start(cx).await;
    let has_crc = kind & KIND == CRC;
    let mut preset = None;
    if has_crc {
        // It waits for the CRC and the preset.
        cx.access(|_, bus| bus.core_reset(CPU0, true));
        let length = boot.crc_check(cx).await?;
        if kind & TZM_PRESET != 0 {
            preset = Some(boot.preset_read(cx, length).await?);
        }
    }
    let is_held = has_crc || update.is_some();
    if is_reset || is_held {
        cx.clocks(1).await;
    }
    cx.access(|_, bus| {
        if is_reset {
            bus.reset_release();
        }
        match preset {
            Some(table) => bus.core_release_with(CPU0, table),
            None if is_held => bus.core_reset(CPU0, false),
            None => {}
        }
    });
    Ok(())
}

impl Boot {
    /// The words of [`pfr::SETTINGS`], which are `None` in an erased page.
    async fn settings_read(&self, cx: &Cx<Boot>) -> Settings {
        let mut settings = [None; pfr::SETTINGS.len()];
        for (word, setting) in settings.iter_mut().zip(pfr::SETTINGS) {
            *word = cx.bus_read(self.pfr + setting.offset, Size::Word).await.ok();
        }
        settings
    }

    /// Copy the scratch page of the CFPA to the page that `update` says.
    async fn cfpa_update(
        &self,
        cx: &Cx<Boot>,
        update: &pfr::Update,
    ) -> Result<(), PeripheralFault> {
        let scratch = self.page_read(cx, pfr::SCRATCH).await?;
        pfr::update_check(&scratch, &self.page_read(cx, update.active).await?)?;
        let target = (self.pfr + update.target) / FLASH_WORD;
        self.controller_write(cx, flash::STARTA, target).await?;
        self.controller_write(cx, flash::STOPA, target).await?;
        self.flash_command(cx, flash::CMD_ERASE_RANGE).await?;
        for (address, words) in (target..).zip(scratch.chunks(4)) {
            self.controller_write(cx, flash::STARTA, address).await?;
            for (register, &word) in (flash::DATAW0..).step_by(4).zip(words) {
                self.controller_write(cx, register, word).await?;
            }
            self.flash_command(cx, flash::CMD_WRITE).await?;
        }
        self.flash_command(cx, flash::CMD_PROGRAM).await?;
        // The program finds the controller as after a reset.
        self.controller_write(cx, flash::EVENT, flash::RST).await
    }

    /// The words of the page at `page` in the protected flash region.
    async fn page_read(&self, cx: &Cx<Boot>, page: u32) -> Result<Vec<u32>, PeripheralFault> {
        let mut words = vec![0; PAGE as usize / 4];
        for (word, addr) in words.iter_mut().zip((self.pfr + page..).step_by(4)) {
            let read = cx.bus_read(addr, Size::Word).await;
            *word = read.map_err(|_| UPDATE_FAILED)?;
        }
        Ok(words)
    }

    /// Have the flash controller do `command`, and wait for it.
    async fn flash_command(&self, cx: &Cx<Boot>, command: u32) -> Result<(), PeripheralFault> {
        self.controller_write(cx, flash::INT_CLR_STATUS, flash::INTERRUPTS).await?;
        self.controller_write(cx, flash::CMD, command).await?;
        loop {
            cx.clocks(1).await;
            let status = cx.bus_read(self.controller + flash::INT_STATUS, Size::Word).await;
            match status {
                Ok(0) => cx.clocks(POLL).await,
                Ok(flash::DONE) => return Ok(()),
                _ => return Err(UPDATE_FAILED),
            }
        }
    }

    async fn controller_write(
        &self,
        cx: &Cx<Boot>,
        register: u32,
        value: u32,
    ) -> Result<(), PeripheralFault> {
        let write = cx.bus_write(self.controller + register, Size::Word, value).await;
        write.map_err(|_| UPDATE_FAILED)
    }

    /// Check the header of the image in flash and the settings. Returns the
    /// type of the image.
    async fn image_check(&self, cx: &Cx<Boot>, settings: Settings) -> Result<u32, PeripheralFault> {
        let mut header = [0; 3];
        for (word, offset) in header.iter_mut().zip([STACK, START, TYPE]) {
            // An erased page is a bus error.
            *word = cx.bus_read(self.flash + offset, Size::Word).await.unwrap_or(u32::MAX);
        }
        check(header, self.trust_zone)?;
        pfr::check(settings)?;
        Ok(header[2])
    }

    /// Start the PUF, if there is a key store for that.
    async fn puf_start(&self, cx: &Cx<Boot>) {
        let store = self.pfr + KEY_STORE;
        // An erased page is a bus error.
        if cx.bus_read(store, Size::Word).await != Ok(KEY_STORE_VALID) {
            return;
        }
        let mut code = vec![0; ACTIVATION_WORDS];
        for (word, addr) in code.iter_mut().zip((store + ACTIVATION_CODE..).step_by(4)) {
            *word = cx.bus_read(addr, Size::Word).await.unwrap_or(0);
        }
        cx.access(|boot, bus| {
            bus.shared_mut::<Shared>().activation_code = Some(code);
            bus.peripheral_signal(boot.puf, Signal { number: 0, data: [0; 2] });
        });
    }

    /// Check the preset of an image of `length` bytes. Returns the vector table
    /// of the code that applies it.
    async fn preset_read(&self, cx: &Cx<Boot>, length: u32) -> Result<u32, PeripheralFault> {
        if !length.is_multiple_of(4) || length < HEADER_END + PRESET_SIZE {
            let what = "an image whose length leaves no place for its TrustZone preset";
            return Err(PeripheralFault::Undefined { what });
        }
        let mut preset = [0; PRESET_WORDS];
        for (word, offset) in preset.iter_mut().zip((length - PRESET_SIZE..).step_by(4)) {
            *word = self.word(cx, offset).await?;
        }
        preset_check(&preset, self.flash)?;
        let what = "an image that presets TrustZone on revision 0A";
        self.preset.ok_or(PeripheralFault::Unmodelled { what })
    }

    /// Check the CRC of the image, and return its length.
    async fn crc_check(&self, cx: &Cx<Boot>) -> Result<u32, PeripheralFault> {
        let length = self.word(cx, LENGTH).await?;
        if length < HEADER_END {
            let what = "an image with a CRC that is shorter than its header";
            return Err(PeripheralFault::Undefined { what });
        }
        if self.word(cx, ADDRESS).await? & !SECURE != self.flash {
            let what = "an image with a CRC that is for another address than that of the flash";
            return Err(PeripheralFault::Undefined { what });
        }
        let mut crc = !0;
        for offset in (0..length).step_by(4).filter(|&offset| offset != CHECKSUM) {
            let bytes = self.word(cx, offset).await?.to_le_bytes();
            let bytes = &bytes[..bytes.len().min((length - offset) as usize)];
            crc = bytes.iter().fold(crc, |crc, &byte| crc32_mpeg2(crc, byte));
            // The bus takes only so many accesses in a cycle.
            if offset % CRC_STEP == 0 {
                cx.clocks(1).await;
            }
        }
        if crc != self.word(cx, CHECKSUM).await? {
            let what = "in-system programming, as the image does not have the CRC of its header";
            return Err(PeripheralFault::Unmodelled { what });
        }
        Ok(length)
    }

    /// The word at `offset` in the image.
    async fn word(&self, cx: &Cx<Boot>, offset: u32) -> Result<u32, PeripheralFault> {
        let what = "an image whose length goes into erased pages or past the flash";
        let word = cx.bus_read(self.flash.wrapping_add(offset), Size::Word).await;
        word.map_err(|_| PeripheralFault::Undefined { what })
    }
}

/// Add `byte` to a CRC-32/MPEG-2: the polynomial 0x04C11DB7 from the highest
/// bit on, which starts from all ones and is not inverted.
fn crc32_mpeg2(crc: u32, byte: u8) -> u32 {
    (0..8).fold(crc ^ u32::from(byte) << 24, |crc, _| {
        crc << 1 ^ if crc >> 31 == 1 { 0x04C1_1DB7 } else { 0 }
    })
}

/// Whether the model applies the preset of an image at `flash`.
fn preset_check(preset: &[u32; PRESET_WORDS], flash: u32) -> Result<(), PeripheralFault> {
    let word = |offset: usize| preset[offset / 4];
    let undefined = |what| Err(PeripheralFault::Undefined { what });
    if word(PRESET_VTOR) & !SECURE != flash {
        return undefined("a TrustZone preset with a vector table other than the image's");
    }
    if PRESET_NOWHERE.iter().any(|&(offset, value)| word(offset) != value) {
        return undefined("a TrustZone preset for registers that the manual does not have");
    }
    if word(PRESET_SETTINGS) & !1 != 0 {
        return undefined("a TrustZone preset with reserved bits of misc_tzm_settings set");
    }
    let control = [word(PRESET_MISC_CTRL_DP), word(PRESET_MISC_CTRL)];
    if control.iter().any(|&control| security::is_write_locked(control)) {
        let what = "a TrustZone preset that locks the secure AHB controller";
        return Err(PeripheralFault::Unmodelled { what });
    }
    let fails = "a TrustZone preset with which the boot ROM cannot run, as it is not Secure \
                 privileged or not executable";
    // "Whole ROM space (0x13000000-0x1301FFFF) must be configured as secure
    // privilege". The presets that SPSDK makes do not without the checking,
    // when the rules have no effect.
    let rules = &preset[PRESET_ROM_RULES / 4..][..4];
    let is_checked = control.iter().any(|&control| security::is_checking(control));
    if is_checked && rules.iter().any(|rule| !rule & 0x3333_3333 != 0) {
        return undefined(fails);
    }
    let regions = &preset[PRESET_MPU_REGIONS / 4..][..16];
    if !mpu_runs(word(PRESET_MPU_CTRL), regions) {
        return undefined(fails);
    }
    Ok(())
}

/// Whether privileged code can run from all of the ROM with these values of
/// MPU_CTRL and of each region's MPU_RBAR and MPU_RLAR (DDI 0553B.z, sections
/// D1.2.168, D1.2.171 and D1.2.173).
fn mpu_runs(control: u32, regions: &[u32]) -> bool {
    let is_on = |bit: u32| control & 1 << bit != 0;
    let (enable, default_map) = (is_on(0), is_on(2));
    !enable
        || ROM.step_by(32).all(|addr| {
            let mut regions = regions.chunks(2).filter(|region| {
                region[1] & 1 != 0 && (region[0] & !31..=region[1] | 31).contains(&addr)
            });
            match (regions.next(), regions.next()) {
                (None, _) => default_map,
                // Two regions at an address are a fault.
                (Some(region), None) => region[0] & 1 == 0,
                _ => false,
            }
        })
}

/// Whether the ROM starts the image whose header this is, on a chip that is
/// built for one with TrustZone enabled or not.
fn check([stack, start, kind]: [u32; 3], trust_zone: bool) -> Result<(), PeripheralFault> {
    let unmodelled = |what| Err(PeripheralFault::Unmodelled { what });
    if [stack, start, kind] == [u32::MAX; 3] {
        return unmodelled("in-system programming, as the flash has no image");
    }
    match kind & KIND {
        PLAIN if kind & TZM_PRESET != 0 => {
            return unmodelled("a plain image that presets TrustZone, as it has no length");
        }
        PLAIN | CRC => {}
        SIGNED => return unmodelled("starting a signed image"),
        _ => return Err(PeripheralFault::Undefined { what: "a reserved image type" }),
    }
    if kind & !(TZM_DISABLED | TZM_PRESET | KIND) != 0 {
        return Err(PeripheralFault::Undefined { what: "an image type with reserved bits set" });
    }
    if kind & TZM_PRESET != 0 && is_trust_zone_disabled(kind) {
        let what = "an image that presets TrustZone and does not use it";
        return Err(PeripheralFault::Undefined { what });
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

    /// UM11126 rev 2.8 table 188: 4 is signed, and bit 13 has the ROM set
    /// TrustZone up by data at the end of the image. Table 177 has 0 for the
    /// length of a plain one.
    #[test]
    fn an_image_that_the_rom_does_more_for_does_not_start() {
        for (kind, what) in [
            (4, "starting a signed image"),
            (0x2000, "a plain image that presets TrustZone, as it has no length"),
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

    /// The check value of CRC-32/MPEG-2, by which its definitions tell it from
    /// others.
    #[test]
    fn the_crc_of_an_image_is_that_of_mpeg_2() {
        assert_eq!(b"123456789".iter().fold(!0, |crc, &byte| crc32_mpeg2(crc, byte)), 0x0376_E6E7);
    }

    /// UM11126 rev 2.8 section 7.5.3.2.1: "In the case, that secure MPU is
    /// used, whole ROM space (0x13000000-0x1301FFFF) must be configured for
    /// code execution."
    #[test]
    fn a_preset_has_to_leave_the_rom_executable() {
        let whole = [0x1300_0000, 0x1301_FFE1];
        let halves = [0x1300_0000, 0x1300_FFE1, 0x1301_0000, 0x1301_FFE1];
        assert!(mpu_runs(0, &[]), "without the MPU");
        assert!(mpu_runs(0b101, &[]), "by PRIVDEFENA");
        assert!(mpu_runs(0b001, &whole));
        assert!(mpu_runs(0b001, &halves));
        assert!(!mpu_runs(0b001, &[]));
        assert!(!mpu_runs(0b001, &halves[..2]), "half of it");
        assert!(!mpu_runs(0b001, &[0x1300_0000, 0x1301_FFE0]), "a region that is off");
        assert!(!mpu_runs(0b101, &[0x1300_0001, 0x1301_FFE1]), "XN");
        assert!(!mpu_runs(0b101, &[whole, [0x1301_0000, 0x1301_FFE1]].concat()), "two regions");
    }
}
