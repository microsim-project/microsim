//! The registers and the DPSRAM on the bus, the clock, the pull-up and resets.

use super::*;

/// The registers with a reset value, and that.
fn resets(kind: Kind) -> impl Iterator<Item = (&'static Modelled, u32)> {
    let registers = match kind {
        #[cfg(feature = "rp2040")]
        Kind::Rp2040 => RP2040_B2.registers,
        #[cfg(feature = "rp2350")]
        Kind::Rp2350 => RP2350.registers,
    };
    registers.iter().filter_map(|register| Some((register, register.reset?)))
}

/// Tables 419 to 442: every register of the model resets to 0, but NAK_POLL
/// and USBPHY_TRIM. On the RP2350 so do MAIN_CTRL, SIE_CTRL, USB_MUXING and
/// LINESTATE_TUNING, by tables 1307 to 1337 of its datasheet.
fn the_registers_have_their_reset_values(kind: Kind) {
    let mut bench = Bench::new(kind);
    for (register, reset) in resets(kind) {
        assert_eq!(bench.get(register.offset), reset, "{}", register.name);
    }
}

/// Tables 419, 421, 424, 429, 431, 434, 435, 440 and 441 have these bits as RW.
/// The others of those registers are reserved, or for host mode.
fn the_registers_hold_what_is_written(kind: Kind) {
    let mut bench = Bench::new(kind);
    for (offset, bits) in [
        (ADDR_ENDP, 0xF_007F),
        (NAK_POLL, kind.pick(0x3FF_03FF, 0x7FF_03FF)),
        (MAIN_CTRL, kind.pick(3, 7)),
        (SIE_CTRL, kind.pick(0xF804_0000, 0xF80C_8000)),
        (EP_ABORT, 0xFFFF_FFFF),
        (EP_STALL_ARM, 3),
        (USB_MUXING, kind.pick(0xF, 0x8000_000F)),
        (USB_PWR, 0xC),
        (USBPHY_TRIM, 0x1F1F),
        (INTE, kind.pick(0xF_FFFF, 0xFF_FFFF)),
        (INTF, kind.pick(0xF_FFFF, 0xFF_FFFF)),
    ] {
        bench.set(offset, bits);
        assert_eq!(bench.get(offset), bits, "offset {offset:#x}");
        bench.set(offset, 0);
        assert_eq!(bench.get(offset), 0, "offset {offset:#x}");
    }
}

/// Table 424: TRANSCEIVER_PD, bit 18, is RW and resets to 0.
fn the_transceiver_can_be_powered_down(kind: Kind) {
    let mut chip = kind.chip();
    chip.release(USBCTRL);
    chip.write(REGS + SIE_CTRL + SET, Size::Word, 1 << 18).unwrap();
    assert_eq!(chip.read(REGS + SIE_CTRL, Size::Word), Ok(1 << 18 | kind.pick(0, 1 << 15)));
    chip.write(REGS + SIE_CTRL, Size::Word, 0).unwrap();
    assert_eq!(chip.read(REGS + SIE_CTRL, Size::Word), Ok(0));
}

/// The Pico SDK 2.3.1 does this as firmware starts: see the module.
fn the_transceiver_can_be_powered_down_in_reset(kind: Kind) {
    let powered_down = || {
        let mut chip = kind.chip();
        assert_eq!(chip.read(REGS + SIE_CTRL, Size::Word), Ok(kind.pick(0, 1 << 15)));
        chip.write(REGS + SIE_CTRL + SET, Size::Word, 1 << 18).unwrap();
        chip.release(USBCTRL);
        chip
    };
    let error = powered_down().read(REGS + SIE_CTRL, Size::Word).unwrap_err().to_string();
    assert!(error.contains("what SIE_CTRL holds after a write in reset"), "{error}");

    let mut chip = powered_down();
    chip.write(REGS + SIE_CTRL, Size::Word, 0).unwrap();
    assert_eq!(chip.read(REGS + SIE_CTRL, Size::Word), Ok(0));
}

/// Any other write in reset faults, as for the other peripherals.
fn no_other_bit_of_sie_ctrl_can_be_written_in_reset(kind: Kind) {
    let error = kind.chip().write(REGS + SIE_CTRL, Size::Word, 1 << 16).unwrap_err();
    let what = "a write that changes a register while RESETS holds it in reset";
    assert!(error.to_string().contains(what), "{error}");
}

/// The module lists what is not modelled. The bits are those of tables 419,
/// 421, 424 and 435.
fn hubs_and_the_overrides_of_the_phy_are_not_modelled(kind: Kind) {
    let mut bench = Bench::new(kind);
    for (offset, value, what) in [
        (MAIN_CTRL, 1 << 31, "the USB controller with timings for simulation (SIM_TIMING)"),
        (SIE_CTRL, 1, "START_TRANS or STOP_TRANS while the USB controller is a device"),
        (SIE_CTRL, 1 << 3, "a bit of SIE_CTRL for host mode while the USB controller is a device"),
        (SIE_CTRL, 1 << 6, "a low-speed USB device behind a hub (PREAMBLE_EN)"),
        (SIE_CTRL, 1 << 11, "the switch of VBUS by the USB host (VBUS_EN)"),
        (SIE_CTRL, 1 << 12, "remote wakeup (RESUME) on a USB that is not suspended"),
        (SIE_CTRL, 1 << 17, "the weaker pull-up of the USB PHY (RPU_OPT)"),
        (SIE_CTRL, 1 << 26, "the direct drive of the USB pins (DIRECT_EN, DIRECT_DP, DIRECT_DM)"),
        (SIE_CTRL, 1 << 20, "a reserved bit of SIE_CTRL"),
        (ADDR_ENDP1, 1 << 26, "a low-speed USB device behind a hub (INTEP_PREAMBLE)"),
        (USB_PWR, 1, "the overrides in USB_PWR for host mode"),
        (USBPHY_DIRECT_OVERRIDE, 1 << 2, "the direct control of the USB PHY"),
        (USBPHY_DIRECT_OVERRIDE, 1 << 15, "the direct control of the USB PHY"),
    ] {
        let error = bench.refused(offset, value);
        assert!(error.contains(what), "{error}");
    }
    let error = bench.chip.read(REGS + USBPHY_DIRECT, Size::Word).unwrap_err().to_string();
    assert!(error.contains("a read of the USB PHY's pins (USBPHY_DIRECT)"), "{error}");
}

/// Table 436 has USBPHY_DIRECT for use "in conjunction with
/// usbphy_direct_override", whose bits are the "Override enable for each
/// control" (table 437).
fn the_direct_control_of_the_phy_does_nothing_without_an_override(kind: Kind) {
    let mut bench = Bench::ready(kind);
    let [dp, dm] = bench.pads();
    // TX_DP and TX_DP_OE, and DP_PULLUP_EN.
    bench.set(USBPHY_DIRECT, 1 << 10 | 1 << 8 | 1 << 1);
    bench.wait(Time::from_us(1));
    let nets = bench.chip.nets();
    assert_eq!([dp, dm].map(|net| nets.level(net)), [Level::Low; 2]);
    assert_eq!(bench.get(USBPHY_DIRECT_OVERRIDE), 0);
}

/// Embassy's driver for a device, `Driver::new` in `usb.rs` of embassy-rp
/// 0.9.0, writes 0 to the 39 words from ADDR_ENDP to INTS. Table 418 has no
/// register at one of them, 0x88.
fn every_register_up_to_ints_can_be_zeroed(kind: Kind) {
    let mut bench = Bench::new(kind);
    for offset in (0..0x9C).step_by(4) {
        bench.set(offset, 0);
    }
    assert_eq!(bench.get(USBPHY_TRIM), 0);
    bench.set_up();
    let mut bench = bench.attach();
    assert_eq!(bench.get(SIE_STATUS) >> 2 & 3, 1, "the bus is idle, with DP high");
    let error = bench.refused(0x88, 1);
    let what = kind.pick("offset 0x88, where it has no register, is not", "the delays");
    assert!(error.contains(what), "{error}");
}

/// Table 426 has INT_EP_ACTIVE for the host only. Embassy's driver for a device
/// sets all of it, in `start` of embassy-rp 0.9.0, and works on the chip.
fn a_device_ignores_the_interrupt_endpoints_of_the_host(kind: Kind) {
    let mut bench = Bench::ready(kind);
    bench.set(INT_EP_CTRL, 0xFFFE);
    let mut bench = bench.attach();
    assert_eq!(bench.get(INT_EP_CTRL), 0xFFFE);
    bench.wait(Time::from_ms(1));
    assert_eq!(bench.get(SIE_STATUS) >> 2 & 3, 1, "the bus is idle, with DP high");
}

/// Table 438: USBPHY_TRIM is the "pulldown resistor trim control", and only a
/// host has the pull-downs.
fn a_host_with_trimmed_pull_downs_is_not_modelled(kind: Kind) {
    let mut bench = Bench::unplugged(kind);
    bench.set(USB_MUXING, TO_PHY | SOFTCON);
    bench.set(SIE_CTRL, 0);
    bench.set(MAIN_CTRL, HOST_NDEVICE | CONTROLLER_EN);
    bench.set(USBPHY_TRIM, 0x1F1E);
    let error = bench.refused(SIE_CTRL, PULLDOWN_EN);
    let what = "a USB host with other pull-downs than after reset (USBPHY_TRIM)";
    assert!(error.contains(what), "{error}");
    bench.set(USBPHY_TRIM, 0x1F1F);
    bench.set(SIE_CTRL, PULLDOWN_EN);
}

/// Tables 425, 427, 430 and 433 have these registers' bits as WC. The
/// atomic clear clears the bits it names, as the datasheet's example has it
/// (section 4.1.3.2.2).
fn a_1_clears_a_status_bit_and_so_does_the_atomic_clear(kind: Kind) {
    let mut bench = Bench::new(kind);
    for clear in [0, CLEAR] {
        // An idle endpoint is safe at once.
        bench.set(EP_ABORT, 0b1100);
        assert_eq!(bench.get(EP_ABORT_DONE), 0b1100);
        bench.set(EP_ABORT_DONE + clear, 0b0100);
        assert_eq!(bench.get(EP_ABORT_DONE), 0b1000);
        bench.set(EP_ABORT_DONE + clear, 0b1000);
        bench.set(EP_ABORT, 0);
    }
    for register in [SIE_STATUS, BUFF_STATUS, EP_ABORT_DONE, EP_STATUS_STALL_NAK] {
        // An atomic set clears none, as in the timer's INTR on an RP2040 B1. It
        // is a fault on the RP2350, where that is not measured.
        if kind.is_rp2350() {
            assert!(bench.refused(register + SET, 1).contains("an atomic XOR or set"));
            continue;
        }
        let flags = bench.get(register);
        bench.set(register + SET, 0xFFFF_FFFF);
        assert_eq!(bench.get(register), flags);
    }
}

/// Section 4.1.2.7: the DPSRAM "Supports 8/16/32-bit accesses", and has 4096
/// bytes at 0x50100000.
fn the_dpsram_takes_bytes_halfwords_and_words(kind: Kind) {
    let mut bench = Bench::new(kind);
    bench.put(0, 0x4433_2211);
    bench.chip.write(DPSRAM + 1, Size::Byte, 0xAA).unwrap();
    bench.chip.write(DPSRAM + 2, Size::Half, 0xBBCC).unwrap();
    assert_eq!(bench.word(0), 0xBBCC_AA11);
    assert_eq!(bench.chip.read(DPSRAM + 2, Size::Half), Ok(0xBBCC));
    assert_eq!(bench.unload(0, 4), [0x11, 0xAA, 0xCC, 0xBB]);
    bench.put(0xFFC, 7);
    assert_eq!(bench.word(0xFFC), 7);
}

/// Section 4.1.2.7: "The DPSRAM does not support set / clear aliases." There
/// is nothing where they would be.
fn the_dpsram_has_no_aliases(kind: Kind) {
    let mut bench = Bench::new(kind);
    assert!(bench.chip.write(DPSRAM + SET, Size::Word, 1).is_err());
}

/// The DPSRAM is part of the peripheral that RESETS holds in reset (table 203),
/// and not "ready to be accessed" then (table 202).
fn the_dpsram_cannot_be_used_in_reset(kind: Kind) {
    let mut bench = Bench::new(kind);
    bench.chip.hold(USBCTRL);
    let error = bench.chip.read(DPSRAM, Size::Word).unwrap_err().to_string();
    assert!(error.contains("DPSRAM while RESETS holds it in reset"), "{error}");
}

/// Table 424: PULLUP_EN has the "Device: Enable pull up resistor", which is on
/// DP for a full-speed device (USB 2.0 section 7.1.5).
fn the_pull_up_attaches_the_device(kind: Kind) {
    let mut bench = Bench::ready(kind);
    let dp = bench.chip.pad("USB_DP");
    // The host pulls it down.
    assert_eq!(bench.chip.nets().level(dp), Level::Low);
    bench.set(SIE_CTRL + SET, PULLUP_EN);
    bench.wait(Time::from_us(1));
    // J: DP is high.
    assert_eq!(bench.get(SIE_STATUS) >> 2 & 3, 1);
    bench.set(SIE_CTRL + CLEAR, PULLUP_EN);
    bench.wait(Time::from_us(1));
    assert_eq!(bench.chip.nets().level(dp), Level::Low);
}

/// The example of section 4.1.3.2.1 sets all of this up before the pull-up.
/// Without it the datasheet does not say what the device does.
fn a_device_has_to_be_set_up_before_it_attaches(kind: Kind) {
    let on = EP0_INT_1BUF | PULLUP_EN;
    for (offset, value, what) in [
        (MAIN_CTRL, 0, "with the controller disabled (CONTROLLER_EN)"),
        (USB_MUXING, TO_PHY, "with USB_MUXING other than TO_PHY and SOFTCON"),
        (USB_PWR, VBUS_DETECT, "without VBUS_DETECT and its override in USB_PWR"),
    ] {
        let mut bench = Bench::ready(kind);
        bench.set(offset, value);
        let error = bench.refused(SIE_CTRL, on);
        assert!(error.contains(what), "{error}");
        // Nor can it change under an attached device.
        let mut bench = Bench::ready(kind);
        bench.set(SIE_CTRL, on);
        let error = bench.refused(offset, value);
        assert!(error.contains(what), "{error}");
    }
    let error = Bench::ready(kind).refused(SIE_CTRL, on | TRANSCEIVER_PD);
    assert!(error.contains("with its transceiver powered down (TRANSCEIVER_PD)"), "{error}");
}

/// Section 4.1.2.1: "This controller requires clk_usb to be running at 48 MHz."
fn a_device_needs_a_clock_of_48_megahertz(kind: Kind) {
    let clocks = clocks(kind);
    let without = "a USB device attached without a clk_usb of 48 MHz";
    for (register, value) in [(clocks.usb_ctrl, 0), (clocks.usb_div, 2 << clocks.int_shift)] {
        let mut bench = Bench::ready(kind);
        bench.chip.write(register, Size::Word, value).unwrap();
        let error = bench.refused(SIE_CTRL + SET, PULLUP_EN);
        assert!(error.contains(without), "{error}");
        // It is back with the clock.
        let back = if value == 0 { CLK_USB_ON } else { 1 << clocks.int_shift };
        bench.chip.write(register, Size::Word, back).unwrap();
        bench.set(SIE_CTRL + SET, PULLUP_EN);
        let error = bench.chip.write(register, Size::Word, value).unwrap_err().to_string();
        assert!(
            error.contains("a change of clk_usb while the USB controller is on the bus"),
            "{error}"
        );
        bench.set(SIE_CTRL + CLEAR, PULLUP_EN);
        bench.chip.write(register, Size::Word, value).unwrap();
    }
}

/// Section 2.14.2: a peripheral held in reset has its registers as after reset,
/// so the pull-up is off.
fn a_reset_by_resets_detaches_the_device(kind: Kind) {
    let mut bench = Bench::attached(kind);
    let dp = bench.chip.pad("USB_DP");
    bench.put(0x100, 0x1234_5678);
    bench.chip.hold(USBCTRL);
    bench.wait(Time::from_us(1));
    assert_ne!(bench.chip.nets().level(dp), Level::High);
    bench.chip.release(USBCTRL);
    for (register, reset) in resets(kind) {
        assert_eq!(bench.get(register.offset), reset, "{}", register.name);
    }
    // An SRAM has no reset.
    assert_eq!(bench.word(0x100), 0x1234_5678);
    // The clock is free to change.
    bench.chip.write(clocks(kind).usb_ctrl, Size::Word, 0).unwrap();
}

/// Table 81: USBCTRL_IRQ is 5.
fn a_controller_in_reset_requests_no_interrupt(kind: Kind) {
    let mut bench = Bench::unplugged(kind);
    bench.set(INTF, 1);
    assert!(bench.interrupted());
    bench.chip.hold(USBCTRL);
    assert!(!bench.interrupted());
}

/// Section 2.12.5: RUN low resets the chip.
fn a_reset_of_the_chip_detaches_the_device(kind: Kind) {
    let mut bench = Bench::attached(kind);
    let dp = bench.chip.pad("USB_DP");
    bench.chip.reset();
    bench.wait(Time::from_us(1));
    assert_ne!(bench.chip.nets().level(dp), Level::High);
}

/// Tables 439 to 442: INTS is INTR "after masking & forcing". INTR's
/// VBUS_DETECT, bit 11, has its source in SIE_STATUS, bit 0.
fn an_interrupt_can_be_enabled_and_forced(kind: Kind) {
    let mut bench = Bench::new(kind);
    assert!(!bench.interrupted());
    bench.set(USB_PWR, VBUS_DETECT | VBUS_DETECT_OVERRIDE_EN);
    assert_eq!((bench.get(SIE_STATUS), bench.get(INTR), bench.get(INTS)), (1, 1 << 11, 0));
    assert!(!bench.interrupted());
    bench.set(INTE, 1 << 11);
    assert_eq!(bench.get(INTS), 1 << 11);
    assert!(bench.interrupted());
    bench.set(INTE, 0);
    assert!(!bench.interrupted());
    bench.set(INTF, 1 << 3);
    assert_eq!((bench.get(INTR), bench.get(INTS)), (1 << 11, 1 << 3));
    assert!(bench.interrupted());
}

on_both!(
    both: [
        the_registers_have_their_reset_values,
        the_registers_hold_what_is_written,
        the_transceiver_can_be_powered_down,
        the_transceiver_can_be_powered_down_in_reset,
        no_other_bit_of_sie_ctrl_can_be_written_in_reset,
        hubs_and_the_overrides_of_the_phy_are_not_modelled,
        the_direct_control_of_the_phy_does_nothing_without_an_override,
        every_register_up_to_ints_can_be_zeroed,
        a_device_ignores_the_interrupt_endpoints_of_the_host,
        a_host_with_trimmed_pull_downs_is_not_modelled,
        a_1_clears_a_status_bit_and_so_does_the_atomic_clear,
        the_dpsram_takes_bytes_halfwords_and_words,
        the_dpsram_has_no_aliases,
        the_dpsram_cannot_be_used_in_reset,
        the_pull_up_attaches_the_device,
        a_device_has_to_be_set_up_before_it_attaches,
        a_device_needs_a_clock_of_48_megahertz,
        a_reset_by_resets_detaches_the_device,
        a_controller_in_reset_requests_no_interrupt,
        a_reset_of_the_chip_detaches_the_device,
        an_interrupt_can_be_enabled_and_forced,
    ],
    rp2040: [],
    rp2350: [],
);
