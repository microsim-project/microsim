//! The ESP32-C3's description against Espressif's SVD, the witness, and against
//! the technical reference manual, v1.4, which decides where they differ.

use microsim_desc::{Chip, Reset};
use microsim_esp::esp32c3::device;
use microsim_svd::Device;

/// Espressif's SVD of the ESP32-C3, which `ESP32C3_SVD` names.
fn svd() -> Device {
    let path = std::env::var_os("ESP32C3_SVD").expect("ESP32C3_SVD names esp32c3.svd");
    let xml = std::fs::read_to_string(path).unwrap();
    microsim_svd::parse(&xml).unwrap()
}

/// Every way the description and the SVD differ, one line each.
fn differences(chip: &Chip, svd: &Device) -> Vec<String> {
    let mut differences = Vec::new();
    for theirs in &svd.peripherals {
        if !chip.peripherals.iter().any(|ours| ours.name == theirs.name) {
            differences.push(format!("{}: only in the SVD", theirs.name));
        }
    }
    for ours in &chip.peripherals {
        let name = &ours.name;
        let Some(theirs) = svd.peripheral(name) else {
            differences.push(format!("{name}: not in the SVD"));
            continue;
        };
        if ours.base != Some(theirs.base_address) {
            let (ours, theirs) = (ours.base, theirs.base_address);
            differences.push(format!("{name}: base {ours:X?}, SVD {theirs:#X}"));
        }
        let our_lines: Vec<_> = ours.interrupts.iter().map(|line| line.number).collect();
        let their_lines: Vec<_> = theirs.interrupts.iter().map(|line| line.value).collect();
        if our_lines != their_lines {
            differences.push(format!("{name}: interrupts {our_lines:?}, SVD {their_lines:?}"));
        }
        for register in &ours.registers {
            let offset = register.address - theirs.base_address;
            let Some(their) = theirs.registers.iter().find(|their| their.offset == offset) else {
                differences.push(format!("{name}.{}: not in the SVD", register.name));
                continue;
            };
            let their_name = their.name.replace('.', "_");
            if their_name != register.name {
                differences.push(format!("{name}.{}: SVD {their_name}", register.name));
            }
            let reset = Reset { value: their.reset_value, defined: their.reset_mask };
            if (register.reset, register.size) != (reset, their.size) {
                differences.push(format!(
                    "{name}.{}: {:X?} of {} bits, SVD {reset:X?} of {}",
                    register.name, register.reset, register.size, their.size
                ));
            }
        }
        for their in &theirs.registers {
            if !ours.registers.iter().any(|r| r.address - theirs.base_address == their.offset) {
                differences.push(format!("{name}: SVD has {}", their.name.replace('.', "_")));
            }
        }
    }
    differences
}

/// Where the manual decides against the SVD.
fn known_differences() -> Vec<String> {
    let mut known: Vec<String> = [
        // ESP-IDF's headers have it.
        "ANA_I2C: not in the SVD",
        "FE: not in the SVD",
        "FE2: not in the SVD",
        "NRX: not in the SVD",
        // No chapter or table of the manual has a second UHCI.
        "UHCI1: only in the SVD",
        // Table 8.3-1 has no source 17. Section 5.14 ends at pin 21, and has no
        // registers of an SDIO or for the non-maskable interrupt.
        "GPIO: interrupts [16], SVD [16, 17]",
        "GPIO.DATE: SVD REG_DATE",
        "GPIO: SVD has SDIO_SELECT",
        "GPIO: SVD has PCPU_NMI_INT",
        "GPIO: SVD has CPUSDIO_INT",
        "GPIO: SVD has PIN22",
        "GPIO: SVD has PIN23",
        "GPIO: SVD has PIN24",
        "GPIO: SVD has PIN25",
        "GPIO: SVD has FUNC22_OUT_SEL_CFG",
        "GPIO: SVD has FUNC23_OUT_SEL_CFG",
        "GPIO: SVD has FUNC24_OUT_SEL_CFG",
        "GPIO: SVD has FUNC25_OUT_SEL_CFG",
        // The SVD gives the matrix the sources that are of no peripheral of it.
        "INTERRUPT_CORE0: interrupts [], SVD [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 12, 13, 36, 41, \
         42, 50, 51, 52, 53, 56, 57, 58, 59, 60, 61]",
        // Section 8.4 has these names, and no priority of an interrupt 0.
        "INTERRUPT_CORE0.I2S_INT_MAP: SVD I2S1_INT_MAP",
        "INTERRUPT_CORE0.TWAI_INT_MAP: SVD CAN_INT_MAP",
        "INTERRUPT_CORE0.INTR_STATUS_0: SVD INTR_STATUS_REG_0",
        "INTERRUPT_CORE0.INTR_STATUS_1: SVD INTR_STATUS_REG_1",
        "INTERRUPT_CORE0.INTERRUPT_DATE: SVD INTERRUPT_REG_DATE",
        "INTERRUPT_CORE0: SVD has CPU_INT_PRI_0",
        // The manual's name is without the prefix of the peripheral.
        "SYSTEM.DATE: SVD SYSTEM_REG_DATE",
        // Sections 17.5, 21.5 and 34.5 have these names.
        "APB_SARADC.1_DATA_STATUS: SVD SAR1DATA_STATUS",
        "APB_SARADC.2_DATA_STATUS: SVD SAR2DATA_STATUS",
        "APB_SARADC.APB_ADC_ARB_CTRL: SVD ARB_CTRL",
        "APB_SARADC.APB_ADC_CLKM_CONF: SVD CLKM_CONF",
        "APB_SARADC.APB_CTRL_DATE: SVD CTRL_DATE",
        "APB_SARADC.APB_TSENS_CTRL2: SVD TSENS_CTRL2",
        "ASSIST_DEBUG.CORE_0_DEBUG_MODE: SVD C0RE_0_DEBUG_MODE",
        "ASSIST_DEBUG.CORE_0_LASTPC_BEFORE_EXCEPTION: SVD C0RE_0_LASTPC_BEFORE_EXCEPTION",
        "ASSIST_DEBUG.LOG_MEM_CURRENT_ADDR: SVD LOG_MEM_WRITING_ADDR",
        "SHA.H_0: SVD H_MEM0",
        "SHA.H_1: SVD H_MEM1",
        "SHA.H_2: SVD H_MEM2",
        "SHA.H_3: SVD H_MEM3",
        "SHA.H_4: SVD H_MEM4",
        "SHA.H_5: SVD H_MEM5",
        "SHA.H_6: SVD H_MEM6",
        "SHA.H_7: SVD H_MEM7",
        "SHA.INT_CLEAR: SVD CLEAR_IRQ",
        "SHA.INT_ENA: SVD IRQ_ENA",
        "SHA.M_0: SVD M_MEM0",
        "SHA.M_10: SVD M_MEM10",
        "SHA.M_11: SVD M_MEM11",
        "SHA.M_12: SVD M_MEM12",
        "SHA.M_13: SVD M_MEM13",
        "SHA.M_14: SVD M_MEM14",
        "SHA.M_15: SVD M_MEM15",
        "SHA.M_1: SVD M_MEM1",
        "SHA.M_2: SVD M_MEM2",
        "SHA.M_3: SVD M_MEM3",
        "SHA.M_4: SVD M_MEM4",
        "SHA.M_5: SVD M_MEM5",
        "SHA.M_6: SVD M_MEM6",
        "SHA.M_7: SVD M_MEM7",
        "SHA.M_8: SVD M_MEM8",
        "SHA.M_9: SVD M_MEM9",
        // Section 21.5 has this value.
        "SHA.DATE: Reset { value: 20190402, defined: FFFFFFFF } of 32 bits, SVD Reset { value: 20200616, defined: FFFFFFFF } of 32",
    ]
    .map(String::from)
    .into();
    known.extend(pin_differences());
    known
}

/// Table 5.12-1 has a reset value for each pin, and the SVD the one of register
/// 5.21 for all.
fn pin_differences() -> Vec<String> {
    let pins = [
        (0x800, &[0, 1, 11][..]),
        (0xA00, &[2, 3, 4, 5, 7, 8, 10]),
        (0xC00, &[18, 19]),
        (0x900, &[21]),
    ];
    let of = |(value, pins): (u32, &'static [u32])| {
        let [ours, theirs] = [value, 0xB00].map(|value| Reset { value, defined: u32::MAX });
        pins.iter().map(move |pin| {
            format!("IO_MUX.GPIO{pin}: {ours:X?} of 32 bits, SVD {theirs:X?} of 32")
        })
    };
    pins.into_iter().flat_map(of).collect()
}

#[test]
#[ignore = "needs Espressif's SVD, named by ESP32C3_SVD"]
fn the_esp32c3_matches_espressifs_svd_but_for_known_differences() {
    let mut found = differences(device(), &svd());
    let mut expected = known_differences();
    found.sort();
    expected.sort();
    assert_eq!(found, expected);
}

/// The CPU's reset vector is in no document: the chip file says where it is
/// from. The registers of a peripheral without a model are the SVD's, and so
/// are those of SPI0, SPI1, EXTMEM and APB_CTRL, of which the manual has no
/// chapter. Those of the radio are ESP-IDF's.
#[test]
fn only_the_core_and_the_peripherals_without_a_model_are_unchecked() {
    let unchecked = device().unchecked();
    for name in [
        "EFUSE",
        "GPIO",
        "IO_MUX",
        "INTERRUPT_CORE0",
        "SYSTEM",
        "RTC_CNTL",
        "SYSTIMER",
        "TIMG0",
        "TIMG1",
        "UART0",
        "UART1",
        "USB_DEVICE",
        "SHA",
        "SENSITIVE",
        "ASSIST_DEBUG",
        "APB_SARADC",
        "RNG",
    ] {
        assert!(!unchecked.contains(&format!("peripheral {name}")), "{name}");
    }
    // The registers that only the SVD or ESP-IDF has, or of which the TRM has
    // another value.
    let undocumented = [
        "register ANA_I2C.",
        "register EFUSE.DATE",
        "register SYSTEM.COMB_PVT_",
        "register SYSTEM.MEM_PD_MASK",
        "register SYSTEM.BT_LPCK_DIV_INT",
        "register SYSTEM.EDMA_CTRL",
        "register SYSTEM.REDUNDANT_ECO_CTRL",
        "register SYSTEM.MEM_PVT",
        "register RTC_CNTL.TIMER3",
        "register RTC_CNTL.TIMER4",
        "register RTC_CNTL.TIMER6",
        "register RTC_CNTL.CPU_PERIOD_CONF",
        "register RTC_CNTL.SDIO_CONF",
        "register RTC_CNTL.BIAS_CONF",
        "register RTC_CNTL.DIAG0",
        "register RTC_CNTL.ULP_CP_TIMER_1",
        "register RTC_CNTL.FIB_SEL",
        "register RTC_CNTL.DBG_",
        "register RTC_CNTL.PG_CTRL",
        "register RTC_CNTL.DATE",
        "register ASSIST_DEBUG.CORE_0_IRAM0_EXCEPTION_MONITOR_",
        "register ASSIST_DEBUG.CORE_0_DRAM0_EXCEPTION_MONITOR_",
        "register ASSIST_DEBUG.CORE_X_IRAM0_DRAM0_EXCEPTION_MONITOR_",
        "register SENSITIVE.",
        "register SHA.T_",
        "register APB_SARADC.FSM_WAIT",
        "register APB_SARADC.SAR1_STATUS",
        "register APB_SARADC.SAR2_STATUS",
        "register APB_SARADC.APB_TSENS_CTRL2",
    ];
    let is_known = |name: &String| {
        name.starts_with("peripheral ") || undocumented.iter().any(|known| name.starts_with(known))
    };
    let others: Vec<_> = unchecked.iter().filter(|name| !is_known(name)).collect();
    assert_eq!(others, ["core"]);
}
