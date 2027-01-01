//! USB0 as a master that the secure AHB controller checks: section 46.4.

use super::*;

const SECURITY: u32 = 0x400A_C000;
const RAM0_SLAVE_RULE: u32 = SECURITY + 0x50;
const VIO_ADDR2: u32 = SECURITY + 0xE08;
const VIO_MISC_INFO2: u32 = SECURITY + 0xE88;
const SEC_LEVEL: u32 = SECURITY + 0xFD0;
const ANTI_POL: u32 = SECURITY + 0xFD4;
const MISC_CTRL_DP: u32 = SECURITY + 0xFF8;
const MISC_CTRL: u32 = SECURITY + 0xFFC;

/// Tables 945 and 927: USB0 has the level of USBFSD and is the master 4. What
/// it does when it cannot read its endpoint list is not in the manual.
#[test]
fn usb0_has_the_level_that_it_is_given() {
    for (level, rule) in [(0, 0), (0, 2), (1, 2)] {
        let mut b = Usb::attached();
        b.write(SECURITY + 0x10, 2);
        b.write(RAM0_SLAVE_RULE, rule);
        b.write(SEC_LEVEL, 2 << 30 | level << 8);
        b.write(ANTI_POL, 2 << 30 | 0x3FFF_FFFF & !(level << 8));
        b.write(MISC_CTRL, 0xAAA6);
        b.write(MISC_CTRL_DP, 0xAAA6);
        b.write(word_of(2, 0), entry(ACTIVE, 64, BUFFER));
        let result = b.try_out(&mut Endpoint::new(0, 1), &[1; 4]);
        if rule == 0 {
            result.unwrap().unwrap();
            assert_eq!(b.ram(BUFFER, 4), [1; 4]);
            continue;
        }
        let fault = result.unwrap_err().to_string();
        assert!(fault.contains("USB0: an endpoint list or a buffer"), "{fault}");
        assert_eq!(b.read(VIO_ADDR2), word_of(2, 0));
        assert_eq!(b.read(VIO_MISC_INFO2), 4 << 8 | (level ^ 3) << 6 | level << 4 | 0b10);
    }
}

/// Table 945 has no level for USB1, whose memory takes its accesses whatever
/// their rules.
#[test]
fn usb1_is_not_checked() {
    let mut b = Usb::high_attached();
    b.write(SECURITY + 0x10, 2);
    b.write(SECURITY + 0x160, 3);
    b.write(MISC_CTRL, 0xAAA6);
    b.write(MISC_CTRL_DP, 0xAAA6);
    b.setup();
}
