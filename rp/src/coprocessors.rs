//! The coprocessors of the RP2350's Cortex-M33s: section 3.6 of its datasheet.
#![cfg_attr(not(test), expect(dead_code, reason = "the chip has no Cortex-M33 yet"))]

mod dcp;
mod gpioc;
mod rcp;

use dcp::Dcp;
use gpioc::Gpioc;
use microsim_arm::v8m::{Coprocessor, Port};
use rcp::Rcp;

/// Those of core 0, as they are after reset.
pub(crate) fn ports() -> Vec<Port> {
    let port = |number, secure_only, coprocessor: Box<dyn Coprocessor>| Port {
        number,
        secure_only,
        coprocessor,
    };
    let [dcp, non_secure_dcp] = Dcp::pair();
    vec![
        port(0, false, Box::new(Gpioc)),
        port(4, false, Box::new(dcp)),
        // "Accessible only from Secure code" (section 3.6.2).
        port(5, true, Box::new(non_secure_dcp)),
        port(7, false, Box::<Rcp>::default()),
    ]
}

#[cfg(test)]
mod tests {
    use super::ports;

    /// RP2350 datasheet f6dffdf503a8, sections 3.6.1 to 3.6.3: the GPIOC is
    /// coprocessor 0, the DCP 4 and 5, of which 5 "is accessible only from
    /// Secure code", and the RCP 7.
    #[test]
    fn each_coprocessor_has_its_number() {
        let ports = ports().into_iter().map(|port| (port.number, port.secure_only));
        assert!(ports.eq([(0, false), (4, false), (5, true), (7, false)]));
    }
}
