//! Helpers for the crate's tests.

use microsim_core::{Component, ComponentFault, Fault};

use crate::stm32c031::PART;

/// U1, the STM32C031 that `Standalone::new` builds for a test.
pub(crate) fn u1() -> Component {
    Component { reference: "U1".into(), value: Some(PART.into()) }
}

/// The fault `fault` in U1, the STM32C031 under test.
pub(crate) fn in_u1(fault: ComponentFault) -> Fault {
    Fault::Component { component: u1(), fault }
}
