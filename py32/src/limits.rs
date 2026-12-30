//! The bounds of a chip's times, as its description gives them: what firmware
//! has to allow for on every chip, where a chip's own value is what it does.

pub(crate) use microsim_stm32::limits::{StartUp, Started, least, longest};
