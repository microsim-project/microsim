//! Models of real parts that sit on a board around a chip, written from
//! their datasheets.
//!
//! A part is held to its datasheet. What firmware does that the datasheet
//! forbids, such as missing a setup time, is a
//! [`Finding`](microsim_core::Finding). What the model does not cover stops
//! the run with a [`Fault`](microsim_core::Fault) that names it. The
//! documentation and tests of each part cite the document they follow.
//!
//! Parts are written as `async` tasks on pins, with
//! [`microsim_logic`]'s [`In`](microsim_logic::In) and
//! [`Out`](microsim_logic::Out). Each family is behind a feature:
//!
//! | Feature  | Parts                        |
//! |----------|------------------------------|
//! | `memory` | [`w25q16jv`]: serial flash   |

#[cfg(feature = "memory")]
pub mod w25q16jv;
