//! Logic chips: the 74-series and 4000-series.
//!
//! Each is written from its datasheet, which its documentation and tests
//! cite. Parts of the 74HC family are named `hc`, of the 74HCS family
//! `hcs`, of the 74HCT family `hct`, of the 74LS family `ls`.
//!
//! | Kind            | Chips                                                       |
//! |-----------------|-------------------------------------------------------------|
//! | Gates           | [`hc00`], [`hc04`], [`hc08`], [`hc10`], [`hc32`], [`hc86`], |
//! |                 | [`hct04`],                                                  |
//! |                 | [`ls00`], [`ls02`], [`ls04`], [`ls08`], [`ls32`], [`ls86`]  |
//! | Flip-flops      | [`hc74`], [`ls76`] and [`ls107`], J-K, [`ls273`]            |
//! | Registers       | [`hct574`], [`ls173`], 3-state                              |
//! | Latches         | [`hc573`]                                                   |
//! | Decoders        | [`hc138`], [`hc154`], [`hcs138`], [`hct138`], [`hct139`],   |
//! |                 | [`ls138`], [`ls139`]                                        |
//! | Data selectors  | [`hc153`], [`hct151`], [`ls157`]                            |
//! | Adders          | [`hc283`], [`ls283`]                                        |
//! | Buffers         | [`hc244`], [`hc540`], inverting                             |
//! | Transceivers    | [`hc245`], [`ls245`]                                        |
//! | Shift registers | [`hc165`], parallel in, [`hc595`], parallel out             |
//! | Counters        | [`cd4017`], decade, [`hc161`], [`hct161`], [`ls161`],       |
//! |                 | binary, [`ls593`], with an input register                   |

mod adder;
pub mod cd4017;
mod counter;
mod gates;
pub mod hc00;
pub mod hc04;
pub mod hc08;
pub mod hc10;
pub mod hc138;
pub mod hc153;
pub mod hc154;
pub mod hc161;
pub mod hc165;
pub mod hc244;
pub mod hc245;
pub mod hc283;
pub mod hc32;
pub mod hc540;
pub mod hc573;
pub mod hc595;
pub mod hc74;
pub mod hc86;
pub mod hcs138;
pub mod hct04;
pub mod hct138;
pub mod hct139;
pub mod hct151;
pub mod hct161;
pub mod hct574;
mod jk;
pub mod ls00;
pub mod ls02;
pub mod ls04;
pub mod ls08;
pub mod ls107;
pub mod ls138;
pub mod ls139;
pub mod ls157;
pub mod ls161;
pub mod ls173;
pub mod ls245;
pub mod ls273;
pub mod ls283;
pub mod ls32;
pub mod ls593;
pub mod ls76;
pub mod ls86;
mod outputs;
mod supply;
