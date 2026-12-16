//! USB at full speed: what hosts, devices and the USB controllers of chips
//! share to take part in its transfers.
//!
//! Written from the USB 2.0 specification of 27 April 2000. Of its three
//! speeds, only full speed, 12 Mb/s, is modelled: low speed and high speed
//! are not. [`packet`] has the packets, from their fields to the J and K
//! states they are sent as.

pub mod packet;
