//! What the reads of the memories have in common.

use microsim_core::chip::{Core, Standalone};
use microsim_core::peripheral::Size;
use microsim_core::sim::{Stop, Time};

use crate::benchmark::{Run, Work};

/// The bytes to read, of which the programs have the number too.
pub const LENGTH: usize = 1024;

/// Where a program puts the bytes. One smaller than [`LENGTH`] has the last of
/// them in the end.
#[derive(Clone, Copy)]
pub struct Buffer {
    pub address: u32,
    pub size: usize,
}

/// The first [`LENGTH`] bytes of the memory, not a pattern that repeats after
/// 256 bytes.
pub fn image() -> Vec<u8> {
    (0..LENGTH).map(|n| (n * 7 + n / 256) as u8).collect()
}

/// Runs `mcu` to its program's end, by when `image` is in `buffer`.
pub fn read_run<C: Core + 'static>(mut mcu: Standalone<C>, buffer: Buffer, image: Vec<u8>) -> Run {
    Box::new(move || {
        assert_eq!(mcu.run_until(Time::from_ms(100)), Ok(Stop::Halted));
        let read: Vec<_> = (buffer.address..)
            .take(buffer.size)
            .map(|address| mcu.read(address, Size::Byte).unwrap() as u8)
            .collect();
        let expected = &image[LENGTH - buffer.size..];
        assert!(read == expected, "the bytes in RAM are not those of the memory");
        Work::bytes(LENGTH as u64)
    })
}
