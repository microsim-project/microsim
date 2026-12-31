//! The integration tests of `microsim-arm`, as one binary. A file next to this
//! one runs only if it is a module here.

#[cfg(all(feature = "armv6m", feature = "armv7m", feature = "armv8m"))]
mod c_programs;
#[cfg(all(feature = "armv6m", feature = "armv7m", feature = "armv8m"))]
mod unicorn_diff;
