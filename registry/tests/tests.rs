//! The integration tests of `microsim-registry`, as one binary. A file next to
//! this one runs only if it is a module here.

#[cfg(feature = "full")]
mod document;
#[cfg(feature = "full")]
mod part;
#[cfg(feature = "full")]
mod registry;
