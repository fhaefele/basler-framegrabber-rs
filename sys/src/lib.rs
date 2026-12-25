//! C declarations for `fglib5` and `siso_genicam`, generated at build time from the
//! headers of an installed Framegrabber SDK. Empty without the `sdk` feature.
#![cfg(feature = "sdk")]
#![allow(
    non_upper_case_globals,
    non_camel_case_types,
    non_snake_case,
    improper_ctypes
)]
include!(concat!(env!("OUT_DIR"), "/ffi.rs"));
