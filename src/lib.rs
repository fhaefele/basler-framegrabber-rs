//! Exclusive access to an imaWorx CXP-12 Quad board with the area scan applet.
//!
//! [`Board::open`] finds the board and connects its cameras. [`Board::open_parallel`]
//! can overlap two camera connections. For just their identities,
//! use [`Board::scan`] in a separate process. [`Board::write`] and
//! [`Board::read`] reach the settings listed in [`parameter`], [`Board::start`] begins
//! acquisition on one DMA channel and [`Board::wait_image`] lends the next image from the
//! memory that the board wrote it to. Receive the images of all cameras before copying
//! one, because a copy delays whatever comes after it.
//!
//! Keep triggers stopped until every channel has started. A frame number is local to
//! one acquisition of one channel, and a timestamp describes a transfer. Neither proves
//! that images were exposed together. [`Frame::session`] tells whether two channels were
//! started together, so that their numbers can be compared. [`Board::lost`] counts the
//! images that arrived while every buffer was occupied, and [`Frame::missing_before`] also
//! those that were refused with an error.
//!
//! Except for [`Board::close`], all methods take `&self`, so threads can share a board.
//! Camera settings and writes wait for each other per channel. Writes to the same front
//! output wait for each other across all channels. The two outputs have separate locks.
//! Applet readings such as counters and front inputs never wait, and waiting for an image
//! blocks no other call.
//!
//! # Processes
//!
//! The vendor's library and driver set limits that this crate cannot remove:
//!
//! - A process can open the board once. A second opening crashed inside the vendor's
//!   library, so [`Board::open`], [`Board::open_parallel`] and [`Board::scan`] share this limit. Every recovery
//!   needs a new process.
//! - If DMA cannot be stopped, its buffers and the board stay allocated until the process
//!   ends, so end it then. Until that, only what makes the outputs safe is possible:
//!   stopping generators, setting the front outputs to ground, and readings. All else is
//!   refused with [`Error::BoardUnusable`].
//! - If a camera does not confirm its stop, it may still send, so the buffers of its channel
//!   are kept and [`Board::close`] leaves the board open. The same goes for a camera that
//!   does not disconnect and a callback that cannot be removed. End the process then as well.
//! - If the last process that has the device `/dev/menable0` open dies during a transfer,
//!   driver 5.6.0 frees the image memory before it stops the transfer, so the board can
//!   write into memory that belongs to something else. This was found by reading the
//!   driver. Run this crate in a helper process and keep the device open in another
//!   one, without using it, from before the helper starts until about a second after it
//!   has ended.
//! - A trigger generator keeps running after its process was killed, and the front outputs
//!   keep their signal, until a process opens the board again. Opening stops the generators
//!   at once. It also connects both outputs to a stopped generator, whose level is probably
//!   high, until [`Board::open`] sets them to ground directly afterwards.
//!
//! An expiring `FG_TIMEOUT` can hang the whole machine with driver 5.6.0. This crate turns
//! it off before every start and refuses to start if it stays on. No other value can be
//! set, and applet configuration files, which could contain one, cannot be loaded.
//! [`Board::wait_image`] and [`Board::wait_image_with_cadence`] check their deadlines in
//! software. A start or stop of the same channel can delay the end of either wait.
//!
//! # Supported hardware
//!
//! - One imaWorx CXP-12 Quad per computer with the applet [`APPLET`]
//! - Up to four CoaXPress cameras in Mono8, Mono10 or Mono12
//! - Linux on x86-64 with Framegrabber SDK 5.11.10 or later and its driver
//!
//! [`Board::open`] refuses other boards, applets and SDK versions.
//!
//! # Build
//!
//! The crate and its tests need neither the SDK nor a board. Without the feature `sdk`,
//! [`Board::open`] returns [`Error::BuiltWithoutSdk`].
//!
//! The feature `sdk` links the vendor's libraries. It needs the installed SDK, libclang
//! and a C compiler, because the build generates the declarations from the installed
//! headers.
//!
//! ```sh
//! export BASLER_FG_SDK_DIR=/opt/Basler/FramegrabberSDK5.11.10.81396
//! export LD_LIBRARY_PATH=$BASLER_FG_SDK_DIR/lib64:$BASLER_FG_SDK_DIR/bin/impl
//! cargo build --features sdk
//! ```
//!
//! If the build cannot find `stddef.h`, pass its directory in `BINDGEN_EXTRA_CLANG_ARGS`.
//!
//! The SDK belongs to Basler and has its own license. Do not publish its headers or the
//! declarations generated from them.
//!
//! # Examples
//!
//! All need the board to themselves. `inspect` prints settings, their ranges and all
//! counters. The only thing it writes is which error counter of a camera is read. It tries to
//! set that back, and prints an error if this fails. But opening the board stops the
//! generators, resets the applet, sets both front outputs to ground and turns off the second
//! trigger packet for each camera, see [`parameter::LINK_TRIGGER_1_SOURCE`].
//!
//! ```sh
//! cargo run --features sdk --example inspect
//! ```
//!
//! `capture` tests waiting, borrowing, an overflow, stopping and starting again with two
//! cameras and the internal generator. It sets the cameras to the size, format, exposure time
//! in microseconds and rate in hertz from its arguments. The last argument is the number of
//! images.
//!
//! ```sh
//! cargo run --release --features sdk --example capture -- SERIAL_1 SERIAL_2 2448 2048 Mono8 4000 60 600
//! ```
//!
//! `patterns` compares the pixels of the cameras' test patterns in all formats. With `fixed`
//! it checks their values, with `moving` that an image stays unchanged while it is held.
//!
//! ```sh
//! cargo run --release --features sdk --example patterns -- SERIAL_1 SERIAL_2 2448 2048 fixed
//! ```

// The examples use the crate by its name.
#[cfg(test)]
extern crate self as basler_framegrabber;

mod board;
mod controls;
mod counter;
mod driver;
mod error;
mod events;
#[cfg(test)]
mod example_tests;
mod link_errors;
mod memory;
pub mod parameter;
#[cfg(test)]
mod steps;
mod stream;
#[path = "../sys/src/version.rs"]
mod version;

pub use version::supports_sdk;

pub use board::{Board, Camera};
pub use counter::{Count, Counter, CounterWidth};
pub use error::{
    Error, Fault, Library, OpenFailure, Operation, OutputState, Refused, Result, Value,
};
pub use link_errors::{LinkErrorCount, LinkErrorDifference, LinkErrorRise, LinkErrors};
pub use parameter::{Limits, Parameter};
pub use stream::{Frame, Image, ImageLayout, Wait};

/// The applet that must be installed on the board.
pub const APPLET: &str = "Acq_QuadCXP12Area";
