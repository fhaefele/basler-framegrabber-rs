//! Exclusive access to an imaWorx CXP-12 Quad board with the area scan applet.
//!
//! [`Board::open`] finds the board and its cameras. [`Board::write`] and
//! [`Board::read`] reach the settings listed in [`parameter`], [`Board::start`] begins
//! acquisition on one DMA channel and [`Board::try_copy`] copies the next image into
//! memory of the caller. No DMA address leaves this crate.
//!
//! Keep triggers stopped until every channel has started. A frame number is local to
//! one acquisition of one channel, and a timestamp describes a transfer. Neither proves
//! that images were exposed together.
//!
//! All methods take `&self`, so threads can share a board. Camera settings and writes
//! wait for each other per channel, and writes to a front output only for each other.
//! Applet readings such as counters and front inputs never wait.
//!
//! # Supported hardware
//!
//! - One imaWorx CXP-12 Quad per computer with the applet [`APPLET`]
//! - Up to four CoaXPress cameras in Mono8, Mono10 or Mono12
//! - Linux on x86-64 with Framegrabber SDK 5.11 and its driver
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
//! export BASLER_FG_SDK_DIR=/opt/Basler/FramegrabberSDK5.11.5.78961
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
//! Both need the board to themselves. `inspect` prints settings, their ranges and all
//! counters, and changes nothing.
//!
//! ```sh
//! cargo run --features sdk --example inspect
//! ```
//!
//! `capture` records 120 frames at 60 Hz from two cameras with the internal generator. It
//! overwrites trigger settings and sets both front outputs to ground. The cameras must
//! already use the trigger source `CxpTrigger0` and the selector `FrameStart`. With
//! `STALL_TEST=1` it then overflows the buffers of one camera on purpose.
//!
//! ```sh
//! cargo run --features sdk --example capture -- SERIAL_1 SERIAL_2
//! ```

mod board;
mod controls;
mod counter;
mod driver;
mod error;
mod events;
pub mod parameter;
mod stream;

pub use board::{Board, Camera};
pub use counter::{Count, Counter, CounterWidth};
pub use error::{Error, Fault, Library, Operation, Result, Value};
pub use parameter::{Limits, Parameter};
pub use stream::{Frame, Image, Wait};

/// The applet that must be installed on the board.
pub const APPLET: &str = "Acq_QuadCXP12Area";
