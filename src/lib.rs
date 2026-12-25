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
//! The vendor library is linked only with the `sdk` feature. Without it the crate
//! builds anywhere and [`Board::open`] returns [`Error::BuiltWithoutSdk`].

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
pub use stream::Frame;

/// The applet that must be installed on the board.
pub const APPLET: &str = "Acq_QuadCXP12Area";
