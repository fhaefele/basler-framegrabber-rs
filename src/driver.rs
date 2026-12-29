//! The boundary to the vendor library.
//!
//! Each [`Driver`] method performs one SDK operation and adds nothing but the vendor's
//! text to a failure, so every decision stays on the tested side.
//!
//! Methods take `&self` because the vendor states that the API may be used from several
//! threads as long as no two of them control the same feature or DMA channel.
//! [`Board`](crate::Board) keeps that rule. Settings of a camera or an applet channel are
//! written under the lock of that channel, and its images are handled under a second one.
//! The trigger state of each channel and the front outputs, which belong to the whole
//! board, have their own.

use crate::Counter;
use crate::error::{Error, Fault};
use crate::parameter::{
    AreaTriggerMode, BitAlignment, BufferFormat, FrontOutput, LinkFormat, LinkTrigger1Source,
    LinkTriggerSource, OverflowEvents, StatisticsSource, TriggerState,
};
use std::ffi::c_void;
use std::ptr::NonNull;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Condvar, Mutex, MutexGuard, PoisonError};

#[cfg(feature = "sdk")]
mod sdk;
#[cfg(test)]
pub(crate) mod simulated;

pub type Call<T> = Result<T, Fault>;

/// The vendor's value of `FG_TIMEOUT` for a transfer that waits forever for an image.
///
/// With any other value the kernel driver 5.6.0 can hang the whole machine: a timer that
/// runs in a hard interrupt takes a lock that the interrupted processor may hold.
pub const NO_TIMEOUT: i32 = 2_147_483_646;
/// The vendor's code for a stop of DMA that does not run.
pub const TRANSFER_NOT_ACTIVE: i32 = -3010;

/// The driver for the installed SDK.
#[cfg(feature = "sdk")]
pub fn installed() -> crate::Result<std::sync::Arc<dyn Driver>> {
    Ok(std::sync::Arc::new(sdk::Sdk))
}
#[cfg(not(feature = "sdk"))]
pub fn installed() -> crate::Result<std::sync::Arc<dyn Driver>> {
    Err(crate::Error::BuiltWithoutSdk)
}

macro_rules! handles {
    ($($(#[$doc:meta])* $name:ident,)*) => {$(
        $(#[$doc])*
        #[derive(Debug)]
        pub struct $name(
            // Only the vendor's driver looks at every address.
            #[cfg_attr(not(feature = "sdk"), allow(dead_code))] NonNull<c_void>,
        );
        // SAFETY: Nothing behind a handle is tied to the thread that created it. The vendor
        // states that all functions of both libraries may be called from any thread.
        unsafe impl Send for $name {}
        // SAFETY: A shared handle only allows calls to the vendor, whose functions may run
        // at the same time. The vendor's one condition is that no two threads control the
        // same feature or DMA channel, and `Board` meets it for all state behind a handle:
        // - Applet registers of a channel, its event callback, and the settings and
        //   acquisition of its camera change only under that channel's `control` lock,
        //   except for its trigger state.
        // - The trigger state of a channel changes only under the lock of its generator. It
        //   can change while another thread starts or stops acquisition on that channel.
        //   The vendor's text does not say whether both count as controlling the channel.
        //   We assume that they do not, because the trigger state is a register of its own
        //   that DMA does not use.
        // - The text cache of a camera, whose pointers the next call may invalidate, is
        //   used and copied under the same lock.
        // - Each front output is a separate applet feature. Its register changes only
        //   under its own lock in `not_grounded`, whichever channel is used.
        // - DMA and the state of its ring are used only under the channel's `stream` lock.
        // - The memory of a taken image is only read, by any thread. The driver writes to
        //   it only after it was returned, and `Board` neither starts DMA again nor frees
        //   it while an image is held.
        // - Applet registers, counters and the clock are read without a lock. A read
        //   controls nothing, and returns the value from before or after a write that
        //   happens at the same time.
        // - Opening, scanning and freeing have exclusive access to the board. Only
        //   logical connections may overlap, on distinct camera handles, serials,
        //   ports and DMA channels, without other calls on the board.
        // The vendor's event thread touches only the static `EventCounts`, no handle.
        unsafe impl Sync for $name {}
        #[cfg(any(feature = "sdk", test))]
        impl $name {
            fn new(address: NonNull<c_void>) -> Self {
                Self(address)
            }
        }
    )*};
}
handles! {
    /// The initialized board with its applet.
    Grabber,
    /// Access to the cameras of a board.
    CameraControl,
    /// One discovered camera. Valid as long as its [`CameraControl`].
    CameraHandle,
    /// A ring of DMA buffers. The driver writes into it while DMA runs.
    Buffers,
}

impl CameraHandle {
    pub(crate) fn same_as(&self, other: &Self) -> bool {
        self.0 == other.0
    }
}

/// Applet parameters.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Applet {
    TriggerState,
    AreaTriggerMode,
    TriggerOutputFrequency,
    PulseGeneratorWidth,
    LinkTriggerSource,
    LinkTrigger1Source,
    StatisticsSource,
    OverflowEvents,
    FrontOutput0,
    FrontOutput1,
    FrontInputs,
    ExceededPeriodLimits,
    MissingFrameResponse,
    BufferFormat,
    LinkFormat,
    BitAlignment,
    BufferWidth,
    BufferHeight,
    Counter(Counter),
}

/// Values that the applet knows by a vendor code.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Symbol {
    TriggerState(TriggerState),
    AreaTriggerMode(AreaTriggerMode),
    LinkTriggerSource(LinkTriggerSource),
    /// The default of the link trigger source: the rising edge of the generator that belongs
    /// to the same channel, whichever that is.
    OwnGenerator,
    LinkTrigger1Source(LinkTrigger1Source),
    StatisticsSource(StatisticsSource),
    OverflowEvents(OverflowEvents),
    FrontOutput(FrontOutput),
    BufferFormat(BufferFormat),
    LinkFormat(LinkFormat),
    BitAlignment(BitAlignment),
    Flag(bool),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BoardInfo {
    BoardCount,
    Serial,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CameraText {
    Serial,
    Model,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CameraIndex {
    /// The DMA channel that carries the camera's images.
    Channel,
    /// The connector of the camera's master link.
    Connector,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Bound {
    Min,
    Max,
    Step,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Status {
    /// Images discarded because all buffers were occupied.
    Lost,
    /// Images waiting to be taken.
    Waiting,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ImageField {
    Bytes,
    Number,
    Ticks,
}

/// Reported by the camera library even when the call itself failed.
#[derive(Clone, Copy, Debug)]
pub struct FloatLimits {
    pub min: f64,
    pub max: f64,
    pub step: f64,
}

/// # Safety of the handles
///
/// Safe methods borrow the handles they use. Methods that end the life of a handle
/// are unsafe, because the types do not record which handles depend on it.
///
/// Methods that an unusable board must not get take a [`Permit`] or an
/// [`AllocationPermit`].
pub trait Driver: Send + Sync {
    /// What this process did with the board. Belongs to the library, not to a board.
    fn ownership(&self) -> &Ownership;
    /// Counts written by the driver's event thread, which may run until the end of the
    /// process.
    fn events(&self) -> &EventCounts;
    /// The vendor code of a value.
    fn code(&self, symbol: Symbol) -> u32;

    fn initialize_libraries(&self) -> Call<()>;
    /// # Safety
    /// No handle may be used afterwards.
    unsafe fn free_libraries(&self);
    fn version(&self) -> Call<String>;
    fn board_info(&self, info: BoardInfo) -> Call<String>;
    fn board_model(&self) -> Call<String>;
    fn find_applet(&self) -> Call<String>;

    fn open_grabber(&self) -> Call<Grabber>;
    /// # Safety
    /// No handle from this grabber may be used afterwards, and nothing may read its
    /// buffers. The vendor stops running DMA and frees remaining buffers.
    unsafe fn free_grabber(&self, grabber: Grabber) -> Call<()>;
    fn grabber_serial(&self, grabber: &Grabber) -> u32;

    fn open_camera_control(&self, grabber: &Grabber) -> Call<CameraControl>;
    /// # Safety
    /// No camera from this control may be used afterwards.
    unsafe fn free_camera_control(&self, control: CameraControl);
    fn scan_ports(&self, control: &CameraControl) -> Call<()>;
    fn camera_count(&self, control: &CameraControl) -> Call<u32>;
    fn camera(&self, control: &CameraControl, index: u32) -> Call<CameraHandle>;
    fn camera_text(&self, camera: &CameraHandle, text: CameraText) -> Call<String>;
    fn camera_index(&self, camera: &CameraHandle, index: CameraIndex) -> Call<u32>;
    fn connect_camera(&self, camera: &CameraHandle) -> Call<()>;
    fn disconnect_camera(&self, camera: &CameraHandle) -> Call<()>;
    fn start_camera(&self, permit: Permit, camera: &CameraHandle) -> Call<()>;
    fn stop_camera(&self, camera: &CameraHandle) -> Call<()>;

    fn integer(&self, camera: &CameraHandle, name: &str) -> Call<i64>;
    fn set_integer(&self, camera: &CameraHandle, name: &str, value: i64) -> Call<()>;
    /// Smallest, largest and step.
    fn integer_limits(&self, camera: &CameraHandle, name: &str) -> Call<[i64; 3]>;
    fn float(&self, camera: &CameraHandle, name: &str) -> Call<f64>;
    fn set_float(&self, camera: &CameraHandle, name: &str, value: f64) -> Call<()>;
    fn float_limits(&self, camera: &CameraHandle, name: &str) -> (FloatLimits, Call<()>);
    fn boolean(&self, camera: &CameraHandle, name: &str) -> Call<bool>;
    fn set_boolean(&self, camera: &CameraHandle, name: &str, value: bool) -> Call<()>;
    fn enumeration(&self, camera: &CameraHandle, name: &str) -> Call<String>;
    fn set_enumeration(&self, camera: &CameraHandle, name: &str, value: &str) -> Call<()>;
    /// The size of the camera's description, or the bytes written to `buffer`.
    fn camera_xml(&self, camera: &CameraHandle, buffer: Option<&mut [u8]>) -> Call<usize>;

    fn word(&self, grabber: &Grabber, channel: u32, parameter: Applet) -> Call<u32>;
    fn set_word(&self, grabber: &Grabber, channel: u32, parameter: Applet, value: u32) -> Call<()>;
    fn real(&self, grabber: &Grabber, channel: u32, parameter: Applet) -> Call<f64>;
    fn set_real(&self, grabber: &Grabber, channel: u32, parameter: Applet, value: f64) -> Call<()>;
    /// One entry of a parameter that is a field.
    fn field_entry(&self, grabber: &Grabber, parameter: Applet, index: u32) -> Call<u32>;
    fn bound(
        &self,
        grabber: &Grabber,
        channel: u32,
        parameter: Applet,
        bound: Bound,
    ) -> Call<String>;
    /// Ticks per second of the clock behind [`ImageField::Ticks`].
    fn clock_frequency(&self, grabber: &Grabber, channel: u32) -> Call<u64>;

    /// Writes [`NO_TIMEOUT`]. There is no method for another value on purpose.
    fn disable_timeout(&self, grabber: &Grabber, channel: u32) -> Call<()>;
    /// Seconds without an image after which the driver would end a transfer.
    fn timeout(&self, grabber: &Grabber, channel: u32) -> Call<i32>;

    fn allocate_buffers(
        &self,
        permit: AllocationPermit,
        grabber: &Grabber,
        bytes: usize,
        count: u32,
    ) -> Call<Buffers>;
    /// # Safety
    /// After success the buffers may not be used again. Nothing may still read an image in
    /// them, and the board must have ended its transfer. The driver does not check that.
    unsafe fn free_buffers(&self, permit: Permit, grabber: &Grabber, buffers: &Buffers)
    -> Call<()>;
    /// Starts endless acquisition. A buffer stays untouched until it is returned. If DMA
    /// is still stopping on this channel, the driver finishes that first, so the buffers
    /// of the last acquisition can be used again at once.
    fn start_dma(
        &self,
        permit: Permit,
        grabber: &Grabber,
        channel: u32,
        buffers: &Buffers,
    ) -> Call<()>;
    fn stop_dma(&self, grabber: &Grabber, channel: u32, buffers: &Buffers) -> Call<()>;
    fn status(
        &self,
        grabber: &Grabber,
        channel: u32,
        buffers: &Buffers,
        status: Status,
    ) -> Call<u64>;
    /// Takes the oldest waiting image out of the ring. Fails at once if none waits.
    fn take_image(&self, grabber: &Grabber, channel: u32, buffers: &Buffers) -> Call<i64>;
    fn image_field(
        &self,
        grabber: &Grabber,
        channel: u32,
        buffers: &Buffers,
        index: i64,
        field: ImageField,
    ) -> Call<u64>;
    /// The pixels of a taken image. They stay unchanged and readable for the size of
    /// one buffer until the image is returned or the buffers are freed.
    fn image(
        &self,
        grabber: &Grabber,
        channel: u32,
        buffers: &Buffers,
        index: i64,
    ) -> Call<NonNull<u8>>;
    /// Gives the buffer of one taken image back to the driver.
    ///
    /// # Safety
    /// Nothing may read the image afterwards.
    unsafe fn return_buffer(
        &self,
        grabber: &Grabber,
        channel: u32,
        buffers: &Buffers,
        index: i64,
    ) -> Call<()>;

    /// The bits of an event, or 0 if the applet does not have it.
    fn event_mask(&self, grabber: &Grabber, name: &str) -> u64;
    /// Counts these events in [`Driver::events`].
    fn register_event(&self, permit: Permit, grabber: &Grabber, mask: u64) -> Call<()>;
    fn remove_event(&self, grabber: &Grabber, mask: u64) -> Call<()>;
    fn enable_event(&self, permit: Permit, grabber: &Grabber, mask: u64) -> Call<()>;
    fn disable_event(&self, grabber: &Grabber, mask: u64) -> Call<()>;
}

/// What this process did with the board.
///
/// The vendor's library serves one owner at a time. A second opening in one process
/// crashed inside its camera part on a board, so there is no way back to [`Use::Never`].
#[derive(Debug)]
pub struct Ownership {
    state: Mutex<State>,
    /// The last [`Permit`] was dropped.
    idle: Condvar,
}

#[derive(Debug)]
struct State {
    usage: Use,
    /// How many [`Permit`]s exist.
    permits: usize,
}

#[derive(Debug)]
enum Use {
    #[cfg_attr(not(any(feature = "sdk", test)), allow(dead_code))]
    Never,
    Open,
    Closed,
    /// Something that needs the end of the process failed, and then perhaps more.
    Unusable {
        cause: Error,
        later: Vec<Error>,
    },
}

/// Allows one call that an unusable board must not get. The call takes it and drops it at
/// its end, so it cannot be made without the check, and each call needs a check of its own.
/// Only the write of a register, which also stops generators, cannot ask for one. There the
/// caller keeps it until the write is over.
///
/// No permit is given after [`Ownership::condemn`], and [`Ownership::settled`] returns when
/// the calls that had one before are over.
#[derive(Debug)]
pub struct Permit<'a>(&'a Ownership);

impl Drop for Permit<'_> {
    fn drop(&mut self) {
        self.0.state().permits -= 1;
        self.0.idle.notify_all();
    }
}

/// Allows one allocation. Nobody waits for its end, because it can take long and does no
/// harm: what comes after it needs a [`Permit`].
#[derive(Debug)]
pub struct AllocationPermit(());

impl Ownership {
    #[cfg(any(feature = "sdk", test))]
    const fn new() -> Self {
        Self {
            state: Mutex::new(State {
                usage: Use::Never,
                permits: 0,
            }),
            idle: Condvar::new(),
        }
    }

    fn state(&self) -> MutexGuard<'_, State> {
        // Every change is one assignment or one more failure.
        self.state.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// Fails if the board is unusable.
    pub fn permit(&self) -> crate::Result<Permit<'_>> {
        let mut state = self.state();
        state.usage.usable()?;
        state.permits += 1;
        Ok(Permit(self))
    }

    /// Fails if the board is unusable.
    pub fn allocation_permit(&self) -> crate::Result<AllocationPermit> {
        self.usable().map(AllocationPermit)
    }

    /// Fails if the board is unusable, but only when no call that had a permit before is still
    /// running. Does not wait on a usable board. The caller must not have a permit, or this
    /// never returns.
    pub fn settled(&self) -> crate::Result<()> {
        // Both conditions are read under one lock, so they concern the same moment.
        let busy = |state: &mut State| state.usage.usable().is_err() && state.permits > 0;
        let waited = self.idle.wait_while(self.state(), busy);
        let state = waited.unwrap_or_else(PoisonError::into_inner);
        state.usage.usable()
    }

    /// Fails unless this is the first owner in this process.
    pub fn take(&self) -> crate::Result<()> {
        let usage = &mut self.state().usage;
        match usage {
            Use::Never => {
                *usage = Use::Open;
                Ok(())
            }
            Use::Open => Err(Error::BoardInUse),
            Use::Closed => Err(Error::BoardClosed),
            Use::Unusable { .. } => usage.usable(),
        }
    }

    /// Tells only what is so at this moment. That is enough for what does no harm if it comes
    /// a little later. All else needs a [`Permit`].
    pub fn usable(&self) -> crate::Result<()> {
        self.state().usage.usable()
    }

    /// Makes the board unusable until the process ends. Keeps every different failure, in
    /// the order in which they came. Never waits for a call to the driver.
    pub fn condemn(&self, failure: Error) {
        match &mut self.state().usage {
            Use::Unusable { cause, later } => {
                if *cause != failure && !later.contains(&failure) {
                    later.push(failure);
                }
            }
            usage => {
                *usage = Use::Unusable {
                    cause: failure,
                    later: vec![],
                };
            }
        }
    }

    pub fn close(&self) {
        let usage = &mut self.state().usage;
        if matches!(usage, Use::Open) {
            *usage = Use::Closed;
        }
    }
}

impl Use {
    fn usable(&self) -> crate::Result<()> {
        match self {
            Self::Unusable { cause, later } => Err(Error::BoardUnusable {
                cause: Box::new(cause.clone().with_failures(later.clone())),
            }),
            Self::Never | Self::Open | Self::Closed => Ok(()),
        }
    }
}

/// How often each of the 64 possible events happened.
#[derive(Debug)]
pub struct EventCounts([AtomicU64; 64]);

impl EventCounts {
    #[cfg(any(feature = "sdk", test))]
    const fn new() -> Self {
        Self([const { AtomicU64::new(0) }; 64])
    }

    /// Runs on the driver's event thread.
    #[cfg(any(feature = "sdk", test))]
    fn record(&self, mut events: u64) {
        while events != 0 {
            self.0[events.trailing_zeros() as usize].fetch_add(1, Ordering::Relaxed);
            events &= events - 1;
        }
    }

    /// `event` is a single bit.
    pub fn get(&self, event: u64) -> u64 {
        self.counter(event).load(Ordering::Relaxed)
    }

    pub fn reset(&self, event: u64) {
        self.counter(event).store(0, Ordering::Relaxed);
    }

    fn counter(&self, event: u64) -> &AtomicU64 {
        debug_assert!(event.is_power_of_two());
        &self.0[event.trailing_zeros() as usize % 64]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn simultaneous_events_are_counted_independently() {
        let counts = EventCounts::new();
        counts.record(0b101);
        counts.record(0b100 | 1 << 63);
        assert_eq!(
            [1, 0b10, 0b100, 1 << 63].map(|event| counts.get(event)),
            [1, 0, 2, 1]
        );
        counts.reset(0b100);
        assert_eq!([1, 0b100].map(|event| counts.get(event)), [1, 0]);
    }
}
