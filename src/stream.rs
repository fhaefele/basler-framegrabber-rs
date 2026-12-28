use crate::board::{Board, Channel, Control, Sending, lock};
use crate::driver::{Applet, ImageField, NO_TIMEOUT, Status, Symbol, TRANSFER_NOT_ACTIVE};
use crate::error::{Error, Refused, Result, Value};
use crate::memory::{Layout, Memory};
use crate::parameter::{
    self, BitAlignment, BufferFormat, LinkFormat, Parameter, PixelFormat, Reading, Setting,
    TriggerState,
};
use std::fmt;
use std::mem::ManuallyDrop;
use std::ptr::NonNull;
use std::time::{Duration, Instant};

/// The latest acquisition on one channel. It exists until its buffers are free, which is
/// long after its stop, because the next start uses them again.
pub(crate) struct Stream {
    memory: Memory,
    /// Number of the last delivered image, 0 before the first.
    last: u64,
    /// Local time of the last delivery if that call asked for cadence polling.
    last_receipt: Option<Instant>,
    phase: Phase,
    /// Tells this acquisition from later ones on the same channel.
    start: u64,
    /// See [`Frame::session`].
    session: u64,
    /// Images that the caller holds. They read the buffers without a lock.
    borrowed: usize,
    /// What failed while images were dropped, until a call can return it.
    unreported: Vec<Error>,
    dma: Dma,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Phase {
    /// The start has not succeeded.
    Starting,
    Delivering,
    /// A stop was requested, whether it succeeded or not.
    Stopped,
}

#[derive(Clone, Copy, Debug)]
enum Dma {
    /// Also after a failed start or stop. `started` tells whether the start succeeded.
    MayRun { started: bool },
    /// The driver has accepted the stop at this time or before it.
    Stopped(Instant),
}

impl Stream {
    /// Before anything runs. `start` is the number of the acquisition.
    fn new(memory: Memory, start: u64, session: u64) -> Self {
        Self {
            memory,
            last: 0,
            last_receipt: None,
            phase: Phase::Starting,
            start,
            session,
            borrowed: 0,
            unreported: vec![],
            dma: Dma::Stopped(Instant::now()),
        }
    }

    fn may_run(&self) -> bool {
        matches!(self.dma, Dma::MayRun { .. })
    }
}

/// How long buffers are kept at least after the call that stops DMA, and after the camera
/// has confirmed its stop.
///
/// Known from reading driver 5.6.0: The call only marks the transfer as stopping and
/// leaves the rest to a kernel thread, but from then on the driver frees the buffers if
/// asked. That thread tells the board to stop and polls it until the transfer has ended.
/// If this takes too many polls, it gives up with a message in the kernel log. No call
/// tells when the thread is done, or whether it gave up.
///
/// Assumed: A board whose camera sends nothing has ended its transfer after this time. How
/// long that takes has not been measured. A camera can confirm its stop long after DMA was
/// stopped and has sent until then, so the time counts from the later of the two.
const SETTLING_TIME: Duration = Duration::from_millis(100);

/// How often a waiting call looks for an image. The vendor's own wait uses a whole
/// processor core and cannot tell a stop from its time limit.
const POLL_INTERVAL: Duration = Duration::from_micros(250);

/// Poll more often just around the expected arrival. Fall back to the usual
/// interval if the image stays away.
fn poll_interval(previous: Option<Instant>, period: Option<Duration>, now: Instant) -> Duration {
    let (Some(previous), Some(period)) = (previous, period) else {
        return POLL_INTERVAL;
    };
    let elapsed = now.duration_since(previous);
    let early = Duration::from_micros(350);
    let late = Duration::from_micros(200);
    let short = Duration::from_micros(10);
    if elapsed > period.saturating_add(late) {
        return POLL_INTERVAL;
    }
    period
        .saturating_sub(elapsed)
        .saturating_sub(early)
        .clamp(short, POLL_INTERVAL)
}

/// The size in pixels and the pixel format of images from one camera.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ImageLayout {
    pub width: u32,
    pub height: u32,
    pub format: PixelFormat,
}

impl fmt::Display for ImageLayout {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} x {} {}", self.width, self.height, self.format)
    }
}

/// What the driver says about one delivered image.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Frame {
    /// Counts the images of this acquisition from 1, with 64 bits. Lost images count too.
    pub number: u64,
    /// The same for all channels that were started without a pulse in between. A start after
    /// a pulse gives a larger one. So the images of two channels can belong to the same pulse
    /// only if both `session` and `number` are equal. If only one of the channels was
    /// restarted after a pulse, the sessions differ until both are started again.
    ///
    /// Pulses are assumed to have come if any generator of the board was started, or if an
    /// image of the latest session was taken from any channel.
    pub session: u64,
    /// Images between the previous delivered one and this one that were not delivered.
    /// They were lost because every buffer was occupied, or refused with an error such as
    /// [`Error::TransferSize`].
    pub missing_before: u64,
    /// Images that the driver had discarded since the start when this one was taken,
    /// because every buffer was occupied. Do not add these up. The count includes all
    /// losses before this image, and can include later ones, which are part of
    /// `missing_before` only at the image after them.
    pub lost_since_start: u64,
    /// When the transfer ended, in ticks of [`Board::frequency`], with 64 bits.
    pub ticks: u64,
    /// The transferred length, which is always that of a whole image.
    pub bytes: usize,
}

/// The result of [`Board::wait_image`] or [`Board::wait_image_with_cadence`].
#[derive(Debug)]
#[must_use]
pub enum Wait<'a> {
    Image(Image<'a>),
    /// The deadline passed. As far as this crate knows, the channel still runs, but the
    /// driver does not tell if a transfer ended by itself. Images that stay away show it,
    /// and so can the next [`Board::stop`].
    TimedOut,
    /// [`Board::stop`] was called for this channel after its last start, whether it
    /// succeeded or not.
    Stopped,
}

/// A delivered image in the memory that the board wrote it to.
///
/// The driver does not touch this buffer until the image is released or dropped, so an
/// image that is held for long leaves fewer buffers for the next ones. Images can be
/// read and released on any thread. While one is held, its channel cannot be stopped and
/// its board cannot be closed:
///
/// ```compile_fail,E0505
/// # use basler_framegrabber::{Board, Result};
/// fn close_too_early(board: Board) -> Result<()> {
///     let image = board.try_image(0)?;
///     board.close()?;
///     drop(image);
///     Ok(())
/// }
/// ```
pub struct Image<'a> {
    board: &'a Board,
    channel: &'a Channel,
    /// The vendor's number of the buffer.
    index: i64,
    pixels: NonNull<u8>,
    layout: Layout,
    frame: Frame,
}

// SAFETY: The pixels are plain memory that nobody writes while the image exists. All else
// is `Send` and `Sync`, and the buffer goes back under the lock of the channel.
unsafe impl Send for Image<'_> {}
// SAFETY: As above. A shared image only reads.
unsafe impl Sync for Image<'_> {}

impl Image<'_> {
    pub fn frame(&self) -> Frame {
        self.frame
    }

    /// The DMA channel that delivered the image.
    pub fn channel(&self) -> u32 {
        self.channel.camera.dma
    }

    pub fn format(&self) -> PixelFormat {
        self.layout.format
    }

    /// Pixels per row. Rows follow each other without padding.
    pub fn width(&self) -> u32 {
        self.layout.width
    }

    pub fn height(&self) -> u32 {
        self.layout.height
    }

    /// The bytes as the board wrote them. Pixels above 8 bits are little-endian 16-bit
    /// words with the value in the high bits, see [`Image::copy_to`].
    pub fn raw(&self) -> &[u8] {
        // SAFETY: The transfer filled exactly one buffer with this many bytes. The driver
        // leaves it alone until it is returned, and it is not freed while `borrowed`
        // counts this image or the board is borrowed.
        unsafe { std::slice::from_raw_parts(self.pixels.as_ptr(), self.frame.bytes) }
    }

    /// Copies the pixels. Those above 8 bits become native `u16` with the value in the
    /// low bits. `out` must have [`Frame::bytes`] bytes.
    pub fn copy_to(&self, out: &mut [u8]) -> Result<()> {
        if out.len() != self.frame.bytes {
            return Err(Error::DestinationSize {
                channel: self.channel(),
                expected: self.frame.bytes,
                actual: out.len(),
            });
        }
        unpack(self.raw(), out, self.layout.format);
        Ok(())
    }

    /// Gives the buffer back to the driver. Dropping the image does the same, but then a
    /// failure is returned by the next call that takes an image from this channel or
    /// stops it.
    pub fn release(self) -> Result<()> {
        // The destructor must not return the buffer again.
        let image = ManuallyDrop::new(self);
        match lock(&image.channel.stream).as_mut() {
            Some(stream) => image.give_back(stream),
            None => Ok(()),
        }
    }

    /// Must be called once, by whoever ends the image. The stream exists because
    /// `borrowed` counts the image.
    fn give_back(&self, stream: &mut Stream) -> Result<()> {
        stream.borrowed -= 1;
        // SAFETY: The image ends with this call, so nothing reads it any more.
        unsafe { self.board.return_buffer(self.channel(), stream, self.index) }
    }
}

impl Drop for Image<'_> {
    fn drop(&mut self) {
        if let Some(stream) = lock(&self.channel.stream).as_mut()
            && let Err(error) = self.give_back(stream)
        {
            stream.unreported.push(error);
        }
    }
}

impl fmt::Debug for Image<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Image")
            .field("channel", &self.channel())
            .field("frame", &self.frame)
            .field("width", &self.layout.width)
            .field("height", &self.layout.height)
            .field("format", &self.layout.format)
            .finish_non_exhaustive()
    }
}

/// Generators that do not start as long as this exists.
pub(crate) struct StoppedGenerators<'a> {
    board: &'a Board,
    channels: Vec<u32>,
}

impl Drop for StoppedGenerators<'_> {
    fn drop(&mut self) {
        for channel in &self.channels {
            lock(self.board.generator(*channel)).kept_stopped -= 1;
        }
    }
}

impl Board {
    /// Starts endless acquisition into `buffers` images of DMA memory. The camera's current
    /// settings determine the image layout. Use [`Board::start_checked`] if the memory budget
    /// or interpretation of the pixels depends on a particular layout.
    ///
    /// Triggers must be stopped, on this channel and on those whose generators the camera
    /// listens to: the one of [`LINK_TRIGGER_SOURCE`](parameter::LINK_TRIGGER_SOURCE) and, if it
    /// is not at ground, the one of [`LINK_TRIGGER_1_SOURCE`](parameter::LINK_TRIGGER_1_SOURCE).
    /// During the call this library does not start them. After an error call [`Board::stop`],
    /// which undoes a partial start.
    ///
    /// The start is refused if one of the two sources is a value that this crate does not name.
    /// The board's default for the first one is allowed. It is the channel's own generator.
    pub fn start(&self, channel: u32, buffers: u32) -> Result<()> {
        self.start_acquisition(channel, buffers, None)
    }

    /// Like [`Board::start`], but requires the camera to report `expected` at this start.
    ///
    /// The check and the start hold the same channel lock. A different valid layout gives
    /// [`Error::LayoutMismatch`] before the board configures, allocates or reuses DMA buffers,
    /// even if the image has the expected byte length. Call [`Board::stop`] after any error.
    pub fn start_checked(&self, channel: u32, buffers: u32, expected: ImageLayout) -> Result<()> {
        self.start_acquisition(channel, buffers, Some(expected))
    }

    fn start_acquisition(
        &self,
        channel: u32,
        buffers: u32,
        expected: Option<ImageLayout>,
    ) -> Result<()> {
        let channel = self.channel(channel)?;
        let dma = channel.camera.dma;
        let mut control = lock(&channel.control);
        let mut stream = lock(&channel.stream);
        self.driver.ownership().usable()?;
        if stream.as_ref().is_some_and(Stream::may_run) {
            return Err(Error::Acquiring { channel: dma });
        }
        let _stopped = self.keep_triggers_stopped(channel)?;
        // A camera that still sends would start in the middle of an image.
        self.stop_camera(channel, &mut control)?;
        let width = self.load(channel, parameter::WIDTH)?;
        let height = self.load(channel, parameter::HEIGHT)?;
        let format = match self.load(channel, parameter::PIXEL_FORMAT)? {
            Reading::Known(format) => format,
            Reading::Unlisted(value) => {
                return Err(Error::UnexpectedValue {
                    channel: dma,
                    parameter: parameter::PIXEL_FORMAT.name(),
                    value,
                });
            }
        };
        let layout = Layout::new(width, height, format, buffers).ok_or(Error::InvalidLayout {
            channel: dma,
            width,
            height,
            buffers,
        })?;
        let actual = ImageLayout {
            width: layout.width,
            height: layout.height,
            format: layout.format,
        };
        if let Some(expected) = expected
            && actual != expected
        {
            return Err(Error::LayoutMismatch {
                channel: dma,
                expected,
                actual,
            });
        }
        self.configure_buffers(channel, &layout)?;
        self.disable_timeout(channel)?;

        // Known: The driver finishes a stop of the channel before it starts it again, so the
        // same buffers can be used at once. Assumed: It did not give up while the board
        // still wrote, see `SETTLING_TIME`. Otherwise old pixels could reach a new image. No
        // memory of others is at risk, because the buffers stay allocated.
        let reused = stream.as_mut().is_some_and(|old| old.memory.adopt(layout));
        if !reused {
            // SAFETY: No image is held, because a stop is refused until all are back.
            unsafe { self.free_buffers(channel, &control, &mut stream) }?;
            // The old buffers are still in the stream if another channel has made the board
            // unusable meanwhile, and there is no permit then.
        }
        let ownership = self.driver.ownership();
        let memory = match stream.take_if(|_| reused) {
            Some(old) => old.memory,
            None => {
                let permit = ownership.allocation_permit()?;
                Memory::allocate(permit, &*self.driver, self.grabber(), layout)
                    .map_err(|fault| fault.on(dma))?
            }
        };
        control.starts += 1;
        // The generators cannot start until this channel has.
        let session = lock(&self.session).join();
        let stream = stream.insert(Stream::new(memory, control.starts, session));
        // The grabber must listen before the camera sends, or it may start in the
        // middle of an image.
        let permit = ownership.permit()?;
        // What may run is noted before each call, because it may run after a failed one.
        stream.dma = Dma::MayRun { started: false };
        self.driver
            .start_dma(permit, self.grabber(), dma, stream.memory.buffers())
            .map_err(|fault| fault.on(dma))?;
        stream.dma = Dma::MayRun { started: true };
        let permit = ownership.permit()?;
        control.camera = Sending::Possible;
        self.driver
            .start_camera(permit, &channel.handle)
            .map_err(|fault| fault.on(dma))?;
        stream.phase = Phase::Delivering;
        Ok(())
    }

    /// Whether DMA was started and has not been stopped since.
    pub(crate) fn may_acquire(&self, channel: &Channel) -> bool {
        lock(&channel.stream).as_ref().is_some_and(Stream::may_run)
    }

    /// Keeps the channel's own generator stopped, and those that its camera listens to.
    fn keep_triggers_stopped(&self, channel: &Channel) -> Result<StoppedGenerators<'_>> {
        let dma = channel.camera.dma;
        // An unknown source could be a generator that runs.
        let unknown = |parameter, value| Error::UnexpectedValue {
            channel: dma,
            parameter,
            value,
        };
        let own = Value::Int(self.driver.code(Symbol::OwnGenerator).into());
        let parameter = parameter::LINK_TRIGGER_SOURCE;
        let start = match self.load(channel, parameter)? {
            Reading::Known(source) => Some(source.0),
            Reading::Unlisted(value) if value == own => None,
            Reading::Unlisted(value) => return Err(unknown(parameter.name(), value)),
        };
        let parameter = parameter::LINK_TRIGGER_1_SOURCE;
        let end = match self.load(channel, parameter)? {
            Reading::Known(source) => source.generator(),
            Reading::Unlisted(value) => return Err(unknown(parameter.name(), value)),
        };
        let feeding = [start, end].into_iter().flatten();
        let feeding = feeding.map(|generator| generator.channel());
        self.keep_stopped(Refused::Start, dma, [dma].into_iter().chain(feeding))
    }

    /// Checks one after another that these generators are stopped. From its check on, none can
    /// start until the result is dropped. They can still be stopped meanwhile. `refused` is what
    /// needs it, on `channel`.
    pub(crate) fn keep_stopped(
        &self,
        refused: Refused,
        channel: u32,
        generators: impl IntoIterator<Item = u32>,
    ) -> Result<StoppedGenerators<'_>> {
        let stopped = self
            .driver
            .code(Symbol::TriggerState(TriggerState::SyncStop));
        let mut kept = StoppedGenerators {
            board: self,
            channels: vec![],
        };
        for generator in generators {
            let mut locked = lock(self.generator(generator));
            let state = self
                .driver
                .word(self.grabber(), generator, Applet::TriggerState)
                .map_err(|fault| Error::Unreadable {
                    channel: generator,
                    parameter: parameter::TRIGGER_STATE.name(),
                    fault,
                })?;
            if state != stopped {
                return Err(Error::TriggersRunning {
                    refused,
                    channel,
                    generator,
                });
            }
            locked.kept_stopped += 1;
            kept.channels.push(generator);
        }
        Ok(kept)
    }

    fn configure_buffers(&self, channel: &Channel, layout: &Layout) -> Result<()> {
        use parameter::buffer;
        let format = match layout.format {
            PixelFormat::Mono8 => BufferFormat::Gray8,
            PixelFormat::Mono10 | PixelFormat::Mono12 => BufferFormat::Gray16,
        };
        self.configure(channel, buffer::FORMAT, format)?;
        self.configure(channel, buffer::PIXEL_FORMAT, LinkFormat(layout.format))?;
        self.configure(channel, buffer::BIT_ALIGNMENT, BitAlignment::Left)?;
        self.configure(channel, buffer::WIDTH, layout.width)?;
        self.configure(channel, buffer::HEIGHT, layout.height)
    }

    /// Writes a setting during a start, unless another channel has made the board unusable
    /// while the start waited.
    fn configure<T: Setting>(
        &self,
        channel: &Channel,
        parameter: Parameter<T>,
        value: T,
    ) -> Result<()> {
        self.driver.ownership().usable()?;
        self.store(channel, parameter, value).map(drop)
    }

    /// Makes sure that the driver waits forever for the next image.
    fn disable_timeout(&self, channel: &Channel) -> Result<()> {
        let dma = channel.camera.dma;
        let parameter = "FG_TIMEOUT";
        let requested = Value::Int(NO_TIMEOUT.into());
        self.driver.ownership().usable()?;
        self.driver
            .disable_timeout(self.grabber(), dma)
            .map_err(|fault| Error::Rejected {
                channel: dma,
                parameter,
                requested: requested.clone(),
                fault,
            })?;
        match self.driver.timeout(self.grabber(), dma) {
            Ok(NO_TIMEOUT) => Ok(()),
            Ok(seconds) => Err(Error::Readback {
                channel: dma,
                parameter,
                requested,
                actual: Value::Int(seconds.into()),
                tolerance: None,
            }),
            Err(fault) => Err(Error::Unreadable {
                channel: dma,
                parameter,
                fault,
            }),
        }
    }

    /// Stops acquisition and discards all images that were not taken. Does nothing on a
    /// stopped channel. Read [`Board::lost`] before.
    ///
    /// From this call on the channel gives no more images, and [`Board::wait_image`]
    /// returns [`Wait::Stopped`] on every thread. While images are still held this is
    /// all that happens, and the error is [`Error::ImagesBorrowed`]. Release them and call
    /// this again.
    ///
    /// The camera and DMA are both stopped, whichever fails. Calling this again repeats
    /// what failed.
    ///
    /// The buffers stay allocated. The next [`Board::start`] uses them again if it needs
    /// the same number of the same size, and otherwise frees them first. The rest are freed
    /// by [`Board::close`].
    ///
    /// If the driver answers that DMA was not running any more, it had ended by itself. This
    /// is returned once as [`Error::Driver`] with the vendor's code -3010, and the channel
    /// is stopped and can start again.
    ///
    /// If DMA does not stop, the driver may still write into the buffers. The error then
    /// contains [`Error::BoardUnusable`], no buffer of the board is freed any more, and
    /// only the end of the process gives the board back. When this error is returned, no
    /// other channel starts or frees anything any more: this call first waits until no other
    /// thread is in the middle of that, which can be a camera that takes long to start. While
    /// such a camera never answers, this call does not return either, so a thread that stops
    /// one channel after another does not reach the next one. It does not wait for an
    /// allocation, nor for a start that is writing a setting of its applet channel. That write
    /// can still end after this call, but moves no memory, and the start ends after it.
    ///
    /// All this goes for every later call as well, whichever channel it stops and whether that
    /// succeeds, because each returns [`Error::BoardUnusable`], unless images of its channel
    /// are held. Then it returns [`Error::ImagesBorrowed`] without waiting for the other
    /// channels.
    ///
    /// Every call of this function first waits until no other thread is in the middle of
    /// starting or stopping the same channel, using its camera or writing one of its settings,
    /// other than [`TRIGGER_STATE`](crate::parameter::TRIGGER_STATE), or in
    /// [`Board::enable_missed_events`] for it. It does not wait for the end of
    /// [`Board::wait_image`].
    pub fn stop(&self, channel: u32) -> Result<()> {
        let channel = self.channel(channel)?;
        let mut control = lock(&channel.control);
        if let Some(stream) = lock(&channel.stream).as_mut() {
            stream.phase = Phase::Stopped;
            if stream.borrowed > 0 {
                return Err(Error::ImagesBorrowed {
                    channel: channel.camera.dma,
                    count: stream.borrowed,
                });
            }
        }
        let mut failures = self.stop_channel(channel, &mut control);
        drop(control);
        failures.extend(self.driver.ownership().settled().err());
        Error::from_failures(failures)
    }

    /// Held images stay readable, but the next start would overwrite them. A failed stop of
    /// DMA is not among the returned failures, but makes the board unusable.
    pub(crate) fn stop_channel(&self, channel: &Channel, control: &mut Control) -> Vec<Error> {
        let dma = channel.camera.dma;
        let mut failures = vec![];
        // Without the lock of the stream, so that waiting calls can end meanwhile.
        failures.extend(self.stop_camera(channel, control).err());
        let mut slot = lock(&channel.stream);
        let Some(stream) = slot.as_mut() else {
            return failures;
        };
        stream.phase = Phase::Stopped;
        failures.append(&mut stream.unreported);
        if let Dma::MayRun { started } = stream.dma {
            match self
                .driver
                .stop_dma(self.grabber(), dma, stream.memory.buffers())
            {
                Ok(()) => stream.dma = Dma::Stopped(Instant::now()),
                Err(fault) if fault.code == TRANSFER_NOT_ACTIVE => {
                    stream.dma = Dma::Stopped(Instant::now());
                    // After a start it ended by itself, so images may be missing.
                    failures.extend(started.then(|| fault.on(dma)));
                }
                Err(fault) => self.driver.ownership().condemn(fault.on(dma)),
            }
        }
        failures
    }

    /// Frees the buffers of a stopped channel once [`SETTLING_TIME`] has passed. Keeps them
    /// without an error if the board may still write to them for longer, because its camera
    /// or DMA did not stop, and if the board is unusable.
    ///
    /// # Safety
    /// Nothing may read an image of this channel any more.
    pub(crate) unsafe fn free_buffers(
        &self,
        channel: &Channel,
        control: &Control,
        slot: &mut Option<Stream>,
    ) -> Result<()> {
        let Some(stream) = slot else { return Ok(()) };
        let Dma::Stopped(stopped) = stream.dma else {
            return Ok(());
        };
        let ended = match control.camera {
            Sending::Never => stopped,
            Sending::Ended(ended) => ended.max(stopped),
            Sending::Possible => return Ok(()),
        };
        std::thread::sleep(SETTLING_TIME.saturating_sub(ended.elapsed()));
        // After the pause, in which another channel can fail to stop.
        let Ok(permit) = self.driver.ownership().permit() else {
            return Ok(());
        };
        // SAFETY: The caller states that nothing reads an image. Nothing writes to one
        // either: the driver has accepted the stop of DMA, and the camera has confirmed
        // that it sends nothing. That the board has finished by now is an assumption, see
        // `SETTLING_TIME`. The handle is dropped after success.
        unsafe {
            self.driver
                .free_buffers(permit, self.grabber(), stream.memory.buffers())
        }
        .map_err(|fault| fault.on(channel.camera.dma))?;
        *slot = None;
        Ok(())
    }

    /// Does nothing if the camera has confirmed its last stop.
    fn stop_camera(&self, channel: &Channel, control: &mut Control) -> Result<()> {
        if matches!(control.camera, Sending::Possible) {
            self.driver
                .stop_camera(&channel.handle)
                .map_err(|fault| fault.on(channel.camera.dma))?;
            control.camera = Sending::Ended(Instant::now());
        }
        Ok(())
    }

    /// Images discarded since the start because every buffer was occupied. The vendor
    /// does not document the width of the driver's counter.
    ///
    /// Each [`Frame`] carries this count as well. Read it again after the last image and
    /// compare it with the sum of [`Frame::missing_before`]. The rest are images that were
    /// lost after the last one, or that have no number: if the driver falls behind with its
    /// interrupts, it counts an image as lost without counting it in the number of the next
    /// one. The numbers of two channels then no longer belong to the same pulses.
    pub fn lost(&self, channel: u32) -> Result<u64> {
        self.running_status(channel, Status::Lost)
    }

    /// Images that wait to be taken.
    pub fn waiting(&self, channel: u32) -> Result<u64> {
        self.running_status(channel, Status::Waiting)
    }

    fn running_status(&self, channel: u32, status: Status) -> Result<u64> {
        let channel = self.channel(channel)?;
        let mut stream = lock(&channel.stream);
        let stream = running(stream.as_mut(), channel.camera.dma)?;
        self.status(channel, stream, status)
    }

    fn status(&self, channel: &Channel, stream: &Stream, status: Status) -> Result<u64> {
        let dma = channel.camera.dma;
        self.driver
            .status(self.grabber(), dma, stream.memory.buffers(), status)
            .map_err(|fault| fault.on(dma))
    }

    /// Takes the oldest image that waits, or returns `None` if there is none yet.
    ///
    /// If another channel fails to stop and makes the board unusable during this call, it can
    /// still return an image. That image is complete and stays valid. Every later call fails.
    pub fn try_image(&self, channel: u32) -> Result<Option<Image<'_>>> {
        let channel = self.channel(channel)?;
        let mut stream = lock(&channel.stream);
        let stream = running(stream.as_mut(), channel.camera.dma)?;
        self.take(channel, stream, false)
    }

    /// Takes the oldest image, and waits for one until `deadline` if there is none.
    ///
    /// The channel is polled every 250 µs and the thread sleeps in between. An image that
    /// waits at the deadline is still returned. Several threads can wait, also for the
    /// same channel. No other call is blocked meanwhile.
    ///
    /// The deadline does not limit the time that the driver or the camera takes. While
    /// another thread starts the same channel or stops its DMA, this call returns only after
    /// that, also if the deadline has passed. A start with other buffers can take about 0.1 s
    /// longer than one with the same, and it does not end while the camera does not answer.
    ///
    /// An image can still come if the board becomes unusable during this call, see
    /// [`Board::try_image`].
    ///
    /// # Errors
    ///
    /// [`Error::TransferSize`], [`Error::MissingTimestamp`] and [`Error::Discontinuity`]
    /// concern one image. It was refused and its buffer returned, and the next call continues
    /// with the image after it. All other errors concern the channel or the board, except
    /// that [`Error::BufferNotReturned`] can stem from an image that was dropped before. If
    /// a refused image cannot be returned either, its error is the cause of an
    /// [`Error::Cleanup`].
    ///
    /// A channel that was never started gives [`Error::NotAcquiring`].
    ///
    /// # Two cameras
    ///
    /// An image can come after the deadline or not at all, so the images of two calls need
    /// not belong together. Compare [`Frame::session`] and [`Frame::number`]. The numbers count
    /// from the start of each channel, and the sessions tell whether both were started before
    /// the first pulse. If both are equal and both cameras listen to the same generator, the
    /// images belong to the same pulse, unless a camera skipped one or an image was lost
    /// without a number, see [`Board::lost`].
    ///
    /// ```no_run
    /// # use basler_framegrabber::{Board, Image, Wait};
    /// # use std::cmp::Ordering;
    /// # use std::time::{Duration, Instant};
    #[doc = include_str!("receive_pair.rs")]
    /// ```
    pub fn wait_image(&self, channel: u32, deadline: Instant) -> Result<Wait<'_>> {
        self.wait(channel, deadline, None)
    }

    /// Like [`Board::wait_image`], but shorten the sleep between empty polls near
    /// the expected arrival of the next image. This can cost more CPU time.
    ///
    /// The prediction is one `period` after the last image was received locally
    /// on this channel, independent of the board clock. Until this method returns
    /// an image, after a restart or after another method takes an image, the
    /// interval is the usual 250 µs. It falls to 10 µs near the prediction and
    /// returns to 250 µs if the image is over 200 µs late.
    ///
    /// This changes only the software sleep. The driver timeout stays disabled.
    pub fn wait_image_with_cadence(
        &self,
        channel: u32,
        deadline: Instant,
        period: Duration,
    ) -> Result<Wait<'_>> {
        self.wait(channel, deadline, Some(period))
    }

    fn wait(&self, channel: u32, deadline: Instant, period: Option<Duration>) -> Result<Wait<'_>> {
        let channel = self.channel(channel)?;
        // Another thread may have stopped the channel since the last wait.
        let start = match lock(&channel.stream).as_mut() {
            Some(stream) if stream.phase == Phase::Stopped => return Ok(Wait::Stopped),
            stream => running(stream, channel.camera.dma)?.start,
        };
        loop {
            let mut slot = lock(&channel.stream);
            // The channel may have been stopped and started again during the sleep.
            let same =
                |stream: &&mut Stream| stream.phase == Phase::Delivering && stream.start == start;
            let Some(stream) = slot.as_mut().filter(same) else {
                return Ok(Wait::Stopped);
            };
            if let Some(image) = self.take(channel, stream, period.is_some())? {
                return Ok(Wait::Image(image));
            }
            let previous = stream.last_receipt;
            drop(slot);
            let now = Instant::now();
            if now >= deadline {
                return Ok(Wait::TimedOut);
            }
            let interval = poll_interval(previous, period, now);
            std::thread::sleep(interval.min(deadline - now));
        }
    }

    fn take<'a>(
        &'a self,
        channel: &'a Channel,
        stream: &mut Stream,
        track_receipt: bool,
    ) -> Result<Option<Image<'a>>> {
        let dma = channel.camera.dma;
        self.driver.ownership().usable()?;
        if let Some(error) = stream.unreported.pop() {
            return Err(error);
        }
        if self.status(channel, stream, Status::Waiting)? == 0 {
            return Ok(None);
        }
        let index = self
            .driver
            .take_image(self.grabber(), dma, stream.memory.buffers())
            .map_err(|fault| fault.on(dma))?;
        lock(&self.session).image(stream.session);
        match self.inspect(channel, stream, index) {
            Ok((frame, pixels)) => {
                stream.last = frame.number;
                stream.last_receipt = track_receipt.then(Instant::now);
                stream.borrowed += 1;
                Ok(Some(Image {
                    board: self,
                    channel,
                    index,
                    pixels,
                    layout: *stream.memory.layout(),
                    frame,
                }))
            }
            Err(error) => {
                // SAFETY: Nothing has read this image.
                let returned = unsafe { self.return_buffer(dma, stream, index) };
                Err(error.with_failures(returned.err().into_iter().collect()))
            }
        }
    }

    /// Checks a taken image and finds its pixels.
    fn inspect(
        &self,
        channel: &Channel,
        stream: &Stream,
        index: i64,
    ) -> Result<(Frame, NonNull<u8>)> {
        let dma = channel.camera.dma;
        let field = |field| {
            self.driver
                .image_field(self.grabber(), dma, stream.memory.buffers(), index, field)
                .map_err(|fault| fault.on(dma))
        };
        let number = field(ImageField::Number)?;
        let bytes = field(ImageField::Bytes)?;
        let ticks = field(ImageField::Ticks)?;
        // After the image was taken, so that no loss before it is left out.
        let lost = self.status(channel, stream, Status::Lost)?;
        if number <= stream.last {
            return Err(Error::Discontinuity {
                channel: dma,
                previous: stream.last,
                actual: number,
            });
        }
        if bytes != stream.memory.layout().bytes as u64 {
            return Err(Error::TransferSize {
                channel: dma,
                number,
                expected: stream.memory.layout().bytes as u64,
                actual: bytes,
            });
        }
        if ticks == 0 {
            return Err(Error::MissingTimestamp {
                channel: dma,
                number,
            });
        }
        let pixels = self
            .driver
            .image(self.grabber(), dma, stream.memory.buffers(), index)
            .map_err(|fault| fault.on(dma))?;
        let frame = Frame {
            number,
            session: stream.session,
            missing_before: number - stream.last - 1,
            lost_since_start: lost,
            ticks,
            bytes: stream.memory.layout().bytes,
        };
        Ok((frame, pixels))
    }

    /// # Safety
    /// Nothing may read the image any more.
    unsafe fn return_buffer(&self, channel: u32, stream: &Stream, index: i64) -> Result<()> {
        // SAFETY: As stated by the caller.
        let returned = unsafe {
            self.driver
                .return_buffer(self.grabber(), channel, stream.memory.buffers(), index)
        };
        returned.map_err(|fault| Error::BufferNotReturned { channel, fault })
    }
}

fn running(stream: Option<&mut Stream>, channel: u32) -> Result<&mut Stream> {
    stream
        .filter(|stream| stream.phase == Phase::Delivering)
        .ok_or(Error::NotAcquiring { channel })
}

/// DMA delivers 16-bit pixels little-endian with the value in the high bits.
fn unpack(source: &[u8], target: &mut [u8], format: PixelFormat) {
    let shift = match format {
        PixelFormat::Mono8 => return target.copy_from_slice(source),
        PixelFormat::Mono10 => 6,
        PixelFormat::Mono12 => 4,
    };
    let source = source.as_chunks::<2>().0;
    let target = target.as_chunks_mut::<2>().0;
    for (packed, pixel) in source.iter().zip(target) {
        *pixel = (u16::from_le_bytes(*packed) >> shift).to_ne_bytes();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::driver::Driver;
    use crate::driver::simulated::{Metadata, Simulated, camera, fault, summary};
    use crate::parameter::{
        FRONT_INPUTS, FRONT_OUTPUT_0, FRONT_OUTPUT_1, FrontOutput, GAIN, Generator, HEIGHT,
        LINK_TRIGGER_1_SOURCE, LINK_TRIGGER_SOURCE, LinkTrigger1Source, LinkTriggerSource,
        PIXEL_FORMAT, Raw, TRIGGER_STATE,
    };
    use crate::{Counter, Library, Operation};
    use std::sync::Arc;

    const BUFFERS: u32 = 3;
    /// One simulated image has 4 x 2 pixels.
    const IMAGE: [u8; 8] = [1, 2, 3, 4, 5, 6, 7, 8];

    /// Two cameras on channels 1 and 0.
    fn board() -> (Arc<Simulated>, Board) {
        let sim = Simulated::new(vec![camera("cam-x", 1, 0), camera("cam-y", 0, 3)]);
        let board = Board::open_with(sim.clone(), None, &[]).unwrap();
        (sim, board)
    }

    fn running_board() -> (Arc<Simulated>, Board) {
        let (sim, board) = board();
        board.start(1, BUFFERS).unwrap();
        (sim, board)
    }

    /// Takes an image that must be there.
    fn image(board: &Board, channel: u32) -> Image<'_> {
        board.try_image(channel).unwrap().expect("an image waits")
    }

    /// Far enough that a test which reaches it has failed.
    fn late() -> Instant {
        Instant::now() + Duration::from_secs(20)
    }

    fn on_channel(operation: Operation, library: Library, code: i32) -> Error {
        Error::Driver {
            channel: Some(1),
            fault: fault(operation, library, code),
        }
    }

    #[test]
    fn images_arrive_in_order_with_their_metadata() {
        let (sim, board) = running_board();
        assert!(board.try_image(1).unwrap().is_none());
        for round in 1..=3 * u64::from(BUFFERS) {
            let pixels = IMAGE.map(|pixel| pixel + 10 * round as u8);
            sim.deliver(1, &pixels);
            assert_eq!(board.waiting(1), Ok(1));
            let image = image(&board, 1);
            assert_eq!(
                image.frame(),
                Frame {
                    number: round,
                    session: 1,
                    missing_before: 0,
                    lost_since_start: 0,
                    ticks: 1000 * round,
                    bytes: 8
                }
            );
            assert_eq!((image.channel(), image.raw()), (1, &pixels[..]));
            image.release().unwrap();
        }
        board.close().unwrap();
        sim.assert_released();
    }

    #[test]
    fn held_images_of_all_channels_stay_unchanged_while_their_rings_overflow() {
        let (sim, board) = running_board();
        board.start(0, BUFFERS).unwrap();
        let pixels = |channel: u8, number: u8| [100 * channel + number; 8];
        for channel in [0, 1] {
            sim.deliver(channel.into(), &pixels(channel, 1));
            sim.deliver(channel.into(), &pixels(channel, 2));
        }
        let held = [image(&board, 1), image(&board, 0), image(&board, 1)];
        for number in 3..20 {
            sim.deliver(0, &pixels(0, number));
            sim.deliver(1, &pixels(1, number));
        }
        // Other threads may read and release them.
        std::thread::scope(|scope| {
            for (image, expected) in held.into_iter().zip([(1, 1), (0, 1), (1, 2)]) {
                scope.spawn(move || {
                    let (channel, number) = expected;
                    assert_eq!(image.frame().number, number.into());
                    assert_eq!(image.raw(), pixels(channel, number));
                });
            }
        });
        // One more buffer was occupied on channel 1.
        assert_eq!([0, 1].map(|channel| board.waiting(channel)), [Ok(2), Ok(1)]);
        board.close().unwrap();
        sim.assert_released();
    }

    #[test]
    fn each_buffer_goes_back_when_its_own_image_ends() {
        let (sim, board) = running_board();
        for _ in 0..BUFFERS {
            sim.deliver(1, &IMAGE);
        }
        let [first, second, third] = [(); 3].map(|()| image(&board, 1));
        sim.take_steps();
        drop(second);
        third.release().unwrap();
        let returned = |buffer| format!("return a buffer 1: {buffer}");
        assert_eq!(summary(&sim.take_steps()), [returned(2), returned(3)]);
        drop(first);
        assert_eq!(summary(&sim.take_steps()), [returned(1)]);
    }

    #[test]
    fn pixels_are_copied_in_the_format_of_the_camera() {
        for (format, values, shift) in [
            (PixelFormat::Mono8, [0, 1, 0x12, 0xab, 0xff, 5, 6, 7], 0),
            (PixelFormat::Mono10, [0, 1, 0x123, 0x2bc, 0x3ff, 5, 6, 7], 6),
            (PixelFormat::Mono12, [0, 1, 0x123, 0xabc, 0xfff, 5, 6, 7], 4),
        ] {
            let bytes = |value: u16, bytes: [u8; 2]| match format {
                PixelFormat::Mono8 => vec![value as u8],
                _ => bytes.to_vec(),
            };
            let packed = values.map(|v: u16| bytes(v, (v << shift).to_le_bytes()));
            let (packed, pixels) = (
                packed.concat(),
                values.map(|v| bytes(v, v.to_ne_bytes())).concat(),
            );
            let (sim, board) = board();
            board.write(1, PIXEL_FORMAT, format).unwrap();
            board.start(1, BUFFERS).unwrap();
            sim.deliver(1, &packed);
            let image = image(&board, 1);
            assert_eq!(image.format(), format);
            assert_eq!((image.width(), image.height()), (4, 2));
            assert_eq!(image.raw(), packed);
            let mut out = vec![0xee; packed.len()];
            image.copy_to(&mut out).unwrap();
            assert_eq!(out, pixels);
            for wrong in [0, packed.len() - 1, packed.len() + 1] {
                assert_eq!(
                    image.copy_to(&mut vec![0; wrong]),
                    Err(Error::DestinationSize {
                        channel: 1,
                        expected: packed.len(),
                        actual: wrong,
                    })
                );
            }
        }
    }

    mod example {
        use crate::{Board, Image, Wait};
        use std::cmp::Ordering;
        use std::time::{Duration, Instant};
        include!("receive_pair.rs");
    }

    #[test]
    fn the_documented_example_pairs_only_equal_numbers() {
        let (sim, board) = board();
        for channel in [0, 1] {
            board.start(channel, 5).unwrap();
        }
        let mut held = [None, None];
        let mut receive = || {
            let pair = example::receive_pair(&board, &mut held).unwrap();
            pair.map(|pair| pair.map(|image| (image.channel(), image.frame().number)))
        };
        let pair = |number| Some([(0, number), (1, number)]);
        // The second image comes only after the deadline.
        sim.deliver(0, &IMAGE);
        assert_eq!(receive(), None);
        sim.deliver(0, &IMAGE);
        sim.deliver(1, &IMAGE);
        assert_eq!(receive(), pair(1));
        // Images 2 and 3 of one camera and image 4 of the other one are missing.
        let numbered = |channel, number| {
            let number = Some(number);
            let metadata = Metadata {
                number,
                ..Metadata::default()
            };
            sim.deliver_with(channel, &IMAGE, metadata);
        };
        numbered(1, 4);
        numbered(1, 5);
        numbered(0, 3);
        numbered(0, 5);
        assert_eq!(receive(), pair(5));

        // The image that waits for its partner keeps its channel from stopping.
        numbered(0, 6);
        assert_eq!(receive(), None);
        board.stop(0).unwrap_err();
        board.stop(1).unwrap();
        assert_eq!(receive(), None);
        board.stop(0).unwrap();
    }

    #[test]
    fn channels_that_were_not_started_together_give_no_pairs_and_can_restart() {
        for restarted in [0, 1] {
            let other = 1 - restarted;
            let (sim, board) = board();
            for channel in [0, 1] {
                board.start(channel, BUFFERS).unwrap();
            }
            let mut held = [None, None];
            let restart = |channel| {
                board.stop(channel).unwrap();
                board.start(channel, BUFFERS).unwrap();
            };
            for state in [TriggerState::Active, TriggerState::SyncStop] {
                board.write(0, TRIGGER_STATE, state).unwrap();
            }
            sim.deliver(other, &[1; 8]);
            let pair = example::receive_pair(&board, &mut held);
            assert!(pair.unwrap().is_none());
            restart(restarted);

            // Both have the number 1. The images do not fit later either, not even if the
            // other channel follows, because images came in between.
            for round in 0..2 {
                sim.deliver(restarted, &[2; 8]);
                let error = example::receive_pair(&board, &mut held).unwrap_err();
                assert!(error.to_string().contains("started together"), "{error}");
                assert!(
                    held.iter().all(Option::is_none),
                    "{round}: an image is held"
                );
                restart(other);
                sim.deliver(other, &[3; 8]);
            }

            for channel in [0, 1] {
                board.stop(channel).unwrap();
            }
            for channel in [0, 1] {
                board.start(channel, BUFFERS).unwrap();
                sim.deliver(channel, &[4; 8]);
            }
            let pair = example::receive_pair(&board, &mut held).unwrap();
            assert_eq!(pair.unwrap().map(|image| image.raw()[0]), [4, 4]);
        }
    }

    #[test]
    fn channels_that_start_without_a_pulse_in_between_share_a_session() {
        let (sim, board) = board();
        let session = |channel| {
            sim.deliver(channel, &IMAGE);
            image(&board, channel).frame().session
        };
        let restart = |channel| {
            board.stop(channel).unwrap();
            board.start(channel, BUFFERS).unwrap();
        };
        board.start(0, BUFFERS).unwrap();
        // Neither a failed start nor another one makes a difference.
        sim.fail(Operation::StartCamera, 1, -1015);
        board.start(1, BUFFERS).unwrap_err();
        sim.heal();
        restart(1);
        restart(1);
        assert_eq!([0, 1].map(session), [1, 1]);
        restart(1);
        restart(0);
        assert_eq!([0, 1].map(session), [2, 2]);

        // An older image that is taken late does not count.
        sim.deliver(0, &IMAGE);
        restart(1);
        drop(image(&board, 0));
        restart(0);
        assert_eq!([0, 1].map(session), [3, 3]);

        // Pulses can also come without an image that is taken.
        restart(1);
        for state in [TriggerState::Active, TriggerState::SyncStop] {
            board.write(1, TRIGGER_STATE, state).unwrap();
        }
        restart(0);
        assert_eq!([0, 1].map(session), [5, 4]);
    }

    #[test]
    fn cadence_sleep_is_short_only_near_the_expected_image() {
        let previous = Instant::now();
        let period = Duration::from_millis(5);
        let sleep = |us| {
            poll_interval(
                Some(previous),
                Some(period),
                previous + Duration::from_micros(us),
            )
        };
        assert_eq!(sleep(0), POLL_INTERVAL);
        assert_eq!(sleep(4500), Duration::from_micros(150));
        for us in [4650, 5000, 5200] {
            assert_eq!(sleep(us), Duration::from_micros(10));
        }
        assert_eq!(sleep(5201), POLL_INTERVAL);
        assert_eq!(sleep(u64::MAX), POLL_INTERVAL);
        assert_eq!(
            poll_interval(Some(previous), Some(Duration::MAX), previous),
            POLL_INTERVAL
        );
    }

    #[test]
    fn cadence_uses_only_deliveries_of_this_channel_and_start() {
        let (sim, board) = running_board();
        let receipt = |channel| {
            lock(&board.channel(channel).unwrap().stream)
                .as_ref()
                .unwrap()
                .last_receipt
        };
        let period = Duration::from_millis(5);
        let wait = || board.wait_image_with_cadence(1, Instant::now(), period);
        board.start(0, BUFFERS).unwrap();
        sim.deliver(1, &IMAGE);
        let before = Instant::now();
        assert!(matches!(wait(), Ok(Wait::Image(_))));
        let previous = receipt(1).unwrap();
        assert!((before..=Instant::now()).contains(&previous));
        assert_eq!(receipt(0), None);
        assert!(matches!(wait(), Ok(Wait::TimedOut)));
        assert_eq!(receipt(1), Some(previous));

        // At the predicted arrival after an empty poll, only this channel
        // and only the cadence wait should shorten the sleep.
        let now = previous + period;
        assert_eq!(
            poll_interval(receipt(1), Some(period), now),
            Duration::from_micros(10)
        );
        assert_eq!(poll_interval(receipt(0), Some(period), now), POLL_INTERVAL);
        assert_eq!(poll_interval(receipt(1), None, now), POLL_INTERVAL);

        board.stop(1).unwrap();
        assert!(matches!(wait(), Ok(Wait::Stopped)));
        board.start(1, BUFFERS).unwrap();
        assert_eq!(receipt(1), None);

        sim.deliver(1, &IMAGE);
        assert!(matches!(wait(), Ok(Wait::Image(_))));
        sim.deliver(1, &IMAGE);
        drop(image(&board, 1));
        assert_eq!(receipt(1), None);
    }

    #[test]
    fn a_wait_returns_an_image_that_arrives_meanwhile() {
        let (sim, board) = running_board();
        std::thread::scope(|scope| {
            let waiting = scope.spawn(|| board.wait_image(1, late()));
            // The waiting thread has looked at least once.
            sim.await_steps(Operation::ReadStatus, 1);
            sim.deliver(1, &IMAGE);
            let Ok(Wait::Image(image)) = waiting.join().unwrap() else {
                panic!("the image must be returned");
            };
            assert_eq!(image.raw(), IMAGE);
        });
    }

    #[test]
    fn a_wait_ends_at_its_deadline_without_a_busy_loop() {
        // Short enough for 200 images per second, and long enough to leave the processor idle.
        let sensible = Duration::from_micros(100)..=Duration::from_millis(1);
        assert!(sensible.contains(&POLL_INTERVAL));
        let (sim, board) = running_board();
        let polls = || sim.count_steps(Operation::ReadStatus);
        let (before, begin) = (polls(), Instant::now());
        let deadline = begin + Duration::from_millis(30);
        assert!(matches!(board.wait_image(1, deadline), Ok(Wait::TimedOut)));
        let (end, polls) = (Instant::now(), polls() - before);
        assert!(end >= deadline);
        // One look before each sleep of at least the interval, except for the last sleep.
        let sleeps = (end - begin).as_micros() / POLL_INTERVAL.as_micros();
        assert!(
            polls as u128 <= sleeps + 2,
            "{polls} looks, {sleeps} sleeps"
        );
        assert!(polls >= 2);

        // An image that waits is returned even if the deadline has passed.
        sim.deliver(1, &IMAGE);
        assert!(matches!(board.wait_image(1, begin), Ok(Wait::Image(_))));
        assert!(matches!(board.wait_image(1, begin), Ok(Wait::TimedOut)));
    }

    #[test]
    fn a_stop_ends_a_wait_for_this_channel_only() {
        let (sim, board) = running_board();
        board.start(0, BUFFERS).unwrap();
        std::thread::scope(|scope| {
            let stopped = scope.spawn(|| board.wait_image(1, late()));
            sim.await_steps(Operation::ReadStatus, 1);
            let other = scope.spawn(|| board.wait_image(0, late()));
            board.stop(1).unwrap();
            assert!(matches!(stopped.join().unwrap(), Ok(Wait::Stopped)));
            sim.deliver(0, &IMAGE);
            assert!(matches!(other.join().unwrap(), Ok(Wait::Image(_))));
        });
    }

    #[test]
    fn a_stop_between_two_waits_is_no_error() {
        let (sim, board) = board();
        let wait = || board.wait_image(1, late()).map(|wait| format!("{wait:?}"));
        let never_started = Err(Error::NotAcquiring { channel: 1 });
        assert_eq!(wait(), never_started);
        board.stop(1).unwrap();
        assert_eq!(wait(), never_started);

        board.start(1, BUFFERS).unwrap();
        sim.deliver(1, &IMAGE);
        let held = image(&board, 1);
        let stopped = Ok("Stopped".to_owned());
        board.stop(1).unwrap_err();
        assert_eq!(wait(), stopped);
        drop(held);
        board.stop(1).unwrap();
        assert_eq!(wait(), stopped);

        board.start(1, BUFFERS).unwrap();
        sim.deliver(1, &IMAGE);
        assert!(matches!(board.wait_image(1, late()), Ok(Wait::Image(_))));
        board.stop(1).unwrap();

        // Without a stop, a failed start is not a stopped channel.
        sim.fail(Operation::StartCamera, 1, -1015);
        board.start(1, BUFFERS).unwrap_err();
        assert_eq!(wait(), never_started);
    }

    #[test]
    fn a_wait_leaves_the_channel_free_for_other_calls() {
        let (sim, board) = running_board();
        std::thread::scope(|scope| {
            scope.spawn(|| board.wait_image(1, late()).map(drop));
            sim.await_steps(Operation::ReadStatus, 1);
            let stream = &board.channel(1).unwrap().stream;
            let free = (0..100).filter(|_| {
                std::thread::sleep(Duration::from_micros(100));
                stream.try_lock().is_ok()
            });
            // Only each short look at the ring needs the lock.
            assert!(free.count() > 50);
            board.stop(1).unwrap();
        });
    }

    #[test]
    fn a_wait_ends_before_a_slow_camera_has_stopped() {
        let (sim, board) = running_board();
        sim.state().camera_stop_delay = Duration::from_millis(300);
        std::thread::scope(|scope| {
            let waiting = scope.spawn(|| (board.wait_image(1, late()), Instant::now()));
            sim.await_steps(Operation::ReadStatus, 1);
            board.stop(1).unwrap();
            let stopped = Instant::now();
            let (wait, ended) = waiting.join().unwrap();
            assert!(matches!(wait, Ok(Wait::Stopped)));
            assert!(ended < stopped);
        });
    }

    #[test]
    fn a_wait_does_not_continue_in_a_later_acquisition() {
        let (sim, board) = running_board();
        std::thread::scope(|scope| {
            let channel = board.channel(1).unwrap();
            let waiting = scope.spawn(|| board.wait_image(1, late()));
            sim.await_steps(Operation::ReadStatus, 1);
            // As if it had slept through a stop and the next start.
            let mut slot = lock(&channel.stream);
            let stream = slot.as_mut().unwrap();
            stream.start += 1;
            drop(slot);
            assert!(matches!(waiting.join().unwrap(), Ok(Wait::Stopped)));
        });
        // Each start has its own number.
        let start = || {
            lock(&board.channel(1).unwrap().stream)
                .as_ref()
                .unwrap()
                .start
        };
        board.stop(1).unwrap();
        board.start(1, BUFFERS).unwrap();
        let first = start();
        board.stop(1).unwrap();
        board.start(1, BUFFERS).unwrap();
        assert_ne!(start(), first);
    }

    #[test]
    fn a_channel_is_not_stopped_while_an_image_is_held() {
        let (sim, board) = running_board();
        for _ in 0..3 {
            sim.deliver(1, &IMAGE);
        }
        let [first, second] = [(); 2].map(|()| image(&board, 1));
        sim.take_steps();
        let held = |count| Err(Error::ImagesBorrowed { channel: 1, count });
        assert_eq!(board.stop(1), held(2));
        drop(first);
        assert_eq!(board.stop(1), held(1));
        assert_eq!(
            summary(&sim.take_steps()),
            ["return a buffer 1: 1"],
            "neither the camera nor DMA is stopped"
        );
        assert_eq!(second.raw(), IMAGE);
        // No more images, or a consumer could keep the channel from stopping for ever.
        let refused = Err(Error::NotAcquiring { channel: 1 });
        assert_eq!(board.try_image(1).map(drop), refused);
        assert_eq!(board.start(1, 2), Err(Error::Acquiring { channel: 1 }));
        drop(second);
        board.stop(1).unwrap();
        board.close().unwrap();
        sim.assert_released();
    }

    #[test]
    fn a_stop_that_is_refused_ends_waits_as_well() {
        let (sim, board) = running_board();
        sim.deliver(1, &IMAGE);
        let held = image(&board, 1);
        std::thread::scope(|scope| {
            let looks = sim.count_steps(Operation::ReadStatus);
            let waiting = scope.spawn(|| board.wait_image(1, late()));
            sim.await_steps(Operation::ReadStatus, looks + 1);
            board.stop(1).unwrap_err();
            assert!(matches!(waiting.join().unwrap(), Ok(Wait::Stopped)));
        });
        drop(held);
    }

    #[test]
    fn a_forgotten_image_blocks_a_stop_but_not_the_release() {
        let (sim, board) = running_board();
        sim.deliver(1, &IMAGE);
        std::mem::forget(image(&board, 1));
        let held = Error::ImagesBorrowed {
            channel: 1,
            count: 1,
        };
        assert_eq!(board.stop(1), Err(held));
        board.close().unwrap();
        // The simulated board cannot know that nothing reads the image any more.
        let violations = std::mem::take(&mut sim.state().violations);
        assert_eq!(violations, ["free DMA buffers: an image is in use"]);
        sim.assert_released();
    }

    #[test]
    fn a_start_configures_dma_and_starts_the_camera_last() {
        for (format, dma) in [
            (PixelFormat::Mono8, "Gray8"),
            (PixelFormat::Mono10, "Gray16"),
            (PixelFormat::Mono12, "Gray16"),
        ] {
            let (sim, board) = board();
            board.write(1, PIXEL_FORMAT, format).unwrap();
            sim.take_steps();
            board.start(1, BUFFERS).unwrap();
            assert_eq!(
                summary(&sim.take_steps()),
                [
                    &*format!("write a parameter 1: BufferFormat BufferFormat({dma})"),
                    &*format!("write a parameter 1: LinkFormat LinkFormat(LinkFormat({format:?}))"),
                    "write a parameter 1: BitAlignment BitAlignment(Left)",
                    "write a parameter 1: BufferWidth 4",
                    "write a parameter 1: BufferHeight 2",
                    "write a parameter 1: FG_TIMEOUT",
                    "allocate DMA buffers",
                    "start DMA 1",
                    "start the camera 1",
                ]
            );
        }
    }

    #[test]
    fn a_start_is_refused_while_triggers_or_images_arrive() {
        let (sim, board) = board();
        board.write(1, TRIGGER_STATE, TriggerState::Active).unwrap();
        assert_eq!(
            board.start(1, BUFFERS),
            Err(Error::TriggersRunning {
                refused: Refused::Start,
                channel: 1,
                generator: 1,
            })
        );
        board
            .write(1, TRIGGER_STATE, TriggerState::SyncStop)
            .unwrap();
        board.start(1, BUFFERS).unwrap();
        assert_eq!(
            board.start(1, BUFFERS),
            Err(Error::Acquiring { channel: 1 })
        );
        board.close().unwrap();
        sim.assert_released();
    }

    /// Makes calls while another thread waits for a camera that needs two seconds.
    fn while_a_camera_is_slow(
        sim: &Simulated,
        board: &Board,
        slow: impl FnOnce() -> Result<()> + Send,
        meanwhile: impl FnOnce(),
    ) {
        sim.state().camera_stop_delay = Duration::from_secs(2);
        let calls = sim.state().camera_stops;
        std::thread::scope(|scope| {
            let slow = scope.spawn(slow);
            let limit = late();
            while sim.state().camera_stops == calls {
                assert!(Instant::now() < limit, "the camera was not called");
                std::thread::yield_now();
            }
            assert!(board.channel(1).unwrap().control.try_lock().is_err());
            let begin = Instant::now();
            meanwhile();
            assert!(begin.elapsed() < Duration::from_millis(100));
            assert!(!slow.is_finished());
            slow.join().unwrap().unwrap();
        });
        sim.state().camera_stop_delay = Duration::ZERO;
    }

    #[test]
    fn triggers_can_be_stopped_while_a_camera_stops() {
        let (sim, board) = running_board();
        board.write(1, TRIGGER_STATE, TriggerState::Active).unwrap();
        let stop = || {
            let state = TriggerState::SyncStop;
            assert_eq!(board.write(1, TRIGGER_STATE, state), Ok(state));
        };
        while_a_camera_is_slow(&sim, &board, || board.stop(1), stop);
        board.close().unwrap();
        sim.assert_released();
    }

    #[test]
    fn triggers_can_be_stopped_but_not_started_while_a_channel_starts() {
        let (sim, board) = running_board();
        let source = LinkTriggerSource(Generator::A);
        sim.fail(Operation::StopCamera, 1, -1015);
        board.stop(1).unwrap_err();
        sim.heal();
        board.write(1, LINK_TRIGGER_SOURCE, source).unwrap();
        let switch = |channel, state| board.write(channel, TRIGGER_STATE, state).map(drop);
        // The start has to stop the camera first.
        let meanwhile = || {
            for channel in [0, 1] {
                let refused = Err(Error::TriggersKeptStopped { channel });
                assert_eq!(switch(channel, TriggerState::Active), refused);
                assert_eq!(switch(channel, TriggerState::SyncStop), Ok(()));
            }
        };
        while_a_camera_is_slow(&sim, &board, || board.start(1, BUFFERS), meanwhile);
        switch(0, TriggerState::Active).unwrap();

        // A start that fails does not block them for longer.
        switch(0, TriggerState::SyncStop).unwrap();
        board.stop(1).unwrap();
        sim.fail(Operation::StartDma, 1, -2040);
        board.start(1, BUFFERS).unwrap_err();
        switch(1, TriggerState::Active).unwrap();
        board.close().unwrap();
        sim.assert_released();
    }

    #[test]
    fn a_start_is_refused_while_the_generator_that_feeds_the_camera_runs() {
        let (sim, board) = board();
        let from = |generator| LinkTriggerSource(generator);
        board
            .write(1, LINK_TRIGGER_SOURCE, from(Generator::A))
            .unwrap();
        board.write(0, TRIGGER_STATE, TriggerState::Active).unwrap();
        let running = |generator| {
            Err(Error::TriggersRunning {
                refused: Refused::Start,
                channel: 1,
                generator,
            })
        };
        assert_eq!(board.start(1, BUFFERS), running(0));
        assert_eq!(
            running(0).unwrap_err().to_string(),
            "DMA channel 1: acquisition cannot start, stop the triggers of channel 0 with SyncStop first"
        );
        // Generator D belongs to a channel without a camera.
        board
            .write(1, LINK_TRIGGER_SOURCE, from(Generator::D))
            .unwrap();
        let active = sim.code(Symbol::TriggerState(TriggerState::Active));
        sim.state().words.insert((3, Applet::TriggerState), active);
        assert_eq!(board.start(1, BUFFERS), running(3));
        board
            .write(1, LINK_TRIGGER_SOURCE, from(Generator::B))
            .unwrap();
        let end = LinkTrigger1Source::FallingEdge(Generator::D);
        board.write(1, LINK_TRIGGER_1_SOURCE, end).unwrap();
        assert_eq!(board.start(1, BUFFERS), running(3));
        let end = LinkTrigger1Source::Ground;
        board.write(1, LINK_TRIGGER_1_SOURCE, end).unwrap();
        board.start(1, BUFFERS).unwrap();
    }

    #[test]
    fn a_channel_starts_with_the_default_source_unless_its_own_generator_runs() {
        let channels = [0, 1, 2, 3];
        let cameras = channels.map(|channel| camera(&format!("cam-{channel}"), channel, channel));
        let sim = Simulated::new(cameras.into());
        let board = Board::open_with(sim.clone(), None, &[]).unwrap();
        for channel in channels {
            let source = board.read(channel, LINK_TRIGGER_SOURCE);
            assert_eq!(source, Ok(Reading::Unlisted(Value::Int(0))));
            board
                .write(channel, TRIGGER_STATE, TriggerState::Active)
                .unwrap();
            let generator = channel;
            let refused = Refused::Start;
            let running = Err(Error::TriggersRunning {
                refused,
                channel,
                generator,
            });
            assert_eq!(board.start(channel, BUFFERS), running);
            board
                .write(channel, TRIGGER_STATE, TriggerState::SyncStop)
                .unwrap();
            board.start(channel, BUFFERS).unwrap();
        }
        board.close().unwrap();
        sim.assert_released();
    }

    #[test]
    fn an_unknown_source_of_a_packet_is_refused_before_a_start() {
        let (sim, board) = board();
        // It could be a generator that runs.
        board.write(1, TRIGGER_STATE, TriggerState::Active).unwrap();
        for (register, parameter) in [
            ("LinkTriggerSource", "CxpLinkTrigger0Source"),
            ("LinkTrigger1Source", "CxpLinkTrigger1Source"),
        ] {
            let left_behind = (0, register.to_owned());
            sim.state().stuck.insert(left_behind.clone(), Raw::Word(55));
            sim.take_steps();
            assert_eq!(
                board.start(0, BUFFERS),
                Err(Error::UnexpectedValue {
                    channel: 0,
                    parameter,
                    value: Value::Int(55),
                })
            );
            assert_eq!(sim.take_steps(), []);
            sim.state().stuck.remove(&left_behind);
        }
    }

    #[test]
    fn a_pixel_format_that_dma_cannot_deliver_is_refused_before_a_start() {
        let (sim, board) = board();
        let left_behind = Raw::Text("Mono12p".into());
        sim.state()
            .stuck
            .insert((1, "PixelFormat".into()), left_behind);
        sim.take_steps();
        assert_eq!(
            board.start(1, BUFFERS),
            Err(Error::UnexpectedValue {
                channel: 1,
                parameter: "PixelFormat",
                value: Value::Text("Mono12p".into()),
            })
        );
        assert_eq!(sim.take_steps(), []);
    }

    #[test]
    fn a_checked_start_refuses_a_changed_image_size_before_configuring_dma() {
        let (sim, board) = board();
        let expected = ImageLayout {
            width: 4,
            height: 2,
            format: PixelFormat::Mono8,
        };
        // Even a broken check must never allocate the large ring in this test.
        sim.fail(Operation::AllocateBuffers, None, -1);
        for (width, height) in [(8, 2), (4, 3), (16_384, 8_192)] {
            sim.state().stuck.extend([
                ((1, "Width".into()), Raw::Int(width.into())),
                ((1, "Height".into()), Raw::Int(height.into())),
            ]);
            sim.take_steps();
            assert_eq!(
                board.start_checked(1, 8, expected),
                Err(Error::LayoutMismatch {
                    channel: 1,
                    expected,
                    actual: ImageLayout {
                        width,
                        height,
                        ..expected
                    },
                })
            );
            assert_eq!(sim.take_steps(), []);
            board.stop(1).unwrap();
        }
        board.close().unwrap();
        sim.assert_released();
    }

    #[test]
    fn a_checked_start_refuses_a_new_format_that_fits_the_same_buffers() {
        let (sim, board) = board();
        let expected = ImageLayout {
            width: 4,
            height: 2,
            format: PixelFormat::Mono10,
        };
        board.write(1, PIXEL_FORMAT, expected.format).unwrap();
        board.start_checked(1, BUFFERS, expected).unwrap();
        board.stop(1).unwrap();

        // Both formats occupy two bytes per pixel.
        let key = (1, "PixelFormat".into());
        sim.state()
            .stuck
            .insert(key.clone(), Raw::Text("Mono12".into()));
        sim.take_steps();
        assert_eq!(
            board.start_checked(1, BUFFERS, expected),
            Err(Error::LayoutMismatch {
                channel: 1,
                expected,
                actual: ImageLayout {
                    format: PixelFormat::Mono12,
                    ..expected
                },
            })
        );
        assert_eq!(sim.take_steps(), []);
        board.stop(1).unwrap();

        sim.state().stuck.remove(&key);
        board.start_checked(1, BUFFERS, expected).unwrap();
        assert_eq!(memory_steps(&sim), ["start DMA 1"]);
        sim.deliver(1, &[1; 16]);
        assert_eq!(image(&board, 1).format(), expected.format);
        board.close().unwrap();
        sim.assert_released();
    }

    #[test]
    fn a_rejected_dma_layout_allocates_nothing() {
        let (sim, board) = board();
        sim.state()
            .stuck
            .insert((1, "BufferHeight".into()), Raw::Word(1));
        sim.take_steps();
        assert_eq!(
            board.start(1, BUFFERS),
            Err(Error::Readback {
                channel: 1,
                parameter: "DmaHeight",
                requested: Value::Int(2),
                actual: Value::Int(1),
                tolerance: None,
            })
        );
        let steps = sim.take_steps();
        assert!(
            steps
                .iter()
                .all(|step| step.operation == Operation::WriteParameter)
        );
        assert_eq!(board.lost(1), Err(Error::NotAcquiring { channel: 1 }));
    }

    #[test]
    fn a_start_is_refused_unless_the_timeout_of_the_driver_is_off() {
        let (sim, board) = board();
        let stuck = |seconds| {
            let key = (1, "FG_TIMEOUT".into());
            sim.state().stuck.insert(key, Raw::Int(seconds));
        };
        let requested = Value::Int(2_147_483_646);
        for seconds in [0, 3, 1_000_000, 2_147_483_647] {
            stuck(seconds);
            assert_eq!(
                board.start(1, BUFFERS),
                Err(Error::Readback {
                    channel: 1,
                    parameter: "FG_TIMEOUT",
                    requested: requested.clone(),
                    actual: Value::Int(seconds),
                    tolerance: None,
                })
            );
        }
        sim.state().stuck.clear();
        let timeout = |operation| fault(operation, Library::Fglib5, -2070);
        sim.fail_parameter(Operation::WriteParameter, 1, "FG_TIMEOUT", -2070);
        assert_eq!(
            board.start(1, BUFFERS),
            Err(Error::Rejected {
                channel: 1,
                parameter: "FG_TIMEOUT",
                requested,
                fault: timeout(Operation::WriteParameter),
            })
        );
        sim.heal();
        sim.fail_parameter(Operation::ReadParameter, 1, "FG_TIMEOUT", -2070);
        assert_eq!(
            board.start(1, BUFFERS),
            Err(Error::Unreadable {
                channel: 1,
                parameter: "FG_TIMEOUT",
                fault: timeout(Operation::ReadParameter),
            })
        );
        let steps = sim.take_steps();
        let started = [Operation::AllocateBuffers, Operation::StartDma];
        assert!(steps.iter().all(|step| !started.contains(&step.operation)));

        // Every start checks again, not only the first one.
        sim.heal();
        board.start(1, BUFFERS).unwrap();
        board.stop(1).unwrap();
        stuck(3);
        assert!(board.start(1, BUFFERS).is_err());
        board.close().unwrap();
        sim.assert_released();
    }

    /// Only the steps that concern the memory of images.
    fn memory_steps(sim: &Simulated) -> Vec<String> {
        let mut steps = summary(&sim.take_steps());
        steps.retain(|step| step.ends_with("DMA buffers") || step.starts_with("start DMA"));
        steps
    }

    #[test]
    fn a_restart_with_the_same_layout_uses_the_same_buffers_at_once() {
        let (sim, board) = board();
        board.write(1, PIXEL_FORMAT, PixelFormat::Mono10).unwrap();
        board.start(1, BUFFERS).unwrap();
        sim.deliver(1, &[1; 16]);
        sim.take_steps();
        let begin = Instant::now();
        board.stop(1).unwrap();
        // Another format with images of the same length.
        board.write(1, PIXEL_FORMAT, PixelFormat::Mono12).unwrap();
        board.start(1, BUFFERS).unwrap();
        assert!(begin.elapsed() < Duration::from_millis(100));
        assert_eq!(memory_steps(&sim), ["start DMA 1"]);

        assert!(board.try_image(1).unwrap().is_none());
        for _ in 0..BUFFERS {
            sim.deliver(1, &[2; 16]);
        }
        let image = image(&board, 1);
        assert_eq!((image.frame().number, image.raw()), (1, &[2; 16][..]));
        assert_eq!(image.format(), PixelFormat::Mono12);
        drop(image);
        board.close().unwrap();
        sim.assert_released();
    }

    #[test]
    fn a_restart_with_another_layout_frees_the_old_buffers_after_a_pause() {
        for (before, format, buffers) in [
            (3, PixelFormat::Mono12, 3),
            (3, PixelFormat::Mono8, 4),
            // As many bytes in total.
            (4, PixelFormat::Mono12, 2),
        ] {
            let (sim, board) = board();
            board.start(1, before).unwrap();
            board.stop(1).unwrap();
            let stopped = Instant::now();
            board.write(1, PIXEL_FORMAT, format).unwrap();
            sim.take_steps();
            board.start(1, buffers).unwrap();
            assert!(stopped.elapsed() >= Duration::from_millis(99));
            assert_eq!(
                memory_steps(&sim),
                ["free DMA buffers", "allocate DMA buffers", "start DMA 1"]
            );
            board.close().unwrap();
            sim.assert_released();
        }
    }

    #[test]
    fn buffers_are_not_freed_while_the_camera_may_still_send() {
        let silent = on_channel(Operation::StopCamera, Library::SisoGenicam, -1015);
        let failed = Err(Error::Cleanup {
            cause: None,
            failures: vec![silent.clone()],
        });
        let board = || {
            let (sim, board) = running_board();
            sim.fail(Operation::StopCamera, 1, -1015);
            assert_eq!(board.stop(1), failed);
            // Neither a stop nor a start forgets it.
            assert_eq!(board.stop(1), failed);
            board.write(1, PIXEL_FORMAT, PixelFormat::Mono12).unwrap();
            assert_eq!(board.start(1, BUFFERS), Err(silent.clone()));
            assert_eq!(sim.allocated(), 1);
            sim.take_steps();
            (sim, board)
        };

        // It never answers again: the memory stays until the process ends.
        let (sim, lost) = board();
        assert_eq!(lost.close(), failed);
        assert_eq!(summary(&sim.take_steps()), ["stop the camera 1"]);
        assert_eq!(sim.allocated(), 1);
        assert_eq!(sim.state().violations, Vec::<String>::new());
        let reopened = Board::open_with(sim.clone(), None, &[]);
        assert!(matches!(
            reopened.err().map(Error::from),
            Some(Error::BoardUnusable { .. })
        ));

        // A start that succeeds has seen the camera confirm its stop first.
        let (sim, restarted) = board();
        sim.heal();
        restarted.start(1, BUFFERS).unwrap();
        assert_eq!(summary(&sim.take_steps())[0], "stop the camera 1");
        restarted.close().unwrap();
        sim.assert_released();

        // So has a release.
        let (sim, closed) = board();
        sim.heal();
        closed.close().unwrap();
        sim.assert_released();
    }

    #[test]
    fn the_pause_before_freeing_counts_from_a_late_stop_of_the_camera() {
        let pause = Duration::from_millis(100);
        for closes in [false, true] {
            let (sim, board) = running_board();
            sim.fail(Operation::StopCamera, 1, -1015);
            board.stop(1).unwrap_err();
            std::thread::sleep(pause + pause / 2);
            sim.heal();
            let begin = Instant::now();
            if !closes {
                board.start(1, BUFFERS + 1).unwrap();
                assert!(begin.elapsed() >= pause);
            }
            board.close().unwrap();
            assert!(begin.elapsed() >= pause);
            sim.assert_released();
        }
    }

    #[test]
    fn the_pause_before_freeing_counts_from_a_late_stop_of_dma() {
        let (sim, board) = running_board();
        let channel = board.channel(1).unwrap();
        std::thread::scope(|scope| {
            // Lets the camera stop, but not yet DMA.
            let stream = lock(&channel.stream);
            let stopping = scope.spawn(|| board.stop_channel(channel, &mut lock(&channel.control)));
            sim.await_steps(Operation::StopCamera, 1);
            std::thread::sleep(Duration::from_millis(80));
            drop(stream);
            assert_eq!(stopping.join().unwrap(), []);
        });
        // The simulated board notices buffers that are freed too early.
        board.start(1, BUFFERS + 1).unwrap();
        board.close().unwrap();
        sim.assert_released();
    }

    /// The error after DMA of channel 0 did not stop.
    fn unusable() -> Error {
        Error::BoardUnusable {
            cause: Box::new(Error::Driver {
                channel: Some(0),
                fault: fault(Operation::StopDma, Library::Fglib5, -2042),
            }),
        }
    }

    /// Channel 0 runs and cannot stop. Channel 1 has other buffers than its next start needs.
    fn board_that_cannot_stop() -> (Arc<Simulated>, Board) {
        let (sim, board) = running_board();
        board.stop(1).unwrap();
        board.start(0, BUFFERS).unwrap();
        sim.fail(Operation::StopDma, 0, -2042);
        (sim, board)
    }

    /// None of this may wait for a call that another thread makes.
    fn make_safe(board: &Board) {
        for channel in [0, 1] {
            board
                .write(channel, TRIGGER_STATE, TriggerState::SyncStop)
                .unwrap();
            board.counter(channel, Counter::PulsesOut).unwrap();
        }
        board.write(0, FRONT_OUTPUT_0, FrontOutput::Ground).unwrap();
    }

    #[test]
    fn a_start_ends_before_the_next_step_if_another_channel_fails_to_stop() {
        for (held, writes, last) in [
            (Operation::StopCamera, 0, None),
            // Only the write that was in progress.
            (Operation::WriteParameter, 1, None),
            (Operation::AllocateBuffers, 0, Some("allocate DMA buffers")),
        ] {
            let (sim, board) = board_that_cannot_stop();
            if held == Operation::StopCamera {
                // The start has to stop the camera first.
                lock(&board.channel(1).unwrap().control).camera = Sending::Possible;
            }
            std::thread::scope(|scope| {
                let hold = sim.hold(held);
                let start = scope.spawn(|| board.start(1, BUFFERS + 1));
                hold.reached();
                make_safe(&board);
                // Does not wait for the slow call.
                board.stop(0).unwrap_err();
                sim.take_steps();
                drop(hold);
                assert_eq!(start.join().unwrap(), Err(unusable()));
            });
            assert_eq!(sim.count_steps(Operation::WriteParameter), writes, "{held}");
            assert_eq!(memory_steps(&sim), Vec::from_iter(last));
            assert_eq!(sim.allocated(), 2);
            board.close().unwrap_err();
            assert_eq!(sim.allocated(), 2, "nothing is freed any more");
        }
    }

    #[test]
    fn a_start_checks_the_board_before_its_last_setting_too() {
        let (sim, board) = board_that_cannot_stop();
        sim.take_steps();
        std::thread::scope(|scope| {
            let mut hold = sim.hold(Operation::WriteParameter);
            let start = scope.spawn(|| board.start(1, BUFFERS + 1));
            hold.reached();
            for _ in 1..5 {
                let next = sim.hold(Operation::WriteParameter);
                drop(std::mem::replace(&mut hold, next));
                hold.reached();
            }
            // During the fifth write. Only that of `FG_TIMEOUT` is left.
            board.stop(0).unwrap_err();
            drop(hold);
            assert_eq!(start.join().unwrap(), Err(unusable()));
        });
        assert_eq!(sim.count_steps(Operation::WriteParameter), 5);
        board.close().unwrap_err();
    }

    #[test]
    fn a_failed_stop_returns_when_nothing_starts_or_is_freed_any_more() {
        for (held, started) in [
            (Operation::FreeBuffers, Err(unusable())),
            (Operation::StartDma, Err(unusable())),
            // Nothing is left to refuse. The start came before the failed stop.
            (Operation::StartCamera, Ok(())),
        ] {
            let (sim, board) = board_that_cannot_stop();
            std::thread::scope(|scope| {
                let hold = sim.hold(held);
                let start = scope.spawn(|| board.start(1, BUFFERS + 1));
                hold.reached();
                let stop = scope.spawn(|| board.stop(0));
                let limit = late();
                while board.driver.ownership().usable().is_ok() {
                    assert!(Instant::now() < limit, "the stop did not fail");
                    std::thread::yield_now();
                }
                make_safe(&board);
                // The driver accepts the second try, but the board stays unusable.
                sim.heal();
                let again = scope.spawn(|| board.stop(0));
                std::thread::sleep(Duration::from_millis(50));
                for stop in [&stop, &again] {
                    assert!(!stop.is_finished(), "{held} can still happen");
                }
                drop(hold);
                for stop in [stop, again] {
                    let failures = vec![unusable()];
                    let cause = None;
                    assert_eq!(
                        stop.join().unwrap(),
                        Err(Error::Cleanup { cause, failures })
                    );
                }
                sim.take_steps();
                assert_eq!(start.join().unwrap(), started);
                assert_eq!(sim.take_steps(), [], "{held}");
            });
            board.close().unwrap_err();
        }
    }

    #[test]
    fn a_stop_that_succeeds_does_not_wait_for_another_channel() {
        let (sim, board) = running_board();
        std::thread::scope(|scope| {
            let hold = sim.hold(Operation::StartCamera);
            let start = scope.spawn(|| board.start(0, BUFFERS));
            hold.reached();
            let stop = scope.spawn(|| board.stop(1));
            let limit = late();
            while !stop.is_finished() {
                assert!(Instant::now() < limit, "the stop waits for the start");
                std::thread::yield_now();
            }
            stop.join().unwrap().unwrap();
            drop(hold);
            start.join().unwrap().unwrap();
        });
        board.close().unwrap();
        sim.assert_released();
    }

    #[test]
    fn a_failed_stop_returns_when_no_signal_starts_any_more() {
        let trigger = |board: &Board| {
            board
                .write(1, TRIGGER_STATE, TriggerState::Active)
                .map(drop)
        };
        let output = |board: &Board| {
            board
                .write(1, FRONT_OUTPUT_1, FrontOutput::FrontInput1)
                .map(drop)
        };
        for begin in [trigger, output] {
            let (sim, board) = board_that_cannot_stop();
            std::thread::scope(|scope| {
                let hold = sim.hold(Operation::WriteParameter);
                let written = scope.spawn(|| begin(&board));
                hold.reached();
                let stop = scope.spawn(|| board.stop(0));
                sim.await_steps(Operation::StopDma, 2);
                std::thread::sleep(Duration::from_millis(50));
                assert!(!stop.is_finished(), "a signal can still start");
                drop(hold);
                stop.join().unwrap().unwrap_err();
                written.join().unwrap().unwrap();
                assert_eq!(begin(&board), Err(unusable()));
            });
        }
    }

    #[test]
    fn dma_that_ended_by_itself_is_stopped_but_reported() {
        let ended = on_channel(Operation::StopDma, Library::Fglib5, -3010);
        let failed = Err(Error::Cleanup {
            cause: None,
            failures: vec![ended],
        });
        let (sim, board) = running_board();
        sim.end_dma(1);
        assert_eq!(board.stop(1), failed);
        board.stop(1).unwrap();
        board.start(1, BUFFERS).unwrap();
        board.close().unwrap();
        sim.assert_released();

        let (sim, board) = running_board();
        sim.end_dma(1);
        assert_eq!(board.close(), failed);
        assert_eq!(sim.allocated(), 0);
    }

    #[test]
    fn a_failed_dma_stop_frees_nothing_and_makes_the_board_unusable() {
        let (sim, board) = running_board();
        board.start(0, BUFFERS).unwrap();
        sim.fail(Operation::StopDma, 1, -2042);
        sim.take_steps();
        let unusable = Error::BoardUnusable {
            cause: Box::new(on_channel(Operation::StopDma, Library::Fglib5, -2042)),
        };
        let failed = Err(Error::Cleanup {
            cause: None,
            failures: vec![unusable.clone()],
        });
        assert_eq!(board.stop(1), failed);
        assert_eq!(
            summary(&sim.take_steps()),
            ["stop the camera 1", "stop DMA 1"]
        );

        assert_eq!(board.try_image(0).map(drop), Err(unusable.clone()));
        assert_eq!(board.wait_image(0, late()).map(drop), Err(unusable.clone()));
        assert_eq!(board.start(1, BUFFERS), Err(unusable.clone()));
        for state in [TriggerState::Active, TriggerState::SyncStop] {
            let written = board.write(0, TRIGGER_STATE, state);
            let stops = state == TriggerState::SyncStop;
            assert_eq!(written.is_ok(), stops);
        }
        assert_eq!(sim.take_steps().len(), 1);

        // A repeated stop may succeed, but does not bring the board back.
        sim.heal();
        assert_eq!(board.stop(1), failed);
        assert_eq!(board.stop(0), failed);
        assert_eq!(board.close(), failed);
        let steps = summary(&sim.take_steps());
        assert_eq!(steps, ["stop DMA 1", "stop the camera 0", "stop DMA 0"]);
        assert_eq!(sim.allocated(), 2);
        let reopened = Board::open_with(sim.clone(), None, &[]);
        assert_eq!(reopened.err().map(Error::from), Some(unusable));
        assert_eq!(sim.take_steps(), []);
    }

    #[test]
    fn an_unusable_board_can_only_be_made_safe() {
        let (sim, board) = running_board();
        board.write(1, TRIGGER_STATE, TriggerState::Active).unwrap();
        let output = FrontOutput::Generator(Generator::B);
        board.write(1, FRONT_OUTPUT_0, output).unwrap();
        sim.fail(Operation::StopDma, 1, -2042);
        board.stop(1).unwrap_err();
        let unusable = Error::BoardUnusable {
            cause: Box::new(on_channel(Operation::StopDma, Library::Fglib5, -2042)),
        };
        sim.take_steps();
        let active = TriggerState::Active;
        for refused in [
            board.write(1, FRONT_OUTPUT_1, output).map(drop),
            board
                .write(1, FRONT_OUTPUT_1, FrontOutput::FrontInput1)
                .map(drop),
            board.write(1, TRIGGER_STATE, active).map(drop),
            board.write(0, TRIGGER_STATE, active).map(drop),
            // Even of a channel that is stopped.
            board.write(0, GAIN, 1.).map(drop),
            board.start(0, BUFFERS),
            board.start(1, BUFFERS),
            board.enable_missed_events(0),
        ] {
            assert_eq!(refused, Err(unusable.clone()));
        }
        assert_eq!(sim.take_steps(), [], "nothing reached the board");

        let ground = FrontOutput::Ground;
        assert_eq!(board.write(1, FRONT_OUTPUT_0, ground), Ok(ground));
        let stop = TriggerState::SyncStop;
        assert_eq!(board.write(1, TRIGGER_STATE, stop), Ok(stop));
        assert_eq!(
            board.read(1, FRONT_OUTPUT_0),
            Ok(Reading::Known(FrontOutput::Ground))
        );
        assert_eq!(board.read(1, TRIGGER_STATE), Ok(Reading::Known(stop)));
        assert_eq!(board.read(1, GAIN), Ok(0.));
        assert_eq!(board.read(1, FRONT_INPUTS), Ok(0));
        board.counter(1, Counter::PulsesOut).unwrap();
        // Nothing is left to undo but DMA.
        sim.take_steps();
        board.close().unwrap_err();
        assert_eq!(summary(&sim.take_steps()), ["stop DMA 1"]);
    }

    #[test]
    fn a_failed_dma_stop_at_release_keeps_the_board_open() {
        for dropped in [false, true] {
            let (sim, board) = running_board();
            board.start(0, BUFFERS).unwrap();
            board
                .write(0, FRONT_OUTPUT_0, FrontOutput::FrontInput1)
                .unwrap();
            board.write(1, TRIGGER_STATE, TriggerState::Active).unwrap();
            sim.fail(Operation::StopDma, 1, -2042);
            sim.take_steps();
            let unusable = Error::BoardUnusable {
                cause: Box::new(on_channel(Operation::StopDma, Library::Fglib5, -2042)),
            };
            if dropped {
                drop(board);
            } else {
                assert_eq!(
                    board.close(),
                    Err(Error::Cleanup {
                        cause: None,
                        failures: vec![unusable.clone()],
                    })
                );
            }
            assert_eq!(
                summary(&sim.take_steps()),
                [
                    "write a parameter 1: TriggerState TriggerState(SyncStop)",
                    "write a parameter 0: FrontOutput0 FrontOutput(Ground)",
                    "stop the camera 1",
                    "stop DMA 1",
                    "stop the camera 0",
                    "stop DMA 0",
                ]
            );
            let reopened = Board::open_with(sim.clone(), None, &[]);
            assert_eq!(reopened.err().map(Error::from), Some(unusable));
        }
    }

    #[test]
    fn buffers_that_cannot_be_freed_keep_the_board_open() {
        let (sim, board) = running_board();
        sim.fail(Operation::FreeBuffers, None, -2100);
        sim.take_steps();
        assert_eq!(
            board.close(),
            Err(Error::Cleanup {
                cause: None,
                failures: vec![on_channel(Operation::FreeBuffers, Library::Fglib5, -2100)],
            })
        );
        assert_eq!(
            summary(&sim.take_steps()),
            ["stop the camera 1", "stop DMA 1", "free DMA buffers"]
        );
        let reopened = Board::open_with(sim.clone(), None, &[]);
        assert!(matches!(
            reopened.err().map(Error::from),
            Some(Error::BoardUnusable { .. })
        ));
    }

    #[test]
    fn buffers_that_were_not_freed_are_freed_by_the_next_start() {
        let (sim, board) = running_board();
        board.stop(1).unwrap();
        sim.fail(Operation::FreeBuffers, None, -2100);
        assert_eq!(
            board.start(1, BUFFERS + 1),
            Err(on_channel(Operation::FreeBuffers, Library::Fglib5, -2100))
        );
        sim.heal();
        board.start(1, BUFFERS + 1).unwrap();
        assert_eq!(sim.allocated(), 1);
        board.close().unwrap();
        sim.assert_released();
    }

    #[test]
    fn lost_images_are_counted_and_leave_a_gap_on_their_channel_only() {
        let (sim, board) = running_board();
        board.start(0, BUFFERS).unwrap();
        let frame = |channel| {
            let Frame {
                number,
                missing_before,
                lost_since_start,
                ..
            } = image(&board, channel).frame();
            (number, missing_before, lost_since_start)
        };
        for _ in 0..BUFFERS + 2 {
            sim.deliver(1, &IMAGE);
        }
        sim.deliver(0, &IMAGE);
        assert_eq!([0, 1].map(|channel| board.lost(channel)), [Ok(0), Ok(2)]);
        // Images 4 and 5 are lost already, but the gap comes later.
        assert_eq!(
            [(); 3].map(|()| frame(1)),
            [(1, 0, 2), (2, 0, 2), (3, 0, 2)]
        );
        // The driver had directed image 6 to its spare buffer.
        sim.deliver(1, &IMAGE);
        assert!(board.try_image(1).unwrap().is_none());
        assert_eq!(board.lost(1), Ok(3));
        sim.deliver(1, &IMAGE);
        sim.deliver(1, &IMAGE);
        assert_eq!([(); 2].map(|()| frame(1)), [(7, 3, 3), (8, 0, 3)]);
        assert_eq!(frame(0), (1, 0, 0));
    }

    #[test]
    fn a_damaged_delivery_is_refused_and_its_buffer_returned() {
        let correct = Metadata::default;
        let discontinuity = |actual| Error::Discontinuity {
            channel: 1,
            previous: 1,
            actual,
        };
        for (metadata, expected) in [
            (
                Metadata {
                    number: Some(1),
                    ..correct()
                },
                discontinuity(1),
            ),
            (
                Metadata {
                    number: Some(0),
                    ..correct()
                },
                discontinuity(0),
            ),
            (
                Metadata {
                    bytes: Some(7),
                    ..correct()
                },
                Error::TransferSize {
                    channel: 1,
                    number: 2,
                    expected: 8,
                    actual: 7,
                },
            ),
            (
                Metadata {
                    bytes: Some(9),
                    ..correct()
                },
                Error::TransferSize {
                    channel: 1,
                    number: 2,
                    expected: 8,
                    actual: 9,
                },
            ),
            (
                Metadata {
                    ticks: Some(0),
                    ..correct()
                },
                Error::MissingTimestamp {
                    channel: 1,
                    number: 2,
                },
            ),
        ] {
            let (sim, board) = running_board();
            sim.deliver(1, &IMAGE);
            drop(image(&board, 1));
            sim.deliver_with(1, &IMAGE, metadata);
            sim.deliver(1, &IMAGE);
            assert_eq!(board.try_image(1).map(drop), Err(expected));
            // The next image tells that one is missing.
            assert_eq!(image(&board, 1).frame().missing_before, 1);
            for _ in 0..BUFFERS {
                sim.deliver(1, &IMAGE);
            }
            assert_eq!(board.lost(1), Ok(0), "all buffers are back");
            board.close().unwrap();
            sim.assert_released();
        }
    }

    #[test]
    fn a_buffer_that_does_not_go_back_is_reported_once() {
        let returned = Error::BufferNotReturned {
            channel: 1,
            fault: fault(Operation::ReturnBuffer, Library::Fglib5, -9),
        };
        let board = || {
            let (sim, board) = running_board();
            sim.fail(Operation::ReturnBuffer, 1, -9);
            sim.deliver(1, &IMAGE);
            (sim, board)
        };

        let (sim, released) = board();
        assert_eq!(image(&released, 1).release(), Err(returned.clone()));
        released.stop(1).unwrap();
        released.close().unwrap();
        sim.assert_released();

        // A destructor cannot return an error, so the next call for the channel does.
        let (sim, taken) = board();
        drop(image(&taken, 1));
        assert_eq!(taken.try_image(1).map(drop), Err(returned.clone()));
        assert!(taken.try_image(1).unwrap().is_none());
        taken.close().unwrap();
        sim.assert_released();

        let failed = Err(Error::Cleanup {
            cause: None,
            failures: vec![returned.clone()],
        });
        let (sim, stopped) = board();
        drop(image(&stopped, 1));
        assert_eq!(stopped.stop(1), failed);
        stopped.stop(1).unwrap();
        stopped.close().unwrap();
        sim.assert_released();

        let (_sim, closed) = board();
        drop(image(&closed, 1));
        assert_eq!(closed.close(), failed);

        // The image itself was refused as well.
        let (sim, refused) = board();
        sim.fail(Operation::LocateImage, 1, -10);
        let cause = on_channel(Operation::LocateImage, Library::Fglib5, -10);
        assert_eq!(
            refused.try_image(1).map(drop),
            Err(Error::Cleanup {
                cause: Some(Box::new(cause)),
                failures: vec![returned],
            })
        );
    }

    #[test]
    fn every_failing_read_of_an_image_is_reported() {
        for operation in [
            Operation::ReadStatus,
            Operation::TakeImage,
            Operation::ReadImageField,
            Operation::LocateImage,
        ] {
            let (sim, board) = running_board();
            sim.deliver(1, &IMAGE);
            sim.fail(operation, 1, -2030);
            let failed = Err(on_channel(operation, Library::Fglib5, -2030));
            assert_eq!(board.try_image(1).map(drop), failed);
            sim.deliver(1, &IMAGE);
            assert_eq!(board.wait_image(1, late()).map(drop), failed);
            // A failed call keeps no buffer.
            sim.heal();
            board.stop(1).unwrap();
            board.close().unwrap();
            sim.assert_released();
        }
        // The count of lost images is read after the image was taken, or a loss in between
        // would be left out.
        let (sim, board) = running_board();
        sim.deliver(1, &IMAGE);
        sim.fail(Operation::TakeImage, 1, -2030);
        let before = sim.count_steps(Operation::ReadStatus);
        board.try_image(1).unwrap_err();
        assert_eq!(sim.count_steps(Operation::ReadStatus), before + 1);

        for field in ["Number", "Bytes", "Ticks"] {
            let (sim, board) = running_board();
            sim.deliver(1, &IMAGE);
            sim.fail_parameter(Operation::ReadImageField, 1, field, -2030);
            assert!(board.try_image(1).is_err(), "{field}");
        }
        let (sim, board) = running_board();
        sim.deliver(1, &IMAGE);
        sim.fail_parameter(Operation::ReadStatus, 1, "Lost", -2030);
        assert!(board.try_image(1).is_err());
    }

    #[test]
    fn numbers_start_again_after_a_restart() {
        let (sim, board) = running_board();
        for _ in 0..2 {
            sim.deliver(1, &IMAGE);
            assert_eq!(image(&board, 1).frame().number, 1);
            board.stop(1).unwrap();
            board.start(1, BUFFERS).unwrap();
        }
    }

    #[test]
    fn a_layout_without_images_is_refused() {
        let (sim, board) = board();
        sim.state().stuck.insert((1, "Height".into()), Raw::Int(0));
        assert_eq!(board.read(1, HEIGHT), Ok(0));
        assert_eq!(
            board.start(1, BUFFERS),
            Err(Error::InvalidLayout {
                channel: 1,
                width: 4,
                height: 0,
                buffers: BUFFERS,
            })
        );
    }

    #[test]
    fn layouts_are_checked_before_memory_is_requested() {
        let layout = |width, height, format, buffers| {
            Layout::new(width, height, format, buffers).map(|layout| (layout.bytes, layout.total))
        };
        assert_eq!(layout(4, 3, PixelFormat::Mono8, 2), Some((12, 24)));
        assert_eq!(layout(4, 3, PixelFormat::Mono10, 5), Some((24, 120)));
        for (width, height, buffers) in [
            (-4, 3, 2),
            (4, 0, 2),
            (4, 3, 1),
            (1 << 32, 3, 2),
            (0xffff_ffff, 0xffff_ffff, 2),
        ] {
            assert_eq!(layout(width, height, PixelFormat::Mono12, buffers), None);
        }
    }

    #[test]
    fn every_pixel_value_is_unpacked() {
        for (format, shift) in [(PixelFormat::Mono10, 6), (PixelFormat::Mono12, 4)] {
            for value in 0..=u16::MAX >> shift {
                let mut out = [0; 2];
                unpack(&(value << shift).to_le_bytes(), &mut out, format);
                assert_eq!(u16::from_ne_bytes(out), value);
            }
        }
    }
}
