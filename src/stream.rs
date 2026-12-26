use crate::board::{Board, Channel, Control, lock};
use crate::driver::{Applet, Buffers, ImageField, NO_TIMEOUT, Status, Symbol, TRANSFER_NOT_ACTIVE};
use crate::error::{Error, Result, Value};
use crate::parameter::{
    self, BitAlignment, BufferFormat, LinkFormat, PixelFormat, Reading, TriggerState,
};

/// Acquisition on one channel, from the allocation of its buffers until they are free.
pub(crate) struct Stream {
    buffers: Buffers,
    layout: Layout,
    /// Number of the last delivered image, 0 before the first.
    last: u64,
    /// The start has succeeded and no stop was requested.
    delivering: bool,
    /// The driver may write into the buffers, so they must stay.
    dma_running: bool,
}

/// One delivered image.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Frame {
    /// Counts the images of this acquisition from 1, with 64 bits.
    pub number: u64,
    /// When the image was transferred, in ticks of [`Board::frequency`], with 64 bits.
    pub ticks: u64,
    pub bytes: usize,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Layout {
    width: u32,
    height: u32,
    format: PixelFormat,
    /// Bytes of one image.
    bytes: usize,
    /// Bytes of all buffers.
    total: usize,
}

impl Layout {
    /// `None` if there is no such image or its buffers have no address space.
    fn new(width: i64, height: i64, format: PixelFormat, buffers: u32) -> Option<Self> {
        let width = u32::try_from(width).ok().filter(|width| *width > 0)?;
        let height = u32::try_from(height).ok().filter(|height| *height > 0)?;
        let bytes = usize::try_from(width)
            .ok()?
            .checked_mul(usize::try_from(height).ok()?)?
            .checked_mul(format.bytes())?;
        // The driver keeps one buffer in use, so a single one could never be read.
        let total = usize::try_from(buffers)
            .ok()
            .filter(|buffers| *buffers >= 2)?
            .checked_mul(bytes)
            .filter(|total| isize::try_from(*total).is_ok())?;
        Some(Self {
            width,
            height,
            format,
            bytes,
            total,
        })
    }
}

impl Board {
    /// Starts endless acquisition into `buffers` images of DMA memory.
    ///
    /// Triggers must be stopped, on this channel and on the one whose generator the
    /// camera listens to, and stay stopped during the call. After an error call
    /// [`Board::stop`], which undoes a partial start.
    pub fn start(&self, channel: u32, buffers: u32) -> Result<()> {
        let channel = self.channel(channel)?;
        let dma = channel.camera.dma;
        let mut control = lock(&channel.control);
        let mut stream = lock(&channel.stream);
        self.driver.ownership().usable()?;
        if stream.is_some() {
            return Err(Error::Acquiring { channel: dma });
        }
        self.require_stopped_triggers(channel)?;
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
        self.configure_buffers(channel, &layout)?;
        self.disable_timeout(channel)?;

        let allocated = self
            .driver
            .allocate_buffers(self.grabber(), layout.total, buffers)
            .map_err(|fault| fault.on(dma))?;
        // What may run is noted before each call, because it may run after a failed one.
        let stream = stream.insert(Stream {
            buffers: allocated,
            layout,
            last: 0,
            delivering: false,
            dma_running: true,
        });
        // The grabber must listen before the camera sends, or it may start in the
        // middle of an image.
        self.driver
            .start_dma(self.grabber(), dma, &stream.buffers)
            .map_err(|fault| fault.on(dma))?;
        control.camera_running = true;
        self.driver
            .start_camera(&channel.handle)
            .map_err(|fault| fault.on(dma))?;
        stream.delivering = true;
        Ok(())
    }

    /// Checks the channel's own generator and the one that its camera listens to.
    fn require_stopped_triggers(&self, channel: &Channel) -> Result<()> {
        let dma = channel.camera.dma;
        let source = self.load(channel, parameter::LINK_TRIGGER_SOURCE)?;
        let feeding = source.known().map(|source| source.0.channel());
        let stopped = self
            .driver
            .code(Symbol::TriggerState(TriggerState::SyncStop));
        for generator in [Some(dma), feeding].into_iter().flatten() {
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
                    channel: dma,
                    generator,
                });
            }
        }
        Ok(())
    }

    fn configure_buffers(&self, channel: &Channel, layout: &Layout) -> Result<()> {
        use parameter::buffer;
        let format = match layout.format {
            PixelFormat::Mono8 => BufferFormat::Gray8,
            PixelFormat::Mono10 | PixelFormat::Mono12 => BufferFormat::Gray16,
        };
        self.store(channel, buffer::FORMAT, format)?;
        self.store(channel, buffer::PIXEL_FORMAT, LinkFormat(layout.format))?;
        self.store(channel, buffer::BIT_ALIGNMENT, BitAlignment::Left)?;
        self.store(channel, buffer::WIDTH, layout.width)?;
        self.store(channel, buffer::HEIGHT, layout.height)?;
        Ok(())
    }

    /// Makes sure that the driver waits forever for the next image.
    fn disable_timeout(&self, channel: &Channel) -> Result<()> {
        let dma = channel.camera.dma;
        let parameter = "FG_TIMEOUT";
        let requested = Value::Int(NO_TIMEOUT.into());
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

    /// Stops acquisition and frees the buffers with all images that were not copied.
    /// Does nothing on a stopped channel.
    ///
    /// The camera and DMA are both stopped, whichever fails. Calling this again repeats
    /// what failed.
    ///
    /// If DMA does not stop, the driver may still write into the buffers. The error then
    /// contains [`Error::BoardUnusable`], no buffer of the board is freed any more, and
    /// only the end of the process gives the board back.
    pub fn stop(&self, channel: u32) -> Result<()> {
        let channel = self.channel(channel)?;
        let mut failures = self.stop_channel(channel, &mut lock(&channel.control));
        self.add_unusable(&mut failures);
        Error::from_failures(failures)
    }

    pub(crate) fn stop_channel(&self, channel: &Channel, control: &mut Control) -> Vec<Error> {
        let dma = channel.camera.dma;
        let mut failures = vec![];
        failures.extend(self.stop_camera(channel, control).err());
        let mut slot = lock(&channel.stream);
        let Some(stream) = slot.as_mut() else {
            return failures;
        };
        stream.delivering = false;
        if stream.dma_running {
            match self.driver.stop_dma(self.grabber(), dma, &stream.buffers) {
                Ok(()) => stream.dma_running = false,
                // It ended by itself or never started.
                Err(fault) if fault.code == TRANSFER_NOT_ACTIVE => stream.dma_running = false,
                Err(fault) => {
                    let cause = fault.on(dma);
                    self.driver.ownership().condemn(cause.clone());
                    failures.push(Error::BoardUnusable {
                        cause: Box::new(cause),
                    });
                }
            }
        }
        if !stream.dma_running && self.driver.ownership().usable().is_ok() {
            // SAFETY: DMA has stopped, and images are read only under the lock that is
            // held here. The handle is dropped after success.
            match unsafe { self.driver.free_buffers(self.grabber(), &stream.buffers) } {
                Ok(()) => *slot = None,
                Err(fault) => failures.push(fault.on(dma)),
            }
        }
        failures
    }

    /// Does nothing if the camera has confirmed its last stop.
    fn stop_camera(&self, channel: &Channel, control: &mut Control) -> Result<()> {
        if control.camera_running {
            self.driver
                .stop_camera(&channel.handle)
                .map_err(|fault| fault.on(channel.camera.dma))?;
            control.camera_running = false;
        }
        Ok(())
    }

    /// Completes a list of failures if the board is unusable for another reason.
    pub(crate) fn add_unusable(&self, failures: &mut Vec<Error>) {
        if let Err(unusable) = self.driver.ownership().usable()
            && !failures.contains(&unusable)
        {
            failures.push(unusable);
        }
    }

    /// Images discarded since the start because every buffer was occupied. The vendor
    /// does not document the width of the driver's counter.
    pub fn lost(&self, channel: u32) -> Result<u64> {
        let channel = self.channel(channel)?;
        let mut stream = lock(&channel.stream);
        let stream = running(stream.as_mut(), channel.camera.dma)?;
        self.status(channel, stream, Status::Lost)
    }

    /// Images that wait to be copied, or [`Error::LostImages`] once one was lost.
    pub fn ready(&self, channel: u32) -> Result<u64> {
        let channel = self.channel(channel)?;
        let mut stream = lock(&channel.stream);
        self.waiting(channel, running(stream.as_mut(), channel.camera.dma)?)
    }

    fn waiting(&self, channel: &Channel, stream: &Stream) -> Result<u64> {
        match self.status(channel, stream, Status::Lost)? {
            0 => self.status(channel, stream, Status::Waiting),
            count => Err(Error::LostImages {
                channel: channel.camera.dma,
                count,
            }),
        }
    }

    fn status(&self, channel: &Channel, stream: &Stream, status: Status) -> Result<u64> {
        let dma = channel.camera.dma;
        self.driver
            .status(self.grabber(), dma, &stream.buffers, status)
            .map_err(|fault| fault.on(dma))
    }

    /// Copies the next image, or returns `None` if there is none yet.
    ///
    /// Pixels above 8 bits arrive as native `u16` with the value in the low bits.
    /// `out` must have the size of one image. Its content is undefined after an error.
    pub fn try_copy(&self, channel: u32, out: &mut [u8]) -> Result<Option<Frame>> {
        let channel = self.channel(channel)?;
        let dma = channel.camera.dma;
        self.driver.ownership().usable()?;
        let mut stream = lock(&channel.stream);
        let stream = running(stream.as_mut(), dma)?;
        if out.len() != stream.layout.bytes {
            return Err(Error::DestinationSize {
                channel: dma,
                expected: stream.layout.bytes,
                actual: out.len(),
            });
        }
        if self.waiting(channel, stream)? == 0 {
            return Ok(None);
        }
        let index = self
            .driver
            .take_image(self.grabber(), dma, &stream.buffers, 0)
            .map_err(|fault| fault.on(dma))?;
        let delivery = self.copy_image(channel, stream, index, out);
        // SAFETY: The copy has ended, and nothing else reads this image.
        let returned = unsafe {
            self.driver
                .return_buffer(self.grabber(), dma, &stream.buffers, index)
        };
        match returned {
            Ok(()) => delivery.map(Some),
            Err(fault) => Err(Error::BufferNotReturned {
                channel: dma,
                delivery: delivery.map_err(Box::new),
                fault,
            }),
        }
    }

    fn copy_image(
        &self,
        channel: &Channel,
        stream: &mut Stream,
        index: i64,
        out: &mut [u8],
    ) -> Result<Frame> {
        let dma = channel.camera.dma;
        let field = |field| {
            self.driver
                .image_field(self.grabber(), dma, &stream.buffers, index, field)
                .map_err(|fault| fault.on(dma))
        };
        let number = field(ImageField::Number)?;
        let bytes = field(ImageField::Bytes)?;
        let ticks = field(ImageField::Ticks)?;
        if stream.last.checked_add(1) != Some(number) {
            return Err(Error::Discontinuity {
                channel: dma,
                previous: stream.last,
                actual: number,
            });
        }
        if bytes != stream.layout.bytes as u64 {
            return Err(Error::TransferSize {
                channel: dma,
                number,
                expected: stream.layout.bytes as u64,
                actual: bytes,
            });
        }
        if ticks == 0 {
            return Err(Error::MissingTimestamp {
                channel: dma,
                number,
            });
        }
        let image = self
            .driver
            .image(self.grabber(), dma, &stream.buffers, index)
            .map_err(|fault| fault.on(dma))?;
        // SAFETY: The transfer filled exactly one buffer of this size, and the driver
        // leaves it alone until it is returned after this copy.
        let pixels = unsafe { std::slice::from_raw_parts(image.as_ptr(), stream.layout.bytes) };
        unpack(pixels, out, stream.layout.format);
        stream.last = number;
        Ok(Frame {
            number,
            ticks,
            bytes: stream.layout.bytes,
        })
    }
}

fn running(stream: Option<&mut Stream>, channel: u32) -> Result<&mut Stream> {
    stream
        .filter(|stream| stream.delivering)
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
        FRONT_OUTPUT_0, FrontOutput, Generator, HEIGHT, LINK_TRIGGER_SOURCE, LinkTriggerSource,
        PIXEL_FORMAT, Raw, TRIGGER_STATE,
    };
    use crate::{Library, Operation};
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

    fn on_channel(operation: Operation, library: Library, code: i32) -> Error {
        Error::Driver {
            channel: Some(1),
            fault: fault(operation, library, code),
        }
    }

    #[test]
    fn images_arrive_in_order_with_their_metadata() {
        let (sim, board) = running_board();
        let mut out = [0; 8];
        assert_eq!(board.try_copy(1, &mut out), Ok(None));
        for round in 1..=3 * u64::from(BUFFERS) {
            let image = IMAGE.map(|pixel| pixel + 10 * round as u8);
            sim.deliver(1, &image);
            assert_eq!(board.ready(1), Ok(1));
            assert_eq!(
                board.try_copy(1, &mut out),
                Ok(Some(Frame {
                    number: round,
                    ticks: 1000 * round,
                    bytes: 8
                }))
            );
            assert_eq!(out, image);
        }
        board.close().unwrap();
        sim.assert_released();
    }

    #[test]
    fn a_start_configures_dma_and_starts_the_camera_last() {
        let (sim, board) = board();
        board.write(1, PIXEL_FORMAT, PixelFormat::Mono12).unwrap();
        sim.take_steps();
        board.start(1, BUFFERS).unwrap();
        assert_eq!(
            summary(&sim.take_steps()),
            [
                "write a parameter 1: BufferFormat BufferFormat(Gray16)",
                "write a parameter 1: LinkFormat LinkFormat(LinkFormat(Mono12))",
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

    #[test]
    fn a_start_is_refused_while_triggers_or_images_arrive() {
        let (sim, board) = board();
        board.write(1, TRIGGER_STATE, TriggerState::Active).unwrap();
        assert_eq!(
            board.start(1, BUFFERS),
            Err(Error::TriggersRunning {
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
                channel: 1,
                generator,
            })
        };
        assert_eq!(board.start(1, BUFFERS), running(0));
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
        board.start(1, BUFFERS).unwrap();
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

    #[test]
    fn a_stop_undoes_a_start_that_failed_at_any_step() {
        for (operation, library) in [
            (Operation::AllocateBuffers, Library::Fglib5),
            (Operation::StartDma, Library::Fglib5),
            (Operation::StartCamera, Library::SisoGenicam),
        ] {
            let (sim, board) = board();
            sim.fail(operation, None, -2040);
            let channel = Some(1);
            assert_eq!(
                board.start(1, BUFFERS),
                Err(Error::Driver {
                    channel,
                    fault: fault(operation, library, -2040),
                })
            );
            for channel in [0, 1] {
                assert_eq!(
                    board.try_copy(channel, &mut [0; 8]),
                    Err(Error::NotAcquiring { channel })
                );
            }
            sim.heal();
            board.stop(1).unwrap();
            board.start(1, BUFFERS).unwrap();
            board.close().unwrap();
            sim.assert_released();
        }
    }

    #[test]
    fn a_camera_that_does_not_confirm_its_stop_keeps_no_buffers() {
        let (sim, board) = running_board();
        sim.fail(Operation::StopCamera, 1, -1015);
        sim.take_steps();
        let silent = on_channel(Operation::StopCamera, Library::SisoGenicam, -1015);
        let failed = Err(Error::Cleanup {
            cause: None,
            failures: vec![silent.clone()],
        });
        assert_eq!(board.stop(1), failed);
        assert_eq!(
            summary(&sim.take_steps()),
            ["stop the camera 1", "stop DMA 1", "free DMA buffers"]
        );
        // It may still send, so neither a stop nor a start forgets it.
        assert_eq!(board.stop(1), failed);
        assert_eq!(board.start(1, BUFFERS), Err(silent));
        sim.take_steps();

        sim.heal();
        board.start(1, BUFFERS).unwrap();
        assert_eq!(summary(&sim.take_steps())[0], "stop the camera 1");
        board.close().unwrap();
        sim.assert_released();
    }

    #[test]
    fn dma_that_ended_by_itself_counts_as_stopped() {
        let (sim, board) = running_board();
        sim.end_dma(1);
        board.stop(1).unwrap();
        board.close().unwrap();
        sim.assert_released();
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

        assert_eq!(board.try_copy(0, &mut [0; 8]), Err(unusable.clone()));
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
        assert_eq!(reopened.err(), Some(unusable));
        assert_eq!(sim.take_steps(), []);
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
                    "write a parameter 1: FrontOutput0 FrontOutput(Ground)",
                    "stop the camera 1",
                    "stop DMA 1",
                    "stop the camera 0",
                    "stop DMA 0",
                ]
            );
            let reopened = Board::open_with(sim.clone(), None, &[]);
            assert_eq!(reopened.err(), Some(unusable));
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
        assert!(matches!(reopened.err(), Some(Error::BoardUnusable { .. })));
    }

    #[test]
    fn buffers_that_were_not_freed_are_freed_by_the_next_stop() {
        let (sim, board) = running_board();
        sim.fail(Operation::FreeBuffers, None, -2100);
        assert_eq!(
            board.stop(1),
            Err(Error::Cleanup {
                cause: None,
                failures: vec![on_channel(Operation::FreeBuffers, Library::Fglib5, -2100)],
            })
        );
        sim.heal();
        board.stop(1).unwrap();
        board.stop(1).unwrap();
        board.close().unwrap();
        sim.assert_released();
    }

    #[test]
    fn images_lost_on_one_channel_do_not_stop_the_other() {
        let (sim, board) = running_board();
        board.start(0, BUFFERS).unwrap();
        for _ in 0..BUFFERS + 2 {
            sim.deliver(1, &IMAGE);
        }
        sim.deliver(0, &IMAGE);
        let lost = Error::LostImages {
            channel: 1,
            count: 2,
        };
        assert_eq!(board.lost(1), Ok(2));
        assert_eq!(board.ready(1), Err(lost.clone()));
        assert_eq!(board.try_copy(1, &mut [0; 8]), Err(lost));
        assert_eq!(board.lost(0), Ok(0));
        assert!(board.try_copy(0, &mut [0; 8]).unwrap().is_some());
    }

    #[test]
    fn a_damaged_delivery_is_refused_and_its_buffer_returned() {
        for (metadata, expected) in [
            (
                Metadata {
                    number: Some(3),
                    ..Metadata::default()
                },
                Error::Discontinuity {
                    channel: 1,
                    previous: 1,
                    actual: 3,
                },
            ),
            (
                Metadata {
                    number: Some(1),
                    ..Metadata::default()
                },
                Error::Discontinuity {
                    channel: 1,
                    previous: 1,
                    actual: 1,
                },
            ),
            (
                Metadata {
                    bytes: Some(7),
                    ..Metadata::default()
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
                    ticks: Some(0),
                    ..Metadata::default()
                },
                Error::MissingTimestamp {
                    channel: 1,
                    number: 2,
                },
            ),
        ] {
            let (sim, board) = running_board();
            sim.deliver(1, &IMAGE);
            board.try_copy(1, &mut [0; 8]).unwrap();
            sim.deliver_with(1, &IMAGE, metadata);
            assert_eq!(board.try_copy(1, &mut [0; 8]), Err(expected));
            // The simulated board counts buffers that were not returned.
            board.close().unwrap();
            sim.assert_released();
        }
    }

    #[test]
    fn a_buffer_that_was_not_returned_reports_what_became_of_its_image() {
        let returned = fault(Operation::ReturnBuffer, Library::Fglib5, -9);

        let (sim, board) = running_board();
        sim.fail(Operation::ReturnBuffer, 1, -9);
        sim.deliver(1, &IMAGE);
        let mut out = [0; 8];
        assert_eq!(
            board.try_copy(1, &mut out),
            Err(Error::BufferNotReturned {
                channel: 1,
                delivery: Ok(Frame {
                    number: 1,
                    ticks: 1000,
                    bytes: 8
                }),
                fault: returned.clone(),
            })
        );
        assert_eq!(out, IMAGE);

        let (sim, board) = running_board();
        sim.fail(Operation::ReturnBuffer, 1, -9);
        sim.fail(Operation::LocateImage, 1, -10);
        sim.deliver(1, &IMAGE);
        assert_eq!(
            board.try_copy(1, &mut out),
            Err(Error::BufferNotReturned {
                channel: 1,
                delivery: Err(Box::new(on_channel(
                    Operation::LocateImage,
                    Library::Fglib5,
                    -10
                ))),
                fault: returned,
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
            assert_eq!(
                board.try_copy(1, &mut [0; 8]),
                Err(on_channel(operation, Library::Fglib5, -2030))
            );
        }
    }

    #[test]
    fn a_destination_of_another_size_takes_no_image() {
        let (sim, board) = running_board();
        sim.deliver(1, &IMAGE);
        assert_eq!(
            board.try_copy(1, &mut [0; 9]),
            Err(Error::DestinationSize {
                channel: 1,
                expected: 8,
                actual: 9,
            })
        );
        assert_eq!(board.ready(1), Ok(1));
    }

    #[test]
    fn numbers_start_again_after_a_restart() {
        let (sim, board) = running_board();
        for _ in 0..2 {
            sim.deliver(1, &IMAGE);
            let frame = board.try_copy(1, &mut [0; 8]).unwrap().unwrap();
            assert_eq!(frame.number, 1);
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
