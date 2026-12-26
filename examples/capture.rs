//! Tests waiting, borrowing, an overflow and stopping with two cameras and the internal
//! generator, and ends with an error if one image is not accounted for.
//!
//! Arguments: `SERIAL_1 SERIAL_2 WIDTH HEIGHT FORMAT EXPOSURE_US RATE_HZ IMAGES`
//!
//! All settings come from the arguments and stay in effect afterwards, but nothing is
//! saved in the cameras. Both front outputs are set to ground first.
//!
//! The program can be killed at any time if another process keeps the device open, see
//! the documentation of the crate. The generator then runs until the board is opened
//! again, with both outputs at ground.
use basler_framegrabber::parameter::*;
use basler_framegrabber::{Board, Count, Counter, Error, Frame, Image, Wait};
use std::cell::Cell;
use std::thread::{ScopedJoinHandle, scope, sleep};
use std::time::{Duration, Instant};

type Outcome<T> = Result<T, Box<dyn std::error::Error>>;

const USAGE: &str =
    "arguments: SERIAL_1 SERIAL_2 WIDTH HEIGHT Mono8|Mono10|Mono12 EXPOSURE_US RATE_HZ IMAGES";
const BUFFERS: u32 = 10;

struct Settings {
    serials: [String; 2],
    width: i64,
    height: i64,
    format: PixelFormat,
    exposure: f64,
    rate: f64,
    images: u64,
}

impl Settings {
    fn from_arguments() -> Outcome<Self> {
        let arguments: Vec<_> = std::env::args().skip(1).collect();
        let Ok([first, second, width, height, format, exposure, rate, images]) =
            <[String; 8]>::try_from(arguments)
        else {
            return Err(USAGE.into());
        };
        let formats = [PixelFormat::Mono8, PixelFormat::Mono10, PixelFormat::Mono12];
        let format = formats.into_iter().find(|known| known.name() == format);
        let settings = Self {
            serials: [first, second],
            width: width.parse()?,
            height: height.parse()?,
            format: format.ok_or(USAGE)?,
            exposure: exposure.parse()?,
            rate: rate.parse()?,
            images: images.parse()?,
        };
        // The counter of pulses has 16 bits, and the other steps need some of them.
        if settings.serials[0] == settings.serials[1] || !(1..=60_000).contains(&settings.images) {
            return Err("pass two different serial numbers and 1 to 60000 images".into());
        }
        let ranges =
            (1.0..=1e6).contains(&settings.exposure) && (1.0..=1e4).contains(&settings.rate);
        if !ranges {
            return Err("pass an exposure of 1 to 1000000 µs and a rate of 1 to 10000 Hz".into());
        }
        Ok(settings)
    }
}

/// Both cameras listen to the generator of the first one.
struct Rig<'a> {
    board: &'a Board,
    channels: [u32; 2],
    /// Images taken since the start.
    taken: [Cell<u64>; 2],
    /// Pulses before the first image.
    baseline: u32,
    /// Longest time until the next image while the generator runs.
    patience: Duration,
    /// Longest time until the last image after the generator was stopped.
    quiet: Duration,
}

fn main() -> Outcome<()> {
    let settings = Settings::from_arguments()?;
    let board = Board::open(None, &settings.serials)?;
    let result = run(&board, &settings);
    // Stops the generator, DMA and the cameras and sets the outputs to ground.
    let closed = board.close();
    if let Err(error) = &closed {
        eprintln!("close: {error}");
    }
    result?;
    closed?;
    println!("PASSED");
    Ok(())
}

fn run(board: &Board, settings: &Settings) -> Outcome<()> {
    let mut channels = [0; 2];
    for (channel, serial) in channels.iter_mut().zip(&settings.serials) {
        let camera = board.cameras().find(|camera| &camera.serial == serial);
        *channel = camera.ok_or("a camera is gone")?.dma;
    }
    for output in [FRONT_OUTPUT_0, FRONT_OUTPUT_1] {
        board.write(channels[0], output, FrontOutput::Ground)?;
    }
    for channel in channels {
        board.write(channel, TRIGGER_STATE, TriggerState::SyncStop)?;
    }
    for channel in channels {
        configure(board, channel, channels[0], settings)?;
        board.start(channel, BUFFERS)?;
    }
    let mut rig = Rig {
        board,
        channels,
        taken: Default::default(),
        baseline: 0,
        // After an overflow the first images are lost as well.
        patience: Duration::from_secs(1) + Duration::from_secs_f64(4. / settings.rate),
        quiet: Duration::from_millis(100) + Duration::from_secs_f64(settings.exposure / 1e6),
    };
    rig.baseline = rig.counted_pulses()?;

    rig.wait_without_images()?;
    rig.capture(settings.images)?;
    rig.overflow()?;
    rig.stop_while_waiting()?;
    rig.restart()
}

fn configure(board: &Board, channel: u32, generator: u32, settings: &Settings) -> Outcome<()> {
    // The offsets limit the size.
    board.write(channel, OFFSET_X, 0)?;
    board.write(channel, OFFSET_Y, 0)?;
    board.write(channel, WIDTH, settings.width)?;
    board.write(channel, HEIGHT, settings.height)?;
    board.write(channel, PIXEL_FORMAT, settings.format)?;
    board.write(channel, EXPOSURE_TIME, settings.exposure)?;
    board.write(channel, TRIGGER_SELECTOR, "FrameStart")?;
    board.write(channel, TRIGGER_SOURCE, "CxpTrigger0")?;
    board.write(channel, TRIGGER_MODE, "On")?;

    let generator = Generator::of_channel(generator).ok_or("no generator")?;
    let source = LinkTriggerSource(generator);
    board.write(channel, AREA_TRIGGER_MODE, AreaTriggerMode::Generator)?;
    board.write(channel, TRIGGER_OUTPUT_FREQUENCY, settings.rate)?;
    board.write(channel, PULSE_GENERATOR_WIDTH, 4.)?;
    board.write(channel, LINK_TRIGGER_SOURCE, source)?;
    let counted = StatisticsSource::PulseGenerator0;
    board.write(channel, TRIGGER_OUT_STATISTICS_SOURCE, counted)?;
    board.enable_missed_events(channel)?;
    Ok(())
}

impl<'a> Rig<'a> {
    fn counted_pulses(&self) -> Outcome<u32> {
        match self.board.counter(self.channels[0], Counter::PulsesOut)? {
            Count::Valid(pulses) => Ok(pulses),
            Count::Overflowed => Err("the pulse counter overflowed".into()),
        }
    }

    /// Since the start of both channels.
    fn pulses(&self) -> Outcome<u64> {
        let pulses = self.counted_pulses()?.wrapping_sub(self.baseline) & 0xffff;
        Ok(pulses.into())
    }

    fn generator(&self, state: TriggerState) -> Outcome<()> {
        self.board.write(self.channels[0], TRIGGER_STATE, state)?;
        Ok(())
    }

    fn taken(&self, channel: u32) -> &Cell<u64> {
        &self.taken[usize::from(channel != self.channels[0])]
    }

    fn count(&self, channel: u32) {
        let taken = self.taken(channel);
        taken.set(taken.get() + 1);
    }

    /// Every pulse since the start must have given an image, or a lost one.
    fn account(&self, channel: u32) -> Outcome<()> {
        let (taken, lost) = (self.taken(channel).get(), self.board.lost(channel)?);
        let pulses = self.pulses()?;
        println!("DMA {channel}: {taken} images and {lost} lost for {pulses} pulses");
        if taken + lost != pulses {
            return Err(format!("DMA {channel}: images and pulses differ").into());
        }
        Ok(())
    }

    /// The next image, which must come.
    fn next(&self, channel: u32) -> Outcome<Image<'a>> {
        let deadline = Instant::now() + self.patience;
        match self.board.wait_image(channel, deadline)? {
            Wait::Image(image) => {
                self.count(channel);
                Ok(image)
            }
            other => Err(format!("DMA {channel}: no image but {other:?}").into()),
        }
    }

    /// Takes all images that are left after the generator was stopped.
    fn drain(&self, channel: u32) -> Outcome<Vec<Frame>> {
        let mut frames = vec![];
        loop {
            match self
                .board
                .wait_image(channel, Instant::now() + self.quiet)?
            {
                Wait::Image(image) => {
                    self.count(channel);
                    frames.push(image.frame());
                    image.release()?;
                }
                Wait::TimedOut => return Ok(frames),
                Wait::Stopped => return Err(format!("DMA {channel} stopped").into()),
            }
        }
    }

    fn wait_without_images(&self) -> Outcome<()> {
        let limit = Duration::from_secs(1);
        let (begin, processor) = (Instant::now(), processor_time());
        let wait = self.board.wait_image(self.channels[0], begin + limit)?;
        let (elapsed, processor) = (begin.elapsed(), processor_time() - processor);
        println!("wait without images: {wait:?} after {elapsed:?}, processor time {processor:?}");
        if !matches!(wait, Wait::TimedOut) || elapsed < limit {
            return Err("expected the wait to time out".into());
        }
        Ok(())
    }

    /// Holds one image of each camera at a time and copies both at once.
    fn capture(&self, images: u64) -> Outcome<()> {
        let mut pixels = [vec![], vec![]];
        let mut delays = [vec![], vec![]];
        let mut frequency = [1.; 2];
        for (frequency, channel) in frequency.iter_mut().zip(self.channels) {
            *frequency = self.board.frequency(channel)? as f64;
        }
        let begin = Instant::now();
        let mut waiting = Duration::ZERO;
        self.generator(TriggerState::Active)?;
        for number in 1..=images {
            let processor = processor_time();
            let mut group = vec![];
            for (index, channel) in self.channels.into_iter().enumerate() {
                let image = self.next(channel)?;
                let received = begin.elapsed().as_secs_f64();
                delays[index].push(received - image.frame().ticks as f64 / frequency[index]);
                group.push(image);
            }
            waiting += processor_time() - processor;
            for image in &group {
                let frame = image.frame();
                if (frame.number, frame.missing_before, frame.lost_since_start) != (number, 0, 0) {
                    return Err(format!("expected image {number} without a loss: {image:?}").into());
                }
            }
            scope(|scope| {
                let mut copies = vec![];
                for (image, pixels) in group.iter().zip(&mut pixels) {
                    pixels.resize(image.frame().bytes, 0);
                    copies.push(scope.spawn(|| image.copy_to(pixels)));
                }
                let join = |copy: ScopedJoinHandle<_>| copy.join().expect("a copy does not panic");
                copies.into_iter().try_for_each(join)
            })?;
            for image in group {
                image.release()?;
            }
        }
        self.generator(TriggerState::SyncStop)?;
        println!(
            "captured {images} images of each camera, processor time for waiting {waiting:?} in {:?}",
            begin.elapsed()
        );
        for (channel, delays) in self.channels.into_iter().zip(&mut delays) {
            // The two clocks have an unknown distance.
            delays.sort_by(f64::total_cmp);
            let after_fastest = |part: f64| {
                let position = (delays.len() - 1) as f64 * part;
                (delays[position as usize] - delays[0]) * 1e3
            };
            println!(
                "DMA {channel}: received later than the fastest image: median {:.3} ms, 99% {:.3} ms, longest {:.3} ms",
                after_fastest(0.5),
                after_fastest(0.99),
                after_fastest(1.)
            );
        }
        for channel in self.channels {
            // The generator may send more pulses before it stops.
            let rest = self.drain(channel)?;
            self.account(channel)?;
            if self.board.lost(channel)? != 0 || rest.iter().any(|frame| frame.missing_before != 0)
            {
                return Err(format!("DMA {channel}: lost images without an overflow").into());
            }
            println!(
                "DMA {channel}: missed events {}, missing acknowledgements {:?}",
                self.board.missed_events(channel)?,
                self.board.counter(channel, Counter::TriggerAcksMissing)?
            );
        }
        Ok(())
    }

    /// Holds one image of the second camera until its buffers overflow. The first camera
    /// must not notice.
    fn overflow(&self) -> Outcome<()> {
        let [healthy, stalled] = self.channels;
        self.generator(TriggerState::Active)?;
        let held = self.next(stalled)?;
        let before = held.raw().to_vec();
        for _ in 0..2 * BUFFERS + 5 {
            self.next(healthy)?.release()?;
        }
        self.generator(TriggerState::SyncStop)?;
        self.drain(healthy)?;
        let waiting = self.drain(stalled)?;
        let unchanged = held.raw() == before;
        println!(
            "DMA {stalled}: held {:?}, unchanged {unchanged}, then {} images, lost {}",
            held.frame(),
            waiting.len(),
            self.board.lost(stalled)?
        );
        held.release()?;
        if !unchanged || waiting.len() as u32 != BUFFERS - 1 {
            return Err("the held image changed or a buffer is missing".into());
        }

        // The loss shows as a gap before the next image. The first ones are lost too,
        // because the driver had directed them to its spare buffer.
        self.generator(TriggerState::Active)?;
        let next = self.next(stalled)?;
        let frame = next.frame();
        next.release()?;
        self.generator(TriggerState::SyncStop)?;
        self.drain(stalled)?;
        self.drain(healthy)?;
        println!("DMA {stalled}: next image {frame:?}");
        if frame.missing_before == 0 || frame.missing_before != frame.lost_since_start {
            return Err("the gap does not match the count of lost images".into());
        }
        let lost = [self.board.lost(healthy)?, self.board.lost(stalled)?];
        if lost != [0, frame.lost_since_start] {
            return Err(format!("unexpected losses {lost:?}").into());
        }
        self.account(healthy)?;
        self.account(stalled)
    }

    /// Stops each channel while another thread waits for it, the first one also while an
    /// image is held.
    fn stop_while_waiting(&self) -> Outcome<()> {
        let [first, second] = self.channels;
        self.generator(TriggerState::Active)?;
        let held = self.next(first)?;
        self.generator(TriggerState::SyncStop)?;
        self.drain(first)?;
        self.drain(second)?;
        let before = held.raw().to_vec();

        let refused = self.stop_during_wait(first)?;
        if !matches!(refused, Err(Error::ImagesBorrowed { count: 1, .. })) {
            return Err(format!("a stop with a held image must be refused: {refused:?}").into());
        }
        if held.raw() != before {
            return Err("the held image changed".into());
        }
        held.release()?;
        self.board.stop(first)?;

        // The other channel still runs, and so does the generator of the stopped one.
        self.generator(TriggerState::Active)?;
        for _ in 0..5 {
            self.next(second)?.release()?;
        }
        self.generator(TriggerState::SyncStop)?;
        self.drain(second)?;
        self.account(second)?;
        self.stop_during_wait(second)??;
        Ok(())
    }

    /// The result of the stop. The wait of the other thread must end with it.
    fn stop_during_wait(&self, channel: u32) -> Outcome<basler_framegrabber::Result<()>> {
        let deadline = Instant::now() + Duration::from_secs(5);
        let board = self.board;
        let (wait, ended, begin, stopped) = scope(|scope| {
            let waiting = scope.spawn(move || {
                let wait = board.wait_image(channel, deadline);
                (wait, Instant::now())
            });
            sleep(Duration::from_millis(100));
            let begin = Instant::now();
            let stopped = board.stop(channel);
            let took = begin.elapsed();
            println!("DMA {channel}: stop took {took:?}: {stopped:?}");
            let (wait, ended) = waiting.join().expect("the waiting thread does not panic");
            (wait, ended, begin, stopped)
        });
        let wait = wait?;
        let delay = ended.saturating_duration_since(begin);
        println!("DMA {channel}: the wait ended {delay:?} after the call: {wait:?}");
        if !matches!(wait, Wait::Stopped) {
            return Err("the wait must report the stop".into());
        }
        Ok(stopped)
    }

    /// Leaves the first channel running, so that closing has to stop it.
    fn restart(&self) -> Outcome<()> {
        let [first, _] = self.channels;
        self.board.start(first, BUFFERS)?;
        self.generator(TriggerState::Active)?;
        for number in 1..=5 {
            let image = self.next(first)?;
            if image.frame().number != number {
                return Err(format!("expected image {number} after a restart: {image:?}").into());
            }
        }
        println!("DMA {first}: numbers start again after a restart");
        Ok(())
    }
}

/// Of this thread, from the scheduler of Linux.
fn processor_time() -> Duration {
    let text = std::fs::read_to_string("/proc/thread-self/schedstat").unwrap_or_default();
    let nanoseconds = text.split(' ').next().and_then(|first| first.parse().ok());
    Duration::from_nanos(nanoseconds.unwrap_or(0))
}
