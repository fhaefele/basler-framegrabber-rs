//! Tests waiting, borrowing, an overflow, stopping and starting again with two cameras and
//! the internal generator, and ends with an error if one image is not accounted for.
//!
//! Arguments: `SERIAL_1 SERIAL_2 WIDTH HEIGHT FORMAT EXPOSURE_US RATE_HZ IMAGES`
//!
//! What is marked as `measurement` is printed for a reader and never ends the test.
//! Nothing says yet which values would be wrong.
//!
//! All settings come from the arguments and stay in effect afterwards, but nothing is
//! saved in the cameras. Opening the board sets both front outputs to ground.
//!
//! One step uses test patterns and switches them off at its end. If the program is killed
//! during it, the pattern stays on until it is changed or the camera loses its power.
//!
//! The program can be killed at any time if another process keeps the device open, see
//! the documentation of the crate. The generator then runs until the board is opened
//! again, with both outputs at ground.
#[path = "shared/link_errors.rs"]
pub mod link_errors;
pub mod shared;

use basler_framegrabber::parameter::*;
use basler_framegrabber::{Board, Count, Counter, Error, Frame, Image, LinkErrors, Refused, Wait};
use link_errors::link_error_rise;
use shared::{Outcome, Pair, Pixels, Setup, moving_pattern, test_board};
use std::cell::Cell;
use std::ops::Deref;
use std::sync::mpsc::{Receiver, Sender, channel};
use std::thread::{Scope, scope, sleep};
use std::time::{Duration, Instant};

const USAGE: &str =
    "arguments: SERIAL_1 SERIAL_2 WIDTH HEIGHT Mono8|Mono10|Mono12 EXPOSURE_US RATE_HZ IMAGES";

/// How much later than expected a wait may end. It checks every 250 µs, and even a busy
/// computer should not add this much.
const LATEST_END: Duration = Duration::from_millis(100);

struct Settings {
    setup: Setup,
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
        let setup = Setup {
            serials: [first, second],
            width: width.parse()?,
            height: height.parse()?,
            format: format.ok_or(USAGE)?,
            exposure: exposure.parse()?,
            rate: rate.parse()?,
        };
        let images = images.parse()?;
        // The counter of pulses has 16 bits, and the other steps need some of them.
        if !(1..=60_000).contains(&images) {
            return Err("pass 1 to 60000 images".into());
        }
        if !(1.0..=1e6).contains(&setup.exposure) || !(1.0..=1e4).contains(&setup.rate) {
            return Err("pass an exposure of 1 to 1000000 µs and a rate of 1 to 10000 Hz".into());
        }
        Ok(Self { setup, images })
    }
}

pub struct Rig<'a> {
    pair: Pair<'a>,
    /// Images taken since the start.
    taken: [Cell<u64>; 2],
    /// Of each channel, before the first image.
    start: [Readings; 2],
    /// Of each channel.
    latest: [Cell<Readings>; 2],
}

/// Counts at one moment. Only their differences mean something.
#[derive(Clone, Copy)]
struct Readings {
    pulses: u32,
    missing_acks: Count,
    /// How often `missing_acks` was seen to fall until then, because it began anew.
    falls: u32,
    missed_events: u64,
}

impl Readings {
    fn of(pair: &Pair, channel: u32) -> Outcome<Self> {
        Ok(Self {
            pulses: counted_pulses(pair)?,
            missing_acks: pair.board.counter(channel, Counter::TriggerAcksMissing)?,
            falls: 0,
            missed_events: pair.board.missed_events(channel)?,
        })
    }
}

fn counted_pulses(pair: &Pair) -> Outcome<u32> {
    match pair.board.counter(pair.channels[0], Counter::PulsesOut)? {
        Count::Valid(pulses) => Ok(pulses),
        Count::Overflowed => Err("the pulse counter overflowed".into()),
    }
}

fn main() -> Outcome<()> {
    let settings = Settings::from_arguments()?;
    test_board(&settings.setup.serials, |board| run(board, &settings))
}

fn run(board: &Board, settings: &Settings) -> Outcome<()> {
    let rig = Rig::start(board, &settings.setup)?;
    rig.wait_without_images()?;
    rig.capture(settings.images)?;
    rig.refused_link_errors()?;
    rig.overflow()?;
    rig.stop_while_waiting()?;
    let restarted = rig.restart_under_load();
    rig.end_patterns(restarted)?;
    rig.restart()
}

/// Whether a failed reading of link errors got as far as the camera. Then the link can be the
/// reason, which is only a measurement here.
fn reached_camera(error: &Error) -> bool {
    match error {
        Error::Unreadable { parameter, .. } => *parameter == "CxpErrorCounterSelector",
        // The selection could not be set back.
        Error::Cleanup { .. } => true,
        _ => false,
    }
}

impl<'a> Deref for Rig<'a> {
    type Target = Pair<'a>;

    fn deref(&self) -> &Pair<'a> {
        &self.pair
    }
}

impl<'a> Rig<'a> {
    /// Starts both channels, but not the generator.
    pub fn start(board: &'a Board, setup: &Setup) -> Outcome<Self> {
        let pair = Pair::new(board, setup)?;
        println!("{} buffers per channel", pair.buffers);
        for channel in pair.channels {
            board.start(channel, pair.buffers)?;
        }
        let [first, second] = pair.channels;
        let start = [Readings::of(&pair, first)?, Readings::of(&pair, second)?];
        Ok(Self {
            start,
            latest: start.map(Cell::new),
            pair,
            taken: Default::default(),
        })
    }

    /// Since the counter had the value `before`.
    fn pulses_since(&self, before: u32) -> Outcome<u64> {
        let pulses = counted_pulses(self)?.wrapping_sub(before) & 0xffff;
        Ok(pulses.into())
    }

    /// Lets the generator run until it has sent `count` pulses. It still runs then.
    fn send_pulses(&self, count: u64) -> Outcome<()> {
        let before = counted_pulses(self)?;
        let limit = Instant::now() + self.time_for(count);
        self.generator(TriggerState::Active)?;
        while self.pulses_since(before)? < count {
            if Instant::now() > limit {
                return Err("the generator does not run".into());
            }
            sleep(Duration::from_micros(200));
        }
        Ok(())
    }

    fn taken(&self, channel: u32) -> &Cell<u64> {
        &self.taken[self.index(channel)]
    }

    fn count(&self, channel: u32) {
        let taken = self.taken(channel);
        taken.set(taken.get() + 1);
    }

    /// Every pulse since the start must have given an image, or a lost one.
    fn account(&self, channel: u32) -> Outcome<()> {
        println!("{}", self.since_start(channel)?);
        Ok(())
    }

    pub fn since_start(&self, channel: u32) -> Outcome<String> {
        let start = &self.start[self.index(channel)];
        self.compare(channel, start, self.taken(channel).get())
    }

    /// The same since another moment. `images` is the number of those taken since then.
    /// Returns a line for the reader.
    fn compare(&self, channel: u32, since: &Readings, images: u64) -> Outcome<String> {
        let (lost, pulses) = (self.board.lost(channel)?, self.pulses_since(since.pulses)?);
        let hints = self.hints(channel, since)?;
        let line = format!(
            "DMA {channel}: {images} images and {lost} lost for {pulses} pulses (measurement: {hints})"
        );
        if images + lost != pulses {
            return Err(format!("images and pulses differ: {line}").into());
        }
        Ok(line)
    }

    fn readings(&self, channel: u32) -> Outcome<Readings> {
        let latest = &self.latest[self.index(channel)];
        let before = latest.get();
        let mut now = Readings::of(self, channel)?;
        let fell = match (before.missing_acks, now.missing_acks) {
            (Count::Valid(before), Count::Valid(now)) => now < before,
            (Count::Overflowed, Count::Valid(_)) => true,
            _ => false,
        };
        now.falls = before.falls + u32::from(fell);
        latest.set(now);
        Ok(now)
    }

    /// What else was counted, for the reader of an error. A missed event is a pulse that the
    /// camera did not answer, so without one the image was probably lost later. After a
    /// restart it can also stem from a pulse that came while the channel was stopped.
    /// Missing acknowledgements prove nothing, because the image can come all the same.
    /// Only the channel that sends the pulses has meaningful events.
    fn hints(&self, channel: u32, since: &Readings) -> Outcome<String> {
        let now = self.readings(channel)?;
        let acks = match (since.missing_acks, now.missing_acks) {
            (Count::Valid(before), Count::Valid(after)) if since.falls == now.falls => {
                (after - before).to_string()
            }
            _ => "unknown".into(),
        };
        let events = if channel == self.channels[0] {
            (now.missed_events - since.missed_events).to_string()
        } else {
            "not known for this channel".into()
        };
        Ok(format!(
            "missing acknowledgements {acks}, missed events {events}"
        ))
    }

    fn index(&self, channel: u32) -> usize {
        usize::from(channel != self.channels[0])
    }

    /// The next image, which must come.
    fn next(&self, channel: u32) -> Outcome<Image<'a>> {
        let image = self.pair.next(channel)?;
        self.count(channel);
        Ok(image)
    }

    /// Takes all images that are left after [`Pair::end_pulses`].
    fn drain(&self, channel: u32) -> Outcome<Vec<Frame>> {
        let mut frames = vec![];
        while let Some(image) = self.board.try_image(channel)? {
            self.count(channel);
            frames.push(image.frame());
            image.release()?;
        }
        Ok(frames)
    }

    fn wait_without_images(&self) -> Outcome<()> {
        let limit = Duration::from_secs(1);
        let (begin, processor) = (Instant::now(), processor_time());
        let wait = self.board.wait_image(self.channels[0], begin + limit)?;
        let (elapsed, processor) = (begin.elapsed(), processor_time() - processor);
        println!("wait without images: {wait:?} after {elapsed:?}");
        println!("measurement: processor time of this wait {processor:?}");
        if !matches!(wait, Wait::TimedOut) || elapsed < limit || elapsed > limit + LATEST_END {
            return Err(format!("expected the wait to time out after {limit:?}").into());
        }
        Ok(())
    }

    /// What the cameras counted themselves. Refused while pulses are sent.
    fn link_errors(&self) -> [Result<LinkErrors, Error>; 2] {
        self.channels.map(|channel| self.board.link_errors(channel))
    }

    /// The library must not ask a camera for these counts while pulses are sent, not even the
    /// second one, which listens to the generator of the first.
    pub fn refused_link_errors(&self) -> Outcome<()> {
        self.send_pulses(1)?;
        let results = self.link_errors();
        let ended = self.end_pulses();
        let (mut refusals, mut failures) = (vec![], vec![]);
        for (channel, result) in self.channels.into_iter().zip(results) {
            let expected = Error::TriggersRunning {
                refused: Refused::LinkErrors,
                channel,
                generator: self.channels[0],
            };
            match result {
                Err(error) if error == expected => refusals.push(error.to_string()),
                other => failures.push(format!(
                    "DMA {channel}: reading link errors between pulses must be refused: {other:?}"
                )),
            }
        }
        failures.extend(ended.err().map(|error| error.to_string()));
        if !failures.is_empty() {
            return Err(failures.join(". ").into());
        }
        for channel in self.channels {
            self.drain(channel)?;
        }
        println!(
            "link errors are not read between pulses: {}",
            refusals.join("; ")
        );
        Ok(())
    }

    /// Holds one image of each camera at a time and copies both at once.
    pub fn capture(&self, images: u64) -> Outcome<()> {
        let [first, second] = self.channels;
        let mut times = [
            Times::new(first, self.board.frequency(first)?),
            Times::new(second, self.board.frequency(second)?),
        ];
        let mut steps = vec![];
        let link_errors = self.link_errors();
        let begin = Instant::now();
        let mut waiting = Duration::ZERO;
        // The threads last for all images. They end when their `Copier` is dropped.
        let captured = scope(|scope| -> Outcome<()> {
            let copiers = [Copier::start(scope), Copier::start(scope)];
            self.generator(TriggerState::Active)?;
            for number in 1..=images {
                let processor = processor_time();
                let mut group = vec![];
                for times in &mut times {
                    let called = begin.elapsed();
                    let image = self.next(times.channel)?;
                    times.received(image.frame().ticks, called, begin.elapsed());
                    group.push(image);
                }
                waiting += processor_time() - processor;
                for image in &group {
                    let frame = image.frame();
                    if (frame.number, frame.missing_before, frame.lost_since_start)
                        != (number, 0, 0)
                    {
                        let ring = f64::from(self.buffers) / self.rate * 1e3;
                        let [first, second] = times.each_ref().map(Times::latest);
                        return Err(format!(
                            "expected image {number} without a loss: {image:?}. {first}. {second}. The last copy step took the receiving thread {}. The buffers last for {ring:.3} ms",
                            last(&steps)
                        )
                        .into());
                    }
                }
                let step = Instant::now();
                for (copier, image) in copiers.iter().zip(group) {
                    copier.begin(image);
                }
                let mut copied = vec![];
                for (copier, times) in copiers.iter().zip(&mut times) {
                    let (image, took) = copier.finish()?;
                    times.copies.push(took);
                    copied.push(image);
                }
                steps.push(step.elapsed());
                for image in copied {
                    image.release()?;
                }
            }
            Ok(())
        });
        let elapsed = begin.elapsed();
        let ended = self.end_pulses();
        // Not while the generator may still run.
        let after = match ended.is_ok() {
            true => self.link_errors().map(Some),
            false => [None, None],
        };
        let readings = link_errors.iter().chain(after.iter().flatten());
        let mut errors = readings.filter_map(|reading| reading.as_ref().err());
        let not_asked = errors.any(|error| !reached_camera(error));
        let link_errors: Vec<_> = self
            .channels
            .into_iter()
            .zip(link_errors)
            .zip(after)
            .map(|((channel, before), after)| link_error_rise(channel, before, after))
            .collect();
        let failures = [captured.err(), ended.err()].into_iter().flatten();
        let mut failures: Vec<_> = failures.map(|error| error.to_string()).collect();
        if not_asked {
            failures.push("link errors could not be read although no pulses were sent".into());
        }
        if !failures.is_empty() {
            // A bad link is a likely reason for a missing image.
            return Err([failures, link_errors].concat().join(". ").into());
        }
        println!("captured {images} images of each camera");
        for line in link_errors {
            println!("measurement: {line}");
        }
        println!("measurement: processor time for waiting {waiting:?} in {elapsed:?}");
        for times in &times {
            times.report();
        }
        println!(
            "measurement: longest copy step of the receiving thread {}",
            longest(&steps)
        );
        for times in &times {
            let channel = times.channel;
            // The generator may have sent more pulses before it stopped.
            let rest = self.drain(channel)?;
            self.account(channel)?;
            if self.board.lost(channel)? != 0 || rest.iter().any(|frame| frame.missing_before != 0)
            {
                return Err(format!("DMA {channel}: lost images without an overflow").into());
            }
            check_times(channel, &times.ticks, times.frequency, self.rate)?;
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
        for _ in 0..2 * self.buffers + 5 {
            self.next(healthy)?.release()?;
        }
        self.end_pulses()?;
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
        if !unchanged || waiting.len() as u32 != self.buffers - 1 {
            return Err("the held image changed or a buffer is missing".into());
        }

        // The loss shows as a gap before the next image. The first ones are lost too,
        // because the driver had directed them to its spare buffer.
        self.generator(TriggerState::Active)?;
        let next = self.next(stalled)?;
        let frame = next.frame();
        next.release()?;
        self.end_pulses()?;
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
    pub fn stop_while_waiting(&self) -> Outcome<()> {
        let [first, second] = self.channels;
        self.generator(TriggerState::Active)?;
        let held = self.next(first)?;
        self.end_pulses()?;
        self.drain(first)?;
        self.drain(second)?;
        // The next start of the first channel begins its counts anew.
        self.account(first)?;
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
        self.end_pulses()?;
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
            println!("DMA {channel}: stop: {stopped:?}");
            println!("measurement: DMA {channel}: this stop took {took:?}");
            let (wait, ended) = waiting.join().expect("the waiting thread does not panic");
            (wait, ended, begin, stopped)
        });
        let wait = wait?;
        let delay = ended.saturating_duration_since(begin);
        println!("DMA {channel}: the wait ended {delay:?} after the call: {wait:?}");
        if !matches!(wait, Wait::Stopped) || delay > LATEST_END {
            return Err(format!("the wait must report the stop within {LATEST_END:?}").into());
        }
        Ok(stopped)
    }

    /// Stops the first channel while pulses and images arrive, and starts it again with the
    /// same buffers. Nothing of the old images may show: neither in the numbers and counts,
    /// nor in the pixels.
    fn restart_under_load(&self) -> Outcome<()> {
        self.restart_with_another_pattern()?;
        self.restart_at_once(20)
    }

    /// Black images must be followed by white ones, and the other way round. Changing the
    /// pattern takes time, so these starts come late.
    fn restart_with_another_pattern(&self) -> Outcome<()> {
        const ROUNDS: u32 = 10;
        let [first, _] = self.channels;
        let patterns = ["Black", "White"];
        let mut values = [None, None];
        let mut longest = Duration::ZERO;
        self.board.write(first, TEST_PATTERN, patterns[0])?;
        self.board.start(first, self.buffers)?;
        for round in 1..=ROUNDS {
            let pattern = (round % 2) as usize;
            let change = || {
                self.board
                    .write(first, TEST_PATTERN, patterns[pattern])
                    .map(drop)
            };
            let (paused, images) = self.restart_during_images(round, self.buffers, change)?;
            longest = longest.max(paused);
            for (number, diagonals) in (1..).zip(&images) {
                let expected = *values[pattern].get_or_insert(diagonals[0]);
                if let Some(wrong) = diagonals.iter().find(|value| **value != expected) {
                    let pattern = patterns[pattern];
                    return Err(format!(
                        "restart {round}: a pixel of image {number} is {wrong}, expected {expected} for {pattern}"
                    )
                    .into());
                }
            }
        }
        let [Some(black), Some(white)] = values else {
            return Err("no image of one pattern".into());
        };
        if black >= white {
            return Err(
                format!("black images have the value {black} and white ones {white}").into(),
            );
        }
        println!(
            "DMA {first}: {ROUNDS} restarts with another pattern, black {black}, white {white}"
        );
        println!("measurement: DMA {first}: at most {longest:?} from the stop until started");
        Ok(())
    }

    /// Starts again without a pause. A gradient that moves with each image tells which images
    /// came.
    ///
    /// Nobody knows how many images the camera still made before the stop. So each of these
    /// restarts is followed by one that comes when no image is left on its way, and into other
    /// buffers. Its first image must be a new one. The images before it must be those that the
    /// camera made just before, as many as there were pulses, so none of them can be from
    /// before the stop.
    pub fn restart_at_once(&self, rounds: u32) -> Outcome<()> {
        let [first, _] = self.channels;
        let format = self.board.read(first, PIXEL_FORMAT)?.known();
        let pattern = moving_pattern(format.ok_or("unknown pixel format")?);
        self.board.stop(first)?;
        self.board.write(first, TEST_PATTERN, pattern)?;

        let (_, mut images) = self.start_and_look(self.buffers, 5)?;
        let mut buffers = self.add_next_image(self.buffers, &mut images)?;
        let step = even_move(&images).map_err(|error| {
            format!("{pattern} does not move on evenly over a stop, so this test cannot tell old images from new ones: {error}")
        })?;

        let missed = self.board.missed_events(first)?;
        let mut longest = Duration::ZERO;
        for round in 1..=rounds {
            let (paused, mut images) = self.restart_during_images(round, buffers, || Ok(()))?;
            longest = longest.max(paused);
            buffers = self.add_next_image(buffers, &mut images)?;
            let moved = match even_move(&images) {
                Ok(moved) if moved == step => continue,
                Ok(moved) => format!("the images moved by {moved} pixels each"),
                Err(error) => error,
            };
            return Err(format!(
                "restart {round}, {pattern}: an image is old or missing: {moved}, expected {step} each time"
            )
            .into());
        }
        println!(
            "DMA {first}: {rounds} restarts at once, {pattern} moved by {step} pixels per image and never showed an old image"
        );
        println!("measurement: DMA {first}: at most {longest:?} from the stop until started");
        let missed = self.board.missed_events(first)? - missed;
        println!(
            "measurement: DMA {first}: {missed} missed events. Pulses during a stop can cause them. But if the camera also skipped one after a restart, an old image in its place would not have been noticed"
        );
        Ok(())
    }

    /// Starts the first channel anew into other buffers, after all images have arrived, and
    /// adds what comes next. Returns the new number of buffers.
    fn add_next_image(&self, buffers: u32, images: &mut Vec<Vec<u16>>) -> Outcome<u32> {
        let other = if buffers == self.buffers {
            buffers + 1
        } else {
            self.buffers
        };
        self.board.stop(self.channels[0])?;
        images.extend(self.start_and_look(other, 1)?.1);
        Ok(other)
    }

    /// Stops the first channel while pulses and images arrive, and starts it again after
    /// `pause`. Returns the time from the end of the stop until the end of the start, and
    /// the images of [`Rig::start_and_look`].
    fn restart_during_images(
        &self,
        round: u32,
        buffers: u32,
        pause: impl FnOnce() -> basler_framegrabber::Result<()>,
    ) -> Outcome<(Duration, Vec<Vec<u16>>)> {
        self.send_pulses(3)?;
        // Each time at another moment of a transfer.
        sleep(Duration::from_micros(700) * round);
        self.board.stop(self.channels[0])?;
        let stopped = Instant::now();
        // A start is refused while the generator runs.
        self.generator(TriggerState::SyncStop)?;
        pause()?;
        let (started, images) = self
            .start_and_look(buffers, 5)
            .map_err(|error| format!("restart {round}: {error}"))?;
        Ok((started - stopped, images))
    }

    /// Starts the first channel and sends at least this many pulses. Returns the time of the
    /// start and the [diagonals](Pixels::diagonals) of all images, one for each pulse. A lost
    /// image is an error, because nothing else shows it if it is the last one.
    fn start_and_look(&self, buffers: u32, pulses: u64) -> Outcome<(Instant, Vec<Vec<u16>>)> {
        let [first, _] = self.channels;
        let before = self.readings(first)?;
        self.board.start(first, buffers)?;
        let started = Instant::now();
        if self.pulses_since(before.pulses)? != 0 {
            return Err("a pulse came after the generator was stopped".into());
        }

        self.send_pulses(pulses)?;
        self.end_pulses()?;
        let mut images = vec![];
        while let Some(image) = self.board.try_image(first)? {
            let number = images.len() as u64 + 1;
            let frame = image.frame();
            if (frame.number, frame.missing_before) != (number, 0) {
                return Err(format!("expected image {number}: {image:?}").into());
            }
            let diagonals = Pixels::of(&image)?.diagonals();
            images.push(
                diagonals.map_err(|error| format!("image {number} is not a whole one: {error}"))?,
            );
            image.release()?;
        }
        let line = self.compare(first, &before, images.len() as u64)?;
        if self.board.lost(first)? != 0 {
            return Err(format!("the images are not all there: {line}").into());
        }
        Ok((started, images))
    }

    /// Starts the first channel again right after a stop, with the same buffers and then
    /// with more of them. Each time the ring must have all of them. Leaves the channel
    /// running, so that closing has to stop it.
    fn restart(&self) -> Outcome<()> {
        let [first, _] = self.channels;
        for (buffers, kind) in [
            // The step before may have used others.
            (self.buffers, "any buffers"),
            (self.buffers, "the same buffers"),
            (self.buffers + 2, "other buffers"),
        ] {
            self.board.stop(first)?;
            let begin = Instant::now();
            self.board.start(first, buffers)?;
            println!(
                "measurement: DMA {first}: start with {kind} took {:?}",
                begin.elapsed()
            );

            let before = self.readings(first)?;
            self.send_pulses(u64::from(buffers) + 3)?;
            self.end_pulses()?;
            let numbers: Vec<_> = self
                .drain(first)?
                .iter()
                .map(|frame| frame.number)
                .collect();
            println!("DMA {first}: images {numbers:?}");
            println!("{}", self.compare(first, &before, numbers.len() as u64)?);
            let complete = numbers.iter().copied().eq(1..=buffers.into());
            if !complete {
                return Err(format!("expected the images 1 to {buffers} and the rest lost").into());
            }
        }
        Ok(())
    }
}

struct Copied<'a> {
    image: Image<'a>,
    took: Duration,
    /// Whether the copy has the pixels of the image.
    complete: bool,
}

/// A thread that copies images. Starting one for each image could delay the images after it.
struct Copier<'a> {
    images: Sender<Image<'a>>,
    copied: Receiver<Result<Copied<'a>, Error>>,
}

impl<'a> Copier<'a> {
    fn start<'scope>(scope: &'scope Scope<'scope, '_>) -> Self
    where
        'a: 'scope,
    {
        let (images, received) = channel::<Image>();
        let (sender, copied) = channel();
        scope.spawn(move || {
            let mut pixels = vec![];
            for image in received {
                pixels.resize(image.frame().bytes, 0);
                let begin = Instant::now();
                let result = image.copy_to(&mut pixels);
                let took = begin.elapsed();
                let copied = result.map(|()| Copied {
                    complete: outer_rows_match(
                        image.format(),
                        image.width() as usize,
                        image.raw(),
                        &pixels,
                    ),
                    image,
                    took,
                });
                if sender.send(copied).is_err() {
                    break;
                }
            }
        });
        Self { images, copied }
    }

    fn begin(&self, image: Image<'a>) {
        self.images.send(image).expect("the thread runs");
    }

    /// Waits for the copy of the image and returns it, with the time that copying took.
    fn finish(&self) -> Outcome<(Image<'a>, Duration)> {
        let copied = self.copied.recv().expect("the thread runs")?;
        if !copied.complete {
            return Err(format!("the copy has other pixels than {:?}", copied.image).into());
        }
        Ok((copied.image, copied.took))
    }
}

/// Whether the first and the last row of `copy` have the pixels that the board wrote as `raw`.
/// Comparing all rows would take about as long as copying.
pub fn outer_rows_match(format: PixelFormat, width: usize, raw: &[u8], copy: &[u8]) -> bool {
    let row = width * format.bytes();
    [0, raw.len() - row].into_iter().all(|start| {
        let row = start..start + row;
        same_pixels(format, &raw[row.clone()], &copy[row])
    })
}

fn same_pixels(format: PixelFormat, raw: &[u8], copy: &[u8]) -> bool {
    let bits = match format {
        PixelFormat::Mono8 => return raw == copy,
        PixelFormat::Mono10 => 10,
        PixelFormat::Mono12 => 12,
    };
    let raw = raw.as_chunks::<2>().0.iter();
    let copy = copy.as_chunks::<2>().0.iter();
    raw.map(|word| u16::from_le_bytes(*word) >> (16 - bits))
        .eq(copy.map(|pixel| u16::from_ne_bytes(*pixel)))
}

fn last(times: &[Duration]) -> String {
    match times.last() {
        Some(took) => format!("{took:?}"),
        None => "none".into(),
    }
}

/// `times` has one entry for each image from the first.
pub fn longest(times: &[Duration]) -> String {
    match (0..times.len()).max_by_key(|index| times[*index]) {
        Some(index) => format!("{:?} at image {}", times[index], index + 1),
        None => "none".into(),
    }
}

/// When the images of one channel were transferred and taken, and what the program did in
/// between.
pub struct Times {
    channel: u32,
    /// Of the clock of the board, per second.
    frequency: f64,
    /// When each transfer ended.
    ticks: Vec<u64>,
    /// From the end of each transfer until the image was taken, in seconds. The two clocks
    /// start at different moments, so only differences mean something.
    delays: Vec<f64>,
    /// How long each call took that returned an image.
    waits: Vec<Duration>,
    /// How long it took to copy each image, without the time until its thread began.
    copies: Vec<Duration>,
}

impl Times {
    pub fn new(channel: u32, frequency: u64) -> Self {
        Self {
            channel,
            frequency: frequency as f64,
            ticks: vec![],
            delays: vec![],
            waits: vec![],
            copies: vec![],
        }
    }

    /// Notes an image. The call for it began at `called` and returned at `received`.
    pub fn received(&mut self, ticks: u64, called: Duration, received: Duration) {
        self.ticks.push(ticks);
        self.delays
            .push(received.as_secs_f64() - ticks as f64 / self.frequency);
        self.waits.push(received - called);
    }

    /// How much later than the fastest image so far each one was taken, in milliseconds.
    fn lateness(&self) -> Vec<f64> {
        let fastest = self.delays.iter().copied().fold(f64::INFINITY, f64::min);
        let late = |delay: &f64| (delay - fastest) * 1e3;
        self.delays.iter().map(late).collect()
    }

    /// The last two images, for the reader of an error. If the program paused for so long
    /// that the buffers became full, the last image is about as late as they last. If it is
    /// not, the buffers cannot have been full of images that waited for the program.
    pub fn latest(&self) -> String {
        let late = self.lateness();
        let image = |back: usize| match late.len().checked_sub(back) {
            Some(index) if index < late.len() => format!("{:.3} ms", late[index]),
            _ => "none".into(),
        };
        format!(
            "DMA {}: taken later than the fastest image: this one {}, the one before {}; last copy {}, last wait {}",
            self.channel,
            image(1),
            image(2),
            last(&self.copies),
            last(&self.waits)
        )
    }

    fn report(&self) {
        let (channel, late, copies) = (self.channel, self.lateness(), &self.copies);
        let Some(slowest) = (0..late.len()).max_by(|a, b| late[*a].total_cmp(&late[*b])) else {
            return;
        };
        let mut sorted = late.clone();
        sorted.sort_by(f64::total_cmp);
        let part = |part: f64| sorted[((sorted.len() - 1) as f64 * part) as usize];
        println!(
            "measurement: DMA {channel}: received later than the fastest image: median {:.3} ms, 99% {:.3} ms, longest {:.3} ms",
            part(0.5),
            part(0.99),
            part(1.)
        );
        // An image is also received late if the copy before it took long.
        let before = slowest.checked_sub(1).map(|before| copies[before]);
        println!(
            "measurement: DMA {channel}: slowest image {}, its copy took {:?}, the copy before {before:?}, longest copy {}",
            slowest + 1,
            copies[slowest],
            longest(copies)
        );
    }
}

/// By how many pixels a gradient moves to the left from each image to the next, given the
/// values along their diagonals. It must be as many each time, and not 0.
pub fn even_move(images: &[Vec<u16>]) -> Result<usize, String> {
    let moves = images.windows(2).map(|pair| moved(&pair[0], &pair[1]));
    let moves: Vec<_> = moves.collect();
    match moves[..] {
        [Some(step), ..] if step > 0 && moves.iter().all(|moved| *moved == Some(step)) => Ok(step),
        _ => Err(format!("the images moved by {moves:?} pixels")),
    }
}

/// `None` if it is another gradient.
fn moved(before: &[u16], after: &[u16]) -> Option<usize> {
    (0..after.len()).find(|moved| after[..after.len() - moved] == before[*moved..])
}

/// Every image must have been transferred after the one before, and all of them in about the
/// time that the generator needed. The limits are wide, because two clocks are compared and
/// one image can come late. They find a clock that stands still or has another frequency.
fn check_times(channel: u32, ticks: &[u64], frequency: f64, rate: f64) -> Outcome<()> {
    if let Some(wrong) = ticks.windows(2).position(|pair| pair[1] <= pair[0]) {
        let number = wrong + 2;
        return Err(format!("DMA {channel}: image {number} is not later than the last").into());
    }
    let (Some(first), Some(last)) = (ticks.first(), ticks.last()) else {
        return Ok(());
    };
    let took = (last - first) as f64 / frequency;
    let expected = (ticks.len() - 1) as f64 / rate;
    println!(
        "DMA {channel}: first to last transfer {took:.6} s, for the generator {expected:.6} s"
    );
    if (took - expected).abs() > expected / 100. + 1. / rate {
        return Err(format!("DMA {channel}: the timestamps do not fit the rate").into());
    }
    Ok(())
}

/// Of this thread, from the scheduler of Linux.
fn processor_time() -> Duration {
    let text = std::fs::read_to_string("/proc/thread-self/schedstat").unwrap_or_default();
    let nanoseconds = text.split(' ').next().and_then(|first| first.parse().ok());
    Duration::from_nanos(nanoseconds.unwrap_or(0))
}
