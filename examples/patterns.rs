//! Checks pixel values with the test patterns of two cameras, in Mono8, Mono10 and Mono12.
//!
//! Arguments: `SERIAL_1 SERIAL_2 WIDTH HEIGHT fixed|moving`
//!
//! Width and height must add up to more than 4097, so that one image shows a whole gradient.
//!
//! `fixed` compares every pixel of a black, a white and a gradient image with the expected
//! value after [`Image::copy_to`]. `moving` holds an image of a gradient that moves, while
//! many others arrive. The held one must not change, and every other one must differ.
//!
//! The vendor documents the patterns only roughly: a black and a white image, a fixed and
//! a moving diagonal gradient from 0 to 255 for 8 bits, and a moving one from 0 to 4095 for
//! 12 bits. This test assumes that white is the largest value of the format, and that a
//! gradient depends only on the sum of column and row, rises in equal steps and starts again
//! at 0. What the camera sends is printed, so that a wrong assumption can be told from a
//! wrong pixel.
//!
//! The test pattern is switched off at the end, also after an error. If the program is
//! killed, it stays on until it is changed or the camera loses its power.
mod shared;

use basler_framegrabber::parameter::*;
use basler_framegrabber::{Board, Image};
use shared::{BUFFERS, Outcome, Pair, Setup, test_board};

const USAGE: &str = "arguments: SERIAL_1 SERIAL_2 WIDTH HEIGHT fixed|moving";
const FORMATS: [PixelFormat; 3] = [PixelFormat::Mono8, PixelFormat::Mono10, PixelFormat::Mono12];

fn main() -> Outcome<()> {
    let arguments: Vec<_> = std::env::args().skip(1).collect();
    let Ok([first, second, width, height, test]) = <[String; 5]>::try_from(arguments) else {
        return Err(USAGE.into());
    };
    let test = match &*test {
        "fixed" => fixed,
        "moving" => moving,
        _ => return Err(USAGE.into()),
    };
    let setup = Setup {
        serials: [first, second],
        width: width.parse()?,
        height: height.parse()?,
        format: PixelFormat::Mono8,
        exposure: 1000.,
        // Leaves time to look at every pixel.
        rate: 10.,
    };
    if setup.width + setup.height <= 4097 {
        return Err("width and height must add up to more than 4097".into());
    }
    test_board(&setup.serials, |board| run(board, &setup, test))
}

fn run(board: &Board, setup: &Setup, test: fn(&Pair) -> Outcome<()>) -> Outcome<()> {
    let pair = Pair::new(board, setup)?;
    for channel in pair.channels {
        // They could change the values.
        board.write(channel, GAIN, 0.)?;
        board.write(channel, BLACK_LEVEL, 0.)?;
        board.write(channel, GAMMA, 1.)?;
    }
    let result = test(&pair);
    // Not left to the next user of the cameras, whatever happened.
    let mut ended = pair.generator(TriggerState::SyncStop);
    for channel in pair.channels {
        let off = board
            .stop(channel)
            .and_then(|()| board.write(channel, TEST_PATTERN, "Off"));
        if let Err(error) = off {
            eprintln!("DMA {channel}: the test pattern may still be on: {error}");
            ended = ended.and(Err(error.into()));
        }
    }
    result.and(ended)
}

fn start(pair: &Pair, format: PixelFormat, pattern: &str) -> Outcome<()> {
    for channel in pair.channels {
        pair.board.stop(channel)?;
        pair.board.write(channel, PIXEL_FORMAT, format)?;
        pair.board.write(channel, TEST_PATTERN, pattern)?;
    }
    for channel in pair.channels {
        pair.board.start(channel, BUFFERS)?;
    }
    pair.generator(TriggerState::Active)
}

/// Stops the generator and discards what is left.
fn finish(pair: &Pair) -> Outcome<()> {
    pair.generator(TriggerState::SyncStop)?;
    for channel in pair.channels {
        while let Some(image) = pair.rest(channel)? {
            image.release()?;
        }
    }
    Ok(())
}

fn fixed(pair: &Pair) -> Outcome<()> {
    for format in FORMATS {
        for pattern in ["Black", "White", "Testimage1"] {
            start(pair, format, pattern)?;
            for channel in pair.channels {
                let [first, second] = [Pixels::next(pair, channel)?, Pixels::next(pair, channel)?];
                first.print(channel, pattern);
                let checked = match pattern {
                    "Black" => first.all(0),
                    "White" => first.all(first.largest()),
                    _ => first
                        .gradient(pattern)
                        .map(|gradient| println!("  {gradient:?}")),
                };
                checked.map_err(|error| format!("DMA {channel} {format} {pattern}: {error}"))?;
                if first.values != second.values {
                    return Err(format!("DMA {channel} {format} {pattern}: images differ").into());
                }
            }
            finish(pair)?;
        }
    }
    Ok(())
}

fn moving(pair: &Pair) -> Outcome<()> {
    for format in FORMATS {
        let pattern = match format {
            PixelFormat::Mono8 => "Testimage2",
            PixelFormat::Mono10 | PixelFormat::Mono12 => "Testimage3",
        };
        start(pair, format, pattern)?;
        for channel in pair.channels {
            let fail = |text: String| format!("DMA {channel} {format} {pattern}: {text}");
            let held = pair.next(channel)?;
            let before = held.raw().to_vec();
            let first = Pixels::of(&held)?;
            first.print(channel, pattern);
            let gradient = first.gradient(pattern).map_err(fail)?;
            println!("  {gradient:?}");

            let mut previous = (held.frame().number, gradient);
            let mut moves = vec![];
            // Each of the other buffers is used several times.
            for _ in 0..3 * BUFFERS {
                let image = pair.next(channel)?;
                let number = image.frame().number;
                if image.raw() == before {
                    return Err(fail(format!("image {number} equals the held one")).into());
                }
                let gradient = Pixels::of(&image)?.gradient(pattern).map_err(fail)?;
                image.release()?;
                let moved = gradient.moved_since(&previous.1).map_err(fail)?;
                moves.push((number - previous.0, moved));
                if moved == 0 {
                    return Err(fail(format!("image {number} equals the one before")).into());
                }
                previous = (number, gradient);
            }
            if held.raw() != before {
                return Err(fail("the held image changed".into()).into());
            }
            println!(
                "  image {} stayed unchanged until image {}",
                held.frame().number,
                previous.0
            );
            held.release()?;
            moves.sort();
            moves.dedup();
            println!("  (images, pixels moved): {moves:?}");
        }
        finish(pair)?;
    }
    Ok(())
}

/// The pixels of one image as [`Image::copy_to`] writes them.
struct Pixels {
    width: usize,
    format: PixelFormat,
    values: Vec<u16>,
}

impl Pixels {
    fn next(pair: &Pair, channel: u32) -> Outcome<Self> {
        let image = pair.next(channel)?;
        let pixels = Self::of(&image)?;
        image.release()?;
        Ok(pixels)
    }

    fn of(image: &Image) -> Outcome<Self> {
        let mut bytes = vec![0; image.frame().bytes];
        image.copy_to(&mut bytes)?;
        let values = match image.format() {
            PixelFormat::Mono8 => bytes.into_iter().map(u16::from).collect(),
            PixelFormat::Mono10 | PixelFormat::Mono12 => {
                let pixels = bytes.as_chunks::<2>().0;
                pixels.iter().map(|v| u16::from_ne_bytes(*v)).collect()
            }
        };
        let pixels = Self {
            width: image.width() as usize,
            format: image.format(),
            values,
        };
        if pixels.values.len() != pixels.width * image.height() as usize {
            return Err(format!("the number of pixels does not fit the size: {image:?}").into());
        }
        Ok(pixels)
    }

    fn largest(&self) -> u16 {
        match self.format {
            PixelFormat::Mono8 => 0xff,
            PixelFormat::Mono10 => 0x3ff,
            PixelFormat::Mono12 => 0xfff,
        }
    }

    fn print(&self, channel: u32, pattern: &str) {
        let column: Vec<_> = self.values.iter().step_by(self.width).take(8).collect();
        println!(
            "DMA {channel} {} {pattern}: first row {:?}, first column {column:?}, values {:?} to {:?}",
            self.format,
            &self.values[..self.width.min(8)],
            self.values.iter().min(),
            self.values.iter().max()
        );
    }

    fn at(&self, index: usize) -> String {
        let (column, row) = (index % self.width, index / self.width);
        format!("column {column}, row {row}: {}", self.values[index])
    }

    fn all(&self, expected: u16) -> Result<(), String> {
        match self.values.iter().position(|value| *value != expected) {
            Some(wrong) => Err(format!("{}, expected {expected}", self.at(wrong))),
            None => Ok(()),
        }
    }

    /// Derives the rule from the first row and the last column, and compares every pixel
    /// with it.
    fn gradient(&self, pattern: &str) -> Result<Gradient, String> {
        let last_column = self.values.iter().skip(self.width - 1).step_by(self.width);
        let first_row = self.values[..self.width - 1].iter();
        let diagonals: Vec<_> = first_row.chain(last_column).copied().collect();
        let gradient = Gradient::derive(&diagonals)?;
        let limit = u32::from(self.largest()) + 1;
        // Only these two ranges are documented. In other formats the camera could send the
        // values unchanged or scaled.
        let in_range = match (self.format, pattern) {
            (PixelFormat::Mono8, _) | (PixelFormat::Mono12, "Testimage3") => gradient.end == limit,
            _ => gradient.end.is_power_of_two() && gradient.end <= limit,
        };
        if !in_range {
            return Err(format!("unexpected range of values: {gradient:?}"));
        }
        for (index, value) in self.values.iter().enumerate() {
            let expected = gradient.value(index % self.width + index / self.width);
            if *value != expected {
                return Err(format!("{}, expected {expected}", self.at(index)));
            }
        }
        Ok(gradient)
    }
}

/// The value at column + row = `n` is `step * ((n + offset) / repeat)`, starting again at 0
/// when it reaches `end`.
#[derive(Debug, PartialEq)]
struct Gradient {
    step: u32,
    repeat: usize,
    end: u32,
    offset: usize,
}

impl Gradient {
    fn derive(diagonals: &[u16]) -> Result<Self, String> {
        let runs: Vec<_> = diagonals.chunk_by(|a, b| a == b).collect();
        // The first and the last one can be cut off.
        let repeat = runs.get(1).filter(|_| runs.len() > 2).map(|run| run.len());
        let repeat = repeat.ok_or("this is not a gradient")?;
        let steps = runs.windows(2);
        let rises = steps.filter_map(|pair| pair[1][0].checked_sub(pair[0][0]));
        let step = u32::from(rises.min().ok_or("the gradient does not rise")?);
        let largest = diagonals.iter().max().copied().unwrap_or(0);
        let end = u32::from(largest) + step;
        let first = u32::from(diagonals[0]);
        if !first.is_multiple_of(step) || !end.is_multiple_of(step) {
            return Err(format!("not all values are multiples of the step {step}"));
        }
        let missing = repeat.checked_sub(runs[0].len());
        let missing = missing.ok_or("values are repeated differently often")?;
        Ok(Self {
            step,
            repeat,
            end,
            offset: (first / step) as usize * repeat + missing,
        })
    }

    /// In pixels.
    fn period(&self) -> usize {
        (self.end / self.step) as usize * self.repeat
    }

    fn value(&self, diagonal: usize) -> u16 {
        let position = (diagonal + self.offset) % self.period() / self.repeat;
        (position as u32 * self.step) as u16
    }

    /// By how many pixels the gradient has moved to the left.
    fn moved_since(&self, before: &Self) -> Result<usize, String> {
        let period = self.period();
        let same = (self.step, self.repeat, self.end) == (before.step, before.repeat, before.end);
        if !same {
            return Err(format!("the gradient changed from {before:?} to {self:?}"));
        }
        Ok((self.offset + period - before.offset % period) % period)
    }
}
