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

use basler_framegrabber::Board;
use basler_framegrabber::parameter::*;
use shared::{Outcome, Pair, Pixels, Setup, moving_pattern, test_board};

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
    pair.end_patterns(result)
}

fn start(pair: &Pair, format: PixelFormat, pattern: &str) -> Outcome<()> {
    for channel in pair.channels {
        pair.board.stop(channel)?;
        pair.board.write(channel, PIXEL_FORMAT, format)?;
        pair.board.write(channel, TEST_PATTERN, pattern)?;
    }
    for channel in pair.channels {
        pair.board.start(channel, pair.buffers)?;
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
                let [first, second] = [next_pixels(pair, channel)?, next_pixels(pair, channel)?];
                print(&first, channel, format, pattern);
                let checked = match pattern {
                    "Black" => all(&first, 0),
                    "White" => all(&first, largest(format)),
                    _ => {
                        gradient(&first, format, pattern).map(|gradient| println!("  {gradient:?}"))
                    }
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
        let pattern = moving_pattern(format);
        start(pair, format, pattern)?;
        for channel in pair.channels {
            let fail = |text: String| format!("DMA {channel} {format} {pattern}: {text}");
            let held = pair.next(channel)?;
            let before = held.raw().to_vec();
            let first = Pixels::of(&held)?;
            print(&first, channel, format, pattern);
            let offset = gradient(&first, format, pattern).map_err(fail)?;
            println!("  {offset:?}");

            let mut previous = (held.frame().number, offset);
            let mut moves = vec![];
            // Each of the other buffers is used several times.
            for _ in 0..3 * pair.buffers {
                let image = pair.next(channel)?;
                let number = image.frame().number;
                if image.raw() == before {
                    return Err(fail(format!("image {number} equals the held one")).into());
                }
                let offset = gradient(&Pixels::of(&image)?, format, pattern).map_err(fail)?;
                image.release()?;
                let moved = offset.moved_since(&previous.1).map_err(fail)?;
                moves.push((number - previous.0, moved));
                if moved == 0 {
                    return Err(fail(format!("image {number} equals the one before")).into());
                }
                previous = (number, offset);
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

fn next_pixels(pair: &Pair, channel: u32) -> Outcome<Pixels> {
    let image = pair.next(channel)?;
    let pixels = Pixels::of(&image)?;
    image.release()?;
    Ok(pixels)
}

fn print(pixels: &Pixels, channel: u32, format: PixelFormat, pattern: &str) {
    let Pixels { width, values } = pixels;
    let column: Vec<_> = values.iter().step_by(*width).take(8).collect();
    println!(
        "DMA {channel} {format} {pattern}: first row {:?}, first column {column:?}, values {:?} to {:?}",
        &values[..8.min(*width)],
        values.iter().min(),
        values.iter().max()
    );
}

fn largest(format: PixelFormat) -> u16 {
    match format {
        PixelFormat::Mono8 => 0xff,
        PixelFormat::Mono10 => 0x3ff,
        PixelFormat::Mono12 => 0xfff,
    }
}

fn all(pixels: &Pixels, expected: u16) -> Result<(), String> {
    match pixels.values.iter().position(|value| *value != expected) {
        Some(wrong) => Err(format!("{}, expected {expected}", pixels.at(wrong))),
        None => Ok(()),
    }
}

/// Derives the rule from the diagonals and compares each of them with it.
fn gradient(pixels: &Pixels, format: PixelFormat, pattern: &str) -> Result<Gradient, String> {
    let diagonals = pixels.diagonals()?;
    let gradient = Gradient::derive(&diagonals)?;
    let limit = u32::from(largest(format)) + 1;
    // Only these two ranges are documented. In other formats the camera could send the
    // values unchanged or scaled.
    let in_range = match (format, pattern) {
        (PixelFormat::Mono8, _) | (PixelFormat::Mono12, "Testimage3") => gradient.end == limit,
        _ => gradient.end.is_power_of_two() && gradient.end <= limit,
    };
    if !in_range {
        return Err(format!("unexpected range of values: {gradient:?}"));
    }
    for (diagonal, value) in diagonals.iter().enumerate() {
        let expected = gradient.value(diagonal);
        if *value != expected {
            return Err(format!("diagonal {diagonal}: {value}, expected {expected}"));
        }
    }
    Ok(gradient)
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
