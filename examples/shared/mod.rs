//! What both hardware tests need: two cameras that listen to the generator of the first one.
use basler_framegrabber::parameter::*;
use basler_framegrabber::{Board, Image, Wait};
use std::time::{Duration, Instant};

pub type Outcome<T> = Result<T, Box<dyn std::error::Error>>;

pub struct Setup {
    pub serials: [String; 2],
    pub width: i64,
    pub height: i64,
    pub format: PixelFormat,
    /// Microseconds.
    pub exposure: f64,
    /// Hertz.
    pub rate: f64,
}

/// Opens the board, runs the test and closes the board, also if the test failed.
pub fn test_board(serials: &[String; 2], test: impl FnOnce(&Board) -> Outcome<()>) -> Outcome<()> {
    if serials[0] == serials[1] {
        return Err("pass two different serial numbers".into());
    }
    let board = Board::open(None, serials)?;
    let result = test(&board);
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

pub struct Pair<'a> {
    pub board: &'a Board,
    pub channels: [u32; 2],
    /// Of each channel.
    pub buffers: u32,
    /// Hertz.
    pub rate: f64,
    /// Longest time from the end of the generator until its last image has arrived.
    quiet: Duration,
}

impl<'a> Pair<'a> {
    /// Applies all settings and starts nothing.
    pub fn new(board: &'a Board, setup: &Setup) -> Outcome<Self> {
        let mut channels = [0; 2];
        for (channel, serial) in channels.iter_mut().zip(&setup.serials) {
            let camera = board.cameras().find(|camera| &camera.serial == serial);
            *channel = camera.ok_or("a camera is gone")?.dma;
        }
        for channel in channels {
            board.write(channel, TRIGGER_STATE, TriggerState::SyncStop)?;
        }
        for channel in channels {
            configure(board, channel, channels[0], setup)?;
        }
        check_rate(board, channels, setup.rate)?;
        Ok(Self {
            board,
            channels,
            // For 0.1 s, because an image was once received 15 ms late.
            buffers: (setup.rate / 10.).ceil().max(10.) as u32,
            rate: setup.rate,
            quiet: Duration::from_millis(100) + Duration::from_secs_f64(setup.exposure / 1e6),
        })
    }

    pub fn generator(&self, state: TriggerState) -> Outcome<()> {
        self.board.write(self.channels[0], TRIGGER_STATE, state)?;
        Ok(())
    }

    /// Stops the generator and waits until its last image must have arrived. An image is taken
    /// only after that, because it frees a buffer, which a later image would then use.
    pub fn end_pulses(&self) -> Outcome<()> {
        self.generator(TriggerState::SyncStop)?;
        std::thread::sleep(self.quiet);
        Ok(())
    }

    /// Stops both channels and switches their test patterns off, whatever happened before,
    /// so that the next user of the cameras does not record them.
    pub fn end_patterns(&self, result: Outcome<()>) -> Outcome<()> {
        let mut ended = self.generator(TriggerState::SyncStop);
        for channel in self.channels {
            let off = self
                .board
                .stop(channel)
                .and_then(|()| self.board.write(channel, TEST_PATTERN, "Off"));
            if let Err(error) = off {
                eprintln!("DMA {channel}: the test pattern may still be on: {error}");
                ended = ended.and(Err(error.into()));
            }
        }
        result.and(ended)
    }

    /// Longest time until the generator has sent `pulses` and their images have arrived.
    pub fn time_for(&self, pulses: u64) -> Duration {
        Duration::from_secs(1) + Duration::from_secs_f64(pulses as f64 / self.rate)
    }

    /// The next image, which must come.
    pub fn next(&self, channel: u32) -> Outcome<Image<'a>> {
        // After an overflow the first images are lost as well.
        let deadline = Instant::now() + self.time_for(4);
        match self.board.wait_image(channel, deadline)? {
            Wait::Image(image) => Ok(image),
            other => Err(format!("DMA {channel}: no image but {other:?}").into()),
        }
    }
}

/// Above these rates a camera skips pulses. It takes the size, the format and the exposure
/// into account.
fn check_rate(board: &Board, channels: [u32; 2], rate: f64) -> Outcome<()> {
    let mut refused = vec![];
    for channel in channels {
        let sensor = board.read(channel, RESULTING_ACQUISITION_FRAME_RATE)?;
        let link = board.read(channel, RESULTING_TRANSFER_FRAME_RATE)?;
        println!(
            "DMA {channel}: with these settings the camera allows {sensor:.3} Hz for the sensor and {link:.3} Hz for the transfer"
        );
        if ![sensor, link].iter().all(|highest| rate <= *highest) {
            refused.push(format!(
                "DMA {channel} allows at most {:.3} Hz",
                sensor.min(link)
            ));
        }
    }
    if !refused.is_empty() {
        let refused = refused.join(" and ");
        return Err(format!("{rate} Hz is too fast for these settings: {refused}").into());
    }
    Ok(())
}

fn configure(board: &Board, channel: u32, generator: u32, setup: &Setup) -> Outcome<()> {
    // The offsets limit the size.
    board.write(channel, OFFSET_X, 0)?;
    board.write(channel, OFFSET_Y, 0)?;
    board.write(channel, WIDTH, setup.width)?;
    board.write(channel, HEIGHT, setup.height)?;
    board.write(channel, PIXEL_FORMAT, setup.format)?;
    board.write(channel, TEST_PATTERN, "Off")?;
    board.write(channel, TRIGGER_SELECTOR, "FrameStart")?;
    board.write(channel, TRIGGER_SOURCE, "CxpTrigger0")?;
    board.write(channel, TRIGGER_MODE, "On")?;
    // In other modes the exposure can end with the pulse, whose end is not sent. The vendor
    // asks for the trigger mode first.
    board.write(channel, EXPOSURE_MODE, "Timed")?;
    board.write(channel, EXPOSURE_TIME, setup.exposure)?;

    let generator = Generator::of_channel(generator).ok_or("no generator")?;
    let source = LinkTriggerSource(generator);
    board.write(channel, AREA_TRIGGER_MODE, AreaTriggerMode::Generator)?;
    board.write(channel, TRIGGER_OUTPUT_FREQUENCY, setup.rate)?;
    board.write(channel, PULSE_GENERATOR_WIDTH, 4.)?;
    board.write(channel, LINK_TRIGGER_SOURCE, source)?;
    let counted = StatisticsSource::PulseGenerator0;
    board.write(channel, TRIGGER_OUT_STATISTICS_SOURCE, counted)?;
    board.enable_missed_events(channel)?;
    Ok(())
}

/// The pixels of one image as [`Image::copy_to`] writes them.
pub struct Pixels {
    pub width: usize,
    pub values: Vec<u16>,
}

impl Pixels {
    pub fn of(image: &Image) -> Outcome<Self> {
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
            values,
        };
        if pixels.values.len() != pixels.width * image.height() as usize {
            return Err(format!("the number of pixels does not fit the size: {image:?}").into());
        }
        Ok(pixels)
    }

    /// The values along the first row and then down the last column. In a diagonal gradient
    /// they are all there is, because each pixel depends only on the sum of column and
    /// row. Fails if one pixel does not, as in an image that is made up of two.
    pub fn diagonals(&self) -> Result<Vec<u16>, String> {
        let first_row = self.values[..self.width - 1].iter();
        let last_column = self.values.iter().skip(self.width - 1).step_by(self.width);
        let diagonals: Vec<_> = first_row.chain(last_column).copied().collect();
        for (row, values) in self.values.chunks(self.width).enumerate() {
            let expected = &diagonals[row..][..self.width];
            // Comparing whole rows first is much faster.
            if values != expected {
                let differs = values.iter().zip(expected).position(|(a, b)| a != b);
                let column = differs.unwrap_or_default();
                return Err(format!(
                    "{}, expected {} as on the rest of its diagonal",
                    self.at(row * self.width + column),
                    expected[column]
                ));
            }
        }
        Ok(diagonals)
    }

    pub fn at(&self, index: usize) -> String {
        let (column, row) = (index % self.width, index / self.width);
        format!("column {column}, row {row}: {}", self.values[index])
    }
}

/// The test pattern of a diagonal gradient that moves left by one pixel with each image.
pub fn moving_pattern(format: PixelFormat) -> &'static str {
    match format {
        PixelFormat::Mono8 => "Testimage2",
        PixelFormat::Mono10 | PixelFormat::Mono12 => "Testimage3",
    }
}
