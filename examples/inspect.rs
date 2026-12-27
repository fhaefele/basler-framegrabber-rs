//! Prints the settings and counters of an idle board. The only thing it writes is which
//! error counter of a camera is read, and it sets that back. But opening the board stops its
//! generators and sets both front outputs to ground.
use basler_framegrabber::parameter::*;
use basler_framegrabber::{Board, Counter, Result};
use std::fmt::Debug;
use std::thread::sleep;
use std::time::Duration;

fn show<T: Setting<Reading: Debug>, A>(board: &Board, channel: u32, parameter: Parameter<T, A>) {
    match board.read(channel, parameter) {
        Ok(value) => println!("{}: {value:?}", parameter.name()),
        Err(error) => println!("{}: {error}", parameter.name()),
    }
}

fn show_range<T: Number<Reading: Debug> + Debug, A>(
    board: &Board,
    channel: u32,
    parameter: Parameter<T, A>,
) {
    show(board, channel, parameter);
    match board.limits(channel, parameter) {
        Ok(limits) => println!("  {limits:?}"),
        Err(error) => println!("  {error}"),
    }
}

/// Reads the camera's own counters twice, because one value alone says little.
fn show_link_errors(board: &Board, channel: u32) -> Result<()> {
    let pause = Duration::from_secs(1);
    let before = board.link_errors(channel)?;
    sleep(pause);
    let after = board.link_errors(channel)?;
    if after.counts().is_empty() {
        println!("the camera has no counters for errors of the link");
        return Ok(());
    }
    println!("errors of the link that the camera counted:");
    for counter in after.counts() {
        match &counter.count {
            Ok(count) => println!("  {}: {count}", counter.name),
            Err(error) => println!("  {}: {error}", counter.name),
        }
    }
    println!(
        "  These values may include everything since the link came up. They do not tell whether it is good, nor which of two links is worse. Only a rise during a transfer of images does."
    );
    println!("  rise in {pause:?}: {}", after.since(&before));
    let counts = before.counts().iter();
    for error in counts.filter_map(|counter| counter.count.as_ref().err()) {
        println!("  in the first reading: {error}");
    }
    println!(
        "  A rise of 0 does not show that the link is good, because this board is idle. `capture` shows the rise while images are transferred."
    );
    Ok(())
}

fn main() -> Result<()> {
    let board = Board::open(None, &[])?;
    println!("{} {} SDK {}", board.model, board.serial, board.version);
    for camera in board.cameras() {
        let channel = camera.dma;
        println!("{camera:?}, {} ticks/s", board.frequency(channel)?);

        show_range(&board, channel, WIDTH);
        show_range(&board, channel, HEIGHT);
        show_range(&board, channel, OFFSET_X);
        show_range(&board, channel, OFFSET_Y);
        show_range(&board, channel, EXPOSURE_TIME);
        show_range(&board, channel, GAIN);
        show_range(&board, channel, BLACK_LEVEL);
        show_range(&board, channel, GAMMA);
        show_range(&board, channel, TRIGGER_OUTPUT_FREQUENCY);
        show_range(&board, channel, PULSE_GENERATOR_WIDTH);

        show(&board, channel, LINK_CONFIGURATION_STATUS);
        show(&board, channel, PIXEL_FORMAT);
        show(&board, channel, TRIGGER_SOURCE);
        show(&board, channel, TRIGGER_MODE);
        show(&board, channel, TRIGGER_ACTIVATION);
        show(&board, channel, TRIGGER_STATE);
        show(&board, channel, AREA_TRIGGER_MODE);
        show(&board, channel, LINK_TRIGGER_SOURCE);
        show(&board, channel, LINK_TRIGGER_1_SOURCE);
        show(&board, channel, FRONT_INPUTS);
        show(&board, channel, FRONT_OUTPUT_0);
        show(&board, channel, FRONT_OUTPUT_1);
        show(&board, channel, MISSING_CAMERA_FRAME_RESPONSE);
        show(&board, channel, SENSOR_READOUT_TIME);
        show(&board, channel, RESULTING_TRANSFER_FRAME_RATE);
        show(&board, channel, ACQUISITION_FRAME_RATE_ENABLE);
        show(&board, channel, TEST_PATTERN);

        for counter in Counter::ALL {
            println!(
                "{counter}: {:?}, documented {:?}, applet maximum {:?}",
                board.counter(channel, counter),
                counter.width(),
                board.counter_maximum(channel, counter),
            );
        }
        if let Err(error) = show_link_errors(&board, channel) {
            println!("errors of the link that the camera counted: {error}");
        }
    }
    board.close()
}
