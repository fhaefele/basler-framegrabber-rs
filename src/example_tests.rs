//! Runs parts of the hardware tests against a simulated board, to see that they notice what
//! they are for.

use crate::Counter;
use crate::board::Board;
use crate::driver::Applet;
use crate::driver::simulated::{Metadata, Simulated, camera};
use crate::parameter::{PixelFormat, Raw};

#[allow(dead_code)]
#[path = "../examples/capture.rs"]
mod capture;

use capture::Rig;
use capture::shared::{Outcome, Setup};

const WIDTH: usize = 64;
const HEIGHT: usize = 4;

/// What goes wrong at one moment.
#[derive(Clone, Copy, PartialEq)]
enum Wrong {
    Nothing,
    /// The first camera skips the second of all pulses.
    Skips,
}

/// Runs a test with two cameras that send a moving gradient. Each start of the generator
/// sends five pulses at once, or as many as `pulses` says for the first ones.
fn with_cameras(
    wrong: Wrong,
    mut pulses: Vec<u32>,
    test: impl FnOnce(&Rig) -> Outcome<()>,
) -> Outcome<()> {
    let mut cameras = vec![camera("cam-x", 1, 0), camera("cam-y", 0, 3)];
    for camera in &mut cameras {
        let text = || Raw::Text(String::new());
        camera.features.extend(
            [
                ("OffsetY", Raw::Int(0)),
                ("BslResultingAcquisitionFrameRate", Raw::Float(200.)),
                ("BslResultingTransferFrameRate", Raw::Float(200.)),
                ("TriggerSelector", text()),
                ("TriggerSource", text()),
                ("TestPattern", text()),
            ]
            .map(|(name, value)| (name.into(), value)),
        );
    }
    let sim = Simulated::new(cameras);
    pulses.reverse();
    let mut sent = 0;
    // Of the first camera.
    let mut position = 0;
    sim.state().on_trigger = Some(Box::new(move |sim: &Simulated| {
        for _ in 0..pulses.pop().unwrap_or(5) {
            sent += 1;
            let count = (1, Applet::Counter(Counter::PulsesOut));
            *sim.state().words.entry(count).or_default() += 1;
            if sim.ring(0).is_some() {
                deliver(sim, 0, sent);
            }
            if sim.ring(1).is_none() || wrong == Wrong::Skips && sent == 2 {
                continue;
            }
            position += 1;
            deliver(sim, 1, position);
        }
    }));
    let board = Board::open_with(sim.clone(), None, &[]).unwrap();
    let setup = Setup {
        serials: ["cam-x".into(), "cam-y".into()],
        width: WIDTH as i64,
        height: HEIGHT as i64,
        format: PixelFormat::Mono8,
        exposure: 1000.,
        rate: 100.,
    };
    let result = Rig::start(&board, &setup).and_then(|rig| test(&rig));
    board.close().unwrap();
    sim.assert_released();
    result
}

fn deliver(sim: &Simulated, channel: u32, position: u32) {
    let pixel = |index| (index % WIDTH + index / WIDTH) as u32 + position;
    let pixels: Vec<_> = (0..WIDTH * HEIGHT)
        .map(|index| pixel(index) as u8)
        .collect();
    sim.deliver_with(channel, &pixels, Metadata::default());
}

#[test]
fn a_skipped_pulse_is_noticed_before_the_channel_stops() {
    let test = |wrong| with_cameras(wrong, vec![2], |rig| rig.stop_while_waiting());
    test(Wrong::Nothing).unwrap();
    let error = test(Wrong::Skips).unwrap_err().to_string();
    assert!(
        error.contains("DMA 1: 1 images and 0 lost for 2 pulses"),
        "{error}"
    );
}
