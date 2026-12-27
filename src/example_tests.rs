//! Runs parts of the hardware tests against a simulated board, to see that they notice what
//! they are for.

use crate::board::Board;
use crate::driver::simulated::{Metadata, Simulated, camera};
use crate::driver::{Applet, Driver, Symbol};
use crate::error::Error;
use crate::parameter::{PixelFormat, Raw, TriggerState};
use crate::{Counter, Operation};
use std::time::Duration;

#[allow(dead_code)]
#[path = "../examples/capture.rs"]
mod capture;

use capture::link_errors::link_error_rise;
use capture::shared::{Outcome, Setup};
use capture::{Rig, Times, even_move, longest, outer_rows_match};

const WIDTH: usize = 64;
const HEIGHT: usize = 4;
const RATE: f64 = 100.;
/// The simulated clock has 1e9 ticks per second.
const TICKS_PER_PULSE: u64 = 10_000_000;

const LINK_ERRORS: &str = "CxpErrorCounterValue[DuplicatedCharactersUncorrected]";

/// What goes wrong at one moment.
#[derive(Clone, Copy, PartialEq)]
enum Wrong {
    Nothing,
    /// The first camera skips the second of all pulses.
    Skips,
    /// The first image after a restart with the same buffers is the last one from before,
    /// and each new image comes one place later.
    Late,
    /// From the third start on, the gradient moves twice as far with each image.
    Faster,
    /// The second camera does not have one of the counters for errors of the link.
    Counter,
    /// The same, and the generator cannot be stopped.
    StaysOn,
    /// The board reports that this generator runs, until the first pulse of the first camera.
    RunsBefore(u32),
    /// The same, but from that pulse on.
    RunsAfter(u32),
    /// The same, and the generator of the first camera cannot be stopped.
    StuckAfter(u32),
    /// This cannot be read on this channel.
    Unreadable(u32, &'static str),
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
                ("ExposureMode", Raw::Text("TriggerWidth".into())),
                (
                    "CxpErrorCounterSelector",
                    Raw::Text("ConnectionLockLoss".into()),
                ),
                ("CxpErrorCounterValue[ConnectionLockLoss]", Raw::Int(0)),
                ("CxpErrorCounterValue[ControlPacketCrc]", Raw::Int(0)),
                (LINK_ERRORS, Raw::Int(7)),
            ]
            .map(|(name, value)| (name.into(), value)),
        );
    }
    if matches!(wrong, Wrong::Counter | Wrong::StaysOn) {
        let counter = "CxpErrorCounterValue[ControlPacketCrc]";
        cameras[1].features.remove(counter);
    }
    let sim = Simulated::new(cameras);
    // This counter begins anew before the first pulses, and later has its old value again.
    let missing_acks = (Applet::Counter(Counter::TriggerAcksMissing), 0);
    sim.state().fields.insert(missing_acks, 9);
    pulses.reverse();
    let mut sent = 0;
    // Of the first camera.
    let (mut position, mut late, mut ring, mut starts) = (0, 0, None, 0);
    sim.state().on_trigger = Some(Box::new(move |sim: &Simulated| {
        let missing = if sent == 0 { 1 } else { 9 };
        sim.state().fields.insert(missing_acks, missing);
        if matches!(wrong, Wrong::StaysOn | Wrong::StuckAfter(_)) {
            sim.fail_parameter(Operation::WriteParameter, 1, "TriggerState", -2042);
        }
        match wrong {
            Wrong::RunsBefore(generator) => report(sim, generator, TriggerState::SyncStop),
            Wrong::RunsAfter(generator) | Wrong::StuckAfter(generator) => {
                report(sim, generator, TriggerState::Active);
            }
            _ => {}
        }
        for _ in 0..pulses.pop().unwrap_or(5) {
            sent += 1;
            let count = (1, Applet::Counter(Counter::PulsesOut));
            *sim.state().words.entry(count).or_default() += 1;
            // Only the link of the first camera is bad.
            let errors = (LINK_ERRORS.into(), Raw::Int(7 + i64::from(sent)));
            sim.state().cameras[0].features.extend([errors]);
            if sim.ring(0).is_some() {
                deliver(sim, 0, sent, sent);
            }
            let Some((current, delivered)) = sim.ring(1) else {
                continue;
            };
            if wrong == Wrong::Skips && sent == 2 {
                continue;
            }
            starts += u32::from(delivered == 0);
            let faster = wrong == Wrong::Faster && starts > 2;
            position += if faster { 2 } else { 1 };
            if delivered == 0 {
                let again = ring.replace(current) == Some(current);
                late = u32::from(again && wrong == Wrong::Late);
            }
            deliver(sim, 1, position - late, sent);
        }
    }));
    let board = Board::open_with(sim.clone(), None, &[]).unwrap();
    let setup = Setup {
        serials: ["cam-x".into(), "cam-y".into()],
        width: WIDTH as i64,
        height: HEIGHT as i64,
        format: PixelFormat::Mono8,
        exposure: 1000.,
        rate: RATE,
    };
    let result = Rig::start(&board, &setup).and_then(|rig| {
        match wrong {
            Wrong::RunsBefore(generator) => report(&sim, generator, TriggerState::Active),
            Wrong::Unreadable(channel, name) => {
                sim.fail_parameter(Operation::ReadParameter, channel, name, -2070);
            }
            _ => {}
        }
        test(&rig)
    });
    sim.heal();
    board.close().unwrap();
    sim.assert_released();
    let mut sending = false;
    for step in sim.take_steps() {
        if step.detail.starts_with("TriggerState ") {
            sending = step.detail.contains("Active");
        }
        let selects = step.detail.starts_with("CxpErrorCounterSelector ");
        assert!(!(sending && selects), "link errors read between pulses");
    }
    result
}

/// Lets the board report this state, whatever was written.
fn report(sim: &Simulated, generator: u32, state: TriggerState) {
    let code = sim.code(Symbol::TriggerState(state));
    let register = (generator, Applet::TriggerState);
    sim.state().words.insert(register, code);
}

/// Transfers the image of the pulse with the number `sent`.
fn deliver(sim: &Simulated, channel: u32, position: u32, sent: u32) {
    let pixel = |index| (index % WIDTH + index / WIDTH) as u32 + position;
    let pixels: Vec<_> = (0..WIDTH * HEIGHT)
        .map(|index| pixel(index) as u8)
        .collect();
    let metadata = Metadata {
        ticks: Some(TICKS_PER_PULSE * u64::from(sent)),
        ..Metadata::default()
    };
    sim.deliver_with(channel, &pixels, metadata);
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

#[test]
fn images_are_copied_and_accounted_for() {
    let capture = |wrong, images| with_cameras(wrong, vec![8], |rig| rig.capture(images));
    // Also if the generator sent more than asked for.
    for images in [8, 5] {
        capture(Wrong::Nothing, images).unwrap();
    }
    let error = capture(Wrong::Skips, 5).unwrap_err().to_string();
    assert!(
        error.contains("DMA 1: 7 images and 0 lost for 8 pulses"),
        "{error}"
    );
    assert!(
        error.contains("missing acknowledgements unknown"),
        "{error}"
    );
}

#[test]
fn a_copy_with_other_pixels_is_noticed() {
    use PixelFormat::{Mono8, Mono10, Mono12};
    let same = |format, raw: u16, copy: u16| {
        // The second pixel is 0 in both.
        let raw = [raw.to_le_bytes(), [0; 2]].concat();
        let copy = [copy.to_ne_bytes(), [0; 2]].concat();
        outer_rows_match(format, 2, &raw, &copy)
    };
    // Three rows of two pixels.
    let image = [1, 2, 3, 4, 5, 6];
    assert!(outer_rows_match(Mono8, 2, &image, &image));
    for wrong in [0, 1, 4, 5] {
        let mut copy = image;
        copy[wrong] = 0;
        assert!(!outer_rows_match(Mono8, 2, &image, &copy), "pixel {wrong}");
    }
    // The largest value but one of each format.
    for (format, raw, copy) in [(Mono10, 0xff80, 0x3fe), (Mono12, 0xffe0, 0xffe)] {
        assert!(same(format, raw, copy), "{format}");
        for wrong in [0, copy + 1, raw] {
            assert!(!same(format, raw, wrong), "{format} {wrong}");
        }
    }
}

#[test]
fn a_lost_image_is_reported_with_the_times_of_both_channels() {
    // 10 buffers.
    let error = with_cameras(Wrong::Nothing, vec![12], |rig| rig.capture(12));
    let error = error.unwrap_err().to_string();
    for part in [
        "expected image 1 without a loss",
        "lost_since_start: 2",
        "DMA 0: taken later than the fastest image: this one 0.000 ms, the one before none; last copy none, last wait ",
        "DMA 1: taken later",
        "The last copy step took the receiving thread none",
        "The buffers last for 100.000 ms",
    ] {
        assert!(error.contains(part), "{part}: {error}");
    }
}

#[test]
fn a_missing_image_is_reported_with_the_errors_of_the_links() {
    let error = with_cameras(Wrong::Skips, vec![], |rig| rig.capture(5));
    let error = error.unwrap_err().to_string();
    for part in [
        "DMA 1: no image but TimedOut",
        "DMA 1: errors of the link that the camera counted meanwhile: ConnectionLockLoss 0, ControlPacketCrc 0, DuplicatedCharactersUncorrected 5",
        "DMA 0: errors of the link that the camera counted meanwhile: ConnectionLockLoss 0, ControlPacketCrc 0, DuplicatedCharactersUncorrected 0",
    ] {
        assert!(error.contains(part), "{part}: {error}");
    }
}

#[test]
fn a_counter_that_was_seen_to_fall_stays_unknown() {
    let test = |rig: &Rig| {
        let unknown = "missing acknowledgements unknown";
        rig.capture(5)?;
        assert!(rig.since_start(1)?.contains(unknown));
        rig.generator(TriggerState::Active)?;
        // Nobody has taken the images of these pulses.
        let error = rig.since_start(1).unwrap_err().to_string();
        assert!(error.contains(unknown), "{error}");
        Ok(())
    };
    with_cameras(Wrong::Nothing, vec![], test).unwrap();
}

#[test]
fn every_failed_reading_of_link_errors_is_reported() {
    let failed = Error::NotAcquiring { channel: 1 };
    let test = |rig: &Rig| {
        let partly = || rig.board.link_errors(0);
        let counter = partly()?.counts()[1].count.clone().unwrap_err();
        let first = |error: &Error| format!("; first reading: {error}");
        let second = |error: &Error| format!("; second reading: {error}");
        for (before, after, expected) in [
            (
                partly(),
                Some(partly()),
                first(&counter) + &second(&counter),
            ),
            (
                partly(),
                Some(Err(failed.clone())),
                first(&counter) + &second(&failed),
            ),
            (
                Err(failed.clone()),
                Some(partly()),
                first(&failed) + &second(&counter),
            ),
            (
                Err(counter.clone()),
                Some(Err(failed.clone())),
                first(&counter) + &second(&failed),
            ),
            (partly(), None, first(&counter)),
            (Err(failed.clone()), None, first(&failed)),
        ] {
            let line = link_error_rise(0, before, after);
            assert!(line.ends_with(&expected), "{line}");
            assert!(line.contains("unknown"), "{line}");
        }
        Ok(())
    };
    with_cameras(Wrong::Counter, vec![], test).unwrap();
}

#[test]
fn reading_link_errors_between_pulses_is_refused() {
    // This also checks that no counter was selected between them.
    with_cameras(Wrong::Nothing, vec![], |rig| {
        rig.capture(5)?;
        rig.refused_link_errors()?;
        for channel in [0, 1] {
            // All images were taken, and the counters can be read again.
            rig.since_start(channel)?;
            rig.board.link_errors(channel)?;
        }
        Ok(())
    })
    .unwrap();
}

#[test]
fn only_the_refusal_because_of_the_running_generator_counts() {
    // Both readings are refused because of another generator than the one that sends.
    for (wrong, stuck) in [(Wrong::RunsAfter(0), false), (Wrong::StuckAfter(0), true)] {
        let error = with_cameras(wrong, vec![], |rig| rig.refused_link_errors());
        let error = error.unwrap_err().to_string();
        for channel in [1, 0] {
            let part =
                format!("DMA {channel}: reading link errors between pulses must be refused: Err(");
            assert!(error.contains(&part), "{part}: {error}");
        }
        let failed = error.contains("TriggerState rejected SyncStop");
        assert_eq!(failed, stuck, "{error}");
    }
}

#[test]
fn link_errors_must_be_readable_before_and_after_the_pulses() {
    // Generator 3 belongs to a channel without a camera.
    for (wrong, reading) in [
        (Wrong::RunsBefore(3), "first"),
        (Wrong::RunsAfter(3), "second"),
    ] {
        let error = with_cameras(wrong, vec![], |rig| rig.capture(5));
        let error = error.unwrap_err().to_string();
        for part in [
            "link errors could not be read although no pulses were sent",
            &format!("; {reading} reading: DMA channel 1: "),
            &format!("; {reading} reading: DMA channel 0: "),
            "stop the triggers of channel 3",
        ] {
            assert!(error.contains(part), "{part}: {error}");
        }
    }
}

#[test]
fn a_reading_has_to_reach_the_camera_but_can_fail_there() {
    let capture = |wrong| with_cameras(wrong, vec![], |rig| rig.capture(5));
    let error = capture(Wrong::Unreadable(3, "TriggerState")).unwrap_err();
    let error = error.to_string();
    let expected = "link errors could not be read although no pulses were sent";
    assert!(error.contains(expected), "{error}");
    capture(Wrong::Unreadable(1, "CxpErrorCounterSelector")).unwrap();
    capture(Wrong::Unreadable(1, "CxpErrorCounterValue")).unwrap();
}

#[test]
fn a_generator_that_does_not_stop_hides_no_failed_reading() {
    let error = with_cameras(Wrong::StaysOn, vec![1], |rig| rig.capture(2));
    let error = error.unwrap_err().to_string();
    for part in [
        "DMA 1: no image but TimedOut",
        "TriggerState rejected SyncStop",
        "DMA 0: errors of the link that the camera counted meanwhile: unknown, because they were not read again; first reading: ",
        "ControlPacketCrc",
    ] {
        assert!(error.contains(part), "{part}: {error}");
    }
}

#[test]
fn a_pause_before_the_last_image_is_visible_and_its_absence_too() {
    let ms = Duration::from_millis;
    // An image every 10 ms, and its transfer ends at once. The clock of the board started
    // earlier than the one of the program.
    let latest = |last_taken| {
        let mut times = Times::new(3, 1000);
        for (ticks, taken) in [(5010, 12), (5020, 21), (5030, 34), (5040, last_taken)] {
            times.received(ticks, ms(taken - 1), ms(taken));
        }
        times.latest()
    };
    let expected = |late| {
        format!(
            "DMA 3: taken later than the fastest image: this one {late}, the one before 3.000 ms; last copy none, last wait 1ms"
        )
    };
    assert_eq!(latest(143), expected("102.000 ms"));
    assert_eq!(latest(42), expected("1.000 ms"));
}

#[test]
fn the_longest_time_is_shown_with_its_image() {
    let times = [1, 4, 2].map(Duration::from_millis);
    assert_eq!(longest(&times), "4ms at image 2");
    assert_eq!(longest(&[]), "none");
}

#[test]
fn an_old_image_after_a_restart_is_noticed() {
    let test = |wrong| with_cameras(wrong, vec![], |rig| rig.restart_at_once(2));
    test(Wrong::Nothing).unwrap();
    let error = test(Wrong::Late).unwrap_err().to_string();
    assert!(
        error.contains("restart 1, Testimage2: an image is old or missing"),
        "{error}"
    );
}

#[test]
fn a_restart_test_with_a_lost_image_is_refused() {
    // 10 buffers. The last start gives the image to compare with, and loses two at its end.
    let pulses = vec![5, 5, 5, 5, 12];
    let error = with_cameras(Wrong::Nothing, pulses, |rig| rig.restart_at_once(1));
    let error = error.unwrap_err().to_string();
    assert!(
        error.contains("10 images and 2 lost for 12 pulses"),
        "{error}"
    );
    // The counter began anew before this interval, but not in it.
    assert!(error.contains("missing acknowledgements 0"), "{error}");
}

#[test]
fn a_gradient_that_moves_otherwise_after_a_restart_is_noticed() {
    // The first two starts measure how far it moves.
    let error = with_cameras(Wrong::Faster, vec![], |rig| rig.restart_at_once(2));
    let error = error.unwrap_err().to_string();
    assert!(
        error.contains("restart 1, Testimage2") && error.contains("by 2 pixels each, expected 1"),
        "{error}"
    );
}

#[test]
fn a_missing_last_image_shows_that_the_first_one_is_old() {
    let images = |positions: &[usize]| {
        let gradient = |position| (0..4495).map(move |index| ((index + position) % 256) as u16);
        let images = positions.iter().map(|position| gradient(*position));
        images.map(Vec::from_iter).collect::<Vec<_>>()
    };
    // The camera made 5 to 7 before the stop and 8 to 12 after it, and then 13.
    assert_eq!(even_move(&images(&[8, 9, 10, 11, 12, 13])), Ok(1));
    even_move(&images(&[7, 8, 9, 10, 11, 13])).unwrap_err();
    // Alone, the wrong ones look right.
    assert_eq!(even_move(&images(&[7, 8, 9, 10, 11])), Ok(1));
    even_move(&images(&[8, 8, 8])).unwrap_err();
}
