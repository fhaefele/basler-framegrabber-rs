//! Lets every step of a start and of a release fail once.
//!
//! The tables name all calls to the driver in their order. A test compares them with the
//! calls that a healthy board gets, so a new step has to be added here with what follows
//! from its failure.

use crate::board::Board;
use crate::driver::simulated::{Simulated, Step, camera, summary};
use crate::parameter::{
    FRONT_OUTPUT_0, FRONT_OUTPUT_1, FrontOutput, Generator, LINK_TRIGGER_SOURCE, LinkTriggerSource,
    TRIGGER_STATE, TriggerState,
};
use crate::{Error, Fault, Operation};
use std::sync::Arc;

const CODE: i32 = -77;
const STOP_CAMERA: &str = "stop the camera 1";
const STOP_DMA: &str = "stop DMA 1";
const FREE_BUFFERS: &str = "free DMA buffers";
const DISCONNECT: [&str; 2] = ["disconnect the camera 1", "disconnect the camera 0"];
const FREE_GRABBER: &str = "free the grabber";

/// Each step with the steps by which a stop undoes a start that failed there.
#[rustfmt::skip]
const START: &[(&str, &[&str])] = &[
    ("read a parameter 1: LinkTriggerSource", &[STOP_CAMERA]),
    ("read a parameter 1: LinkTrigger1Source", &[STOP_CAMERA]),
    // Of its own channel and of the one that the camera listens to.
    ("read a parameter 1: TriggerState", &[STOP_CAMERA]),
    ("read a parameter 0: TriggerState", &[STOP_CAMERA]),
    (STOP_CAMERA, &[STOP_CAMERA]),
    ("read a parameter 1: Width", &[]),
    ("read a parameter 1: Height", &[]),
    ("read a parameter 1: PixelFormat", &[]),
    ("write a parameter 1: BufferFormat BufferFormat(Gray8)", &[]),
    ("read a parameter 1: BufferFormat", &[]),
    ("write a parameter 1: LinkFormat LinkFormat(LinkFormat(Mono8))", &[]),
    ("read a parameter 1: LinkFormat", &[]),
    ("write a parameter 1: BitAlignment BitAlignment(Left)", &[]),
    ("read a parameter 1: BitAlignment", &[]),
    ("write a parameter 1: BufferWidth 4", &[]),
    ("read a parameter 1: BufferWidth", &[]),
    ("write a parameter 1: BufferHeight 2", &[]),
    ("read a parameter 1: BufferHeight", &[]),
    ("write a parameter 1: FG_TIMEOUT", &[]),
    ("read a parameter 1: FG_TIMEOUT", &[]),
    (FREE_BUFFERS, &[]),
    ("allocate DMA buffers", &[]),
    // What failed to start may run all the same.
    ("start DMA 1", &[STOP_DMA]),
    ("start the camera 1", &[STOP_CAMERA, STOP_DMA]),
];

/// Each step with the later ones that must not follow its failure. All others must.
#[rustfmt::skip]
const RELEASE: &[(&str, &[&str])] = &[
    ("write a parameter 1: TriggerState TriggerState(SyncStop)", &["read a parameter 1: TriggerState"]),
    ("read a parameter 1: TriggerState", &[]),
    ("write a parameter 0: FrontOutput0 FrontOutput(Ground)", &["read a parameter 0: FrontOutput0"]),
    ("read a parameter 0: FrontOutput0", &[]),
    ("write a parameter 0: FrontOutput1 FrontOutput(Ground)", &["read a parameter 0: FrontOutput1"]),
    ("read a parameter 0: FrontOutput1", &[]),
    // The board may still write to the buffers.
    (STOP_CAMERA, &[FREE_BUFFERS, DISCONNECT[0], DISCONNECT[1], FREE_GRABBER]),
    (STOP_DMA, &[FREE_BUFFERS, DISCONNECT[0], DISCONNECT[1], FREE_GRABBER]),
    ("disable an event", &[]),
    // The driver may still call back.
    ("remove an event", &[FREE_GRABBER]),
    (FREE_BUFFERS, &[DISCONNECT[0], DISCONNECT[1], FREE_GRABBER]),
    (DISCONNECT[0], &[FREE_GRABBER]),
    (DISCONNECT[1], &[FREE_GRABBER]),
    (FREE_GRABBER, &[]),
];

fn names<T>(table: &[(&'static str, T)]) -> Vec<&'static str> {
    table.iter().map(|(name, _)| *name).collect()
}

fn board() -> (Arc<Simulated>, Board) {
    let sim = Simulated::new(vec![camera("cam-x", 1, 0), camera("cam-y", 0, 3)]);
    let board = Board::open_with(sim.clone(), None, &[]).unwrap();
    (sim, board)
}

/// The next start of channel 1 has to do everything that a start can have to do.
fn before_a_start() -> (Arc<Simulated>, Board) {
    let (sim, board) = board();
    let source = LinkTriggerSource(Generator::A);
    board.write(1, LINK_TRIGGER_SOURCE, source).unwrap();
    board.start(1, 3).unwrap();
    sim.fail(Operation::StopCamera, 1, -1015);
    board.stop(1).unwrap_err();
    sim.heal();
    sim.take_all_steps();
    (sim, board)
}

fn start(board: &Board) -> crate::Result<()> {
    // Not with as many buffers as before.
    board.start(1, 4)
}

/// The release has everything to undo on channel 1, and only the camera on channel 0.
fn before_a_release() -> (Arc<Simulated>, Board) {
    let (sim, board) = board();
    board.enable_missed_events(1).unwrap();
    board.start(1, 3).unwrap();
    board.write(1, TRIGGER_STATE, TriggerState::Active).unwrap();
    for output in [FRONT_OUTPUT_0, FRONT_OUTPUT_1] {
        board.write(1, output, FrontOutput::FrontInput1).unwrap();
    }
    sim.take_all_steps();
    (sim, board)
}

/// All failed calls that an error names, with their channels.
fn faults(error: &Error) -> Vec<(Option<u32>, Operation, i32)> {
    let one = |channel, fault: &Fault| vec![(channel, fault.operation, fault.code)];
    match error {
        Error::Driver { channel, fault } => one(*channel, fault),
        Error::Unreadable { channel, fault, .. } | Error::Rejected { channel, fault, .. } => {
            one(Some(*channel), fault)
        }
        Error::BoardUnusable { cause } => faults(cause),
        Error::Cleanup { cause, failures } => {
            let all = cause.iter().map(|cause| &**cause).chain(failures);
            all.flat_map(faults).collect()
        }
        other => panic!("unexpected error {other:?}"),
    }
}

/// What the error after the failure of this step must name.
fn expected(step: &Step) -> Vec<(Option<u32>, Operation, i32)> {
    let of_board = step.operation == Operation::FreeGrabber;
    let channel = step.channel.or((!of_board).then_some(1));
    vec![(channel, step.operation, CODE)]
}

#[test]
fn every_step_of_a_start_can_fail() {
    let (sim, board) = before_a_start();
    start(&board).unwrap();
    let steps = sim.take_all_steps();
    assert_eq!(summary(&steps), names(START));

    let fail = |index: usize| {
        let (sim, board) = before_a_start();
        sim.fail_call(index, CODE);
        let error = start(&board).unwrap_err();
        assert_eq!(faults(&error), expected(&steps[index]));
        // Nothing comes after it.
        let made = sim.take_all_steps();
        assert_eq!(summary(&made), names(&START[..=index]));
        assert_eq!(
            board.try_image(1).map(drop),
            Err(Error::NotAcquiring { channel: 1 })
        );
        board.stop(1).unwrap();
        assert_eq!(summary(&sim.take_steps()), START[index].1);
        start(&board).unwrap();
        board.close().unwrap();
        sim.assert_released();
    };
    each(names(START), fail);
}

#[test]
fn every_step_of_a_release_can_fail() {
    let (sim, board) = before_a_release();
    board.close().unwrap();
    let steps = sim.take_all_steps();
    assert_eq!(summary(&steps), names(RELEASE));
    sim.assert_released();

    let fail = |index: usize| {
        let (sim, board) = before_a_release();
        sim.fail_call(index, CODE);
        let error = board.close().unwrap_err();
        assert_eq!(faults(&error), expected(&steps[index]));
        let mut others = names(RELEASE);
        others.retain(|step| !RELEASE[index].1.contains(step));
        assert_eq!(summary(&sim.take_all_steps()), others);
        assert_eq!(sim.state().violations, Vec::<String>::new());
        let reopened = Board::open_with(sim.clone(), None, &[]);
        let error = reopened.err().expect("the board must stay unusable").error;
        assert_eq!(faults(&error), expected(&steps[index]));
    };
    each(names(RELEASE), fail);
}

/// Runs a test for each step, all at the same time because of the pauses before buffers are
/// freed. Names all that failed.
fn each(steps: Vec<&str>, test: impl Fn(usize) + Sync) {
    let failed: Vec<_> = std::thread::scope(|scope| {
        let test = &test;
        let running: Vec<_> = (0..steps.len())
            .map(|index| scope.spawn(move || test(index)))
            .collect();
        let results = running.into_iter().map(|thread| thread.join());
        let failed = steps.iter().zip(results);
        failed.filter(|(_, result)| result.is_err()).collect()
    });
    let failed: Vec<_> = failed.into_iter().map(|(step, _)| step).collect();
    assert!(failed.is_empty(), "wrong after the failure of {failed:?}");
}
