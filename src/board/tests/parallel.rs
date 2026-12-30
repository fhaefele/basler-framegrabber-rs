use super::*;
use crate::Operation::{ConnectCamera, DisconnectCamera, ReadParameter, WriteParameter};
use crate::Refused;
use crate::driver::simulated::Step;

fn open(
    sim: &Arc<Simulated>,
    required: &[&str],
    mode: Connections,
) -> std::result::Result<Board, OpenFailure> {
    Board::open_cameras(sim.clone(), None, &serials(required), mode)
}

fn failed(sim: &Arc<Simulated>) -> OpenFailure {
    open(sim, &[], Connections::Parallel)
        .err()
        .expect("opening must fail")
}

fn disconnected(sim: &Simulated) -> Vec<u32> {
    sim.take_steps()
        .into_iter()
        .filter(|s| s.operation == DisconnectCamera)
        .map(|s| s.channel.unwrap())
        .collect()
}

fn connection_steps(sim: &Simulated) -> Vec<(Operation, Option<u32>)> {
    sim.take_steps()
        .into_iter()
        .skip_while(|s| s.operation != ConnectCamera)
        .map(|s| (s.operation, s.channel))
        .collect()
}

#[test]
fn both_calls_enter_before_any_link_write_and_preserve_discovery_order() {
    let mut cameras = pair();
    cameras.insert(1, camera("other", 2, 2));
    let sim = Simulated::new(cameras);
    let board = std::thread::scope(|scope| {
        let held = sim.hold(ConnectCamera);
        let opening = scope.spawn(|| open(&sim, &["cam-y", "cam-x"], Connections::Parallel));
        held.reached();
        sim.await_steps(ConnectCamera, 1);
        assert!(outputs_are_grounded(&sim));
        assert_eq!(sim.count_steps(WriteParameter), 2);
        assert_eq!(open_error(&sim, &[]), Error::BoardInUse);
        drop(held);
        opening.join().unwrap().unwrap()
    });
    assert_eq!(board.cameras().map(|c| c.dma).collect::<Vec<_>>(), [1, 0]);
    let steps = sim.take_all_steps();
    let start = steps
        .iter()
        .position(|s| s.operation == ConnectCamera)
        .unwrap();
    let calls: Vec<_> = steps[start..]
        .iter()
        .map(|s| (s.operation, s.channel))
        .collect();
    assert_eq!(calls[0].0, ConnectCamera);
    assert_eq!(calls[1].0, ConnectCamera);
    assert_ne!(calls[0].1, calls[1].1);
    assert_eq!(
        calls[2..],
        [
            (WriteParameter, Some(1)),
            (ReadParameter, Some(1)),
            (WriteParameter, Some(0)),
            (ReadParameter, Some(0)),
        ]
    );
    board.close().unwrap();
    assert_eq!(disconnected(&sim), [1, 0]);
    assert_eq!(failed(&sim).error, Error::BoardClosed);
    sim.assert_released();
}

fn steps(count: u32, required: &[&str], mode: Connections) -> Vec<Step> {
    let cameras = (0..count)
        .map(|i| camera(&format!("cam-{i}"), i, i))
        .collect();
    let sim = Simulated::new(cameras);
    open(&sim, required, mode).unwrap().close().unwrap();
    sim.assert_released();
    sim.take_all_steps()
}

#[test]
fn other_counts_use_the_serial_path() {
    for (count, required) in [(0, &[][..]), (1, &[]), (3, &[]), (4, &[]), (2, &["cam-1"])] {
        assert_eq!(
            steps(count, required, Connections::Parallel),
            steps(count, required, Connections::Serial)
        );
    }
}

#[test]
fn worker_creation_failure_falls_back_to_serial_order() {
    let mut fallback = steps(2, &[], Connections::NoWorker);
    fallback.retain(|s| !(s.operation == ReadParameter && s.detail == "TriggerState"));
    assert_eq!(fallback, steps(2, &[], Connections::Serial));
}

#[test]
fn serial_fallback_keeps_the_second_connect_error_and_the_first_disconnect_error() {
    let sim = Simulated::new(pair());
    sim.fail(ConnectCamera, 0, -1010);
    sim.fail(DisconnectCamera, 1, -1015);
    let failure = open(&sim, &[], Connections::NoWorker)
        .err()
        .expect("opening must fail");
    assert_eq!(failure.outputs, OutputState::Grounded);
    assert_eq!(
        failure.error,
        Error::Cleanup {
            cause: Some(Box::new(
                fault(ConnectCamera, Library::SisoGenicam, -1010).on(0)
            )),
            failures: vec![fault(DisconnectCamera, Library::SisoGenicam, -1015).on(1)],
        }
    );
    assert_eq!(
        connection_steps(&sim),
        [
            (ConnectCamera, Some(1)),
            (WriteParameter, Some(1)),
            (ConnectCamera, Some(0)),
            (DisconnectCamera, Some(1)),
        ]
    );
    assert!(sim.state().violations.is_empty());
    assert!(matches!(open_error(&sim, &[]), Error::BoardUnusable { .. }));
}

#[test]
fn every_generator_must_confirm_sync_stop_before_connecting() {
    for generator in 0..CHANNELS {
        for state in [
            Some(TriggerState::Active),
            Some(TriggerState::AsyncStop),
            None,
        ] {
            let sim = Simulated::new(pair());
            if let Some(state) = state {
                let word = sim.code(Symbol::TriggerState(state));
                sim.state()
                    .words
                    .insert((generator, Applet::TriggerState), word);
            } else {
                sim.fail_parameter(ReadParameter, generator, "TriggerState", -77);
            }
            let failure = failed(&sim);
            assert_eq!(failure.outputs, OutputState::Unknown);
            if state.is_some() {
                assert_eq!(
                    failure.error,
                    Error::TriggersRunning {
                        refused: Refused::Connect,
                        channel: 1,
                        generator,
                    }
                );
            } else {
                assert!(
                    matches!(failure.error, Error::Unreadable { channel, parameter: "TriggerState", .. } if channel == generator)
                );
            }
            assert!(outputs_are_grounded(&sim));
            assert_eq!(sim.count_steps(ConnectCamera), 0);
            sim.assert_released();
        }
    }
}

#[test]
fn either_failure_releases_only_the_successful_connection() {
    for channel in [0, 1] {
        let sim = Simulated::new(pair());
        sim.fail(ConnectCamera, channel, -1207);
        let failure = failed(&sim);
        assert_eq!(failure.outputs, OutputState::Grounded);
        assert_eq!(
            failure.error,
            fault(ConnectCamera, Library::SisoGenicam, -1207).on(channel)
        );
        assert_eq!(sim.count_steps(ConnectCamera), 2);
        assert_eq!(sim.count_steps(WriteParameter), 2);
        assert_eq!(disconnected(&sim), [1 - channel]);
        sim.assert_released();
    }
}

#[test]
fn an_early_failure_waits_for_the_other_connection_before_release() {
    let sim = Simulated::new(pair());
    let failure = std::thread::scope(|scope| {
        // Either DMA can arrive first. Only the call that runs past the hold
        // sees the fault, since the simulator logs calls after the hold.
        let held = sim.hold(ConnectCamera);
        sim.fail(ConnectCamera, None, -1010);
        let opening = scope.spawn(|| failed(&sim));
        held.reached();
        sim.await_steps(ConnectCamera, 1);
        assert!(outputs_are_grounded(&sim));
        assert_eq!(sim.count_steps(WriteParameter), 2);
        assert_eq!(sim.count_steps(DisconnectCamera), 0);
        assert_eq!(sim.count_steps(Operation::FreeGrabber), 0);
        sim.heal();
        drop(held);
        opening.join().unwrap()
    });
    let calls = connection_steps(&sim);
    let first = calls[0].1.unwrap();
    assert_eq!(
        calls,
        [
            (ConnectCamera, Some(first)),
            (ConnectCamera, Some(1 - first)),
            (DisconnectCamera, Some(1 - first)),
            (Operation::FreeGrabber, None),
        ]
    );
    assert_eq!(failure.outputs, OutputState::Grounded);
    let cause = fault(ConnectCamera, Library::SisoGenicam, -1010);
    assert_eq!(failure.error, cause.on(first));
    sim.assert_released();
}

#[test]
fn both_connect_errors_are_reported_in_discovery_order() {
    let sim = Simulated::new(pair());
    sim.fail(ConnectCamera, 0, -1207);
    sim.fail(ConnectCamera, 1, -1015);
    let error = failed(&sim).error;
    let left = fault(ConnectCamera, Library::SisoGenicam, -1015);
    let right = fault(ConnectCamera, Library::SisoGenicam, -1207);
    assert_eq!(
        error.to_string(),
        format!("DMA channel 1: {left}; DMA channel 0: {right}")
    );
    assert_eq!(
        error,
        Error::CameraConnections {
            failures: [(1, left), (0, right)]
        }
    );
    assert!(disconnected(&sim).is_empty());
    sim.assert_released();
}

#[test]
fn panic_after_either_connection_still_disconnects_both() {
    for channel in [0, 1] {
        let sim = Simulated::new(pair());
        sim.state().panic_after_connect = Some(channel);
        let try_open = || open(&sim, &[], Connections::Parallel);
        assert!(std::panic::catch_unwind(std::panic::AssertUnwindSafe(try_open)).is_err());
        assert!(outputs_are_grounded(&sim));
        assert_eq!(disconnected(&sim), [1, 0]);
        sim.assert_released();
    }
}

#[test]
fn a_link_trigger_failure_releases_both_cameras_in_order() {
    for channel in [0, 1] {
        for operation in [WriteParameter, ReadParameter] {
            let sim = Simulated::new(pair());
            sim.fail_parameter(operation, channel, "LinkTrigger1Source", -77);
            assert_eq!(failed(&sim).outputs, OutputState::Grounded);
            assert_eq!(disconnected(&sim), [1, 0]);
            sim.assert_released();
        }
    }
}

#[test]
fn a_disconnect_failure_keeps_the_original_fault_and_the_board() {
    let sim = Simulated::new(pair());
    sim.fail(ConnectCamera, 1, -1207);
    sim.fail(DisconnectCamera, 0, -1015);
    let failure = failed(&sim);
    assert_eq!(
        failure.error,
        Error::Cleanup {
            cause: Some(Box::new(
                fault(ConnectCamera, Library::SisoGenicam, -1207).on(1)
            )),
            failures: vec![fault(DisconnectCamera, Library::SisoGenicam, -1015).on(0)],
        }
    );
    assert_eq!(sim.count_steps(Operation::FreeGrabber), 0);
    assert_eq!(disconnected(&sim), [0]);
    assert!(sim.state().violations.is_empty());
    assert!(matches!(open_error(&sim, &[]), Error::BoardUnusable { .. }));
}
