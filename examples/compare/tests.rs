use super::*;
use std::fmt::Write as _;

const HEADER: &str = "rig 1 4 5 Acq_QuadCXP12Area 2.4 5.11.10.81396-b816d1532 8.0 5.6
setup 2448x2048+0+0 Mono8 2500000 1 10000000 8 1 1 1 4
policy optimized guarded clean-baseline timeout-disabled software-deadline borrowed-pair";

fn series() -> String {
    with_origins([1, 1], [11, 23])
}

fn with_origins(fg: [u64; 2], native: [u64; 2]) -> String {
    let mut s = String::new();
    for trial in plan(2) {
        let (source, [a, b]) = match trial.api {
            Api::Framegrabber => ("frame-number", fg),
            Api::Pylon => ("block-id", native),
        };
        writeln!(
            s,
            "{}\n{HEADER} {source}\ncold 2000000 3000000",
            trial.header
        )
        .unwrap();
        let bytes = trial.copied;
        // The large first interval crosses the warm-up boundary.
        for (i, jitter) in [0, 1000000, 1000008, 1000003, 1000004]
            .into_iter()
            .enumerate()
        {
            let time = (i + 1) * 10000000;
            writeln!(
                s,
                "pair {} {} {bytes} {} {} {bytes} {}",
                a + i as u64,
                time + jitter,
                b + i as u64,
                time + 5,
                time + 2000000
            )
            .unwrap();
        }
        writeln!(
            s,
            "end 20000000 5 0 0 0 0 0 0\nclosed triggers-stopped outputs-grounded released"
        )
        .unwrap();
    }
    s
}

fn evaluate(s: &str) -> (bool, String) {
    let mut output = Vec::new();
    let ok = check(&plan(2), s.as_bytes(), &mut output).unwrap();
    (ok, String::from_utf8(output).unwrap())
}

#[test]
fn both_modes_pair_the_apis_in_both_orders() {
    let trials = plan(2);
    let headers: Vec<_> = trials.iter().map(|trial| trial.header.as_str()).collect();
    assert_eq!(
        headers,
        [
            "trial 1 borrow framegrabber-sdk",
            "trial 1 borrow pylon-native",
            "trial 1 copy framegrabber-sdk",
            "trial 1 copy pylon-native",
            "trial 2 borrow pylon-native",
            "trial 2 borrow framegrabber-sdk",
            "trial 2 copy pylon-native",
            "trial 2 copy framegrabber-sdk",
        ]
    );
    let (ok, output) = evaluate(&series());
    assert!(ok, "{output}");
    assert_eq!(
        output
            .matches("pairs=4 wall_ns=40000000 total_fps=200.000 cpu_ns/frame=2500000.000")
            .count(),
        8
    );
    assert_eq!(
        output
            .matches("jitter_ns_A=[5, 8, 8, 8] jitter_ns_B=[0, 0, 0, 0]")
            .count(),
        8
    );
}

#[test]
fn every_attempt_must_be_accounted_for() {
    let s = series();
    let next = s.find("trial 1 borrow pylon-native").unwrap();
    let failed = format!(
        "trial 1 borrow framegrabber-sdk\nfailed discovery\n{}",
        &s[next..]
    );
    let (ok, output) = evaluate(&failed);
    assert!(
        !ok && output.contains("attempt 1 FAILED discovery"),
        "{output}"
    );
    assert!(output.contains("trial 2 copy framegrabber-sdk discovery_ns="));
    assert!(!evaluate(&s[..next]).0);
    assert!(!evaluate(&format!("{s}{s}")).0);
    assert!(!evaluate(s.trim_end()).0);
    assert!(!evaluate("").0);
}

#[test]
fn never_compare_mismatched_or_unproven_runs() {
    let s = series();
    for (from, to) in [
        ("borrow framegrabber-sdk", "borrow pylon-native"),
        ("rig 1", "rig 2"),
        ("rig 1 4 5", "rig 1 4 4"),
        ("5.11", "5.12"),
        ("Mono8", "Mono10"),
        ("2500000", "2400000"),
        ("10000000 8", "10000000 7"),
        ("timeout-disabled", "unknown"),
        ("clean-baseline", "unknown"),
        ("cold 2000000 3000000", "pair 10 1 0 22 2 0 3"),
        ("cold 2000000 3000000", "cold 0 3000000"),
        ("8 1 1 1 4", "8 1 1 1 1"),
        ("8 1 1 1 4", "8 1 1 1 60000"),
        ("pair 12 ", "pair 11 "),
        (" 24 20000005 ", " 25 20000005 "),
        ("pair 12 21000000 ", "pair 12 11999999 "),
        (" 5013504 ", " 0 "),
        ("end 20000000 5", "end 20000000 6"),
        ("end 20000000 5 0 0", "end 20000000 5 1 0"),
        ("0 0 0 0 0 0", "0 0 0 0 0 1"),
        ("outputs-grounded", "unknown"),
    ] {
        let changed = s.replacen(from, to, 1);
        assert_ne!(s, changed, "{from}");
        assert!(!evaluate(&changed).0, "{from} -> {to}");
    }
}

#[test]
fn jitter_nearest_ranks_use_all_intervals() {
    let mut channel = Channel {
        jitter: (1..=100).rev().collect(),
        ..Channel::default()
    };
    assert_eq!(channel.percentiles(), [50, 95, 99, 100]);
}

#[test]
fn consistent_but_invalid_evidence_cannot_qualify_a_series() {
    let s = series();
    for (from, to) in [
        ("5.11.10.81396-b816d1532", "5.11.9.99999"),
        ("10000000 8", "10000000 1"),
        ("2500000 1 10000000", "10000000 1 10000000"),
        ("block-id", "retrieval-count"),
        ("frame-number", "block-id"),
        ("end 20000000 5", "end 20000000 4"),
        ("end 20000000 5", "end 20000000 5 5"),
    ] {
        let changed = s.replace(from, to);
        assert_ne!(s, changed, "{from}");
        assert!(!evaluate(&changed).0, "{from} -> {to}");
    }
}

#[test]
fn frame_numbers_start_at_one_and_native_block_ids_must_be_valid() {
    for origins in [[0, 0], [1, 2], [2, 2]] {
        assert!(!evaluate(&with_origins(origins, [11, 23])).0);
    }
    // Continuous right through the last block, but its ID is unavailable.
    let sentinel = with_origins([1, 1], [11, u64::MAX - 4]);
    let (ok, output) = evaluate(&sentinel);
    assert!(!ok && output.contains("invalid block ID"), "{output}");
}
