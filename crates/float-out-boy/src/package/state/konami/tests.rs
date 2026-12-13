use super::*;

const SEQUENCE: &[FloatOutBoyFootpadState] = &[
    FloatOutBoyFootpadState::Left,
    FloatOutBoyFootpadState::None,
    FloatOutBoyFootpadState::Right,
];

#[test]
fn built_in_sequences_have_the_expected_element_counts() {
    assert_eq!(FloatOutBoyKonami::flywheel().sequence.len(), 8);
    assert_eq!(FloatOutBoyKonami::headlights_on().sequence.len(), 5);
    assert_eq!(FloatOutBoyKonami::headlights_off().sequence.len(), 5);
}

#[test]
fn empty_sequence_never_completes() {
    let mut konami = FloatOutBoyKonami::new(&[]);

    assert!(!konami.check(
        FloatOutBoyFootpadState::Both,
        TimestampTicks::from_ticks(u32::MAX)
    ));
    assert_eq!(konami.state, 0);
}

#[test]
fn sequence_requires_source_timing_and_completes_once() {
    let mut konami = FloatOutBoyKonami::new(SEQUENCE);
    assert!(!konami.check(FloatOutBoyFootpadState::Left, TimestampTicks::from_ticks(0)));
    assert!(!konami.check(
        FloatOutBoyFootpadState::Left,
        TimestampTicks::from_ticks(1_501)
    ));
    assert!(!konami.check(
        FloatOutBoyFootpadState::None,
        TimestampTicks::from_ticks(3_002)
    ));
    assert!(konami.check(
        FloatOutBoyFootpadState::Right,
        TimestampTicks::from_ticks(4_503)
    ));
    assert!(!konami.check(
        FloatOutBoyFootpadState::Right,
        TimestampTicks::from_ticks(6_004)
    ));
}

#[test]
fn wrong_state_resets_but_repeated_previous_state_is_held() {
    let mut konami = FloatOutBoyKonami::new(SEQUENCE);
    assert!(!konami.check(
        FloatOutBoyFootpadState::Left,
        TimestampTicks::from_ticks(1_501)
    ));
    assert!(!konami.check(
        FloatOutBoyFootpadState::Left,
        TimestampTicks::from_ticks(2_000)
    ));
    assert!(!konami.check(
        FloatOutBoyFootpadState::Right,
        TimestampTicks::from_ticks(3_501)
    ));
    assert!(!konami.check(
        FloatOutBoyFootpadState::None,
        TimestampTicks::from_ticks(5_002)
    ));
    assert!(!konami.check(
        FloatOutBoyFootpadState::Left,
        TimestampTicks::from_ticks(6_503)
    ));
}

#[test]
fn incomplete_sequence_expires_after_half_second() {
    let mut konami = FloatOutBoyKonami::new(SEQUENCE);
    assert!(!konami.check(
        FloatOutBoyFootpadState::Left,
        TimestampTicks::from_ticks(1_501)
    ));
    assert!(!konami.check(
        FloatOutBoyFootpadState::None,
        TimestampTicks::from_ticks(7_502)
    ));
    assert!(!konami.check(
        FloatOutBoyFootpadState::Right,
        TimestampTicks::from_ticks(9_003)
    ));
}

#[test]
fn flywheel_pitch_gate_is_strict_at_both_float_out_boy_boundaries() {
    let mut konami = FloatOutBoyKonami::new(&[FloatOutBoyFootpadState::Left]);

    assert!(!konami.check_flywheel(
        Angle::from_degrees(75.0),
        FloatOutBoyFootpadState::Left,
        TimestampTicks::from_ticks(1_501),
    ));
    assert!(konami.check_flywheel(
        Angle::from_degrees(75.1),
        FloatOutBoyFootpadState::Left,
        TimestampTicks::from_ticks(3_002),
    ));
    assert!(!konami.check_flywheel(
        Angle::from_degrees(105.0),
        FloatOutBoyFootpadState::Left,
        TimestampTicks::from_ticks(4_503),
    ));
}

#[test]
fn konami_matches_refloat_c_timing_and_timeout_model_across_swept_steps() {
    // Reference model of Refloat `konami.c:31-53`.
    fn refloat_step(
        seq: &[FloatOutBoyFootpadState],
        state: &mut usize,
        timer: &mut u32,
        footpad: FloatOutBoyFootpadState,
        now: u32,
    ) -> bool {
        if *state > 0 && now.wrapping_sub(*timer) > 5_000 {
            *state = 0;
            return false;
        }
        if seq.get(*state).copied() == Some(footpad) {
            if now.wrapping_sub(*timer) > 1_500 {
                *state += 1;
                if *state == seq.len() {
                    *state = 0;
                    return true;
                }
                *timer = now;
            }
        } else if *state > 0 && seq[*state - 1] != footpad {
            *state = 0;
        }
        false
    }

    // Entering the next step before 150 ms must wait (not reset) and advance once >= 150 ms.
    let mut early = FloatOutBoyKonami::new(SEQUENCE);
    assert!(!early.check(
        FloatOutBoyFootpadState::Left,
        TimestampTicks::from_ticks(2_000)
    ));
    // Next step arrives after only 50 ms (500 ticks): must NOT reset state to 0.
    assert!(!early.check(
        FloatOutBoyFootpadState::None,
        TimestampTicks::from_ticks(2_500)
    ));
    assert_eq!(early.state, 1);
    // Holding None past 150 ms (1501 ticks from 2000) advances to state 2.
    assert!(!early.check(
        FloatOutBoyFootpadState::None,
        TimestampTicks::from_ticks(3_501)
    ));
    assert_eq!(early.state, 2);
    // Timeout returns false immediately even when the expired tick matches sequence[0].
    assert!(!early.check(
        FloatOutBoyFootpadState::Left,
        TimestampTicks::from_ticks(9_000)
    ));
    assert_eq!(early.state, 0);

    // Differential sweep over footpad states and step deltas covering <150ms, 150..500ms, >500ms.
    let states = [
        FloatOutBoyFootpadState::None,
        FloatOutBoyFootpadState::Left,
        FloatOutBoyFootpadState::Right,
        FloatOutBoyFootpadState::Both,
    ];
    let deltas = [0_u32, 100, 1_500, 1_501, 2_000, 5_000, 5_001, 7_000];
    let mut konami = FloatOutBoyKonami::headlights_on();
    let mut ref_state = 0_usize;
    let mut ref_timer = 0_u32;
    let mut now = 0_u32;
    let mut lcg = 0x1234_5678_u32;
    for _ in 0..400 {
        lcg = lcg.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        let fp = states[((lcg >> 24) as usize) % states.len()];
        let dt = deltas[((lcg >> 16) as usize) % deltas.len()];
        now = now.wrapping_add(dt);
        let actual = konami.check(fp, TimestampTicks::from_ticks(now));
        let expected = refloat_step(konami.sequence, &mut ref_state, &mut ref_timer, fp, now);
        assert_eq!(actual, expected, "fp={fp:?} now={now}");
        assert_eq!(konami.state, ref_state, "fp={fp:?} now={now}");
    }
}
