//! Offline contact capture replay, scoring, and Trail physics models.

#[cfg(test)]
macro_rules! assert_f32_eq {
    ($left:expr, $right:expr $(,)?) => {{
        let left_val: f32 = $left;
        let right_val: f32 = $right;
        assert_eq!(
            left_val.to_bits(),
            right_val.to_bits(),
            "f32 bits mismatch: {left_val} vs {right_val}"
        );
    }};
}

pub mod contact_replay;
pub mod contact_score;
pub mod realtime;
pub mod trail;
