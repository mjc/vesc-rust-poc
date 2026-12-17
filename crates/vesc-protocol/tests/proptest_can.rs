//! Host properties for CAN node IDs, forwarded requests, and discovery replies.
#![cfg(not(target_arch = "arm"))]

use proptest::prelude::*;
use proptest::test_runner::TestCaseError;
use vesc_protocol::can::{
    CanForwardError, CanNodeId, CanNodeIdError, CanPingError, decode_forward_can,
    decode_ping_can_reply, encode_forward_can,
};

fn checked<T, E: core::fmt::Debug>(result: Result<T, E>) -> Result<T, TestCaseError> {
    result.map_err(|error| TestCaseError::fail(format!("{error:?}")))
}

fn inner_packet() -> impl Strategy<Value = Vec<u8>> {
    prop_oneof![
        prop::collection::vec(any::<u8>(), 1..=510),
        prop::collection::vec(any::<u8>(), 510),
    ]
    .prop_filter("discovery runs on the bridge", |packet| {
        packet.first() != Some(&62)
    })
}

proptest! {
    #![proptest_config(ProptestConfig {
        cases: 192,
        failure_persistence: None,
        ..ProptestConfig::default()
    })]

    #[test]
    fn node_round_trips_as_byte_and_decimal(raw in 0_u8..=254) {
        let id = checked(CanNodeId::try_new(raw))?;
        prop_assert_eq!(id.as_u8(), raw);
        prop_assert_eq!(u8::from(id), raw);
        prop_assert_eq!(CanNodeId::try_from(raw), Ok(id));
        prop_assert_eq!(raw.to_string().parse::<CanNodeId>(), Ok(id));
        for padded in [format!(" {raw}"), format!("{raw} ")] {
            prop_assert!(padded.parse::<CanNodeId>().is_err());
        }
    }

    #[test]
    fn decimal_ids_cannot_wrap(raw in 255_u32..=u32::MAX) {
        prop_assert!(raw.to_string().parse::<CanNodeId>().is_err());
    }

    #[test]
    fn forwarding_preserves_target_command_payload_and_unused_space(
        raw in 0_u8..=254, inner in inner_packet(),
    ) {
        let target = checked(CanNodeId::try_new(raw))?;
        let mut out = [0xa5; 512];
        let written = checked(encode_forward_can(target, &inner, &mut out))?;
        prop_assert_eq!(written, inner.len() + 2);
        prop_assert_eq!(&out[..2], &[34, raw]);
        prop_assert_eq!(&out[2..written], inner.as_slice());
        prop_assert!(out[written..].iter().all(|&byte| byte == 0xa5));
        prop_assert_eq!(decode_forward_can(&out[..written]), Ok((target, inner.as_slice())));
    }

    #[test]
    fn short_output_is_untouched(
        inner in inner_packet(), capacity in 0_usize..512,
    ) {
        let mut out = [0xa5; 512];
        let short = capacity.min(inner.len() + 1);
        prop_assert_eq!(
            encode_forward_can(CanNodeId::MIN, &inner, &mut out[..short]),
            Err(CanForwardError::OutputTooShort)
        );
        prop_assert_eq!(out, [0xa5; 512]);
    }

    #[test]
    fn reserved_id_is_rejected_in_both_packets(
        inner in inner_packet(), prefix in prop::collection::vec(0_u8..=254, 0..=255),
    ) {
        let mut request = vec![34, 255];
        request.extend_from_slice(&inner);
        prop_assert_eq!(CanNodeId::try_from(255), Err(CanNodeIdError::Reserved));
        prop_assert_eq!(decode_forward_can(&request), Err(CanForwardError::ReservedTarget));
        let mut reply = vec![62];
        reply.extend_from_slice(&prefix);
        reply.extend_from_slice(&[255, 0]);
        prop_assert_eq!(decode_ping_can_reply(&reply), Err(CanPingError::ReservedNode));
    }

    #[test]
    fn discovery_preserves_order_and_membership(
        ids in prop::collection::vec(0_u8..=254, 0..=255), query in 0_u8..=254,
    ) {
        let mut bytes = vec![62];
        bytes.extend_from_slice(&ids);
        let reply = checked(decode_ping_can_reply(&bytes))?;
        let target = checked(CanNodeId::try_new(query))?;
        prop_assert_eq!(reply.len(), ids.len());
        prop_assert_eq!(reply.is_empty(), ids.is_empty());
        prop_assert_eq!(reply.as_raw_bytes(), ids.as_slice());
        prop_assert!(reply.iter().map(u8::from).eq(ids.iter().copied()));
        prop_assert_eq!(reply.contains(target), ids.contains(&query));
    }

    #[test]
    fn decoders_classify_arbitrary_bytes(
        bytes in prop::collection::vec(any::<u8>(), 0..=1024),
    ) {
        let forward = matches!(
            bytes.as_slice(),
            [34, 0..=254, cmd, ..] if *cmd != 62 && bytes.len() <= 512
        );
        let ping = matches!(bytes.as_slice(), [62, ids @ ..] if !ids.contains(&255));
        prop_assert_eq!(decode_forward_can(&bytes).is_ok(), forward);
        prop_assert_eq!(decode_ping_can_reply(&bytes).is_ok(), ping);
    }
}
