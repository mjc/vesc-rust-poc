use super::{
    BeReader, BeWriter, CursorError, FixedBuffer, LeReader, LeWriter, Overflow, ReadBoolError,
    append_float32_auto, append_i16, append_i32, append_u32, decode_wire_bool, flag_if,
    float16_auto_bits, read_float32_auto, read_i32, read_u32, saturating_round_f32_to_i16,
    saturating_trunc_f32_to_i16, saturating_trunc_f32_to_u8, saturating_trunc_f32_to_u32,
    truncating_u64_to_u32,
};

#[test]
fn le_and_be_cursors_round_trip_and_check_bounds() {
    let mut le_buf = [0_u8; 20];
    {
        let mut w = LeWriter::new(&mut le_buf);
        w.write_u8(0x12).expect("u8");
        w.write_bool(true).expect("bool");
        w.write_i16(-1234).expect("i16");
        w.write_u32(0x1234_5678).expect("u32");
        w.write_u64(0x0102_0304_0506_0708).expect("u64");
        w.write_f32(-3.5).expect("f32");
        assert_eq!(w.written(), 20);
        assert!(w.is_empty());
        assert_eq!(w.write_u8(1), Err(CursorError::new(0, 1)));
    }

    let mut r = LeReader::new(&le_buf);
    assert_eq!(r.read_u8(), Ok(0x12));
    assert_eq!(r.read_bool(), Ok(true));
    assert_eq!(r.read_i16(), Ok(-1234));
    assert_eq!(r.read_u32(), Ok(0x1234_5678));
    assert_eq!(r.read_u64(), Ok(0x0102_0304_0506_0708));
    assert_eq!(r.read_f32(), Ok(-3.5));
    assert!(r.is_empty());
    assert_eq!(r.read_u16(), Err(CursorError::new(0, 2)));

    let mut be_buf = [0_u8; 10];
    {
        let mut w = BeWriter::new(&mut be_buf);
        w.write_u16(0x1234).expect("u16");
        w.write_float32_auto(1.5).expect("f32_auto");
        w.write_float16_auto(1.0).expect("f16_auto");
        w.write_scaled_i16(-12.39, 10.0).expect("scaled_i16");
        assert_eq!(w.written(), 10);
    }
    assert_eq!(&be_buf[..2], &[0x12, 0x34]);
    let mut br = BeReader::new(&be_buf);
    assert_eq!(br.read_u16(), Ok(0x1234));
    assert_eq!(br.read_float32_auto(), Ok(1.5));
    assert_eq!(br.read_u16(), Ok(0x3c00));
    assert_eq!(br.read_i16(), Ok(-124));
}

#[test]
fn strict_bool_decoding_rejects_non_binary_bytes() {
    assert_eq!(decode_wire_bool(0), Some(false));
    assert_eq!(decode_wire_bool(1), Some(true));
    assert_eq!(decode_wire_bool(2), None);
    assert_eq!(decode_wire_bool(0xff), None);

    let mut reader = LeReader::new(&[0, 1, 2]);
    assert_eq!(reader.read_bool(), Ok(false));
    assert_eq!(reader.read_bool(), Ok(true));
    assert_eq!(reader.read_bool(), Err(ReadBoolError::InvalidValue(2)));
    assert_eq!(
        reader.read_bool(),
        Err(ReadBoolError::Eof(CursorError::new(0, 1)))
    );
}

#[test]
fn writer_rejects_overflow_without_modifying_buffer() {
    let mut bytes = [0xaa_u8; 3];
    let mut writer = LeWriter::new(&mut bytes);
    writer.write_u8(0x11).expect("first byte");
    assert_eq!(writer.write_u32(0x1234_5678), Err(CursorError::new(2, 4)));
    assert_eq!(writer.written(), 1);
    assert_eq!(writer.remaining(), 2);
    assert_eq!(bytes, [0x11, 0xaa, 0xaa]);
}

#[test]
fn fixed_buffer_preserves_incrementing_partial_overflow_writes() {
    let mut packet = FixedBuffer::<5>::new();
    packet.push(0x12);
    packet.push_u16(0x3456);
    packet.push_u32(0x789a_bcde);

    assert_eq!(packet.as_bytes(), [0x12, 0x34, 0x56, 0x78, 0x9a]);
    assert_eq!(packet.len(), 7);
    assert_eq!(packet.stored_len(), 5);
    assert_eq!(packet.attempted_len(), 7);
    assert!(packet.is_overflowed());
    assert_eq!(
        packet.finish(),
        Err(Overflow {
            capacity: 5,
            stored_len: 5,
            attempted_len: 7
        })
    );
}

#[test]
fn fixed_buffer_finish_returns_stored_bytes_when_within_capacity() {
    let mut packet = FixedBuffer::<4>::new();
    packet.extend(&[0x12, 0x34, 0x56]);

    assert_eq!(packet.finish(), Ok(&[0x12, 0x34, 0x56][..]));
    assert_eq!(packet.stored_len(), 3);
    assert_eq!(packet.attempted_len(), 3);
    assert!(!packet.is_overflowed());
    assert_eq!(packet.remaining(), 1);
}

#[test]
fn fixed_buffer_overflow_lengths_track_attempts_without_exceeding_capacity() {
    let mut empty = FixedBuffer::<0>::new();
    empty.push(0xaa);
    assert_eq!(empty.stored_len(), 0);
    assert_eq!(empty.attempted_len(), 1);
    assert!(empty.is_overflowed());
    assert_eq!(
        empty.finish(),
        Err(Overflow {
            capacity: 0,
            stored_len: 0,
            attempted_len: 1
        })
    );

    let mut packet = FixedBuffer::<2>::new();
    packet.extend_fixed::<5>(&[0x01, 0x02, 0x03, 0x04, 0x05, 0x06]);
    assert_eq!(packet.as_bytes(), &[0x01, 0x02]);
    assert_eq!(packet.stored_len(), 2);
    assert_eq!(packet.attempted_len(), 5);
    assert!(packet.stored_len() <= 2);
    assert!(packet.is_overflowed());
}

#[test]
fn fixed_buffer_set_rejects_indices_outside_stored_prefix() {
    let mut empty = FixedBuffer::<4>::new();
    assert!(!empty.set(0, 0xaa));
    assert!(!empty.set(3, 0xbb));
    assert_eq!(empty.as_bytes(), &[]);
    assert_eq!(empty.into_bytes(), [0; 4]);

    let mut short = FixedBuffer::<4>::new();
    short.push(0x11);
    short.push(0x22);
    assert!(!short.set(2, 0xcc));
    assert!(!short.set(3, 0xdd));
    assert!(short.set(1, 0x33));
    assert_eq!(short.as_bytes(), &[0x11, 0x33]);
    assert_eq!(short.into_bytes(), [0x11, 0x33, 0, 0]);

    let mut overflowed = FixedBuffer::<2>::new();
    overflowed.extend(&[0x01, 0x02, 0x03]);
    assert!(overflowed.set(1, 0x99));
    assert!(!overflowed.set(2, 0x88));
    assert_eq!(overflowed.as_bytes(), &[0x01, 0x99]);
}

#[test]
fn truncating_u64_keeps_the_low_word() {
    assert_eq!(truncating_u64_to_u32(0x1234_5678_9abc_def0), 0x9abc_def0);
    assert_eq!((flag_if(true, 0x20), flag_if(false, 0x20)), (0x20, 0));
}

#[test]
fn fixed_buffer_encodes_signed_scaled_and_float_values() {
    let mut packet = FixedBuffer::<8>::new();
    packet.push_scaled_i16(-12.39, 10.0);
    packet.push_float32_auto(1.4e-38);
    packet.push_i16(0x1234);

    assert_eq!(packet.into_bytes(), [0xff, 0x84, 0, 0, 0, 0, 0x12, 0x34]);

    let mut rounded = FixedBuffer::<4>::new();
    rounded.push_scaled_i16(0.59, 100.0);
    rounded.push_scaled_i16(-0.55, 10.0);
    assert_eq!(rounded.into_bytes(), [0x00, 0x3b, 0xff, 0xfa]);

    assert_eq!(saturating_round_f32_to_i16(32_767.5), i16::MAX);
    assert_eq!(saturating_round_f32_to_i16(-32_767.5), i16::MIN);
    assert_eq!(saturating_round_f32_to_i16(f32::NAN), 0);
}

#[test]
fn fixed_buffer_encodes_vesc_float16_values() {
    for (value, expected) in [
        (0.0, 0x0000),
        (-0.0, 0x8000),
        (1.0, 0x3c00),
        (-1.0, 0xbc00),
        (5.960_464_5e-8, 0x0001),
        (0.000_061_035_156, 0x0400),
        (131_008.0, 0x7fff),
        (f32::INFINITY, 0x7fff),
        (f32::NEG_INFINITY, 0xffff),
    ] {
        assert_eq!(float16_auto_bits(value), expected);
    }

    let mut packet = FixedBuffer::<6>::new();
    packet.push_float16_auto(1.0);
    packet.push_float16_auto(-1.0);
    packet.push_float16_auto(f32::INFINITY);

    assert_eq!(packet.into_bytes(), [0x3c, 0, 0xbc, 0, 0x7f, 0xff]);
}

#[test]
fn fixed_width_encoder_rejects_partial_output() {
    let mut bytes = [0xff; 3];
    let mut index = 1;

    assert_eq!(append_u32(&mut bytes, &mut index, 0x1234_5678), None);
    assert_eq!(bytes, [0xff; 3]);
    assert_eq!(index, 1);
}

#[test]
fn signed_integer_encoder_uses_vesc_big_endian_bytes() {
    let mut bytes = [0xff; 4];
    let mut index = 1;

    assert_eq!(append_i16(&mut bytes, &mut index, -123), Some(()));

    assert_eq!(bytes, [0xff, 0xff, 0x85, 0xff]);
    assert_eq!(index, 3);
}

#[test]
fn signed_i32_encoder_preserves_twos_complement_wire_bits() {
    let mut bytes = [0; 4];
    let mut index = 0;

    assert_eq!(append_i32(&mut bytes, &mut index, -42), Some(()));
    assert_eq!(bytes, (-42_i32).to_be_bytes());
    assert_eq!(index, 4);
}

#[test]
fn signed_i32_decoder_preserves_twos_complement_wire_bits() {
    let mut index = 0;
    assert_eq!(read_i32(&(-42_i32).to_be_bytes(), &mut index), Some(-42));
    assert_eq!(index, 4);
}

#[test]
fn float32_auto_preserves_vesc_cutoff() {
    let mut bytes = [0xff; 8];
    let mut index = 0;

    assert_eq!(
        append_float32_auto(&mut bytes, &mut index, 1.4e-38),
        Some(()),
    );
    assert_eq!(
        append_float32_auto(&mut bytes, &mut index, 1.6e-38),
        Some(()),
    );

    assert_eq!(bytes, [0, 0, 0, 0, 0x00, 0xae, 0x39, 0x7e]);
}

#[test]
fn fixed_width_decoders_reject_partial_input_without_advancing() {
    let mut index = 1;
    assert_eq!(read_u32(&[0xff, 0x01, 0x02, 0x03], &mut index), None);
    assert_eq!(index, 1);
}

#[test]
fn float32_auto_round_trips_through_the_public_wire_boundary() {
    let mut bytes = [0; 4];
    let mut write_index = 0;
    append_float32_auto(&mut bytes, &mut write_index, -12.5).expect("four bytes");

    let mut read_index = 0;
    assert_eq!(read_float32_auto(&bytes, &mut read_index), Some(-12.5));
    assert_eq!(read_index, 4);
}

#[test]
fn float_to_integer_helpers_cover_nan_infinity_fraction_and_bounds() {
    assert_eq!(saturating_trunc_f32_to_u32(f32::NAN), 0);
    assert_eq!(saturating_trunc_f32_to_u32(f32::NEG_INFINITY), 0);
    assert_eq!(saturating_trunc_f32_to_u32(-1.0), 0);
    assert_eq!(saturating_trunc_f32_to_u32(42.9), 42);
    assert_eq!(saturating_trunc_f32_to_u32(f32::INFINITY), u32::MAX);
    assert_eq!(saturating_trunc_f32_to_u32(f32::MAX), u32::MAX);
    assert_eq!(saturating_trunc_f32_to_u8(255.9), u8::MAX);
    assert_eq!(saturating_trunc_f32_to_u8(256.0), u8::MAX);
    assert_eq!(saturating_trunc_f32_to_i16(f32::NAN), 0);
    assert_eq!(saturating_trunc_f32_to_i16(f32::NEG_INFINITY), i16::MIN);
    assert_eq!(saturating_trunc_f32_to_i16(-42.9), -42);
    assert_eq!(saturating_trunc_f32_to_i16(42.9), 42);
    assert_eq!(saturating_trunc_f32_to_i16(f32::INFINITY), i16::MAX);
    assert_eq!(saturating_trunc_f32_to_i16(f32::MAX), i16::MAX);
    assert_eq!(truncating_u64_to_u32(0x0000_0001_ffff_ffff), u32::MAX);
    assert_eq!(truncating_u64_to_u32(0x0000_0001_0000_0000), 0);
}

#[test]
#[expect(
    clippy::as_conversions,
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "the characterization oracle is Rust's specified float-to-integer cast"
)]
fn wire_float_conversions_match_rust_casts_across_the_bit_space_and_boundaries() {
    for bits in (u32::MIN..=u32::MAX).step_by(65_537) {
        let value = f32::from_bits(bits);
        assert_eq!(saturating_trunc_f32_to_u32(value), value as u32);
        assert_eq!(saturating_trunc_f32_to_u8(value), value as u8);
        assert_eq!(saturating_trunc_f32_to_i16(value), value as i16);
    }

    for value in [
        f32::NEG_INFINITY,
        -32_768.0,
        -0.999_999_94,
        -0.0,
        f32::from_bits(1),
        0.999_999_94,
        255.999_98,
        32_767.998,
        4_294_967_040.0,
        4_294_967_296.0,
        f32::INFINITY,
        f32::NAN,
    ] {
        assert_eq!(saturating_trunc_f32_to_u32(value), value as u32);
        assert_eq!(saturating_trunc_f32_to_u8(value), value as u8);
        assert_eq!(saturating_trunc_f32_to_i16(value), value as i16);
    }
}
