#![cfg(feature = "test-support")]
//! Integration coverage for the optional FOC audio subsystem.

use vescpkg_rs::{
    AudioChannel, AudioDuration, AudioFrequency, AudioSampleRate, AudioVoltage,
    FocAudioSampleTable, FocAudioStopMode, Frequency, PackageRuntimeState, PackageStateStore,
    SampleRate, Voltage, test_support::FirmwareTest,
};

struct PackageState {
    _table: Option<FocAudioSampleTable>,
}

static PACKAGE_STATE: PackageStateStore<PackageState> = PackageStateStore::new();

impl PackageRuntimeState for PackageState {
    fn runtime_store() -> &'static PackageStateStore<Self> {
        &PACKAGE_STATE
    }
}

#[test]
fn firmware_audio_forwards_checked_commands_and_owns_sample_table_borrow() {
    static SAMPLES: [f32; 3] = [0.1, 0.2, 0.3];
    let firmware = FirmwareTest::new();
    let audio = firmware.audio();
    let channel = AudioChannel::try_new(1).unwrap();
    audio
        .beep(
            AudioFrequency::new(Frequency::from_hertz(440.0)),
            AudioDuration::new(vescpkg_rs::VescSeconds::from_seconds(0.1)),
            AudioVoltage::new(Voltage::from_volts(0.5)),
        )
        .unwrap();
    audio
        .play_tone(
            channel,
            AudioFrequency::new(Frequency::from_hertz(880.0)),
            AudioVoltage::new(Voltage::from_volts(0.25)),
        )
        .unwrap();
    audio
        .play_samples(
            &[1, -2, 3],
            AudioSampleRate::new(SampleRate::from_hertz(22_050.0)),
            AudioVoltage::new(Voltage::from_volts(0.2)),
        )
        .unwrap();
    let table = audio.set_sample_table(channel, &SAMPLES).unwrap();
    assert!(unsafe { audio.sample_table_ptr(channel) }.is_some());
    audio.stop(FocAudioStopMode::Preserve).unwrap();
    assert!(unsafe { audio.sample_table_ptr(channel) }.is_some());
    drop(table);
    assert!(unsafe { audio.sample_table_ptr(channel) }.is_none());
}

#[test]
fn firmware_audio_rejects_invalid_values_before_ffi() {
    let firmware = FirmwareTest::new();
    let audio = firmware.audio();
    let channel = AudioChannel::try_new(0).unwrap();
    let voltage = AudioVoltage::new(Voltage::from_volts(0.2));

    assert!(
        audio
            .beep(
                AudioFrequency::new(Frequency::from_hertz(f32::NAN)),
                AudioDuration::new(vescpkg_rs::VescSeconds::from_seconds(0.1)),
                voltage,
            )
            .is_err()
    );
    assert!(
        audio
            .play_samples(
                &[],
                AudioSampleRate::new(SampleRate::from_hertz(22_050.0)),
                voltage,
            )
            .is_err()
    );
    assert!(audio.set_sample_table(channel, &[f32::INFINITY]).is_err());
}

#[test]
fn firmware_audio_reports_absent_optional_slots() {
    let firmware = FirmwareTest::new();
    firmware.set_audio_available(false);
    let audio = firmware.audio();
    let channel = AudioChannel::try_new(1).unwrap();
    let voltage = AudioVoltage::new(Voltage::from_volts(0.2));

    assert_eq!(
        audio.beep(
            AudioFrequency::new(Frequency::from_hertz(440.0)),
            AudioDuration::new(vescpkg_rs::VescSeconds::from_seconds(0.1)),
            voltage,
        ),
        Err(vescpkg_rs::FocAudioError::Unavailable)
    );
    assert_eq!(
        audio.play_tone(
            channel,
            AudioFrequency::new(Frequency::from_hertz(880.0)),
            voltage,
        ),
        Err(vescpkg_rs::FocAudioError::Unavailable)
    );
    assert_eq!(
        audio.play_samples(
            &[1, -2, 3],
            AudioSampleRate::new(SampleRate::from_hertz(22_050.0)),
            voltage,
        ),
        Err(vescpkg_rs::FocAudioError::Unavailable)
    );
    assert!(matches!(
        audio.set_sample_table(channel, &[0.1, 0.2]),
        Err(vescpkg_rs::FocAudioError::Unavailable)
    ));
    assert_eq!(audio.stop(FocAudioStopMode::Reset), Ok(()));
    firmware.set_audio_stop_available(false);
    assert_eq!(
        audio.stop(FocAudioStopMode::Reset),
        Err(vescpkg_rs::FocAudioError::Unavailable)
    );
    // SAFETY: probing the sample-table pointer when no table is installed returns `None`.
    assert!(unsafe { audio.sample_table_ptr(channel) }.is_none());
}

#[test]
fn stop_audio_applies_reset_independent_of_general_audio_availability() {
    static SAMPLES: [f32; 2] = [0.1, 0.2];
    let firmware = FirmwareTest::new();
    let audio = firmware.audio();
    let channel = AudioChannel::try_new(1).unwrap();
    let table = audio
        .set_sample_table(channel, &SAMPLES)
        .expect("initial audio table lease");

    firmware.set_audio_available(false);
    firmware.set_audio_stop_available(false);
    assert_eq!(
        audio.stop(FocAudioStopMode::Reset),
        Err(vescpkg_rs::FocAudioError::Unavailable)
    );

    firmware.set_audio_stop_available(true);
    assert_eq!(audio.stop(FocAudioStopMode::Preserve), Ok(()));
    firmware.set_audio_available(true);
    // SAFETY: `table` still owns the installed sample table after a preserve stop.
    assert!(unsafe { audio.sample_table_ptr(channel) }.is_some());

    firmware.set_audio_available(false);
    assert_eq!(audio.stop(FocAudioStopMode::Reset), Ok(()));
    firmware.set_audio_available(true);
    // SAFETY: `FocAudioStopMode::Reset` cleared the installed table even while general audio was unavailable.
    assert!(unsafe { audio.sample_table_ptr(channel) }.is_none());
    drop(table);
}

#[test]
fn firmware_audio_sample_table_lease_is_global() {
    static FIRST: [f32; 2] = [0.1, 0.2];
    static SECOND: [f32; 2] = [0.3, 0.4];
    let firmware = FirmwareTest::new();
    let audio = firmware.audio();
    let channel = AudioChannel::try_new(1).unwrap();
    let other_channel = AudioChannel::try_new(2).unwrap();
    let first = audio
        .set_sample_table(channel, &FIRST)
        .expect("first channel lease");

    assert!(matches!(
        audio.set_sample_table(channel, &SECOND),
        Err(vescpkg_rs::FocAudioError::Busy)
    ));
    assert!(matches!(
        audio.set_sample_table(other_channel, &SECOND),
        Err(vescpkg_rs::FocAudioError::Busy)
    ));

    drop(first);
    let _second = audio
        .set_sample_table(channel, &SECOND)
        .expect("channel released with its lease");
}

#[test]
fn firmware_audio_failed_sample_table_registration_releases_lease() {
    static SAMPLES: [f32; 2] = [0.1, 0.2];
    let firmware = FirmwareTest::new();
    let channel = AudioChannel::try_new(1).unwrap();
    firmware.set_audio_available(false);

    assert!(matches!(
        firmware.audio().set_sample_table(channel, &SAMPLES),
        Err(vescpkg_rs::FocAudioError::Unavailable)
    ));

    firmware.set_audio_available(true);
    let _table = firmware
        .audio()
        .set_sample_table(channel, &SAMPLES)
        .expect("failed registration released the lease");
}

#[test]
fn firmware_audio_requires_stop_slot_before_borrowing_sample_table() {
    static SAMPLES: [f32; 2] = [0.1, 0.2];
    let firmware = FirmwareTest::new();
    let channel = AudioChannel::try_new(1).unwrap();
    firmware.set_audio_stop_available(false);

    assert!(matches!(
        firmware.audio().set_sample_table(channel, &SAMPLES),
        Err(vescpkg_rs::FocAudioError::Unavailable)
    ));

    firmware.set_audio_stop_available(true);
    let _table = firmware
        .audio()
        .set_sample_table(channel, &SAMPLES)
        .expect("stop-capable audio table");
}

#[test]
fn package_stop_releases_audio_table_before_next_registration() {
    static SAMPLES: [f32; 3] = [0.1, 0.2, 0.3];
    let firmware = FirmwareTest::new();
    let channel = AudioChannel::try_new(1).unwrap();
    let table = firmware
        .audio()
        .set_sample_table(channel, &SAMPLES)
        .expect("audio sample table");
    let mut info = vescpkg_rs::test_support::LoaderInfo::new();
    let started = vescpkg_rs::test_support::package_start(&mut info)
        .install_runtime_state(PackageState {
            _table: Some(table),
        })
        .expect("package state");
    assert!(started.finish_start(true));
    assert!(vescpkg_rs::test_support::stop_package(&mut info));

    let _reacquired = firmware
        .audio()
        .set_sample_table(channel, &SAMPLES)
        .expect("stop released audio table");
}

#[test]
fn failed_stop_during_sample_table_drop_retains_lease() {
    static SAMPLES: [f32; 2] = [0.1, 0.2];
    let firmware = FirmwareTest::new();
    let audio = firmware.audio();
    let channel = AudioChannel::try_new(1).unwrap();
    let table = audio
        .set_sample_table(channel, &SAMPLES)
        .expect("initial audio table lease");

    firmware.set_audio_stop_available(false);
    drop(table);

    firmware.set_audio_stop_available(true);
    assert!(matches!(
        audio.set_sample_table(channel, &SAMPLES),
        Err(vescpkg_rs::FocAudioError::Busy)
    ));
}

#[test]
fn stop_tone_silences_continuous_tone_with_zero_voltage() {
    let firmware = FirmwareTest::new();
    let audio = firmware.audio();

    audio.stop_tone().expect("stop_tone succeeds");
    assert_eq!(firmware.foc_tone_command_count(), 1);
    assert_eq!(
        firmware.commanded_foc_tone_channel(),
        Some(AudioChannel::FIRST)
    );
    assert_eq!(
        firmware
            .commanded_foc_tone_frequency()
            .frequency()
            .as_hertz()
            .to_bits(),
        1.0_f32.to_bits()
    );
    assert_eq!(
        firmware
            .commanded_foc_tone_voltage()
            .voltage()
            .as_volts()
            .to_bits(),
        0.0_f32.to_bits()
    );

    firmware.set_audio_available(false);
    assert_eq!(
        audio.stop_tone(),
        Err(vescpkg_rs::FocAudioError::Unavailable)
    );
}
