
# Compile-time contracts

These examples protect API boundaries that ordinary runtime tests cannot
exercise. Each block checks one invariant so one remaining compiler error
cannot hide a regression in another.

Callback state must implement `PackageRuntimeState`:

```compile_fail
struct State;
struct Callback;

impl vescpkg_rs::AppDataHandler for Callback {
    type State = State;

    fn handle(
        _context: &mut vescpkg_rs::StatefulCallbackContext<'_, Self::State>,
        _packet: vescpkg_rs::AppDataPacket<'_>,
        _reply: &mut vescpkg_rs::AppDataReply<'_>,
    ) {
    }
}
```

Package-state references cannot escape a callback state phase:

```compile_fail
use vescpkg_rs::{
    PackageRuntimeState, PackageStateStore, StatefulCallbackContext,
};

struct State;

static STATE: PackageStateStore<State> = PackageStateStore::new();

impl PackageRuntimeState for State {
    fn runtime_store() -> &'static PackageStateStore<Self> {
        &STATE
    }
}

fn escape_state<'a>(
    context: &'a mut StatefulCallbackContext<'_, State>,
) -> &'a mut State {
    context.with_state(|state| state)
}
```

Only SDK callback trampolines can begin a callback context:

```compile_fail
use vescpkg_rs::{
    PackageRuntimeState, PackageStateAccess, PackageStateStore, StatefulCallbackContext,
};

struct State;

static STATE: PackageStateStore<State> = PackageStateStore::new();

impl PackageRuntimeState for State {
    fn runtime_store() -> &'static PackageStateStore<Self> {
        &STATE
    }
}

let mut store = PackageStateStore::<State>::new();
let access = PackageStateAccess::runtime(&mut store);
let _ = StatefulCallbackContext::begin(&access);
```

Custom EEPROM access requires an SDK-issued firmware-effect phase:

```compile_fail
use vescpkg_rs::{CustomEeprom, CustomEepromAddress};

let address = CustomEepromAddress::from_index(0).unwrap();
let _ = CustomEeprom::new().read(address);
```

Firmware-setting mutation requires an SDK-issued firmware-effect phase:

```compile_fail
use vescpkg_rs::{FirmwareFloatSetting, FirmwareSettings};

fn write_without_effects(settings: FirmwareSettings) {
    let _ = settings.set_float(FirmwareFloatSetting::MotorCurrentMax, 1.0);
}
```

Firmware log transport requires an SDK-issued firmware-effect phase:

```compile_fail
let log = vescpkg_rs::FirmwareLog::<8>::new();
let _ = log.flush();
```

A zero-capacity firmware log is rejected at compile time because it cannot hold a NUL terminator:

```compile_fail
let _ = vescpkg_rs::FirmwareLog::<0>::new();
```

Reading a `LispBM` byte array as a C string requires `unsafe`:

```compile_fail
let value = vescpkg_rs::LispValue::nil();
let _ = value.with_str(|text| text.len());
```

Firmware-effect permission cannot be constructed by package code:

```compile_fail
let _ = vescpkg_rs::FirmwareEffects { _private: () };
```

Firmware-effect permission cannot escape an effect phase:

```compile_fail
fn escape_effects(
    ctx: &mut vescpkg_rs::StatelessThreadContext,
) -> &vescpkg_rs::FirmwareEffects {
    ctx.with_effects(|effects| effects)
}
```

An effect phase cannot be nested inside a callback state phase:

```compile_fail
use vescpkg_rs::{
    AppDataHandler, AppDataPacket, AppDataReply, PackageRuntimeState,
    PackageStateStore, StatefulCallbackContext,
};

struct State;
static STATE: PackageStateStore<State> = PackageStateStore::new();

impl PackageRuntimeState for State {
    fn runtime_store() -> &'static PackageStateStore<Self> {
        &STATE
    }
}

struct Callback;

impl AppDataHandler for Callback {
    type State = State;

    fn handle(
        context: &mut StatefulCallbackContext<'_, State>,
        _packet: AppDataPacket<'_>,
        _reply: &mut AppDataReply<'_>,
    ) {
        context.with_state(|_| context.with_effects(|_| ()));
    }
}
```

A callback state phase cannot be nested inside an effect phase:

```compile_fail
use vescpkg_rs::{
    AppDataHandler, AppDataPacket, AppDataReply, PackageRuntimeState,
    PackageStateStore, StatefulCallbackContext,
};

struct State;
static STATE: PackageStateStore<State> = PackageStateStore::new();

impl PackageRuntimeState for State {
    fn runtime_store() -> &'static PackageStateStore<Self> {
        &STATE
    }
}

struct Callback;

impl AppDataHandler for Callback {
    type State = State;

    fn handle(
        context: &mut StatefulCallbackContext<'_, State>,
        _packet: AppDataPacket<'_>,
        _reply: &mut AppDataReply<'_>,
    ) {
        context.with_effects(|_| context.with_state(|_| ()));
    }
}
```

A thread effect phase cannot be nested inside a mutable state phase:

```compile_fail
use vescpkg_rs::{
    FirmwareThread, PackageRuntimeState, PackageStateStore, ThreadContext,
};

struct State;
static STATE: PackageStateStore<State> = PackageStateStore::new();

impl PackageRuntimeState for State {
    fn runtime_store() -> &'static PackageStateStore<Self> {
        &STATE
    }
}

struct Thread;

impl FirmwareThread for Thread {
    type State = State;

    fn run(mut context: ThreadContext<State>) {
        let _ = context.with_state_mut(|_| context.with_effects(|_| ()));
    }
}
```

A thread mutable state phase cannot be nested inside an effect phase:

```compile_fail
use vescpkg_rs::{
    FirmwareThread, PackageRuntimeState, PackageStateStore, ThreadContext,
};

struct State;
static STATE: PackageStateStore<State> = PackageStateStore::new();

impl PackageRuntimeState for State {
    fn runtime_store() -> &'static PackageStateStore<Self> {
        &STATE
    }
}

struct Thread;

impl FirmwareThread for Thread {
    type State = State;

    fn run(mut context: ThreadContext<State>) {
        context.with_effects(|_| {
            let _ = context.with_state_mut(|_| ());
        });
    }
}
```

A startup effect phase cannot be nested inside a mutable state phase:

```compile_fail
use vescpkg_rs::{
    PackageRuntimeState, PackageStart, PackageStateStore,
};

struct State;
static STATE: PackageStateStore<State> = PackageStateStore::new();

impl PackageRuntimeState for State {
    fn runtime_store() -> &'static PackageStateStore<Self> {
        &STATE
    }
}

fn nested(start: &mut PackageStart<'_>) {
    let _ = start.with_runtime_state::<State, _>(|_| {
        start.with_effects(|_| ());
    });
}
```

A startup mutable state phase cannot be nested inside an effect phase:

```compile_fail
use vescpkg_rs::{
    PackageRuntimeState, PackageStart, PackageStateStore,
};

struct State;
static STATE: PackageStateStore<State> = PackageStateStore::new();

impl PackageRuntimeState for State {
    fn runtime_store() -> &'static PackageStateStore<Self> {
        &STATE
    }
}

fn nested(start: &mut PackageStart<'_>) {
    start.with_effects(|_| {
        let _ = start.with_runtime_state::<State, _>(|_| ());
    });
}
```

Macro implementation traits are not available at the package-author root:

```compile_fail
use vescpkg_rs::PackageAppDataCallback;
```

Direct app-data transport is not available to package code:

```compile_fail
use vescpkg_rs::FirmwareAppData;
```

```compile_fail
use vescpkg_rs::AppDataSendError;
```

```compile_fail
fn send_app_data(firmware: &vescpkg_rs::Firmware) {
    let _ = firmware.app_data();
}
```

App-data reply storage is runtime-owned:

```compile_fail
let _ = vescpkg_rs::AppDataResponse::new();
```

```compile_fail
use vescpkg_rs::AppDataReplyBuffer;
```

```compile_fail
let _ = vescpkg_rs::AppDataReply::new();
```

```compile_fail
use vescpkg_rs::PackageCustomConfigCallback;
```

```compile_fail
use vescpkg_rs::PackageImuReadCallback;
```

Macro implementation traits require an unsafe implementation:

```compile_fail
use vescpkg_rs::__macro_support::PackageAppDataCallback;

struct Callback;

impl PackageAppDataCallback for Callback {
    fn image_address() -> usize {
        0
    }
}
```

Firmware fallback state access remains internal:

```compile_fail
use core::ptr::NonNull;
use vescpkg_rs::{PackageStateAccess, PackageStateStore};

struct State;

unsafe fn firmware_state() -> Option<NonNull<State>> {
    None
}

let runtime = PackageStateStore::new();
let _ = unsafe { PackageStateAccess::with_firmware_fallback(&runtime, firmware_state) };
```

IMU acceleration and angular-rate vectors are not interchangeable:

```compile_fail
use vescpkg_rs::{
    AccelerationG, ImuAcceleration, ImuAccelerationX, ImuAccelerationY, ImuAccelerationZ,
    ImuAngularRate,
};

fn update_gyro(_: ImuAngularRate) {}

let accel = ImuAcceleration::from_axes(
    ImuAccelerationX::new(AccelerationG::from_g(0.0)),
    ImuAccelerationY::new(AccelerationG::from_g(0.0)),
    ImuAccelerationZ::new(AccelerationG::from_g(1.0)),
);
update_gyro(accel);
```

Legacy implementation details remain private:

```compile_fail
use vescpkg_rs::app_data_packet;
```

```compile_fail
use vescpkg_rs::bindings;
```

```compile_fail
use vescpkg_rs::encode_integer;
```

```compile_fail
use vescpkg_rs::ffi;
```

```compile_fail
use vescpkg_rs::PackageProgramAddress;
```

```compile_fail
use vescpkg_rs::ProtocolFrame;
```

```compile_fail
use vescpkg_rs::FirmwareThreadHandle;
```

```compile_fail
use vescpkg_rs::FirmwareThreadPair;
```

```compile_fail
use vescpkg_rs::FirmwareThreadPairSpec;
```

```compile_fail
use vescpkg_rs::FirmwareThreadSpec;
```

```compile_fail
use vescpkg_rs::ThreadGroup;
```

```compile_fail
use vescpkg_rs::ThreadHandle;
```

```compile_fail
use vescpkg_rs::WireCommand;
```

```compile_fail
use vescpkg_rs::WireVersion;
```

```compile_fail
use vescpkg_rs::LoaderInfo;
```

```compile_fail
let info: *mut vescpkg_rs::__macro_support::LoaderInfo = core::ptr::null_mut();
let _ = unsafe { vescpkg_rs::PackageStart::from_raw(info) };
```

Distinct motor semantics are not interchangeable:

```compile_fail
use vescpkg_rs::{Current, MotorCurrent, TotalMotorCurrent};

fn set_total_motor_current(_: TotalMotorCurrent) {}

set_total_motor_current(MotorCurrent::new(Current::from_amps(1.0)));
```

```compile_fail
use vescpkg_rs::{Current, InputCurrent, MotorCurrent};

fn set_input_current(_: InputCurrent) {}

set_input_current(MotorCurrent::new(Current::from_amps(1.0)));
```

```compile_fail
use vescpkg_rs::{Current, DCurrent, MotorCurrent};

fn set_d_current(_: DCurrent) {}

set_d_current(MotorCurrent::new(Current::from_amps(1.0)));
```

```compile_fail
use vescpkg_rs::{DutyCycle, SignedRatio};

fn set_duty_cycle(_: DutyCycle) {}

set_duty_cycle(SignedRatio::from_ratio_const(0.5));
```

```compile_fail
use vescpkg_rs::{BrakeCurrent, Current, MotorCurrent};

fn set_brake_current(_: BrakeCurrent) {}

set_brake_current(MotorCurrent::new(Current::from_amps(1.0)));
```

Package runtime state must be `Send`:

```compile_fail
use std::rc::Rc;

static STATE: vescpkg_rs::PackageStateStore<Rc<()>> = vescpkg_rs::PackageStateStore::new();
```

Non-zero firmware tokens do not implement `Default`:

```compile_fail
use vescpkg_rs::BaudRate;

fn requires_default<T: Default>() {}

requires_default::<BaudRate>();
```

```compile_fail
use vescpkg_rs::PacketLength;

fn requires_default<T: Default>() {}

requires_default::<PacketLength>();
```

Internal module layout is not public API:

```compile_fail
use vescpkg_rs::types;
```

```compile_fail
use vescpkg_rs::units;
```

Controller duty cycle and generic PWM are not interchangeable:

```compile_fail
use vescpkg_rs::{DutyCycle, Pwm, SignedRatio};

fn set_pwm(_: Pwm) {}

let duty = DutyCycle::new(SignedRatio::from_ratio_const(-0.25));
set_pwm(duty);
```

Raw package-state borrowing remains macro-internal:

```compile_fail
let _ = unsafe { vescpkg_rs::firmware_package_state_mut!(u32, main) };
```

Raw package startup remains macro-internal:

```compile_fail
let _ = vescpkg_rs::__macro_support::__package_start_from_raw(core::ptr::null_mut());
```

Mechanical and electrical speed are not interchangeable:

```compile_fail
use vescpkg_rs::{ElectricalSpeed, MechanicalSpeed, Rpm};

fn set_electrical_speed(_: ElectricalSpeed) {}

let mechanical = MechanicalSpeed::new(Rpm::from_revolutions_per_minute(3000.0));
set_electrical_speed(mechanical);
```

GPIO reads and writes require an exclusive lease:

```compile_fail
use vescpkg_rs::{AnalogPin, DigitalOutputLevel, DigitalPin, Firmware};

fn direct_gpio(firmware: &Firmware) {
    let _ = firmware.gpio().read_analog(AnalogPin::ADC1);
    let _ = firmware.gpio().configure_output(DigitalPin::HW_1);
    let _ = firmware
        .gpio()
        .write(DigitalPin::HW_1, DigitalOutputLevel::High);
}
```

Capability handles and RAII guards cannot be constructed directly outside the SDK:

```compile_fail
let _ = vescpkg_rs::ShutdownInhibit;
```

```compile_fail
let _ = vescpkg_rs::FirmwareInputs;
```

```compile_fail
fn requires_default<T: Default>() {}
requires_default::<vescpkg_rs::FirmwareInputs>();
```

```compile_fail
let _ = vescpkg_rs::CanBus;
```

```compile_fail
let _ = vescpkg_rs::Uart;
```

```compile_fail
fn requires_default<T: Default>() {}
requires_default::<vescpkg_rs::Uart>();
```

```compile_fail
let _ = vescpkg_rs::FocAudio;
```

```compile_fail
fn requires_default<T: Default>() {}
requires_default::<vescpkg_rs::FocAudio>();
```

```compile_fail
let _ = vescpkg_rs::Gnss;
```

```compile_fail
fn requires_default<T: Default>() {}
requires_default::<vescpkg_rs::Gnss>();
```

```compile_fail
let _ = vescpkg_rs::Plot;
```

```compile_fail
fn requires_default<T: Default>() {}
requires_default::<vescpkg_rs::Plot>();
```

```compile_fail
let _ = vescpkg_rs::AdvancedFoc;
```

```compile_fail
fn requires_default<T: Default>() {}
requires_default::<vescpkg_rs::AdvancedFoc>();
```

```compile_fail
let _ = vescpkg_rs::FirmwareSettings;
```

```compile_fail
let _ = vescpkg_rs::Commands;
```

```compile_fail
fn requires_default<T: Default>() {}
requires_default::<vescpkg_rs::Commands>();
```

```compile_fail
let _ = vescpkg_rs::Terminal;
```

```compile_fail
fn requires_default<T: Default>() {}
requires_default::<vescpkg_rs::Terminal>();
```

```compile_fail
let _ = vescpkg_rs::Firmware::new();
```

```compile_fail
fn requires_default<T: Default>() {}
requires_default::<vescpkg_rs::Firmware>();
```

```compile_fail
let _ = vescpkg_rs::FirmwareCapabilities::new(vescpkg_rs::VescIfPresence::empty());
```

`StatelessThreadContext` cannot be forged to bypass `FirmwareEffects` non-nesting:

```compile_fail
let mut ctx = vescpkg_rs::StatelessThreadContext::new();
ctx.with_effects(|_| ());
```

```compile_fail
fn requires_default<T: Default>() {}
requires_default::<vescpkg_rs::StatelessThreadContext>();
```

Same-thread package-state access cannot be nested or invoked through a shared `static` store:

```compile_fail
use vescpkg_rs::{PackageRuntimeState, PackageStateStore, ThreadContext};

struct State;
static STATE: PackageStateStore<State> = PackageStateStore::new();

impl PackageRuntimeState for State {
    fn runtime_store() -> &'static PackageStateStore<Self> {
        &STATE
    }
}

fn nested(ctx: &mut ThreadContext<State>) {
    let _ = ctx.with_state_mut(|_| {
        let _ = ctx.with_state_mut(|_| ());
    });
}
```

```compile_fail
static STATE: vescpkg_rs::PackageStateStore<u32> = vescpkg_rs::PackageStateStore::new();
let _ = STATE.with_mut(|value| *value += 1);
```

```compile_fail
let mut store = vescpkg_rs::PackageStateStore::<u32>::new();
let _ = store.with_mut(|_| {
    let _ = store.with_mut(|_| ());
});
```

```compile_fail
let mut store = vescpkg_rs::PackageStateStore::<u32>::new();
let mut access = vescpkg_rs::PackageStateAccess::runtime(&mut store);
let _ = access.with_mut(|_| {
    let _ = access.with_mut(|_| ());
});
```

```compile_fail
fn requires_copy<T: Copy>() {}
requires_copy::<vescpkg_rs::PackageStateAccess<'static, u32>>();
```

FOC audio sample buffers and terminal metadata require `'static` storage:

```compile_fail
use vescpkg_rs::{AudioChannel, FocAudio};

fn local_table(audio: FocAudio, channel: AudioChannel) {
    let samples = [0.1_f32, 0.2_f32];
    let _ = audio.set_sample_table(channel, &samples);
}
```

```compile_fail
use vescpkg_rs::{AudioSampleRate, AudioVoltage, FocAudio, SampleRate, Voltage};

fn local_samples(audio: FocAudio) {
    let samples = [1_i8, -2_i8, 3_i8];
    let _ = audio.play_samples(
        &samples,
        AudioSampleRate::new(SampleRate::from_hertz(22_050.0)),
        AudioVoltage::new(Voltage::from_volts(0.2)),
    );
}
```

```compile_fail
use core::ffi::CStr;
use vescpkg_rs::{Terminal, TerminalArgs, TerminalHandler};

struct Handler;
impl TerminalHandler for Handler {
    fn run(_args: TerminalArgs<'_>) {}
}

fn local_metadata(terminal: Terminal) {
    let command = *b"cmd\0";
    let command = CStr::from_bytes_with_nul(&command).unwrap();
    let _ = terminal.register::<Handler>(command, c"help", c"args");
}
```

App-data callbacks cannot be detached from `PackageStart`:

```compile_fail
fn detach(start: &mut vescpkg_rs::PackageStart<'_>) {
    let _ = start.app_data_callback();
}
```

`FirmwareMutex<T>` and `FirmwareSemaphore` are `Send + Sync` when `T: Send`, while `!Send` values remain rejected and locked borrows cannot escape `with_lock`:

```rust
use vescpkg_rs::{FirmwareMutex, FirmwareSemaphore};

fn requires_send_sync<T: Send + Sync>() {}

requires_send_sync::<FirmwareMutex<u32>>();
requires_send_sync::<FirmwareSemaphore>();
```

```compile_fail
use std::rc::Rc;
use vescpkg_rs::FirmwareMutex;

fn requires_send<T: Send>() {}

requires_send::<FirmwareMutex<Rc<u32>>>();
```

```compile_fail
use std::rc::Rc;
use vescpkg_rs::FirmwareMutex;

fn requires_sync<T: Sync>() {}

requires_sync::<FirmwareMutex<Rc<u32>>>();
```

```compile_fail
use vescpkg_rs::FirmwareMutex;

fn escape_inner<'a>(mutex: &'a FirmwareMutex<u32>) -> &'a mut u32 {
    mutex.with_lock(|value| value)
}
```

```compile_fail
use vescpkg_rs::FirmwareMutexGuard;
```
