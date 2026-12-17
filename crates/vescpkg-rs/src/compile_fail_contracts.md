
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
) -> &'a State {
    context.with_state(|state| state)
}
```

```compile_fail
use vescpkg_rs::{
    PackageRuntimeState, PackageStateStore, StatefulCallbackContext,
};

struct State {
    count: u32,
}

static STATE: PackageStateStore<State> = PackageStateStore::new();

impl PackageRuntimeState for State {
    fn runtime_store() -> &'static PackageStateStore<Self> {
        &STATE
    }
}

fn escape_state_mut<'a>(
    context: &'a mut StatefulCallbackContext<'_, State>,
) -> &'a mut State {
    context.with_state_mut(|state| state)
}
```

```compile_fail
use vescpkg_rs::{
    PackageRuntimeState, PackageStateStore, StatefulCallbackContext,
};

struct State {
    count: u32,
}

static STATE: PackageStateStore<State> = PackageStateStore::new();

impl PackageRuntimeState for State {
    fn runtime_store() -> &'static PackageStateStore<Self> {
        &STATE
    }
}

fn mutate_in_shared_phase(context: &mut StatefulCallbackContext<'_, State>) {
    context.with_state(|state| state.count += 1);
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
use vescpkg_rs::{CustomEeprom, EepromWordOffset};

fn read_without_effects(eeprom: CustomEeprom) {
    let offset = EepromWordOffset::from_index(0);
    let _ = eeprom.with_effects().read(offset);
}
```

Unchecked capability handles cannot be forged directly outside SDK entrypoints:

```compile_fail
let _ = vescpkg_rs::CustomEeprom::new();
```

```compile_fail
let _ = vescpkg_rs::Nvm::new();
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

#[derive(Default)]
struct Thread;

impl FirmwareThread for Thread {
    type State = State;

    fn run(self, context: &mut ThreadContext<State>) {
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

#[derive(Default)]
struct Thread;

impl FirmwareThread for Thread {
    type State = State;

    fn run(self, context: &mut ThreadContext<State>) {
        context.with_effects(|_| {
            let _ = context.with_state_mut(|_| ());
        });
    }
}
```

A startup effect phase cannot be nested inside a mutable state phase:

```compile_fail
use vescpkg_rs::{
    PackageRuntimeState, PackageStateStore, StatefulPackageStart,
};

struct State;
static STATE: PackageStateStore<State> = PackageStateStore::new();

impl PackageRuntimeState for State {
    fn runtime_store() -> &'static PackageStateStore<Self> {
        &STATE
    }
}

fn nested(start: &mut StatefulPackageStart<'_, State>) {
    let _ = start.with_runtime_state_mut(|_| {
        start.with_effects(|_| ());
    });
}
```

A startup mutable state phase cannot be nested inside an effect phase:

```compile_fail
use vescpkg_rs::{
    PackageRuntimeState, PackageStateStore, StatefulPackageStart,
};

struct State;
static STATE: PackageStateStore<State> = PackageStateStore::new();

impl PackageRuntimeState for State {
    fn runtime_store() -> &'static PackageStateStore<Self> {
        &STATE
    }
}

fn nested(start: &mut StatefulPackageStart<'_, State>) {
    start.with_effects(|_| {
        let _ = start.with_runtime_state_mut(|_| ());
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

Internal implementation modules are not public API:

```compile_fail
use vescpkg_rs::bindings;
```

```compile_fail
use vescpkg_rs::ffi;
```

```compile_fail
use vescpkg_rs::units;
```

Specialized subsystems and domain wrapper types stay out of `prelude`:

```compile_fail
use vescpkg_rs::prelude::BmsMonitor;
```

```compile_fail
use vescpkg_rs::prelude::MotorCurrent;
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
fn uninitialized_plot_cannot_add_graph(mut plot: vescpkg_rs::Plot) {
    let _ = plot.add_graph(c"Pitch");
}
```

```compile_fail
fn initialized_plot_cannot_send_point_without_selecting_graph(
    mut plot: vescpkg_rs::InitializedPlot,
    point: vescpkg_rs::FinitePlotPoint,
) {
    let _ = plot.send_point(point);
}
```

```compile_fail
fn write_token_is_not_clone<T: Clone>() {}
write_token_is_not_clone::<vescpkg_rs::WriteToken>();
```

```compile_fail
fn read_token_is_not_clone<T: Clone>() {}
read_token_is_not_clone::<vescpkg_rs::ReadToken>();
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
use vescpkg_rs::{FocAudio, SampleRate, Voltage};

fn local_samples(audio: FocAudio) {
    let samples = [1_i8, -2_i8, 3_i8];
    let _ = audio.play_samples(
        &samples,
        SampleRate::from_hertz(22_050.0),
        Voltage::from_volts(0.2),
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

Blocking flash/backup operations require an SDK-issued firmware-effect phase, and lifetime-bound effect handles cannot escape `with_effects`:

```compile_fail
use vescpkg_rs::{Nvm, NvmOffset};

fn read_without_effects(nvm: Nvm) {
    let mut buf = [0_u8; 4];
    let _ = nvm.read(NvmOffset::new(0), &mut buf);
}
```

```compile_fail
use vescpkg_rs::FirmwareInputs;

fn store_backup_without_effects(inputs: FirmwareInputs) {
    let _ = inputs.store_backup();
}
```

```compile_fail
fn escape_eeprom(ctx: &mut vescpkg_rs::StatelessThreadContext) -> vescpkg_rs::Eeprom<'_> {
    ctx.with_effects(|effects| effects.eeprom())
}
```

```compile_fail
fn escape_settings(ctx: &mut vescpkg_rs::StatelessThreadContext) -> vescpkg_rs::SettingsMut<'_> {
    ctx.with_effects(|effects| effects.settings())
}
```

```compile_fail
fn escape_nvm(ctx: &mut vescpkg_rs::StatelessThreadContext) -> vescpkg_rs::NvmEffects<'_> {
    ctx.with_effects(|effects| effects.nvm())
}
```

```compile_fail
fn escape_inputs(ctx: &mut vescpkg_rs::StatelessThreadContext) -> vescpkg_rs::InputsEffects<'_> {
    ctx.with_effects(|effects| effects.inputs())
}
```

`StatefulPackageStart` enforces matching runtime state types at compile time and `PackageStart` does not expose state-backed operations before installation:

```compile_fail
use vescpkg_rs::PackageStart;

fn access_before_install(start: &mut PackageStart<'_>) {
    let _ = start.with_runtime_state(|_| ());
}
```

```compile_fail
use vescpkg_rs::{
    ExtensionDescriptor, PackageRuntimeState, PackageStateStore, StatefulLbmExtension,
    StatefulPackageStart, extension_name,
};

struct StateA;
struct StateB;
static STATE_A: PackageStateStore<StateA> = PackageStateStore::new();
static STATE_B: PackageStateStore<StateB> = PackageStateStore::new();

impl PackageRuntimeState for StateA {
    fn runtime_store() -> &'static PackageStateStore<Self> {
        &STATE_A
    }
}
impl PackageRuntimeState for StateB {
    fn runtime_store() -> &'static PackageStateStore<Self> {
        &STATE_B
    }
}

struct ExtB;
impl StatefulLbmExtension for ExtB {
    type State = StateB;

    fn call(_: &mut StateB, _: vescpkg_rs::LispArgs<'_>) -> vescpkg_rs::LispValue {
        vescpkg_rs::LispValue::nil()
    }
}

fn mismatched_extension(start: &mut StatefulPackageStart<'_, StateA>) {
    let desc = ExtensionDescriptor::stateful::<ExtB>(extension_name!("ext-b"));
    let _ = start.register_extensions([desc]);
}
```

`spawn_threads` enforces the 20-thread package limit at compile time:

```compile_fail
use vescpkg_rs::{
    StatelessFirmwareThread, StatelessThreadContext, StatefulPackageStart, ThreadSpec, thread_name,
};

#[derive(Default)]
struct Worker;
impl StatelessFirmwareThread for Worker {
    fn run(self, _ctx: &mut StatelessThreadContext) {}
}

fn too_many_threads(start: &mut StatefulPackageStart<'_, ()>) {
    let specs = [ThreadSpec::stateless::<Worker, 1024>(thread_name!("w")); 21];
    let _ = start.spawn_threads(specs);
}

let _: fn(&mut StatefulPackageStart<'_, ()>) = too_many_threads;
```

`Firmware` subsystem accessors return concrete `Copy` handles:

```rust
use vescpkg_rs::{
    Firmware, FirmwareImu, FirmwareMotorOutput, FirmwareMotorTelemetry, FirmwareThreadControl,
};

fn requires_copy<T: Copy>() {}

requires_copy::<Firmware>();
requires_copy::<FirmwareImu>();
requires_copy::<FirmwareMotorTelemetry>();
requires_copy::<FirmwareMotorOutput>();
requires_copy::<FirmwareThreadControl>();
```

`UartSession` is `!Sync`, and `Stm32Pad` / `Stm32F4CircularDmaPwm` are non-`Copy` / non-`Clone`:

```compile_fail
fn requires_sync<T: Sync>() {}
requires_sync::<vescpkg_rs::UartSession>();
```

```compile_fail
fn requires_copy<T: Copy>() {}
requires_copy::<vescpkg_rs::stm32::Stm32Pad>();
```

```compile_fail
fn requires_clone<T: Clone>() {}
requires_clone::<vescpkg_rs::stm32::Stm32Pad>();
```

```compile_fail
fn requires_copy<T: Copy>() {}
requires_copy::<vescpkg_rs::stm32::Stm32F4CircularDmaPwm>();
```

```compile_fail
fn requires_clone<T: Clone>() {}
requires_clone::<vescpkg_rs::stm32::Stm32F4CircularDmaPwm>();
```

Digital GPIO mode typestates prevent unconfigured or mismatched reads and writes, and analog leases configure analog mode on acquisition:

```compile_fail
use vescpkg_rs::{DigitalPin, Gpio};

fn read_unconfigured(gpio: &Gpio) {
    let pin = gpio.acquire_digital(DigitalPin::HW_1).unwrap();
    let _ = pin.read();
}
```

```compile_fail
use vescpkg_rs::{DigitalOutputLevel, DigitalPin, Gpio};

fn write_unconfigured(gpio: &Gpio) {
    let mut pin = gpio.acquire_digital(DigitalPin::HW_1).unwrap();
    let _ = pin.write(DigitalOutputLevel::High);
}
```

```compile_fail
use vescpkg_rs::{DigitalOutputLevel, DigitalPin, Gpio, GpioMode};

fn write_input(gpio: &Gpio) {
    let mut pin = gpio.acquire_digital(DigitalPin::HW_1).unwrap().into_input(GpioMode::Input).unwrap();
    let _ = pin.write(DigitalOutputLevel::High);
}
```

```compile_fail
use vescpkg_rs::{DigitalPin, Gpio, GpioMode};

fn read_output(gpio: &Gpio) {
    let pin = gpio.acquire_digital(DigitalPin::HW_1).unwrap().into_output(GpioMode::Output).unwrap();
    let _ = pin.read();
}
```

```compile_fail
use vescpkg_rs::{AnalogPin, Gpio, GpioMode};

fn reconfigure_analog(gpio: &Gpio) {
    let pin = gpio.acquire_analog(AnalogPin::ADC1).unwrap();
    let _ = pin.set_mode(GpioMode::Analog);
}
```

`LispFlatValueBuilder` must be finished before `unblock_flat`, finished `LispFlatValue` rejects appends, and `LispCtx` is `!Send + !Sync` and callback-scoped:

```compile_fail
use vescpkg_rs::{LispContextId, LispFlatValueBuilder, LispProcess};

fn unblock_unfinished(builder: LispFlatValueBuilder) {
    let _ = LispProcess::unblock_flat(LispContextId::new(1), builder);
}
```

```compile_fail
use vescpkg_rs::LispFlatValue;

fn append_finished(mut flat: LispFlatValue) {
    let _ = flat.push_i32(1);
}
```

```compile_fail
fn requires_send<T: Send>() {}
requires_send::<vescpkg_rs::LispCtx<'_>>();
```

```compile_fail
fn requires_sync<T: Sync>() {}
requires_sync::<vescpkg_rs::LispCtx<'_>>();
```

```compile_fail
use vescpkg_rs::{LispArgs, LispCtx};

fn escape_ctx<'a>(args: LispArgs<'a>) -> LispCtx<'a> {
    args.ctx()
}
```

Mutably borrowing an `ExpressAllocation` as initialized bytes requires `unsafe`:

```compile_fail
fn borrow_mut(alloc: &mut vescpkg_rs::express::ExpressAllocation<'_>) {
    let _ = alloc.as_mut_slice();
}
```

`ExpressFlatValueBuilder` must be finished before `unblock_context_flat`, and finished `ExpressFlatValue` rejects appends:

```compile_fail
use vescpkg_rs::express::{ExpressFlatValueBuilder, ExpressLisp};

fn unblock_unfinished<'a>(lisp: ExpressLisp<'a>, builder: ExpressFlatValueBuilder<'a>) {
    let _ = lisp.unblock_context_flat(1, builder);
}
```

```compile_fail
use vescpkg_rs::express::ExpressFlatValue;

fn append_finished(mut flat: ExpressFlatValue<'_>) {
    let _ = flat.push_i(1);
}
```

`MotorCommandSession` cannot be constructed directly, is `Send` + `!Copy` + `!Clone` + `!Sync`, and prevents late motor commands after `end` consumes ownership:

```compile_fail
let _ = vescpkg_rs::MotorCommandSession;
```

```rust
fn requires_send<T: Send>() {}
requires_send::<vescpkg_rs::MotorCommandSession>();
```

```compile_fail
fn requires_copy<T: Copy>() {}
requires_copy::<vescpkg_rs::MotorCommandSession>();
```

```compile_fail
fn requires_clone<T: Clone>() {}
requires_clone::<vescpkg_rs::MotorCommandSession>();
```

```compile_fail
fn requires_sync<T: Sync>() {}
requires_sync::<vescpkg_rs::MotorCommandSession>();
```

```compile_fail
use vescpkg_rs::{Current, MotorCommandSession, MotorCurrent, VescSeconds};

fn command_after_end(mut session: MotorCommandSession) {
    let _ = session.end(VescSeconds::from_seconds(0.1));
    let _ = session.set_current(MotorCurrent::new(Current::from_amps(1.0)));
}
```

```compile_fail
use vescpkg_rs::{DutyCycle, MotorCommandSession, SignedRatio, VescSeconds};

fn duty_after_end(mut session: MotorCommandSession) {
    let _ = session.end(VescSeconds::from_seconds(0.1));
    let _ = session.set_duty_cycle(DutyCycle::new(SignedRatio::from_ratio_const(0.25)));
}
```

```compile_fail
use vescpkg_rs::{MotorCommandSession, VescSeconds};

fn reset_timeout_after_end(mut session: MotorCommandSession) {
    let _ = session.end(VescSeconds::from_seconds(0.1));
    let _ = session.reset_timeout();
}
```
