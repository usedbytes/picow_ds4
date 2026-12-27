# DualShock 4 on Pico-W

This is a pretty crude project which brings up a Sony DualShock 4 (PS4)
controller on Pico-W.

It connects to one controller, selected by its Bluetooth MAC address at build
time:

```
scripts/build.sh -DDS4_MAC=A4:AE:11:8C:7B:9C
```

The value is cached in the build directory, so it only needs passing once.
Find your controller's address with e.g. `bluetoothctl devices` or
`hcitool scan`.

On first boot, make sure the controller is in "pairing" mode (hold "Share" and
the PS button, so the light is doing quick double-flashes).

Once paired, it's enough to just press the PS/Home button to reconnect. The
pairing is stored in the last 8 KiB of flash, so it survives a power cycle.

Instead of the DualShock 4, the outputs can be driven by an RC transmitter
through a FrSky XM+ receiver, see [below](#frsky-xm-sbus-receiver).

## RC car control

The firmware drives an ESC and a steering servo with standard RC pulses
(~103 Hz, 1.5 ms neutral, clamped to 1.0-2.0 ms):

| Output   | GPIO   | DS4 control                       | SBUS control |
|----------|--------|-----------------------------------|--------------|
| Throttle | 6, 7   | R2 forward, L2 brake/reverse      | CH2          |
| Steering | 8, 9   | Right stick X, with a 4% dead zone| CH1          |

Safety behaviour:

- **Arming (DS4):** outputs stay at neutral until both L2 and R2 are held fully
  down. Losing the controller disarms; re-arm after it reconnects.
- **Arming (SBUS):** flip the CH5 switch from off to on with the throttle
  centred. See [below](#frsky-xm-sbus-receiver) for what disarms.
- **Stale input:** if no valid input arrives for 250 ms, outputs go to
  neutral.
- **Watchdog:** the board reboots if the control loop stalls for 500 ms.
- **Startup:** if Bluetooth fails to initialise, the PWM outputs are never
  enabled.

The tuning constants are at the top of `src/main.c` (output pins, PWM timing),
`src/control.h` (pulse limit, input timeout), `src/control_ds4.c` and
`src/sbus_link.h` (channels, dead zones). The UART console (GPIO 0/1, 115200
baud) prints a status line at 5 Hz.

## FrSky XM+ (SBUS) receiver

Build with:

```
scripts/build.sh -DCONTROL_SOURCE=SBUS
```

The choice is cached in the build directory; pass `-DCONTROL_SOURCE=DS4` to go
back. This build doesn't contain Bluetooth, so a DualShock 4 won't connect and
the onboard LED (which is wired to the wireless chip) stays off.

Wiring:

| XM+  | Pico W                                                        |
|------|---------------------------------------------------------------|
| SBUS | GPIO 5 (UART1 RX), no external inverter needed                |
| GND  | GND                                                           |
| VCC  | 5 V, e.g. the ESC's BEC. **Not 3V3**, the XM+ needs ~3.7 V up |

The Pico's pins are not 5 V tolerant: before connecting SBUS, check that its
high level is 3.3 V.

Transmitter setup:

- Bind the receiver as described in its manual, with the transmitter in the
  protocol that matches the receiver's firmware.
- CH1: steering, CH2: throttle, CH5: arm switch. With the AETR channel order,
  CH1 and CH2 are the aileron and elevator sticks, which both spring back to
  centre. Reverse a channel on the transmitter if it moves the wrong way.
- Set failsafe to **No Pulses**. With "Hold" or custom positions, the receiver
  may keep sending what looks like a live signal after losing the transmitter.
- CH16 can carry RSSI on the XM+, so don't use it for control.

The switch going off, the receiver's failsafe flag, or 250 ms without a good
frame disarm. Frames flagged as "frame lost" repeat old data and don't count
as good. Arming again always takes a new off-to-on flip, so powering up with
the switch on does nothing.

Before driving, test with the wheels off the ground: switch the transmitter
off, unplug the SBUS wire and cut the receiver's power, one at a time. The
outputs must go to neutral each time.

## Building

The DS4 has a large HID descriptor, which doesn't fit in upstream BTStack's
SDP buffer, so this project submodules a fork of BTStack wich just makes that
larger.

So, clone this repository, then:

```
cd picow_ds4
git submodule update --init --recursive
PICO_SDK_PATH=/your/path/to/pico-sdk scripts/build.sh
```

`PICO_SDK_PATH` defaults to a `pico-sdk` checkout next to this repository.
`BUILD_DIR` and `BUILD_TYPE` can be set the same way. The `.uf2` file will be
`build/src/picow_ds4.uf2`.

To check that the project builds from scratch (Debug and RelWithDebInfo, with
`-Wall -Wextra -Werror` on this project's sources), run:

```
scripts/check-build.sh
```

The SBUS parser and arming logic have tests that run on the host:

```
scripts/test.sh
```

CI runs both on every push (`.github/workflows/build.yml`).

CMake options (pass to `scripts/build.sh` as `-D<name>=<value>`):

| Option              | Default             | Meaning                                  |
|---------------------|---------------------|------------------------------------------|
| `CONTROL_SOURCE`    | `DS4`               | `DS4` or `SBUS` (FrSky XM+)              |
| `DS4_MAC`           | `A4:AE:11:8C:7B:9C` | Controller Bluetooth address             |
| `PICOW_DS4_BT_LOG`  | `OFF`               | HCI dump + btstack info logs on stdio    |
| `PICOW_DS4_WERROR`  | `OFF`               | `-Werror` for this project's sources     |

## Flashing and debugging

With a debug probe: `./flash.sh` (programs `build/src/picow_ds4.elf`),
`./reset.sh`, and `./debug.sh` (OpenOCD + GDB). Set
`OPENOCD_INTERFACE=cmsis-dap.cfg` when using upstream OpenOCD >= 0.12.
Without a probe, hold BOOTSEL while plugging in and copy the `.uf2` file.

The manual way still works:

```
mkdir build
cd build
cmake -DPICO_BOARD=pico_w -DPICO_SDK_PATH=/your/path/to/pico-sdk ../
make
```

With CMake 4.x and pico-sdk 1.5.x, also export
`CMAKE_POLICY_VERSION_MINIMUM=3.5`: the SDK's `pioasm`/`elf2uf2` host tools
otherwise fail to configure. `scripts/build.sh` does this for you.

# Known Issues

`pico-sdk` implements its own `btstack` makefile (see
`$PICO_SDK_PATH/src/rp2_common/pico_btstack/CMakeLists.txt`), which means a
particular `pico-sdk` version is only technically compatible with a single
`btstack` version. See https://github.com/raspberrypi/pico-sdk/issues/1553 and
#1.

If you run in to build issues which look related to `btstack`, it could be
because the version this project depends on has diverged from your version
of `pico-sdk` again.

This repo is known to build OK against `pico-sdk` version
`6a7db34ff63345a7badec79ebea3aaef1712f374` (tag: 1.5.1).

There's two good ways to fix this, which maybe I'll do one day:

1. Upstream a configurable `MAX_ATTRIBUTE_VALUE_SIZE` to `btstack`, so that the
   `btstack` submodule could be removed here.
2. Change `btstack`+`pico-sdk` to put the make rules inside `btstack` instead,
   so that there's no implicit dependency between the two.
