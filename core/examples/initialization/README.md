# Initialization probe

This standalone program links directly to the Force Dimension SDK. It reports
serial numbers, `drdIsInitialized`, controller status (including the raw
`DHD_STATUS_AXIS_CHECKED` value when available), SDK return codes and elapsed
time. Each invocation closes its devices before exiting. It uses cisstCommon
for command-line parsing, and does not use ROS, wrapper configuration, or a saved initialization state.

Build from this directory on Linux:

```sh
cmake -S . -B /tmp/force-dimension-init-probe \
  -Dforce_dimension_sdk_DIR=/path/to/sdk-3.17.7 -Dcisst_DIR=/path/to/cisst/cmake
cmake --build /tmp/force-dimension-init-probe
```

Alternatively, choose any build directory with `cmake -B`. The executable is
`sawForceDimensionSDKInitProbe` in that directory.

Close other device applications first. With no arguments, the probe only opens,
reports status and closes each device; it does not call AutoInit, CheckInit or
start regulation. Initialization actions require an explicit device index and
can move the device through its endstops. Leave the device workspace clear for
those actions. Match the printed serial number to the intended device.

Suggested experiment, using device index 0:

```sh
./sawForceDimensionSDKInitProbe --action status
./sawForceDimensionSDKInitProbe --action check --device-index 0 --repeat 2
./sawForceDimensionSDKInitProbe --action check --device-index 0
./sawForceDimensionSDKInitProbe --action status
```

The second command calls CheckInit twice in one connection. The third repeats it
in a new process without a power cycle. Record both timing and observed motion.
After the program exits, power the controller off and on, then repeat the above.
Use the index corresponding to the same serial number after re-enumeration.

To distinguish basic initialization from validation, after a separate power cycle:

```sh
./sawForceDimensionSDKInitProbe --action auto --device-index 0
./sawForceDimensionSDKInitProbe --action status
./sawForceDimensionSDKInitProbe --action check --device-index 0 --repeat 2
```

`--action auto-check --device-index 0` deliberately runs AutoInit followed by CheckInit, matching the
forced recalibration sequence. All initialization actions end with
`drdStop(false, id)` and `drdClose(id)`, including SDK-reported failures.

The installed SDK 3.17.7 documentation says CheckInit initializes if necessary,
validates against joint endstops, and returns immediately after a previous
successful check until reset or power-off, including across applications.
AutoInit or `dhdReset` forces the next CheckInit to validate again. The
[published SDK reference](https://downloads.forcedimension.com/sdk/doc/fdsdk-3.14.0/drd/drdc_8h.html)
describes the same behavior. These experiments test whether the connected
controllers behave as documented; `IsInitialized` alone does not prove that an
endstop check has succeeded.

## Observed on omega.7 right-hand, serial 11311, SDK 3.17.7

The first hardware experiment started with `initialized=0`, `reset=1` and
`axis_checked=0`. No AutoInit call was made by the probe.

| Observation | SDK call duration | initialized | reset | axis_checked |
| --- | --- | --- | --- | --- |
| First CheckInit | 32.950916 s | 1 | 0 | 7 |
| Second CheckInit, same connection | 23.129422 s | 1 | 0 | 7 |
| Status in a fresh process, no power cycle | — | 1 | 0 | 0 |
| Status after controller power off/on | — | 0 | 1 | 0 |
| AutoInit alone after power cycle | 11.555310 s | 1 | 0 | 0 |
| Status in a fresh process after AutoInit | — | 1 | 0 | 0 |

Both CheckInit calls returned success. The second call did not return
immediately as described in the documentation. Basic initialization survived
closing and reopening the connection; the reported axis-check mask did not.
`wrist_init` stayed 0 throughout these observations. Do not treat it or the
axis-check mask as a substitute for `drdIsInitialized` based on this test.

The power cycle cleared initialization. AutoInit alone then restored it, and
another process retained `initialized=1` without CheckInit. This supports using
`drdIsInitialized(id)` to skip normal homing while the controller stays powered,
and `drdAutoInit(id)` alone when initialization is required. Reserve CheckInit
for an explicitly requested validation or recovery. These measurements cover
one omega.7 and SDK version, not all supported device models.
