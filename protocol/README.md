# Shared protocol and portable time models

This project owns X5US control/stream parsing, RAW10, NV12 and RAW8/UVC layouts,
transport benchmark framing, metadata, clock models and observer parsers.
The C++17 static libraries require only the C++ standard library and threads;
they are built with PIC for use in shared libraries. They require no libusb,
ROS or X5 SDK.

Build and test independently from the repository root:

```sh
cmake -S protocol -B .build-protocol -DCMAKE_BUILD_TYPE=Release
cmake --build .build-protocol --config Release
ctest --test-dir .build-protocol -C Release --output-on-failure
cmake --install .build-protocol --config Release --prefix "$PWD/.build-protocol/install"
```

On Windows, configure with `-G "Visual Studio 17 2022" -A x64`.
Linux observer/probe tools preserve their existing executable names and are
enabled on Linux by default; `ORBVI_PROTOCOL_BUILD_TOOLS=OFF` disables them.
These tools require Linux APIs and are excluded from native Windows builds.

`ORBVI_PROTOCOL_BUILD_TESTS` and `ORBVI_PROTOCOL_INSTALL` default to `ON`
when building this directory directly, and `OFF` under `add_subdirectory`.
Parents should set these options before embedding. Repeated inclusion in one
build reuses the existing targets; the first inclusion controls options.
Tests use `protocol_test_*` executable names and `protocol_*` CTest names.

Embedded builds retain the existing library target names. Installed consumers
use `find_package(orbvi_protocol CONFIG REQUIRED)` and targets with the
`orbvi_protocol::` prefix. Both forms provide C++17, thread linkage and a single
public include root, preserving `#include "orbvi_usb/..."` and
`#include "orbvi_timesync/..."`.

Exported targets are `orbvi_usb_protocol`, `orbvi_usb_raw10`,
`orbvi_usb_raw8_uvc`, `orbvi_usb_transport_benchmark`, `orbvi_clock_sync`,
`orbvi_sensor_event_sync`, `orbvi_board_clock_sync`,
`orbvi_gnss_observer` and `orbvi_ntpd_observer`.

Verify the installed package with the downstream fixture:

```sh
cmake -S protocol/tests/package_consumer -B .build-protocol-consumer \
  -DCMAKE_PREFIX_PATH="$PWD/.build-protocol/install"
cmake --build .build-protocol-consumer --config Release
ctest --test-dir .build-protocol-consumer -C Release --output-on-failure
```

Only the public protocol headers are installed; host USB access, board SDK
adapters, ROS integration and implementation sources stay outside the package.
