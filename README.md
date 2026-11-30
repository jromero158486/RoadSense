# RoadSense

RoadSense is a C++ project for working with camera, LiDAR and GPS/IMU data from KITTI.
It includes command-line tools and a desktop player for checking how the sensor data lines up.

![RoadSense player showing KITTI drive 0001 with LiDAR points over the camera image](docs/player.png)

Frame 50 of KITTI recording `2011_09_26_drive_0001`.

## What it does

The tools check files and timestamps, match camera frames with LiDAR scans, filter sensor
data and correct camera distortion. They also project LiDAR points onto images and correct
for the car's movement during a scan.

The player shows the camera image, a top-down view and plots of speed, yaw rate and
acceleration. Each processing step can be turned on or off to compare the results.
Space plays or pauses, the arrow keys move between frames, `1`–`6` switch processing steps
and `t` changes the theme.

There is also a CAN simulation with a receiving ECU written in C99. It uses the vehicle's
motion data to test how the ECU handles bad messages, missing frames and timeouts.
The same ECU code runs on the host and as Cortex-M3 firmware in QEMU.

## Tech stack

- C++20, OpenCV and Eigen for the data processing.
- Dear ImGui, GLFW and OpenGL for the player. It also works with Mesa software rendering.
- C99 for the ECU, with an ARM toolchain and QEMU to test the firmware.
- Python 3.11+ to check results and Java 17 to group test failures into tickets.
- CMake, Ninja, GoogleTest and Google Benchmark for builds, tests and benchmarks.

## Data

A small generated drive is included with calibration files and known ground truth.
The tests use it, and it can also be opened in the player.

The screenshot above uses real KITTI data. The raw recordings are kept outside the
repository and are available under [CC BY-NC-SA 3.0](https://www.cvlibs.net/datasets/kitti/).
Tests that need real data are skipped when `KITTI_RAW_DIR` is not set.

The player's fonts have separate [credits and licences](apps/player/fonts/README.md).

## Run locally

From the repository root, install the dependencies on Ubuntu 22.04:

```bash
sudo apt-get install -y build-essential cmake ninja-build pkg-config \
  libopencv-dev libeigen3-dev libspdlog-dev libfmt-dev nlohmann-json3-dev libgtest-dev \
  libgmock-dev libbenchmark-dev libimgui-dev libglfw3-dev libgl-dev
cmake --preset release
cmake --build --preset release
```

Open the included synthetic drive:

```bash
DRIVE=tests/fixtures/synth_tiny/2030_01_01/2030_01_01_drive_0001_extract
./build/release/apps/roadsense validate "$DRIVE"
./build/release/apps/roadsense_player "$DRIVE" --frame 2
```

Command-line usage: `./build/release/apps/roadsense --help`.

## Tests and verification

```bash
ctest --preset release
```

The `asan` preset uses AddressSanitizer and UndefinedBehaviorSanitizer to check for memory
errors and undefined behaviour.

- [rsverify](tools/rsverify/README.md) compares results with limits set in TOML files and writes JSON,
  JUnit and HTML reports.
- `tools/rs-triage/` groups failed JUnit tests into Markdown tickets. Build and test it with
  `mvn -B -s .mvn/settings.xml verify` from that directory.
- Run `./build/release/bench/rs_bench` for benchmarks.
- Firmware checks require `gcc-arm-none-eabi`, `qemu-system-arm` and `cppcheck`.
  See the [ECU checks and documented deviations](embedded/MISRA.md).

## Use a KITTI recording

Download drive 0001 outside the repository:

```bash
export KITTI_RAW_DIR="$HOME/data/kitti"
scripts/fetch_kitti.sh --accept-cc-by-nc-sa 2011_09_26_drive_0001
./build/release/apps/roadsense_player "$KITTI_RAW_DIR/2011_09_26/2011_09_26_drive_0001_extract"
ctest --preset release
```
