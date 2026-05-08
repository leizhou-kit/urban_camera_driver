# Lucid Camera Driver

This repository contains a camera driver that depends on the Lucid/Arena SDK.

## Overview

- Install the Arena SDK first (see options below).
- Then build this driver from the `camera_driver` folder using `colcon`.

## Prerequisites

- Linux (tested on Ubuntu-like systems)
- ROS 2 and `colcon` (if this package is a ROS 2 package)
- Arena SDK (Arena_SDK_Linux_x64) — download from Lucid or use the included `ArenaSDK_Linux_x64` folder.

## Install Arena SDK

Option A — Use the included SDK folder in this repo (quick, local):

```bash
# from the repo root (adjust path if needed)
export ARENA_SDK_DIR="$PWD/ArenaSDK_Linux_x64"
export LD_LIBRARY_PATH="$ARENA_SDK_DIR/lib64:$LD_LIBRARY_PATH"
export PATH="$ARENA_SDK_DIR/bin:$PATH"
```

Option B — Install system-wide (recommended for multiple projects):

```bash
# move SDK to /opt (example)
sudo cp -r ArenaSDK_Linux_x64 /opt/ArenaSDK
export ARENA_SDK_DIR="/opt/ArenaSDK"
echo 'export ARENA_SDK_DIR=/opt/ArenaSDK' >> ~/.bashrc
echo 'export LD_LIBRARY_PATH=$ARENA_SDK_DIR/lib64:$LD_LIBRARY_PATH' >> ~/.bashrc
source ~/.bashrc
```

Notes:
- Ensure the Arena SDK libraries (libarena, libgentl, etc.) are available on `LD_LIBRARY_PATH`.
- If your system uses GenICam variables, consult the Arena/GenICam docs and set them accordingly.

## Build the driver

1. Source your ROS 2 environment (if applicable):

```bash
source /opt/ros/<ros2-distro>/setup.bash
```

2. Change into the `camera_driver` folder and build with `colcon`:

```bash
cd camera_driver
colcon build --symlink-install
```

3. Source the built workspace before running nodes:

```bash
source install/setup.bash
```

Run the node(s) with the usual `ros2 run` or `ros2 launch` commands for this package:

```bash
# example (replace with actual package/executable names)
ros2 run <package_name> <executable>
```

## Troubleshooting

- Build errors about missing Arena or GenICam libraries: verify `LD_LIBRARY_PATH` includes the Arena SDK `lib64` directory.
- If libraries are installed system-wide, run `sudo ldconfig` after copying them to a standard location.
- Permission issues accessing camera hardware: check udev rules and that your user is in the necessary groups (e.g., `video`).

## Further notes

- This README gives minimal steps to get started. If you want, I can add concrete `ros2 launch` examples, expected nodes/executables, or a quick-start script to set environment variables automatically.
