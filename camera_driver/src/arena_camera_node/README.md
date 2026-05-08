# Urban Camera Node

ROS 2 driver for Lucid/Arena cameras using the Arena SDK. The node discovers cameras by serial number, optionally forces IP addresses, configures per-camera image settings, and publishes images to ROS topics.

## Features

- Multi-camera support
- Camera discovery by serial number
- Optional ForceIP network setup
- Resolution, ROI, and binning control
- Pixel format selection and conversion
- Gain and exposure configuration
- FPS control
- Hardware trigger support on Line2
- HDR camera support
- AltaView tone-mapping support for compatible HDR models
- Per-camera QoS configuration

## Package contents

- `start` — main camera node executable
- `config/camera_params.yaml` — example multi-camera configuration
- `launch/multi_camera.launch.py` — sample launch file

## Requirements

- ROS 2
- Arena SDK
- GenICam runtime
- OpenCV
- `cv_bridge`
- `image_transport`

The build system expects the Arena SDK to be available through `ARENA_SDK_ROOT` or in a common default location.

## Build

From the workspace root:

```bash
source /opt/ros/<distro>/setup.bash
export ARENA_SDK_ROOT=/path/to/ArenaSDK
colcon build --symlink-install 
source install/setup.bash
```

## Run

The node reads parameters from a YAML file. A typical launch command is:

```bash
ros2 launch urban_camera_node multi_camera.launch.py
```


## Configuration overview

The YAML file uses the following structure:

- `num_cameras`: number of cameras to configure
- `camera_0`, `camera_1`, ...: one block per camera

Each camera block supports:

### Identity and network

- `serial`: camera serial number used for discovery
- `topic`: ROS image topic
- `force_ip`: enable static IP assignment
- `ip_address`: target IP address "default camera ip: 169.254.xx.xx" ,set local ip in 169.254.x.x, subnet_mask: 255.255.0.0 to find camera"
- `subnet_mask`: subnet mask
- `default_gateway`: gateway address

### Image setup

- `width`, `height`: full-frame size
- `use_roi`: enable ROI mode
- `offset_x`, `offset_y`: ROI offset
- `roi_width`, `roi_height`: ROI size
- `binning_x`, `binning_y`: binning factors, not work for 
- `pixelformat`: ROS encoding or PFNC pixel format
- `gain`: analog gain
- `exposure_time`: exposure in microseconds
- `set_exposure_time`: enable manual exposure setting
- `fps`: target frame rate

### Triggering

- `trigger_mode`: enable hardware trigger mode

When enabled, the node configures:

- `TriggerSelector = FrameStart`
- `TriggerSource = Line2`
- `TriggerActivation = RisingEdge`

There is no software-trigger client in this package anymore. Triggering is handled through the camera's hardware input line.

### HDR and AltaView

- `camera_type`: `Normal`, `HDR`, or `HDR_AltaView`
- `hdr_enable`: enable HDR configuration
- `hdr_output_mode`: HDR output selection
- `hdr_gain_ch0` to `hdr_gain_ch3`: HDR channel gains
- `hdr_exposure_ch0`, `hdr_exposure_ch2`: HDR channel exposure times
- `use_altaview`: enable AltaView tone mapping on supported cameras
- `altaview_knee_point_1`, `altaview_knee_point_2`: tone-curve knee points
- `altaview_gamma`: gamma correction
- `altaview_highlights`, `altaview_shadows`: tone adjustments
- `bit_depth_offset`: display offset for 24-bit HDR data

### QoS

- `qos_history`: history policy name
- `qos_history_depth`: queue depth
- `qos_reliability`: `reliable` or `best_effort`

## Example

```yaml
/**:
  ros__parameters:
    num_cameras: 1
    camera_0:
      serial: "12345678"
      topic: "/camera_0/image_raw"
      camera_type: "Normal"
      force_ip: true
      ip_address: "192.168.1.201"
      subnet_mask: "255.255.0.0"
      default_gateway: "192.168.1.1"
      width: 1920
      height: 1200
      binning_x: 1
      binning_y: 1
      use_roi: false
      pixelformat: "rgb8"
      gain: 1.0
      exposure_time: 300.0
      set_exposure_time: true
      hdr_enable: false
      fps: 30.0
      trigger_mode: false
      compressed: false
      qos_history_depth: 10
      qos_reliability: "reliable"
```

## Notes

- Camera initialization is delayed until the requested number of devices are discovered.
- Images are published with the ROS clock timestamp.
- The node supports multiple cameras at once, each with its own topic and configuration.
- The package name is `urban_camera_node`, while the main node name is `arena_camera_node`.

## Troubleshooting

- If the build cannot find Arena SDK, set `ARENA_SDK_ROOT`.
- If cameras are not discovered, verify serial numbers and network settings.
- If ForceIP is enabled, allow a few seconds for the camera to reappear on the network.
- If trigger mode is enabled, verify the external trigger is connected to Line2 and configured for a rising edge.
- If ROI or binning is rejected, reduce values to camera-supported increments.

## License

MIT
