<div align="center">
  <h1>QRB QCNodes</h1>
  <p>Sensor QCNodes for Qualcomm Robotics Platforms</p>

  <a href="https://ubuntu.com/download/qualcomm-iot" target="_blank"><img src="https://img.shields.io/badge/Qualcomm%20Ubuntu-E95420?style=for-the-badge&logo=ubuntu&logoColor=white" alt="Qualcomm Ubuntu"></a>
  <img src="https://img.shields.io/badge/Graph%20Framework-3253DC?style=for-the-badge&logo=qualcomm&logoColor=white" alt="Graph Framework">
</div>

---

## Overview

[QRB QCNodes](https://github.com/qualcomm-qrb-ros/qrb_qcnodes) provides sensor QCNodes for the Qualcomm Graph Framework. Each node implements the standard `QCNodeIfs` extension point, so the Graph Framework owns scheduling, threads, frame descriptors, and buffer lifetime, while the node handles sensor acquisition and conversion into Contract payloads.

The repository is organized as one directory per node under `source/Node/`, plus shared code:

- `source/Node/common`: sensor-independent helpers shared by all nodes — configuration parsing, monitoring counters, and buffer utilities.
- `source/Node/imu`: IMU QCNode. Acquires the orientation, angular velocity and linear acceleration samples of an Xsens MTi inertial sensor through the Xsens Device API (XDA), and delivers them as qrb_contracts `ImuDescriptor_t` samples.
- `source/Node/lidar`: Lidar QCNode. Acquires scans and publishes them as point cloud frames.
- `source/Node/realsense`: Intel RealSense QCNode. Acquires the color, depth and IMU streams of a RealSense depth camera (e.g. D455) through librealsense2.
- `source/Node/robot_base`: RobotBase QCNode. A generic mobile robot base driver: velocity commands in, odometry, transform and battery out, with the robot behind a driver chosen by name. See [RobotBase QCNode](docs/robot_base.md).
- `source/Library/RobotBaseAgilexRanger`: the `agilex_ranger` RobotBase driver, which drives the AgileX Ranger robots as `ranger_base_node` of [ranger_ros2](https://github.com/agilexrobotics/ranger_ros2).

Public headers are installed from `include/QC/`, and tests live under `tests/`. See [directory structure](docs/directory-structure.md) for the full layout and for what belongs in each directory.

Additional sensor nodes will be added to this repository over time.

Installation, build, runtime, and test workflows are not ready yet.

## Table of contents

- [APIs](#apis)
- [Supported targets](#supported-targets)
- [Installation](#installation)
- [Usage](#usage)
- [Build from source](#build-from-source)
- [Test](#test)
- [Contributing](#contributing)
- [License](#license)

## APIs

Every node in this repository implements `QCNodeIfs`, and exposes configuration and monitoring through `QCNodeConfigIfs` and `QCNodeMonitoringIfs`. The Graph Framework creates each node through a `NodeFactoryFn`-compatible factory and drives it through `Initialize()`, `Start()`, `ProcessFrameDescriptor()`, `Stop()`, and `DeInitialize()`.

The extension-point interfaces are declared under `include/QC/Node/`, alongside the per-node public headers through which each node exposes its configuration struct and factory entry point.

| Component | Responsibility |
| --- | --- |
| `source/Node/common` | Shared configuration parsing, monitoring counters, and buffer helpers. |
| `source/Node/imu` | Acquires the samples of an Xsens MTi sensor and delivers them as qrb_contracts `QRB::Memory::ImuDescriptor_t` samples, the way the xsens_mti_ros2_driver ROS node fills `sensor_msgs/Imu`. |
| `source/Node/lidar` | Acquires scans and converts them into point cloud Contract payloads. |
| `source/Node/realsense` | Acquires RealSense color (rgb8), depth (16UC1, optionally aligned to color) and IMU samples and delivers them as `RealSenseImageDescriptor_t` images and qrb_contracts `ImuDescriptor_t` samples. |
| `source/Node/robot_base` | Generic mobile base: velocity commands to a driver, odometry, transform and battery reports. |
| `source/Library/RobotBaseAgilexRanger` | RobotBase driver for the AgileX Ranger robots over CAN, through the AgileX ugv_sdk. |

Below is a summary of the currently planned nodes.

| QCNode | Sensor interface | Processor | Features |
| --- | --- | --- | --- |
| IMU | Serial port (Xsens MTi, XDA) | CPU | Orientation, angular velocity and linear acceleration samples with covariances and timestamps, the QCNode counterpart of the xsens_mti_ros2_driver ROS node; sample: `qcrun QCNodeSampleApp -n imu0 -t Imu` (see `tests/sample/SampleImu.cpp`) |
| Lidar | Not ready yet | CPU | Scan acquisition and point cloud frame generation |
| RealSense | USB (librealsense2) | CPU | Color, depth (optionally aligned to color) and united accel/gyro IMU samples, the QCNode counterpart of the realsense2_camera ROS node; sample: `qcrun QCNodeSampleApp -n rs0 -t RealSense` (see `tests/sample/SampleRealSense.cpp`) |
| [RobotBase](docs/robot_base.md) | Per driver; `agilex_ranger`: SocketCAN | CPU | Mobile robot base: velocity commands, odometry, transform, battery; drivers: `agilex_ranger` (AgileX Ranger / Ranger Mini V1, V2, V3) |

## Supported targets

| Development hardware | Operating system | Graph Framework |
| --- | --- | --- |
| Qualcomm Dragonwing IQ-10 EVK | Qualcomm Ubuntu 24.04 | Release 1.0 |

## Installation

Installation packages and setup instructions are not ready yet.

## Usage

Usage instructions of the Lidar node are not ready yet.

### IMU QCNode

The IMU node (`QC_NODE_TYPE_IMU`, [`include/QC/Node/Imu.hpp`](include/QC/Node/Imu.hpp)) opens an Xsens MTi inertial sensor on a serial port through the Xsens Device API (XDA) and delivers, one event per sample through the node callback, a qrb_contracts `QRB::Memory::ImuDescriptor_t` at index 0 of the frame descriptor. It is the QCNode counterpart of the [xsens_mti_ros2_driver](https://github.com/xsenssupport/Xsens_MTi_ROS_Driver_and_Ntrip_Client) ROS node, and fills the descriptor the way that driver fills its `/imu/data` topic (`sensor_msgs/Imu`):

| `ImuDescriptor_t` field | Content | xsens_mti_ros2_driver |
| --- | --- | --- |
| `orientation` | Quaternion of the filter of the sensor. Unknown for an IMU without a filter, e.g. an MTi-1: the identity, with covariance[0] = -1 | `orientation` |
| `angular_velocity` | Calibrated rate of turn, rad/s | `angular_velocity` |
| `linear_acceleration` | Calibrated acceleration, m/s^2, gravity included | `linear_acceleration` |
| `*_covariance` | The square of the configured standard deviation on the diagonal; covariance[0] = -1 for an estimate the sensor does not output | `*_stddev` parameters |
| `frameId` | `frame_id` attribute | `frame_id` |
| `timestampNs` | Time of the sample, see `time_source`. The time base is decided once per run | `header.stamp` (`time_option`) |
| `id` | The packet counter of the sensor, continued over its 16-bit wrap (the node's own count from 0 for a sensor that sends none). A gap is a sample lost between the sensor and the node (`lost`), or dropped by the node because its queue was full (`dropped`) | none |

The sensor delivers its packets from a thread of XDA. The node does not run the application callback there, which would hold the sensor back until its serial buffer overflows: it queues the samples (`queue_size`, the oldest is dropped when the queue is full, as the driver does, and counted) and delivers them from a thread of its own, in order. The delivered descriptor needs no buffer and is valid during the callback only; the application copies it if it keeps it.

What differs from the driver:

- The driver publishes `/imu/data` only for the sensors with a filter (AHRS, VRU, GNSS/INS). The node also delivers the samples of an IMU without a filter, e.g. an MTi-1 or MTi-610, with the orientation unknown.
- The driver takes the orientation covariance of an MTi Sirius or Avior from the packet. The node always uses `orientation_stddev`.
- The driver estimates the gyroscope bias for 6 seconds after it started, and again at an interval if asked to. The node does not: keep the sensor still when it starts, or have the bias estimated with MT Manager.
- The driver takes the UTC time of a packet as it is. The node uses it only if the sensor reports the date, the time of day and the seconds as valid, and decides the time base once per run, so that the stamps do not step: see `time_source`.
- The driver takes the sample time counter to wrap at 2^32 ticks. It wraps after a day (864000000 ticks), so the driver steps back by a day then; the node handles both, and uses the 64-bit sample time of XDA where the sensor sends the coarse and the fine one.

#### Requirements

- An Xsens MTi that the xsens_mti_ros2_driver supports, on a serial port that the user of the node can read and write, e.g. `/dev/ttyUSB0`. Without `port` the node scans for the sensor, and XDA looks only at the USB serial ports of Xsens and FTDI adapters (it needs `libudev.so` for that, else only `/dev/ttyUSB*`). A sensor on an on-board UART (`/dev/ttyS*`, `/dev/ttyHS*`), or behind another USB adapter (CP210x, CH340, a generic CDC `ttyACM`), is found only with `port`.
- qcnode built with this node and its sample, see [Build from source](#build-from-source). The node is built on the Xsens Device API (xspublic) of the xsens_mti_ros2_driver, the version of the `xsens-mti-ros2-driver` recipe of meta-qcom-robotics-sdk.

#### Run the sample

Run from `/usr`, where `qcrun` finds `lib/`:

```bash
cd /usr

# the first MTi found on any serial port, for 10 seconds
qcrun QCNodeSampleApp -d -T 10 -n imu0 -t Imu

# the counterpart of the parameters of xsens_mti_node.yaml
#   scan_for_devices: false, port: /dev/ttyUSB0, baudrate: 921600, enable_deviceConfig: true,
#   output_data_rate: 200, time_option: 0, frame_id: imu_link
qcrun QCNodeSampleApp -d -n imu0 -t Imu \
  -k port -v /dev/ttyUSB0 -k baudrate -v 921600 \
  -k configure_device -v true -k output_data_rate -v 200 \
  -k time_source -v mti_utc -k frame_id -v imu_link

# two sensors in one process, each on its own port (the device id, as shown by MT Manager, is
# checked when it is given)
qcrun QCNodeSampleApp -d \
  -n imu_front -t Imu -k port -v /dev/ttyUSB0 -k device_id -v 00800210C2 -k frame_id -v imu_front \
  -n imu_rear -t Imu -k port -v /dev/ttyUSB1 -k device_id -v 00800210C3 -k frame_id -v imu_rear
```

Without `-T` the sample runs until Ctrl+C.

| Attribute | xsens_mti_ros2_driver parameter | Default | Description |
| --- | --- | --- | --- |
| `port` | `port`, with `scan_for_devices: false` | none | Serial port of the sensor. Without it the node scans the USB serial ports of Xsens and FTDI adapters, never the on-board UARTs |
| `baudrate` | `baudrate` | `0` | Baudrate of the sensor. `0` detects it while scanning |
| `device_id` | `device_id` | none | Hexadecimal device id, to select one of several sensors while scanning, or to check the sensor on `port`. Without it the first MTi found |
| `frame_id` | `frame_id` | `imu_link` | Frame id of the samples, at most 63 characters |
| `configure_device` | `enable_deviceConfig` | `false` | Write the output configuration to the sensor: packet counter, sample time and UTC time with every packet, and the acceleration, the rate of turn and (for a sensor with a filter) the orientation at `output_data_rate`. The sensor **keeps** this configuration, it outputs it also after the node, until it is configured again, e.g. with MT Manager. Without `configure_device` the sensor outputs what it was configured for |
| `output_data_rate` | `output_data_rate` | `100` | Output rate in Hz, with `configure_device`. A rate the sensor cannot do fails the initialization, with the rate it set: XDA does not fail for it, it corrects it |
| `time_source` | `time_option` 0, 1, 2 | `mti_utc` | The time base is decided once, with the first sample after Start, so that the stamps do not step. `mti_utc`: if that sample has a valid UTC time (date, time of day and seconds resolved: a GNSS sensor with a fix) the UTC time of the sensor, and a packet without it follows the sample time of the sensor from the last UTC time; if it has none, as `mti_sample_time` for the whole run, also if the fix comes later (Stop and Start to take it). `mti_sample_time`: the sample time counter of the sensor (its roll-over is handled), counted from the host time of the first sample; it follows the clock of the sensor, which drifts against the one of the host by some ppm. `host`: the time the host received the sample |
| `clock` | none | `realtime` | Clock of the timestamps: `realtime` (the ROS time of the driver) or `monotonic` |
| `orientation_stddev`, `angular_velocity_stddev`, `linear_acceleration_stddev` | the parameters of the same name | `0` | Standard deviation of the estimate: `x,y,z`, or one value for the 3 axes. Sets the diagonal of the covariance |
| `queue_size` | `maxBufferSize` of `XdaCallback` (5, raised to 32 by the patch of meta-qcom-robotics-sdk) | `32` | Samples queued between the sensor and the callback |
| `timeout_ms` | none | `1000` | Time without any sample reported as a timeout, 1 to 3600000 |
| `echo` | none | `true` (`false` with `hz`) | Print the samples |
| `echo_every` | none | `100` | Print one sample out of this many |
| `hz` | none | `false` | Print the rate once a second, like `ros2 topic hz` |
| `imu_topic` | none | none | DataBroker topic of the descriptors, as `std::shared_ptr<QCBufferDescriptorBase_t>` |
| `imu_file` | none | none | Write every sample to this CSV file |
| `log_level` | none | `ERROR` | Node log level; `INFO` also logs the model, device id, firmware and port of the sensor |

#### Output

With `echo`, one line per `echo_every` samples:

```
imu0: imu stamp 1773417212.541964288 imu_link orientation (0.0021, -0.0033, 0.7071, 0.7071) angular_velocity (0.0004, -0.0002, 0.0003) linear_acceleration (0.0912, -0.0460, 9.8120), sample 200
imu0: imu stamp 1773417213.541960704 imu_link orientation unknown angular_velocity (0.0003, -0.0001, 0.0002) linear_acceleration (0.0915, -0.0457, 9.8118), sample 300
```

`stamp` is the time of the sample in seconds. `orientation unknown` is a sensor without a filter, e.g. an MTi-1. At rest the linear acceleration is about 9.8 m/s^2 and the angular velocity about 0.

At Stop the sample prints the node counters; `dropped`, `timeouts` and `errors` stay 0 in a healthy run:

```
imu0: imu 2000 (dropped 0, lost 0), timeouts 0, errors 0
```

`dropped` counts the samples the queue dropped because the callback could not keep up, `lost` the samples the sensor numbered that never reached the node (a gap in its packet counter: the serial link lost them), `timeouts` the periods of `timeout_ms` without any sample, and `errors` what the sensor reported: errors, e.g. `XRV_DATAOVERFLOW`, which means the baudrate is too low for the output rate, and that it was unplugged or reset. Each is logged, at most one message a second.

#### Check the rate

`-k hz -v true` measures the arrival rate, as `ros2 topic hz` does, once a second and again at Stop:

```
imu0: imu 200Hz        average rate: 199.980	min: 0.004s max: 0.006s std dev: 0.00031s window: 1995
```

`min`, `max` and `std dev` are taken over the intervals between consecutive samples, and `window` is the number of intervals since Start.

Record the samples to a CSV file (`index,sample,timestamp_ns,orientation_x,orientation_y,orientation_z,orientation_w,gyro_x,gyro_y,gyro_z,accel_x,accel_y,accel_z`; `sample` is the id of the descriptor, the packet counter of the sensor, so a gap is a sample lost or dropped; the orientation is the identity for a sensor without one) and compute the rate on their timestamps and the lost samples, skipping the first 100 samples while the sensor settles:

```bash
qcrun QCNodeSampleApp -d -T 15 -n imu0 -t Imu -k configure_device -v true \
  -k output_data_rate -v 200 -k imu_file -v /tmp/imu.csv

awk -F, 'NR<=101 { next }
  { ts=$3/1e9
    if (n) { dt=ts-pts; if (n==1 || dt<mn) mn=dt; if (n==1 || dt>mx) mx=dt; s+=dt; ss+=dt*dt
             if ($2!=pid+1) gap++ }
    else t0=ts
    n++; pts=ts; pid=$2 }
  END { m=s/(n-1); printf "samples %d  rate %.1f Hz  interval min %.4f max %.4f std %.5f s  sample gaps %d\n",
        n, (n-1)/(pts-t0), mn, mx, sqrt(ss/(n-1)-m*m), gap }' /tmp/imu.csv
```

### RealSense camera QCNode

The RealSense node (`QC_NODE_TYPE_REALSENSE`, [`include/QC/Node/RealSense.hpp`](include/QC/Node/RealSense.hpp)) is the QCNode counterpart of the realsense2_camera ROS 2 node for the Intel RealSense D455 and D405. It opens one camera through librealsense2, by serial number, and delivers one event per sample through the node callback:

| Stream | Index 0 of the event | realsense2_camera topic |
| --- | --- | --- |
| color | `RealSenseImageDescriptor_t`, `rgb8` (or `bgr8`, `rgba8`, `bgra8`, `yuv422_yuy2`) | `color/image_raw` |
| depth | `RealSenseImageDescriptor_t`, `16UC1` (raw Z16; × depth scale = metres) | `depth/image_rect_raw` |
| aligned_depth_to_color | `RealSenseImageDescriptor_t`, `16UC1`, color resolution | `aligned_depth_to_color/image_raw` |
| infra1, infra2 | `RealSenseImageDescriptor_t`, `mono8` (or `mono16`) | `infra1/image_rect_raw`, `infra2/image_rect_raw` |
| pointcloud | qrb_contracts `PointCloudDescriptor_t`, `x y z` (+ `rgb`), ordered or not | `depth/color/points` |
| accel, gyro | qrb_contracts `ImuDescriptor_t` | `accel/sample`, `gyro/sample` |
| imu | qrb_contracts `ImuDescriptor_t`, accel united with gyro (`copy` or `linear_interpolation`) | `imu` |

Index 1 of every event is a `RealSenseFrameInfo_t`: stream, camera serial and logical camera name, librealsense frame number, the original sensor timestamp and its timestamp domain, the metadata sensor timestamp, the host receive time, the depth scale and the `CameraInfo` of the stream (K, D, R, P, distortion model, frame id).

The static information that realsense2_camera publishes on latched topics is queried from the initialized node (`dynamic_cast<RealSense *>` of the `QCNodeIfs`):

| API | realsense2_camera counterpart |
| --- | --- |
| `GetDeviceInfo()`, static `EnumerateDevices()` | device log (model, serial, firmware, USB type, port), `rs-enumerate-devices` |
| `GetCameraInfo(stream)` | `<stream>/camera_info` (infra2 in the infra1 frame with `P[3] = -fx * baseline`) |
| `GetExtrinsics(from, to)` | `extrinsics/depth_to_<stream>` |
| `GetImuInfo(accel/gyro)` | `accel/imu_info`, `gyro/imu_info` |
| `GetStaticTransforms()` (`TransformStamped_t` or a `TFMessageDescriptor_t`) | `/tf_static`: `camera_link` → `<camera>_<stream>_frame` → `<camera>_<stream>_optical_frame` |

Hardware synchronization: `interCamSyncMode` (`depth_module.inter_cam_sync_mode`: 0 default, 1 master, 2 slave) is set before streaming; the nodes of one process with the same `syncGroup` may have only one master. `enableSync` (synchronized framesets of one camera) is a different thing, and is on with `alignDepth` or the pointcloud. Any other sensor option is set with `sensorOptions` (`depth_module.exposure=8500,rgb_camera.enable_auto_exposure=0`); an unknown or out-of-range option fails `Initialize()` with the list of the supported ones, as does an unsupported stream profile (with the supported profiles).

The application gives the node DMA buffers at `Initialize()` (each image buffer tagged with its `stream`) and gets each buffer back through `ProcessFrameDescriptor()`; see the header for the configuration and the buffer contract. The sample application `tests/sample/SampleRealSense.cpp` does this and is the quickest way to run a camera.

#### Requirements

- A RealSense D455 or D405 on a USB 3 port (the D405 has no IMU and no hardware sync connector).
- librealsense2 2.58.4 on the target (`librealsense2` recipe of meta-qcom-robotics-sdk), with its udev rules, so that the node runs as a normal user.
- qcnode built with this node and its sample, see [Build from source](#build-from-source).

```bash
rs-enumerate-devices -s     # model, serial number, firmware
rs-enumerate-devices -c     # supported resolutions and frame rates, Accel/Gyro rates
```

#### Run the sample

Run from `/usr`, where `qcrun` finds `lib/`:

```bash
cd /usr

# color and depth, 640x480 at 30 fps, for 10 seconds
qcrun QCNodeSampleApp -d -T 10 -n rs0 -t RealSense

# the connected cameras, then the calibration and TF of one, as the latched realsense2_camera topics
qcrun QCNodeSampleApp -d -T 1 -n rs0 -t RealSense -k list_devices -v true -k info -v true \
  -k infra1 -v true -k infra2 -v true -k imu -v true

# the counterpart of
#   ros2 launch realsense2_camera rs_launch.py enable_sync:=true align_depth.enable:=true \
#     enable_infra1:=true enable_infra2:=true pointcloud.enable:=true \
#     enable_gyro:=true enable_accel:=true gyro_fps:=200 accel_fps:=200 unite_imu_method:=2
qcrun QCNodeSampleApp -d -n rs0 -t RealSense -k enable_sync -v true -k align_depth -v true \
  -k infra1 -v true -k infra2 -v true -k pointcloud -v true \
  -k imu -v true -k gyro_fps -v 200 -k accel_fps -v 200 \
  -k unite_imu_method -v linear_interpolation -k hz -v true

# manual exposure on the depth module
qcrun QCNodeSampleApp -d -T 10 -n rs0 -t RealSense \
  -k sensor_options -v depth_module.enable_auto_exposure=0,depth_module.exposure=8500,depth_module.gain=16

# two D405 in one process, told apart by their serial numbers
qcrun QCNodeSampleApp -d \
  -n d405_1 -t RealSense -k serial -v 260422274812 -k camera_name -v d405_1 -k align_depth -v true \
  -n d405_2 -t RealSense -k serial -v 260422271130 -k camera_name -v d405_2 -k align_depth -v true
```

Without `-T` the sample runs until Ctrl+C.

| Attribute | Default | Description (realsense2_camera parameter) |
| --- | --- | --- |
| `serial` | first camera found | Camera serial number (`serial_no`) |
| `camera_name` | `camera` | Logical camera name and frame id prefix, e.g. `cam1` (`camera_name`) |
| `list_devices`, `info` | `false` | Print the connected cameras / the camera, CameraInfo, extrinsics, IMU info and TF at Init |
| `color`, `depth` | `true` | Enable the streams (`enable_color`, `enable_depth`) |
| `color_width`, `color_height`, `color_fps` | `640`, `480`, `30` | Color profile (`rgb_camera.color_profile`) |
| `color_format` | `rgb8` | `rgb8`, `bgr8`, `rgba8`, `bgra8` or `yuv422_yuy2` (`rgb_camera.color_format`) |
| `depth_width`, `depth_height`, `depth_fps` | `640`, `480`, `30` | Depth profile, Z16 (`depth_module.depth_profile`) |
| `infra1`, `infra2` | `false` | Enable the left / right IR stream (`enable_infra1`, `enable_infra2`) |
| `infra_width`, `infra_height`, `infra_fps` | `640`, `480`, `30` | IR profile (`depth_module.infra_profile`) |
| `infra_format` | `mono8` | `mono8` or `mono16` (`depth_module.infra1_format`) |
| `align_depth` | `false` | Also deliver the depth aligned to color (`align_depth.enable`) |
| `pointcloud` | `false` | Deliver the point cloud (`pointcloud.enable`) |
| `pointcloud_texture` | `color` | `color` (xyz + rgb) or `none` (xyz) (`pointcloud.stream_filter`) |
| `ordered_pc`, `allow_no_texture_points` | `false` | (`pointcloud.ordered_pc`, `pointcloud.allow_no_texture_points`) |
| `enable_sync` | `false` | Synchronized framesets of this camera (`enable_sync`) |
| `imu` | `false` | Enable accel and gyro |
| `accel`, `gyro` | the `imu` value | (`enable_accel`, `enable_gyro`) |
| `accel_fps`, `gyro_fps` | `0` (camera default) | IMU rates, as listed by `rs-enumerate-devices -c` (`accel_fps`, `gyro_fps`) |
| `unite_imu_method` | `copy` | `none`, `copy` or `linear_interpolation` (`unite_imu_method` 0, 1, 2) |
| `raw_imu` | `false` | With `copy` / `linear_interpolation`, also deliver the accel and gyro samples |
| `inter_cam_sync_mode` | `-1` (unchanged) | `0` default, `1` master, `2` slave (`depth_module.inter_cam_sync_mode`) |
| `sync_group` | `default` | Hardware sync group: one master per group in the process |
| `sensor_options` | none | `<module>.<option>=<value>,...` (`<module>.<option>`), e.g. `depth_module.exposure=8500` |
| `clock` | `realtime` | Timestamps in `realtime` (the ROS time of realsense2_camera) or `monotonic` |
| `buffer_num` | `4` | DMA buffers per image stream and for the pointcloud |
| `timeout_ms` | `1000` | Time without any sample reported as a timeout |
| `echo` | `true` (`false` with `hz`) | Print each image and pointcloud, and one IMU sample out of 100 |
| `hz` | `false` | Print the rate of each stream once a second, like `ros2 topic hz` |
| `<stream>_topic` | none | DataBroker topic of the descriptors (`std::shared_ptr<QCBufferDescriptorBase_t>`): `color`, `depth`, `aligned_depth`, `infra1`, `infra2`, `pointcloud`, `imu`, `accel`, `gyro` |
| `<stream>_frames_topic` | none | DataBroker topic of `DataFrames_t` for the image samples (Recorder, ...): `color`, `depth`, `aligned_depth`, `infra1`, `infra2`; rgb8 / bgr8 color as a `QC::Memory::ImageDescriptor_t` RGB888 / BGR888, the others as a plain buffer |
| `imu_file` | none | Write every IMU sample to this CSV file |
| `frame_log` | none | Write every sample (camera, serial, stream, frame number, timestamps) to this CSV file |
| `log_level` | `ERROR` | Node log level; `INFO` also prints the camera, depth unit, sensor options and sync role |

#### Output

With `echo`, one line per image and pointcloud, and per 100 IMU samples:

```
rs0: color stamp 1773417212.288688128 frame 1234 camera_color_optical_frame 640x480 rgb8 step 1920, center (24, 36, 38)
rs0: depth stamp 1773417212.288631808 frame 1236 camera_depth_optical_frame 640x480 16UC1 step 1280, center 873
rs0: aligned_depth_to_color stamp 1773417212.288631808 frame 1236 camera_color_optical_frame 640x480 16UC1 step 1280, center 870
rs0: infra1 stamp 1773417212.288631808 frame 1236 camera_infra1_optical_frame 640x480 mono8 step 640, center 112
rs0: pointcloud stamp 1773417212.288631808 camera_depth_optical_frame 251234x1 points 251234 step 16 xyzrgb, middle point (0.012, -0.031, 0.874)
rs0: imu stamp 1773417212.541964288 camera_imu_optical_frame angular_velocity (0.0021, 0.0021, -0.0021) linear_acceleration (-0.2746, -9.7870, 0.1079), sample 201
```

`stamp` is the timestamp in seconds, `frame` the librealsense frame number, `step` the bytes per row and `center` the value of the image center: RGB, raw depth (× the depth unit printed with `info` is metres: 0.001 m on the D455, 0.0001 m by default on the D405; `0` means no depth there) or IR intensity. At rest the linear acceleration is about 9.8 m/s^2 and the angular velocity about 0.

At Stop the sample prints the node diagnostics per stream, then the camera status; `dropped`, `gaps`, `timeouts` and `errors` stay 0 in a healthy run:

```
rs0: color 300 (dropped 0, gaps 0, missed 0, max consecutive missed 0, fps 30.00)
rs0: depth 300 (dropped 0, gaps 0, missed 0, max consecutive missed 0, fps 30.00)
rs0: connected yes, sync mode 0, timeouts 0, errors 0, disconnects 0, release errors 0
```

#### Check the rates

`-k hz -v true` measures the arrival rate of each stream, as `ros2 topic hz` does, once a second and again at Stop:

```
rs0: color 640x480    average rate: 30.002	min: 0.032s max: 0.035s std dev: 0.00045s window: 299
rs0: depth 640x480    average rate: 30.001	min: 0.032s max: 0.035s std dev: 0.00047s window: 299
rs0: imu 200Hz        average rate: 199.980	min: 0.004s max: 0.006s std dev: 0.00031s window: 1995
```

`min`, `max` and `std dev` are taken over the intervals between consecutive samples, and `window` is the number of intervals since Start. A `max` near twice the frame period means a frame was lost. With `linear_interpolation` the IMU samples arrive in batches, so their arrival intervals are not meaningful; check the IMU on its timestamps with `imu_file` instead.

To filter the output down to the sample lines:

```bash
dmesg -n 1     # no kernel messages on the console
qcrun QCNodeSampleApp -d -n rs0 -t RealSense -k align_depth -v true -k imu -v true \
  -k gyro_fps -v 200 -k accel_fps -v 200 -k hz -v true 2>&1 | grep --line-buffered "rs0:"
```

Record the images with the Recorder sample. Each color frame is written to `/tmp/RS_COLOR_<n>_0.raw`, with one line per frame in `/tmp/RS_COLOR.meta` (the frame id is the librealsense frame number, so a gap is a lost frame); depth and IR frames are written as raw buffers:

```bash
qcrun QCNodeSampleApp -d -T 15 \
  -n rs0 -t RealSense -k align_depth -v true -k buffer_num -v 8 \
    -k color_frames_topic -v /rs/color/frames -k aligned_depth_frames_topic -v /rs/depth/frames \
  -n RS_COLOR -t Recorder -k max -v 300 -k topic -v /rs/color/frames \
  -n RS_DEPTH -t Recorder -k max -v 300 -k topic -v /rs/depth/frames

# frame rate and frame number gaps of the color frames
awk '{ id=$3; ts=$5+0; if (NR>1 && id!=pid+1) gap++; if (NR==1) t0=ts; t1=ts; pid=id; n++ }
     END { printf "frames %d  fps %.2f  frameId gaps %d\n", n, (n-1)/((t1-t0)/1e9), gap }' /tmp/RS_COLOR.meta

# view a frame on a host
ffmpeg -f rawvideo -pixel_format rgb24 -video_size 640x480 -i RS_COLOR_0_0.raw color_0.png
ffmpeg -f rawvideo -pixel_format gray16le -video_size 640x480 -i RS_DEPTH_0_0.raw -vf normalize depth_0.png
```

Record the IMU samples to a CSV file (`index,frame_number,timestamp_ns,gyro_x,gyro_y,gyro_z,accel_x,accel_y,accel_z,stream`, the frame number of the gyro sample for `imu`) and compute the rate on their timestamps, skipping the first 100 samples while the timestamps settle:

```bash
qcrun QCNodeSampleApp -d -T 15 -n rs0 -t RealSense -k imu -v true \
  -k gyro_fps -v 200 -k accel_fps -v 200 -k unite_imu_method -v linear_interpolation \
  -k imu_file -v /tmp/rs_imu.csv

awk -F, 'NR<=101 { next }
  { fn=$2; ts=$3/1e9
    if (n) { dt=ts-pts; if (n==1 || dt<mn) mn=dt; if (n==1 || dt>mx) mx=dt; s+=dt; ss+=dt*dt
             if (fn!=pfn+1) gap++ }
    else t0=ts
    n++; pts=ts; pfn=fn }
  END { m=s/(n-1); printf "samples %d  rate %.1f Hz  interval min %.4f max %.4f std %.5f s  frame_number gaps %d\n",
        n, (n-1)/(pts-t0), mn, mx, sqrt(ss/(n-1)-m*m), gap }' /tmp/rs_imu.csv
```

#### Multi-camera hardware synchronization

Connect the D455 cameras with the RealSense sync cable, each camera on its own USB 3 link to the host (a powered hub when the ports cannot power them all). Give each camera a logical name and its serial number, one master and the others slaves, and log every sample with `frame_log`:

```bash
qcrun QCNodeSampleApp -d -T 600 \
  -n cam1 -t RealSense -k serial -v <SN1> -k camera_name -v cam1 -k inter_cam_sync_mode -v 1 \
    -k depth -v false -k infra1 -v true -k infra2 -v true -k imu -v true -k gyro_fps -v 200 \
    -k accel_fps -v 200 -k echo -v false -k frame_log -v /tmp/cam1.csv \
  -n cam2 -t RealSense -k serial -v <SN2> -k camera_name -v cam2 -k inter_cam_sync_mode -v 2 \
    -k depth -v false -k infra1 -v true -k infra2 -v true -k echo -v false -k frame_log -v /tmp/cam2.csv \
  -n cam3 -t RealSense -k serial -v <SN3> -k camera_name -v cam3 -k inter_cam_sync_mode -v 2 \
    -k depth -v false -k infra1 -v true -k infra2 -v true -k echo -v false -k frame_log -v /tmp/cam3.csv
```

A second master in the same `sync_group` fails `Initialize()`. On a host, [`tests/tools/realsense_sync_report.py`](tests/tools/realsense_sync_report.py) reports from the logs the rate, frame counter gaps, missing frame rate and maximum consecutive missing frames per camera and stream, the complete multi-camera frameset ratio, and the inter-camera timestamp gap (mean, std, P50, P90, P99, min, max, outliers) against the first camera:

```bash
python3 tests/tools/realsense_sync_report.py cam1.csv cam2.csv cam3.csv --streams color infra1 infra2
```

## Build from source

The nodes are built as part of the QcNode project, which links them into `libQCNode.so`, and their samples into the QCNode sample application.

### RealSense node

The RealSense node needs the librealsense2 headers and library in the build sysroot; it takes them from the librealsense2 CMake package (`realsense2::realsense2`), or else from `usr/include/librealsense2` and `usr/lib/librealsense2.so*` of `CMAKE_SYSROOT`.

- Yocto: the `qcnode_%.bbappend` of [meta-qcom-robotics-sdk](https://github.com/qualcomm-linux/meta-qcom-robotics-sdk) adds this repository to the qcnode build, registers the node directory (`realsense:QCNodeRealSense` in `qrb_qcnodes.cmake`) and adds `DEPENDS += "librealsense2"`. Then:

  ```bash
  bitbake qcnode
  ```

- QcNode tree: add the node directory to the QcNode build and link it into `QCNode`, as for the other nodes (`source/Node/realsense` builds the OBJECT library `QCNodeRealSense` and adds `tests/sample/SampleRealSense.cpp` to `QCNodeSample`). If the sysroot is older than the device image, `-DREALSENSE_ALLOW_SHLIB_UNDEFINED=ON` skips the link-time check of the librealsense2 dependencies.

Check the result: `libQCNode.so` needs `librealsense2.so.2.58`, and `libQCNodeSample.so` registers the `RealSense` sample type.

```bash
readelf -d libQCNode.so | grep realsense
QCNodeSampleApp 2>&1 | grep "register sample type RealSense"
```

### IMU node

The IMU node is built on the Xsens Device API (XDA, `xspublic`). XDA is part of the Xsens MTi ROS 2 driver, in its `lib/xspublic` directory ([xsens_mti_ros2_driver](https://github.com/xsenssupport/Xsens_MTi_ROS_Driver_and_Ntrip_Client), the `xsens-mti-ros2-driver` recipe of [meta-qcom-robotics-sdk](https://github.com/qualcomm-linux/meta-qcom-robotics-sdk) builds it from revision `d6b87ec`). The driver does not install xspublic as a library: it builds it with `make` inside its source tree. The IMU node builds it from there instead, with the toolchain of the QcNode build and out of the source tree, as the static library `QCNodeXsensIface` together with its own wrapper (`source/Library/XsensIface`). Point `XSPUBLIC_ROOT` at the directory that holds `xstypes/`, `xscommon/` and `xscontroller/`, as a CMake variable or in the environment of the build:

```bash
cmake -DXSPUBLIC_ROOT=<xsens_mti_ros2_driver>/src/xsens_mti_ros2_driver/lib/xspublic ...
```

- Yocto: register the node directory as for the other nodes (`imu:QCNodeImu` in `qrb_qcnodes.cmake`), and make the qcnode recipe fetch the sources of the `xsens-mti-ros2-driver` recipe and export `XSPUBLIC_ROOT` as the path of their `lib/xspublic`. A node directory registered like this insists on the sources: the configuration fails without `XSPUBLIC_ROOT`. The node needs `qrb_contracts` next to this repository, like the other nodes.
- QcNode top level that adds this repository as a whole: `source/Node/CMakeLists.txt` builds the IMU node when `XSPUBLIC_ROOT` is set, and says that it does not build it otherwise, so the other nodes configure as before. Registering the directory too is harmless, it is added once.
- QcNode tree: add `source/Node/imu` to the QcNode build and link it into `QCNode`, as for the other nodes (`source/Node/imu` builds the OBJECT library `QCNodeImu` and adds `tests/sample/SampleImu.cpp` to `QCNodeSample`). The third party sources of xspublic are built without warnings enabled, so that `-Werror` does not apply to them.

The node registers with QCNodeFactory as `QC_NODE_TYPE_CUSTOM_4` (`QC_NODE_TYPE_IMU`): CUSTOM_0 is the Demo node, CUSTOM_1 the RealSense node, CUSTOM_2 the HCM stream probe node and CUSTOM_3 the HCM IPC adapter node of qrb_ros_adapter. CUSTOM_5 is the RobotBase node. A type registered twice does not fail a release build, the first registration wins and the application gets the wrong node (an IMU node on CUSTOM_3 makes the IPC adapter node impossible to create in the same `libQCNode.so`): keep the types apart across the repositories.

Check the result: `libQCNode.so` has the sensor interface, and `libQCNodeSample.so` registers the `Imu` sample type.

```bash
nm -D --defined-only libQCNode.so | grep CreateXdaDevice
QCNodeSampleApp 2>&1 | grep "register sample type Imu"
```

## Test

### IMU node

The unit tests of the IMU node (`tests/unit_test/Node/imu`, installed as `bin/gtest_NodeImu`) need no sensor: a scripted Xsens sensor, `tests/unit_test/Node/imu/Mock/MockXsensDevice.hpp`, replaces the real one through the `SetDeviceFactory()` of `source/Library/XsensIface`. They cover the parsing and rejection of the configuration (also a value of the wrong type), the lifecycle calls (also out of order, `Stop()` from the callback, a sensor that does not confirm `Stop()`), the content of the samples (estimates a sensor does not output, covariances), the numbering by the packet counter and the lost samples, the three time sources and the time base decided once, the queue overflow, the timeouts and the monitoring, and the time helpers of the sensor interface: the unwrapping of the sample time over its wraps, the UTC time.

```bash
./bin/gtest_NodeImu
```

Test instructions of the other nodes are not ready yet.

## Contributing

Please read our [contributing guidelines](CONTRIBUTING.md) before submitting a pull request, and follow our [code of conduct](CODE-OF-CONDUCT.md). Commits must be signed off under the [DCO](http://developercertificate.org/).

To report a potential security vulnerability, see [SECURITY.md](SECURITY.md).

## License

This project is licensed under the BSD-3-Clause-Clear license. See [LICENSE](LICENSE) for the full license text.
