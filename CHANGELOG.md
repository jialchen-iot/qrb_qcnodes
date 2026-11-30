# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added
- Lidar QCNode (`QCNodeLidar`, `QC_NODE_TYPE_CUSTOM_6`): a vendor-neutral
  point cloud source. Frames are published as
  `QRB::Memory::Vendor::Livox::CustomMsgDescriptor_t` (`livox_custom`) or
  `QRB::Memory::PointCloudDescriptor_t` (`livox`), with the data of
  livox_ros_driver2 (see below), framed by
  time or by the driver, stamped with CLOCK_REALTIME or the sensor clock.
- `QCNodeLidarIface`: a static library with the `ILidarDriver` interface and
  its factory, linked through `QCNodeLidar`, with a Livox-SDK2 driver
  (MID-360, HAP) built when the SDK is found. The driver configures each
  device from the `lidar_configs` of the SDK configuration file (point data
  type, scan pattern, extrinsics) and switches it to Normal mode, as
  livox_ros_driver2 does.
- Lidar QCNode parity with livox_ros_driver2 for ROS 2 (Jazzy):
  - `livox` point format, the 26 B driver layout with `tag`, `line` and an
    absolute float64 ns `timestamp`;
  - `livox_custom` point format (xfer_format 1): a qrb_contracts
    `Vendor::Livox::CustomMsgDescriptor_t` with the data of
    `livox_ros_driver2::msg::CustomMsg` (`timebase`, `point_num`, `lidar_id`)
    and 20 B `CustomPoint_t` points: `offsetTime` after `timebase`, x/y/z,
    `reflectivity`, `tag`, `line`;
  - the defaults give the livox_ros_driver2 output without any option
    (`msg_MID360_launch.py`, xfer_format 1): `pointFormat` `livox_custom`,
    `frameId` and `imuFrameId` `livox_frame`, `timestampSource` `auto`
    (device time while synced, else CLOCK_REALTIME), `filterZeroPoints` false,
    `imuAccelInG` true; only the livox_ros_driver2 outputs are offered;
  - `auto` timestampSource, the default: the sensor clock while it is synced,
    else the host, as livox_ros_driver2;
  - the `extrinsic_parameter` of `lidar_configs` is applied on the host
    (`applyExtrinsic`, default on);
  - `blind_spot_set` and `dual_emit_en` are sent to the device, and spherical
    (`pcl_data_type` 3) and dual-return data are decoded;
  - the built-in IMU is enabled (`enableImu`, default on) and every sample is
    published as a `QRB::Memory::ImuDescriptor_t` into the `imu` output
    buffers (`imuFrameId`), with acceleration in g like livox_ros_driver2, or
    in m/s^2 with `imuAccelInG` false, orientation (0, 0, 0, 1) and all
    covariances 0; without an `imu` output the samples are only counted;
  - the QCNode buffer model of the RobotBase node: `outputBuffers` gives the
    buffers of the `lidar` (required) and `imu` outputs, `globalBufferIdMap`
    their frame descriptor slots (default `lidar` 0, `imu` 1), and
    `GetOptions()` reports the slots in use as `bufferIdMap`.
- `SampleLidar`, run with `QCNodeSampleApp -t Lidar`.
- Unit tests for the Lidar QCNode against a fake lidar driver.
- Repository documentation: README, contributing guidelines, code of conduct,
  security policy and license.
- RealSense QCNode (`source/Node/realsense`), the counterpart of the realsense2_camera
  ROS 2 node for the D455 and D405 through librealsense2: color, depth, depth aligned to
  color, infra1, infra2, point cloud (qrb_contracts `PointCloudDescriptor_t`, xyz + rgb,
  ordered or not), accel, gyro and united IMU (`none`, `copy`, `linear_interpolation`)
  streams; per-sample frame info (stream, camera serial and name, frame number, sensor
  timestamp and domain, host receive time, depth scale, CameraInfo); CameraInfo,
  extrinsics, IMU info, static TF (qrb_contracts `TransformStamped_t` /
  `TFMessageDescriptor_t`) and device enumeration queries; hardware sync role
  (`interCamSyncMode`) with a one-master-per-sync-group check, `enableSync`, generic
  `<module>.<option>` sensor options with explicit errors; per-stream diagnostics (counts,
  drops, frame counter gaps, measured fps, connection). Its `RealSense` sample measures
  the rates (`hz`), prints the calibration and TF (`info`), publishes every stream, records
  the IMU and a per-sample frame log; `tests/tools/realsense_sync_report.py` reports frame
  delivery and inter-camera synchronization from the frame logs.
- IMU QCNode (`source/Node/imu`, node type `QC_NODE_TYPE_CUSTOM_4`; CUSTOM_3 is the IPC adapter node of qrb_ros_adapter): the orientation, angular
  velocity and linear acceleration samples of an Xsens MTi inertial sensor through the Xsens Device
  API (XDA), delivered as qrb_contracts `ImuDescriptor_t` samples the way the xsens_mti_ros2_driver
  ROS node fills `sensor_msgs/Imu`: covariances from the configured standard deviations, ids from
  the packet counter of the sensor with the lost samples counted, a time base decided once per run
  (UTC time of the sensor when it is valid, else its sample time, unwrapped over its wraps, or the
  host time), a bounded queue between the sensor and the callback with drop and timeout counters,
  and what the sensor reports (errors, unplugged, reset) logged and counted. The Xsens MTi
  interface is `source/Library/XsensIface`, built from the xspublic sources of the Xsens MTi ROS 2
  driver (`XSPUBLIC_ROOT`; the node is skipped when the repository is added as a whole without it).
  Its `Imu` sample (`qcrun QCNodeSampleApp -n imu0 -t Imu`) with rate measurement (`hz`), DataBroker
  topic and CSV recording, and the unit tests `gtest_NodeImu`, which run against a scripted sensor.

### Changed
- RealSense QCNode: the camera is driven per sensor instead of through `rs2::pipeline`.
  Interface changes for the users of the first version: image buffers are tagged with
  their `stream`; `alignDepth` delivers the aligned depth in addition to the raw depth;
  `colorFrameId` / `depthFrameId` / `imuFrameId` are replaced by frame ids derived from
  `cameraName` / `baseFrameId`; events carry a `RealSenseFrameInfo_t` at index 1;
  `RealSenseMonitor_t` holds per-stream arrays; `uniteImuMethod` accepts `none`;
  hardware-clock timestamps are mapped to the host time instead of replaced by the
  arrival time.

[Unreleased]: https://github.com/qualcomm-qrb-ros/qrb_qcnodes/commits/main
