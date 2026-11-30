# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added
- Lidar QCNode (`QCNodeLidar`, `QC_NODE_TYPE_CUSTOM_1`): a vendor-neutral
  point cloud source. Frames are published as
  `QRB::Memory::PointCloudDescriptor_t` in the `livox_custom` or `livox`
  layout of livox_ros_driver2 (see below), framed by
  time or by the driver, stamped with CLOCK_REALTIME or the sensor clock.
- `QCNodeLidarIface`: the `ILidarDriver` interface and its factory, with a
  Livox-SDK2 driver (MID-360, HAP) built when the SDK is found. The driver
  configures each device from the `lidar_configs` of the SDK configuration
  file (point data type, scan pattern, extrinsics) and switches it to Normal
  mode, as livox_ros_driver2 does.
- Lidar QCNode parity with livox_ros_driver2 for ROS 2 (Jazzy):
  - `livox` point format, the 26 B driver layout with `tag`, `line` and an
    absolute float64 ns `timestamp`;
  - `livox_custom` point format, the 20 B in-memory layout of
    `livox_ros_driver2::msg::CustomPoint` (xfer_format 1): `offset_time` after `timestampNs` (CustomMsg `timebase`),
    x/y/z, `reflectivity`, `tag`, `line`;
  - the defaults give the livox_ros_driver2 output without any option
    (`msg_MID360_launch.py`, xfer_format 1): `pointFormat` `livox_custom`,
    `frameId` and `imuFrameId` `livox_frame`, `timestampSource` `auto`
    (device time while synced, else CLOCK_REALTIME), `filterZeroPoints` false,
    `imuAccelInG` true; only
    the livox_ros_driver2 outputs are offered, the `xyzi`, `xyzit` and
    `xyzirt` formats are removed;
  - `auto` timestampSource, the default: the sensor clock while it is synced,
    else the host, as livox_ros_driver2;
  - the `extrinsic_parameter` of `lidar_configs` is applied on the host
    (`applyExtrinsic`, default on);
  - `blind_spot_set` and `dual_emit_en` are sent to the device, and spherical
    (`pcl_data_type` 3) and dual-return data are decoded;
  - the built-in IMU is enabled (`enableImu`, default on) and every sample is
    published as a `QRB::Memory::ImuDescriptor_t` at
    `QC_NODE_LIDAR_IMU_BUFFER_ID` into the `imuBufferIds` outputs
    (`imuFrameId`), with acceleration in g like livox_ros_driver2, or in
    m/s^2 with `imuAccelInG` false, orientation (0, 0, 0, 1) and all
    covariances 0; without `imuBufferIds` the samples are only counted.
- `SampleLidar`, run with `QCNodeSampleApp -t Lidar`.
- Unit tests for the Lidar QCNode against a fake lidar driver.
- Repository documentation: README, contributing guidelines, code of conduct,
  security policy and license.

### Fixed
- The Lidar unit tests link `QCNodeLidarIface` directly: OBJECT libraries are
  not transitive, so its objects never reached the test binary.

[Unreleased]: https://github.com/qualcomm-qrb-ros/qrb_qcnodes/commits/main
