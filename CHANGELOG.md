# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added
- Lidar QCNode (`QCNodeLidar`, `QC_NODE_TYPE_CUSTOM_1`): a vendor-neutral
  point cloud source. Frames are published as
  `QRB::Memory::PointCloudDescriptor_t` in `xyzi` (byte-compatible with the
  float32 `[N, 4]` Voxelization input), `xyzit` or `xyzirt` layout, framed by
  time or by the driver, stamped with CLOCK_MONOTONIC or the sensor clock.
- `QCNodeLidarIface`: the `ILidarDriver` interface and its factory, with a
  Livox-SDK2 driver (MID-360, HAP) built when the SDK is found. The driver
  configures each device from the `lidar_configs` of the SDK configuration
  file (point data type, scan pattern, extrinsics) and switches it to Normal
  mode, as livox_ros_driver2 does.
- Unit tests for the Lidar QCNode against a fake lidar driver.
- Repository documentation: README, contributing guidelines, code of conduct,
  security policy and license.

[Unreleased]: https://github.com/qualcomm-qrb-ros/qrb_qcnodes/commits/main
