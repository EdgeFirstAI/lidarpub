# Changelog

All notable changes to the EdgeFirst LiDAR Publisher will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Changed

- PointCloud2 field datatypes come from the `edgefirst-schemas` `sensor_msgs::point_field` constants instead of a local enum (EDGEAI-2200).
- The service talks to an Ouster sensor over `http://` only and no longer follows a redirect from the sensor to HTTPS. At startup, such a redirect stops the service with the error `TlsRequired`.
- Tracy profiling uses the Tracy 0.15.0 client and needs a profiler of the same version.

### Removed

- The library's `PointFieldType` enum and its crate-root re-export. Use `edgefirst_schemas::sensor_msgs::point_field` instead (EDGEAI-2200).

### Fixed

- Updated Zenoh to 1.10.2, which fixes a deadlock that could leave the service running but no longer publishing.

### Dependencies

- Updated dependencies to their latest compatible versions, including edgefirst-schemas 4.2.0, tokio 1.55.1 and ureq 3.6.1.

## [2.5.0] - 2026-10-07

Corrects Ouster point cloud geometry on all models and removes point cloud
mirroring (EDGEAI-2022, EDGEAI-2021). Ouster frames no longer include pixels
without a return, so they carry fewer points.

### Added
- Ouster XYZ tests against the reference projection formula using OS1-64
  FW 2.5.3 and OS1-128 Rev7 FW 3.2 metadata, plus a Rev7 capture. The OS1 PCD
  test frames are regenerated from real returns (EDGEAI-2022).

### Removed
- `--mirror` / `MIRROR` point cloud axis mirroring (EDGEAI-2021). Points are
  always published in the sensor's right-handed frame; sensor orientation is
  set with `TF_VEC` / `TF_QUAT`, and display mirroring is a WebUI view option.
  A leftover `MIRROR` entry in `/etc/default/lidarpub` is ignored.

### Fixed
- Ouster beams with a positive pixel shift were projected with the encoder
  angle of the destaggered column instead of their own `measurement_id`,
  rotating about half the beams roughly 4° about Z on all models
  (EDGEAI-2022).
- Ouster pixels without a return are dropped instead of being published as a
  ring of points at the beam origin offset (EDGEAI-2022).
- The last column of the Ouster `column_window` is no longer dropped
  (EDGEAI-2022).

### Dependencies
- Updated the lockfile to the latest compatible versions, including tokio
  1.53.2 and hyper 1.12.0.

## [2.4.0] - 2026-09-29

Implements the LiDAR part of the middleware timestamp contract (EDGEAI-1941,
EDGEAI-1937).

### Added
- Frames from a PTP-synchronized sensor are stamped with the sensor's
  start-of-frame time: the E1R MSOP header time when the packet reports a PTP
  time mode and DIFOP reports success, and the Ouster first valid column
  timestamp when `TIMESTAMP_MODE=ptp1588` and the sensor has reported a locked
  PTP port within 1 ms of its grandmaster for 5 consecutive polls (left above
  2 ms). Sensor times more than 100 ms behind or
  5 ms ahead of the host receive time are rejected.
- `LIDAR_LATENCY` (nanoseconds, default 0) is subtracted from host receive
  stamps.
- Host clock steps are detected and logged; for an Ouster in `ptp1588` mode
  the sensor's PTP client is restarted after a step so its clock follows.
- The frame stamp source and E1R time synchronization changes are logged.

### Changed
- Unsynchronized frames are stamped with the kernel receive time
  (`SO_TIMESTAMPNS`) of their first packet instead of a clock read in user
  space. The Ouster previously used the time of the frame's last packet.
- The E1R IMU is stamped with the kernel receive time of its DIFOP packet.
- The Zenoh sample timestamp equals `header.stamp` on every topic, including
  `lidar/clusters`.
- `tf_static` is re-stamped at each republish.
- UDP packets are read in batches with `recvmmsg`, and the LiDAR socket
  requests its 16 MiB receive buffer with `SO_RCVBUFFORCE`, falling back to
  `SO_RCVBUF`, which `net.core.rmem_max` caps at 208 KiB by default.
- `LidarDriver::process_at` takes the packet receive time; `process` keeps
  its signature and uses the current time.

### Fixed
- The E1R packet that starts a new sweep was dropped, losing its points and
  stamping the sweep at its second packet.
- The E1R no longer falls back to its free-running clock when the system
  clock is unusable.
- The Ouster driver no longer reports an empty frame at startup.
- Robosense DIFOP packets are filtered by `TARGET` like MSOP packets, so
  another E1R on the network cannot change the synchronization state or
  publish its IMU.

### Dependencies
- Updated the lockfile to the latest compatible versions, including Zenoh
  1.10.1.
- `rerun` 0.36 to 0.38 and `mdns-sd` 0.18 to 0.21 (optional features).

## [2.3.2] - 2026-09-15

Documentation-only release. No wire-format or configuration-key changes from
v2.3.1.

### Documentation
- Synced README, ARCHITECTURE.md, and copilot-instructions with current Zenoh
  topics and hostname namespace (2.3.x wire surface)

## [2.3.1] - 2026-09-07

Patch release for EDGEAI-1094. Argument parsing only; no wire-format or
configuration-key changes from 2.3.0.

### Fixed
- Empty environment variables in `/etc/default/lidarpub` (`KEY=""`) are now
  treated as unset so the documented default applies instead of failing to
  start with a clap parse error (EDGEAI-1094)

## [2.3.0] - 2026-08-31

### Breaking
- Zenoh wire keys no longer use the `rt/` prefix. The session namespace is the
  system hostname, so default topics are `{hostname}/lidar/points`,
  `{hostname}/lidar/clusters`, and `{hostname}/tf_static`. Update subscribers,
  recorders, and EdgeFirst Studio key expressions accordingly (EDGEAI-1396).

### Changed
- Attach a Zenoh source timestamp on published LiDAR, IMU, and `tf_static`
  samples so the recorder can use publisher time instead of receive time.
- Migrated to **edgefirst-schemas 4.0**: CDR encoding now uses buffer-backed
  builders (`PointCloud2::builder()`, `Imu::builder()`,
  `TransformStamped::builder()`) instead of `serde_cdr` struct serialization
- Point field descriptors use `PointFieldView` (borrowed names) instead of
  owned `PointField`
- Document that sensor scan rate is `LIDAR_MODE` and Zenoh participant
  mode is `MODE` in `lidarpub.default`

### Fixed
- Document `gethostname` in NOTICE so SBOM NOTICE validation passes
- Split llvm-cov into an instrumented nextest run plus summary/LCOV reports
  with a 70% line floor, and enable `sonar.tests` / `sonar.rust.lcov.reportPaths`
- Cover hostname namespace fallbacks, Zenoh CDR publish timestamps, PCAP
  fragment reassembly, Ouster FrameReader, E1R DIFOP, and real PCD frames
- Pin CycloneDX CLI to v0.33.1 with a matching SHA256 so the SBOM workflow
  no longer fails when GitHub `latest` moves to a new binary
- Cover schemas 4.0 CDR encoding (PointCloud2, Imu, TransformStamped) with
  unit tests so SonarCloud new-code coverage meets the quality gate
- Pin the zenoh Cargo requirement to 1.10 to match the resolved crate
- Assert axis-mirroring slice bounds and log TransformStamped encode
  failures instead of panicking the spawned TF task

## [2.2.1] - 2026-03-25

### Fixed
- Use wall-clock time (`CLOCK_REALTIME`) for all ROS 2 Header timestamps instead
  of `CLOCK_MONOTONIC_RAW`, enabling temporal synchronization across EdgeFirst
  services (fusion, webui, rosbag correlation) (EDGEAI-1131)
- Add Y2038 overflow guard for `builtin_interfaces::Time` (sec is `i32`)
- Add warning logs when Robosense driver falls back to sensor-domain timestamps
- Fix IMU publish path skipping DIFOP bookkeeping on timestamp failure

## [2.2.0] - 2026-03-02

### Added
- `--mirror` CLI flag to mirror the point cloud output by negating Y and/or Z
  axes. Accepts `""` (disabled), `"horizontal"` (negate Y), `"vertical"`
  (negate Z), or `"both"`. Applied at format time to both raw and clustered
  point cloud outputs. Configurable via `MIRROR` environment variable.

## [2.1.1] - 2026-03-01

### Changed
- Default sensor type changed from `ouster` to `robosense` in `lidarpub.default`
- Updated Robosense E1R transform calibration values for Maivin mounting
- Simplified transform section comments to avoid repeating configuration values

## [2.1.0] - 2026-02-28

### Added
- **IMU-guided ground plane filter** (`src/ground.rs`): Region-wise PCA on a polar
  grid (12 azimuth × 6 range sectors) detects and removes floor points before
  clustering, preventing nearby objects from being merged via shared ground points.
  Uses IMU accelerometer data (Robosense E1R built-in) to determine gravity vector
  and compensate for sensor tilt. EMA smoothing for stable detection across frames.
- **Voxel connected-component clustering**: Fast BFS over occupied voxels as an
  alternative to point-level DBSCAN. ~5× faster on aarch64 (~13ms vs ~70ms for
  E1R ~25k points) with coarser but adequate segmentation.
- **Bridge threshold** for both DBSCAN and voxel clustering: Points/voxels with
  fewer than `bridge_pts` neighbors are labeled as part of a cluster but do not
  propagate expansion, preventing thin structures (railings, wires, ropes) from
  merging separate objects.
- **Pipeline instrumentation**: Per-stage timing with `std::time::Instant`
  accumulators (logged every 100 frames) and `tracing::info_span!()` wrappers
  for Tracy profiler visualization.
- `--clustering` algorithm selection: `""` (disabled), `"dbscan"`, or `"voxel"`
- `--clustering-bridge` CLI argument for bridge threshold control
- `--ground-filter` flag to enable IMU-guided ground removal
- `--ground-thickness` for ground slab thickness (millimeters)
- `--sensor-height` for fixed sensor height override (skips PCA auto-detection)
- Real-data PCD test files (`testdata/e1r_frame0.pcd`, `testdata/os1_frame0.pcd`)
  for ground filter and clustering integration tests
- 7 ground filter unit tests (synthetic flat floor, tilted sensor, no IMU,
  known height, wall rejection, reuse, real E1R data)
- 16 clustering tests covering DBSCAN, voxel, real-data, and cross-algorithm
  agreement

### Changed
- `--clustering` changed from boolean flag to string algorithm selector
  (`""`, `"dbscan"`, `"voxel"`) with `PossibleValuesParser` validation
- DBSCAN distance comparison changed from `<` to `<=` to match standard
  DBSCAN semantics (affects both scalar and NEON SIMD paths)
- Cluster thread no longer catches panics silently; unrecoverable errors
  terminate the process with a clear error message
- Updated ARCHITECTURE.md with ground filter, clustering algorithms, and
  pipeline instrumentation documentation
- Updated README.md with user-level documentation for ground filter, clustering
  options, bridge threshold, and troubleshooting
- Updated TESTING.md with per-module test tables, manual test scenarios, and
  on-target deployment instructions
- Updated `lidarpub.default` configuration template with all new parameters

### Performance
- Ground filter: ~5-9ms on E1R ~25k points (aarch64 Cortex-A)
- Voxel clustering: ~13ms on E1R ~25k points (aarch64 Cortex-A)
- DBSCAN clustering: ~70ms on E1R ~25k points (aarch64 Cortex-A)
- Full pipeline (ground + voxel): ~29ms total, well within 100ms (10Hz) budget

## [2.0.1] - 2026-02-24

### Added
- `lidarpub.default` configuration file for `/etc/default/lidarpub` with documented
  settings for both Ouster and Robosense sensor types, published as a release artifact

### Fixed
- Empty `TARGET` environment variable causing silent startup failure in Robosense
  mode when set via `/etc/default/lidarpub` (empty string parsed as invalid IP)

### Changed
- Updated dependencies: clap 4.5.60, edgefirst-schemas 1.5.5, env_logger 0.11.9,
  libc 0.2.182, rerun 0.29.2, ureq 3.2.0, kanal rev 9a4b98d

## [2.0.0] - 2026-02-23

### Added
- **Robosense E1R solid-state LiDAR support** with MSOP/DIFOP packet parsing,
  120° H × 90° V FOV, ~26k points/frame at 10Hz
- **Multi-sensor `LidarFrame` trait abstraction** with client-owned frame pattern
  enabling sensor-agnostic processing pipeline
- **`LidarDriver` trait** providing unified `process()` interface for all sensor types
- `--sensor-type` CLI argument to select between `ouster` and `robosense` drivers
- `--msop-port` / `--difop-port` CLI arguments for Robosense port configuration
- `--include-noisy` flag to include filtered Robosense noisy points (PointAttribute == 2)
- `--discover` flag for parallel multi-sensor network discovery (Robosense via passive
  DIFOP listening, Ouster via mDNS `_roger._tcp`)
- Robosense DIFOP parsing: serial number, firmware version, network config, time sync,
  IMU data (accelerometer + gyroscope) published on `{lidar_topic}/imu` (wire form
  used the `rt/` session prefix before 2.3.0, e.g. `rt/lidar/imu`)
- Robosense return mode extraction from MSOP header (Dual/Strongest/Last/Nearest)
- PCAP replay support via `PacketSource` trait with IP fragment reassembly for
  testing LiDAR drivers without hardware (`pcap` feature)
- `pcap_viewer` example for offline PCAP replay with Rerun visualization
- Criterion benchmarks for both drivers: full pipeline, per-packet throughput,
  frame operations, and cross-driver comparison (`benches/driver_bench.rs`)
- Format points benchmark (`benches/format_points_bench.rs`)
- Integration tests using PCAP captures for both Ouster and Robosense drivers
- Git LFS test data: `os1_frames.pcap`, `e1r_frames.pcap`, `os1_sensor_info.json`

### Changed
- **BREAKING:** Replaced `FrameBuilder` with `LidarFrame` / `LidarFrameWriter` trait
  pattern — clients now own frame objects and provide mutable references to drivers
- **BREAKING:** Removed legacy `buffer.rs` module (replaced by trait-based architecture)
- Switched toolchain from nightly to stable Rust; nightly remains optional for
  `portable_simd` on non-aarch64 targets
- Ouster driver refactored to true zero-copy architecture — SIMD
  `calculate_points_fused_into()` writes directly to frame buffers
- Fused single-pass XYZ calculation with pre-computed azimuth/elevation coefficients
- Native NEON SIMD intrinsics on aarch64 for vectorized point cloud generation
- `target` argument now optional for Robosense (required for Ouster); when provided,
  filters MSOP packets by source IP
- Simplified `lidar_viewer` example (replaced multi-file `lidar_rerun/` directory)
- Updated CI workflows to use stable Rust and explicit feature lists
- Removed nightly-only rustfmt options; reformatted with stable rustfmt
- Updated CycloneDX CLI checksum in SBOM workflow
- Added pcap feature dependencies to NOTICE file

### Fixed
- Robosense frame boundary reset bug: frames no longer accumulate across boundaries
  when packet counter wraps (added `needs_reset` flag)
- Robosense DIFOP temperature overflow in parsing
- Frame buffer overflow warning when push exceeds capacity

### Removed
- Legacy `FrameBuilder` and `buffer.rs` module
- 14 unused fields and 9 legacy methods from Ouster driver
- `.cargo/config.toml` build configuration
- **BREAKING:** Zenoh publication of `{lidar_topic}/depth` and `{lidar_topic}/reflect`
  as `sensor_msgs/Image` (range and reflectivity images). Reflectivity remains on the
  PointCloud2 `reflect` field on `{lidar_topic}/points`.

### Performance
- Zero-copy point cloud processing: computation now dominates (~20%) rather than
  memory copies on imx8mp-frdm
- Pre-allocated `pending_packet_buf` eliminates allocations in main processing loop
- Ouster `FrameReader` permanently owns internal depth/reflect **assembly buffers**
  (not published on Zenoh; no per-frame allocation for Ouster packet parsing)

## [1.4.2] - 2026-01-28

### Changed
- **Binary renamed**: `lidarpub` → `edgefirst-lidarpub` for consistency with EdgeFirst naming convention
- Package name updated to `edgefirst-lidarpub` in Cargo.toml

## [1.4.1] - 2026-01-28

### Added
- TESTING.md documentation with CI overview and manual hardware testing procedures

### Changed
- Migrated CDR serialization to use `edgefirst_schemas::serde_cdr` API instead of direct `cdr` crate usage
- Updated edgefirst-schemas to 1.5.2
- Removed direct `cdr` dependency (now transitive through edgefirst-schemas)
- Updated build.yml to use native GitHub runners (ubuntu-22.04, ubuntu-22.04-arm) instead of cross-compilation
- Simplified test.yml with separated format/clippy jobs and streamlined coverage collection
- Updated release.yml to use lewagon/wait-on-check-action for cleaner build/release separation

## [1.4.0] - 2025-11-25

### Added
- Complete GitHub Actions CI/CD workflow suite
  - Build workflow for x86_64 and aarch64 targets
  - Test and coverage workflow with SonarCloud integration
  - SBOM generation and license compliance validation
  - Release workflow with automated GitHub releases
- Comprehensive ARCHITECTURE.md with Mermaid diagrams
- GitHub issue templates (bug reports, feature requests, questions)
- Pull request template with checklist
- SBOM generation scripts (CycloneDX format)
- License policy validation (check_license_policy.py)
- NOTICE file validation (validate_notice.py)

### Changed
- **BREAKING:** Static version handling (1.4.0) - removed dynamic versioning from build scripts
- Migrated from Bitbucket to GitHub (EdgeFirstAI organization)
- Updated repository URL: https://github.com/EdgeFirstAI/lidarpub
- Moved Rerun visualization from binary to example (`examples/lidar_rerun/`)
- Architecture documentation now references functions instead of line numbers
- Fixed all clippy warnings (while_let_loop, len_zero)
- Updated AGENTS.md with project-specific guidelines (868 lines)
- Enhanced documentation for SPS v2.0 compliance

### Fixed
- Cluster test assertions now algorithm-agnostic
- Code formatting (cargo +nightly fmt)
- Removed all unverified hardware claims from documentation

### Removed
- Bitbucket Pipelines configuration (replaced with GitHub Actions)
- Dynamic version extraction from git tags in build process

## [1.3.1] - 2025-11-12

### Changed
- Updated Rust edition to 2024
- Updated all dependencies to latest compatible versions
- Fixed Rerun API usage for latest version

### Fixed
- Adjusted cluster ID to use uint16 format (EDGEAI-729)

## [1.3.0] - 2024-XX-XX

### Added
- Point cloud clustering support (DBSCAN algorithm)
- Optional clustering with `--cluster` CLI flag
- Cluster distance threshold configuration
- Published `/lidar/clusters` topic for clustered point clouds

### Changed
- Updated cluster topic name to `/lidar/clusters` (EDGEAI-574)
- Improved timestamp error handling
- Updated Bitbucket Pipelines configuration

### Fixed
- Timestamp functions now return proper `ouster::Error` types
- Fixed timestamp precision on Linux platforms

## [1.2.0] - 2024-XX-XX

### Added
- Initial open source release preparation
- Apache-2.0 license
- CODE_OF_CONDUCT.md (Contributor Covenant v2.1)
- CONTRIBUTING.md for development guidelines
- SECURITY.md for vulnerability reporting
- NOTICE file for third-party attributions

### Changed
- Prepared documentation for public release
- Updated dependencies for security and compatibility

## [1.1.0] - 2024-XX-XX

### Added
- Ouster OS1-64 LiDAR support (firmware 2.5.3)
- RNG15_RFL8_NIR8 packet format parsing
- Zenoh pub/sub messaging integration
- ROS2 CDR message serialization
- Published topics:
  - `/lidar/points` (sensor_msgs/PointCloud2)
  - `/lidar/depth` (sensor_msgs/Image, mono16)
  - `/lidar/reflect` (sensor_msgs/Image, mono8)
  - `rt/tf_static` (geometry_msgs/TransformStamped)
- SIMD-accelerated 3D point transformations
- Tracy profiler integration
- Optional Rerun 3D visualization
- Configurable lidar modes (512x10, 1024x10, 2048x10)
- Configurable timestamp modes

### Performance
- <10ms frame processing on edge platforms
- ~2ms clustering latency

## [1.0.0] - 2024-XX-XX

### Added
- Initial internal release
- Core Ouster LiDAR protocol implementation
- Basic Zenoh publishing pipeline
- Command-line configuration interface

---

## Version History Notes

- **1.3.x** - Open source preparation, clustering support, dependency updates
- **1.2.x** - Documentation and license preparation
- **1.1.x** - Feature-complete internal release
- **1.0.x** - Initial implementation

---

**Maintained by:** Au-Zone Technologies  
**Contact:** support@au-zone.com  
**Documentation:** https://doc.edgefirst.ai/perception/lidar
