# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [0.18.0](https://github.com/strawlab/opencv-ros-camera/compare/0.17.0...0.18.0) - 2026-12-18

### Added
- [**breaking**] add no_std serde support via a new `serde` feature
- [**breaking**] support the full ROS camera calibration YAML format
- write ROS calibration YAML with to_ros_yaml()
- [**breaking**] make Distortion model-aware and add the rational polynomial model
- document, own and pin the serde representation
- [**breaking**] add TermCriteria::MaxIterOrEps and make TermCriteria non-exhaustive
- add Distortion::plumb_bob and deprecate from_opencv_vec
- [**breaking**] rename the serde-serialize feature to ros-yaml
- add has_zero_skew() and deprecate is_opencv_compatible()
- [**breaking**] make from_params skew-free; add UndistortedPixels::new
- [**breaking**] make the ROS file layout private

### Changed
- [**breaking**] use serde-saphyr instead of deprecated serde_yaml
- move to edition 2024 and current best practices
- [**breaking**] make the matrices of RosOpenCvIntrinsics private
- [**breaking**] rename Error::InvalidInput to Error::NonInvertibleRect

### Documentation
- show required cargo features on docs.rs
- fix typos, grammar and a wrong statement
- recommend zero skew and explain how skew is handled

### Fixed
- clearer errors when deserializing RosOpenCvIntrinsics fails
- [**breaking**] reject unknown keys in ROS calibration YAML
- make undistort_ext() with TermCriteria::Eps terminate
- project to distorted pixels without a round trip through pixels
- keep NamedIntrinsicParameters::name a String

### build
- [**breaking**] bump MSRV to 1.90

## [0.17.0](https://github.com/strawlab/opencv-ros-camera/compare/0.16.0...0.17.0) - 2026-08-07

### Added
- *(deps)* [**breaking**] update nalgebra to 0.35

## [0.16.0] - 2025-08-01

[0.16.0]: https://github.com/strawlab/opencv-ros-camera/releases/tag/0.16.0
