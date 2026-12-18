// This module requires std.

//! The contents of a ROS camera calibration file.
//!
//! Reading and writing the file is in `ros_yaml`.

use nalgebra::RealField;

use crate::RosOpenCvIntrinsics;

/// Region of interest, as in the ROS message
/// [`sensor_msgs/RegionOfInterest`](https://docs.ros.org/en/rolling/p/sensor_msgs/msg/RegionOfInterest.html).
///
/// In ROS, a region of interest with all fields zero means the full
/// resolution.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RosRegionOfInterest {
    /// Leftmost pixel of the region of interest.
    pub x_offset: u32,
    /// Topmost pixel of the region of interest.
    pub y_offset: u32,
    /// Height of the region of interest.
    pub height: u32,
    /// Width of the region of interest.
    pub width: u32,
    /// Whether a rectified image should be computed for this region of
    /// interest, rather than for the full image.
    pub do_rectify: bool,
}

/// A struct with `RosOpenCvIntrinsics`, camera name and image sensor dimensions.
///
/// This holds everything in a ROS camera calibration file. Read and write
/// such files with [`from_ros_yaml`](fn.from_ros_yaml.html) and
/// [`to_ros_yaml`](fn.to_ros_yaml.html) (`ros-yaml` feature), or create this
/// struct with [`NamedIntrinsicParameters::new()`] and then set the optional
/// fields.
///
/// To extract a [`RosOpenCvIntrinsics`]
/// structure from this struct, use the
/// [`intrinsics`](NamedIntrinsicParameters::intrinsics)
/// field.
///
/// As in ROS, the intrinsic parameters describe the full-resolution sensor.
/// If [`binning_x`](Self::binning_x), [`binning_y`](Self::binning_y) or
/// [`roi`](Self::roi) say that images are binned or cropped, pixel
/// coordinates in those images must be adjusted accordingly; this crate does
/// not do that for you.
///
/// This struct is `#[non_exhaustive]` so that fields can be added without a
/// breaking change.
///
/// See the [module-level documentation for more information](crate).
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct NamedIntrinsicParameters<R: RealField> {
    /// Name of the camera, if known.
    pub name: Option<String>,
    /// The width of the image sensor (in pixels).
    pub width: usize,
    /// The height of the image sensor (in pixels).
    pub height: usize,
    /// The intrinsic parameters.
    pub intrinsics: RosOpenCvIntrinsics<R>,
    /// Horizontal binning, if known. In ROS, both 0 and 1 mean no binning.
    pub binning_x: Option<u32>,
    /// Vertical binning, if known. In ROS, both 0 and 1 mean no binning.
    pub binning_y: Option<u32>,
    /// Region of interest, if known.
    pub roi: Option<RosRegionOfInterest>,
}

impl<R: RealField> NamedIntrinsicParameters<R> {
    /// Create from the sensor dimensions and intrinsic parameters, with no
    /// name, binning or region of interest. Set those fields afterwards if
    /// needed.
    pub fn new(width: usize, height: usize, intrinsics: RosOpenCvIntrinsics<R>) -> Self {
        Self {
            name: None,
            width,
            height,
            intrinsics,
            binning_x: None,
            binning_y: None,
            roi: None,
        }
    }
}
