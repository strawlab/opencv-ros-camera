// This module requires std.

#[cfg(feature = "serde-serialize")]
use std::io::Read;

use na::{
    allocator::Allocator,
    core::{Matrix3, OMatrix, SMatrix, dimension::DimMin},
};

use na::{DefaultAllocator, DimName, RealField};
use nalgebra as na;

#[cfg(feature = "serde-serialize")]
use crate::YamlError;
use crate::{
    Distortion, DistortionModel, Error, Result, RosOpenCvIntrinsics, UnknownDistortionModel,
};

#[cfg(feature = "serde-serialize")]
use serde::{Deserialize, Serialize};

/// Camera calibration info as saved by ROS.
///
/// This is a low-level structure only intended for interoperation with ROS. To
/// convert to a more Rust-friendly type, use
/// [`NamedIntrinsicParameters::try_from()`].
/// To create an instance of this structure from a
/// [`NamedIntrinsicParameters`] struct, use [`RosCameraInfo::from()`].
///
/// This structure implements the YAML format written by ROS 1 and ROS 2:
/// both by `writeCalibrationYml` in `camera_calibration_parsers` (used by
/// `camera_info_manager`) and by the `camera_calibration` calibrator. It can
/// be serialized or deserialized with serde. The format has no version
/// number; it has grown by adding keys, which ROS readers treat as optional.
/// The optional keys are `Option`s here, `None` when absent, and are not
/// written when `None`. The fields mirror the ROS message
/// [`sensor_msgs/CameraInfo`](https://docs.ros.org/en/rolling/p/sensor_msgs/msg/CameraInfo.html).
///
/// Unknown keys are an error when deserializing, here and in the nested
/// [`RosMatrix`] and [`RosRegionOfInterest`], so that a file written in a
/// newer format is rejected rather than silently misread. This struct is
/// `#[non_exhaustive]` so that keys ROS adds in future can be supported
/// without a breaking change.
#[cfg_attr(feature = "serde-serialize", derive(Serialize, Deserialize))]
#[cfg_attr(feature = "serde-serialize", serde(deny_unknown_fields))]
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct RosCameraInfo<R: RealField> {
    /// The width of the image sensor (in pixels).
    pub image_width: usize,
    /// The height of the image sensor (in pixels).
    pub image_height: usize,
    /// The name of the camera, or `None` if the file does not give one.
    #[cfg_attr(
        feature = "serde-serialize",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub camera_name: Option<String>,
    /// The camera matrix `k`.
    pub camera_matrix: RosMatrix<R>,
    /// The name of the distortion model, or `None` if the file does not give
    /// one, in which case ROS assumes `plumb_bob`. The supported models are
    /// listed in [`DistortionModel`].
    #[cfg_attr(
        feature = "serde-serialize",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub distortion_model: Option<String>,
    /// The coefficients of the distortion parameters.
    pub distortion_coefficients: RosMatrix<R>,
    /// The stereo rectification matrix.
    pub rectification_matrix: RosMatrix<R>,
    /// The projection matrix `p`.
    pub projection_matrix: RosMatrix<R>,
    /// Horizontal binning, if given. In ROS, both 0 and 1 mean no binning.
    #[cfg_attr(
        feature = "serde-serialize",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub binning_x: Option<u32>,
    /// Vertical binning, if given. In ROS, both 0 and 1 mean no binning.
    #[cfg_attr(
        feature = "serde-serialize",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub binning_y: Option<u32>,
    /// Region of interest, if given.
    #[cfg_attr(
        feature = "serde-serialize",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub roi: Option<RosRegionOfInterest>,
}

/// Region of interest, as in the ROS message
/// [`sensor_msgs/RegionOfInterest`](https://docs.ros.org/en/rolling/p/sensor_msgs/msg/RegionOfInterest.html).
///
/// In ROS, a region of interest with all fields zero means the full
/// resolution.
#[cfg_attr(feature = "serde-serialize", derive(Serialize, Deserialize))]
#[cfg_attr(feature = "serde-serialize", serde(deny_unknown_fields))]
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

impl<R: RealField> From<NamedIntrinsicParameters<R>> for RosCameraInfo<R> {
    fn from(orig: NamedIntrinsicParameters<R>) -> Self {
        let d = &orig.intrinsics.distortion();
        let coefficients = d.coefficients();
        Self {
            image_width: orig.width,
            image_height: orig.height,
            camera_name: orig.name,
            camera_matrix: to_ros(orig.intrinsics.k().clone()),
            distortion_model: Some(d.model().ros_name().to_string()),
            distortion_coefficients: to_ros_matrix(1, coefficients.len(), coefficients),
            rectification_matrix: to_ros(orig.intrinsics.rect().clone()),
            projection_matrix: to_ros(orig.intrinsics.p().clone()),
            binning_x: orig.binning_x,
            binning_y: orig.binning_y,
            roi: orig.roi,
        }
    }
}

/// Matrix saved by ROS.
///
/// This is a low-level structure only intended for interoperation with ROS,
/// specifically as the type of fields within the
/// [`RosCameraInfo`] struct.
#[cfg_attr(feature = "serde-serialize", derive(Serialize, Deserialize))]
#[cfg_attr(
    feature = "serde-serialize",
    serde(deny_unknown_fields, bound(serialize = "R: Serialize"))
)]
#[derive(Debug, Clone, PartialEq)]
pub struct RosMatrix<R: RealField> {
    /// Number of rows in the matrix.
    pub rows: usize,
    /// Number of columns in the matrix.
    pub cols: usize,
    /// The data in the matrix, in row-major order as ROS stores it.
    ///
    /// Written to YAML in flow style (`[a, b, c]`), as ROS writes it.
    #[cfg_attr(feature = "serde-serialize", serde(serialize_with = "flow_seq"))]
    pub data: Vec<R>,
}

#[cfg(feature = "serde-serialize")]
fn flow_seq<S: serde::Serializer, R: Serialize>(
    data: &[R],
    serializer: S,
) -> std::result::Result<S::Ok, S::Error> {
    serde_saphyr::FlowSeq(data).serialize(serializer)
}

fn to_ros<R: RealField, SS: DimName, OS>(arr: na::OMatrix<R, SS, OS>) -> RosMatrix<R>
where
    DefaultAllocator: Allocator<SS, SS>,
    DefaultAllocator: Allocator<SS>,
    DefaultAllocator: Allocator<OS, SS>,
    DefaultAllocator: Allocator<SS, OS>,
    DefaultAllocator: Allocator<OS, OS>,
    DefaultAllocator: Allocator<OS>,
    DefaultAllocator: Allocator<OS>,
    OS: DimName + DimMin<OS, Output = OS>,
{
    // need to transpose the data since na is column major and ros is row major.
    let a2 = arr.transpose();
    RosMatrix {
        rows: arr.nrows(),
        cols: arr.ncols(),
        data: a2.as_slice().to_vec(),
    }
}

#[inline]
pub(crate) fn to_ros_matrix<R: RealField>(rows: usize, cols: usize, data: &[R]) -> RosMatrix<R> {
    RosMatrix {
        rows,
        cols,
        data: Vec::from(data),
    }
}

pub(crate) fn get_nalgebra_matrix<R, D1, D2>(
    ros_matrix: &RosMatrix<R>,
) -> Result<OMatrix<R, D1, D2>>
where
    R: RealField,
    D1: DimName,
    D2: DimName,
    DefaultAllocator: Allocator<D1, D1>,
    DefaultAllocator: Allocator<D1>,
    DefaultAllocator: Allocator<D2, D1>,
    DefaultAllocator: Allocator<D1, D2>,
    DefaultAllocator: Allocator<D2, D2>,
    DefaultAllocator: Allocator<D2>,
{
    if ros_matrix.rows != D1::dim() {
        return Err(Error::BadMatrixSize);
    }
    if ros_matrix.cols != D2::dim() {
        return Err(Error::BadMatrixSize);
    }
    if ros_matrix.data.len() != (ros_matrix.rows * ros_matrix.cols) {
        return Err(Error::BadMatrixSize);
    }
    let data_converted: Vec<R> = ros_matrix
        .data
        .clone()
        .into_iter()
        .map(na::convert)
        .collect();
    Ok(OMatrix::from_row_slice_generic(
        D1::name(),
        D2::name(),
        &data_converted,
    ))
}

/// A struct with `RosOpenCvIntrinsics`, camera name and image sensor dimensions.
///
/// This is primarily used to read YAML files saved by ROS. Create this struct
/// with the [`from_ros_yaml`](fn.from_ros_yaml.html) function, or with
/// [`NamedIntrinsicParameters::new()`] and then set the optional fields.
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

impl<R: RealField> TryFrom<RosCameraInfo<R>> for NamedIntrinsicParameters<R> {
    type Error = Error;
    fn try_from(ros_camera: RosCameraInfo<R>) -> Result<NamedIntrinsicParameters<R>> {
        let intrinsics = {
            let p = get_nalgebra_matrix(&ros_camera.projection_matrix)?;
            let k: SMatrix<R, 3, 3> = get_nalgebra_matrix(&ros_camera.camera_matrix)?;
            // As in ROS, a missing distortion model means plumb bob.
            let model = match ros_camera.distortion_model {
                None => DistortionModel::PlumbBob,
                Some(name) => DistortionModel::from_ros_name(&name).ok_or_else(|| {
                    Error::UnknownDistortionModel(UnknownDistortionModel::new(name))
                })?,
            };
            let d = &ros_camera.distortion_coefficients;
            if d.rows != 1 || d.cols != d.data.len() {
                return Err(Error::BadMatrixSize);
            }
            let distortion = Distortion::new(model, &d.data)?;
            let rect: Matrix3<R> = get_nalgebra_matrix(&ros_camera.rectification_matrix)?;
            RosOpenCvIntrinsics::from_components(p, k, distortion, rect)?
        };
        Ok(NamedIntrinsicParameters {
            name: ros_camera.camera_name,
            width: ros_camera.image_width,
            height: ros_camera.image_height,
            intrinsics,
            binning_x: ros_camera.binning_x,
            binning_y: ros_camera.binning_y,
            roi: ros_camera.roi,
        })
    }
}

#[cfg(feature = "serde-serialize")]
/// Construct NamedIntrinsicParameters from ROS format YAML data.
///
/// This parses the YAML into a [`RosCameraInfo`] and then calls
/// [`NamedIntrinsicParameters::try_from()`].
///
/// See the [module-level documentation for more information](crate),
/// including an example of use.
pub fn from_ros_yaml<R, Rd>(reader: Rd) -> Result<NamedIntrinsicParameters<R>>
where
    R: RealField + serde::de::DeserializeOwned,
    Rd: Read,
{
    let ros_camera: RosCameraInfo<R> = serde_saphyr::from_reader(reader).map_err(|e| {
        Error::YamlParseError(YamlError::new(e.render_with_options(
            serde_saphyr::render_options! {
                snippets: serde_saphyr::SnippetMode::Off,
            },
        )))
    })?;
    ros_camera.try_into()
}

#[cfg(feature = "serde-serialize")]
/// Write NamedIntrinsicParameters as ROS format YAML.
///
/// This converts to a [`RosCameraInfo`] and writes it in the layout ROS uses,
/// which [`from_ros_yaml`] and ROS itself can read. Optional fields that are
/// `None` are left out.
pub fn to_ros_yaml<R, W>(mut writer: W, named: &NamedIntrinsicParameters<R>) -> Result<()>
where
    R: RealField + Serialize,
    W: std::io::Write,
{
    let ros_camera = RosCameraInfo::from(named.clone());
    serde_saphyr::to_io_writer(&mut writer, &ros_camera)
        .map_err(|e| Error::YamlWriteError(YamlError::new(e.to_string())))
}
