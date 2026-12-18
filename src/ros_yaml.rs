//! Reading and writing ROS camera calibration files.
//!
//! The types here mirror the file layout and are private: the public form of
//! a calibration file is [`NamedIntrinsicParameters`], and the only ways in
//! and out are [`from_ros_yaml`] and [`to_ros_yaml`], so that every file is
//! validated on reading and written the same way.

use std::io::Read;

use nalgebra::{
    DefaultAllocator, DimName, Matrix3, OMatrix, RealField, SMatrix, allocator::Allocator,
};
use serde::{Deserialize, Serialize};

use crate::{
    Distortion, DistortionModel, Error, NamedIntrinsicParameters, Result, RosOpenCvIntrinsics,
    RosRegionOfInterest, UNKNOWN_CAMERA_NAME, UnknownDistortionModel, YamlError,
};

/// The YAML layout written by ROS 1 and ROS 2, both by `writeCalibrationYml`
/// in `camera_calibration_parsers` (used by `camera_info_manager`) and by the
/// `camera_calibration` calibrator. The fields mirror the ROS message
/// `sensor_msgs/CameraInfo`.
///
/// The layout has no version number; it has grown by adding keys, which ROS
/// readers treat as optional. The optional keys are `Option`s here, `None`
/// when absent, and are not written when `None`. Unknown keys are an error,
/// so that a file written in a newer format is rejected rather than silently
/// misread.
#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct RosCameraInfo<R: RealField> {
    image_width: usize,
    image_height: usize,
    /// ROS writers always write it; ROS readers use "unknown" when absent.
    #[serde(default = "unknown_camera_name")]
    camera_name: String,
    camera_matrix: RosMatrix<R>,
    /// ROS assumes `plumb_bob` when absent.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    distortion_model: Option<String>,
    distortion_coefficients: RosMatrix<R>,
    rectification_matrix: RosMatrix<R>,
    projection_matrix: RosMatrix<R>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    binning_x: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    binning_y: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    roi: Option<RosRoi>,
}

/// A matrix as ROS writes it, with its data in row-major order.
#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields, bound(serialize = "R: Serialize"))]
struct RosMatrix<R: RealField> {
    rows: usize,
    cols: usize,
    /// Written in flow style (`[a, b, c]`), as ROS writes it.
    #[serde(serialize_with = "flow_seq")]
    data: Vec<R>,
}

fn unknown_camera_name() -> String {
    UNKNOWN_CAMERA_NAME.to_string()
}

fn flow_seq<S: serde::Serializer, R: Serialize>(
    data: &[R],
    serializer: S,
) -> std::result::Result<S::Ok, S::Error> {
    serde_saphyr::FlowSeq(data).serialize(serializer)
}

/// The layout of [`RosRegionOfInterest`].
#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct RosRoi {
    x_offset: u32,
    y_offset: u32,
    height: u32,
    width: u32,
    do_rectify: bool,
}

impl From<RosRegionOfInterest> for RosRoi {
    fn from(r: RosRegionOfInterest) -> Self {
        Self {
            x_offset: r.x_offset,
            y_offset: r.y_offset,
            height: r.height,
            width: r.width,
            do_rectify: r.do_rectify,
        }
    }
}

impl From<RosRoi> for RosRegionOfInterest {
    fn from(r: RosRoi) -> Self {
        Self {
            x_offset: r.x_offset,
            y_offset: r.y_offset,
            height: r.height,
            width: r.width,
            do_rectify: r.do_rectify,
        }
    }
}

impl<R: RealField> RosMatrix<R> {
    fn from_nalgebra<const ROWS: usize, const COLS: usize>(m: &SMatrix<R, ROWS, COLS>) -> Self {
        // nalgebra is column major and ROS is row major.
        Self {
            rows: ROWS,
            cols: COLS,
            data: m.transpose().as_slice().to_vec(),
        }
    }

    fn to_nalgebra<D1, D2>(&self) -> Result<OMatrix<R, D1, D2>>
    where
        D1: DimName,
        D2: DimName,
        DefaultAllocator: Allocator<D1, D2>,
    {
        if self.rows != D1::dim()
            || self.cols != D2::dim()
            || self.data.len() != self.rows * self.cols
        {
            return Err(Error::BadMatrixSize);
        }
        Ok(OMatrix::from_row_slice_generic(
            D1::name(),
            D2::name(),
            &self.data,
        ))
    }
}

impl<R: RealField> From<&NamedIntrinsicParameters<R>> for RosCameraInfo<R> {
    fn from(named: &NamedIntrinsicParameters<R>) -> Self {
        let d = named.intrinsics.distortion();
        let coefficients = d.coefficients();
        Self {
            image_width: named.width,
            image_height: named.height,
            camera_name: named.name.clone(),
            camera_matrix: RosMatrix::from_nalgebra(named.intrinsics.k()),
            distortion_model: Some(d.model().ros_name().to_string()),
            distortion_coefficients: RosMatrix {
                rows: 1,
                cols: coefficients.len(),
                data: coefficients.to_vec(),
            },
            rectification_matrix: RosMatrix::from_nalgebra(named.intrinsics.rect()),
            projection_matrix: RosMatrix::from_nalgebra(named.intrinsics.p()),
            binning_x: named.binning_x,
            binning_y: named.binning_y,
            roi: named.roi.map(RosRoi::from),
        }
    }
}

impl<R: RealField> TryFrom<RosCameraInfo<R>> for NamedIntrinsicParameters<R> {
    type Error = Error;
    fn try_from(info: RosCameraInfo<R>) -> Result<Self> {
        let p = info.projection_matrix.to_nalgebra()?;
        let k: SMatrix<R, 3, 3> = info.camera_matrix.to_nalgebra()?;
        // As in ROS, a missing distortion model means plumb bob.
        let model = match info.distortion_model {
            None => DistortionModel::PlumbBob,
            Some(name) => DistortionModel::from_ros_name(&name)
                .ok_or_else(|| Error::UnknownDistortionModel(UnknownDistortionModel::new(name)))?,
        };
        let d = &info.distortion_coefficients;
        if d.rows != 1 || d.cols != d.data.len() {
            return Err(Error::BadMatrixSize);
        }
        let distortion = Distortion::new(model, &d.data)?;
        let rect: Matrix3<R> = info.rectification_matrix.to_nalgebra()?;
        let intrinsics = RosOpenCvIntrinsics::from_components(p, k, distortion, rect)?;
        let mut named = NamedIntrinsicParameters::new(
            info.camera_name,
            info.image_width,
            info.image_height,
            intrinsics,
        );
        named.binning_x = info.binning_x;
        named.binning_y = info.binning_y;
        named.roi = info.roi.map(RosRegionOfInterest::from);
        Ok(named)
    }
}

/// Read a camera calibration file in the YAML format of ROS.
///
/// This reads the files written by ROS 1 and ROS 2, both by
/// `writeCalibrationYml` in `camera_calibration_parsers` (used by
/// `camera_info_manager`, e.g. `~/.ros/camera_info/camera_name.yaml`) and by
/// the `camera_calibration` calibrator. The keys are those of the ROS message
/// [`sensor_msgs/CameraInfo`](https://docs.ros.org/en/rolling/p/sensor_msgs/msg/CameraInfo.html).
/// The optional keys (`camera_name`, `distortion_model`, `binning_x`,
/// `binning_y` and `roi`) may be absent; as in ROS, a missing `camera_name`
/// reads as [`UNKNOWN_CAMERA_NAME`] and a missing `distortion_model` means
/// `plumb_bob`.
///
/// Every file is checked: matrix sizes, the distortion model and its number
/// of coefficients, and an invertible rectification matrix. Unknown keys are
/// an error, so that a file in a newer format is rejected rather than
/// silently misread.
///
/// See the [module-level documentation for more information](crate),
/// including an example of use.
pub fn from_ros_yaml<R, Rd>(reader: Rd) -> Result<NamedIntrinsicParameters<R>>
where
    R: RealField + serde::de::DeserializeOwned,
    Rd: Read,
{
    let info: RosCameraInfo<R> = serde_saphyr::from_reader(reader).map_err(|e| {
        Error::YamlParseError(YamlError::new(e.render_with_options(
            serde_saphyr::render_options! {
                snippets: serde_saphyr::SnippetMode::Off,
            },
        )))
    })?;
    info.try_into()
}

/// Write a camera calibration file in the YAML format of ROS.
///
/// The file has the layout ROS writes, which [`from_ros_yaml`] and ROS
/// itself read. Optional fields that are `None` are left out. Strings that a
/// YAML 1.1 reader (such as PyYAML, used by ROS's Python tools) would take
/// for another type, e.g. a camera named `on` or `2023-01-13`, are quoted.
pub fn to_ros_yaml<R, W>(mut writer: W, named: &NamedIntrinsicParameters<R>) -> Result<()>
where
    R: RealField + Serialize,
    W: std::io::Write,
{
    serde_saphyr::to_io_writer(&mut writer, &RosCameraInfo::from(named))
        .map_err(|e| Error::YamlWriteError(YamlError::new(e.to_string())))
}
