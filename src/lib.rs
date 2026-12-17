#![doc = include_str!("../README.md")]
#![cfg_attr(docsrs, feature(doc_cfg))]
#![cfg_attr(not(feature = "std"), no_std)]

#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};

use nalgebra::{
    DefaultAllocator, Dim, Matrix3, OMatrix, RealField, SMatrix, SVector, U1, U2, U3, Vector2,
    Vector3, Vector5,
    allocator::Allocator,
    base::storage::{Owned, Storage},
    convert, one, zero,
};

use cam_geom::{
    Bundle, IntrinsicParameters, Pixels, Points, RayBundle, coordinate_system::CameraFrame,
    ray_bundle_types::SharedOriginRayBundle,
};

#[cfg(feature = "std")]
mod ros_file_support;
#[cfg(feature = "std")]
pub use ros_file_support::{
    NamedIntrinsicParameters, RosCameraInfo, RosMatrix, RosRegionOfInterest,
};

#[cfg(feature = "serde-serialize")]
pub use ros_file_support::{from_ros_yaml, to_ros_yaml};

/// Possible errors.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum Error {
    #[error("invalid input")]
    /// invalid input
    InvalidInput,
    #[error("error parsing YAML: {0}")]
    /// error parsing YAML
    ///
    /// See [`YamlError`] for details of what went wrong.
    YamlParseError(YamlError),
    #[error("error writing YAML: {0}")]
    /// error writing YAML
    ///
    /// See [`YamlError`] for details of what went wrong.
    YamlWriteError(YamlError),
    #[error("unknown distortion model {0}")]
    /// unknown distortion model
    ///
    /// See [`UnknownDistortionModel`] for the model's name.
    UnknownDistortionModel(UnknownDistortionModel),
    #[error("bad matrix size")]
    /// bad matrix size
    BadMatrixSize,
}

/// Details of a YAML failure, carried by [`Error::YamlParseError`] and
/// [`Error::YamlWriteError`].
///
/// This type does not expose the YAML library used internally, so that the
/// library can be changed without breaking the public API. It is only
/// constructed by `from_ros_yaml()` and `to_ros_yaml()`, which require the
/// `serde-serialize` feature.
#[derive(Debug)]
#[non_exhaustive]
pub struct YamlError {
    #[cfg(feature = "serde-serialize")]
    msg: String,
}

impl YamlError {
    #[cfg(feature = "serde-serialize")]
    pub(crate) fn new(msg: String) -> Self {
        Self { msg }
    }

    /// A human-readable, single-line description of what went wrong,
    /// including the location in the input where available.
    ///
    /// Requires the `serde-serialize` feature.
    #[cfg(feature = "serde-serialize")]
    pub fn message(&self) -> &str {
        &self.msg
    }
}

impl core::fmt::Display for YamlError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        #[cfg(feature = "serde-serialize")]
        {
            f.write_str(&self.msg)
        }
        #[cfg(not(feature = "serde-serialize"))]
        {
            // Never constructed without the `serde-serialize` feature.
            let _ = f;
            Ok(())
        }
    }
}

/// The name of a distortion model this crate does not support, carried by
/// [`Error::UnknownDistortionModel`].
///
/// Only constructed when converting a `RosCameraInfo`, which requires the
/// `std` feature.
#[derive(Debug)]
#[non_exhaustive]
pub struct UnknownDistortionModel {
    #[cfg(feature = "std")]
    name: String,
}

impl UnknownDistortionModel {
    #[cfg(feature = "std")]
    pub(crate) fn new(name: String) -> Self {
        Self { name }
    }

    /// The name of the distortion model, e.g. `equidistant`.
    ///
    /// Requires the `std` feature.
    #[cfg(feature = "std")]
    pub fn name(&self) -> &str {
        &self.name
    }
}

impl core::fmt::Display for UnknownDistortionModel {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        #[cfg(feature = "std")]
        {
            write!(f, "`{}`", self.name)
        }
        #[cfg(not(feature = "std"))]
        {
            // Never constructed without the `std` feature.
            let _ = f;
            Ok(())
        }
    }
}

/// Result type for this crate.
pub type Result<T> = core::result::Result<T, Error>;

/// A perspective camera model with distortion compatible with OpenCV and ROS.
///
/// This camera model is compatible with OpenCV and ROS, including stereo
/// rectification and the plumb bob (Brown-Conrady) and rational polynomial
/// [distortion](https://en.wikipedia.org/wiki/Distortion_(optics)) models
/// (see [`DistortionModel`]). To load
/// from a ROS YAML file, see the [`from_ros_yaml`](fn.from_ros_yaml.html)
/// function.
///
/// See [this page](http://wiki.ros.org/image_pipeline/CameraInfo) for an
/// expanded definition of the parameters.
///
/// To convert from a
/// [`NamedIntrinsicParameters`](struct.NamedIntrinsicParameters.html) struct,
/// use its
/// [`intrinsics`](struct.NamedIntrinsicParameters.html#structfield.intrinsics)
/// field.
///
/// See the [module-level documentation for more information](crate).
#[derive(Clone, PartialEq)]
pub struct RosOpenCvIntrinsics<R: RealField> {
    /// If these intrinsics have zero skew, they are "OpenCV compatible" and this is `true`.
    pub is_opencv_compatible: bool,
    /// The intrinsic parameter matrix `P`.
    pub p: SMatrix<R, 3, 4>,
    /// The intrinsic parameter matrix `K`. Scaled from `P`.
    pub k: SMatrix<R, 3, 3>,
    /// The non-linear distortion parameters `D` specifying image warping.
    pub distortion: Distortion<R>,
    /// The stereo rectification matrix.
    pub rect: SMatrix<R, 3, 3>,
    cache: Cache<R>,
}

impl<R: RealField> core::fmt::Debug for RosOpenCvIntrinsics<R> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("RosOpenCvIntrinsics")
            .field("p", &self.p)
            .field("distortion", &self.distortion)
            .field("rect", &self.rect)
            .finish()
    }
}

impl<R: RealField> From<cam_geom::IntrinsicParametersPerspective<R>> for RosOpenCvIntrinsics<R> {
    fn from(orig: cam_geom::IntrinsicParametersPerspective<R>) -> Self {
        Self::from_params(orig.fx(), orig.skew(), orig.fy(), orig.cx(), orig.cy())
    }
}

#[derive(Debug, Clone, PartialEq)]
struct Cache<R: RealField> {
    pnorm: SMatrix<R, 3, 4>,
    rect_t: Matrix3<R>,
    rti: Matrix3<R>,
}

/// Undistorted 2D pixel locations.
///
/// See [the wikipedia page on
/// distortion](https://en.wikipedia.org/wiki/Distortion_(optics)) for a
/// discussion. This type represents pixel coordinates which have been
/// undistorted.
///
/// This is a newtype wrapping an `nalgebra::Matrix`.
pub struct UndistortedPixels<R: RealField, NPTS: Dim, STORAGE> {
    /// The undistorted pixel coordinates.
    pub data: nalgebra::Matrix<R, NPTS, U2, STORAGE>,
}

impl<R: RealField> RosOpenCvIntrinsics<R> {
    /// Construct intrinsics from raw components.
    ///
    /// Returns `Err(Error::InvalidInput)` if `rect` cannot be inverted.
    pub fn from_components(
        p: SMatrix<R, 3, 4>,
        k: SMatrix<R, 3, 3>,
        distortion: Distortion<R>,
        rect: SMatrix<R, 3, 3>,
    ) -> Result<Self> {
        let is_opencv_compatible = p[(0, 1)] == zero();
        let pnorm = p.clone() / p[(2, 2)].clone();
        let rect_t = rect.transpose();
        let mut rti = Matrix3::<R>::identity();
        if !nalgebra::linalg::try_invert_to(rect_t.clone(), &mut rti) {
            return Err(Error::InvalidInput);
        }

        let cache = Cache { pnorm, rect_t, rti };
        Ok(Self {
            is_opencv_compatible,
            p,
            k,
            distortion,
            rect,
            cache,
        })
    }

    /// Construct intrinsics from individual parameters with no distortion.
    ///
    /// `fx` and `fy` are the horizontal and vertical focal lengths. `skew` is
    /// the pixel skew (typically near zero). `cx` and `cy` are the center of the
    /// optical axis in pixel coordinates.
    #[inline]
    pub fn from_params(fx: R, skew: R, fy: R, cx: R, cy: R) -> Self {
        Self::from_params_with_distortion(fx, skew, fy, cx, cy, Distortion::zero())
    }

    /// Construct intrinsics from individual parameters.
    ///
    /// `fx` and `fy` are the horizontal and vertical focal lengths. `skew` is
    /// the pixel skew (typically near zero). `cx` and `cy` are the center of the
    /// optical axis in pixel coordinates. `distortion` is a vector of the
    /// distortion terms.
    pub fn from_params_with_distortion(
        fx: R,
        skew: R,
        fy: R,
        cx: R,
        cy: R,
        distortion: Distortion<R>,
    ) -> Self {
        let zero: R = zero();
        let one: R = one();
        let p = SMatrix::<R, 3, 4>::new(
            fx.clone(),
            skew.clone(),
            cx.clone(),
            zero.clone(),
            zero.clone(),
            fy.clone(),
            cy.clone(),
            zero.clone(),
            zero.clone(),
            zero.clone(),
            one.clone(),
            zero.clone(),
        );
        let k =
            SMatrix::<R, 3, 3>::new(fx, skew, cx, zero.clone(), fy, cy, zero.clone(), zero, one);
        let rect = Matrix3::<R>::identity();
        // Since rect can be inverted, this will not fail and we can unwrap.
        Self::from_components(p, k, distortion, rect).unwrap()
    }

    /// Convert undistorted pixel coordinates to distorted pixel coordinates.
    ///
    /// This takes coordinates from, e.g., a linear camera model and warps them
    /// into their distorted counterparts. This distortion thus models the
    /// action of a real lens.
    #[expect(
        clippy::many_single_char_names,
        reason = "variable names follow the OpenCV distortion equations"
    )]
    pub fn distort<NPTS, IN>(
        &self,
        undistorted: &UndistortedPixels<R, NPTS, IN>,
    ) -> Pixels<R, NPTS, Owned<R, NPTS, U2>>
    where
        NPTS: Dim,
        IN: nalgebra::base::storage::Storage<R, NPTS, U2>,
        DefaultAllocator: Allocator<NPTS, U2>,
    {
        let mut result = Pixels::new(OMatrix::zeros_generic(
            NPTS::from_usize(undistorted.data.nrows()),
            U2::from_usize(2),
        ));

        let p = &self.p;
        let fx = p[(0, 0)].clone();
        let cx = p[(0, 2)].clone();
        let tx = p[(0, 3)].clone();
        let fy = p[(1, 1)].clone();
        let cy = p[(1, 2)].clone();
        let ty = p[(1, 3)].clone();

        let one: R = one();
        let two: R = convert(2.0);

        let d = &self.distortion;
        let [k1, k2, k3, k4, k5, k6] = d.radial_terms();
        let p1 = d.tangential1();
        let p2 = d.tangential2();

        let k = &self.k;
        let kfx = k[(0, 0)].clone();
        let kcx = k[(0, 2)].clone();
        let kfy = k[(1, 1)].clone();
        let kcy = k[(1, 2)].clone();

        for i in 0..undistorted.data.nrows() {
            let x = (undistorted.data[(i, 0)].clone() - cx.clone() - tx.clone()) / fx.clone();
            let y = (undistorted.data[(i, 1)].clone() - cy.clone() - ty.clone()) / fy.clone();

            let xy1 = Vector3::new(x.clone(), y.clone(), one.clone());
            let xyw = self.cache.rect_t.clone() * xy1;
            let xp = xyw[0].clone() / xyw[2].clone();
            let yp = xyw[1].clone() / xyw[2].clone();

            let r2 = xp.clone() * xp.clone() + yp.clone() * yp.clone();
            let r4 = r2.clone() * r2.clone();
            let r6 = r4.clone() * r2.clone();
            let a1 = two.clone() * xp.clone() * yp.clone();

            // For the plumb bob model k4 = k5 = k6 = 0, so the denominator is
            // exactly 1.
            let barrel = (one.clone()
                + k1.clone() * r2.clone()
                + k2.clone() * r4.clone()
                + k3.clone() * r6.clone())
                / (one.clone()
                    + k4.clone() * r2.clone()
                    + k5.clone() * r4.clone()
                    + k6.clone() * r6.clone());
            let xpp = xp.clone() * barrel.clone()
                + p1.clone() * a1.clone()
                + p2.clone() * (r2.clone() + two.clone() * (xp.clone() * xp.clone()));
            let ypp = yp.clone() * barrel.clone()
                + p1.clone() * (r2.clone() + two.clone() * (yp.clone() * yp.clone()))
                + p2.clone() * a1.clone();

            let u = xpp.clone() * kfx.clone() + kcx.clone();
            let v = ypp.clone() * kfy.clone() + kcy.clone();

            result.data[(i, 0)] = u;
            result.data[(i, 1)] = v;
        }
        result
    }

    /// Convert distorted pixel coordinates to undistorted pixel coordinates.
    ///
    /// This takes distorted coordinates, e.g. detections in a real camera
    /// image, and undoes the effect of the distortion model. This
    /// "undistortion" thus converts coordinates from a real lens into
    /// coordinates that can be used with a linear camera model.
    ///
    /// This method calls [undistort_ext](Self::undistort_ext) using the default
    /// termination criteria.
    pub fn undistort<NPTS, IN>(
        &self,
        distorted: &Pixels<R, NPTS, IN>,
    ) -> UndistortedPixels<R, NPTS, Owned<R, NPTS, U2>>
    where
        NPTS: Dim,
        IN: nalgebra::base::storage::Storage<R, NPTS, U2>,
        DefaultAllocator: Allocator<NPTS, U2>,
    {
        self.undistort_ext(distorted, None)
    }

    /// Convert distorted pixel coordinates to undistorted pixel coordinates.
    ///
    /// This takes distorted coordinates, e.g. detections in a real camera
    /// image, and undoes the effect of the distortion model. This
    /// "undistortion" thus converts coordinates from a real lens into
    /// coordinates that can be used with a linear camera model.
    ///
    /// If the termination criteria are not specified, the default of five
    /// iterations is used.
    #[expect(
        clippy::many_single_char_names,
        reason = "variable names follow the OpenCV distortion equations"
    )]
    pub fn undistort_ext<NPTS, IN>(
        &self,
        distorted: &Pixels<R, NPTS, IN>,
        criteria: impl Into<Option<TermCriteria>>,
    ) -> UndistortedPixels<R, NPTS, Owned<R, NPTS, U2>>
    where
        NPTS: Dim,
        IN: nalgebra::base::storage::Storage<R, NPTS, U2>,
        DefaultAllocator: Allocator<NPTS, U2>,
    {
        let criteria = criteria.into().unwrap_or(TermCriteria::MaxIter(5));
        let mut result = UndistortedPixels {
            data: OMatrix::zeros_generic(
                NPTS::from_usize(distorted.data.nrows()),
                U2::from_usize(2),
            ),
        };

        let k = &self.k;
        let fx = k[(0, 0)].clone();
        let cx = k[(0, 2)].clone();
        let fy = k[(1, 1)].clone();
        let cy = k[(1, 2)].clone();

        let p = &self.p;
        let fxp = p[(0, 0)].clone();
        let cxp = p[(0, 2)].clone();
        let fyp = p[(1, 1)].clone();
        let cyp = p[(1, 2)].clone();

        let d = &self.distortion;
        let [k1, k2, k3, k4, k5, k6] = d.radial_terms();

        let t1 = d.tangential1();
        let t2 = d.tangential2();

        let one: R = one();
        let two: R = convert(2.0);

        for i in 0..distorted.data.nrows() {
            // Apply intrinsic parameters to get normalized, distorted coordinates
            let xd = (distorted.data[(i, 0)].clone() - cx.clone()) / fx.clone();
            let yd = (distorted.data[(i, 1)].clone() - cy.clone()) / fy.clone();

            let mut x = xd.clone();
            let mut y = yd.clone();
            let mut count = 0;

            loop {
                if let TermCriteria::MaxIter(max_count) = criteria {
                    count += 1;
                    if count > max_count {
                        break;
                    }
                }

                let r2 = x.clone() * x.clone() + y.clone() * y.clone();
                // For the plumb bob model k4 = k5 = k6 = 0, so the numerator is
                // exactly 1.
                let icdist = (one.clone()
                    + ((k6.clone() * r2.clone() + k5.clone()) * r2.clone() + k4.clone())
                        * r2.clone())
                    / (one.clone()
                        + ((k3.clone() * r2.clone() + k2.clone()) * r2.clone() + k1.clone())
                            * r2.clone());
                let delta_x = two.clone() * t1.clone() * x.clone() * y.clone()
                    + t2.clone() * (r2.clone() + two.clone() * x.clone() * x.clone());
                let delta_y = t1.clone() * (r2.clone() + two.clone() * y.clone() * y.clone())
                    + two.clone() * t2.clone() * x.clone() * y.clone();
                x = (xd.clone() - delta_x) * icdist.clone();
                y = (yd.clone() - delta_y) * icdist.clone();

                if let TermCriteria::Eps(eps) = criteria {
                    let r2 = x.clone() * x.clone() + y.clone() * y.clone();
                    let cdist = (one.clone()
                        + ((k3.clone() * r2.clone() + k2.clone()) * r2.clone() + k1.clone())
                            * r2.clone())
                        / (one.clone()
                            + ((k6.clone() * r2.clone() + k5.clone()) * r2.clone() + k4.clone())
                                * r2.clone());
                    let delta_x = two.clone() * t1.clone() * x.clone() * y.clone()
                        + t2.clone() * (r2.clone() + two.clone() * x.clone() * x.clone());
                    let delta_y = t1.clone() * (r2.clone() + two.clone() * y.clone() * y.clone())
                        + two.clone() * t2.clone() * x.clone() * y.clone();
                    // As in OpenCV: distort the current estimate again and
                    // compare it, in pixels, with the input point.
                    let u = (x.clone() * cdist.clone() + delta_x) * fx.clone() + cx.clone();
                    let v = (y.clone() * cdist.clone() + delta_y) * fy.clone() + cy.clone();
                    let error = (Vector2::new(u, v)
                        - Vector2::new(
                            distorted.data[(i, 0)].clone(),
                            distorted.data[(i, 1)].clone(),
                        ))
                    .norm();
                    if error < convert(eps) {
                        break;
                    }
                }
            }

            let xp = x;
            let yp = y;

            let uh = Vector3::new(xp.clone(), yp.clone(), one.clone());
            let xywt = self.cache.rti.clone() * uh.clone();
            let x = xywt[0].clone() / xywt[2].clone();
            let y = xywt[1].clone() / xywt[2].clone();

            let up = x.clone() * fxp.clone() + cxp.clone();
            let vp = y.clone() * fyp.clone() + cyp.clone();
            result.data[(i, 0)] = up.clone();
            result.data[(i, 1)] = vp.clone();
        }
        result
    }

    /// Convert 3D coordinates in `CameraFrame` to undistorted pixel coords.
    pub fn camera_to_undistorted_pixel<IN, NPTS>(
        &self,
        camera: &Points<CameraFrame, R, NPTS, IN>,
    ) -> UndistortedPixels<R, NPTS, Owned<R, NPTS, U2>>
    where
        IN: Storage<R, NPTS, U3>,
        NPTS: Dim,
        DefaultAllocator: Allocator<NPTS, U2>,
        DefaultAllocator: Allocator<U1, U2>,
    {
        let mut result = UndistortedPixels {
            data: OMatrix::zeros_generic(NPTS::from_usize(camera.data.nrows()), U2::from_usize(2)),
        };

        // TODO: can we remove this loop?
        for i in 0..camera.data.nrows() {
            let x = nalgebra::Point3::new(
                camera.data[(i, 0)].clone(),
                camera.data[(i, 1)].clone(),
                camera.data[(i, 2)].clone(),
            )
            .to_homogeneous();
            let rst = self.p.clone() * x;

            result.data[(i, 0)] = rst[0].clone() / rst[2].clone();
            result.data[(i, 1)] = rst[1].clone() / rst[2].clone();
        }
        result
    }

    /// Convert undistorted pixel coordinates to 3D coords in the `CameraFrame`.
    pub fn undistorted_pixel_to_camera<IN, NPTS>(
        &self,
        undistorteds: &UndistortedPixels<R, NPTS, IN>,
    ) -> RayBundle<CameraFrame, SharedOriginRayBundle<R>, R, NPTS, Owned<R, NPTS, U3>>
    where
        IN: Storage<R, NPTS, U2>,
        NPTS: Dim,
        DefaultAllocator: Allocator<NPTS, U3>,
        DefaultAllocator: Allocator<U1, U2>,
    {
        let p = self.cache.pnorm.clone();

        let mut result = RayBundle::new_shared_zero_origin(OMatrix::zeros_generic(
            NPTS::from_usize(undistorteds.data.nrows()),
            U3::from_usize(3),
        ));

        // TODO: eliminate this loop
        for i in 0..undistorteds.data.nrows() {
            // Create a slice view of a single pixel coordinate.
            let undistorted = UndistortedPixels {
                data: undistorteds.data.row(i),
            };

            let uv_rect_x = undistorted.data[(0, 0)].clone();
            let uv_rect_y = undistorted.data[(0, 1)].clone();

            // Convert undistorted point into camcoords.
            let y = (uv_rect_y.clone() - p[(1, 2)].clone() - p[(1, 3)].clone()) / p[(1, 1)].clone();
            let x = (uv_rect_x.clone()
                - p[(0, 1)].clone() * y.clone()
                - p[(0, 2)].clone()
                - p[(0, 3)].clone())
                / p[(0, 0)].clone();
            let z = one();

            result.data[(i, 0)] = x;
            result.data[(i, 1)] = y;
            result.data[(i, 2)] = z;
        }
        result
    }

    /// Return the horizontal focal length.
    #[inline]
    pub fn fx(&self) -> R {
        self.p[(0, 0)].clone()
    }

    /// Return the vertical focal length.
    #[inline]
    pub fn fy(&self) -> R {
        self.p[(1, 1)].clone()
    }

    /// Return the skew.
    #[inline]
    pub fn skew(&self) -> R {
        self.p[(0, 1)].clone()
    }

    /// Return the horizontal center.
    #[inline]
    pub fn cx(&self) -> R {
        self.p[(0, 2)].clone()
    }

    /// Return the vertical center.
    #[inline]
    pub fn cy(&self) -> R {
        self.p[(1, 2)].clone()
    }
}

#[test]
fn intrinsics_roundtrip() {
    let i = RosOpenCvIntrinsics::from_params(1.0, 2.0, 3.0, 4.0, 5.0);
    let i2 = RosOpenCvIntrinsics::from_params(i.fx(), i.skew(), i.fy(), i.cx(), i.cy());
    assert_eq!(i, i2);
}

/// A lens distortion model of the OpenCV pinhole camera.
///
/// The names are those ROS uses in `sensor_msgs/CameraInfo`. More models may
/// be added in future releases.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum DistortionModel {
    /// The Brown-Conrady "plumb bob" model with 5 coefficients, `[k1, k2, p1,
    /// p2, k3]`.
    PlumbBob,
    /// The rational polynomial model with 8 coefficients, `[k1, k2, p1, p2,
    /// k3, k4, k5, k6]`. The radial term is `(1 + k1 r² + k2 r⁴ + k3 r⁶) /
    /// (1 + k4 r² + k5 r⁴ + k6 r⁶)`.
    RationalPolynomial,
}

impl DistortionModel {
    /// The model's name in ROS, e.g. `plumb_bob`.
    pub fn ros_name(self) -> &'static str {
        match self {
            DistortionModel::PlumbBob => "plumb_bob",
            DistortionModel::RationalPolynomial => "rational_polynomial",
        }
    }

    /// The model with the given ROS name, if it is supported.
    pub fn from_ros_name(name: &str) -> Option<Self> {
        match name {
            "plumb_bob" => Some(DistortionModel::PlumbBob),
            "rational_polynomial" => Some(DistortionModel::RationalPolynomial),
            _ => None,
        }
    }

    /// The number of coefficients the model has.
    pub fn num_coefficients(self) -> usize {
        match self {
            DistortionModel::PlumbBob => 5,
            DistortionModel::RationalPolynomial => 8,
        }
    }
}

/// Lens distortion: a [`DistortionModel`] and its coefficients.
///
/// The coefficients are in OpenCV order, `[k1, k2, p1, p2, k3, k4, k5, k6]`,
/// truncated to the model's length. The first five mean the same in every
/// model, so the [`radial1`](Self::radial1) to [`radial3`](Self::radial3)
/// and [`tangential1`](Self::tangential1) and
/// [`tangential2`](Self::tangential2) accessors work for all of them.
///
/// With serde, the model is part of the serialized form, e.g.
/// `{"plumb_bob": [k1, k2, p1, p2, k3]}` in JSON.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize), serde(transparent))]
pub struct Distortion<R: RealField>(Coefficients<R>);

#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(Serialize, Deserialize),
    serde(rename_all = "snake_case")
)]
enum Coefficients<R: RealField> {
    PlumbBob(Vector5<R>),
    RationalPolynomial(SVector<R, 8>),
}

impl<R: RealField> Distortion<R> {
    /// The plumb bob model, from a vector ordered `[k1, k2, p1, p2, k3]`.
    #[inline]
    pub fn from_opencv_vec(v: Vector5<R>) -> Self {
        Distortion(Coefficients::PlumbBob(v))
    }

    /// The rational polynomial model, from a vector ordered `[k1, k2, p1, p2,
    /// k3, k4, k5, k6]`.
    #[inline]
    pub fn rational_polynomial(v: SVector<R, 8>) -> Self {
        Distortion(Coefficients::RationalPolynomial(v))
    }

    /// The given model, with coefficients in OpenCV order.
    ///
    /// Returns `Err(Error::BadMatrixSize)` if the number of coefficients does
    /// not match the model.
    pub fn new(model: DistortionModel, coefficients: &[R]) -> Result<Self> {
        if coefficients.len() != model.num_coefficients() {
            return Err(Error::BadMatrixSize);
        }
        Ok(match model {
            DistortionModel::PlumbBob => {
                Self::from_opencv_vec(Vector5::from_column_slice(coefficients))
            }
            DistortionModel::RationalPolynomial => {
                Self::rational_polynomial(SVector::from_column_slice(coefficients))
            }
        })
    }

    /// The plumb bob model with all coefficients zero, i.e. no distortion.
    #[inline]
    pub fn zero() -> Self {
        Self::from_opencv_vec(Vector5::zeros())
    }

    /// The distortion model.
    pub fn model(&self) -> DistortionModel {
        match self.0 {
            Coefficients::PlumbBob(_) => DistortionModel::PlumbBob,
            Coefficients::RationalPolynomial(_) => DistortionModel::RationalPolynomial,
        }
    }

    /// The coefficients, in OpenCV order.
    pub fn coefficients(&self) -> &[R] {
        match &self.0 {
            Coefficients::PlumbBob(v) => v.as_slice(),
            Coefficients::RationalPolynomial(v) => v.as_slice(),
        }
    }

    /// The coefficients, in OpenCV order (mutable reference).
    pub fn coefficients_mut(&mut self) -> &mut [R] {
        match &mut self.0 {
            Coefficients::PlumbBob(v) => v.as_mut_slice(),
            Coefficients::RationalPolynomial(v) => v.as_mut_slice(),
        }
    }

    /// The first radial distortion term, sometimes called `k1`.
    #[inline]
    pub fn radial1(&self) -> R {
        self.coefficients()[0].clone()
    }

    /// The first radial distortion term, sometimes called `k1` (mutable reference).
    #[inline]
    pub fn radial1_mut(&mut self) -> &mut R {
        &mut self.coefficients_mut()[0]
    }

    /// The second radial distortion term, sometimes called `k2`.
    #[inline]
    pub fn radial2(&self) -> R {
        self.coefficients()[1].clone()
    }

    /// The second radial distortion term, sometimes called `k2` (mutable reference).
    #[inline]
    pub fn radial2_mut(&mut self) -> &mut R {
        &mut self.coefficients_mut()[1]
    }

    /// The first tangential distortion term, sometimes called `p1`.
    #[inline]
    pub fn tangential1(&self) -> R {
        self.coefficients()[2].clone()
    }

    /// The first tangential distortion term, sometimes called `p1` (mutable reference).
    #[inline]
    pub fn tangential1_mut(&mut self) -> &mut R {
        &mut self.coefficients_mut()[2]
    }

    /// The second tangential distortion term, sometimes called `p2`.
    #[inline]
    pub fn tangential2(&self) -> R {
        self.coefficients()[3].clone()
    }

    /// The second tangential distortion term, sometimes called `p2` (mutable reference).
    #[inline]
    pub fn tangential2_mut(&mut self) -> &mut R {
        &mut self.coefficients_mut()[3]
    }

    /// The third radial distortion term, sometimes called `k3`.
    #[inline]
    pub fn radial3(&self) -> R {
        self.coefficients()[4].clone()
    }

    /// The third radial distortion term, sometimes called `k3` (mutable reference).
    #[inline]
    pub fn radial3_mut(&mut self) -> &mut R {
        &mut self.coefficients_mut()[4]
    }

    /// Return `true` if there is approximately zero distortion, else `false`.
    pub fn is_linear(&self) -> bool {
        let sum_squared = self
            .coefficients()
            .iter()
            .fold(R::zero(), |acc, c| acc + c.clone() * c.clone());
        sum_squared < nalgebra::convert(1e-16)
    }

    /// The radial terms `[k1, k2, k3, k4, k5, k6]`, with terms the model
    /// lacks set to zero. With `k4 = k5 = k6 = 0` the rational polynomial
    /// model is the plumb bob model.
    fn radial_terms(&self) -> [R; 6] {
        let c = self.coefficients();
        let get = |i: usize| c.get(i).cloned().unwrap_or_else(R::zero);
        [get(0), get(1), get(4), get(5), get(6), get(7)]
    }
}

impl<R: RealField> IntrinsicParameters<R> for RosOpenCvIntrinsics<R> {
    type BundleType = SharedOriginRayBundle<R>;

    fn pixel_to_camera<IN, NPTS>(
        &self,
        pixels: &Pixels<R, NPTS, IN>,
    ) -> RayBundle<CameraFrame, Self::BundleType, R, NPTS, Owned<R, NPTS, U3>>
    where
        Self::BundleType: Bundle<R>,
        IN: Storage<R, NPTS, U2>,
        NPTS: Dim,
        DefaultAllocator: Allocator<NPTS, U2>,
        DefaultAllocator: Allocator<NPTS, U3>,
        DefaultAllocator: Allocator<U1, U2>,
    {
        let undistorted = self.undistort::<NPTS, IN>(pixels);
        self.undistorted_pixel_to_camera(&undistorted)
    }

    fn camera_to_pixel<IN, NPTS>(
        &self,
        camera: &Points<CameraFrame, R, NPTS, IN>,
    ) -> Pixels<R, NPTS, Owned<R, NPTS, U2>>
    where
        IN: Storage<R, NPTS, U3>,
        NPTS: Dim,
        DefaultAllocator: Allocator<NPTS, U2>,
    {
        let undistorted = self.camera_to_undistorted_pixel(camera);
        self.distort(&undistorted)
    }
}

/// Extension trait to add `world_to_undistorted_pixel()` method.
pub trait CameraExt<R: RealField> {
    /// Convert 3D coordinates in the `WorldFrame` to undistorted pixel coordinates.
    fn world_to_undistorted_pixel<NPTS, InStorage>(
        &self,
        world: &Points<cam_geom::WorldFrame, R, NPTS, InStorage>,
    ) -> UndistortedPixels<R, NPTS, Owned<R, NPTS, U2>>
    where
        NPTS: Dim,
        InStorage: Storage<R, NPTS, U3>,
        DefaultAllocator: Allocator<NPTS, U3>,
        DefaultAllocator: Allocator<NPTS, U2>;
}

impl<R: RealField> CameraExt<R> for cam_geom::Camera<R, RosOpenCvIntrinsics<R>> {
    fn world_to_undistorted_pixel<NPTS, InStorage>(
        &self,
        world: &Points<cam_geom::WorldFrame, R, NPTS, InStorage>,
    ) -> UndistortedPixels<R, NPTS, Owned<R, NPTS, U2>>
    where
        NPTS: Dim,
        InStorage: Storage<R, NPTS, U3>,
        DefaultAllocator: Allocator<NPTS, U3>,
        DefaultAllocator: Allocator<NPTS, U2>,
    {
        let camera_frame = self.extrinsics().world_to_camera(world);
        self.intrinsics().camera_to_undistorted_pixel(&camera_frame)
    }
}

#[cfg(feature = "serde")]
impl<R: RealField + serde::Serialize> serde::Serialize for RosOpenCvIntrinsics<R> {
    fn serialize<S>(&self, serializer: S) -> core::result::Result<S::Ok, S::Error>
    where
        S: serde::Serializer,
    {
        use serde::ser::SerializeStruct;

        // 4 is the number of fields we serialize from the struct.
        let mut state = serializer.serialize_struct("RosOpenCvIntrinsics", 4)?;
        state.serialize_field("p", &self.p)?;
        state.serialize_field("k", &self.k)?;
        state.serialize_field("distortion", &self.distortion)?;
        state.serialize_field("rect", &self.rect)?;
        state.end()
    }
}

#[cfg(feature = "serde")]
impl<'de, R: RealField + serde::Deserialize<'de>> serde::Deserialize<'de>
    for RosOpenCvIntrinsics<R>
{
    fn deserialize<D>(deserializer: D) -> core::result::Result<Self, D::Error>
    where
        D: serde::Deserializer<'de>,
    {
        use core::fmt;
        use serde::de;

        #[derive(Deserialize)]
        #[serde(field_identifier, rename_all = "lowercase")]
        enum Field {
            P,
            K,
            Distortion,
            Rect,
        }

        struct IntrinsicParametersVisitor<'de, R2: RealField + serde::Deserialize<'de>>(
            core::marker::PhantomData<&'de R2>,
        );

        /// What a sequence of the wrong length is reported against.
        const EXPECTED_SEQ: &str = "struct RosOpenCvIntrinsics with 4 elements";

        /// Build the intrinsics, reporting a non-invertible `rect`, the only
        /// way `from_components` can fail, as an invalid value.
        fn build<R2: RealField, E: de::Error>(
            p: SMatrix<R2, 3, 4>,
            k: SMatrix<R2, 3, 3>,
            distortion: Distortion<R2>,
            rect: SMatrix<R2, 3, 3>,
        ) -> core::result::Result<RosOpenCvIntrinsics<R2>, E> {
            RosOpenCvIntrinsics::from_components(p, k, distortion, rect).map_err(|_| {
                E::invalid_value(
                    de::Unexpected::Other("non-invertible matrix"),
                    &"an invertible `rect` matrix",
                )
            })
        }

        impl<'de, R2: RealField + serde::Deserialize<'de>> serde::de::Visitor<'de>
            for IntrinsicParametersVisitor<'de, R2>
        {
            type Value = RosOpenCvIntrinsics<R2>;

            fn expecting(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
                formatter.write_str("struct RosOpenCvIntrinsics")
            }

            fn visit_seq<V>(
                self,
                mut seq: V,
            ) -> core::result::Result<RosOpenCvIntrinsics<R2>, V::Error>
            where
                V: serde::de::SeqAccess<'de>,
            {
                let p = seq
                    .next_element()?
                    .ok_or_else(|| de::Error::invalid_length(0, &EXPECTED_SEQ))?;
                let k = seq
                    .next_element()?
                    .ok_or_else(|| de::Error::invalid_length(1, &EXPECTED_SEQ))?;
                let distortion = seq
                    .next_element()?
                    .ok_or_else(|| de::Error::invalid_length(2, &EXPECTED_SEQ))?;
                let rect = seq
                    .next_element()?
                    .ok_or_else(|| de::Error::invalid_length(3, &EXPECTED_SEQ))?;
                build(p, k, distortion, rect)
            }

            fn visit_map<V>(
                self,
                mut map: V,
            ) -> core::result::Result<RosOpenCvIntrinsics<R2>, V::Error>
            where
                V: serde::de::MapAccess<'de>,
            {
                let mut p = None;
                let mut k = None;
                let mut distortion = None;
                let mut rect = None;
                while let Some(key) = map.next_key()? {
                    match key {
                        Field::P => {
                            if p.is_some() {
                                return Err(de::Error::duplicate_field("p"));
                            }
                            p = Some(map.next_value()?);
                        }
                        Field::K => {
                            if k.is_some() {
                                return Err(de::Error::duplicate_field("k"));
                            }
                            k = Some(map.next_value()?);
                        }
                        Field::Distortion => {
                            if distortion.is_some() {
                                return Err(de::Error::duplicate_field("distortion"));
                            }
                            distortion = Some(map.next_value()?);
                        }
                        Field::Rect => {
                            if rect.is_some() {
                                return Err(de::Error::duplicate_field("rect"));
                            }
                            rect = Some(map.next_value()?);
                        }
                    }
                }
                let p = p.ok_or_else(|| de::Error::missing_field("p"))?;
                let k = k.ok_or_else(|| de::Error::missing_field("k"))?;
                let distortion =
                    distortion.ok_or_else(|| de::Error::missing_field("distortion"))?;
                let rect = rect.ok_or_else(|| de::Error::missing_field("rect"))?;
                build(p, k, distortion, rect)
            }
        }

        const FIELDS: &[&str] = &["p", "k", "distortion", "rect"];
        deserializer.deserialize_struct(
            "RosOpenCvIntrinsics",
            FIELDS,
            IntrinsicParametersVisitor(core::marker::PhantomData),
        )
    }
}

#[cfg(feature = "serde")]
fn _test_intrinsics_is_serialize() {
    // Compile-time test to ensure RosOpenCvIntrinsics implements Serialize trait.
    fn implements<T: serde::Serialize>() {}
    implements::<RosOpenCvIntrinsics<f64>>();
}

#[cfg(feature = "serde")]
fn _test_intrinsics_is_deserialize() {
    // Compile-time test to ensure RosOpenCvIntrinsics implements Deserialize trait.
    fn implements<'de, T: serde::Deserialize<'de>>() {}
    implements::<RosOpenCvIntrinsics<f64>>();
}

/// Termination criteria for iterative algorithms.
#[derive(Debug, Clone, Copy)]
pub enum TermCriteria {
    /// The maximum number of iterations.
    MaxIter(usize),
    /// Iterate until distorting the estimate again lands within this many
    /// pixels of the input point. There is no iteration limit, so use
    /// [`MaxIter`](Self::MaxIter) if convergence is not certain.
    Eps(f64),
}
