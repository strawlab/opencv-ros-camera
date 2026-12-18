#![doc = include_str!("../README.md")]
#![cfg_attr(docsrs, feature(doc_cfg))]
#![cfg_attr(not(feature = "std"), no_std)]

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

#[cfg(feature = "serde")]
mod serde_format;

#[cfg(feature = "std")]
mod ros_file_support;
#[cfg(feature = "std")]
pub use ros_file_support::{NamedIntrinsicParameters, RosRegionOfInterest, UNKNOWN_CAMERA_NAME};

#[cfg(feature = "ros-yaml")]
mod ros_yaml;
#[cfg(feature = "ros-yaml")]
pub use ros_yaml::{from_ros_yaml, to_ros_yaml};

/// Possible errors.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum Error {
    #[error("the rectification matrix is not invertible")]
    /// The rectification matrix is not invertible.
    NonInvertibleRect,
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
/// `ros-yaml` feature.
#[derive(Debug)]
#[non_exhaustive]
pub struct YamlError {
    #[cfg(feature = "ros-yaml")]
    msg: String,
}

impl YamlError {
    #[cfg(feature = "ros-yaml")]
    pub(crate) fn new(msg: String) -> Self {
        Self { msg }
    }

    /// A human-readable, single-line description of what went wrong,
    /// including the location in the input where available.
    ///
    /// Requires the `ros-yaml` feature.
    #[cfg(feature = "ros-yaml")]
    pub fn message(&self) -> &str {
        &self.msg
    }
}

impl core::fmt::Display for YamlError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        #[cfg(feature = "ros-yaml")]
        {
            f.write_str(&self.msg)
        }
        #[cfg(not(feature = "ros-yaml"))]
        {
            // Never constructed without the `ros-yaml` feature.
            let _ = f;
            Ok(())
        }
    }
}

/// The name of a distortion model this crate does not support, carried by
/// [`Error::UnknownDistortionModel`].
///
/// Only constructed by `from_ros_yaml()`, which requires the `ros-yaml`
/// feature.
#[derive(Debug)]
#[non_exhaustive]
pub struct UnknownDistortionModel {
    #[cfg(feature = "ros-yaml")]
    name: String,
}

impl UnknownDistortionModel {
    #[cfg(feature = "ros-yaml")]
    pub(crate) fn new(name: String) -> Self {
        Self { name }
    }

    /// The name of the distortion model, e.g. `equidistant`.
    ///
    /// Requires the `ros-yaml` feature.
    #[cfg(feature = "ros-yaml")]
    pub fn name(&self) -> &str {
        &self.name
    }
}

impl core::fmt::Display for UnknownDistortionModel {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        #[cfg(feature = "ros-yaml")]
        {
            write!(f, "`{}`", self.name)
        }
        #[cfg(not(feature = "ros-yaml"))]
        {
            // Never constructed without the `ros-yaml` feature.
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
///
/// # Skew and translation in `P`
///
/// Skew is only partly supported, and calibrations should constrain it to
/// zero (see the crate documentation). The distortion models, like
/// OpenCV's, have no skew. [`distort`] and
/// [`undistort`] use only the focal lengths, principal points and (for `P`)
/// translation of `P` and `K`:
///
/// - The skew of `K`, `K[(0, 1)]`, is ignored entirely.
/// - The skew of `P`, `P[(0, 1)]`, is used by the linear model
///   ([`camera_to_undistorted_pixel`] and [`undistorted_pixel_to_camera`]),
///   but [`distort`] does not remove it. So with distortion,
///   [`camera_to_pixel`](IntrinsicParameters::camera_to_pixel) distorts the
///   sheared normalized coordinates `(x + P[(0, 1)] / P[(0, 0)] * y, y)`.
///   Models with skew after the distortion, like `alpha_c` of the Camera
///   Calibration Toolbox for Matlab (and so MultiCamSelfCal), give different
///   results. Without distortion, the two agree.
///   [`has_zero_skew`](Self::has_zero_skew) tells whether `P` has skew.
/// - The translation of `P`, `(P[(0, 3)], P[(1, 3)])` (non-zero for the
///   second camera of a stereo pair), is subtracted by [`distort`] but not
///   added back by [`undistort`], as in ROS's `image_geometry`
///   (`unrectifyPoint()` and `rectifyPoint()`). So with translation,
///   `undistort(distort(u))` is `u` minus the translation, and the rays of
///   [`pixel_to_camera`](IntrinsicParameters::pixel_to_camera) do not pass
///   through the points [`camera_to_pixel`](IntrinsicParameters::camera_to_pixel)
///   projected.
///
/// [`distort`]: Self::distort
/// [`undistort`]: Self::undistort
/// [`camera_to_undistorted_pixel`]: Self::camera_to_undistorted_pixel
/// [`undistorted_pixel_to_camera`]: Self::undistorted_pixel_to_camera
///
/// # Serde representation
///
/// With the `serde` feature, the intrinsics serialize as a struct
/// `RosOpenCvIntrinsics` with four fields, in this order:
///
/// - `p`: a tuple of the 12 elements of `P`, in column-major order;
/// - `k`: a tuple of the 9 elements of `K`, in column-major order;
/// - `distortion`: an enum `Distortion` whose variant is the
///   [`DistortionModel`], named by its ROS name (`plumb_bob` = 0,
///   `rational_polynomial` = 1), holding a tuple of the model's coefficients
///   in OpenCV order;
/// - `rect`: a tuple of the 9 elements of the rectification matrix, in
///   column-major order.
///
/// In JSON this looks like `{"p": [...], "k": [...], "distortion":
/// {"plumb_bob": [k1, k2, p1, p2, k3]}, "rect": [...]}`. Elements are of
/// type `R`, so data written with `f64` must be read with `f64`.
///
/// This representation is part of the crate's API: it only changes in
/// breaking releases, and tests pin it. Version 0.17 wrote `distortion` as
/// a bare tuple of the five plumb bob coefficients. Human-readable formats
/// (e.g. JSON, YAML) still accept that; compact formats (e.g. postcard)
/// cannot read data written by 0.17.
///
/// # Changing the parameters
///
/// `P`, `K` and the rectification matrix can only be read, with
/// [`p`](Self::p), [`k`](Self::k) and [`rect`](Self::rect), because values
/// computed from them are cached. To change them, build new intrinsics with
/// [`from_components`](Self::from_components). The distortion can be changed
/// in place with [`distortion_mut`](Self::distortion_mut).
#[derive(Clone, PartialEq)]
pub struct RosOpenCvIntrinsics<R: RealField> {
    p: SMatrix<R, 3, 4>,
    k: SMatrix<R, 3, 3>,
    distortion: Distortion<R>,
    rect: SMatrix<R, 3, 3>,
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
        Self::from_params_with_skew(orig.fx(), orig.skew(), orig.fy(), orig.cx(), orig.cy())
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
#[derive(Clone)]
pub struct UndistortedPixels<R: RealField, NPTS: Dim, STORAGE> {
    /// The undistorted pixel coordinates.
    pub data: nalgebra::Matrix<R, NPTS, U2, STORAGE>,
}

impl<R: RealField, NPTS: Dim, STORAGE> UndistortedPixels<R, NPTS, STORAGE> {
    /// Wrap a matrix of undistorted pixel coordinates, one point per row.
    #[inline]
    pub fn new(data: nalgebra::Matrix<R, NPTS, U2, STORAGE>) -> Self {
        Self { data }
    }
}

impl<R: RealField, NPTS: Dim, STORAGE> core::fmt::Debug for UndistortedPixels<R, NPTS, STORAGE>
where
    nalgebra::Matrix<R, NPTS, U2, STORAGE>: core::fmt::Debug,
{
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("UndistortedPixels")
            .field("data", &self.data)
            .finish()
    }
}

impl<R: RealField, NPTS: Dim, STORAGE> PartialEq for UndistortedPixels<R, NPTS, STORAGE>
where
    nalgebra::Matrix<R, NPTS, U2, STORAGE>: PartialEq,
{
    fn eq(&self, other: &Self) -> bool {
        self.data == other.data
    }
}

impl<R: RealField> RosOpenCvIntrinsics<R> {
    /// Construct intrinsics from raw components.
    ///
    /// Returns [`Error::NonInvertibleRect`] if `rect` cannot be inverted.
    pub fn from_components(
        p: SMatrix<R, 3, 4>,
        k: SMatrix<R, 3, 3>,
        distortion: Distortion<R>,
        rect: SMatrix<R, 3, 3>,
    ) -> Result<Self> {
        let pnorm = p.clone() / p[(2, 2)].clone();
        let rect_t = rect.transpose();
        let mut rti = Matrix3::<R>::identity();
        if !nalgebra::linalg::try_invert_to(rect_t.clone(), &mut rti) {
            return Err(Error::NonInvertibleRect);
        }

        let cache = Cache { pnorm, rect_t, rti };
        Ok(Self {
            p,
            k,
            distortion,
            rect,
            cache,
        })
    }

    /// Construct intrinsics with no skew and no distortion.
    ///
    /// `fx` and `fy` are the horizontal and vertical focal lengths, and `cx`
    /// and `cy` the center of the optical axis in pixel coordinates.
    ///
    /// For a camera with skew, see
    /// [`from_params_with_skew`](Self::from_params_with_skew).
    #[inline]
    pub fn from_params(fx: R, fy: R, cx: R, cy: R) -> Self {
        Self::from_params_with_distortion(fx, fy, cx, cy, Distortion::zero())
    }

    /// Construct intrinsics with no skew.
    ///
    /// `fx` and `fy` are the horizontal and vertical focal lengths, `cx` and
    /// `cy` the center of the optical axis in pixel coordinates, and
    /// `distortion` the lens distortion.
    ///
    /// For a camera with skew, see
    /// [`from_params_with_skew_and_distortion`](Self::from_params_with_skew_and_distortion).
    #[inline]
    pub fn from_params_with_distortion(
        fx: R,
        fy: R,
        cx: R,
        cy: R,
        distortion: Distortion<R>,
    ) -> Self {
        Self::from_params_with_skew_and_distortion(fx, zero(), fy, cx, cy, distortion)
    }

    /// Construct intrinsics with skew and no distortion.
    ///
    /// The parameters are in the order of the first row of `K`: `fx`, then
    /// `skew`, then `fy`, `cx` and `cy`. Calibrations should constrain skew to
    /// zero; see [Skew and translation in `P`](Self#skew-and-translation-in-p).
    /// Without skew, use [`from_params`](Self::from_params).
    #[inline]
    pub fn from_params_with_skew(fx: R, skew: R, fy: R, cx: R, cy: R) -> Self {
        Self::from_params_with_skew_and_distortion(fx, skew, fy, cx, cy, Distortion::zero())
    }

    /// Construct intrinsics with skew and distortion.
    ///
    /// The parameters are in the order of the first row of `K`: `fx`, then
    /// `skew`, then `fy`, `cx` and `cy`, followed by the lens `distortion`.
    /// Calibrations should constrain skew to zero; see [Skew and translation
    /// in `P`](Self#skew-and-translation-in-p). Without skew, use
    /// [`from_params_with_distortion`](Self::from_params_with_distortion).
    pub fn from_params_with_skew_and_distortion(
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
    ///
    /// See [Skew and translation in `P`](Self#skew-and-translation-in-p) for
    /// what this does with skew and with the translation of `P`.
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

        for i in 0..undistorted.data.nrows() {
            let x = (undistorted.data[(i, 0)].clone() - cx.clone() - tx.clone()) / fx.clone();
            let y = (undistorted.data[(i, 1)].clone() - cy.clone() - ty.clone()) / fy.clone();
            let (u, v) = self.distort_normalized(x, y);
            result.data[(i, 0)] = u;
            result.data[(i, 1)] = v;
        }
        result
    }

    /// Distort one point given in normalized coordinates of `P`, i.e. after
    /// removing `P`'s focal length, principal point and translation, and
    /// return its distorted pixel coordinates.
    fn distort_normalized(&self, x: R, y: R) -> (R, R) {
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

        let xy1 = Vector3::new(x, y, one.clone());
        let xyw = self.cache.rect_t.clone() * xy1;
        let xp = xyw[0].clone() / xyw[2].clone();
        let yp = xyw[1].clone() / xyw[2].clone();

        let r2 = xp.clone() * xp.clone() + yp.clone() * yp.clone();
        let r4 = r2.clone() * r2.clone();
        let r6 = r4.clone() * r2.clone();
        let a1 = two.clone() * xp.clone() * yp.clone();

        // For the plumb bob model k4 = k5 = k6 = 0, so the denominator is
        // exactly 1.
        let barrel = (one.clone() + k1 * r2.clone() + k2 * r4.clone() + k3 * r6.clone())
            / (one + k4 * r2.clone() + k5 * r4 + k6 * r6);
        let xpp = xp.clone() * barrel.clone()
            + p1.clone() * a1.clone()
            + p2.clone() * (r2.clone() + two.clone() * (xp.clone() * xp.clone()));
        let ypp = yp.clone() * barrel + p1 * (r2 + two * (yp.clone() * yp)) + p2 * a1;

        (xpp * kfx + kcx, ypp * kfy + kcy)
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
    ///
    /// See [Skew and translation in `P`](Self#skew-and-translation-in-p) for
    /// what this does with skew and with the translation of `P`.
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
    ///
    /// See [Skew and translation in `P`](Self#skew-and-translation-in-p) for
    /// what this does with skew and with the translation of `P`.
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
        let (max_iter, eps) = match criteria.into().unwrap_or(TermCriteria::MaxIter(5)) {
            TermCriteria::MaxIter(max_iter) => (Some(max_iter), None),
            TermCriteria::Eps(eps) => (None, Some(eps)),
            TermCriteria::MaxIterOrEps { max_iter, eps } => (Some(max_iter), Some(eps)),
        };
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
                if let Some(max_iter) = max_iter {
                    count += 1;
                    if count > max_iter {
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

                if let Some(eps) = eps {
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

    /// The projection matrix `P`.
    #[inline]
    pub fn p(&self) -> &SMatrix<R, 3, 4> {
        &self.p
    }

    /// The camera matrix `K` of the distorted image.
    #[inline]
    pub fn k(&self) -> &SMatrix<R, 3, 3> {
        &self.k
    }

    /// The (stereo) rectification matrix.
    #[inline]
    pub fn rect(&self) -> &SMatrix<R, 3, 3> {
        &self.rect
    }

    /// The lens distortion.
    #[inline]
    pub fn distortion(&self) -> &Distortion<R> {
        &self.distortion
    }

    /// The lens distortion, to change it in place.
    #[inline]
    pub fn distortion_mut(&mut self) -> &mut Distortion<R> {
        &mut self.distortion
    }

    /// Take the intrinsics apart into `(p, k, distortion, rect)`, the
    /// arguments of [`from_components`](Self::from_components), e.g. to
    /// build changed intrinsics.
    pub fn into_components(
        self,
    ) -> (
        SMatrix<R, 3, 4>,
        SMatrix<R, 3, 3>,
        Distortion<R>,
        SMatrix<R, 3, 3>,
    ) {
        (self.p, self.k, self.distortion, self.rect)
    }

    /// Whether the skew of `P`, [`skew`](Self::skew), is exactly zero, as it
    /// should be (see [Skew and translation in
    /// `P`](Self#skew-and-translation-in-p)).
    #[inline]
    pub fn has_zero_skew(&self) -> bool {
        self.skew() == zero()
    }

    /// Whether `P` has zero skew.
    #[deprecated(
        since = "0.18.0",
        note = "renamed to `has_zero_skew`, which says what it checks"
    )]
    #[inline]
    pub fn is_opencv_compatible(&self) -> bool {
        self.has_zero_skew()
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
fn skew_free_and_skewed_constructors() {
    let d = Distortion::plumb_bob(Vector5::new(0.1, 0.2, 0.3, 0.4, 0.5));
    let a = RosOpenCvIntrinsics::from_params_with_distortion(100.0, 110.0, 320.0, 240.0, d.clone());
    let b = RosOpenCvIntrinsics::from_params_with_skew_and_distortion(
        100.0,
        0.0,
        110.0,
        320.0,
        240.0,
        d.clone(),
    );
    assert_eq!(a, b);
    assert!(a.has_zero_skew());
    assert_eq!(
        RosOpenCvIntrinsics::from_params(100.0, 110.0, 320.0, 240.0),
        RosOpenCvIntrinsics::from_params_with_skew(100.0, 0.0, 110.0, 320.0, 240.0)
    );
    let c = RosOpenCvIntrinsics::from_params_with_skew_and_distortion(
        100.0, 2.0, 110.0, 320.0, 240.0, d,
    );
    assert_eq!(
        (c.fx(), c.skew(), c.fy(), c.cx(), c.cy()),
        (100.0, 2.0, 110.0, 320.0, 240.0)
    );
}

#[test]
fn undistorted_pixels_new_debug_clone_eq() {
    let u = UndistortedPixels::new(nalgebra::RowVector2::new(1.0, 2.0));
    let v = u.clone();
    assert_eq!(u, v);
    #[cfg(feature = "std")]
    assert!(format!("{u:?}").starts_with("UndistortedPixels"));
}

#[test]
fn non_invertible_rect_is_an_error() {
    let i = RosOpenCvIntrinsics::<f64>::from_params(1.0, 1.0, 0.0, 0.0);
    let (p, k, distortion, _) = i.into_components();
    let err = RosOpenCvIntrinsics::from_components(p, k, distortion, Matrix3::zeros());
    assert!(matches!(err, Err(Error::NonInvertibleRect)));
}

#[test]
fn components_roundtrip_and_distortion_mut() {
    let mut i = RosOpenCvIntrinsics::from_params_with_skew(1.0, 2.0, 3.0, 4.0, 5.0);
    *i.distortion_mut().radial1_mut() = 0.1;
    assert_eq!(i.distortion().radial1(), 0.1);
    assert!(!i.has_zero_skew());
    let (p, k, distortion, rect) = i.clone().into_components();
    assert_eq!(
        RosOpenCvIntrinsics::from_components(p, k, distortion, rect).unwrap(),
        i
    );
}

#[test]
fn intrinsics_roundtrip() {
    let i = RosOpenCvIntrinsics::from_params_with_skew(1.0, 2.0, 3.0, 4.0, 5.0);
    let i2 = RosOpenCvIntrinsics::from_params_with_skew(i.fx(), i.skew(), i.fy(), i.cx(), i.cy());
    assert_eq!(i, i2);
}

/// A lens distortion model of the OpenCV pinhole camera.
///
/// The names are those ROS uses in `sensor_msgs/CameraInfo`. More models may
/// be added in future releases.
///
/// The variants are append-only: new models are only ever added at the end,
/// and existing ones are never reordered or removed. Compact serde formats
/// such as postcard identify a model by its position, so this keeps data
/// written by older releases readable.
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
/// `{"plumb_bob": [k1, k2, p1, p2, k3]}` in JSON. See
/// [`RosOpenCvIntrinsics`] for the full serde representation.
#[derive(Debug, Clone, PartialEq)]
pub struct Distortion<R: RealField>(Coefficients<R>);

#[derive(Debug, Clone, PartialEq)]
enum Coefficients<R: RealField> {
    PlumbBob(Vector5<R>),
    RationalPolynomial(SVector<R, 8>),
}

impl<R: RealField> Distortion<R> {
    /// The plumb bob model, from a vector ordered `[k1, k2, p1, p2, k3]`.
    #[inline]
    pub fn plumb_bob(v: Vector5<R>) -> Self {
        Distortion(Coefficients::PlumbBob(v))
    }

    /// The plumb bob model, from a vector ordered `[k1, k2, p1, p2, k3]`.
    #[deprecated(
        since = "0.18.0",
        note = "ambiguous now that there is more than one model; use `plumb_bob`"
    )]
    #[inline]
    pub fn from_opencv_vec(v: Vector5<R>) -> Self {
        Self::plumb_bob(v)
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
            DistortionModel::PlumbBob => Self::plumb_bob(Vector5::from_column_slice(coefficients)),
            DistortionModel::RationalPolynomial => {
                Self::rational_polynomial(SVector::from_column_slice(coefficients))
            }
        })
    }

    /// The plumb bob model with all coefficients zero, i.e. no distortion.
    #[inline]
    pub fn zero() -> Self {
        Self::plumb_bob(Vector5::zeros())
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
        // Equal to `self.distort(&self.camera_to_undistorted_pixel(camera))`,
        // but without the round trip through pixel coordinates: adding and
        // then subtracting the principal point loses precision when it is
        // large compared to the rest (issue #3).
        let mut result = Pixels::new(OMatrix::zeros_generic(
            NPTS::from_usize(camera.data.nrows()),
            U2::from_usize(2),
        ));
        let p = &self.p;
        // The rows of `P` with the principal point (and, for the bottom row,
        // nothing) taken out symbolically: `u - cx = (row_x . X) / (row_w . X)`.
        let row_w = p.row(2).clone_owned();
        let row_x = p.row(0) - row_w.clone() * p[(0, 2)].clone();
        let row_y = p.row(1) - row_w.clone() * p[(1, 2)].clone();
        for i in 0..camera.data.nrows() {
            let xh = nalgebra::Vector4::new(
                camera.data[(i, 0)].clone(),
                camera.data[(i, 1)].clone(),
                camera.data[(i, 2)].clone(),
                one(),
            );
            let w = row_w.dot(&xh.transpose());
            let x =
                (row_x.dot(&xh.transpose()) / w.clone() - p[(0, 3)].clone()) / p[(0, 0)].clone();
            let y = (row_y.dot(&xh.transpose()) / w - p[(1, 3)].clone()) / p[(1, 1)].clone();
            let (u, v) = self.distort_normalized(x, y);
            result.data[(i, 0)] = u;
            result.data[(i, 1)] = v;
        }
        result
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

/// Termination criteria for iterative algorithms.
///
/// `eps` is in pixels: iteration stops once distorting the estimate again
/// lands within `eps` of the input point.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub enum TermCriteria {
    /// Stop after this many iterations.
    MaxIter(usize),
    /// Stop once within `eps` pixels. There is no iteration limit, so use
    /// [`MaxIterOrEps`](Self::MaxIterOrEps) if convergence is not certain.
    Eps(f64),
    /// Stop after `max_iter` iterations or once within `eps` pixels,
    /// whichever comes first.
    MaxIterOrEps {
        /// The maximum number of iterations.
        max_iter: usize,
        /// The accuracy in pixels.
        eps: f64,
    },
}
