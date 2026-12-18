//! Integration tests for opencv-ros-camera, run across the cargo feature
//! combinations (see the CI workflow).

#[cfg(feature = "ros-yaml")]
mod serde_tests {
    use nalgebra::RealField;

    use cam_geom::intrinsic_test_utils::roundtrip_intrinsics;
    use opencv_ros_camera::*;

    fn check_roundtrip<R: RealField + serde::de::DeserializeOwned>(eps: R) {
        let buf = include_str!("ros/camera.yaml");
        let named: NamedIntrinsicParameters<R> = from_ros_yaml(buf.as_bytes()).unwrap();
        roundtrip_intrinsics(
            &named.intrinsics,
            named.width,
            named.height,
            5,
            65,
            nalgebra::convert(eps),
        );
    }

    #[test]
    fn roundtrip_f32() {
        check_roundtrip::<f32>(0.02f32);
    }

    #[test]
    fn roundtrip_f64() {
        check_roundtrip::<f64>(0.02);
    }

    #[test]
    fn yaml_parse_error_describes_problem() {
        let err = from_ros_yaml::<f64, _>(&b"image_width: 640\n"[..]).unwrap_err();
        match &err {
            Error::YamlParseError(e) => {
                let msg = e.message();
                assert!(msg.contains("image_height"), "unexpected message: {msg}");
                assert!(msg.contains("line 1"), "unexpected message: {msg}");
            }
            other => panic!("unexpected error: {other:?}"),
        }
        assert!(err.to_string().starts_with("error parsing YAML: "));
    }
}

#[cfg(feature = "serde")]
mod postcard_tests {
    use nalgebra::Vector5;
    use opencv_ros_camera::*;

    /// Round trip through postcard into a fixed buffer, as an embedded
    /// device without an allocator would.
    #[test]
    fn postcard_roundtrip_no_alloc() {
        let cam = RosOpenCvIntrinsics::<f32>::from_params_with_skew_and_distortion(
            100.0,
            0.1,
            101.0,
            320.0,
            240.0,
            Distortion::plumb_bob(Vector5::new(-0.3, 0.1, 0.001, -0.002, 0.05)),
        );
        let mut buf = [0u8; 256];
        let used = postcard::to_slice(&cam, &mut buf).unwrap();
        let back: RosOpenCvIntrinsics<f32> = postcard::from_bytes(used).unwrap();
        assert_eq!(cam, back);
    }

    /// The use case behind PR #21: desktop software reads a ROS calibration and
    /// sends it, inside its own message type, over a byte link (Bluetooth in the
    /// original case) to an embedded device. The device has no std or allocator
    /// and decodes the bytes with postcard into its own message type.
    #[cfg(feature = "ros-yaml")]
    mod desktop_to_device {
        use opencv_ros_camera::*;
        use serde::{Deserialize, Serialize};

        /// What the desktop software sends.
        #[derive(Serialize)]
        struct DesktopCalibrationMsg {
            camera_id: u8,
            width: usize,
            height: usize,
            intrinsics: RosOpenCvIntrinsics<f32>,
        }

        /// What the device decodes into. postcard does not encode field names,
        /// so the fields must match the sender's in type and order.
        #[derive(Deserialize)]
        struct DeviceCalibrationMsg {
            camera_id: u8,
            width: usize,
            height: usize,
            intrinsics: RosOpenCvIntrinsics<f32>,
        }

        #[test]
        fn ros_yaml_on_desktop_to_postcard_on_device() {
            // Desktop: read the ROS calibration file and encode a message.
            let named = from_ros_yaml::<f32, _>(&include_bytes!("ros/camera.yaml")[..]).unwrap();
            let sent = DesktopCalibrationMsg {
                camera_id: 3,
                width: named.width,
                height: named.height,
                intrinsics: named.intrinsics,
            };
            let mut link = [0u8; 256];
            let wire: &[u8] = postcard::to_slice(&sent, &mut link).unwrap();

            // Device: decode into a fixed-layout message, no allocation needed.
            let msg: DeviceCalibrationMsg = postcard::from_bytes(wire).unwrap();
            assert_eq!(msg.camera_id, 3);
            assert_eq!((msg.width, msg.height), (659, 494));
            assert_eq!(msg.intrinsics, sent.intrinsics);
            assert_eq!(msg.intrinsics.k()[(0, 2)], 339.16708); // cx, from the YAML file
        }
    }
}

/// Error messages when deserializing `RosOpenCvIntrinsics` fails, for both the
/// map form (YAML here) and the sequence form (serde's in-memory deserializer).
#[cfg(feature = "ros-yaml")]
mod deserialize_error_tests {
    use opencv_ros_camera::*;
    use serde::Deserialize;
    use serde::de::IntoDeserializer;
    use serde::de::value::{Error, SeqDeserializer};

    const P: &str = "p: [1, 0, 0, 0, 1, 0, 2, 3, 1, 0, 0, 0]";
    const K: &str = "k: [1, 0, 0, 0, 1, 0, 2, 3, 1]";
    const D: &str = "distortion: {plumb_bob: [0, 0, 0, 0, 0]}";
    const RECT: &str = "rect: [1, 0, 0, 0, 1, 0, 0, 0, 1]";

    fn from_yaml(lines: &[&str]) -> std::result::Result<RosOpenCvIntrinsics<f64>, String> {
        serde_saphyr::from_str(&lines.join("\n")).map_err(|e| e.to_string())
    }

    #[test]
    fn complete_map_deserializes() {
        let cam = from_yaml(&[P, K, D, RECT]).unwrap();
        assert_eq!(cam.cx(), 2.0);
    }

    #[test]
    fn missing_field_is_named() {
        let msg = from_yaml(&[P, K, D]).unwrap_err();
        assert!(msg.contains("missing field `rect`"), "{msg}");
    }

    #[test]
    fn unknown_field_lists_expected_fields() {
        let msg = from_yaml(&[P, K, D, RECT, "foo: 1"]).unwrap_err();
        assert!(
            msg.contains("unknown field `foo`, expected one of `p`, `k`, `distortion`, `rect`"),
            "{msg}"
        );
    }

    #[test]
    fn non_invertible_rect_is_explained() {
        let msg = from_yaml(&[P, K, D, "rect: [0, 0, 0, 0, 0, 0, 0, 0, 0]"]).unwrap_err();
        assert!(
            msg.contains(
                "invalid value: non-invertible matrix, expected an invertible `rect` matrix"
            ),
            "{msg}"
        );
    }

    #[test]
    fn short_sequence_reports_length_and_expectation() {
        let p = vec![1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 2.0, 3.0, 1.0, 0.0, 0.0, 0.0];
        let k = vec![1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 2.0, 3.0, 1.0];
        let de: SeqDeserializer<_, Error> = vec![p, k].into_deserializer();
        let msg = RosOpenCvIntrinsics::<f64>::deserialize(de)
            .unwrap_err()
            .to_string();
        assert_eq!(
            msg,
            "invalid length 2, expected struct RosOpenCvIntrinsics with 4 elements"
        );
    }
}

/// The ROS camera calibration YAML format, as written by ROS 1 and ROS 2. The
/// `ros2-*.yaml` fixtures come from ROS's own tests.
#[cfg(feature = "ros-yaml")]
mod ros_format_tests {
    use opencv_ros_camera::*;

    fn read(fname: &str) -> Result<NamedIntrinsicParameters<f64>> {
        let path = format!("{}/tests/ros/{fname}", env!("CARGO_MANIFEST_DIR"));
        from_ros_yaml(std::fs::File::open(path).unwrap())
    }

    /// `camera.yaml` with the given top-level keys (and their nested lines)
    /// removed.
    fn camera_yaml_without(keys: &[&str]) -> String {
        let mut out = String::new();
        let mut skipping = false;
        for line in include_str!("ros/camera.yaml").lines() {
            if !line.starts_with(' ') {
                skipping = keys.iter().any(|k| line.starts_with(&format!("{k}:")));
            }
            if !skipping {
                out.push_str(line);
                out.push('\n');
            }
        }
        out
    }

    #[test]
    fn unknown_keys_are_rejected() {
        let base = include_str!("ros/camera.yaml");
        // A stray top-level key, a key inside a matrix, and a key inside roi.
        let cases = [
            format!("{base}\nbinning_z: 2\n"),
            base.replacen("  rows: 3\n", "  rows: 3\n  dt: d\n", 1),
            format!(
                "{base}\nroi:\n  x_offset: 0\n  y_offset: 0\n  height: 0\n  width: 0\n  do_rectify: false\n  angle: 0\n"
            ),
        ];
        for (yaml, key) in cases.iter().zip(["binning_z", "dt", "angle"]) {
            let err = from_ros_yaml::<f64, _>(yaml.as_bytes()).unwrap_err();
            let msg = err.to_string();
            assert!(msg.contains(&format!("unknown field `{key}`")), "{msg}");
        }
    }

    #[test]
    fn file_without_binning_or_roi() {
        let named = read("ros2-camera-info-manager.yaml").unwrap();
        assert_eq!(named.name.as_deref(), Some("08144361026320a0"));
        assert_eq!((named.width, named.height), (640, 480));
        assert_eq!(
            (named.binning_x, named.binning_y, named.roi),
            (None, None, None)
        );
    }

    #[test]
    fn binning_and_roi_are_kept() {
        let named = read("ros2-binning-roi.yaml").unwrap();
        assert_eq!((named.binning_x, named.binning_y), (Some(1), Some(2)));
        assert_eq!(
            named.roi,
            Some(RosRegionOfInterest {
                x_offset: 20,
                y_offset: 180,
                height: 300,
                width: 600,
                do_rectify: true,
            })
        );
    }

    #[test]
    fn unsupported_distortion_model_is_named() {
        let yaml = camera_yaml_without(&["distortion_model", "distortion_coefficients"])
            + "distortion_model: equidistant\n"
            + "distortion_coefficients: {rows: 1, cols: 4, data: [0, 0, 0, 0]}\n";
        let err = from_ros_yaml::<f64, _>(yaml.as_bytes()).unwrap_err();
        let Error::UnknownDistortionModel(model) = &err else {
            panic!("unexpected error: {err:?}");
        };
        assert_eq!(model.name(), "equidistant");
        assert_eq!(err.to_string(), "unknown distortion model `equidistant`");
    }

    #[test]
    fn rational_polynomial_is_read() {
        let named = read("ros2-rational-polynomial.yaml").unwrap();
        let d = named.intrinsics.distortion();
        assert_eq!(d.model(), DistortionModel::RationalPolynomial);
        assert_eq!(d.coefficients(), &[1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0]);
        let mut yaml = Vec::new();
        to_ros_yaml(&mut yaml, &named).unwrap();
        let yaml = String::from_utf8(yaml).unwrap();
        assert!(
            yaml.contains("distortion_model: rational_polynomial\n"),
            "{yaml}"
        );
        assert!(
            yaml.contains("distortion_coefficients:\n  rows: 1\n  cols: 8\n"),
            "{yaml}"
        );
        assert_eq!(from_ros_yaml::<f64, _>(yaml.as_bytes()).unwrap(), named);
    }

    #[test]
    fn wrong_number_of_coefficients_is_rejected() {
        for (model, n) in [("plumb_bob", 8), ("rational_polynomial", 5)] {
            let data = vec!["0"; n].join(", ");
            let yaml = camera_yaml_without(&["distortion_model", "distortion_coefficients"])
                + &format!("distortion_model: {model}\n")
                + &format!("distortion_coefficients: {{rows: 1, cols: {n}, data: [{data}]}}\n");
            let err = from_ros_yaml::<f64, _>(yaml.as_bytes()).unwrap_err();
            assert!(matches!(err, Error::BadMatrixSize), "{model}: {err:?}");
        }
    }

    #[test]
    fn missing_camera_name_is_none() {
        let yaml = camera_yaml_without(&["camera_name"]);
        let named: NamedIntrinsicParameters<f64> = from_ros_yaml(yaml.as_bytes()).unwrap();
        assert_eq!(named.name, None);
    }

    #[test]
    fn camera_named_unknown_is_not_confused_with_missing_name() {
        let yaml = camera_yaml_without(&["camera_name"]) + "camera_name: unknown\n";
        let named: NamedIntrinsicParameters<f64> = from_ros_yaml(yaml.as_bytes()).unwrap();
        assert_eq!(named.name.as_deref(), Some("unknown"));
    }

    #[test]
    fn missing_distortion_model_means_plumb_bob() {
        let yaml = camera_yaml_without(&["distortion_model"]);
        let with_model: NamedIntrinsicParameters<f64> =
            from_ros_yaml(include_bytes!("ros/camera.yaml").as_slice()).unwrap();
        let without_model: NamedIntrinsicParameters<f64> = from_ros_yaml(yaml.as_bytes()).unwrap();
        assert_eq!(without_model.intrinsics, with_model.intrinsics);
    }

    #[test]
    fn writing_and_reading_back_keeps_everything() {
        let mut named = read("ros2-binning-roi.yaml").unwrap();
        named.name = None;
        let mut yaml = Vec::new();
        to_ros_yaml(&mut yaml, &named).unwrap();
        let yaml = String::from_utf8(yaml).unwrap();
        assert!(!yaml.contains("camera_name"), "{yaml}");
        assert!(yaml.contains("distortion_model: plumb_bob\n"), "{yaml}");
        assert!(yaml.contains("binning_x: 1\nbinning_y: 2\n"), "{yaml}");
        assert!(yaml.contains("roi:\n"), "{yaml}");
        assert_eq!(from_ros_yaml::<f64, _>(yaml.as_bytes()).unwrap(), named);
    }

    #[test]
    fn names_a_yaml_1_1_reader_would_misread_are_quoted() {
        let mut named = read("ros2-binning-roi.yaml").unwrap();
        for name in ["on", "2023-01-13", "1234", "null"] {
            named.name = Some(name.into());
            let mut yaml = Vec::new();
            to_ros_yaml(&mut yaml, &named).unwrap();
            let yaml = String::from_utf8(yaml).unwrap();
            assert!(
                yaml.contains(&format!("camera_name: \"{name}\"\n")),
                "{yaml}"
            );
            assert_eq!(from_ros_yaml::<f64, _>(yaml.as_bytes()).unwrap(), named);
        }
    }

    #[test]
    fn new_has_no_optional_fields() {
        let named = read("ros2-camera-info-manager.yaml").unwrap();
        let fresh = NamedIntrinsicParameters::new(640, 480, named.intrinsics.clone());
        assert_eq!(fresh.name, None);
        assert_eq!(
            (fresh.binning_x, fresh.binning_y, fresh.roi),
            (None, None, None)
        );
        assert_eq!(fresh.intrinsics, named.intrinsics);
    }

    /// Read a file, write it with `to_ros_yaml`, read that back.
    fn roundtrip<R>(
        fname: &str,
    ) -> (
        NamedIntrinsicParameters<R>,
        String,
        NamedIntrinsicParameters<R>,
    )
    where
        R: nalgebra::RealField + serde::de::DeserializeOwned + serde::Serialize,
    {
        let path = format!("{}/tests/ros/{fname}", env!("CARGO_MANIFEST_DIR"));
        let read = from_ros_yaml(std::fs::File::open(path).unwrap()).unwrap();
        let mut written = Vec::new();
        to_ros_yaml(&mut written, &read).unwrap();
        let written = String::from_utf8(written).unwrap();
        let reread = from_ros_yaml(written.as_bytes()).unwrap();
        (read, written, reread)
    }

    #[test]
    fn yaml_roundtrip_is_exact() {
        for fname in [
            "camera.yaml",
            "ros2-camera-info-manager.yaml",
            "ros2-binning-roi.yaml",
            "ros2-rational-polynomial.yaml",
        ] {
            let (read, _, reread) = roundtrip::<f64>(fname);
            assert_eq!(read, reread, "{fname}");
            let (read, _, reread) = roundtrip::<f32>(fname);
            assert_eq!(read, reread, "{fname} (f32)");
        }
    }

    /// The written layout matches what ROS writes: same keys in the same
    /// order, matrix data in flow style. (ROS writes `1` where we write
    /// `1.0`; both are YAML floats.)
    #[test]
    fn yaml_is_written_in_ros_layout() {
        let (_, written, _) = roundtrip::<f64>("ros2-binning-roi.yaml");
        assert_eq!(
            written,
            "\
image_width: 640
image_height: 480
camera_name: mono_left
camera_matrix:
  rows: 3
  cols: 3
  data: [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0]
distortion_model: plumb_bob
distortion_coefficients:
  rows: 1
  cols: 5
  data: [1.0, 2.0, 3.0, 4.0, 5.0]
rectification_matrix:
  rows: 3
  cols: 3
  data: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
projection_matrix:
  rows: 3
  cols: 4
  data: [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0, 11.0, 12.0]
binning_x: 1
binning_y: 2
roi:
  x_offset: 20
  y_offset: 180
  height: 300
  width: 600
  do_rectify: true
"
        );
    }

    /// Optional fields that are `None` are left out, and read back as `None`.
    #[test]
    fn none_fields_are_not_written() {
        let (read, _, _) = roundtrip::<f64>("camera.yaml");
        let bare = NamedIntrinsicParameters::new(read.width, read.height, read.intrinsics);
        let mut written = Vec::new();
        to_ros_yaml(&mut written, &bare).unwrap();
        let written = String::from_utf8(written).unwrap();
        for key in ["camera_name", "binning_x", "binning_y", "roi"] {
            assert!(!written.contains(key), "{key} in:\n{written}");
        }
        let reread: NamedIntrinsicParameters<f64> = from_ros_yaml(written.as_bytes()).unwrap();
        assert_eq!(reread, bare);
    }
}

/// The rational polynomial model against reference values from OpenCV, made
/// by `opencv/gen_rational_polynomial.py`.
mod rational_polynomial_tests {
    use cam_geom::Pixels;
    use nalgebra::{SMatrix, SVector, Vector5};
    use opencv_ros_camera::*;

    include!("opencv/rational_polynomial.rs");

    fn intrinsics() -> RosOpenCvIntrinsics<f64> {
        let [fx, fy, cx, cy] = K;
        let distortion = Distortion::rational_polynomial(SVector::from(D));
        RosOpenCvIntrinsics::from_params_with_distortion(fx, fy, cx, cy, distortion)
    }

    /// Fixed-size, as nalgebra has no dynamically sized matrices without
    /// `std`.
    fn points<const N: usize>(rows: &[[f64; 2]; N]) -> SMatrix<f64, N, 2> {
        SMatrix::from_fn(|i, j| rows[i][j])
    }

    fn max_abs_diff<const N: usize>(a: &SMatrix<f64, N, 2>, b: &SMatrix<f64, N, 2>) -> f64 {
        (a - b).abs().max()
    }

    #[test]
    fn distort_matches_opencv() {
        let undistorted = UndistortedPixels::new(points(&UNDISTORTED));
        let distorted = intrinsics().distort(&undistorted);
        let diff = max_abs_diff(&distorted.data, &points(&DISTORTED));
        assert!(diff < 1e-9, "{diff}");
    }

    #[test]
    fn undistort_matches_opencv() {
        let distorted = Pixels::new(points(&DISTORTED));
        let undistorted = intrinsics().undistort(&distorted);
        let diff = max_abs_diff(&undistorted.data, &points(&UNDISTORTED_5_ITER));
        assert!(diff < 1e-9, "{diff}");
    }

    #[test]
    fn undistort_to_convergence_inverts_distort() {
        let distorted = Pixels::new(points(&DISTORTED));
        let undistorted = intrinsics().undistort_ext(&distorted, TermCriteria::Eps(1e-9));
        let diff = max_abs_diff(&undistorted.data, &points(&UNDISTORTED));
        assert!(diff < 1e-6, "{diff}");
    }

    #[test]
    fn max_iter_or_eps_stops_at_whichever_comes_first() {
        let distorted = Pixels::new(points(&DISTORTED));
        let cam = intrinsics();
        let one_iter = cam.undistort_ext(&distorted, TermCriteria::MaxIter(1));
        let capped = cam.undistort_ext(
            &distorted,
            TermCriteria::MaxIterOrEps {
                max_iter: 1,
                eps: 1e-12,
            },
        );
        assert_eq!(capped.data, one_iter.data);
        let converged = cam.undistort_ext(&distorted, TermCriteria::Eps(1e-9));
        let either = cam.undistort_ext(
            &distorted,
            TermCriteria::MaxIterOrEps {
                max_iter: 1000,
                eps: 1e-9,
            },
        );
        assert_eq!(either.data, converged.data);
    }

    #[test]
    fn rational_model_with_zero_denominator_terms_equals_plumb_bob() {
        let [k1, k2, p1, p2, k3, ..] = D;
        let [fx, fy, cx, cy] = K;
        let plumb_bob = RosOpenCvIntrinsics::from_params_with_distortion(
            fx,
            fy,
            cx,
            cy,
            Distortion::plumb_bob(Vector5::new(k1, k2, p1, p2, k3)),
        );
        let rational = RosOpenCvIntrinsics::from_params_with_distortion(
            fx,
            fy,
            cx,
            cy,
            Distortion::new(
                DistortionModel::RationalPolynomial,
                &[k1, k2, p1, p2, k3, 0.0, 0.0, 0.0],
            )
            .unwrap(),
        );
        let undistorted = UndistortedPixels::new(points(&UNDISTORTED));
        assert_eq!(
            plumb_bob.distort(&undistorted).data,
            rational.distort(&undistorted).data
        );
        let distorted = Pixels::new(points(&DISTORTED));
        assert_eq!(
            plumb_bob.undistort(&distorted).data,
            rational.undistort(&distorted).data
        );
    }
}

/// The [`Distortion`] API itself.
mod distortion_api_tests {
    use opencv_ros_camera::*;

    #[test]
    fn model_names_roundtrip() {
        for model in [
            DistortionModel::PlumbBob,
            DistortionModel::RationalPolynomial,
        ] {
            assert_eq!(
                DistortionModel::from_ros_name(model.ros_name()),
                Some(model)
            );
        }
        assert_eq!(DistortionModel::from_ros_name("equidistant"), None);
    }

    #[test]
    fn new_checks_number_of_coefficients() {
        let d = Distortion::new(
            DistortionModel::RationalPolynomial,
            &[1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0],
        )
        .unwrap();
        assert_eq!(d.model(), DistortionModel::RationalPolynomial);
        assert_eq!(
            d.coefficients().len(),
            DistortionModel::RationalPolynomial.num_coefficients()
        );
        // OpenCV order: k1, k2, p1, p2, k3, ...
        assert_eq!(
            (
                d.radial1(),
                d.radial2(),
                d.tangential1(),
                d.tangential2(),
                d.radial3()
            ),
            (1.0, 2.0, 3.0, 4.0, 5.0)
        );
        let err = Distortion::new(DistortionModel::PlumbBob, &[0.0f64; 8]).unwrap_err();
        assert!(matches!(err, Error::BadMatrixSize), "{err:?}");
    }

    #[test]
    #[expect(deprecated, reason = "the deprecated name must keep working")]
    fn from_opencv_vec_is_plumb_bob() {
        let v = nalgebra::Vector5::new(0.1, 0.2, 0.3, 0.4, 0.5);
        assert_eq!(Distortion::from_opencv_vec(v), Distortion::plumb_bob(v));
    }

    #[test]
    #[expect(deprecated, reason = "the deprecated name must keep working")]
    fn is_opencv_compatible_is_has_zero_skew() {
        for skew in [0.0, 2.0] {
            let i = RosOpenCvIntrinsics::from_params_with_skew(100.0, skew, 100.0, 320.0, 240.0);
            assert_eq!(i.is_opencv_compatible(), i.has_zero_skew());
            assert_eq!(i.has_zero_skew(), skew == 0.0);
        }
    }

    #[test]
    fn zero_is_linear_plumb_bob() {
        let d = Distortion::<f64>::zero();
        assert_eq!(d.model(), DistortionModel::PlumbBob);
        assert!(d.is_linear());
    }

    #[cfg(feature = "ros-yaml")]
    #[test]
    fn serde_format_is_tagged_with_the_model() {
        let d = Distortion::new(
            DistortionModel::RationalPolynomial,
            &[1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0],
        )
        .unwrap();
        let yaml = serde_saphyr::to_string(&d).unwrap();
        assert!(yaml.starts_with("rational_polynomial:"), "{yaml}");
        let back: Distortion<f64> = serde_saphyr::from_str(&yaml).unwrap();
        assert_eq!(back, d);
    }
}

/// The serde representation is part of the crate's API (see the docs of
/// `RosOpenCvIntrinsics`). These tests pin it, independent of any format
/// with `serde_test`, and in JSON, YAML and postcard. A failure here means
/// the representation changed, which needs a breaking release.
#[cfg(feature = "serde")]
mod serde_format_tests {
    use nalgebra::{SVector, Vector5};
    use opencv_ros_camera::*;
    use serde_test::{Configure, Token, assert_de_tokens, assert_de_tokens_error, assert_tokens};

    fn plumb_bob() -> RosOpenCvIntrinsics<f64> {
        let d = Distortion::plumb_bob(Vector5::new(0.1, 0.2, 0.3, 0.4, 0.5));
        RosOpenCvIntrinsics::from_params_with_distortion(100.0, 110.0, 320.0, 240.0, d)
    }

    fn rational() -> RosOpenCvIntrinsics<f32> {
        let d = Distortion::rational_polynomial(SVector::from([
            0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8,
        ]));
        RosOpenCvIntrinsics::from_params_with_distortion(100.0, 110.0, 320.0, 240.0, d)
    }

    fn tuple<T: Copy>(values: &[T], token: fn(T) -> Token) -> Vec<Token> {
        let mut tokens = vec![Token::Tuple { len: values.len() }];
        tokens.extend(values.iter().map(|v| token(*v)));
        tokens.push(Token::TupleEnd);
        tokens
    }

    /// The tokens of `plumb_bob()`, with the given tokens for `distortion`.
    fn plumb_bob_tokens(distortion: Vec<Token>) -> Vec<Token> {
        let mut t = vec![
            Token::Struct {
                name: "RosOpenCvIntrinsics",
                len: 4,
            },
            Token::Str("p"),
        ];
        // Column-major.
        let p = [
            100.0, 0.0, 0.0, 0.0, 110.0, 0.0, 320.0, 240.0, 1.0, 0.0, 0.0, 0.0,
        ];
        t.extend(tuple(&p, Token::F64));
        t.push(Token::Str("k"));
        t.extend(tuple(&p[..9], Token::F64));
        t.push(Token::Str("distortion"));
        t.extend(distortion);
        t.push(Token::Str("rect"));
        t.extend(tuple(
            &[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            Token::F64,
        ));
        t.push(Token::StructEnd);
        t
    }

    fn plumb_bob_distortion_tokens() -> Vec<Token> {
        let mut t = vec![Token::NewtypeVariant {
            name: "Distortion",
            variant: "plumb_bob",
        }];
        t.extend(tuple(&[0.1, 0.2, 0.3, 0.4, 0.5], Token::F64));
        t
    }

    #[test]
    fn plumb_bob_tokens_are_pinned() {
        let tokens = plumb_bob_tokens(plumb_bob_distortion_tokens());
        assert_tokens(&plumb_bob().readable(), &tokens);
        assert_tokens(&plumb_bob().compact(), &tokens);
    }

    #[test]
    fn rational_polynomial_tokens_are_pinned() {
        let mut t = vec![Token::NewtypeVariant {
            name: "Distortion",
            variant: "rational_polynomial",
        }];
        t.extend(tuple(
            &[0.1f32, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8],
            Token::F32,
        ));
        let d = rational().distortion().clone();
        assert_tokens(&d.clone().readable(), &t);
        assert_tokens(&d.compact(), &t);
    }

    #[test]
    fn distortion_variant_index_is_pinned() {
        // Compact formats name the model by its index, so pin that too.
        let mut t = vec![Token::Enum { name: "Distortion" }, Token::U32(1)];
        t.extend(tuple(
            &[0.1f32, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8],
            Token::F32,
        ));
        assert_de_tokens(&rational().distortion().clone().compact(), &t);
    }

    /// Version 0.17 wrote `distortion` as a bare tuple. (Compact formats
    /// cannot read that; see the postcard test.)
    #[test]
    fn version_0_17_distortion_is_read() {
        let legacy = tuple(&[0.1, 0.2, 0.3, 0.4, 0.5], Token::F64);
        assert_de_tokens(&plumb_bob().readable(), &plumb_bob_tokens(legacy));
    }

    #[test]
    fn unknown_model_is_named() {
        let t = [Token::NewtypeVariant {
            name: "Distortion",
            variant: "equidistant",
        }];
        assert_de_tokens_error::<serde_test::Readable<Distortion<f64>>>(
            &t,
            "unknown variant `equidistant`, expected `plumb_bob` or `rational_polynomial`",
        );
    }

    /// Written by version 0.17.0 with serde_json.
    const JSON_0_17: &str = r#"{"p":[100.0,0.0,0.0,0.0,110.0,0.0,320.0,240.0,1.0,0.0,0.0,0.0],"k":[100.0,0.0,0.0,0.0,110.0,0.0,320.0,240.0,1.0],"distortion":[0.1,0.2,0.3,0.4,0.5],"rect":[1.0,0.0,0.0,0.0,1.0,0.0,0.0,0.0,1.0]}"#;

    const JSON: &str = r#"{"p":[100.0,0.0,0.0,0.0,110.0,0.0,320.0,240.0,1.0,0.0,0.0,0.0],"k":[100.0,0.0,0.0,0.0,110.0,0.0,320.0,240.0,1.0],"distortion":{"plumb_bob":[0.1,0.2,0.3,0.4,0.5]},"rect":[1.0,0.0,0.0,0.0,1.0,0.0,0.0,0.0,1.0]}"#;

    #[test]
    fn json_is_pinned() {
        assert_eq!(serde_json::to_string(&plumb_bob()).unwrap(), JSON);
        let read: RosOpenCvIntrinsics<f64> = serde_json::from_str(JSON).unwrap();
        assert_eq!(read, plumb_bob());
    }

    #[test]
    fn json_from_version_0_17_is_read() {
        let read: RosOpenCvIntrinsics<f64> = serde_json::from_str(JSON_0_17).unwrap();
        assert_eq!(read, plumb_bob());
    }

    #[cfg(feature = "ros-yaml")]
    const YAML: &str = concat!(
        "p:\n",
        "- 100.0\n",
        "- 0.0\n",
        "- 0.0\n",
        "- 0.0\n",
        "- 110.0\n",
        "- 0.0\n",
        "- 320.0\n",
        "- 240.0\n",
        "- 1.0\n",
        "- 0.0\n",
        "- 0.0\n",
        "- 0.0\n",
        "k:\n",
        "- 100.0\n",
        "- 0.0\n",
        "- 0.0\n",
        "- 0.0\n",
        "- 110.0\n",
        "- 0.0\n",
        "- 320.0\n",
        "- 240.0\n",
        "- 1.0\n",
        "distortion:\n",
        "  plumb_bob:\n",
        "  - 0.1\n",
        "  - 0.2\n",
        "  - 0.3\n",
        "  - 0.4\n",
        "  - 0.5\n",
        "rect:\n",
        "- 1.0\n",
        "- 0.0\n",
        "- 0.0\n",
        "- 0.0\n",
        "- 1.0\n",
        "- 0.0\n",
        "- 0.0\n",
        "- 0.0\n",
        "- 1.0\n",
    );

    #[cfg(feature = "ros-yaml")]
    #[test]
    fn yaml_is_pinned() {
        let yaml = serde_saphyr::to_string(&plumb_bob()).unwrap();
        assert_eq!(yaml, YAML);
        let read: RosOpenCvIntrinsics<f64> = serde_saphyr::from_str(&yaml).unwrap();
        assert_eq!(read, plumb_bob());
        // YAML is a superset of JSON.
        let read: RosOpenCvIntrinsics<f64> = serde_saphyr::from_str(JSON_0_17).unwrap();
        assert_eq!(read, plumb_bob());
    }

    /// Written by version 0.17.0 with postcard 1.
    const POSTCARD_0_17: &str = concat!(
        "0000000000005940000000000000000000000000000000000000000000000000",
        "0000000000805b40000000000000000000000000000074400000000000006e40",
        "000000000000f03f000000000000000000000000000000000000000000000000",
        "0000000000005940000000000000000000000000000000000000000000000000",
        "0000000000805b40000000000000000000000000000074400000000000006e40",
        "000000000000f03f9a9999999999b93f9a9999999999c93f333333333333d33f",
        "9a9999999999d93f000000000000e03f000000000000f03f0000000000000000",
        "00000000000000000000000000000000000000000000f03f0000000000000000",
        "00000000000000000000000000000000000000000000f03f",
    );

    fn from_hex(hex: &str) -> Vec<u8> {
        (0..hex.len())
            .step_by(2)
            .map(|i| u8::from_str_radix(&hex[i..i + 2], 16).unwrap())
            .collect()
    }

    #[test]
    fn postcard_differs_from_version_0_17_only_by_the_model() {
        let old = from_hex(POSTCARD_0_17);
        // `p` and `k` are 21 f64s; then comes the model, plumb bob = 0.
        let mut expected = old.clone();
        expected.insert(21 * 8, 0);
        let mut buf = [0u8; 512];
        let written = postcard::to_slice(&plumb_bob(), &mut buf).unwrap();
        assert_eq!(written, expected.as_slice());
        assert_eq!(
            postcard::from_bytes::<RosOpenCvIntrinsics<f64>>(&expected).unwrap(),
            plumb_bob()
        );
        assert!(postcard::from_bytes::<RosOpenCvIntrinsics<f64>>(&old).is_err());
    }
}

/// `camera_to_pixel` against exact values (50 significant digits) for
/// random cases made by `opencv/gen_projection.py`: realistic cameras, and
/// the extreme ones of issue #3 (focal lengths of 0.1 to 2 px, principal
/// points up to 1000 px away, points behind the camera).
mod projection_tests {
    use cam_geom::{IntrinsicParameters, Points};
    use nalgebra::{RowVector3, Vector5};
    use opencv_ros_camera::*;

    /// Error relative to the value, or absolute below 1 px.
    fn rel(a: f64, b: f64) -> f64 {
        (a - b).abs() / b.abs().max(1.0)
    }

    #[test]
    fn camera_to_pixel_is_accurate() {
        let csv = include_str!("opencv/projection.csv");
        let mut n = 0;
        for line in csv.lines().skip(1) {
            let mut fields = line.split(',');
            let set = fields.next().unwrap();
            let v: Vec<f64> = fields.map(|s| s.parse().unwrap()).collect();
            let [fx, fy, cx, cy, k1, k2, p1, p2, k3, x, y, z, _, _, u, v] = v[..] else {
                panic!("bad line: {line}");
            };
            let cam = RosOpenCvIntrinsics::from_params_with_distortion(
                fx,
                fy,
                cx,
                cy,
                Distortion::plumb_bob(Vector5::new(k1, k2, p1, p2, k3)),
            );
            let px = cam.camera_to_pixel(&Points::new(RowVector3::new(x, y, z)));
            let err = rel(px.data[(0, 0)], u).max(rel(px.data[(0, 1)], v));
            // Going through undistorted pixel coordinates, as before the fix
            // for issue #3, gives errors up to about 1e-12 here.
            assert!(err < 5e-14, "{set} case: relative error {err:e}: {line}");
            n += 1;
        }
        assert_eq!(n, 200);
    }
}

/// `camera_to_pixel()` computes `distort(camera_to_undistorted_pixel())`
/// without the round trip through pixel coordinates. Check that this holds
/// for general intrinsics, too: skew and translation in `P`, a `K` that
/// differs from `P`, and an affine (not rotation) rectification matrix with
/// translation, as flydra-mvg uses to store MultiCamSelfCal calibrations.
mod camera_to_pixel_tests {
    use cam_geom::{IntrinsicParameters, Points};
    use nalgebra::{Matrix3, Matrix3x4, OMatrix, U3, Vector5};
    use opencv_ros_camera::*;

    #[test]
    fn camera_to_pixel_equals_distort_of_undistorted_pixel() {
        #[rustfmt::skip]
        let p = Matrix3x4::new(
            1200.0,  3.0, 650.0, -120.0,
               0.0, 1150.0, 470.0,  15.0,
               0.0,    0.0,   1.0,   0.0,
        );
        #[rustfmt::skip]
        let k = Matrix3::new(
            1210.0,    0.0, 640.0,
               0.0, 1160.0, 480.0,
               0.0,    0.0,   1.0,
        );
        // flydra-mvg's MCSC form, transposed: diagonal scale plus offset.
        #[rustfmt::skip]
        let rect_t = Matrix3::new(
            1.02,  0.0,  0.008,
             0.0, 0.99, -0.011,
             0.0,  0.0,   1.0,
        );
        let distortion = Distortion::plumb_bob(Vector5::new(-0.2, 0.05, 0.001, -0.002, 0.01));
        let cam =
            RosOpenCvIntrinsics::from_components(p, k, distortion, rect_t.transpose()).unwrap();

        let points = Points::new(OMatrix::<f64, U3, U3>::new(
            0.1, -0.2, 1.0, //
            -0.4, 0.3, 2.0, //
            0.7, 0.5, 1.5,
        ));
        let direct = cam.camera_to_pixel(&points);
        let via_undistorted = cam.distort(&cam.camera_to_undistorted_pixel(&points));
        let diff = (direct.data - via_undistorted.data).abs().max();
        assert!(diff < 1e-9, "{diff}");
    }
}
