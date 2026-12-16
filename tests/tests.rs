//! Integration tests for opencv-ros-camera, run across the cargo feature
//! combinations (see the CI workflow).

#[cfg(feature = "serde-serialize")]
mod serde_tests {
    use nalgebra::RealField;

    use cam_geom::intrinsic_test_utils::roundtrip_intrinsics;
    use opencv_ros_camera::*;

    fn check_roundtrip<R: RealField + serde::de::DeserializeOwned>(eps: R) {
        let buf = include_str!("ros/camera.yaml");
        let ros_camera: RosCameraInfo<R> = serde_saphyr::from_str(buf).unwrap();

        let width = ros_camera.image_width;
        let height = ros_camera.image_height;

        let named: NamedIntrinsicParameters<R> = ros_camera.try_into().unwrap();

        let cam = named.intrinsics;
        roundtrip_intrinsics(&cam, width, height, 5, 65, nalgebra::convert(eps));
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
        let cam = RosOpenCvIntrinsics::<f32>::from_params_with_distortion(
            100.0,
            0.1,
            101.0,
            320.0,
            240.0,
            Distortion::from_opencv_vec(Vector5::new(-0.3, 0.1, 0.001, -0.002, 0.05)),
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
    #[cfg(feature = "serde-serialize")]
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
            assert_eq!(msg.intrinsics.k[(0, 2)], 339.16708); // cx, from the YAML file
        }
    }
}
