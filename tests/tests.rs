#[cfg(feature = "serde-serialize")]
mod serde_tests {
    use nalgebra::RealField;

    use cam_geom::intrinsic_test_utils::roundtrip_intrinsics;
    use opencv_ros_camera::*;

    fn check_roundtrip<R: RealField + serde::de::DeserializeOwned>(eps: R) {
        use std::convert::TryInto;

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
