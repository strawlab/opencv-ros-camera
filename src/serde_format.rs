//! The serde representation of [`RosOpenCvIntrinsics`] and [`Distortion`].
//!
//! The representation is part of the crate's API and is documented on
//! [`RosOpenCvIntrinsics`]. It is written out here by hand, rather than
//! derived or delegated to nalgebra, so that it cannot change by accident,
//! e.g. with a new nalgebra release. The `serde_format_tests` in
//! `tests/tests.rs` pin it.

use core::{fmt, marker::PhantomData};

use nalgebra::{RealField, SMatrix, SVector, Vector5};
use serde::{
    Deserialize, Deserializer, Serialize, Serializer,
    de::{
        self, DeserializeSeed, EnumAccess, IgnoredAny, MapAccess, SeqAccess, Unexpected,
        VariantAccess, Visitor,
    },
    ser::{SerializeStruct, SerializeTuple},
};

use crate::{Distortion, DistortionModel, RosOpenCvIntrinsics};

/// The variant names of `Distortion`, by variant index. Append only, like
/// [`DistortionModel`].
const MODEL_NAMES: &[&str] = &["plumb_bob", "rational_polynomial"];

/// The most coefficients any model has.
const MAX_COEFFICIENTS: usize = 8;

fn model_index(model: DistortionModel) -> u32 {
    match model {
        DistortionModel::PlumbBob => 0,
        DistortionModel::RationalPolynomial => 1,
    }
}

fn model_from_index(index: u64) -> Option<DistortionModel> {
    match index {
        0 => Some(DistortionModel::PlumbBob),
        1 => Some(DistortionModel::RationalPolynomial),
        _ => None,
    }
}

/// Elements serialized as a tuple.
struct Elements<'a, R>(&'a [R]);

impl<R: Serialize> Serialize for Elements<'_, R> {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        let mut tuple = serializer.serialize_tuple(self.0.len())?;
        for element in self.0 {
            tuple.serialize_element(element)?;
        }
        tuple.end()
    }
}

/// Deserializes a tuple of exactly `out.len()` elements into `out`.
struct ElementsSeed<'a, R>(&'a mut [R]);

impl<'de, R: Deserialize<'de>> DeserializeSeed<'de> for ElementsSeed<'_, R> {
    type Value = ();

    fn deserialize<D: Deserializer<'de>>(self, deserializer: D) -> Result<(), D::Error> {
        let len = self.0.len();
        deserializer.deserialize_tuple(len, self)
    }
}

impl<'de, R: Deserialize<'de>> Visitor<'de> for ElementsSeed<'_, R> {
    type Value = ();

    fn expecting(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(formatter, "a tuple of {} numbers", self.0.len())
    }

    fn visit_seq<A: SeqAccess<'de>>(self, mut seq: A) -> Result<(), A::Error> {
        for i in 0..self.0.len() {
            self.0[i] = seq
                .next_element()?
                .ok_or_else(|| de::Error::invalid_length(i, &self))?;
        }
        Ok(())
    }
}

/// Deserializes a matrix from a tuple of its elements in column-major order.
struct MatrixSeed<R, const ROWS: usize, const COLS: usize>(PhantomData<R>);

impl<R, const ROWS: usize, const COLS: usize> MatrixSeed<R, ROWS, COLS> {
    fn new() -> Self {
        MatrixSeed(PhantomData)
    }
}

impl<'de, R, const ROWS: usize, const COLS: usize> DeserializeSeed<'de>
    for MatrixSeed<R, ROWS, COLS>
where
    R: RealField + Deserialize<'de>,
{
    type Value = SMatrix<R, ROWS, COLS>;

    fn deserialize<D: Deserializer<'de>>(self, deserializer: D) -> Result<Self::Value, D::Error> {
        let mut matrix = SMatrix::<R, ROWS, COLS>::zeros();
        ElementsSeed(matrix.as_mut_slice()).deserialize(deserializer)?;
        Ok(matrix)
    }
}

impl<R: RealField + Serialize> Serialize for Distortion<R> {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        let model = self.model();
        serializer.serialize_newtype_variant(
            "Distortion",
            model_index(model),
            model.ros_name(),
            &Elements(self.coefficients()),
        )
    }
}

/// A distortion model, identified by name or by variant index.
struct ModelId(DistortionModel);

impl<'de> Deserialize<'de> for ModelId {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        deserializer.deserialize_identifier(ModelIdVisitor)
    }
}

struct ModelIdVisitor;

impl Visitor<'_> for ModelIdVisitor {
    type Value = ModelId;

    fn expecting(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter.write_str("a distortion model")
    }

    fn visit_u64<E: de::Error>(self, index: u64) -> Result<ModelId, E> {
        model_from_index(index)
            .map(ModelId)
            .ok_or_else(|| E::invalid_value(Unexpected::Unsigned(index), &self))
    }

    fn visit_str<E: de::Error>(self, name: &str) -> Result<ModelId, E> {
        DistortionModel::from_ros_name(name)
            .map(ModelId)
            .ok_or_else(|| E::unknown_variant(name, MODEL_NAMES))
    }

    fn visit_bytes<E: de::Error>(self, name: &[u8]) -> Result<ModelId, E> {
        match core::str::from_utf8(name) {
            Ok(name) => self.visit_str(name),
            Err(_) => Err(E::invalid_value(Unexpected::Bytes(name), &self)),
        }
    }
}

/// Deserializes the coefficients of a known model.
struct CoefficientsSeed<R>(DistortionModel, PhantomData<R>);

impl<'de, R: RealField + Deserialize<'de>> DeserializeSeed<'de> for CoefficientsSeed<R> {
    type Value = Distortion<R>;

    fn deserialize<D: Deserializer<'de>>(self, deserializer: D) -> Result<Self::Value, D::Error> {
        let model = self.0;
        let n = model.num_coefficients();
        let mut buf = SVector::<R, MAX_COEFFICIENTS>::zeros();
        ElementsSeed(&mut buf.as_mut_slice()[..n]).deserialize(deserializer)?;
        Distortion::new(model, &buf.as_slice()[..n])
            .map_err(|_| de::Error::custom("wrong number of distortion coefficients"))
    }
}

impl<'de, R: RealField + Deserialize<'de>> Deserialize<'de> for Distortion<R> {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let visitor = DistortionVisitor(PhantomData);
        if deserializer.is_human_readable() {
            // Self-describing, so the 0.17 form, a bare sequence, can be
            // told apart from the tagged one.
            deserializer.deserialize_any(visitor)
        } else {
            deserializer.deserialize_enum("Distortion", MODEL_NAMES, visitor)
        }
    }
}

struct DistortionVisitor<R>(PhantomData<R>);

/// What 0.17's distortion, a bare tuple, is reported against.
const EXPECTED_LEGACY: &str = "the 5 plumb bob coefficients written by version 0.17";

impl<'de, R: RealField + Deserialize<'de>> Visitor<'de> for DistortionVisitor<R> {
    type Value = Distortion<R>;

    fn expecting(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter.write_str("a distortion model and its coefficients")
    }

    fn visit_enum<A: EnumAccess<'de>>(self, data: A) -> Result<Self::Value, A::Error> {
        let (ModelId(model), variant) = data.variant()?;
        variant.newtype_variant_seed(CoefficientsSeed(model, PhantomData))
    }

    fn visit_map<A: MapAccess<'de>>(self, mut map: A) -> Result<Self::Value, A::Error> {
        let Some(ModelId(model)) = map.next_key()? else {
            return Err(de::Error::invalid_length(0, &self));
        };
        let distortion = map.next_value_seed(CoefficientsSeed(model, PhantomData))?;
        if map.next_key::<IgnoredAny>()?.is_some() {
            return Err(de::Error::custom(
                "expected a single distortion model, found more",
            ));
        }
        Ok(distortion)
    }

    /// Version 0.17 wrote only plumb bob, as a bare tuple.
    fn visit_seq<A: SeqAccess<'de>>(self, mut seq: A) -> Result<Self::Value, A::Error> {
        let mut v = Vector5::zeros();
        for i in 0..5 {
            v[i] = seq
                .next_element()?
                .ok_or_else(|| de::Error::invalid_length(i, &EXPECTED_LEGACY))?;
        }
        if seq.next_element::<IgnoredAny>()?.is_some() {
            return Err(de::Error::invalid_length(6, &EXPECTED_LEGACY));
        }
        Ok(Distortion::from_opencv_vec(v))
    }
}

impl<R: RealField + Serialize> Serialize for RosOpenCvIntrinsics<R> {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        let mut state = serializer.serialize_struct("RosOpenCvIntrinsics", 4)?;
        state.serialize_field("p", &Elements(self.p.as_slice()))?;
        state.serialize_field("k", &Elements(self.k.as_slice()))?;
        state.serialize_field("distortion", &self.distortion)?;
        state.serialize_field("rect", &Elements(self.rect.as_slice()))?;
        state.end()
    }
}

#[derive(Deserialize)]
#[serde(field_identifier, rename_all = "lowercase")]
enum Field {
    P,
    K,
    Distortion,
    Rect,
}

const FIELDS: &[&str] = &["p", "k", "distortion", "rect"];

/// What a sequence of the wrong length is reported against.
const EXPECTED_SEQ: &str = "struct RosOpenCvIntrinsics with 4 elements";

/// Build the intrinsics, reporting a non-invertible `rect`, the only way
/// `from_components` can fail, as an invalid value.
fn build<R: RealField, E: de::Error>(
    p: SMatrix<R, 3, 4>,
    k: SMatrix<R, 3, 3>,
    distortion: Distortion<R>,
    rect: SMatrix<R, 3, 3>,
) -> Result<RosOpenCvIntrinsics<R>, E> {
    RosOpenCvIntrinsics::from_components(p, k, distortion, rect).map_err(|_| {
        E::invalid_value(
            Unexpected::Other("non-invertible matrix"),
            &"an invertible `rect` matrix",
        )
    })
}

struct IntrinsicsVisitor<R>(PhantomData<R>);

impl<'de, R: RealField + Deserialize<'de>> Visitor<'de> for IntrinsicsVisitor<R> {
    type Value = RosOpenCvIntrinsics<R>;

    fn expecting(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter.write_str("struct RosOpenCvIntrinsics")
    }

    fn visit_seq<A: SeqAccess<'de>>(self, mut seq: A) -> Result<Self::Value, A::Error> {
        let p = seq
            .next_element_seed(MatrixSeed::new())?
            .ok_or_else(|| de::Error::invalid_length(0, &EXPECTED_SEQ))?;
        let k = seq
            .next_element_seed(MatrixSeed::new())?
            .ok_or_else(|| de::Error::invalid_length(1, &EXPECTED_SEQ))?;
        let distortion = seq
            .next_element()?
            .ok_or_else(|| de::Error::invalid_length(2, &EXPECTED_SEQ))?;
        let rect = seq
            .next_element_seed(MatrixSeed::new())?
            .ok_or_else(|| de::Error::invalid_length(3, &EXPECTED_SEQ))?;
        build(p, k, distortion, rect)
    }

    fn visit_map<A: MapAccess<'de>>(self, mut map: A) -> Result<Self::Value, A::Error> {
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
                    p = Some(map.next_value_seed(MatrixSeed::new())?);
                }
                Field::K => {
                    if k.is_some() {
                        return Err(de::Error::duplicate_field("k"));
                    }
                    k = Some(map.next_value_seed(MatrixSeed::new())?);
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
                    rect = Some(map.next_value_seed(MatrixSeed::new())?);
                }
            }
        }
        let p = p.ok_or_else(|| de::Error::missing_field("p"))?;
        let k = k.ok_or_else(|| de::Error::missing_field("k"))?;
        let distortion = distortion.ok_or_else(|| de::Error::missing_field("distortion"))?;
        let rect = rect.ok_or_else(|| de::Error::missing_field("rect"))?;
        build(p, k, distortion, rect)
    }
}

impl<'de, R: RealField + Deserialize<'de>> Deserialize<'de> for RosOpenCvIntrinsics<R> {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        deserializer.deserialize_struct(
            "RosOpenCvIntrinsics",
            FIELDS,
            IntrinsicsVisitor(PhantomData),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn model_indices_and_names_agree() {
        for (index, name) in MODEL_NAMES.iter().enumerate() {
            let model = model_from_index(index as u64).unwrap();
            assert_eq!(model.ros_name(), *name);
            assert_eq!(model_index(model) as usize, index);
            assert!(model.num_coefficients() <= MAX_COEFFICIENTS);
        }
        assert_eq!(model_from_index(MODEL_NAMES.len() as u64), None);
    }
}
