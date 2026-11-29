//! Extract RootSIFT once per image and reuse its nearest-neighbor index across pairs.
use std::sync::Mutex;

use anyhow::{Result, anyhow};
use opencv::{
    core::{KeyPoint, Mat, Point2f, ToInputArray, Vector, no_array},
    flann::{Index, KDTreeIndexParams, SearchParams},
    prelude::*,
};

opencv::opencv_branch_5! {
    use opencv::features::SIFT;
}
opencv::not_opencv_branch_5! {
    use opencv::features2d::SIFT;
}

use super::matching::Match;

pub(super) const RATIO_SQUARED: f32 = 0.8 * 0.8;

pub(super) struct Features {
    pixels: Vec<Point2f>,
    pixel_sigma: Vec<f64>,
    gray: Vec<u8>,
    descriptors: Mat,
    index: Option<Mutex<Index>>,
}

impl Features {
    pub fn detect(image: &Mat, feature_limit: i32) -> Result<Self> {
        // Set the feature limit separately for compatibility across OpenCV 4 versions.
        let mut sift = SIFT::create_def()?;
        sift.set_n_features(feature_limit)?;
        let mut points = Vector::<KeyPoint>::new();
        let mut descriptors = Mat::default();
        sift.detect_and_compute(image, &no_array(), &mut points, &mut descriptors, false)?;
        normalize(&mut descriptors)?;
        let pixels = points.iter().map(|p| p.pt()).collect::<Vec<_>>();
        // Keypoints from coarser SIFT scales have lower pixel localization precision.
        let pixel_sigma = points
            .iter()
            .map(|p| (f64::from(p.size()) / 4.0).clamp(0.75, 2.0))
            .collect();
        let (width, height) = (image.cols(), image.rows());
        let luma = image.data_bytes()?;
        let gray = pixels
            .iter()
            .map(|pixel| {
                let x = pixel.x.round() as i32;
                let y = pixel.y.round() as i32;
                if (0..width).contains(&x) && (0..height).contains(&y) {
                    luma[y as usize * width as usize + x as usize]
                } else {
                    128
                }
            })
            .collect();
        Ok(Self {
            pixels,
            pixel_sigma,
            gray,
            descriptors,
            index: None,
        })
    }

    pub fn build_index(&mut self) -> Result<()> {
        if self.pixels.len() >= 2 {
            self.index = Some(Mutex::new(Index::new_def(
                &self.descriptors,
                &KDTreeIndexParams::new(4)?,
            )?));
        }
        Ok(())
    }

    #[cfg(target_os = "macos")]
    pub fn descriptors(&self) -> opencv::Result<&[f32]> {
        if self.pixels.is_empty() {
            return Ok(&[]);
        }
        self.descriptors.data_typed()
    }

    pub fn reciprocal_match(&self, second: &Self, [i, j]: [usize; 2], ratio: f32) -> Match {
        Match {
            pixels: [self.pixels[i], second.pixels[j]],
            pixel_sigma: [self.pixel_sigma[i], second.pixel_sigma[j]],
            gray: [self.gray[i], second.gray[j]],
            confidence: 1.0 - ratio.sqrt(),
        }
    }

    pub fn match_to(&self, second: &Self) -> Result<Vec<Match>> {
        if self.index.is_none() || second.index.is_none() {
            return Ok(Vec::new());
        }
        let search = SearchParams::new_1(32, 0.0, true)?;
        let candidates: Vec<_> = second
            .nearest(&self.descriptors, &search)?
            .into_iter()
            .enumerate()
            .filter_map(|(i, candidate)| candidate.map(|(j, ratio)| (i, j, ratio)))
            .collect();
        if candidates.is_empty() {
            return Ok(Vec::new());
        }

        // Reciprocity only needs reverse searches for candidates from the forward ratio test.
        let mut query_data =
            Vec::with_capacity(candidates.len() * second.descriptors.cols() as usize);
        for &(_, target, _) in &candidates {
            query_data.extend_from_slice(second.descriptors.at_row::<f32>(target as i32)?);
        }
        let query = Mat::from_slice(&query_data)?;
        let query = query.reshape(1, candidates.len() as i32)?;
        let reverse = self.nearest(&query, &search)?;
        Ok(candidates
            .into_iter()
            .zip(reverse)
            .filter_map(|((i, j, ratio), candidate)| {
                let (back, reverse_ratio) = candidate?;
                (back == i).then(|| self.reciprocal_match(second, [i, j], ratio.max(reverse_ratio)))
            })
            .collect())
    }

    fn nearest(
        &self,
        query: &impl ToInputArray,
        search: &SearchParams,
    ) -> Result<Vec<Option<(usize, f32)>>> {
        let mut indices = Mat::default();
        let mut distances = Mat::default();
        self.index
            .as_ref()
            .unwrap()
            .lock()
            .map_err(|_| anyhow!("RootSIFT descriptor index lock was poisoned"))?
            .knn_search(query, &mut indices, &mut distances, 2, search)?;
        let indices = indices.data_typed::<i32>()?;
        let distances = distances.data_typed::<f32>()?;
        Ok(indices
            .chunks_exact(2)
            .zip(distances.chunks_exact(2))
            .map(|(indices, distances)| {
                let ratio = distances[0] / distances[1];
                let index = indices[0] as usize;
                (index < self.pixels.len() && ratio < RATIO_SQUARED).then_some((index, ratio))
            })
            .collect())
    }
}

fn normalize(descriptors: &mut Mat) -> opencv::Result<()> {
    for row in 0..descriptors.rows() {
        let descriptor = descriptors.at_row_mut::<f32>(row)?;
        let sum: f32 = descriptor.iter().sum();
        if sum > 0.0 {
            for bin in descriptor {
                *bin = (*bin / sum).sqrt();
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reverse_search_preserves_reciprocal_matches_and_original_feature_ids() -> Result<()> {
        let indexed = |values: &[[f32; 2]], sigma: f64| -> Result<Features> {
            let descriptors = Mat::from_slice_2d(values)?;
            let index = Index::new_def(&descriptors, &KDTreeIndexParams::new(4)?)?;
            Ok(Features {
                pixels: (0..values.len())
                    .map(|i| Point2f::new(i as f32, 10.0))
                    .collect(),
                pixel_sigma: vec![sigma; values.len()],
                gray: vec![128; values.len()],
                descriptors,
                index: Some(Mutex::new(index)),
            })
        };
        let first = indexed(
            &[
                [0.0, 0.0],
                [10.0, 0.0],
                [21.0, 0.0],
                [20.0, 0.0],
                [100.0, 0.0],
            ],
            0.75,
        )?;
        let second = indexed(
            &[
                [20.5, 0.0],
                [99.9, 0.0],
                [0.0, 0.0],
                [10.1, 0.0],
                [500.0, 0.0],
            ],
            1.5,
        )?;

        let matches = first.match_to(&second)?;
        assert_eq!(
            matches
                .iter()
                .map(|m| m.pixels.map(|p| p.x as usize))
                .collect::<Vec<_>>(),
            [[0, 2], [1, 3], [4, 1]],
        );
        assert!(matches.iter().all(|m| m.pixel_sigma == [0.75, 1.5]));
        Ok(())
    }
}
