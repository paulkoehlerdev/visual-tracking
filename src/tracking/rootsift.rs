//! Extract RootSIFT once per image and reuse its nearest-neighbor index across pairs.
use std::sync::Mutex;

use anyhow::{Result, anyhow};
use opencv::{
    core::{KeyPoint, Mat, Point2f, Vector, no_array},
    features2d::SIFT,
    flann::{Index, KDTreeIndexParams, SearchParams},
    prelude::*,
};

use super::matching::Match;

const MAX_FEATURES: i32 = 700;
const RATIO_SQUARED: f32 = 0.8 * 0.8;

pub(super) struct Features {
    pixels: Vec<Point2f>,
    pixel_sigma: Vec<f64>,
    descriptors: Mat,
    index: Option<Mutex<Index>>,
}

impl Features {
    pub fn detect(image: &Mat) -> Result<Self> {
        // Set the feature limit separately for compatibility across OpenCV 4 versions.
        let mut sift = SIFT::create_def()?;
        sift.set_n_features(MAX_FEATURES)?;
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
        let index = if pixels.len() >= 2 {
            Some(Mutex::new(Index::new_def(
                &descriptors,
                &KDTreeIndexParams::new(4)?,
            )?))
        } else {
            None
        };
        Ok(Self {
            pixels,
            pixel_sigma,
            descriptors,
            index,
        })
    }

    pub fn match_to(&self, second: &Self) -> Result<Vec<Match>> {
        if self.index.is_none() || second.index.is_none() {
            return Ok(Vec::new());
        }
        let search = SearchParams::new_1(32, 0.0, true)?;
        let forward = second.nearest(&self.descriptors, &search)?;
        if forward.iter().all(Option::is_none) {
            return Ok(Vec::new());
        }
        let reverse = self.nearest(&second.descriptors, &search)?;
        Ok(forward
            .into_iter()
            .enumerate()
            .filter_map(|(i, candidate)| {
                let (j, ratio) = candidate?;
                let (back, reverse_ratio) = reverse[j]?;
                (back == i).then_some(Match {
                    pixels: [self.pixels[i], second.pixels[j]],
                    pixel_sigma: [self.pixel_sigma[i], second.pixel_sigma[j]],
                    confidence: 1.0 - ratio.max(reverse_ratio).sqrt(),
                })
            })
            .collect())
    }

    fn nearest(&self, query: &Mat, search: &SearchParams) -> Result<Vec<Option<(usize, f32)>>> {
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
