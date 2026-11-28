//! Verify pair matches and join observations of the same point across images.
use std::collections::{HashMap, HashSet};

use anyhow::Result;
use opencv::{
    core::{Mat, Point2f, Vector},
    prelude::*,
};
use rayon::prelude::*;

use super::{Calibration, Observation, find_homography, geometry};

#[derive(Clone, Copy)]
pub(super) struct Match {
    pub pixels: [Point2f; 2],
    pub pixel_sigma: [f64; 2],
    pub gray: [u8; 2],
    pub confidence: f32,
}

pub(super) const MAX_NEARBY_OFFSET: usize = 15;
const KEYFRAME_STRIDE: usize = 5;
const MIN_PAIR_INLIERS: usize = 12;
const MAX_TEMPORAL_MATCHES: usize = 256;
const GEOMETRIC_ERROR: f64 = 2.5;
const MERGE_RADIUS: f32 = 0.25;

pub(super) fn image_pairs(frames: usize) -> Vec<[usize; 2]> {
    // Stereo matches lead the list so their observations anchor the image points.
    let mut pairs: Vec<_> = (0..frames).map(|i| [2 * i, 2 * i + 1]).collect();
    for start in 0..frames {
        let local_end = (start + MAX_NEARBY_OFFSET + 1).min(frames);
        let first_distant_keyframe = if start.is_multiple_of(KEYFRAME_STRIDE) {
            local_end.next_multiple_of(KEYFRAME_STRIDE)
        } else {
            frames
        };
        let distant_keyframes = (first_distant_keyframe..frames).step_by(KEYFRAME_STRIDE);
        for end in (start + 1..local_end).chain(distant_keyframes) {
            let (a, b) = (2 * start, 2 * end);
            pairs.extend([[a, b], [a, b + 1], [a + 1, b], [a + 1, b + 1]]);
        }
    }
    pairs
}

fn verify(
    calibration: &Calibration,
    [a, b]: [usize; 2],
    mut matches: Vec<Match>,
) -> Result<Vec<Match>> {
    let width = calibration.left.width as f32;
    let height = calibration.left.height as f32;
    matches.retain(|m| {
        m.confidence.is_finite()
            && m.pixels
                .iter()
                .all(|p| (0.0..width).contains(&p.x) && (0.0..height).contains(&p.y))
    });
    if a / 2 == b / 2 {
        matches.retain(|m| calibration.triangulate(m.pixels[0], m.pixels[1]).is_some());
    } else {
        if matches.len() < MIN_PAIR_INLIERS {
            return Ok(Vec::new());
        }
        let points: [Vector<Point2f>; 2] =
            std::array::from_fn(|i| matches.iter().map(|m| m.pixels[i]).collect());
        let mut mask = Mat::default();
        let model = match geometry::find_fundamental_mat(
            &points[0],
            &points[1],
            geometry::USAC_DEFAULT,
            GEOMETRIC_ERROR,
            0.995,
            500,
            &mut mask,
        ) {
            Ok(model) => model,
            Err(error)
                if error.code == opencv::core::StsAssert
                    && error.message.contains("!model.empty()")
                    && error.message.contains("setModelParameters") =>
            {
                // Some OpenCV versions assert when USAC fails to fit a model.
                mask = Mat::default();
                Mat::default()
            }
            Err(error) => return Err(error.into()),
        };
        // A homography also covers planar scenes and near-pure rotation.
        if model.empty()
            || mask.data_bytes()?.iter().filter(|&&m| m != 0).count() < MIN_PAIR_INLIERS
        {
            let model = find_homography(
                &points[0],
                &points[1],
                &mut mask,
                geometry::RANSAC,
                GEOMETRIC_ERROR,
            )?;
            if model.empty() {
                return Ok(Vec::new());
            }
        }
        let valid = mask.data_bytes()?;
        let mut flags = valid.iter().copied();
        matches.retain(|_| flags.next().is_some_and(|value| value != 0));
        if matches.len() < MIN_PAIR_INLIERS {
            return Ok(Vec::new());
        }

        let max_temporal = std::env::var("VT_MAX_TM").ok().and_then(|v| v.parse().ok()).unwrap_or(MAX_TEMPORAL_MATCHES);
        if matches.len() > max_temporal {
            matches.sort_unstable_by(|a, b| b.confidence.total_cmp(&a.confidence));
            // Keep matches spread across the image instead of selecting just one textured area.
            let tile_cap = (max_temporal / 32).max(8);
            let mut tiles = [[0_usize; 8]; 6];
            matches.retain(|m| {
                let p = m.pixels[0];
                let x = ((p.x / width * 8.0) as usize).min(7);
                let y = ((p.y / height * 6.0) as usize).min(5);
                let count = &mut tiles[y][x];
                if *count == tile_cap {
                    return false;
                }
                *count += 1;
                true
            });
            matches.truncate(max_temporal);
        }
    }
    Ok(matches)
}

#[derive(Clone, Copy)]
struct ImagePoint {
    image: usize,
    pixel: Point2f,
    pixel_sigma: f64,
    gray: u8,
}

struct Edge {
    points: [usize; 2],
    rank: f32,
}

pub(super) struct Graph {
    grids: Vec<HashMap<(i32, i32), Vec<usize>>>,
    points: Vec<ImagePoint>,
    edges: Vec<Edge>,
}

impl Graph {
    pub fn new(frame_count: usize) -> Self {
        Self {
            grids: (0..2 * frame_count).map(|_| HashMap::new()).collect(),
            points: Vec::new(),
            edges: Vec::new(),
        }
    }

    pub fn add_pairs(
        &mut self,
        calibration: &Calibration,
        pairs: &[[usize; 2]],
        batches: Vec<Vec<Match>>,
    ) -> Result<()> {
        let verified: Vec<_> = pairs
            .par_iter()
            .copied()
            .zip(batches)
            .map(|(pair, matches)| verify(calibration, pair, matches))
            .collect::<Result<_>>()?;
        for (&[a, b], mut matches) in pairs.iter().zip(verified) {
            matches.sort_unstable_by(|a, b| b.confidence.total_cmp(&a.confidence));
            for matched in matches {
                let points = [
                    self.point(
                        a,
                        matched.pixels[0],
                        matched.pixel_sigma[0],
                        matched.gray[0],
                    ),
                    self.point(
                        b,
                        matched.pixels[1],
                        matched.pixel_sigma[1],
                        matched.gray[1],
                    ),
                ];
                let rank = f32::from(a / 2 == b / 2) + matched.confidence;
                self.edges.push(Edge { points, rank });
            }
        }
        Ok(())
    }

    fn point(&mut self, image: usize, pixel: Point2f, pixel_sigma: f64, gray: u8) -> usize {
        let grid = &mut self.grids[image];
        let x = (pixel.x / MERGE_RADIUS).floor() as i32;
        let y = (pixel.y / MERGE_RADIUS).floor() as i32;
        let mut best = None;
        let mut distance = MERGE_RADIUS.powi(2);
        for row in y - 1..=y + 1 {
            for column in x - 1..=x + 1 {
                for &id in grid.get(&(column, row)).into_iter().flatten() {
                    let p = self.points[id].pixel;
                    let squared = (pixel.x - p.x).powi(2) + (pixel.y - p.y).powi(2);
                    if squared < distance {
                        best = Some(id);
                        distance = squared;
                    }
                }
            }
        }
        if let Some(id) = best {
            return id;
        }
        let id = self.points.len();
        self.points.push(ImagePoint {
            image,
            pixel,
            pixel_sigma,
            gray,
        });
        grid.entry((x, y)).or_default().push(id);
        id
    }

    pub fn tracks(&mut self) -> Vec<Vec<Observation>> {
        self.edges
            .sort_unstable_by(|a, b| b.rank.total_cmp(&a.rank));
        let mut components = Components::new(&self.points);
        for edge in &self.edges {
            components.join(edge.points);
        }
        let mut groups: Vec<_> = (0..self.points.len()).map(|_| Vec::new()).collect();
        for (id, point) in self.points.iter().copied().enumerate() {
            groups[components.root(id)].push(point);
        }
        groups
            .into_iter()
            .filter_map(|mut points| {
                if points.len() < 2 {
                    return None;
                }
                points.sort_unstable_by_key(|p| p.image);
                let mut observations = Vec::new();
                for group in points.chunk_by(|a, b| a.image / 2 == b.image / 2) {
                    let mut pixels = [None; 2];
                    let mut pixel_sigma = [1.0; 2];
                    let mut gray = [128; 2];
                    for p in group {
                        pixels[p.image % 2] = Some(p.pixel);
                        pixel_sigma[p.image % 2] = p.pixel_sigma;
                        gray[p.image % 2] = p.gray;
                    }
                    observations.push(Observation {
                        frame: group[0].image / 2,
                        pixels,
                        pixel_sigma,
                        gray,
                    });
                }
                (observations.len() >= 2).then_some(observations)
            })
            .collect()
    }
}

struct Components<'a> {
    points: &'a [ImagePoint],
    parents: Vec<usize>,
    images: HashMap<usize, HashSet<usize>>,
}

impl<'a> Components<'a> {
    fn new(points: &'a [ImagePoint]) -> Self {
        Self {
            points,
            parents: (0..points.len()).collect(),
            images: HashMap::new(),
        }
    }

    fn root(&mut self, mut id: usize) -> usize {
        while self.parents[id] != id {
            self.parents[id] = self.parents[self.parents[id]];
            id = self.parents[id];
        }
        id
    }

    fn join(&mut self, [a, b]: [usize; 2]) {
        let (mut a, mut b) = (self.root(a), self.root(b));
        if a == b {
            return;
        }
        let len = |id| self.images.get(&id).map_or(1, HashSet::len);
        if len(a) < len(b) {
            std::mem::swap(&mut a, &mut b);
        }
        if let Some(left) = self.images.get(&a) {
            let overlaps = self.images.get(&b).map_or_else(
                || left.contains(&self.points[b].image),
                |right| right.iter().any(|image| left.contains(image)),
            );
            if overlaps {
                return;
            }
        } else if self.points[a].image == self.points[b].image {
            return;
        }
        let right = self.images.remove(&b);
        let left = self
            .images
            .entry(a)
            .or_insert_with(|| HashSet::from([self.points[a].image]));
        if let Some(right) = right {
            left.extend(right);
        } else {
            left.insert(self.points[b].image);
        }
        self.parents[b] = a;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn schedules_each_stereo_local_and_keyframe_pair_once() {
        for frames in [0, 1, 2, 16, 17, 31, 34] {
            let actual = image_pairs(frames);
            let mut expected: Vec<_> = (0..frames).map(|i| [2 * i, 2 * i + 1]).collect();
            for a in 0..frames {
                for b in a + 1..frames {
                    if b - a <= 15 || (a % 5 == 0 && b % 5 == 0) {
                        for side_a in 0..2 {
                            for side_b in 0..2 {
                                expected.push([2 * a + side_a, 2 * b + side_b]);
                            }
                        }
                    }
                }
            }
            assert_eq!(actual, expected);
        }
        assert_eq!(image_pairs(600).len(), 63_264);
        assert_eq!(image_pairs(601).len(), 63_793);
        assert_eq!(image_pairs(602).len(), 63_854);
    }
}
