use anyhow::Result;
use opencv::{
    core::{Mat, Point2f},
    prelude::*,
};
use rayon::prelude::*;

const MIN_DISPARITY: i32 = 2;

#[derive(Clone, Copy, clap::ValueEnum, Default)]
pub enum Backend {
    #[default]
    Auto,
    Cpu,
    Metal,
}

#[cfg(target_os = "macos")]
#[path = "metal.rs"]
mod metal_backend;

pub(super) enum Matcher {
    Cpu,
    #[cfg(target_os = "macos")]
    Metal(metal_backend::MetalMatcher),
}

impl Matcher {
    pub fn new(backend: Backend, width: i32, height: i32) -> Result<Self> {
        #[cfg(target_os = "macos")]
        if matches!(backend, Backend::Auto | Backend::Metal) {
            match metal_backend::MetalMatcher::new(width, height) {
                Ok(matcher) => return Ok(Self::Metal(matcher)),
                Err(error) if matches!(backend, Backend::Metal) => return Err(error),
                Err(error) => eprintln!("Metal unavailable, using CPU: {error}"),
            }
        }
        #[cfg(not(target_os = "macos"))]
        {
            let _ = (width, height);
            anyhow::ensure!(!matches!(backend, Backend::Metal), "Metal requires macOS");
        }
        Ok(Self::Cpu)
    }

    pub fn name(&self) -> &'static str {
        match self {
            Self::Cpu => "cpu",
            #[cfg(target_os = "macos")]
            Self::Metal(_) => "metal",
        }
    }

    pub fn guesses(
        &self,
        images: [&Mat; 2],
        corners: &[Point2f],
        principal_offset: Point2f,
        max_disparity: i32,
    ) -> Result<Vec<(usize, Point2f)>> {
        if corners.is_empty() {
            return Ok(Vec::new());
        }
        let positions: Vec<_> = corners
            .iter()
            .map(|p| {
                [
                    p.x.round() as i32,
                    p.y.round() as i32,
                    (p.x + principal_offset.x).round() as i32,
                    (p.y + principal_offset.y).round() as i32,
                ]
            })
            .collect();
        let count = (max_disparity - MIN_DISPARITY + 1).max(1) as usize;
        let (left, right) = (images[0].data_bytes()?, images[1].data_bytes()?);
        let width = images[0].cols();
        let height = images[0].rows();
        let scores = match self {
            Self::Cpu => {
                let mut scores = vec![-1.0; positions.len() * count];
                scores
                    .par_chunks_mut(count)
                    .zip(&positions)
                    .for_each(|(scores, &p)| {
                        cpu_scores(left, right, width, height, p, scores);
                    });
                scores
            }
            #[cfg(target_os = "macos")]
            Self::Metal(matcher) => matcher.scores(left, right, &positions, count)?,
        };

        let mut guesses = Vec::new();
        for (index, (position, row)) in positions
            .into_iter()
            .zip(scores.chunks_exact(count))
            .enumerate()
        {
            let (mut best, mut score) = (0, -1.0);
            for (index, &candidate) in row.iter().enumerate() {
                if candidate > score {
                    (best, score) = (index, candidate);
                }
            }
            let other = row
                .iter()
                .enumerate()
                .filter(|(index, _)| best.abs_diff(*index) > 3)
                .map(|(_, &v)| v)
                .fold(-1.0_f32, f32::max);
            if score >= 0.78 && score - other >= 0.035 {
                guesses.push((
                    index,
                    Point2f::new(
                        (position[2] - MIN_DISPARITY - best as i32) as f32,
                        position[3] as f32,
                    ),
                ));
            }
        }
        Ok(guesses)
    }
}

// Normalized cross-correlation over a 5x5 grid sampled from a 9x9 patch.
// The CPU and Metal versions use the same integer sums.
fn cpu_scores(
    left: &[u8],
    right: &[u8],
    width: i32,
    height: i32,
    [x, y, xr, yr]: [i32; 4],
    scores: &mut [f32],
) {
    let in_bounds = |x, y| x >= 4 && x < width - 4 && y >= 4 && y < height - 4;
    if !in_bounds(x, y) || yr < 4 || yr >= height - 4 {
        return;
    }
    let offsets = [-4, -2, 0, 2, 4];
    let mut patch = [0; 25];
    let mut sum_l = 0;
    let mut square_l = 0;
    for (row, dy) in offsets.into_iter().enumerate() {
        for (col, dx) in offsets.into_iter().enumerate() {
            let a = i32::from(left[((y + dy) * width + x + dx) as usize]);
            patch[5 * row + col] = a;
            sum_l += a;
            square_l += a * a;
        }
    }
    let variance_l = 25 * square_l - sum_l * sum_l;
    if variance_l < 100 {
        return;
    }
    for (index, score) in scores.iter_mut().enumerate() {
        let x = xr - MIN_DISPARITY - index as i32;
        if !in_bounds(x, yr) {
            continue;
        }
        let (mut sum_r, mut square_r, mut dot) = (0, 0, 0);
        for (row, dy) in offsets.into_iter().enumerate() {
            for (col, dx) in offsets.into_iter().enumerate() {
                let b = i32::from(right[((yr + dy) * width + x + dx) as usize]);
                sum_r += b;
                square_r += b * b;
                dot += patch[5 * row + col] * b;
            }
        }
        let variance_r = 25 * square_r - sum_r * sum_r;
        if variance_r >= 100 {
            *score =
                (25 * dot - sum_l * sum_r) as f32 / (variance_l as f32 * variance_r as f32).sqrt();
        }
    }
}
