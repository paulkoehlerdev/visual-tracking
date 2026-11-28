//! Subpixel alignment of a landmark's SIFT measurements to a common grayscale patch.
use nalgebra::{Matrix2, Point3, SMatrix, SVector, Vector2, Vector3};
use opencv::core::Point2f;
use rayon::prelude::*;

use super::{Calibration, Landmark, Pose};

pub(super) struct Images {
    pub width: usize,
    pub height: usize,
    pub planes: Vec<Vec<u8>>,
}

#[derive(Default)]
pub(super) struct Stats {
    pub refined: usize,
    pub kept: usize,
    pub shift_sum: f64,
}

const RADIUS: i32 = 5;
const WIDTH: usize = (2 * RADIUS + 1) as usize;
const N: usize = WIDTH * WIDTH;
type Gradient = SVector<f64, 6>;
type Hessian = SMatrix<f64, 6, 6>;

impl Images {
    fn sample(&self, image: usize, x: f64, y: f64) -> f64 {
        let (ix, iy) = (x as usize, y as usize);
        let (fx, fy) = (x - ix as f64, y - iy as f64);
        let plane = &self.planes[image];
        let index = ix + self.width * iy;
        let top = f64::from(plane[index]) * (1.0 - fx) + f64::from(plane[index + 1]) * fx;
        let bottom = f64::from(plane[index + self.width]) * (1.0 - fx)
            + f64::from(plane[index + self.width + 1]) * fx;
        top * (1.0 - fy) + bottom * fy
    }

    fn inside(&self, p: Vector2<f64>, margin: Vector2<f64>) -> bool {
        p.x >= margin.x
            && p.x < self.width as f64 - 1.0 - margin.x
            && p.y >= margin.y
            && p.y < self.height as f64 - 1.0 - margin.y
    }
}

fn offset(i: usize) -> Vector2<f64> {
    Vector2::new(
        (i % WIDTH) as f64 - f64::from(RADIUS),
        (i / WIDTH) as f64 - f64::from(RADIUS),
    )
}

struct Patch {
    values: [f64; N],
    centered_gradients: [Gradient; N],
    hessian_inverse: Hessian,
    energy: f64,
}

impl Patch {
    fn read(images: &Images, image: usize, center: Vector2<f64>) -> Option<Self> {
        if !images.inside(center, Vector2::repeat(f64::from(RADIUS + 1))) {
            return None;
        }
        let mut values = [0.0; N];
        let mut gradients = [Gradient::zeros(); N];
        for i in 0..N {
            let d = offset(i);
            let p = center + d;
            values[i] = images.sample(image, p.x, p.y);
            let gx =
                (images.sample(image, p.x + 1.0, p.y) - images.sample(image, p.x - 1.0, p.y)) * 0.5;
            let gy =
                (images.sample(image, p.x, p.y + 1.0) - images.sample(image, p.x, p.y - 1.0)) * 0.5;
            gradients[i] = Gradient::new(gx, gy, gx * d.x, gy * d.x, gx * d.y, gy * d.y);
        }
        let mean = values.iter().sum::<f64>() / N as f64;
        values.iter_mut().for_each(|v| *v -= mean);
        let energy = values.iter().map(|v| v * v).sum::<f64>();
        if energy < 16.0 * N as f64 {
            return None;
        }

        // Eliminate additive brightness and gain from the normal equations.
        let mean_gradient = gradients.iter().sum::<Gradient>() / N as f64;
        let intensity_gradient = values
            .iter()
            .zip(&gradients)
            .map(|(v, g)| *g * *v)
            .sum::<Gradient>()
            / energy;
        for (g, v) in gradients.iter_mut().zip(values) {
            *g -= mean_gradient + intensity_gradient * v;
        }
        let mut hessian = gradients.iter().map(|g| g * g.transpose()).sum::<Hessian>();
        if hessian
            .fixed_view::<2, 2>(0, 0)
            .symmetric_eigen()
            .eigenvalues
            .min()
            < 50.0
        {
            return None;
        }
        // Favor the projection's local affine warp where the patch weakly constrains shearing.
        let affine_penalty = (0.04 * energy).max(300.);
        for axis in 2..6 {
            hessian[(axis, axis)] += affine_penalty;
        }
        Some(Self {
            values,
            centered_gradients: gradients,
            energy,
            hessian_inverse: hessian.cholesky()?.inverse(),
        })
    }

    fn align(
        &self,
        images: &Images,
        image: usize,
        seed: Vector2<f64>,
        initial_warp: Matrix2<f64>,
    ) -> Option<Vector2<f64>> {
        let mut center = seed;
        let mut warp = initial_warp;
        let mut old_correlation = -1.0;
        for _ in 0..12 {
            let margin =
                Vector2::new(warp.row(0).abs().sum(), warp.row(1).abs().sum()) * f64::from(RADIUS);
            if !images.inside(center, margin)
                || (center - seed).norm_squared() > 2.5 * 2.5
                || (warp - initial_warp).norm_squared() > 0.2
            {
                return None;
            }
            let mut sum = 0.;
            let mut squared = 0.;
            let mut cross = 0.;
            let mut gradient = Gradient::zeros();
            for i in 0..N {
                let p = center + warp * offset(i);
                let v = images.sample(image, p.x, p.y);
                sum += v;
                squared += v * v;
                cross += self.values[i] * v;
                gradient += self.centered_gradients[i] * v;
            }
            let gain = cross / self.energy;
            let correlation = cross / ((squared - sum * sum / N as f64) * self.energy).sqrt();
            if !(0.45..2.2).contains(&gain)
                || !correlation.is_finite()
                || correlation < 0.7
                || correlation + 0.03 < old_correlation
            {
                return None;
            }
            let step = self.hessian_inverse * gradient / gain;
            let shift = warp * step.fixed_rows::<2>(0);
            let deformation = Matrix2::new(step[2], step[4], step[3], step[5]);
            if shift.norm_squared() < 0.0009 && deformation.norm_squared() < 0.00009 {
                return (correlation >= 0.93).then_some(center);
            }
            center -= shift;
            warp -= warp * deformation;
            old_correlation = correlation;
        }
        None
    }
}

struct View {
    camera_from_world: Pose,
    image: usize,
    seed: Vector2<f64>,
}

impl View {
    fn warp_to(
        &self,
        other: &View,
        world: Point3<f64>,
        focal: Vector2<f64>,
    ) -> Option<Matrix2<f64>> {
        let source_depth = (self.camera_from_world * world).z;
        let target_point = other.camera_from_world * world;
        if source_depth <= 0.01 || target_point.z <= 0.01 {
            return None;
        }
        let rotation = (other.camera_from_world.rotation
            * self.camera_from_world.rotation.inverse())
        .to_rotation_matrix();
        let normalized = target_point.coords.xy() / target_point.z;
        // Differentiate the reprojection of a frontoparallel patch at its landmark depth.
        let mut warp = Matrix2::from_fn(|row, col| {
            (rotation[(row, col)] - normalized[row] * rotation[(2, col)]) * focal[row] / focal[col]
        });
        warp *= source_depth / target_point.z;
        (warp.determinant() > 0.25 && warp.determinant() < 4.0 && warp.norm_squared() < 6.0)
            .then_some(warp)
    }
}

pub(super) fn refine(
    calibration: &Calibration,
    images: &Images,
    poses: &[Option<Pose>],
    landmarks: &mut [Landmark],
    sigma: Option<f64>,
) -> Stats {
    let baseline = calibration.baseline().unwrap_or_default();
    let focal = Vector2::new(calibration.left.fx, calibration.left.fy);
    let sigma = sigma.filter(|v| v.is_finite() && *v > 0.0);
    landmarks
        .par_iter_mut()
        .map(|lm| {
            let mut views = Vec::new();
            for (i, observation) in lm.observations.iter().enumerate() {
                let Some(pose) = poses[observation.frame] else {
                    continue;
                };
                for (side, pixel) in observation.pixels.iter().enumerate() {
                    let Some(pixel) = pixel else {
                        continue;
                    };
                    let mut camera_from_world = pose.inverse();
                    camera_from_world.translation.vector -= Vector3::x() * (side as f64 * baseline);
                    views.push((
                        i,
                        side,
                        View {
                            camera_from_world,
                            image: 2 * observation.frame + side,
                            seed: Vector2::new(f64::from(pixel.x), f64::from(pixel.y)),
                        },
                    ));
                }
            }
            let mut stats = Stats {
                kept: views.len(),
                ..Default::default()
            };
            // The middle observation is close in viewing direction to both ends of most tracks.
            let a = views.len() / 2;
            let Some((_, _, anchor)) = views.get(a) else {
                return stats;
            };
            let Some(patch) = Patch::read(images, anchor.image, anchor.seed) else {
                return stats;
            };
            for (j, (i, side, target)) in views.iter().enumerate() {
                if a == j {
                    continue;
                }
                let Some(warp) = anchor.warp_to(target, lm.world, focal) else {
                    continue;
                };
                let Some(measured) = patch.align(images, target.image, target.seed, warp) else {
                    continue;
                };
                lm.observations[*i].pixels[*side] =
                    Some(Point2f::new(measured.x as f32, measured.y as f32));
                if let Some(sigma) = sigma {
                    lm.observations[*i].pixel_sigma[*side] = sigma;
                }
                stats.refined += 1;
                stats.kept -= 1;
                stats.shift_sum += (measured - target.seed).norm();
            }
            stats
        })
        .reduce(Stats::default, |a, b| Stats {
            kept: a.kept + b.kept,
            refined: a.refined + b.refined,
            shift_sum: a.shift_sum + b.shift_sum,
        })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn aligns_a_subpixel_translation_with_an_exposure_change() {
        let texture = |x: f64, y: f64| {
            (58.0 * (0.4 * x + 0.15 * y).sin()
                + 45.0 * (0.2 * x - 0.55 * y).cos()
                + 18.0 * (0.4 * y).sin())
                / 1.2
        };
        let mut images = Images {
            width: 40,
            height: 40,
            planes: Vec::new(),
        };
        for (dx, dy, gain, bias) in [(0., 0., 1., 120.), (0.62, -0.38, 0.76, 135.)] {
            images.planes.push(
                (0..40 * 40)
                    .map(|i| {
                        (bias + gain * texture((i % 40) as f64 - dx, (i / 40) as f64 - dy)).round()
                            as u8
                    })
                    .collect(),
            );
        }
        let center = Vector2::new(21., 20.);
        let patch = Patch::read(&images, 0, center).unwrap();
        let found = patch
            .align(&images, 1, center, Matrix2::identity())
            .unwrap();
        assert!(
            (found - center - Vector2::new(0.62, -0.38)).norm() < 0.09,
            "{found:?}"
        );
        assert!(
            patch
                .align(&images, 1, Vector2::new(1., 1.), Matrix2::identity())
                .is_none()
        );
    }
}
