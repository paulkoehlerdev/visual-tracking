use crate::observations::LandmarkObservation;

use super::scene::Frame;

const FADE_SECONDS: f64 = 0.09;

pub(super) struct Observation {
    pub measurement: LandmarkObservation,
    // Visibility for the landmark anywhere, in the left feed, and in the right feed.
    spans: [[f64; 2]; 3],
}

#[derive(Clone, Copy)]
pub(super) struct FrameHighlights<'a> {
    pub observations: &'a [Observation],
    pub playback_time: Option<f64>,
}

impl Observation {
    pub fn opacity(&self, time: Option<f64>) -> f32 {
        opacity(self.spans[0], time)
    }

    pub fn pixel(&self, side: usize, time: Option<f64>) -> Option<([f32; 2], f32)> {
        let pixel = self.measurement.pixel(side)?;
        Some((pixel, opacity(self.spans[side + 1], time)))
    }
}

pub(super) fn prepare(
    rows: Vec<Vec<LandmarkObservation>>,
    frames: &[Frame],
    landmark_count: usize,
) -> Vec<Vec<Observation>> {
    // frame_at switches at these midpoints. A run reaching the recording edge needs no fade there.
    let boundaries: Vec<_> = std::iter::once(f64::NEG_INFINITY)
        .chain(
            frames
                .windows(2)
                .map(|pair| pair[0].seconds.midpoint(pair[1].seconds)),
        )
        .chain(std::iter::once(f64::INFINITY))
        .collect();
    prepare_with_boundaries(rows, &boundaries, landmark_count)
}

fn prepare_with_boundaries(
    rows: Vec<Vec<LandmarkObservation>>,
    boundaries: &[f64],
    landmark_count: usize,
) -> Vec<Vec<Observation>> {
    let mut observations: Vec<Vec<_>> = rows
        .into_iter()
        .map(|frame| {
            frame
                .into_iter()
                .map(|measurement| Observation {
                    measurement,
                    spans: [[0.0; 2]; 3],
                })
                .collect()
        })
        .collect();
    let frame_count = observations.len();
    // Scan forward for the start of each run, then backward for the end.
    for edge in [0, 1] {
        let mut runs = vec![[None; 3]; landmark_count];
        for step in 0..frame_count {
            let frame = if edge == 0 {
                step
            } else {
                frame_count - 1 - step
            };
            for observation in &mut observations[frame] {
                let measurement = &observation.measurement;
                let visible = [
                    true,
                    measurement.pixel(0).is_some(),
                    measurement.pixel(1).is_some(),
                ];
                for (channel, visible) in visible.into_iter().enumerate() {
                    if !visible {
                        continue;
                    }
                    let run = &mut runs[measurement.landmark_index][channel];
                    let boundary = match *run {
                        Some((seen, boundary)) if step - seen <= 1 => boundary,
                        _ => boundaries[frame + edge],
                    };
                    *run = Some((step, boundary));
                    observation.spans[channel][edge] = boundary;
                }
            }
        }
    }
    observations
}

fn opacity([start, end]: [f64; 2], time: Option<f64>) -> f32 {
    let Some(time) = time else { return 1.0 };
    let t = ((time - start).min(end - time) / FADE_SECONDS).clamp(0.0, 1.0) as f32;
    t * t * (3.0 - 2.0 * t)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn row(frame_index: usize, left: bool, right: bool) -> LandmarkObservation {
        LandmarkObservation {
            frame_index,
            landmark_index: 0,
            left_x_px: left.then_some(10.0),
            left_y_px: left.then_some(20.0),
            right_x_px: right.then_some(11.0),
            right_y_px: right.then_some(21.0),
            #[cfg(feature = "tracking")]
            sift: true,
        }
    }

    #[test]
    fn fades_at_each_camera_boundary_while_the_landmark_stays_visible() {
        let observations = prepare_with_boundaries(
            vec![
                vec![row(0, true, false)],
                vec![row(1, true, true)],
                vec![row(2, false, true)],
                vec![row(3, false, true)],
            ],
            &[f64::NEG_INFINITY, 0.10, 0.20, 0.30, f64::INFINITY],
            1,
        );
        let point = &observations[1][0];
        assert_eq!(point.opacity(Some(0.15)), 1.0);
        assert_eq!(point.pixel(1, Some(0.10)), Some(([11.0, 21.0], 0.0)));
        let right_in = point.pixel(1, Some(0.13)).unwrap().1;
        assert!(right_in > 0.0 && right_in < 1.0);
        let left_out = point.pixel(0, Some(0.17)).unwrap().1;
        assert!(left_out > 0.0 && left_out < 1.0);
        assert_eq!(point.pixel(0, Some(0.20)), Some(([10.0, 20.0], 0.0)));
        assert_eq!(observations[2][0].pixel(0, Some(0.20)), None);
    }

    #[test]
    fn brief_observations_fade_during_playback_and_are_solid_when_paused() {
        let observations = prepare_with_boundaries(
            vec![
                vec![],
                vec![row(1, true, false)],
                vec![],
                vec![row(3, false, true)],
            ],
            &[f64::NEG_INFINITY, 0.10, 0.14, 0.24, f64::INFINITY],
            1,
        );
        let point = &observations[1][0];
        let peak = point.opacity(Some(0.12));
        assert!(peak > 0.0 && peak < 0.2);
        assert_eq!(point.opacity(Some(0.10)), 0.0);
        assert_eq!(point.opacity(Some(0.14)), 0.0);
        assert_eq!(point.opacity(None), 1.0);
        assert_eq!(point.pixel(0, None), Some(([10.0, 20.0], 1.0)));
        assert_eq!(observations[3][0].opacity(Some(0.24)), 0.0);
        assert_eq!(observations[3][0].opacity(Some(0.34)), 1.0);
    }
}
