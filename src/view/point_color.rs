use std::{
    io::{BufRead, BufReader},
    path::{Path, PathBuf},
    process::{Command, Stdio},
    sync::mpsc::{self, Receiver},
    thread,
};

use anyhow::{Context, Result, ensure};

use super::{highlight::Observation, scene::Scene, video::CAMERA_FILES};

const BATCH_SIZE: usize = 1024;
type ColorBatch = Vec<(usize, [u8; 3])>;

struct Sample {
    landmark: usize,
    offset: usize,
}

pub(super) fn load(scene: &Scene, recording: PathBuf) -> Option<Receiver<ColorBatch>> {
    let observations = scene.observations.as_ref()?;
    let size = [scene.image_size.x as usize, scene.image_size.y as usize];
    let point_count = scene.points.len();
    let plans = [0, 1].map(|side| requests(observations, side, size, point_count));
    let (send, receive) = mpsc::channel();
    thread::Builder::new()
        .name("landmark colors".into())
        .spawn(move || {
            let mut sampled = vec![false; point_count];
            for (file, mut plan) in CAMERA_FILES.into_iter().zip(plans) {
                // Prefer the left camera. Only sample the right camera for uncolored points.
                for frame in &mut plan {
                    frame.retain(|sample| !sampled[sample.landmark]);
                }
                let Some(last) = plan.iter().rposition(|frame| !frame.is_empty()) else {
                    continue;
                };
                let path = recording.join(file);
                if !path.is_file() {
                    continue;
                }
                let mut pending = Vec::with_capacity(BATCH_SIZE);
                let result = sample_video(&path, size, &plan[..=last], |landmark, rgb| {
                    sampled[landmark] = true;
                    pending.push((landmark, rgb));
                    if pending.len() == BATCH_SIZE {
                        let _ = send.send(std::mem::replace(
                            &mut pending,
                            Vec::with_capacity(BATCH_SIZE),
                        ));
                    }
                });
                if !pending.is_empty() {
                    let _ = send.send(pending);
                }
                if let Err(error) = result {
                    eprintln!("Landmark colors from {}: {error:#}", path.display());
                }
            }
        })
        .map_err(|error| eprintln!("Cannot start loading landmark colors: {error}"))
        .ok()?;
    Some(receive)
}

fn requests(
    observations: &[Vec<Observation>],
    side: usize,
    size: [usize; 2],
    point_count: usize,
) -> Vec<Vec<Sample>> {
    let mut seen = vec![false; point_count];
    observations
        .iter()
        .map(|frame| {
            frame
                .iter()
                .filter_map(|observation| {
                    let row = &observation.measurement;
                    let landmark = row.landmark_index;
                    if seen[landmark] {
                        return None;
                    }
                    let offset = pixel_offset(row.pixel(side)?, size)?;
                    seen[landmark] = true;
                    Some(Sample { landmark, offset })
                })
                .collect()
        })
        .collect()
}

fn pixel_offset([x, y]: [f32; 2], [width, height]: [usize; 2]) -> Option<usize> {
    if !(0.0..width as f32).contains(&x) || !(0.0..height as f32).contains(&y) {
        return None;
    }
    let column = (x.round() as usize).min(width - 1);
    let row = (y.round() as usize).min(height - 1);
    row.checked_mul(width)?.checked_add(column)?.checked_mul(3)
}

fn sample_video(
    path: &Path,
    size: [usize; 2],
    plan: &[Vec<Sample>],
    emit: impl FnMut(usize, [u8; 3]),
) -> Result<()> {
    // PPM keeps the decoded frame dimensions alongside the full-resolution RGB bytes.
    let mut child = Command::new("ffmpeg")
        .args([
            "-nostdin",
            "-v",
            "error",
            "-xerror",
            "-threads",
            "2",
            "-filter_threads",
            "1",
            "-i",
        ])
        .arg(path)
        .args([
            "-map",
            "0:v:0",
            "-an",
            "-fps_mode",
            "passthrough",
            "-frames:v",
            &plan.len().to_string(),
            "-c:v",
            "ppm",
            "-f",
            "image2pipe",
            "pipe:1",
        ])
        .stdout(Stdio::piped())
        .spawn()
        .context("starting FFmpeg for RGB sampling")?;
    let reader = BufReader::new(child.stdout.take().expect("piped FFmpeg output"));
    let result = read_samples(reader, size, plan, emit);
    if result.is_err() {
        let _ = child.kill();
    }
    let status = child.wait()?;
    result?;
    ensure!(status.success(), "FFmpeg could not finish RGB sampling");
    Ok(())
}

fn read_samples(
    mut reader: impl BufRead,
    [width, height]: [usize; 2],
    plan: &[Vec<Sample>],
    mut emit: impl FnMut(usize, [u8; 3]),
) -> Result<()> {
    let frame_bytes = width
        .checked_mul(height)
        .and_then(|pixels| pixels.checked_mul(3))
        .context("RGB frame dimensions are too large")?;
    let dimensions = format!("{width} {height}");
    let mut pixels = Vec::new();
    let mut line = String::new();
    for (frame, samples) in plan.iter().enumerate() {
        for expected in ["P6", &dimensions, "255"] {
            line.clear();
            reader.read_line(&mut line)?;
            ensure!(
                line.trim_end() == expected,
                "RGB frame {} is missing or has unexpected dimensions or format",
                frame + 1
            );
        }
        if pixels.is_empty() {
            pixels.try_reserve_exact(frame_bytes)?;
            pixels.resize(frame_bytes, 0);
        }
        reader
            .read_exact(&mut pixels)
            .with_context(|| format!("reading RGB frame {}", frame + 1))?;
        for sample in samples {
            let offset = sample.offset;
            emit(
                sample.landmark,
                [pixels[offset], pixels[offset + 1], pixels[offset + 2]],
            );
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn samples_native_rgb_in_video_frame_order() -> Result<()> {
        let mut stream = Vec::new();
        for pixels in [[90, 1, 2, 3, 4, 100], [20, 140, 50, 80, 220, 60]] {
            stream.extend_from_slice(b"P6\n2 1\n255\n");
            stream.extend_from_slice(&pixels);
        }
        let plan = [
            vec![Sample {
                landmark: 1,
                offset: pixel_offset([1.75, 0.0], [2, 1]).unwrap(),
            }],
            vec![Sample {
                landmark: 0,
                offset: pixel_offset([0.0, 0.0], [2, 1]).unwrap(),
            }],
        ];
        let mut colors = [None; 3];
        read_samples(stream.as_slice(), [2, 1], &plan, |landmark, rgb| {
            colors[landmark] = Some(rgb);
        })?;
        assert_eq!(colors, [Some([20, 140, 50]), Some([3, 4, 100]), None]);
        assert!(read_samples(stream.as_slice(), [1, 2], &plan, |_, _| {}).is_err());
        assert_eq!(pixel_offset([2.0, 0.0], [2, 1]), None);
        Ok(())
    }
}
