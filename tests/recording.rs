#![cfg(feature = "tracking")]

use std::{
    fs,
    io::Write,
    path::Path,
    process::{Command, Stdio},
};

use anyhow::{Result, ensure};
use visual_tracking::{
    score,
    tracking::{Backend, run},
};

const WIDTH: usize = 256;
const HEIGHT: usize = 192;
const FRAMES: usize = 12;

#[test]
fn exports_a_pose_for_every_timestamp_and_a_point_cloud() -> Result<()> {
    let temp = tempfile::tempdir()?;
    let recording = temp.path().join("input");
    let output = temp.path().join("output");
    fs::create_dir(&recording)?;
    let camera = serde_json::json!({ "width": WIDTH, "height": HEIGHT, "fx": 200, "fy": 200, "cx": 128, "cy": 96 });
    fs::write(
        recording.join("calibration.json"),
        serde_json::json!({
            "left": camera, "right": camera, "baseline_m": 0.05,
        })
        .to_string(),
    )?;
    let mut timestamps = String::from("timestamp_ms\n");
    for frame in 0..FRAMES {
        timestamps.push_str(&format!("{}.123\n", frame * 33));
    }
    fs::write(recording.join("timestamps.csv"), timestamps)?;
    make_video(&recording.join("left.mp4"), false)?;
    make_video(&recording.join("right.mp4"), true)?;

    let result = run(&recording, &output, Backend::Cpu)?;
    assert_eq!(result.frames, FRAMES);
    assert_eq!(result.interpolated, 0);

    let trajectory = score::read(&output.join("trajectory.txt"))?;
    assert_eq!(trajectory.len(), FRAMES);
    for (i, row) in trajectory.iter().enumerate() {
        assert_eq!(row.timestamp_ms, (i * 33) as f64 + 0.123);
    }
    let ground_truth: Vec<_> = trajectory
        .iter()
        .enumerate()
        .map(|(i, row)| score::Sample {
            timestamp_ms: row.timestamp_ms,
            pose: score::Pose::translation(i as f64 * 0.00625, 0.0, 0.0),
        })
        .collect();
    let errors = score::evaluate(&ground_truth, &trajectory)?;
    assert!(errors.mean_position_m < 0.001, "{errors:?}");
    assert!(errors.mean_orientation_deg < 0.12, "{errors:?}");
    let cloud = fs::read_to_string(output.join("pointcloud.ply"))?;
    let (header, vertices) = cloud.split_once("end_header\n").unwrap();
    assert!(header.starts_with("ply\nformat ascii 1.0\n"));
    assert!(header.contains(&format!("element vertex {}\n", result.points)));
    assert!(result.points >= 20);
    assert_eq!(vertices.lines().count(), result.points);
    Ok(())
}

fn make_video(path: &Path, right: bool) -> Result<()> {
    let mut ffmpeg = Command::new("ffmpeg")
        .args([
            "-nostdin",
            "-v",
            "error",
            "-f",
            "rawvideo",
            "-pix_fmt",
            "gray",
            "-s",
            &format!("{WIDTH}x{HEIGHT}"),
            "-r",
            "30",
            "-i",
            "pipe:0",
            "-c:v",
            "libx264",
            "-crf",
            "0",
            "-pix_fmt",
            "yuv420p",
        ])
        .arg(path)
        .stdin(Stdio::piped())
        .spawn()?;

    let mut input = ffmpeg.stdin.take().unwrap();
    let mut pixels = vec![0; WIDTH * HEIGHT];
    for frame in 0..FRAMES {
        for (index, pixel) in pixels.iter_mut().enumerate() {
            let y = index / WIDTH;
            let disparity = 8 + 8 * (y / (HEIGHT / 3));
            let x = index % WIDTH + frame * (disparity / 8) + usize::from(right) * disparity;
            *pixel = texture(x, y);
        }
        input.write_all(&pixels)?;
    }
    drop(input);
    ensure!(
        ffmpeg.wait()?.success(),
        "ffmpeg could not encode the test recording"
    );
    Ok(())
}

fn texture(x: usize, y: usize) -> u8 {
    // Interpolate a repeatable grid of random intensities to make textured patches.
    let shade = |x, y| {
        let seed: u32 = x * 34613 + y * 50821 + 1277;
        ((seed ^ (seed >> 5)).wrapping_mul(0x9e37_79b9) >> 25) as usize
    };
    let (gx, gy) = ((x / 5) as u32, (y / 5) as u32);
    let (dx, dy) = (x % 5, y % 5);
    let top = shade(gx, gy) * (5 - dx) + shade(gx + 1, gy) * dx;
    let bottom = shade(gx, gy + 1) * (5 - dx) + shade(gx + 1, gy + 1) * dx;
    (32 + (top * (5 - dy) + bottom * dy) / 25) as u8
}
