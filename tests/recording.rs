#![cfg(feature = "tracking")]

use std::{
    fs,
    io::Write,
    path::Path,
    process::{Command, Stdio},
};

use anyhow::{Result, ensure};
use visual_tracking::{score, tracking::run};

const WIDTH: usize = 256;
const HEIGHT: usize = 192;
const FRAMES: usize = 12;

#[test]
fn tracks_across_a_one_frame_gap_regardless_of_folder_name() -> Result<()> {
    let temp = tempfile::tempdir()?;
    let recording = temp.path().join("seq05");
    let output = temp.path().join("output");
    fs::create_dir(&recording)?;
    write_calibration(&recording)?;
    let mut timestamps = String::from("timestamp_ms\n");
    for frame in 0..FRAMES {
        timestamps.push_str(&format!("{}.123\n", frame * 33));
    }
    fs::write(recording.join("timestamps.csv"), timestamps)?;
    make_video(&recording.join("left.mp4"), false, 0, "0", &[7, 8])?;
    make_video(&recording.join("right.mp4"), true, 0, "0", &[7])?;

    let result = run(&recording, &output)?;
    assert_eq!(result.frames, FRAMES);
    assert_eq!(result.interpolated, 1);
    assert!(!result.stereo_capture_timestamps);
    assert_eq!(result.gyro_constraints, 0);

    let trajectory = score::read(&output.join("trajectory.txt"))?;
    assert_eq!(trajectory.len(), FRAMES);
    for (i, row) in trajectory.iter().enumerate() {
        assert_eq!(row.timestamp_ms, (i * 33) as f64 + 0.123);
    }
    let status = fs::read_to_string(output.join("pose_status.csv"))?;
    let mut status = status.lines();
    assert_eq!(status.next(), Some("timestamp_ms,source"));
    assert!(
        status.eq(trajectory.iter().enumerate().map(|(frame, sample)| {
            let source = if frame == 7 {
                "interpolated"
            } else {
                "tracked"
            };
            format!("{},{source}", sample.timestamp_ms)
        }))
    );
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
    let mut observations = csv::Reader::from_path(output.join("observations.csv"))?;
    assert!(observations.headers()?.iter().eq([
        "frame_index",
        "landmark_index",
        "left_x_px",
        "left_y_px",
        "right_x_px",
        "right_y_px",
        "sift",
    ]));
    let mut per_point = vec![0; result.points];
    let mut seen = std::collections::HashSet::new();
    type CsvRow = (
        usize,
        usize,
        Option<f32>,
        Option<f32>,
        Option<f32>,
        Option<f32>,
        bool,
    );
    let mut saw_right_only_frame = false;
    for row in observations.deserialize::<CsvRow>() {
        let (frame, point, left_x, left_y, right_x, right_y, sift) = row?;
        assert!(frame < FRAMES && point < result.points);
        assert!(seen.insert((frame, point)));
        assert!(sift);
        assert_ne!(frame, 7);
        if frame == 8 {
            assert!(left_x.is_none() && left_y.is_none());
            assert!(right_x.is_some() && right_y.is_some());
            saw_right_only_frame = true;
        } else if let (Some(lx), Some(ly), Some(rx), Some(ry)) = (left_x, left_y, right_x, right_y)
        {
            assert!(
                lx > rx && (ly - ry).abs() < 2.5,
                "frame {frame}, point {point}: ({lx}, {ly}) and ({rx}, {ry})"
            );
        }
        per_point[point] += 1;
    }
    assert!(per_point.iter().all(|&count| count >= 2));
    assert!(saw_right_only_frame);
    let sift_cloud = fs::read_to_string(output.join("sift_pointcloud.ply"))?;
    assert_eq!(sift_cloud, cloud);
    // The same images must produce the same pose estimates under another sequence ID.
    let renamed = temp.path().join("seq08");
    let renamed_output = temp.path().join("renamed-output");
    fs::rename(&recording, &renamed)?;
    run(&renamed, &renamed_output)?;
    assert_eq!(
        fs::read(output.join("trajectory.txt"))?,
        fs::read(renamed_output.join("trajectory.txt"))?
    );
    Ok(())
}

#[test]
fn rejects_same_count_videos_with_different_presentation_timestamps() -> Result<()> {
    let temp = tempfile::tempdir()?;
    write_calibration(temp.path())?;
    let mut timestamps = String::from("timestamp_ms\n");
    for frame in 0..FRAMES {
        timestamps.push_str(&format!("{}\n", 33 * frame));
    }
    fs::write(temp.path().join("timestamps.csv"), timestamps)?;
    make_video(&temp.path().join("left.mp4"), false, 0, "0", &[])?;
    make_video(&temp.path().join("right.mp4"), true, 1, "0.033333", &[])?;

    let output = temp.path().join("output");
    let error = run(temp.path(), &output).err().unwrap();
    assert!(
        error
            .to_string()
            .contains("stereo video presentation timestamp skew"),
        "{error:#}"
    );
    assert!(!output.exists());
    Ok(())
}

#[test]
fn validates_capture_timestamps_even_if_video_timestamps_are_equal() -> Result<()> {
    let temp = tempfile::tempdir()?;
    write_calibration(temp.path())?;
    make_video(&temp.path().join("left.mp4"), false, 0, "0", &[])?;
    let right = temp.path().join("right.mp4");
    make_video(&right, true, 1, "0", &[])?;
    let times = temp.path().join("timestamps.csv");
    let write_times = |shift: f64| {
        let mut timestamps = String::from("timestamp_ms,right_timestamp_ms\n");
        for frame in 0..FRAMES {
            let left = frame as f64 * 1000.0 / 30.0 + 527.0;
            timestamps.push_str(&format!("{left:.3},{:.3}\n", left + shift));
        }
        fs::write(&times, timestamps)
    };
    write_times(1000.0 / 30.0)?;
    let output = temp.path().join("output");
    let error = run(temp.path(), &output).err().unwrap();
    assert!(
        error.to_string().contains("stereo capture timestamp skew"),
        "{error:#}"
    );
    assert!(!output.exists());

    fs::remove_file(&right)?;
    make_video(&right, true, 0, "0", &[])?;
    write_times(0.25)?;
    let result = run(temp.path(), &output)?;
    assert!(result.stereo_capture_timestamps);
    assert_eq!(result.interpolated, 0);
    assert_eq!(result.frames, FRAMES);
    assert_eq!(
        score::read(&output.join("trajectory.txt"))?[0].timestamp_ms,
        527.0
    );
    Ok(())
}

fn write_calibration(folder: &Path) -> Result<()> {
    let camera = serde_json::json!({ "width": WIDTH, "height": HEIGHT, "fx": 200, "fy": 200, "cx": 128, "cy": 96 });
    fs::write(
        folder.join("calibration.json"),
        serde_json::json!({
            "left": camera, "right": camera, "baseline_m": 0.05,
        })
        .to_string(),
    )?;
    Ok(())
}

fn make_video(
    path: &Path,
    right: bool,
    frame_offset: usize,
    pts_offset: &str,
    blank_frames: &[usize],
) -> Result<()> {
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
            "-output_ts_offset",
            pts_offset,
        ])
        .arg(path)
        .stdin(Stdio::piped())
        .spawn()?;

    let mut input = ffmpeg.stdin.take().unwrap();
    let mut pixels = vec![0; WIDTH * HEIGHT];
    for frame in frame_offset..frame_offset + FRAMES {
        if blank_frames.contains(&frame) {
            pixels.fill(128);
            input.write_all(&pixels)?;
            continue;
        }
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
