use std::{
    io::{BufRead, BufReader},
    path::{Path, PathBuf},
    process::{Command, Stdio},
    sync::mpsc::{self, Receiver, SyncSender},
    thread,
};

use anyhow::{Context, Result, ensure};
use macroquad::prelude::*;

use crate::observations::LandmarkObservation;

use super::{BACKGROUND, LEFT, LINE, MUTED, OBSERVED, PANEL, RIGHT, TEXT};

pub(super) struct Feed {
    recording: PathBuf,
    frame_count: usize,
    streams: Option<[Stream; 2]>,
}

impl Feed {
    pub fn new(recording: PathBuf, frame_count: usize) -> Self {
        Self {
            recording,
            frame_count,
            streams: None,
        }
    }

    pub fn poll(&mut self) {
        for stream in self.streams.as_mut().into_iter().flatten() {
            stream.poll();
        }
    }

    pub fn draw(
        &mut self,
        area: Rect,
        frame: usize,
        image_size: Vec2,
        observations: Option<&[&LandmarkObservation]>,
    ) {
        draw_rectangle(area.x, area.y, area.w, area.h, PANEL);
        draw_line(area.x, area.y, area.x, area.y + area.h, 1.0, LINE);
        let x = area.x + 18.0;
        draw_text("Camera video", x, area.y + 32.0, 23.0, TEXT);
        let details = observations.map_or_else(
            || "Rerun track for point overlays".to_owned(),
            |rows| format!("{} landmarks shown", rows.len()),
        );
        draw_text(&details, x, area.y + 51.0, 15.0, MUTED);
        let streams = self.streams.get_or_insert_with(|| {
            ["left.mp4", "right.mp4"]
                .map(|file| Stream::open(self.recording.join(file), self.frame_count))
        });
        let width = (area.w - 36.0).max(1.0);
        let height = (width * image_size.y / image_size.x).min(((area.h - 138.0) * 0.5).max(1.0));
        let mut y = area.y + 74.0;
        for (side, (stream, (name, color))) in streams
            .iter_mut()
            .zip([("Left camera", LEFT), ("Right camera", RIGHT)])
            .enumerate()
        {
            draw_circle(x + 4.0, y - 5.0, 3.0, color);
            draw_text(name, x + 15.0, y, 17.0, TEXT);
            if let Some(image) = stream.draw(Rect::new(x, y + 10.0, width, height), frame)
                && let Some(rows) = observations
            {
                for row in rows {
                    if let Some([x, y]) = row.pixel(side)
                        && let Some(point) = video_point(vec2(x, y), image_size, image)
                    {
                        draw_poly(point.x, point.y, 6, 2.8, 0.0, BACKGROUND);
                        draw_poly(point.x, point.y, 6, 1.9, 0.0, OBSERVED);
                    }
                }
            }
            y += height + 39.0;
        }
    }
}

fn video_point(pixel: Vec2, image_size: Vec2, image: Rect) -> Option<Vec2> {
    let center = pixel + Vec2::splat(0.5);
    (center.cmpge(Vec2::ZERO).all() && center.cmplt(image_size).all())
        .then(|| image.point() + center / image_size * image.size())
}

struct Stream {
    // Cache compressed frames by recording order so scrubbing and poses use the same index.
    frames: Vec<Vec<u8>>,
    incoming: Receiver<Result<Vec<u8>>>,
    texture: Option<(usize, Texture2D)>,
    error: Option<&'static str>,
}

impl Stream {
    fn open(path: PathBuf, frame_count: usize) -> Self {
        let missing = !path.is_file();
        let (send, incoming) = mpsc::sync_channel(16);
        let error = if missing {
            Some("Video file missing")
        } else {
            thread::Builder::new()
                .name("camera video".into())
                .spawn(move || {
                    if let Err(error) = decode(&path, frame_count, &send) {
                        let _ = send.send(Err(error));
                    }
                })
                .err()
                .map(|_| "Could not start video")
        };
        Self {
            frames: Vec::new(),
            incoming,
            texture: None,
            error,
        }
    }

    fn poll(&mut self) {
        for frame in self.incoming.try_iter().take(32) {
            match frame {
                Ok(bytes) => self.frames.push(bytes),
                Err(error) => {
                    eprintln!("Camera video: {error:#}");
                    self.error = Some("Video unavailable");
                }
            }
        }
    }

    fn draw(&mut self, area: Rect, frame: usize) -> Option<Rect> {
        self.select(frame);
        draw_rectangle(area.x, area.y, area.w, area.h, BACKGROUND);
        let image = if let Some((index, texture)) = &self.texture
            && *index == frame
        {
            let scale = (area.w / texture.width()).min(area.h / texture.height());
            let size = vec2(texture.width(), texture.height()) * scale;
            let origin = area.point() + (area.size() - size) * 0.5;
            draw_texture_ex(
                texture,
                origin.x,
                origin.y,
                WHITE,
                DrawTextureParams {
                    dest_size: Some(size),
                    ..Default::default()
                },
            );
            Some(Rect::new(origin.x, origin.y, size.x, size.y))
        } else {
            let message = self.error.unwrap_or("Loading frame…");
            draw_text(message, area.x + 10.0, area.y + 25.0, 15.0, MUTED);
            None
        };
        draw_rectangle_lines(area.x, area.y, area.w, area.h, 1.0, LINE);
        image
    }

    fn select(&mut self, index: usize) {
        if self
            .texture
            .as_ref()
            .is_some_and(|(frame, _)| *frame == index)
        {
            return;
        }
        if let Some(bytes) = self.frames.get(index).filter(|bytes| !bytes.is_empty()) {
            match Image::from_file_with_format(bytes, Some(image::ImageFormat::Jpeg)) {
                Ok(image) => {
                    if let Some((frame, texture)) = &mut self.texture
                        && texture.width() == f32::from(image.width)
                        && texture.height() == f32::from(image.height)
                    {
                        texture.update(&image);
                        *frame = index;
                    } else {
                        self.texture = Some((index, Texture2D::from_image(&image)));
                    }
                }
                Err(error) => {
                    eprintln!("Camera video frame {}: {error}", index + 1);
                    self.frames[index].clear();
                    self.error = Some("Could not decode frame");
                }
            }
        }
    }
}

fn decode(path: &Path, frame_count: usize, send: &SyncSender<Result<Vec<u8>>>) -> Result<()> {
    let mut child = Command::new("ffmpeg")
        .args(["-nostdin", "-v", "fatal", "-xerror", "-threads", "2", "-i"])
        .arg(path)
        .args([
            "-map",
            "0:v:0",
            "-vf",
            "scale=400:-2",
            "-fps_mode",
            "passthrough",
            "-frames:v",
            &frame_count.saturating_add(1).to_string(),
            "-c:v",
            "mjpeg",
            "-threads",
            "2",
            "-q:v",
            "5",
            "-f",
            "mpjpeg",
            "pipe:1",
        ])
        .stdout(Stdio::piped())
        .spawn()
        .context("starting FFmpeg. Install ffmpeg and put it on PATH to preview video")?;
    let reader = BufReader::new(child.stdout.take().context("missing FFmpeg output pipe")?);
    let result = read_frames(reader, frame_count, send)
        .with_context(|| format!("reading {}", path.display()));
    if !matches!(result, Ok(true)) {
        let _ = child.kill();
    }
    let status = child.wait()?;
    if result? {
        ensure!(
            status.success(),
            "FFmpeg could not decode {}",
            path.display()
        );
    }
    Ok(())
}

fn read_frames(
    mut reader: impl BufRead,
    frame_count: usize,
    send: &SyncSender<Result<Vec<u8>>>,
) -> Result<bool> {
    let mut header = String::new();
    let mut read = 0;
    loop {
        header.clear();
        if reader.read_line(&mut header)? == 0 {
            break;
        }
        ensure!(header.trim() == "--ffmpeg", "invalid video frame boundary");
        header.clear();
        if reader.read_line(&mut header)? == 0 {
            break;
        }
        ensure!(
            header.trim() == "Content-type: image/jpeg",
            "invalid frame type"
        );
        header.clear();
        reader.read_line(&mut header)?;
        let length: usize = header
            .trim()
            .strip_prefix("Content-length: ")
            .context("missing video frame length")?
            .parse()?;
        ensure!(
            (1..=2_000_000).contains(&length),
            "invalid video frame length"
        );
        ensure!(
            read < frame_count,
            "video has more frames than the trajectory"
        );
        header.clear();
        ensure!(
            reader.read_line(&mut header)? > 0 && header.trim().is_empty(),
            "invalid frame header"
        );
        let mut jpeg = vec![0; length];
        reader.read_exact(&mut jpeg)?;
        header.clear();
        ensure!(
            reader.read_line(&mut header)? > 0 && header.trim().is_empty(),
            "invalid frame separator"
        );
        read += 1;
        if send.send(Ok(jpeg)).is_err() {
            return Ok(false);
        }
    }
    ensure!(
        read == frame_count,
        "video has {read} frames, trajectory has {frame_count}"
    );
    Ok(true)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn maps_pixel_centers_into_the_displayed_image() {
        let size = vec2(960.0, 600.0);
        let image = Rect::new(852.0, 171.0, 288.0, 180.0);
        assert_eq!(
            video_point(vec2(479.5, 299.5), size, image),
            Some(vec2(996.0, 261.0))
        );
        assert_eq!(video_point(vec2(960.0, 10.0), size, image), None);
    }

    #[test]
    fn preserves_frame_order_and_rejects_a_short_stream() -> Result<()> {
        let frame = |payload: &str| {
            format!(
                "--ffmpeg\r\nContent-type: image/jpeg\r\nContent-length: {}\r\n\r\n{payload}\r\n",
                payload.len()
            )
        };
        let stream = format!("{}{}--ffmpeg\r\n", frame("first"), frame("second"));
        let (send, receive) = mpsc::sync_channel(2);
        assert!(read_frames(stream.as_bytes(), 2, &send)?);
        assert_eq!(receive.try_recv()??, b"first");
        assert_eq!(receive.try_recv()??, b"second");
        assert!(read_frames(stream.as_bytes(), 3, &send).is_err());
        Ok(())
    }
}
