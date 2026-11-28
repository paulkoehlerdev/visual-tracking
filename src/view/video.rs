use std::{
    io::{BufRead, BufReader},
    path::{Path, PathBuf},
    process::{Command, Stdio},
    sync::mpsc::{self, Receiver, SyncSender},
    thread,
};

use anyhow::{Context, Result, ensure};
use image::Pixel;
use macroquad::prelude::*;

use super::{
    highlight::FrameHighlights,
    scene::{LEFT, RIGHT},
    ui::{CANVAS, MUTED, OBSERVED, Typography, fill},
};

pub(super) const CAMERA_FILES: [&str; 2] = ["left.mp4", "right.mp4"];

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
        ty: &Typography,
        area: Rect,
        frame: usize,
        image_size: Vec2,
        highlights: FrameHighlights<'_>,
        grayscale: bool,
    ) {
        const LABEL: f32 = 21.0;
        const GAP: f32 = 16.0;
        const PADDING: f32 = 14.0;

        let streams = self.streams.get_or_insert_with(|| {
            CAMERA_FILES.map(|file| Stream::open(self.recording.join(file), self.frame_count))
        });
        let aspect = image_size.x / image_size.y;
        let max_height = (area.h - GAP) * 0.5 - LABEL - PADDING;
        let width = (area.w - 2.0 * PADDING).min(max_height * aspect);
        let height = width / aspect;
        let stack = 2.0 * (LABEL + height) + GAP;
        let x = area.center().x - width * 0.5;
        let mut y = area.y + (area.h - stack) * 0.5;
        for (side, (stream, (name, color))) in streams
            .iter_mut()
            .zip([("Left", LEFT), ("Right", RIGHT)])
            .enumerate()
        {
            draw_circle(x + 3.0, y + 7.0, 3.0, color);
            ty.label(name, x + 13.0, y + 7.0, 12, MUTED);
            if let Some(image) =
                stream.draw(ty, Rect::new(x, y + LABEL, width, height), frame, grayscale)
            {
                for observation in highlights.observations {
                    if let Some(([x, y], opacity)) =
                        observation.pixel(side, highlights.playback_time)
                        && opacity > 0.0
                        && let Some(point) = video_point(vec2(x, y), image_size, image)
                    {
                        draw_circle(
                            point.x,
                            point.y,
                            2.6,
                            Color {
                                a: opacity,
                                ..CANVAS
                            },
                        );
                        draw_circle(
                            point.x,
                            point.y,
                            1.65,
                            Color {
                                a: opacity,
                                ..OBSERVED
                            },
                        );
                    }
                }
            }
            y += LABEL + height + GAP;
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
    displayed: Option<DisplayedFrame>,
    error: Option<&'static str>,
}

struct DisplayedFrame {
    index: usize,
    grayscale: bool,
    texture: Texture2D,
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
            displayed: None,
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

    fn draw(&mut self, ty: &Typography, area: Rect, frame: usize, grayscale: bool) -> Option<Rect> {
        self.select(frame, grayscale);
        if let Some(displayed) = &self.displayed
            && displayed.index == frame
            && displayed.grayscale == grayscale
        {
            let texture = &displayed.texture;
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
            fill(area, CANVAS);
            let message = self.error.unwrap_or("Loading frame…");
            let center = area.center();
            ty.text(
                message,
                center.x - ty.width(message, 12) * 0.5,
                center.y,
                12,
                MUTED,
            );
            None
        }
    }

    fn select(&mut self, index: usize, grayscale: bool) {
        if self
            .displayed
            .as_ref()
            .is_some_and(|frame| frame.index == index && frame.grayscale == grayscale)
        {
            return;
        }
        if let Some(bytes) = self.frames.get(index).filter(|bytes| !bytes.is_empty()) {
            match Image::from_file_with_format(bytes, Some(image::ImageFormat::Jpeg)) {
                Ok(mut image) => {
                    if grayscale {
                        grayscale_preview(&mut image);
                    }
                    if let Some(frame) = &mut self.displayed
                        && frame.texture.width() == f32::from(image.width)
                        && frame.texture.height() == f32::from(image.height)
                    {
                        frame.texture.update(&image);
                        frame.index = index;
                        frame.grayscale = grayscale;
                    } else {
                        self.displayed = Some(DisplayedFrame {
                            index,
                            grayscale,
                            texture: Texture2D::from_image(&image),
                        });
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

fn grayscale_preview(image: &mut Image) {
    for pixel in image.get_image_data_mut() {
        let [luma] = image::Rgba(*pixel).to_luma().0;
        pixel[..3].fill(luma);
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
    fn grayscale_preview_converts_color_and_preserves_neutral_pixels_and_alpha() {
        let mut image = Image {
            width: 3,
            height: 1,
            bytes: vec![255, 0, 0, 255, 0, 255, 0, 177, 92, 92, 92, 128],
        };
        grayscale_preview(&mut image);
        assert_eq!(
            image.bytes,
            [54, 54, 54, 255, 182, 182, 182, 177, 92, 92, 92, 128]
        );
    }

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
