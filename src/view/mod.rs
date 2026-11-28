mod cloud;
mod scene;
mod video;

use std::path::{Path, PathBuf};

use anyhow::Result;
use macroquad::prelude::*;

use self::{
    scene::{LEFT, PATH, RIGHT, Scene, Strokes},
    video::Feed,
};

const BACKGROUND: Color = color_u8!(13, 20, 31, 255);
const PANEL: Color = color_u8!(19, 29, 43, 255);
const LINE: Color = color_u8!(44, 62, 81, 255);
const MUTED: Color = color_u8!(153, 173, 194, 255);
const TEXT: Color = color_u8!(230, 240, 248, 255);
const OBSERVED: Color = color_u8!(255, 227, 93, 255);
const TOP: f32 = 94.0;
const BOTTOM: f32 = 94.0;

pub fn run(output: &Path, recording: &Path) -> Result<()> {
    let scene = Scene::load(output, recording)?;
    macroquad::Window::from_config(
        Conf {
            window_title: format!("Stereo tracking · {}", scene.name),
            window_width: 1180,
            window_height: 780,
            high_dpi: true,
            sample_count: 4,
            ..Default::default()
        },
        display(scene, recording.to_owned()),
    );
    Ok(())
}

#[derive(Clone, Copy, PartialEq)]
enum Cloud {
    Sift,
    All,
    Hidden,
}

struct Playback {
    seconds: f64,
    playing: bool,
    scrubbing: bool,
}

impl Playback {
    fn toggle(&mut self, duration: f64) {
        if duration > 0.0 {
            if !self.playing && self.seconds >= duration {
                self.seconds = 0.0;
            }
            self.playing = !self.playing;
        }
    }

    fn update(&mut self, scene: &Scene, footer: f32, mouse: Vec2) {
        let (play, track) = timeline_controls(footer);
        let clicked = is_mouse_button_pressed(MouseButton::Left);
        if is_key_pressed(KeyCode::Space) || (clicked && play.contains(mouse)) {
            self.toggle(scene.duration());
        }
        let frame = scene.frame_at(self.seconds);
        let step = if is_key_pressed(KeyCode::Left) {
            Some(frame.saturating_sub(1))
        } else if is_key_pressed(KeyCode::Right) {
            Some((frame + 1).min(scene.frames.len() - 1))
        } else {
            None
        };
        if let Some(frame) = step {
            self.playing = false;
            self.seconds = scene.frames[frame].seconds;
        }
        if self.playing {
            self.seconds = (self.seconds + f64::from(get_frame_time())).min(scene.duration());
            self.playing = self.seconds < scene.duration();
        }
        if scene.duration() > 0.0 && clicked && track.contains(mouse) {
            self.scrubbing = true;
            self.playing = false;
        }
        if self.scrubbing {
            let progress = ((mouse.x - track.x) / track.w).clamp(0.0, 1.0);
            self.seconds = f64::from(progress) * scene.duration();
            self.scrubbing = is_mouse_button_down(MouseButton::Left);
        }
    }
}

struct Orbit {
    target: Vec3,
    radius: f32,
    distance: f32,
    azimuth: f32,
    elevation: f32,
    previous_mouse: Vec2,
    drag: Option<MouseButton>,
}

impl Orbit {
    fn new(target: Vec3, radius: f32) -> Self {
        Self {
            target,
            radius,
            distance: 2.9 * radius,
            azimuth: 0.85,
            elevation: 0.6,
            previous_mouse: mouse_position().into(),
            drag: None,
        }
    }

    fn direction(&self) -> Vec3 {
        vec3(
            self.azimuth.sin() * self.elevation.cos(),
            self.elevation.sin(),
            self.azimuth.cos() * self.elevation.cos(),
        )
    }

    fn update(&mut self, mouse: Vec2, in_scene: bool) {
        if in_scene {
            for button in [MouseButton::Left, MouseButton::Right] {
                if is_mouse_button_pressed(button) {
                    self.drag = Some(button);
                }
            }
            self.distance = (self.distance * (-mouse_wheel().1 * 0.12).exp())
                .clamp(self.radius * 0.015, self.radius * 30.0);
        }
        self.drag = self.drag.filter(|&button| is_mouse_button_down(button));
        let delta = mouse - self.previous_mouse;
        self.previous_mouse = mouse;
        match self.drag {
            Some(MouseButton::Left) => {
                self.azimuth -= delta.x * 0.007;
                self.elevation = (self.elevation + delta.y * 0.007).clamp(-1.54, 1.54);
            }
            Some(MouseButton::Right) => {
                let direction = self.direction();
                let right = Vec3::Y.cross(direction).normalize();
                let up = direction.cross(right);
                self.target += (-right * delta.x + up * delta.y) * self.distance / screen_height();
            }
            _ => {}
        }
    }

    fn camera(&self, scene_radius: f32, view: Rect) -> Camera3D {
        let dpi = screen_dpi_scale();
        let aspect = view.w / view.h;
        let distance = self.distance / aspect.min(1.0);
        Camera3D {
            position: self.target + self.direction() * distance,
            target: self.target,
            up: Vec3::Y,
            aspect: Some(aspect),
            viewport: Some((
                0,
                ((screen_height() - view.y - view.h) * dpi).round() as i32,
                (view.w * dpi).round() as i32,
                (view.h * dpi).round() as i32,
            )),
            z_near: self.radius * 0.002,
            z_far: distance + scene_radius * 40.0,
            ..Default::default()
        }
    }
}

async fn display(scene: Scene, recording: PathBuf) {
    let material = match cloud::material() {
        Ok(material) => material,
        Err(error) => {
            eprintln!("Cannot initialize point rendering: {error:#}");
            std::process::exit(1);
        }
    };
    let all = cloud::meshes(&scene.all, cloud::Point::vertex);
    let sift = cloud::meshes(
        scene.sift.as_deref().unwrap_or_default(),
        cloud::Point::vertex,
    );
    let mut mode = if scene.observations.is_some() || sift.is_empty() {
        Cloud::All
    } else {
        Cloud::Sift
    };
    let mut cameras = true;
    let mut show_video = true;
    let mut feed = Feed::new(recording, scene.frames.len());
    let mut orbit = Orbit::new(scene.center, scene.radius);
    let mut strokes = Strokes::new();
    let mut selection = None;
    let mut visible_observations = Vec::new();
    let mut highlights = Vec::new();
    let mut playback = Playback {
        seconds: 0.0,
        playing: false,
        scrubbing: false,
    };

    loop {
        let mouse = Vec2::from(mouse_position());
        let footer = (screen_height() - BOTTOM).max(TOP);
        let width = screen_width();
        let video_width = if show_video && width >= 570.0 {
            (width * 0.29).clamp(240.0, 390.0)
        } else {
            0.0
        };
        let view = Rect::new(
            0.0,
            TOP,
            (width - video_width).max(1.0),
            (footer - TOP).max(1.0),
        );
        if is_key_pressed(KeyCode::R) {
            orbit = Orbit::new(scene.center, scene.radius);
        }
        if is_key_pressed(KeyCode::F) {
            orbit = Orbit::new(scene.rig_center, scene.rig_radius);
        }
        orbit.update(mouse, view.contains(mouse));
        playback.update(&scene, footer, mouse);
        feed.poll();
        let frame = scene.frame_at(playback.seconds);
        if selection != Some((frame, mode)) {
            selection = Some((frame, mode));
            visible_observations.clear();
            if let Some(observations) = &scene.observations
                && mode != Cloud::Hidden
            {
                visible_observations.extend(
                    observations[frame]
                        .iter()
                        .filter(|row| mode == Cloud::All || row.sift),
                );
            }
            highlights = cloud::meshes(&visible_observations, |row| {
                (scene.all[row.landmark_index].position, OBSERVED.into())
            });
        }

        clear_background(BACKGROUND);
        let camera = orbit.camera(scene.radius, view);
        set_camera(&camera);
        let spacing = 10.0_f32.powf((scene.radius / 3.0).log10().floor());
        let grid_center = vec3(
            (scene.center.x / spacing).round() * spacing,
            ((scene.center.y - scene.radius * 0.50) / spacing).floor() * spacing,
            (scene.center.z / spacing).round() * spacing,
        );
        draw_grid_ex(
            24,
            spacing,
            LINE,
            color_u8!(25, 40, 57, 255),
            grid_center,
            Quat::IDENTITY,
        );
        let viewport = vec2(view.w, view.h);
        match mode {
            Cloud::Sift => cloud::draw(&sift, &material, viewport, 4.5),
            Cloud::All => cloud::draw(&all, &material, viewport, 3.0),
            Cloud::Hidden => {}
        }
        scene.draw(&camera, view.h, frame, cameras, &mut strokes);
        if !highlights.is_empty() {
            cloud::draw(&highlights, &material, viewport, 7.0);
        }

        set_default_camera();
        if video_width > 0.0 {
            feed.draw(
                Rect::new(view.w, TOP, video_width, view.h),
                frame,
                scene.image_size,
                scene
                    .observations
                    .as_ref()
                    .map(|_| visible_observations.as_slice()),
            );
        }
        header(&scene, &mut mode, &mut cameras, &mut show_video, &mut orbit);
        timeline(&scene, &playback, footer);
        next_frame().await;
    }
}

fn header(
    scene: &Scene,
    mode: &mut Cloud,
    cameras: &mut bool,
    show_video: &mut bool,
    orbit: &mut Orbit,
) {
    let width = screen_width();
    draw_rectangle(0.0, 0.0, width, TOP, PANEL);
    draw_line(0.0, TOP, width, TOP, 1.0, LINE);
    let title: String = scene.name.chars().take(32).collect();
    draw_text(&title, 22.0, 35.0, 29.0, TEXT);

    let details = match scene.sift.as_ref() {
        Some(points) => format!(
            "{} poses   /   {} SIFT   /   {} total",
            scene.frames.len(),
            points.len(),
            scene.all.len(),
        ),
        None => format!(
            "{} poses   /   {} landmarks   /   No SIFT export",
            scene.frames.len(),
            scene.all.len(),
        ),
    };
    if width >= 610.0 {
        let text_width = measure_text(&details, None, 16, 1.0).width;
        draw_text(&details, width - text_width - 22.0, 33.0, 16.0, MUTED);
    }
    let y = 51.0;
    let has_sift = scene.sift.as_ref().is_some_and(|points| !points.is_empty());
    for (label, value, x, size, enabled) in [
        ("SIFT points", Cloud::Sift, 22.0, 103.0, has_sift),
        ("All points", Cloud::All, 132.0, 91.0, true),
        ("Hide points", Cloud::Hidden, 230.0, 103.0, true),
    ] {
        if button(Rect::new(x, y, size, 28.0), label, *mode == value, enabled) {
            *mode = value;
        }
    }
    if button(Rect::new(348.0, y, 89.0, 28.0), "Cameras", *cameras, true) {
        *cameras = !*cameras;
    }
    if button(
        Rect::new(444.0, y, 70.0, 28.0),
        "Video",
        *show_video,
        width >= 570.0,
    ) {
        *show_video = !*show_video;
    }
    if width >= 715.0
        && button(
            Rect::new(width - 178.0, y, 68.0, 28.0),
            "Fit rig",
            false,
            true,
        )
    {
        *orbit = Orbit::new(scene.rig_center, scene.rig_radius);
    }
    if width >= 635.0
        && button(
            Rect::new(width - 103.0, y, 81.0, 28.0),
            "Fit scene",
            false,
            true,
        )
    {
        *orbit = Orbit::new(scene.center, scene.radius);
    }
}

fn timeline_controls(y: f32) -> (Rect, Rect) {
    (
        Rect::new(22.0, y + 16.0, 61.0, 30.0),
        Rect::new(100.0, y + 16.0, (screen_width() - 292.0).max(1.0), 30.0),
    )
}

fn timeline(scene: &Scene, playback: &Playback, y: f32) {
    let width = screen_width();
    let duration = scene.duration();
    draw_rectangle(0.0, y, width, BOTTOM, PANEL);
    draw_line(0.0, y, width, y, 1.0, LINE);
    let label = if playback.playing { "Pause" } else { "Play" };
    let (play, track) = timeline_controls(y);
    button(play, label, playback.playing, duration > 0.0);
    let progress = if duration > 0.0 {
        (playback.seconds / duration) as f32
    } else {
        0.0
    };
    let bar_y = track.y + track.h * 0.5;
    let cursor = track.x + track.w * progress;
    draw_rectangle(track.x, bar_y - 2.0, track.w, 4.0, LINE);
    draw_rectangle(track.x, bar_y - 2.0, track.w * progress, 4.0, PATH);
    draw_circle(cursor, bar_y, 5.5, PATH);

    let frame = scene.frame_at(playback.seconds);
    let time = format!("{:.2} / {:.2} s", playback.seconds, duration);
    draw_text(&time, width - 174.0, y + 28.0, 17.0, TEXT);
    let position = format!("Frame {} / {}", frame + 1, scene.frames.len());
    draw_text(&position, width - 174.0, y + 47.0, 15.0, MUTED);

    let legend_y = y + 72.0;
    legend("Trajectory", PATH, 24.0, legend_y);
    legend("Left camera", LEFT, 120.0, legend_y);
    legend("Right camera", RIGHT, 232.0, legend_y);
    let observed = scene.observations.is_some();
    if observed {
        legend("Observed", OBSERVED, 348.0, legend_y);
    }
    let baseline = format!("{:.1} mm baseline", scene.baseline * 1_000.0);
    draw_text(
        &baseline,
        if observed { 444.0 } else { 348.0 },
        legend_y,
        15.0,
        MUTED,
    );
    if width >= 970.0 {
        let help = "Drag to orbit  /  Right-drag to pan  /  Scroll to zoom";
        let help_width = measure_text(help, None, 15, 1.0).width;
        draw_text(help, width - help_width - 22.0, legend_y, 15.0, MUTED);
    }
}

fn legend(label: &str, color: Color, x: f32, y: f32) {
    draw_circle(x + 4.0, y - 5.0, 3.0, color);
    draw_text(label, x + 14.0, y, 15.0, MUTED);
}

fn button(rect: Rect, label: &str, selected: bool, enabled: bool) -> bool {
    let hovered = enabled && rect.contains(mouse_position().into());
    let fill = match (selected, hovered) {
        (true, true) => color_u8!(39, 83, 114, 255),
        (true, false) => color_u8!(30, 64, 92, 255),
        (false, true) => color_u8!(31, 47, 65, 255),
        (false, false) => PANEL,
    };
    draw_rectangle(rect.x, rect.y, rect.w, rect.h, fill);
    draw_rectangle_lines(
        rect.x,
        rect.y,
        rect.w,
        rect.h,
        1.0,
        if selected { PATH } else { LINE },
    );
    let text = measure_text(label, None, 16, 1.0);
    let color = if enabled {
        TEXT
    } else {
        color_u8!(94, 113, 132, 255)
    };
    draw_text(
        label,
        rect.x + (rect.w - text.width) * 0.5,
        rect.y + 19.0,
        16.0,
        color,
    );
    hovered && is_mouse_button_pressed(MouseButton::Left)
}
