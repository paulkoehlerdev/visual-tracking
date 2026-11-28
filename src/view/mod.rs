mod cloud;
mod highlight;
mod point_color;
mod reference;
mod scene;
mod ui;
mod video;

use std::{
    path::{Path, PathBuf},
    sync::mpsc::TryRecvError,
};

use anyhow::Result;
use macroquad::prelude::*;

use self::{
    highlight::FrameHighlights,
    scene::{Scene, Strokes},
    ui::{Action, CANVAS, Layout, OBSERVED, Sidebar, Timeline, Typography, WINDOW},
    video::Feed,
};

pub fn run(output: &Path, recording: &Path) -> Result<()> {
    let scene = Scene::load(output, recording)?;
    macroquad::Window::from_config(
        Conf {
            window_title: format!("Stereo Viewer — {}", scene.name),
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

struct Layers {
    cloud: bool,
    cameras: bool,
    video: bool,
    grayscale: bool,
    reference: bool,
}

#[derive(Clone, Copy, Default, PartialEq, Eq)]
enum PlaybackSpeed {
    Quarter,
    Half,
    #[default]
    Normal,
}

impl PlaybackSpeed {
    const ALL: [Self; 3] = [Self::Quarter, Self::Half, Self::Normal];

    fn multiplier(self) -> f64 {
        match self {
            Self::Quarter => 0.25,
            Self::Half => 0.5,
            Self::Normal => 1.0,
        }
    }

    fn label(self) -> &'static str {
        match self {
            Self::Quarter => "1/4×",
            Self::Half => "1/2×",
            Self::Normal => "1×",
        }
    }
}

#[derive(Default)]
struct Playback {
    seconds: f64,
    playing: bool,
    scrubbing: bool,
    speed: PlaybackSpeed,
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

    fn update(&mut self, scene: &Scene, controls: &Timeline, mouse: Vec2, clicked: bool) {
        let duration = scene.duration();
        if clicked && let Some(speed) = controls.speed_at(mouse) {
            self.speed = speed;
        }
        if is_key_pressed(KeyCode::Space) || (clicked && controls.play.contains(mouse)) {
            self.toggle(duration);
        }
        let frame = scene.frame_at(self.seconds);
        let last = scene.frames.len() - 1;
        let step = if is_key_pressed(KeyCode::Left)
            || (frame > 0 && clicked && controls.previous.contains(mouse))
        {
            Some(frame.saturating_sub(1))
        } else if is_key_pressed(KeyCode::Right)
            || (frame < last && clicked && controls.next.contains(mouse))
        {
            Some((frame + 1).min(last))
        } else {
            None
        };
        if let Some(frame) = step {
            self.playing = false;
            self.seconds = scene.frames[frame].seconds;
        }
        self.advance(f64::from(get_frame_time()), duration);
        let track = controls.track;
        if duration > 0.0 && track.w > 1.0 && clicked && track.contains(mouse) {
            self.scrubbing = true;
            self.playing = false;
        }
        if self.scrubbing {
            let progress = ((mouse.x - track.x) / track.w).clamp(0.0, 1.0);
            self.seconds = f64::from(progress) * duration;
            self.scrubbing = is_mouse_button_down(MouseButton::Left);
        }
    }

    fn advance(&mut self, elapsed: f64, duration: f64) {
        if self.playing {
            self.seconds = (self.seconds + elapsed * self.speed.multiplier()).min(duration);
            self.playing = self.seconds < duration;
        }
    }
}

struct Orbit {
    target: Vec3,
    basis: Mat3,
    radius: f32,
    distance: f32,
    azimuth: f32,
    elevation: f32,
    previous_mouse: Vec2,
    drag: Option<MouseButton>,
}

impl Orbit {
    fn new(target: Vec3, radius: f32, basis: Mat3) -> Self {
        Self {
            target,
            basis,
            radius,
            distance: 2.9 * radius,
            azimuth: 0.0,
            elevation: 0.0,
            previous_mouse: mouse_position().into(),
            drag: None,
        }
    }

    fn direction(&self) -> Vec3 {
        self.basis
            * vec3(
                self.azimuth.sin() * self.elevation.cos(),
                self.elevation.sin(),
                self.azimuth.cos() * self.elevation.cos(),
            )
    }

    fn update(&mut self, mouse: Vec2, view: Rect, accepts_input: bool) {
        if accepts_input && view.contains(mouse) {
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
                let right = self.basis.y_axis.cross(direction).normalize();
                let up = direction.cross(right);
                let distance = self.distance / (view.w / view.h).min(1.0);
                self.target += (-right * delta.x + up * delta.y) * distance / view.h;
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
            up: self.basis.y_axis,
            aspect: Some(aspect),
            viewport: Some((
                (view.x * dpi).round() as i32,
                ((screen_height() - view.bottom()) * dpi).round() as i32,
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
    let (material, highlight_material) =
        match cloud::material(true).and_then(|material| Ok((material, cloud::material(false)?))) {
            Ok(materials) => materials,
            Err(error) => {
                eprintln!("Cannot initialize point rendering: {error:#}");
                std::process::exit(1);
            }
        };
    let mut points = cloud::meshes(&scene.points, cloud::Point::vertex);
    let mut source_colors = point_color::load(&scene, recording.clone());
    let ty = match Typography::load() {
        Ok(ty) => ty,
        Err(error) => {
            eprintln!("Cannot initialize viewer fonts: {error}");
            std::process::exit(1);
        }
    };
    let mut layers = Layers {
        cloud: true,
        cameras: true,
        video: true,
        grayscale: false,
        reference: scene.reference.is_some(),
    };
    let mut feed = Feed::new(recording, scene.frames.len());
    let mut orbit = Orbit::new(scene.rig_center, scene.rig_radius, scene.view_basis);
    let mut strokes = Strokes::new();
    let mut selection = None;
    let mut highlights = Vec::new();
    let mut playback = Playback::default();

    let spacing = 10.0_f32.powf((scene.radius / 3.0).log10().floor());
    let grid_center = vec3(
        (scene.center.x / spacing).round() * spacing,
        ((scene.center.y - scene.radius * 0.50) / spacing).floor() * spacing,
        (scene.center.z / spacing).round() * spacing,
    );
    let mut sidebar = Sidebar::new(screen_width());
    loop {
        let mouse = Vec2::from(mouse_position());
        let clicked = is_mouse_button_pressed(MouseButton::Left);
        let pressed = is_mouse_button_down(MouseButton::Left);
        let size = vec2(screen_width(), screen_height());
        let has_reference = scene.reference.is_some();
        let mut layout = Layout::new(size, layers.video, sidebar.width, has_reference);
        let resizing = sidebar.update(&layout, mouse, clicked, pressed);
        if resizing {
            layout = Layout::new(size, layers.video, sidebar.width, has_reference);
            orbit.drag = None;
        }
        let action = if clicked && !resizing {
            layout.action(mouse)
        } else {
            None
        };
        match action {
            Some(Action::ToggleCloud) => layers.cloud = !layers.cloud,
            Some(Action::ToggleCameras) => layers.cameras = !layers.cameras,
            Some(Action::ToggleGrayscale) => layers.grayscale = !layers.grayscale,
            Some(Action::ToggleReference) => layers.reference = !layers.reference,
            Some(Action::ToggleVideo) => {
                layers.video = !layers.video;
                layout = Layout::new(size, layers.video, sidebar.width, has_reference);
            }
            _ => {}
        }
        if is_key_pressed(KeyCode::R) || matches!(action, Some(Action::FitScene)) {
            orbit = Orbit::new(scene.center, scene.radius, scene.view_basis);
        }
        if is_key_pressed(KeyCode::F) || matches!(action, Some(Action::FitRig)) {
            orbit = Orbit::new(scene.rig_center, scene.rig_radius, scene.view_basis);
        }

        let view = layout.view;
        orbit.update(mouse, view, !resizing && !layout.over_controls(mouse));
        playback.update(&scene, &layout.timeline, mouse, clicked);
        while let Some(receive) = &source_colors {
            match receive.try_recv() {
                Ok(colors) => cloud::recolor(&mut points, &colors),
                Err(TryRecvError::Disconnected) => source_colors = None,
                Err(TryRecvError::Empty) => break,
            }
        }
        feed.poll();
        let frame = scene.frame_at(playback.seconds);
        let observations = scene
            .observations
            .as_ref()
            .filter(|_| layers.cloud)
            .map_or(&[][..], |rows| rows[frame].as_slice());
        let playback_time = playback.playing.then_some(playback.seconds);
        let highlight_frame = FrameHighlights {
            observations,
            playback_time,
        };
        let highlight_selection = (frame, layers.cloud, playback_time);
        if selection != Some(highlight_selection) {
            selection = Some(highlight_selection);
            highlights = cloud::meshes(observations, |observation| {
                let position = scene.points[observation.measurement.landmark_index].position;
                let color = Color {
                    a: observation.opacity(playback_time),
                    ..OBSERVED
                };
                (position, color.into())
            });
        }

        clear_background(WINDOW);
        ui::fill(view, CANVAS);
        let camera = orbit.camera(scene.radius, view);
        set_camera(&camera);
        draw_grid_ex(
            24,
            spacing,
            color_u8!(50, 54, 62, 255),
            color_u8!(35, 39, 44, 255),
            grid_center,
            Quat::IDENTITY,
        );
        let viewport = view.size();
        if layers.cloud {
            cloud::draw(&points, &material, viewport, 2.6);
        }
        scene.draw(&camera, view.h, frame, &layers, &mut strokes);
        if !highlights.is_empty() {
            cloud::draw(&highlights, &highlight_material, viewport, 5.4);
        }

        set_default_camera();
        if let Some(area) = layout.feeds {
            feed.draw(
                &ty,
                area,
                frame,
                scene.image_size,
                highlight_frame,
                layers.grayscale,
            );
        }
        layout.draw(&ty, &layers, mouse, resizing);
        layout.timeline.draw(&ty, &scene, &playback, mouse);
        next_frame().await;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn speed_changes_keep_the_playback_position() {
        let mut playback = Playback::default();
        playback.toggle(5.0);
        playback.advance(2.0, 5.0);
        assert_eq!(playback.seconds, 2.0);

        playback.speed = PlaybackSpeed::Quarter;
        playback.advance(2.0, 5.0);
        assert_eq!(playback.seconds, 2.5);

        playback.speed = PlaybackSpeed::Half;
        playback.advance(2.0, 5.0);
        assert_eq!(playback.seconds, 3.5);

        playback.advance(4.0, 5.0);
        assert_eq!(playback.seconds, 5.0);
        assert!(!playback.playing);
    }
}
