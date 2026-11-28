use std::{
    fs::File,
    io::{self, BufRead, BufReader},
    path::Path,
};

use anyhow::{Context, Result, ensure};
use macroquad::miniquad::{BlendFactor, BlendState, BlendValue, Equation};
use macroquad::prelude::*;

use super::scene::world;

// Stay below Macroquad's per-draw-call vertex and index limits.
const POINTS_PER_MESH: usize = 800;
const VERTICES_PER_POINT: usize = 4;

pub(super) struct Point {
    pub position: Vec3,
    color: [u8; 3],
}

impl Point {
    pub fn vertex(&self) -> (Vec3, [u8; 4]) {
        let [r, g, b] = self.color;
        (self.position, [r, g, b, 255])
    }
}

pub(super) fn read(path: &Path) -> Result<Option<Vec<Point>>> {
    let file = match File::open(path) {
        Ok(file) => file,
        Err(error) if error.kind() == io::ErrorKind::NotFound => return Ok(None),
        Err(error) => return Err(error).with_context(|| format!("opening {}", path.display())),
    };
    parse(BufReader::new(file))
        .with_context(|| format!("reading {}", path.display()))
        .map(Some)
}

fn parse(reader: impl BufRead) -> Result<Vec<Point>> {
    let mut lines = reader.lines();
    let mut next =
        || -> Result<String> { Ok(lines.next().context("unexpected end of PLY file")??) };
    ensure!(next()?.trim() == "ply", "missing PLY signature");
    ensure!(
        next()?.trim() == "format ascii 1.0",
        "expected a tracker ASCII PLY export"
    );
    let count: usize = next()?
        .trim()
        .strip_prefix("element vertex ")
        .context("missing PLY vertex count")?
        .parse()?;
    for property in [
        "float x",
        "float y",
        "float z",
        "uchar red",
        "uchar green",
        "uchar blue",
    ] {
        ensure!(
            next()?.trim().strip_prefix("property ") == Some(property),
            "expected PLY property {property}"
        );
    }
    ensure!(next()?.trim() == "end_header", "invalid PLY header");

    (0..count)
        .map(|index| {
            let line = next()?;
            let fields: Vec<_> = line.split_whitespace().collect();
            let [x, y, z, red, green, blue] = fields[..] else {
                anyhow::bail!("expected six fields in PLY vertex {}", index + 1);
            };
            let position = world(x.parse()?, y.parse()?, z.parse()?);
            ensure!(position.is_finite(), "nonfinite PLY vertex {}", index + 1);
            Ok(Point {
                position,
                color: [red.parse()?, green.parse()?, blue.parse()?],
            })
        })
        .collect()
}

pub(super) fn meshes<T>(points: &[T], vertex: impl Fn(&T) -> (Vec3, [u8; 4])) -> Vec<Mesh> {
    points
        .chunks(POINTS_PER_MESH)
        .map(|chunk| {
            let mut vertices = Vec::with_capacity(chunk.len() * VERTICES_PER_POINT);
            let mut indices = Vec::with_capacity(chunk.len() * 6);
            for point in chunk {
                let start = vertices.len() as u16;
                let (position, color) = vertex(point);
                for uv in [vec2(-1., -1.), vec2(1., -1.), vec2(1., 1.), vec2(-1., 1.)] {
                    vertices.push(Vertex {
                        position,
                        uv,
                        color,
                        normal: Vec4::ZERO,
                    });
                }
                indices.extend([start, start + 1, start + 2, start, start + 2, start + 3]);
            }
            Mesh {
                vertices,
                indices,
                texture: None,
            }
        })
        .collect()
}

pub(super) fn recolor(meshes: &mut [Mesh], colors: &[(usize, [u8; 3])]) {
    for &(landmark, [r, g, b]) in colors {
        let mesh = &mut meshes[landmark / POINTS_PER_MESH];
        let start = landmark % POINTS_PER_MESH * VERTICES_PER_POINT;
        for vertex in &mut mesh.vertices[start..start + VERTICES_PER_POINT] {
            vertex.color = [r, g, b, 255];
        }
    }
}

pub(super) fn material(depth_write: bool) -> Result<Material> {
    Ok(load_material(
        ShaderSource::Glsl {
            vertex: r#"#version 100
                attribute vec3 position;
                attribute vec2 texcoord;
                attribute vec4 color0;
                uniform mat4 Model;
                uniform mat4 Projection;
                uniform vec2 point_scale;
                varying lowp vec4 color;
                varying mediump vec2 corner;
                void main() {
                    gl_Position = Projection * Model * vec4(position, 1.0);
                    gl_Position.xy += texcoord * point_scale * gl_Position.w;
                    color = color0 / 255.0;
                    corner = texcoord;
                }
            "#,
            fragment: r#"#version 100
                varying lowp vec4 color;
                varying mediump vec2 corner;
                void main() {
                    if (dot(corner, corner) > 1.0) discard;
                    gl_FragColor = color;
                }
            "#,
        },
        MaterialParams {
            pipeline_params: PipelineParams {
                depth_write,
                depth_test: Comparison::LessOrEqual,
                color_blend: (!depth_write).then(|| {
                    BlendState::new(
                        Equation::Add,
                        BlendFactor::Value(BlendValue::SourceAlpha),
                        BlendFactor::OneMinusValue(BlendValue::SourceAlpha),
                    )
                }),
                ..Default::default()
            },
            uniforms: vec![UniformDesc::new("point_scale", UniformType::Float2)],
            ..Default::default()
        },
    )?)
}

pub(super) fn draw(meshes: &[Mesh], material: &Material, viewport: Vec2, diameter: f32) {
    material.set_uniform("point_scale", Vec2::splat(diameter) / viewport);
    gl_use_material(material);
    for mesh in meshes {
        draw_mesh(mesh);
    }
    gl_use_default_material();
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn recolor_updates_every_vertex_of_the_requested_landmark() {
        let base = [40, 40, 40, 255];
        let mut meshes = meshes(&vec![Vec3::ZERO; POINTS_PER_MESH + 2], |&p| (p, base));
        recolor(&mut meshes, &[(POINTS_PER_MESH, [100, 120, 140])]);

        assert!(meshes[0].vertices.iter().all(|vertex| vertex.color == base));
        let vertices = &meshes[1].vertices;
        assert!(
            vertices[..VERTICES_PER_POINT]
                .iter()
                .all(|vertex| vertex.color == [100, 120, 140, 255])
        );
        assert!(
            vertices[VERTICES_PER_POINT..]
                .iter()
                .all(|vertex| vertex.color == base)
        );
    }
}
