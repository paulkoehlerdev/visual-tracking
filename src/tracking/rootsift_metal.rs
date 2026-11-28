use anyhow::{Context, Result, anyhow, ensure};
use metal::{
    Buffer, CommandQueue, CompileOptions, ComputePipelineState, Device, DeviceRef,
    MTLCommandBufferStatus, MTLGPUFamily, MTLLanguageVersion, MTLResourceOptions, MTLSize,
    foreign_types::{ForeignType, ForeignTypeRef},
    objc::{
        Message,
        rc::autoreleasepool,
        runtime::{Object, Sel},
    },
};

use super::{
    matching::Match,
    rootsift::{Features, RATIO_SQUARED},
};

pub(super) const BATCH_SIZE: usize = 128;
const BINS: usize = 128;
const TILE: usize = 32;

#[repr(C)]
#[derive(Clone, Copy)]
struct Image {
    offset: u32,
    count: u32,
}

#[repr(C)]
struct Neighbor {
    index: u32,
    ratio: f32,
}

pub(super) struct Matcher {
    queue: CommandQueue,
    tile_neighbors: ComputePipelineState,
    reduce_neighbors: ComputePipelineState,
    images: Vec<Image>,
    tiles: u32,
    descriptors: Buffer,
    norms: Buffer,
    partials: Buffer,
    output: Buffer,
}

impl Matcher {
    pub fn new(features: &[Features]) -> Result<Self> {
        let descriptors = features
            .iter()
            .map(Features::descriptors)
            .collect::<opencv::Result<Vec<_>>>()?;
        Self::from_descriptors(&descriptors)
    }

    fn from_descriptors(descriptor_sets: &[&[f32]]) -> Result<Self> {
        autoreleasepool(|| {
            let device = Device::system_default().context("no Metal device")?;
            ensure!(
                device.supports_family(MTLGPUFamily::Apple7),
                "device lacks SIMD-group matrix operations"
            );
            let options = CompileOptions::new();
            options.set_language_version(MTLLanguageVersion::V2_3);
            let library = device
                .new_library_with_source(include_str!("rootsift.metal"), &options)
                .map_err(|error| anyhow!("compiling Metal RootSIFT kernels: {error}"))?;
            let pipeline = |name| {
                let function = library
                    .get_function(name, None)
                    .map_err(anyhow::Error::msg)?;
                device
                    .new_compute_pipeline_state_with_function(&function)
                    .map_err(anyhow::Error::msg)
            };
            let tile_neighbors = pipeline("tile_neighbors")?;
            let reduce_neighbors = pipeline("reduce_neighbors")?;
            ensure!(tile_neighbors.thread_execution_width() == TILE as u64);

            let mut rows = 0;
            let mut images = Vec::with_capacity(descriptor_sets.len());
            for data in descriptor_sets {
                ensure!(data.len().is_multiple_of(BINS));
                let count = data.len() / BINS;
                images.push(Image {
                    offset: rows.try_into()?,
                    count: count.try_into()?,
                });
                rows += count.next_multiple_of(TILE);
            }
            let max_count = images.iter().map(|image| image.count).max().unwrap_or(0);
            ensure!(max_count >= 2, "no descriptor set has two features");
            u32::try_from(
                rows.checked_mul(BINS)
                    .context("descriptor buffer too large")?,
            )?;
            let tiles = max_count.div_ceil(TILE as u32);
            let width = tiles as usize * TILE;
            let descriptors = buffer(
                &device,
                rows * BINS * size_of::<f32>(),
                MTLResourceOptions::StorageModeShared,
            )?;
            let norms = buffer(
                &device,
                rows * size_of::<f32>(),
                MTLResourceOptions::StorageModeShared,
            )?;
            for (image, values) in images.iter().zip(descriptor_sets) {
                let offset = image.offset as usize;
                let width = (image.count as usize).next_multiple_of(TILE);
                // Shared, aligned buffers are written before any GPU command can use them.
                unsafe {
                    let destination = descriptors.contents().cast::<f32>().add(offset * BINS);
                    std::ptr::copy_nonoverlapping(values.as_ptr(), destination, values.len());
                    destination
                        .add(values.len())
                        .write_bytes(0, width * BINS - values.len());
                    let norm = norms.contents().cast::<f32>().add(offset);
                    for (index, descriptor) in values.chunks_exact(BINS).enumerate() {
                        norm.add(index)
                            .write(descriptor.iter().map(|x| x * x).sum());
                    }
                }
            }
            // The scratch buffer holds one BestTwo (two floats and one uint) per query and target tile.
            let slots = BATCH_SIZE * 2 * width;
            let partials = buffer(
                &device,
                slots * tiles as usize * 12,
                MTLResourceOptions::StorageModePrivate,
            )?;
            let output = buffer(
                &device,
                slots * size_of::<Neighbor>(),
                MTLResourceOptions::StorageModeShared,
            )?;
            Ok(Self {
                queue: device.new_command_queue(),
                tile_neighbors,
                reduce_neighbors,
                images,
                tiles,
                descriptors,
                norms,
                partials,
                output,
            })
        })
    }

    pub fn match_pairs(
        &mut self,
        pairs: &[[usize; 2]],
        features: &[Features],
    ) -> Result<Vec<Vec<Match>>> {
        let images: Vec<_> = pairs
            .iter()
            .map(|pair| pair.map(|id| self.images[id]))
            .collect();
        self.with_neighbors(&images, |neighbors| {
            pairs
                .iter()
                .zip(neighbors)
                .map(|(&[a, b], [forward, reverse])| {
                    forward
                        .iter()
                        .enumerate()
                        .filter_map(|(i, target)| {
                            let j = target.index as usize;
                            let back = reverse.get(j)?;
                            (back.index as usize == i).then(|| {
                                features[a].reciprocal_match(
                                    &features[b],
                                    [i, j],
                                    target.ratio.max(back.ratio),
                                )
                            })
                        })
                        .collect()
                })
                .collect()
        })
    }

    fn with_neighbors<T>(
        &mut self,
        images: &[[Image; 2]],
        read: impl FnOnce(Vec<[&[Neighbor]; 2]>) -> T,
    ) -> Result<T> {
        ensure!(
            !images.is_empty() && images.len() <= BATCH_SIZE,
            "invalid Metal batch size"
        );
        autoreleasepool(|| {
            let command = self.queue.new_command_buffer();
            let encoder = command.new_compute_command_encoder();
            encoder.set_compute_pipeline_state(&self.tile_neighbors);
            encoder.set_buffer(0, Some(&self.descriptors), 0);
            encoder.set_buffer(1, Some(&self.norms), 0);
            encoder.set_bytes(2, size_of_val(images) as u64, images.as_ptr().cast());
            encoder.set_buffer(3, Some(&self.partials), 0);
            encoder.set_bytes(4, size_of::<u32>() as u64, (&raw const self.tiles).cast());
            let tiles = u64::from(self.tiles);
            let pairs = images.len() as u64;
            encoder
                .dispatch_thread_groups(MTLSize::new(tiles, tiles, pairs), MTLSize::new(128, 1, 1));
            encoder.end_encoding();

            let encoder = command.new_compute_command_encoder();
            encoder.set_compute_pipeline_state(&self.reduce_neighbors);
            encoder.set_bytes(0, size_of_val(images) as u64, images.as_ptr().cast());
            encoder.set_buffer(1, Some(&self.partials), 0);
            encoder.set_buffer(2, Some(&self.output), 0);
            encoder.set_bytes(3, size_of::<u32>() as u64, (&raw const self.tiles).cast());
            encoder.set_bytes(
                4,
                size_of::<f32>() as u64,
                (&RATIO_SQUARED as *const f32).cast(),
            );
            encoder.dispatch_thread_groups(
                MTLSize::new(tiles, pairs, 2),
                MTLSize::new(TILE as u64, 1, 1),
            );
            encoder.end_encoding();
            command.commit();
            command.wait_until_completed();
            ensure!(
                command.status() == MTLCommandBufferStatus::Completed,
                "Metal RootSIFT command failed"
            );

            let width = self.tiles as usize * TILE;
            let neighbors = images
                .iter()
                .enumerate()
                .map(|(pair, cameras)| {
                    if cameras.iter().any(|image| image.count < 2) {
                        return [&[][..]; 2];
                    }
                    std::array::from_fn(|side| {
                        // The completed command initialized these exact rows, and the slices
                        // cannot escape this call or overlap an ensuing submission.
                        unsafe {
                            let start = self
                                .output
                                .contents()
                                .cast::<Neighbor>()
                                .add((pair * 2 + side) * width);
                            std::slice::from_raw_parts(start, cameras[side].count as usize)
                        }
                    })
                })
                .collect();
            Ok(read(neighbors))
        })
    }
}

fn buffer(device: &DeviceRef, bytes: usize, options: MTLResourceOptions) -> Result<Buffer> {
    ensure!(
        bytes as u64 <= device.max_buffer_length(),
        "Metal buffer too large"
    );
    // Metal can return nil when memory is tight. Check before constructing the owned wrapper.
    let raw: *mut <Buffer as ForeignType>::CType = unsafe {
        let receiver = &*device.as_ptr().cast::<Object>();
        receiver.send_message(
            Sel::register("newBufferWithLength:options:"),
            (bytes as u64, options.bits()),
        )
    }?;
    ensure!(
        !raw.is_null(),
        "could not allocate a {bytes}-byte Metal buffer"
    );
    Ok(unsafe { Buffer::from_ptr(raw) })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn finds_two_nearest_descriptors_across_tiles_in_both_directions() -> Result<()> {
        if !Device::system_default()
            .is_some_and(|device| device.supports_family(MTLGPUFamily::Apple7))
        {
            return Ok(());
        }

        let mut rng = 71_u32;
        let a: Vec<_> = (0..67 * BINS)
            .map(|_| {
                rng = rng.wrapping_mul(1664525).wrapping_add(1013904223);
                (rng >> 24) as f32 / 4096.0
            })
            .collect();
        let b: Vec<_> = (0..40)
            .flat_map(|i| {
                let start = (i * 7 % 67) * BINS;
                a[start..start + BINS]
                    .iter()
                    .map(move |x| x + i as f32 / 200_000.0)
            })
            .collect();
        let sets: [&[f32]; 3] = [&a, &b, &[]];
        let mut matcher = Matcher::from_descriptors(&sets)?;
        let images = [[0, 1], [1, 0], [0, 2]].map(|pair| pair.map(|i| matcher.images[i]));

        matcher.with_neighbors(&images, |neighbors| {
            for (directions, cameras) in neighbors[..2].iter().zip([[0, 1], [1, 0]]) {
                for (side, matches) in directions.iter().enumerate() {
                    let query = sets[cameras[side]];
                    let target = sets[cameras[1 - side]];
                    for (row, actual) in query.chunks_exact(BINS).zip(*matches) {
                        let mut distances: Vec<_> = target
                            .chunks_exact(BINS)
                            .enumerate()
                            .map(|(i, other)| {
                                let distance: f32 =
                                    row.iter().zip(other).map(|(a, b)| (a - b).powi(2)).sum();
                                (distance, i as u32)
                            })
                            .collect();
                        distances.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
                        let ratio = distances[0].0 / distances[1].0;
                        if ratio < RATIO_SQUARED {
                            assert_eq!(actual.index, distances[0].1);
                            assert!((actual.ratio - ratio).abs() < 1e-5);
                        } else {
                            assert_eq!(actual.index, u32::MAX);
                        }
                    }
                }
            }
            assert!(neighbors[2].iter().all(|matches| matches.is_empty()));
        })
    }
}
