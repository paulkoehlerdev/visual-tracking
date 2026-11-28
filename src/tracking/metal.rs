use std::{ffi::c_void, mem::size_of_val};

use anyhow::{Context, Result, anyhow, ensure};
use metal::{
    Buffer, CommandQueue, CompileOptions, ComputePipelineState, Device, MTLCommandBufferStatus,
    MTLResourceOptions, MTLSize,
};

use super::MIN_DISPARITY;

pub(in crate::tracking) struct MetalMatcher {
    device: Device,
    queue: CommandQueue,
    pipeline: ComputePipelineState,
    images: [Buffer; 2],
    width: i32,
    height: i32,
}

impl MetalMatcher {
    pub fn new(width: i32, height: i32) -> Result<Self> {
        let device = Device::system_default().context("no Metal device")?;
        let source = include_str!("stereo.metal");
        let library = device
            .new_library_with_source(source, &CompileOptions::new())
            .map_err(|error| anyhow!("compiling stereo Metal kernel: {error}"))?;
        let function = library
            .get_function("stereo_scores", None)
            .map_err(|error| anyhow!(error))?;
        let pipeline = device
            .new_compute_pipeline_state_with_function(&function)
            .map_err(|error| anyhow!(error))?;
        let images = std::array::from_fn(|_| {
            device.new_buffer(
                width as u64 * height as u64,
                MTLResourceOptions::StorageModeShared,
            )
        });
        let queue = device.new_command_queue();
        Ok(Self {
            device,
            queue,
            pipeline,
            images,
            width,
            height,
        })
    }

    pub fn scores(
        &self,
        left: &[u8],
        right: &[u8],
        positions: &[[i32; 4]],
        count: usize,
    ) -> Result<Vec<f32>> {
        // Queue submission is synchronous. These shared buffers have no concurrent CPU/GPU access.
        objc::rc::autoreleasepool(|| {
            for (buffer, pixels) in self.images.iter().zip([left, right]) {
                ensure!(
                    buffer.length() as usize == pixels.len(),
                    "invalid Metal image size"
                );
                unsafe {
                    std::ptr::copy_nonoverlapping(
                        pixels.as_ptr(),
                        buffer.contents().cast(),
                        pixels.len(),
                    )
                };
            }
            let shared = MTLResourceOptions::StorageModeShared;
            let input = self.device.new_buffer_with_data(
                positions.as_ptr().cast(),
                size_of_val(positions) as u64,
                shared,
            );
            let len = count * positions.len();
            let output = self
                .device
                .new_buffer((len * size_of::<f32>()) as u64, shared);
            let dims = [self.width, self.height, count as i32, MIN_DISPARITY];
            let command = self.queue.new_command_buffer();
            let encoder = command.new_compute_command_encoder();
            encoder.set_compute_pipeline_state(&self.pipeline);
            for (index, buffer) in [&self.images[0], &self.images[1], &input, &output]
                .into_iter()
                .enumerate()
            {
                encoder.set_buffer(index as u64, Some(buffer), 0);
            }
            encoder.set_bytes(4, size_of_val(&dims) as u64, dims.as_ptr().cast::<c_void>());
            encoder.dispatch_threads(
                MTLSize::new(count as u64, positions.len() as u64, 1),
                MTLSize::new(self.pipeline.thread_execution_width(), 1, 1),
            );
            encoder.end_encoding();
            command.commit();
            command.wait_until_completed();
            ensure!(
                command.status() == MTLCommandBufferStatus::Completed,
                "Metal stereo command failed"
            );
            Ok(
                unsafe { std::slice::from_raw_parts(output.contents().cast::<f32>(), len) }
                    .to_vec(),
            )
        })
    }
}
