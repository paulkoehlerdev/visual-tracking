#include <metal_stdlib>
#include <metal_simdgroup_matrix>
using namespace metal;

constant uint BINS = 128;
constant uint TILE = 32;

struct Image {
    uint offset;
    uint count;
};

struct Pair {
    Image images[2];
};

struct BestTwo {
    float first;
    float second;
    uint index;

    void add(float distance, uint candidate) {
        if (distance < first) {
            second = first;
            first = distance;
            index = candidate;
        } else {
            second = min(second, distance);
        }
    }
};

struct Neighbor {
    uint index;
    float ratio;
};

// Compute a tile of the distance matrix once, then keep its two best distances
// per row and per column for the forward and reverse searches.
kernel void tile_neighbors(
    device const float *descriptors [[buffer(0)]],
    device const float *norms [[buffer(1)]],
    constant Pair *pairs [[buffer(2)]],
    device BestTwo *partials [[buffer(3)]],
    constant uint &tiles [[buffer(4)]],
    uint3 group [[threadgroup_position_in_grid]],
    uint tid [[thread_index_in_threadgroup]],
    uint simd [[simdgroup_index_in_threadgroup]]
) {
    const Image a = pairs[group.z].images[0], b = pairs[group.z].images[1];
    const uint row = group.y * TILE, column = group.x * TILE;
    if (row >= a.count || column >= b.count || min(a.count, b.count) < 2) {
        return;
    }

    threadgroup float dots[TILE][TILE];
    const uint i = (simd / 2) * 16, j = (simd % 2) * 16;
    simdgroup_float8x8 ab00(0.0f), ab01(0.0f), ab10(0.0f), ab11(0.0f);
    for (uint k = 0; k < BINS; k += 8) {
        simdgroup_float8x8 a0, a1, b0, b1;
        simdgroup_load(a0, descriptors + (a.offset + row + i) * BINS + k, BINS);
        simdgroup_load(a1, descriptors + (a.offset + row + i + 8) * BINS + k, BINS);
        simdgroup_load(b0, descriptors + (b.offset + column + j) * BINS + k, BINS, ulong2(0), true);
        simdgroup_load(b1, descriptors + (b.offset + column + j + 8) * BINS + k, BINS, ulong2(0), true);
        simdgroup_multiply_accumulate(ab00, a0, b0, ab00);
        simdgroup_multiply_accumulate(ab01, a0, b1, ab01);
        simdgroup_multiply_accumulate(ab10, a1, b0, ab10);
        simdgroup_multiply_accumulate(ab11, a1, b1, ab11);
    }
    simdgroup_store(ab00, &dots[i][j], TILE);
    simdgroup_store(ab01, &dots[i][j + 8], TILE);
    simdgroup_store(ab10, &dots[i + 8][j], TILE);
    simdgroup_store(ab11, &dots[i + 8][j + 8], TILE);
    threadgroup_barrier(mem_flags::mem_threadgroup);

    const uint side = tid / TILE;
    const uint lane = tid % TILE;
    if (side > 1) {
        return;
    }
    const Image query = side == 0 ? a : b, target = side == 0 ? b : a;
    const uint q = (side == 0 ? row : column) + lane;
    const uint tile = side == 0 ? group.x : group.y;
    if (q >= query.count) {
        return;
    }
    const uint start = tile * TILE, end = min(start + TILE, target.count);
    const float norm = norms[query.offset + q];
    BestTwo best = {FLT_MAX, FLT_MAX, 0};
    for (uint t = start; t < end; ++t) {
        const float dot = side == 0 ? dots[lane][t - start] : dots[t - start][lane];
        const float distance = max(norm + norms[target.offset + t] - 2.0f * dot, 0.0f);
        best.add(distance, t);
    }
    partials[((group.z * 2 + side) * tiles + tile) * (tiles * TILE) + q] = best;
}

kernel void reduce_neighbors(
    constant Pair *pairs [[buffer(0)]],
    device const BestTwo *partials [[buffer(1)]],
    device Neighbor *output [[buffer(2)]],
    constant uint &tiles [[buffer(3)]],
    constant float &ratio_squared [[buffer(4)]],
    uint3 tid [[thread_position_in_grid]]
) {
    const uint q = tid.x, pair = tid.y, side = tid.z;
    const uint count = pairs[pair].images[side].count;
    const uint candidates = pairs[pair].images[1 - side].count;
    if (q >= count || min(count, candidates) < 2) {
        return;
    }

    const uint width = tiles * TILE;
    BestTwo best = {FLT_MAX, FLT_MAX, 0};
    for (uint tile = 0; tile < (candidates + TILE - 1) / TILE; ++tile) {
        const BestTwo partial = partials[((pair * 2 + side) * tiles + tile) * width + q];
        best.add(partial.first, partial.index);
        best.second = min(best.second, partial.second);
    }
    output[(pair * 2 + side) * width + q] = best.first < ratio_squared * best.second
        ? Neighbor{best.index, best.first / best.second}
        : Neighbor{0xffffffffu, 1.0f};
}
