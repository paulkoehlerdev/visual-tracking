#include <metal_stdlib>
using namespace metal;

kernel void stereo_scores(
    device const uchar *left [[buffer(0)]],
    device const uchar *right [[buffer(1)]],
    device const int4 *positions [[buffer(2)]],
    device float *scores [[buffer(3)]],
    constant int4 &dims [[buffer(4)]],
    uint2 index [[thread_position_in_grid]]
) {
    const int width = dims.x, height = dims.y;
    const int4 p = positions[index.y];
    const int xr = p.z - dims.w - int(index.x);
    const uint output = index.y * uint(dims.z) + index.x;
    if (p.x < 4 || p.x >= width - 4 || xr < 4 || xr >= width - 4 ||
        p.y < 4 || p.y >= height - 4 || p.w < 4 || p.w >= height - 4) {
        scores[output] = -1;
        return;
    }
    int sum_l = 0, sum_r = 0, square_l = 0, square_r = 0, dot = 0;
    for (int dy = -4; dy <= 4; dy += 2) {
        for (int dx = -4; dx <= 4; dx += 2) {
            const int a = left[(p.y + dy) * width + p.x + dx];
            const int b = right[(p.w + dy) * width + xr + dx];
            sum_l += a;
            sum_r += b;
            square_l += a * a;
            square_r += b * b;
            dot += a * b;
        }
    }
    const int variance_l = 25 * square_l - sum_l * sum_l;
    const int variance_r = 25 * square_r - sum_r * sum_r;
    scores[output] = min(variance_l, variance_r) < 100 ? -1 :
        float(25 * dot - sum_l * sum_r) / sqrt(float(variance_l) * float(variance_r));
}
