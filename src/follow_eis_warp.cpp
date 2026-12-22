// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
#include "follow_eis_warp.hpp"

#include <sys/stat.h>
#include <map>
#include <stdexcept>
#include <string>
#include <tuple>

#define CL_HPP_ENABLE_EXCEPTIONS
#define CL_HPP_TARGET_OPENCL_VERSION 200
#define CL_HPP_MINIMUM_OPENCL_VERSION 120
#include <CL/opencl.hpp>

namespace go2::preview {
namespace {
// Sample the original eye directly from the packed stereo NV12 frame. The
// mesh and all detection coordinates stay in the calibrated 640x400 space.
constexpr char kSource[] = R"CLC(
__kernel void warp(__global const uchar* src, __global uchar* dst, __global const float2* grid,
                    int stride, int crop) {
    int x = get_global_id(0), y = get_global_id(1);
    int k = (y / 16) * 41 + x / 16;
    float2 t = (float2)(x % 16, y % 16) / 16.0f;
    float2 p = mix(mix(grid[k], grid[k+1], t.x), mix(grid[k+41], grid[k+42], t.x), t.y);
    int height = 400;
    int offset = 0;
    float luma;
    if (crop >= 0) {
        height = 1200;
        offset = crop;
        p = clamp(p * 3.0f, (float2)(1), (float2)(1917.99f, 1197.99f));
        // Separable three-tap filtering around the nearest source pixel
        // suppresses aliasing when shrinking the original 1920x1200 eye.
        float2 center = floor(p + 0.5f);
        float2 d = (p - center) * 0.5f;
        float3 wx = (float3)(0.25f-d.x, 0.5f, 0.25f+d.x);
        float3 wy = (float3)(0.25f-d.y, 0.5f, 0.25f+d.y);
        int i = ((int)center.y - 1) * stride + (int)center.x - 1 + offset;
        float3 a = convert_float3(vload3(0, src+i));
        float3 b = convert_float3(vload3(0, src+i+stride));
        float3 c = convert_float3(vload3(0, src+i+2*stride));
        luma = dot(wx, a*wy.x + b*wy.y + c*wy.z);
    } else {
        p = clamp(p, (float2)(0), (float2)(637.99f, 397.99f));
        int i = (int)p.y * stride + (int)p.x;
        float2 w = p - floor(p);
        float2 row = mix(convert_float2(vload2(0, src+i)), convert_float2(vload2(0, src+i+stride)), w.y);
        luma = mix(row.x, row.y, w.x);
    }
    dst[y*640+x] = convert_uchar_sat_rte(luma);
    if ((x | y) & 1) return;
    p *= 0.5f;
    int i = (height + (int)p.y) * stride + offset + 2*(int)p.x;
    float2 w = p - floor(p);
    float4 uv = mix(convert_float4(vload4(0, src+i)), convert_float4(vload4(0, src+i+stride)), w.y);
    vstore2(convert_uchar2_sat_rte(mix(uv.xy, uv.zw, w.x)), 0, dst+(400+y/2)*640+x);
}
)CLC";

void check(cl_int rc) {
    if (rc != CL_SUCCESS) throw std::runtime_error("OpenCL DMA-BUF error " + std::to_string(rc));
}
}  // namespace

struct Warp::Impl {
    cl::Context context{CL_DEVICE_TYPE_GPU};
    cl::CommandQueue queue{context};
    cl::Program program{context, kSource};
    cl::Kernel kernel;
    cl::Buffer mesh{context, CL_MEM_READ_ONLY, sizeof(WarpGrid)};
    clImportMemoryARM_fn import_dmabuf{};
    clEnqueueAcquireExternalMemObjectsKHR_fn acquire{};
    clEnqueueReleaseExternalMemObjectsKHR_fn release{};
    std::map<std::tuple<dev_t, ino_t, off_t>, cl::Buffer> buffers;

    Impl() {
        const auto platform = queue.getInfo<CL_QUEUE_DEVICE>().getInfo<CL_DEVICE_PLATFORM>();
        auto symbol = [&](const char* name) { return clGetExtensionFunctionAddressForPlatform(platform(), name); };
        import_dmabuf = reinterpret_cast<clImportMemoryARM_fn>(symbol("clImportMemoryARM"));
        acquire = reinterpret_cast<clEnqueueAcquireExternalMemObjectsKHR_fn>(
            symbol("clEnqueueAcquireExternalMemObjectsKHR"));
        release = reinterpret_cast<clEnqueueReleaseExternalMemObjectsKHR_fn>(
            symbol("clEnqueueReleaseExternalMemObjectsKHR"));
        if (!import_dmabuf || !acquire || !release) throw std::runtime_error("GPU lacks DMA-BUF support");
        try {
            program.build();
        } catch (const cl::Error&) {
            throw std::runtime_error(program.getBuildInfo<CL_PROGRAM_BUILD_LOG>(queue.getInfo<CL_QUEUE_DEVICE>()));
        }
        kernel = cl::Kernel(program, "warp");
    }

    cl::Buffer buffer(int fd, int bytes) {
        struct stat info{};
        if (fstat(fd, &info) || info.st_size < bytes) throw std::runtime_error("short NV12 DMA-BUF");
        const auto key = std::make_tuple(info.st_dev, info.st_ino, info.st_size);
        auto it = buffers.find(key);
        if (it != buffers.end()) return it->second;
        if (buffers.size() >= 24) buffers.clear();
        const cl_import_properties_arm props[] = {CL_IMPORT_TYPE_ARM, CL_IMPORT_TYPE_DMA_BUF_ARM, 0};
        cl_int rc{};
        cl::Buffer memory(import_dmabuf(context(), CL_MEM_READ_WRITE, props, &fd, info.st_size, &rc));
        check(rc);
        buffers.emplace(key, memory);
        return memory;
    }
};

Warp::Warp() : impl_(std::make_unique<Impl>()) {}
Warp::~Warp() = default;

void Warp::render(int input_fd, int output_fd, int stride, int crop, const WarpGrid& grid) {
    auto& gpu = *impl_;
    auto source = gpu.buffer(input_fd, stride * (crop < 0 ? 600 : 1800));
    auto target = gpu.buffer(output_fd, 640 * 600);
    cl_mem objects[] = {source(), target()};
    gpu.kernel.setArg(0, source);
    gpu.kernel.setArg(1, target);
    gpu.kernel.setArg(2, gpu.mesh);
    gpu.kernel.setArg(3, stride);
    gpu.kernel.setArg(4, crop);
    gpu.queue.enqueueWriteBuffer(gpu.mesh, CL_TRUE, 0, sizeof(grid), grid.data());
    check(gpu.acquire(gpu.queue(), 2, objects, 0, nullptr, nullptr));
    const size_t size[] = {640, 400};
    const cl_int run = clEnqueueNDRangeKernel(gpu.queue(), gpu.kernel(), 2, nullptr, size, nullptr, 0, nullptr, nullptr);
    const cl_int released = gpu.release(gpu.queue(), 2, objects, 0, nullptr, nullptr);
    gpu.queue.finish();
    check(run);
    check(released);
}

}  // namespace go2::preview
