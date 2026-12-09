#pragma once
// Bridges the CUDA and HIP runtime APIs, so that one source compiles for AMD (hipcc) and
// NVIDIA (nvcc). Only include from translation units built by nvcc / hipcc.
// (Same approach as the Mandelbrot explorer's gpu_compat.hpp.)
#include <stdexcept>
#include <string>

#if defined(__HIP__) || defined(__HIPCC__)
#include <hip/hip_runtime.h>
#define MESH_BEM_GPU_BACKEND "hip"
#define gpuSuccess hipSuccess
#define gpuError_t hipError_t
#define gpuGetErrorString hipGetErrorString
#define gpuGetLastError hipGetLastError
#define gpuDeviceProp_t hipDeviceProp_t
#define gpuGetDeviceProperties hipGetDeviceProperties
#define gpuGetDeviceCount hipGetDeviceCount
#define gpuGetDevice hipGetDevice
#define gpuSetDevice hipSetDevice
#define gpuMalloc hipMalloc
#define gpuFree hipFree
#define gpuMemcpy hipMemcpy
#define gpuMemcpyHostToDevice hipMemcpyHostToDevice
#define gpuMemcpyDeviceToHost hipMemcpyDeviceToHost
#define gpuStream_t hipStream_t
#define gpuStreamCreate hipStreamCreate
#define gpuStreamDestroy hipStreamDestroy
#define gpuStreamSynchronize hipStreamSynchronize
#define gpuMemcpyAsync hipMemcpyAsync
#define gpuHostAlloc(ptr, size) hipHostMalloc(ptr, size, hipHostMallocDefault)
#define gpuFreeHost hipHostFree
#define gpuEvent_t hipEvent_t
#define gpuEventCreate hipEventCreate
#define gpuEventDestroy hipEventDestroy
#define gpuEventRecord hipEventRecord
#define gpuEventSynchronize hipEventSynchronize
#define gpuEventElapsedTime hipEventElapsedTime
#elif defined(__CUDACC__)
#include <cuda_runtime.h>
#define MESH_BEM_GPU_BACKEND "cuda"
#define gpuSuccess cudaSuccess
#define gpuError_t cudaError_t
#define gpuGetErrorString cudaGetErrorString
#define gpuGetLastError cudaGetLastError
#define gpuDeviceProp_t cudaDeviceProp
#define gpuGetDeviceProperties cudaGetDeviceProperties
#define gpuGetDeviceCount cudaGetDeviceCount
#define gpuGetDevice cudaGetDevice
#define gpuSetDevice cudaSetDevice
#define gpuMalloc cudaMalloc
#define gpuFree cudaFree
#define gpuMemcpy cudaMemcpy
#define gpuMemcpyHostToDevice cudaMemcpyHostToDevice
#define gpuMemcpyDeviceToHost cudaMemcpyDeviceToHost
#define gpuStream_t cudaStream_t
#define gpuStreamCreate cudaStreamCreate
#define gpuStreamDestroy cudaStreamDestroy
#define gpuStreamSynchronize cudaStreamSynchronize
#define gpuMemcpyAsync cudaMemcpyAsync
#define gpuHostAlloc(ptr, size) cudaMallocHost(ptr, size)
#define gpuFreeHost cudaFreeHost
#define gpuEvent_t cudaEvent_t
#define gpuEventCreate cudaEventCreate
#define gpuEventDestroy cudaEventDestroy
#define gpuEventRecord cudaEventRecord
#define gpuEventSynchronize cudaEventSynchronize
#define gpuEventElapsedTime cudaEventElapsedTime
#else
#error "gpu_compat.hpp must be compiled as CUDA or HIP"
#endif

// errors become exceptions: mesh_bem reports them like any other failure
#define GPU_CHECK(call)                                                                                                \
    do                                                                                                                 \
    {                                                                                                                  \
        gpuError_t gpu_check_err_ = (call);                                                                            \
        if (gpu_check_err_ != gpuSuccess)                                                                              \
        {                                                                                                              \
            throw std::runtime_error(std::string("GPU error at " __FILE__ ":") + std::to_string(__LINE__) + ": " +    \
                                     gpuGetErrorString(gpu_check_err_));                                               \
        }                                                                                                              \
    } while (0)
