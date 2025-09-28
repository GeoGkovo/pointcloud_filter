#define EXPORT __attribute__((visibility("default")))

#include <cuda_runtime.h>
#include <thrust/device_vector.h>
#include <thrust/host_vector.h>
#include "filter.h"

namespace cc
{
    // CUDA kernel to filter points based on z values
    __global__ void filterPointsKernel(const float *input, float *output, int num_points, float z_min, float z_max, int *out_size)
    {
        int idx = blockIdx.x * blockDim.x + threadIdx.x;
        if (idx < num_points)
        {
            float x = input[3 * idx];
            float y = input[3 * idx + 1];
            float z = input[3 * idx + 2];

            if (z > z_min && z < z_max)
            {
                int out_idx = atomicAdd(out_size, 1);
                output[3 * out_idx] = x;
                output[3 * out_idx + 1] = y;
                output[3 * out_idx + 2] = z;
            }
        }
    }

    // Host function to invoke the CUDA kernel
    EXPORT void filterPointCloudCUDA(const thrust::host_vector<float> &input_cloud, thrust::host_vector<float> &filtered_cloud, float z_min, float z_max)
    {
        int num_points = input_cloud.size() / 3;

        // Device memory allocation
        thrust::device_vector<float> d_input_cloud = input_cloud;
        thrust::device_vector<float> d_filtered_cloud(input_cloud.size());
        thrust::device_vector<int> d_out_size(1, 0); // Atomic counter for filtered points

        // Kernel execution
        int threads_per_block = 256;
        int blocks_per_grid = (num_points + threads_per_block - 1) / threads_per_block;
        filterPointsKernel<<<blocks_per_grid, threads_per_block>>>(thrust::raw_pointer_cast(d_input_cloud.data()),
                                                                   thrust::raw_pointer_cast(d_filtered_cloud.data()),
                                                                   num_points, z_min, z_max,
                                                                   thrust::raw_pointer_cast(d_out_size.data()));
        cudaDeviceSynchronize();

        // Copy filtered size and filtered cloud back to host
        int filtered_size = d_out_size[0];
        filtered_cloud.resize(filtered_size * 3);
        thrust::copy(d_filtered_cloud.begin(), d_filtered_cloud.begin() + filtered_size * 3, filtered_cloud.begin());
    }
}
