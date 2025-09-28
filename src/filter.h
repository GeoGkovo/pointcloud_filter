#include <thrust/host_vector.h>
namespace cc
{
    extern "C" void filterPointCloudCUDA(const thrust::host_vector<float> &input_cloud, thrust::host_vector<float> &filtered_cloud, float z_min, float z_max);

} // namespace cc
