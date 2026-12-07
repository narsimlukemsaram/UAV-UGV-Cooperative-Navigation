#define PCL_NO_PRECOMPILE
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <Eigen/Eigen>

namespace loop_closure{

struct EIGEN_ALIGN16 oboba_point_type {
  PCL_ADD_POINT4D;
  PCL_ADD_NORMAL4D;
  float intensity;
  float residual;
  uint32_t t; // nanosec
  PCL_MAKE_ALIGNED_OPERATOR_NEW
};
};

POINT_CLOUD_REGISTER_POINT_STRUCT (
  loop_closure::oboba_point_type,
  (float, x, x)
  (float, y, y)
  (float, z, z)
  (float, intensity, intensity)
  (float, residual, residual)
  (uint32_t, t, t)
)