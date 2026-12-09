#include <cmath>
#include <sstream>

#include <pybind11/eigen.h>
#include <pybind11/pybind11.h>
#include "patchwork/patchworkpp.h"

namespace py = pybind11;

namespace {
class QuietOutput {
 public:
  QuietOutput() : old_(std::cout.rdbuf(sink_.rdbuf())) {}
  ~QuietOutput() { std::cout.rdbuf(old_); }

 private:
  std::ostringstream sink_;
  std::streambuf* old_;
};

py::dict segment(Eigen::MatrixXf points, double sensor_height, double th_dist,
                 double th_seeds, double uprightness_thr, double min_range, double max_range) {
  if (points.cols() != 3 || !points.allFinite()) {
    throw std::invalid_argument("finite Nx3 sensor coordinates required");
  }
  if (!(std::isfinite(sensor_height) && sensor_height > 0 && std::isfinite(th_dist) && th_dist > 0 &&
        std::isfinite(th_seeds) && th_seeds > 0 && uprightness_thr > 0 && uprightness_thr <= 1 &&
        min_range >= 0 && std::isfinite(max_range) && max_range > min_range)) {
    throw std::invalid_argument("invalid Patchwork++ tuning parameters");
  }
  patchwork::Params settings;
  settings.sensor_height = sensor_height;
  settings.th_dist = th_dist;
  settings.th_seeds = th_seeds;
  settings.uprightness_thr = uprightness_thr;
  settings.min_range = min_range;
  settings.max_range = max_range;
  settings.enable_RNR = false;
  QuietOutput quiet;
  patchwork::PatchWorkpp backend(settings);
  backend.estimateGround(points);
  py::dict result;
  result["ground_indices"] = backend.getGroundIndices();
  result["nonground_indices"] = backend.getNongroundIndices();
  result["native_time_us"] = backend.getTimeTaken();
  return result;
}
}

PYBIND11_MODULE(lidar3d_patchwork_tunable, module) {
  module.def("segment", &segment, py::arg("points"), py::arg("sensor_height") = 0.60,
             py::arg("th_dist") = 0.125, py::arg("th_seeds") = 0.125,
             py::arg("uprightness_thr") = 0.707, py::arg("min_range") = 0.10,
             py::arg("max_range") = 5.50);
  module.attr("upstream_commit") = "3e6903a1d5537a4cc2ace897b0bbb98a92d6014c";
}
