// Local adapter; upstream code is unmodified and BSD-2-Clause licensed.
#include <pybind11/eigen.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <sstream>
#include "patchwork/patchworkpp.h"
namespace py = pybind11;
struct QuietCout {
  std::ostringstream sink;
  std::streambuf* old;
  QuietCout():old(std::cout.rdbuf(sink.rdbuf())) {}
  ~QuietCout(){std::cout.rdbuf(old);}
};
py::dict segment(Eigen::MatrixXf points) {
  if(points.cols()!=3 || !points.allFinite()) throw std::invalid_argument("finite Nx3 sensor coordinates required");
  patchwork::Params params;
  params.sensor_height=.60; params.min_range=.10;params.max_range=5.50;
  params.enable_RNR=false; // No intensity field in the measured XYZ input.
  QuietCout silence;
  patchwork::PatchWorkpp backend(params); // Fresh adaptive state per independent input.
  backend.estimateGround(points);
  py::dict result;
  result["ground_indices"]=backend.getGroundIndices();
  result["nonground_indices"]=backend.getNongroundIndices();
  result["native_time_us"]=backend.getTimeTaken();
  return result;
}
PYBIND11_MODULE(lidar3d_patchwork_native,m) {
 m.doc()="Pinned official Patchwork++ with XYZ-only low sensor adaptation";
 m.def("segment",&segment);
 m.attr("upstream_commit")="3e6903a1d5537a4cc2ace897b0bbb98a92d6014c";
}
