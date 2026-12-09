#pragma once
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <vector>
namespace lidar3d_sim {
struct Beam {uint16_t horizontal, vertical; float azimuth, elevation; std::array<float,3> direction;};
inline uint8_t classify_range(double r,double minimum,double maximum) {
  if (std::isnan(r)) return 255;
  if (r==INFINITY) return 1;
  if (r<minimum) return 2;
  if (r>maximum) return 3;
  if (r==maximum) return 255;
  return 0;
}
inline std::vector<Beam> make_beams(uint32_t h,uint32_t v,double amin,double amax,double emin,double emax,uint32_t row_offset=0) {
  if (!h || !v || h>65535 || row_offset>65535 || v>65535-row_offset || !std::isfinite(amin) || !std::isfinite(amax) ||
      !std::isfinite(emin) || !std::isfinite(emax) || amin>amax || emin>emax)
    throw std::invalid_argument("invalid ray lattice");
  std::vector<Beam> result;result.reserve(static_cast<size_t>(h)*v);
  for(uint32_t j=0;j<v;++j) for(uint32_t i=0;i<h;++i) {
    const double a=amin+(h>1?(amax-amin)*i/(h-1):0);
    const double e=emin+(v>1?(emax-emin)*j/(v-1):0);
    result.push_back(Beam{static_cast<uint16_t>(i),static_cast<uint16_t>(j+row_offset),static_cast<float>(a),static_cast<float>(e),
      {static_cast<float>(std::cos(e)*std::cos(a)),static_cast<float>(std::cos(e)*std::sin(a)),static_cast<float>(std::sin(e))}});
  }
  return result;
}
inline std::vector<Beam> make_focused_beams(uint32_t h,double amin,double amax) {
  struct Band {uint32_t rows; double low_deg,high_deg;};
  constexpr std::array<Band,3> bands{{{52,-50.,-17.15},{52,-17.05,-10.45},{24,-10.35,-5.}}};
  std::vector<Beam> beams;
  beams.reserve(128*h);
  uint32_t offset=0;
  for (const auto & band : bands) {
    auto part=make_beams(h,band.rows,amin,amax,band.low_deg*M_PI/180.,
                         band.high_deg*M_PI/180.,offset);
    beams.insert(beams.end(),part.begin(),part.end());
    offset+=band.rows;
  }
  return beams;
}
}
