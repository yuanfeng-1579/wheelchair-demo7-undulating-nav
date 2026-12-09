#include "lidar3d_sim/scan_geometry.hpp"
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
using namespace lidar3d_sim;
void expect(bool ok, const char * message) {if (!ok) throw std::runtime_error(message);}
int main() {
  const auto beams = make_beams(2, 2, -M_PI/4, M_PI/4, -M_PI/6, 0.0);
  expect(beams.size()==4, "full lattice not retained");
  expect(beams[2].horizontal==0 && beams[2].vertical==1, "vertical-major ordering wrong");
  expect(std::abs(beams[0].direction[2]+0.5)<1e-6, "negative elevation must point down");
  expect(beams[0].direction[1]<0 && beams[1].direction[1]>0, "left/right axes inverted");
  expect(std::abs(beams[3].elevation)<1e-6, "upper elevation endpoint missing");
  expect(classify_range(1.0,0.1,15.0)==0, "finite return should be valid");
  expect(classify_range(0.1,0.1,15.0)==0, "range min should be inclusive");
  expect(classify_range(0.05,0.1,15.0)==2, "below minimum misclassified");
  expect(classify_range(16,0.1,15)==3, "above maximum misclassified");
  expect(classify_range(15,0.1,15)==255, "exact max has ambiguous source semantics");
  expect(classify_range(std::numeric_limits<double>::infinity(),0.1,15)==1, "positive Inf lost");
  expect(classify_range(-std::numeric_limits<double>::infinity(),0.1,15)==2, "negative Inf lost");
  expect(classify_range(std::numeric_limits<double>::quiet_NaN(),0.1,15)==255, "NaN must remain unknown invalid");
  bool rejected=false; try {make_beams(0,128,-1,1,-.8,-.1);} catch(const std::invalid_argument&){rejected=true;}
  expect(rejected,"zero horizontal count accepted");
  const auto full=make_beams(360,128,-M_PI/3,M_PI/3,-50*M_PI/180,-5*M_PI/180);
  expect(full.size()==46080 && full.back().horizontal==359 && full.back().vertical==127,"standard ray count wrong");
  const auto band=make_beams(2,2,-1,1,-.3,-.1,52);
  expect(band.front().vertical==52 && band.back().vertical==53, "focused band indices must be global");
  const auto focused=make_focused_beams(360,-M_PI/3,M_PI/3);
  unsigned dense_rows=0;
  for (size_t i=0;i<focused.size();i+=360) {
    const double ground_x=-.6/std::tan(focused[i].elevation);
    if (ground_x>=2. && ground_x<=3.) ++dense_rows;
    if (i) expect(focused[i].elevation>focused[i-360].elevation,"nonmonotonic physical elevation");
  }
  expect(focused.size()==46080 && dense_rows>=40 && focused.back().vertical==127,
         "focused profile did not preserve total size and far-row density");
  std::cout<<"scan_geometry: all lattice, axes and invalid-return checks passed\n";
  return 0;
}
