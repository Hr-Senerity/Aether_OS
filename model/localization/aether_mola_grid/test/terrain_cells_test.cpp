#include "aether_mola_grid/terrain_cells.hpp"
#include <array>
#include <vector>
#include <cstdio>
#include <limits>

int main()
{
  struct Grid {int width=4, height=2; double resolution=1, origin_x=-1, origin_y=0;} g;
  struct Limits {double min_range=.25, marking_range=3, clearing_range=4;} limits;
  using Point = std::array<double, 3>;
  int cells[8]={-1,-1,-1,-1,-1,-1,-1,-1};
  auto update = [&](std::vector<Point> points, size_t risks) {
      struct Output {std::vector<size_t> free, occupied;} out;
      aether_mola_grid::terrain_cells(g, limits, Point{0,0,0}, points, risks, out);
      for (auto i : out.free) {cells[i]=0;}
      for (auto i : out.occupied) {cells[i]=100;}
    };
  update({{1.1,.1,-.6},{1.2,.1,.7},{2.1,.1,.9}},1);
  if (cells[2]!=100 || cells[3]!=0 || cells[1]!=-1) {return 1;}
  update({},0);
  if (cells[2]!=100) {return 2;}
  update({{1.1,.1,0}},0);
  if (cells[2]!=0) {return 3;}
  update({{.01,0,0},{3,0,0},{-2,0,0},{1,0,std::numeric_limits<double>::quiet_NaN()}},4);
  if (cells[1]!=-1 || cells[2]!=0) {return 4;}
  update({{-.6,1.1,1.2}},1);
  if (cells[4]!=100) {return 5;}
  // Towards -X and -Y near the far boundary: old positive offsets overflowed.
  for (bool vertical : {false, true}) {
    struct TestGrid {int width=8, height=8; double resolution=.05, origin_x=0, origin_y=0;} grid;
    struct Out {std::vector<size_t> free, occupied;} out;
    std::vector<size_t> gaps;
    const Point eye = vertical ? Point{.125,.725,0} : Point{.725,.125,0};
    const std::vector<Point> ground = vertical ?
      std::vector<Point>{{.125,.325,0},{.125,.125,0}} :
      std::vector<Point>{{.325,.125,0},{.125,.125,0}};
    aether_mola_grid::terrain_cells(grid, limits, eye, ground, 0, out,
      nullptr, nullptr, nullptr, &gaps);
    if (gaps != (vertical ? std::vector<size_t>{42,34,26} : std::vector<size_t>{21,20,19})) {
      return 6;
    }
  }
  // A current object or terrain hazard between the two endpoints blocks bridging.
  for (bool vertical : {false, true}) {
    for (bool reverse : {false, true}) {
      struct TestGrid {int width=20, height=20; double resolution=.05, origin_x=0, origin_y=0;} grid;
      const auto point = [vertical](double d) {
          return vertical ? Point{.025,d,0} : Point{d,.025,0};
        };
      const auto eye = point(reverse ? 1.2 : 0.);
      for (unsigned char role : {0, 1}) {
        for (int offset : {1, 2, 3}) {
          std::array<unsigned char, 54> records{};
          records[26] = role;
          records[53] = 2;
          for (size_t risks : {1u, 2u}) {
            struct Out {std::vector<size_t> free, occupied;} out;
            std::vector<size_t> gaps;
            std::vector<Point> points{point(.525+offset*.05), point(reverse ? .525 : .725),
              point(reverse ? .725 : .525)};
            aether_mola_grid::terrain_cells(grid, limits, eye, points, risks, out,
              records.data(), nullptr, nullptr, &gaps);
            if (!gaps.empty() || out.occupied.size()!=1) {return 7;}
          }
        }
      }
    }
  }
  std::puts("PASS risk priority, slope, unknown, empty, removal, bounds, negative coordinates");
}
