#pragma once
#include <cmath>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include <cstddef>

namespace aether_mola_grid
{
// Risk records precede ground records. The existing grid writer commits occupied last.
// No ray clearing through unseen, occluded or unclassified space.
template<class Grid, class Limits, class XYZ, class Points, class Output>
void terrain_cells(const Grid & g, const Limits & limits, const XYZ & origin,
  const Points & points, std::size_t risks, Output & out,
  const unsigned char * records = nullptr, std::vector<std::size_t> * objects = nullptr,
  std::vector<std::size_t> * permanent = nullptr, std::vector<std::size_t> * gaps = nullptr)
{
  std::unordered_map<std::size_t, double> floor, support;
  for (std::size_t i = 0; i < points.size(); ++i) {
    const auto & p = points[i];
    const double distance = std::hypot(p[0] - origin[0], p[1] - origin[1]);
    const bool mark = i < risks;
    if (!std::isfinite(distance) || !std::isfinite(p[2]) || distance < limits.min_range ||
      distance > (mark ? limits.marking_range : limits.clearing_range))
    {
      continue;
    }
    const auto x = std::floor((p[0] - g.origin_x) / g.resolution);
    const auto y = std::floor((p[1] - g.origin_y) / g.resolution);
    if (x >= 0 && x < g.width && y >= 0 && y < g.height) {
      const auto index = static_cast<std::size_t>(y) * g.width + static_cast<std::size_t>(x);
      if (mark && records && records[27*i+26] == 2) {
        if (distance <= limits.clearing_range) {support.emplace(index, p[2]);}
        continue;
      }
      (mark ? out.occupied : out.free).push_back(index);
      if (mark && records && objects && permanent) {
        (records[27*i+26] == 1 ? *objects : *permanent).push_back(index);
      }
      if (!mark && gaps) {floor.emplace(index, p[2]);}
    }
  }
  if (!gaps) {return;}
  // Bridge at most three missing 5 cm cells between measured ground endpoints.
  // Only the grid writer may clear a previously observed ordinary object here.
  const std::size_t width = g.width;
  const std::unordered_set<std::size_t> blocked(out.occupied.begin(), out.occupied.end());
  for (auto i : blocked) {floor.erase(i); support.erase(i);}
  for (auto [start, z] : floor) {
    const auto dx = g.origin_x + (start%width + .5)*g.resolution - origin[0];
    const auto dy = g.origin_y + (start/width + .5)*g.resolution - origin[1];
    for (auto stride : {std::size_t{1}, width}) {
      if ((stride == 1) != (std::abs(dx) >= std::abs(dy))) {continue;}
      const bool backwards = stride == 1 ? dx < 0 : dy < 0;
      for (std::size_t n = 1; n <= 4 && n*g.resolution <= .201; ++n) {
        if (backwards && start < stride*n) {break;}
        const auto end = backwards ? start - stride*n : start + stride*n;
        if (stride == 1 && end/width != start/width) {break;}
        // A current hit occludes everything behind it, even with a far floor sample.
        if (blocked.count(end)) {break;}
        const auto it = floor.find(end);
        const auto other = support.find(end);
        if (it == floor.end() && other == support.end()) {continue;}
        const double far_z = it != floor.end() ? it->second : other->second;
        if (std::abs(far_z-z) <= .025) {
          for (std::size_t j = 1; j < n; ++j) {gaps->push_back(backwards ? start - stride*j : start + stride*j);}
        }
        break;
      }
    }
  }
}
}
