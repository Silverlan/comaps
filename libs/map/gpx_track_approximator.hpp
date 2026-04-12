#pragma once

#include "geometry/point2d.hpp"

#include <vector>

namespace gpx_routing
{

struct OffGraphSection
{
  size_t m_startPtIdx;
  size_t m_endPtIdx;
};

struct GpxApproximationResult
{
  std::vector<m2::PointD> m_waypoints;
  std::vector<OffGraphSection> m_offGraph;
};

struct GpxApproximationParams
{
  double m_deviationThresholdMeters = 35.0;
  // Hard cap on waypoints. 0 means auto-compute from track length and curvature.
  size_t m_maxWaypoints = 0;
};

GpxApproximationResult ApproximateGpxTrack(std::vector<m2::PointD> const & track,
                                            GpxApproximationParams const & params = {});

}  // namespace gpx_routing