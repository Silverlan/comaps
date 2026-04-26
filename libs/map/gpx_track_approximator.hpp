#pragma once

#include "geometry/point2d.hpp"
#include "geometry/mercator.hpp"

#include <algorithm>
#include <cstdint>
#include <limits>
#include <vector>

namespace gpx_routing
{

struct RoadSegment
{
  m2::PointD m_a;
  m2::PointD m_b;
  uint8_t    m_rank = 0;      // ftypes::IsWayChecker::SearchRank
  uint32_t   m_featureId = 0; // OSM feature index for same-road detection
  bool       m_isLink = false; // highway=*_link (ramp/connector)
};

// Road segments and endpoints near the track.
// Provides per-point rank lookup for dynamic threshold and endpoint safety.
struct RoadSegmentIndex
{
  struct RoadEndpoint
  {
    m2::PointD m_pt;
    uint8_t    m_maxRank = 0;  // max rank of all segments meeting at this node
  };

  std::vector<RoadSegment>  m_segments;
  std::vector<RoadEndpoint> m_endpoints;  // sorted by pt.x, deduplicated

  // Avoidance radius by rank — larger roads need bigger radii because
  // router graph nodes can be further from our feature geometry.
  // Minor paths (rank 3-4) use small radii to preserve winding track accuracy.
  static double EndpointRadiusForRank(uint8_t rank)
  {
    if (rank >= 7) return 60.0;  // motorway/trunk interchange
    if (rank >= 6) return 45.0;  // primary/secondary
    if (rank >= 5) return 30.0;  // tertiary/unclassified
    if (rank >= 4) return 10.0;  // service/track
    return 4.0;                  // footway/path/cycleway
  }

  // Deviation threshold by rank — higher roads need coarser thresholds.
  static double ThresholdForRank(uint8_t rank)
  {
    switch (rank)
    {
    case 0: case 1: case 2: case 3: return 8.0;   // track/path/service
    case 4:                         return 12.0;  // unclassified/living_street
    case 5:                         return 18.0;  // residential
    case 6:                         return 25.0;  // primary/secondary/tertiary
    case 7:                         return 35.0;  // motorway/trunk
    default:                        return 18.0;
    }
  }



  // Projects pt onto the nearest non-link segment within searchRadiusMeters.
  // Returns the projected point, which is centered on the road geometry.
  // Falls back to pt itself if no segment found.
  m2::PointD NearestProjection(m2::PointD const & pt,
                               double searchRadiusMeters = 30.0) const
  {
    if (m_segments.empty())
      return pt;
    double const xSearch = mercator::MetersToMercator(searchRadiusMeters);
    double bestDist = std::numeric_limits<double>::max();
    m2::PointD bestProj = pt;
    for (auto const & seg : m_segments)
    {
      if (seg.m_isLink) continue;  // skip ramps/connectors
      if (seg.m_a.x < pt.x - xSearch && seg.m_b.x < pt.x - xSearch) continue;
      if (seg.m_a.x > pt.x + xSearch && seg.m_b.x > pt.x + xSearch) continue;
      m2::PointD const ab = seg.m_b - seg.m_a;
      double const len2 = ab.SquaredLength();
      if (len2 < 1e-18) continue;
      m2::PointD const ap = pt - seg.m_a;
      double const t = std::clamp((ap.x * ab.x + ap.y * ab.y) / len2, 0.1, 0.9);
      m2::PointD const proj = seg.m_a + ab * t;
      double const dist = mercator::DistanceOnEarth(pt, proj);
      if (dist < bestDist) { bestDist = dist; bestProj = proj; }
    }
    return bestProj;
  }

  // Returns feature ID of nearest segment, or UINT32_MAX if none found.
  uint32_t NearestFeatureId(m2::PointD const & pt,
                            double searchRadiusMeters = 60.0) const
  {
    if (m_segments.empty())
      return UINT32_MAX;
    double const xSearch = mercator::MetersToMercator(searchRadiusMeters);
    double bestDist = std::numeric_limits<double>::max();
    uint32_t bestId = UINT32_MAX;
    for (auto const & seg : m_segments)
    {
      if (seg.m_a.x < pt.x - xSearch && seg.m_b.x < pt.x - xSearch) continue;
      if (seg.m_a.x > pt.x + xSearch && seg.m_b.x > pt.x + xSearch) continue;
      m2::PointD const ab = seg.m_b - seg.m_a;
      double const len2   = ab.SquaredLength();
      if (len2 < 1e-18) continue;
      m2::PointD const ap = pt - seg.m_a;
      double const t = std::clamp((ap.x * ab.x + ap.y * ab.y) / len2, 0.0, 1.0);
      m2::PointD const proj = seg.m_a + ab * t;
      double const dist = mercator::DistanceOnEarth(pt, proj);
      if (dist < bestDist) { bestDist = dist; bestId = seg.m_featureId; }
    }
    return bestId;
  }

  // Returns rank of nearest segment within searchRadiusMeters. Default 3.
  uint8_t NearestRank(m2::PointD const & pt,
                      double searchRadiusMeters = 150.0) const
  {
    if (m_segments.empty())
      return 3;
    double const xSearch = mercator::MetersToMercator(searchRadiusMeters);
    double bestDist = std::numeric_limits<double>::max();
    uint8_t bestRank = 3;
    for (auto const & seg : m_segments)
    {
      if (seg.m_a.x < pt.x - xSearch && seg.m_b.x < pt.x - xSearch) continue;
      if (seg.m_a.x > pt.x + xSearch && seg.m_b.x > pt.x + xSearch) continue;
      m2::PointD const ab = seg.m_b - seg.m_a;
      double const len2   = ab.SquaredLength();
      if (len2 < 1e-18) continue;
      m2::PointD const ap = pt - seg.m_a;
      double const t = std::clamp(
          (ap.x * ab.x + ap.y * ab.y) / len2, 0.0, 1.0);
      m2::PointD const proj = seg.m_a + ab * t;
      double const dist = mercator::DistanceOnEarth(pt, proj);
      if (dist < bestDist) { bestDist = dist; bestRank = seg.m_rank; }
    }
    return bestRank;
  }

  // Returns true if |pt| is safe as a waypoint:
  // 1. Projects onto segment interior (t in [edgeFraction, 1-edgeFraction])
  // 2. Not within rank-scaled radius of any endpoint (junction node)
  bool IsSafe(m2::PointD const & pt,
              double edgeFraction         = 0.15,
              double endpointRadiusMeters = 40.0,
              double searchRadiusMeters   = 150.0) const
  {
    if (m_segments.empty())
      return true;

    // Only check endpoint proximity — the t-value check caused waypoints
    // to be placed inside roundabouts and on ramp segments, crashing the router.
    // Endpoint proximity alone correctly avoids junction nodes.
    // Scan window covers the largest possible radius (rank 7 = 60m).
    double const xTol = mercator::MetersToMercator(60.0);
    for (auto const & ep : m_endpoints)
    {
      if (ep.m_pt.x < pt.x - xTol) continue;
      if (ep.m_pt.x > pt.x + xTol) break;
      double const radius = EndpointRadiusForRank(ep.m_maxRank);
      if (mercator::DistanceOnEarth(ep.m_pt, pt) < radius)
        return false;
    }
    return true;
  }
};

struct GpxApproximationResult
{
  std::vector<m2::PointD> m_waypoints;
};

struct GpxApproximationParams
{
  // If > 0: fixed threshold for all segments.
  // If 0 and m_segmentIndex != null: dynamic per-segment rank-based threshold.
  // If 0 and m_segmentIndex == null: 18m fallback.
  double m_deviationThresholdMeters = 0.0;

  // Hard cap: router silently truncates at 102 waypoints total.
  size_t m_maxWaypoints = 0;

  // Optional segment index. When non-null:
  // - Dynamic rank-based threshold per segment in Refine()
  // - Post-processing slides waypoints away from junction endpoints
  RoadSegmentIndex const * m_segmentIndex = nullptr;
  double m_edgeSafeFraction     = 0.15;
  double m_endpointRadiusMeters = 40.0;
};

GpxApproximationResult ApproximateGpxTrack(std::vector<m2::PointD> const & track,
                                            GpxApproximationParams const & params = {});

double SectionCurvature(std::vector<m2::PointD> const & pts,
                        size_t startIdx, size_t endIdx);

}  // namespace gpx_routing
