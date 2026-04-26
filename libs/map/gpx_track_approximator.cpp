#include "map/gpx_track_approximator.hpp"

#include "geometry/mercator.hpp"
#include "geometry/point2d.hpp"

#include "base/logging.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace gpx_routing
{
namespace
{

std::vector<double> BuildCumulativeLengths(std::vector<m2::PointD> const & pts)
{
  std::vector<double> lens(pts.size(), 0.0);
  for (size_t i = 1; i < pts.size(); ++i)
    lens[i] = lens[i - 1] + mercator::DistanceOnEarth(pts[i - 1], pts[i]);
  return lens;
}

size_t PointAtLength(std::vector<double> const & lens, double targetLen)
{
  auto it = std::lower_bound(lens.begin(), lens.end(), targetLen);
  if (it == lens.end())
    return lens.size() - 1;
  if (it == lens.begin())
    return 0;
  auto prev = std::prev(it);
  return (targetLen - *prev < *it - targetLen)
       ? static_cast<size_t>(std::distance(lens.begin(), prev))
       : static_cast<size_t>(std::distance(lens.begin(), it));
}

std::pair<double, size_t> MaxDeviation(std::vector<m2::PointD> const & pts,
                                       size_t startIdx, size_t endIdx)
{
  double maxDev = 0.0;
  size_t worstIdx = startIdx;
  m2::PointD const a  = pts[startIdx];
  m2::PointD const b  = pts[endIdx];
  m2::PointD const ab = b - a;
  double const abLen2 = ab.SquaredLength();
  for (size_t i = startIdx + 1; i < endIdx; ++i)
  {
    double d;
    if (abLen2 < 1e-18)
    {
      d = mercator::DistanceOnEarth(a, pts[i]);
    }
    else
    {
      m2::PointD const ap = pts[i] - a;
      double const t = std::clamp(m2::DotProduct(ap, ab) / abLen2, 0.0, 1.0);
      m2::PointD const proj = a + ab * t;
      d = mercator::DistanceOnEarth(proj, pts[i]);
    }
    if (d > maxDev)
    {
      maxDev  = d;
      worstIdx = i;
    }
  }
  return {maxDev, worstIdx};
}

void Refine(std::vector<m2::PointD> const & track,
            std::vector<double> const & lens,
            size_t startIdx, size_t endIdx,
            GpxApproximationParams const & params,
            size_t budget,
            std::vector<size_t> & waypointIndices)
{
  if (endIdx <= startIdx + 1 || budget == 0)
    return;

  auto const [dev, worstIdx] = MaxDeviation(track, startIdx, endIdx);

  // Dynamic threshold: if caller left m_deviationThresholdMeters at 0,
  // look up the road rank at this segment's midpoint and use rank-appropriate
  // threshold. This naturally places more waypoints on paths and fewer on
  // motorways within the same track.
  double threshold = params.m_deviationThresholdMeters;
  if (threshold <= 0.0)
  {
    if (params.m_segmentIndex != nullptr)
      threshold = RoadSegmentIndex::ThresholdForRank(
          params.m_segmentIndex->NearestRank(track[(startIdx + endIdx) / 2]));
    else
      threshold = 18.0;
  }
  if (dev <= threshold)
    return;

  double const midLen = (lens[startIdx] + lens[endIdx]) * 0.5;
  size_t midIdx = PointAtLength(lens, midLen);

  if (midIdx == startIdx || midIdx == endIdx)
  {
    return;
  }

  // Graph-blind placement — post-processing pass will adjust if needed.
  waypointIndices.push_back(midIdx);

  double const leftLen   = lens[midIdx] - lens[startIdx];
  double const rightLen  = lens[endIdx] - lens[midIdx];
  double const total     = leftLen + rightLen;
  size_t const remaining = budget - 1;
  size_t const leftBudget = (total > 0.0)
      ? static_cast<size_t>(std::round(remaining * leftLen / total))
      : remaining / 2;
  size_t const rightBudget = remaining - leftBudget;

  Refine(track, lens, startIdx, midIdx, params, leftBudget,  waypointIndices);
  Refine(track, lens, midIdx,   endIdx, params, rightBudget, waypointIndices);
}

}  // namespace

// Post-processing pass: for each waypoint in the final list, check if it is
// safe (projects onto segment interior, not near a junction endpoint) and
// slide it along the track if needed. Runs at most maxShift*2 IsSafe() calls
// per waypoint — bounded cost regardless of track length or segment count.
void PostProcessWaypoints(std::vector<m2::PointD> const & track,
                          std::vector<size_t> & indices,
                          GpxApproximationParams const & params,
                          size_t maxShift = 8)
{
  if (params.m_segmentIndex == nullptr)
    return;

  for (size_t w = 0; w < indices.size(); ++w)
  {
    size_t const orig = indices[w];
    if (params.m_segmentIndex->IsSafe(
            track[orig],
            params.m_edgeSafeFraction,
            params.m_endpointRadiusMeters))
      continue;

    // Try forward first, then backward.
    bool found = false;
    for (size_t delta = 1; delta <= maxShift && !found; ++delta)
    {
      size_t const fwd = orig + delta;
      if (fwd < track.size() &&
          params.m_segmentIndex->IsSafe(
              track[fwd], params.m_edgeSafeFraction, params.m_endpointRadiusMeters))
      {
        indices[w] = fwd;
        found = true;
      }
      else if (orig >= delta)
      {
        size_t const bwd = orig - delta;
        if (params.m_segmentIndex->IsSafe(
                track[bwd], params.m_edgeSafeFraction, params.m_endpointRadiusMeters))
        {
          indices[w] = bwd;
          found = true;
        }
      }
    }
    // If no safe position found, keep original — accuracy over avoidance.
  }
}

double SectionCurvature(std::vector<m2::PointD> const & pts, size_t startIdx, size_t endIdx)
{
  double curvature = 0.0;
  for (size_t i = startIdx + 1; i + 1 < endIdx; ++i)
  {
    m2::PointD const v1 = pts[i]     - pts[i - 1];
    m2::PointD const v2 = pts[i + 1] - pts[i];
    double const len1 = v1.Length();
    double const len2 = v2.Length();
    if (len1 < 1e-10 || len2 < 1e-10)
      continue;
    double const cosAngle = std::clamp(m2::DotProduct(v1, v2) / (len1 * len2), -1.0, 1.0);
    curvature += std::acos(cosAngle);
  }
  return curvature;
}

GpxApproximationResult ApproximateGpxTrack(std::vector<m2::PointD> const & track,
                                            GpxApproximationParams const & params)
{
  GpxApproximationResult result;

  if (track.size() < 2)
  {
    LOG(LWARNING, ("GPX track too short to approximate, size:", track.size()));
    return result;
  }

  auto const lens = BuildCumulativeLengths(track);
  double const totalLen = lens.back();

  // Budget capped at 100: router silently truncates at 102 total waypoints.
  // Threshold stays 0 → Refine() uses dynamic rank-based value per segment.
  size_t const maxWaypoints = (params.m_maxWaypoints > 0) ? params.m_maxWaypoints : 100;
  GpxApproximationParams adjustedParams = params;
  adjustedParams.m_maxWaypoints         = maxWaypoints;
  // Leave m_deviationThresholdMeters at 0 for dynamic behaviour.

  // Phase 1: seed at 0%, 25%, 50%, 75%, 100% by arc length.
  // Interior seeds are safety-checked for all modes.
  std::vector<size_t> waypointIndices;
  waypointIndices.push_back(0);
  for (double frac : {0.25, 0.50, 0.75})
  {
    size_t idx = PointAtLength(lens, frac * totalLen);
    waypointIndices.push_back(idx);
  }
  waypointIndices.push_back(track.size() - 1);
  waypointIndices.erase(std::unique(waypointIndices.begin(), waypointIndices.end()),
                        waypointIndices.end());

  // Phase 2: adaptive refinement with curvature-weighted budget.
  std::vector<size_t> seeds = waypointIndices;

  size_t const refineBudget = (maxWaypoints > waypointIndices.size())
      ? maxWaypoints - waypointIndices.size() : 0;

  std::vector<double> segWeights;
  segWeights.reserve(seeds.size() - 1);
  double totalWeight = 0.0;
  for (size_t i = 0; i + 1 < seeds.size(); ++i)
  {
    double const segLen  = lens[seeds[i + 1]] - lens[seeds[i]];
    double const segCurv = SectionCurvature(track, seeds[i], seeds[i + 1]);
    double const w = segLen * (1.0 + segCurv);
    segWeights.push_back(w);
    totalWeight += w;
  }
  if (totalWeight < 1e-10)
    totalWeight = 1.0;

  for (size_t i = 0; i + 1 < seeds.size(); ++i)
  {
    size_t const segBudget = static_cast<size_t>(
        std::round(static_cast<double>(refineBudget) * segWeights[i] / totalWeight));
    Refine(track, lens, seeds[i], seeds[i + 1], adjustedParams, segBudget,
           waypointIndices);
  }

  std::sort(waypointIndices.begin(), waypointIndices.end());
  waypointIndices.erase(std::unique(waypointIndices.begin(), waypointIndices.end()),
                        waypointIndices.end());

  // Graph-aware post-processing: slide any waypoint that lands on or near a
  // road junction. Runs on the final list only — bounded cost, fast.
  PostProcessWaypoints(track, waypointIndices, adjustedParams);

  // Re-sort and dedup after sliding (slides are small, order usually preserved).
  std::sort(waypointIndices.begin(), waypointIndices.end());
  waypointIndices.erase(std::unique(waypointIndices.begin(), waypointIndices.end()),
                        waypointIndices.end());

  result.m_waypoints.reserve(waypointIndices.size());
  for (size_t idx : waypointIndices)
    result.m_waypoints.push_back(track[idx]);

  // Same-road pruning: if three consecutive waypoints A, B, C all snap to
  // the same OSM feature (road), B adds no routing value — the router will
  // follow that road regardless. Remove B to free budget for turns/junctions.
  // Uses a tight 60m search radius so only genuinely co-located points match.
  if (adjustedParams.m_segmentIndex != nullptr && result.m_waypoints.size() > 3)
  {
    std::vector<m2::PointD> pruned;
    pruned.reserve(result.m_waypoints.size());
    pruned.push_back(result.m_waypoints.front());
    for (size_t i = 1; i + 1 < result.m_waypoints.size(); ++i)
    {
      uint32_t const prev = adjustedParams.m_segmentIndex->NearestFeatureId(
          result.m_waypoints[i - 1]);
      uint32_t const cur  = adjustedParams.m_segmentIndex->NearestFeatureId(
          result.m_waypoints[i]);
      uint32_t const next = adjustedParams.m_segmentIndex->NearestFeatureId(
          result.m_waypoints[i + 1]);
      // Prune if redundant (all three on same road) or odd-one-out
      // (neighbors agree on road, this waypoint is on a different one).
      bool const allSame   = (prev != UINT32_MAX && cur != UINT32_MAX &&
                              next != UINT32_MAX && prev == cur && cur == next);
      bool const oddOneOut = (prev != UINT32_MAX && cur != UINT32_MAX &&
                              next != UINT32_MAX && prev == next && cur != prev);
      if (!allSame && !oddOneOut)
        pruned.push_back(result.m_waypoints[i]);
    }
    pruned.push_back(result.m_waypoints.back());
    if (pruned.size() < result.m_waypoints.size())
    {
      LOG(LINFO, ("Same-road pruning removed",
                  result.m_waypoints.size() - pruned.size(), "waypoints"));
      result.m_waypoints = std::move(pruned);
    }
  }


  // Junction-proximity removal: remove any interior waypoint that sits
  // within endpointRadiusMeters of a road endpoint (junction node).
  // The router snaps such waypoints to the junction, causing detours.
  // We simply drop them — accuracy loss is minimal since junctions are
  // where roads naturally guide the router anyway.
  if (adjustedParams.m_segmentIndex != nullptr && result.m_waypoints.size() > 2)
  {
    std::vector<m2::PointD> filtered;
    filtered.reserve(result.m_waypoints.size());
    filtered.push_back(result.m_waypoints.front());
    size_t removed = 0;
    for (size_t i = 1; i + 1 < result.m_waypoints.size(); ++i)
    {
      if (adjustedParams.m_segmentIndex->IsSafe(
              result.m_waypoints[i],
              adjustedParams.m_edgeSafeFraction,
              adjustedParams.m_endpointRadiusMeters))
        filtered.push_back(result.m_waypoints[i]);
      else
        ++removed;
    }
    filtered.push_back(result.m_waypoints.back());
    if (removed > 0)
    {
      LOG(LINFO, ("Junction-proximity removal: dropped", removed, "waypoints"));
      result.m_waypoints = std::move(filtered);
    }
  }

  // Remove any waypoint that is within kPointEqualityEps (1e-7) of a
  // previously kept waypoint — not just consecutive pairs. The router's
  // BuildRoute() checks all pairs O(n²) and silently cancels on any match.
  // We use 1e-6 for a safe margin above the router's threshold.
  {
    double const kDedupEps = 1e-6;
    std::vector<m2::PointD> deduped;
    deduped.reserve(result.m_waypoints.size());
    for (auto const & wp : result.m_waypoints)
    {
      bool duplicate = false;
      for (auto const & kept : deduped)
        if (wp.EqualDxDy(kept, kDedupEps)) { duplicate = true; break; }
      if (!duplicate)
        deduped.push_back(wp);
    }
    result.m_waypoints = std::move(deduped);
  }


  LOG(LINFO, ("GPX approximation: track points:", track.size(),
              "waypoints:", result.m_waypoints.size(),
              "max budget:", maxWaypoints,
              "dynamic-threshold:", (params.m_segmentIndex != nullptr ? "yes" : "no")));

  return result;
}

}  // namespace gpx_routing
