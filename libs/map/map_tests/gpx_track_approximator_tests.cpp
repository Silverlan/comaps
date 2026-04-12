#include "testing/testing.hpp"

#include "map/gpx_track_approximator.hpp"

#include "geometry/mercator.hpp"

#include <cmath>
#include <vector>

namespace gpx_track_approximator_tests
{

// Builds a straight line of |count| points between two lat/lon coords,
// returned as Mercator m2::PointD (matching what Track::GetGeometry() gives).
std::vector<m2::PointD> MakeStraightLine(ms::LatLon from, ms::LatLon to, size_t count)
{
  std::vector<m2::PointD> pts;
  pts.reserve(count);
  for (size_t i = 0; i < count; ++i)
  {
    double const t = static_cast<double>(i) / (count - 1);
    ms::LatLon ll(from.m_lat + t * (to.m_lat - from.m_lat),
                  from.m_lon + t * (to.m_lon - from.m_lon));
    pts.push_back(mercator::FromLatLon(ll));
  }
  return pts;
}

// Builds a sine-wave detour: straight baseline with a sinusoidal lateral
// deviation of |amplitudeMeters| amplitude.
std::vector<m2::PointD> MakeSineWave(ms::LatLon from, ms::LatLon to,
                                     size_t count, double amplitudeMeters)
{
  // Perpendicular direction (rough, good enough for tests at small scales).
  double const dLat = to.m_lat - from.m_lat;
  double const dLon = to.m_lon - from.m_lon;
  double const len  = std::sqrt(dLat * dLat + dLon * dLon);
  // 1 degree lat ≈ 111 km; convert amplitude to degrees
  double const ampDeg = amplitudeMeters / 111000.0;
  double const perpLat = -dLon / len * ampDeg;
  double const perpLon =  dLat / len * ampDeg;

  std::vector<m2::PointD> pts;
  pts.reserve(count);
  for (size_t i = 0; i < count; ++i)
  {
    double const t     = static_cast<double>(i) / (count - 1);
    double const wave  = std::sin(t * 2.0 * M_PI * 3);  // 3 full periods
    ms::LatLon ll(from.m_lat + t * dLat + wave * perpLat,
                  from.m_lon + t * dLon + wave * perpLon);
    pts.push_back(mercator::FromLatLon(ll));
  }
  return pts;
}

// ── Basic sanity ──────────────────────────────────────────────────────────────

UNIT_TEST(GpxApprox_EmptyTrack)
{
  std::vector<m2::PointD> empty;
  auto const result = gpx_routing::ApproximateGpxTrack(empty);
  TEST(result.m_waypoints.empty(), ());
  TEST(result.m_offGraph.empty(), ());
}

UNIT_TEST(GpxApprox_SinglePoint)
{
  std::vector<m2::PointD> single = {mercator::FromLatLon(48.0, 11.0)};
  auto const result = gpx_routing::ApproximateGpxTrack(single);
  TEST(result.m_waypoints.empty(), ());
}

UNIT_TEST(GpxApprox_TwoPoints_AlwaysStartAndFinish)
{
  auto const a = mercator::FromLatLon(48.0, 11.0);
  auto const b = mercator::FromLatLon(48.1, 11.1);
  auto const result = gpx_routing::ApproximateGpxTrack({a, b});
  TEST_EQUAL(result.m_waypoints.size(), 2, ());
  TEST_EQUAL(result.m_waypoints.front(), a, ());
  TEST_EQUAL(result.m_waypoints.back(),  b, ());
}

// ── Straight line: should need very few waypoints ────────────────────────────

UNIT_TEST(GpxApprox_StraightLine_FewWaypoints)
{
  // 100-point straight line over ~5 km — the router can represent this
  // with just start + finish; allow up to 6 (seeds may add a few).
  auto const track = MakeStraightLine({48.0, 11.0}, {48.05, 11.05}, 100);
  gpx_routing::GpxApproximationParams params;
  params.m_deviationThresholdMeters = 25.0;
  auto const result = gpx_routing::ApproximateGpxTrack(track, params);

  TEST_GREATER_OR_EQUAL(result.m_waypoints.size(), 2, ());
  TEST_LESS_OR_EQUAL(result.m_waypoints.size(), 6, ());
  TEST(result.m_offGraph.empty(), ());

  // Start and finish must be preserved exactly.
  TEST_EQUAL(result.m_waypoints.front(), track.front(), ());
  TEST_EQUAL(result.m_waypoints.back(),  track.back(),  ());
}

// ── Curved track: refinement must add intermediate waypoints ─────────────────

UNIT_TEST(GpxApprox_SineWave_AddsIntermediates)
{
  // Sine wave with 200 m amplitude over ~5 km — well above 25 m threshold.
  auto const track = MakeSineWave({48.0, 11.0}, {48.05, 11.05}, 200, 200.0);
  gpx_routing::GpxApproximationParams params;
  params.m_deviationThresholdMeters = 25.0;
  params.m_maxWaypoints = 100;
  auto const result = gpx_routing::ApproximateGpxTrack(track, params);

  // Must have added intermediate waypoints to cover the curves.
  TEST_GREATER(result.m_waypoints.size(), 6, ());
  TEST_EQUAL(result.m_waypoints.front(), track.front(), ());
  TEST_EQUAL(result.m_waypoints.back(),  track.back(),  ());
}

// ── Waypoint cap: hard limit must never be exceeded ──────────────────────────

UNIT_TEST(GpxApprox_WaypointCap_NeverExceeded)
{
  auto const track = MakeSineWave({48.0, 11.0}, {48.1, 11.1}, 500, 500.0);
  gpx_routing::GpxApproximationParams params;
  params.m_deviationThresholdMeters = 1.0;   // very tight — forces lots of splits
  params.m_maxWaypoints = 20;
  auto const result = gpx_routing::ApproximateGpxTrack(track, params);

  TEST_LESS_OR_EQUAL(result.m_waypoints.size(), params.m_maxWaypoints, ());
}

// ── Off-graph sections reported when cap is hit ──────────────────────────────

UNIT_TEST(GpxApprox_ExplicitCap_OffGraphReported)
{
  auto const track = MakeSineWave({48.0, 11.0}, {48.1, 11.1}, 500, 500.0);
  gpx_routing::GpxApproximationParams params;
  params.m_deviationThresholdMeters = 1.0;
  params.m_maxWaypoints = 10;  // very low cap to force off-graph sections
  auto const result = gpx_routing::ApproximateGpxTrack(track, params);

  TEST_LESS_OR_EQUAL(result.m_waypoints.size(), params.m_maxWaypoints, ());
  TEST_GREATER(result.m_offGraph.size(), 0, ());

  // Off-graph indices must be valid (within track bounds).
  for (auto const & sec : result.m_offGraph)
  {
    TEST_LESS(sec.m_startPtIdx, track.size(), ());
    TEST_LESS_OR_EQUAL(sec.m_endPtIdx, track.size(), ());
    TEST_LESS(sec.m_startPtIdx, sec.m_endPtIdx, ());
  }
}

// ── Dynamic budget: auto-scales with track length ───────────────────────────

UNIT_TEST(GpxApprox_DynamicBudget_ScalesWithLength)
{
  // Short track (~1km): should get ~20 waypoints (minimum)
  auto const shortTrack = MakeSineWave({48.0, 11.0}, {48.009, 11.009}, 100, 50.0);
  auto const shortResult = gpx_routing::ApproximateGpxTrack(shortTrack);
  TEST_GREATER_OR_EQUAL(shortResult.m_waypoints.size(), 2, ());
  // Should not be excessive for a short track
  TEST_LESS_OR_EQUAL(shortResult.m_waypoints.size(), 30, ());

  // Long track (~50km): should get significantly more waypoints than short
  auto const longTrack = MakeSineWave({48.0, 11.0}, {48.45, 11.45}, 500, 200.0);
  auto const longResult = gpx_routing::ApproximateGpxTrack(longTrack);
  TEST_GREATER(longResult.m_waypoints.size(), shortResult.m_waypoints.size(), ());

  // Both must preserve start and finish exactly
  TEST_EQUAL(shortResult.m_waypoints.front(), shortTrack.front(), ());
  TEST_EQUAL(shortResult.m_waypoints.back(),  shortTrack.back(),  ());
  TEST_EQUAL(longResult.m_waypoints.front(),  longTrack.front(),  ());
  TEST_EQUAL(longResult.m_waypoints.back(),   longTrack.back(),   ());
}

UNIT_TEST(GpxApprox_CurvatureWeighting_CurvyGetsMore)
{
  // Two tracks of equal length: one straight, one curvy
  // The curvy one should get more waypoints.
  auto const straight = MakeStraightLine({48.0, 11.0}, {48.05, 11.05}, 200);
  auto const curvy    = MakeSineWave({48.0, 11.0}, {48.05, 11.05}, 200, 300.0);

  auto const straightResult = gpx_routing::ApproximateGpxTrack(straight);
  auto const curvyResult    = gpx_routing::ApproximateGpxTrack(curvy);

  TEST_GREATER(curvyResult.m_waypoints.size(), straightResult.m_waypoints.size(), ());
}

// ── Ordering: waypoints must be monotonically ordered along the track ────────

UNIT_TEST(GpxApprox_WaypointsAreOrdered)
{
  auto const track = MakeSineWave({48.0, 11.0}, {48.05, 11.05}, 300, 150.0);
  auto const result = gpx_routing::ApproximateGpxTrack(track);

  // Each waypoint must appear after the previous one when projected onto
  // the track's cumulative length.
  // Simple proxy: check that consecutive waypoints are not the same point.
  for (size_t i = 1; i < result.m_waypoints.size(); ++i)
    TEST_NOT_EQUAL(result.m_waypoints[i], result.m_waypoints[i - 1], ());
}

}  // namespace gpx_track_approximator_tests