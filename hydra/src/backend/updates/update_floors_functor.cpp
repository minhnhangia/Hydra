#include "hydra/backend/updates/update_floors_functor.h"

#include <config_utilities/config.h>
#include <config_utilities/factory.h>
#include <config_utilities/validation.h>
#include <glog/logging.h>
#include <nlohmann/json.hpp>
#include <spark_dsg/node_symbol.h>
#include <spark_dsg/scene_graph.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <numeric>
#include <set>
#include <sstream>
#include <tuple>

#include "hydra/common/global_info.h"
#include "hydra/utils/timing_utilities.h"

using namespace spark_dsg;

namespace hydra {
namespace {

static const auto reg = config::RegistrationWithConfig<UpdateFunctor,
                                                       UpdateFloorsFunctor,
                                                       UpdateFloorsFunctor::Config>(
    "UpdateFloorsFunctor");

using Polygon = UpdateFloorsFunctor::Polygon;
using Kind = UpdateFloorsFunctor::Sample::Kind;
using hydra::timing::ScopedTimer;

inline double deg2rad(double deg) { return deg * M_PI / 180.0; }
inline double rad2deg(double rad) { return rad * 180.0 / M_PI; }

double cross2d(const Eigen::Vector2d& o, const Eigen::Vector2d& a, const Eigen::Vector2d& b) {
  return (a.x() - o.x()) * (b.y() - o.y()) - (a.y() - o.y()) * (b.x() - o.x());
}

// Andrew's monotone chain; returns the hull counter-clockwise
Polygon convexHull(std::vector<Eigen::Vector2d> points) {
  std::sort(points.begin(), points.end(), [](const auto& a, const auto& b) {
    return a.x() < b.x() || (a.x() == b.x() && a.y() < b.y());
  });
  points.erase(std::unique(points.begin(), points.end()), points.end());
  if (points.size() < 3) {
    return points;
  }

  Polygon hull(2 * points.size());
  size_t k = 0;
  for (size_t i = 0; i < points.size(); ++i) {
    while (k >= 2 && cross2d(hull[k - 2], hull[k - 1], points[i]) <= 0) {
      --k;
    }
    hull[k++] = points[i];
  }

  for (size_t i = points.size() - 1, t = k + 1; i > 0; --i) {
    while (k >= t && cross2d(hull[k - 2], hull[k - 1], points[i - 1]) <= 0) {
      --k;
    }
    hull[k++] = points[i - 1];
  }

  hull.resize(k - 1);
  return hull;
}

// Hull of the points grown by a disc of the given radius (approximated by 8 points)
Polygon bufferedHull(const std::vector<Eigen::Vector2d>& points, double radius) {
  std::vector<Eigen::Vector2d> grown;
  grown.reserve(points.size() * 8);
  for (const auto& p : points) {
    for (size_t i = 0; i < 8; ++i) {
      const double theta = i * M_PI / 4.0;
      grown.push_back(p + radius * Eigen::Vector2d(std::cos(theta), std::sin(theta)));
    }
  }
  return convexHull(grown);
}

double polygonArea(const Polygon& polygon) {
  if (polygon.size() < 3) {
    return 0.0;
  }

  double area = 0.0;
  for (size_t i = 0; i < polygon.size(); ++i) {
    const auto& a = polygon[i];
    const auto& b = polygon[(i + 1) % polygon.size()];
    area += a.x() * b.y() - b.x() * a.y();
  }
  return std::abs(area) / 2.0;
}

bool contains(const Polygon& polygon, const Eigen::Vector2d& p) {
  if (polygon.size() < 3) {
    return false;
  }

  bool inside = false;
  for (size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
    const auto& a = polygon[i];
    const auto& b = polygon[j];
    if ((a.y() > p.y()) != (b.y() > p.y()) &&
        p.x() < (b.x() - a.x()) * (p.y() - a.y()) / (b.y() - a.y()) + a.x()) {
      inside = !inside;
    }
  }
  return inside;
}

// distance from p to the polygon (0 inside)
double distanceTo(const Polygon& polygon, const Eigen::Vector2d& p) {
  if (polygon.empty()) {
    return std::numeric_limits<double>::infinity();
  }

  if (contains(polygon, p)) {
    return 0.0;
  }

  double best = std::numeric_limits<double>::infinity();
  for (size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
    const Eigen::Vector2d ab = polygon[i] - polygon[j];
    const double len2 = ab.squaredNorm();
    const double t = len2 > 0.0 ? std::clamp((p - polygon[j]).dot(ab) / len2, 0.0, 1.0) : 0.0;
    best = std::min(best, (p - (polygon[j] + t * ab)).norm());
  }
  return best;
}

// whether a free-space place has an obstacle point beneath it at height z (its floor)
bool hasSupportAt(const PlaceNodeAttributes& attrs, double z, double tolerance) {
  const Eigen::Vector3d& pos = attrs.position;
  const double radius = std::max(attrs.distance, 0.3) + 0.1;
  for (const auto& info : attrs.voxblox_mesh_connections) {
    const Eigen::Vector3d parent(info.voxel_pos[0], info.voxel_pos[1], info.voxel_pos[2]);
    if (!parent.allFinite() || (parent - pos).head<2>().norm() > radius) {
      continue;
    }

    if (std::abs(parent.z() - z) <= tolerance) {
      return true;
    }
  }
  return false;
}

Eigen::Vector2d centroid(const Polygon& polygon) {
  Eigen::Vector2d sum = Eigen::Vector2d::Zero();
  for (const auto& p : polygon) {
    sum += p;
  }
  return polygon.empty() ? sum : Eigen::Vector2d(sum / polygon.size());
}

std::vector<Eigen::Vector3d> toFootprint(const Polygon& polygon, double z) {
  std::vector<Eigen::Vector3d> footprint;
  for (const auto& p : polygon) {
    footprint.emplace_back(p.x(), p.y(), z);
  }
  return footprint;
}

struct Peak {
  double z;
  double weight;
};

// Peaks of a weighted 1D distribution, smoothed and non-maximum suppressed
std::vector<Peak> findPeaks(const std::vector<std::pair<double, double>>& values,
                            double resolution,
                            double sigma,
                            double min_weight,
                            double min_separation,
                            double refine_radius) {
  if (values.empty()) {
    return {};
  }

  double z_min = values.front().first;
  double z_max = z_min;
  for (const auto& [z, w] : values) {
    z_min = std::min(z_min, z);
    z_max = std::max(z_max, z);
  }

  const double pad = 3.0 * sigma + resolution;
  z_min -= pad;
  const size_t num_bins = static_cast<size_t>(std::ceil((z_max + pad - z_min) / resolution)) + 1;
  std::vector<double> bins(num_bins, 0.0);
  for (const auto& [z, w] : values) {
    bins[static_cast<size_t>((z - z_min) / resolution)] += w;
  }

  const int radius = std::max(1, static_cast<int>(std::ceil(3.0 * sigma / resolution)));
  std::vector<double> kernel(2 * radius + 1);
  for (int i = -radius; i <= radius; ++i) {
    const double x = i * resolution;
    kernel[i + radius] = std::exp(-0.5 * x * x / (sigma * sigma));
  }
  const double kernel_sum = std::accumulate(kernel.begin(), kernel.end(), 0.0);

  std::vector<double> smoothed(num_bins, 0.0);
  for (size_t i = 0; i < num_bins; ++i) {
    for (int k = -radius; k <= radius; ++k) {
      const int j = static_cast<int>(i) + k;
      if (j >= 0 && j < static_cast<int>(num_bins)) {
        smoothed[i] += bins[j] * kernel[k + radius] / kernel_sum;
      }
    }
  }

  // weight of a peak is the (unsmoothed) mass within the refine radius
  std::vector<Peak> candidates;
  for (size_t i = 0; i < num_bins; ++i) {
    const double left = i > 0 ? smoothed[i - 1] : 0.0;
    const double right = i + 1 < num_bins ? smoothed[i + 1] : 0.0;
    if (smoothed[i] <= 0.0 || smoothed[i] < right || smoothed[i] <= left) {
      continue;
    }

    const double z_peak = z_min + (i + 0.5) * resolution;
    double mass = 0.0;
    double weighted_z = 0.0;
    for (const auto& [z, w] : values) {
      if (std::abs(z - z_peak) <= refine_radius) {
        mass += w;
        weighted_z += w * z;
      }
    }

    if (mass >= min_weight) {
      candidates.push_back({weighted_z / mass, mass});
    }
  }

  std::sort(candidates.begin(), candidates.end(), [](const auto& a, const auto& b) {
    return a.weight > b.weight;
  });

  std::vector<Peak> peaks;
  for (const auto& candidate : candidates) {
    const bool suppressed = std::any_of(peaks.begin(), peaks.end(), [&](const auto& p) {
      return std::abs(p.z - candidate.z) < min_separation;
    });
    if (!suppressed) {
      peaks.push_back(candidate);
    }
  }

  return peaks;
}

// value below which the given share of the values lies (0 without values)
double quantile(std::vector<double> values, double share) {
  if (values.empty()) {
    return 0.0;
  }
  const size_t i = std::min(values.size() - 1, static_cast<size_t>(share * values.size()));
  std::nth_element(values.begin(), values.begin() + i, values.end());
  return values[i];
}

// slope dz/ds at each point of a path, fitted over a window of arc length that always
// includes both neighbours
std::vector<double> pathSlopes(const std::vector<Eigen::Vector3d>& path,
                               const std::vector<double>& s,
                               double window) {
  std::vector<double> slopes(path.size(), 0.0);
  for (size_t i = 0; i < path.size(); ++i) {
    size_t first = i > 0 ? i - 1 : i;
    size_t last = std::min(i + 1, path.size() - 1);
    while (first > 0 && s[i] - s[first - 1] <= window / 2.0) {
      --first;
    }
    while (last + 1 < path.size() && s[last + 1] - s[i] <= window / 2.0) {
      ++last;
    }

    const double n = last - first + 1;
    double mean_s = 0.0;
    double mean_z = 0.0;
    for (size_t j = first; j <= last; ++j) {
      mean_s += s[j] / n;
      mean_z += path[j].z() / n;
    }
    double s_var = 0.0;
    double sz_cov = 0.0;
    for (size_t j = first; j <= last; ++j) {
      s_var += (s[j] - mean_s) * (s[j] - mean_s);
      sz_cov += (s[j] - mean_s) * (path[j].z() - mean_z);
    }
    slopes[i] = s_var > 1.0e-6 ? sz_cov / s_var : 0.0;
  }
  return slopes;
}

// Slope of a climb without the landings in it, for climbs whose landings are too short for
// the slope window. The heights are fitted with straight pieces (least squares, one more
// piece only if it explains more than noise would: BIC); pieces flatter than `landing_ratio`
// times the whole climb are landings, and the median of the others by length is returned.
double slopeBetweenLandings(const std::vector<Eigen::Vector3d>& path,
                            const std::vector<double>& s,
                            double landing_ratio) {
  constexpr size_t min_points = 3;      // per piece
  constexpr double min_noise = 0.005;  // of the heights [m]
  const size_t n = path.size();

  // sums of 1, s, z, s^2, s*z, z^2 over the first i points, for line fits in O(1)
  using Sums = Eigen::Matrix<double, 6, 1>;
  std::vector<Sums, Eigen::aligned_allocator<Sums>> sums(n + 1, Sums::Zero());
  for (size_t i = 0; i < n; ++i) {
    const double u = s[i] - s[0];
    const double z = path[i].z() - path[0].z();
    Sums terms;
    terms << 1.0, u, z, u * u, u * z, z * z;
    sums[i + 1] = sums[i] + terms;
  }
  // slope and squared residuals of the line through points [first, end)
  const auto fit = [&](size_t first, size_t end) -> std::pair<double, double> {
    const Sums m = sums[end] - sums[first];
    const double s_var = m[3] - m[1] * m[1] / m[0];
    const double sz_cov = m[4] - m[1] * m[2] / m[0];
    const double z_var = m[5] - m[2] * m[2] / m[0];
    const double slope = s_var > 1.0e-6 ? sz_cov / s_var : 0.0;
    return {slope, std::max(0.0, z_var - slope * sz_cov)};
  };
  const double whole = std::abs(fit(0, n).first);
  if (n < 2 * min_points) {
    return whole;
  }

  // height noise, from each point's distance to the line through its neighbours
  std::vector<double> deviations;
  for (size_t i = 1; i + 1 < n; ++i) {
    const double ds = s[i + 1] - s[i - 1];
    if (ds > 1.0e-6) {
      const double t = (s[i] - s[i - 1]) / ds;
      const double dz = path[i].z() - (1.0 - t) * path[i - 1].z() - t * path[i + 1].z();
      deviations.push_back(std::abs(dz) / std::sqrt(1.0 + t * t + (1.0 - t) * (1.0 - t)));
    }
  }
  const double noise = std::max(min_noise, quantile(deviations, 0.5) / 0.6745);
  const double piece_cost = 3.0 * noise * noise * std::log(static_cast<double>(n));

  // cheapest pieces that end at each point
  std::vector<double> cost(n + 1, std::numeric_limits<double>::infinity());
  std::vector<size_t> start(n + 1, 0);
  cost[0] = 0.0;
  for (size_t end = min_points; end <= n; ++end) {
    for (size_t first = 0; first + min_points <= end; ++first) {
      const double total = cost[first] + fit(first, end).second + piece_cost;
      if (total < cost[end]) {
        cost[end] = total;
        start[end] = first;
      }
    }
  }

  std::vector<std::pair<double, double>> runs;  // slope, length
  double length = 0.0;
  for (size_t end = n; end > 0; end = start[end]) {
    const double slope = std::abs(fit(start[end], end).first);
    if (slope >= landing_ratio * whole) {
      runs.push_back({slope, s[end - 1] - s[start[end]]});
      length += runs.back().second;
    }
  }
  std::sort(runs.begin(), runs.end());
  double below = 0.0;
  for (const auto& [slope, run] : runs) {
    below += run;
    if (below >= 0.5 * length) {
      return slope;
    }
  }
  return whole;
}

}  // namespace

std::optional<NodeId> getFloorTag(const NodeAttributes& attrs, const std::string& key) {
  const auto& contents = attrs.metadata.get();
  if (!contents.is_object() || !contents.contains(key) || !contents[key].is_number()) {
    return std::nullopt;
  }
  return contents[key].get<NodeId>();
}

bool isCrossFloorEdge(const EdgeAttributes& attrs) {
  const auto& contents = attrs.metadata.get();
  return contents.is_object() && contents.contains("cross_floor") &&
         contents["cross_floor"].is_boolean() && contents["cross_floor"].get<bool>();
}

void declare_config(UpdateFloorsFunctor::Config& config) {
  using namespace config;
  name("UpdateFloorsFunctor::Config");
  field(config.places_layer, "places_layer");
  field(config.assigned_layers, "assigned_layers");
  field(config.body_height, "body_height", "m");
  field(config.slope_window_m, "slope_window_m", "m");
  field(config.flat_slope_deg, "flat_slope_deg", "deg");
  field(config.flat_pitch_deg, "flat_pitch_deg", "deg");
  field(config.transition_slope_deg, "transition_slope_deg", "deg");
  field(config.transition_pitch_deg, "transition_pitch_deg", "deg");
  field(config.min_transition_rise_m, "min_transition_rise_m", "m");
  field(config.histogram_resolution_m, "histogram_resolution_m", "m");
  field(config.histogram_sigma_m, "histogram_sigma_m", "m");
  field(config.min_level_separation_m, "min_level_separation_m", "m");
  field(config.min_peak_weight, "min_peak_weight");
  field(config.place_weight, "place_weight");
  field(config.level_tolerance_m, "level_tolerance_m", "m");
  field(config.level_merge_distance_m, "level_merge_distance_m", "m");
  field(config.min_floor_area_m2, "min_floor_area_m2", "m^2");
  field(config.min_exit_path_m, "min_exit_path_m", "m");
  field(config.min_storey_height_m, "min_storey_height_m", "m");
  field(config.demote_ratio, "demote_ratio");
  field(config.confirm_spins, "confirm_spins");
  field(config.max_missed_spins, "max_missed_spins");
  field(config.assignment_tolerance_m, "assignment_tolerance_m", "m");
  field(config.support_based_assignment, "support_based_assignment");
  field(config.landing_distance_m, "landing_distance_m", "m");
  field(config.slab_margin_m, "slab_margin_m", "m");
  field(config.void_search_radius_m, "void_search_radius_m", "m");
  field(config.connector_buffer_m, "connector_buffer_m", "m");
  field(config.connector_match_distance_m, "connector_match_distance_m", "m");
  field(config.connector_support_margin_m, "connector_support_margin_m", "m");
  field(config.stairs_labels, "stairs_labels");
  field(config.stairs_label_names, "stairs_label_names");
  field(config.floor_labels, "floor_labels");
  field(config.floor_label_names, "floor_label_names");
  field(config.mesh_every_n, "mesh_every_n");
  field(config.walkable_normal_z, "walkable_normal_z");
  field(config.min_lift_rise_m, "min_lift_rise_m", "m");
  field(config.max_lift_extent_m, "max_lift_extent_m", "m");
  field(config.max_lift_pitch_deg, "max_lift_pitch_deg", "deg");
  field(config.max_pose_gap_m, "max_pose_gap_m", "m");
  field(config.min_flight_slope_deg, "min_flight_slope_deg", "deg");
  field(config.min_flight_rise_m, "min_flight_rise_m", "m");
  field(config.flight_slope_ratio, "flight_slope_ratio");
  field(config.gentle_window_m, "gentle_window_m", "m");
  field(config.min_stairs_pitch_deg, "min_stairs_pitch_deg", "deg");
  field(config.min_ramp_pitch_deg, "min_ramp_pitch_deg", "deg");
  field(config.min_stairs_roughness_m, "min_stairs_roughness_m", "m");
  field(config.min_roughness_pitch_deg, "min_roughness_pitch_deg", "deg");
  field(config.corridor_half_width_m, "corridor_half_width_m", "m");
  field(config.corridor_height_m, "corridor_height_m", "m");
  field(config.min_corridor_coverage, "min_corridor_coverage");
  field(config.min_riser_fit, "min_riser_fit");
  field(config.min_lone_riser_fit, "min_lone_riser_fit");
  field(config.riser_agreement, "riser_agreement");
  field(config.type_change_checks, "type_change_checks");
  field(config.min_end_path_m, "min_end_path_m", "m");

  check(config.slope_window_m, GT, 0.0, "slope_window_m");
  check(config.histogram_resolution_m, GT, 0.0, "histogram_resolution_m");
  check(config.histogram_sigma_m, GT, 0.0, "histogram_sigma_m");
  check(config.level_tolerance_m, GT, 0.0, "level_tolerance_m");
  checkCondition(config.flat_slope_deg <= config.transition_slope_deg,
                 "flat_slope_deg must not exceed transition_slope_deg");
  checkCondition(config.flat_pitch_deg <= config.transition_pitch_deg,
                 "flat_pitch_deg must not exceed transition_pitch_deg");
}

UpdateFloorsFunctor::UpdateFloorsFunctor(const Config& config)
    : config(config::checkValid(config)),
      stairs_labels_(config.stairs_labels.begin(), config.stairs_labels.end()),
      floor_labels_(config.floor_labels.begin(), config.floor_labels.end()) {
  const std::set<std::string> stairs(config.stairs_label_names.begin(),
                                     config.stairs_label_names.end());
  const std::set<std::string> floors(config.floor_label_names.begin(),
                                     config.floor_label_names.end());
  for (const auto& [label, name] : GlobalInfo::instance().labelspace().label_names) {
    if (stairs.count(name)) {
      stairs_labels_.insert(label);
    }
    if (floors.count(name)) {
      floor_labels_.insert(label);
    }
  }
}

void UpdateFloorsFunctor::call(const SceneGraph&,
                               SharedDsgInfo& dsg,
                               const UpdateInfo::ConstPtr& info) const {
  auto& graph = *dsg.graph;
  if (!graph.getLayerKey(DsgLayers::FLOORS)) {
    LOG_FIRST_N(WARNING, 1) << "[floors] scene graph has no layer '" << DsgLayers::FLOORS
                            << "'; floors are disabled";
    return;
  }

  ScopedTimer timer("backend/floors", info->timestamp_ns, true, 1, false);
  ++num_spins_;
  problems_ = nlohmann::json::array();
  samples_ = extractTrajectory(graph);
  findLiftRides(samples_);
  classifySamples(samples_);
  const auto place_support = estimatePlaceSupport(graph);
  updateLevels(samples_, place_support, graph, info->timestamp_ns, info->final_update);
  updateConnectors(samples_, graph, info->final_update);
  updateProblems();
  writeGraph(graph, place_support);
}

std::vector<UpdateFloorsFunctor::Sample> UpdateFloorsFunctor::extractTrajectory(
    const SceneGraph& graph) const {
  std::vector<Sample> samples;
  const auto key = graph.getLayerKey(DsgLayers::AGENTS);
  if (!key) {
    return samples;
  }

  for (const auto& layer : graph.layer_partition(key->layer)) {
    for (const auto& node : layer.nodes()) {
      const auto attrs = node.tryAttributes<AgentNodeAttributes>();
      if (!attrs) {
        continue;
      }

      const Eigen::Matrix3d R = attrs->world_R_body.normalized().toRotationMatrix();
      Sample sample;
      sample.id = node.id;
      sample.stamp_ns = attrs->timestamp.count();
      // the ground is body_height below the robot frame along its z axis
      sample.ground = attrs->position - config.body_height * R.col(2);
      sample.pitch = std::asin(std::clamp(R(2, 0), -1.0, 1.0));
      samples.push_back(sample);
    }
  }

  std::sort(samples.begin(), samples.end(), [](const auto& a, const auto& b) {
    return a.stamp_ns < b.stamp_ns;
  });

  for (size_t i = 1; i < samples.size(); ++i) {
    const double step = (samples[i].ground - samples[i - 1].ground).head<2>().norm();
    samples[i].s = samples[i - 1].s + step;
  }

  for (size_t i = 0; i < samples.size(); ++i) {
    const double prev = i > 0 ? samples[i].s - samples[i - 1].s : 0.0;
    const double next = i + 1 < samples.size() ? samples[i + 1].s - samples[i].s : 0.0;
    samples[i].ds = 0.5 * (prev + next);
  }

  return samples;
}

void UpdateFloorsFunctor::findLiftRides(std::vector<Sample>& samples) const {
  const auto step = [&](size_t i) -> Eigen::Vector3d {
    return samples[i].ground - samples[i - 1].ground;
  };
  const auto is_vertical = [&](size_t i) {
    const auto d = step(i);
    return std::abs(d.z()) >= 0.1 && std::abs(d.z()) > 2.0 * d.head<2>().norm();
  };

  size_t i = 1;
  while (i < samples.size()) {
    if (!is_vertical(i)) {
      ++i;
      continue;
    }

    // the ride may pause on the way
    const bool up = step(i).z() > 0.0;
    size_t last = i;
    for (size_t j = i + 1; j < samples.size(); ++j) {
      const auto d = step(j);
      if (is_vertical(j) && (d.z() > 0.0) == up) {
        last = j;
      } else if (std::abs(d.z()) >= 0.1 || d.head<2>().norm() >= 0.2) {
        break;
      }
    }

    Eigen::AlignedBox3d box;
    double pitch = 0.0;
    for (size_t j = i - 1; j <= last; ++j) {
      box.extend(samples[j].ground);
      pitch = std::max(pitch, std::abs(samples[j].pitch));
    }
    if (box.sizes().z() >= config.min_lift_rise_m &&
        box.sizes().head<2>().norm() <= config.max_lift_extent_m &&
        pitch <= deg2rad(config.max_lift_pitch_deg)) {
      for (size_t j = i; j <= last; ++j) {
        samples[j].lift_step = true;
      }
    }
    i = last + 1;
  }
}

void UpdateFloorsFunctor::classifySamples(std::vector<Sample>& samples) const {
  const double half_window = config.slope_window_m / 2.0;
  const double flat_slope = std::tan(deg2rad(config.flat_slope_deg));
  const double transition_slope = std::tan(deg2rad(config.transition_slope_deg));
  const double flat_pitch = deg2rad(config.flat_pitch_deg);
  const double transition_pitch = deg2rad(config.transition_pitch_deg);

  for (size_t i = 0; i < samples.size(); ++i) {
    size_t first = i;
    size_t last = i;
    while (first > 0 && !samples[first].lift_step &&
           samples[i].s - samples[first - 1].s <= half_window) {
      --first;
    }
    while (last + 1 < samples.size() && !samples[last + 1].lift_step &&
           samples[last + 1].s - samples[i].s <= half_window) {
      ++last;
    }

    // least-squares fit of z over arc length
    const size_t n = last - first + 1;
    double mean_s = 0.0;
    double mean_z = 0.0;
    for (size_t j = first; j <= last; ++j) {
      mean_s += samples[j].s;
      mean_z += samples[j].ground.z();
    }
    mean_s /= n;
    mean_z /= n;

    double s_var = 0.0;
    double sz_cov = 0.0;
    for (size_t j = first; j <= last; ++j) {
      const double ds = samples[j].s - mean_s;
      s_var += ds * ds;
      sz_cov += ds * (samples[j].ground.z() - mean_z);
    }

    const double extent = samples[last].s - samples[first].s;
    auto& sample = samples[i];
    sample.slope = (n >= 3 && extent >= 0.25 * config.slope_window_m)
                       ? sz_cov / s_var
                       : std::numeric_limits<double>::quiet_NaN();

    const bool has_slope = !std::isnan(sample.slope);
    const double abs_slope = has_slope ? std::abs(sample.slope) : 0.0;
    const double abs_pitch = std::abs(sample.pitch);
    const bool riding =
        sample.lift_step && i + 1 < samples.size() && samples[i + 1].lift_step;
    if (riding || (has_slope && abs_slope > transition_slope) ||
        abs_pitch > transition_pitch) {
      sample.kind = Kind::TRANSITION;
    } else if (abs_slope < flat_slope && abs_pitch < flat_pitch) {
      sample.kind = Kind::FLAT;
    } else {
      sample.kind = Kind::UNKNOWN;
    }
  }

  // runs of non-flat samples only count as a transition if they change height
  size_t i = 0;
  while (i < samples.size()) {
    if (samples[i].kind == Kind::FLAT) {
      ++i;
      continue;
    }

    size_t end = i;
    bool has_transition = false;
    while (end < samples.size() && samples[end].kind != Kind::FLAT) {
      has_transition |= samples[end].kind == Kind::TRANSITION;
      ++end;
    }

    const size_t lo = i > 0 ? i - 1 : i;
    const size_t hi = end < samples.size() ? end : end - 1;
    double z_min = samples[lo].ground.z();
    double z_max = z_min;
    for (size_t j = lo; j <= hi; ++j) {
      z_min = std::min(z_min, samples[j].ground.z());
      z_max = std::max(z_max, samples[j].ground.z());
    }

    const bool is_transition =
        has_transition && (z_max - z_min) >= config.min_transition_rise_m;
    for (size_t j = i; j < end; ++j) {
      samples[j].kind = is_transition ? Kind::TRANSITION : Kind::FLAT;
    }

    i = end;
  }
}

std::map<NodeId, double> UpdateFloorsFunctor::estimatePlaceSupport(
    const SceneGraph& graph) const {
  std::map<NodeId, double> support;
  const auto layer = graph.findLayer(config.places_layer);
  if (!layer) {
    return support;
  }

  for (const auto& node : layer->nodes()) {
    const auto attrs = node.tryAttributes<PlaceNodeAttributes>();
    if (!attrs || !attrs->real_place) {
      continue;
    }

    // highest obstacle point beneath the place's free-space sphere
    const Eigen::Vector3d& pos = attrs->position;
    const double radius = std::max(attrs->distance, 0.3) + 0.1;
    std::optional<double> best;
    for (const auto& info : attrs->voxblox_mesh_connections) {
      const Eigen::Vector3d parent(info.voxel_pos[0], info.voxel_pos[1], info.voxel_pos[2]);
      if (!parent.allFinite()) {
        continue;
      }

      if (pos.z() - parent.z() < 0.2 || (parent - pos).head<2>().norm() > radius) {
        continue;
      }

      best = best ? std::max(*best, parent.z()) : parent.z();
    }

    if (best) {
      support[node.id] = *best;
    }
  }

  return support;
}

std::vector<Polygon> UpdateFloorsFunctor::transitionFootprints(
    const std::vector<Sample>& samples) const {
  std::vector<Polygon> footprints;
  size_t i = 0;
  while (i < samples.size()) {
    if (samples[i].kind != Kind::TRANSITION) {
      ++i;
      continue;
    }

    std::vector<Eigen::Vector2d> points;
    if (i > 0) {
      points.push_back(samples[i - 1].ground.head<2>());
    }
    while (i < samples.size() && samples[i].kind == Kind::TRANSITION) {
      points.push_back(samples[i].ground.head<2>());
      ++i;
    }
    if (i < samples.size()) {
      points.push_back(samples[i].ground.head<2>());
    }

    footprints.push_back(bufferedHull(points, config.connector_buffer_m));
  }

  return footprints;
}

void UpdateFloorsFunctor::addEndLevels(const std::vector<Sample>& samples,
                                       uint64_t timestamp_ns) const {
  // the run may stop soon after a climb, before the new floor has the support a floor
  // needs (or start just before one): a storey away from every floor it is one
  if (samples.empty()) {
    return;
  }

  constexpr double band = 0.1;
  for (const bool at_start : {true, false}) {
    const auto at = [&](size_t i) -> const Sample& {
      return samples[at_start ? i : samples.size() - 1 - i];
    };
    size_t end = 1;
    double z = at(0).ground.z();
    while (end < samples.size() && std::abs(at(end).ground.z() - at(0).ground.z()) < band) {
      z += at(end).ground.z();
      ++end;
    }
    z /= end;
    if (std::abs(at(end - 1).s - at(0).s) < config.min_end_path_m) {
      continue;
    }

    const bool near_floor = std::any_of(levels_.begin(), levels_.end(), [&](const auto& level) {
      return level.confirmed && std::abs(level.z - z) < config.min_storey_height_m;
    });
    if (near_floor) {
      continue;
    }

    auto level = std::find_if(levels_.begin(), levels_.end(), [&](const auto& level) {
      return std::abs(level.z - z) < config.level_tolerance_m;
    });
    if (level == levels_.end()) {
      Level added;
      added.z = z;
      added.first_seen_ns = timestamp_ns;
      levels_.push_back(added);
      level = std::prev(levels_.end());
    }
    level->at_end = true;
  }

  std::sort(levels_.begin(), levels_.end(), [](const auto& a, const auto& b) {
    return a.z < b.z;
  });
}

void UpdateFloorsFunctor::updateLevels(std::vector<Sample>& samples,
                                       const std::map<NodeId, double>& place_support,
                                       const SceneGraph& graph,
                                       uint64_t timestamp_ns,
                                       bool final_update) const {
  // support-height histogram: flat trajectory (by path length) and places
  std::vector<std::pair<double, double>> values;
  for (const auto& sample : samples) {
    if (sample.kind == Kind::FLAT) {
      values.emplace_back(sample.ground.z(), std::max(sample.ds, 0.02));
    }
  }
  for (const auto& [id, z] : place_support) {
    values.emplace_back(z, config.place_weight);
  }

  const auto peaks = findPeaks(values,
                               config.histogram_resolution_m,
                               config.histogram_sigma_m,
                               config.min_peak_weight,
                               config.min_level_separation_m,
                               config.level_tolerance_m / 2.0);

  // match peaks to existing levels (closest first)
  std::vector<bool> level_matched(levels_.size(), false);
  std::vector<bool> peak_matched(peaks.size(), false);
  std::vector<std::tuple<double, size_t, size_t>> pairs;
  for (size_t p = 0; p < peaks.size(); ++p) {
    for (size_t l = 0; l < levels_.size(); ++l) {
      const double dz = std::abs(peaks[p].z - levels_[l].z);
      if (dz < config.level_tolerance_m) {
        pairs.emplace_back(dz, p, l);
      }
    }
  }
  std::sort(pairs.begin(), pairs.end());
  for (const auto& [dz, p, l] : pairs) {
    if (peak_matched[p] || level_matched[l]) {
      continue;
    }
    peak_matched[p] = true;
    level_matched[l] = true;
    levels_[l].z = peaks[p].z;
    levels_[l].weight = peaks[p].weight;
    levels_[l].missed = 0;
  }

  for (size_t l = 0; l < levels_.size(); ++l) {
    if (!level_matched[l]) {
      ++levels_[l].missed;
      levels_[l].weight = 0.0;
    }
  }

  for (size_t p = 0; p < peaks.size(); ++p) {
    if (!peak_matched[p]) {
      Level level;
      level.z = peaks[p].z;
      level.weight = peaks[p].weight;
      level.first_seen_ns = timestamp_ns;
      levels_.push_back(level);
    }
  }

  // merge levels that drifted together (keep confirmed, then older)
  std::sort(levels_.begin(), levels_.end(), [](const auto& a, const auto& b) {
    if (a.confirmed != b.confirmed) {
      return a.confirmed;
    }
    return a.first_seen_ns < b.first_seen_ns;
  });
  std::vector<Level> kept;
  for (const auto& level : levels_) {
    const bool merged = std::any_of(kept.begin(), kept.end(), [&](const auto& other) {
      return std::abs(other.z - level.z) < config.level_merge_distance_m;
    });
    const bool expired = !level.confirmed && level.missed > config.max_missed_spins;
    if (!merged && !expired) {
      kept.push_back(level);
    }
  }
  levels_ = kept;
  std::sort(levels_.begin(), levels_.end(), [](const auto& a, const auto& b) {
    return a.z < b.z;
  });

  if (final_update) {
    addEndLevels(samples, timestamp_ns);
  }

  // assign flat samples to levels
  for (auto& sample : samples) {
    sample.level = -1;
    if (sample.kind != Kind::FLAT) {
      continue;
    }

    double best = config.level_tolerance_m;
    for (size_t l = 0; l < levels_.size(); ++l) {
      const double dz = std::abs(sample.ground.z() - levels_[l].z);
      if (dz < best) {
        best = dz;
        sample.level = static_cast<int>(l);
      }
    }
  }

  // floor criteria: enough area, or enough walking away from every transition
  const auto transitions = transitionFootprints(samples);
  std::vector<std::vector<Eigen::Vector2d>> points(levels_.size());
  for (auto& level : levels_) {
    level.path_m = 0.0;
    level.exit_path_m = 0.0;
    level.num_places = 0;
  }

  for (const auto& sample : samples) {
    if (sample.level < 0) {
      continue;
    }

    auto& level = levels_[sample.level];
    const Eigen::Vector2d xy = sample.ground.head<2>();
    level.path_m += sample.ds;
    points[sample.level].push_back(xy);
    const bool on_transition = std::any_of(transitions.begin(),
                                           transitions.end(),
                                           [&](const auto& fp) { return contains(fp, xy); });
    if (!on_transition) {
      level.exit_path_m += sample.ds;
    }
  }

  const auto places = graph.findLayer(config.places_layer);
  for (const auto& [id, z] : place_support) {
    for (size_t l = 0; l < levels_.size(); ++l) {
      if (std::abs(z - levels_[l].z) < config.level_tolerance_m) {
        ++levels_[l].num_places;
        if (config.place_weight > 0.0 && places && places->hasNode(id)) {
          points[l].push_back(places->getNode(id).attributes().position.head<2>());
        }
        break;
      }
    }
  }

  const auto mesh = graph.mesh();
  if (mesh && config.mesh_every_n > 0 && (num_spins_ - 1) % config.mesh_every_n == 0) {
    updateMeshFloorArea(*mesh);
  }

  for (size_t l = 0; l < levels_.size(); ++l) {
    auto& level = levels_[l];
    level.footprint = convexHull(points[l]);
    level.area_m2 = std::max(polygonArea(level.footprint), level.mesh_area_m2);
    const bool is_floor = level.at_end || level.exit_path_m >= config.min_exit_path_m ||
                          level.mesh_area_m2 >= config.min_floor_area_m2;
    level.streak = is_floor ? level.streak + 1 : 0;
    if (level.at_end) {
      level.streak = std::max(level.streak, config.confirm_spins);
    }
  }

  selectFloors();
}

void UpdateFloorsFunctor::updateMeshFloorArea(const Mesh& mesh) const {
  // floor-labelled surface per level, counted in 0.25 m cells
  constexpr double cell = 0.25;
  std::vector<std::set<std::pair<int64_t, int64_t>>> cells(levels_.size());
  if (mesh.has_labels && !floor_labels_.empty()) {
    for (size_t i = 0; i < mesh.numVertices() && i < mesh.labels.size(); ++i) {
      if (!floor_labels_.count(mesh.labels[i])) {
        continue;
      }

      const Eigen::Vector3d p = mesh.pos(i).cast<double>();
      for (size_t l = 0; l < levels_.size(); ++l) {
        if (std::abs(p.z() - levels_[l].z) < 0.1) {
          cells[l].emplace(std::floor(p.x() / cell), std::floor(p.y() / cell));
          break;
        }
      }
    }
  }

  for (size_t l = 0; l < levels_.size(); ++l) {
    levels_[l].mesh_area_m2 = cells[l].size() * cell * cell;
  }
}

void UpdateFloorsFunctor::selectFloors() const {
  // Floors are at least a storey apart. Pick the set of candidate levels with the most
  // total support under that constraint (weighted interval scheduling over the levels
  // sorted by height); floors that are already confirmed get a head start, so they only
  // give way to much stronger evidence.
  const size_t n = levels_.size();
  std::vector<double> score(n, 0.0);
  for (size_t l = 0; l < n; ++l) {
    const auto& level = levels_[l];
    const bool candidate = level.confirmed || level.streak >= config.confirm_spins;
    const double support = level.path_m + level.mesh_area_m2;
    score[l] = candidate ? (level.confirmed ? config.demote_ratio : 1.0) * support : 0.0;
  }

  // best[i]: best total over levels [0, i); prev[l]: levels below l that stay compatible
  std::vector<double> best(n + 1, 0.0);
  std::vector<bool> take(n, false);
  std::vector<size_t> prev(n, 0);
  for (size_t l = 0; l < n; ++l) {
    size_t j = l;
    while (j > 0 && levels_[l].z - levels_[j - 1].z < config.min_storey_height_m) {
      --j;
    }
    prev[l] = j;
    const double with = score[l] > 0.0 ? score[l] + best[j] : 0.0;
    take[l] = with > best[l];
    best[l + 1] = take[l] ? with : best[l];
  }

  std::vector<bool> selected(n, false);
  for (size_t i = n; i > 0;) {
    if (take[i - 1]) {
      selected[i - 1] = true;
      i = prev[i - 1];
    } else {
      --i;
    }
  }

  for (size_t l = 0; l < n; ++l) {
    auto& level = levels_[l];
    if (level.confirmed && !selected[l]) {
      const auto name = NodeSymbol(*level.node_id).str(true);
      changes_.push_back({{"kind", "floor_dropped"}, {"subject", name}, {"z", level.z}});
      LOG(WARNING) << "[floors] " << name << " at z=" << level.z << " is no longer a floor";
    }
    level.confirmed = selected[l];
  }

  // new floors are numbered bottom-up (levels_ is sorted by height)
  for (auto& level : levels_) {
    if (level.confirmed && !level.node_id) {
      level.node_id = NodeSymbol('F', next_floor_index_++);
      VLOG(1) << "[floors] floor " << NodeSymbol(*level.node_id).str(true) << " at z="
              << level.z << " (mesh " << level.mesh_area_m2 << " m^2, path " << level.path_m
              << " m, exit path " << level.exit_path_m << " m)";
    }
  }
}

void UpdateFloorsFunctor::updateConnectors(const std::vector<Sample>& samples,
                                           const SceneGraph& graph,
                                           bool final_update) const {
  // visits: runs of flat samples on the same confirmed floor
  struct Visit {
    int level;
    size_t start;
    size_t end;
  };

  std::vector<Visit> visits;
  for (size_t i = 0; i < samples.size(); ++i) {
    if (samples[i].level < 0 || !levels_[samples[i].level].confirmed) {
      continue;
    }

    if (!visits.empty() && visits.back().level == samples[i].level &&
        visits.back().end + 1 == i) {
      visits.back().end = i;
    } else {
      visits.push_back({samples[i].level, i, i});
    }
  }

  // the run may start or end on the last step of a climb, at the height of a floor
  const auto add_end = [&](size_t i, bool at_start) {
    const auto& visit = at_start ? visits.front() : visits.back();
    if (i == (at_start ? visit.start : visit.end)) {
      return;
    }
    const double z = samples[i].ground.z();
    int nearest = -1;
    double best = config.level_tolerance_m;
    for (size_t l = 0; l < levels_.size(); ++l) {
      if (levels_[l].confirmed && std::abs(levels_[l].z - z) < best) {
        best = std::abs(levels_[l].z - z);
        nearest = static_cast<int>(l);
      }
    }
    if (nearest >= 0 && nearest != visit.level) {
      visits.insert(at_start ? visits.begin() : visits.end(), Visit{nearest, i, i});
    } else if (nearest < 0 &&
               std::abs(z - levels_[visit.level].z) >= config.min_transition_rise_m) {
      std::stringstream ss;
      ss << "the run " << (at_start ? "starts" : "ends") << " at z=" << z
         << ", between floors: that climb has no connector";
      addProblem("unfinished", at_start ? "start of the run" : "end of the run", ss.str());
    }
  };
  if (final_update && !visits.empty()) {
    add_end(0, true);
    add_end(samples.size() - 1, false);
  }

  // a chain goes from one confirmed floor to the next one visited, possibly via landings
  struct Chain {
    int lower;
    int upper;
    std::vector<Eigen::Vector3d> path;  // lower to upper floor
    std::vector<Eigen::Vector2d> points;
    std::set<int> landings;
    double length = 0.0;
    double gap = 0.0;  // longest unobserved climb between two poses
    bool lift = false;
  };

  std::vector<Chain> chains;
  for (size_t v = 1; v < visits.size(); ++v) {
    if (visits[v - 1].level == visits[v].level) {
      checkLostClimb(samples, visits[v - 1].level, visits[v - 1].end, visits[v].start);
      continue;
    }

    Chain chain;
    const auto& from = levels_[visits[v - 1].level];
    const auto& to = levels_[visits[v].level];
    const bool up = to.z > from.z;
    chain.lower = up ? visits[v - 1].level : visits[v].level;
    chain.upper = up ? visits[v].level : visits[v - 1].level;

    // a gentle climb has left its floor long before it leaves the floor's tolerance
    size_t first = visits[v - 1].end;
    size_t last = visits[v].start;
    const bool gentle = std::none_of(
        samples.begin() + first, samples.begin() + last + 1, [](const auto& sample) {
          return sample.kind == Kind::TRANSITION;
        });
    if (gentle) {
      constexpr double at_floor = 0.05;
      while (first > visits[v - 1].start &&
             std::abs(samples[first].ground.z() - from.z) > at_floor) {
        --first;
      }
      while (last < visits[v].end &&
             std::abs(samples[last].ground.z() - to.z) > at_floor) {
        ++last;
      }
    }

    double lift_rise = 0.0;
    std::vector<Eigen::Vector3d> ride;
    for (size_t i = first; i <= last; ++i) {
      const auto& sample = samples[i];
      chain.path.push_back(sample.ground);
      if (sample.level >= 0 && !levels_[sample.level].confirmed) {
        chain.landings.insert(sample.level);
      }
      if (i == first) {
        continue;
      }
      const Eigen::Vector3d step = sample.ground - samples[i - 1].ground;
      chain.length += sample.s - samples[i - 1].s;
      if (sample.lift_step) {
        lift_rise += std::abs(step.z());
        ride.push_back(samples[i - 1].ground);
        ride.push_back(sample.ground);
      } else if (step.norm() > config.max_pose_gap_m &&
                 std::abs(step.z()) >= config.min_flight_rise_m) {
        chain.gap = std::max(chain.gap, step.norm());
      }
    }
    chain.lift = lift_rise >= 0.5 * std::abs(to.z - from.z);
    if (chain.lift) {
      chain.path = ride;
      chain.gap = 0.0;
      chain.landings.clear();
    }
    if (chain.path.front().z() > chain.path.back().z()) {
      std::reverse(chain.path.begin(), chain.path.end());
    }
    for (const auto& p : chain.path) {
      chain.points.push_back(p.head<2>());
    }
    chains.push_back(chain);
  }

  // traversals of the same floor pair in the same place form one connector; those with a
  // gap come last and only count where nothing better joins the two floors
  std::stable_sort(chains.begin(), chains.end(), [](const auto& a, const auto& b) {
    return a.gap < b.gap;
  });
  struct Candidate {
    int lower;
    int upper;
    std::vector<const Chain*> chains;
    std::vector<Eigen::Vector2d> points;
  };

  std::vector<Candidate> candidates;
  for (const auto& chain : chains) {
    const Eigen::Vector2d center = centroid(chain.points);
    Candidate* match = nullptr;
    bool joined = false;
    for (auto& candidate : candidates) {
      if (candidate.lower != chain.lower || candidate.upper != chain.upper) {
        continue;
      }
      joined = true;
      if (!match && candidate.chains.front()->lift == chain.lift &&
          (centroid(candidate.points) - center).norm() < config.connector_match_distance_m) {
        match = &candidate;
      }
    }

    if (chain.gap > 0.0 && joined) {
      continue;
    }

    if (!match) {
      candidates.push_back({chain.lower, chain.upper, {}, {}});
      match = &candidates.back();
    }

    match->chains.push_back(&chain);
    match->points.insert(match->points.end(), chain.points.begin(), chain.points.end());
  }

  // keep connector ids by matching to the previous spin
  std::vector<Connector> previous = std::move(connectors_);
  connectors_.clear();
  std::vector<bool> used(previous.size(), false);
  const auto places = graph.findLayer(config.places_layer);
  const auto mesh = graph.mesh();
  const bool mesh_due =
      config.mesh_every_n > 0 &&
      (final_update || (num_spins_ - 1) % config.mesh_every_n == 0);
  for (const auto& candidate : candidates) {
    Connector connector;
    connector.lower = candidate.lower;
    connector.upper = candidate.upper;
    connector.lift = candidate.chains.front()->lift;
    connector.inferred = candidate.chains.front()->gap > 0.0;
    connector.footprint = bufferedHull(candidate.points, config.connector_buffer_m);
    const Eigen::Vector2d center = centroid(connector.footprint);
    const auto lower_id = *levels_[candidate.lower].node_id;
    const auto upper_id = *levels_[candidate.upper].node_id;

    // the nearest one: two connectors may be closer than the match distance
    const Connector* match = nullptr;
    double best = config.connector_match_distance_m;
    for (size_t p = 0; p < previous.size(); ++p) {
      const auto& prev = previous[p];
      const double distance = (centroid(prev.footprint) - center).norm();
      if (!used[p] && prev.attrs.lower_floor == lower_id &&
          prev.attrs.upper_floor == upper_id && distance < best) {
        best = distance;
        match = &prev;
      }
    }

    if (match) {
      used[match - previous.data()] = true;
      connector.node_id = match->node_id;
      connector.pending = match->pending;
      connector.num_pending = match->num_pending;
    } else {
      connector.node_id = NodeSymbol('X', next_connector_index_++);
    }

    auto& attrs = connector.attrs;
    attrs.lower_floor = lower_id;
    attrs.upper_floor = upper_id;
    attrs.z_bottom = levels_[candidate.lower].z;
    attrs.z_top = levels_[candidate.upper].z;
    attrs.rise = attrs.z_top - attrs.z_bottom;

    Eigen::Vector2d entry = Eigen::Vector2d::Zero();
    Eigen::Vector2d exit = Eigen::Vector2d::Zero();
    std::set<int> landings;
    const Chain* shortest = candidate.chains.front();
    for (const auto* chain : candidate.chains) {
      entry += chain->path.front().head<2>();
      exit += chain->path.back().head<2>();
      landings.insert(chain->landings.begin(), chain->landings.end());
      if (chain->gap == 0.0 && chain->length < shortest->length) {
        shortest = chain;
      }
    }

    const double num_chains = candidate.chains.size();
    attrs.entry << entry / num_chains, attrs.z_bottom;
    attrs.exit << exit / num_chains, attrs.z_top;
    attrs.footprint = toFootprint(connector.footprint, attrs.z_bottom);
    attrs.position << center, 0.5 * (attrs.z_bottom + attrs.z_top);
    attrs.name = NodeSymbol(connector.node_id).str();
    attrs.traversed = !connector.inferred;

    // usable width from the clearance of the free-space places inside
    std::vector<double> widths;
    if (places) {
      for (const auto& node : places->nodes()) {
        const auto place = node.tryAttributes<PlaceNodeAttributes>();
        const auto& pos = node.attributes().position;
        if (!place || pos.z() <= attrs.z_bottom || pos.z() >= attrs.z_top + 1.0 ||
            !contains(connector.footprint, pos.head<2>())) {
          continue;
        }
        widths.push_back(2.0 * place->distance);
      }
    }
    if (!widths.empty()) {
      std::nth_element(widths.begin(), widths.begin() + widths.size() / 2, widths.end());
      attrs.width = widths[widths.size() / 2];
    }

    // the flights of the most direct walk; the mesh beneath them is costly to search
    bool checked = false;
    if (!connector.lift && !connector.inferred) {
      checked = !match || match->flights.empty() || mesh_due;
      if (checked) {
        connector.flights = findFlights(shortest->path);
        if (mesh && config.mesh_every_n > 0) {
          addMeshEvidence(*mesh, connector.flights);
        }
        for (auto& flight : connector.flights) {
          classifyFlight(flight);
        }
      } else {
        connector.flights = match->flights;
      }
      attrs.run = 0.0;
      for (const auto& flight : connector.flights) {
        attrs.run += flight.length_m;
      }
      connector.mean_slope_deg =
          shortest->length > 0.0 ? rad2deg(std::atan2(attrs.rise, shortest->length)) : 0.0;
    }

    // a gentle climb also gathers support at heights where nobody stopped
    attrs.landing_z.clear();
    for (const auto l : landings) {
      if (!isOnFlight(connector, levels_[l].z)) {
        attrs.landing_z.push_back(levels_[l].z);
      }
    }

    classifyConnector(connector, match, checked, final_update);
    connectors_.push_back(connector);
  }
}

std::vector<UpdateFloorsFunctor::Flight> UpdateFloorsFunctor::findFlights(
    const std::vector<Eigen::Vector3d>& path) const {
  std::vector<double> s(path.size(), 0.0);
  for (size_t i = 1; i < path.size(); ++i) {
    s[i] = s[i - 1] + (path[i] - path[i - 1]).head<2>().norm();
  }

  std::vector<Flight> flights;
  using Pieces = std::vector<std::pair<size_t, size_t>>;  // [first, last]
  // adds the flights at least this steep and returns the pieces of path between them
  const auto search = [&](size_t first, size_t last, double window, double min_slope) {
    const std::vector<Eigen::Vector3d> piece(path.begin() + first, path.begin() + last + 1);
    const std::vector<double> piece_s(s.begin() + first, s.begin() + last + 1);
    const auto slopes = pathSlopes(piece, piece_s, window);
    std::vector<double> climbing;
    for (const auto slope : slopes) {
      if (std::abs(slope) >= min_slope) {
        climbing.push_back(std::abs(slope));
      }
    }

    // a flight ends where the path flattens out, not where it stops climbing
    const double threshold =
        std::max(min_slope, config.flight_slope_ratio * quantile(climbing, 0.9));
    Pieces rest;
    size_t rest_start = 0;
    size_t i = 0;
    while (i < piece.size()) {
      if (std::abs(slopes[i]) < threshold) {
        ++i;
        continue;
      }
      size_t end = i;
      while (end + 1 < piece.size() && std::abs(slopes[end + 1]) >= threshold &&
             (slopes[end + 1] > 0.0) == (slopes[i] > 0.0)) {
        ++end;
      }
      if (std::abs(piece[end].z() - piece[i].z()) >= config.min_flight_rise_m) {
        Flight flight;
        flight.path.assign(piece.begin() + i, piece.begin() + end + 1);
        if (flight.path.front().z() > flight.path.back().z()) {
          std::reverse(flight.path.begin(), flight.path.end());
        }
        flight.length_m = piece_s[end] - piece_s[i];
        std::vector<double> values;
        for (size_t k = i; k <= end; ++k) {
          values.push_back(std::abs(slopes[k]));
        }
        // a window longer than a landing averages it in
        const std::vector<Eigen::Vector3d> climb(piece.begin() + i, piece.begin() + end + 1);
        const std::vector<double> climb_s(piece_s.begin() + i, piece_s.begin() + end + 1);
        flight.pitch_deg = rad2deg(std::atan(
            window > config.slope_window_m
                ? slopeBetweenLandings(climb, climb_s, config.flight_slope_ratio)
                : quantile(values, 0.5)));
        flights.push_back(flight);
        rest.push_back({first + rest_start, first + i});
        rest_start = end;
      }
      i = end + 1;
    }
    if (rest_start > 0) {
      rest.push_back({first + rest_start, last});
    }

    // the window smears each flight over its ends: that rise is not another flight
    for (auto& [begin, end] : rest) {
      const double s_begin = s[begin] + (begin > first ? window / 2.0 : 0.0);
      const double s_end = s[end] - (end < last ? window / 2.0 : 0.0);
      while (begin < end && s[begin] < s_begin) {
        ++begin;
      }
      while (end > begin && s[end] > s_end) {
        --end;
      }
    }

    // too short to hold another flight
    rest.erase(std::remove_if(rest.begin(),
                              rest.end(),
                              [&](const auto& r) {
                                return s[r.second] - s[r.first] < 2.0 * config.slope_window_m;
                              }),
               rest.end());
    return rest;
  };

  // repeat between the flights found: next to a steep one there may be a gentler one
  const auto search_all = [&](Pieces pieces, double window, double min_slope) {
    Pieces empty;
    while (!pieces.empty()) {
      const auto [first, last] = pieces.back();
      pieces.pop_back();
      const auto num_flights = flights.size();
      const auto rest = search(first, last, window, min_slope);
      if (flights.size() == num_flights) {
        empty.push_back({first, last});
      }
      pieces.insert(pieces.end(), rest.begin(), rest.end());
    }
    return empty;
  };

  if (path.size() < 2) {
    return flights;
  }

  // height noise hides a gentle climb in the short window, and the long window blurs a
  // short flight: search for the steep ones first
  const auto gentle = search_all({{0, path.size() - 1}},
                                 config.slope_window_m,
                                 std::tan(deg2rad(config.transition_slope_deg)));
  search_all(
      gentle, config.gentle_window_m, std::tan(deg2rad(config.min_flight_slope_deg)));

  std::sort(flights.begin(), flights.end(), [](const auto& a, const auto& b) {
    return a.path.front().z() < b.path.front().z();
  });
  return flights;
}

bool UpdateFloorsFunctor::isOnFlight(const Connector& connector, double z) const {
  return std::any_of(
      connector.flights.begin(), connector.flights.end(), [&](const auto& flight) {
        return z > flight.path.front().z() + config.level_tolerance_m &&
               z < flight.path.back().z() - config.level_tolerance_m;
      });
}

void UpdateFloorsFunctor::addMeshEvidence(const Mesh& mesh,
                                          std::vector<Flight>& flights) const {
  // upward surface near each flight's path: along the path, height, area
  struct Point {
    double u;
    double z;
    double area;
  };
  constexpr double cell = 0.2;       // coverage cells along the path [m]
  constexpr double max_edge = 0.1;   // larger faces are sampled at this spacing [m]
  constexpr double fit_length = 4.0;  // line fits longer than this are split [m]
  const double half_width = config.corridor_half_width_m;
  const double margin = half_width + 2.0 * max_edge;

  struct Corridor {
    Eigen::AlignedBox3d box;
    std::vector<double> s;
    std::vector<Point> points;
    std::set<std::pair<int, bool>> cells;
    double area = 0.0;
    double stairs_area = 0.0;
  };
  std::vector<Corridor> corridors(flights.size());
  for (size_t f = 0; f < flights.size(); ++f) {
    const auto& path = flights[f].path;
    auto& corridor = corridors[f];
    for (size_t i = 0; i < path.size(); ++i) {
      corridor.box.extend(path[i]);
      corridor.s.push_back(
          i ? corridor.s.back() + (path[i] - path[i - 1]).head<2>().norm() : 0.0);
    }
    corridor.box.min() -= Eigen::Vector3d(margin, margin, config.corridor_height_m);
    corridor.box.max() += Eigen::Vector3d(margin, margin, config.corridor_height_m);
  }

  const auto add_point = [&](size_t f, const Eigen::Vector3d& p, double area, bool stairs) {
    const auto& path = flights[f].path;
    auto& corridor = corridors[f];
    double best = half_width;
    std::optional<Point> point;
    bool left = false;
    for (size_t i = 0; i + 1 < path.size(); ++i) {
      const Eigen::Vector2d ab = (path[i + 1] - path[i]).head<2>();
      const Eigen::Vector2d ap = (p - path[i]).head<2>();
      const double len = ab.norm();
      if (len < 1.0e-6) {
        continue;
      }
      const double t = ap.dot(ab) / (len * len);
      const bool inside = t >= 0.0 && t <= 1.0;
      if (!inside && ((t < 0.0 && i == 0) || (t > 1.0 && i + 2 == path.size()))) {
        continue;  // beyond the ends of the flight
      }
      const double tc = std::clamp(t, 0.0, 1.0);
      const double distance = (ap - tc * ab).norm();
      const double path_z = path[i].z() + tc * (path[i + 1].z() - path[i].z());
      if (distance <= best && std::abs(p.z() - path_z) <= config.corridor_height_m) {
        best = distance;
        point = Point{corridor.s[i] + tc * len, p.z(), area};
        left = ab.x() * ap.y() - ab.y() * ap.x() > 0.0;
      }
    }
    if (!point) {
      return;
    }
    corridor.points.push_back(*point);
    corridor.cells.insert({static_cast<int>(point->u / cell), left});
    corridor.area += area;
    corridor.stairs_area += stairs ? area : 0.0;
  };

  for (size_t i = 0; i < mesh.numFaces(); ++i) {
    const auto& face = mesh.face(i);
    if (face[0] >= mesh.numVertices() || face[1] >= mesh.numVertices() ||
        face[2] >= mesh.numVertices()) {
      continue;
    }

    const Eigen::Vector3d a = mesh.pos(face[0]).cast<double>();
    const Eigen::Vector3d b = mesh.pos(face[1]).cast<double>();
    const Eigen::Vector3d c = mesh.pos(face[2]).cast<double>();
    const Eigen::AlignedBox3d box(a.cwiseMin(b).cwiseMin(c), a.cwiseMax(b).cwiseMax(c));
    std::optional<Eigen::Vector3d> normal;
    for (size_t f = 0; f < flights.size(); ++f) {
      if (!corridors[f].box.intersects(box)) {
        continue;
      }
      if (!normal) {
        normal = (b - a).cross(c - a);
      }
      const double norm = normal->norm();
      if (norm < 1.0e-9 || normal->z() / norm < config.walkable_normal_z) {
        break;  // walls, undersides and ceilings
      }

      const bool stairs = mesh.has_labels && face[0] < mesh.labels.size() &&
                          stairs_labels_.count(mesh.labels[face[0]]);
      const double longest =
          std::max({(b - a).norm(), (c - b).norm(), (a - c).norm()});
      const int n = std::max(1, static_cast<int>(std::ceil(longest / max_edge)));
      const double area = 0.5 * norm / (n * n);
      for (int j = 0; j < n; ++j) {
        for (int k = 0; j + k < n; ++k) {
          const double u = (j + 1.0 / 3.0) / n;
          const double v = (k + 1.0 / 3.0) / n;
          add_point(f, a + u * (b - a) + v * (c - a), area, stairs);
          if (j + k + 1 < n) {
            const double du = 1.0 / (3.0 * n);
            add_point(f, a + (u + du) * (b - a) + (v + du) * (c - a), area, stairs);
          }
        }
      }
    }
  }

  for (size_t f = 0; f < flights.size(); ++f) {
    auto& flight = flights[f];
    auto& corridor = corridors[f];
    const size_t num_cells = 2 * std::max(1.0, std::floor(flight.length_m / cell));
    flight.coverage = std::min(1.0, corridor.cells.size() / static_cast<double>(num_cells));
    if (corridor.area > 0.0) {
      flight.stairs_label_share = corridor.stairs_area / corridor.area;
    }
    if (flight.coverage < config.min_corridor_coverage) {
      continue;
    }

    // height left over by a straight line along the flight
    const int num_fits =
        std::max(1, static_cast<int>(std::round(flight.length_m / fit_length)));
    std::vector<Eigen::Matrix<double, 5, 1>> sums(num_fits,
                                                  Eigen::Matrix<double, 5, 1>::Zero());
    const auto fit_of = [&](const Point& p) {
      return std::clamp(static_cast<int>(p.u / flight.length_m * num_fits), 0, num_fits - 1);
    };
    for (const auto& p : corridor.points) {
      Eigen::Matrix<double, 5, 1> terms;
      terms << 1.0, p.u, p.z, p.u * p.u, p.u * p.z;
      sums[fit_of(p)] += p.area * terms;
    }
    double squares = 0.0;
    double area = 0.0;
    std::vector<double> residuals;
    for (const auto& p : corridor.points) {
      const auto& m = sums[fit_of(p)];
      const double var = m[3] - m[1] * m[1] / m[0];
      const double slope = var > 1.0e-9 ? (m[4] - m[1] * m[2] / m[0]) / var : 0.0;
      residuals.push_back(p.z - (m[2] + slope * (p.u * m[0] - m[1])) / m[0]);
      squares += p.area * residuals.back() * residuals.back();
      area += p.area;
    }
    if (area <= 0.0) {
      continue;
    }
    flight.roughness_m = std::sqrt(squares / area);

    // steps are a sawtooth: the period along the path that explains most of it
    double best_fit = 0.0;
    double best_period = 0.0;
    for (double period = 0.18; period < 0.46 && squares > 0.0; period += 0.01) {
      Eigen::Matrix2d A = Eigen::Matrix2d::Zero();
      Eigen::Vector2d y = Eigen::Vector2d::Zero();
      for (size_t i = 0; i < residuals.size(); ++i) {
        const double phase = 2.0 * M_PI * corridor.points[i].u / period;
        const Eigen::Vector2d g(std::sin(phase), std::cos(phase));
        A += corridor.points[i].area * g * g.transpose();
        y += corridor.points[i].area * residuals[i] * g;
      }
      const double explained = y.dot(A.ldlt().solve(y)) / squares;
      if (std::isfinite(explained) && explained > best_fit) {
        best_fit = explained;
        best_period = period;
      }
    }
    flight.riser_fit = best_fit;
    flight.riser_m = best_fit >= config.min_riser_fit
                         ? best_period * std::tan(deg2rad(flight.pitch_deg))
                         : 0.0;
  }
}

void UpdateFloorsFunctor::classifyFlight(Flight& flight) const {
  using Type = ConnectorNodeAttributes::Type;
  flight.type = Type::UNKNOWN;
  flight.confidence = 0.3;
  flight.conflict = false;
  if (flight.pitch_deg < config.min_ramp_pitch_deg) {
    return;
  }

  const bool steep = flight.pitch_deg >= config.min_stairs_pitch_deg;
  const bool tested =
      flight.roughness_m && flight.pitch_deg >= config.min_roughness_pitch_deg;
  if (tested && (*flight.roughness_m >= config.min_stairs_roughness_m) != steep) {
    flight.conflict = true;
    return;
  }

  flight.type = steep ? Type::STAIRS : Type::RAMP;
  flight.confidence = tested ? 0.9 : (flight.roughness_m ? 0.8 : 0.6);
}

void UpdateFloorsFunctor::classifyConnector(Connector& connector,
                                            const Connector* previous,
                                            bool checked,
                                            bool final_update) const {
  using Type = ConnectorNodeAttributes::Type;
  auto& attrs = connector.attrs;
  Type type = Type::UNKNOWN;
  if (connector.lift) {
    type = Type::ELEVATOR;
  } else if (!connector.inferred && !connector.flights.empty()) {
    // the hardest flight decides
    bool any_stairs = false;
    bool any_unknown = false;
    for (const auto& flight : connector.flights) {
      any_stairs |= flight.type == Type::STAIRS;
      any_unknown |= flight.type == Type::UNKNOWN;
    }
    type = any_stairs ? Type::STAIRS : (any_unknown ? Type::UNKNOWN : Type::RAMP);
  }

  // one odd check does not change a type
  if (previous && type != previous->attrs.connector_type && !final_update) {
    const auto old_type = previous->attrs.connector_type;
    connector.pending = type;
    connector.num_pending =
        (type == previous->pending ? previous->num_pending : 0) + (checked ? 1 : 0);
    if (connector.num_pending < config.type_change_checks) {
      type = old_type;
    }
  }
  if (previous && type != previous->attrs.connector_type) {
    const auto name = NodeSymbol(connector.node_id).str(true);
    const auto from =
        ConnectorNodeAttributes::typeToString(previous->attrs.connector_type);
    const auto to = ConnectorNodeAttributes::typeToString(type);
    changes_.push_back({{"kind", "type_changed"}, {"subject", name}, {"from", from}, {"to", to}});
    LOG(WARNING) << "[floors] " << name << " changed from " << from << " to " << to;
    connector.num_pending = 0;
  }
  attrs.connector_type = type;

  // attributes of the flights that decided
  attrs.confidence = type == Type::UNKNOWN ? 0.3 : (connector.lift ? 0.9 : 1.0);
  attrs.slope_deg = connector.lift ? 0.0 : connector.mean_slope_deg;
  attrs.source_flags = ConnectorNodeAttributes::TRAJECTORY;
  attrs.step_height = 0.0;
  attrs.num_steps = 0;
  std::vector<double> risers;
  nlohmann::json flights = nlohmann::json::array();
  for (const auto& flight : connector.flights) {
    attrs.slope_deg = std::max(attrs.slope_deg, flight.pitch_deg);
    if (flight.type == type && type != Type::UNKNOWN) {
      attrs.confidence = std::min(attrs.confidence, flight.confidence);
    }
    if (flight.roughness_m) {
      attrs.source_flags |= ConnectorNodeAttributes::GEOMETRY;
    }
    // one short flight gives a riser up to 40 % off
    const bool agreed = std::any_of(
        connector.flights.begin(), connector.flights.end(), [&](const auto& other) {
          return &other != &flight && other.riser_m > 0.0 &&
                 std::abs(other.riser_m - flight.riser_m) <=
                     config.riser_agreement * std::max(other.riser_m, flight.riser_m);
        });
    if (flight.type == Type::STAIRS && flight.riser_m > 0.0 &&
        (agreed || flight.riser_fit >= config.min_lone_riser_fit)) {
      risers.push_back(flight.riser_m);
    }
    flights.push_back(
        {{"type", ConnectorNodeAttributes::typeToString(flight.type)},
         {"pitch_deg", flight.pitch_deg},
         {"length_m", flight.length_m},
         {"z_bottom", flight.path.front().z()},
         {"z_top", flight.path.back().z()},
         {"coverage", flight.coverage},
         {"roughness_m",
          flight.roughness_m ? nlohmann::json(*flight.roughness_m) : nlohmann::json(nullptr)},
         {"riser_m", flight.riser_m},
         {"riser_fit", flight.riser_fit},
         {"stairs_label_share", flight.stairs_label_share},
         {"conflict", flight.conflict}});
  }
  if (type == Type::STAIRS && !risers.empty()) {
    attrs.step_height = quantile(risers, 0.5);
    attrs.num_steps = static_cast<uint64_t>(std::round(attrs.rise / attrs.step_height));
  }

  attrs.metadata.set({{"status", connector.inferred ? "inferred" : "confirmed"},
                      {"mean_slope_deg", connector.mean_slope_deg},
                      {"flights", flights}});
}

void UpdateFloorsFunctor::addProblem(const std::string& kind,
                                     const std::string& subject,
                                     const std::string& message) const {
  problems_.push_back({{"kind", kind}, {"subject", subject}, {"message", message}});
  if (logged_.insert(kind + " " + subject).second) {
    LOG(WARNING) << "[floors] " << subject << ": " << message;
  }
}

void UpdateFloorsFunctor::checkLostClimb(const std::vector<Sample>& samples,
                                         int level,
                                         size_t first,
                                         size_t last) const {
  double climb = 0.0;
  for (size_t i = first; i <= last; ++i) {
    const double dz = samples[i].ground.z() - levels_[level].z;
    climb = std::abs(dz) > std::abs(climb) ? dz : climb;
  }
  if (std::abs(climb) < config.min_storey_height_m) {
    return;
  }

  std::stringstream ss;
  ss.precision(3);
  ss << "was left for a climb of " << climb
     << " m that reached no floor: that climb has no connector";
  addProblem("lost_climb", NodeSymbol(*levels_[level].node_id).str(true), ss.str());
}

void UpdateFloorsFunctor::updateProblems() const {
  std::set<NodeId> joined;
  for (const auto& connector : connectors_) {
    const auto name = NodeSymbol(connector.node_id).str(true);
    joined.insert(connector.attrs.lower_floor);
    joined.insert(connector.attrs.upper_floor);
    if (connector.inferred) {
      addProblem("inferred", name, "joins two visited floors, but the climb was not seen");
    } else if (connector.attrs.connector_type == ConnectorNodeAttributes::Type::UNKNOWN) {
      addProblem("unknown_type", name, "could not be typed");
    }
    // a lift passes floors, stairs and ramps do not: drift put a climb on the wrong floors, or
    // the floor in between was not found
    const bool passes_floor =
        std::any_of(levels_.begin(), levels_.end(), [&](const auto& level) {
          return level.confirmed && level.z > connector.attrs.z_bottom + 1.0e-3 &&
                 level.z < connector.attrs.z_top - 1.0e-3;
        });
    if (!connector.lift &&
        (passes_floor || connector.attrs.rise >= 2.0 * config.min_storey_height_m)) {
      std::stringstream ss;
      ss.precision(3);
      ss << "climbs " << connector.attrs.rise << " m in one go, "
         << (passes_floor ? "past a floor" : "so a floor in between may be missing");
      addProblem("skipped_floor", name, ss.str());
    }
    for (const auto& flight : connector.flights) {
      if (flight.conflict) {
        std::stringstream ss;
        ss << "path and mesh disagree on the flight at z=" << flight.path.front().z() << " ("
           << flight.pitch_deg << " deg, roughness " << *flight.roughness_m << " m)";
        addProblem("conflict", name, ss.str());
      }
    }
  }

  size_t num_floors = 0;
  for (const auto& level : levels_) {
    num_floors += level.confirmed ? 1 : 0;
  }
  for (const auto& level : levels_) {
    if (level.confirmed) {
      if (num_floors > 1 && !joined.count(*level.node_id)) {
        addProblem("unjoined_floor",
                   NodeSymbol(*level.node_id).str(true),
                   "has no connector to any other floor");
      }
      continue;
    }

    if (std::any_of(connectors_.begin(), connectors_.end(), [&](const auto& connector) {
          return isOnFlight(connector, level.z);
        })) {
      continue;
    }

    // a landing is walked much less than the floors that displace it
    double displaced_by = std::numeric_limits<double>::infinity();
    for (const auto& other : levels_) {
      if (other.confirmed && std::abs(other.z - level.z) < config.min_storey_height_m) {
        displaced_by = std::min(displaced_by, other.path_m);
      }
    }
    if (level.exit_path_m >= config.min_exit_path_m && level.path_m >= 0.5 * displaced_by) {
      std::stringstream ss;
      ss.precision(3);
      ss << "level z=" << level.z;
      const auto subject = ss.str();
      ss.str("");
      ss << "was walked for " << level.path_m
         << " m, but is not a floor: less than a storey from one with more support";
      addProblem("dropped_level", subject, ss.str());
    }
  }
}

nlohmann::json UpdateFloorsFunctor::report() const {
  nlohmann::json floors = nlohmann::json::array();
  for (const auto& level : levels_) {
    if (level.confirmed) {
      floors.push_back({{"id", NodeSymbol(*level.node_id).str(true)},
                        {"z", level.z},
                        {"path_m", level.path_m},
                        {"at_end", level.at_end}});
    }
  }
  nlohmann::json connectors = nlohmann::json::array();
  for (const auto& connector : connectors_) {
    const auto& attrs = connector.attrs;
    nlohmann::json entry = attrs.metadata.get();
    entry["id"] = NodeSymbol(connector.node_id).str(true);
    entry["type"] = ConnectorNodeAttributes::typeToString(attrs.connector_type);
    entry["confidence"] = attrs.confidence;
    entry["floors"] = {NodeSymbol(attrs.lower_floor).str(true),
                       NodeSymbol(attrs.upper_floor).str(true)};
    entry["slope_deg"] = attrs.slope_deg;
    entry["riser_m"] = attrs.step_height;  // 0: not measured
    entry["position"] = {attrs.position.x(), attrs.position.y(), attrs.position.z()};
    connectors.push_back(entry);
  }
  return {{"floors", floors},
          {"connectors", connectors},
          {"problems", problems_},
          {"changes", changes_}};
}

void UpdateFloorsFunctor::save(const std::filesystem::path& output) const {
  std::ofstream file(output / "floors_report.json");
  file << report().dump(2) << std::endl;
}

void UpdateFloorsFunctor::seed(const SceneGraph& graph) const {
  levels_.clear();
  connectors_.clear();
  if (const auto layer = graph.findLayer(DsgLayers::FLOORS)) {
    for (const auto& node : layer->nodes()) {
      const auto& attrs = node.attributes<FloorNodeAttributes>();
      Level level;
      level.z = attrs.floor_z;
      level.confirmed = true;
      level.first_seen_ns = attrs.first_seen_ns;
      level.node_id = node.id;
      levels_.push_back(level);
      next_floor_index_ =
          std::max(next_floor_index_, NodeSymbol(node.id).categoryId() + size_t{1});
    }
  }
  std::sort(levels_.begin(), levels_.end(), [](const auto& a, const auto& b) {
    return a.z < b.z;
  });
  if (const auto layer = graph.findLayer(DsgLayers::CONNECTORS)) {
    for (const auto& node : layer->nodes()) {
      Connector connector;
      connector.node_id = node.id;
      connector.attrs = node.attributes<ConnectorNodeAttributes>();
      for (const auto& p : connector.attrs.footprint) {
        connector.footprint.push_back(p.head<2>());
      }
      connector.lift =
          connector.attrs.connector_type == ConnectorNodeAttributes::Type::ELEVATOR;
      connectors_.push_back(connector);
      next_connector_index_ =
          std::max(next_connector_index_, NodeSymbol(node.id).categoryId() + size_t{1});
    }
  }
}

void UpdateFloorsFunctor::writeGraph(SceneGraph& graph,
                                     const std::map<NodeId, double>& place_support) const {
  // floors, ranked by height
  std::set<NodeId> floor_ids;
  int64_t index = 0;
  for (const auto& level : levels_) {
    if (!level.confirmed) {
      continue;
    }

    const auto id = *level.node_id;
    floor_ids.insert(id);
    if (!graph.hasNode(id)) {
      graph.emplaceNode(DsgLayers::FLOORS, id, std::make_unique<FloorNodeAttributes>());
    }

    auto& attrs = graph.getNode(id).attributes<FloorNodeAttributes>();
    attrs.index = index++;
    attrs.floor_z = level.z;
    attrs.footprint = toFootprint(level.footprint, level.z);
    attrs.area_m2 = level.area_m2;
    attrs.trajectory_support_m = level.path_m;
    attrs.place_support = level.num_places;
    attrs.confirmed = true;
    attrs.first_seen_ns = level.first_seen_ns;
    attrs.position << centroid(level.footprint), level.z;
    attrs.name = "floor_" + std::to_string(attrs.index);
    attrs.is_active = false;
  }

  std::vector<NodeId> stale;
  for (const auto& node : graph.getLayer(DsgLayers::FLOORS).nodes()) {
    if (!floor_ids.count(node.id)) {
      stale.push_back(node.id);
    }
  }

  // connectors, attached to both of their floors
  const bool has_connectors = graph.getLayerKey(DsgLayers::CONNECTORS).has_value();
  std::set<NodeId> connector_ids;
  if (has_connectors) {
    for (const auto& connector : connectors_) {
      const auto id = connector.node_id;
      connector_ids.insert(id);
      if (!graph.hasNode(id)) {
        graph.emplaceNode(
            DsgLayers::CONNECTORS, id, std::make_unique<ConnectorNodeAttributes>());
      }

      auto& attrs = graph.getNode(id).attributes<ConnectorNodeAttributes>();
      attrs = connector.attrs;
      attrs.is_active = false;
      graph.insertEdge(connector.attrs.lower_floor, id);
      graph.insertEdge(connector.attrs.upper_floor, id);
    }

    for (const auto& node : graph.getLayer(DsgLayers::CONNECTORS).nodes()) {
      if (!connector_ids.count(node.id)) {
        stale.push_back(node.id);
      }
    }
  }

  for (const auto id : stale) {
    graph.removeNode(id);
  }

  // assign nodes to a floor or a connector
  std::vector<const Level*> confirmed;  // by height
  for (const auto& level : levels_) {
    if (level.confirmed) {
      confirmed.push_back(&level);
    }
  }
  std::sort(confirmed.begin(), confirmed.end(), [](const Level* a, const Level* b) {
    return a->z < b->z;
  });

  // walkable surface points (mesh places, traversability): evidence of floor beneath
  // free-space places over a connector's footprint
  std::vector<Eigen::Vector3d> surface_points;
  for (const auto& [layer_name, offset] : config.assigned_layers) {
    const auto layer = graph.findLayer(layer_name);
    if (!layer || layer_name == config.places_layer) {
      continue;
    }

    for (const auto& node : layer->nodes()) {
      surface_points.push_back(node.attributes().position - Eigen::Vector3d(0, 0, offset));
    }
  }

  // is there floor at height z within the void search radius of xy?
  const auto floor_beneath = [&](const Eigen::Vector3d& pos,
                                 const PlaceNodeAttributes* place,
                                 double z) {
    if (surface_points.empty()) {
      return place && hasSupportAt(*place, z, config.assignment_tolerance_m);
    }
    for (const auto& p : surface_points) {
      if (std::abs(p.z() - z) <= config.assignment_tolerance_m &&
          (p - pos).head<2>().norm() <= config.void_search_radius_m) {
        return true;
      }
    }
    return false;
  };

  std::map<NodeId, NodeId> node_floor;
  std::map<NodeId, NodeId> node_connector;
  for (const auto& [layer_name, offset] : config.assigned_layers) {
    const auto layer = graph.findLayer(layer_name);
    if (!layer) {
      continue;
    }

    const bool is_places = layer_name == config.places_layer;
    for (const auto& node : layer->nodes()) {
      auto& attrs = node.attributes();
      const auto& pos = attrs.position;
      const auto support_iter = is_places ? place_support.find(node.id) : place_support.end();
      const bool has_support = support_iter != place_support.end();
      // without a measured surface, a place center is above its floor and its
      // floor is at most (center - clearance)
      const double floor_z = has_support ? support_iter->second : pos.z() - offset;
      double connector_z = floor_z;
      if (!has_support && is_places) {
        const auto place = node.tryAttributes<PlaceNodeAttributes>();
        connector_z = place ? pos.z() - place->distance : pos.z();
      }

      // connector: between its floors, inside its footprint; with support-based
      // assignment, surface nodes near the footprint count too (landings, end steps)
      const bool surface = !is_places;
      const double surface_z = pos.z() - offset;
      std::optional<NodeId> connector;
      bool in_footprint = false;
      for (const auto& candidate : connectors_) {
        const auto& c = candidate.attrs;
        const bool inside = contains(candidate.footprint, pos.head<2>());
        in_footprint |= inside;
        const bool near = config.support_based_assignment && surface &&
                          distanceTo(candidate.footprint, pos.head<2>()) <=
                              config.landing_distance_m;
        if (connector_z > c.z_bottom + config.connector_support_margin_m &&
            connector_z < c.z_top - config.connector_support_margin_m && (inside || near)) {
          connector = candidate.node_id;
          break;
        }
      }

      // highest confirmed floor at or below the node (the original rule)
      int below = -1;
      for (size_t i = 0; i < confirmed.size(); ++i) {
        if (confirmed[i]->z - config.assignment_tolerance_m <= floor_z) {
          below = static_cast<int>(i);
        }
      }

      std::optional<NodeId> floor;
      if (!config.support_based_assignment) {
        if (below >= 0) {
          floor = confirmed[below]->node_id;
        }
      } else if (surface) {
        // a walkable surface is on a floor only at the floor's height (not table
        // tops, shelves or landings)
        for (const auto* level : confirmed) {
          if (std::abs(surface_z - level->z) <= config.assignment_tolerance_m) {
            floor = level->node_id;
          }
        }
      } else if (below >= 0) {
        // free space belongs to the storey between a floor and the next one's slab;
        // over a connector's footprint it needs the floor itself beneath it, or it
        // hangs over the stairwell
        const auto* level = confirmed[below];
        const bool under_slab = static_cast<size_t>(below) + 1 >= confirmed.size() ||
                                pos.z() < confirmed[below + 1]->z - config.slab_margin_m;
        const auto place = node.tryAttributes<PlaceNodeAttributes>();
        const bool over_void =
            !connector && in_footprint && !floor_beneath(pos, place, level->z);
        if (under_slab && !over_void) {
          floor = level->node_id;
        }
      }

      // metadata is JSON: only touch it when a tag changes
      const auto connector_tag = has_connectors ? connector : std::nullopt;
      if (getFloorTag(attrs, "floor_id") != floor ||
          getFloorTag(attrs, "connector_id") != connector_tag) {
        nlohmann::json tags;
        tags["floor_id"] = floor ? nlohmann::json(*floor) : nlohmann::json(nullptr);
        tags["connector_id"] =
            connector_tag ? nlohmann::json(*connector_tag) : nlohmann::json(nullptr);
        attrs.metadata.add(tags);
      }
      if (floor) {
        node_floor[node.id] = *floor;
      }
      if (connector && has_connectors) {
        node_connector[node.id] = *connector;
      }
    }
  }

  // connectors are the parents of the nodes inside them
  if (has_connectors) {
    for (const auto id : connector_ids) {
      std::vector<NodeId> to_remove;
      for (const auto child : graph.getNode(id).children()) {
        const auto iter = node_connector.find(child);
        if (iter == node_connector.end() || iter->second != id) {
          to_remove.push_back(child);
        }
      }
      for (const auto child : to_remove) {
        graph.removeEdge(id, child);
      }
    }

    for (const auto& [node_id, connector_id] : node_connector) {
      if (!graph.hasEdge(connector_id, node_id)) {
        graph.insertEdge(connector_id, node_id, nullptr, true);
      }
    }
  }

  // edges between two floors that do not go through a connector
  size_t num_cross = 0;
  for (const auto& [layer_name, offset] : config.assigned_layers) {
    const auto layer = graph.findLayer(layer_name);
    if (!layer) {
      continue;
    }

    for (const auto& edge : layer->edges()) {
      const auto s_floor = node_floor.find(edge.source);
      const auto t_floor = node_floor.find(edge.target);
      const bool in_connector =
          node_connector.count(edge.source) || node_connector.count(edge.target);
      const bool cross = s_floor != node_floor.end() && t_floor != node_floor.end() &&
                         s_floor->second != t_floor->second && !in_connector;
      // a missing tag means false, so most edges are never written
      if (cross != isCrossFloorEdge(*edge.info)) {
        edge.info->metadata.add(nlohmann::json{{"cross_floor", cross}});
      }
      num_cross += cross ? 1 : 0;
    }
  }

  VLOG(2) << "[floors] " << floor_ids.size() << " floor(s), " << connector_ids.size()
          << " connector(s), " << num_cross << " cross-floor edge(s)";
}

}  // namespace hydra
