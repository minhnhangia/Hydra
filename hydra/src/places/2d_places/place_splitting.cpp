#include "hydra/places/2d_places/place_splitting.h"

#include <kimera_pgmo/mesh_delta.h>
#include <spark_dsg/node_attributes.h>
#include <spark_dsg/scene_graph.h>

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

#include "hydra/places/2d_places/ellipsoid_math.h"

namespace hydra {

using spark_dsg::EdgeAttributes;
using spark_dsg::Place2dNodeAttributes;

namespace {

struct PointAdaptor {
  virtual Eigen::Vector3f get(size_t i) const = 0;

  inline Eigen::Vector2d get2d(size_t i) const {
    return get(i).head<2>().cast<double>();
  }

  inline cv::Point2f getCv(size_t i) const {
    auto p = get(i);
    return {p.x(), p.y()};
  }
};

struct MeshAdaptor : public PointAdaptor {
  explicit MeshAdaptor(const spark_dsg::Mesh& mesh) : mesh(mesh) {}

  Eigen::Vector3f get(size_t i) const override { return mesh.points[i]; }

  const spark_dsg::Mesh& mesh;
};

struct DeltaAdaptor : public PointAdaptor {
  DeltaAdaptor(const kimera_pgmo::MeshDelta& delta,
               const kimera_pgmo::MeshOffsetInfo& offsets)
      : delta(delta), offsets(offsets) {}

  Eigen::Vector3f get(size_t i) const override {
    return delta.getVertex(offsets.toLocalVertex(i)).pos;
  }

  const kimera_pgmo::MeshDelta& delta;
  const kimera_pgmo::MeshOffsetInfo& offsets;
};

inline void addRectInfo(const PointAdaptor& points,
                        const std::list<size_t> mindices,
                        const double connection_ellipse_scale_factor,
                        Eigen::Vector2d& ellipse_centroid,
                        Eigen::Matrix2d& m_expand,
                        Eigen::Matrix2d& m_compress,
                        Eigen::Vector2d& cut_plane) {
  std::vector<cv::Point2f> region;
  for (auto midx : mindices) {
    region.push_back(points.getCv(midx));
  }

  cv::RotatedRect box = cv::minAreaRect(region);
  cv::Point2f box_pts[4];
  box.points(box_pts);

  // Get rays along two sides of bounding box
  cv::Point2f e1_ray = box_pts[1] - box_pts[0];
  cv::Point2f e2_ray = box_pts[3] - box_pts[0];
  cv::Point2f long_ray = cv::norm(e1_ray) > cv::norm(e2_ray) ? e1_ray : e2_ray;

  cv::Point2f box_center = (box_pts[0] + box_pts[1] + box_pts[2] + box_pts[3]) / 4;
  ellipse_centroid(0) = box_center.x;
  ellipse_centroid(1) = box_center.y;

  m_expand(0, 0) = connection_ellipse_scale_factor * std::sqrt(2) * (e1_ray.x / 2);
  m_expand(1, 0) = connection_ellipse_scale_factor * std::sqrt(2) * (e1_ray.y / 2);
  m_expand(0, 1) = connection_ellipse_scale_factor * std::sqrt(2) * (e2_ray.x / 2);
  m_expand(1, 1) = connection_ellipse_scale_factor * std::sqrt(2) * (e2_ray.y / 2);

  Eigen::Matrix2d minv = m_expand.inverse();
  m_compress = minv.transpose() * minv;

  cut_plane(0) = long_ray.x;
  cut_plane(1) = long_ray.y;
}

inline void addRectInfo(const PointAdaptor& points,
                        const double connection_ellipse_scale_factor,
                        Place2d& place) {
  addRectInfo(points,
              place.indices,
              connection_ellipse_scale_factor,
              place.ellipse_centroid,
              place.ellipse_matrix_expand,
              place.ellipse_matrix_compress,
              place.cut_plane);
}

inline void addBoundaryInfo(const PointAdaptor& points,
                            const std::list<size_t>& mindices,
                            std::vector<Eigen::Vector3d>& boundary,
                            std::vector<size_t>& boundary_mindices,
                            Eigen::Vector3f* centroid = nullptr) {
  std::vector<cv::Point2f> region_pts;
  std::vector<size_t> region_to_cloud_index;

  if (centroid) {
    centroid->setZero();
  }

  for (const auto midx : mindices) {
    const auto p = points.get(midx);
    region_to_cloud_index.push_back(midx);
    region_pts.push_back({p.x(), p.y()});
    if (centroid) {
      *centroid += p;
    }
  }

  if (centroid && mindices.size()) {
    *centroid /= mindices.size();
  }

  // compute convex hull for each place
  std::vector<int> ch;
  cv::convexHull(region_pts, ch);
  boundary.clear();
  boundary_mindices.clear();
  for (const auto pix : ch) {
    const auto cloud_ix = region_to_cloud_index.at(pix);
    boundary.push_back(points.get(cloud_ix).cast<double>());
    boundary_mindices.push_back(cloud_ix);
  }
}

inline void addBoundaryInfo(const PointAdaptor& points, Place2d& p) {
  addBoundaryInfo(points, p.indices, p.boundary, p.boundary_indices, &p.centroid);
}

inline std::pair<Place2d, Place2d> splitPlace(const PointAdaptor& points,
                                              const Place2d& place,
                                              const double scale_factor) {
  Place2d new_place_1;
  Place2d new_place_2;
  for (auto midx : place.indices) {
    const auto pt = points.get2d(midx);
    double side = (pt - place.ellipse_centroid).dot(place.cut_plane);
    if (side >= 0) {
      new_place_1.indices.push_back(midx);
      new_place_1.min_mesh_index = std::min(new_place_1.min_mesh_index, midx);
      new_place_1.max_mesh_index = std::max(new_place_1.max_mesh_index, midx);
    }

    if (side <= 0) {
      new_place_2.indices.push_back(midx);
      new_place_2.min_mesh_index = std::min(new_place_2.min_mesh_index, midx);
      new_place_2.max_mesh_index = std::max(new_place_2.max_mesh_index, midx);
    }
  }

  addRectInfo(points, scale_factor, new_place_1);
  addRectInfo(points, scale_factor, new_place_2);
  return std::pair(new_place_1, new_place_2);
}

inline void decomposePlace(const PointAdaptor& points,
                           const Place2d& place,
                           const double min_size,
                           const size_t min_points,
                           const double scale_factor,
                           std::vector<Place2d>& descendants) {
  const auto [c1, c2] = splitPlace(points, place, scale_factor);
  if (c1.indices.size() > min_points && c1.cut_plane.norm() > min_size) {
    decomposePlace(points, c1, min_size, min_points, scale_factor, descendants);
  } else {
    descendants.push_back(c1);
    addBoundaryInfo(points, descendants.back());
  }

  if (c2.indices.size() > min_points && c2.cut_plane.norm() > min_size) {
    decomposePlace(points, c2, min_size, min_points, scale_factor, descendants);
  } else {
    descendants.push_back(c2);
    addBoundaryInfo(points, descendants.back());
  }
}

}  // namespace

void Place2d::updateIndexBounds() {
  min_mesh_index = std::numeric_limits<size_t>::max();
  max_mesh_index = 0;
  for (const auto idx : indices) {
    min_mesh_index = std::min(idx, min_mesh_index);
    max_mesh_index = std::max(idx, max_mesh_index);
  }
}

void Place2d::fillAttributes(Place2dNodeAttributes& attrs) const {
  attrs.position = centroid.cast<double>();
  attrs.boundary = boundary;
  attrs.ellipse_matrix_compress = ellipse_matrix_compress;
  attrs.ellipse_matrix_expand = ellipse_matrix_expand;
  attrs.ellipse_centroid(0) = ellipse_centroid(0);
  attrs.ellipse_centroid(1) = ellipse_centroid(1);
  attrs.ellipse_centroid(2) = centroid.z();
  attrs.min_mesh_index = min_mesh_index;
  attrs.max_mesh_index = max_mesh_index;

  attrs.mesh_connections.insert(
      attrs.mesh_connections.begin(), indices.begin(), indices.end());
  attrs.boundary_connections.insert(attrs.boundary_connections.begin(),
                                    boundary_indices.begin(),
                                    boundary_indices.end());
}

void addRectInfo(const kimera_pgmo::MeshDelta& delta,
                 const kimera_pgmo::MeshOffsetInfo& offsets,
                 const double connection_ellipse_scale_factor,
                 Place2d& place) {
  addRectInfo(DeltaAdaptor(delta, offsets), connection_ellipse_scale_factor, place);
}

void addRectInfo(const spark_dsg::Mesh& mesh,
                 const double connection_ellipse_scale_factor,
                 Place2dNodeAttributes& attrs) {
  Eigen::Vector2d cut_plane;         // place node attributes don't have cut_plane
  Eigen::Vector2d ellipse_centroid;  // attrs.ellipse_centroid is Vector3d
  addRectInfo(MeshAdaptor(mesh),
              attrs.mesh_connections,
              connection_ellipse_scale_factor,
              ellipse_centroid,
              attrs.ellipse_matrix_expand,
              attrs.ellipse_matrix_compress,
              cut_plane);
  attrs.ellipse_centroid(0) = ellipse_centroid(0);
  attrs.ellipse_centroid(1) = ellipse_centroid(1);
}

void addBoundaryInfo(const kimera_pgmo::MeshDelta& delta,
                     const kimera_pgmo::MeshOffsetInfo& offsets,
                     Place2d& p) {
  addBoundaryInfo(DeltaAdaptor(delta, offsets), p);
}

void addBoundaryInfo(const spark_dsg::Mesh& mesh,
                     Place2dNodeAttributes& attrs,
                     bool compute_centroid) {
  Eigen::Vector3f centroid;
  addBoundaryInfo(MeshAdaptor(mesh),
                  attrs.mesh_connections,
                  attrs.boundary,
                  attrs.boundary_connections,
                  compute_centroid ? &centroid : nullptr);
  if (compute_centroid) {
    attrs.position = centroid.cast<double>();
  }

  attrs.ellipse_centroid(2) = attrs.position.z();
}

void decomposePlace(const kimera_pgmo::MeshDelta& delta,
                    const kimera_pgmo::MeshOffsetInfo& offsets,
                    const Place2d& place,
                    const double min_size,
                    const size_t min_points,
                    const double scale_factor,
                    std::vector<Place2d>& descendants) {
  decomposePlace(DeltaAdaptor(delta, offsets),
                 place,
                 min_size,
                 min_points,
                 scale_factor,
                 descendants);
}

bool shouldAddPlaceConnection(const Place2dNodeAttributes& attrs1,
                              const Place2dNodeAttributes& attrs2,
                              const double place_overlap_threshold,
                              const double place_max_neighbor_z_diff,
                              EdgeAttributes& edge_attrs,
                              const double max_hull_gap) {
  double overlap_distance =
      ellipse::getEllipsoidTransverseOverlapDistance(attrs1.ellipse_matrix_compress,
                                                     attrs1.ellipse_centroid.head(2),
                                                     attrs2.ellipse_matrix_compress,
                                                     attrs2.ellipse_centroid.head(2));
  double centroid_height_offset = std::abs(attrs1.position(2) - attrs2.position(2));
  // degenerate ellipses give NaN, which counts as no overlap (and JSON cannot hold it)
  if (!std::isfinite(overlap_distance)) {
    overlap_distance = -std::numeric_limits<double>::infinity();
  }
  edge_attrs.weight = std::isfinite(overlap_distance) ? overlap_distance : 0.0;
  edge_attrs.weighted = true;
  if (centroid_height_offset >= place_max_neighbor_z_diff) {
    return false;
  }

  if (overlap_distance > place_overlap_threshold) {
    return true;
  }

  return max_hull_gap >= 0.0 && boundaryGap(attrs1.boundary, attrs2.boundary) <= max_hull_gap;
}

namespace {

double pointToBoundary(const Eigen::Vector2d& p, const std::vector<Eigen::Vector3d>& poly) {
  double best = std::numeric_limits<double>::infinity();
  for (size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
    const Eigen::Vector2d a = poly[j].head<2>();
    const Eigen::Vector2d ab = poly[i].head<2>() - a;
    const double len2 = ab.squaredNorm();
    const double t = len2 > 0.0 ? std::clamp((p - a).dot(ab) / len2, 0.0, 1.0) : 0.0;
    best = std::min(best, (p - (a + t * ab)).norm());
  }
  return best;
}

}  // namespace

double boundaryGap(const std::vector<Eigen::Vector3d>& a, const std::vector<Eigen::Vector3d>& b) {
  if (a.empty() || b.empty()) {
    return std::numeric_limits<double>::infinity();
  }

  double best = std::numeric_limits<double>::infinity();
  for (const auto& p : a) {
    best = std::min(best, pointToBoundary(p.head<2>(), b));
  }
  for (const auto& p : b) {
    best = std::min(best, pointToBoundary(p.head<2>(), a));
  }
  return best;
}


size_t connectSpatialNeighbors(spark_dsg::SceneGraph& graph,
                               const std::string& layer,
                               const std::set<spark_dsg::NodeId>& nodes,
                               double radius,
                               double place_overlap_threshold,
                               double place_max_neighbor_z_diff,
                               double max_hull_gap) {
  const auto places = graph.findLayer(layer);
  if (!places || radius <= 0.0) {
    return 0;
  }

  // a place without a connection ellipse (too small to process) cannot be linked
  const auto has_ellipse = [](const spark_dsg::Place2dNodeAttributes& attrs) {
    return attrs.ellipse_matrix_compress.allFinite() &&
           attrs.ellipse_matrix_compress.determinant() > 0.0;
  };

  std::vector<std::pair<spark_dsg::NodeId, spark_dsg::NodeId>> to_add;
  std::vector<spark_dsg::EdgeAttributes> edge_attrs;
  for (const auto node_id : nodes) {
    const auto node = graph.findNode(node_id);
    const auto attrs = node ? node->tryAttributes<spark_dsg::Place2dNodeAttributes>() : nullptr;
    if (!attrs || !has_ellipse(*attrs)) {
      continue;
    }

    for (const auto& other_node : places->nodes()) {
      const auto other_id = other_node.id;
      if (other_id == node_id || graph.hasEdge(node_id, other_id)) {
        continue;
      }

      const auto other = other_node.tryAttributes<spark_dsg::Place2dNodeAttributes>();
      if (!other || !has_ellipse(*other) ||
          (other->position - attrs->position).head<2>().norm() > radius) {
        continue;
      }

      spark_dsg::EdgeAttributes ea;
      if (shouldAddPlaceConnection(*attrs,
                                   *other,
                                   place_overlap_threshold,
                                   place_max_neighbor_z_diff,
                                   ea,
                                   max_hull_gap)) {
        to_add.emplace_back(node_id, other_id);
        edge_attrs.push_back(ea);
      }
    }
  }

  size_t added = 0;
  for (size_t i = 0; i < to_add.size(); ++i) {
    const auto& [source, target] = to_add[i];
    if (graph.hasEdge(source, target)) {
      continue;  // found from both ends
    }
    graph.insertEdge(source, target, edge_attrs[i].clone());
    ++added;
  }
  return added;
}

}  // namespace hydra
