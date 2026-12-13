#pragma once
#include <spark_dsg/edge_attributes.h>
#include <spark_dsg/node_attributes.h>
#include <spark_dsg/scene_graph.h>

#include <set>
#include <string>

namespace kimera_pgmo {
class MeshDelta;
struct MeshOffsetInfo;
}  // namespace kimera_pgmo

namespace hydra {

struct Place2d {
  Eigen::Vector3f centroid = Eigen::Vector3f::Zero();
  std::list<size_t> indices;
  size_t min_mesh_index = std::numeric_limits<size_t>::max();
  size_t max_mesh_index = 0;
  std::vector<size_t> boundary_indices;
  std::vector<Eigen::Vector3d> boundary;
  Eigen::Matrix2d ellipse_matrix_compress = Eigen::Matrix2d::Zero();
  Eigen::Matrix2d ellipse_matrix_expand = Eigen::Matrix2d::Zero();
  Eigen::Vector2d ellipse_centroid = Eigen::Vector2d::Zero();
  Eigen::Vector2d cut_plane = Eigen::Vector2d::Zero();
  bool can_split = false;

  void fillAttributes(spark_dsg::Place2dNodeAttributes& attrs) const;
  void updateIndexBounds();
};

void addRectInfo(const kimera_pgmo::MeshDelta& delta,
                 const kimera_pgmo::MeshOffsetInfo& offsets,
                 const double connection_ellipse_scale_factor,
                 Place2d& place);

void addRectInfo(const spark_dsg::Mesh& mesh,
                 const double connection_ellipse_scale_factor,
                 spark_dsg::Place2dNodeAttributes& attrs);

void addBoundaryInfo(const kimera_pgmo::MeshDelta& delta,
                     const kimera_pgmo::MeshOffsetInfo& offsets,
                     Place2d& place);

void addBoundaryInfo(const spark_dsg::Mesh& mesh,
                     spark_dsg::Place2dNodeAttributes& attrs,
                     bool compute_centroid = true);

void decomposePlace(const kimera_pgmo::MeshDelta& delta,
                    const kimera_pgmo::MeshOffsetInfo& offset,
                    const Place2d& place,
                    const double min_size,
                    const size_t min_points,
                    const double connection_ellipse_scale_factor,
                    std::vector<Place2d>& descendants);

/**
 * @brief Connect two places whose connection ellipses overlap or, with max_hull_gap >= 0,
 * whose boundaries come within max_hull_gap of each other (the bounding-rectangle
 * ellipses of irregular patches can miss patches that touch), within the height limit.
 */
bool shouldAddPlaceConnection(const spark_dsg::Place2dNodeAttributes& attrs1,
                              const spark_dsg::Place2dNodeAttributes& attrs2,
                              const double place_overlap_threshold,
                              const double place_max_neighbor_z_diff,
                              spark_dsg::EdgeAttributes& edge_attrs,
                              const double max_hull_gap = -1.0);

//! Smallest xy distance between two place boundaries (closed polygons; inf if empty)
double boundaryGap(const std::vector<Eigen::Vector3d>& a, const std::vector<Eigen::Vector3d>& b);

/**
 * @brief Connect each of `nodes` to every place of `layer` whose position is within
 * `radius` (xy) and that passes shouldAddPlaceConnection, unless already connected.
 *
 * The frontend links only places active at the same time, so a new patch next to an
 * archived one gets no edge from it; this restores those edges.
 * @returns the number of edges added
 */
size_t connectSpatialNeighbors(spark_dsg::SceneGraph& graph,
                               const std::string& layer,
                               const std::set<spark_dsg::NodeId>& nodes,
                               double radius,
                               double place_overlap_threshold,
                               double place_max_neighbor_z_diff,
                               double max_hull_gap = -1.0);

}  // namespace hydra
