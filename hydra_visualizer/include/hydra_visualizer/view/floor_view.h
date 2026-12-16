/* -----------------------------------------------------------------------------
 * Floor-aware view settings for the scene graph visualizer (FLOORS / CONNECTORS fork).
 *
 * The renderer, the mesh plugin and the RViz panel share one `view` dynamic config:
 * the layout (layers stacked above the mesh, inside it, or storeys pulled apart), mesh
 * opacity and colouring, which floors to show, a ceiling cutaway and a size scale.
 * FloorView turns that config and a scene graph into the geometry the drawing code
 * needs: the height band of every floor, the floor(s) of every node, where a node is
 * drawn and which mesh faces stay. It has no ROS dependency, so it is unit tested.
 * -------------------------------------------------------------------------- */
#pragma once
#include <spark_dsg/color.h>
#include <spark_dsg/scene_graph.h>
#include <yaml-cpp/yaml.h>

#include <Eigen/Core>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace hydra::visualizer {

//! Where the layers are drawn relative to the mesh
enum class Layout {
  //! Each layer lifted above the mesh by its z_offset_scale (Hydra's default)
  STACKED,
  //! Every node inside the mesh, at a fixed height above its own floor
  IN_MESH,
  //! IN_MESH with the storeys (mesh and nodes) pulled apart vertically
  EXPLODED,
};

//! How mesh vertices are coloured
enum class MeshColorMode {
  //! The mesh plugin's configured colouring (default: the mesh's own RGB)
  SOURCE,
  //! Semantic label colours
  SEMANTIC,
  //! The colour of the floor whose height band holds the vertex
  FLOOR,
  //! The colour of the room of the nearest place on the same floor
  ROOM,
  //! One colour
  UNIFORM,
};

struct ViewConfig {
  Layout layout = Layout::STACKED;
  //! Vertex alpha of the mesh, 0 (invisible) to 1 (opaque)
  double mesh_alpha = 1.0;
  MeshColorMode mesh_color = MeshColorMode::SOURCE;
  //! Floors to show, as node symbols (F0, F2, ...); empty shows all
  std::vector<std::string> floors;
  //! Hide mesh faces higher than this above their floor (0: off)
  double cutaway_m = 0.0;
  //! Extra vertical gap between storeys in the EXPLODED layout
  double explode_gap_m = 4.0;
  //! Multiplies node, edge, text and bounding box sizes of every layer
  double node_scale = 1.0;
  //! A floor's band starts this far below its walkable surface (holds the slab)
  double band_margin_m = 0.5;
  //! Same for mesh faces (by their centroid): tighter, so a storey's walls stay with it
  double mesh_band_margin_m = 0.3;
  //! IN_MESH / EXPLODED heights above the node's floor
  double room_height_m = 1.2;
  double floor_height_m = 2.0;
  //! Building nodes sit this far above the top floor
  double building_height_m = 4.0;
  //! Mesh ROOM colouring: vertices farther than this from every place stay grey
  double room_color_radius_m = 1.5;
  //! Mesh UNIFORM colour (and the grey of uncoloured vertices)
  spark_dsg::Color uniform_color{180, 180, 180};
};

void declare_config(ViewConfig& config);

std::string layoutName(Layout layout);

//! One floor, ordered by height
struct FloorInfo {
  spark_dsg::NodeId id = 0;
  //! Height of the walkable surface
  double z = 0.0;
  //! Vertical shift in the EXPLODED layout (0 otherwise)
  double shift = 0.0;
  //! Whether the floor filter shows this floor
  bool visible = true;
  //! xy extent of the nodes on this floor (min = max = 0 when there are none)
  Eigen::Vector2d min = Eigen::Vector2d::Zero();
  Eigen::Vector2d max = Eigen::Vector2d::Zero();
};

//! The floors a node belongs to, as indices into FloorView::floors()
struct NodeFloors {
  std::optional<size_t> lower;
  //! Differs from lower only for connectors
  std::optional<size_t> upper;
};

//! Where a mesh face is drawn: its floor (index into FloorView::floors()) and shift
struct FacePlacement {
  size_t floor = 0;
  double shift = 0.0;
};

class FloorView {
 public:
  //! No floors: every node visible at its own position, every face kept
  FloorView() = default;

  FloorView(const spark_dsg::SceneGraph& graph, const ViewConfig& config);

  const ViewConfig& config() const { return config_; }
  const std::vector<FloorInfo>& floors() const { return floors_; }
  bool empty() const { return floors_.empty(); }

  //! Whether nodes are drawn at floor-relative positions (IN_MESH, EXPLODED)
  bool relayout() const { return config_.layout != Layout::STACKED; }

  //! Index of the floor whose band holds height z (nullopt without floors)
  std::optional<size_t> band(double z) const;

  //! Floors of a node (empty for nodes above floors, e.g. buildings)
  NodeFloors nodeFloors(const spark_dsg::SceneGraphNode& node) const;

  //! False if the floor filter hides the node
  bool visible(const spark_dsg::SceneGraphNode& node) const;

  //! Where the node is drawn in the IN_MESH / EXPLODED layouts
  Eigen::Vector3d position(const spark_dsg::SceneGraphNode& node) const;

  //! Floor of a mesh face, by its centroid (nullopt without floors)
  std::optional<size_t> faceFloor(const Eigen::Vector3f& a,
                                  const Eigen::Vector3f& b,
                                  const Eigen::Vector3f& c) const;

  //! Where a mesh face is drawn, or nullopt if the floor filter or the cutaway drops it.
  //! The whole face moves with one floor in the EXPLODED layout, so faces crossing a
  //! band boundary are not stretched across the gap.
  std::optional<FacePlacement> placeFace(const Eigen::Vector3f& a,
                                         const Eigen::Vector3f& b,
                                         const Eigen::Vector3f& c) const;

  //! Summary for the panel: floors (id, z, xy extent) and the bounds of all nodes
  YAML::Node summary() const;

 private:
  std::optional<size_t> bandWithMargin(double z, double margin) const;

  std::optional<size_t> resolve(const spark_dsg::SceneGraph& graph,
                                const spark_dsg::SceneGraphNode& node,
                                int depth);

  ViewConfig config_;
  std::vector<FloorInfo> floors_;
  std::unordered_map<spark_dsg::NodeId, size_t> floor_index_;
  std::unordered_map<spark_dsg::NodeId, NodeFloors> node_floors_;
  //! Nodes of the BUILDINGS layer: above all floors
  std::unordered_map<spark_dsg::NodeId, bool> buildings_;
  Eigen::Vector3d min_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d max_ = Eigen::Vector3d::Zero();
};

/**
 * @brief Finds the room of a mesh vertex: the room of the nearest place on the same floor.
 *
 * Places are the children of room nodes; a 2D grid per floor band keeps lookups cheap.
 */
class RoomLookup {
 public:
  RoomLookup(const spark_dsg::SceneGraph& graph, const FloorView& view);

  //! Room node of the nearest place within the radius, if any
  std::optional<spark_dsg::NodeId> room(const Eigen::Vector3f& point,
                                        std::optional<size_t> floor = std::nullopt) const;

  size_t numPlaces() const { return num_places_; }

 private:
  struct Entry {
    Eigen::Vector2d xy;
    spark_dsg::NodeId room;
  };

  int64_t cellKey(int64_t band, int64_t ix, int64_t iy) const;

  const FloorView& view_;
  double cell_;
  size_t num_places_ = 0;
  std::unordered_map<int64_t, std::vector<Entry>> grid_;
};

/**
 * @brief Everything the drawing code needs about the current view, rebuilt per draw.
 */
struct ViewState {
  using Ptr = std::shared_ptr<const ViewState>;
  using NodeColorFunction =
      std::function<std::optional<spark_dsg::Color>(const spark_dsg::SceneGraphNode&)>;

  FloorView floors;
  //! Colour the renderer gives a node (empty if its layer is hidden)
  NodeColorFunction node_color;
  //! The graph changed (or a redraw was forced) since the last draw
  bool graph_changed = true;
};

}  // namespace hydra::visualizer
