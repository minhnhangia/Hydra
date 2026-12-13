#include <gtest/gtest.h>
#include <hydra/places/2d_places/place_splitting.h>
#include <spark_dsg/node_symbol.h>
#include <spark_dsg/scene_graph.h>

namespace hydra {

using namespace spark_dsg;

namespace {

// a round place of the given radius: its connection ellipse is a circle
void addPlace(SceneGraph& graph, NodeId id, double x, double y, double radius) {
  auto attrs = std::make_unique<Place2dNodeAttributes>();
  attrs->position << x, y, 0.0;
  attrs->ellipse_centroid << x, y, 0.0;
  attrs->ellipse_matrix_expand = Eigen::Matrix2d::Identity() * radius;
  attrs->ellipse_matrix_compress = Eigen::Matrix2d::Identity() / (radius * radius);
  graph.emplaceNode(DsgLayers::MESH_PLACES, id, std::move(attrs));
}

SceneGraph::Ptr makeGraph() {
  return std::make_shared<SceneGraph>(SceneGraph::LayerKeys{{3, 1}},
                                      SceneGraph::LayerNames{{DsgLayers::MESH_PLACES, {3, 1}}});
}

}  // namespace

TEST(PlaceNeighbors, NewPlaceLinksToArchivedNeighbor) {
  auto graph = makeGraph();
  addPlace(*graph, "P0"_id, 0.0, 0.0, 0.6);  // archived earlier
  addPlace(*graph, "P1"_id, 1.0, 0.0, 0.6);  // new, overlapping it
  addPlace(*graph, "P2"_id, 5.0, 0.0, 0.6);  // far away

  const auto added = connectSpatialNeighbors(
      *graph, DsgLayers::MESH_PLACES, {"P1"_id}, 3.0, 0.0, 0.5);
  EXPECT_EQ(added, 1u);
  EXPECT_TRUE(graph->hasEdge("P0"_id, "P1"_id));
  EXPECT_FALSE(graph->hasEdge("P1"_id, "P2"_id));
}

TEST(PlaceNeighbors, RespectsTheConnectionRuleAndRadius) {
  auto graph = makeGraph();
  addPlace(*graph, "P0"_id, 0.0, 0.0, 0.4);
  addPlace(*graph, "P1"_id, 1.0, 0.0, 0.4);  // ellipses do not overlap
  addPlace(*graph, "P2"_id, 0.0, 0.7, 0.4);  // overlaps P0

  EXPECT_EQ(connectSpatialNeighbors(*graph, DsgLayers::MESH_PLACES, {"P0"_id}, 3.0, 0.0, 0.5),
            1u);
  EXPECT_FALSE(graph->hasEdge("P0"_id, "P1"_id));
  EXPECT_TRUE(graph->hasEdge("P0"_id, "P2"_id));
  // already linked: nothing new; radius 0 disables the search
  EXPECT_EQ(connectSpatialNeighbors(*graph, DsgLayers::MESH_PLACES, {"P0"_id}, 3.0, 0.0, 0.5),
            0u);
  EXPECT_EQ(connectSpatialNeighbors(*graph, DsgLayers::MESH_PLACES, {"P1"_id}, 0.0, 0.0, 0.5),
            0u);
}

TEST(PlaceNeighbors, IgnoresPlacesOnAnotherLevel) {
  auto graph = makeGraph();
  addPlace(*graph, "P0"_id, 0.0, 0.0, 0.6);
  addPlace(*graph, "P1"_id, 1.0, 0.0, 0.6);
  graph->getNode("P1"_id).attributes().position.z() = 3.3;
  EXPECT_EQ(connectSpatialNeighbors(*graph, DsgLayers::MESH_PLACES, {"P1"_id}, 3.0, 0.0, 0.5),
            0u);
}

TEST(PlaceNeighbors, TouchingBoundariesConnectWhenEllipsesMiss) {
  auto graph = makeGraph();
  addPlace(*graph, "P0"_id, 0.0, 0.0, 0.3);
  addPlace(*graph, "P1"_id, 1.0, 0.0, 0.3);  // ellipses 0.4 m apart
  // irregular patches: their outlines reach towards each other and touch at x = 0.5
  graph->getNode("P0"_id).attributes<Place2dNodeAttributes>().boundary = {
      {-0.3, -0.3, 0.0}, {0.5, -0.05, 0.0}, {0.5, 0.05, 0.0}, {-0.3, 0.3, 0.0}};
  graph->getNode("P1"_id).attributes<Place2dNodeAttributes>().boundary = {
      {0.55, 0.0, 0.0}, {1.3, -0.3, 0.0}, {1.3, 0.3, 0.0}};

  EXPECT_EQ(connectSpatialNeighbors(*graph, DsgLayers::MESH_PLACES, {"P1"_id}, 3.0, 0.0, 0.5),
            0u);  // ellipses only
  EXPECT_EQ(
      connectSpatialNeighbors(*graph, DsgLayers::MESH_PLACES, {"P1"_id}, 3.0, 0.0, 0.5, 0.1),
      1u);
  EXPECT_NEAR(boundaryGap(graph->getNode("P0"_id).attributes<Place2dNodeAttributes>().boundary,
                          graph->getNode("P1"_id).attributes<Place2dNodeAttributes>().boundary),
              0.05,
              1e-9);
}

}  // namespace hydra
