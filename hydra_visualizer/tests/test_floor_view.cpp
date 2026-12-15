/* -----------------------------------------------------------------------------
 * Tests for the floor-aware view (floor bands, node floors, layouts, face filter).
 * -------------------------------------------------------------------------- */
#include <gtest/gtest.h>
#include <spark_dsg/node_attributes.h>
#include <spark_dsg/node_symbol.h>
#include <spark_dsg/scene_graph_types.h>

#include <nlohmann/json.hpp>

#include "hydra_visualizer/view/floor_view.h"

namespace hydra::visualizer {

using namespace spark_dsg;

namespace {

template <typename T>
std::unique_ptr<T> attrsAt(double x, double y, double z) {
  auto attrs = std::make_unique<T>();
  attrs->position = Eigen::Vector3d(x, y, z);
  return attrs;
}

std::unique_ptr<FloorNodeAttributes> floorAt(double z) {
  auto attrs = attrsAt<FloorNodeAttributes>(0.0, 0.0, z);
  attrs->floor_z = z;
  return attrs;
}

//! Three floors (0, 3, 6 m), two rooms, a stair between F0 and F1, places and an object
std::unique_ptr<SceneGraph> makeBuilding() {
  auto graph = std::make_unique<SceneGraph>();
  graph->addLayer(4, 1, DsgLayers::CONNECTORS);
  graph->emplaceNode(DsgLayers::BUILDINGS, "B0"_id, attrsAt<NodeAttributes>(0, 0, 3));
  graph->emplaceNode(DsgLayers::FLOORS, "F0"_id, floorAt(0.0));
  graph->emplaceNode(DsgLayers::FLOORS, "F1"_id, floorAt(3.0));
  graph->emplaceNode(DsgLayers::FLOORS, "F2"_id, floorAt(6.0));
  graph->emplaceNode(DsgLayers::ROOMS, "R0"_id, attrsAt<RoomNodeAttributes>(0, 0, 0.7));
  graph->emplaceNode(DsgLayers::ROOMS, "R1"_id, attrsAt<RoomNodeAttributes>(10, 0, 5.1));

  auto stair = attrsAt<ConnectorNodeAttributes>(5, 5, 1.0);
  stair->lower_floor = "F0"_id;
  stair->upper_floor = "F1"_id;
  stair->z_bottom = 0.0;
  stair->z_top = 3.0;
  graph->emplaceNode(DsgLayers::CONNECTORS, "X0"_id, std::move(stair));

  // p0: no tag, parent R0; p1: tagged F1, no parent; p2: neither (z in F2's band)
  graph->emplaceNode(DsgLayers::PLACES, "p0"_id, attrsAt<PlaceNodeAttributes>(0, 0, 1.0));
  auto p1 = attrsAt<PlaceNodeAttributes>(10, 0, 4.5);
  p1->metadata.set({{"floor_id", static_cast<NodeId>("F1"_id)}});
  graph->emplaceNode(DsgLayers::PLACES, "p1"_id, std::move(p1));
  graph->emplaceNode(DsgLayers::PLACES, "p2"_id, attrsAt<PlaceNodeAttributes>(20, 0, 6.5));
  graph->emplaceNode(DsgLayers::OBJECTS, "O0"_id, attrsAt<ObjectNodeAttributes>(0, 1, 0.5));

  graph->insertEdge("B0"_id, "F0"_id);
  graph->insertEdge("B0"_id, "F1"_id);
  graph->insertEdge("B0"_id, "F2"_id);
  graph->insertEdge("F0"_id, "R0"_id, nullptr, true);
  graph->insertEdge("F1"_id, "R1"_id, nullptr, true);
  graph->insertEdge("F0"_id, "X0"_id);
  graph->insertEdge("F1"_id, "X0"_id);
  graph->insertEdge("R0"_id, "p0"_id, nullptr, true);
  graph->insertEdge("R1"_id, "p1"_id, nullptr, true);
  graph->insertEdge("p0"_id, "O0"_id, nullptr, true);
  return graph;
}

//! Shift of a flat face at height z, or nullopt if the view drops it
std::optional<double> flatShift(const FloorView& view, float z) {
  const Eigen::Vector3f a(0, 0, z), x(1, 0, 0), y(0, 1, 0);
  const auto place = view.placeFace(a, a + x, a + y);
  return place ? std::optional<double>(place->shift) : std::nullopt;
}

bool keep(const FloorView& view,
          const Eigen::Vector3f& a,
          const Eigen::Vector3f& b,
          const Eigen::Vector3f& c) {
  return view.placeFace(a, b, c).has_value();
}

ViewConfig layout(Layout layout) {
  ViewConfig config;
  config.layout = layout;
  return config;
}

}  // namespace

TEST(FloorView, bandsSplitBelowEachFloor) {
  const auto building = makeBuilding();
  const auto& graph = *building;
  const FloorView view(graph, ViewConfig{});
  ASSERT_EQ(view.floors().size(), 3u);
  EXPECT_EQ(view.band(-2.0), 0u);  // below the lowest band: lowest floor
  EXPECT_EQ(view.band(2.4), 0u);
  EXPECT_EQ(view.band(2.6), 1u);  // F1's band starts 0.5 m below it
  EXPECT_EQ(view.band(5.4), 1u);
  EXPECT_EQ(view.band(50.0), 2u);
}

TEST(FloorView, nodeFloorsFromTagsParentsAndHeight) {
  const auto building = makeBuilding();
  const auto& graph = *building;
  const FloorView view(graph, ViewConfig{});
  const auto floor_of = [&](NodeId id) { return view.nodeFloors(graph.getNode(id)); };

  EXPECT_EQ(floor_of("F1"_id).lower, 1u);
  EXPECT_EQ(floor_of("R0"_id).lower, 0u);  // parent floor
  EXPECT_EQ(floor_of("p0"_id).lower, 0u);  // through its room
  EXPECT_EQ(floor_of("O0"_id).lower, 0u);  // through its place and room
  EXPECT_EQ(floor_of("p1"_id).lower, 1u);  // floor_id tag
  EXPECT_EQ(floor_of("p2"_id).lower, 2u);  // height band
  EXPECT_EQ(floor_of("X0"_id).lower, 0u);
  EXPECT_EQ(floor_of("X0"_id).upper, 1u);
  EXPECT_FALSE(floor_of("B0"_id).lower);  // above all floors
}

TEST(FloorView, stackedLayoutKeepsPositions) {
  const auto building = makeBuilding();
  const auto& graph = *building;
  const FloorView view(graph, ViewConfig{});
  EXPECT_FALSE(view.relayout());
  EXPECT_EQ(flatShift(view, 4.0f), 0.0);
}

TEST(FloorView, inMeshHeightsAreFloorRelative) {
  const auto building = makeBuilding();
  const auto& graph = *building;
  const FloorView view(graph, layout(Layout::IN_MESH));
  const auto z = [&](NodeId id) { return view.position(graph.getNode(id)).z(); };

  EXPECT_TRUE(view.relayout());
  EXPECT_DOUBLE_EQ(z("R0"_id), 0.0 + 1.2);
  EXPECT_DOUBLE_EQ(z("R1"_id), 3.0 + 1.2);
  EXPECT_DOUBLE_EQ(z("F1"_id), 3.0 + 2.0);
  EXPECT_DOUBLE_EQ(z("X0"_id), 1.5);       // stair mid-height
  EXPECT_DOUBLE_EQ(z("B0"_id), 6.0 + 4.0);  // above the top floor
  EXPECT_DOUBLE_EQ(z("p1"_id), 4.5);       // places keep their height
  EXPECT_DOUBLE_EQ(view.position(graph.getNode("R1"_id)).x(), 10.0);
  EXPECT_EQ(flatShift(view, 4.0f), 0.0);
}

TEST(FloorView, explodedShiftsStoreys) {
  const auto building = makeBuilding();
  const auto& graph = *building;
  auto config = layout(Layout::EXPLODED);
  config.explode_gap_m = 4.0;
  const FloorView view(graph, config);
  const auto z = [&](NodeId id) { return view.position(graph.getNode(id)).z(); };

  EXPECT_DOUBLE_EQ(z("R0"_id), 1.2);
  EXPECT_DOUBLE_EQ(z("R1"_id), 3.0 + 1.2 + 4.0);
  EXPECT_DOUBLE_EQ(z("p2"_id), 6.5 + 8.0);
  EXPECT_DOUBLE_EQ(z("X0"_id), 1.5 + 2.0);  // halfway between its floors' shifts
  EXPECT_DOUBLE_EQ(z("B0"_id), 6.0 + 4.0 + 8.0);
  EXPECT_EQ(flatShift(view, 0.1f), 0.0);
  EXPECT_EQ(flatShift(view, 3.2f), 4.0);
  EXPECT_EQ(flatShift(view, 9.0f), 8.0);
}

TEST(FloorView, explodedFacesMoveWhole) {
  // a wall face crossing a band boundary: one floor, one shift for all three corners
  const auto building = makeBuilding();
  const auto& graph = *building;
  const FloorView view(graph, layout(Layout::EXPLODED));
  const Eigen::Vector3f low(0, 0, 2.62f), high(0, 0, 2.72f), side(0.1f, 0, 0);

  const auto place = view.placeFace(low, high, high + side);
  ASSERT_TRUE(place);
  EXPECT_EQ(place->floor, 0u);  // centroid 2.69 m: below F1's mesh band (2.7 m)
  EXPECT_EQ(place->shift, 0.0);
  EXPECT_EQ(view.band(2.69), 1u);  // nodes use the wider margin

  const auto slab = view.placeFace(Eigen::Vector3f(0, 0, 2.75f), high, high + side);
  ASSERT_TRUE(slab);
  EXPECT_EQ(slab->floor, 1u);
  EXPECT_EQ(slab->shift, 4.0);
}

TEST(FloorView, floorFilterHidesOtherFloors) {
  const auto building = makeBuilding();
  const auto& graph = *building;
  ViewConfig config;
  config.floors = {"F(1)"};  // NodeSymbol::str() spelling works too
  const FloorView view(graph, config);
  const auto visible = [&](NodeId id) { return view.visible(graph.getNode(id)); };

  EXPECT_FALSE(visible("R0"_id));
  EXPECT_FALSE(visible("F0"_id));
  EXPECT_FALSE(visible("p2"_id));
  EXPECT_TRUE(visible("R1"_id));
  EXPECT_TRUE(visible("p1"_id));
  EXPECT_TRUE(visible("X0"_id));  // its upper floor is shown
  EXPECT_TRUE(visible("B0"_id));

  const Eigen::Vector3f x(1, 0, 0), y(0, 1, 0), up(0, 0, 3.1f);
  EXPECT_FALSE(keep(view, Eigen::Vector3f::Zero(), x, y));
  EXPECT_TRUE(keep(view, up, up + x, up + y));
}

TEST(FloorView, cutawayDropsHighFaces) {
  const auto building = makeBuilding();
  const auto& graph = *building;
  ViewConfig config;
  config.cutaway_m = 1.8;
  const FloorView view(graph, config);
  const Eigen::Vector3f x(1, 0, 0), y(0, 1, 0);
  const auto at = [](float z) { return Eigen::Vector3f(0, 0, z); };

  EXPECT_TRUE(keep(view, at(0.0f), at(0.0f) + x, at(0.1f) + y));  // floor
  EXPECT_TRUE(keep(view, at(1.0f), at(2.4f) + x, at(2.4f) + y));  // wall reaching 1.8 m
  EXPECT_FALSE(keep(view, at(2.0f), at(2.2f) + x, at(2.2f) + y));  // above the cut
  EXPECT_FALSE(keep(view, at(2.6f), at(2.6f) + x, at(2.6f) + y));  // top of the walls below
  EXPECT_TRUE(keep(view, at(3.0f), at(3.0f) + x, at(3.0f) + y));  // next floor's slab
  EXPECT_FALSE(keep(view, at(9.0f), at(9.0f) + x, at(9.0f) + y));  // roof
}

TEST(FloorView, unknownFloorNamesHideEveryFloor) {
  const auto building = makeBuilding();
  const auto& graph = *building;
  ViewConfig config;
  config.floors = {"F9", "nonsense"};
  const FloorView view(graph, config);
  EXPECT_FALSE(view.visible(graph.getNode("R0"_id)));
  EXPECT_FALSE(view.visible(graph.getNode("R1"_id)));
}

TEST(FloorView, graphWithoutFloorsChangesNothing) {
  SceneGraph graph;
  graph.emplaceNode(DsgLayers::ROOMS, "R0"_id, attrsAt<RoomNodeAttributes>(1, 2, 3));
  ViewConfig config = layout(Layout::EXPLODED);
  config.floors = {"F0"};
  config.cutaway_m = 1.0;
  const FloorView view(graph, config);

  EXPECT_TRUE(view.empty());
  EXPECT_FALSE(view.band(1.0));
  EXPECT_TRUE(view.visible(graph.getNode("R0"_id)));
  EXPECT_DOUBLE_EQ(view.position(graph.getNode("R0"_id)).z(), 3.0);
  EXPECT_TRUE(keep(view,
                   Eigen::Vector3f::Zero(),
                   Eigen::Vector3f(0, 0, 9),
                   Eigen::Vector3f(1, 0, 9)));
}

TEST(FloorView, summaryListsFloorsInOrder) {
  const auto building = makeBuilding();
  const auto& graph = *building;
  const FloorView view(graph, layout(Layout::IN_MESH));
  const auto summary = view.summary();
  ASSERT_EQ(summary["floors"].size(), 3u);
  EXPECT_EQ(summary["layout"].as<std::string>(), "in_mesh");
  EXPECT_DOUBLE_EQ(summary["node_scale"].as<double>(), 1.0);
  EXPECT_EQ(summary["floors"][1]["id"].as<std::string>(), "F1");
  EXPECT_DOUBLE_EQ(summary["floors"][1]["z"].as<double>(), 3.0);
  // F1's extent comes from its nodes (R1, p1 at x = 10)
  EXPECT_DOUBLE_EQ(summary["floors"][1]["min"][0].as<double>(), 10.0);
}

TEST(RoomLookup, nearestPlaceOnTheSameFloor) {
  const auto building = makeBuilding();
  const auto& graph = *building;
  ViewConfig config;
  config.room_color_radius_m = 1.5;
  const FloorView view(graph, config);
  const RoomLookup rooms(graph, view);

  EXPECT_EQ(rooms.numPlaces(), 2u);  // p0 (R0) and p1 (R1)
  EXPECT_EQ(rooms.room(Eigen::Vector3f(0.5f, 0.0f, 0.2f)), NodeId("R0"_id));
  EXPECT_EQ(rooms.room(Eigen::Vector3f(10.4f, 0.3f, 3.1f)), NodeId("R1"_id));
  EXPECT_FALSE(rooms.room(Eigen::Vector3f(5.0f, 0.0f, 0.0f)));  // beyond the radius
  EXPECT_FALSE(rooms.room(Eigen::Vector3f(0.0f, 0.0f, 3.2f)));  // R0's place, wrong floor
}

}  // namespace hydra::visualizer
