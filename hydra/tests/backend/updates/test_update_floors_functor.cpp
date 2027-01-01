#include <gtest/gtest.h>

#include <hydra/backend/updates/update_floors_functor.h>
#include <spark_dsg/node_symbol.h>
#include <spark_dsg/scene_graph.h>

#include <algorithm>
#include <cmath>
#include <nlohmann/json.hpp>
#include <random>

#include "hydra_test/shared_dsg_fixture.h"

using namespace spark_dsg;

namespace hydra {
namespace {

using Type = ConnectorNodeAttributes::Type;

// walks a polyline, dropping an agent pose every `spacing` meters
struct TrajectoryBuilder {
  explicit TrajectoryBuilder(SceneGraph& graph) : graph(graph) {}

  void walk(const std::vector<Eigen::Vector3d>& waypoints, double spacing = 0.4) {
    for (size_t i = 0; i + 1 < waypoints.size(); ++i) {
      const Eigen::Vector3d delta = waypoints[i + 1] - waypoints[i];
      const size_t steps = std::max<size_t>(1, std::ceil(delta.head<2>().norm() / spacing));
      for (size_t k = 0; k < steps; ++k) {
        add(waypoints[i] + delta * (static_cast<double>(k) / steps));
      }
    }
    add(waypoints.back());
  }

  void add(const Eigen::Vector3d& position) {
    auto attrs = std::make_unique<AgentNodeAttributes>(std::chrono::nanoseconds(stamp_ns),
                                                       Eigen::Quaterniond::Identity(),
                                                       position + offset(),
                                                       0);
    graph.emplaceNode(2, NodeSymbol('a', index++), std::move(attrs), 'a');
    stamp_ns += 1000000000;
  }

  Eigen::Vector3d offset() {
    return {0.0, 0.0, noise > 0.0 ? std::normal_distribution<double>(0.0, noise)(rng) : 0.0};
  }

  SceneGraph& graph;
  size_t index = 0;
  uint64_t stamp_ns = 0;
  double noise = 0.0;  // of the height [m]
  std::mt19937 rng{0};
};

void addPlace(SceneGraph& graph,
              NodeId id,
              const Eigen::Vector3d& pos,
              double distance,
              std::optional<double> floor_z = std::nullopt) {
  auto attrs = std::make_unique<PlaceNodeAttributes>(distance, 0);
  attrs->position = pos;
  if (floor_z) {
    auto& info = attrs->voxblox_mesh_connections.emplace_back();
    info.voxel_pos[0] = pos.x();
    info.voxel_pos[1] = pos.y();
    info.voxel_pos[2] = *floor_z;
  }
  graph.emplaceNode(DsgLayers::PLACES, id, std::move(attrs));
}

// two floors joined by a straight flight up to a landing and a second flight
void addStairsScene(SceneGraph& graph) {
  TrajectoryBuilder traj(graph);
  traj.walk({{0.0, 0.0, 0.0},
             {8.0, 0.0, 0.0},
             {11.0, 0.0, 1.65},
             {12.5, 0.0, 1.65},
             {15.5, 0.0, 3.3},
             {25.0, 0.0, 3.3}});
}

std::optional<NodeId> metadataId(const SceneGraph& graph, NodeId node, const char* key) {
  const auto& contents = graph.getNode(node).attributes().metadata.get();
  if (!contents.contains(key) || contents[key].is_null()) {
    return std::nullopt;
  }
  return contents[key].get<NodeId>();
}

UpdateFloorsFunctor::Config testConfig() {
  UpdateFloorsFunctor::Config config;
  config.mesh_every_n = 1;
  return config;
}

void spin(const UpdateFloorsFunctor& functor, SharedDsgInfo& dsg, size_t times = 3) {
  const auto unmerged = dsg.graph->clone();
  UpdateInfo::ConstPtr info(new UpdateInfo{});
  for (size_t i = 0; i < times; ++i) {
    functor.call(*unmerged, dsg, info);
  }
}

void finalSpin(const UpdateFloorsFunctor& functor, SharedDsgInfo& dsg) {
  auto info = std::make_shared<UpdateInfo>();
  info->final_update = true;
  functor.call(*dsg.graph->clone(), dsg, info);
}

bool hasProblem(const UpdateFloorsFunctor& functor, const std::string& kind) {
  const auto report = functor.report();
  const auto& problems = report["problems"];
  return std::any_of(problems.begin(), problems.end(), [&](const auto& problem) {
    return problem["kind"] == kind;
  });
}

// 1.2 m wide flight along x: treads and risers, or one slope without steps
void addFlight(Mesh& mesh, double x, double z, double run, double rise, size_t num_steps) {
  const auto quad = [&](double x0, double z0, double x1, double z1) {
    const size_t base = mesh.points.size();
    mesh.points.emplace_back(x0, -0.6, z0);
    mesh.points.emplace_back(x1, -0.6, z1);
    mesh.points.emplace_back(x1, 0.6, z1);
    mesh.points.emplace_back(x0, 0.6, z0);
    mesh.faces.push_back({base, base + 1, base + 2});
    mesh.faces.push_back({base, base + 2, base + 3});
  };
  if (!num_steps) {
    quad(x, z, x + run, z + rise);
  }
  for (size_t i = 0; i < num_steps; ++i) {
    const double x0 = x + run * i / num_steps;
    const double z1 = z + rise * (i + 1) / num_steps;
    quad(x0, z + rise * i / num_steps, x0, z1);
    quad(x0, z1, x + run * (i + 1) / num_steps, z1);
  }
}

SharedDsgInfo::Ptr makeDsgWithMeshPlaces() {
  return SharedDsgInfo::Ptr(new SharedDsgInfo({{{DsgLayers::AGENTS, 2},
                                                {DsgLayers::OBJECTS, 2},
                                                {DsgLayers::PLACES, 3},
                                                {DsgLayers::MESH_PLACES, {3, 1}},
                                                {DsgLayers::ROOMS, 4},
                                                {DsgLayers::CONNECTORS, {4, 1}},
                                                {DsgLayers::FLOORS, 5},
                                                {DsgLayers::BUILDINGS, 6}}}));
}

void addSurface(SceneGraph& graph, NodeId id, const Eigen::Vector3d& pos) {
  auto attrs = std::make_unique<Place2dNodeAttributes>();
  attrs->position = pos;
  graph.emplaceNode(DsgLayers::MESH_PLACES, id, std::move(attrs));
}

}  // namespace

TEST(UpdateFloorsFunctor, SingleFloor) {
  auto dsg = test::makeSharedDsg();
  TrajectoryBuilder traj(*dsg->graph);
  traj.walk({{0.0, 0.0, 0.0}, {10.0, 0.0, 0.0}, {10.0, 10.0, 0.0}, {0.0, 10.0, 0.0}});

  UpdateFloorsFunctor functor(testConfig());
  spin(functor, *dsg);

  const auto& floors = dsg->graph->getLayer(DsgLayers::FLOORS);
  ASSERT_EQ(floors.numNodes(), 1u);
  const auto& attrs = dsg->graph->getNode("F0"_id).attributes<FloorNodeAttributes>();
  EXPECT_NEAR(attrs.floor_z, 0.0, 0.05);
  EXPECT_EQ(attrs.index, 0);
  EXPECT_NEAR(attrs.trajectory_support_m, 30.0, 0.5);
  EXPECT_EQ(dsg->graph->getLayer(DsgLayers::CONNECTORS).numNodes(), 0u);
}

TEST(UpdateFloorsFunctor, FloorsNeedConfirmation) {
  auto dsg = test::makeSharedDsg();
  TrajectoryBuilder traj(*dsg->graph);
  traj.walk({{0.0, 0.0, 0.0}, {10.0, 0.0, 0.0}});

  UpdateFloorsFunctor functor(testConfig());
  spin(functor, *dsg, 2);
  EXPECT_EQ(dsg->graph->getLayer(DsgLayers::FLOORS).numNodes(), 0u);
  spin(functor, *dsg, 1);
  EXPECT_EQ(dsg->graph->getLayer(DsgLayers::FLOORS).numNodes(), 1u);
}

TEST(UpdateFloorsFunctor, StairsWithLanding) {
  auto dsg = test::makeSharedDsg();
  auto& graph = *dsg->graph;
  addStairsScene(graph);

  // places on each floor, one in the stairwell and one edge through the void
  addPlace(graph, "p0"_id, {4.0, 0.0, 1.0}, 0.9, 0.0);
  addPlace(graph, "p1"_id, {20.0, 0.0, 4.3}, 0.9, 3.3);
  addPlace(graph, "p2"_id, {10.0, 0.0, 2.2}, 0.6, 1.2);
  addPlace(graph, "p3"_id, {7.0, 0.0, 2.5}, 1.5, 0.0);
  addPlace(graph, "p4"_id, {7.5, 0.5, 4.0}, 0.6, 3.3);
  graph.insertEdge("p3"_id, "p4"_id);  // lower floor to upper floor through the air
  graph.insertEdge("p0"_id, "p3"_id);  // same floor

  UpdateFloorsFunctor functor(testConfig());
  spin(functor, *dsg);

  const auto& floors = graph.getLayer(DsgLayers::FLOORS);
  ASSERT_EQ(floors.numNodes(), 2u);
  const auto& lower = graph.getNode("F0"_id).attributes<FloorNodeAttributes>();
  const auto& upper = graph.getNode("F1"_id).attributes<FloorNodeAttributes>();
  EXPECT_NEAR(lower.floor_z, 0.0, 0.05);
  EXPECT_NEAR(upper.floor_z, 3.3, 0.05);
  EXPECT_EQ(lower.index, 0);
  EXPECT_EQ(upper.index, 1);

  const auto& connectors = graph.getLayer(DsgLayers::CONNECTORS);
  ASSERT_EQ(connectors.numNodes(), 1u);
  const auto& node = graph.getNode("X0"_id);
  const auto& connector = node.attributes<ConnectorNodeAttributes>();
  EXPECT_EQ(connector.connector_type, Type::STAIRS);
  EXPECT_EQ(connector.lower_floor, "F0"_id);
  EXPECT_EQ(connector.upper_floor, "F1"_id);
  EXPECT_NEAR(connector.rise, 3.3, 0.1);
  ASSERT_EQ(connector.landing_z.size(), 1u);
  EXPECT_NEAR(connector.landing_z[0], 1.65, 0.05);
  EXPECT_GT(connector.slope_deg, 20.0);
  EXPECT_TRUE(connector.traversed);
  EXPECT_EQ(node.parents(), (std::set<NodeId>{"F0"_id, "F1"_id}));

  EXPECT_EQ(metadataId(graph, "p0"_id, "floor_id"), "F0"_id);
  EXPECT_EQ(metadataId(graph, "p1"_id, "floor_id"), "F1"_id);
  EXPECT_EQ(metadataId(graph, "p2"_id, "connector_id"), "X0"_id);
  EXPECT_FALSE(metadataId(graph, "p0"_id, "connector_id"));
  EXPECT_TRUE(graph.hasEdge("X0"_id, "p2"_id));

  const auto& void_edge = graph.getEdge("p3"_id, "p4"_id);
  EXPECT_TRUE(isCrossFloorEdge(*void_edge.info));
  const auto& floor_edge = graph.getEdge("p0"_id, "p3"_id);
  EXPECT_FALSE(isCrossFloorEdge(*floor_edge.info));
}

TEST(UpdateFloorsFunctor, LandingsAreNotFloors) {
  // the robot wanders 6 m on the landing, but it is only half a storey up
  auto dsg = test::makeSharedDsg();
  TrajectoryBuilder traj(*dsg->graph);
  traj.walk({{0.0, 0.0, 0.0},
             {8.0, 0.0, 0.0},
             {11.0, 0.0, 1.65},
             {14.0, 0.0, 1.65},
             {14.0, 3.0, 1.65},
             {11.0, 3.0, 1.65},
             {8.0, 3.0, 3.3},
             {0.0, 3.0, 3.3}});

  UpdateFloorsFunctor functor(testConfig());
  spin(functor, *dsg);

  const auto& floors = dsg->graph->getLayer(DsgLayers::FLOORS);
  ASSERT_EQ(floors.numNodes(), 2u);
  ASSERT_EQ(dsg->graph->getLayer(DsgLayers::CONNECTORS).numNodes(), 1u);
  const auto& connector =
      dsg->graph->getNode("X0"_id).attributes<ConnectorNodeAttributes>();
  ASSERT_EQ(connector.landing_z.size(), 1u) << connector;
  EXPECT_NEAR(connector.landing_z[0], 1.65, 0.05);
}

TEST(UpdateFloorsFunctor, Ramp) {
  auto dsg = test::makeSharedDsg();
  TrajectoryBuilder traj(*dsg->graph);
  // a storey (2.5 m) climbed at 8 deg
  const double run = 2.5 / std::tan(8.0 * M_PI / 180.0);
  traj.walk({{0.0, 0.0, 0.0},
             {6.0, 0.0, 0.0},
             {6.0 + run, 0.0, 2.5},
             {12.0 + run, 0.0, 2.5}});

  UpdateFloorsFunctor functor(testConfig());
  spin(functor, *dsg);

  ASSERT_EQ(dsg->graph->getLayer(DsgLayers::FLOORS).numNodes(), 2u);
  ASSERT_EQ(dsg->graph->getLayer(DsgLayers::CONNECTORS).numNodes(), 1u);
  const auto& connector =
      dsg->graph->getNode("X0"_id).attributes<ConnectorNodeAttributes>();
  EXPECT_EQ(connector.connector_type, Type::RAMP);
  EXPECT_NEAR(connector.slope_deg, 8.0, 1.5);
  EXPECT_TRUE(connector.landing_z.empty());
}

struct ClimbCase {
  double pitch_deg;
  enum { NONE, SMOOTH, STEPPED } surface;
  Type expected;
};

TEST(UpdateFloorsFunctor, FlightTypeFromPitchAndMesh) {
  const std::vector<ClimbCase> cases{{2.0, ClimbCase::NONE, Type::UNKNOWN},
                                     {2.9, ClimbCase::NONE, Type::RAMP},
                                     {4.8, ClimbCase::NONE, Type::RAMP},
                                     {4.8, ClimbCase::SMOOTH, Type::RAMP},
                                     {7.5, ClimbCase::SMOOTH, Type::RAMP},
                                     {9.5, ClimbCase::NONE, Type::RAMP},
                                     {9.5, ClimbCase::SMOOTH, Type::RAMP},
                                     {10.0, ClimbCase::STEPPED, Type::UNKNOWN},
                                     {16.0, ClimbCase::SMOOTH, Type::UNKNOWN},
                                     {16.0, ClimbCase::NONE, Type::STAIRS},
                                     {20.0, ClimbCase::STEPPED, Type::STAIRS},
                                     {32.0, ClimbCase::STEPPED, Type::STAIRS}};
  for (const auto& test : cases) {
    SCOPED_TRACE(testing::Message() << test.pitch_deg << " deg, surface " << test.surface);
    auto dsg = test::makeSharedDsg();
    auto& graph = *dsg->graph;
    const double rise = 2.6;
    const double run = rise / std::tan(test.pitch_deg * M_PI / 180.0);
    TrajectoryBuilder traj(graph);
    traj.walk({{0.0, 0.0, 0.0},
               {6.0, 0.0, 0.0},
               {6.0 + run, 0.0, rise},
               {12.0 + run, 0.0, rise}});
    if (test.surface != ClimbCase::NONE) {
      auto mesh = std::make_shared<Mesh>(false, false, false);
      addFlight(*mesh, 6.0, 0.0, run, rise, test.surface == ClimbCase::STEPPED ? 16 : 0);
      graph.setMesh(mesh);
    }

    UpdateFloorsFunctor functor(testConfig());
    spin(functor, *dsg);

    ASSERT_EQ(graph.getLayer(DsgLayers::FLOORS).numNodes(), 2u);
    ASSERT_EQ(graph.getLayer(DsgLayers::CONNECTORS).numNodes(), 1u);
    const auto& connector = graph.getNode("X0"_id).attributes<ConnectorNodeAttributes>();
    EXPECT_EQ(connector.connector_type, test.expected) << connector;
    EXPECT_NEAR(connector.slope_deg, test.pitch_deg, 0.15 * test.pitch_deg);
    EXPECT_EQ(connector.metadata.get()["status"], "confirmed");
    if (test.expected == Type::STAIRS && test.surface == ClimbCase::STEPPED) {
      EXPECT_TRUE(connector.source_flags & ConnectorNodeAttributes::GEOMETRY);
      EXPECT_NEAR(connector.step_height, rise / 16, 0.03);
    }
  }
}

TEST(UpdateFloorsFunctor, RampWithLandings) {
  // 1:12 with a level 1.5 m landing after every 0.75 m of rise
  auto dsg = test::makeSharedDsg();
  std::vector<Eigen::Vector3d> path{{0.0, 0.0, 0.0}, {6.0, 0.0, 0.0}};
  for (int i = 0; i < 4; ++i) {
    path.push_back(path.back() + Eigen::Vector3d(9.0, 0.0, 0.75));
    path.push_back(path.back() + Eigen::Vector3d(1.5, 0.0, 0.0));
  }
  path.push_back(path.back() + Eigen::Vector3d(6.0, 0.0, 0.0));
  TrajectoryBuilder traj(*dsg->graph);
  traj.walk(path);

  UpdateFloorsFunctor functor(testConfig());
  spin(functor, *dsg);
  ASSERT_TRUE(dsg->graph->hasNode("X0"_id));
  const auto& connector =
      dsg->graph->getNode("X0"_id).attributes<ConnectorNodeAttributes>();
  EXPECT_EQ(connector.connector_type, Type::RAMP) << connector;
  EXPECT_NEAR(connector.slope_deg, 4.8, 0.3);
}

TEST(UpdateFloorsFunctor, ShortLandingsDoNotLowerTheSlope) {
  // runs shorter than the gentle window: 8 x 4.8 m at 1:12 with 1.5 m landings (3.7 deg with
  // the landings), exact and with height noise
  for (const double noise : {0.0, 0.01}) {
    auto dsg = test::makeSharedDsg();
    std::vector<Eigen::Vector3d> path{{0.0, 0.0, 0.0}, {10.0, 0.0, 0.0}};
    for (int i = 0; i < 8; ++i) {
      path.push_back(path.back() + Eigen::Vector3d(4.8, 0.0, 0.4));
      path.push_back(path.back() + Eigen::Vector3d(1.5, 0.0, 0.0));
    }
    path.push_back(path.back() + Eigen::Vector3d(10.0, 0.0, 0.0));
    TrajectoryBuilder traj(*dsg->graph);
    traj.noise = noise;
    traj.walk(path);

    UpdateFloorsFunctor functor(testConfig());
    spin(functor, *dsg);
    ASSERT_TRUE(dsg->graph->hasNode("X0"_id));
    const auto& connector =
        dsg->graph->getNode("X0"_id).attributes<ConnectorNodeAttributes>();
    EXPECT_EQ(connector.connector_type, Type::RAMP) << connector;
    EXPECT_NEAR(connector.slope_deg, 4.76, 0.4) << "noise " << noise;
  }
}

TEST(UpdateFloorsFunctor, HardestFlightDecides) {
  // stairs to a landing, then a ramp
  auto dsg = test::makeSharedDsg();
  TrajectoryBuilder traj(*dsg->graph);
  traj.walk({{0.0, 0.0, 0.0},
             {8.0, 0.0, 0.0},
             {11.0, 0.0, 1.65},
             {13.0, 0.0, 1.65},
             {25.0, 0.0, 3.3},
             {33.0, 0.0, 3.3}});

  UpdateFloorsFunctor functor(testConfig());
  spin(functor, *dsg);
  ASSERT_TRUE(dsg->graph->hasNode("X0"_id));
  const auto& connector =
      dsg->graph->getNode("X0"_id).attributes<ConnectorNodeAttributes>();
  EXPECT_EQ(connector.connector_type, Type::STAIRS) << connector;
  const auto flights = connector.metadata.get()["flights"];
  ASSERT_EQ(flights.size(), 2u) << flights;
  EXPECT_EQ(flights[0]["type"], "STAIRS");
  EXPECT_EQ(flights[1]["type"], "RAMP");
  EXPECT_NEAR(connector.slope_deg, 28.8, 3.0);
}

TEST(UpdateFloorsFunctor, LiftJoinsOnlyWhereItStops) {
  // up two storeys past a floor that is visited by the stairs
  auto dsg = test::makeSharedDsg();
  auto& graph = *dsg->graph;
  TrajectoryBuilder traj(graph);
  traj.walk({{0.0, 0.0, 0.0},
             {8.0, 0.0, 0.0},
             {14.0, 0.0, 3.3},
             {22.0, 0.0, 3.3},
             {14.0, 0.0, 3.3},
             {8.0, 0.0, 0.0},
             {0.0, 0.0, 0.0},
             {0.0, 5.0, 0.0}});
  for (double z = 0.0; z < 6.55; z += 0.3) {
    traj.add({0.0, 5.0, z});
  }
  traj.walk({{0.0, 5.0, 6.6}, {10.0, 5.0, 6.6}});

  UpdateFloorsFunctor functor(testConfig());
  spin(functor, *dsg);
  ASSERT_EQ(graph.getLayer(DsgLayers::FLOORS).numNodes(), 3u);
  ASSERT_EQ(graph.getLayer(DsgLayers::CONNECTORS).numNodes(), 2u);
  size_t num_lifts = 0;
  for (const auto& node : graph.getLayer(DsgLayers::CONNECTORS).nodes()) {
    const auto& connector = node.attributes<ConnectorNodeAttributes>();
    if (connector.connector_type != Type::ELEVATOR) {
      EXPECT_EQ(connector.connector_type, Type::STAIRS);
      continue;
    }
    ++num_lifts;
    EXPECT_NEAR(connector.rise, 6.6, 0.1);
    EXPECT_NEAR(connector.position.x(), 0.0, 0.2);
    EXPECT_NEAR(connector.position.y(), 5.0, 0.2);
    EXPECT_EQ(connector.slope_deg, 0.0);
  }
  EXPECT_EQ(num_lifts, 1u);
  EXPECT_FALSE(hasProblem(functor, "skipped_floor"));
}

TEST(UpdateFloorsFunctor, ClimbToAFloorThatWasNotFoundIsReported) {
  // the upper floor is seen too briefly to be one
  auto dsg = test::makeSharedDsg();
  TrajectoryBuilder traj(*dsg->graph);
  traj.walk({{0.0, 0.0, 0.0},
             {10.0, 0.0, 0.0},
             {16.0, 0.0, 3.3},
             {16.4, 0.0, 3.3},
             {16.0, 0.0, 3.3},
             {10.0, 0.0, 0.0},
             {0.0, 0.0, 0.0}});

  UpdateFloorsFunctor functor(testConfig());
  spin(functor, *dsg);
  EXPECT_EQ(dsg->graph->getLayer(DsgLayers::FLOORS).numNodes(), 1u);
  EXPECT_EQ(dsg->graph->getLayer(DsgLayers::CONNECTORS).numNodes(), 0u);
  EXPECT_TRUE(hasProblem(functor, "lost_climb"));
}

TEST(UpdateFloorsFunctor, ConnectorPastAFloorIsReported) {
  // the outer stairs join the first and the third floor, drawn past the second
  auto dsg = test::makeSharedDsg();
  TrajectoryBuilder traj(*dsg->graph);
  traj.walk({{0.0, 0.0, 0.0}, {8.0, 0.0, 0.0}, {14.0, 0.0, 3.3}, {24.0, 0.0, 3.3}});
  UpdateFloorsFunctor one_storey(testConfig());
  spin(one_storey, *dsg);
  EXPECT_FALSE(hasProblem(one_storey, "skipped_floor"));
  EXPECT_FALSE(hasProblem(one_storey, "lost_climb"));

  traj.walk({{14.0, 0.0, 3.3}, {8.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {-12.0, 0.0, 6.6}, {-22.0, 0.0, 6.6}});
  UpdateFloorsFunctor functor(testConfig());
  spin(functor, *dsg);
  ASSERT_EQ(dsg->graph->getLayer(DsgLayers::FLOORS).numNodes(), 3u);
  EXPECT_TRUE(hasProblem(functor, "skipped_floor"));
}

TEST(UpdateFloorsFunctor, UnseenClimbIsInferred) {
  auto dsg = test::makeSharedDsg();
  TrajectoryBuilder traj(*dsg->graph);
  traj.walk({{0.0, 0.0, 0.0}, {10.0, 0.0, 0.0}});
  traj.walk({{16.0, 0.0, 3.3}, {26.0, 0.0, 3.3}});

  UpdateFloorsFunctor functor(testConfig());
  spin(functor, *dsg);
  ASSERT_TRUE(dsg->graph->hasNode("X0"_id));
  const auto& connector =
      dsg->graph->getNode("X0"_id).attributes<ConnectorNodeAttributes>();
  EXPECT_EQ(connector.connector_type, Type::UNKNOWN);
  EXPECT_FALSE(connector.traversed);
  EXPECT_EQ(connector.metadata.get()["status"], "inferred");
  EXPECT_TRUE(hasProblem(functor, "inferred"));
}

TEST(UpdateFloorsFunctor, SparsePosesStillJoinFloors) {
  auto dsg = test::makeSharedDsg();
  TrajectoryBuilder traj(*dsg->graph);
  traj.walk({{0.0, 0.0, 0.0}, {8.0, 0.0, 0.0}, {13.7, 0.0, 3.3}, {23.0, 0.0, 3.3}}, 0.7);

  UpdateFloorsFunctor functor(testConfig());
  spin(functor, *dsg);
  ASSERT_TRUE(dsg->graph->hasNode("X0"_id));
  const auto& connector =
      dsg->graph->getNode("X0"_id).attributes<ConnectorNodeAttributes>();
  EXPECT_EQ(connector.connector_type, Type::STAIRS) << connector;
  EXPECT_EQ(connector.metadata.get()["status"], "confirmed");
}

TEST(UpdateFloorsFunctor, RunEndsJustAfterAClimb) {
  auto dsg = test::makeSharedDsg();
  TrajectoryBuilder traj(*dsg->graph);
  traj.walk({{0.0, 0.0, 0.0}, {10.0, 0.0, 0.0}, {16.0, 0.0, 3.3}, {17.8, 0.0, 3.3}});

  UpdateFloorsFunctor functor(testConfig());
  spin(functor, *dsg);
  EXPECT_EQ(dsg->graph->getLayer(DsgLayers::FLOORS).numNodes(), 1u);
  finalSpin(functor, *dsg);
  EXPECT_EQ(dsg->graph->getLayer(DsgLayers::FLOORS).numNodes(), 2u);
  ASSERT_TRUE(dsg->graph->hasNode("X0"_id));
  const auto& connector =
      dsg->graph->getNode("X0"_id).attributes<ConnectorNodeAttributes>();
  EXPECT_EQ(connector.connector_type, Type::STAIRS) << connector;
}

TEST(UpdateFloorsFunctor, RunEndsOnTheStairs) {
  auto dsg = test::makeSharedDsg();
  TrajectoryBuilder traj(*dsg->graph);
  traj.walk({{0.0, 0.0, 0.0}, {10.0, 0.0, 0.0}, {13.0, 0.0, 1.65}});

  UpdateFloorsFunctor functor(testConfig());
  spin(functor, *dsg);
  EXPECT_FALSE(hasProblem(functor, "unfinished"));
  finalSpin(functor, *dsg);
  EXPECT_EQ(dsg->graph->getLayer(DsgLayers::FLOORS).numNodes(), 1u);
  EXPECT_EQ(dsg->graph->getLayer(DsgLayers::CONNECTORS).numNodes(), 0u);
  EXPECT_TRUE(hasProblem(functor, "unfinished"));
}

TEST(UpdateFloorsFunctor, TypeNeedsAgreeingChecks) {
  // stairs typed by pitch alone; the mesh that arrives later is smooth
  auto dsg = test::makeSharedDsg();
  auto& graph = *dsg->graph;
  TrajectoryBuilder traj(graph);
  const double run = 2.6 / std::tan(16.0 * M_PI / 180.0);
  traj.walk(
      {{0.0, 0.0, 0.0}, {6.0, 0.0, 0.0}, {6.0 + run, 0.0, 2.6}, {12.0 + run, 0.0, 2.6}});
  UpdateFloorsFunctor functor(testConfig());
  spin(functor, *dsg);
  const auto type = [&]() {
    return graph.getNode("X0"_id).attributes<ConnectorNodeAttributes>().connector_type;
  };
  ASSERT_EQ(type(), Type::STAIRS);

  auto mesh = std::make_shared<Mesh>(false, false, false);
  addFlight(*mesh, 6.0, 0.0, run, 2.6, 0);
  graph.setMesh(mesh);
  spin(functor, *dsg, 2);
  EXPECT_EQ(type(), Type::STAIRS);
  spin(functor, *dsg, 1);
  EXPECT_EQ(type(), Type::UNKNOWN);
  EXPECT_TRUE(hasProblem(functor, "conflict"));
}

TEST(UpdateFloorsFunctor, SeedKeepsIds) {
  auto dsg = test::makeSharedDsg();
  auto& graph = *dsg->graph;
  addStairsScene(graph);
  auto lower = std::make_unique<FloorNodeAttributes>();
  lower->floor_z = 0.0;
  graph.emplaceNode(DsgLayers::FLOORS, "F1"_id, std::move(lower));
  auto upper = std::make_unique<FloorNodeAttributes>();
  upper->floor_z = 3.3;
  graph.emplaceNode(DsgLayers::FLOORS, "F0"_id, std::move(upper));

  UpdateFloorsFunctor functor(testConfig());
  functor.seed(graph);
  spin(functor, *dsg);
  ASSERT_EQ(graph.getLayer(DsgLayers::FLOORS).numNodes(), 2u);
  EXPECT_NEAR(graph.getNode("F1"_id).attributes<FloorNodeAttributes>().floor_z, 0.0, 0.05);
  const auto& connector = graph.getNode("X0"_id).attributes<ConnectorNodeAttributes>();
  EXPECT_EQ(connector.lower_floor, "F1"_id);
  EXPECT_EQ(connector.upper_floor, "F0"_id);
}

TEST(UpdateFloorsFunctor, IdsStableUnderNoise) {
  auto dsg = test::makeSharedDsg();
  auto& graph = *dsg->graph;
  addStairsScene(graph);

  UpdateFloorsFunctor functor(testConfig());
  spin(functor, *dsg);
  ASSERT_TRUE(graph.hasNode("F0"_id));
  ASSERT_TRUE(graph.hasNode("F1"_id));
  ASSERT_TRUE(graph.hasNode("X0"_id));

  const auto& agents = *graph.findLayer(2, 'a');
  for (size_t round = 0; round < 20; ++round) {
    size_t i = 0;
    for (const auto& node : agents.nodes()) {
      // deterministic jitter of up to 5 cm
      const double noise = 0.05 * std::sin(0.7 * (i++) + round);
      node.attributes().position.z() += noise;
    }
    spin(functor, *dsg, 1);
    i = 0;
    for (const auto& node : agents.nodes()) {
      node.attributes().position.z() -= 0.05 * std::sin(0.7 * (i++) + round);
    }

    EXPECT_EQ(graph.getLayer(DsgLayers::FLOORS).numNodes(), 2u) << "round " << round;
    EXPECT_TRUE(graph.hasNode("F0"_id));
    EXPECT_TRUE(graph.hasNode("F1"_id));
    EXPECT_TRUE(graph.hasNode("X0"_id));
  }
}

TEST(UpdateFloorsFunctor, BodyHeightIsRemoved) {
  auto dsg = test::makeSharedDsg();
  TrajectoryBuilder traj(*dsg->graph);
  traj.walk({{0.0, 0.0, 0.59}, {10.0, 0.0, 0.59}});

  auto config = testConfig();
  config.body_height = 0.59;
  UpdateFloorsFunctor functor(config);
  spin(functor, *dsg);

  ASSERT_TRUE(dsg->graph->hasNode("F0"_id));
  const auto& attrs = dsg->graph->getNode("F0"_id).attributes<FloorNodeAttributes>();
  EXPECT_NEAR(attrs.floor_z, 0.0, 0.05);
}


TEST(UpdateFloorsFunctor, SurfaceNodesNeedTheirFloorsHeight) {
  auto dsg = makeDsgWithMeshPlaces();
  auto& graph = *dsg->graph;
  addStairsScene(graph);
  addSurface(graph, "s0"_id, {4.0, 0.0, 0.02});    // floor
  addSurface(graph, "s1"_id, {4.0, 2.0, 0.75});    // table top
  addSurface(graph, "s2"_id, {11.5, 1.5, 1.65});   // landing, outside the footprint
  addSurface(graph, "s3"_id, {20.0, 0.0, 3.31});   // upper floor

  UpdateFloorsFunctor functor(testConfig());
  spin(functor, *dsg);
  ASSERT_EQ(graph.getLayer(DsgLayers::CONNECTORS).numNodes(), 1u);

  EXPECT_EQ(metadataId(graph, "s0"_id, "floor_id"), "F0"_id);
  EXPECT_FALSE(metadataId(graph, "s1"_id, "floor_id"));
  EXPECT_FALSE(metadataId(graph, "s1"_id, "connector_id"));
  EXPECT_FALSE(metadataId(graph, "s2"_id, "floor_id"));
  EXPECT_EQ(metadataId(graph, "s2"_id, "connector_id"), "X0"_id);
  EXPECT_EQ(metadataId(graph, "s3"_id, "floor_id"), "F1"_id);
}

TEST(UpdateFloorsFunctor, OriginalAssignmentTagsAnythingAboveAFloor) {
  auto dsg = makeDsgWithMeshPlaces();
  auto& graph = *dsg->graph;
  addStairsScene(graph);
  addSurface(graph, "s1"_id, {4.0, 2.0, 0.75});
  addSurface(graph, "s2"_id, {11.5, 1.5, 1.65});

  auto config = testConfig();
  config.support_based_assignment = false;
  UpdateFloorsFunctor functor(config);
  spin(functor, *dsg);

  EXPECT_EQ(metadataId(graph, "s1"_id, "floor_id"), "F0"_id);
  EXPECT_EQ(metadataId(graph, "s2"_id, "floor_id"), "F0"_id);
  EXPECT_FALSE(metadataId(graph, "s2"_id, "connector_id"));
}

TEST(UpdateFloorsFunctor, PlacesStayBelowTheNextSlabAndOffTheVoid) {
  auto dsg = test::makeSharedDsg();
  auto& graph = *dsg->graph;
  addStairsScene(graph);
  addPlace(graph, "p0"_id, {4.0, 0.0, 1.3}, 1.3, 0.0);   // room on the lower floor
  addPlace(graph, "p1"_id, {20.0, 0.0, 3.1}, 2.0, 0.0);  // through a missed slab
  // at the upper floor's height above the lower flight: the stairwell opening
  addPlace(graph, "p2"_id, {9.0, 0.0, 4.0}, 0.6);        // nothing at the floor beneath
  addPlace(graph, "p3"_id, {9.0, 0.3, 4.0}, 0.6, 3.3);   // the upper floor beneath

  UpdateFloorsFunctor functor(testConfig());
  spin(functor, *dsg);
  ASSERT_EQ(graph.getLayer(DsgLayers::FLOORS).numNodes(), 2u);

  EXPECT_EQ(metadataId(graph, "p0"_id, "floor_id"), "F0"_id);
  EXPECT_FALSE(metadataId(graph, "p1"_id, "floor_id"));
  EXPECT_FALSE(metadataId(graph, "p2"_id, "floor_id"));
  EXPECT_FALSE(metadataId(graph, "p2"_id, "connector_id"));
  EXPECT_EQ(metadataId(graph, "p3"_id, "floor_id"), "F1"_id);
}

}  // namespace hydra
