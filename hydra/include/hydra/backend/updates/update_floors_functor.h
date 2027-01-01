#pragma once
#include <spark_dsg/node_attributes.h>

#include <Eigen/Dense>
#include <map>
#include <nlohmann/json.hpp>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "hydra/backend/update_functions.h"

namespace hydra {

/**
 * @brief Segments the scene graph into floors and finds the connectors (stairs, ramps)
 * between them.
 *
 * Floors are height plateaus of walkable support, taken from the robot trajectory and
 * from the floor beneath each place. Two floors visited one after the other are always
 * joined by a connector. Its type comes from its flights (the climbs between landings):
 * the pitch of the walked path, checked against the roughness of the mesh beneath it. A
 * climb nobody saw (a gap in the poses) gives an "inferred" connector of unknown type.
 * What was dropped or could not be decided is logged once and saved in
 * floors_report.json. Every spin,
 * places are tagged with their floor or connector (node metadata `floor_id` /
 * `connector_id`) and place edges joining two floors outside a connector are tagged
 * `cross_floor`, because the backend merge rewrites both on every update.
 */
struct UpdateFloorsFunctor : public UpdateFunctor {
  using Polygon = std::vector<Eigen::Vector2d>;

  struct Config {
    //! Layer of free-space places (used for support heights and connector width)
    std::string places_layer = spark_dsg::DsgLayers::PLACES;
    //! Layers whose nodes are assigned to floors, with the height of the node above
    //! the walkable surface (e.g. body height for traversability on a legged robot)
    std::map<std::string, double> assigned_layers{
        {spark_dsg::DsgLayers::PLACES, 0.0},
        {spark_dsg::DsgLayers::MESH_PLACES, 0.0},
        {spark_dsg::DsgLayers::TRAVERSABILITY, 0.0}};
    //! Height of the robot frame above the ground it stands on [m]
    double body_height = 0.0;

    //! Horizontal window for the trajectory slope fit [m]
    double slope_window_m = 1.2;
    //! A trajectory sample is flat below these slope and pitch angles [deg]
    double flat_slope_deg = 6.0;
    double flat_pitch_deg = 8.0;
    //! A trajectory sample is on a transition above these angles [deg]
    double transition_slope_deg = 8.0;
    double transition_pitch_deg = 10.0;
    //! Minimum height change for a transition between levels [m]
    double min_transition_rise_m = 0.4;

    //! Bin size and smoothing of the support-height histogram [m]
    double histogram_resolution_m = 0.05;
    double histogram_sigma_m = 0.06;
    //! Minimum height between two levels [m]
    double min_level_separation_m = 0.8;
    //! Minimum histogram weight of a level (1 = 1 m of flat trajectory)
    double min_peak_weight = 1.0;
    //! Histogram weight of one place supported by the surface below it (0 = off; GVD
    //! places over furniture make spurious peaks)
    double place_weight = 0.0;
    //! Samples within this height of a level belong to it [m]
    double level_tolerance_m = 0.3;
    //! Levels closer than this are merged [m]
    double level_merge_distance_m = 0.25;
    //! A level can become a floor with this much floor-labelled mesh [m^2]...
    double min_floor_area_m2 = 12.0;
    //! ...or this much flat trajectory outside every connector [m]
    double min_exit_path_m = 3.0;
    //! Floors are at least one storey apart; levels in between are landings [m]
    double min_storey_height_m = 2.2;
    //! A confirmed floor only gives way to a level with this many times its support
    double demote_ratio = 3.0;
    //! Spins a level must meet the floor criteria before it is confirmed
    size_t confirm_spins = 3;
    //! Spins an unconfirmed level survives without support
    size_t max_missed_spins = 50;
    //! Tolerance below a floor when assigning nodes to it [m]
    double assignment_tolerance_m = 0.2;
    //! Assign floors by measured support: a surface node (mesh places, traversability)
    //! belongs to a floor only within assignment_tolerance_m of its height; a free-space
    //! place only if it lies below the next floor's slab and, inside a connector's
    //! footprint, only with an obstacle point at the floor's height beneath it (else it
    //! hangs over the stairwell). false: the original rule (any node above a floor
    //! belongs to it: table tops, landings, places through a missed slab)
    bool support_based_assignment = true;
    //! Surface nodes strictly between a connector's floors and this close to its
    //! footprint are on the connector (landings, first and last steps) [m]
    double landing_distance_m = 1.5;
    //! A free-space place belongs to a floor only below the next floor minus this [m]
    double slab_margin_m = 0.3;
    //! A free-space place over a connector's footprint needs a walkable surface node at
    //! its floor's height within this radius (or, without surface layers, an obstacle
    //! point at that height beneath it); else it hangs over the stairwell [m]
    double void_search_radius_m = 0.75;

    //! Buffer around the trajectory hull for connector footprints [m]
    double connector_buffer_m = 0.6;
    //! Two traversals of the same floor pair closer than this are one connector [m]
    double connector_match_distance_m = 3.0;
    //! Nodes inside a connector must be at least this far from its floors [m]
    double connector_support_margin_m = 0.2;

    //! Lift: a rise of at least this much, within this horizontal extent, with a level body
    double min_lift_rise_m = 2.0;
    double max_lift_extent_m = 1.0;
    double max_lift_pitch_deg = 5.0;
    //! A step between two poses longer than this that changes height was not observed [m]
    double max_pose_gap_m = 2.0;

    //! Flights: parts of the climb at least this steep [deg] and this high [m]...
    double min_flight_slope_deg = 2.0;
    double min_flight_rise_m = 0.3;
    //! ...and at least this share of the steep part of their run (landings are not)
    double flight_slope_ratio = 0.6;
    //! Slope window of climbs gentler than transition_slope_deg [m]
    double gentle_window_m = 6.0;
    //! Stairs at or above this pitch, ramps below it and at or above the minimum [deg]
    double min_stairs_pitch_deg = 12.5;
    double min_ramp_pitch_deg = 2.8;
    //! Mesh roughness (RMS height about the flight's line) that means steps [m], tested on
    //! flights at least this steep [deg]
    double min_stairs_roughness_m = 0.012;
    double min_roughness_pitch_deg = 8.0;
    //! Mesh used for the roughness: distance from the path and from its height [m], and the
    //! share of the corridor that needs mesh
    double corridor_half_width_m = 0.4;
    double corridor_height_m = 0.3;
    double min_corridor_coverage = 0.5;
    //! Share of the residual a regular step has to explain to report a step height
    double min_riser_fit = 0.1;
    //! A riser is reported if its period explains this share, or two flights agree
    double min_lone_riser_fit = 0.5;
    //! Two flights agree if their risers differ by at most this share
    double riser_agreement = 0.25;
    //! Mesh checks that must agree before a connector changes type
    size_t type_change_checks = 3;
    //! Last update: a floor reached at the very end (or left at the very start) needs this
    //! much level path [m]
    double min_end_path_m = 1.0;

    //! Mesh labels of stairs, given directly or by name in the active labelspace (their
    //! share is reported, but does not decide the type: the labels also mark ramps)
    std::vector<uint32_t> stairs_labels;
    std::vector<std::string> stairs_label_names{"stairs", "stairs_or_slope"};
    //! Mesh labels of floor, given directly or by name in the active labelspace
    std::vector<uint32_t> floor_labels;
    std::vector<std::string> floor_label_names{"floor"};
    //! Recompute mesh evidence every N spins (0 to disable)
    size_t mesh_every_n = 10;
    //! Mesh faces whose normal has a larger z component face up
    double walkable_normal_z = 0.5;
  } const config;

  //! Trajectory sample (robot pose reduced to the ground beneath it)
  struct Sample {
    enum class Kind { FLAT, TRANSITION, UNKNOWN };
    spark_dsg::NodeId id;
    uint64_t stamp_ns;
    Eigen::Vector3d ground;  //!< position of the ground beneath the robot
    double s = 0.0;          //!< horizontal arc length
    double ds = 0.0;         //!< horizontal path length represented by the sample
    double slope = 0.0;      //!< dz/ds (NaN if the robot barely moved)
    double pitch = 0.0;      //!< body pitch [rad]
    Kind kind = Kind::UNKNOWN;
    int level = -1;          //!< index into levels_ (or -1)
    bool lift_step = false;  //!< the step from the previous sample is part of a lift ride
  };

  //! Height plateau that may be a floor or a landing
  struct Level {
    double z = 0.0;
    double weight = 0.0;
    bool confirmed = false;
    size_t streak = 0;
    size_t missed = 0;
    uint64_t first_seen_ns = 0;
    std::optional<spark_dsg::NodeId> node_id;  //!< set once confirmed
    // statistics of the current spin
    double area_m2 = 0.0;
    double path_m = 0.0;
    double exit_path_m = 0.0;
    double mesh_area_m2 = 0.0;  //!< floor-labelled mesh at this height (throttled)
    bool at_end = false;        //!< reached at the very start or end of the run
    size_t num_places = 0;
    Polygon footprint;
  };

  //! Part of a connector's walked path between landings, lower end first. A climb found
  //! with the gentle window keeps landings shorter than that window
  struct Flight {
    using Type = spark_dsg::ConnectorNodeAttributes::Type;
    std::vector<Eigen::Vector3d> path;
    double pitch_deg = 0.0;  //!< median slope of the path, landings left out
    double length_m = 0.0;   //!< horizontal
    double coverage = 0.0;   //!< share of the corridor with mesh
    std::optional<double> roughness_m;  //!< only with enough mesh
    double riser_m = 0.0;               //!< step height (0: none found)
    double riser_fit = 0.0;             //!< share of the roughness the steps explain
    double stairs_label_share = 0.0;
    Type type = Type::UNKNOWN;
    double confidence = 0.0;
    bool conflict = false;  //!< path and mesh disagree
  };

  //! Connector between two confirmed floors
  struct Connector {
    spark_dsg::NodeId node_id = 0;
    int lower = -1;
    int upper = -1;
    bool lift = false;
    bool inferred = false;        //!< the climb itself was not observed
    double mean_slope_deg = 0.0;  //!< landings included
    std::vector<Flight> flights;
    spark_dsg::ConnectorNodeAttributes attrs;
    Polygon footprint;
    //! type waiting for enough agreeing checks, and how many agreed so far
    spark_dsg::ConnectorNodeAttributes::Type pending =
        spark_dsg::ConnectorNodeAttributes::Type::UNKNOWN;
    size_t num_pending = 0;
  };

  explicit UpdateFloorsFunctor(const Config& config);

  void call(const spark_dsg::SceneGraph& unmerged,
            SharedDsgInfo& dsg,
            const UpdateInfo::ConstPtr& info) const override;

  bool runsOnShutdown() const override { return true; }

  //! Write the floors, connectors and everything that needs attention to
  //! floors_report.json
  void save(const std::filesystem::path& output) const override;

  //! Continue from the floors and connectors of a saved graph, keeping their ids
  void seed(const spark_dsg::SceneGraph& graph) const;

  //! Floors, connectors, current problems and past changes
  nlohmann::json report() const;

  const std::vector<Level>& levels() const { return levels_; }
  const std::vector<Connector>& connectors() const { return connectors_; }

 protected:
  std::vector<Sample> extractTrajectory(const spark_dsg::SceneGraph& graph) const;
  void findLiftRides(std::vector<Sample>& samples) const;
  void classifySamples(std::vector<Sample>& samples) const;
  std::map<spark_dsg::NodeId, double> estimatePlaceSupport(
      const spark_dsg::SceneGraph& graph) const;
  void addEndLevels(const std::vector<Sample>& samples, uint64_t timestamp_ns) const;
  void updateLevels(std::vector<Sample>& samples,
                    const std::map<spark_dsg::NodeId, double>& place_support,
                    const spark_dsg::SceneGraph& graph,
                    uint64_t timestamp_ns,
                    bool final_update) const;
  std::vector<Polygon> transitionFootprints(const std::vector<Sample>& samples) const;
  void updateConnectors(const std::vector<Sample>& samples,
                        const spark_dsg::SceneGraph& graph,
                        bool final_update) const;
  std::vector<Flight> findFlights(const std::vector<Eigen::Vector3d>& path) const;

  //! Whether a height lies part way up one of the connector's flights
  bool isOnFlight(const Connector& connector, double z) const;
  void addMeshEvidence(const spark_dsg::Mesh& mesh, std::vector<Flight>& flights) const;
  void classifyFlight(Flight& flight) const;
  void classifyConnector(Connector& connector,
                         const Connector* previous,
                         bool checked,
                         bool final_update) const;
  //! Report a climb from a floor that came back without reaching another one
  void checkLostClimb(const std::vector<Sample>& samples,
                      int level,
                      size_t first,
                      size_t last) const;
  void updateProblems() const;
  void addProblem(const std::string& kind,
                  const std::string& subject,
                  const std::string& message) const;
  void updateMeshFloorArea(const spark_dsg::Mesh& mesh) const;
  void selectFloors() const;
  void writeGraph(spark_dsg::SceneGraph& graph,
                  const std::map<spark_dsg::NodeId, double>& place_support) const;

  std::set<uint32_t> stairs_labels_;
  std::set<uint32_t> floor_labels_;
  mutable size_t num_spins_ = 0;
  mutable size_t next_floor_index_ = 0;
  mutable size_t next_connector_index_ = 0;
  mutable std::vector<Level> levels_;
  mutable std::vector<Connector> connectors_;
  mutable std::vector<Sample> samples_;
  //! what needs attention now, what changed over the run, and what was logged already
  mutable nlohmann::json problems_ = nlohmann::json::array();
  mutable nlohmann::json changes_ = nlohmann::json::array();
  mutable std::set<std::string> logged_;
};

void declare_config(UpdateFloorsFunctor::Config& config);

/**
 * @brief Read a floor tag written by UpdateFloorsFunctor ("floor_id" or "connector_id")
 */
std::optional<spark_dsg::NodeId> getFloorTag(const spark_dsg::NodeAttributes& attrs,
                                             const std::string& key);

//! Whether UpdateFloorsFunctor tagged the edge as joining two floors outside a connector
bool isCrossFloorEdge(const spark_dsg::EdgeAttributes& attrs);

}  // namespace hydra
