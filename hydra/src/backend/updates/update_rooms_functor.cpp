/* -----------------------------------------------------------------------------
 * Copyright 2022 Massachusetts Institute of Technology.
 * All Rights Reserved
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *  1. Redistributions of source code must retain the above copyright notice,
 *     this list of conditions and the following disclaimer.
 *
 *  2. Redistributions in binary form must reproduce the above copyright notice,
 *     this list of conditions and the following disclaimer in the documentation
 *     and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 * Research was sponsored by the United States Air Force Research Laboratory and
 * the United States Air Force Artificial Intelligence Accelerator and was
 * accomplished under Cooperative Agreement Number FA8750-19-2-1000. The views
 * and conclusions contained in this document are those of the authors and should
 * not be interpreted as representing the official policies, either expressed or
 * implied, of the United States Air Force or the U.S. Government. The U.S.
 * Government is authorized to reproduce and distribute reprints for Government
 * purposes notwithstanding any copyright notation herein.
 * -------------------------------------------------------------------------- */
#include "hydra/backend/updates/update_rooms_functor.h"

#include <config_utilities/config.h>
#include <config_utilities/validation.h>
#include <glog/logging.h>
#include <nlohmann/json.hpp>
#include <spark_dsg/node_symbol.h>

#include "hydra/backend/updates/update_floors_functor.h"
#include "hydra/utils/timing_utilities.h"

using namespace spark_dsg;

namespace hydra {
namespace {

static const auto reg =
    config::RegistrationWithConfig<UpdateFunctor,
                                   UpdateRoomsFunctor,
                                   UpdateRoomsFunctor::Config>("UpdateRoomsFunctor");

}

using timing::ScopedTimer;

void declare_config(UpdateRoomsFunctor::Config& config) {
  using namespace config;
  name("UpdateRoomsFunctor::Config");
  field(config.room_finder, "room_finder");
  field(config.places_layer, "places_layer");
  field(config.split_by_floor, "split_by_floor");
  field(config.sinks, "sinks");
}

UpdateRoomsFunctor::UpdateRoomsFunctor(const Config& config)
    : config(config::checkValid(config)),
      room_finder(new RoomFinder(config.room_finder)),
      sinks_(Sink::instantiate(config.sinks)) {}

void UpdateRoomsFunctor::rewriteRooms(const SceneGraphLayer* new_rooms,
                                      SceneGraph& graph) const {
  std::vector<NodeId> to_remove;
  const auto& prev_rooms = graph.getLayer(DsgLayers::ROOMS);
  for (const auto& node : prev_rooms.nodes()) {
    to_remove.push_back(node.id);
  }

  for (const auto node_id : to_remove) {
    graph.removeNode(node_id);
  }

  if (!new_rooms) {
    return;
  }

  for (const auto& node : new_rooms->nodes()) {
    graph.emplaceNode(DsgLayers::ROOMS, node.id, node.attributes().clone());
  }

  for (const auto& edge : new_rooms->edges()) {
    graph.insertEdge(edge.source, edge.target, edge.info->clone());
  }
}

void UpdateRoomsFunctor::call(const SceneGraph&,
                              SharedDsgInfo& dsg,
                              const UpdateInfo::ConstPtr& info) const {
  if (!room_finder) {
    return;
  }

  const auto places_layer = dsg.graph->findLayer(config.places_layer);
  if (!places_layer) {
    return;
  }

  ScopedTimer timer("backend/room_detection", info->timestamp_ns, true, 1, false);

  // TODO(nathan) pass in timestamp?
  SceneGraphLayer::Ptr split;
  if (config.split_by_floor) {
    const auto floors = dsg.graph->findLayer(DsgLayers::FLOORS);
    split = splitByFloor(*places_layer, floors && floors->numNodes() > 0);
  }

  auto rooms = room_finder->findRooms(split ? *split : *places_layer);
  rewriteRooms(rooms.get(), *dsg.graph);
  room_finder->addRoomPlaceEdges(*dsg.graph, config.places_layer);
  if (config.split_by_floor) {
    tagRoomFloors(*dsg.graph);
  }
  Sink::callAll(sinks_, info->timestamp_ns, *room_finder);
  return;
}

SceneGraphLayer::Ptr UpdateRoomsFunctor::splitByFloor(const SceneGraphLayer& places,
                                                       bool require_floor) const {
  // rooms are made of floor places: not connector places and, once floors exist, not
  // places the floors functor left without a floor (over a stairwell, through a slab)
  auto split = places.clone([require_floor](const SceneGraphNode& node) {
    const auto& attrs = node.attributes();
    return !getFloorTag(attrs, "connector_id") &&
           (!require_floor || getFloorTag(attrs, "floor_id"));
  });

  std::vector<std::pair<NodeId, NodeId>> to_remove;
  for (const auto& edge : split->edges()) {
    const auto source = getFloorTag(split->getNode(edge.source).attributes(), "floor_id");
    const auto target = getFloorTag(split->getNode(edge.target).attributes(), "floor_id");
    if (isCrossFloorEdge(*edge.info) || (source && target && *source != *target)) {
      to_remove.emplace_back(edge.source, edge.target);
    }
  }

  for (const auto& [source, target] : to_remove) {
    split->removeEdge(source, target);
  }

  return split;
}

void UpdateRoomsFunctor::tagRoomFloors(SceneGraph& graph) const {
  for (const auto& room : graph.getLayer(DsgLayers::ROOMS).nodes()) {
    std::map<NodeId, size_t> votes;
    for (const auto child : room.children()) {
      const auto floor = getFloorTag(graph.getNode(child).attributes(), "floor_id");
      if (floor) {
        ++votes[*floor];
      }
    }

    const auto best = std::max_element(votes.begin(), votes.end(), [](const auto& a, const auto& b) {
      return a.second < b.second;
    });
    room.attributes().metadata.add(nlohmann::json{
        {"floor_id", best == votes.end() ? nlohmann::json(nullptr) : nlohmann::json(best->first)}});
  }
}

}  // namespace hydra
