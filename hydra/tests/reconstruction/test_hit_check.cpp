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
#include <config_utilities/validation.h>
#include <gtest/gtest.h>
#include <hydra/input/camera.h>
#include <hydra/input/input_data.h>
#include <hydra/input/sensor_extrinsics.h>
#include <hydra/reconstruction/mesh_integrator.h>
#include <hydra/reconstruction/projective_integrator.h>
#include <hydra/reconstruction/volumetric_map.h>

#include <functional>

namespace hydra {
namespace {

// distance along the optical axis to what the ray sees (x right, y down, z forward),
// 0 when it sees nothing
using Scene = std::function<float(const Eigen::Vector3f& origin, const Eigen::Vector3f& ray)>;

std::shared_ptr<Camera> makeCamera() {
  Camera::Config config;
  config.min_range = 0.2;
  config.max_range = 10.0;
  config.width = 320;
  config.height = 240;
  config.cx = 160.0f;
  config.cy = 120.0f;
  config.fx = 190.0f;
  config.fy = 190.0f;
  config.extrinsics = ParamSensorExtrinsics::Config();
  return std::make_shared<Camera>(config, "camera");
}

VolumetricMap::Config mapConfig(size_t min_hits, float truncation_distance = 0.8f) {
  VolumetricMap::Config config;
  config.voxel_size = 0.1f;
  config.truncation_distance = truncation_distance;
  config.min_hits = min_hits;
  return config;
}

void fuse(VolumetricMap& map, const Scene& scene, const Eigen::Vector3f& origin) {
  static const auto camera = makeCamera();
  ProjectiveIntegrator::Config config;
  config.num_threads = 2;
  const ProjectiveIntegrator integrator(config);
  InputData data(camera);
  data.timestamp_ns = 0;
  data.world_T_body = Eigen::Isometry3d::Identity();
  data.world_T_body.translation() = origin.cast<double>();
  data.depth_image = cv::Mat(240, 320, CV_32FC1);
  data.color_image = cv::Mat(240, 320, CV_8UC3, cv::Scalar(10, 20, 30));
  for (int r = 0; r < 240; ++r) {
    for (int c = 0; c < 320; ++c) {
      const Eigen::Vector3f ray((c - 160.0f) / 190.0f, (r - 120.0f) / 190.0f, 1.0f);
      data.depth_image.at<float>(r, c) = scene(origin, ray);
    }
  }

  ASSERT_TRUE(data.finalize(false, false));
  integrator.updateMap(data, map);
}

using Region = std::function<bool(const Eigen::Vector3f&)>;

size_t countFaces(VolumetricMap& map, const Region& region) {
  MeshIntegrator::Config config;
  config.integrator_threads = 2;
  const MeshIntegrator integrator(config);
  integrator.generateMesh(map, false, false);
  size_t count = 0;
  for (const auto& block : map.getMeshLayer()) {
    EXPECT_EQ(block.faces.size(), block.face_voxels.size());
    for (const auto& face : block.faces) {
      count += region(block.pos(face[0]));
    }
  }
  return count;
}

// a plane z = 0.02 over two blocks along x
void fillPlane(VolumetricMap& map) {
  for (int x = 0; x < 2; ++x) {
    for (int z = -1; z < 1; ++z) {
      const BlockIndex index(x, 0, z);
      map.allocateBlock(index);
      auto& block = map.getTsdfLayer().getBlock(index);
      for (size_t i = 0; i < block.numVoxels(); ++i) {
        auto& voxel = block.getVoxel(i);
        voxel.distance = block.getVoxelPosition(i).z() - 0.02f;
        voxel.weight = 1.0f;
      }
    }
  }
}

void setCounts(VolumetricMap& map, uint16_t hits, uint16_t passes, const Region& region) {
  for (auto& block : map.getTsdfLayer()) {
    for (size_t i = 0; i < block.numVoxels(); ++i) {
      if (region(block.getVoxelPosition(i))) {
        block.getVoxel(i).hits = hits;
        block.getVoxel(i).passes = passes;
      }
    }
  }
}

const Region kEverywhere = [](const auto&) { return true; };

float wallDepth(const Eigen::Vector3f& origin, const Eigen::Vector3f&) {
  return 3.02f - origin.z();
}

}  // namespace

TEST(HitCheck, OffByDefault) {
  VolumetricMap map{VolumetricMap::Config()};
  EXPECT_EQ(map.config.min_hits, 0u);
  fuse(map, wallDepth, Eigen::Vector3f::Zero());
  for (const auto& block : map.getTsdfLayer()) {
    for (const auto& voxel : block) {
      ASSERT_EQ(voxel.hits, 0u);
      ASSERT_EQ(voxel.passes, 0u);
      ASSERT_TRUE(map.config.isMeasured(voxel));
    }
  }
  EXPECT_GT(countFaces(map, kEverywhere), 0u);
}

TEST(HitCheck, CountsOncePerFrame) {
  VolumetricMap map(mapConfig(3));
  for (int i = 0; i < 4; ++i) {
    fuse(map, wallDepth, Eigen::Vector3f::Zero());
  }

  auto& tsdf = map.getTsdfLayer();
  const auto on_wall = tsdf.getVoxelPtr(Eigen::Vector3f(0.05f, 0.05f, 3.05f));
  const auto before_wall = tsdf.getVoxelPtr(Eigen::Vector3f(0.05f, 0.05f, 2.55f));
  ASSERT_TRUE(on_wall && before_wall);
  EXPECT_EQ(on_wall->hits, 4u);
  EXPECT_EQ(on_wall->passes, 0u);
  EXPECT_EQ(before_wall->hits, 0u);
  EXPECT_EQ(before_wall->passes, 4u);
}

TEST(HitCheck, MeasuredWallStays) {
  VolumetricMap checked(mapConfig(3));
  VolumetricMap unchecked(mapConfig(0));
  for (int i = 0; i < 5; ++i) {
    fuse(checked, wallDepth, Eigen::Vector3f::Zero());
    fuse(unchecked, wallDepth, Eigen::Vector3f::Zero());
  }

  // away from the border of the image
  const Region inside = [](const auto& p) { return p.head(2).cwiseAbs().maxCoeff() < 1.5f; };
  const auto expected = countFaces(unchecked, inside);
  EXPECT_GT(expected, 1000u);
  EXPECT_EQ(countFaces(checked, inside), expected);
}

TEST(HitCheck, DistantFloorStays) {
  // camera 0.6 m above the floor, driving 4 m forward: rays meet the floor at 4 to 11 deg
  const Scene floor = [](const Eigen::Vector3f& origin, const Eigen::Vector3f& ray) {
    return ray.y() > 1.0e-3f ? (0.62f - origin.y()) / ray.y() : 0.0f;
  };
  VolumetricMap checked(mapConfig(3));
  VolumetricMap unchecked(mapConfig(0));
  for (int i = 0; i < 40; ++i) {
    const Eigen::Vector3f origin(0.0f, 0.0f, 0.1f * i);
    fuse(checked, floor, origin);
    fuse(unchecked, floor, origin);
  }

  const Region ahead = [](const auto& p) {
    return std::abs(p.x()) < 1.5f && p.z() > 7.0f && p.z() < 12.0f;
  };
  const auto expected = countFaces(unchecked, ahead);
  EXPECT_GT(expected, 1000u);
  EXPECT_GT(countFaces(checked, ahead), 0.95 * expected);
}

TEST(HitCheck, UnmeasuredSurfaceGoes) {
  VolumetricMap map(mapConfig(3));
  fillPlane(map);
  EXPECT_EQ(countFaces(map, kEverywhere), 0u);

  VolumetricMap unchecked(mapConfig(0));
  fillPlane(unchecked);
  EXPECT_GT(countFaces(unchecked, kEverywhere), 0u);
}

TEST(HitCheck, OneMeasuredSideIsEnough) {
  VolumetricMap unchecked(mapConfig(0));
  fillPlane(unchecked);
  const auto expected = countFaces(unchecked, kEverywhere);

  for (const float side : {-1.0f, 1.0f}) {
    VolumetricMap map(mapConfig(3));
    fillPlane(map);
    setCounts(map, 3, 0, [side](const auto& p) { return side * p.z() > 0.0f; });
    EXPECT_EQ(countFaces(map, kEverywhere), expected);
  }
}

TEST(HitCheck, SurfaceSeenPastTooOftenGoes) {
  VolumetricMap map(mapConfig(3));
  fillPlane(map);
  setCounts(map, 10, 100, kEverywhere);
  EXPECT_GT(countFaces(map, kEverywhere), 0u);
  setCounts(map, 10, 101, kEverywhere);
  EXPECT_EQ(countFaces(map, kEverywhere), 0u);
}

TEST(HitCheck, BlockBordersUseTheNeighbor) {
  // only the second block along x is measured: the cells between both blocks have one
  // measured and one unmeasured crossing, so the mesh starts at the second block
  VolumetricMap map(mapConfig(3));
  fillPlane(map);
  const float border = map.blockSize();
  setCounts(map, 3, 0, [border](const auto& p) { return p.x() > border; });
  EXPECT_GT(countFaces(map, kEverywhere), 0u);
  EXPECT_EQ(countFaces(map, [border](const auto& p) { return p.x() < border; }), 0u);
}

TEST(HitCheck, InvalidConfigIsRefused) {
  EXPECT_TRUE(config::isValid(mapConfig(3)));
  EXPECT_FALSE(config::isValid(mapConfig(3, 0.1f)));
  EXPECT_TRUE(config::isValid(mapConfig(0, 0.1f)));
}

}  // namespace hydra
