// Batch GP-D queries for a fixed optical center. Each input row is
// x y z yaw pitch (meters, radians). The output gradient is angular only.
#include <iomanip>
#include <iostream>
#include "act_map/information_potential.h"

int main(int argc, char** argv) {
  if (argc != 3) return 2;
  google::InitGoogleLogging(argv[0]);
  using namespace act_map;
  GPInfoVoxel::setVisApproxFromFolderGP(argv[1]);
  ActMapOptions opts;
  opts.vis_options_.emplace_back();
  opts.pos_factor_layer_options_.vox_size = 1.;
  opts.pos_factor_layer_options_.vox_per_side = 3;
  ActMap<GPInfoVoxel> field(opts);
  field.loadLayers("", argv[2]);
  CHECK_GT(field.kerLayerCRef().getNumberOfAllocatedBlocks(), 0u);
  kInfoMetricUseLogDet = true;
  const auto metric = InfoMetricType::kDet;
  InfoPotentialOptions settings;
  settings.min_depth_m_ = 0.3;
  settings.max_depth_m_ = 1.;
  settings.n_random_landmarks_ = 200;
  InformationPotential<GPInfoVoxel> potential(settings);
  std::cout << std::setprecision(17) << potential.getMetricThreshApproxVis(metric) << std::endl;
  std::cin.tie(nullptr);
  int count;
  while (std::cin >> count) {
    for (int i = 0; i < count; ++i) {
      Eigen::Vector3d center, gradient;
      double yaw, pitch;
      if (!(std::cin >> center.x() >> center.y() >> center.z() >> yaw >> pitch)) return 2;
      Eigen::Matrix3d R;
      R.col(0) << sin(yaw), -cos(yaw), 0.;
      R.col(2) << cos(yaw)*cos(pitch), sin(yaw)*cos(pitch), sin(pitch);
      R.col(1) = R.col(2).cross(R.col(0));
      const rpg::Pose camera(rpg::Rotation(R), center);
      double info, derivative;
      if (!field.getInfoMetricAt(camera, metric, &info, nullptr, &gradient)) {
        std::cout << "0 0 0 0\n";
        continue;
      }
      const double cost = potential.evalApproxVis(info, metric, &derivative);
      // The field reports infinitesimal rotations in world coordinates.
      std::cout << "1 " << cost << ' ' << derivative * gradient.z() << ' '
                << derivative * gradient.dot(R.col(0)) << '\n';
    }
    std::cout.flush();
  }
}
