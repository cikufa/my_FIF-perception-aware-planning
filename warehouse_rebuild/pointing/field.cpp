// Batch native FIF queries for a fixed optical center. Each input row is
// x y z yaw pitch (meters, radians). The output gradient is angular only.
#include <iomanip>
#include <iostream>
#include "act_map/information_potential.h"

using namespace act_map;

template <typename Voxel>
int serve(const std::string& layer, InfoMetricType metric, const std::string& data = "") {
  const bool pc = !data.empty();
  ActMapOptions opts;
  opts.vis_options_.emplace_back();
  opts.pos_factor_layer_options_.vox_size = 1.;
  opts.pos_factor_layer_options_.vox_per_side = 3;
  if (pc) {
    // Match act_map_warehouse.yaml and the GPInfo warehouse launch.
    opts.occ_layer_options_.vox_size = 0.01;
    opts.occ_layer_options_.vox_per_side = 16;
    opts.pos_fac_integrator_options_.occ_thresh_ = 0.6f;
    auto& vis = opts.vis_checker_options_;
    vis.min_dist = 0.1;
    vis.max_dist = 30.;
    vis.use_view_filtering = true;
    vis.min_view_angle_cos = std::cos(M_PI / 3.);
    vis.use_depth_layer_ = true;
    vis.dm_options_.depth_layer_opts_ = opts.pos_factor_layer_options_;
    vis.dm_options_.depth_voxel_step_deg_ = 2.;
    vis.depth_layer_proto_fn_ = data + "/warehouse_depth_and_landmarks/depthmap.proto";
    vis.use_camera_ = true;
    vis.cam_dir_ = data + "/warehouse_cam";
  }
  ActMap<Voxel> field(opts);
  if (pc) {
    field.loadLayers(layer, "");
    field.prepareInfoFromPointCloud();
  } else {
    field.loadLayers("", layer);
    CHECK_GT(field.kerLayerCRef().getNumberOfAllocatedBlocks(), 0u);
  }
  InfoPotentialOptions settings;
  settings.min_depth_m_ = 0.3;
  settings.max_depth_m_ = 1.;
  settings.n_random_landmarks_ = 200;
  InformationPotential<Voxel> potential(settings, opts.vis_options_.front());
  std::cout << std::setprecision(17) << (pc ? potential.getMetricThresh(metric)
                                               : potential.getMetricThreshApproxVis(metric)) << std::endl;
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
      const bool ok = pc ? field.getInfoMetricFromPC(camera, metric, &info, nullptr, &gradient)
                         : field.getInfoMetricAt(camera, metric, &info, nullptr, &gradient);
      if (!ok) {
        std::cout << "0 0 0 0\n";
        continue;
      }
      const double cost = pc ? potential.eval(info, metric, &derivative)
                             : potential.evalApproxVis(info, metric, &derivative);
      // The field reports infinitesimal rotations in world coordinates.
      std::cout << "1 " << cost << ' ' << derivative * gradient.z() << ' '
                << derivative * gradient.dot(R.col(0)) << '\n';
    }
    std::cout.flush();
  }
  return 0;
}

int main(int argc, char** argv) {
  // Preserve the original GP-D invocation for the archived pointing script.
  if (argc != 3 && argc != 5) return 2;
  google::InitGoogleLogging(argv[0]);
  kInfoMetricUseLogDet = true;
  const std::string objective = argc == 3 ? "gp_det" : argv[3];
  if (objective == "quad_det") return serve<QuadInfoVoxel>(argv[2], InfoMetricType::kDet);
  if (objective == "quad_trace") return serve<QuadTraceVoxel>(argv[2], InfoMetricType::kTrace);
  if (objective == "gp_trace") {
    GPTraceVoxel::setVisApproxFromFolderGP(argv[1]);
    return serve<GPTraceVoxel>(argv[2], InfoMetricType::kTrace);
  }
  GPInfoVoxel::setVisApproxFromFolderGP(argv[1]);
  if (objective == "gp_det") return serve<GPInfoVoxel>(argv[2], InfoMetricType::kDet);
  if (objective == "pc_det") return serve<GPInfoVoxel>(argv[2], InfoMetricType::kDet, argv[4]);
  if (objective == "pc_trace") return serve<GPInfoVoxel>(argv[2], InfoMetricType::kTrace, argv[4]);
  return 2;
}
