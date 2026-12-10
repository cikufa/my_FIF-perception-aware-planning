#include <act_map_exp/quad_traj_opt.h>
#include <ros/package.h>
#include <rpg_common/test_main.h>
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <cstdlib>

namespace act_map_exp {
struct QuadTrajOptPitchTestAccess {
  using Planner = QuadTrajOpt<act_map::QuadTraceVoxel>;

  static void check(const bool with_map) {
    ros::NodeHandle nh;
    ros::NodeHandle pnh(with_map ? "~pitch_info" : "~pitch_dynamic");
    pnh.setParam("occ_vox_size", 0.01);
    pnh.setParam("occ_vox_per_side", 16);
    pnh.setParam("ker_vox_size", 1.0);
    pnh.setParam("ker_vox_per_side", 3);
    pnh.setParam("preset_kernel_layer", false);
    pnh.setParam("preset_occ_layer", false);
    pnh.setParam("kernel_expand_ranges", std::vector<double>{3.0, 3.0, 2.0});
    pnh.setParam("info_pot_use_negative_info", true);
    Planner planner(nh, pnh);
    const std::string exp = ros::package::getPath("act_map_exp");
    YAML::Node cfg = YAML::LoadFile(exp + "/params/quad_traj_opt/warehouse/warehouse_mid_base.yaml");
    cfg["ceres_opt_type"] = "JointYawPitch";
    cfg["info_metric_type"] = "trace";
    cfg["ceres_use_logger"] = false;
    cfg["ceres_cost"] = YAML::Load("[{PosDynamic: 0.01}, {YawDynamic: 2.0}, {PitchDynamic: 2.0}]");
    if (with_map) {
      const std::string layer = exp + "/exp_data/warehouse_FIF/quad_trace_r1_a30/";
      planner.act_map_server_->getActMapRef().loadLayers(
          layer + "occ_layer.protobuf", layer + "quad_trace_layer.protobuf");
      ASSERT_TRUE(planner.hasValidInfoMap());
      cfg["ceres_cost"].push_back(YAML::Load("{Info: 1.0}"));
    }
    char directory[] = "/tmp/fif-pitch-test-XXXXXX";
    ASSERT_NE(mkdtemp(directory), nullptr);
    const std::string config_path = std::string(directory) + "/config.yaml";
    { std::ofstream stream(config_path); stream << cfg; }
    planner.loadFromYaml(config_path);
    planner.setUpPolyTraj();
    planner.planLinear();
    planner.ceres_param_type_ = Planner::CeresParamType::kPositionYawPitch;
    PolyParams pos, yaw, pitch;
    planner.getFreeConstraints(&pos, &yaw, &pitch);
    for (auto* channel : {&pos, &yaw, &pitch})
      for (auto& dim : *channel)
        for (int i = 0; i < dim.size(); ++i) dim(i) += 0.003 * std::sin(0.7 * (i + 1));
    std::vector<double> params;
    packVecVecXd(pos, &params); packVecVecXd(yaw, &params); packVecVecXd(pitch, &params);
    PlanCeresFunction<act_map::QuadTraceVoxel> objective(&planner);
    ASSERT_EQ(params.size(), static_cast<size_t>(objective.NumParameters()));
    planner.initCeresCostCacheLastIter();
    std::vector<double> gradient(params.size());
    double cost;
    ASSERT_TRUE(objective.Evaluate(params.data(), &cost, gradient.data()));
    ASSERT_TRUE(std::isfinite(cost));
    double value_only;
    ASSERT_TRUE(objective.Evaluate(params.data(), &value_only, nullptr));
    EXPECT_NEAR(cost, value_only, 1e-8 * (1 + std::abs(cost)));
    const double step = 1e-5;
    double max_error = 0;
    double max_pitch_error = 0;
    const size_t pitch_offset = 3 * planner.pth_.n_free_ + planner.yth_.n_free_;
    for (size_t i = 0; i < params.size(); ++i) {
      const double value = params[i];
      double plus, minus;
      params[i] = value + step; objective.Evaluate(params.data(), &plus, nullptr);
      params[i] = value - step; objective.Evaluate(params.data(), &minus, nullptr);
      params[i] = value;
      const double numeric = (plus - minus) / (2 * step);
      const double error = std::abs(numeric - gradient[i]) /
          std::max(1.0, std::max(std::abs(numeric), std::abs(gradient[i])));
      max_error = std::max(max_error, error);
      if (i >= pitch_offset) max_pitch_error = std::max(max_pitch_error, error);
      // Existing field translation gradients use a 0.1-voxel difference stencil,
      // so they are not derivatives at the tiny FD scale used here. Pitch does
      // not move the camera centre: its new complete objective derivative is
      // checked against finite differences without changing that legacy stencil.
      if (!with_map || i >= pitch_offset) {
        // The field rotation gradient itself uses a 1-degree stencil.
        // Pure polynomial gradients remain checked at 1e-5.
        EXPECT_LT(error, with_map ? 2e-3 : 1e-5) << "parameter=" << i
            << " analytic=" << gradient[i] << " numeric=" << numeric;
      }
    }
    std::cout << "Full objective gradient: with_map=" << with_map
              << " parameters=" << params.size() << " max_all_scaled_error=" << max_error
              << " max_pitch_scaled_error=" << max_pitch_error << std::endl;
  }
};
}  // namespace act_map_exp

TEST(PolynomialPitch, DynamicObjectiveGradientAndPacking) {
  act_map_exp::QuadTrajOptPitchTestAccess::check(false);
}
TEST(PolynomialPitch, WarehousePitchInformationGradient) {
  act_map_exp::QuadTrajOptPitchTestAccess::check(true);
}

TEST(PolynomialPitch, CameraCentreSignAndJacobian) {
  using namespace act_map_exp;
  Eigen::Matrix3d Rbc;
  Rbc << 1,0,0, 0,0,1, 0,-1,0;
  const rpg::Pose Tbc(rpg::Rotation(Rbc), Eigen::Vector3d(0,0.3,0));
  const rpg::Pose body;
  const auto level = cameraPoseWithPitch(body, Tbc, 0);
  const auto up = cameraPoseWithPitch(body, Tbc, M_PI / 6);
  EXPECT_LT((level.getPosition() - up.getPosition()).norm(), 1e-14);
  EXPECT_NEAR(up.getRotationMatrix()(2,2), 0.5, 1e-12);
  for (const double pitch : {-1.2, -0.2, 0.0, 0.7, 1.3}) {
    rpg::Matrix91 analytic;
    cameraPoseWithPitch(body, Tbc, pitch, &analytic);
    const auto plus = cameraPoseWithPitch(body, Tbc, pitch + 1e-6).getRotationMatrix();
    const auto minus = cameraPoseWithPitch(body, Tbc, pitch - 1e-6).getRotationMatrix();
    for (int row=0; row<3; ++row)
      for (int col=0; col<3; ++col)
        EXPECT_NEAR(analytic(row*3+col), (plus(row,col)-minus(row,col))/2e-6, 1e-8);
  }
}

RPG_COMMON_TEST_MAIN {
  ros::init(argc, argv, "polynomial_pitch_tests");
}
