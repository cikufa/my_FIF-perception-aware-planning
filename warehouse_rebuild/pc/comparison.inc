// Included in myTrajectoryOptimizerOnManifold only in the comparison binary.
// Keep PIVOT's native step control, SO(3) update, and endpoint handling.
private:
    struct Trial {
        std::vector<Eigen::Vector3d> candidates;
        Eigen::Matrix3f best;
        double best_score = -std::numeric_limits<double>::infinity();
        double previous = -std::numeric_limits<double>::infinity();
        int stable = 0;
        int winner = -1;
        int evaluations = 0;
    };
    std::vector<pc::Cache> caches;
    std::vector<Trial> trials;
    int restart = 0;

    Eigen::Vector3f comparisonGradient(size_t i, bool update) {
        auto& state = trials[i];
        const auto& data = caches[i];
        const Eigen::Matrix3f R = trajectory[i].get_rotation();
        if (state.stable >= 3) return Eigen::Vector3f::Zero();
        const auto result = data.evaluate(R.col(2).cast<double>().normalized(), update);
        ++state.evaluations;
        if (result.value > state.best_score) {
            state.best_score = result.value;
            state.best = R;
            state.winner = restart;
        }
        if (!update) return Eigen::Vector3f::Zero();
        if (std::abs(state.previous-result.value) <= 1e-9 * std::max(1., std::abs(result.value)))
            ++state.stable;
        else state.stable = 0;
        state.previous = result.value;
        if (state.stable >= 3) return Eigen::Vector3f::Zero();

        // Native PIVOT normalizes by point count. Trace uses total trace,
        // logdet the maximum effective dimension. No change to raw scores.
        double scale = data.rays.size();
        if (data.method == pc::Method::Trace) scale = data.mass;
        if (data.method == pc::Method::LogDet) scale = 6.;
        if (scale <= 0) return Eigen::Vector3f::Zero();
        Eigen::Vector3f body = R.transpose() * result.gradient.cast<float>();
        body.z() = 0;
        return body * (5. / (M_PI * scale));
    }

public:
    double prepareComparison(const std::string& name, double sigma, double epsilon) {
        const auto start = std::chrono::steady_clock::now();
        pc::Method method;
        if (name == "pivot") method = pc::Method::Pivot;
        else if (name == "pc_trace") method = pc::Method::Trace;
        else if (name == "pc_logdet") method = pc::Method::LogDet;
        else throw std::invalid_argument("Unknown objective");
        if (trajectory_jacobian_step != 0 || fov_schedule_rad.size() != 1 ||
            update_frame_mode != kUpdateWorld || trajectory.size() < 3)
            throw std::invalid_argument("Require lambda=0, constant FoV, world updates and >=3 poses");
        trials.resize(trajectory.size());
        for (size_t i = 0; i < trajectory.size(); ++i) {
            caches.emplace_back(method, GetKsForIteration(0), GetVisibilityAlpha(0), epsilon);
            auto& data = caches.back();
            float nearest = 0.f, span = 1.f;
            if (method == pc::Method::Pivot) {
                const auto stats = compute_pose_point_scan_stats(i, {});
                nearest = stats.closest;
                span = std::max(1e-6f, stats.furthest - nearest);
            }
            const auto x = trajectory[i].get_position();
            pc::Vec centroid = pc::Vec::Zero();
            for_each_pose_point(i, {}, {}, [&](size_t j, const Eigen::Vector3f& offset,
                                                float range, const Eigen::Vector3f&, float) {
                centroid += offset.cast<double>();
                const float pivot_weight = method == pc::Method::Pivot ? 1.f - (range - nearest) / span : 0.f;
                data.add(pointcloud_[j].cast<double>(), x.cast<double>(), sigma, pivot_weight);
            });
            // PIVOT monte_carlo.h octahedron, with retained landmarks at this pose.
            if (centroid.norm() < 1e-6) centroid = trajectory[i].get_rotation().col(2).cast<double>();
            const pc::Vec b = centroid.normalized();
            const pc::Vec ref = std::abs(b.z()) > .95 ? pc::Vec::UnitY() : pc::Vec::UnitZ();
            const pc::Vec u = ref.cross(b).normalized(), v = b.cross(u).normalized();
            trials[i].candidates = {b, u, v, -u, -v, -b};
        }
        return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now()-start).count();
    }

    void compareStarts(int starts) {
        if (starts < 1 || starts > 6) throw std::invalid_argument("Invalid number of starts");
        const auto initial = trajectory;
        for (size_t i = 1; i+1 < trajectory.size(); ++i) {
            auto& dirs = trials[i].candidates;
            std::vector<std::pair<double, size_t>> scores;
            for (size_t j = 0; j < dirs.size(); ++j)
                scores.emplace_back(-caches[i].evaluate(dirs[j], false).value, j);
            std::sort(scores.begin(), scores.end());
            const auto original = dirs;
            for (size_t j = 0; j < dirs.size(); ++j) dirs[j] = original[scores[j].second];
        }
        for (restart = 0; restart < starts; ++restart) {
            trajectory = initial;
            for (size_t i = 1; i+1 < trajectory.size(); ++i) {
                auto& state = trials[i];
                state.previous = -std::numeric_limits<double>::infinity();
                state.stable = 0;
                if (caches[i].rays.empty()) continue;
                const Eigen::Vector3f c0 = state.candidates[restart].cast<float>();
                Eigen::Matrix3f R;
                R.col(2) = c0.normalized();
                R.col(0) = c0.unitOrthogonal();
                R.col(1) = R.col(2).cross(R.col(0));
                trajectory[i].set_rotation(R);
            }
            optimize(false);
            for (size_t i = 1; i+1 < trajectory.size(); ++i) comparisonGradient(i, false);
        }
        for (size_t i = 1; i+1 < trajectory.size(); ++i)
            trajectory[i].set_rotation(trials[i].best);
    }

    void writeComparison(const std::string& path) {
        std::ofstream out(path);
        out << "sample,retained,visible,objective,restart,evaluations\n" << std::setprecision(17);
        for (size_t i = 0; i < trajectory.size(); ++i) {
            const auto result = caches[i].evaluate(trajectory[i].get_rotation().col(2).cast<double>().normalized(), false);
            out << i << ',' << caches[i].rays.size() << ',' << result.visible << ',' << result.value
                << ',' << trials[i].winner << ',' << trials[i].evaluations << '\n';
        }
        if (!out) throw std::runtime_error("Cannot write waypoint metrics");
    }
