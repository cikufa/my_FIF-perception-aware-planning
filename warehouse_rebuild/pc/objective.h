#pragma once
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace pc {
using Vec = Eigen::Vector3d;
using Mat = Eigen::Matrix<double, 6, 6>;
using Jacobian = Eigen::Matrix<double, 3, 6>;
enum class Method { Pivot, Trace, LogDet };

// Global, translation-first perturbation of Twc. The omitted leading Rcw
// cancels in J^T J for isotropic bearing noise (FIF, equations 10-15).
inline Jacobian bearing(const Vec& p, const Vec& x) {
    const Vec d = p - x;
    const double r = d.norm();
    if (!(r > 0)) throw std::domain_error("Undefined bearing");
    const Vec k = d / r;
    Jacobian B;
    B << -1, 0, 0, 0, -p.z(), p.y(),
          0,-1, 0, p.z(), 0, -p.x(),
          0, 0,-1,-p.y(), p.x(), 0;
    return (Eigen::Matrix3d::Identity() - k*k.transpose()) * B / r;
}

struct Result {
    double value = 0;
    Vec gradient = Vec::Zero();
    int visible = 0;
};

struct Cache {
    Method method;
    double ks, boundary, epsilon, mass = 0;
    std::vector<Vec> rays;
    std::vector<double> weights;
    std::vector<Mat, Eigen::aligned_allocator<Mat>> information;

    Cache(Method m, double slope, double alpha, double eps)
        : method(m), ks(slope), boundary(std::cos(alpha)), epsilon(eps) {
        if (!(eps > 0 && std::isfinite(eps) && slope > 0 && std::isfinite(slope)))
            throw std::invalid_argument("Invalid epsilon or sigmoid slope");
    }

    void add(const Vec& p, const Vec& x, double sigma, double pivot_weight) {
        if (!(sigma > 0 && std::isfinite(sigma))) throw std::invalid_argument("Invalid sigma");
        rays.push_back((p-x).normalized());
        if (method == Method::Pivot) {
            weights.push_back(pivot_weight);
        } else {
            const Jacobian J = bearing(p, x) / sigma;
            if (method == Method::Trace) weights.push_back(J.squaredNorm());
            else information.emplace_back(J.transpose() * J);
        }
        if (method != Method::LogDet) mass += weights.back();
    }

    Result evaluate(const Vec& c, bool grad = true) const {
        Result out;
        Mat F = epsilon * Mat::Identity();
        Mat dF[3] = {Mat::Zero(), Mat::Zero(), Mat::Zero()};
        for (size_t j = 0; j < rays.size(); ++j) {
            const double t = c.dot(rays[j]) - boundary;
            out.visible += t >= 0;
            const double e = std::exp(-ks * std::abs(t));
            const double v = (t >= 0 ? 1 : e) / (1 + e);
            Vec dv;
            if (grad) dv = (ks * e / ((1+e)*(1+e))) * c.cross(rays[j]);
            if (method == Method::LogDet) {
                F += v * information[j];
                if (grad)
                    for (int a = 0; a < 3; ++a) dF[a] += dv[a] * information[j];
            } else {
                out.value += weights[j] * v;
                if (grad) out.gradient += weights[j] * dv;
            }
        }
        if (method == Method::LogDet) {
            Eigen::LLT<Mat> factor(F);
            if (factor.info() != Eigen::Success)
                throw std::runtime_error("Cholesky failed, check scale and epsilon");
            out.value = 2 * factor.matrixLLT().diagonal().array().log().sum();
            // Linearity of trace lets us solve once per axis, independently of N.
            if (grad)
                for (int a = 0; a < 3; ++a) out.gradient[a] = factor.solve(dF[a]).trace();
        }
        if (!std::isfinite(out.value) || !out.gradient.allFinite())
            throw std::runtime_error("Nonfinite objective or gradient");
        return out;
    }
};
} // namespace pc
