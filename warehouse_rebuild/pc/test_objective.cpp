#include "objective.h"
#include <iostream>
#include <random>

using namespace pc;
using Rot = Eigen::Matrix3d;

void check(double error, double tolerance, const char* name) {
    if (!(error <= tolerance)) throw std::runtime_error(std::string(name) + " error " + std::to_string(error));
}

Rot rotation(const Vec& axis, double angle) {
    return Eigen::AngleAxisd(angle, axis.normalized()).toRotationMatrix();
}

int main() {
    const Vec x(-4, 16.3, 2);
    const Vec p(2.1, 12.7, -0.8);
    const double h = 1e-6, sigma = 0.7, eps = 1e-6;
    const Rot R = rotation(Vec(1., 2., 3.), .8);
    const Vec c = R.col(2);
    const Jacobian J = bearing(p, x);
    // Direct measurement of (exp(xi) Twc)^-1 p, one global coordinate at a time.
    Jacobian numeric;
    for (int a = 0; a < 6; ++a) {
        auto measurement = [&](double t) -> Vec {
            Vec q = p;
            if (a < 3) q[a] -= t;
            else q = rotation(Vec::Unit(a-3), -t) * p;
            return (R.transpose() * (q-x)).normalized();
        };
        numeric.col(a) = (measurement(h)-measurement(-h))/(2*h);
    }
    const double jac_error = (numeric-R.transpose()*J).norm();
    const double gram_error = (numeric.transpose()*numeric-J.transpose()*J).norm()/(sigma*sigma);
    check(jac_error, 1e-8, "global Jacobian");
    check(gram_error, 1e-7, "rotation invariance");
    std::cout << "global J error " << jac_error << ", rotated A error " << gram_error << '\n';

    std::mt19937 gen(187);
    std::normal_distribution<double> normal;
    for (auto method : {Method::Pivot, Method::Trace, Method::LogDet}) {
        double max_error = 0;
        for (int trial = 0; trial < 40; ++trial) {
            const Rot Q = rotation(Vec(normal(gen), normal(gen), normal(gen)), normal(gen));
            Cache cache(method, 40.93328581559948, (trial%2 ? 20 : 30)*M_PI/180, eps);
            Mat F = Mat::Zero();
            for (int i = 0; i < 80; ++i) {
                Vec d(normal(gen), normal(gen), 2.+normal(gen));
                const Vec point = x + Q*d;
                cache.add(point, x, sigma, .5);
                const Jacobian jac = Q.transpose()*bearing(point, x)/sigma;
                const double v = 1/(1+std::exp(-cache.ks*(d.normalized().z()-cache.boundary)));
                F += v * jac.transpose()*jac;
            }
            const auto result = cache.evaluate(Q.col(2));
            if (method == Method::Trace) check(std::abs(result.value-F.trace()), 1e-8, "trace");
            if (method == Method::LogDet) {
                Eigen::SelfAdjointEigenSolver<Mat> eigen(F);
                check(std::abs(result.value-(eigen.eigenvalues().array()+eps).log().sum()), 1e-7, "logdet");
            }
            for (int frame = 0; frame < 2; ++frame) {
                Vec fd;
                for (int a = 0; a < 3; ++a) {
                    auto score = [&](double t) {
                        const Rot U = rotation(Vec::Unit(a), t);
                        const Rot W = frame ? Q*U : U*Q;
                        return cache.evaluate(W.col(2), false).value;
                    };
                    fd[a] = (score(h)-score(-h))/(2*h);
                }
                Vec analytic = result.gradient;
                if (frame) analytic = Q.transpose()*result.gradient;
                max_error = std::max(max_error, (fd-analytic).norm()/std::max(1., analytic.norm()));
            }
        }
        std::cout << "method " << int(method) << " maximum scaled SO3 error " << max_error << '\n';
        check(max_error, 2e-5, "SO3 gradient");
    }
    Cache sparse(Method::LogDet, 40, .45, eps);
    check(std::abs(sparse.evaluate(c).value-6*std::log(eps)), 1e-12, "empty logdet");
    check(sparse.evaluate(c).gradient.norm(), 0, "empty gradient");
    for (int i = 0; i < 50; ++i) {
        sparse.add(x + (i < 25 ? 2. : i) * c, x, sigma, 0);
        const auto val = sparse.evaluate(rotation(Vec::UnitY(), .4)*c);
        check(std::abs(val.value), 1e4, "rank deficient logdet");
        check(val.gradient.norm(), 1e4, "rank deficient gradient");
    }
    for (double invalid : {0., -1., INFINITY * 1.0}) {
        try {
            Cache bad(Method::LogDet, 40, .5, invalid);
            throw std::runtime_error("accepted invalid epsilon");
        } catch (const std::invalid_argument&) {}
    }
    std::cout << "empty, single, repeated, collinear and invalid epsilon checks passed\n";
}
