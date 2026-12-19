// Checks that a dynamic-DOF dyn::Robot<-1> (the class Python exposes as rby1_sdk.dynamics.Robot) computes the same
// mass matrix and reflective inertia as the fixed-DOF dyn::Robot<N> built from the same URDF.
//
// Eigen's range checks are enabled in this file (NDEBUG undefined before any include) so that writing past the
// columns of an unsized dynamic matrix aborts deterministically instead of silently corrupting the heap.
#undef NDEBUG

#include <cmath>
#include <iostream>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "Eigen/Eigenvalues"
#include "rby1-sdk/dynamics/robot.h"
#include "rby1-sdk/model.h"

using namespace rb;

namespace {

int g_failures = 0;

#define EXPECT(cond, msg)                                                             \
  do {                                                                                \
    if (!(cond)) {                                                                    \
      ++g_failures;                                                                   \
      std::cerr << "FAIL " << __FILE__ << ":" << __LINE__ << " " << msg << std::endl; \
    }                                                                                 \
  } while (0)

constexpr double kTolerance = 1e-9;

template <int N>
void CompareWithFixedDof(const std::string& urdf, const std::string& base, const std::string& tip) {
  const auto rc = dyn::LoadRobotFromURDF(urdf, base);
  auto fixed = std::make_shared<dyn::Robot<N>>(rc);
  auto dynamic = std::make_shared<dyn::Robot<-1>>(rc);
  EXPECT(dynamic->GetDOF() == N, urdf << ": DOF " << dynamic->GetDOF() << " != " << N);
  if (dynamic->GetDOF() != N) {
    return;
  }

  const auto joints = fixed->GetJointNames();
  auto fixed_state = fixed->MakeState(std::vector<std::string>{base, tip}, joints);
  auto dynamic_state = dynamic->MakeState(std::vector<std::string>{base, tip}, joints);

  std::mt19937 rng(0);
  std::uniform_real_distribution<double> angle(-1.5, 1.5);
  double worst_mass = 0., worst_reflective = 0.;
  for (int k = 0; k < 20; ++k) {
    Eigen::Vector<double, N> q;
    for (auto& v : q) {
      v = angle(rng);
    }
    fixed_state->SetQ(q);
    dynamic_state->SetQ(Eigen::VectorXd(q));
    fixed->ComputeForwardKinematics(fixed_state);
    dynamic->ComputeForwardKinematics(dynamic_state);

    const Eigen::MatrixXd M = dynamic->ComputeMassMatrix(dynamic_state);
    const Eigen::MatrixXd M_ref = fixed->ComputeMassMatrix(fixed_state);
    EXPECT(M.rows() == N && M.cols() == N, urdf << ": mass matrix is " << M.rows() << "x" << M.cols());
    if (M.rows() != N || M.cols() != N) {
      return;
    }
    worst_mass = std::max(worst_mass, (M - M_ref).cwiseAbs().maxCoeff());
    EXPECT((M - M.transpose()).cwiseAbs().maxCoeff() < kTolerance, urdf << ": mass matrix not symmetric");
    EXPECT(Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd>(M).eigenvalues().minCoeff() > 0.,
           urdf << ": mass matrix not positive definite");

    const Eigen::Matrix<double, 6, 6> L = dynamic->ComputeReflectiveInertia(dynamic_state, 0, 1);
    const Eigen::Matrix<double, 6, 6> L_ref = fixed->ComputeReflectiveInertia(fixed_state, 0, 1);
    worst_reflective = std::max(worst_reflective, (L - L_ref).cwiseAbs().maxCoeff());
  }
  EXPECT(worst_mass < kTolerance, urdf << ": mass matrix differs from Robot<" << N << "> by " << worst_mass);
  EXPECT(worst_reflective < kTolerance,
         urdf << ": reflective inertia differs from Robot<" << N << "> by " << worst_reflective);
  std::cout << urdf << ": DOF " << N << ", max |M - M_ref| " << worst_mass << ", max |L - L_ref| " << worst_reflective
            << std::endl;
}

}  // namespace

int main() {
  CompareWithFixedDof<y1_model::A::kRobotDOF>(MODELS_PATH "/rby1a/urdf/model.urdf", "base", "ee_right");
  CompareWithFixedDof<y1_model::M::kRobotDOF>(MODELS_PATH "/rby1m/urdf/model.urdf", "base", "ee_right");
  CompareWithFixedDof<14>(MODELS_PATH "/leader_arm/model.urdf", "Base", "Link_6R");

  if (g_failures) {
    std::cerr << g_failures << " check(s) failed" << std::endl;
    return 1;
  }
  std::cout << "OK" << std::endl;
  return 0;
}
