// Native primitives for the RC adapter. No ROS, clocks or vehicle access.
#include <Eigen/Sparse>
#include <pcl/sample_consensus/ransac.h>
#include <pcl/sample_consensus/sac_model_perpendicular_plane.h>
#include <osqp.h>

#include <algorithm>
#include <cmath>
#include <type_traits>
#include <vector>

namespace {
using Matrix = Eigen::SparseMatrix<double, Eigen::ColMajor, c_int>;
using Entry = Eigen::Triplet<double, c_int>;
static_assert(std::is_same<c_float, double>::value, "OSQP double precision required");

csc view(Matrix & m)
{
  m.makeCompressed();
  return {m.nonZeros(), m.rows(), m.cols(), m.outerIndexPtr(), m.innerIndexPtr(),
    m.valuePtr(), -1};
}
}  // namespace

// OSQP 0.6 copies the CSC inputs at setup. The owner releases the workspace
// on cache eviction. Only matrices independent of the scene are reused.
extern "C" OSQPWorkspace * indoor_qp_create(int n, double ds) noexcept
{
  if (n < 8 || n > 121 || !std::isfinite(ds) || ds <= 0) return nullptr;
  try {
    Matrix d1(n-1, n), d2(n-2, n), a(2*n-2, n), identity(n, n);
    std::vector<Entry> first, second, constraints;
    for (int i = 0; i < n; ++i) {
      constraints.emplace_back(i, i, 1.);
      if (i+1 < n) {
        first.emplace_back(i, i, -1./ds);
        first.emplace_back(i, i+1, 1./ds);
      }
      if (i+2 < n) {
        for (int j = 0; j < 3; ++j) {
          const double value = (j == 1 ? -2. : 1.) / (ds*ds);
          second.emplace_back(i, i+j, value);
          constraints.emplace_back(n+i, i+j, value);
        }
      }
    }
    identity.setIdentity();
    d1.setFromTriplets(first.begin(), first.end());
    d2.setFromTriplets(second.begin(), second.end());
    a.setFromTriplets(constraints.begin(), constraints.end());
    Matrix full = identity + 1.5*d1.transpose()*d1 + 4.*d2.transpose()*d2;
    Matrix p = full.triangularView<Eigen::Upper>();
    csc cost = view(p), bounds = view(a);
    std::vector<double> zeros(2*n-2);
    OSQPData data{};
    data.n = n;
    data.m = 2*n-2;
    data.P = &cost;
    data.A = &bounds;
    data.q = data.l = data.u = zeros.data();
    OSQPSettings settings;
    osqp_set_default_settings(&settings);
    settings.verbose = settings.warm_start = 0;
    settings.eps_abs = settings.eps_rel = 1e-5;
    settings.max_iter = 10000;
    OSQPWorkspace * work = nullptr;
    if (osqp_setup(&work, &data, &settings)) {
      if (work) osqp_cleanup(work);
      return nullptr;
    }
    return work;
  } catch (...) {
    return nullptr;
  }
}

extern "C" void indoor_qp_free(OSQPWorkspace * w)
{
  if (w) osqp_cleanup(w);
}

extern "C" int indoor_qp_solve(
  OSQPWorkspace * w, int n, double seconds, const double * q, const double * lo,
  const double * hi, double * result)
{
  if (!w || w->data->n != n || !q || !lo || !hi || !result ||
      !std::isfinite(seconds) || seconds <= 0) return -1;
  if (osqp_update_time_limit(w, seconds) || osqp_update_lin_cost(w, q) ||
      osqp_update_bounds(w, lo, hi) || osqp_solve(w) ||
      w->info->status_val != OSQP_SOLVED) return -1;
  std::copy_n(w->solution->x, n, result);
  return 0;
}

// Constrain the normal before RANSAC scoring, so a wall cannot win on area.
// Recheck the refined model and the distribution of its support in Python.
extern "C" int indoor_floor(const float * xyz, int n, double * plane) noexcept
{
  if (!xyz || !plane || n < 3 || n > 2500) return -1;
  try {
    using Point = pcl::PointXYZ;
    using Model = pcl::SampleConsensusModelPerpendicularPlane<Point>;
    auto cloud = pcl::make_shared<pcl::PointCloud<Point>>();
    cloud->reserve(n);
    for (int i = 0; i < n; ++i)
      cloud->emplace_back(xyz[3*i], xyz[3*i+1], xyz[3*i+2]);
    auto model = pcl::make_shared<Model>(cloud, false);
    model->setAxis(Eigen::Vector3f::UnitZ());
    model->setEpsAngle(std::atan(.55));
    pcl::RandomSampleConsensus<Point> fit(model, .025);
    fit.setMaxIterations(120);
    if (!fit.computeModel()) return -1;
    pcl::Indices inliers;
    Eigen::VectorXf coefficients, refined;
    fit.getInliers(inliers);
    if (inliers.size() < 150) return -1;
    fit.getModelCoefficients(coefficients);
    model->optimizeModelCoefficients(inliers, coefficients, refined);
    if (refined.size() != 4 || !refined.allFinite() || std::abs(refined[2]) < 1e-6)
      return -1;
    plane[0] = -refined[0]/refined[2];
    plane[1] = -refined[1]/refined[2];
    plane[2] = -refined[3]/refined[2];
    return 0;
  } catch (...) {
    return -1;
  }
}
