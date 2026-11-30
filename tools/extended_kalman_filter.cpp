#include "extended_kalman_filter.hpp"

#include <numeric>

namespace tools
{
ExtendedKalmanFilter::ExtendedKalmanFilter(
  const Eigen::VectorXd & x0, const Eigen::MatrixXd & P0,
  std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> x_add)
: x(x0), P(P0), I(Eigen::MatrixXd::Identity(x0.rows(), x0.rows())), x_add(x_add)
{
  data["residual_yaw"] = 0.0;
  data["residual_pitch"] = 0.0;
  data["residual_distance"] = 0.0;
  data["residual_angle"] = 0.0;
  data["nis"] = 0.0;
  // 两个卡方阈值也发布出去：调试界面才能把 nis/nees 和参考线画在一起
  data["nis_threshold"] = kNisThreshold;
}

Eigen::VectorXd ExtendedKalmanFilter::predict(const Eigen::MatrixXd & F, const Eigen::MatrixXd & Q)
{
  return predict(F, Q, [&](const Eigen::VectorXd & x) { return F * x; });
}

Eigen::VectorXd ExtendedKalmanFilter::predict(
  const Eigen::MatrixXd & F, const Eigen::MatrixXd & Q,
  std::function<Eigen::VectorXd(const Eigen::VectorXd &)> f)
{
  P = F * P * F.transpose() + Q;
  x = f(x);
  return x;
}

Eigen::VectorXd ExtendedKalmanFilter::update(
  const Eigen::VectorXd & z, const Eigen::MatrixXd & H, const Eigen::MatrixXd & R,
  std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> z_subtract)
{
  return update(z, H, R, [&](const Eigen::VectorXd & x) { return H * x; }, z_subtract);
}

Eigen::VectorXd ExtendedKalmanFilter::update(
  const Eigen::VectorXd & z, const Eigen::MatrixXd & H, const Eigen::MatrixXd & R,
  std::function<Eigen::VectorXd(const Eigen::VectorXd &)> h,
  std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> z_subtract)
{
  // 先验新息协方差 S = H P⁻ Hᵀ + R（卡方检验必须用"先验"量，原因见下）
  Eigen::MatrixXd S_prior = H * P * H.transpose() + R;
  // 用 LDLT 求解代替显式求逆：K = P Hᵀ S⁻¹  <=>  Kᵀ = S⁻¹ H P，数值更稳且更快
  Eigen::MatrixXd K = S_prior.ldlt().solve(H * P).transpose();

  /// 卡方检验：必须在 x / P 更新之前完成
  // 新息 v = z − h(x⁻) 的协方差恰好是 S_prior，因此 NIS = vᵀ S_prior⁻¹ v ~ χ²(观测维数)。
  // 若改用更新后的 x/P（后验残差 + 后验 S），统计量会被"吸收"掉一部分，不再服从卡方分布：
  // 实测（见 docs/architecture.md 附录 C.5 与 verification/chi2_threshold/）其期望只有 3.3~3.7（应为 4），
  // 阈值 9.488 的实际误报率只剩 2%~4%，且对目标跳变/误匹配不敏感。
  Eigen::VectorXd innovation = z_subtract(z, h(x));
  double nis = (innovation.transpose() * S_prior.ldlt().solve(innovation)).value();

  // Stable Compution of the Posterior Covariance
  // https://github.com/rlabbe/Kalman-and-Bayesian-Filters-in-Python/blob/master/07-Kalman-Filter-Math.ipynb
  P = (I - K * H) * P * (I - K * H).transpose() + K * R * K.transpose();

  // K * innovation 与原实现的 K * z_subtract(z, h(x)) 完全等价（h 取的都是更新前的 x），状态更新不变
  x = x_add(x, K * innovation);

  // NIS 自由度 = 观测维数 4，9.488 是 χ²(4) 的 95% 分位数；旧值 0.711 是 5% 分位数，
  // 等于把 95% 的正常更新判成失败。
  //
  // recent_nis_failures（滑窗失败率）仍维护：Tracker 用它在连续失配时丢目标重锁，
  // 只是不再发布到 data。
  recent_nis_failures.push_back(nis > kNisThreshold ? 1 : 0);

  if (recent_nis_failures.size() > window_size) {
    recent_nis_failures.pop_front();
  }

  // 注：这四个量现在是"新息"（先验残差），比原来的后验残差更有诊断价值
  // ——后验残差已被本次更新吸收，天然偏小，看不出滤波器是否偏离观测。
  data["residual_yaw"] = innovation[0];
  data["residual_pitch"] = innovation[1];
  data["residual_distance"] = innovation[2];
  data["residual_angle"] = innovation[3];
  data["nis"] = nis;

  return x;
}

}  // namespace tools