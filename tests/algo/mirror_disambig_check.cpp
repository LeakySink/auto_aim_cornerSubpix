// 镜像解翻转守卫：喂**带噪声**的观测，看 solve() 能不能稳定选出重投影误差小的那支。
// 无噪声时 IPPE 两个解就重合了，测不出任何东西。
#include <cmath>
#include <cstdio>
#include <random>
#include <string>

#include <Eigen/Dense>
#include <opencv2/opencv.hpp>

#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tools/math_tools.hpp"

namespace
{
double angdiff(double a, double b) { return std::abs(tools::limit_rad(a - b)) * 180.0 / CV_PI; }
}  // namespace

int main(int argc, char ** argv)
{
  const std::string cfg = (argc > 1) ? argv[1] : "configs/sentry.yaml";
  auto_aim::Solver solver(cfg);
  solver.set_R_gimbal2world(Eigen::Quaterniond::Identity());

  constexpr int kTrials = 300;
  constexpr double kSigmaPx = 0.5;  // 关键点噪声，量级与实测一致

  struct Case { const char * name; double off_deg; double dist; auto_aim::ArmorName nm; };
  const Case cases[] = {
    {"normal  +20deg @4.4m", 20.0, 4.4, auto_aim::ArmorName::one},
    {"normal  +41deg @4.4m", 41.0, 4.4, auto_aim::ArmorName::one},
    {"outpost +41deg @4.4m", 41.0, 4.4, auto_aim::ArmorName::outpost},
    {"outpost +30deg @6.0m", 30.0, 6.0, auto_aim::ArmorName::outpost},
  };

  int total_fail = 0;
  for (const auto & c : cases) {
    const double az = 0.06, el = 0.13;
    const Eigen::Vector3d xyz(c.dist * std::cos(el) * std::cos(az),
                              c.dist * std::cos(el) * std::sin(az), c.dist * std::sin(el));
    const double los = std::atan2(xyz[1], xyz[0]);
    const double yaw_true = tools::limit_rad(los + c.off_deg * CV_PI / 180.0);
    const auto clean = solver.reproject_armor(xyz, yaw_true, auto_aim::ArmorType::small, c.nm);

    std::mt19937 rng(20261129);
    std::normal_distribution<double> n(0.0, kSigmaPx);

    int bad = 0, ok = 0, solved = 0;
    double sum_err_good = 0.0;
    for (int t = 0; t < kTrials; ++t) {
      std::vector<cv::Point2f> noisy(clean);
      for (auto & p : noisy) p += cv::Point2f(static_cast<float>(n(rng)), static_cast<float>(n(rng)));

      auto_aim::Armor a(0, 0.99f, cv::Rect(0, 0, 1, 1), noisy);
      a.type = auto_aim::ArmorType::small;
      a.name = c.nm;
      a.color = auto_aim::Color::red;
      if (!solver.solve(a)) continue;
      ++solved;
      const double e = angdiff(a.ypr_in_world[0], yaw_true);
      if (e > 30.0) {
        ++bad;
      } else {
        ++ok;
        sum_err_good += e;
      }
    }
    const double rate = solved ? 100.0 * bad / solved : 0.0;
    std::printf("  %-22s solved=%3d  镜像选中=%3d (%.1f%%)  正常帧平均朝向误差=%.2f deg\n",
                c.name, solved, bad, rate, ok ? sum_err_good / ok : 0.0);
    if (rate > 5.0) ++total_fail;
  }
  std::printf("\n%s\n", total_fail ? "存在失败（镜像选中 > 5%）" : "全部通过（镜像选中 <= 5%）");
  return total_fail ? 1 : 0;
}