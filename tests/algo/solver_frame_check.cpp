// 坐标系一致性检查：验证 "Solver 输出的世界系位姿" 反投影回图像后
// **必须落在原关键点位置**。
//
// 为什么需要这个测试：`reproject_armor()` 用 z-up 约定构造 R_armor2world
// （第三行是 -sin_pitch / cos_pitch，即板"上"= +z），而**相机系**是
// z-forward / y-down。若误把相机系当成世界系喂进去，红框会整体错位，
// 但编译和原有单测全都能通过 —— 这正是 2026-11-29 那次改动漏掉的问题。
//
// 本测试不用任何相机外参/云台姿态，纯几何闭环：
//   构造一个已知装甲板位姿 → reproject_armor 得到图像点
//   → 把这些点当作"观测"喂回 solve() → 比较解出的世界系位置与原始位姿
//
// 用法（必须从仓库根目录运行，与其它 algo 单测一致）：
//   ./build/tests/algo/solver_frame_check [configs/sentry.yaml]
#include <chrono>
#include <cmath>
#include <cstdio>
#include <list>
#include <string>

#include <Eigen/Dense>
#include <opencv2/opencv.hpp>

#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tools/math_tools.hpp"

namespace
{
int fail = 0;

void check(bool ok, const char * what)
{
  if (!ok) {
    std::printf("  [FAIL] %s\n", what);
    ++fail;
  } else {
    std::printf("  [ok]   %s\n", what);
  }
}
}  // namespace

int main(int argc, char ** argv)
{
  const std::string cfg = (argc > 1) ? argv[1] : "configs/sentry.yaml";

  auto_aim::Solver solver(cfg);

  // 世界系姿态取单位四元数：此时"世界系 == 云台系"（z-up），
  // 与整条链路（EKF 的 x[Z]=高度、reproject_armor 的 z-up）一致。
  solver.set_R_gimbal2world(Eigen::Quaterniond::Identity());

  // 云台系 z-up：x 向前、y 向左、z 向上。
  // (3, 0.2, -0.1) = 前方 3 m、略偏左、略低。
  const Eigen::Vector3d xyz(3.0, 0.2, -0.1);
  const double yaw = 0.3;  // rad

  std::printf("=== 1) 世界系 -> 像素 -> 世界系 闭环 ===\n");

  const auto pts =
    solver.reproject_armor(xyz, yaw, auto_aim::ArmorType::small, auto_aim::ArmorName::three);
  check(pts.size() == 4, "反投影出 4 个角点");
  if (pts.size() != 4) {
    std::printf("\n存在失败（失败项 %d）\n", fail);
    return 1;
  }

  bool in_image = true;
  for (const auto & p : pts) {
    if (!(p.x > 0 && p.x < 1440 && p.y > 0 && p.y < 1080)) in_image = false;
  }
  check(in_image, "4 个角点都在图像内");

  auto_aim::Armor armor(0, 0.99f, cv::Rect(0, 0, 1, 1), std::vector<cv::Point2f>(pts));
  armor.type = auto_aim::ArmorType::small;
  armor.name = auto_aim::ArmorName::three;
  armor.color = auto_aim::Color::red;

  const bool solved = solver.solve(armor);
  check(solved, "solve() 成功解算");

  if (solved) {
    const double pos_err = (armor.xyz_in_world - xyz).norm();
    std::printf("  位置误差 = %.4f mm\n", pos_err * 1000.0);
    check(pos_err < 2e-3, "世界系位置回到原始位姿（< 2 mm）");

    // ★ 坐标系不变量：输出必须是 **z-up / x-forward**
    // 相机系是 z-forward / y-down —— 若误把相机系当世界系，前向分量会跑到 z 上，
    // 也就是这里的 x 会从 ~3.0 掉到 ~0.2、z 会从 ~-0.1 涨到 ~3.0。
    // 这条断言就是为了拦住 2026-11-29 那次把红框画歪的改动。
    std::printf("  解出 xyz = (%.3f, %.3f, %.3f)\n",
                armor.xyz_in_world.x(), armor.xyz_in_world.y(), armor.xyz_in_world.z());
    check(std::abs(armor.xyz_in_world.x() - 3.0) < 0.05,
          "前向分量在 x 轴（z-up/x-forward 约定，不是相机系 z-forward）");
    check(std::abs(armor.xyz_in_world.z()) < 1.0,
          "高度在 z 轴且量级合理（相机系下这里会是 ~3.0）");

    const double d_solved = armor.xyz_in_world.norm();
    const double d_true = xyz.norm();
    std::printf("  距离: 解出 %.4f m / 真值 %.4f m\n", d_solved, d_true);
    check(std::abs(d_solved - d_true) < 2e-3, "距离一致（< 2 mm）");

    std::printf("\n=== 2) 两次反投影必须一致（自洽性）===\n");
    const auto pts2 = solver.reproject_armor(
      armor.xyz_in_world, armor.ypr_in_world[0], auto_aim::ArmorType::small,
      auto_aim::ArmorName::three);
    double max_d = 0.0;
    for (std::size_t i = 0; i < pts.size() && i < pts2.size(); ++i) {
      max_d = std::max(max_d, cv::norm(pts[i] - pts2[i]));
    }
    std::printf("  两次反投影最大像素差 = %.4f px\n", max_d);
    check(max_d < 1.0, "用解出的位姿再反投影，回到同一像素位置（< 1 px）");
  }

  std::printf("\n=== 3) 高度轴必须是 z（z-up 约定）===\n");
  {
    // 同一个点抬高 0.5 m，图像纵坐标必须变小（画面上方）。
    const Eigen::Vector3d up = xyz + Eigen::Vector3d(0, 0, 0.5);
    const auto p0 =
      solver.reproject_armor(xyz, yaw, auto_aim::ArmorType::small, auto_aim::ArmorName::three);
    const auto p1 =
      solver.reproject_armor(up, yaw, auto_aim::ArmorType::small, auto_aim::ArmorName::three);
    double y0 = 0, y1 = 0;
    for (const auto & p : p0) y0 += p.y;
    for (const auto & p : p1) y1 += p.y;
    y0 /= static_cast<double>(p0.size());
    y1 /= static_cast<double>(p1.size());
    std::printf("  抬高 0.5 m 后图像 y: %.1f -> %.1f\n", y0, y1);
    check(y1 < y0 - 5.0, "抬高 0.5 m 使图像 y 明显变小（OpenCV y 向下）");
  }

  std::printf("\n=== 4) R_camera2gimbal 必须是 z-up（红框错位的根因）===\n");
  {
    // reproject_armor 用 z-up 约定构造 R_armor2world（第三行 -sin_pitch/cos_pitch），
    // 再经 R_camera2gimbal^T 转到相机系。若 R_camera2gimbal 把"上"映射到
    // 相机的 y（y-down）而不是 -y，则投射出的框会整体上下颠倒/错位。
    //
    // 直接验证：云台系 +z（上）经 R_camera2gimbal 后，在相机系必须具有**负 y**。
    // 本测试通过"抬高 0.5 m 的图像位移"间接验证过（第 3 项），这里再加一条
    // 更强的直接证据：一个位于瞄准轴正上方的点，其反投影必须在图像中心上方。
    const Eigen::Vector3d above(3.0, 0.0, 0.5);  // 正前 3 m、正上 0.5 m
    const auto pa =
      solver.reproject_armor(above, 0.0, auto_aim::ArmorType::small, auto_aim::ArmorName::three);
    double ya = 0, xa = 0;
    for (const auto & p : pa) { ya += p.y; xa += p.x; }
    ya /= static_cast<double>(pa.size());
    xa /= static_cast<double>(pa.size());
    std::printf("  正上方点的图像位置 = (%.1f, %.1f)，图像中心 = (720, 540)\n", xa, ya);
    check(ya < 540.0, "正上方的点落在图像中心**上方**（y 更小）");
    check(std::abs(xa - 720.0) < 30.0, "正前方的点落在图像水平中心附近");
  }

  std::printf("\n=== 5) EKF 模型必须与 Solver 输出同一坐标系（z-up）===\n");
  {
    // 红框错位的真实机制：Solver 输出改为"相机系"（z-forward）后，
    // Target 的 h_armor_xyz 仍把 x[Z] 当**高度**（z-up），
    // armor_xyza_list() 于是把板解到错误的轴上，红框整体跑偏。
    //
    // 这里直接查模型：用一块板的观测建 Target，则 x[Z] 必须等于该板的**高度**，
    // 而不是它的前向距离。相机系下 x[Z] 会变成 ~3.0（前向距离），一眼可辨。
    auto_aim::Solver s3(cfg);
    s3.set_R_gimbal2world(Eigen::Quaterniond::Identity());

    const auto p3 =
      s3.reproject_armor(xyz, yaw, auto_aim::ArmorType::small, auto_aim::ArmorName::three);
    auto_aim::Armor a3(0, 0.99f, cv::Rect(0, 0, 1, 1), std::vector<cv::Point2f>(p3));
    a3.type = auto_aim::ArmorType::small;
    a3.name = auto_aim::ArmorName::three;
    a3.color = auto_aim::Color::red;
    check(s3.solve(a3), "构造 EKF 观测成功");

    Eigen::VectorXd p0(11);
    p0 << 1, 64, 1, 64, 1, 64, 0.4, 100, 1.0e-4, 0, 1e-3;
    auto_aim::EkfParams params;
    params.q_xyz_acc_var = 10.0;
    params.q_yaw_acc_var = 100.0;
    params.omega_freeze_thresh = 0.5;
    auto_aim::Target t(
      a3, std::chrono::steady_clock::now(), 0.25, 3, p0, params,
      auto_aim::GeoInit{0.25, -1.0, 0.102}, 0);

    const double z_model = t.ekf_x()[auto_aim::idx::Z];
    std::printf("  EKF 初值 x[Z] = %.3f m（该板真值高度 ≈ %.3f）\n", z_model, xyz.z());
    // z-up 下 x[Z] 应接近板的高度（量级 ~0.x），而不是 3 m 的前向距离。
    check(std::abs(z_model) < 1.5, "x[Z] 是高度而非前向距离（相机系下会 ≈3.0）");
  }

  std::printf("\n=== 6) 约束：Solver 不得提供脱离 z-up 的输出模式 ===\n");
  {
    // 这条是**回归守卫**，对应 2026-11-29 的故障：
    // 当时给 Solver 加了 set_camera_frame(true)，在 --no-gimbal 下把输出
    // 直接变成相机系（z-forward / y-down）。Solver 自身闭环仍自洽，
    // 但 EKF 的 h_armor_xyz 认为 x[Z] 是**高度**、reproject_armor 用 z-up
    // 构造板姿态 —— 两者冲突，红框整体错位。
    //
    // 现在断言：Solver 只有一条坐标系路径（z-up / x-forward），
    // 不存在能切换成 z-forward 的接口。若将来有人再加这样的开关，
    // 下面的检查会立刻失败并指出原因。
    auto_aim::Solver s4(cfg);
    s4.set_R_gimbal2world(Eigen::Quaterniond::Identity());  // 与 --no-gimbal 一致

    const auto p4 =
      s4.reproject_armor(xyz, yaw, auto_aim::ArmorType::small, auto_aim::ArmorName::three);
    auto_aim::Armor a4(0, 0.99f, cv::Rect(0, 0, 1, 1), std::vector<cv::Point2f>(p4));
    a4.type = auto_aim::ArmorType::small;
    a4.name = auto_aim::ArmorName::three;
    a4.color = auto_aim::Color::red;
    check(s4.solve(a4), "solve 成功");

    // 关键数值证据（2026-11-29 实测）：
    //   z-up 正确 : xyz=( 3.000, 0.200, -0.100)  ypr0=0.300
    //   相机系错误: xyz=(-0.155, 0.103,  2.840)  ypr0=2.405
    // 前向 3 m 跑到了 z 上，朝向角也彻底变了 —— 红框自然错位。
    std::printf("  输出 xyz = (%.3f, %.3f, %.3f)  ypr0 = %.3f\n",
                a4.xyz_in_world.x(), a4.xyz_in_world.y(), a4.xyz_in_world.z(),
                a4.ypr_in_world[0]);
    check(std::abs(a4.xyz_in_world.x() - 3.0) < 0.05,
          "前向仍在 x 轴（相机系下 3.0 会挪到 z）");
    check(std::abs(a4.xyz_in_world.z() - xyz.z()) < 0.05,
          "高度仍在 z 轴（相机系下会变成 ≈2.84）");
    check(std::abs(a4.ypr_in_world[0] - yaw) < 0.05,
          "朝向角未被重排（相机系下 0.300 -> 2.405）");

    // 输出与 EKF 模型必须同轴：x[Z] 应当 ≈ 板高度（−0.1），而不是 3.0
    Eigen::VectorXd p0b(11);
    p0b << 1, 64, 1, 64, 1, 64, 0.4, 100, 1.0e-4, 0, 1e-3;
    auto_aim::EkfParams pb;
    pb.q_xyz_acc_var = 10.0;
    pb.q_yaw_acc_var = 100.0;
    pb.omega_freeze_thresh = 0.5;
    auto_aim::Target tb(
      a4, std::chrono::steady_clock::now(), 0.25, 3, p0b, pb,
      auto_aim::GeoInit{0.25, -1.0, 0.102}, 0);
    const double z6 = tb.ekf_x()[auto_aim::idx::Z];
    std::printf("  EKF x[Z] = %.3f（应 ≈ 高度 %.3f）\n", z6, xyz.z());
    check(std::abs(z6 - xyz.z()) < 0.15, "EKF 高度轴与 Solver 输出同轴");
  }

  std::printf("\n%s（失败项 %d）\n", fail == 0 ? "全部通过" : "存在失败", fail);
  return fail == 0 ? 0 : 1;
}
