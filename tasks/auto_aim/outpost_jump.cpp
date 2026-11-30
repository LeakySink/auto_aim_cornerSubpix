#include "outpost_jump.hpp"

#include <cstdio>
#include <cmath>
#include <limits>

#include "tools/math_tools.hpp"

namespace auto_aim
{
namespace
{
/// 板法向消歧：板法向指"板 -> 旋转中心"，可见板满足 n·(center - plate) > 0。
double disambiguate_yaw(double yaw_raw, const Eigen::Vector3d & plate, double cx, double cy)
{
  const double nx = std::cos(yaw_raw), ny = std::sin(yaw_raw);
  if (nx * (cx - plate[0]) + ny * (cy - plate[1]) < 0.0) {
    return tools::limit_rad(yaw_raw + M_PI);
  }
  return yaw_raw;
}
}  // namespace

int OutpostJump::jump_col(int jump)
{
  switch (jump) {
    case 2: return 0;
    case 1: return 1;
    case 0: return 2;
    case -1: return 3;
    default: return 4;
  }
}

Eigen::Vector3d OutpostJump::plate_xyz(int i) const
{
  // 方位角 = a_ + (i - 1)·120°：三块板绕中心均布。
  // 位置 = 中心 - r·(cos, sin)
  const double ang = tools::limit_rad(a_ + static_cast<double>(i - 1) * 2.0 * M_PI / 3.0);
  return {cx_ - p_.radius * std::cos(ang), cy_ - p_.radius * std::sin(ang), cz_ + level_dz(i)};
}

std::vector<Eigen::Vector4d> OutpostJump::armor_xyza_list() const
{
  const int n = std::max(1, p_.levels);
  std::vector<Eigen::Vector4d> out;
  out.reserve(static_cast<std::size_t>(n));
  for (int i = 0; i < n; ++i) {
    const double ang = tools::limit_rad(a_ + static_cast<double>(i - 1) * 2.0 * M_PI / 3.0);
    const Eigen::Vector3d xyz = plate_xyz(i);
    out.push_back({xyz[0], xyz[1], xyz[2], ang});
  }
  return out;
}

void OutpostJump::init(const Armor & armor, std::chrono::steady_clock::time_point t,
                       const JumpParams & p)
{
  p_ = p;
  inited_ = true;

  // 首帧看到哪块板就当作**中档**（档 1）—— 这是"相对档位"编码的关键：
  // 不去猜"这是 id0 还是 id2"，只记录"从这里开始，之后往上/往下跳了几档"。
  // 猜错的代价被限制在 1 档以内，且换板一次就能自校正。
  level_index_ = 1;
  last_jump_ = 0;
  update_count_ = 0;
  last_t_ = t;

  const Eigen::Vector3d & pl = armor.xyz_in_world;

  // 中心 = 板 + r·n̂（n̂ 是"板 -> 中心"方向的单位向量，即消歧后的 yaw）
  const double yaw = disambiguate_yaw(armor.ypr_in_world[0], pl, pl[0], pl[1]);
  // 首帧中心未知，用板自身位置 + 法向推一个初值
  cx_ = pl[0] + p_.radius * std::cos(yaw);
  cy_ = pl[1] + p_.radius * std::sin(yaw);
  cz_ = pl[2];  // 首帧视为中档
  a_ = yaw;
}

bool OutpostJump::update(const Armor & armor, std::chrono::steady_clock::time_point t)
{
  if (!inited_) return false;

  const Eigen::Vector3d & pl = armor.xyz_in_world;
  if (!pl.allFinite() || !armor.ypr_in_world.allFinite()) return false;

  const double dt = std::max(1e-3, std::chrono::duration<double>(t - last_t_).count());

  // ---- ① 观测折成"相对中心"的方位角 + 仰角 ----
  //
  // ⚠️ 这里刻意不用 (板 - 中心) 的 3D 坐标差：
  //   板绕竖直轴转时，同一块板的世界 xy 会整体平移，3D 差被这个平移污染；
  //   而档位要的是"相对这块道具本身"的高度。仰角只用 (板高 - 中心高)/r，
  //   其中 r 是恒定半径 —— 干净地露出 du 的信息。
  const double dx = pl[0] - cx_;
  const double dy = pl[1] - cy_;
  const double dist_xy = std::hypot(dx, dy);   ///< 实测应 ≈ radius
  if (!(dist_xy > 1e-6)) return false;

  // obs_yaw 取"板 -> 中心"的方向（与 a_ 同一约定），即 atan2(-dy, -dx)
  const double obs_yaw = std::atan2(-dy, -dx);
  const double obs_pitch = (pl[2] - cz_) / p_.radius;     // 用恒定半径做分母

  // ---- ② 三个档位候选的代价 ----
  const int n = std::max(1, p_.levels);
  const int row = jump_col(last_jump_);

  double best_total = std::numeric_limits<double>::infinity();
  double best_cost = std::numeric_limits<double>::infinity();
  int best_i = -1;
  int best_jump = 0;

  for (int i = 0; i < n; ++i) {
    const int jump = i - level_index_;
    if (jump < -2 || jump > 2) continue;

    // 该档位的预测：高度 = cz + dz(i)。
    const double pred_pitch = level_dz(i) / p_.radius;
    const double d_pitch = (obs_pitch - pred_pitch) / p_.sigma_pitch;

    // ⚠️ yaw 通道只在"不换板"时才该起作用：
    //   换板时目标转了 120°，观测方位角会整体跳 1/3 圈，用帧间 yaw 差当残差
    //   会把所有换板候选一票否决（实测：换档那几帧全被拒，jump 永远是 0）。
    //   所以按跳变量给 yaw 通道**放行**：不换板 -> 正常收紧；
    //   换板 -> 允许转过去的那部分，只留少量残差用来排除离谱的框。
    // ⚠️ 方位角通道**不参与选优**，只用来挡离谱的框。
    //
    // 原因：目标在 0.8π rad/s 下每帧转 2.4°（100 Hz），而"不换板"的前提是
    // 这帧还看着同一块板 —— 但板本身在转，所以 obs_yaw - a_ 天然带一个与
    // dt·w 同量级的漂移。把这个漂移当残差，任何转速下都会把正常帧判成离谱
    // （实测：2/4/8 m 全部 10 帧后被拒）。
    // 档位信息完全在仰角通道里，方位角只需要够宽松地挡掉"转到别的道具上"的框。
    double d_yaw = 0.0;
    {
      const double raw = tools::limit_rad(obs_yaw - a_);
      // 换板时 obs_yaw 会整体跳 1/3 圈，按 jump 把这块扣掉
      const double expected = static_cast<double>(jump) * 2.0 * M_PI / 3.0;
      const double resid = tools::limit_rad(raw - expected);
      d_yaw = resid / p_.sigma_yaw_loose;
    }
    const double cost = d_pitch * d_pitch + d_yaw * d_yaw;

    // 先验进对数域：total = cost - 2·log P(jump | 上一帧 jump)
    const double total = cost - 2.0 * p_.log_prob[row][jump_col(jump)];
    if (total < best_total) {
      best_total = total;
      best_cost = cost;
      best_i = i;
      best_jump = jump;
    }
  }

  if (best_i < 0) return false;

  // 脏框护栏：角差太大就当作没看到（不更新状态）。
  // 阈值取 6σ 量级：du=102 mm 在 r=0.2765 处对应的仰角差是 0.369 rad = 246σ，
  // 所以 6σ 既能挡住离谱的框，也不会误杀正常的档位切换。
  constexpr double kRejectSigma = 6.0;
  if (!(best_cost < kRejectSigma * kRejectSigma)) return false;

  // ---- ③ 用选中的档位折算回基准档，更新中心/高度/方位 ----
  //
  // 关键：**cz_ 不随换板变化**。换板时变的是"这块观测对应哪一档"，
  // 而不是"中板的高度"。所以这里只把观测高度减去该档位的偏移：
  const double z_obs_base = pl[2] - level_dz(best_i);

  const double alpha = std::clamp(p_.q_pos * dt * 60.0, 0.02, 0.35);  // 慢速平滑
  cz_ += alpha * (z_obs_base - cz_);

  // 水平中心：用观测反推（板 + r·n̂），同样慢速平滑
  const double yaw_now = disambiguate_yaw(armor.ypr_in_world[0], pl, cx_, cy_);
  const double cx_new = pl[0] + p_.radius * std::cos(yaw_now);
  const double cy_new = pl[1] + p_.radius * std::sin(yaw_now);
  cx_ += alpha * (cx_new - cx_);
  cy_ += alpha * (cy_new - cy_);

  // 方位角：直接用观测。注意它是**相对中心**的方位角，换板时会跳 120°。
  a_ = obs_yaw;

  level_index_ = best_i;
  last_jump_ = best_jump;
  ++update_count_;
  last_t_ = t;
  return true;
}

}  // namespace auto_aim