// 前哨站跳变模型（独立路径，不修改 Target）。
//
// ## 为什么另开一条
//
// 3 板路径（`Target` + `Tracker::update_target_outpost` 的三假设）把板高差 `h`
// 当成连续 EKF 状态，但**单帧只看得见一块板**：可见板若是 id0，`h` 在 H 列里的
// 系数为 0，完全不可观测；换板那一帧又叠着 120° 的 yaw 跳变。后果是 h 被拖到
// 几十毫米的偏移上、三块板高度全错，而位置误差很小，日志上看不出异常。
//
// 本模块换一种编码：**不估 `h`，只用"逐次跳了多远"**。
//
// ```text
// 档位 i ∈ {0,1,2}（上/中/下），板心 z = x[Z] + (i - 1)·du
// jump   = i_new - i_old ∈ {+2, +1, 0, -1, -2}
// ```
//
// jump=0 的自然解释是"没换板 / 丢帧了"，是概率上压倒性的主力模式；
// 其余四档是换板时的修正。du 是**常量**（0.102 m），不进状态。
//
// ## 与 3 板路径的关系
//
// 两者互斥：`OutpostJumpTracker` 只吃观测（Armor），自己维护一个极简的
// 中心+相位滤波器，不碰 `Target` 的 14 维状态、不碰 Tracker 的候选/锁定。
// 开关在 yaml 的 `ekf.outpost_jump.enabled`，默认关。
#ifndef AUTO_AIM__OUTPOST_JUMP_HPP
#define AUTO_AIM__OUTPOST_JUMP_HPP

#include <array>
#include <chrono>
#include <vector>

#include <Eigen/Dense>

#include "armor.hpp"

namespace auto_aim
{

/// 前哨站跳变模型参数。
struct JumpParams
{
  /// 相邻两板的垂直高度差 [m]。常量，不是状态。
  double du = 0.102;
  /// 档位数：3 = 上/中/下。
  int levels = 3;
  /// 板到旋转中心的水平距离 [m]（官方道具，固定值）。
  double radius = 0.2765;

  /// 观测噪声（归一化用的 sigma）。
  double sigma_pitch = 1.5e-3;  ///< 相对中心仰角 [rad]
  double sigma_yaw = 1.0e-2;    ///< 相对中心方位角 [rad]（选优用，基本不生效）
  /// 方位角的**宽松**阈值：只用于挡"转到别的道具"的框，不参与档位分辨。
  /// 目标 0.8π 时每帧转 2.4°，换板跳 120°，所以这个值必须远大于单帧转角。
  double sigma_yaw_loose = 0.5;

  /// 过程噪声：中心位置/高度的随机游走 [m²/s]。
  double q_pos = 0.01;

  /// 5 档转移表的对数权重 `log P(jump_new | jump_old)`，
  /// 行列都按 [+2, +1, 0, -1, -2] 排序。
  /// 默认值基于"0.8π 旋转、单帧 2.4°、换板周期约 50 帧"的稳态假设：
  /// **jump=0 的概率压倒性地高**，其余四档只是小概率修正。
  double log_prob[5][5] = {
    // 上一帧 jump=  +2      +1        0         -1        -2
    {-1.2, -2.0, -0.2, -2.0, -3.0},  // 刚跳过两档 -> 大概率回到 0
    {-0.7, -1.5, -0.2, -1.5, -2.2},  // 刚跳过一档 -> 大概率回到 0
    {-1.0, -1.2, 0.0, -1.2, -1.0},   // 常态：主要落在 0
    {-0.7, -2.2, -0.2, -1.5, -1.5},  // 镜像 +1
    {-1.2, -3.0, -0.2, -2.0, -1.2},  // 镜像 +2
  };
};

/// 前哨站跳变模型：单目标、无候选、无锁定。
///
/// 内部状态（比 14 维 Target 少得多，因为不需要估 r/h/l）：
///   cx, cy   旋转中心（水平）
///   cz       基准档位（档 1，即中板）的板心高度
///   a        板相对中心的方位角
///
/// 观测一进来：
///   ① 用 cx,cy,r 把观测折成"相对中心"的方位角 + 仰角（**不用 3D 差**：
///      板绕轴转时同一块板的 xy 会整体平移，3D 差会被它污染）；
///   ② 对 3 个候选档位算代价，减去 5 档转移表的先验；
///   ③ 后验最大者就是本帧的档位，折算回基准档后更新 cx/cy/cz/a。
class OutpostJump
{
public:
  OutpostJump() = default;

  /// 首帧初始化。之后 `update()` 才能用。
  void init(const Armor & armor, std::chrono::steady_clock::time_point t, const JumpParams & p);

  /// 吞掉一帧观测。返回 false 表示这帧离所有档位都太远（脏框），
  /// 调用方应按"本帧没看到"处理。
  bool update(const Armor & armor, std::chrono::steady_clock::time_point t);

  bool inited() const { return inited_; }

  // ---- 只读状态 ----
  Eigen::Vector3d center() const { return {cx_, cy_, cz_}; }
  double yaw() const { return a_; }
  int level_index() const { return level_index_; }  ///< 当前档位（0=上,1=中,2=下）
  int last_jump() const { return last_jump_; }      ///< 本帧跳变量
  bool is_switching() const { return last_jump_ != 0; }
  int update_count() const { return update_count_; }

  /// 三块板的世界坐标与朝向（可视化 / 下游瞄准用）。
  std::vector<Eigen::Vector4d> armor_xyza_list() const;

  /// 第 i 档板心（世界坐标）。
  Eigen::Vector3d plate_xyz(int i) const;

private:
  JumpParams p_;
  bool inited_ = false;

  double cx_ = 0, cy_ = 0, cz_ = 0, a_ = 0;
  double t_prev_ = 0;   // 秒

  int level_index_ = 1;  ///< 当前档位，初值取中档
  int last_jump_ = 0;
  int update_count_ = 0;

  std::chrono::steady_clock::time_point last_t_{};

  /// 档位 i 相对中档的垂直偏移 [m]。
  double level_dz(int i) const { return static_cast<double>(i - 1) * p_.du; }
  /// 跳变量 -> log_prob 列号（顺序 [+2,+1,0,-1,-2]）。
  static int jump_col(int jump);
};

}  // namespace auto_aim

#endif  // AUTO_AIM__OUTPOST_JUMP_HPP