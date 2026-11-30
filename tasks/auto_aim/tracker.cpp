#include "tracker.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <tuple>

#include "tools/remote_logger.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{
Tracker::Tracker(const std::string & config_path, Solver & solver)
: solver_{solver},
  detect_count_(0),
  temp_lost_count_(0),
  state_{"lost"},
  pre_state_{"lost"},
  last_timestamp_(std::chrono::steady_clock::now()),
  omni_target_priority_{ArmorPriority::fifth}
{
  auto yaml = YAML::LoadFile(config_path);
  enemy_color_ = (yaml["enemy_color"].as<std::string>() == "red") ? Color::red : Color::blue;
  min_detect_count_ = yaml["min_detect_count"].as<int>();
  max_temp_lost_count_ = yaml["max_temp_lost_count"].as<int>();
  outpost_max_temp_lost_count_ = yaml["outpost_max_temp_lost_count"].as<int>();
  normal_temp_lost_count_ = max_temp_lost_count_;
  if (yaml["outpost_give_up_frames"] && yaml["outpost_give_up_frames"].IsDefined()) {
    outpost_give_up_frames_ = yaml["outpost_give_up_frames"].as<int>();
  }
  if (yaml["outpost_discriminate_ratio"] && yaml["outpost_discriminate_ratio"].IsDefined()) {
    outpost_discriminate_ratio_ = yaml["outpost_discriminate_ratio"].as<double>();
  }

  auto ekf = yaml["ekf"];
  ekf_params_.q_xyz_acc_var = ekf["q_xyz_acc_var"].as<double>();
  ekf_params_.q_yaw_acc_var = ekf["q_yaw_acc_var"].as<double>();
  ekf_params_.r_yaw         = ekf["r_yaw"].as<double>();
  ekf_params_.r_pitch       = ekf["r_pitch"].as<double>();
  ekf_params_.r_dist_base   = ekf["r_dist_base"].as<double>();
  // 几何状态（r/l/h）的随机游走强度与冻结阈值：**带默认值**，
  // 老配置里没有这两个键也能正常启动（其余 ekf 键仍是强制读取）。
  if (ekf["q_geo"] && ekf["q_geo"].IsDefined()) {
    ekf_params_.q_geo = ekf["q_geo"].as<double>();
  }
  if (ekf["omega_freeze_thresh"] && ekf["omega_freeze_thresh"].IsDefined()) {
    ekf_params_.omega_freeze_thresh = ekf["omega_freeze_thresh"].as<double>();
  }
  // 距离通道方差：**可选键**。不写就沿用旧的 `(log|Δangle|+1)·penalty` 公式，
  // 保证未标定的老配置行为零变化（那一格实算 1.4~3.5 m²，比实测大 10~25 倍，
  // 新息门控因此恒不触发 —— 详见 EkfParams::r_dist_k 的说明）。
  //
  // ⚠️ 只接受 `r_dist_k`（∝ d⁴ 的系数），**不再接受常数 `r_dist`**：
  // 常数会在标定距离之外系统性过度信任距离观测，实测 8 m 直接发散。
  if (ekf["r_dist_k"] && ekf["r_dist_k"].IsDefined()) {
    ekf_params_.r_dist_k = ekf["r_dist_k"].as<double>();
  }
  // 认板代价改用角度通道（仰角+方位角，按噪声归一化）。不写 = 沿用旧公式。
  if (ekf["assoc_angle"] && ekf["assoc_angle"].IsDefined()) {
    ekf_params_.assoc_angle = ekf["assoc_angle"].as<bool>();
  }

  auto load_robot_cfg = [&](const std::string & key) -> RobotConfig {
    auto node = ekf[key];
    auto p0_vec = node["p0"].as<std::vector<double>>();
    return {
      node["radius"].as<double>(),
      node["armor_num"].as<int>(),
      Eigen::Map<Eigen::VectorXd>(p0_vec.data(), p0_vec.size())
    };
  };
  outpost_cfg_ = load_robot_cfg("outpost");
  base_cfg_    = load_robot_cfg("base");
  normal_cfg_  = load_robot_cfg("normal");
}

std::string Tracker::state() const { return state_; }

std::list<Target> Tracker::track(
  std::list<Armor> & armors, std::chrono::steady_clock::time_point t, bool use_enemy_color)
{
  auto dt = tools::delta_time(t, last_timestamp_);
  last_timestamp_ = t;

  // 时间间隔过长，说明可能发生了相机离线
  if (state_ != "lost" && dt > 0.1) {
    tools::RemoteLogger::instance().log("WARN", "[Tracker] Large dt: {:.3f}s", dt);
    state_ = "lost";
  }
  // 过滤掉非我方装甲板
  armors.remove_if([&](const auto_aim::Armor & a) { return a.color != enemy_color_; });

  // 过滤前哨站顶部装甲板（当前故意不启用：顶部板与正面板用 27.5° / -15° 两个假设的
  // 重投影误差比较，实测在俯仰角变化时判据不稳定，会误删正面板；保留以备后续改进）
  // armors.remove_if([this](const auto_aim::Armor & a) {
  //   return a.name == ArmorName::outpost &&
  //          solver_.oupost_reprojection_error(a, 27.5 * CV_PI / 180.0) <
  //            solver_.oupost_reprojection_error(a, -15 * CV_PI / 180.0);
  // });

  // 优先选择靠近图像中心的装甲板。
  // 原先硬编码 (1440/2, 1080/2)（带 TODO）—— 换相机/换分辨率后这条判据就失效。
  // 改用检测阶段算好的归一化中心 center_norm（4 个 YOLO 与传统 Detector 都会填），
  // 与分辨率无关；未填时默认为 (0,0)，排序时自然落到最后。
  armors.sort([](const Armor & a, const Armor & b) {
    const cv::Point2f img_center(0.5f, 0.5f);
    const auto distance_1 = cv::norm(a.center_norm - img_center);
    const auto distance_2 = cv::norm(b.center_norm - img_center);
    return distance_1 < distance_2;
  });

  // 按优先级排序，优先级最高在首位(优先级越高数字越小，1的优先级最高)
  armors.sort(
    [](const auto_aim::Armor & a, const auto_aim::Armor & b) { return a.priority < b.priority; });

  bool found;
  if (state_ == "lost") {
    found = set_target(armors, t);
  }

  // 前哨站且首板假设尚未锁定 -> 3 假设并行；锁定后与普通目标同路径
  else if (target_.name == ArmorName::outpost && !outpost_locked_) {
    found = update_target_outpost(armors, t);
  }

  else {
    found = update_target(armors, t);
  }

  state_machine(found);

  // 几何缓存维护：发散时清除、收敛时写入。
  // 放在发散检测之前，保证 target_ 有效（state_ == "lost" 时 target_ 可能是
  // 默认构造的空对象，其 diverged() 恒为 true，会误清缓存）。
  if (state_ != "lost") update_geo_cache();

  // 发散检测
  if (state_ != "lost" && target_.diverged()) {
    tools::RemoteLogger::instance().log("DEBUG", "[Tracker] Target diverged!");
    state_ = "lost";
    return {};
  }

  // 收敛效果检测：窗口内 NIS 失败**比例** >= 40% 就丢目标。
  // 原实现写的是 `accumulate(...) >= 0.4 * window_size`，即"失败条数 >= 4000"，
  // 而窗口长度就等于更新次数 —— 前 4000 次更新（60fps 约 66s）内该判据数学上
  // 永远不成立，跑飞的目标根本不会被丢。这里改成按当前窗口的样本数求比例，
  // 并要求至少 30 个样本（避免刚锁定时的少量噪声直接判死）。
  {
    const auto & nis_fails = target_.ekf().recent_nis_failures;
    if (nis_fails.size() >= 30) {
      const int n_fail = std::accumulate(nis_fails.begin(), nis_fails.end(), 0);
      if (n_fail >= 0.4 * static_cast<double>(nis_fails.size())) {
        tools::RemoteLogger::instance().log(
          "DEBUG", "[Target] Bad Converge Found!（最近 {}/{} 次更新 NIS 失败）", n_fail,
          nis_fails.size());
        state_ = "lost";
        return {};
      }
    }
  }

  if (state_ == "lost") return {};

  std::list<Target> targets = {target_};
  return targets;
}

std::tuple<omniperception::DetectionResult, std::list<Target>> Tracker::track(
  const std::vector<omniperception::DetectionResult> & detection_queue, std::list<Armor> & armors,
  std::chrono::steady_clock::time_point t, bool use_enemy_color)
{
  omniperception::DetectionResult switch_target{std::list<Armor>(), t, 0, 0};
  omniperception::DetectionResult temp_target{std::list<Armor>(), t, 0, 0};
  if (!detection_queue.empty()) {
    temp_target = detection_queue.front();
  }

  auto dt = tools::delta_time(t, last_timestamp_);
  last_timestamp_ = t;

  // 时间间隔过长，说明可能发生了相机离线
  if (state_ != "lost" && dt > 0.1) {
    tools::RemoteLogger::instance().log("WARN", "[Tracker] Large dt: {:.3f}s", dt);
    state_ = "lost";
  }

  // 优先选择靠近图像中心的装甲板。
  // 原先硬编码 (1440/2, 1080/2)（带 TODO）—— 换相机/换分辨率后这条判据就失效。
  // 改用检测阶段算好的归一化中心 center_norm（4 个 YOLO 与传统 Detector 都会填），
  // 与分辨率无关；未填时默认为 (0,0)，排序时自然落到最后。
  armors.sort([](const Armor & a, const Armor & b) {
    const cv::Point2f img_center(0.5f, 0.5f);
    const auto distance_1 = cv::norm(a.center_norm - img_center);
    const auto distance_2 = cv::norm(b.center_norm - img_center);
    return distance_1 < distance_2;
  });

  // 按优先级排序，优先级最高在首位(优先级越高数字越小，1的优先级最高)
  armors.sort([](const Armor & a, const Armor & b) { return a.priority < b.priority; });

  bool found;
  if (state_ == "lost") {
    found = set_target(armors, t);
  }

  // 此时主相机画面中出现了优先级更高的装甲板，切换目标
  else if (state_ == "tracking" && !armors.empty() && armors.front().priority < target_.priority) {
    found = set_target(armors, t);
    tools::RemoteLogger::instance().log("DEBUG", "auto_aim switch target to {}", ARMOR_NAMES[armors.front().name]);
  }

  // 此时全向感知相机画面中出现了优先级更高的装甲板，切换目标
  else if (
    state_ == "tracking" && !temp_target.armors.empty() &&
    temp_target.armors.front().priority < target_.priority && target_.convergened()) {
    state_ = "switching";
    switch_target = omniperception::DetectionResult{
      temp_target.armors, t, temp_target.delta_yaw, temp_target.delta_pitch};
    omni_target_priority_ = temp_target.armors.front().priority;
    found = false;
    tools::RemoteLogger::instance().log("DEBUG", "omniperception find higher priority target");
  }

  else if (state_ == "switching") {
    found = !armors.empty() && armors.front().priority == omni_target_priority_;
  }

  else if (state_ == "detecting" && pre_state_ == "switching") {
    found = set_target(armors, t);
  }

  else {
    found = update_target(armors, t);
  }

  pre_state_ = state_;
  // 更新状态机
  state_machine(found);

  // 发散检测
  if (state_ != "lost" && target_.diverged()) {
    tools::RemoteLogger::instance().log("DEBUG", "[Tracker] Target diverged!");
    state_ = "lost";
    return {switch_target, {}};  // 返回switch_target和空的targets
  }

  if (state_ == "lost") return {switch_target, {}};  // 返回switch_target和空的targets

  std::list<Target> targets = {target_};

  return {switch_target, targets};
}

void Tracker::state_machine(bool found)
{
  if (state_ == "lost") {
    if (!found) return;

    state_ = "detecting";
    detect_count_ = 1;
  }

  else if (state_ == "detecting") {
    if (found) {
      detect_count_++;
      if (detect_count_ >= min_detect_count_) state_ = "tracking";
    } else {
      detect_count_ = 0;
      state_ = "lost";
    }
  }

  else if (state_ == "tracking") {
    if (found) return;

    temp_lost_count_ = 1;
    state_ = "temp_lost";
  }

  else if (state_ == "switching") {
    if (found) {
      state_ = "detecting";
    } else {
      temp_lost_count_++;
      if (temp_lost_count_ > 200) state_ = "lost";
    }
  }

  else if (state_ == "temp_lost") {
    if (found) {
      state_ = "tracking";
    } else {
      temp_lost_count_++;
      if (target_.name == ArmorName::outpost)
        //前哨站的temp_lost_count需要设置的大一些
        max_temp_lost_count_ = outpost_max_temp_lost_count_;
      else
        max_temp_lost_count_ = normal_temp_lost_count_;

      if (temp_lost_count_ > max_temp_lost_count_) state_ = "lost";
    }
  }
}

bool Tracker::set_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t)
{
  if (armors.empty()) return false;

  auto & armor = armors.front();
  // 位姿不可信（远距离低置信度框的典型表现）时不建立目标：让状态机继续停在
  // lost/detecting，而不是用脏观测去初始化 EKF（Target 的 P0 很小，初始值错了
  // 后面很难拉回来）。
  if (!solver_.solve(armor)) return false;

  const RobotConfig * cfg;
  if (armor.name == ArmorName::outpost)   cfg = &outpost_cfg_;
  else if (armor.name == ArmorName::base) cfg = &base_cfg_;
  else                                     cfg = &normal_cfg_;

  // 重捕时用上次收敛的几何量做初值（省掉重新估 r/h 的十几帧）
  const GeoInit geo = cached_geo(armor.name);

  // ---- 前哨站：首板歧义，3 假设并行初始化 ----
  // 首帧不知道看到的是 id0/id1/id2。假设错一个 k，x[4] 就差 k·h
  // （最大 204 mm），EKF 只能用 h<0 吸收 -> 三块板预测高度全错。
  // 对 k=0/1/2 各建一个候选，由 update_target_outpost 用累积匹配误差选优
  // （参考 ckyf 的 3 个并行 UKF）。
  if (armor.name == ArmorName::outpost) {
    for (int k = 0; k < 3; ++k) {
      outpost_cand_[k] =
        Target(armor, t, cfg->radius, cfg->armor_num, cfg->p0, ekf_params_, geo, k);
      outpost_err_[k] = 0.0;
      outpost_reject_[k] = 0;
      outpost_seen_[k].clear();
      outpost_seen_[k].insert(k);   // 该假设认为首帧看到的是 id=k
    }
    outpost_best_ = 0;
    outpost_frames_ = 0;
    outpost_locked_ = false;
    sync_outpost_best();
    return true;
  }

  target_ = Target(armor, t, cfg->radius, cfg->armor_num, cfg->p0, ekf_params_, geo);

  return true;
}

GeoInit Tracker::cached_geo(ArmorName name) const
{
  const auto it = geo_cache_.find(static_cast<int>(name));
  if (it == geo_cache_.end()) return {};

  const GeoInit & g = it->second;
  if (!g.valid()) return {};

  // 范围校验：缓存可能是很久以前的、或被脏观测污染过。
  // 拿一个错的先验比不缓存更糟（P0 很小，后面很难拉回来）。
  const bool is_outpost = (name == ArmorName::outpost);
  const double r_lo = is_outpost ? 0.1 : 0.05;
  const double r_hi = is_outpost ? 0.5 : 0.6;
  if (!(g.r >= r_lo && g.r <= r_hi)) return {};

  if (is_outpost) {
    if (!(g.h >= 0.05 && g.h <= 0.2)) return {};
  } else {
    if (!(std::abs(g.h) <= 0.5)) return {};
  }

  return g;
}

Tracker::OutpostDiag Tracker::outpost_diag() const
{
  OutpostDiag d;
  d.err = outpost_err_;
  d.best = outpost_best_;
  d.locked = outpost_locked_;
  d.frames = outpost_frames_;
  for (int k = 0; k < 3; ++k) d.seen[k] = static_cast<int>(outpost_seen_[k].size());
  return d;
}

void Tracker::update_geo_cache()
{
  const int key = static_cast<int>(target_.name);

  if (target_.diverged()) {
    // 发散了：脏缓存会持续污染重捕，必须清掉
    if (geo_cache_.erase(key) > 0) {
      tools::RemoteLogger::instance().log("DEBUG", "[Tracker] 目标发散，清除几何缓存");
    }
    return;
  }

  // 只有收敛后才值得缓存（未收敛时 r/h 还在漂，存下来是噪声）
  if (target_.convergened()) {
    geo_cache_[key] = target_.geometric_params();
  }
}

void Tracker::sync_outpost_best() { target_ = outpost_cand_[outpost_best_]; }

bool Tracker::update_target_outpost(
  std::list<Armor> & armors, std::chrono::steady_clock::time_point t)
{
  // 1) 三个候选都先预测
  for (int k = 0; k < 3; ++k) outpost_cand_[k].predict(t);

  // 2) 本帧是否出现在场的同类板（三者名字/类型相同，取候选 0）
  int found_count = 0;
  for (const auto & armor : armors) {
    if (armor.name != outpost_cand_[0].name || armor.type != outpost_cand_[0].armor_type) continue;
    ++found_count;
  }
  if (found_count == 0) {
    sync_outpost_best();
    return false;
  }

  // 3) 每个候选独立做空间门控 + 更新，并累积"匹配误差"
  //
  // 误差用 ckyf 的度量 `pos_err*10 + ang_err`。
  // 关键是 ang_err —— 三个假设预测的板朝向差 120°，
  // 只有"假设正确"的那个才能与观测对上。
  int updated_any = 0;
  for (int k = 0; k < 3; ++k) {
    auto & cand = outpost_cand_[k];
    const auto predicted = cand.armor_xyza_list();
    if (predicted.empty()) {
      ++outpost_reject_[k];
      continue;
    }

    const double pred_dist = predicted.front().head<2>().norm();
    const double gate = 1.0 + 0.2 * pred_dist;   // 与单目标路径同一门限

    int updated = 0;
    for (auto & armor : armors) {
      if (armor.name != cand.name || armor.type != cand.armor_type) continue;
      if (!solver_.solve(armor)) continue;

      double min_err = std::numeric_limits<double>::infinity();
      double d_armor2pred = std::numeric_limits<double>::infinity();
      int best_pred_id = 0;
      for (int i = 0; i < static_cast<int>(predicted.size()); ++i) {
        const double pos_err = (armor.xyz_in_world - predicted[i].head<3>()).norm();
        const double ang_err = std::abs(tools::limit_rad(armor.ypr_in_world[0] - predicted[i][3]));
        const double err = pos_err * 10.0 + ang_err;
        if (err < min_err) {
          min_err = err;
          best_pred_id = i;
        }
        d_armor2pred = std::min(d_armor2pred, pos_err);
      }

      if (!(d_armor2pred < gate)) continue;

      outpost_seen_[k].insert(best_pred_id);   // 锁定条件用
      outpost_err_[k] += min_err;

      cand.update(armor);
      ++updated;
    }

    if (updated > 0) {
      ++updated_any;
    } else {
      ++outpost_reject_[k];
    }
  }

  if (updated_any == 0) {
    sync_outpost_best();
    return false;
  }

  // 4) 选累积误差最小者
  int best = 0;
  for (int k = 1; k < 3; ++k) {
    if (outpost_err_[k] < outpost_err_[best]) best = k;
  }
  outpost_best_ = best;

  // 5) 锁定判据：必须是「区分度足够 + 已见全板」。
  //
  // 为什么不能按帧数兜底（原实现的 bug）：
  //   模型的编号平移 `(x[4], x[6]) -> (x[4]-k·h, x[6]+k·120°)` 是**精确等价解**，
  //   物理预测完全相同 -> 两个假设的累积误差**一模一样**。
  //   只有第 3 块板转到有信息量的位置，平移解才会与真解分离。
  //
  //   实测（w=0.8π 噪声 5mm，首帧实为 id1）：
  //     60 帧（见 2 板）：比值 1.00 -> 无法区分
  //     90 帧（见 2 板）：比值 1.00 -> 无法区分  ← 原 90 帧兜底正好锁错
  //    120 帧（第 3 板刚露头）：比值 1.00 -> 仍不够
  //    150 帧：比值 0.33 -> 可以区分
  //    168 帧：比值 0.29 -> 稳定
  //
  // 所以锁定改用「最优误差 < 次优的一半」自适应判据，而不是数帧。
  ++outpost_frames_;
  if (!outpost_locked_) {
    const std::size_t plate_num = outpost_cand_[0].armor_xyza_list().size();
    const bool seen_all = outpost_seen_[outpost_best_].size() >= plate_num;

    double err_second = std::numeric_limits<double>::infinity();
    for (int k = 0; k < 3; ++k) {
      if (k != outpost_best_) err_second = std::min(err_second, outpost_err_[k]);
    }
    const bool discriminative =
      outpost_err_[outpost_best_] < outpost_discriminate_ratio_ * err_second;

    if (seen_all && discriminative) {
      outpost_locked_ = true;
      tools::RemoteLogger::instance().log(
        "INFO", "[Tracker] 前哨站首板假设已锁定：k={}（误差 {:.3f}/{:.3f}/{:.3f}，比值 {:.2f}，"
                "{} 帧）",
        best, outpost_err_[0], outpost_err_[1], outpost_err_[2],
        outpost_err_[best] / std::max(1e-9, err_second), outpost_frames_);
    } else if (outpost_frames_ >= outpost_give_up_frames_) {
      // 超时兜底：目标长时间不转时永远等不到区分度，此时按当前最优锁定。
      // 不转的情况下只有一块板可见，选错编号不影响那块板的预测（它总被拟合），
      // 所以这里降级是安全的，但要留一条 WARN 便于现场判断。
      outpost_locked_ = true;
      tools::RemoteLogger::instance().log(
        "WARN",
        "[Tracker] 前哨站首板假设超时锁定：k={}（比值 {:.2f}，{} 帧，seen_all={}）——"
        "目标可能长期不转，编号可能不对，但只影响不可见板",
        best, outpost_err_[best] / std::max(1e-9, err_second), outpost_frames_,
        seen_all ? "yes" : "no");
    }
  }

  sync_outpost_best();
  return true;
}

bool Tracker::update_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t)
{
  target_.predict(t);

  // 只统计"同类号同类型"的板是否存在；空间门控在下面按预测位置单独做
  int found_count = 0;
  for (const auto & armor : armors) {
    if (armor.name != target_.name || armor.type != target_.armor_type) continue;
    ++found_count;
  }

  if (found_count == 0) return false;

  // 空间门控的基准：本帧预测的 N 块装甲板位置（必须在任何 update 之前取）
  const auto predicted = target_.armor_xyza_list();
  const double pred_dist = predicted.empty() ? 0.0 : predicted.front().head<2>().norm();
  // 容差随距离放宽：3m 处 ≈1.6m，8m 处 ≈2.6m —— 既容得下旋转/预测误差，
  // 又能把"另一台同类号敌车"（通常相距数米）挡在外面。
  const double gate = 1.0 + 0.2 * pred_dist;

  int updated = 0;
  for (auto & armor : armors) {
    if (armor.name != target_.name || armor.type != target_.armor_type) continue;

    // 位姿被 Solver 判定为不可信 -> 本帧不拿它更新 EKF（空转一帧优于注入脏观测）
    if (!solver_.solve(armor)) continue;

    // 空间门控（2026-10 加固）：只接受落在"预测装甲板附近"的观测。
    // 原来只按 (name, type) 匹配，视野里一旦出现同类号同类型的第二块板（第二台敌车、
    // 误框、远近两个目标），就会把它的观测喂进同一个 EKF —— 现场 obs_dist 在 3~9m
    // 之间跳就是这种"串目标"的指纹，结果是位置状态被拉跑，armor_xyza_list() 会预测
    // 出 0.3m 的幽灵板，Planner 取最近的板去解弹道 -> 对着地面打近场。
    double d_armor2pred = std::numeric_limits<double>::infinity();
    for (const auto & p : predicted) {
      d_armor2pred = std::min(d_armor2pred, (armor.xyz_in_world - p.head<3>()).norm());
    }
    if (!(d_armor2pred < gate)) {
      tools::RemoteLogger::instance().log(
        "DEBUG", "[Tracker] 丢弃远离预测的观测：观测距离={:.2f}m 与预测最近距离={:.2f}m（门限 {:.2f}m）",
        armor.xyz_in_world.norm(), d_armor2pred, gate);
      continue;
    }

    target_.update(armor);
    ++updated;
  }

  // 全部被拒时按"没找到"处理，交给状态机计数（否则会在 target_ 上假装找到了）
  return updated > 0;
}

}  // namespace auto_aim