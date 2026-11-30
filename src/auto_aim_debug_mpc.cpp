#include <fmt/core.h>

#include <atomic>
#include <chrono>
#include <mutex>
#include <nlohmann/json.hpp>
#include <opencv2/opencv.hpp>
#include <thread>

#include "io/camera.hpp"
#include "io/gimbal/gimbal.hpp"
#include "io/remote_debug.hpp"
#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/kalman_markers.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/target.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/exiter.hpp"
#include "tools/img_tools.hpp"
#include "tools/remote_logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/thread_safe_queue.hpp"
#include "tools/yaml.hpp"
using namespace std::chrono_literals;

const std::string keys =
  "{help h usage ? |                        | 输出命令行参数说明}"
  "{@config-path   | configs/sentry.yaml | 位置参数，yaml配置文件路径 }"
  "{bullet-speed b | 0                   | 弹速 m/s（仅 --no-gimbal 生效；<=0 用 yaml 的 bullet_speed_default）}"
  "{no-gimbal      | false               | 云台无力调试：不读云台姿态/弹速，机器人原地不动，只算检测+EKF+预测 }";

int main(int argc, char * argv[])
{
  tools::Exiter exiter;

  cv::CommandLineParser cli(argc, argv, keys);
  auto config_path = cli.get<std::string>(0);
  if (cli.has("help") || config_path.empty()) {
    cli.printMessage();
    return 0;
  }

  tools::RemoteLogger::instance().init(config_path);

  // ---- --no-gimbal：云台不参与运算 ----
  //
  // 动机：车没上电 / 云台不接的时候，`Gimbal::q()` 会**阻塞**等待姿态帧
  // （见 io/gimbal/gimbal.cpp 的 queue_.pop()），整个循环卡死在第一帧；
  // 就算收到帧，云台 yaw/pitch 也只反映"云台当前指向"，与算法无关。
  //
  // 该模式下**完全不读云台**：
  //   · 世界系姿态固定为单位四元数（机器人原地不动，相机系 == 世界系）；
  //   · 云台 yaw/pitch 不参与任何运算 —— yaw_error/pitch_error/yp_error/fire
  //     无法计算（它们本来就是"指令 vs 实测"），因此**不发布**这些字段；
  //     判据看预测量：plan.fire（纯预测，不依赖云台）。
  //   · 弹速取命令行 > yaml bullet_speed_default，缺失则 Planner 内部兜底 22。
  const bool no_gimbal = cli.get<bool>("no-gimbal");
  const double cli_speed = cli.get<double>("bullet-speed");

  // 是否额外发布未标注的原始帧（话题 raw）。默认关闭：
  // 每个图流都会按名限频地 JPEG 编码并写入本地 .rlog（enable_local 时），
  // 多一路流会让 .rlog 体积约翻倍、并多一次编码开销。
  // 需要离线重跑检测（rlog_replay）或采评估数据时才打开它（见 docs/roadmap.md W1-2）。
  bool publish_raw_frame = false;
  {
    const auto yaml = tools::load(config_path);
    if (yaml["publish_raw_frame"] && yaml["publish_raw_frame"].IsDefined()) {
      publish_raw_frame = yaml["publish_raw_frame"].as<bool>();
    }
  }
  io::RemoteDebug::install();

  io::Gimbal gimbal(config_path);
  io::Camera camera(config_path);

  auto_aim::YOLO yolo(config_path, false);
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::Planner planner(config_path);

  tools::ThreadSafeQueue<std::optional<auto_aim::Target>, true> target_queue(1);
  target_queue.push(std::nullopt);
  // armors 被两个线程共享：主线程 `armors = yolo.detect(img)` 整体赋值
  // （会销毁旧节点），plan 线程同时 `for (const auto & a : armors)` 遍历。
  // 两者重叠时 plan 线程的迭代器指向已释放节点 -> UAF / 段错误。
  // 用互斥量保护：主线程先在局部变量里算完 new_armors（含 tracker.track 的
  // 修改），再在锁内整体替换；plan 线程的遍历也在锁内。
  std::list<auto_aim::Armor> armors;
  std::mutex armors_mutex;
  // 最新世界姿态（主线程写、plan 线程读，用于把 q 记进 plot 数据）
  Eigen::Quaterniond gimbal_q = Eigen::Quaterniond::Identity();
  std::mutex gimbal_q_mutex;
  std::atomic<bool> quit = false;
  auto plan_thread = std::thread([&]() {
    auto t0 = std::chrono::steady_clock::now();

    while (!quit) {
      auto target = target_queue.front();

      // ---- 云台相关量：--no-gimbal 时一律不取 ----
      // gs 只在需要读云台时构造；no_gimbal 下 gimbal.state() 也不调用。
      // 显式值初始化：GimbalState 是裸 POD，未初始化读取是 UB。
      io::GimbalState gs{};
      double bullet_speed = (cli_speed > 0.0) ? cli_speed : 0.0;
      if (!no_gimbal) {
        gs = gimbal.state();
        bullet_speed = gs.bullet_speed;
      }
      // no_gimbal 且没给 --bullet-speed：传 0，Planner 会判为越界并回落到
      // bullet_speed_default_（22 或 yaml 值），日志里那条 WARN 是预期行为。

      auto plan = planner.plan(target, bullet_speed);

      // yaw_error / pitch_error / yp_error 是"指令 vs 云台实测"的差，
      // --no-gimbal 下没有实测，算不出来，也不该假装有：直接跳过。
      double yaw_err = 0.0, pitch_err = 0.0, yp_error = 0.0;
      if (!no_gimbal) {
        yaw_err = tools::limit_rad(plan.yaw0 - gs.yaw);
        pitch_err = plan.pitch0 + gs.pitch;
        yp_error = std::hypot(yaw_err, pitch_err);
      }
      // 开火判据：有云台时看"指令是否已到位"，无云台时只能用纯预测量 plan.fire
      // （它只比较 MPC 解与理想弹道，不含任何云台实测）
      const bool fire = no_gimbal ? plan.fire : (std::hypot(yaw_err, pitch_err) < planner.fire_thresh());

      // no_gimbal：一条指令都不发（云台无力时发 control=true 没有意义，
      // 也会让下位机以为视觉在抢控制权）
      if (plan.control && !no_gimbal) {
        gimbal.send(
       plan.control, fire, plan.yaw, plan.yaw_vel, plan.yaw_acc, plan.pitch, plan.pitch_vel,
       plan.pitch_acc);
      }

      nlohmann::json data;
      data["t"] = tools::delta_time(std::chrono::steady_clock::now(), t0);
      data["no_gimbal"] = no_gimbal ? 1 : 0;  // 1 = 云台未参与运算

      if (!no_gimbal) {
        data["gimbal_yaw"] = gs.yaw;                // rad（离线回放按 rad 解释）
        data["gimbal_yaw_vel"] = gs.yaw_vel;
        data["gimbal_pitch"] = gs.pitch;
        data["gimbal_pitch_vel"] = gs.pitch_vel;
      }
      if (!no_gimbal) {
        std::lock_guard<std::mutex> lock(gimbal_q_mutex);
        data["gimbal_qw"] = gimbal_q.w();
        data["gimbal_qx"] = gimbal_q.x();
        data["gimbal_qy"] = gimbal_q.y();
        data["gimbal_qz"] = gimbal_q.z();
      }

      data["plan_yaw"] = plan.yaw;
      data["plan_yaw_vel"] = plan.yaw_vel;
      data["plan_yaw_acc"] = plan.yaw_acc;

      data["plan_pitch"] = plan.pitch;
      data["plan_pitch_vel"] = plan.pitch_vel;
      data["plan_pitch_acc"] = plan.pitch_acc;

      if (!no_gimbal) {
        data["yaw_error"] = yaw_err;
        data["pitch_error"] = pitch_err;
        data["yp_error"] = yp_error;
      }

      data["fire"] = fire ? 1 : 0;

      if (target.has_value()) {
        const auto & e = target->ekf();
        data["target_x"] = target->ekf_x()[auto_aim::idx::X];   //z
        data["target_vx"] = target->ekf_x()[auto_aim::idx::VX];
        data["target_y"] = target->ekf_x()[auto_aim::idx::Y];   //z
        data["target_vy"] = target->ekf_x()[auto_aim::idx::VY];
        data["target_z"] = target->ekf_x()[auto_aim::idx::Z];   //z
        data["target_vz"] = target->ekf_x()[auto_aim::idx::VZ];  //vz
        data["target_yaw"] = target->ekf_x()[auto_aim::idx::A];
        data["armor_id"] = target->last_id;
        data["r"] = target->ekf_x()[auto_aim::idx::R];
        data["h"] = target->ekf_x()[auto_aim::idx::H];
        const auto plates = target->armor_xyza_list();
        data["armor_num"] = static_cast<int>(plates.size());
        if (plates.size() == 3) {
          const auto od = tracker.outpost_diag();
          data["outpost_err0"] = od.err[0];
          data["outpost_err1"] = od.err[1];
          data["outpost_err2"] = od.err[2];
          data["outpost_best"] = od.best;
          data["outpost_locked"] = od.locked ? 1 : 0;
          data["outpost_frames"] = od.frames;
          data["outpost_seen0"] = od.seen[0];
          data["outpost_seen1"] = od.seen[1];
          data["outpost_seen2"] = od.seen[2];
        }
        // 卡方检验数据（含 nis 与阈值），Watch 页可与参考线对照
        for (const auto & kv : e.data) data[kv.first] = kv.second;
      }
      {
        // 遍历必须持锁：主线程随时可能把 armors 整体替换掉
        std::lock_guard<std::mutex> lock(armors_mutex);
        if (target.has_value() && !armors.empty()) {
          for (const auto & a : armors) {
            if (a.name == target->name && a.type == target->armor_type) {
              data["obs_yaw"] = a.ypd_in_world[0];       // z[0]
              data["obs_pitch"] = a.ypd_in_world[1];     // z[1]
              data["obs_dist"] = a.ypd_in_world[2];      // z[2]
              data["obs_armor_yaw"] = a.ypr_in_world[0]; // z[3]
              break;
            }
          }
        }
      }
      if (target.has_value()) {
        data["w"] = target->ekf_x()[auto_aim::idx::W];
        data["markers"] = tools::viz::kalman_markers(*target);
      } else {
        data["w"] = 0.0;
      }
      tools::RemoteLogger::instance().plot(data);

      std::this_thread::sleep_for(10ms);
    }
  });

  cv::Mat img;
  std::chrono::steady_clock::time_point t;

  while (!exiter.exit()) {
    camera.read(img, t);
    // 可选发布**原始帧**（此时还没画任何标注）：离线重跑检测只能吃干净图，
    // 而 reprojection 那条流是画过框和关键点的。默认关闭（见上）。
    if (publish_raw_frame) {
      tools::RemoteLogger::instance().plot_image(img, {{"name", "raw"}});
    }
    // 世界系姿态：PnP 与 EKF 都用它把相机系搬到世界系。
    // --no-gimbal 下**不调用** gimbal.q()：它内部 queue_.pop() 会阻塞等姿态帧，
    // 云台没接时会卡死在第一帧。改用单位四元数 = 机器人原地不动、相机系即世界系。
    Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
    if (!no_gimbal) {
      q = gimbal.q(t);
      {
        // 记下最新世界姿态：离线回放要复现 tracker 必须有它（只有 yaw/pitch 不够，
        // 世界系姿态来自 IMU，无法从云台角度反推）
        std::lock_guard<std::mutex> lock(gimbal_q_mutex);
        gimbal_q = q;
      }
    }
    solver.set_R_gimbal2world(q);
    // 先在局部变量里完成检测与跟踪（tracker.track 会就地修改 armors），
    // 再在锁内整体替换共享列表 —— 锁持有时间只是一次 list move，很短，
    // 不会阻塞 plan 线程的遍历。
    auto new_armors = yolo.detect(img);
    auto targets = tracker.track(new_armors, t);
    {
      std::lock_guard<std::mutex> lock(armors_mutex);
      armors = std::move(new_armors);
    }
    if (!targets.empty())
      target_queue.push(targets.front());
    else
      target_queue.push(std::nullopt);

    if (!targets.empty()) {
      auto target = targets.front();

      // 当前帧target更新后
      std::vector<Eigen::Vector4d> armor_xyza_list = target.armor_xyza_list();
      for (const Eigen::Vector4d & xyza : armor_xyza_list) {
        auto image_points =
          solver.reproject_armor(xyza.head(3), xyza[3], target.armor_type, target.name);
        tools::draw_points(img, image_points, {0, 255, 0});
      }

      // 红框 = 当前帧的理想瞄准点（plan() 算完才写，无目标/无解时 validity 为 false）
      if (planner.debug_xyza_valid()) {
        Eigen::Vector4d aim_xyza = planner.debug_xyza();
        auto image_points =
          solver.reproject_armor(aim_xyza.head(3), aim_xyza[3], target.armor_type, target.name);
        tools::draw_points(img, image_points, {0, 0, 255});
      }
    }

    tools::RemoteLogger::instance().plot_image(img, {{"name", "reprojection"}});
    io::RemoteDebug::on_frame(camera.fps());
  }

  quit = true;
  if (plan_thread.joinable()) plan_thread.join();
  if (!no_gimbal) gimbal.send(false, false, 0, 0, 0, 0, 0, 0);
  tools::RemoteLogger::instance().shutdown();

  return 0;
}
