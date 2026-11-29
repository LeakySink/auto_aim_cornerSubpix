#include "solver.hpp"

#include <yaml-cpp/yaml.h>

#include <atomic>
#include <vector>

#include "armor_geometry.hpp"
#include "keypoint_check.hpp"
#include "tools/remote_logger.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{

Solver::Solver(const std::string & config_path) : R_gimbal2world_(Eigen::Matrix3d::Identity())
{
  auto yaml = YAML::LoadFile(config_path);

  auto R_gimbal2imubody_data = yaml["R_gimbal2imubody"].as<std::vector<double>>();
  auto R_camera2gimbal_data = yaml["R_camera2gimbal"].as<std::vector<double>>();
  auto t_camera2gimbal_data = yaml["t_camera2gimbal"].as<std::vector<double>>();
  R_gimbal2imubody_ = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>(R_gimbal2imubody_data.data());
  R_camera2gimbal_ = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>(R_camera2gimbal_data.data());
  t_camera2gimbal_ = Eigen::Matrix<double, 3, 1>(t_camera2gimbal_data.data());

  auto camera_matrix_data = yaml["camera_matrix"].as<std::vector<double>>();
  auto distort_coeffs_data = yaml["distort_coeffs"].as<std::vector<double>>();
  Eigen::Matrix<double, 3, 3, Eigen::RowMajor> camera_matrix(camera_matrix_data.data());
  Eigen::Matrix<double, 1, 5> distort_coeffs(distort_coeffs_data.data());
  cv::eigen2cv(camera_matrix, camera_matrix_);
  cv::eigen2cv(distort_coeffs, distort_coeffs_);

  // 可选门限：位姿解算结果的合理距离范围（缺省 0.2 ~ 50 m）。
  // 注意用 IsDefined() 判断，不能用 tools::read —— 它对缺键会直接 exit(1)。
  if (yaml["min_valid_dist"] && yaml["min_valid_dist"].IsDefined()) {
    min_valid_dist_ = yaml["min_valid_dist"].as<double>();
  }
  if (yaml["max_valid_dist"] && yaml["max_valid_dist"].IsDefined()) {
    max_valid_dist_ = yaml["max_valid_dist"].as<double>();
  }

  // 装甲板几何（板宽/灯条长/倾角/厚度）：1 月换样式只改 yaml（见 armor_geometry.hpp）
  load_armor_geometry(yaml);

  // 关键点语义校验默认只记 WARN（不改变现有行为）；设为 true 才真的拒收
  if (yaml["reject_bad_keypoints"] && yaml["reject_bad_keypoints"].IsDefined()) {
    reject_bad_keypoints_ = yaml["reject_bad_keypoints"].as<bool>();
  }
}

Eigen::Matrix3d Solver::R_gimbal2world() const { return R_gimbal2world_; }

void Solver::set_R_gimbal2world(const Eigen::Quaterniond & q)
{
  Eigen::Matrix3d R_imubody2imuabs = q.toRotationMatrix();
  R_gimbal2world_ = R_gimbal2imubody_.transpose() * R_imubody2imuabs * R_gimbal2imubody_;
}

//solvePnP（获得姿态）
bool Solver::solve(Armor & armor) const
{
  // 清零而不是留 NaN：万一调用方忘了检查返回值，也不会把 NaN 带进滤波/可视化
  auto zero_pose = [&armor]() {
    armor.xyz_in_gimbal = Eigen::Vector3d::Zero();
    armor.xyz_in_world = Eigen::Vector3d::Zero();
    armor.ypr_in_gimbal = Eigen::Vector3d::Zero();
    armor.ypr_in_world = Eigen::Vector3d::Zero();
    armor.ypd_in_world = Eigen::Vector3d::Zero();
    armor.has_alt = false;
  };

  // 关键点语义校验：换模型时第一时间发现"顺序/语义接错"（默认只记日志、不拒收）
  // 注意必须放在 reject/clear 定义之前能用的形态（这里用 zero_pose 直接清零返回）
  const auto kp = check_keypoints(armor.points, armor_geometry(), armor.type == ArmorType::big);
  if (!kp.ok) {
    static std::atomic<int> bad_kp_count{0};
    const int n = ++bad_kp_count;
    if (n <= 5 || n % 200 == 0) {
      tools::RemoteLogger::instance().log(
        "WARN",
        "[Solver] 关键点校验失败：{}（aspect={:.2f} 上/下={:.2f} 左/右={:.2f}，累计 {} 次）",
        kp.reason, kp.aspect, kp.top_bottom_ratio, kp.left_right_ratio, n);
    }
    if (reject_bad_keypoints_) {
      zero_pose();
      return false;
    }
  }

  const auto object_points = armor_geometry().points(armor.type);

  // IPPE 的平面二义性：一块矩形板数学上恒有两个解（关于视线镜像），
  // `solvePnP` 只给其中一个、`solvePnPGeneric` 给全部。这里取 [0] 当主解
  // （与原来的行为一致），把 [1] 存成备用解供 Target 在"已定板号"之后择优。
  std::vector<cv::Vec3d> rvecs, tvecs;
  cv::solvePnPGeneric(
    object_points, armor.points, camera_matrix_, distort_coeffs_, rvecs, tvecs, false,
    cv::SOLVEPNP_IPPE);
  if (rvecs.empty()) {
    zero_pose();
    return false;
  }

  const cv::Vec3d rvec = rvecs[0];
  const cv::Vec3d tvec = tvecs[0];

  Eigen::Vector3d xyz_in_camera;
  cv::cv2eigen(tvec, xyz_in_camera);

  // 位姿可信度校验（2026-10 加固）。动机：远距离低置信度框只有几个像素，
  // 4 个角点的噪声会让 IPPE 解出几十米甚至 NaN 的位姿；这种观测一旦进 EKF，
  // 11 维状态会被污染（r/l/h 又没有过程噪声，很难自己恢复），下游 planner
  // 便报"弹道无解"、云台不受控。这里统一在"进 EKF 之前"拦掉。
  auto reject = [&](const char * why) {
    tools::RemoteLogger::instance().log(
      "WARN", "[Solver] 丢弃不可信位姿（{}）：cam_z={:.3f} conf={:.2f}", why, xyz_in_camera[2],
      armor.confidence);
    zero_pose();
    return false;
  };

  // 相机系 z 必须为正（目标在相机前方），且位姿必须有限
  if (!xyz_in_camera.allFinite() || !(xyz_in_camera[2] > 0.0)) {
    return reject("相机系深度非法/非有限");
  }

  armor.xyz_in_gimbal = R_camera2gimbal_ * xyz_in_camera + t_camera2gimbal_;
  armor.xyz_in_world = R_gimbal2world_ * armor.xyz_in_gimbal;

  cv::Mat rmat;
  cv::Rodrigues(rvec, rmat);
  Eigen::Matrix3d R_armor2camera;
  cv::cv2eigen(rmat, R_armor2camera);
  Eigen::Matrix3d R_armor2gimbal = R_camera2gimbal_ * R_armor2camera;
  Eigen::Matrix3d R_armor2world = R_gimbal2world_ * R_armor2gimbal;
  armor.ypr_in_gimbal = tools::eulers(R_armor2gimbal, 2, 1, 0);
  armor.ypr_in_world = tools::eulers(R_armor2world, 2, 1, 0);

  armor.ypd_in_world = tools::xyz2ypd(armor.xyz_in_world);

  // 世界系结果必须有限，且距离落在合理窗口内（缺省 0.2 ~ 50 m，可用 yaml 覆盖）
  if (
    !armor.xyz_in_world.allFinite() || !armor.ypr_in_world.allFinite() ||
    !armor.ypd_in_world.allFinite()) {
    return reject("世界系结果非有限");
  }
  const double dist = armor.xyz_in_world.norm();
  if (dist < min_valid_dist_ || dist > max_valid_dist_) {
    tools::RemoteLogger::instance().log(
      "WARN", "[Solver] 丢弃距离越界位姿：dist={:.2f} m（允许 {:.2f}~{:.2f}） conf={:.2f}", dist,
      min_valid_dist_, max_valid_dist_, armor.confidence);
    zero_pose();
    return false;
  }

  // ---- 备用解（镜像解 yaw_alt = 2·los − yaw）----
  //
  // 实测两解**只差朝向、位置几乎相同**（距离差 32~35 mm < 噪声 55 mm），
  // 所以它只对"朝向"有用：板号必须由位置定（见 Target::update 的 assoc_pos_weight）。
  armor.has_alt = false;
  if (rvecs.size() > 1) {
    Eigen::Vector3d xyz_alt_cam;
    cv::cv2eigen(tvecs[1], xyz_alt_cam);
    if (xyz_alt_cam.allFinite() && xyz_alt_cam[2] > 0.0) {
      const Eigen::Vector3d xyz_alt =
        R_gimbal2world_ * (R_camera2gimbal_ * xyz_alt_cam + t_camera2gimbal_);
      cv::Mat rmat_alt;
      cv::Rodrigues(rvecs[1], rmat_alt);
      Eigen::Matrix3d R_alt;
      cv::cv2eigen(rmat_alt, R_alt);
      const Eigen::Vector3d ypr_alt = tools::eulers(R_gimbal2world_ * R_camera2gimbal_ * R_alt, 2, 1, 0);
      const Eigen::Vector3d ypd_alt = tools::xyz2ypd(xyz_alt);
      const double d_alt = xyz_alt.norm();
      if (
        xyz_alt.allFinite() && ypr_alt.allFinite() && ypd_alt.allFinite() &&
        d_alt >= min_valid_dist_ && d_alt <= max_valid_dist_) {
        armor.xyz_in_world_alt = xyz_alt;
        armor.ypr_in_world_alt = ypr_alt;
        armor.ypd_in_world_alt = ypd_alt;
        armor.has_alt = true;
      }
    }
  }

  // 平衡不做yaw优化，因为pitch假设不成立
  auto is_balance = (armor.type == ArmorType::big) &&
                    (armor.name == ArmorName::three || armor.name == ArmorName::four ||
                     armor.name == ArmorName::five);
  if (is_balance) return true;

  optimize_yaw(armor);
  return true;
}

std::vector<cv::Point2f> Solver::reproject_armor(
  const Eigen::Vector3d & xyz_in_world, double yaw, ArmorType type, ArmorName name) const
{
  auto sin_yaw = std::sin(yaw);
  auto cos_yaw = std::cos(yaw);

  auto pitch = armor_geometry().tilt_rad(name);
  auto sin_pitch = std::sin(pitch);
  auto cos_pitch = std::cos(pitch);

  // clang-format off
  const Eigen::Matrix3d R_armor2world {
    {cos_yaw * cos_pitch, -sin_yaw, cos_yaw * sin_pitch},
    {sin_yaw * cos_pitch,  cos_yaw, sin_yaw * sin_pitch},
    {         -sin_pitch,        0,           cos_pitch}
  };
  // clang-format on

  // get R_armor2camera t_armor2camera
  const Eigen::Vector3d & t_armor2world = xyz_in_world;
  Eigen::Matrix3d R_armor2camera =
    R_camera2gimbal_.transpose() * R_gimbal2world_.transpose() * R_armor2world;
  Eigen::Vector3d t_armor2camera =
    R_camera2gimbal_.transpose() * (R_gimbal2world_.transpose() * t_armor2world - t_camera2gimbal_);

  // get rvec tvec
  cv::Vec3d rvec;
  cv::Mat R_armor2camera_cv;
  cv::eigen2cv(R_armor2camera, R_armor2camera_cv);
  cv::Rodrigues(R_armor2camera_cv, rvec);
  cv::Vec3d tvec(t_armor2camera[0], t_armor2camera[1], t_armor2camera[2]);

  // reproject
  std::vector<cv::Point2f> image_points;
  const auto object_points = armor_geometry().points(type);
  cv::projectPoints(object_points, rvec, tvec, camera_matrix_, distort_coeffs_, image_points);
  return image_points;
}

double Solver::oupost_reprojection_error(Armor armor, const double & pitch)
{
  // solve
  const auto object_points = armor_geometry().points(armor.type);

  cv::Vec3d rvec, tvec;
  cv::solvePnP(
    object_points, armor.points, camera_matrix_, distort_coeffs_, rvec, tvec, false,
    cv::SOLVEPNP_IPPE);

  Eigen::Vector3d xyz_in_camera;
  cv::cv2eigen(tvec, xyz_in_camera);
  armor.xyz_in_gimbal = R_camera2gimbal_ * xyz_in_camera + t_camera2gimbal_;
  armor.xyz_in_world = R_gimbal2world_ * armor.xyz_in_gimbal;

  cv::Mat rmat;
  cv::Rodrigues(rvec, rmat);
  Eigen::Matrix3d R_armor2camera;
  cv::cv2eigen(rmat, R_armor2camera);
  Eigen::Matrix3d R_armor2gimbal = R_camera2gimbal_ * R_armor2camera;
  Eigen::Matrix3d R_armor2world = R_gimbal2world_ * R_armor2gimbal;
  armor.ypr_in_gimbal = tools::eulers(R_armor2gimbal, 2, 1, 0);
  armor.ypr_in_world = tools::eulers(R_armor2world, 2, 1, 0);

  armor.ypd_in_world = tools::xyz2ypd(armor.xyz_in_world);

  auto yaw = armor.ypr_in_world[0];
  auto xyz_in_world = armor.xyz_in_world;

  auto sin_yaw = std::sin(yaw);
  auto cos_yaw = std::cos(yaw);

  auto sin_pitch = std::sin(pitch);
  auto cos_pitch = std::cos(pitch);

  // clang-format off
  const Eigen::Matrix3d _R_armor2world {
    {cos_yaw * cos_pitch, -sin_yaw, cos_yaw * sin_pitch},
    {sin_yaw * cos_pitch,  cos_yaw, sin_yaw * sin_pitch},
    {         -sin_pitch,        0,           cos_pitch}
  };
  // clang-format on

  // get R_armor2camera t_armor2camera
  const Eigen::Vector3d & t_armor2world = xyz_in_world;
  Eigen::Matrix3d _R_armor2camera =
    R_camera2gimbal_.transpose() * R_gimbal2world_.transpose() * _R_armor2world;
  Eigen::Vector3d t_armor2camera =
    R_camera2gimbal_.transpose() * (R_gimbal2world_.transpose() * t_armor2world - t_camera2gimbal_);

  // get rvec tvec
  cv::Vec3d _rvec;
  cv::Mat R_armor2camera_cv;
  cv::eigen2cv(_R_armor2camera, R_armor2camera_cv);
  cv::Rodrigues(R_armor2camera_cv, _rvec);
  cv::Vec3d _tvec(t_armor2camera[0], t_armor2camera[1], t_armor2camera[2]);

  // reproject
  std::vector<cv::Point2f> image_points;
  cv::projectPoints(object_points, _rvec, _tvec, camera_matrix_, distort_coeffs_, image_points);

  auto error = 0.0;
  for (int i = 0; i < 4; i++) error += cv::norm(armor.points[i] - image_points[i]);
  return error;
}

// 固定 pitch、只搜 yaw 的最小重投影误差（1 自由度 BA）。
// 中心取**视线方位角**而不是云台 yaw：镜像解各在视线两侧 ±Δ 处，板可见要求
// |yaw−los|<90°，故 ±90° 窗口必覆盖两支；绕 PnP yaw 则可能漏掉（真值离镜像主解 2Δ）。
void Solver::optimize_yaw(Armor & armor) const
{
  constexpr double HALF_RANGE_DEG = 90.0;
  constexpr double STEP_DEG = 1.0;

  const double los = armor.ypd_in_world[0];
  const double pitch = armor_geometry().tilt_rad(armor.name);

  // 主解、镜像解各搜一遍：主解若本身是镜像，其最优 yaw 的重投影误差会明显更大。
  auto search = [&](double hint, double & best_yaw, double & best_err) {
    best_err = 1e18;
    best_yaw = hint;
    for (double d = -HALF_RANGE_DEG; d <= HALF_RANGE_DEG; d += STEP_DEG) {
      const double yaw = tools::limit_rad(los + d * CV_PI / 180.0);
      const double err = armor_reprojection_error(armor, yaw, pitch);
      if (err < best_err) {
        best_err = err;
        best_yaw = yaw;
      }
    }
  };

  double yaw_p = 0, err_p = 0, yaw_a = 0, err_a = 0;
  search(armor.ypr_in_world[0], yaw_p, err_p);
  armor.yaw_raw = armor.ypr_in_world[0];
  armor.ypr_in_world[0] = yaw_p;

  if (!armor.has_alt) return;

  Armor probe = armor;
  probe.xyz_in_world = armor.xyz_in_world_alt;
  search(armor.ypr_in_world_alt[0], yaw_a, err_a);

  // 镜像支必须**明显**更贴合才翻盘（0.5 px），避免两解自然收敛时来回横跳
  constexpr double kAltMarginPx = 0.5;
  if (err_a + kAltMarginPx < err_p) {
    armor.xyz_in_world = armor.xyz_in_world_alt;
    armor.ypr_in_world = armor.ypr_in_world_alt;
    armor.ypd_in_world = armor.ypd_in_world_alt;
    armor.ypr_in_world[0] = yaw_a;
    armor.has_alt = false;  // 已择优，不再留备用解
  }
}

double Solver::SJTU_cost(
  const std::vector<cv::Point2f> & cv_refs, const std::vector<cv::Point2f> & cv_pts,
  const double & inclined) const
{
  std::size_t size = cv_refs.size();
  std::vector<Eigen::Vector2d> refs;
  std::vector<Eigen::Vector2d> pts;
  for (std::size_t i = 0u; i < size; ++i) {
    refs.emplace_back(cv_refs[i].x, cv_refs[i].y);
    pts.emplace_back(cv_pts[i].x, cv_pts[i].y);
  }
  double cost = 0.;
  for (std::size_t i = 0u; i < size; ++i) {
    std::size_t p = (i + 1u) % size;
    // i - p 构成线段。过程：先移动起点，再补长度，再旋转
    Eigen::Vector2d ref_d = refs[p] - refs[i];  // 标准
    Eigen::Vector2d pt_d = pts[p] - pts[i];
    // 长度差代价 + 起点差代价(1 / 2)（0 度左右应该抛弃)
    double pixel_dis =  // dis 是指方差平面内到原点的距离
      (0.5 * ((refs[i] - pts[i]).norm() + (refs[p] - pts[p]).norm()) +
       std::fabs(ref_d.norm() - pt_d.norm())) /
      ref_d.norm();
    double angular_dis = ref_d.norm() * tools::get_abs_angle(ref_d, pt_d) / ref_d.norm();
    // 平方可能是为了配合 sin 和 cos
    // 弧度差代价（0 度左右占比应该大）
    double cost_i =
      tools::square(pixel_dis * std::sin(inclined)) +
      tools::square(angular_dis * std::cos(inclined)) * 2.0;  // DETECTOR_ERROR_PIXEL_BY_SLOPE
    // 重投影像素误差越大，越相信斜率
    cost += std::sqrt(cost_i);
  }
  return cost;
}

double Solver::armor_reprojection_error(
  const Armor & armor, double yaw, const double & inclined) const
{
  auto image_points = reproject_armor(armor.xyz_in_world, yaw, armor.type, armor.name);
  auto error = 0.0;
  for (int i = 0; i < 4; i++) error += cv::norm(armor.points[i] - image_points[i]);

  return error;
}

// 世界坐标到像素坐标的转换
std::vector<cv::Point2f> Solver::world2pixel(const std::vector<cv::Point3f> & worldPoints)
{
  Eigen::Matrix3d R_world2camera = R_camera2gimbal_.transpose() * R_gimbal2world_.transpose();
  Eigen::Vector3d t_world2camera = -R_camera2gimbal_.transpose() * t_camera2gimbal_;

  cv::Mat rvec;
  cv::Mat tvec;
  cv::eigen2cv(R_world2camera, rvec);
  cv::eigen2cv(t_world2camera, tvec);

  std::vector<cv::Point3f> valid_world_points;
  for (const auto & world_point : worldPoints) {
    Eigen::Vector3d world_point_eigen(world_point.x, world_point.y, world_point.z);
    Eigen::Vector3d camera_point = R_world2camera * world_point_eigen + t_world2camera;

    if (camera_point.z() > 0) {
      valid_world_points.push_back(world_point);
    }
  }
  // 如果没有有效点，返回空vector
  if (valid_world_points.empty()) {
    return std::vector<cv::Point2f>();
  }
  std::vector<cv::Point2f> pixelPoints;
  cv::projectPoints(valid_world_points, rvec, tvec, camera_matrix_, distort_coeffs_, pixelPoints);
  return pixelPoints;
}
}  // namespace auto_aim