#ifndef AUTO_AIM__KEYPOINT_CHECK_HPP
#define AUTO_AIM__KEYPOINT_CHECK_HPP

// 关键点语义校验：顺序/绕序错了 PnP 不会报错，只会安静地解出错误位姿。
//
// 判据：4 点有限、凸四边形、绕序顺时针（叉积全正）、对边比 ±40%、宽高比在量级区间。
//
// 绕序单列一条的理由：镜像对应会让 PnP 把板法向解反 180°（实测错 2477 mm）。宽高比
// 在大侧视下失去区分力（真实 aspect < 1.66 时正反向都合法），只有叉积符号恒可判。
//
// 默认只记 WARN，reject_bad_keypoints=true 时才拒收。

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "armor_geometry.hpp"

namespace auto_aim
{

struct KeypointReport
{
  bool ok = true;
  const char * reason = "";
  double aspect = 0.0;            ///< 上/下边均值 ÷ 左/右边均值
  double top_bottom_ratio = 0.0;  ///< 上边 ÷ 下边
  double left_right_ratio = 0.0;  ///< 左边 ÷ 右边
};

inline double kp_len(const cv::Point2f & a, const cv::Point2f & b)
{
  return std::hypot(static_cast<double>(a.x - b.x), static_cast<double>(a.y - b.y));
}

inline double kp_cross(const cv::Point2f & o, const cv::Point2f & a, const cv::Point2f & b)
{
  return static_cast<double>(a.x - o.x) * (b.y - o.y) - static_cast<double>(a.y - o.y) * (b.x - o.x);
}

/// edge_ratio_tol: |log(ratio)| 上限（0.35 ≈ ±40%）；aspect 用几何推导的期望值放宽 0.25x~4x
inline KeypointReport check_keypoints(
  const std::vector<cv::Point2f> & pts, const ArmorGeometry & g, bool is_big = false,
  double edge_ratio_tol = 0.35)
{
  KeypointReport r;
  if (pts.size() != 4) {
    r.ok = false;
    r.reason = "关键点数不是 4";
    return r;
  }
  for (const auto & p : pts) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
      r.ok = false;
      r.reason = "关键点含非有限值";
      return r;
    }
  }

  // 凸性：四个顶点同向
  const double c0 = kp_cross(pts[0], pts[1], pts[2]);
  const double c1 = kp_cross(pts[1], pts[2], pts[3]);
  const double c2 = kp_cross(pts[2], pts[3], pts[0]);
  const double c3 = kp_cross(pts[3], pts[0], pts[1]);
  const bool all_pos = c0 > 0 && c1 > 0 && c2 > 0 && c3 > 0;
  const bool all_neg = c0 < 0 && c1 < 0 && c2 < 0 && c3 < 0;
  if (!all_pos && !all_neg) {
    r.ok = false;
    r.reason = "不是凸四边形（关键点顺序或位置错乱）";
    return r;
  }
  // 绕序：顺时针（左上→右上→右下→左下）叉积全正；全负 = 镜像
  if (all_neg) {
    r.ok = false;
    r.reason = "关键点绕序反了（镜像对应，PnP 会把板法向解成反向）";
    return r;
  }

  const double top = kp_len(pts[0], pts[1]);
  const double right = kp_len(pts[1], pts[2]);
  const double bottom = kp_len(pts[2], pts[3]);
  const double left = kp_len(pts[3], pts[0]);
  if (bottom < 1e-6 || right < 1e-6) {
    r.ok = false;
    r.reason = "存在退化边";
    return r;
  }

  r.top_bottom_ratio = top / bottom;
  r.left_right_ratio = left / right;
  r.aspect = ((top + bottom) / 2.0) / ((left + right) / 2.0);

  if (std::abs(std::log(r.top_bottom_ratio)) > edge_ratio_tol ||
      std::abs(std::log(r.left_right_ratio)) > edge_ratio_tol) {
    r.ok = false;
    r.reason = "对边长度比异常（上≠下 或 左≠右 超过 40%）";
    return r;
  }

  // 期望宽高比 = 板宽 / 灯条长；宽松区间只挡量级错误
  const double expect = g.width(is_big ? ArmorType::big : ArmorType::small) / g.lightbar_length;
  if (r.aspect < expect * 0.25 || r.aspect > expect * 4.0) {
    r.ok = false;
    r.reason = "宽高比超出合理区间";
    return r;
  }

  const double min_edge = g.width(is_big ? ArmorType::big : ArmorType::small) * 0.03;
  if (std::min(std::min(top, bottom), std::min(left, right)) < min_edge) {
    r.ok = false;
    r.reason = "存在过短边（点集中在一条线上）";
    return r;
  }
  return r;
}

}  // namespace auto_aim

#endif  // AUTO_AIM__KEYPOINT_CHECK_HPP
