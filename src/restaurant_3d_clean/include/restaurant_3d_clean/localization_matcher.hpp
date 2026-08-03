#ifndef RESTAURANT_3D_CLEAN_LOCALIZATION_MATCHER_HPP_
#define RESTAURANT_3D_CLEAN_LOCALIZATION_MATCHER_HPP_

#include <nav_msgs/OccupancyGrid.h>
#include <sensor_msgs/LaserScan.h>
#include <tf2/utils.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <queue>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace restaurant_localization {

inline double normalizeYaw(double yaw) {
  return std::atan2(std::sin(yaw), std::cos(yaw));
}

struct Pose2D {
  Pose2D() : x(0.0), y(0.0), yaw(0.0) {}
  Pose2D(double x_value, double y_value, double yaw_value)
      : x(x_value), y(y_value), yaw(yaw_value) {}

  double x;
  double y;
  double yaw;
};

struct MatchConfig {
  MatchConfig()
      : maximum_scan_beams(120), minimum_valid_beams(45),
        scan_minimum_range_m(0.12), scan_maximum_range_m(4.5),
        endpoint_match_distance_m(0.05), good_match_fraction(0.75),
        good_mean_distance_m(0.04), distance_cap_m(0.40),
        trimmed_fraction(0.85), unmatched_penalty_m(0.12),
        minimum_mean_improvement_m(0.025), minimum_fraction_improvement(0.20),
        translation_prior_weight(0.02), yaw_prior_weight(0.01),
        ambiguity_cost_margin(0.008), ambiguity_distinct_xy_m(0.08),
        ambiguity_distinct_yaw_rad(0.06981317007977318), fine_xy_range_m(0.03),
        fine_xy_step_m(0.005), fine_yaw_range_rad(0.03490658503988659),
        fine_yaw_step_rad(0.008726646259971648) {}

  int maximum_scan_beams;
  int minimum_valid_beams;
  double scan_minimum_range_m;
  double scan_maximum_range_m;
  double endpoint_match_distance_m;
  double good_match_fraction;
  double good_mean_distance_m;
  double distance_cap_m;
  double trimmed_fraction;
  double unmatched_penalty_m;
  double minimum_mean_improvement_m;
  double minimum_fraction_improvement;
  double translation_prior_weight;
  double yaw_prior_weight;
  double ambiguity_cost_margin;
  double ambiguity_distinct_xy_m;
  double ambiguity_distinct_yaw_rad;
  double fine_xy_range_m;
  double fine_xy_step_m;
  double fine_yaw_range_rad;
  double fine_yaw_step_rad;
};

struct MatchScore {
  MatchScore()
      : valid(false), valid_beams(0),
        mean_distance_m(std::numeric_limits<double>::infinity()),
        match_fraction(0.0),
        objective(std::numeric_limits<double>::infinity()) {}

  bool valid;
  int valid_beams;
  double mean_distance_m;
  double match_fraction;
  double objective;
};

// 一批扫描共享同一个“参考雷达位姿”。reference_to_scan 由连续 odom
// 计算，表示参考时刻到该帧时刻的真实相对运动。停车检查时它应接近零；
// 局部搜索仍把每一帧分别打分，避免一帧偶然 100% 命中就修改定位。
struct RelativeScan {
  RelativeScan() : scan(nullptr), reference_to_scan() {}
  RelativeScan(const sensor_msgs::LaserScan *scan_value,
               const Pose2D &relative_pose)
      : scan(scan_value), reference_to_scan(relative_pose) {}

  const sensor_msgs::LaserScan *scan;
  Pose2D reference_to_scan;
};

using ScanBatch = std::vector<RelativeScan>;

struct SearchResult {
  SearchResult()
      : accepted(false), ambiguous(false), correction_x_m(0.0),
        correction_y_m(0.0), correction_yaw_rad(0.0) {}

  bool accepted;
  bool ambiguous;
  std::string reason;
  Pose2D best_pose;
  MatchScore baseline_score;
  MatchScore best_score;
  MatchScore second_score;
  double correction_x_m;
  double correction_y_m;
  double correction_yaw_rad;
};

// 这是一个只在机器人停车后运行的小范围 scan-to-map 检查器。它不发布速度，
// 也不替代 AMCL；它只回答“当前激光端点是否与静态地图墙体对齐”，并为上层
// 提供一个受路线先验约束的局部候选位姿。低于雷达的垃圾桶不会产生端点，算法
// 不会因为地图上存在该障碍而惩罚“缺少一次回波”。
class ScanMapMatcher {
public:
  using CandidateFilter = std::function<bool(const Pose2D &)>;
  // 网格搜索可能在弱电脑上持续一秒以上。上层通过该回调持续处理 ROS
  // 订阅并复核停车条件；返回 false 时立即放弃整轮搜索，绝不采用部分结果。
  using ProgressCallback = std::function<bool()>;

  bool setMap(const nav_msgs::OccupancyGrid &map, int occupied_threshold,
              double distance_cap_m, std::string &error) {
    const std::size_t expected =
        static_cast<std::size_t>(map.info.width) * map.info.height;
    const double origin_yaw = tf2::getYaw(map.info.origin.orientation);
    if (!(map.info.resolution > 0.0f) || map.info.width == 0 ||
        map.info.height == 0 || map.data.size() != expected ||
        !std::isfinite(map.info.origin.position.x) ||
        !std::isfinite(map.info.origin.position.y) ||
        !std::isfinite(origin_yaw) || occupied_threshold < 1 ||
        occupied_threshold > 100 || !std::isfinite(distance_cap_m) ||
        !(distance_cap_m > 0.0)) {
      error = "地图或 scan-map 距离场参数无效";
      ready_ = false;
      return false;
    }

    map_ = map;
    occupied_threshold_ = occupied_threshold;
    distance_cap_m_ = distance_cap_m;
    map_origin_yaw_ = origin_yaw;
    map_origin_cosine_ = std::cos(origin_yaw);
    map_origin_sine_ = std::sin(origin_yaw);
    distance_field_.assign(expected, std::numeric_limits<double>::infinity());

    using QueueEntry = std::pair<double, std::size_t>;
    std::priority_queue<QueueEntry, std::vector<QueueEntry>,
                        std::greater<QueueEntry>>
        queue;
    std::size_t obstacle_count = 0;
    for (std::size_t index = 0; index < expected; ++index) {
      if (map_.data[index] >= occupied_threshold_) {
        distance_field_[index] = 0.0;
        queue.push(std::make_pair(0.0, index));
        ++obstacle_count;
      }
    }
    if (obstacle_count == 0) {
      error = "静态地图没有占用栅格，无法建立 scan-map 距离场";
      ready_ = false;
      return false;
    }

    const int neighbor_x[8] = {-1, 1, 0, 0, -1, -1, 1, 1};
    const int neighbor_y[8] = {0, 0, -1, 1, -1, 1, -1, 1};
    const double resolution = static_cast<double>(map_.info.resolution);
    const double diagonal = resolution * std::sqrt(2.0);
    while (!queue.empty()) {
      const QueueEntry current = queue.top();
      queue.pop();
      if (current.first != distance_field_[current.second] ||
          current.first >= distance_cap_m_) {
        continue;
      }
      const int cell_x = static_cast<int>(current.second % map_.info.width);
      const int cell_y = static_cast<int>(current.second / map_.info.width);
      for (int neighbor = 0; neighbor < 8; ++neighbor) {
        const int next_x = cell_x + neighbor_x[neighbor];
        const int next_y = cell_y + neighbor_y[neighbor];
        if (next_x < 0 || next_y < 0 ||
            next_x >= static_cast<int>(map_.info.width) ||
            next_y >= static_cast<int>(map_.info.height)) {
          continue;
        }
        const std::size_t next_index =
            static_cast<std::size_t>(next_y) * map_.info.width +
            static_cast<std::size_t>(next_x);
        const double step = neighbor < 4 ? resolution : diagonal;
        const double next_distance = current.first + step;
        if (next_distance < distance_field_[next_index] &&
            next_distance <= distance_cap_m_) {
          distance_field_[next_index] = next_distance;
          queue.push(std::make_pair(next_distance, next_index));
        }
      }
    }

    ready_ = true;
    error.clear();
    return true;
  }

  bool ready() const { return ready_; }

  MatchScore score(const sensor_msgs::LaserScan &scan, const Pose2D &map_laser,
                   const MatchConfig &config) const {
    MatchScore result;
    if (!ready_ || scan.ranges.empty() || scan.header.frame_id.empty() ||
        !std::isfinite(scan.angle_min) ||
        !std::isfinite(scan.angle_increment) || !(scan.angle_increment > 0.0) ||
        config.maximum_scan_beams < 1 || config.minimum_valid_beams < 1 ||
        !std::isfinite(map_laser.x) || !std::isfinite(map_laser.y) ||
        !std::isfinite(map_laser.yaw)) {
      return result;
    }

    const std::size_t target_samples = std::min<std::size_t>(
        scan.ranges.size(),
        static_cast<std::size_t>(config.maximum_scan_beams));
    if (target_samples == 0) {
      return result;
    }
    const double usable_minimum = std::max(config.scan_minimum_range_m,
                                           static_cast<double>(scan.range_min));
    double usable_maximum = std::min(config.scan_maximum_range_m,
                                     static_cast<double>(scan.range_max));
    if (std::isfinite(scan.range_max) &&
        scan.range_max > scan.range_min + 0.04f) {
      usable_maximum =
          std::min(usable_maximum, static_cast<double>(scan.range_max) - 0.02);
    }
    if (!std::isfinite(usable_minimum) || !std::isfinite(usable_maximum) ||
        !(usable_maximum > usable_minimum)) {
      return result;
    }

    std::vector<double> distances;
    distances.reserve(target_samples);
    const double pose_cosine = std::cos(map_laser.yaw);
    const double pose_sine = std::sin(map_laser.yaw);
    for (std::size_t sample = 0; sample < target_samples; ++sample) {
      const std::size_t index =
          target_samples == 1
              ? 0
              : sample * (scan.ranges.size() - 1) / (target_samples - 1);
      const double range = static_cast<double>(scan.ranges[index]);
      if (!std::isfinite(range) || range < usable_minimum ||
          range > usable_maximum) {
        continue;
      }
      const double angle = static_cast<double>(scan.angle_min) +
                           static_cast<double>(index) * scan.angle_increment;
      const double laser_x = range * std::cos(angle);
      const double laser_y = range * std::sin(angle);
      const double map_x =
          map_laser.x + pose_cosine * laser_x - pose_sine * laser_y;
      const double map_y =
          map_laser.y + pose_sine * laser_x + pose_cosine * laser_y;
      distances.push_back(distanceAt(map_x, map_y));
    }

    result.valid_beams = static_cast<int>(distances.size());
    if (result.valid_beams < config.minimum_valid_beams) {
      return result;
    }
    std::sort(distances.begin(), distances.end());
    const std::size_t trimmed_count = std::max<std::size_t>(
        1, std::min<std::size_t>(
               distances.size(),
               static_cast<std::size_t>(
                   std::ceil(distances.size() * config.trimmed_fraction))));
    double trimmed_sum = 0.0;
    for (std::size_t index = 0; index < trimmed_count; ++index) {
      trimmed_sum += distances[index];
    }
    const std::size_t matched = static_cast<std::size_t>(
        std::upper_bound(distances.begin(), distances.end(),
                         config.endpoint_match_distance_m) -
        distances.begin());
    result.mean_distance_m = trimmed_sum / static_cast<double>(trimmed_count);
    result.match_fraction =
        static_cast<double>(matched) / static_cast<double>(distances.size());
    result.objective =
        result.mean_distance_m +
        config.unmatched_penalty_m * (1.0 - result.match_fraction);
    result.valid = std::isfinite(result.mean_distance_m) &&
                   std::isfinite(result.match_fraction) &&
                   std::isfinite(result.objective);
    return result;
  }

  MatchScore score(const ScanBatch &batch, const Pose2D &map_reference_laser,
                   const MatchConfig &config) const {
    MatchScore result;
    if (batch.empty() || !std::isfinite(map_reference_laser.x) ||
        !std::isfinite(map_reference_laser.y) ||
        !std::isfinite(map_reference_laser.yaw)) {
      return result;
    }

    double weighted_mean_sum = 0.0;
    double matched_beam_sum = 0.0;
    int total_beams = 0;
    for (const RelativeScan &entry : batch) {
      if (entry.scan == nullptr) {
        return MatchScore();
      }
      const Pose2D map_scan =
          composePose(map_reference_laser, entry.reference_to_scan);
      const MatchScore frame = score(*entry.scan, map_scan, config);
      // 每一帧都必须独立拥有足够的有效束，不能让一帧坏数据被其它帧的束数掩盖。
      if (!frame.valid || frame.valid_beams < config.minimum_valid_beams) {
        return MatchScore();
      }
      weighted_mean_sum +=
          frame.mean_distance_m * static_cast<double>(frame.valid_beams);
      matched_beam_sum +=
          frame.match_fraction * static_cast<double>(frame.valid_beams);
      total_beams += frame.valid_beams;
    }
    if (total_beams <= 0) {
      return result;
    }
    result.valid = true;
    result.valid_beams = total_beams;
    result.mean_distance_m =
        weighted_mean_sum / static_cast<double>(total_beams);
    result.match_fraction =
        matched_beam_sum / static_cast<double>(total_beams);
    result.objective =
        result.mean_distance_m +
        config.unmatched_penalty_m * (1.0 - result.match_fraction);
    return result;
  }

  bool scoreIsGood(const MatchScore &score, const MatchConfig &config) const {
    return score.valid && score.valid_beams >= config.minimum_valid_beams &&
           score.mean_distance_m <= config.good_mean_distance_m &&
           score.match_fraction >= config.good_match_fraction;
  }

  SearchResult search(const sensor_msgs::LaserScan &scan, const Pose2D &center,
                      const MatchConfig &config, double coarse_xy_range_m,
                      double coarse_xy_step_m, double coarse_yaw_range_rad,
                      double coarse_yaw_step_rad,
                      const CandidateFilter &candidate_filter,
                      const ProgressCallback &progress_callback =
                          ProgressCallback()) const {
    return searchAround(
        scan, center, center, center, score(scan, center, config), config,
        coarse_xy_range_m, coarse_xy_step_m, coarse_yaw_range_rad,
        coarse_yaw_step_rad, candidate_filter, progress_callback);
  }

  SearchResult search(const ScanBatch &batch, const Pose2D &center,
                      const MatchConfig &config, double coarse_xy_range_m,
                      double coarse_xy_step_m, double coarse_yaw_range_rad,
                      double coarse_yaw_step_rad,
                      const CandidateFilter &candidate_filter,
                      const ProgressCallback &progress_callback =
                          ProgressCallback()) const {
    return searchAround(
        batch, center, center, center, score(batch, center, config), config,
        coarse_xy_range_m, coarse_xy_step_m, coarse_yaw_range_rad,
        coarse_yaw_step_rad, candidate_filter, progress_callback);
  }

  // 当 AMCL 已经偏出普通局部搜索范围时，上层可以用“最后一次 scan-map
  // 验证通过的位姿 + 连续 odom”给出另一个搜索中心。候选排序围绕该 odom
  // 先验，但改善量仍与当前错误 AMCL 位姿的 baseline 比较；最终修正量也始终
  // 相对当前 AMCL 位姿记录，避免日志把锚点内的小修正误写成真实重定位幅度。
  SearchResult searchAround(
      const sensor_msgs::LaserScan &scan, const Pose2D &search_center,
      const Pose2D &ranking_prior, const Pose2D &correction_reference,
      const MatchScore &baseline_score, const MatchConfig &config,
      double coarse_xy_range_m, double coarse_xy_step_m,
      double coarse_yaw_range_rad, double coarse_yaw_step_rad,
      const CandidateFilter &candidate_filter,
      const ProgressCallback &progress_callback = ProgressCallback()) const {
    const ScanBatch batch(1, RelativeScan(&scan, Pose2D()));
    return searchAround(batch, search_center, ranking_prior,
                        correction_reference, baseline_score, config,
                        coarse_xy_range_m, coarse_xy_step_m,
                        coarse_yaw_range_rad, coarse_yaw_step_rad,
                        candidate_filter, progress_callback);
  }

  SearchResult searchAround(
      const ScanBatch &batch, const Pose2D &search_center,
      const Pose2D &ranking_prior, const Pose2D &correction_reference,
      const MatchScore &baseline_score, const MatchConfig &config,
      double coarse_xy_range_m, double coarse_xy_step_m,
      double coarse_yaw_range_rad, double coarse_yaw_step_rad,
      const CandidateFilter &candidate_filter,
      const ProgressCallback &progress_callback = ProgressCallback()) const {
    SearchResult result;
    result.baseline_score = baseline_score;
    const bool poses_are_finite =
        std::isfinite(search_center.x) && std::isfinite(search_center.y) &&
        std::isfinite(search_center.yaw) && std::isfinite(ranking_prior.x) &&
        std::isfinite(ranking_prior.y) && std::isfinite(ranking_prior.yaw) &&
        std::isfinite(correction_reference.x) &&
        std::isfinite(correction_reference.y) &&
        std::isfinite(correction_reference.yaw);
    if (!ready_ || batch.empty() ||
        !validSearchDimension(coarse_xy_range_m, coarse_xy_step_m) ||
        !validSearchDimension(coarse_yaw_range_rad, coarse_yaw_step_rad) ||
        !validSearchDimension(config.fine_xy_range_m, config.fine_xy_step_m) ||
        !validSearchDimension(config.fine_yaw_range_rad,
                              config.fine_yaw_step_rad) ||
        !poses_are_finite) {
      result.reason = "invalid_search_configuration";
      return result;
    }

    std::vector<Candidate> candidates;
    Candidate coarse_best;
    if (!gridSearch(batch, search_center, ranking_prior, config,
                    coarse_xy_range_m, coarse_xy_step_m,
                    coarse_yaw_range_rad, coarse_yaw_step_rad,
                    candidate_filter, progress_callback, candidates,
                    coarse_best)) {
      result.reason = "search_cancelled";
      return result;
    }
    if (!coarse_best.score.valid) {
      result.reason = "no_valid_coarse_candidate";
      return result;
    }

    Candidate fine_best;
    if (!gridSearch(batch, coarse_best.pose, ranking_prior, config,
                    config.fine_xy_range_m, config.fine_xy_step_m,
                    config.fine_yaw_range_rad, config.fine_yaw_step_rad,
                    candidate_filter, progress_callback, candidates,
                    fine_best)) {
      result.reason = "search_cancelled";
      return result;
    }
    const Candidate best = fine_best.score.valid ? fine_best : coarse_best;
    result.best_pose = best.pose;
    result.best_score = best.score;
    result.correction_x_m = best.pose.x - correction_reference.x;
    result.correction_y_m = best.pose.y - correction_reference.y;
    result.correction_yaw_rad =
        normalizeYaw(best.pose.yaw - correction_reference.yaw);

    Candidate second;
    for (std::size_t index = 0; index < candidates.size(); ++index) {
      const Candidate &candidate = candidates[index];
      if (!candidate.score.valid ||
          !candidateIsDistinct(candidate.pose, best.pose, config)) {
        continue;
      }
      if (!second.score.valid || candidate.ranking_cost < second.ranking_cost) {
        second = candidate;
      }
    }
    if (second.score.valid) {
      result.second_score = second.score;
      result.ambiguous = second.ranking_cost - best.ranking_cost <=
                         config.ambiguity_cost_margin;
    }

    if (!scoreIsGood(best.score, config)) {
      result.reason = "best_candidate_not_good";
      return result;
    }
    const bool mean_improved =
        !result.baseline_score.valid ||
        result.baseline_score.mean_distance_m - best.score.mean_distance_m >=
            config.minimum_mean_improvement_m;
    const bool fraction_improved =
        !result.baseline_score.valid ||
        best.score.match_fraction - result.baseline_score.match_fraction >=
            config.minimum_fraction_improvement;
    if (!mean_improved && !fraction_improved) {
      result.reason = "insufficient_improvement";
      return result;
    }
    if (result.ambiguous) {
      result.reason = "ambiguous_candidate";
      return result;
    }
    result.accepted = true;
    result.reason = "accepted";
    return result;
  }

  static std::string scoreDetails(const MatchScore &score) {
    std::ostringstream stream;
    stream << "valid=" << (score.valid ? "true" : "false")
           << ",beams=" << score.valid_beams
           << ",mean_error_m=" << score.mean_distance_m
           << ",match_fraction=" << score.match_fraction
           << ",objective=" << score.objective;
    return stream.str();
  }

private:
  struct Candidate {
    Candidate()
        : pose(), score(),
          ranking_cost(std::numeric_limits<double>::infinity()) {}
    Pose2D pose;
    MatchScore score;
    double ranking_cost;
  };

  static bool validSearchDimension(double range, double step) {
    return std::isfinite(range) && std::isfinite(step) && range >= 0.0 &&
           step > 0.0 && range / step <= 100.0;
  }

  static bool candidateIsDistinct(const Pose2D &left, const Pose2D &right,
                                  const MatchConfig &config) {
    return std::hypot(left.x - right.x, left.y - right.y) >=
               config.ambiguity_distinct_xy_m ||
           std::fabs(normalizeYaw(left.yaw - right.yaw)) >=
               config.ambiguity_distinct_yaw_rad;
  }

  static Pose2D composePose(const Pose2D &left, const Pose2D &right) {
    const double cosine = std::cos(left.yaw);
    const double sine = std::sin(left.yaw);
    return Pose2D(left.x + cosine * right.x - sine * right.y,
                  left.y + sine * right.x + cosine * right.y,
                  normalizeYaw(left.yaw + right.yaw));
  }

  bool gridSearch(const ScanBatch &batch, const Pose2D &center,
                  const Pose2D &prior, const MatchConfig &config,
                  double xy_range_m, double xy_step_m, double yaw_range_rad,
                  double yaw_step_rad, const CandidateFilter &candidate_filter,
                  const ProgressCallback &progress_callback,
                  std::vector<Candidate> &candidates, Candidate &best) const {
    const int xy_steps = static_cast<int>(std::ceil(xy_range_m / xy_step_m));
    const int yaw_steps =
        static_cast<int>(std::ceil(yaw_range_rad / yaw_step_rad));
    std::size_t visited_candidates = 0;
    for (int yaw_index = -yaw_steps; yaw_index <= yaw_steps; ++yaw_index) {
      for (int y_index = -xy_steps; y_index <= xy_steps; ++y_index) {
        for (int x_index = -xy_steps; x_index <= xy_steps; ++x_index) {
          // 64 个栅格通常只需数毫秒；既限制回调饥饿，又避免每个候选都进入
          // ROS 回调队列。首个候选前也会执行一次，允许上层立即取消搜索。
          if ((visited_candidates++ % 64U) == 0U && progress_callback &&
              !progress_callback()) {
            return false;
          }
          Candidate candidate;
          candidate.pose =
              Pose2D(center.x + static_cast<double>(x_index) * xy_step_m,
                     center.y + static_cast<double>(y_index) * xy_step_m,
                     normalizeYaw(center.yaw + static_cast<double>(yaw_index) *
                                                   yaw_step_rad));
          if (candidate_filter && !candidate_filter(candidate.pose)) {
            continue;
          }
          candidate.score = score(batch, candidate.pose, config);
          if (!candidate.score.valid) {
            continue;
          }
          const double translation_from_prior = std::hypot(
              candidate.pose.x - prior.x, candidate.pose.y - prior.y);
          const double yaw_from_prior =
              std::fabs(normalizeYaw(candidate.pose.yaw - prior.yaw));
          candidate.ranking_cost =
              candidate.score.objective +
              config.translation_prior_weight * translation_from_prior +
              config.yaw_prior_weight * yaw_from_prior;
          candidates.push_back(candidate);
          if (!best.score.valid || candidate.ranking_cost < best.ranking_cost) {
            best = candidate;
          }
        }
      }
    }
    return true;
  }

  double distanceAt(double world_x, double world_y) const {
    const double delta_x = world_x - map_.info.origin.position.x;
    const double delta_y = world_y - map_.info.origin.position.y;
    const double local_x =
        map_origin_cosine_ * delta_x + map_origin_sine_ * delta_y;
    const double local_y =
        -map_origin_sine_ * delta_x + map_origin_cosine_ * delta_y;
    const int cell_x = static_cast<int>(
        std::floor(local_x / static_cast<double>(map_.info.resolution)));
    const int cell_y = static_cast<int>(
        std::floor(local_y / static_cast<double>(map_.info.resolution)));
    if (cell_x < 0 || cell_y < 0 ||
        cell_x >= static_cast<int>(map_.info.width) ||
        cell_y >= static_cast<int>(map_.info.height)) {
      return distance_cap_m_;
    }
    const std::size_t index =
        static_cast<std::size_t>(cell_y) * map_.info.width +
        static_cast<std::size_t>(cell_x);
    if (map_.data[index] < 0 || !std::isfinite(distance_field_[index])) {
      return distance_cap_m_;
    }
    return std::min(distance_cap_m_, distance_field_[index]);
  }

  bool ready_ = false;
  int occupied_threshold_ = 50;
  double distance_cap_m_ = 0.40;
  double map_origin_yaw_ = 0.0;
  double map_origin_cosine_ = 1.0;
  double map_origin_sine_ = 0.0;
  nav_msgs::OccupancyGrid map_;
  std::vector<double> distance_field_;
};

} // namespace restaurant_localization

#endif // RESTAURANT_3D_CLEAN_LOCALIZATION_MATCHER_HPP_
