#include "rm27_backend/loop_anchor.hpp"

#include <cmath>
#include <sstream>
#include <stdexcept>

namespace rm27_backend {
LoopAnchor::LoopAnchor(LoopAnchorConfig c, std::string mode)
    : config_(c), mode_(mode.empty() ? "loop" : std::move(mode)) {
  for (double v : {c.translation_std, c.rotation_std, c.max_startup_offset,
                   c.jump_translation, c.jump_rotation, c.reset_max_speed,
                   c.reset_max_angular_speed, c.reset_max_offset, c.reset_max_gap})
    if (!std::isfinite(v) || v <= 0)
      throw std::invalid_argument("invalid loop anchor limits");
}
void LoopAnchor::setStartup(const Pose &map_base) {
  if (!validPose(map_base))
    throw std::invalid_argument("invalid startup pose");
  startup_ = map_base;
  identity_odom_startup_ = false;
  reason_ = "waiting for startup pose anchor";
}
void LoopAnchor::setIdentityOdomStartup() {
  startup_.reset();
  identity_odom_startup_ = true;
  reason_ = "waiting for odometry frame TF";
}
PosePrior LoopAnchor::prior(const Pose &map_imu) const {
  PosePrior p;
  p.pose = map_imu;
  p.covariance.setZero();
  p.covariance.diagonal().head<3>().setConstant(config_.translation_std *
                                                config_.translation_std);
  p.covariance.diagonal().tail<3>().setConstant(config_.rotation_std *
                                                config_.rotation_std);
  return p;
}
/// 连续锚与人工锚优先于出生锚；身份不符的待用锚说明前端已重置，直接作废。
std::optional<PosePrior>
LoopAnchor::firstPrior(const Frame &f, const std::optional<Pose> &world_base) {
  pending_source_.clear();
  if (pending_ && pending_->map_base) {
    // 暖重置续接：新身份首帧须同样静止、靠近新原点，且与重置前末帧间隔有限。
    if (f.identity == pending_->identity)
      return std::nullopt;  // 旧身份迟到帧不触发
    const double gap = (f.stamp_ns - pending_->stamp_ns) * 1e-9;
    if (gap < 0 || gap > config_.reset_max_gap ||
        f.odom.translation().norm() > config_.reset_max_offset ||
        f.body_velocity.norm() > config_.reset_max_speed) {
      std::ostringstream text;
      text << "warm reset continuity rejected (gap " << gap << " s, offset "
           << f.odom.translation().norm() << " m); waiting for /initialpose";
      reason_ = text.str();
      pending_.reset();
      return std::nullopt;
    }
    if (!world_base) {
      reason_ = "warm reset continuity waiting for source-time base TF";
      return std::nullopt;
    }
    const Pose map_imu = *pending_->map_base * world_base->inverse() * f.odom;
    pending_.reset();
    if (!validPose(map_imu)) {
      reason_ = "invalid warm reset anchor; waiting for /initialpose";
      return std::nullopt;
    }
    pending_source_ = "stationary frontend reset continuity";
    return prior(map_imu);
  }
  if (pending_ && pending_->identity != f.identity) {
    reason_ = pending_->source +
              " anchor discarded: frontend identity changed; waiting for /initialpose";
    pending_.reset();
  }
  if (pending_) {
    const Pose map_imu = pending_->map_world * f.odom;
    if (!validPose(map_imu)) {
      pending_.reset();
      reason_ = "invalid pending anchor";
      return std::nullopt;
    }
    pending_source_ = pending_->source;
    pending_.reset();
    return prior(map_imu);
  }
  if (startup_) {
    if (f.identity.epoch != 0) {
      startup_.reset();
      reason_ = "startup pose unusable after frontend reset; waiting for /initialpose";
      return std::nullopt;
    }
    if (f.odom.translation().norm() > config_.max_startup_offset) {
      startup_.reset();
      reason_ = "frontend moved before startup anchor; waiting for /initialpose";
      return std::nullopt;
    }
    if (!world_base) {
      reason_ = "waiting for startup source-time base TF";
      return std::nullopt;
    }
    const Pose map_imu = *startup_ * world_base->inverse() * f.odom;
    if (!validPose(map_imu)) {
      reason_ = "invalid startup anchor";
      return std::nullopt;
    }
    startup_.reset();
    pending_source_ = "startup pose";
    return prior(map_imu);
  }
  if (identity_odom_startup_) {
    if (!world_base) {
      reason_ = "waiting for source-time odom TF";
      return std::nullopt;
    }
    const Pose map_imu = world_base->inverse() * f.odom;
    if (!validPose(map_imu)) {
      reason_ = "invalid odometry anchor";
      return std::nullopt;
    }
    identity_odom_startup_ = false;
    pending_source_ = "identity map->odom";
    return prior(map_imu);
  }
  // 保留更具体的失败原因（例如前端重置、出生锚作废）；只替换正常运行或初始的描述。
  const std::string anchored_prefix = mode_ + " anchored";
  if (reason_.rfind(anchored_prefix, 0) == 0 || reason_.rfind("loop correction", 0) == 0)
    reason_ = mode_ + " anchor lost; waiting for /initialpose";
  else if (reason_ == "waiting for anchor")
    reason_ = "no startup pose; waiting for /initialpose";
  return std::nullopt;
}
void LoopAnchor::committed(std::uint64_t segment) {
  anchored_segment_ = segment;
  ever_anchored_ = true;
  ++generation_;
  reason_ = mode_ + " anchored by " +
            (pending_source_.empty() ? std::string("anchor") : pending_source_) +
            " (not map-verified)";
}
void LoopAnchor::continuity(const Identity &identity, const Pose &map_world) {
  if (!validPose(map_world))
    return;
  pending_ = Pending{identity, map_world, "continuity"};
  reason_ = "graph segment restarted; continuity anchor pending";
}
void LoopAnchor::manual(const Identity &identity, const Pose &map_world) {
  if (!validPose(map_world))
    throw std::invalid_argument("invalid manual anchor");
  pending_ = Pending{identity, map_world, "manual /initialpose"};
  startup_.reset();
  identity_odom_startup_ = false;
  reason_ = "manual anchor pending";
}
bool LoopAnchor::frontendReset(const Identity &previous, const Pose &map_base,
                               std::int64_t last_stamp_ns, double speed,
                               double angular_speed) {
  if (!validPose(map_base) || !std::isfinite(speed) || !std::isfinite(angular_speed))
    return false;
  if (speed > config_.reset_max_speed || angular_speed > config_.reset_max_angular_speed) {
    std::ostringstream text;
    text << "frontend reset while moving (" << speed << " m/s, "
         << angular_speed * 180. / M_PI << " deg/s); waiting for /initialpose";
    reason_ = text.str();
    pending_.reset();
    return false;
  }
  pending_ = Pending{previous, Pose::Identity(), "warm reset", map_base, last_stamp_ns};
  reason_ = "frontend reset while stationary; continuity anchor pending";
  return true;
}
bool LoopAnchor::correction(const Pose &before, const Pose &after) {
  const Pose delta = before.inverse() * after;
  if (delta.translation().norm() <= config_.jump_translation &&
      angle(delta) <= config_.jump_rotation)
    return false;
  ++generation_;
  std::ostringstream text;
  text << "loop correction jump " << delta.translation().norm()
       << " m; downstream must replan";
  reason_ = text.str();
  return true;
}
} // namespace rm27_backend
