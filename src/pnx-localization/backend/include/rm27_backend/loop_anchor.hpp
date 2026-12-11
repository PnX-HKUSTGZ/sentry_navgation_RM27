#pragma once

#include "rm27_backend/types.hpp"
#include <optional>
#include <string>

namespace rm27_backend {
/// 回环导航模式的锚点参数；标准差描述锚点本身的不确定度，跳变门限控制下游重规划。
struct LoopAnchorConfig {
  double translation_std = .05;        // 锚点平移标准差，m
  double rotation_std = .0174532925;   // 锚点旋转标准差，rad
  double max_startup_offset = 1.;      // 出生锚允许的前端已移动距离，m
  double jump_translation = .5;        // 单次回环修正后输出跳变上限，m
  double jump_rotation = .1745329252;  // 单次回环修正后输出转角上限，rad
  double reset_max_speed = .05;        // 暖重置续接：重置前线速度上限，m/s
  double reset_max_angular_speed = .0872664626;  // 重置前角速度上限，rad/s（防原地旋转）
  double reset_max_offset = .2;        // 新 epoch 首帧相对新原点的位移上限，m
  double reset_max_gap = 10.;          // 重置前末帧与新 epoch 首帧的源时间间隔上限，s
};

/// 方案 A：用已知出生位姿把首段图建在 map 系，回环只抑制漂移。
/// 锚有四种来源：出生位姿（仅首个 epoch==0 段、前端尚未明显移动时用一次）、
/// 同一前端身份下后端图异常后的连续锚、前端重置前后都静止时的暖重置续接、人工 /initialpose。
/// 没有锚的段不得建图或授予导航许可。
/// 所有锚都未经地图几何验证；它们只把 map 系定义为“出生点所在坐标”，不等同于全局定位。
class LoopAnchor {
public:
  explicit LoopAnchor(LoopAnchorConfig config = {}, std::string mode = "loop");
  /// 配置出生位姿 map←base_footprint；未调用则只能依赖默认里程计原点或人工位姿。
  void setStartup(const Pose &map_base);
  /// 纯里程计导航默认以首段同刻 map←odom = I 建立 map 系（无需预先填写出生点）。
  void setIdentityOdomStartup();
  /// 出生锚或暖重置锚待用时，调用方需要提供同刻 world←base。
  bool needsWorldBase() const {
    return startup_.has_value() || (pending_ && pending_->map_base);
  }
  /// 纯里程计默认锚待用时，调用方需要提供同刻 world←odom。
  bool needsWorldOdom() const { return identity_odom_startup_; }
  bool startupPending() const { return startup_.has_value() || identity_odom_startup_; }
  /// 为新段首个关键帧生成 map 系先验；没有可用锚时返回空并更新原因。
  /// world_base 为同刻前端世界系←底盘，仅出生锚使用。
  std::optional<PosePrior> firstPrior(const Frame &frame,
                                      const std::optional<Pose> &world_base);
  /// 带先验的首帧成功入图后登记该段为已锚定，并递增输出代次。
  void committed(std::uint64_t segment);
  /// 当前图段是否由本类锚定。
  bool anchored(std::uint64_t segment) const {
    return anchored_segment_ && *anchored_segment_ == segment;
  }
  /// 后端图异常断段时调用：前端坐标仍连续，沿用最后可信 map←world。
  void continuity(const Identity &identity, const Pose &map_world);
  /// 人工位姿已换算为同刻 map←world；下一个同身份新段首帧使用。
  void manual(const Identity &identity, const Pose &map_world);
  /// 前端身份变化（重置/重启）时调用：重置前最后可信 map←base 及其源时间、重置前实测线/角速度。
  /// 仅在重置前静止时登记暖重置锚；新身份首帧还须静止且靠近新原点，否则作废并等待人工位姿。
  /// 返回是否已登记。
  bool frontendReset(const Identity &previous, const Pose &map_base,
                     std::int64_t last_stamp_ns, double speed, double angular_speed);
  /// 比较回环提交前后的最新估计；跳变超限时递增代次并返回 true。
  bool correction(const Pose &before, const Pose &after);
  std::uint64_t generation() const { return generation_; }
  bool everAnchored() const { return ever_anchored_; }
  const std::string &reason() const { return reason_; }

private:
  struct Pending {
    Identity identity;  // 连续/人工锚：须与新段同身份；暖重置锚：重置前身份，新段须不同
    Pose map_world;
    std::string source;
    std::optional<Pose> map_base;  // 暖重置锚：重置前最后可信 map←base
    std::int64_t stamp_ns = 0;     // 暖重置锚：重置前末帧源时间
  };
  PosePrior prior(const Pose &map_imu) const;
  LoopAnchorConfig config_;
  std::string mode_ = "loop";
  std::optional<Pose> startup_;
  bool identity_odom_startup_ = false;
  std::optional<Pending> pending_;
  std::optional<std::uint64_t> anchored_segment_;
  std::string pending_source_, reason_ = "waiting for anchor";
  std::uint64_t generation_ = 0;
  bool ever_anchored_ = false;
};
} // namespace rm27_backend
