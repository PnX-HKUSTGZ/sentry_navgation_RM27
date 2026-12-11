#include "rm27_backend/loop_anchor.hpp"
#include "relocalization_manager/measurement.hpp"
#include <gtest/gtest.h>
#include <limits>

using namespace rm27_backend;
namespace {
Pose pose(double x, double y, double z, double yaw) {
  return poseFromVector({x, y, z, 0., 0., yaw});
}
Frame frame(std::uint64_t epoch, const Pose &odom, const std::string &instance = "A") {
  Frame f;
  f.identity = {instance, epoch};
  f.sequence = 1;
  f.stamp_ns = 1000;
  f.odom = odom;
  return f;
}
void expectPose(const Pose &a, const Pose &b) {
  EXPECT_TRUE(a.matrix().isApprox(b.matrix(), 1e-9)) << a.matrix() << "\n vs \n" << b.matrix();
}
} // namespace

// 出生锚：首段图建在 map 系，且同刻底盘在 map 中恰好位于配置的出生位姿。
TEST(LoopAnchor, StartupPoseDefinesMapFrame) {
  LoopAnchor anchor;
  const Pose map_base = pose(-11.7, 3.1, .08, .3);
  anchor.setStartup(map_base);
  const Pose world_imu = pose(.05, -.02, .3, .01);   // 前端刚启动，IMU 相对 camera_init 小位移
  const Pose base_imu = pose(.1, 0., .3, 0.);         // 杆臂：base←imu
  const Pose world_base = world_imu * base_imu.inverse();
  const auto f = frame(0, world_imu);
  EXPECT_FALSE(anchor.firstPrior(f, std::nullopt));  // 同刻 TF 未到齐：等待，不消耗出生锚
  EXPECT_TRUE(anchor.startupPending());
  const auto prior = anchor.firstPrior(f, world_base);
  ASSERT_TRUE(prior);
  expectPose(prior->pose * base_imu.inverse(), map_base);
  EXPECT_FALSE(anchor.startupPending());
  EXPECT_FALSE(anchor.anchored(0));
  anchor.committed(0);
  EXPECT_TRUE(anchor.anchored(0));
  EXPECT_FALSE(anchor.anchored(1));  // 断段后新段不继承锚
  EXPECT_EQ(anchor.generation(), 1u);
  EXPECT_NE(anchor.reason().find("startup pose"), std::string::npos);
  EXPECT_NE(anchor.reason().find("not map-verified"), std::string::npos);
}

// 前端已重置或已明显移动时，出生位姿不再代表当前底盘，必须作废而不是错误锚定。
TEST(LoopAnchor, StartupRejectedAfterResetOrMotion) {
  LoopAnchor reset;
  reset.setStartup(pose(1, 2, 0, 0));
  EXPECT_FALSE(reset.firstPrior(frame(1, Pose::Identity()), Pose::Identity()));
  EXPECT_FALSE(reset.startupPending());
  EXPECT_NE(reset.reason().find("/initialpose"), std::string::npos);

  LoopAnchor moved;
  moved.setStartup(pose(1, 2, 0, 0));
  EXPECT_FALSE(moved.firstPrior(frame(0, pose(3, 0, 0, 0)), Pose::Identity()));
  EXPECT_FALSE(moved.startupPending());
  EXPECT_FALSE(moved.firstPrior(frame(0, Pose::Identity()), Pose::Identity()));
}

// 图异常后的连续锚只在同一前端身份下使用；前端重置后作废。
TEST(LoopAnchor, ContinuityRequiresSameIdentity) {
  LoopAnchor anchor;
  anchor.setStartup(Pose::Identity());
  ASSERT_TRUE(anchor.firstPrior(frame(0, Pose::Identity()), Pose::Identity()));
  anchor.committed(0);
  const Pose map_world = pose(2, -1, 0, .5);
  anchor.continuity({"A", 0}, map_world);
  const Pose odom = pose(4, 1, 0, -.2);
  const auto prior = anchor.firstPrior(frame(0, odom), std::nullopt);
  ASSERT_TRUE(prior);
  expectPose(prior->pose, map_world * odom);
  anchor.committed(1);
  EXPECT_TRUE(anchor.anchored(1));
  EXPECT_EQ(anchor.generation(), 2u);

  anchor.continuity({"A", 0}, map_world);
  EXPECT_FALSE(anchor.firstPrior(frame(1, odom), std::nullopt));
  EXPECT_NE(anchor.reason().find("identity changed"), std::string::npos);
  EXPECT_FALSE(anchor.firstPrior(frame(1, odom), std::nullopt));
  EXPECT_NE(anchor.reason().find("/initialpose"), std::string::npos);
}

// 人工位姿覆盖未使用的出生锚，并按同刻 map←world 换算。
TEST(LoopAnchor, ManualOverridesStartup) {
  LoopAnchor anchor;
  anchor.setStartup(pose(9, 9, 0, 0));
  const Pose map_world = pose(-3, 4, 0, 1.);
  anchor.manual({"A", 2}, map_world);
  EXPECT_FALSE(anchor.startupPending());
  const Pose odom = pose(1, 1, 0, .1);
  const auto prior = anchor.firstPrior(frame(2, odom), std::nullopt);
  ASSERT_TRUE(prior);
  expectPose(prior->pose, map_world * odom);
  anchor.committed(5);
  EXPECT_NE(anchor.reason().find("manual"), std::string::npos);
  EXPECT_THROW(anchor.manual({"A", 2}, Pose(Eigen::Matrix4d::Zero())), std::invalid_argument);
}

// 小幅回环修正保持代次，超限跳变递增代次以强制下游重新规划。
TEST(LoopAnchor, LargeCorrectionBumpsGeneration) {
  LoopAnchorConfig c;
  c.jump_translation = .3;
  LoopAnchor anchor(c);
  const Pose before = pose(1, 1, 0, 0);
  EXPECT_FALSE(anchor.correction(before, pose(1.2, 1, 0, .05)));
  EXPECT_EQ(anchor.generation(), 0u);
  EXPECT_TRUE(anchor.correction(before, pose(1.5, 1, 0, 0)));
  EXPECT_TRUE(anchor.correction(before, pose(1, 1, 0, .5)));
  EXPECT_EQ(anchor.generation(), 2u);
}

TEST(LoopAnchor, RejectsInvalidLimits) {
  LoopAnchorConfig c;
  c.translation_std = 0;
  EXPECT_THROW(LoopAnchor{c}, std::invalid_argument);
}

namespace {
Frame moving(std::uint64_t epoch, const Pose &odom, std::int64_t stamp_ns, double speed = 0.) {
  Frame f = frame(epoch, odom);
  f.stamp_ns = stamp_ns;
  f.body_velocity = Eigen::Vector3d(speed, 0, 0);
  return f;
}
} // namespace

// 静止暖重置：新前端世界系原点改变，但底盘在 map 中保持重置前的可信位姿。
TEST(LoopAnchor, StationaryFrontendResetKeepsMapPose) {
  LoopAnchor anchor;
  const Pose map_base = pose(4., -2., .08, .7);
  ASSERT_TRUE(anchor.frontendReset({"A", 0}, map_base, 1000, .01, .01));
  EXPECT_TRUE(anchor.needsWorldBase());
  const Pose base_imu = pose(.1, 0., .3, 0.);
  const Pose world_imu = pose(.02, .01, 0., -.4);  // 新 epoch：Point-LIO 原点即初始化时 IMU，航向任意
  const Pose world_base = world_imu * base_imu.inverse();
  const auto f = moving(1, world_imu, 2000000000);
  EXPECT_FALSE(anchor.firstPrior(moving(0, world_imu, 1500), world_base));  // 旧身份迟到帧不触发
  EXPECT_FALSE(anchor.firstPrior(f, std::nullopt));                         // 等待同刻 TF
  const auto prior = anchor.firstPrior(f, world_base);
  ASSERT_TRUE(prior);
  expectPose(prior->pose * base_imu.inverse(), map_base);
  anchor.committed(3);
  EXPECT_NE(anchor.reason().find("stationary frontend reset"), std::string::npos);
}

// 重置前在移动或原地旋转：不续接，等待人工位姿。
TEST(LoopAnchor, MovingOrSpinningResetIsNotContinued) {
  LoopAnchor moving_anchor;
  EXPECT_FALSE(moving_anchor.frontendReset({"A", 0}, Pose::Identity(), 0, 1.2, 0.));
  EXPECT_NE(moving_anchor.reason().find("while moving"), std::string::npos);
  EXPECT_FALSE(moving_anchor.firstPrior(moving(1, Pose::Identity(), 1), Pose::Identity()));
  LoopAnchor spinning;
  EXPECT_FALSE(spinning.frontendReset({"A", 0}, Pose::Identity(), 0, 0., 1.0));
  EXPECT_FALSE(spinning.frontendReset({"A", 0}, Pose::Identity(), 0, 0.,
                                      std::numeric_limits<double>::infinity()));
}

// 新身份首帧已离开新原点、仍在运动或间隔过长时作废暖重置锚。
TEST(LoopAnchor, WarmResetRejectsMotionAfterReset) {
  for (const auto &f : {moving(1, pose(.5, 0, 0, 0), 1000000000),
                        moving(1, Pose::Identity(), 1000000000, .3),
                        moving(1, Pose::Identity(), 30000000000)}) {
    LoopAnchor anchor;
    ASSERT_TRUE(anchor.frontendReset({"A", 0}, Pose::Identity(), 0, 0., 0.));
    EXPECT_FALSE(anchor.firstPrior(f, Pose::Identity()));
    EXPECT_NE(anchor.reason().find("rejected"), std::string::npos);
    EXPECT_FALSE(anchor.needsWorldBase());
  }
}


// 纯里程计导航默认 map←odom = I：不依赖出生点与 epoch==0，且支持人工 /initialpose 重锚。
TEST(LoopAnchor, OdometryIdentityStartupDefinesMapFromOdom) {
  LoopAnchor anchor({}, "odometry");
  anchor.setIdentityOdomStartup();
  EXPECT_TRUE(anchor.startupPending());
  EXPECT_FALSE(anchor.needsWorldBase());
  EXPECT_TRUE(anchor.needsWorldOdom());

  const Pose world_odom = pose(0.2, -0.1, 0.05, 0.4);
  const Pose world_imu = pose(3.5, 1.2, 0.2, -0.3);  // 即使已移动超过 max_startup_offset 或 epoch>0 仍可建立 map→odom=I
  const auto f = frame(2, world_imu);
  EXPECT_FALSE(anchor.firstPrior(f, std::nullopt));
  EXPECT_TRUE(anchor.startupPending());

  const auto prior = anchor.firstPrior(f, world_odom);
  ASSERT_TRUE(prior);
  // map_odom = estimated * f.odom^{-1} * world_odom = Identity
  expectPose(prior->pose * f.odom.inverse() * world_odom, Pose::Identity());
  EXPECT_FALSE(anchor.startupPending());
  EXPECT_FALSE(anchor.needsWorldOdom());
  anchor.committed(0);
  EXPECT_TRUE(anchor.anchored(0));
  EXPECT_NE(anchor.reason().find("odometry anchored by identity map->odom"), std::string::npos);

  // 后续可通过 RViz /initialpose 重新锚定到地图指定位姿
  const Pose manual_map_world = pose(5.0, -2.0, 0.0, 1.1);
  anchor.manual({"A", 2}, manual_map_world);
  const auto manual_prior = anchor.firstPrior(f, std::nullopt);
  ASSERT_TRUE(manual_prior);
  expectPose(manual_prior->pose, manual_map_world * world_imu);
}
