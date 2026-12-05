// ProgressRecoveryNode with stand-in children: the navigation always fails (paths blocked
// again and again) and each recovery succeeds and moves the vehicle a given distance towards
// the goal. The budget of recoveries is renewed only by progress.
#include <gtest/gtest.h>

#include <memory>
#include <string>

#include <behaviortree_cpp/bt_factory.h>
#include <rclcpp/rclcpp.hpp>

#include "uav_nav_msgs/msg/controller_state.hpp"
#include "uav_navigator/bt_nodes.hpp"

using uav_nav_msgs::msg::ControllerState;

namespace
{

const char * kTree = R"(
<root BTCPP_format="4" main_tree_to_execute="T">
  <BehaviorTree ID="T">
    <ProgressRecoveryNode number_of_retries="6" progress_distance="1.0"
                          goal="{goal}" controller_state="{controller_state}">
      <Navigate/>
      <Recover/>
    </ProgressRecoveryNode>
  </BehaviorTree>
</root>)";

struct Run
{
  BT::NodeStatus status;
  int recoveries;
};

// Each recovery moves the vehicle `step` metres towards the goal 20 m away; the navigation
// succeeds once `succeed_after` recoveries have run (0: never).
Run fly(double step, int succeed_after = 0)
{
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<uav_navigator::ProgressRecoveryNode>("ProgressRecoveryNode");
  int recoveries = 0;
  ControllerState state;
  state.position.x = 0.0;
  factory.registerSimpleAction("Navigate", [&](BT::TreeNode &) {
      return succeed_after > 0 && recoveries >= succeed_after ?
             BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    });
  auto tree = std::make_shared<BT::Tree>();
  factory.registerSimpleAction("Recover", [&](BT::TreeNode &) {
      ++recoveries;
      state.position.x += step;
      tree->rootBlackboard()->set<ControllerState>("controller_state", state);
      return BT::NodeStatus::SUCCESS;
    });
  *tree = factory.createTreeFromText(kTree);
  geometry_msgs::msg::Point goal;
  goal.x = 20.0;
  tree->rootBlackboard()->set<geometry_msgs::msg::Point>("goal", goal);
  tree->rootBlackboard()->set<ControllerState>("controller_state", state);
  const BT::NodeStatus status = tree->tickOnce();
  return {status, recoveries};
}

}  // namespace

TEST(ProgressRecoveryNode, NoProgressRunsOutAfterTheRetries)
{
  const auto r = fly(0.0);
  EXPECT_EQ(r.status, BT::NodeStatus::FAILURE);
  EXPECT_EQ(r.recoveries, 6);
}

TEST(ProgressRecoveryNode, LessProgressThanProgressDistanceDoesNotRenew)
{
  // 6 recoveries bring it 0.6 m closer: not enough.
  const auto r = fly(0.1);
  EXPECT_EQ(r.status, BT::NodeStatus::FAILURE);
  EXPECT_EQ(r.recoveries, 6);
}

TEST(ProgressRecoveryNode, MovingAwayDoesNotRenew)
{
  const auto r = fly(-1.5);
  EXPECT_EQ(r.status, BT::NodeStatus::FAILURE);
  EXPECT_EQ(r.recoveries, 6);
}

TEST(ProgressRecoveryNode, ProgressRenewsTheBudget)
{
  // 1.5 m closer with every recovery: the leg goes on past 6 and reaches its goal.
  const auto r = fly(1.5, 10);
  EXPECT_EQ(r.status, BT::NodeStatus::SUCCESS);
  EXPECT_EQ(r.recoveries, 10);
}

TEST(ProgressRecoveryNode, ProgressRunsOutOnceThereIsNoneLeftToMake)
{
  // Every renewal needs a new closest approach: past the goal (20 m at 1.5 m a recovery)
  // there is none, and it ends.
  const auto r = fly(1.5);
  EXPECT_EQ(r.status, BT::NodeStatus::FAILURE);
  EXPECT_GT(r.recoveries, 6);
  EXPECT_LT(r.recoveries, 40);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int rc = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return rc;
}
