#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <action_msgs/msg/goal_status_array.hpp>
#include <atomic>
#include <mbf_simple_core/simple_plan_refiner.hpp>
#include <mbf_simple_core/simple_planner.hpp>
#include <mbf_simple_nav/simple_navigation_server.hpp>
#include <mbf_test_utility/robot_simulator.hpp>
#include <optional>
#include <thread>
#include <rclcpp_action/client.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/create_timer_ros.hpp>
#include <tf2_ros/transform_listener.hpp>

using namespace ::testing;

// A server as downstream packages implement it. The test calls initializeServerComponents() itself, which usually
// happens at the end of the constructor.
class CustomNavigationServer : public mbf_abstract_nav::AbstractNavigationServer
{
public:
  CustomNavigationServer(const TFPtr & tf_listener_ptr, const rclcpp::Node::SharedPtr & node)
  : AbstractNavigationServer(tf_listener_ptr, node, std::make_unique<mbf_simple_nav::SimplePluginFactorySet>()) {}
};

/*
 * Tests integration of move base simple nav modules (and, by extension, the abstract nav modules).
 *
 * The test consists of two nodes:
 *   - The simple nav server node, to which we send action goals during the tests (just like users would do)
 *   - The robot simulator node, which publishes TFs and receives cmd_vel data to move it around
 *
 * In addition, the test uses test plugins that have a very basic implementation of the respective action.
 */
struct SimpleNavIntegrationTest : public Test
{
protected:
  SimpleNavIntegrationTest()
  : default_node_options_(rclcpp::NodeOptions()
      .append_parameter_override("global_frame", "odom")
      .append_parameter_override("odom_topic", "") // disable warning
      .append_parameter_override("planners", std::vector<std::string> {"test_planner"})
      .append_parameter_override("test_planner.type", "mbf_simple_nav/TestPlanner")
      .append_parameter_override("plan_refiners", std::vector<std::string> {"test_plan_refiner"})
      .append_parameter_override("test_plan_refiner.type", "mbf_simple_nav/TestPlanRefiner")
      .append_parameter_override("controllers", std::vector<std::string> {"test_controller"})
      .append_parameter_override("test_controller.type", "mbf_simple_nav/TestController")
      .append_parameter_override("recovery_behaviors", std::vector<std::string> {"test_recovery"})
      .append_parameter_override("test_recovery.type", "mbf_simple_nav/TestRecovery")
      .append_parameter_override("test_recovery.sim_server", "/robot_simulator"))
  {
  }

  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    executor_ptr_ = std::make_unique<rclcpp::executors::MultiThreadedExecutor>();
    robot_sim_node_ptr_ = std::make_shared<mbf_test_utility::RobotSimulator>(
      "robot_simulator",
      rclcpp::NodeOptions().arguments({"--ros-args", "-r", "~/cmd_vel:=/simple_nav/cmd_vel"})); // connect cmd_vel to simple_nav publisher
    executor_ptr_->add_node(robot_sim_node_ptr_);
    // node with simple navigation server will be added later, in a method called from the individual test functions (to allow for setting parameter overrides)

    get_path_goal_.planner = "test_planner";
    get_path_goal_.use_start_pose = true;
    get_path_goal_.start_pose.header.frame_id = "odom";
    // start pose starts at position [0,0,0]
    get_path_goal_.target_pose.header.frame_id = "odom";
    get_path_goal_.target_pose.pose.position.x = 0.7;
    get_path_goal_.target_pose.pose.position.y = -1.3;

    exe_path_goal_.controller = "test_controller";
    exe_path_goal_.angle_tolerance = 0.1;
    exe_path_goal_.dist_tolerance = 0.05;
    exe_path_goal_.tolerance_from_action = true;
    exe_path_goal_.path.header.frame_id = "odom";
    exe_path_goal_.path.poses.push_back(get_path_goal_.start_pose);
    exe_path_goal_.path.poses.push_back(get_path_goal_.target_pose);

    refine_path_goal_.refiner = "test_plan_refiner";
    refine_path_goal_.path.header.frame_id = "odom";
    refine_path_goal_.path.poses = exe_path_goal_.path.poses;

    recovery_goal_.behavior = "test_recovery";
  }

  // Call this manually at the beginning of each test.
  // Allows setting parameter overrides via NodeOptions (mirrors behavior of how parameters are loaded from yaml via
  // launch file for example)
  // Set use_custom_server to true to test a CustomNavigationServer that is not initialized yet.
  void initRosNode(rclcpp::NodeOptions node_options, bool use_custom_server = false)
  {
    nav_server_node_ptr_ =
      std::make_shared<rclcpp::Node>("simple_nav", "", node_options);

    tf_buffer_ptr_ = std::make_shared<tf2_ros::Buffer>(nav_server_node_ptr_->get_clock());
    tf_buffer_ptr_->setCreateTimerInterface(
      std::make_shared<tf2_ros::CreateTimerROS>(
        robot_sim_node_ptr_->get_node_base_interface(),
        robot_sim_node_ptr_->get_node_timers_interface()));
    tf_listener_ptr_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_ptr_);

    if (use_custom_server) {
      nav_server_ptr_ = std::make_shared<CustomNavigationServer>(tf_buffer_ptr_, nav_server_node_ptr_);
    } else {
      nav_server_ptr_ = std::make_shared<mbf_simple_nav::SimpleNavigationServer>(tf_buffer_ptr_, nav_server_node_ptr_);
    }
    action_client_get_path_ptr_ = rclcpp_action::create_client<mbf_msgs::action::GetPath>(
      nav_server_node_ptr_,
      "simple_nav/get_path");
    action_client_refine_path_ptr_ = rclcpp_action::create_client<mbf_msgs::action::RefinePath>(
      nav_server_node_ptr_,
      "simple_nav/refine_path");
    action_client_exe_path_ptr_ = rclcpp_action::create_client<mbf_msgs::action::ExePath>(
      nav_server_node_ptr_,
      "simple_nav/exe_path");
    action_client_recovery_ptr_ = rclcpp_action::create_client<mbf_msgs::action::Recovery>(
      nav_server_node_ptr_,
      "simple_nav/recovery");
    action_client_move_base_ptr_ = rclcpp_action::create_client<mbf_msgs::action::MoveBase>(
      nav_server_node_ptr_,
      "simple_nav/move_base");
    executor_ptr_->add_node(nav_server_node_ptr_);
    executor_thread_ptr_ = std::make_unique<std::thread>([&]{executor_ptr_->spin();}); // while the executor is multithreaded, we want our main thread to run the tests and not have to spin the nodes
    // wait until at least one transform is published by the robot simulator (and fail if that does not happen within 50ms)
    // this avoids flaky test (TF error: Lookup would require extrapolation into the past) that occurs when the sim executor thread no runtime before the nav server requests the robot's current pose (with t=node->now()).
    ASSERT_TRUE(
      wait_until_future_complete(
        tf_buffer_ptr_->waitForTransform(
          "base_link", "odom",
          tf2::TimePointZero, std::chrono::milliseconds(50),
          [](const tf2_ros::TransformStampedFuture &){})));
  }

  // Helper function that runs execution until given future completes. Returns false if future didn't return in time.
  // Suggested use: ASSERT_TRUE(wait_until_future_complete(...)) to abort the test if something goes wrong with completing the future.
  template<typename FutureT>
  bool wait_until_future_complete(const FutureT & future)
  {
    return future.wait_for(std::chrono::seconds(5)) == std::future_status::ready;
  }

  void stopExecutor()
  {
    executor_ptr_->cancel();
    if (executor_thread_ptr_ && executor_thread_ptr_->joinable()) {
      executor_thread_ptr_->join();
    }
  }

  void TearDown() override
  {
    // Stop the executor first. Otherwise, its threads might still use the nodes while we destruct them.
    stopExecutor();
    // nav_server needs to be destructed before we can call rclcpp::shutdown.
    // Otherwise, we might still have goal handles that crash when they reach their terminal state, because the goal doesn't exist at the lower rcl layer.
    nav_server_ptr_.reset();
    nav_server_node_ptr_.reset();
    robot_sim_node_ptr_.reset();
    rclcpp::shutdown();
  }

  std::shared_ptr<mbf_abstract_nav::AbstractNavigationServer> nav_server_ptr_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_ptr_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_ptr_;
  rclcpp::Node::SharedPtr nav_server_node_ptr_;
  rclcpp::Node::SharedPtr robot_sim_node_ptr_;
  std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> executor_ptr_;
  std::unique_ptr<std::thread> executor_thread_ptr_;

  // default parameterization for the tests
  const rclcpp::NodeOptions default_node_options_;

  // action clients and goals:
  std::shared_ptr<rclcpp_action::Client<mbf_msgs::action::GetPath>> action_client_get_path_ptr_;
  mbf_msgs::action::GetPath::Goal get_path_goal_;
  std::shared_ptr<rclcpp_action::Client<mbf_msgs::action::RefinePath>>
  action_client_refine_path_ptr_;
  mbf_msgs::action::RefinePath::Goal refine_path_goal_;
  std::shared_ptr<rclcpp_action::Client<mbf_msgs::action::ExePath>> action_client_exe_path_ptr_;
  mbf_msgs::action::ExePath::Goal exe_path_goal_;
  std::shared_ptr<rclcpp_action::Client<mbf_msgs::action::Recovery>> action_client_recovery_ptr_;
  mbf_msgs::action::Recovery::Goal recovery_goal_;
  std::shared_ptr<rclcpp_action::Client<mbf_msgs::action::MoveBase>> action_client_move_base_ptr_;
};

TEST_F(SimpleNavIntegrationTest, rejectsGetPathGoalWhenNoPluginIsLoaded)
{
  initRosNode(rclcpp::NodeOptions()); // node options without any parameter -> no plugins configured
  const auto goal_handle = action_client_get_path_ptr_->async_send_goal(get_path_goal_);
  ASSERT_TRUE(wait_until_future_complete(goal_handle));
  EXPECT_THAT(goal_handle.get(), IsNull()); // goal rejection is expressed by returning a nullptr (by rclcpp_action client)
}

TEST_F(SimpleNavIntegrationTest, rejectsExePathGoalWhenNoPluginIsLoaded)
{
  initRosNode(rclcpp::NodeOptions());
  const auto goal_handle = action_client_exe_path_ptr_->async_send_goal(exe_path_goal_);
  ASSERT_TRUE(wait_until_future_complete(goal_handle));
  EXPECT_THAT(goal_handle.get(), IsNull());
}

TEST_F(SimpleNavIntegrationTest, rejectsRefinePathGoalWhenNoPluginIsLoaded)
{
  initRosNode(rclcpp::NodeOptions());
  const auto goal_handle = action_client_refine_path_ptr_->async_send_goal(refine_path_goal_);
  ASSERT_TRUE(wait_until_future_complete(goal_handle));
  EXPECT_THAT(goal_handle.get(), IsNull());
}

TEST_F(SimpleNavIntegrationTest, rejectsRecoveryGoalWhenNoPluginIsLoaded)
{
  initRosNode(rclcpp::NodeOptions());
  const auto goal_handle = action_client_recovery_ptr_->async_send_goal(recovery_goal_);
  ASSERT_TRUE(wait_until_future_complete(goal_handle));
  EXPECT_THAT(goal_handle.get(), IsNull());
}

TEST_F(SimpleNavIntegrationTest, acceptsGetPathGoalAfterLoadingTestPlugins)
{
  initRosNode(default_node_options_);
  const auto goal_handle = action_client_get_path_ptr_->async_send_goal(get_path_goal_);
  ASSERT_TRUE(wait_until_future_complete(goal_handle));
  EXPECT_THAT(goal_handle.get(), NotNull()); // goal was not rejected
}

TEST_F(SimpleNavIntegrationTest, acceptsExePathGoalAfterLoadingTestPlugins)
{
  initRosNode(default_node_options_);
  const auto goal_handle = action_client_exe_path_ptr_->async_send_goal(exe_path_goal_);
  ASSERT_TRUE(wait_until_future_complete(goal_handle));
  EXPECT_THAT(goal_handle.get(), NotNull());
  // wait for goal completion before destructing the test fixture to save time during testing, even though it's not part of this test:
  // otherwise, depending on the execution order, the exe_path action execution thread might wait 3sec for a tf that won't come, because the robot sim node is already gone.
  wait_until_future_complete(action_client_exe_path_ptr_->async_get_result(goal_handle.get()));
}

TEST_F(SimpleNavIntegrationTest, acceptsRefinePathGoalAfterLoadingTestPlugins)
{
  initRosNode(default_node_options_);
  const auto goal_handle = action_client_refine_path_ptr_->async_send_goal(refine_path_goal_);
  ASSERT_TRUE(wait_until_future_complete(goal_handle));
  EXPECT_THAT(goal_handle.get(), NotNull());
  wait_until_future_complete(action_client_refine_path_ptr_->async_get_result(goal_handle.get()));
}

TEST_F(SimpleNavIntegrationTest, acceptsRecoveryGoalAfterLoadingTestPlugins)
{
  initRosNode(default_node_options_);
  const auto goal_handle = action_client_recovery_ptr_->async_send_goal(recovery_goal_);
  ASSERT_TRUE(wait_until_future_complete(goal_handle));
  EXPECT_THAT(goal_handle.get(), NotNull());
  wait_until_future_complete(action_client_recovery_ptr_->async_get_result(goal_handle.get()));
}

TEST_F(SimpleNavIntegrationTest, getPathReturnsPlan)
{
  initRosNode(default_node_options_);
  const auto goal_handle = action_client_get_path_ptr_->async_send_goal(get_path_goal_);
  ASSERT_TRUE(wait_until_future_complete(goal_handle));
  const auto future_result = action_client_get_path_ptr_->async_get_result(goal_handle.get());
  ASSERT_TRUE(wait_until_future_complete(future_result));
  const mbf_msgs::action::GetPath::Result::SharedPtr result_ptr = future_result.get().result;
  EXPECT_EQ(result_ptr->outcome, mbf_msgs::action::GetPath::Result::SUCCESS);
  EXPECT_EQ(result_ptr->path.poses[0], get_path_goal_.start_pose);
  EXPECT_EQ(result_ptr->path.poses[result_ptr->path.poses.size() - 1], get_path_goal_.target_pose);
}

TEST_F(SimpleNavIntegrationTest, refinePathReturnsRefinedPlan)
{
  initRosNode(default_node_options_);
  const auto goal_handle = action_client_refine_path_ptr_->async_send_goal(refine_path_goal_);
  ASSERT_TRUE(wait_until_future_complete(goal_handle));
  const auto future_result = action_client_refine_path_ptr_->async_get_result(goal_handle.get());
  ASSERT_TRUE(wait_until_future_complete(future_result));
  const mbf_msgs::action::RefinePath::Result::SharedPtr result_ptr = future_result.get().result;
  EXPECT_EQ(result_ptr->outcome, mbf_msgs::action::RefinePath::Result::SUCCESS);
  EXPECT_EQ(result_ptr->refined_path.poses, refine_path_goal_.path.poses);
  EXPECT_EQ(result_ptr->final_position_error, 0.0);
  EXPECT_EQ(result_ptr->final_orientation_error, 0.0);
  EXPECT_EQ(result_ptr->path_length_ratio, 1.0);
}

TEST_F(SimpleNavIntegrationTest, exePathReachesTheGoal)
{
  initRosNode(default_node_options_);

  // start exe path action, then wait until it finishes
  const auto goal_handle = action_client_exe_path_ptr_->async_send_goal(exe_path_goal_);
  ASSERT_TRUE(wait_until_future_complete(goal_handle));
  const auto future_result = action_client_exe_path_ptr_->async_get_result(goal_handle.get());
  ASSERT_TRUE(wait_until_future_complete(future_result));
  const mbf_msgs::action::ExePath::Result::SharedPtr result_ptr = future_result.get().result;

  // check that the action succeeded and that the robot actually arrived at the chosen goal location
  EXPECT_EQ(result_ptr->outcome, mbf_msgs::action::ExePath::Result::SUCCESS);
  EXPECT_LE(result_ptr->dist_to_goal, exe_path_goal_.dist_tolerance);
  const geometry_msgs::msg::TransformStamped trf_odom_baseLink = tf_buffer_ptr_->lookupTransform(
    "odom",
    "base_link",
    tf2::TimePointZero);
  const auto & robot_position = trf_odom_baseLink.transform.translation;
  const auto & goal_position = exe_path_goal_.path.poses.back().pose.position;
  EXPECT_NEAR(robot_position.x, goal_position.x, exe_path_goal_.dist_tolerance);
  EXPECT_NEAR(robot_position.y, goal_position.y, exe_path_goal_.dist_tolerance);
}

TEST_F(SimpleNavIntegrationTest, recoveryTriggersBehavior)
{
  initRosNode(default_node_options_);

  robot_sim_node_ptr_->set_parameter(rclcpp::Parameter("is_robot_stuck", true));
  ASSERT_TRUE(robot_sim_node_ptr_->get_parameter("is_robot_stuck").as_bool());

  // start recovery action, then wait until it finishes
  const auto goal_handle = action_client_recovery_ptr_->async_send_goal(recovery_goal_);
  ASSERT_TRUE(wait_until_future_complete(goal_handle));
  const auto future_result = action_client_recovery_ptr_->async_get_result(goal_handle.get());
  ASSERT_TRUE(wait_until_future_complete(future_result));
  const mbf_msgs::action::Recovery::Result::SharedPtr result_ptr = future_result.get().result;

  // check that the action succeeded and that the robot actually got unstuck
  EXPECT_EQ(result_ptr->outcome, mbf_msgs::action::Recovery::Result::SUCCESS);
  EXPECT_FALSE(robot_sim_node_ptr_->get_parameter("is_robot_stuck").as_bool());
}

TEST_F(SimpleNavIntegrationTest, moveBaseActionReachesTheGoal)
{
  initRosNode(default_node_options_);

  mbf_msgs::action::MoveBase::Goal move_base_goal;
  move_base_goal.target_pose.header.frame_id = "odom";
  move_base_goal.target_pose.header.stamp = robot_sim_node_ptr_->now();
  move_base_goal.target_pose.pose.position.x = -3.2;
  move_base_goal.target_pose.pose.position.y = 0.8;
  const auto goal_handle = action_client_move_base_ptr_->async_send_goal(move_base_goal);
  ASSERT_TRUE(wait_until_future_complete(goal_handle));
  const auto future_result = action_client_move_base_ptr_->async_get_result(goal_handle.get());
  ASSERT_TRUE(wait_until_future_complete(future_result));
  const mbf_msgs::action::MoveBase::Result::SharedPtr result_ptr = future_result.get().result;

  // check that the action succeeded, that the robot got unstuck and ended up at the target_pose
  EXPECT_EQ(result_ptr->outcome, mbf_msgs::action::MoveBase::Result::SUCCESS);
  const geometry_msgs::msg::TransformStamped trf_odom_baseLink = tf_buffer_ptr_->lookupTransform(
    "odom",
    "base_link",
    tf2::TimePointZero);
  const auto & robot_position = trf_odom_baseLink.transform.translation;
  const auto & goal_position = move_base_goal.target_pose.pose.position;
  EXPECT_NEAR(robot_position.x, goal_position.x, 0.05);
  EXPECT_NEAR(robot_position.y, goal_position.y, 0.05);
}

TEST_F(SimpleNavIntegrationTest, actionServersNotAvailableBeforeInitialization)
{
  initRosNode(default_node_options_, true);
  constexpr auto timeout = std::chrono::milliseconds(200);
  EXPECT_FALSE(action_client_get_path_ptr_->wait_for_action_server(timeout));
  EXPECT_FALSE(action_client_refine_path_ptr_->wait_for_action_server(timeout));
  EXPECT_FALSE(action_client_exe_path_ptr_->wait_for_action_server(timeout));
  EXPECT_FALSE(action_client_recovery_ptr_->wait_for_action_server(timeout));
  EXPECT_FALSE(action_client_move_base_ptr_->wait_for_action_server(timeout));

  nav_server_ptr_->initializeServerComponents();
  constexpr auto start_timeout = std::chrono::seconds(2);
  EXPECT_TRUE(action_client_get_path_ptr_->wait_for_action_server(start_timeout));
  EXPECT_TRUE(action_client_refine_path_ptr_->wait_for_action_server(start_timeout));
  EXPECT_TRUE(action_client_exe_path_ptr_->wait_for_action_server(start_timeout));
  EXPECT_TRUE(action_client_recovery_ptr_->wait_for_action_server(start_timeout));
  EXPECT_TRUE(action_client_move_base_ptr_->wait_for_action_server(start_timeout));

  // the custom server has loaded the simple plugins
  const auto goal_handle = action_client_get_path_ptr_->async_send_goal(get_path_goal_);
  ASSERT_TRUE(wait_until_future_complete(goal_handle));
  EXPECT_THAT(goal_handle.get(), NotNull());
}

TEST_F(SimpleNavIntegrationTest, startActionServersTwiceIsHarmless)
{
  initRosNode(default_node_options_);
  EXPECT_NO_THROW(nav_server_ptr_->startActionServers());
  const auto goal_handle = action_client_get_path_ptr_->async_send_goal(get_path_goal_);
  ASSERT_TRUE(wait_until_future_complete(goal_handle));
  EXPECT_THAT(goal_handle.get(), NotNull());
}

// Regression tests: destructing the server while goals are running must not crash (#413)
struct SimpleNavDestructionTest : public SimpleNavIntegrationTest
{
protected:
  void startEndlessMoveBaseGoal()
  {
    initRosNode(default_node_options_);
    robot_sim_node_ptr_->set_parameter(rclcpp::Parameter("is_robot_stuck", true)); // never reaches the goal

    mbf_msgs::action::MoveBase::Goal move_base_goal;
    move_base_goal.target_pose = get_path_goal_.target_pose;
    const auto goal_handle = action_client_move_base_ptr_->async_send_goal(move_base_goal);
    ASSERT_TRUE(wait_until_future_complete(goal_handle));
    ASSERT_THAT(goal_handle.get(), NotNull());
    std::this_thread::sleep_for(std::chrono::milliseconds(200)); // let move_base proceed to exe_path
  }
};

TEST_F(SimpleNavDestructionTest, destructsWhileMoveBaseGoalIsRunning)
{
  startEndlessMoveBaseGoal();
  // the server is destructed in TearDown()
}

TEST_F(SimpleNavDestructionTest, destructsAfterShutdownWhileMoveBaseGoalIsRunning)
{
  startEndlessMoveBaseGoal();
  stopExecutor(); // the robot simulator cannot handle a shutdown while it is running
  rclcpp::shutdown(); // as with Ctrl+C: the context is already shut down when the server is destructed in TearDown()
}

// Regression test: move_base must fall back to the loaded recovery behaviors if the goal specifies none (#397)
TEST_F(SimpleNavIntegrationTest, moveBaseActionUsesLoadedRecoveryBehaviorsWhenStuck)
{
  // let exe_path fail with OSCILLATION quickly, so that move_base triggers recovery
  initRosNode(rclcpp::NodeOptions(default_node_options_).append_parameter_override("oscillation_timeout", 0.5));
  robot_sim_node_ptr_->set_parameter(rclcpp::Parameter("is_robot_stuck", true));

  mbf_msgs::action::MoveBase::Goal move_base_goal; // recovery_behaviors left empty on purpose
  move_base_goal.target_pose.header.frame_id = "odom";
  move_base_goal.target_pose.header.stamp = robot_sim_node_ptr_->now();
  move_base_goal.target_pose.pose.position.x = -3.2;
  move_base_goal.target_pose.pose.position.y = 0.8;
  const auto goal_handle = action_client_move_base_ptr_->async_send_goal(move_base_goal);
  ASSERT_TRUE(wait_until_future_complete(goal_handle));
  const auto future_result = action_client_move_base_ptr_->async_get_result(goal_handle.get());
  ASSERT_TRUE(wait_until_future_complete(future_result));

  EXPECT_EQ(future_result.get().result->outcome, mbf_msgs::action::MoveBase::Result::SUCCESS);
  EXPECT_FALSE(robot_sim_node_ptr_->get_parameter("is_robot_stuck").as_bool());
}

// Regression tests: move_base must apply its parameters at startup and replan while following a path (#402)
struct SimpleNavReplanningTest : public SimpleNavIntegrationTest
{
protected:
  void initReplanningTest(rclcpp::NodeOptions node_options)
  {
    initRosNode(
      node_options
      .append_parameter_override("planner_frequency", 10.0)
      .append_parameter_override("recovery_enabled", false));
    exe_path_status_sub_ = robot_sim_node_ptr_->create_subscription<action_msgs::msg::GoalStatusArray>(
      "/simple_nav/exe_path/_action/status", rclcpp::QoS(10).transient_local(),
      [this](const action_msgs::msg::GoalStatusArray::ConstSharedPtr msg) {
        exe_path_goal_count_ = msg->status_list.size();
      });
    robot_sim_node_ptr_->set_parameter(rclcpp::Parameter("is_robot_stuck", true)); // keeps exe_path running
    move_base_goal_.target_pose = get_path_goal_.target_pose;
  }

  rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr exe_path_status_sub_;
  std::atomic<size_t> exe_path_goal_count_{0}; // every new plan is a new goal
  mbf_msgs::action::MoveBase::Goal move_base_goal_;
};

TEST_F(SimpleNavReplanningTest, moveBaseReplansForEveryGoal)
{
  initReplanningTest(default_node_options_);
  for (const double goal_x : {1.0, -1.0}) {
    robot_sim_node_ptr_->set_parameter(rclcpp::Parameter("is_robot_stuck", true));
    const size_t previous_count = exe_path_goal_count_;
    move_base_goal_.target_pose.pose.position.x = goal_x;
    const auto goal_handle = action_client_move_base_ptr_->async_send_goal(move_base_goal_);
    ASSERT_TRUE(wait_until_future_complete(goal_handle));
    std::this_thread::sleep_for(std::chrono::seconds(1));
    EXPECT_GE(exe_path_goal_count_, previous_count + 3);

    robot_sim_node_ptr_->set_parameter(rclcpp::Parameter("is_robot_stuck", false));
    const auto future_result = action_client_move_base_ptr_->async_get_result(goal_handle.get());
    ASSERT_TRUE(wait_until_future_complete(future_result));
    EXPECT_EQ(future_result.get().result->outcome, mbf_msgs::action::MoveBase::Result::SUCCESS);
  }
}

TEST_F(SimpleNavReplanningTest, moveBaseAppliesOscillationTimeoutAtStartup)
{
  initReplanningTest(
    rclcpp::NodeOptions(default_node_options_)
    .append_parameter_override("oscillation_timeout", 0.5)
    .append_parameter_override("oscillation_angle", 0.0)); // disables the oscillation detection of exe_path
  const auto goal_handle = action_client_move_base_ptr_->async_send_goal(move_base_goal_);
  ASSERT_TRUE(wait_until_future_complete(goal_handle));
  const auto future_result = action_client_move_base_ptr_->async_get_result(goal_handle.get());
  ASSERT_TRUE(wait_until_future_complete(future_result));
  EXPECT_EQ(future_result.get().result->outcome, mbf_msgs::action::MoveBase::Result::OSCILLATION);

  // no replanning after move_base gave up
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  const size_t final_count = exe_path_goal_count_;
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  EXPECT_EQ(exe_path_goal_count_, final_count);
}

// TODO(2.0.0): remove the following plugins and tests together with initialize(name, node_handle)
struct PlannerWithoutInitialize : public mbf_simple_core::SimplePlanner
{
  uint32_t makePlan(
    const geometry_msgs::msg::PoseStamped &, const geometry_msgs::msg::PoseStamped &, double,
    std::vector<geometry_msgs::msg::PoseStamped> &, double &, std::string &) override {return 0;}
  bool cancel() override {return true;}
};

struct PlannerWithDeprecatedInitialize : public PlannerWithoutInitialize
{
  void initialize(const std::string name, const rclcpp::Node::SharedPtr &) override {name_ = name;}
  std::string name_;
};

struct PlanRefinerWithoutInitialize : public mbf_simple_core::SimplePlanRefiner
{
  uint32_t applyRefinement(
    const std::vector<geometry_msgs::msg::PoseStamped> &, std::vector<geometry_msgs::msg::PoseStamped> &,
    float &, float &, float &, std::string &) override {return 0;}
  bool cancel() override {return true;}
};

struct PlanRefinerWithDeprecatedInitialize : public PlanRefinerWithoutInitialize
{
  void initialize(const std::string name, const rclcpp::Node::SharedPtr &) override {name_ = name;}
  std::string name_;
};

// Plugins that only override initialize(name, node_handle) must still be initialized
TEST(DeprecatedInitializeTest, isStillCalled)
{
  PlannerWithDeprecatedInitialize planner;
  static_cast<mbf_simple_core::SimplePlanner &>(planner).initialize("planner", nullptr, nullptr);
  EXPECT_EQ(planner.name_, "planner");

  PlanRefinerWithDeprecatedInitialize plan_refiner;
  static_cast<mbf_simple_core::SimplePlanRefiner &>(plan_refiner).initialize("refiner", nullptr, nullptr);
  EXPECT_EQ(plan_refiner.name_, "refiner");
}

TEST(DeprecatedInitializeTest, throwsIfNoInitializeIsOverridden)
{
  PlannerWithoutInitialize planner;
  EXPECT_THROW(planner.initialize("planner", nullptr, nullptr), std::logic_error);

  PlanRefinerWithoutInitialize plan_refiner;
  EXPECT_THROW(plan_refiner.initialize("refiner", nullptr, nullptr), std::logic_error);
}
