/*
 *  Copyright 2018, Magazino GmbH, Sebastian Pütz, Jorge Santos Simón
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *  1. Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *
 *  2. Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *
 *  3. Neither the name of the copyright holder nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 *  abstract_navigation_server.cpp
 *
 *  authors:
 *    Sebastian Pütz <spuetz@uni-osnabrueck.de>
 *    Jorge Santos Simón <santos@magazino.eu>
 *
 */

#include <algorithm>

#include <nav_msgs/msg/path.hpp>

#include "mbf_abstract_nav/abstract_navigation_server.h"

namespace mbf_abstract_nav
{

using namespace std::placeholders;

AbstractNavigationServer::AbstractNavigationServer(
  const TFPtr & tf_listener_ptr,
  const rclcpp::Node::SharedPtr & node,
  AbstractPluginFactorySet::Ptr plugin_factory_set)
: plugin_factory_set_(std::move(plugin_factory_set)), tf_listener_ptr_(tf_listener_ptr), node_(node),
  planner_plugin_manager_("planners",
    std::bind(&AbstractNavigationServer::loadPlannerPlugin, this, _1),
    std::bind(&AbstractNavigationServer::initializePlannerPlugin, this, _1, _2),
    node),
  plan_refiner_plugin_manager_("plan_refiners",
    std::bind(&AbstractNavigationServer::loadPlanRefinerPlugin, this, _1),
    std::bind(&AbstractNavigationServer::initializePlanRefinerPlugin, this, _1, _2),
    node),
  controller_plugin_manager_("controllers",
    std::bind(&AbstractNavigationServer::loadControllerPlugin, this, _1),
    std::bind(&AbstractNavigationServer::initializeControllerPlugin, this, _1, _2),
    node),
  recovery_plugin_manager_("recovery_behaviors",
    std::bind(&AbstractNavigationServer::loadRecoveryPlugin, this, _1),
    std::bind(&AbstractNavigationServer::initializeRecoveryPlugin, this, _1, _2),
    node)
{
  node_->declare_parameter<std::string>("global_frame", "map");
  node_->declare_parameter<std::string>("odom_frame", "odom");
  node_->declare_parameter<std::string>("robot_frame", "base_link");
  node_->declare_parameter<double>("tf_timeout", 3.0);
  node_->declare_parameter<std::string>("odom_topic", "~/odom");

  double tf_timeout_s;
  node_->get_parameter("tf_timeout", tf_timeout_s);
  node_->get_parameter("global_frame", global_frame_);
  node_->get_parameter("odom_frame", odom_frame_);
  node_->get_parameter("robot_frame", robot_frame_);

  robot_info_ = std::make_shared<mbf_utility::RobotInformation>(
    node, tf_listener_ptr, global_frame_, odom_frame_, robot_frame_,
    rclcpp::Duration::from_seconds(tf_timeout_s),
    node_->get_parameter("odom_topic").as_string());
  controller_action_ = std::make_shared<ControllerAction>(node, name_action_exe_path, robot_info_);
  planner_action_ = std::make_shared<PlannerAction>(node, name_action_get_path, robot_info_);
  plan_refiner_action_ = std::make_shared<PlanRefinerAction>(
    node, name_action_refine_path,
    robot_info_);
  recovery_action_ = std::make_shared<RecoveryAction>(node, name_action_recovery, robot_info_);
  move_base_action_ = std::make_shared<MoveBaseAction>(
    node, name_action_move_base, robot_info_,
    recovery_plugin_manager_.getLoadedNames());
  goal_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>("~/current_goal", 1);

  // init cmd_vel publisher for the robot velocity
  vel_pub_ = node_->create_publisher<geometry_msgs::msg::TwistStamped>("~/cmd_vel", 1);

  action_server_get_path_ptr_ = rclcpp_action::create_server<mbf_msgs::action::GetPath>(
    node_,
    name_action_get_path,
    std::bind(&mbf_abstract_nav::AbstractNavigationServer::handleGoalGetPath, this, _1, _2),
    std::bind(&mbf_abstract_nav::AbstractNavigationServer::cancelActionGetPath, this, _1),
    std::bind(&mbf_abstract_nav::AbstractNavigationServer::callActionGetPath, this, _1));

  action_server_refine_path_ptr_ = rclcpp_action::create_server<mbf_msgs::action::RefinePath>(
    node_,
    name_action_refine_path,
    std::bind(&mbf_abstract_nav::AbstractNavigationServer::handleGoalRefinePath, this, _1, _2),
    std::bind(&mbf_abstract_nav::AbstractNavigationServer::cancelActionRefinePath, this, _1),
    std::bind(&mbf_abstract_nav::AbstractNavigationServer::callActionRefinePath, this, _1));

  action_server_exe_path_ptr_ = rclcpp_action::create_server<mbf_msgs::action::ExePath>(
    node_,
    name_action_exe_path,
    std::bind(&mbf_abstract_nav::AbstractNavigationServer::handleGoalExePath, this, _1, _2),
    std::bind(&mbf_abstract_nav::AbstractNavigationServer::cancelActionExePath, this, _1),
    std::bind(&mbf_abstract_nav::AbstractNavigationServer::callActionExePath, this, _1));

  action_server_recovery_ptr_ = rclcpp_action::create_server<mbf_msgs::action::Recovery>(
    node_,
    name_action_recovery,
    std::bind(&mbf_abstract_nav::AbstractNavigationServer::handleGoalRecovery, this, _1, _2),
    std::bind(&mbf_abstract_nav::AbstractNavigationServer::cancelActionRecovery, this, _1),
    std::bind(&mbf_abstract_nav::AbstractNavigationServer::callActionRecovery, this, _1));

  action_server_move_base_ptr_ = rclcpp_action::create_server<mbf_msgs::action::MoveBase>(
    node_,
    name_action_move_base,
    std::bind(&mbf_abstract_nav::AbstractNavigationServer::handleGoalMoveBase, this, _1, _2),
    std::bind(&mbf_abstract_nav::AbstractNavigationServer::cancelActionMoveBase, this, _1),
    std::bind(&mbf_abstract_nav::AbstractNavigationServer::callActionMoveBase, this, _1));

  // Done here, because node_ and tf_listener_ptr_ are only usable once all members are initialized.
  if (plugin_factory_set_)
  {
    plugin_factory_set_->setInitializers(tf_listener_ptr_, node_);
  }
}

void AbstractNavigationServer::initializeServerComponents()
{
  planner_plugin_manager_.loadPlugins();
  plan_refiner_plugin_manager_.loadPlugins();
  controller_plugin_manager_.loadPlugins();
  recovery_plugin_manager_.loadPlugins();
}

mbf_abstract_core::AbstractPlanner::Ptr AbstractNavigationServer::loadPlannerPlugin(const std::string & planner_type)
{
  return createWithPluginFactories(&AbstractPluginFactorySet::getPlannerPluginFactories, planner_type, "planner");
}

bool AbstractNavigationServer::initializePlannerPlugin(const std::string & name,
                                                       const mbf_abstract_core::AbstractPlanner::Ptr & planner_ptr)
{
  return initializeWithPluginFactories(&AbstractPluginFactorySet::getPlannerPluginFactories, name, planner_ptr,
                                       "planner");
}

mbf_abstract_core::AbstractPlanRefiner::Ptr AbstractNavigationServer::loadPlanRefinerPlugin(
    const std::string & plan_refiner_type)
{
  return createWithPluginFactories(&AbstractPluginFactorySet::getPlanRefinerPluginFactories, plan_refiner_type,
                                   "plan refiner");
}

bool AbstractNavigationServer::initializePlanRefinerPlugin(
    const std::string & name, const mbf_abstract_core::AbstractPlanRefiner::Ptr & plan_refiner_ptr)
{
  return initializeWithPluginFactories(&AbstractPluginFactorySet::getPlanRefinerPluginFactories, name,
                                       plan_refiner_ptr, "plan refiner");
}

mbf_abstract_core::AbstractController::Ptr AbstractNavigationServer::loadControllerPlugin(
    const std::string & controller_type)
{
  return createWithPluginFactories(&AbstractPluginFactorySet::getControllerPluginFactories, controller_type,
                                   "controller");
}

bool AbstractNavigationServer::initializeControllerPlugin(
    const std::string & name, const mbf_abstract_core::AbstractController::Ptr & controller_ptr)
{
  return initializeWithPluginFactories(&AbstractPluginFactorySet::getControllerPluginFactories, name,
                                       controller_ptr, "controller");
}

mbf_abstract_core::AbstractRecovery::Ptr AbstractNavigationServer::loadRecoveryPlugin(
    const std::string & recovery_type)
{
  return createWithPluginFactories(&AbstractPluginFactorySet::getRecoveryPluginFactories, recovery_type,
                                   "recovery behavior");
}

bool AbstractNavigationServer::initializeRecoveryPlugin(
    const std::string & name, const mbf_abstract_core::AbstractRecovery::Ptr & behavior_ptr)
{
  return initializeWithPluginFactories(&AbstractPluginFactorySet::getRecoveryPluginFactories, name, behavior_ptr,
                                       "recovery behavior");
}

template<typename I>
I AbstractNavigationServer::createWithPluginFactories(FactoryListGetter<I> get_plugin_factories,
                                                      const std::string & type, const std::string & kind)
{
  if (!plugin_factory_set_)
  {
    RCLCPP_FATAL_STREAM(node_->get_logger(), "Cannot load the " << type << " " << kind
                        << ": no plugin factory set given and load method not overridden");
    return nullptr;
  }

  for (auto * plugin_factory : (plugin_factory_set_.get()->*get_plugin_factories)())
  {
    const auto declared = plugin_factory->getDeclaredClasses();
    if (std::find(declared.begin(), declared.end(), type) == declared.end())
    {
      continue;
    }

    try
    {
      I plugin_ptr = plugin_factory->createSharedInstance(type);
      if (plugin_ptr)
      {
        RCLCPP_INFO_STREAM(node_->get_logger(), "Loaded " << kind << " plugin " << type);
      }
      return plugin_ptr;
    }
    catch (const std::exception & ex)
    {
      RCLCPP_FATAL_STREAM(node_->get_logger(), "Failed to create the " << type << " " << kind << ": " << ex.what());
      return nullptr;
    }
  }

  RCLCPP_FATAL_STREAM(node_->get_logger(), "No plugin factory declares the " << kind << " type " << type);
  return nullptr;
}

template<typename I>
bool AbstractNavigationServer::initializeWithPluginFactories(FactoryListGetter<I> get_plugin_factories,
                                                             const std::string & name, const I & plugin_ptr,
                                                             const std::string & kind)
{
  if (plugin_factory_set_)
  {
    for (auto * plugin_factory : (plugin_factory_set_.get()->*get_plugin_factories)())
    {
      if (plugin_factory->tryInitialize(name, plugin_ptr))
      {
        RCLCPP_DEBUG_STREAM(node_->get_logger(), "Initialized " << kind << " \"" << name << "\"");
        return true;
      }
    }
  }

  RCLCPP_ERROR_STREAM(node_->get_logger(), "Failed to initialize " << kind << " \"" << name
                      << "\": no plugin factory matches its type or has an initializer set.");
  return false;
}

AbstractNavigationServer::~AbstractNavigationServer()
{
  // Loaded plugins are held by the action in which they are used and by their plugin manager. They must be
  // released before plugin_factory_set_ (e.g. pluginlib::ClassLoaders) is destructed. plugin_factory_set_ is
  // declared first and thus destructed last anyway; releasing the plugins here explicitly keeps this independent
  // of the declaration order.
  planner_action_.reset();
  plan_refiner_action_.reset();
  controller_action_.reset();
  recovery_action_.reset();
  planner_plugin_manager_.clearPlugins();
  plan_refiner_plugin_manager_.clearPlugins();
  controller_plugin_manager_.clearPlugins();
  recovery_plugin_manager_.clearPlugins();
}

template<typename T>
rclcpp_action::GoalResponse handleGoalHelper(
  const std::string & plugin_name_from_goal,
  const mbf_abstract_nav::AbstractPluginManager<T> & plugin_manager, rclcpp::Logger logger)
{
  std::string plugin_name;
  if (!plugin_manager.getLoadedNames().empty()) {
    plugin_name =
      plugin_name_from_goal.empty() ? plugin_manager.getLoadedNames().front() :
      plugin_name_from_goal;
  } else {
    RCLCPP_WARN_STREAM(logger, "Rejecting goal: No plugins loaded at all!");
    return rclcpp_action::GoalResponse::REJECT;
  }

  if (plugin_manager.hasPlugin(plugin_name)) {
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  } else {
    RCLCPP_ERROR_STREAM(
      logger,
      "Rejecting goal: No plugin loaded with the given name \"" << plugin_name_from_goal <<
        "\"!");
    return rclcpp_action::GoalResponse::REJECT;
  }
}

rclcpp_action::GoalResponse AbstractNavigationServer::handleGoalGetPath(
  const rclcpp_action::GoalUUID & uuid, mbf_msgs::action::GetPath::Goal::ConstSharedPtr goal)
{
  return handleGoalHelper(goal->planner, planner_plugin_manager_, rclcpp::get_logger("get_path"));
}

rclcpp_action::GoalResponse AbstractNavigationServer::handleGoalRefinePath(
  const rclcpp_action::GoalUUID & uuid, mbf_msgs::action::RefinePath::Goal::ConstSharedPtr goal)
{
  return handleGoalHelper(
    goal->refiner, plan_refiner_plugin_manager_,
    rclcpp::get_logger("refine_path"));
}

rclcpp_action::GoalResponse AbstractNavigationServer::handleGoalExePath(
  const rclcpp_action::GoalUUID & uuid, mbf_msgs::action::ExePath::Goal::ConstSharedPtr goal)
{
  return handleGoalHelper(
    goal->controller, controller_plugin_manager_,
    rclcpp::get_logger("exe_path"));
}


rclcpp_action::GoalResponse AbstractNavigationServer::handleGoalRecovery(
  const rclcpp_action::GoalUUID & uuid, mbf_msgs::action::Recovery::Goal::ConstSharedPtr goal)
{
  return handleGoalHelper(goal->behavior, recovery_plugin_manager_, rclcpp::get_logger("recovery"));
}

void AbstractNavigationServer::callActionGetPath(ServerGoalHandleGetPathPtr goal_handle)
{
  const mbf_msgs::action::GetPath::Goal & goal = *(goal_handle->get_goal().get());
  const geometry_msgs::msg::Point & p = goal.target_pose.pose.position;
  const std::string planner_name =
    goal.planner.empty() ? planner_plugin_manager_.getLoadedNames().front() : goal.planner;

  mbf_abstract_core::AbstractPlanner::Ptr planner_plugin = planner_plugin_manager_.getPlugin(
    planner_name);
  RCLCPP_DEBUG_STREAM(
    rclcpp::get_logger(
      "get_path"), "Start action \"get_path\" using planner \"" << planner_name
                                                                << "\" of type \"" << planner_plugin_manager_.getType(
      planner_name) << "\"");


  if (planner_plugin) {
    mbf_abstract_nav::AbstractPlannerExecution::Ptr planner_execution =
      newPlannerExecution(planner_name, planner_plugin);

    //start another planning action
    planner_action_->start(goal_handle, planner_execution);
  } else {
    mbf_msgs::action::GetPath::Result::SharedPtr result =
      std::make_shared<mbf_msgs::action::GetPath::Result>();
    result->outcome = mbf_msgs::action::GetPath::Result::INTERNAL_ERROR;
    result->message = "Internal Error: \"planner_plugin\" pointer should not be a null pointer!";
    RCLCPP_FATAL_STREAM(rclcpp::get_logger("get_path"), result->message);
    goal_handle->abort(result);
  }
}

rclcpp_action::CancelResponse AbstractNavigationServer::cancelActionGetPath(
  ServerGoalHandleGetPathPtr goal_handle)
{
  RCLCPP_INFO_STREAM(rclcpp::get_logger("get_path"), "Cancel action \"get_path\"");
  return rclcpp_action::CancelResponse::ACCEPT; // returning ACCEPT here will change the goal_handle state via rclcpp_action code. The planner_action reacts on that change and will stop execution and cancel the action
}

void AbstractNavigationServer::callActionRefinePath(ServerGoalHandleRefinePathPtr goal_handle)
{
  const mbf_msgs::action::RefinePath::Goal & goal = *(goal_handle->get_goal().get());

  const std::string refiner_name =
    goal.refiner.empty() ? plan_refiner_plugin_manager_.getLoadedNames().front() : goal.refiner;

  mbf_abstract_core::AbstractPlanRefiner::Ptr plan_refiner_plugin =
    plan_refiner_plugin_manager_.getPlugin(refiner_name);
  RCLCPP_DEBUG_STREAM(
    rclcpp::get_logger(
      "refine_path"), "Start action \"refine_path\" using refiner \"" << refiner_name
                                                                      << "\" of type \"" << plan_refiner_plugin_manager_.getType(
      refiner_name) << "\"");

  if (plan_refiner_plugin) {
    mbf_abstract_nav::AbstractPlanRefinerExecution::Ptr plan_refiner_execution =
      newPlanRefinerExecution(refiner_name, plan_refiner_plugin);

    // starts another plan refiner action
    plan_refiner_action_->start(goal_handle, plan_refiner_execution);
  } else {
    mbf_msgs::action::RefinePath::Result::SharedPtr result =
      std::make_shared<mbf_msgs::action::RefinePath::Result>();
    result->outcome = mbf_msgs::action::RefinePath::Result::INTERNAL_ERROR;
    result->message =
      "Internal Error: \"plan_refiner_plugin\" pointer should not be a null pointer!";
    RCLCPP_FATAL_STREAM(rclcpp::get_logger("refine_path"), result->message);
    goal_handle->abort(result);
  }
}

rclcpp_action::CancelResponse AbstractNavigationServer::cancelActionRefinePath(
  ServerGoalHandleRefinePathPtr goal_handle)
{
  RCLCPP_INFO_STREAM(rclcpp::get_logger("refine_path"), "Cancel action \"refine_path\"");
  return rclcpp_action::CancelResponse::ACCEPT; // returning ACCEPT here will change the goal_handle state via rclcpp_action code. The plan_refiner_action reacts on that change and will stop execution and cancel the action
}

void AbstractNavigationServer::callActionExePath(ServerGoalHandleExePathPtr goal_handle)
{
  const mbf_msgs::action::ExePath::Goal & goal = *(goal_handle->get_goal());

  const std::string controller_name =
    goal.controller.empty() ? controller_plugin_manager_.getLoadedNames().front() : goal.
    controller;

  mbf_abstract_core::AbstractController::Ptr controller_plugin =
    controller_plugin_manager_.getPlugin(controller_name);
  RCLCPP_DEBUG_STREAM(
    rclcpp::get_logger(
      "exe_path"), "Start action \"exe_path\" using controller \"" << controller_name
                                                                   << "\" of type \"" << controller_plugin_manager_.getType(
      controller_name) << "\"");


  if (controller_plugin) {
    mbf_abstract_nav::AbstractControllerExecution::Ptr controller_execution =
      newControllerExecution(controller_name, controller_plugin);

    // starts another controller action
    controller_action_->start(goal_handle, controller_execution);
  } else {
    mbf_msgs::action::ExePath::Result::SharedPtr result =
      std::make_shared<mbf_msgs::action::ExePath::Result>();
    result->outcome = mbf_msgs::action::ExePath::Result::INTERNAL_ERROR;
    result->message = "Internal Error: \"controller_plugin\" pointer should not be a null pointer!";
    RCLCPP_FATAL_STREAM(rclcpp::get_logger("exe_path"), result->message);
    goal_handle->abort(result);
  }
}

rclcpp_action::CancelResponse AbstractNavigationServer::cancelActionExePath(
  ServerGoalHandleExePathPtr goal_handle)
{
  RCLCPP_INFO_STREAM(rclcpp::get_logger("exe_path"), "Cancel action \"exe_path\"");
  controller_action_->cancel(goal_handle);
  return rclcpp_action::CancelResponse::ACCEPT;
}

void AbstractNavigationServer::callActionRecovery(ServerGoalHandleRecoveryPtr goal_handle)
{
  const mbf_msgs::action::Recovery::Goal & goal = *(goal_handle->get_goal());

  const std::string recovery_name =
    goal.behavior.empty() ? recovery_plugin_manager_.getLoadedNames().front() : goal.behavior;

  if (!recovery_plugin_manager_.hasPlugin(recovery_name)) {
    mbf_msgs::action::Recovery::Result::SharedPtr result =
      std::make_shared<mbf_msgs::action::Recovery::Result>();
    result->outcome = mbf_msgs::action::Recovery::Result::INVALID_PLUGIN;
    result->message = "No plugin loaded with the given name \"" + goal.behavior + "\"!";
    RCLCPP_ERROR_STREAM(rclcpp::get_logger("recovery"), result->message);
    goal_handle->abort(result);
    return;
  }

  mbf_abstract_core::AbstractRecovery::Ptr recovery_plugin = recovery_plugin_manager_.getPlugin(
    recovery_name);
  RCLCPP_DEBUG_STREAM(
    rclcpp::get_logger(
      "recovery"), "Start action \"recovery\" using recovery \"" << recovery_name
                                                                 << "\" of type \"" << recovery_plugin_manager_.getType(
      recovery_name) << "\"");


  if (recovery_plugin) {
    mbf_abstract_nav::AbstractRecoveryExecution::Ptr recovery_execution =
      newRecoveryExecution(recovery_name, recovery_plugin);

    recovery_action_->start(goal_handle, recovery_execution);
  } else {
    mbf_msgs::action::Recovery::Result::SharedPtr result =
      std::make_shared<mbf_msgs::action::Recovery::Result>();
    result->outcome = mbf_msgs::action::Recovery::Result::INTERNAL_ERROR;
    result->message = "Internal Error: \"recovery_plugin\" pointer should not be a null pointer!";
    RCLCPP_FATAL_STREAM(rclcpp::get_logger("recovery"), result->message);
    goal_handle->abort(result);
  }
}

rclcpp_action::CancelResponse AbstractNavigationServer::cancelActionRecovery(
  ServerGoalHandleRecoveryPtr goal_handle)
{
  RCLCPP_INFO_STREAM(rclcpp::get_logger("recovery"), "Cancel action \"recovery\"");
  recovery_action_->cancel(goal_handle);
  return rclcpp_action::CancelResponse::ACCEPT;
}

void AbstractNavigationServer::callActionMoveBase(ServerGoalHandleMoveBasePtr goal_handle)
{
  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("move_base"), "Start action \"move_base\"");
  move_base_action_->start(goal_handle);
}

rclcpp_action::GoalResponse AbstractNavigationServer::handleGoalMoveBase(
  const rclcpp_action::GoalUUID & uuid, mbf_msgs::action::MoveBase::Goal::ConstSharedPtr goal)
{
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse AbstractNavigationServer::cancelActionMoveBase(
  ServerGoalHandleMoveBasePtr goal_handle)
{
  RCLCPP_INFO_STREAM(rclcpp::get_logger("move_base"), "Cancel action \"move_base\"");
  move_base_action_->cancel();
  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("move_base"), "Cancel action \"move_base\" completed");
  return rclcpp_action::CancelResponse::ACCEPT;
}

mbf_abstract_nav::AbstractPlannerExecution::Ptr AbstractNavigationServer::newPlannerExecution(
  const std::string & plugin_name,
  const mbf_abstract_core::AbstractPlanner::Ptr & plugin_ptr)
{
  return std::make_shared<mbf_abstract_nav::AbstractPlannerExecution>(
    plugin_name, plugin_ptr,
    robot_info_, node_);
}

mbf_abstract_nav::AbstractPlanRefinerExecution::Ptr AbstractNavigationServer::
newPlanRefinerExecution(
  const std::string & plugin_name,
  const mbf_abstract_core::AbstractPlanRefiner::Ptr & plugin_ptr)
{
  return std::make_shared<mbf_abstract_nav::AbstractPlanRefinerExecution>(
    plugin_name, plugin_ptr,
    robot_info_, node_);
}

mbf_abstract_nav::AbstractControllerExecution::Ptr AbstractNavigationServer::newControllerExecution(
  const std::string & plugin_name,
  const mbf_abstract_core::AbstractController::Ptr & plugin_ptr)
{
  return std::make_shared<mbf_abstract_nav::AbstractControllerExecution>(
    plugin_name, plugin_ptr, robot_info_,
    vel_pub_, goal_pub_, node_);
}

mbf_abstract_nav::AbstractRecoveryExecution::Ptr AbstractNavigationServer::newRecoveryExecution(
  const std::string & plugin_name,
  const mbf_abstract_core::AbstractRecovery::Ptr & plugin_ptr)
{
  return std::make_shared<mbf_abstract_nav::AbstractRecoveryExecution>(
    plugin_name, plugin_ptr,
    robot_info_, node_);
}

void AbstractNavigationServer::stop()
{
  planner_action_->cancelAll();
  plan_refiner_action_->cancelAll();
  controller_action_->cancelAll();
  recovery_action_->cancelAll();
  move_base_action_->cancel();
}

} /* namespace mbf_abstract_nav */
