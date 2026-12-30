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
 *  move_base_action.cpp
 *
 *  authors:
 *    Sebastian Pütz <spuetz@uni-osnabrueck.de>
 *    Jorge Santos Simón <santos@magazino.eu>
 *
 */

#include <limits>
#include <chrono>

#include <mbf_utility/navigation_utility.hpp>

#include "mbf_abstract_nav/move_base_action.hpp"

namespace mbf_abstract_nav
{

//! helper function for prettier debug output
std::string resultCodeToString(rclcpp_action::ResultCode result_code)
{
  switch (result_code)
  {
    case rclcpp_action::ResultCode::UNKNOWN:
    return "UNKNOWN";
    case rclcpp_action::ResultCode::SUCCEEDED:
    return "SUCCEEDED";
    case rclcpp_action::ResultCode::CANCELED:
    return "CANCELED";
    case rclcpp_action::ResultCode::ABORTED:
    return "ABORTED";
  }
  // should be unreachable code. If you see this, add new ResultCode to the switch case above.
  return "NEW-RESULT-CODE-ADDED?";
}

using namespace std::placeholders;

MoveBaseAction::MoveBaseAction(const rclcpp::Node::SharedPtr &node, const std::string& name,
                               const mbf_utility::RobotInformation::ConstPtr& robot_info, const std::vector<std::string>& available_recovery_behaviors)
  : exe_path_goal_id_(0)
  , name_(name)
  , robot_info_(robot_info)
  , node_(node)
  , oscillation_timeout_(0, 0)
  , oscillation_distance_(0)
  , replanning_thread_shutdown_(false)
  , replan_pending_(false)
  , available_recovery_behaviors_(available_recovery_behaviors)
  , action_state_(NONE)
  , recovery_trigger_(NONE)
  , dist_to_goal_(std::numeric_limits<double>::infinity())
  , replanning_period_(0.0)
{ 
  recovery_enabled_ = node_->declare_parameter("recovery_enabled", true);

  rcl_interfaces::msg::ParameterDescriptor planner_frequency_description;
  planner_frequency_description.description = "The rate in Hz at which to run the planning loop";
  node_->declare_parameter("planner_frequency", 0.0, planner_frequency_description);

  // apply the initial values; the oscillation parameters are declared by ControllerAction
  reconfigure(node_->get_parameters({ "planner_frequency", "oscillation_timeout", "oscillation_distance" }));

  action_client_exe_path_ = rclcpp_action::create_client<ExePath>(node_, name_action_exe_path);
  action_client_get_path_ = rclcpp_action::create_client<GetPath>(node_, name_action_get_path);
  action_client_recovery_ = rclcpp_action::create_client<Recovery>(node_, name_action_recovery);
  dyn_params_handler_ = node_->add_on_set_parameters_callback(std::bind(&MoveBaseAction::reconfigure, this, _1));

  get_path_send_goal_options_.goal_response_callback = std::bind(&MoveBaseAction::actionGetPathGoalResponse, this, _1);
  get_path_send_goal_options_.result_callback = std::bind(&MoveBaseAction::actionGetPathResult, this, _1);

  recovery_send_goal_options_.goal_response_callback = std::bind(&MoveBaseAction::actionRecoveryGoalResponse, this, _1);
  recovery_send_goal_options_.result_callback = std::bind(&MoveBaseAction::actionRecoveryResult, this, _1);

  // start the thread last, as it uses the members initialized above
  replanning_thread_ = std::thread(&MoveBaseAction::replanningThread, this);
}

MoveBaseAction::~MoveBaseAction()
{
  action_state_ = NONE;
  replanning_thread_shutdown_ = true;
  if (replanning_thread_.joinable())
  {
    replanning_thread_.join();
  }
  // Finish an active goal here. Otherwise, the destructor of the goal handle does it, which terminates the process on
  // Humble and Jazzy if the ROS context is already shut down.
  if (goal_handle_ && goal_handle_->is_active())
  {
    try
    {
      goal_handle_->abort(std::make_shared<mbf_msgs::action::MoveBase::Result>());
    }
    catch (const std::exception& ex)
    {
      // Expected if the ROS context is already shut down (e.g. Ctrl+C); the client cannot be informed anymore.
      RCLCPP_DEBUG_STREAM(rclcpp::get_logger("move_base"), "Could not abort the active goal on destruction: " << ex.what());
    }
  }
}

rcl_interfaces::msg::SetParametersResult MoveBaseAction::reconfigure(const std::vector<rclcpp::Parameter> &parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  for (const rclcpp::Parameter &param : parameters) 
  {
    const auto &param_name = param.get_name();
    if (param_name == "planner_frequency") 
    {
      const double new_planner_frequency = param.as_double();
      if (new_planner_frequency > 0.0)
        replanning_period_ = 1.0 / new_planner_frequency;
      else
        replanning_period_ = 0.0;
    }
    else if (param_name == "oscillation_timeout") 
    {
      oscillation_timeout_ = rclcpp::Duration::from_seconds(param.as_double());
    }
    else if (param_name == "oscillation_distance") 
    {
      oscillation_distance_ = param.as_double();
    }
    else if (param_name == "recovery_enabled") 
    {
      recovery_enabled_ = param.as_bool();
    }
  }
  result.successful = true;
  return result;
}

void MoveBaseAction::cancel()
{
  action_state_ = CANCELED;

  action_client_get_path_->async_cancel_all_goals();
  action_client_exe_path_->async_cancel_all_goals();
  action_client_recovery_->async_cancel_all_goals();
}

bool MoveBaseAction::checkAndHandleMoveBaseActionCanceled() {
  if (!goal_handle_->is_active()) { return true; } // already finished, must not be finished twice

  if (goal_handle_->is_canceling()) {
    mbf_msgs::action::MoveBase::Result::SharedPtr canceled_result = std::make_shared<mbf_msgs::action::MoveBase::Result>();
    canceled_result->outcome = mbf_msgs::action::MoveBase::Result::CANCELED;
    canceled_result->message = "move base action canceled by client";
    goal_handle_->canceled(canceled_result);
    cancel();
    return true;
  }
  return false;
}

void MoveBaseAction::start(std::shared_ptr<GoalHandle> goal_handle)
{
  goal_handle_ = goal_handle;
  dist_to_goal_ = std::numeric_limits<double>::infinity();
  action_state_ = GET_PATH;
  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("move_base"), "Start action \"move_base\"");

  if (checkAndHandleMoveBaseActionCanceled()) { return; }

  const mbf_msgs::action::MoveBase::Goal::ConstSharedPtr goal = goal_handle->get_goal();
  {
    std::lock_guard<std::mutex> guard(get_path_goal_mtx_);
    get_path_goal_.target_pose = goal->target_pose;
    get_path_goal_.use_start_pose = false; // use the robot pose
    get_path_goal_.planner = goal->planner;
  }
  exe_path_goal_.controller = goal->controller;

  const auto connection_timeout = std::chrono::seconds(1);

  last_oscillation_reset_ = node_->now();

  // start recovering with the first behavior, use the recovery behaviors from the action request, if specified,
  // otherwise, use all loaded behaviors.
  actions_recovery_behaviors_ = goal->recovery_behaviors.empty() ? available_recovery_behaviors_ : goal->recovery_behaviors;
  current_recovery_behavior_ = actions_recovery_behaviors_.begin();

  mbf_msgs::action::MoveBase::Result::SharedPtr move_base_result = std::make_shared<mbf_msgs::action::MoveBase::Result>();
  // get the current robot pose only at the beginning, as exe_path will keep updating it as we move
  if (!robot_info_->getRobotPose(robot_pose_))
  {
    RCLCPP_ERROR_STREAM(rclcpp::get_logger("move_base"), "Could not get the current robot pose!");
    move_base_result->message = "Could not get the current robot pose!";
    move_base_result->outcome = mbf_msgs::action::MoveBase::Result::TF_ERROR;
    goal_handle->abort(move_base_result);
    return;
  }
  goal_pose_ = goal->target_pose;

  // wait for server connections
  if (!action_client_get_path_->wait_for_action_server(connection_timeout) ||
      !action_client_exe_path_->wait_for_action_server(connection_timeout) ||
      !action_client_recovery_->wait_for_action_server(connection_timeout))
  {
    RCLCPP_ERROR_STREAM(rclcpp::get_logger("move_base"), "Could not connect to one or more of move_base_flex actions: "
        "\"get_path\", \"exe_path\", \"recovery \"!");
    move_base_result->outcome = mbf_msgs::action::MoveBase::Result::INTERNAL_ERROR;
    move_base_result->message = "Could not connect to the move_base_flex actions!";
    goal_handle->abort(move_base_result);
    return;
  }

  // call get_path action server to get a first plan
  action_client_get_path_->async_send_goal(get_path_goal_, get_path_send_goal_options_);
}

void MoveBaseAction::actionExePathGoalResponse(const rclcpp_action::ClientGoalHandle<ExePath>::ConstSharedPtr& exe_path_goal_handle)
{
  if (exe_path_goal_handle) {
    RCLCPP_DEBUG_STREAM(rclcpp::get_logger("move_base"), "The \"exe_path\" action goal (stamp " << exe_path_goal_handle->get_goal_stamp().seconds() << ") has been accepted.");
  } else {
    RCLCPP_ERROR(rclcpp::get_logger("move_base"), "The last action goal to \"exe_path\" has been rejected");
    action_state_ = FAILED;
  }
}

void MoveBaseAction::actionExePathFeedback(const rclcpp_action::ClientGoalHandle<ExePath>::ConstSharedPtr& goal_handle, const ExePath::Feedback::ConstSharedPtr &feedback)
{
  mbf_msgs::action::MoveBase::Feedback::SharedPtr move_base_feedback = std::make_shared<mbf_msgs::action::MoveBase::Feedback>();
  move_base_feedback->outcome = feedback->outcome;
  move_base_feedback->message = feedback->message;
  move_base_feedback->angle_to_goal = feedback->angle_to_goal;
  move_base_feedback->dist_to_goal = feedback->dist_to_goal;
  move_base_feedback->current_pose = feedback->current_pose;
  move_base_feedback->last_cmd_vel = feedback->last_cmd_vel;
  try
  {
    goal_handle_->publish_feedback(move_base_feedback);
  }
  catch (const rclcpp::exceptions::RCLError&)
  {
    // publishing fails if the ROS context has been shut down in the meantime (e.g. Ctrl+C)
    if (rclcpp::ok())
      throw;
  }
  dist_to_goal_ = feedback->dist_to_goal;
  robot_pose_ = feedback->current_pose;

  if (checkAndHandleMoveBaseActionCanceled()) { return; }

  // we create a navigation-level oscillation detection using exe_path action's feedback,
  // as the latter doesn't handle oscillations created by quickly failing repeated plans

  // if oscillation detection is enabled by oscillation_timeout != 0
  if (oscillation_timeout_ != rclcpp::Duration(0, 0))
  {
    // check if oscillating
    // moved more than the minimum oscillation distance
    const rclcpp::Time tNow = node_->now();
    if (mbf_utility::distance(robot_pose_, last_oscillation_pose_) >= oscillation_distance_)
    {
      last_oscillation_reset_ = tNow;
      last_oscillation_pose_ = robot_pose_;

      if (recovery_trigger_ == OSCILLATING)
      {
        RCLCPP_INFO(rclcpp::get_logger("move_base"), "Recovered from robot oscillation: restart recovery behaviors");
        current_recovery_behavior_ = actions_recovery_behaviors_.begin();
        recovery_trigger_ = NONE;
      }
    }
    else if (last_oscillation_reset_ + oscillation_timeout_ < tNow)
    {
      std::stringstream oscillation_msgs;
      oscillation_msgs << "Robot is oscillating for " << (tNow - last_oscillation_reset_).seconds() << "s!";
      RCLCPP_WARN_STREAM(rclcpp::get_logger("move_base"), oscillation_msgs.str());
      action_client_exe_path_->async_cancel_all_goals();
      ++exe_path_goal_id_; // ignore its result, as the oscillation is already handled here

      if (attemptRecovery())
      {
        recovery_trigger_ = OSCILLATING;
      }
      else
      {
        mbf_msgs::action::MoveBase::Result::SharedPtr move_base_result = std::make_shared<mbf_msgs::action::MoveBase::Result>();
        move_base_result->outcome = mbf_msgs::action::MoveBase::Result::OSCILLATION;
        move_base_result->message = oscillation_msgs.str();
        move_base_result->final_pose = robot_pose_;
        move_base_result->angle_to_goal = move_base_feedback->angle_to_goal;
        move_base_result->dist_to_goal = move_base_feedback->dist_to_goal;
        goal_handle_->abort(move_base_result);
        action_state_ = FAILED;
      }
    }
  }
}

void MoveBaseAction::actionGetPathGoalResponse(const rclcpp_action::ClientGoalHandle<GetPath>::ConstSharedPtr& get_path_goal_handle)
{
  if (get_path_goal_handle) 
  {
    RCLCPP_DEBUG_STREAM(rclcpp::get_logger("move_base"), "The \"get_path\" action goal (stamp " << get_path_goal_handle->get_goal_stamp().seconds() << ") has been accepted.");
  }
  else 
  {
    RCLCPP_ERROR(rclcpp::get_logger("move_base"), "The last action goal to \"get_path\" has been rejected, cancelling move base goal.");
    mbf_msgs::action::MoveBase::Result::SharedPtr result = std::make_shared<mbf_msgs::action::MoveBase::Result>();
    result->message = "last action goal to get_path has been rejected";
    goal_handle_->abort(result);
    action_state_ = FAILED;
  }
}

void MoveBaseAction::actionGetPathResult(const rclcpp_action::ClientGoalHandle<GetPath>::WrappedResult &result)
{
  if(checkAndHandleMoveBaseActionCanceled()) { return; }

  const mbf_msgs::action::GetPath::Result::SharedPtr get_path_result_ptr = result.result;
  const mbf_msgs::action::MoveBase::Result::SharedPtr move_base_result = std::make_shared<mbf_msgs::action::MoveBase::Result>();
  // copy result from get_path action
  fillMoveBaseResult(*get_path_result_ptr, *move_base_result);

  switch (result.code)
  {
    case rclcpp_action::ResultCode::SUCCEEDED:
      RCLCPP_DEBUG_STREAM(rclcpp::get_logger("move_base"), "Action \""
          << "move_base\" received a path from \""
          << "get_path\": " << get_path_result_ptr->message);

      exe_path_goal_.path = get_path_result_ptr->path;
      RCLCPP_DEBUG_STREAM(rclcpp::get_logger("move_base"), "Action \""
          << "move_base\" sends the path to \""
          << "exe_path\".");

      if (recovery_trigger_ == GET_PATH)
      {
        RCLCPP_WARN(rclcpp::get_logger("move_base"), "Recovered from planner failure: restart recovery behaviors");
        current_recovery_behavior_ = actions_recovery_behaviors_.begin();
        recovery_trigger_ = NONE;
      }
      
      sendExePathGoal();
          
      action_state_ = EXE_PATH;
      break;

    case rclcpp_action::ResultCode::ABORTED:
      //if (!action_client_exe_path_->async_get_result().getState().isDone()) // TODO how to check if not with ros2 actions? does it hurt to call cancel when exe_path is done? outputting the warning makes no sense
      //{
      RCLCPP_WARN_STREAM(rclcpp::get_logger("move_base"), "Cancel previous goal, as planning to the new one has failed");
      cancel();
      //}
      if (attemptRecovery())
      {
        recovery_trigger_ = GET_PATH;
      }
      else
      {
        // copy result from get_path action
        RCLCPP_WARN_STREAM(rclcpp::get_logger("move_base"), "Abort the execution of the planner: " << get_path_result_ptr->message);
        goal_handle_->abort(move_base_result);
      }
      action_state_ = FAILED;
      break;

    case rclcpp_action::ResultCode::CANCELED:
      RCLCPP_INFO_STREAM(rclcpp::get_logger("move_base"), "The last action goal to \"get_path\" has been " << resultCodeToString(result.code));
      if (action_state_ == CANCELED)
      {
        // move_base preempted while executing get_path; fill result and report canceled to the client
        RCLCPP_INFO_STREAM(rclcpp::get_logger("move_base"), "move_base preempted while executing get_path");
        goal_handle_->abort(move_base_result);
      }
      break;

    case rclcpp_action::ResultCode::UNKNOWN:
    default:
      RCLCPP_FATAL_STREAM(rclcpp::get_logger("move_base"), "Reached unknown action server state!");
      goal_handle_->abort(move_base_result);
      action_state_ = FAILED;
      break;
  }
}

void MoveBaseAction::actionExePathResult(const rclcpp_action::ClientGoalHandle<ExePath>::WrappedResult &result)
{
  if(checkAndHandleMoveBaseActionCanceled()) { return; }

  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("move_base"), "Action \"exe_path\" finished.");

  const mbf_msgs::action::ExePath::Result& exe_path_result = *(result.result);
  mbf_msgs::action::MoveBase::Result::SharedPtr move_base_result = std::make_shared<mbf_msgs::action::MoveBase::Result>();

  // copy result from exe_path action
  fillMoveBaseResult(exe_path_result, *move_base_result);

  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("move_base"), "Current state: " << resultCodeToString(result.code));

  switch (result.code)
  {
    case rclcpp_action::ResultCode::SUCCEEDED:
      move_base_result->outcome = mbf_msgs::action::MoveBase::Result::SUCCESS;
      move_base_result->message = "Action \"move_base\" succeeded!";
      RCLCPP_INFO_STREAM(rclcpp::get_logger("move_base"), move_base_result->message);
      goal_handle_->succeed(move_base_result);
      action_state_ = SUCCEEDED;
      break;

    case rclcpp_action::ResultCode::ABORTED:
      action_state_ = FAILED;

      switch (exe_path_result.outcome)
      {
        case mbf_msgs::action::ExePath::Result::INVALID_PATH:
        case mbf_msgs::action::ExePath::Result::TF_ERROR:
        case mbf_msgs::action::ExePath::Result::NOT_INITIALIZED:
        case mbf_msgs::action::ExePath::Result::INVALID_PLUGIN:
        case mbf_msgs::action::ExePath::Result::INTERNAL_ERROR:
          // none of these errors is recoverable
          goal_handle_->abort(move_base_result);
          break;

        default:
          // all the rest are, so we start calling the recovery behaviors in sequence

          if (attemptRecovery())
          {
            recovery_trigger_ = EXE_PATH;
          }
          else
          {
            RCLCPP_WARN_STREAM(rclcpp::get_logger("move_base"), "Abort the execution of the controller: " << exe_path_result.message);
            goal_handle_->abort(move_base_result);
          }
          break;
      }
      break;

    case rclcpp_action::ResultCode::CANCELED:
      RCLCPP_INFO_STREAM(rclcpp::get_logger("move_base"), "The last action goal to \"exe_path\" has been " << resultCodeToString(result.code));
      if (action_state_ == CANCELED)
      {
        // move_base preempted while executing exe_path; fill result and report canceled to the client
        RCLCPP_INFO_STREAM(rclcpp::get_logger("move_base"), "move_base preempted while executing exe_path");
        goal_handle_->abort(move_base_result);
      }
      break;

    case rclcpp_action::ResultCode::UNKNOWN:
      RCLCPP_FATAL_STREAM(rclcpp::get_logger("move_base"), "Reached unknown action result state!");
      goal_handle_->abort(move_base_result);
      action_state_ = FAILED;
      break;
  }
}

bool MoveBaseAction::attemptRecovery()
{
  if (!recovery_enabled_)
  {
    RCLCPP_WARN_STREAM(rclcpp::get_logger("move_base"), "Recovery behaviors are disabled!");
    return false;
  }

  if (current_recovery_behavior_ == actions_recovery_behaviors_.end())
  {
    if (actions_recovery_behaviors_.empty())
    {
      RCLCPP_WARN_STREAM(rclcpp::get_logger("move_base"), "No Recovery Behaviors loaded!");
    }
    else
    {
      RCLCPP_WARN_STREAM(rclcpp::get_logger("move_base"), "Executed all available recovery behaviors!");
    }
    return false;
  }

  recovery_goal_.behavior = *current_recovery_behavior_;
  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("move_base"), "Start recovery behavior\""
      << *current_recovery_behavior_ <<"\".");
  action_client_recovery_->async_send_goal(recovery_goal_, recovery_send_goal_options_);
  action_state_ = RECOVERY;
  return true;
}

void MoveBaseAction::actionRecoveryGoalResponse(const rclcpp_action::ClientGoalHandle<Recovery>::ConstSharedPtr& recovery_goal_handle)
{
  if (recovery_goal_handle) {
    RCLCPP_DEBUG_STREAM(rclcpp::get_logger("move_base"), "The \"recovery\" action goal (stamp " << recovery_goal_handle->get_goal_stamp().seconds() << ") has been accepted.");
  } else {
    // recoveryRejectedOrAborted(); TODO gimme result?
  }
}

void MoveBaseAction::recoveryRejectedOrAborted(const rclcpp_action::ClientGoalHandle<Recovery>::WrappedResult &result) 
{
}

void MoveBaseAction::actionRecoveryResult(const rclcpp_action::ClientGoalHandle<Recovery>::WrappedResult &result)
{
  if(checkAndHandleMoveBaseActionCanceled()) { return; }

  // give the robot some time to stop oscillating after executing the recovery behavior
  last_oscillation_reset_ = node_->now();

  const mbf_msgs::action::Recovery::Result& recovery_result = *(result.result);
  mbf_msgs::action::MoveBase::Result::SharedPtr move_base_result = std::make_shared<mbf_msgs::action::MoveBase::Result>();

  // copy result from recovery action
  fillMoveBaseResult(recovery_result, *move_base_result);

  switch (result.code)
  {
    case rclcpp_action::ResultCode::ABORTED:
      action_state_ = FAILED;

      RCLCPP_DEBUG_STREAM(rclcpp::get_logger("move_base"), "The recovery behavior \""
          << *current_recovery_behavior_ << "\" has failed. ");
      RCLCPP_DEBUG_STREAM(rclcpp::get_logger("move_base"), "Recovery behavior message: " << recovery_result.message
                                    << ", outcome: " << recovery_result.outcome);

      current_recovery_behavior_++; // use next behavior;
      if (current_recovery_behavior_ == actions_recovery_behaviors_.end())
      {
        RCLCPP_DEBUG_STREAM(rclcpp::get_logger("move_base"),
                                "All recovery behaviors failed. Abort recovering and abort the move_base action");
        move_base_result->message = "All recovery behaviors failed."; 
        goal_handle_->abort(move_base_result);
      }
      else
      {
        recovery_goal_.behavior = *current_recovery_behavior_;

        RCLCPP_INFO_STREAM(rclcpp::get_logger("move_base"), "Run the next recovery behavior \""
            << *current_recovery_behavior_ << "\".");
        action_client_recovery_->async_send_goal(recovery_goal_, recovery_send_goal_options_);
      }
      break;
    case rclcpp_action::ResultCode::SUCCEEDED:
      //go to planning state
      RCLCPP_DEBUG_STREAM(rclcpp::get_logger("move_base"), "Execution of the recovery behavior \""
          << *current_recovery_behavior_ << "\" succeeded!");
      RCLCPP_DEBUG_STREAM(rclcpp::get_logger("move_base"),
                             "Try planning again and increment the current recovery behavior in the list.");
      action_state_ = GET_PATH;
      current_recovery_behavior_++; // use next behavior, the next time;
      action_client_get_path_->async_send_goal(get_path_goal_, get_path_send_goal_options_);
      break;
    case rclcpp_action::ResultCode::CANCELED:
      RCLCPP_INFO_STREAM(rclcpp::get_logger("move_base"), "The last action goal to \"recovery\" has been canceled!");
      if (action_state_ == CANCELED)
      {
        // move_base preempted while executing a recovery; fill result and report canceled to the client
        RCLCPP_INFO_STREAM(rclcpp::get_logger("move_base"), "move_base canceled while executing a recovery behavior");
        goal_handle_->abort(move_base_result);
      }
      break;
    case rclcpp_action::ResultCode::UNKNOWN:
    default:
      RCLCPP_FATAL_STREAM(rclcpp::get_logger("move_base"), "Reached unreachable case! Unknown state!");
      goal_handle_->abort(move_base_result);
      action_state_ = FAILED;
      break;
  }
}

bool MoveBaseAction::replanningActive() const
{
  // replan only while following a path and if replanning is enabled (can be disabled by dynamic reconfigure)
  return replanning_period_ > 0.0 && action_state_ == EXE_PATH && dist_to_goal_ > 0.1;
}

void MoveBaseAction::replanningThread()
{
  const auto update_period = std::chrono::milliseconds(5);
  rclcpp::Time last_replan_time(0, 0, node_->get_clock()->get_clock_type());
  rclcpp_action::Client<GetPath>::SendGoalOptions send_goal_options;
  send_goal_options.result_callback = std::bind(&MoveBaseAction::actionReplanResult, this, _1);

  while (rclcpp::ok() && !replanning_thread_shutdown_)
  {
    {
      std::lock_guard<std::mutex> guard(get_path_goal_mtx_);
      if (!replan_pending_ && replanningActive() && (node_->now() - last_replan_time).seconds() >= replanning_period_)
      {
        RCLCPP_DEBUG_STREAM(rclcpp::get_logger("move_base"), "Next replanning cycle, using the \"get_path\" action!");
        replan_pending_ = true;
        action_client_get_path_->async_send_goal(get_path_goal_, send_goal_options);
        last_replan_time = node_->now();
      }
    }
    rclcpp::sleep_for(update_period);
  }
}

void MoveBaseAction::actionReplanResult(const rclcpp_action::ClientGoalHandle<GetPath>::WrappedResult& result)
{
  if (result.code == rclcpp_action::ResultCode::SUCCEEDED && replanningActive())
  {
    RCLCPP_DEBUG_STREAM(rclcpp::get_logger("move_base"), "Replanning succeeded; sending a goal to \"exe_path\" with "
                                                         "the new plan");
    exe_path_goal_.path = result.result->path;
    sendExePathGoal();
  }
  else
  {
    RCLCPP_DEBUG_STREAM(rclcpp::get_logger("move_base"), "Replanning failed with error code "
                                                             << result.result->outcome << ": "
                                                             << result.result->message);
  }
  replan_pending_ = false;
}

void MoveBaseAction::sendExePathGoal()
{
  // exe_path aborts the running goal when it gets a new one, which must not be handled as a failure
  const size_t id = ++exe_path_goal_id_;
  rclcpp_action::Client<ExePath>::SendGoalOptions options;
  options.goal_response_callback = std::bind(&MoveBaseAction::actionExePathGoalResponse, this, _1);
  options.feedback_callback = [this, id](const rclcpp_action::ClientGoalHandle<ExePath>::ConstSharedPtr& goal_handle,
                                         const ExePath::Feedback::ConstSharedPtr& feedback) {
    if (id == exe_path_goal_id_)
      actionExePathFeedback(goal_handle, feedback);
  };
  options.result_callback = [this, id](const rclcpp_action::ClientGoalHandle<ExePath>::WrappedResult& result) {
    if (id == exe_path_goal_id_)
      actionExePathResult(result);
  };
  action_client_exe_path_->async_send_goal(exe_path_goal_, options);
}

} /* namespace mbf_abstract_nav */
