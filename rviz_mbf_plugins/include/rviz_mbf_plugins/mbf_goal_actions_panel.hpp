/*
 *  Software License Agreement (BSD License)
 *
 *  Copyright (c) 2024, Nature Robots GmbH
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   1. Redistributions of source code must retain the above
 *      copyright notice, this list of conditions and the following
 *      disclaimer.
 *
 *   2. Redistributions in binary form must reproduce the above
 *      copyright notice, this list of conditions and the following
 *      disclaimer in the documentation and/or other materials provided
 *      with the distribution.
 *
 *   3. Neither the name of the copyright holder nor the names of its
 *      contributors may be used to endorse or promote products derived
 *      from this software without specific prior written permission.
 *
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED
 *  TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 *  PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR
 *  CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 *  EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 *  PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS;
 *  OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 *  WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
 *  OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF
 *  ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#pragma once

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <mbf_msgs/action/exe_path.hpp>
#include <mbf_msgs/action/get_path.hpp>
#include <mbf_msgs/action/refine_path.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/parameter_client.hpp>

#include <rviz_common/panel.hpp>
#include <rviz_common/properties/editable_enum_property.hpp>
#include <rviz_common/properties/ros_topic_property.hpp>
#include <rviz_common/properties/ros_action_property.hpp>
#include <rviz_common/properties/property_tree_model.hpp>
#include <rviz_common/properties/property_tree_widget.hpp>

#include <QLabel>
#include <QGroupBox>
#include <QVBoxLayout>
#include <QPushButton>
#include <QCheckBox>
#include <QComboBox>
#include <QStringList>

#include <memory>
#include <optional>
#include <future>
#include <thread>
#include <atomic>
#include <mutex>
#include <string>
#include <vector>

namespace rviz_mbf_plugins
{
using GetPathClient = rclcpp_action::Client<mbf_msgs::action::GetPath>;
using ExePathClient = rclcpp_action::Client<mbf_msgs::action::ExePath>;
using RefinePathClient = rclcpp_action::Client<mbf_msgs::action::RefinePath>;

class MbfGoalActionsPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit MbfGoalActionsPanel(QWidget * parent = nullptr);
  ~MbfGoalActionsPanel() override;

  void onInitialize() override;
  void save(rviz_common::Config config) const override;
  void load(const rviz_common::Config & config) override;

  void newGoalCallback(const geometry_msgs::msg::PoseStamped & msg);

protected:
  //! Creates the editable properties that configure the panel (e.g. which topic to subscribe to)
  void constructProperties();
  //! Creates a widget to edit the given properties, to be placed in the box they belong to
  rviz_common::properties::PropertyTreeWidget * createPropertyTreeWidget(
    const std::vector<rviz_common::properties::Property *> & properties);
  //! Sets up the goal input widget, which displays information about whether goal poses are being received
  void constructGoalInputWidget();
  //! Sets up the get path widget, which displays information about the currently active or previous get path action goal
  void constructGetPathWidget();
  //! Sets up the refine path widget, in which the user can chain plan refiners between planner and controller
  void constructRefinePathWidget();
  //! Sets up the exe path widget, which displays information about the currently active or previous exe path action
  void constructExePathWidget();

  void sendGetPathGoal(const mbf_msgs::action::GetPath::Goal & goal);
  void getPathResultCallback(const GetPathClient::GoalHandle::WrappedResult & wrapped_result);

  //! Applies the refiners one after another, starting at idx, and executes the result. Nothing is executed if one fails
  void refineAndExecutePath(
    const nav_msgs::msg::Path & path, const std::vector<std::string> & refiners, size_t idx, uint64_t chain_id);
  //! Stops the active refiner chain. Returns the cancelled goal, or nullptr if there was none
  RefinePathClient::GoalHandle::SharedPtr stopRefineChain();

  void executePath(const nav_msgs::msg::Path & path);
  void sendExePathGoal(const mbf_msgs::action::ExePath::Goal & goal);
  void exePathResultCallback(const ExePathClient::GoalHandle::WrappedResult & wrapped_result);

  //! Non-blocking connection checks, called periodically from the connection check threads
  void checkGetPathConnection();
  void checkRefinePathConnection();
  void checkExePathConnection();

Q_SIGNALS:
  void getPathServerStatusChanged(const QString & text, const QString & style);
  void getPathGoalStatusChanged(const QString & text, const QString & style);
  void refinePathServerStatusChanged(const QString & text, const QString & style);
  void refinePathGoalStatusChanged(const QString & text, const QString & style);
  void exePathServerStatusChanged(const QString & text, const QString & style);
  void exePathGoalStatusChanged(const QString & text, const QString & style);
  void goalInputStatusChanged(const QString & text, const QString & style);

private Q_SLOTS:
  void updateGoalInputSubscription();
  void updateGetPathActionClient();
  void updateRefinePathActionClient();
  void updateExePathActionClient();
  void stopGetPathAction();
  void stopRefinePathAction();
  void stopExePathAction();

protected:
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pose_subscription_;

  rclcpp::Node::SharedPtr ros_node_;

  //! Action client for getting a path
  mutable std::mutex get_path_action_client_mutex_;
  GetPathClient::SharedPtr action_client_get_path_;
  std::shared_ptr<rclcpp::AsyncParametersClient>  planner_parameter_client_;
  std::string get_path_node_name_;
  std::string get_path_action_server_name_;
  std::string get_path_planner_name_;
  //! Connection state, maintained by the connection check thread (guarded by get_path_action_client_mutex_)
  bool get_path_connected_ = false;
  bool planner_list_requested_ = false;

  //! Goal handle of active get path action
  GetPathClient::GoalHandle::SharedPtr goal_handle_get_path_;

  //! Action client for refining a path
  mutable std::mutex refine_path_action_client_mutex_;
  RefinePathClient::SharedPtr action_client_refine_path_;
  std::shared_ptr<rclcpp::AsyncParametersClient> refiner_parameter_client_;
  std::string refine_path_action_server_name_;
  //! Selected refiners in the order they are applied, cached from the GUI thread
  std::vector<std::string> selected_refiners_;
  //! Increased when a refiner chain is stopped, so that its callbacks can be ignored
  uint64_t refine_chain_id_ = 0;
  //! Connection state, maintained by the connection check thread (guarded by refine_path_action_client_mutex_)
  bool refine_path_connected_ = false;
  bool refiner_list_requested_ = false;

  //! Goal handle of active refine path action
  RefinePathClient::GoalHandle::SharedPtr goal_handle_refine_path_;

  //! Action client for traversing a path
  mutable std::mutex exe_path_action_client_mutex_;
  ExePathClient::SharedPtr action_client_exe_path_;
  std::shared_ptr<rclcpp::AsyncParametersClient>  controller_parameter_client_;
  std::string exe_path_node_name_;
  std::string exe_path_action_server_name_;
  std::string exe_path_controller_name_;
  //! Connection state, maintained by the connection check thread (guarded by exe_path_action_client_mutex_)
  bool exe_path_connected_ = false;
  bool controller_list_requested_ = false;

  //! Goal handle of active exe path action
  ExePathClient::GoalHandle::SharedPtr goal_handle_exe_path_;

  std::atomic_bool conn_check_thread_get_path_stop_;
  std::thread conn_check_thread_get_path_;
  std::atomic_bool conn_check_thread_exe_path_stop_;
  std::thread conn_check_thread_exe_path_;
  std::atomic_bool executor_thread_stop_;
  std::thread executor_thread_;

  //! If false, the path is only planned and refined. Set from the GUI thread
  std::atomic_bool execute_path_{true};

  //! Retry counter for goal execution
  size_t goal_retry_cnt_;
  //! Current goal pose
  geometry_msgs::msg::PoseStamped current_goal_;

  ////////////////
  // UI elements
  ////////////////
  QVBoxLayout * ui_layout_;

  rviz_common::properties::RosTopicProperty*      goal_input_topic_;
  rviz_common::properties::RosActionProperty*     get_path_action_server_path_;
  rviz_common::properties::EditableEnumProperty*  planner_name_property_;
  rviz_common::properties::RosActionProperty*     refine_path_action_server_path_;
  rviz_common::properties::RosActionProperty*     exe_path_action_server_path_;
  rviz_common::properties::EditableEnumProperty*  controller_name_property_;

  QGroupBox * goal_input_ui_box_;
  QVBoxLayout * goal_input_ui_layout_;
  QLabel * goal_input_status_;

  void setGetPathServerStatusMessage(const QString & text, const QString& style);
  void setGetPathGoalStatusMessage(const QString & text, const QString& style);

  QGroupBox * get_path_ui_box_;
  QVBoxLayout * get_path_ui_layout_;
  QHBoxLayout * get_path_ui_layout_server_status_;
  QLabel * get_path_action_server_status_desc_;
  QLabel * get_path_action_server_status_;
  QHBoxLayout * get_path_ui_layout_goal_status_;
  QLabel * get_path_action_goal_status_desc_;
  QLabel * get_path_action_goal_status_;
  QPushButton * stop_get_path_button_;

  void setRefinePathServerStatusMessage(const QString & text, const QString& style);
  void setRefinePathGoalStatusMessage(const QString & text, const QString& style);
  //! Only call the following functions from the GUI thread
  void addRefiner(const QString & name);
  void setAvailableRefiners(const std::vector<std::string> & names);
  void cacheSelectedRefiners();

  QGroupBox * refine_path_ui_box_;
  QLabel * refine_path_action_server_status_;
  QLabel * refine_path_action_goal_status_;
  QVBoxLayout * refiner_chain_ui_layout_;
  QPushButton * add_refiner_button_;
  //! One combo box per refiner in the chain
  std::vector<QComboBox *> refiner_combo_boxes_;
  QStringList available_refiners_;

  void setExePathServerStatusMessage(const QString & text, const QString& style);
  void setExePathGoalStatusMessage(const QString & text, const QString& style);

  QGroupBox * exe_path_ui_box_;
  QVBoxLayout * exe_path_ui_layout_;
  QHBoxLayout * exe_path_ui_layout_server_status_;
  QLabel * exe_path_action_server_status_desc_;
  QLabel * exe_path_action_server_status_;
  QHBoxLayout * exe_path_ui_layout_goal_status_;
  QLabel * exe_path_action_goal_status_desc_;
  QLabel * exe_path_action_goal_status_;
  QPushButton * stop_exe_path_button_;
  QCheckBox * execute_path_check_box_;
};

} // namespace rviz_mbf_plugins
