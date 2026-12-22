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
 *  abstract_navigation_server.h
 *
 *  authors:
 *    Sebastian Pütz <spuetz@uni-osnabrueck.de>
 *    Jorge Santos Simón <santos@magazino.eu>
 *
 */

#ifndef MBF_ABSTRACT_NAV__ABSTRACT_NAVIGATION_SERVER_H_
#define MBF_ABSTRACT_NAV__ABSTRACT_NAVIGATION_SERVER_H_

#include <string>

#include <memory>

#include <rclcpp_action/server.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>

#include <mbf_utility/navigation_utility.h>

#include "mbf_abstract_nav/abstract_plugin_factory_set.h"
#include "mbf_abstract_nav/abstract_plugin_manager.h"
#include "mbf_abstract_nav/abstract_planner_execution.h"
#include "mbf_abstract_nav/abstract_plan_refiner_execution.h"
#include "mbf_abstract_nav/abstract_controller_execution.h"
#include "mbf_abstract_nav/abstract_recovery_execution.h"

#include "mbf_abstract_nav/planner_action.h"
#include "mbf_abstract_nav/plan_refiner_action.h"
#include "mbf_abstract_nav/controller_action.h"
#include "mbf_abstract_nav/recovery_action.h"
#include "mbf_abstract_nav/move_base_action.h"

namespace mbf_abstract_nav
{

/**
 * @defgroup abstract_server Abstract Server
 * @brief Classes belonging to the Abstract Server level.
 */

/**
 * @defgroup navigation_server Navigation Server Classes.
 * @brief Classes combining the core logic and providing concrete implementations.
 */


//! GetPath action server
typedef rclcpp_action::Server<mbf_msgs::action::GetPath> ActionServerGetPath;
typedef rclcpp_action::ServerGoalHandle<mbf_msgs::action::GetPath> ServerGoalHandleGetPath;
typedef std::shared_ptr<ServerGoalHandleGetPath> ServerGoalHandleGetPathPtr;

//! RefinePath action server
typedef rclcpp_action::Server<mbf_msgs::action::RefinePath> ActionServerRefinePath;
typedef rclcpp_action::ServerGoalHandle<mbf_msgs::action::RefinePath> ServerGoalHandleRefinePath;
typedef std::shared_ptr<ServerGoalHandleRefinePath> ServerGoalHandleRefinePathPtr;

//! ExePath action server
typedef rclcpp_action::Server<mbf_msgs::action::ExePath> ActionServerExePath;
typedef rclcpp_action::ServerGoalHandle<mbf_msgs::action::ExePath> ServerGoalHandleExePath;
typedef std::shared_ptr<ServerGoalHandleExePath> ServerGoalHandleExePathPtr;

//! Recovery action server
typedef rclcpp_action::Server<mbf_msgs::action::Recovery> ActionServerRecovery;
typedef rclcpp_action::ServerGoalHandle<mbf_msgs::action::Recovery> ServerGoalHandleRecovery;
typedef std::shared_ptr<ServerGoalHandleRecovery> ServerGoalHandleRecoveryPtr;

//! MoveBase action server
typedef rclcpp_action::Server<mbf_msgs::action::MoveBase> ActionServerMoveBase;
typedef rclcpp_action::ServerGoalHandle<mbf_msgs::action::MoveBase> ServerGoalHandleMoveBase;
typedef std::shared_ptr<ServerGoalHandleMoveBase> ServerGoalHandleMoveBasePtr;


/**
 * @brief The AbstractNavigationServer is the abstract base class for all navigation servers in move_base_flex
 *        and bundles the @ref controller_execution "controller execution classes",the @ref planner_execution
 *        "planner execution classes" and the @ref recovery_execution "recovery execution classes". It provides
 *        the following action servers ActionServerGetPath -> callActionGetPath(), ActionServerExePath -> callActionExePath(),
 *        ActionServerRecovery -> callActionRecovery() and ActionServerMoveBase -> callActionMoveBase().
 *
 * @ingroup abstract_server navigation_server
 */
class AbstractNavigationServer
{
public:
  /**
   * @brief Constructor, reads all parameters and initializes all action servers and creates the plugin instances.
   *        Parameters are the concrete implementations of the abstract classes.
   * @param tf_listener_ptr shared pointer to the common TransformListener buffering transformations
   * @param node The node the server runs on
   * @param plugin_factory_set The plugin factories that create and initialize the plugins; may be null
   */
  AbstractNavigationServer(const TFPtr & tf_listener_ptr, const rclcpp::Node::SharedPtr & node,
                           AbstractPluginFactorySet::Ptr plugin_factory_set = nullptr);

  /**
   * @brief Destructor
   */
  virtual ~AbstractNavigationServer();

  virtual void stop();

  /**
   * @brief Create a new abstract planner execution.
   * @param plugin_name Name of the planner to use.
   * @param plugin_ptr Shared pointer to the plugin to use.
   * @return Shared pointer to a new @ref planner_execution "PlannerExecution".
   */
  virtual mbf_abstract_nav::AbstractPlannerExecution::Ptr newPlannerExecution(
    const std::string & plugin_name,
    const mbf_abstract_core::AbstractPlanner::Ptr & plugin_ptr);

  /**
   * @brief Create a new abstract plan refiner execution.
   * @param plugin_name Name of the plan refiner to use.
   * @param plugin_ptr Shared pointer to the plugin to use.
   * @return Shared pointer to a new @ref plan_refiner_execution "PlanRefinerExecution".
   */
  virtual mbf_abstract_nav::AbstractPlanRefinerExecution::Ptr newPlanRefinerExecution(
    const std::string & plugin_name,
    const mbf_abstract_core::AbstractPlanRefiner::Ptr & plugin_ptr);

  /**
   * @brief Create a new abstract controller execution.
   * @param plugin_name Name of the controller to use.
   * @param plugin_ptr Shared pointer to the plugin to use.
   * @return Shared pointer to a new @ref controller_execution "ControllerExecution".
   */
  virtual mbf_abstract_nav::AbstractControllerExecution::Ptr newControllerExecution(
    const std::string & plugin_name,
    const mbf_abstract_core::AbstractController::Ptr & plugin_ptr);

  /**
   * @brief Create a new abstract recovery behavior execution.
   * @param plugin_name Name of the recovery behavior to run.
   * @param plugin_ptr Shared pointer to the plugin to use
   * @return Shared pointer to a new @ref recovery_execution "RecoveryExecution".
   */
  virtual mbf_abstract_nav::AbstractRecoveryExecution::Ptr newRecoveryExecution(
    const std::string & plugin_name,
    const mbf_abstract_core::AbstractRecovery::Ptr & plugin_ptr);

  /**
   * @brief Loads the plugin associated with the given planner_type parameter. By default, the first plugin factory
   *        of plugin_factory_set_ that declares the type creates it. Override to load plugins differently.
   * @param planner_type The type of the planner plugin to load.
   * @return Pointer to the loaded plugin, or an empty pointer if loading failed
   */
  virtual mbf_abstract_core::AbstractPlanner::Ptr loadPlannerPlugin(
    const std::string & planner_type);

  /**
   * @brief Loads the plugin associated with the given plan refiner type parameter. By default, the first plugin
   *        factory of plugin_factory_set_ that declares the type creates it. Override to load plugins differently.
   * @param plan_refiner_type The type of the plan refiner plugin
   * @return A shared pointer to a new loaded plan refiner, if the plan refiner plugin was loaded successfully,
   *         an empty pointer otherwise.
   */
  virtual mbf_abstract_core::AbstractPlanRefiner::Ptr loadPlanRefinerPlugin(
    const std::string & plan_refiner_type);

  /**
   * @brief Loads the plugin associated with the given controller type parameter. By default, the first plugin
   *        factory of plugin_factory_set_ that declares the type creates it. Override to load plugins differently.
   * @param controller_type The type of the controller plugin
   * @return A shared pointer to a new loaded controller, if the controller plugin was loaded successfully,
   *         an empty pointer otherwise.
   */
  virtual mbf_abstract_core::AbstractController::Ptr loadControllerPlugin(
    const std::string & controller_type);

  /**
   * @brief Loads a Recovery plugin associated with given recovery type parameter. By default, the first plugin
   *        factory of plugin_factory_set_ that declares the type creates it. Override to load plugins differently.
   * @param recovery_name The name of the Recovery plugin
   * @return A shared pointer to a Recovery plugin, if the plugin was loaded successfully, an empty pointer otherwise.
   */
  virtual mbf_abstract_core::AbstractRecovery::Ptr loadRecoveryPlugin(
    const std::string & recovery_type);

  /**
   * @brief Initializes the planner. By default, the first plugin factory of plugin_factory_set_ whose plugin type
   *        matches initializes it. Override to initialize plugins differently.
   * @param name The name of the planner
   * @param planner_ptr pointer to the planner object which corresponds to the name param
   * @return true if init succeeded, false otherwise
   */
  virtual bool initializePlannerPlugin(
    const std::string & name,
    const mbf_abstract_core::AbstractPlanner::Ptr & planner_ptr
  );

  /**
   * @brief Initializes the plan refiner. By default, the first plugin factory of plugin_factory_set_ whose plugin
   *        type matches initializes it. Override to initialize plugins differently.
   * @param name The name of the plan refiner
   * @param plan_refiner_ptr pointer to the plan refiner object which corresponds to the name param
   * @return true if init succeeded, false otherwise
   */
  virtual bool initializePlanRefinerPlugin(
    const std::string & name,
    const mbf_abstract_core::AbstractPlanRefiner::Ptr & plan_refiner_ptr
  );

  /**
   * @brief Initializes the controller. By default, the first plugin factory of plugin_factory_set_ whose plugin
   *        type matches initializes it. Override to initialize plugins differently.
   * @param name The name of the controller
   * @param controller_ptr pointer to the controller object which corresponds to the name param
   * @return true if init succeeded, false otherwise
   */
  virtual bool initializeControllerPlugin(
    const std::string & name,
    const mbf_abstract_core::AbstractController::Ptr & controller_ptr
  );

  /**
   * @brief Initializes the recovery behavior. By default, the first plugin factory of plugin_factory_set_ whose
   *        plugin type matches initializes it. Override to initialize plugins differently.
   * @param name The name of the recovery behavior
   * @param behavior_ptr pointer to the recovery behavior object which corresponds to the name param
   * @return true if init succeeded, false otherwise
   */
  virtual bool initializeRecoveryPlugin(
    const std::string & name,
    const mbf_abstract_core::AbstractRecovery::Ptr & behavior_ptr
  );

  virtual rclcpp_action::GoalResponse handleGoalGetPath(
    const rclcpp_action::GoalUUID & uuid,
    mbf_msgs::action::GetPath::Goal::ConstSharedPtr goal);

  /**
   * @brief GetPath action execution method. This method will be called if the action server receives a goal
   * @param goal SimpleActionServer goal containing all necessary parameters for the action execution. See the action
   *        definitions in mbf_msgs.
   */
  virtual void callActionGetPath(ServerGoalHandleGetPathPtr goal_handle);

  virtual rclcpp_action::CancelResponse cancelActionGetPath(ServerGoalHandleGetPathPtr goal_handle);

  virtual rclcpp_action::GoalResponse handleGoalRefinePath(
    const rclcpp_action::GoalUUID & uuid,
    mbf_msgs::action::RefinePath::Goal::ConstSharedPtr goal);

  /**
   * @brief RefinePath action execution method. This method will be called if the action server receives a goal
   * @param goal SimpleActionServer goal containing all necessary parameters for the action execution. See the action
   *        definitions in mbf_msgs.
   */
  virtual void callActionRefinePath(ServerGoalHandleRefinePathPtr goal_handle);

  virtual rclcpp_action::CancelResponse cancelActionRefinePath(
    ServerGoalHandleRefinePathPtr goal_handle);

  virtual rclcpp_action::GoalResponse handleGoalExePath(
    const rclcpp_action::GoalUUID & uuid,
    mbf_msgs::action::ExePath::Goal::ConstSharedPtr goal);

  /**
   * @brief ExePath action execution method. This method will be called if the action server receives a goal
   * @param goal SimpleActionServer goal containing all necessary parameters for the action execution. See the action
   *        definitions in mbf_msgs.
   */
  virtual void callActionExePath(ServerGoalHandleExePathPtr goal_handle);

  virtual rclcpp_action::CancelResponse cancelActionExePath(ServerGoalHandleExePathPtr goal_handle);

  virtual rclcpp_action::GoalResponse handleGoalRecovery(
    const rclcpp_action::GoalUUID & uuid,
    mbf_msgs::action::Recovery::Goal::ConstSharedPtr goal);

  /**
   * @brief Recovery action execution method. This method will be called if the action server receives a goal
   * @param goal SimpleActionServer goal containing all necessary parameters for the action execution. See the action
   *        definitions in mbf_msgs.
   */
  virtual void callActionRecovery(ServerGoalHandleRecoveryPtr goal_handle);

  virtual rclcpp_action::CancelResponse cancelActionRecovery(
    ServerGoalHandleRecoveryPtr goal_handle);

  virtual rclcpp_action::GoalResponse handleGoalMoveBase(
    const rclcpp_action::GoalUUID & uuid,
    mbf_msgs::action::MoveBase::Goal::ConstSharedPtr goal);

  /**
   * @brief MoveBase action execution method. This method will be called if the action server receives a goal
   * @param goal SimpleActionServer goal containing all necessary parameters for the action execution. See the action
   *        definitions in mbf_msgs.
   */
  virtual void callActionMoveBase(ServerGoalHandleMoveBasePtr goal_handle);

  virtual rclcpp_action::CancelResponse cancelActionMoveBase(
    ServerGoalHandleMoveBasePtr goal_handle);

  /**
   * @brief initializes all server components. Initializing the plugins of the @ref planner_execution "Planner", the
   *        @ref controller_execution "Controller", and the @ref recovery_execution "Recovery Behavior".
   */
  virtual void initializeServerComponents();

protected:
  /**
   * @brief Transforms a plan to the global frame (global_frame_) coord system.
   * @param plan Input plan to be transformed.
   * @param global_plan Output plan, which is then transformed to the global frame.
   * @return true, if the transformation succeeded, false otherwise
   */
  bool transformPlanToGlobalFrame(
    std::vector<geometry_msgs::msg::PoseStamped> & plan,
    std::vector<geometry_msgs::msg::PoseStamped> & global_plan);

  //! Creates and initializes the plugins; may be null. Declared first, so that it is destructed last, after all
  //! plugins it created.
  AbstractPluginFactorySet::Ptr plugin_factory_set_;

  //! Ptr to node for logging, params and communication with other nodes
  rclcpp::Node::SharedPtr node_;

  AbstractPluginManager<mbf_abstract_core::AbstractPlanner> planner_plugin_manager_;
  AbstractPluginManager<mbf_abstract_core::AbstractPlanRefiner> plan_refiner_plugin_manager_;
  AbstractPluginManager<mbf_abstract_core::AbstractController> controller_plugin_manager_;
  AbstractPluginManager<mbf_abstract_core::AbstractRecovery> recovery_plugin_manager_;

  //! shared pointer to the Recovery action server
  ActionServerRecovery::SharedPtr action_server_recovery_ptr_;

  //! shared pointer to the ExePath action server
  ActionServerExePath::SharedPtr action_server_exe_path_ptr_;

  //! shared pointer to the RefinePath action server
  ActionServerRefinePath::SharedPtr action_server_refine_path_ptr_;

  //! shared pointer to the GetPath action server
  ActionServerGetPath::SharedPtr action_server_get_path_ptr_;

  //! shared pointer to the MoveBase action server
  ActionServerMoveBase::SharedPtr action_server_move_base_ptr_;

  PlannerAction::Ptr planner_action_;
  PlanRefinerAction::Ptr plan_refiner_action_;
  ControllerAction::Ptr controller_action_;
  RecoveryAction::Ptr recovery_action_;
  MoveBaseAction::Ptr move_base_action_;

  //! the robot frame, to get the current robot pose in the global_frame_
  std::string robot_frame_;

  //! the odometry frame, in which the robot is moving
  std::string odom_frame_;

  //! the global frame, in which the robot is moving
  std::string global_frame_;

  //! shared pointer to the common TransformListener
  const TFPtr tf_listener_ptr_;

  //! cmd_vel publisher for all controller execution objects
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr vel_pub_;

  //! current_goal publisher for all controller execution objects
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;

  //! current robot state
  mbf_utility::RobotInformation::Ptr robot_info_;

private:
  //! Getter of AbstractPluginFactorySet that returns the plugin factories of one plugin kind.
  template<typename I>
  using FactoryListGetter = AbstractPluginFactorySet::FactoryList<I> (AbstractPluginFactorySet::*)();

  /**
   * @brief Creates a plugin of the given type with the first plugin factory that declares it. Does not initialize it.
   * @return The plugin, or an empty pointer if there is no plugin factory set, no plugin factory declares the type
   *         or creating it failed.
   */
  template<typename I>
  I createWithPluginFactories(FactoryListGetter<I> get_plugin_factories, const std::string & type,
                              const std::string & kind);

  /**
   * @brief Initializes the plugin with the first plugin factory whose plugin type it matches.
   * @return true if a plugin factory initialized it.
   */
  template<typename I>
  bool initializeWithPluginFactories(FactoryListGetter<I> get_plugin_factories, const std::string & name,
                                     const I & plugin_ptr, const std::string & kind);
};

} /* namespace mbf_abstract_nav */

#endif /* MBF_ABSTRACT_NAV__ABSTRACT_NAVIGATION_SERVER_H_ */
