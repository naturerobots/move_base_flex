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


#include "rviz_mbf_plugins/mbf_goal_actions_panel.hpp"

#include <functional>

#include <rviz_common/display_context.hpp>
#include <QGroupBox>
#include <QScrollArea>
#include <QVBoxLayout>
#include <QMetaObject>

#include <mbf_msgs/action/exe_path.hpp>

#include <algorithm>
#include <atomic>

namespace rviz_mbf_plugins
{

constexpr auto notset_goal_input_topic = "pick topic";
constexpr auto notset_action_server_path = "input action server";

// Color scheme for status messages

static const QString status_success   = "background-color: #90EE90; color: #1a1a1a;";   // Light green, dark text
static const QString status_error     = "background-color: #FFB6C6; color: #ffffff;";   // Light red, white text
static const QString status_warning   = "background-color: #FFE4B5; color: #1a1a1a;";   // Light orange, dark text
static const QString status_info      = "background-color: #ADD8E6; color: #1a1a1a;";   // Light blue, dark text
static const QString status_neutral   = "background-color: #D3D3D3; color: #1a1a1a;";   // Light gray, dark text

MbfGoalActionsPanel::MbfGoalActionsPanel(QWidget * parent)
: Panel(parent)
  , goal_retry_cnt_(0)
{
  constructProperties();
  constructGoalInputWidget();
  constructGetPathWidget();
  constructRefinePathWidget();
  constructExePathWidget();

  // outermost layout: put different widgets in vertical box
  ui_layout_ = new QVBoxLayout();
  ui_layout_->addWidget(goal_input_ui_box_);
  ui_layout_->addWidget(get_path_ui_box_);
  ui_layout_->addWidget(refine_path_ui_box_);
  ui_layout_->addWidget(exe_path_ui_box_);
  ui_layout_->addStretch(1); // do not stretch the boxes if the panel is higher than needed

  // the panel grows with every refiner, so make it scrollable
  auto * content = new QWidget();
  content->setLayout(ui_layout_);
  auto * scroll_area = new QScrollArea();
  scroll_area->setWidgetResizable(true);
  scroll_area->setFrameShape(QFrame::NoFrame);
  scroll_area->setWidget(content);
  auto * panel_layout = new QVBoxLayout();
  panel_layout->setContentsMargins(0, 0, 0, 0);
  panel_layout->addWidget(scroll_area);
  setLayout(panel_layout);

  // Wire status signals to widget updates. AutoConnection: direct on GUI thread, queued from other threads.
  connect(this, &MbfGoalActionsPanel::goalInputStatusChanged,
    this, [this](const QString& t, const QString& s) {
      goal_input_status_->setText(t);
      goal_input_status_->setStyleSheet(s);
    });
  connect(this, &MbfGoalActionsPanel::getPathServerStatusChanged,
    this, [this](const QString& t, const QString& s) {
      get_path_action_server_status_->setText(t);
      get_path_action_server_status_->setStyleSheet(s);
    });
  connect(this, &MbfGoalActionsPanel::getPathGoalStatusChanged,
    this, [this](const QString& t, const QString& s) {
      get_path_action_goal_status_->setText(t);
      get_path_action_goal_status_->setStyleSheet(s);
    });
  connect(this, &MbfGoalActionsPanel::refinePathServerStatusChanged,
    this, [this](const QString& t, const QString& s) {
      refine_path_action_server_status_->setText(t);
      refine_path_action_server_status_->setStyleSheet(s);
    });
  connect(this, &MbfGoalActionsPanel::refinePathGoalStatusChanged,
    this, [this](const QString& t, const QString& s) {
      refine_path_action_goal_status_->setText(t);
      refine_path_action_goal_status_->setStyleSheet(s);
    });
  connect(this, &MbfGoalActionsPanel::exePathServerStatusChanged,
    this, [this](const QString& t, const QString& s) {
      exe_path_action_server_status_->setText(t);
      exe_path_action_server_status_->setStyleSheet(s);
    });
  connect(this, &MbfGoalActionsPanel::exePathGoalStatusChanged,
    this, [this](const QString& t, const QString& s) {
      exe_path_action_goal_status_->setText(t);
      exe_path_action_goal_status_->setStyleSheet(s);
    });
}

MbfGoalActionsPanel::~MbfGoalActionsPanel() {

  // joining threads here
  conn_check_thread_get_path_stop_ = true;
  if(conn_check_thread_get_path_.joinable())
  {
    conn_check_thread_get_path_.join();
  }
  conn_check_thread_exe_path_stop_ = true;
  if(conn_check_thread_exe_path_.joinable())
  {
    conn_check_thread_exe_path_.join();
  }
  executor_thread_stop_ = true;
  if(executor_thread_.joinable())
  {
    executor_thread_.join();
  }
}

void MbfGoalActionsPanel::constructProperties()
{
  goal_input_topic_ = new rviz_common::properties::RosTopicProperty(
    "Goal Topic", notset_goal_input_topic,
    QString::fromStdString(rosidl_generator_traits::name<geometry_msgs::msg::PoseStamped>()),
    "Goal input topic to subscribe to",
    nullptr,
    SLOT(updateGoalInputSubscription()), this);
  
  get_path_action_server_path_ = new rviz_common::properties::RosActionProperty(
    "Planner Action", notset_action_server_path, "mbf_msgs/action/GetPath",
    "ROS path to move base flex get_path action server",
    nullptr,
    SLOT(updateGetPathActionClient()), this);

  planner_name_property_ = new rviz_common::properties::EditableEnumProperty(
    "Planner Name", "", "Key name of planner to use (must defined in config), e.g. 'GridBased' or 'mesh_planner'");
  // Keep cached name in sync with the property (signal runs on GUI thread)
  connect(planner_name_property_, &rviz_common::properties::Property::changed, this, [this]() {
    std::unique_lock<std::mutex> lock(get_path_action_client_mutex_);
    get_path_planner_name_ = planner_name_property_->getStdString();
  });

  refine_path_action_server_path_ = new rviz_common::properties::RosActionProperty(
    "Refiner Action", notset_action_server_path, "mbf_msgs/action/RefinePath",
    "ROS path to move base flex refine_path action server. Only needed if refiners are used",
    nullptr,
    SLOT(updateRefinePathActionClient()), this);

  exe_path_action_server_path_ = new rviz_common::properties::RosActionProperty(
    "Controller Action", notset_action_server_path, "mbf_msgs/action/ExePath",
    "ROS path to move base flex exe_path action server",
    nullptr,
    SLOT(updateExePathActionClient()), this);

  controller_name_property_ = new rviz_common::properties::EditableEnumProperty(
    "Controller Name", "", "Key name of planner to use (must defined in config), e.g. 'mppi' or 'mesh_controller'");
  // Keep cached name in sync with the property (signal runs on GUI thread)
  connect(controller_name_property_, &rviz_common::properties::Property::changed, this, [this]() {
    std::unique_lock<std::mutex> lock(exe_path_action_client_mutex_);
    exe_path_controller_name_ = controller_name_property_->getStdString();
  });
}

rviz_common::properties::PropertyTreeWidget * MbfGoalActionsPanel::createPropertyTreeWidget(
  const std::vector<rviz_common::properties::Property *> & properties)
{
  auto * model = new rviz_common::properties::PropertyTreeModel(new rviz_common::properties::Property());
  for(rviz_common::properties::Property * property : properties)
  {
    model->getRoot()->addChild(property);
  }

  auto * widget = new rviz_common::properties::PropertyTreeWidget();
  widget->setModel(model);
  // exactly fit the properties
  widget->setVerticalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  widget->setFixedHeight(widget->sizeHintForRow(0) * static_cast<int>(properties.size()) + 2 * widget->frameWidth());
  return widget;
}

void MbfGoalActionsPanel::constructGoalInputWidget()
{
  goal_input_status_ = new QLabel("Waiting");
  goal_input_status_->setStyleSheet(status_neutral);
  auto * status_layout = new QHBoxLayout();
  status_layout->addWidget(new QLabel("Goal:"));
  status_layout->addWidget(goal_input_status_);

  goal_input_ui_layout_ = new QVBoxLayout();
  goal_input_ui_layout_->addWidget(createPropertyTreeWidget({goal_input_topic_}));
  goal_input_ui_layout_->addLayout(status_layout);
  goal_input_ui_box_ = new QGroupBox("Goal Input");
  goal_input_ui_box_->setLayout(goal_input_ui_layout_);
}

void MbfGoalActionsPanel::constructGetPathWidget()
{
  get_path_ui_layout_server_status_ = new QHBoxLayout();
  get_path_action_server_status_desc_ = new QLabel("Server:");
  get_path_action_server_status_ = new QLabel("input path");
  get_path_ui_layout_server_status_->addWidget(get_path_action_server_status_desc_);
  get_path_ui_layout_server_status_->addWidget(get_path_action_server_status_);

  get_path_ui_layout_goal_status_ = new QHBoxLayout();
  get_path_action_goal_status_desc_ = new QLabel("Goal:");
  get_path_action_goal_status_ = new QLabel("None sent yet");
  get_path_action_goal_status_->setWordWrap(true);
  get_path_ui_layout_goal_status_->addWidget(get_path_action_goal_status_desc_);
  get_path_ui_layout_goal_status_->addWidget(get_path_action_goal_status_);

  stop_get_path_button_ = new QPushButton("Stop Planner Action");
  connect(stop_get_path_button_, &QPushButton::clicked, this, &MbfGoalActionsPanel::stopGetPathAction);

  get_path_ui_layout_ = new QVBoxLayout();
  get_path_ui_layout_->addWidget(createPropertyTreeWidget({get_path_action_server_path_, planner_name_property_}));
  get_path_ui_layout_->addLayout(get_path_ui_layout_server_status_);
  get_path_ui_layout_->addLayout(get_path_ui_layout_goal_status_);
  get_path_ui_layout_->addWidget(stop_get_path_button_);

  get_path_ui_box_ = new QGroupBox("Get Path");
  get_path_ui_box_->setLayout(get_path_ui_layout_);
}

void MbfGoalActionsPanel::constructRefinePathWidget()
{
  refine_path_action_server_status_ = new QLabel("input path");
  auto * server_status_layout = new QHBoxLayout();
  server_status_layout->addWidget(new QLabel("Server:"));
  server_status_layout->addWidget(refine_path_action_server_status_);

  refiner_chain_ui_layout_ = new QVBoxLayout();

  add_refiner_button_ = new QPushButton("Add Refiner");
  add_refiner_button_->setEnabled(false);
  connect(add_refiner_button_, &QPushButton::clicked, this, [this]() {
    addRefiner(available_refiners_.value(0));
    Q_EMIT configChanged();
  });

  refine_path_action_goal_status_ = new QLabel("None sent yet");
  refine_path_action_goal_status_->setWordWrap(true);
  auto * goal_status_layout = new QHBoxLayout();
  goal_status_layout->addWidget(new QLabel("Goal:"));
  goal_status_layout->addWidget(refine_path_action_goal_status_);

  auto * stop_button = new QPushButton("Stop Refiner Action");
  connect(stop_button, &QPushButton::clicked, this, &MbfGoalActionsPanel::stopRefinePathAction);

  auto * layout = new QVBoxLayout();
  layout->addWidget(createPropertyTreeWidget({refine_path_action_server_path_}));
  layout->addLayout(server_status_layout);
  layout->addLayout(refiner_chain_ui_layout_);
  layout->addWidget(add_refiner_button_);
  layout->addLayout(goal_status_layout);
  layout->addWidget(stop_button);

  refine_path_ui_box_ = new QGroupBox("Refine Path");
  refine_path_ui_box_->setLayout(layout);
}

void MbfGoalActionsPanel::addRefiner(const QString & name)
{
  auto * combo_box = new QComboBox();
  combo_box->addItems(available_refiners_);
  if(combo_box->findText(name) < 0)
  {
    combo_box->addItem(name); // from the RViz config, but not known by the server (yet)
  }
  combo_box->setCurrentText(name);
  auto * remove_button = new QPushButton("Remove");

  auto * row = new QWidget();
  auto * row_layout = new QHBoxLayout(row);
  row_layout->setContentsMargins(0, 0, 0, 0);
  row_layout->addWidget(combo_box, 1);
  row_layout->addWidget(remove_button);
  refiner_chain_ui_layout_->addWidget(row);
  refiner_combo_boxes_.push_back(combo_box);

  connect(combo_box, &QComboBox::currentTextChanged, this, [this]() {
    cacheSelectedRefiners();
    Q_EMIT configChanged();
  });
  connect(remove_button, &QPushButton::clicked, this, [this, row, combo_box]() {
    refiner_combo_boxes_.erase(std::find(refiner_combo_boxes_.begin(), refiner_combo_boxes_.end(), combo_box));
    row->deleteLater();
    cacheSelectedRefiners();
    Q_EMIT configChanged();
  });
  cacheSelectedRefiners();
}

void MbfGoalActionsPanel::setAvailableRefiners(const std::vector<std::string> & names)
{
  available_refiners_.clear();
  for(const std::string & name : names)
  {
    available_refiners_.append(QString::fromStdString(name));
  }
  add_refiner_button_->setEnabled(!available_refiners_.isEmpty());

  for(QComboBox * combo_box : refiner_combo_boxes_)
  {
    const QSignalBlocker blocker(combo_box);
    const QString selected = combo_box->currentText();
    combo_box->clear();
    combo_box->addItems(available_refiners_);
    if(combo_box->findText(selected) < 0)
    {
      combo_box->addItem(selected);
    }
    combo_box->setCurrentText(selected);
  }
}

void MbfGoalActionsPanel::cacheSelectedRefiners()
{
  std::vector<std::string> selected;
  for(const QComboBox * combo_box : refiner_combo_boxes_)
  {
    selected.push_back(combo_box->currentText().toStdString());
  }
  std::unique_lock<std::mutex> lock(refine_path_action_client_mutex_);
  selected_refiners_ = selected;
}

void MbfGoalActionsPanel::constructExePathWidget()
{
  exe_path_ui_layout_server_status_ = new QHBoxLayout();
  exe_path_action_server_status_desc_ = new QLabel("Server:");
  exe_path_action_server_status_ = new QLabel("input path");
  exe_path_ui_layout_server_status_->addWidget(exe_path_action_server_status_desc_);
  exe_path_ui_layout_server_status_->addWidget(exe_path_action_server_status_);

  exe_path_ui_layout_goal_status_ = new QHBoxLayout();
  exe_path_action_goal_status_desc_ = new QLabel("Goal:");
  exe_path_action_goal_status_ = new QLabel("None sent yet");
  exe_path_action_goal_status_->setWordWrap(true);
  exe_path_ui_layout_goal_status_->addWidget(exe_path_action_goal_status_desc_);
  exe_path_ui_layout_goal_status_->addWidget(exe_path_action_goal_status_);

  execute_path_check_box_ = new QCheckBox("Execute path");
  execute_path_check_box_->setToolTip("Uncheck to only plan and refine. Does not stop a running controller");
  execute_path_check_box_->setChecked(execute_path_);
  connect(execute_path_check_box_, &QCheckBox::toggled, this, [this](bool checked) {
    execute_path_ = checked;
    Q_EMIT configChanged();
  });

  stop_exe_path_button_ = new QPushButton("Stop Controller Action");
  connect(stop_exe_path_button_, &QPushButton::clicked, this, &MbfGoalActionsPanel::stopExePathAction);

  exe_path_ui_layout_ = new QVBoxLayout();
  exe_path_ui_layout_->addWidget(createPropertyTreeWidget({exe_path_action_server_path_, controller_name_property_}));
  exe_path_ui_layout_->addWidget(execute_path_check_box_);
  exe_path_ui_layout_->addLayout(exe_path_ui_layout_server_status_);
  exe_path_ui_layout_->addLayout(exe_path_ui_layout_goal_status_);
  exe_path_ui_layout_->addWidget(stop_exe_path_button_);

  exe_path_ui_box_ = new QGroupBox("Execute Path");
  exe_path_ui_box_->setLayout(exe_path_ui_layout_);
}

void MbfGoalActionsPanel::save(rviz_common::Config config) const
{
  Panel::save(config);
  goal_input_topic_->save(config.mapMakeChild("goal_input_topic"));
  get_path_action_server_path_->save(config.mapMakeChild("get_path_action_server_path"));
  refine_path_action_server_path_->save(config.mapMakeChild("refine_path_action_server_path"));
  rviz_common::Config refiners = config.mapMakeChild("refiners");
  for(const QComboBox * combo_box : refiner_combo_boxes_)
  {
    refiners.listAppendNew().setValue(combo_box->currentText());
  }
  exe_path_action_server_path_->save(config.mapMakeChild("exe_path_action_server_path"));
  config.mapSetValue("execute_path", execute_path_check_box_->isChecked());
}

void MbfGoalActionsPanel::load(const rviz_common::Config & config)
{
  Panel::load(config);
  goal_input_topic_->load(config.mapGetChild("goal_input_topic"));
  get_path_action_server_path_->load(config.mapGetChild("get_path_action_server_path"));
  refine_path_action_server_path_->load(config.mapGetChild("refine_path_action_server_path"));
  const rviz_common::Config refiners = config.mapGetChild("refiners");
  for(int i = 0; i < refiners.listLength(); ++i)
  {
    addRefiner(refiners.listChildAt(i).getValue().toString());
  }
  exe_path_action_server_path_->load(config.mapGetChild("exe_path_action_server_path"));
  bool execute_path = true;
  config.mapGetBool("execute_path", &execute_path);
  execute_path_check_box_->setChecked(execute_path);
}

void MbfGoalActionsPanel::updateGoalInputSubscription()
{
  const std::string selected_topic = goal_input_topic_->getTopic().toStdString();
  if (selected_topic != notset_goal_input_topic) {
    goal_pose_subscription_ = ros_node_->create_subscription<geometry_msgs::msg::PoseStamped>(
      selected_topic, rclcpp::SystemDefaultsQoS(),
      std::bind(&MbfGoalActionsPanel::newGoalCallback, this, std::placeholders::_1));
  }
}

std::string node_name_guess(const std::string& topic)
{
  // this just guesses the node name and returns it.
  // split topic by first slashes from right. return first part as node name

  std::string delimiter = "/";

  size_t pos = topic.rfind(delimiter);

  if (pos != std::string::npos) {
    return topic.substr(0, pos);
  } else {
    return "";
  }
}

// returns an empty list if the parameter is not set or has another type
std::vector<std::string> get_name_list(const std::shared_future<std::vector<rclcpp::Parameter>> & future)
{
  try {
    const std::vector<rclcpp::Parameter> parameters = future.get();
    return parameters.empty() ? std::vector<std::string>() : parameters[0].as_string_array();
  } catch (const std::exception &) {
    return {};
  }
}

template<typename ActionClientT>
bool sync_cancel_goal(
  const typename ActionClientT::SharedPtr& action_client, 
  const typename ActionClientT::GoalHandle::SharedPtr& goal_handle,
  std::chrono::duration<double> timeout = std::chrono::seconds(5))
{
  using CancelResponse = typename ActionClientT::CancelResponse;
  // shared state: the callback may still fire after we gave up waiting
  auto cancel_process_finished = std::make_shared<std::atomic_bool>(false);
  auto cancel_successful = std::make_shared<std::atomic_bool>(false);
  action_client->async_cancel_goal(goal_handle, [cancel_process_finished, cancel_successful](
      const typename CancelResponse::SharedPtr & response) 
  {
    *cancel_successful = (response->return_code == CancelResponse::ERROR_NONE);
    *cancel_process_finished = true;
  });
  // wait for cancel process to finish (with timeout)
  auto start_time = std::chrono::steady_clock::now();
  while (!*cancel_process_finished) {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    if (std::chrono::steady_clock::now() - start_time > timeout) {
      break;
    }
  }

  return *cancel_successful;
}

void MbfGoalActionsPanel::updateGetPathActionClient()
{
  // Runs on the GUI thread whenever the action server property changes. Only (re-)creates the clients and never
  // waits for the server: connecting and fetching the planner list is done by the connection check thread.
  std::unique_lock<std::mutex> lock(get_path_action_client_mutex_);

  const std::string selected_server = get_path_action_server_path_->getAction().toStdString();

  if(action_client_get_path_ && selected_server == get_path_action_server_name_)
  {
    // nothing changed
    return;
  }

  // take the old client and goal out under the lock and reset the state. The cancel below must run without holding
  // the lock, because the cancel response is processed by the executor thread, whose callbacks also take the lock.
  GetPathClient::SharedPtr old_client = std::move(action_client_get_path_);
  GetPathClient::GoalHandle::SharedPtr old_goal = std::move(goal_handle_get_path_);
  planner_parameter_client_.reset();
  get_path_action_server_name_.clear();
  get_path_connected_ = false;
  planner_list_requested_ = false;
  lock.unlock();

  if(old_client && old_goal && old_client->action_server_is_ready())
  {
    // server changed or unset: cancel the active goal (skipped if the server is gone anyway)
    RCLCPP_INFO_STREAM(ros_node_->get_logger(), "Cancelling active get_path goal due to action server change...");
    setGetPathGoalStatusMessage("Cancelling active goal", status_warning);
    if(sync_cancel_goal<GetPathClient>(old_client, old_goal, std::chrono::seconds(1)))
    {
      setGetPathGoalStatusMessage("Planner action stopped", status_success);
    } else {
      setGetPathGoalStatusMessage("Failed to stop planner action", status_error);
    }
  } else {
    setGetPathGoalStatusMessage("none sent yet", status_neutral);
  }
  old_goal.reset();
  old_client.reset();

  lock.lock();

  if(selected_server == notset_action_server_path)
  {
    setGetPathServerStatusMessage("waiting for input", status_neutral);
    return;
  }

  try {
    action_client_get_path_ = rclcpp_action::create_client<mbf_msgs::action::GetPath>(ros_node_, selected_server);
  } catch (const std::exception& e) {
    RCLCPP_ERROR_STREAM(ros_node_->get_logger(), "Failed to create action client for get_path action server at " << selected_server << ": " << e.what());
    setGetPathServerStatusMessage("connection failed!", status_error);
    return;
  }

  // TODO(amock): this is a bit hacky. We extract the node name from the action server topic
  // - but if the topic was remapped we get a problem. Currently I dont know an efficient (!) solution to that problem
  get_path_node_name_ = node_name_guess(selected_server);
  RCLCPP_INFO_STREAM(ros_node_->get_logger(), "Guessed node name for planner list: " << get_path_node_name_);
  planner_parameter_client_ = std::make_shared<rclcpp::AsyncParametersClient>(ros_node_, get_path_node_name_);

  get_path_action_server_name_ = selected_server;
  setGetPathServerStatusMessage("connecting...", status_info);
}

void MbfGoalActionsPanel::checkGetPathConnection()
{
  // Runs on the connection check thread. Only non-blocking calls in here.
  std::unique_lock<std::mutex> lock(get_path_action_client_mutex_);
  if(!action_client_get_path_ || !planner_parameter_client_)
  {
    return;
  }

  if(!action_client_get_path_->action_server_is_ready())
  {
    if(get_path_connected_)
    {
      RCLCPP_WARN_STREAM(ros_node_->get_logger(), "Connection to get_path action server lost. Waiting for it to come back...");
      goal_handle_get_path_.reset();
      setGetPathGoalStatusMessage("none sent yet", status_neutral);
    }
    get_path_connected_ = false;
    planner_list_requested_ = false;
    setGetPathServerStatusMessage("waiting for server...", status_warning);
    return;
  }

  if(!get_path_connected_)
  {
    get_path_connected_ = true;
    RCLCPP_INFO_STREAM(ros_node_->get_logger(), "Connected to get_path action server at " << get_path_action_server_name_);
  }

  if(planner_list_requested_)
  {
    // the parameter callback sets the final status
    return;
  }

  if(!planner_parameter_client_->service_is_ready())
  {
    setGetPathServerStatusMessage("connecting to parameters...", status_info);
    return;
  }

  // update list of planners
  planner_list_requested_ = true;
  setGetPathServerStatusMessage("updating planner list...", status_info);
  const std::string selected_server = get_path_action_server_name_;
  planner_parameter_client_->get_parameters({"planners"},
    [this, selected_server](std::shared_future<std::vector<rclcpp::Parameter>> future) {
      // Parameter client callback runs on executor thread — marshal Qt property access to GUI thread.
      const std::vector<std::string> planners = get_name_list(future);
      QMetaObject::invokeMethod(this, [this, selected_server, planners]() {
        if(!planners.empty())
        {
          planner_name_property_->clearOptions();
          for(const std::string& planner : planners)
          {
            planner_name_property_->addOptionStd(planner);
          }
          RCLCPP_INFO_STREAM(this->ros_node_->get_logger(), "Received planner list with " << planners.size() << " entries for planner action " << selected_server);
          setGetPathServerStatusMessage("ready", status_success);
        } else {
          setGetPathServerStatusMessage("No planner found!", status_error);
          RCLCPP_WARN_STREAM(this->ros_node_->get_logger(), "No planner found for planner action " << selected_server);
        }
      }, Qt::QueuedConnection);
    });
}

void MbfGoalActionsPanel::updateRefinePathActionClient()
{
  // Runs on the GUI thread, see updateGetPathActionClient
  const std::string selected_server = refine_path_action_server_path_->getAction().toStdString();
  {
    std::unique_lock<std::mutex> lock(refine_path_action_client_mutex_);
    if(action_client_refine_path_ && selected_server == refine_path_action_server_name_)
    {
      // nothing changed
      return;
    }
  }

  stopRefineChain();
  setRefinePathGoalStatusMessage("none sent yet", status_neutral);

  std::unique_lock<std::mutex> lock(refine_path_action_client_mutex_);
  action_client_refine_path_.reset();
  refiner_parameter_client_.reset();
  refine_path_action_server_name_.clear();
  refine_path_connected_ = false;
  refiner_list_requested_ = false;

  if(selected_server == notset_action_server_path)
  {
    setRefinePathServerStatusMessage("waiting for input", status_neutral);
    return;
  }

  try {
    action_client_refine_path_ = rclcpp_action::create_client<mbf_msgs::action::RefinePath>(ros_node_, selected_server);
  } catch (const std::exception& e) {
    RCLCPP_ERROR_STREAM(ros_node_->get_logger(), "Failed to create action client for refine_path action server at " << selected_server << ": " << e.what());
    setRefinePathServerStatusMessage("connection failed!", status_error);
    return;
  }
  refiner_parameter_client_ = std::make_shared<rclcpp::AsyncParametersClient>(ros_node_, node_name_guess(selected_server));
  refine_path_action_server_name_ = selected_server;
  setRefinePathServerStatusMessage("connecting...", status_info);
}

void MbfGoalActionsPanel::checkRefinePathConnection()
{
  // Runs on the connection check thread. Only non-blocking calls in here.
  std::unique_lock<std::mutex> lock(refine_path_action_client_mutex_);
  if(!action_client_refine_path_ || !refiner_parameter_client_)
  {
    return;
  }

  if(!action_client_refine_path_->action_server_is_ready())
  {
    if(refine_path_connected_)
    {
      RCLCPP_WARN_STREAM(ros_node_->get_logger(), "Connection to refine_path action server lost. Waiting for it to come back...");
      ++refine_chain_id_;
      goal_handle_refine_path_.reset();
      setRefinePathGoalStatusMessage("none sent yet", status_neutral);
    }
    refine_path_connected_ = false;
    refiner_list_requested_ = false;
    setRefinePathServerStatusMessage("waiting for server...", status_warning);
    return;
  }
  refine_path_connected_ = true;

  if(refiner_list_requested_)
  {
    // the parameter callback sets the final status
    return;
  }

  if(!refiner_parameter_client_->service_is_ready())
  {
    setRefinePathServerStatusMessage("connecting to parameters...", status_info);
    return;
  }

  // update list of refiners
  refiner_list_requested_ = true;
  setRefinePathServerStatusMessage("updating refiner list...", status_info);
  refiner_parameter_client_->get_parameters({"plan_refiners"},
    [this](std::shared_future<std::vector<rclcpp::Parameter>> future) {
      // Parameter client callback runs on executor thread — marshal Qt access to GUI thread.
      const std::vector<std::string> refiners = get_name_list(future);
      QMetaObject::invokeMethod(this, [this, refiners]() {
        setAvailableRefiners(refiners);
        if(!refiners.empty())
        {
          setRefinePathServerStatusMessage("ready", status_success);
        } else {
          setRefinePathServerStatusMessage("No refiner found!", status_warning);
        }
      }, Qt::QueuedConnection);
    });
}

void MbfGoalActionsPanel::updateExePathActionClient()
{
  // Runs on the GUI thread whenever the action server property changes. Only (re-)creates the clients and never
  // waits for the server: connecting and fetching the controller list is done by the connection check thread.
  std::unique_lock<std::mutex> lock(exe_path_action_client_mutex_);

  const std::string selected_server = exe_path_action_server_path_->getAction().toStdString();

  if(action_client_exe_path_ && selected_server == exe_path_action_server_name_)
  {
    // nothing changed
    return;
  }

  // take the old client and goal out under the lock and reset the state. The cancel below must run without holding
  // the lock, because the cancel response is processed by the executor thread, whose callbacks also take the lock.
  ExePathClient::SharedPtr old_client = std::move(action_client_exe_path_);
  ExePathClient::GoalHandle::SharedPtr old_goal = std::move(goal_handle_exe_path_);
  controller_parameter_client_.reset();
  exe_path_action_server_name_.clear();
  exe_path_connected_ = false;
  controller_list_requested_ = false;
  lock.unlock();

  if(old_client && old_goal && old_client->action_server_is_ready())
  {
    // server changed or unset: cancel the active goal (skipped if the server is gone anyway)
    RCLCPP_INFO_STREAM(ros_node_->get_logger(), "Cancelling active exe_path goal due to action server change...");
    setExePathGoalStatusMessage("Cancelling active goal", status_warning);
    if(sync_cancel_goal<ExePathClient>(old_client, old_goal, std::chrono::seconds(1)))
    {
      setExePathGoalStatusMessage("Controller action stopped", status_success);
    } else {
      setExePathGoalStatusMessage("Failed to stop controller action", status_error);
    }
  } else {
    setExePathGoalStatusMessage("none sent yet", status_neutral);
  }
  old_goal.reset();
  old_client.reset();

  lock.lock();

  if(selected_server == notset_action_server_path)
  {
    setExePathServerStatusMessage("waiting for input", status_neutral);
    return;
  }

  try {
    action_client_exe_path_ = rclcpp_action::create_client<mbf_msgs::action::ExePath>(ros_node_, selected_server);
  } catch (const std::exception& e) {
    RCLCPP_ERROR_STREAM(ros_node_->get_logger(), "Failed to create action client for exe_path action server at " << selected_server << ": " << e.what());
    setExePathServerStatusMessage("connection failed!", status_error);
    return;
  }

  // TODO(amock): this is a bit hacky. We extract the node name from the action server topic
  // - but if the topic was remapped we get a problem. Currently I dont know an efficient (!) solution to that problem
  exe_path_node_name_ = node_name_guess(selected_server);
  RCLCPP_INFO_STREAM(ros_node_->get_logger(), "Guessed node name for controller list: " << exe_path_node_name_);
  controller_parameter_client_ = std::make_shared<rclcpp::AsyncParametersClient>(ros_node_, exe_path_node_name_);

  exe_path_action_server_name_ = selected_server;
  setExePathServerStatusMessage("connecting...", status_info);
}

void MbfGoalActionsPanel::checkExePathConnection()
{
  // Runs on the connection check thread. Only non-blocking calls in here.
  std::unique_lock<std::mutex> lock(exe_path_action_client_mutex_);
  if(!action_client_exe_path_ || !controller_parameter_client_)
  {
    return;
  }

  if(!action_client_exe_path_->action_server_is_ready())
  {
    if(exe_path_connected_)
    {
      RCLCPP_WARN_STREAM(ros_node_->get_logger(), "Connection to exe_path action server lost. Waiting for it to come back...");
      goal_handle_exe_path_.reset();
      setExePathGoalStatusMessage("none sent yet", status_neutral);
    }
    exe_path_connected_ = false;
    controller_list_requested_ = false;
    setExePathServerStatusMessage("waiting for server...", status_warning);
    return;
  }

  if(!exe_path_connected_)
  {
    exe_path_connected_ = true;
    RCLCPP_INFO_STREAM(ros_node_->get_logger(), "Connected to exe_path action server at " << exe_path_action_server_name_);
  }

  if(controller_list_requested_)
  {
    // the parameter callback sets the final status
    return;
  }

  if(!controller_parameter_client_->service_is_ready())
  {
    setExePathServerStatusMessage("connecting to parameters...", status_info);
    return;
  }

  // update list of controllers
  controller_list_requested_ = true;
  setExePathServerStatusMessage("updating controller list...", status_info);
  const std::string selected_server = exe_path_action_server_name_;
  controller_parameter_client_->get_parameters({"controllers"},
    [this, selected_server](std::shared_future<std::vector<rclcpp::Parameter>> future) {
      // Parameter client callback runs on executor thread — marshal Qt property access to GUI thread.
      const std::vector<std::string> controllers = get_name_list(future);
      QMetaObject::invokeMethod(this, [this, selected_server, controllers]() {
        if(!controllers.empty())
        {
          controller_name_property_->clearOptions();
          for(const std::string& controller : controllers)
          {
            controller_name_property_->addOptionStd(controller);
          }
          RCLCPP_INFO_STREAM(this->ros_node_->get_logger(), "Received controller list with " << controllers.size() << " entries for exe_path action " << selected_server);
          setExePathServerStatusMessage("ready", status_success);
        } else {
          setExePathServerStatusMessage("No controller found!", status_error);
          RCLCPP_WARN_STREAM(this->ros_node_->get_logger(), "No controller found for exe_path action " << selected_server);
        }
      }, Qt::QueuedConnection);
    });
}

void MbfGoalActionsPanel::stopGetPathAction()
{
  std::unique_lock<std::mutex> lock(get_path_action_client_mutex_);

  if (!action_client_get_path_) 
  {
    setGetPathGoalStatusMessage("No planner action to stop", status_neutral);
    return;
  }

  if(!goal_handle_get_path_)
  {
    setGetPathGoalStatusMessage("No planner goal to stop", status_neutral);
    return;
  }

  // start stopping planner action
  setGetPathGoalStatusMessage("Stopping planner action...", status_warning);
  const auto active_goal = goal_handle_get_path_;
  action_client_get_path_->async_cancel_goal(active_goal, [this, active_goal](
      const typename GetPathClient::CancelResponse::SharedPtr & response) 
  {
    if(response->return_code == GetPathClient::CancelResponse::ERROR_NONE)
    {
      setGetPathGoalStatusMessage("Planner action stopped", status_success);
    } else {
      setGetPathGoalStatusMessage("Failed to stop planner action", status_error);
    }
    std::unique_lock<std::mutex> lock(get_path_action_client_mutex_);
    if(goal_handle_get_path_ == active_goal)
    {
      goal_handle_get_path_.reset();
    }
  });
}

void MbfGoalActionsPanel::stopRefinePathAction()
{
  // stops the whole chain, so the path is not executed either
  if(stopRefineChain())
  {
    setRefinePathGoalStatusMessage("Refiner action stopped", status_warning);
  } else {
    setRefinePathGoalStatusMessage("No refiner goal to stop", status_neutral);
  }
}

void MbfGoalActionsPanel::stopExePathAction()
{
  std::unique_lock<std::mutex> lock(exe_path_action_client_mutex_);

  if (!action_client_exe_path_) 
  {
    setExePathGoalStatusMessage("No controller action to stop", status_neutral);
    return;
  }

  if(!goal_handle_exe_path_)
  {
    setExePathGoalStatusMessage("No controller goal to stop", status_neutral);
    return;
  }

  // start stopping controller action
  setExePathGoalStatusMessage("Stopping controller action...", status_warning);
  const auto active_goal = goal_handle_exe_path_;
  action_client_exe_path_->async_cancel_goal(active_goal, [this, active_goal](
      const typename ExePathClient::CancelResponse::SharedPtr & response) 
  {
    if(response->return_code == ExePathClient::CancelResponse::ERROR_NONE)
    {
      setExePathGoalStatusMessage("Controller action stopped", status_success);
    } else {
      setExePathGoalStatusMessage("Failed to stop controller action", status_error);
    }
  });
}

void MbfGoalActionsPanel::onInitialize()
{
  const auto rviz_ros_node_abstraction = getDisplayContext()->getRosNodeAbstraction();
  goal_input_topic_->initialize(rviz_ros_node_abstraction);
  get_path_action_server_path_->initialize(rviz_ros_node_abstraction);
  refine_path_action_server_path_->initialize(rviz_ros_node_abstraction);
  exe_path_action_server_path_->initialize(rviz_ros_node_abstraction);

  // rviz node is spinned externally. But we need full control when calling action clients
  ros_node_ = rclcpp::Node::make_shared("mbf_goal_actions_panel");

  conn_check_thread_get_path_stop_ = false;
  conn_check_thread_get_path_ = std::thread([this]() -> void {
    while (rclcpp::ok() && !conn_check_thread_get_path_stop_) {
      checkGetPathConnection();
      checkRefinePathConnection();
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }
  });

  conn_check_thread_exe_path_stop_ = false;
  conn_check_thread_exe_path_ = std::thread([this]() -> void {
    while (rclcpp::ok() && !conn_check_thread_exe_path_stop_) {
      checkExePathConnection();
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }
  });

  // executor thread. needed so that actions work properly
  executor_thread_stop_ = false;
  executor_thread_ = std::thread([this]() -> void {
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(ros_node_);
    while (rclcpp::ok() && !executor_thread_stop_) {
      executor.spin_once(std::chrono::milliseconds(100));
    }
  });

} 

void MbfGoalActionsPanel::newGoalCallback(const geometry_msgs::msg::PoseStamped & msg)
{
  emit goalInputStatusChanged(QString("Received (t=%1)").arg(msg.header.stamp.sec), status_success);

  stopRefineChain();
  goal_retry_cnt_ = 0;
  current_goal_ = msg;
  mbf_msgs::action::GetPath::Goal get_path_goal;
  get_path_goal.target_pose = msg;
  get_path_goal.use_start_pose = false; // planner shall use the current robot pose

  // copy client and active goal under the lock, use the copies outside of it
  GetPathClient::SharedPtr client;
  GetPathClient::GoalHandle::SharedPtr active_goal;
  {
    std::unique_lock<std::mutex> lock(get_path_action_client_mutex_);
    get_path_goal.planner = get_path_planner_name_; // cached from GUI thread, protected by mutex
    client = action_client_get_path_;
    active_goal = goal_handle_get_path_;
  }

  if(!client)
  {
    RCLCPP_ERROR_STREAM(ros_node_->get_logger(), "Get path action client not initialized. Cannot send goal.");
    setGetPathGoalStatusMessage("Not sent: no planner action selected", status_error);
    return;
  }
  if(!client->action_server_is_ready())
  {
    RCLCPP_ERROR_STREAM(ros_node_->get_logger(), "Get_path action server is not connected. Cannot send goal.");
    setGetPathGoalStatusMessage("Not sent: planner server not connected", status_error);
    return;
  }

  if (active_goal) {
    // planner is currently active, cancel first and send the new goal afterwards
    // UI currently cannot properly handle parallel actions
    setGetPathGoalStatusMessage("Cancelling...", status_warning);
    client->async_cancel_goal(active_goal, [this, get_path_goal, active_goal](
        const typename GetPathClient::CancelResponse::SharedPtr & response)
    {
      if(response->return_code == GetPathClient::CancelResponse::ERROR_NONE)
      {
        setGetPathGoalStatusMessage("Cancelled", status_success);
      } else {
        setGetPathGoalStatusMessage("Failed to cancel active goal", status_error);
      }
      {
        std::unique_lock<std::mutex> lock(get_path_action_client_mutex_);
        if(goal_handle_get_path_ == active_goal)
        {
          goal_handle_get_path_.reset();
        }
      }
      sendGetPathGoal(get_path_goal);
    });

  } else {
    sendGetPathGoal(get_path_goal);
  }
}

void MbfGoalActionsPanel::sendGetPathGoal(const mbf_msgs::action::GetPath::Goal & goal)
{
  GetPathClient::SharedPtr client;
  {
    std::unique_lock<std::mutex> lock(get_path_action_client_mutex_);
    client = action_client_get_path_;
  }
  if(!client)
  {
    RCLCPP_ERROR_STREAM(ros_node_->get_logger(), "Get path action client not initialized when sending goal");
    setGetPathGoalStatusMessage("Goal sending failed: client not ready", status_error);
    return;
  }

  GetPathClient::SendGoalOptions options;
  const auto goal_stamp = goal.target_pose.header.stamp;
  options.goal_response_callback =
    [goal_stamp, this](const GetPathClient::GoalHandle::SharedPtr & goal_handle) {
      {
        std::unique_lock<std::mutex> lock(get_path_action_client_mutex_);
        goal_handle_get_path_ = goal_handle;
      }
      if (goal_handle) {
        setGetPathGoalStatusMessage(QString("(t=%1) accepted").arg(goal_stamp.sec), status_success);
      } else {
        setGetPathGoalStatusMessage(QString("(t=%1) rejected").arg(goal_stamp.sec), status_error);
      }
    };
  options.result_callback = std::bind(
    &MbfGoalActionsPanel::getPathResultCallback, this,
    std::placeholders::_1);

  client->async_send_goal(goal, options);
  setGetPathGoalStatusMessage(QString("(t=%1) sent, awaiting response").arg(goal_stamp.sec), status_info);
}

void MbfGoalActionsPanel::getPathResultCallback(
  const GetPathClient::GoalHandle::WrappedResult & wrapped_result)
{
  switch (wrapped_result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
    {
      setGetPathGoalStatusMessage(QString("Succeeded. Path cost %1").arg(wrapped_result.result->cost), status_success);

      stopRefineChain();
      std::unique_lock<std::mutex> refine_lock(refine_path_action_client_mutex_);
      const std::vector<std::string> refiners = selected_refiners_; // cached from GUI thread, protected by mutex
      const uint64_t chain_id = refine_chain_id_;
      refine_lock.unlock();
      if(refiners.empty())
      {
        setRefinePathGoalStatusMessage("No refiners selected", status_neutral);
      }
      refineAndExecutePath(wrapped_result.result->path, refiners, 0, chain_id);
      break;
    }
    case rclcpp_action::ResultCode::ABORTED:
      setGetPathGoalStatusMessage(QString("Aborted. %1").arg(QString::fromStdString(wrapped_result.result->message)), status_error);
      break;
    case rclcpp_action::ResultCode::CANCELED:
      setGetPathGoalStatusMessage(QString("Cancelled. %1").arg(QString::fromStdString(wrapped_result.result->message)), status_warning);
      break;
    default:
      setGetPathGoalStatusMessage("Error: Unknown action result code", status_error);
      break;
  }

  // only forget the goal handle if it still belongs to this goal (a newer goal may already be active)
  std::unique_lock<std::mutex> lock(get_path_action_client_mutex_);
  if(goal_handle_get_path_ && goal_handle_get_path_->get_goal_id() == wrapped_result.goal_id)
  {
    goal_handle_get_path_.reset();
  }
}

void MbfGoalActionsPanel::refineAndExecutePath(
  const nav_msgs::msg::Path & path, const std::vector<std::string> & refiners, size_t idx, uint64_t chain_id)
{
  if(idx >= refiners.size())
  {
    executePath(path);
    return;
  }

  RefinePathClient::SharedPtr client;
  {
    std::unique_lock<std::mutex> lock(refine_path_action_client_mutex_);
    if(chain_id != refine_chain_id_)
    {
      return;
    }
    client = action_client_refine_path_;
  }

  // never execute the unrefined path if refiners are selected
  if(!client || !client->action_server_is_ready())
  {
    RCLCPP_ERROR_STREAM(ros_node_->get_logger(), "Refine_path action server is not connected. Path is not executed.");
    setRefinePathGoalStatusMessage("Not sent: refiner server not connected", status_error);
    return;
  }

  mbf_msgs::action::RefinePath::Goal goal;
  goal.path = path;
  goal.refiner = refiners[idx];
  const QString progress = QString("%1/%2 %3").arg(idx + 1).arg(refiners.size()).arg(QString::fromStdString(refiners[idx]));

  RefinePathClient::SendGoalOptions options;
  options.goal_response_callback =
    [this, client, progress, chain_id](const RefinePathClient::GoalHandle::SharedPtr & goal_handle) {
      std::unique_lock<std::mutex> lock(refine_path_action_client_mutex_);
      if(chain_id != refine_chain_id_)
      {
        // stopped before the server accepted the goal
        lock.unlock();
        if(goal_handle)
        {
          client->async_cancel_goal(goal_handle);
        }
        return;
      }
      goal_handle_refine_path_ = goal_handle;
      if(goal_handle) {
        setRefinePathGoalStatusMessage(progress + " running", status_info);
      } else {
        setRefinePathGoalStatusMessage(progress + " rejected", status_error);
      }
    };
  options.result_callback =
    [this, refiners, idx, progress, chain_id](const RefinePathClient::GoalHandle::WrappedResult & wrapped_result) {
      {
        std::unique_lock<std::mutex> lock(refine_path_action_client_mutex_);
        if(chain_id != refine_chain_id_)
        {
          return;
        }
        goal_handle_refine_path_.reset();
      }

      const QString message = QString::fromStdString(wrapped_result.result->message);
      if(wrapped_result.code == rclcpp_action::ResultCode::CANCELED)
      {
        setRefinePathGoalStatusMessage(progress + " cancelled. " + message, status_warning);
        return;
      }
      if(wrapped_result.code != rclcpp_action::ResultCode::SUCCEEDED || wrapped_result.result->refined_path.poses.empty())
      {
        setRefinePathGoalStatusMessage(progress + " failed. " + message, status_error);
        return;
      }
      setRefinePathGoalStatusMessage(progress + " succeeded. " + message, status_success);
      refineAndExecutePath(wrapped_result.result->refined_path, refiners, idx + 1, chain_id);
    };

  setRefinePathGoalStatusMessage(progress + " sent, awaiting response", status_info);
  client->async_send_goal(goal, options);
}

RefinePathClient::GoalHandle::SharedPtr MbfGoalActionsPanel::stopRefineChain()
{
  RefinePathClient::SharedPtr client;
  RefinePathClient::GoalHandle::SharedPtr active_goal;
  {
    std::unique_lock<std::mutex> lock(refine_path_action_client_mutex_);
    ++refine_chain_id_;
    client = action_client_refine_path_;
    active_goal = std::move(goal_handle_refine_path_);
    goal_handle_refine_path_.reset();
  }

  if(client && active_goal)
  {
    try {
      client->async_cancel_goal(active_goal);
    } catch (const rclcpp_action::exceptions::UnknownGoalHandleError &) {
      // goal finished in the meantime
    }
  }
  return active_goal;
}

void MbfGoalActionsPanel::executePath(const nav_msgs::msg::Path & path)
{
  if(!execute_path_)
  {
    setExePathGoalStatusMessage("Skipped", status_neutral);
    return;
  }

  mbf_msgs::action::ExePath::Goal exe_path_goal;
  exe_path_goal.path = path;

  // copy client and active goal under the lock, use the copies outside of it
  ExePathClient::SharedPtr client;
  ExePathClient::GoalHandle::SharedPtr active_goal;
  {
    std::unique_lock<std::mutex> lock(exe_path_action_client_mutex_);
    exe_path_goal.controller = exe_path_controller_name_; // cached from GUI thread, protected by mutex
    client = action_client_exe_path_;
    active_goal = goal_handle_exe_path_;
  }

  if(!client)
  {
    RCLCPP_ERROR_STREAM(ros_node_->get_logger(), "Exe_path action client not initialized. Cannot send goal.");
    setExePathGoalStatusMessage("Not sent: no controller action selected", status_error);
    return;
  }
  if(!client->action_server_is_ready())
  {
    RCLCPP_ERROR_STREAM(ros_node_->get_logger(), "Exe_path action server is not connected. Cannot send goal.");
    setExePathGoalStatusMessage("Not sent: controller server not connected", status_error);
    return;
  }

  // move_base_flex allows smooth transitions when replanning by sending a new goal *without*
  // cancelling the current goal. The old goal will then succeed with the preempted error code.
  sendExePathGoal(exe_path_goal);
}

void MbfGoalActionsPanel::sendExePathGoal(const mbf_msgs::action::ExePath::Goal & goal)
{
  ExePathClient::SharedPtr client;
  {
    std::unique_lock<std::mutex> lock(exe_path_action_client_mutex_);
    client = action_client_exe_path_;
  }
  if(!client)
  {
    RCLCPP_ERROR_STREAM(ros_node_->get_logger(), "Exe path action client not initialized when sending goal");
    setExePathGoalStatusMessage("Goal sending failed: client not ready", status_error);
    return;
  }

  const auto goal_stamp = goal.path.header.stamp;
  ExePathClient::SendGoalOptions options;
  options.goal_response_callback =
    [this, goal_stamp](const ExePathClient::GoalHandle::SharedPtr & goal_handle) {
      {
        std::unique_lock<std::mutex> lock(exe_path_action_client_mutex_);
        goal_handle_exe_path_ = goal_handle;
      }
      if (goal_handle) {
        setExePathGoalStatusMessage(QString("Goal (t=%1) accepted").arg(goal_stamp.sec), status_success);
      } else {
        setExePathGoalStatusMessage(QString("Goal (t=%1) rejected").arg(goal_stamp.sec), status_error);
      }
    };
  options.feedback_callback = [this](
    ExePathClient::GoalHandle::SharedPtr,
    const mbf_msgs::action::ExePath::Feedback::ConstSharedPtr feedback)
    {
      setExePathGoalStatusMessage(QString("Executing. Remaining distance: %1m").arg(feedback->dist_to_goal), status_info);
    };
  options.result_callback = std::bind(
    &MbfGoalActionsPanel::exePathResultCallback, this,
    std::placeholders::_1);

  client->async_send_goal(goal, options);
  setExePathGoalStatusMessage(QString("(t=%1) sent, awaiting response").arg(goal_stamp.sec), status_info);
}

void MbfGoalActionsPanel::exePathResultCallback(
  const ExePathClient::GoalHandle::WrappedResult & wrapped_result)
{
  {
    // Check if we received a completion for an old or unknown goal. The UI should only be updated
    // by the active goal, therefore we only log the result here.
    std::unique_lock lock(exe_path_action_client_mutex_);
    if (!goal_handle_exe_path_ || goal_handle_exe_path_->get_goal_id() != wrapped_result.goal_id) {
      RCLCPP_INFO(
        ros_node_->get_logger(),
        "Received `exe_path` action result for old or unknown goal: %s (%u)",
        wrapped_result.result->message.c_str(), wrapped_result.result->outcome
      );
      return;
    }
  }


  switch (wrapped_result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      setExePathGoalStatusMessage(QString("Succeeded (remaining distance: %1)").arg(wrapped_result.result->dist_to_goal), status_success);
      break;
    case rclcpp_action::ResultCode::ABORTED:
      if (wrapped_result.result->outcome == mbf_msgs::action::ExePath::Result::ROBOT_STUCK) {
        if (goal_retry_cnt_ < 3) {

          setExePathGoalStatusMessage(QString("Robot stuck. Replanning ... (retry %1/3)").arg(goal_retry_cnt_ + 1), status_warning);

          goal_retry_cnt_ += 1;
          mbf_msgs::action::GetPath::Goal get_path_goal;
          get_path_goal.target_pose = current_goal_;
          {
            std::unique_lock<std::mutex> lock(get_path_action_client_mutex_);
            get_path_goal.planner = get_path_planner_name_; // cached from GUI thread, protected by mutex
          }
          // Overwrite the timestamp to prevent tf extrapolation errors in the planners
          get_path_goal.target_pose.header.stamp = ros_node_->now();
          get_path_goal.use_start_pose = false;
          sendGetPathGoal(get_path_goal);

        } else {
          setExePathGoalStatusMessage(QString("Robot stuck. Maximum retries exceeded! Goal failed!"), status_error);
        }
        break;
      }
      setExePathGoalStatusMessage(QString("Aborted. %1").arg(QString::fromStdString(wrapped_result.result->message)), status_error);
      break;
    case rclcpp_action::ResultCode::CANCELED:
      setExePathGoalStatusMessage(QString("Cancelled. %1").arg(QString::fromStdString(wrapped_result.result->message)), status_warning);
      break;
    default:
      setExePathGoalStatusMessage("Error: Unknown action result code", status_error);
      break;
  }

  // only forget the goal handle if it still belongs to this goal (a newer goal may already be active)
  std::unique_lock<std::mutex> lock(exe_path_action_client_mutex_);
  if(goal_handle_exe_path_ && goal_handle_exe_path_->get_goal_id() == wrapped_result.goal_id)
  {
    goal_handle_exe_path_.reset();
  }
}

void MbfGoalActionsPanel::setGetPathServerStatusMessage(const QString & text, const QString& style)
{
  emit getPathServerStatusChanged(text, style);
}

void MbfGoalActionsPanel::setGetPathGoalStatusMessage(const QString & text, const QString& style)
{
  emit getPathGoalStatusChanged(text, style);
}

void MbfGoalActionsPanel::setRefinePathServerStatusMessage(const QString & text, const QString& style)
{
  emit refinePathServerStatusChanged(text, style);
}

void MbfGoalActionsPanel::setRefinePathGoalStatusMessage(const QString & text, const QString& style)
{
  emit refinePathGoalStatusChanged(text, style);
}

void MbfGoalActionsPanel::setExePathServerStatusMessage(const QString & text, const QString& style)
{
  emit exePathServerStatusChanged(text, style);
}

void MbfGoalActionsPanel::setExePathGoalStatusMessage(const QString & text, const QString& style)
{
  emit exePathGoalStatusChanged(text, style);
}

} // namespace rviz_mbf_plugins

#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/panel.hpp>
PLUGINLIB_EXPORT_CLASS(rviz_mbf_plugins::MbfGoalActionsPanel, rviz_common::Panel)
