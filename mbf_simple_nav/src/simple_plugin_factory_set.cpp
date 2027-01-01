/*
 *  simple_plugin_factory_set.cpp
 */

#include "mbf_simple_nav/simple_plugin_factory_set.hpp"

namespace mbf_simple_nav
{

void SimplePluginFactorySet::setInitializers(const TFPtr & tf_listener_ptr, const rclcpp::Node::SharedPtr & node)
{
  planner_plugin_factory_.setInitializer(
    [tf_listener_ptr, node](mbf_simple_core::SimplePlanner & planner, const std::string & name) {
      planner.initialize(name, tf_listener_ptr, node);
      return true;  // simple plugins cannot report a failed initialization
    });
  plan_refiner_plugin_factory_.setInitializer(
    [tf_listener_ptr, node](mbf_simple_core::SimplePlanRefiner & plan_refiner, const std::string & name) {
      plan_refiner.initialize(name, tf_listener_ptr, node);
      return true;  // simple plugins cannot report a failed initialization
    });
  controller_plugin_factory_.setInitializer(
    [tf_listener_ptr, node](mbf_simple_core::SimpleController & controller, const std::string & name) {
      controller.initialize(name, tf_listener_ptr, node);
      return true;  // simple plugins cannot report a failed initialization
    });
  recovery_plugin_factory_.setInitializer(
    [tf_listener_ptr, node](mbf_simple_core::SimpleRecovery & recovery, const std::string & name) {
      recovery.initialize(name, tf_listener_ptr, node);
      return true;  // simple plugins cannot report a failed initialization
    });
}

SimplePluginFactorySet::FactoryList<mbf_abstract_core::AbstractPlanner::Ptr>
SimplePluginFactorySet::getPlannerPluginFactories()
{
  return {&planner_plugin_factory_};
}

SimplePluginFactorySet::FactoryList<mbf_abstract_core::AbstractController::Ptr>
SimplePluginFactorySet::getControllerPluginFactories()
{
  return {&controller_plugin_factory_};
}

SimplePluginFactorySet::FactoryList<mbf_abstract_core::AbstractPlanRefiner::Ptr>
SimplePluginFactorySet::getPlanRefinerPluginFactories()
{
  return {&plan_refiner_plugin_factory_};
}

SimplePluginFactorySet::FactoryList<mbf_abstract_core::AbstractRecovery::Ptr>
SimplePluginFactorySet::getRecoveryPluginFactories()
{
  return {&recovery_plugin_factory_};
}

} /* namespace mbf_simple_nav */
