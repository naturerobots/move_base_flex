/*
 *  simple_plugin_factory_set.h
 */

#ifndef MBF_SIMPLE_NAV__SIMPLE_PLUGIN_FACTORY_SET_H_
#define MBF_SIMPLE_NAV__SIMPLE_PLUGIN_FACTORY_SET_H_

#include <mbf_simple_core/simple_planner.h>
#include <mbf_simple_core/simple_plan_refiner.h>
#include <mbf_simple_core/simple_controller.h>
#include <mbf_simple_core/simple_recovery.h>
#include <mbf_abstract_nav/abstract_plugin_factory_set.h>
#include <mbf_abstract_nav/pluginlib_factory.h>

namespace mbf_simple_nav
{

/**
 * @brief The default plugin factories of the SimpleNavigationServer: one pluginlib factory per mbf_simple_core plugin
 *        type. Derive from it to add further plugin factories to the lists.
 */
class SimplePluginFactorySet : public mbf_abstract_nav::AbstractPluginFactorySet
{
public:
  void setInitializers(const TFPtr & tf_listener_ptr, const rclcpp::Node::SharedPtr & node) override;

  FactoryList<mbf_abstract_core::AbstractPlanner::Ptr> getPlannerPluginFactories() override;
  FactoryList<mbf_abstract_core::AbstractController::Ptr> getControllerPluginFactories() override;
  FactoryList<mbf_abstract_core::AbstractPlanRefiner::Ptr> getPlanRefinerPluginFactories() override;
  FactoryList<mbf_abstract_core::AbstractRecovery::Ptr> getRecoveryPluginFactories() override;

protected:
  mbf_abstract_nav::PluginlibFactory<mbf_simple_core::SimplePlanner, mbf_abstract_core::AbstractPlanner::Ptr>
    planner_plugin_factory_{"mbf_simple_core", "mbf_simple_core::SimplePlanner"};
  mbf_abstract_nav::PluginlibFactory<mbf_simple_core::SimpleController, mbf_abstract_core::AbstractController::Ptr>
    controller_plugin_factory_{"mbf_simple_core", "mbf_simple_core::SimpleController"};
  mbf_abstract_nav::PluginlibFactory<mbf_simple_core::SimplePlanRefiner, mbf_abstract_core::AbstractPlanRefiner::Ptr>
    plan_refiner_plugin_factory_{"mbf_simple_core", "mbf_simple_core::SimplePlanRefiner"};
  mbf_abstract_nav::PluginlibFactory<mbf_simple_core::SimpleRecovery, mbf_abstract_core::AbstractRecovery::Ptr>
    recovery_plugin_factory_{"mbf_simple_core", "mbf_simple_core::SimpleRecovery"};
};

} /* namespace mbf_simple_nav */

#endif /* MBF_SIMPLE_NAV__SIMPLE_PLUGIN_FACTORY_SET_H_ */
