/*
 *  abstract_plugin_factory_set.hpp
 */

#ifndef MBF_ABSTRACT_NAV__ABSTRACT_PLUGIN_FACTORY_SET_HPP_
#define MBF_ABSTRACT_NAV__ABSTRACT_PLUGIN_FACTORY_SET_HPP_

#include <memory>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <mbf_abstract_core/abstract_planner.hpp>
#include <mbf_abstract_core/abstract_controller.hpp>
#include <mbf_abstract_core/abstract_plan_refiner.hpp>
#include <mbf_abstract_core/abstract_recovery.hpp>
#include <mbf_abstract_core/abstract_plugin_factory.hpp>
#include <mbf_utility/types.hpp>

namespace mbf_abstract_nav
{

/**
 * @brief Holds the plugin factories of a navigation server, one list per plugin kind, and knows how to initialize their
 *        plugins. Owned by AbstractNavigationServer, which asks it for the plugin factories whenever it loads or
 *        initializes a plugin.
 */
class AbstractPluginFactorySet
{
public:
  using Ptr = std::unique_ptr<AbstractPluginFactorySet>;

  template<typename I>
  using FactoryList = std::vector<mbf_abstract_core::AbstractPluginFactory<I>*>;

  virtual ~AbstractPluginFactorySet() = default;

  /**
   * @brief Sets the initializers of the plugin factories. Called once by AbstractNavigationServer, as soon as
   *        node and tf are usable.
   */
  virtual void setInitializers(const TFPtr & tf_listener_ptr, const rclcpp::Node::SharedPtr & node) = 0;

  /**
   * @brief Return the plugin factories of one plugin kind, in the order in which they are asked. Must return the same
   *        plugin factories on every call; they must live as long as this set.
   */
  virtual FactoryList<mbf_abstract_core::AbstractPlanner::Ptr> getPlannerPluginFactories() = 0;
  virtual FactoryList<mbf_abstract_core::AbstractController::Ptr> getControllerPluginFactories() = 0;
  virtual FactoryList<mbf_abstract_core::AbstractPlanRefiner::Ptr> getPlanRefinerPluginFactories() = 0;
  virtual FactoryList<mbf_abstract_core::AbstractRecovery::Ptr> getRecoveryPluginFactories() = 0;
};

} /* namespace mbf_abstract_nav */

#endif /* MBF_ABSTRACT_NAV__ABSTRACT_PLUGIN_FACTORY_SET_HPP_ */
