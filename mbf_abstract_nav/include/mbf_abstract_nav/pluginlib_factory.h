/*
 *  pluginlib_factory.h
 */

#ifndef MBF_ABSTRACT_NAV__PLUGINLIB_FACTORY_H_
#define MBF_ABSTRACT_NAV__PLUGINLIB_FACTORY_H_

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <mbf_abstract_core/abstract_plugin_factory.h>
#include <pluginlib/class_loader.hpp>

namespace mbf_abstract_nav
{

/**
 * @brief AbstractPluginFactory that creates plugins with pluginlib.
 * @tparam T The plugin base class pluginlib loads, e.g. mbf_simple_core::SimplePlanner
 * @tparam I The plugin pointer type the navigation server works with, e.g. AbstractPlanner::Ptr
 */
template<typename T, typename I>
class PluginlibFactory : public mbf_abstract_core::AbstractPluginFactory<I>
{
public:
  using InitFn = std::function<void(T &, const std::string & name)>;

  PluginlibFactory(const std::string& package, const std::string& base_class);

  /**
   * @brief Sets how plugins of type T are initialized (e.g. which arguments initialize() gets).
   */
  void setInitializer(InitFn init);

  /**
   * @brief Creates an instance with its concrete plugin type, i.e. std::shared_ptr<T>.
   */
  std::shared_ptr<T> createTypedInstance(const std::string & type);

  /**
   * @brief Creates an instance. Turns pluginlib's exception into a std::runtime_error, so callers need not know
   *        pluginlib.
   */
  I createSharedInstance(const std::string & type) override;

  std::vector<std::string> getDeclaredClasses() override;

  bool tryInitialize(const std::string & name, const I & instance) override;

private:
  pluginlib::ClassLoader<T> loader_;
  InitFn init_;
};

} /* namespace mbf_abstract_nav */

#include "impl/pluginlib_factory.tcc"
#endif /* MBF_ABSTRACT_NAV__PLUGINLIB_FACTORY_H_ */
