/*
 *  pluginlib_factory.hpp
 */

#ifndef MBF_ABSTRACT_NAV__PLUGINLIB_FACTORY_HPP_
#define MBF_ABSTRACT_NAV__PLUGINLIB_FACTORY_HPP_

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <mbf_abstract_core/abstract_plugin_factory.hpp>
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
  //! Initializes a created plugin; returns false if initializing failed.
  using InitFn = std::function<bool(T &, const std::string & name)>;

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
   * @brief Creates an instance and initializes it with the initializer. Turns pluginlib's exception into a
   *        std::runtime_error, so callers need not know pluginlib.
   * @return The initialized plugin, or an empty pointer if the initializer returned false
   * @throws std::runtime_error if no initializer is set or the instance could not be created
   */
  I createSharedInstance(const std::string & type, const std::string & name) override;

  std::vector<std::string> getDeclaredClasses() override;

private:
  pluginlib::ClassLoader<T> loader_;
  InitFn init_;
};

} /* namespace mbf_abstract_nav */

#include "impl/pluginlib_factory.tcc"
#endif /* MBF_ABSTRACT_NAV__PLUGINLIB_FACTORY_HPP_ */
