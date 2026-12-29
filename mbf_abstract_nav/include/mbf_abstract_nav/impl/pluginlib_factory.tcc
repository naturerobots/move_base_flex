/*
 *  pluginlib_factory.tcc
 */

#ifndef MBF_ABSTRACT_NAV__PLUGINLIB_FACTORY_TCC_
#define MBF_ABSTRACT_NAV__PLUGINLIB_FACTORY_TCC_

#include <stdexcept>
#include <utility>

#include "mbf_abstract_nav/pluginlib_factory.hpp"

namespace mbf_abstract_nav
{

template<typename T, typename I>
PluginlibFactory<T, I>::PluginlibFactory(const std::string& package, const std::string& base_class)
  : loader_(package, base_class)
{
}

template<typename T, typename I>
void PluginlibFactory<T, I>::setInitializer(InitFn init)
{
  init_ = std::move(init);
}

template<typename T, typename I>
std::shared_ptr<T> PluginlibFactory<T, I>::createTypedInstance(const std::string & type)
{
  return loader_.createSharedInstance(type);
}

template<typename T, typename I>
I PluginlibFactory<T, I>::createSharedInstance(const std::string & type, const std::string & name)
{
  if (!init_)
  {
    throw std::runtime_error("No initializer set for " + type);
  }

  std::shared_ptr<T> instance;
  try
  {
    instance = createTypedInstance(type);
  }
  catch (const pluginlib::PluginlibException & ex)
  {
    throw std::runtime_error("Failed to load " + type + ", is it properly registered and its library built? "
                             + ex.what());
  }

  if (!init_(*instance, name))
  {
    return I();
  }
  return instance;
}

template<typename T, typename I>
std::vector<std::string> PluginlibFactory<T, I>::getDeclaredClasses()
{
  return loader_.getDeclaredClasses();
}

} /* namespace mbf_abstract_nav */

#endif /* MBF_ABSTRACT_NAV__PLUGINLIB_FACTORY_TCC_ */
