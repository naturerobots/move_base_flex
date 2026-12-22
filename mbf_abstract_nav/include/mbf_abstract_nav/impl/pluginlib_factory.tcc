/*
 *  pluginlib_factory.tcc
 */

#ifndef MBF_ABSTRACT_NAV__PLUGINLIB_FACTORY_TCC_
#define MBF_ABSTRACT_NAV__PLUGINLIB_FACTORY_TCC_

#include <stdexcept>
#include <utility>

#include "mbf_abstract_nav/pluginlib_factory.h"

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
I PluginlibFactory<T, I>::createSharedInstance(const std::string & type)
{
  try
  {
    return createTypedInstance(type);
  }
  catch (const pluginlib::PluginlibException & ex)
  {
    throw std::runtime_error("Failed to load " + type + ", is it properly registered and its library built? "
                             + ex.what());
  }
}

template<typename T, typename I>
std::vector<std::string> PluginlibFactory<T, I>::getDeclaredClasses()
{
  return loader_.getDeclaredClasses();
}

template<typename T, typename I>
bool PluginlibFactory<T, I>::tryInitialize(const std::string & name, const I & instance)
{
  auto typed = std::dynamic_pointer_cast<T>(instance);
  if (!typed || !init_)
  {
    return false;  // not of type T, or no initializer set
  }
  init_(*typed, name);
  return true;
}

} /* namespace mbf_abstract_nav */

#endif /* MBF_ABSTRACT_NAV__PLUGINLIB_FACTORY_TCC_ */
