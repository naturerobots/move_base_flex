
#ifndef MBF_ABSTRACT_CORE__ABSTRACT_PLUGIN_FACTORY_H_
#define MBF_ABSTRACT_CORE__ABSTRACT_PLUGIN_FACTORY_H_

#include <string>
#include <vector>

namespace mbf_abstract_core{
/**
 * @brief Creates plugins by type name and initializes them. Works in two steps, createSharedInstance() and then
 *        tryInitialize(), because AbstractNavigationServer loads and initializes plugins in separate callbacks.
 * @tparam I The plugin pointer type the navigation server works with, e.g. AbstractPlanner::Ptr
 */
template<typename I>
class AbstractPluginFactory
{
public:
  virtual ~AbstractPluginFactory() = default;
  virtual I createSharedInstance(const std::string & type) = 0;
  virtual std::vector<std::string> getDeclaredClasses() = 0;

  /**
   * @brief Initializes the instance if it is of this plugin factory's plugin type.
   * @param name The configured plugin name
   * @param instance The instance to initialize
   * @return true if the instance matched this plugin factory's type and was initialized, false otherwise
   */
  virtual bool tryInitialize(const std::string & name, const I & instance) = 0;
};
}


#endif
