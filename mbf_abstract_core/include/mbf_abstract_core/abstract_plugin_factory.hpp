
#ifndef MBF_ABSTRACT_CORE__ABSTRACT_PLUGIN_FACTORY_HPP_
#define MBF_ABSTRACT_CORE__ABSTRACT_PLUGIN_FACTORY_HPP_

#include <string>
#include <vector>

namespace mbf_abstract_core{
/**
 * @brief Creates plugins by type name and initializes them under their configured name.
 * @tparam I The plugin pointer type the navigation server works with, e.g. AbstractPlanner::Ptr
 */
template<typename I>
class AbstractPluginFactory
{
public:
  virtual ~AbstractPluginFactory() = default;

  /**
   * @brief Creates an instance of the given type and initializes it.
   * @param type The plugin type, as declared by getDeclaredClasses()
   * @param name The configured plugin name, passed to the plugin's initialize()
   * @return The initialized plugin, or an empty pointer if initializing it failed
   * @throws std::runtime_error if the instance could not be created
   */
  virtual I createSharedInstance(const std::string & type, const std::string & name) = 0;

  virtual std::vector<std::string> getDeclaredClasses() = 0;
};
}


#endif
