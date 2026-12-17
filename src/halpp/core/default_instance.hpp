#pragma once

#include <cstdlib>
#include <mutex>
#include <optional>
#include <utility>

#include "espbase/esp_result.hpp"
#include "espbase/shutdown_registry.hpp"

namespace halpp {

/**
 * @brief CRTP Base class to standardize thread-safe "Default Instance" singletons.
 * @tparam T The derived class (e.g., class LedStrip : public DefaultInstance<LedStrip>)
 */
template <typename T>
class DefaultInstance {
 public:
  // Destructors usually just call reset(), but lose the return value. This allows deinit_default
  // to still report errors if needed.
  EspResult<> reset() { return ESP_OK; }

  template <typename... Args>
  static EspResult<> init_default(Args&&... args) {
    std::lock_guard<std::mutex> lock(default_mutex());
    T& instance = emplace_default_instance(lock, std::forward<Args>(args)...);

    // Try to call the instance's init() method if it exists. Client classes must either have a per
    // instance init(), or shadow `init_default` with their own implementation. E.g., to use
    // set_default_instance() after creating the instance.
    return instance.init();
  }

  static EspResult<> init_default() {
    // Overload to support constructors that take default arguments (which break forwarding).
    std::lock_guard<std::mutex> lock(default_mutex());
    return emplace_default_instance(lock).init();
  }

  // Returns whether init_default() has emplaced the singleton instance.
  static bool has_default_instance() { return default_optional().has_value(); }

  // The instance (unguarded) - caller must ensure it is initialized before use.
  static T& default_instance() {
    auto& opt = default_optional();
    if (!opt) std::abort();
    return *opt;
  }

  static T& autoinit_instance() {
    init_default();
    return default_instance();
  }

  // Default RAII cleanup. Derived classes can shadow this if they need to return
  // hardware error codes during shutdown (e.g., returning the result of a reset).
  static EspResult<> deinit_default() {
    std::lock_guard<std::mutex> lock(default_mutex());
    EspResult<> result = ESP_OK;
    auto& opt = default_optional();
    if (opt) {
      result = opt->reset();
      opt.reset();
    }
    return result;
  }

 protected:
  // Path A: Factory Initialization (e.g., LedStrip::create_rmt -> std::move)
  static EspResult<> set_default_instance(std::lock_guard<std::mutex>&, T&& obj) {
    auto& opt = default_optional();
    if (opt) return ESP_ERR_INVALID_STATE;
    ShutdownRegistry::register_fn(
        [] { T::deinit_default().log_error("default_instance", __PRETTY_FUNCTION__); });
    opt = std::move(obj);
    return ESP_OK;
  }

  // Path B: Emplace & Initialize (e.g., Display, I2C7Seg). Lock must be held.
  template <typename... Args>
  static T& emplace_default_instance(std::lock_guard<std::mutex>&, Args&&... args) {
    auto& opt = default_optional();
    if (!opt) {
      opt.emplace(std::forward<Args>(args)...);
      ShutdownRegistry::register_fn(
          [] { T::deinit_default().log_error("default_instance", __PRETTY_FUNCTION__); });
    }
    return *opt;
  }

  static std::optional<T>& default_optional() {
    static constinit std::optional<T> instance_opt;
    return instance_opt;
  }
  static std::mutex& default_mutex() {
    static std::mutex m;
    return m;
  }

 private:
  friend T;
  constexpr DefaultInstance() = default;

  // Disable copy construction and assignment to enforce singleton behavior.
  DefaultInstance(const DefaultInstance&) = delete;
  DefaultInstance& operator=(const DefaultInstance&) = delete;
};

}  // namespace halpp