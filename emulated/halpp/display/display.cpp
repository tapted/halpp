#include "halpp/display/display_base.hpp"

#include <mutex>

namespace halpp {

namespace {
std::recursive_mutex lvgl_mutex;
}  // namespace

constinit DisplayBase::DisplayLock DisplayBase::mutex;

void DisplayBase::DisplayLock::lock() {
  lvgl_mutex.lock();
}

void DisplayBase::DisplayLock::unlock() {
  lvgl_mutex.unlock();
  DisplayBase::notify();
}

void DisplayBase::notify() {
}

}  // namespace halpp
