#pragma once

#include <mutex>

namespace halpp {

class DisplayBase {
 private:
  // Locks an internal mutex and notifies LVGL to redraw on unlock.
  struct DisplayLock {
   private:
    friend class std::lock_guard<DisplayLock>;
    void lock();
    void unlock();
  };

  static DisplayLock mutex;

 public:
  // RAII-style lock for thread-safe LVGL access. Locks the internal mutex on construction. Unlocks
  // and notifies the LVGL task to redraw on destruction.
  struct Guard {
    std::lock_guard<DisplayLock> lock{mutex};
  };

  // Notifies the LVGL task to redraw.
  static void notify();
};

}  // namespace halpp
