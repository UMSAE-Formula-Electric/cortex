#ifndef CORTEX_UTILS_STOPPABLE_SLEEP_HPP
#define CORTEX_UTILS_STOPPABLE_SLEEP_HPP

#include <chrono>
#include <condition_variable>
#include <mutex>
#include <stop_token>

namespace cortex_utils
{
/**
 * @brief Sleeps for a duration but wakes up immediately when the thread is asked to stop.
 *
 * Driver threads use this between reconnection attempts so that shutting the pipeline down
 * never waits for a sleep to run out.
 */
inline void stoppable_sleep(const std::stop_token & stop_token, std::chrono::milliseconds duration)
{
  std::mutex mutex;
  std::condition_variable_any wake_up;
  std::unique_lock lock{mutex};
  wake_up.wait_for(lock, stop_token, duration, []() { return false; });
}
}  // namespace cortex_utils

#endif  // CORTEX_UTILS_STOPPABLE_SLEEP_HPP
