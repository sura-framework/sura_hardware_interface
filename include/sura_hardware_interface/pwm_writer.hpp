// Copyright 2026 Universitat Jaume I - IRSLab / CIRTESU
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
#pragma once

#include <semaphore.h>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <thread>

namespace sura_hardware_interface
{

// Writes the PWM channels of the Navigator from its own thread. The control loop only leaves the
// last pulse of each channel here, so it never waits for the I2C bus nor for a sensor that is
// using the board. A channel is written when its value changes, and all of them once per second.
class PwmWriter
{
public:
  static constexpr std::size_t kChannels = 16;
  static constexpr double kDefaultFrequencyHz = 50.0;
  // Pulse of a channel that is always on, used as a relay.
  static constexpr double kAlwaysOn = std::numeric_limits<double>::infinity();

  struct Backend
  {
    std::function<void(double)> set_frequency;
    // Counts from 0 to 4096, where 4096 is always on.
    std::function<void(std::size_t, uint16_t)> write;
  };

  explicit PwmWriter(Backend backend);
  ~PwmWriter();
  PwmWriter(const PwmWriter &) = delete;
  PwmWriter & operator=(const PwmWriter &) = delete;

  // The writer shared by the thrusters and the lights. The thread ends with its last user.
  static std::shared_ptr<PwmWriter> navigator();

  static uint16_t pulse_to_counts(double pulse_us, double frequency_hz);

  // Not real-time safe. The frequency is common to all the channels, which are written again.
  void set_frequency(double frequency_hz);

  // Not real-time safe. Sets the default frequency unless another one is already in use.
  void ensure_frequency();

  // The channel goes to this pulse if set() is not called for kCommandTimeoutS.
  void set_safe_pulse(std::size_t channel, double pulse_us);

  // Real-time safe. commit() wakes the thread up if any of the previous set() changed a pulse.
  void set(std::size_t channel, double pulse_us);
  void commit();

  // Not real-time safe. Returns once every pending pulse has been written.
  void flush();

  // True if the last attempt to write failed.
  bool failed() const {return failed_.load(std::memory_order_relaxed);}

  static constexpr double kCommandTimeoutS = 0.5;

private:
  struct Channel
  {
    // NaN: not used.
    std::atomic<double> pulse_us{std::numeric_limits<double>::quiet_NaN()};
    std::atomic<double> safe_pulse_us{std::numeric_limits<double>::quiet_NaN()};
    std::atomic<int64_t> last_set_ns{0};
    // Protected by write_mutex_. -1: write it even if it does not change.
    int written_counts{-1};
    bool timed_out{false};
  };

  void run();
  void write_changes();

  Backend backend_;
  std::array<Channel, kChannels> channels_;
  std::atomic<bool> failed_{false};
  std::atomic<bool> stop_{false};
  // Some set() changed a pulse since the last commit().
  std::atomic<bool> changed_{false};

  // Protects the writes. The control loop never takes it.
  std::mutex write_mutex_;
  double frequency_hz_{0.0};
  int64_t last_refresh_ns_{0};

  sem_t wake_up_;
  std::thread thread_;
};

}  // namespace sura_hardware_interface
