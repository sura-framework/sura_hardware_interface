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
#include "sura_hardware_interface/pwm_writer.hpp"

#include <pthread.h>
#include <sched.h>
#include <time.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <stdexcept>
#include <utility>

#include "rclcpp/logging.hpp"
#include "sura_hardware_interface/navigator_access.hpp"

#ifdef TARGET_RASPBERRY
#include "bindings.h"
#endif

namespace sura_hardware_interface
{

namespace
{

const rclcpp::Logger kLogger = rclcpp::get_logger("PwmWriter");
constexpr int64_t kNanosecondsPerSecond = 1000000000;
constexpr int64_t kRefreshPeriodNs = kNanosecondsPerSecond;
constexpr int64_t kCheckPeriodNs = kNanosecondsPerSecond / 10;
// Below the control loop (50) and above the sensor threads.
constexpr int kThreadPriority = 45;

int64_t now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

}  // namespace

PwmWriter::PwmWriter(Backend backend)
: backend_(std::move(backend))
{
  sem_init(&wake_up_, 0, 0);
  thread_ = std::thread([this]() {run();});

  sched_param parameters{};
  parameters.sched_priority = kThreadPriority;
  if (pthread_setschedparam(thread_.native_handle(), SCHED_FIFO, &parameters) != 0) {
    RCLCPP_WARN(kLogger, "No permission for real-time priority in the PWM thread");
  }
}

PwmWriter::~PwmWriter()
{
  stop_ = true;
  sem_post(&wake_up_);
  thread_.join();
  sem_destroy(&wake_up_);
}

std::shared_ptr<PwmWriter> PwmWriter::navigator()
{
#ifdef TARGET_RASPBERRY
  static std::mutex instance_mutex;
  static std::weak_ptr<PwmWriter> instance;

  std::lock_guard<std::mutex> lock(instance_mutex);
  auto writer = instance.lock();
  if (!writer) {
    navigator_access::initialize_once();
    Backend backend;
    backend.set_frequency = [](double frequency_hz)
      {
        navigator_access::call(
          [&]()
          {
            set_pwm_freq_hz(static_cast<float>(frequency_hz));
          });
      };
    // One channel per call, so that a sensor can use the board between two of them.
    backend.write = [](std::size_t channel, uint16_t counts)
      {
        navigator_access::call(
          [&]()
          {
            set_pwm_channel_value(static_cast<uintptr_t>(channel), counts);
          });
      };
    writer = std::make_shared<PwmWriter>(std::move(backend));
    instance = writer;
  }
  return writer;
#else
  throw std::runtime_error("The Navigator is not available on this architecture");
#endif
}

uint16_t PwmWriter::pulse_to_counts(double pulse_us, double frequency_hz)
{
  if (pulse_us == kAlwaysOn) {
    return 4096;
  }
  const double counts = pulse_us * 4096.0 * frequency_hz / 1e6;
  return static_cast<uint16_t>(std::lround(std::clamp(counts, 0.0, 4095.0)));
}

void PwmWriter::set_frequency(double frequency_hz)
{
  std::lock_guard<std::mutex> lock(write_mutex_);
  backend_.set_frequency(frequency_hz);
  frequency_hz_ = frequency_hz;
  for (auto & channel : channels_) {
    channel.written_counts = -1;
  }
}

void PwmWriter::ensure_frequency()
{
  {
    std::lock_guard<std::mutex> lock(write_mutex_);
    if (frequency_hz_ > 0.0) {
      return;
    }
  }
  set_frequency(kDefaultFrequencyHz);
}

void PwmWriter::set_safe_pulse(std::size_t channel, double pulse_us)
{
  channels_.at(channel).safe_pulse_us = pulse_us;
}

void PwmWriter::set(std::size_t channel, double pulse_us)
{
  if (channel >= kChannels) {
    return;
  }
  auto & output = channels_[channel];
  output.last_set_ns.store(now_ns(), std::memory_order_relaxed);
  // After a timeout the thread wakes up by itself, at most kCheckPeriodNs later.
  if (output.pulse_us.exchange(pulse_us, std::memory_order_release) != pulse_us) {
    changed_.store(true, std::memory_order_relaxed);
  }
}

void PwmWriter::commit()
{
  if (changed_.exchange(false, std::memory_order_relaxed)) {
    sem_post(&wake_up_);
  }
}

void PwmWriter::flush()
{
  write_changes();
}

void PwmWriter::run()
{
  while (!stop_) {
    timespec deadline{};
    clock_gettime(CLOCK_MONOTONIC, &deadline);
    deadline.tv_nsec += kCheckPeriodNs;
    if (deadline.tv_nsec >= kNanosecondsPerSecond) {
      deadline.tv_nsec -= kNanosecondsPerSecond;
      ++deadline.tv_sec;
    }
    sem_clockwait(&wake_up_, CLOCK_MONOTONIC, &deadline);
    // Several cycles may have passed while the bus was busy: only the last pulse matters.
    while (sem_trywait(&wake_up_) == 0) {
    }
    if (!stop_) {
      write_changes();
    }
  }
}

void PwmWriter::write_changes()
{
  std::lock_guard<std::mutex> lock(write_mutex_);
  if (frequency_hz_ <= 0.0) {
    return;
  }

  const int64_t start_ns = now_ns();
  const bool refresh = start_ns - last_refresh_ns_ >= kRefreshPeriodNs;
  if (refresh) {
    last_refresh_ns_ = start_ns;
  }

  bool failed = false;
  for (std::size_t index = 0; index < kChannels; ++index) {
    auto & channel = channels_[index];
    double pulse_us = channel.pulse_us.load(std::memory_order_acquire);
    if (std::isnan(pulse_us)) {
      continue;
    }

    const double safe_pulse_us = channel.safe_pulse_us.load(std::memory_order_relaxed);
    const int64_t age_ns = start_ns - channel.last_set_ns.load(std::memory_order_relaxed);
    const bool timed_out = !std::isnan(safe_pulse_us) &&
      age_ns > static_cast<int64_t>(kCommandTimeoutS * kNanosecondsPerSecond);
    if (timed_out) {
      if (!channel.timed_out && pulse_us != safe_pulse_us) {
        RCLCPP_WARN(
          kLogger, "PWM channel %zu without commands for %.1f s: going to its safe value",
          index, kCommandTimeoutS);
      }
      pulse_us = safe_pulse_us;
    }
    channel.timed_out = timed_out;

    const int counts = pulse_to_counts(pulse_us, frequency_hz_);
    if (counts == channel.written_counts && !refresh) {
      continue;
    }
    try {
      backend_.write(index, static_cast<uint16_t>(counts));
      channel.written_counts = counts;
    } catch (const std::exception & e) {
      failed = true;
      channel.written_counts = -1;
      if (!failed_) {
        RCLCPP_ERROR(kLogger, "Failed to write PWM channel %zu: %s", index, e.what());
      }
    }
  }
  failed_ = failed;
}

}  // namespace sura_hardware_interface
