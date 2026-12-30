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

#ifdef TARGET_RASPBERRY
#include <pthread.h>
#endif

#include <mutex>
#include <utility>

namespace sura_hardware_interface::navigator_access
{

#ifdef TARGET_RASPBERRY
void initialize_once();
// The thread that holds the board gets the priority of the one that waits for it. With a normal
// mutex, a sensor thread stopped by any other process could delay the thrusters.
class PriorityMutex
{
public:
  PriorityMutex()
  {
    pthread_mutexattr_t attributes;
    pthread_mutexattr_init(&attributes);
    pthread_mutexattr_setprotocol(&attributes, PTHREAD_PRIO_INHERIT);
    pthread_mutex_init(&mutex_, &attributes);
    pthread_mutexattr_destroy(&attributes);
  }
  ~PriorityMutex() {pthread_mutex_destroy(&mutex_);}
  PriorityMutex(const PriorityMutex &) = delete;
  PriorityMutex & operator=(const PriorityMutex &) = delete;

  void lock() {pthread_mutex_lock(&mutex_);}
  void unlock() {pthread_mutex_unlock(&mutex_);}

private:
  pthread_mutex_t mutex_;
};

PriorityMutex & mutex();

template<typename Callable>
decltype(auto) call(Callable && callable)
{
  std::lock_guard<PriorityMutex> lock(mutex());
  return std::forward<Callable>(callable)();
}
#else
inline void initialize_once() {}

template<typename Callable>
decltype(auto) call(Callable && callable)
{
  return std::forward<Callable>(callable)();
}
#endif

}  // namespace sura_hardware_interface::navigator_access
