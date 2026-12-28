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

#include <mutex>
#include <utility>

namespace sura_hardware_interface::navigator_access
{

#ifdef TARGET_RASPBERRY
void initialize_once();
std::mutex & mutex();

template<typename Callable>
decltype(auto) call(Callable && callable)
{
  std::lock_guard<std::mutex> lock(mutex());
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
