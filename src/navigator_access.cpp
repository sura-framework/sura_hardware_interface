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

#include "sura_hardware_interface/navigator_access.hpp"

#ifdef TARGET_RASPBERRY
#include <mutex>

#include "bindings.h"

namespace sura_hardware_interface::navigator_access
{

PriorityMutex & mutex()
{
  static PriorityMutex navigator_mutex;
  return navigator_mutex;
}

void initialize_once()
{
  static std::once_flag init_flag;
  std::call_once(
    init_flag,
    []()
    {
      std::lock_guard<PriorityMutex> lock(mutex());
      set_raspberry_pi_version(Raspberry::Pi4);
      set_navigator_version(NavigatorVersion::Version1);
      init();
    });
}

}  // namespace sura_hardware_interface::navigator_access
#endif
