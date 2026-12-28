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

#include "sura_hardware_interface/thrusters/thruster_mapper.hpp"

#include <iterator>
#include <cmath>
#include <algorithm>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace sura_hardware_interface
{

bool ThrusterMapper::loadCsv(const std::string & file_path)
{
  samples_.clear();

  std::ifstream file(file_path);
  if (!file.is_open()) {
    return false;
  }

  std::string line;
  bool first_line = true;

  while (std::getline(file, line)) {
    if (line.empty()) {
      continue;
    }

    if (first_line) {
      first_line = false;
      continue;  // saltar cabecera
    }

    std::stringstream ss(line);
    std::string pwm_str, force_str, stonefish_str;

    if (!std::getline(ss, pwm_str, ',')) {
      continue;
    }
    if (!std::getline(ss, force_str, ',')) {
      continue;
    }
    if (!std::getline(ss, stonefish_str, ',')) {
      continue;
    }

    ThrusterSample sample;
    sample.pwm_us = std::stod(pwm_str);
    sample.force_n = std::stod(force_str);
    sample.stonefish = std::stod(stonefish_str);

    samples_.push_back(sample);
  }

  if (samples_.empty()) {
    return false;
  }

  std::sort(samples_.begin(), samples_.end(),
    [](const ThrusterSample & a, const ThrusterSample & b) {
      return a.force_n < b.force_n;
    });

  return true;
}

double ThrusterMapper::forceToPwm(double force_n) const
{
  return interpolate(force_n, &ThrusterSample::pwm_us);
}

double ThrusterMapper::forceToStonefish(double force_n) const
{
  return interpolate(force_n, &ThrusterSample::stonefish);
}

bool ThrusterMapper::isLoaded() const
{
  return !samples_.empty();
}

std::size_t ThrusterMapper::size() const
{
  return samples_.size();
}

double ThrusterMapper::interpolate(double force_n, double ThrusterSample::* output) const
{
  if (samples_.empty()) {
    throw std::runtime_error("ThrusterMapper: CSV not loaded");
  }

  // Without this, a NaN fails every comparison below and ends up as the maximum output.
  if (std::isnan(force_n)) {
    force_n = 0.0;
  }

  if (force_n <= samples_.front().force_n) {
    return samples_.front().*output;
  }

  if (force_n >= samples_.back().force_n) {
    return samples_.back().*output;
  }

  // First sample that is not below the force. The front has already been discarded.
  const auto upper = std::lower_bound(
    samples_.begin(), samples_.end(), force_n,
    [](const ThrusterSample & sample, const double force) {return sample.force_n < force;});
  const auto lower = std::prev(upper);

  const double ratio = (force_n - lower->force_n) / (upper->force_n - lower->force_n);
  return (*lower).*output + ratio * ((*upper).*output - (*lower).*output);
}

}
