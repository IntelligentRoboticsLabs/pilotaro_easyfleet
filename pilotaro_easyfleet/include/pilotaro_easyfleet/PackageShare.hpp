//  Copyright 2026 Juan S. Cely G.
//  Copyright 2026 Intelligent Robotics Lab, Universidad Rey Juan Carlos

//  Licensed under the Apache License, Version 2.0 (the "License");
//  you may not use this file except in compliance with the License.
//  You may obtain a copy of the License at

//      https://www.apache.org/licenses/LICENSE-2.0

//  Unless required by applicable law or agreed to in writing, software
//  distributed under the License is distributed on an "AS IS" BASIS,
//  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
//  See the License for the specific language governing permissions and
//  limitations under the License.

#ifndef PILOTARO_EASYFLEET__PACKAGESHARE_HPP_
#define PILOTARO_EASYFLEET__PACKAGESHARE_HPP_

#include <filesystem>
#include <string>

#include "ament_index_cpp/get_package_prefix.hpp"
#include "ament_index_cpp/get_package_share_path.hpp"

namespace pilotaro_easyfleet
{

/**
 * @brief Returns the share directory of @p package_name.
 * @throws ament_index_cpp::PackageNotFoundError if the package is not found.
 */
inline std::filesystem::path get_package_share_path(const std::string & package_name)
{
  return ament_index_cpp::get_package_share_path(package_name);
}

/**
 * @brief Returns the install prefix of @p package_name.
 * @throws ament_index_cpp::PackageNotFoundError if the package is not found.
 */
inline std::filesystem::path get_package_prefix_path(const std::string & package_name)
{
  std::filesystem::path prefix;
  ament_index_cpp::get_package_prefix(package_name, prefix);
  return prefix;
}

}  // namespace pilotaro_easyfleet

#endif  // PILOTARO_EASYFLEET__PACKAGESHARE_HPP_
