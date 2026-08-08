#pragma once

#include <filesystem>
#include <string>

namespace letbe {
namespace replay {

bool ValidateRunRoots(const std::filesystem::path& input_root,
                      const std::filesystem::path& output_root,
                      std::string* error);

}  // namespace replay
}  // namespace letbe
