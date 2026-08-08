#include "letbe/replay_run_guard.h"

namespace letbe {
namespace replay {
namespace {

namespace fs = std::filesystem;

bool ResolveRoot(const fs::path& root,
                 const std::string& name,
                 fs::path* resolved,
                 std::string* error) {
  if (root.empty()) {
    if (error != nullptr) {
      *error = name + " is empty";
    }
    return false;
  }

  std::error_code ec;
  const fs::path absolute = fs::absolute(root, ec);
  if (ec) {
    if (error != nullptr) {
      *error = "failed to resolve " + name + " as an absolute path: " +
               ec.message();
    }
    return false;
  }

  *resolved = fs::weakly_canonical(absolute, ec);
  if (ec) {
    if (error != nullptr) {
      *error = "failed to resolve " + name + " canonically: " + ec.message();
    }
    return false;
  }
  return true;
}

bool IsSameOrAncestor(const fs::path& possible_ancestor,
                      const fs::path& possible_descendant) {
  auto ancestor_component = possible_ancestor.begin();
  auto descendant_component = possible_descendant.begin();
  for (; ancestor_component != possible_ancestor.end();
       ++ancestor_component, ++descendant_component) {
    if (descendant_component == possible_descendant.end() ||
        *ancestor_component != *descendant_component) {
      return false;
    }
  }
  return true;
}

}  // namespace

bool ValidateRunRoots(const fs::path& input_root,
                      const fs::path& output_root,
                      std::string* error) {
  if (error != nullptr) {
    error->clear();
  }

  fs::path resolved_input;
  fs::path resolved_output;
  if (!ResolveRoot(input_root, "input_root", &resolved_input, error) ||
      !ResolveRoot(output_root, "output_root", &resolved_output, error)) {
    return false;
  }

  if (IsSameOrAncestor(resolved_input, resolved_output) ||
      IsSameOrAncestor(resolved_output, resolved_input)) {
    if (error != nullptr) {
      *error = "input_root and output_root must not overlap: input=" +
               resolved_input.string() + " output=" + resolved_output.string();
    }
    return false;
  }

  std::error_code ec;
  const bool output_exists = fs::exists(resolved_output, ec);
  if (ec) {
    if (error != nullptr) {
      *error = "failed to inspect output_root: " + ec.message();
    }
    return false;
  }
  if (!output_exists) {
    return true;
  }

  const bool output_is_directory = fs::is_directory(resolved_output, ec);
  if (ec) {
    if (error != nullptr) {
      *error = "failed to inspect output_root type: " + ec.message();
    }
    return false;
  }
  if (!output_is_directory) {
    if (error != nullptr) {
      *error = "output_root exists but is not a directory: " +
               resolved_output.string();
    }
    return false;
  }

  const bool output_is_empty = fs::is_empty(resolved_output, ec);
  if (ec) {
    if (error != nullptr) {
      *error = "failed to inspect output_root contents: " + ec.message();
    }
    return false;
  }
  if (!output_is_empty) {
    if (error != nullptr) {
      *error = "output_root is not empty; choose a new or empty run root: " +
               resolved_output.string();
    }
    return false;
  }

  return true;
}

}  // namespace replay
}  // namespace letbe
