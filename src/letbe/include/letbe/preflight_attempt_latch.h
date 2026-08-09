#pragma once

namespace letbe {

class PreflightAttemptLatch {
 public:
  bool TryBegin() {
    if (attempted_) {
      return false;
    }
    attempted_ = true;
    return true;
  }

  void Reset() { attempted_ = false; }

  bool attempted() const { return attempted_; }

 private:
  bool attempted_ = false;
};

}  // namespace letbe
