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

  void MarkFailed() { failed_ = true; }

  void Reset() {
    attempted_ = false;
    failed_ = false;
  }

  bool attempted() const { return attempted_; }
  bool failed() const { return failed_; }
  bool ShouldProcessFrame() const { return !failed_; }

 private:
  bool attempted_ = false;
  bool failed_ = false;
};

}  // namespace letbe
