// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

#ifndef YAPS_FPU_GUARD_HPP
#define YAPS_FPU_GUARD_HPP

#include <cfenv>

namespace yaps::native {

/**
 * RAII guard that enforces IEEE-754 round-to-nearest-even floating-point state
 * across native physics steps and restores the caller's environment on scope exit
 * so JVM JIT execution never observes mutated FPU control bits.
 */
class DeterministicFpuGuard final {
 public:
  DeterministicFpuGuard() noexcept : saved_rounding_mode_(std::fegetround()) {
    std::fesetround(FE_TONEAREST);
  }

  ~DeterministicFpuGuard() noexcept {
    if (saved_rounding_mode_ >= 0) {
      std::fesetround(saved_rounding_mode_);
    }
  }

  DeterministicFpuGuard(const DeterministicFpuGuard&) = delete;
  DeterministicFpuGuard& operator=(const DeterministicFpuGuard&) = delete;

 private:
  int saved_rounding_mode_;
};

}  // namespace yaps::native

#endif  // YAPS_FPU_GUARD_HPP
