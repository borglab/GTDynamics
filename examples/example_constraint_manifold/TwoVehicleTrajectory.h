/* ----------------------------------------------------------------------------
 * GTDynamics Copyright 2027, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * See LICENSE for the license information
 * -------------------------------------------------------------------------- */

/**
 * @file TwoVehicleTrajectory.h
 * @brief Ground truth shared by the connected-pose and range benchmarks.
 * @author GTDynamics contributors
 */

#pragma once

#include <gtsam/geometry/Pose2.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/Values.h>

namespace gtdynamics {

/// Advance both vehicles along x while rotating them in opposite directions.
inline gtsam::Values twoVehicleGroundTruth(size_t numSteps) {
  using gtsam::symbol_shorthand::A, gtsam::symbol_shorthand::B;
  gtsam::Values gt;
  for (size_t k = 0; k <= numSteps; ++k) {
    const double x = 0.1 * k;
    gt.insert(A(k), gtsam::Pose2(x, 5.0, x));
    gt.insert(B(k), gtsam::Pose2(x, -5.0, -x));
  }
  return gt;
}

}  // namespace gtdynamics
