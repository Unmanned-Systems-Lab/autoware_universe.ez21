// SPDX-License-Identifier: Apache-2.0
#ifndef FORWARD_STEERING_RESPONSE_HPP_
#define FORWARD_STEERING_RESPONSE_HPP_

#include "autoware/mpc_lateral_controller/vehicle_model/vehicle_model_bicycle_kinematics.hpp"

namespace autoware::motion::control::mpc_lateral_controller
{
// An optional per-controller calibration without changing the public model classes' layout.
// The model state and output remain in the incoming steering report's angular units.
class ForwardSteeringResponseModel final : public KinematicsBicycleModel
{
public:
  ForwardSteeringResponseModel(double wheelbase, double limit, double tau, double gain)
  : KinematicsBicycleModel(wheelbase, limit, tau), gain_(gain)
  {
  }

  void setForwardTrajectory(bool forward) { forward_ = forward; }
  double gain(double velocity) const { return forward_ && velocity >= 0.0 ? gain_ : 1.0; }

private:
  const double gain_;
  bool forward_{true};
};

inline double steeringResponseGain(const VehicleModelInterface & model, double velocity)
{
  const auto * calibrated = dynamic_cast<const ForwardSteeringResponseModel *>(&model);
  return calibrated ? calibrated->gain(velocity) : 1.0;
}
}  // namespace autoware::motion::control::mpc_lateral_controller
#endif  // FORWARD_STEERING_RESPONSE_HPP_
