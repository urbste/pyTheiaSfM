// Termination test shared by the native Levenberg-Marquardt solvers.

#ifndef THEIA_SFM_BUNDLE_ADJUSTMENT_FAST_LM_TERMINATION_H_
#define THEIA_SFM_BUNDLE_ADJUSTMENT_FAST_LM_TERMINATION_H_

#include <cmath>

namespace theia {

// An accepted step ends the solve if it lowers the cost by less than
// function_tolerance * cost. A rejected step must end it as well: at the minimum
// the cost only changes by rounding errors, so most steps are rejected, and
// without this test the solver runs until max_num_iterations. It does so if
// both the change of the cost and the reduction predicted by the linear model
// are within function_tolerance. The second condition keeps a step which
// overshoots into a region of about the same cost from ending the solve.
inline bool RejectedLmStepHasConverged(const double cost,
                                       const double trial_cost,
                                       const double predicted_reduction,
                                       const double function_tolerance) {
  const double threshold = function_tolerance * cost;
  return std::isfinite(trial_cost) && std::abs(trial_cost - cost) <= threshold &&
         predicted_reduction <= threshold;
}

}  // namespace theia

#endif  // THEIA_SFM_BUNDLE_ADJUSTMENT_FAST_LM_TERMINATION_H_
