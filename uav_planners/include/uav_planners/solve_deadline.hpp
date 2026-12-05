// A hard deadline for an OMPL solve, enforced from its state validity checker: OMPL's
// planners end at their termination condition only where they check it, and a loop that
// does not (AIT*'s sampling loop on NaN samples, OMPL 1.6) held the planner server's thread
// for the rest of a flight. Every such loop checks states, so a check after the deadline
// throws Overrun, which the caller catches around solve().
#ifndef UAV_PLANNERS__SOLVE_DEADLINE_HPP_
#define UAV_PLANNERS__SOLVE_DEADLINE_HPP_

#include <atomic>
#include <chrono>
#include <exception>

namespace uav_planners
{

class SolveDeadline
{
public:
  struct Overrun : std::exception
  {
    const char * what() const noexcept override {return "the solve ran past its deadline";}
  };

  // From now on, check() throws once `seconds` have passed (<= 0: never).
  void arm(double seconds)
  {
    if (!(seconds > 0.0)) {
      disarm();
      return;
    }
    deadline_ = std::chrono::steady_clock::now() +
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(seconds));
    armed_ = true;
  }
  void disarm() {armed_ = false;}

  // Throws Overrun when armed and past the deadline.
  void check() const
  {
    if (armed_ && std::chrono::steady_clock::now() > deadline_) {throw Overrun();}
  }

private:
  std::atomic<bool> armed_{false};
  std::chrono::steady_clock::time_point deadline_{};
};

}  // namespace uav_planners

#endif  // UAV_PLANNERS__SOLVE_DEADLINE_HPP_
