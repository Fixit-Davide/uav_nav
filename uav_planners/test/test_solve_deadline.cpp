// SolveDeadline: a check after the deadline throws, before it and once disarmed it does not.
#include <gtest/gtest.h>

#include <chrono>
#include <thread>

#include "uav_planners/solve_deadline.hpp"

using uav_planners::SolveDeadline;

TEST(SolveDeadline, ChecksPassUntilItIsArmed)
{
  SolveDeadline d;
  EXPECT_NO_THROW(d.check());
  d.arm(0.0);  // <= 0: never
  std::this_thread::sleep_for(std::chrono::milliseconds(5));
  EXPECT_NO_THROW(d.check());
}

TEST(SolveDeadline, AnArmedDeadlineThrowsOnceItHasPassed)
{
  SolveDeadline d;
  d.arm(0.05);
  EXPECT_NO_THROW(d.check());
  std::this_thread::sleep_for(std::chrono::milliseconds(80));
  EXPECT_THROW(d.check(), SolveDeadline::Overrun);
  d.disarm();
  EXPECT_NO_THROW(d.check());
}
