// When /costmap/update may run (delivery_bot_core#14).

#include <gtest/gtest.h>

#include "delivery_bot_costmap/update_barrier.hpp"

using delivery_bot_costmap::UpdateBarrier;

TEST(UpdateBarrier, NoPerceptionNoBarrier)
{
  const UpdateBarrier barrier;
  EXPECT_FALSE(barrier.barrier().has_value());
}

TEST(UpdateBarrier, WaitsForOccupancyAndTracks)
{
  UpdateBarrier barrier;
  barrier.occupancy(90);
  barrier.tracks(90);
  barrier.perception(100);
  barrier.perception(95);  // an older cloud of another sensor doesn't lower it
  const auto b = barrier.barrier().value_or(-1);
  EXPECT_EQ(b, 100);
  EXPECT_FALSE(barrier.ready(b));
  EXPECT_EQ(barrier.missing(b), "/occupancy/local, /tracked_obstacles");
  barrier.occupancy(100);
  EXPECT_FALSE(barrier.ready(b));
  EXPECT_EQ(barrier.missing(b), "/tracked_obstacles");
  barrier.tracks(99);  // still older than the barrier
  EXPECT_FALSE(barrier.ready(b));
  barrier.tracks(100);
  EXPECT_TRUE(barrier.ready(b));
  EXPECT_EQ(barrier.missing(b), "");
}

TEST(UpdateBarrier, TracksOptional)
{
  UpdateBarrier barrier(false);
  barrier.perception(100);
  barrier.occupancy(120);
  EXPECT_TRUE(barrier.ready(barrier.barrier().value_or(-1)));
}

TEST(UpdateBarrier, ResetForgetsEverything)
{
  UpdateBarrier barrier;
  barrier.perception(100);
  barrier.occupancy(100);
  barrier.tracks(100);
  barrier.reset();
  EXPECT_FALSE(barrier.barrier().has_value());
  EXPECT_FALSE(barrier.ready(0));
}
