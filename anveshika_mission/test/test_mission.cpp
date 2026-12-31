#include <vector>

#include <gtest/gtest.h>

#include "anveshika_mission/mission.hpp"
#include "anveshika_mission/target.hpp"

using anveshika_mission::average;
using anveshika_mission::Mission;
using anveshika_mission::Mode;
using anveshika_mission::Target;

namespace
{

/// The modes that follow when each ends like this.
std::vector<Mode> run(Mission & mission, const std::vector<bool> & results)
{
  std::vector<Mode> modes;
  for (const bool result : results) {
    mission.next(result);
    modes.push_back(mission.mode());
  }
  return modes;
}

Target at(double x, double y, double z = 0.1)
{
  Target target;
  target.centre = {x, y, z};
  target.diameter = 0.05;
  target.length = 0.2;
  return target;
}

}  // namespace

TEST(Mission, FetchesEachSampleAndLeaves)
{
  Mission mission(2, 3);
  const std::vector<Mode> round{
    Mode::GO_TO_SAMPLE_SITE, Mode::SEARCH_SAMPLE, Mode::GO_TO_SAMPLE, Mode::PICK,
    Mode::GO_TO_CONTAINER_SITE, Mode::SEARCH_CONTAINER, Mode::GO_TO_CONTAINER, Mode::DROP};
  for (int i = 0; i < 2; ++i) {
    for (const Mode mode : round) {
      EXPECT_EQ(mission.mode(), mode);
      EXPECT_EQ(mission.round(), i);
      mission.next(true);
    }
  }
  EXPECT_EQ(mission.dropped(), 2);
  EXPECT_EQ(mission.mode(), Mode::GO_TO_EXIT);
  EXPECT_EQ(run(mission, {true, true}), (std::vector<Mode>{Mode::FINISHED, Mode::FINISHED}));
}

TEST(Mission, SearchesAlsoWhereItCouldNotArrive)
{
  Mission mission(1, 3);
  EXPECT_EQ(run(mission, {false}), std::vector<Mode>{Mode::SEARCH_SAMPLE});
}

TEST(Mission, GoesOnWithTheNextSiteIfThereIsNoSample)
{
  Mission mission(2, 3);
  run(mission, {true, false});
  EXPECT_EQ(mission.mode(), Mode::GO_TO_SAMPLE_SITE);
  EXPECT_EQ(mission.round(), 1);
  run(mission, {true, false});
  EXPECT_EQ(mission.mode(), Mode::GO_TO_EXIT);
}

TEST(Mission, TriesToPickAgainButNotForEver)
{
  Mission mission(2, 3);
  run(mission, {true, true, true});
  for (int i = 0; i < 2; ++i) {
    ASSERT_EQ(mission.mode(), Mode::PICK);
    run(mission, {false});
    ASSERT_EQ(mission.mode(), Mode::SEARCH_SAMPLE);
    run(mission, {true, true});
  }
  run(mission, {false});
  EXPECT_EQ(mission.mode(), Mode::GO_TO_SAMPLE_SITE);
  EXPECT_EQ(mission.round(), 1);
  EXPECT_EQ(mission.dropped(), 0);
}

TEST(Mission, LeavesWithTheSampleIfThereIsNoContainer)
{
  Mission mission(3, 3);
  run(mission, {true, true, true, true, true, false});
  EXPECT_EQ(mission.mode(), Mode::GO_TO_EXIT);
  EXPECT_EQ(mission.dropped(), 0);
}

TEST(Mission, CountsTriesAnewForTheContainer)
{
  Mission mission(1, 2);
  run(mission, {true, true, true, false, true, true, true});  // the second pick works
  ASSERT_EQ(mission.mode(), Mode::GO_TO_CONTAINER_SITE);
  run(mission, {true, true, false});
  EXPECT_EQ(mission.mode(), Mode::SEARCH_CONTAINER);
  run(mission, {true, false});
  EXPECT_EQ(mission.mode(), Mode::GO_TO_EXIT);
}

TEST(Mission, OnlyLeavesWithoutSites)
{
  EXPECT_EQ(Mission(0, 3).mode(), Mode::GO_TO_EXIT);
}

TEST(Average, TakesTheNearestThingAndIgnoresOutliers)
{
  const std::vector<Target> sightings{
    at(2.0, 0.0), at(2.02, 0.0), at(1.98, 0.01), at(2.16, 0.0),  // the nearest one
    at(3.0, 1.0), at(3.0, 1.0), at(3.0, 1.0), at(3.0, 1.0),
    at(0.5, 0.0)};                                               // seen only once
  const auto target = average(sightings, {0, 0, 0}, 0.2, 3);
  ASSERT_TRUE(target);
  EXPECT_NEAR(target->centre.x(), 2.01, 0.02);
  EXPECT_NEAR(target->centre.y(), 0.0, 0.01);
  EXPECT_DOUBLE_EQ(target->length, 0.2);
}

TEST(Average, NeedsEnoughSightings)
{
  EXPECT_FALSE(average({}, {0, 0, 0}, 0.2, 3));
  EXPECT_FALSE(average({at(1, 0), at(1, 0)}, {0, 0, 0}, 0.2, 3));
}

TEST(Average, TakesOppositeAxesAsTheSame)
{
  std::vector<Target> sightings(3, at(1, 0));
  sightings[0].axis = {1, 0, 0};
  sightings[1].axis = {-1, 0, 0};
  sightings[2].axis = {1, 0, 0};
  const auto target = average(sightings, {0, 0, 0}, 0.2, 3);
  ASSERT_TRUE(target);
  EXPECT_NEAR(std::abs(target->axis.x()), 1.0, 1e-9);
  EXPECT_FALSE(target->stands());
}
