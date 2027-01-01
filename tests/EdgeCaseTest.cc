/*
 * EdgeCaseTest.cc
 * HRVO Library
 *
 * SPDX-FileCopyrightText: 2009 University of North Carolina at Chapel Hill
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     https://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 * Please send all bug reports to <geom@cs.unc.edu>.
 *
 * The authors may be contacted via:
 *
 * Jamie Snape, Jur van den Berg, Stephen J. Guy, and Dinesh Manocha
 * Dept. of Computer Science
 * 201 S. Columbia St.
 * Frederick P. Brooks, Jr. Computer Science Bldg.
 * Chapel Hill, N.C. 27599-3175
 * United States of America
 *
 * <https://gamma.cs.unc.edu/HRVO/>
 */

#include <gtest/gtest.h>

#include <cmath>

#include "HRVO.h"

TEST(EdgeCaseTest, ZeroPrefVelocity) {
  hrvo::Simulator simulator;
  simulator.setTimeStep(0.25F);
  simulator.setAgentDefaults(15.0F, 10U, 1.0F, 1.0F, 1.5F, 2.0F);
  const std::size_t agent = simulator.addAgent(
      hrvo::Vector2(3.0F, 4.0F), simulator.addGoal(hrvo::Vector2(3.0F, 4.0F)));

  for (int step = 0; step < 10; ++step) {
    simulator.doStep();
  }

  EXPECT_TRUE(simulator.getAgentReachedGoal(agent));
  EXPECT_FLOAT_EQ(simulator.getAgentPosition(agent).getX(), 3.0F);
  EXPECT_FLOAT_EQ(simulator.getAgentPosition(agent).getY(), 4.0F);
  EXPECT_FLOAT_EQ(simulator.getAgentVelocity(agent).getX(), 0.0F);
  EXPECT_FLOAT_EQ(simulator.getAgentVelocity(agent).getY(), 0.0F);
}

TEST(EdgeCaseTest, CoincidentStartPositions) {
  hrvo::Simulator simulator;
  simulator.setTimeStep(0.25F);
  simulator.setAgentDefaults(15.0F, 10U, 1.0F, 1.0F, 1.5F, 2.0F);
  const std::size_t agent0 = simulator.addAgent(
      hrvo::Vector2(0.0F, 0.0F), simulator.addGoal(hrvo::Vector2(10.0F, 0.0F)));
  const std::size_t agent1 =
      simulator.addAgent(hrvo::Vector2(0.0F, 0.0F),
                         simulator.addGoal(hrvo::Vector2(-10.0F, 0.0F)));

  for (int step = 0; step < 20; ++step) {
    simulator.doStep();
    EXPECT_TRUE(std::isfinite(simulator.getAgentPosition(agent0).getX()));
    EXPECT_TRUE(std::isfinite(simulator.getAgentPosition(agent0).getY()));
    EXPECT_TRUE(std::isfinite(simulator.getAgentPosition(agent1).getX()));
    EXPECT_TRUE(std::isfinite(simulator.getAgentPosition(agent1).getY()));
  }

  EXPECT_GT(hrvo::abs(simulator.getAgentPosition(agent0) -
                      simulator.getAgentPosition(agent1)),
            0.0F);
}

TEST(EdgeCaseTest, ZeroNeighborsOrDistance) {
  hrvo::Simulator simulator;
  simulator.setTimeStep(0.25F);
  simulator.setAgentDefaults(0.0F, 0U, 1.0F, 1.0F, 1.5F, 2.0F);
  const std::size_t agent0 =
      simulator.addAgent(hrvo::Vector2(-1.0F, 0.0F),
                         simulator.addGoal(hrvo::Vector2(10.0F, 0.0F)));
  const std::size_t agent1 =
      simulator.addAgent(hrvo::Vector2(1.0F, 0.0F),
                         simulator.addGoal(hrvo::Vector2(-10.0F, 0.0F)));

  simulator.doStep();
  EXPECT_TRUE(std::isfinite(simulator.getAgentPosition(agent0).getX()));
  EXPECT_TRUE(std::isfinite(simulator.getAgentPosition(agent1).getX()));
}

TEST(EdgeCaseTest, ZeroNeighborDistOnly) {
  hrvo::Simulator simulator;
  simulator.setTimeStep(0.25F);
  simulator.setAgentDefaults(0.0F, 10U, 1.0F, 1.0F, 1.5F, 2.0F);
  const std::size_t agent0 =
      simulator.addAgent(hrvo::Vector2(-1.0F, 0.0F),
                         simulator.addGoal(hrvo::Vector2(10.0F, 0.0F)));
  const std::size_t agent1 =
      simulator.addAgent(hrvo::Vector2(1.0F, 0.0F),
                         simulator.addGoal(hrvo::Vector2(-10.0F, 0.0F)));

  simulator.doStep();
  EXPECT_TRUE(std::isfinite(simulator.getAgentPosition(agent0).getX()));
  EXPECT_TRUE(std::isfinite(simulator.getAgentPosition(agent1).getX()));
}

TEST(EdgeCaseTest, ZeroMaxNeighborsOnly) {
  hrvo::Simulator simulator;
  simulator.setTimeStep(0.25F);
  simulator.setAgentDefaults(15.0F, 0U, 1.0F, 1.0F, 1.5F, 2.0F);
  const std::size_t agent0 =
      simulator.addAgent(hrvo::Vector2(-1.0F, 0.0F),
                         simulator.addGoal(hrvo::Vector2(10.0F, 0.0F)));
  const std::size_t agent1 =
      simulator.addAgent(hrvo::Vector2(1.0F, 0.0F),
                         simulator.addGoal(hrvo::Vector2(-10.0F, 0.0F)));

  simulator.doStep();
  EXPECT_TRUE(std::isfinite(simulator.getAgentPosition(agent0).getX()));
  EXPECT_TRUE(std::isfinite(simulator.getAgentPosition(agent1).getX()));
}
