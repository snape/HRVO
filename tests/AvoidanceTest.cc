/*
 * AvoidanceTest.cc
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

namespace {
const float HRVO_EPSILON = 1e-2F;
const float HRVO_TWO_PI = 6.28318530717958647692F;

void setupSim(hrvo::Simulator *simulator) {
  simulator->setTimeStep(0.25F);
  simulator->setAgentDefaults(15.0F, 10U, 1.5F, 1.5F, 1.0F, 2.0F);
}

void assertNoCollisions(const hrvo::Simulator &simulator) {
  for (std::size_t i = 0U; i < simulator.getNumAgents(); ++i) {
    const hrvo::Vector2 positionI = simulator.getAgentPosition(i);
    ASSERT_TRUE(std::isfinite(positionI.getX()) &&
                std::isfinite(positionI.getY()));
    for (std::size_t j = i + 1U; j < simulator.getNumAgents(); ++j) {
      const float minDist =
          simulator.getAgentRadius(i) + simulator.getAgentRadius(j);
      EXPECT_GE(hrvo::abs(positionI - simulator.getAgentPosition(j)),
                minDist - HRVO_EPSILON);
    }
  }
}
}  // namespace

TEST(AvoidanceTest, TwoAgentsHeadOnSwapExactSymmetryNoCollision) {
  hrvo::Simulator simulator;
  setupSim(&simulator);
  simulator.addAgent(hrvo::Vector2(-10.0F, 0.0F),
                     simulator.addGoal(hrvo::Vector2(10.0F, 0.0F)));
  simulator.addAgent(hrvo::Vector2(10.0F, 0.0F),
                     simulator.addGoal(hrvo::Vector2(-10.0F, 0.0F)));

  for (int step = 0; step < 120; ++step) {
    simulator.doStep();
    assertNoCollisions(simulator);
  }
}

TEST(AvoidanceTest, TwoAgentsHeadOnSwapReachesTargets) {
  hrvo::Simulator simulator;
  setupSim(&simulator);
  simulator.addAgent(hrvo::Vector2(-10.0F, 0.05F),
                     simulator.addGoal(hrvo::Vector2(10.0F, 0.0F)));
  simulator.addAgent(hrvo::Vector2(10.0F, -0.05F),
                     simulator.addGoal(hrvo::Vector2(-10.0F, 0.0F)));

  for (int step = 0; step < 200 && !simulator.haveReachedGoals(); ++step) {
    simulator.doStep();
    assertNoCollisions(simulator);
  }
  EXPECT_TRUE(simulator.haveReachedGoals());
}

TEST(AvoidanceTest, TwoAgentsCrossingPerpendicular) {
  hrvo::Simulator simulator;
  setupSim(&simulator);
  simulator.addAgent(hrvo::Vector2(-10.0F, 0.0F),
                     simulator.addGoal(hrvo::Vector2(10.0F, 0.0F)));
  simulator.addAgent(hrvo::Vector2(0.0F, -10.0F),
                     simulator.addGoal(hrvo::Vector2(0.0F, 10.0F)));

  for (int step = 0; step < 200 && !simulator.haveReachedGoals(); ++step) {
    simulator.doStep();
    assertNoCollisions(simulator);
  }
  EXPECT_TRUE(simulator.haveReachedGoals());
}

TEST(AvoidanceTest, AgentAvoidsStationaryAgent) {
  hrvo::Simulator simulator;
  setupSim(&simulator);
  simulator.addAgent(hrvo::Vector2(-10.0F, 0.05F),
                     simulator.addGoal(hrvo::Vector2(10.0F, 0.0F)));
  simulator.addAgent(hrvo::Vector2(0.0F, 0.0F),
                     simulator.addGoal(hrvo::Vector2(0.0F, 0.0F)));

  for (int step = 0; step < 200 && !simulator.haveReachedGoals(); ++step) {
    simulator.doStep();
    assertNoCollisions(simulator);
  }
  EXPECT_TRUE(simulator.haveReachedGoals());
}

TEST(AvoidanceTest, ThreeAgentsTriangleSwap) {
  hrvo::Simulator simulator;
  setupSim(&simulator);
  for (std::size_t i = 0U; i < 3U; ++i) {
    const float angle = static_cast<float>(i) * (HRVO_TWO_PI / 3.0F);
    const hrvo::Vector2 pos(10.0F * std::cos(angle), 10.0F * std::sin(angle));
    simulator.addAgent(pos, simulator.addGoal(-pos));
  }

  for (int step = 0; step < 240 && !simulator.haveReachedGoals(); ++step) {
    simulator.doStep();
    assertNoCollisions(simulator);
  }
  EXPECT_TRUE(simulator.haveReachedGoals());
}

TEST(AvoidanceTest, FourAgentsSymmetricCross) {
  hrvo::Simulator simulator;
  setupSim(&simulator);
  const hrvo::Vector2 starts[4] = {
      hrvo::Vector2(10.0F, 0.05F),
      hrvo::Vector2(-10.0F, -0.05F),
      hrvo::Vector2(0.05F, 10.0F),
      hrvo::Vector2(-0.05F, -10.0F),
  };
  for (int i = 0; i < 4; ++i) {
    simulator.addAgent(starts[i], simulator.addGoal(-starts[i]));
  }

  for (int step = 0; step < 300 && !simulator.haveReachedGoals(); ++step) {
    simulator.doStep();
    assertNoCollisions(simulator);
  }
  EXPECT_TRUE(simulator.haveReachedGoals());
}

TEST(AvoidanceTest, NoSustainedOscillation) {
  hrvo::Simulator simulator;
  setupSim(&simulator);
  simulator.addAgent(hrvo::Vector2(-10.0F, 0.1F),
                     simulator.addGoal(hrvo::Vector2(10.0F, 0.1F)));
  simulator.addAgent(hrvo::Vector2(10.0F, -0.1F),
                     simulator.addGoal(hrvo::Vector2(-10.0F, -0.1F)));

  int signFlips = 0;
  float prevVx0 = 0.0F;
  for (int step = 0; step < 200 && !simulator.haveReachedGoals(); ++step) {
    simulator.doStep();
    assertNoCollisions(simulator);

    const float vx0 = simulator.getAgentVelocity(0U).getX();
    if (step > 0 && prevVx0 * vx0 < -0.05F) {
      ++signFlips;
    }
    prevVx0 = vx0;
  }

  EXPECT_TRUE(simulator.haveReachedGoals());
  EXPECT_LE(signFlips, 2);
}

TEST(AvoidanceTest, TwelveAgentsCircleSwap) {
  hrvo::Simulator simulator;
  setupSim(&simulator);
  std::vector<hrvo::Vector2> goals;
  std::vector<float> startDistSq;
  for (std::size_t i = 0U; i < 12U; ++i) {
    const float angle = static_cast<float>(i) * (HRVO_TWO_PI / 12.0F);
    const hrvo::Vector2 pos(30.0F * std::cos(angle), 30.0F * std::sin(angle));
    const hrvo::Vector2 offset(-0.3F * std::sin(angle), 0.3F * std::cos(angle));
    simulator.addAgent(pos + offset, simulator.addGoal(-pos));
    goals.push_back(-pos);
    startDistSq.push_back(
        hrvo::absSq(simulator.getAgentPosition(i) - goals[i]));
  }

  for (int step = 0; step < 80; ++step) {
    simulator.doStep();
    assertNoCollisions(simulator);
  }
  for (std::size_t i = 0U; i < 12U; ++i) {
    EXPECT_LT(hrvo::absSq(simulator.getAgentPosition(i) - goals[i]),
              startDistSq[i]);
  }
}

TEST(AvoidanceTest, TightCrowdNoNaN) {
  hrvo::Simulator simulator;
  setupSim(&simulator);
  for (std::size_t i = 0U; i < 12U; ++i) {
    const float angle = static_cast<float>(i) * (HRVO_TWO_PI / 12.0F);
    const hrvo::Vector2 pos(3.0F * std::cos(angle), 3.0F * std::sin(angle));
    simulator.addAgent(pos, simulator.addGoal(-pos));
  }

  for (int step = 0; step < 40; ++step) {
    simulator.doStep();
    for (std::size_t i = 0U; i < simulator.getNumAgents(); ++i) {
      const hrvo::Vector2 pos = simulator.getAgentPosition(i);
      const hrvo::Vector2 vel = simulator.getAgentVelocity(i);
      ASSERT_TRUE(std::isfinite(pos.getX()) && std::isfinite(pos.getY()));
      ASSERT_TRUE(std::isfinite(vel.getX()) && std::isfinite(vel.getY()));
    }
  }
}
