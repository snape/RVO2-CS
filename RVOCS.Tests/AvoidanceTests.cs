/*
 * AvoidanceTests.cs
 * RVO2 Library C#
 *
 * SPDX-FileCopyrightText: 2008 University of North Carolina at Chapel Hill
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
 * Jur van den Berg, Stephen J. Guy, Jamie Snape, Ming C. Lin, Dinesh Manocha
 * Dept. of Computer Science
 * 201 S. Columbia St.
 * Frederick P. Brooks, Jr. Computer Science Bldg.
 * Chapel Hill, N.C. 27599-3175
 * United States of America
 *
 * <https://gamma.cs.unc.edu/RVO2/>
 */

using System;
using System.Collections.Generic;
using Xunit;

namespace RVO.Tests
{
    [Collection("Simulator")]
    public sealed class AvoidanceTests
    {
        private const float Eps = 1e-2f;
        private const float TwoPi = 6.28318530717958647692f;

        public AvoidanceTests()
        {
            Simulator.Instance.Clear();
            Simulator.Instance.TimeStep = 0.25f;
            Simulator.Instance.SetAgentDefaults(15.0f, 10, 5.0f, 5.0f, 1.0f, 2.0f, new Vector2(0.0f, 0.0f));
        }

        private static void SetPreferredVelocities(Simulator sim, List<Vector2> goals, float maxSpeed)
        {
            for (int i = 0; i < sim.NumAgents; ++i)
            {
                Vector2 goalVector = goals[i] - sim.GetAgentPosition(i);
                float distSq = RVOMath.AbsSq(goalVector);
                if (distSq > maxSpeed * maxSpeed)
                {
                    goalVector = RVOMath.Normalize(goalVector) * maxSpeed;
                }
                sim.SetAgentPrefVelocity(i, goalVector);
            }
        }

        private static void AssertNoCollisions(Simulator sim)
        {
            for (int i = 0; i < sim.NumAgents; ++i)
            {
                Vector2 positionI = sim.GetAgentPosition(i);
                Assert.True(float.IsFinite(positionI.X) && float.IsFinite(positionI.Y));
                for (int j = i + 1; j < sim.NumAgents; ++j)
                {
                    float minDist = sim.GetAgentRadius(i) + sim.GetAgentRadius(j);
                    Assert.True(RVOMath.Abs(positionI - sim.GetAgentPosition(j)) >= minDist - Eps);
                }
            }
        }

        private static bool ReachedGoal(Simulator sim, List<Vector2> goals)
        {
            for (int i = 0; i < sim.NumAgents; ++i)
            {
                float r = sim.GetAgentRadius(i);
                if (RVOMath.AbsSq(sim.GetAgentPosition(i) - goals[i]) > r * r)
                {
                    return false;
                }
            }
            return true;
        }

        [Fact]
        public void TwoAgentsHeadOnSwapExactSymmetryNoCollision()
        {
            Simulator sim = Simulator.Instance;
            List<Vector2> goals =
            [
                new Vector2(10.0f, 0.0f),
                new Vector2(-10.0f, 0.0f),
            ];
            sim.AddAgent(new Vector2(-10.0f, 0.0f));
            sim.AddAgent(new Vector2(10.0f, 0.0f));

            for (int step = 0; step < 120; ++step)
            {
                SetPreferredVelocities(sim, goals, 1.5f);
                sim.DoStep();
                AssertNoCollisions(sim);
            }
        }

        [Fact]
        public void TwoAgentsHeadOnSwapReachesTargets()
        {
            Simulator sim = Simulator.Instance;
            List<Vector2> goals =
            [
                new Vector2(10.0f, 0.0f),
                new Vector2(-10.0f, 0.0f),
            ];
            sim.AddAgent(new Vector2(-10.0f, 0.05f));
            sim.AddAgent(new Vector2(10.0f, -0.05f));

            bool done = false;
            for (int step = 0; step < 200; ++step)
            {
                SetPreferredVelocities(sim, goals, 1.5f);
                sim.DoStep();
                AssertNoCollisions(sim);
                if (ReachedGoal(sim, goals))
                {
                    done = true;
                    break;
                }
            }
            Assert.True(done);
        }

        [Fact]
        public void TwoAgentsCrossingPerpendicular()
        {
            Simulator sim = Simulator.Instance;
            List<Vector2> goals =
            [
                new Vector2(10.0f, 0.0f),
                new Vector2(0.0f, 10.0f),
            ];
            sim.AddAgent(new Vector2(-10.0f, 0.0f));
            sim.AddAgent(new Vector2(0.0f, -10.3f));

            bool done = false;
            for (int step = 0; step < 200; ++step)
            {
                SetPreferredVelocities(sim, goals, 1.5f);
                sim.DoStep();
                AssertNoCollisions(sim);
                if (ReachedGoal(sim, goals))
                {
                    done = true;
                    break;
                }
            }
            Assert.True(done);
        }

        [Fact]
        public void AgentAvoidsStationaryAgent()
        {
            Simulator sim = Simulator.Instance;
            List<Vector2> goals =
            [
                new Vector2(10.0f, 0.0f),
                new Vector2(0.0f, 0.0f),
            ];
            sim.AddAgent(new Vector2(-10.0f, 0.05f));
            sim.AddAgent(new Vector2(0.0f, 0.0f));
            sim.SetAgentMaxSpeed(1, 0.0f);

            bool done = false;
            for (int step = 0; step < 200; ++step)
            {
                SetPreferredVelocities(sim, goals, 1.5f);
                sim.SetAgentPrefVelocity(1, new Vector2(0.0f, 0.0f));
                sim.DoStep();
                AssertNoCollisions(sim);
                Assert.Equal(0.0f, sim.GetAgentPosition(1).X);
                Assert.Equal(0.0f, sim.GetAgentPosition(1).Y);
                if (ReachedGoal(sim, goals))
                {
                    done = true;
                    break;
                }
            }
            Assert.True(done);
        }

        [Fact]
        public void ThreeAgentsTriangleSwap()
        {
            Simulator sim = Simulator.Instance;
            List<Vector2> goals = [];
            for (int i = 0; i < 3; ++i)
            {
                float angle = i * (TwoPi / 3.0f);
                Vector2 pos = new(10.0f * (float)Math.Cos(angle), 10.0f * (float)Math.Sin(angle));
                Vector2 offset = new(-0.3f * (float)Math.Sin(angle), 0.3f * (float)Math.Cos(angle));
                sim.AddAgent(pos + offset);
                goals.Add(-pos);
            }

            bool done = false;
            for (int step = 0; step < 300; ++step)
            {
                SetPreferredVelocities(sim, goals, 1.5f);
                sim.DoStep();
                AssertNoCollisions(sim);
                if (ReachedGoal(sim, goals))
                {
                    done = true;
                    break;
                }
            }
            Assert.True(done);
        }

        [Fact]
        public void FourAgentsSymmetricCross()
        {
            Simulator sim = Simulator.Instance;
            Vector2[] starts =
            [
                new Vector2(10.0f, 0.4f),
                new Vector2(-10.0f, -0.4f),
                new Vector2(-0.4f, 10.0f),
                new Vector2(0.4f, -10.0f),
            ];
            List<Vector2> goals =
            [
                new Vector2(-10.0f, 0.0f),
                new Vector2(10.0f, 0.0f),
                new Vector2(0.0f, -10.0f),
                new Vector2(0.0f, 10.0f),
            ];
            foreach (Vector2 start in starts)
            {
                sim.AddAgent(start);
            }

            bool done = false;
            for (int step = 0; step < 360; ++step)
            {
                SetPreferredVelocities(sim, goals, 1.5f);
                sim.DoStep();
                AssertNoCollisions(sim);
                if (ReachedGoal(sim, goals))
                {
                    done = true;
                    break;
                }
            }
            Assert.True(done);
        }

        [Fact]
        public void NoSustainedOscillation()
        {
            Simulator sim = Simulator.Instance;
            List<Vector2> goals =
            [
                new Vector2(10.0f, 0.1f),
                new Vector2(-10.0f, -0.1f),
            ];
            sim.AddAgent(new Vector2(-10.0f, 0.1f));
            sim.AddAgent(new Vector2(10.0f, -0.1f));

            int signFlips = 0;
            float prevNonZeroVx0 = 0.0f;
            for (int step = 0; step < 200; ++step)
            {
                SetPreferredVelocities(sim, goals, 1.5f);
                sim.DoStep();
                AssertNoCollisions(sim);

                float vx0 = sim.GetAgentVelocity(0).X;
                if (Math.Abs(vx0) > 0.05f)
                {
                    if (prevNonZeroVx0 * vx0 < 0.0f)
                    {
                        ++signFlips;
                    }
                    prevNonZeroVx0 = vx0;
                }

                if (ReachedGoal(sim, goals))
                {
                    break;
                }
            }

            Assert.True(ReachedGoal(sim, goals));
            Assert.True(signFlips <= 2);
        }

        [Fact]
        public void TwelveAgentsCircleSwap()
        {
            Simulator sim = Simulator.Instance;
            List<Vector2> goals = [];
            List<float> startDistSq = [];
            for (int i = 0; i < 12; ++i)
            {
                float angle = i * (TwoPi / 12.0f);
                Vector2 pos = new(20.0f * (float)Math.Cos(angle), 20.0f * (float)Math.Sin(angle));
                Vector2 offset = new(-0.3f * (float)Math.Sin(angle), 0.3f * (float)Math.Cos(angle));
                sim.AddAgent(pos + offset);
                goals.Add(-pos);
                startDistSq.Add(RVOMath.AbsSq(sim.GetAgentPosition(i) - goals[i]));
            }

            for (int step = 0; step < 80; ++step)
            {
                SetPreferredVelocities(sim, goals, 1.5f);
                sim.DoStep();
                AssertNoCollisions(sim);
            }
            for (int i = 0; i < 12; ++i)
            {
                Assert.True(RVOMath.AbsSq(sim.GetAgentPosition(i) - goals[i]) < startDistSq[i]);
            }
        }

        [Fact]
        public void TightCrowdNoNaN()
        {
            Simulator sim = Simulator.Instance;
            List<Vector2> goals = [];
            for (int i = 0; i < 12; ++i)
            {
                float angle = i * (TwoPi / 12.0f);
                Vector2 pos = new(3.0f * (float)Math.Cos(angle), 3.0f * (float)Math.Sin(angle));
                sim.AddAgent(pos);
                goals.Add(-pos);
            }

            for (int step = 0; step < 40; ++step)
            {
                SetPreferredVelocities(sim, goals, 1.5f);
                sim.DoStep();
                for (int i = 0; i < sim.NumAgents; ++i)
                {
                    Vector2 pos = sim.GetAgentPosition(i);
                    Vector2 vel = sim.GetAgentVelocity(i);
                    Assert.True(float.IsFinite(pos.X) && float.IsFinite(pos.Y));
                    Assert.True(float.IsFinite(vel.X) && float.IsFinite(vel.Y));
                }
            }
        }
    }
}
