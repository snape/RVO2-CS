/*
 * ObstacleTests.cs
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
    public sealed class ObstacleTests
    {
        public ObstacleTests()
        {
            Simulator.Instance.Clear();
            Simulator.Instance.TimeStep = 0.25f;
            Simulator.Instance.SetAgentDefaults(15.0f, 10, 5.0f, 5.0f, 1.0f, 2.0f, new Vector2(0.0f, 0.0f));
        }

        private static float DistanceToBox(Vector2 p, float minX, float maxX, float minY, float maxY)
        {
            float dx = Math.Max(Math.Max(minX - p.X, 0.0f), p.X - maxX);
            float dy = Math.Max(Math.Max(minY - p.Y, 0.0f), p.Y - maxY);
            return (float)Math.Sqrt(dx * dx + dy * dy);
        }

        [Fact]
        public void InvalidObstacleReturnsError()
        {
            List<Vector2> singleVertex = [new Vector2(0.0f, 0.0f)];
            Assert.Equal(-1, Simulator.Instance.AddObstacle(singleVertex));
        }

        [Fact]
        public void VisibilityAndAvoidance()
        {
            Simulator sim = Simulator.Instance;
            List<Vector2> box =
            [
                new Vector2(-2.0f, -2.0f),
                new Vector2(2.0f, -2.0f),
                new Vector2(2.0f, 2.0f),
                new Vector2(-2.0f, 2.0f),
            ];
            Assert.NotEqual(-1, sim.AddObstacle(box));
            sim.ProcessObstacles();

            Assert.False(sim.QueryVisibility(new Vector2(-10.0f, 0.0f), new Vector2(10.0f, 0.0f), 0.5f));
            Assert.True(sim.QueryVisibility(new Vector2(-10.0f, 5.0f), new Vector2(10.0f, 5.0f), 0.5f));

            int agent = sim.AddAgent(new Vector2(-8.0f, 0.2f));
            Vector2 goal = new(8.0f, 0.2f);

            for (int step = 0; step < 200; ++step)
            {
                Vector2 goalVector = goal - sim.GetAgentPosition(agent);
                if (RVOMath.AbsSq(goalVector) > 2.25f)
                {
                    goalVector = RVOMath.Normalize(goalVector) * 1.5f;
                }
                sim.SetAgentPrefVelocity(agent, goalVector);
                sim.DoStep();

                Vector2 p = sim.GetAgentPosition(agent);
                Assert.True(float.IsFinite(p.X) && float.IsFinite(p.Y));
                Assert.True(DistanceToBox(p, -2.0f, 2.0f, -2.0f, 2.0f) >= 1.0f - 1e-2f);
            }
        }

        [Fact]
        public void QueryVisibilityBeforeProcessReturnsTrue()
        {
            Simulator sim = Simulator.Instance;
            List<Vector2> segment =
            [
                new Vector2(0.0f, -2.0f),
                new Vector2(0.0f, 2.0f),
            ];
            Assert.NotEqual(-1, sim.AddObstacle(segment));
            Assert.True(sim.QueryVisibility(new Vector2(-5.0f, 0.0f), new Vector2(5.0f, 0.0f), 0.5f));
        }

        [Fact]
        public void TwoVertexSegmentObstacle()
        {
            Simulator sim = Simulator.Instance;
            List<Vector2> segment =
            [
                new Vector2(0.0f, -2.0f),
                new Vector2(0.0f, 2.0f),
            ];
            Assert.NotEqual(-1, sim.AddObstacle(segment));
            sim.ProcessObstacles();

            Assert.False(sim.QueryVisibility(new Vector2(-5.0f, 0.0f), new Vector2(5.0f, 0.0f), 0.5f));

            int agent = sim.AddAgent(new Vector2(-3.0f, 0.1f));
            sim.SetAgentPrefVelocity(agent, new Vector2(1.5f, 0.0f));
            for (int step = 0; step < 20; ++step)
            {
                sim.DoStep();
                Vector2 pos = sim.GetAgentPosition(agent);
                Assert.True(float.IsFinite(pos.X) && float.IsFinite(pos.Y));
            }
        }

        [Fact]
        public void ConcaveObstacleAndCloseAgent()
        {
            Simulator sim = Simulator.Instance;
            List<Vector2> lShape =
            [
                new Vector2(-3.0f, -3.0f),
                new Vector2(3.0f, -3.0f),
                new Vector2(3.0f, 0.0f),
                new Vector2(0.0f, 0.0f),
                new Vector2(0.0f, 3.0f),
                new Vector2(-3.0f, 3.0f),
            ];
            Assert.NotEqual(-1, sim.AddObstacle(lShape));
            sim.ProcessObstacles();

            int agent = sim.AddAgent(new Vector2(0.5f, 0.5f));
            sim.SetAgentPrefVelocity(agent, new Vector2(-1.0f, -1.0f));
            for (int step = 0; step < 20; ++step)
            {
                sim.DoStep();
                Vector2 pos = sim.GetAgentPosition(agent);
                Assert.True(float.IsFinite(pos.X) && float.IsFinite(pos.Y));
            }
        }

        [Fact]
        public void NarrowDoorwayTwoAgents()
        {
            Simulator sim = Simulator.Instance;
            List<Vector2> topWall =
            [
                new Vector2(-1.0f, 2.5f),
                new Vector2(1.0f, 2.5f),
                new Vector2(1.0f, 10.0f),
                new Vector2(-1.0f, 10.0f),
            ];
            List<Vector2> bottomWall =
            [
                new Vector2(-1.0f, -10.0f),
                new Vector2(1.0f, -10.0f),
                new Vector2(1.0f, -2.5f),
                new Vector2(-1.0f, -2.5f),
            ];
            Assert.NotEqual(-1, sim.AddObstacle(topWall));
            Assert.NotEqual(-1, sim.AddObstacle(bottomWall));
            sim.ProcessObstacles();

            int agent0 = sim.AddAgent(new Vector2(-6.0f, 0.2f));
            int agent1 = sim.AddAgent(new Vector2(6.0f, -0.2f));
            Vector2 goal0 = new(6.0f, 0.2f);
            Vector2 goal1 = new(-6.0f, -0.2f);

            for (int step = 0; step < 200; ++step)
            {
                Vector2 g0 = goal0 - sim.GetAgentPosition(agent0);
                if (RVOMath.AbsSq(g0) > 2.25f)
                {
                    g0 = RVOMath.Normalize(g0) * 1.5f;
                }
                Vector2 g1 = goal1 - sim.GetAgentPosition(agent1);
                if (RVOMath.AbsSq(g1) > 2.25f)
                {
                    g1 = RVOMath.Normalize(g1) * 1.5f;
                }
                sim.SetAgentPrefVelocity(agent0, g0);
                sim.SetAgentPrefVelocity(agent1, g1);
                sim.DoStep();

                Vector2 p0 = sim.GetAgentPosition(agent0);
                Vector2 p1 = sim.GetAgentPosition(agent1);
                Assert.True(float.IsFinite(p0.X) && float.IsFinite(p0.Y));
                Assert.True(float.IsFinite(p1.X) && float.IsFinite(p1.Y));
                Assert.True(RVOMath.Abs(p0 - p1) >= 2.0f - 1e-2f);
                Assert.True(DistanceToBox(p0, -1.0f, 1.0f, 2.5f, 10.0f) >= 1.0f - 1e-2f);
                Assert.True(DistanceToBox(p0, -1.0f, 1.0f, -10.0f, -2.5f) >= 1.0f - 1e-2f);
                Assert.True(DistanceToBox(p1, -1.0f, 1.0f, 2.5f, 10.0f) >= 1.0f - 1e-2f);
                Assert.True(DistanceToBox(p1, -1.0f, 1.0f, -10.0f, -2.5f) >= 1.0f - 1e-2f);
            }
        }

        [Fact]
        public void OverlappingObstacleRecovery()
        {
            Simulator sim = Simulator.Instance;
            List<Vector2> segment =
            [
                new Vector2(0.0f, -4.0f),
                new Vector2(0.0f, 4.0f),
            ];
            Assert.NotEqual(-1, sim.AddObstacle(segment));
            sim.ProcessObstacles();

            int agent = sim.AddAgent(new Vector2(0.2f, 0.0f));
            sim.SetAgentPrefVelocity(agent, new Vector2(1.5f, 0.0f));
            for (int step = 0; step < 20; ++step)
            {
                sim.DoStep();
                Vector2 pos = sim.GetAgentPosition(agent);
                Vector2 vel = sim.GetAgentVelocity(agent);
                Assert.True(float.IsFinite(pos.X) && float.IsFinite(pos.Y));
                Assert.True(float.IsFinite(vel.X) && float.IsFinite(vel.Y));
            }
            Assert.True(DistanceToBox(sim.GetAgentPosition(agent), 0.0f, 0.0f, -4.0f, 4.0f) > 0.2f);
        }
    }
}
