/*
 * SimulatorTests.cs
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

using Xunit;

namespace RVO.Tests
{
    [Collection("Simulator")]
    public sealed class SimulatorTests
    {
        public SimulatorTests()
        {
            Simulator.Instance.Clear();
        }

        [Fact]
        public void InitialState()
        {
            Simulator sim = Simulator.Instance;
            sim.TimeStep = 0.25f;

            Assert.Equal(0, sim.NumAgents);
            Assert.Equal(0.0f, sim.GlobalTime);
            Assert.Equal(0.25f, sim.TimeStep);

            sim.DoStep();
            Assert.Equal(0.25f, sim.GlobalTime);
        }

        [Fact]
        public void AgentDefaultsAndOverrides()
        {
            Simulator sim = Simulator.Instance;
            Assert.Equal(-1, sim.AddAgent(new Vector2(0.0f, 0.0f)));

            sim.SetAgentDefaults(15.0f, 10, 10.0f, 5.0f, 1.5f, 2.0f, new Vector2(0.0f, 0.0f));
            int agent0 = sim.AddAgent(new Vector2(1.0f, 2.0f));
            Assert.Equal(0, agent0);
            Assert.Equal(15.0f, sim.GetAgentNeighborDist(agent0));
            Assert.Equal(10, sim.GetAgentMaxNeighbors(agent0));
            Assert.Equal(10.0f, sim.GetAgentTimeHorizon(agent0));
            Assert.Equal(5.0f, sim.GetAgentTimeHorizonObst(agent0));
            Assert.Equal(1.5f, sim.GetAgentRadius(agent0));
            Assert.Equal(2.0f, sim.GetAgentMaxSpeed(agent0));
            Assert.Equal(1.0f, sim.GetAgentPosition(agent0).X);
            Assert.Equal(2.0f, sim.GetAgentPosition(agent0).Y);

            int agent1 = sim.AddAgent(new Vector2(3.0f, 4.0f), 20.0f, 5, 8.0f, 4.0f, 1.0f, 3.0f, new Vector2(0.5f, 0.0f));
            Assert.Equal(1, agent1);
            Assert.Equal(20.0f, sim.GetAgentNeighborDist(agent1));
            Assert.Equal(5, sim.GetAgentMaxNeighbors(agent1));
            Assert.Equal(1.0f, sim.GetAgentRadius(agent1));
            Assert.Equal(3.0f, sim.GetAgentMaxSpeed(agent1));
            Assert.Equal(0.5f, sim.GetAgentVelocity(agent1).X);

            sim.SetAgentMaxSpeed(agent1, 4.0f);
            sim.SetAgentPosition(agent1, new Vector2(5.0f, 6.0f));
            Assert.Equal(4.0f, sim.GetAgentMaxSpeed(agent1));
            Assert.Equal(5.0f, sim.GetAgentPosition(agent1).X);
            Assert.Equal(6.0f, sim.GetAgentPosition(agent1).Y);
        }

        [Fact]
        public void SingleAgentFollowsPrefVelocity()
        {
            Simulator sim = Simulator.Instance;
            sim.TimeStep = 0.25f;
            sim.SetAgentDefaults(15.0f, 10, 5.0f, 5.0f, 1.0f, 2.0f, new Vector2(0.0f, 0.0f));
            int agent = sim.AddAgent(new Vector2(0.0f, 0.0f));
            sim.SetAgentPrefVelocity(agent, new Vector2(5.0f, 0.0f));

            for (int step = 0; step < 20; ++step)
            {
                sim.DoStep();
                Assert.Equal(2.0f, sim.GetAgentVelocity(agent).X, 4);
                Assert.True(RVOMath.Abs(sim.GetAgentVelocity(agent)) <= 2.0f + 1e-4f);
                Assert.Equal(0.0f, sim.GetAgentPosition(agent).Y, 4);
            }

            Assert.True(sim.GetAgentPosition(agent).X > 0.0f);
        }
    }
}
