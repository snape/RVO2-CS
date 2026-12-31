/*
 * EdgeCaseTests.cs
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
    public sealed class EdgeCaseTests
    {
        public EdgeCaseTests()
        {
            Simulator.Instance.Clear();
            Simulator.Instance.TimeStep = 0.25f;
        }

        [Fact]
        public void ZeroPrefVelocity()
        {
            Simulator sim = Simulator.Instance;
            sim.SetAgentDefaults(15.0f, 10, 5.0f, 5.0f, 1.0f, 2.0f, new Vector2(0.0f, 0.0f));
            int agent = sim.AddAgent(new Vector2(3.0f, 4.0f));
            sim.SetAgentPrefVelocity(agent, new Vector2(0.0f, 0.0f));

            for (int step = 0; step < 10; ++step)
            {
                sim.DoStep();
            }

            Assert.Equal(3.0f, sim.GetAgentPosition(agent).X);
            Assert.Equal(4.0f, sim.GetAgentPosition(agent).Y);
            Assert.Equal(0.0f, sim.GetAgentVelocity(agent).X);
            Assert.Equal(0.0f, sim.GetAgentVelocity(agent).Y);
        }

        [Fact]
        public void CoincidentStartPositions()
        {
            Simulator sim = Simulator.Instance;
            sim.SetAgentDefaults(15.0f, 10, 5.0f, 5.0f, 1.0f, 2.0f, new Vector2(0.0f, 0.0f));
            int agent0 = sim.AddAgent(new Vector2(0.0f, 0.0f));
            int agent1 = sim.AddAgent(new Vector2(0.0f, 0.0f));
            sim.SetAgentPrefVelocity(agent0, new Vector2(1.0f, 0.0f));
            sim.SetAgentPrefVelocity(agent1, new Vector2(-1.0f, 0.0f));

            for (int step = 0; step < 20; ++step)
            {
                sim.DoStep();
                Assert.True(float.IsFinite(sim.GetAgentPosition(agent0).X));
                Assert.True(float.IsFinite(sim.GetAgentPosition(agent0).Y));
                Assert.True(float.IsFinite(sim.GetAgentPosition(agent1).X));
                Assert.True(float.IsFinite(sim.GetAgentPosition(agent1).Y));
            }

            Assert.True(RVOMath.Abs(sim.GetAgentPosition(agent0) - sim.GetAgentPosition(agent1)) > 0.0f);
        }

        [Fact]
        public void ZeroNeighborsOrDistance()
        {
            Simulator sim = Simulator.Instance;
            sim.SetAgentDefaults(0.0f, 0, 5.0f, 5.0f, 1.0f, 2.0f, new Vector2(0.0f, 0.0f));
            int agent0 = sim.AddAgent(new Vector2(-1.0f, 0.0f));
            int agent1 = sim.AddAgent(new Vector2(1.0f, 0.0f));
            sim.SetAgentPrefVelocity(agent0, new Vector2(1.0f, 0.0f));
            sim.SetAgentPrefVelocity(agent1, new Vector2(-1.0f, 0.0f));

            sim.DoStep();
            Assert.Equal(0, sim.GetAgentNumAgentNeighbors(agent0));
            Assert.Equal(0, sim.GetAgentNumAgentNeighbors(agent1));
            Assert.True(float.IsFinite(sim.GetAgentPosition(agent0).X));
            Assert.True(float.IsFinite(sim.GetAgentPosition(agent1).X));
        }

        [Fact]
        public void ZeroNeighborDistOnly()
        {
            Simulator sim = Simulator.Instance;
            sim.SetAgentDefaults(0.0f, 10, 5.0f, 5.0f, 1.0f, 2.0f, new Vector2(0.0f, 0.0f));
            int agent0 = sim.AddAgent(new Vector2(-1.0f, 0.0f));
            sim.AddAgent(new Vector2(1.0f, 0.0f));

            sim.DoStep();
            Assert.Equal(0, sim.GetAgentNumAgentNeighbors(agent0));
        }

        [Fact]
        public void ZeroMaxNeighborsOnly()
        {
            Simulator sim = Simulator.Instance;
            sim.SetAgentDefaults(15.0f, 0, 5.0f, 5.0f, 1.0f, 2.0f, new Vector2(0.0f, 0.0f));
            int agent0 = sim.AddAgent(new Vector2(-1.0f, 0.0f));
            sim.AddAgent(new Vector2(1.0f, 0.0f));

            sim.DoStep();
            Assert.Equal(0, sim.GetAgentNumAgentNeighbors(agent0));
        }
    }
}
