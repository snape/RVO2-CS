/*
 * Circle.cs
 * RVO2 Library C#
 *
 * SPDX-FileCopyrightText: 2008 University of North Carolina at Chapel Hill
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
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
 * <http://gamma.cs.unc.edu/RVO2/>
 */

/*
 * Example file showing a demo with 250 agents initially positioned evenly
 * distributed on a circle attempting to move to the antipodal position on the
 * circle.
 */

#define RVOCS_OUTPUT_TIME_AND_POSITIONS

using System;
using System.Collections.Generic;

namespace RVO
{
    sealed class Circle
    {
        /* Store the goals of the agents. */
        readonly List<Vector2> goals;

        Circle()
        {
            goals = new List<Vector2>();
        }

        void setupScenario()
        {
            /* Specify the global time step of the simulation. */
            Simulator.Instance.TimeStep = 0.25f;

            /*
             * Specify the default parameters for agents that are subsequently
             * added.
             */
            Simulator.Instance.SetAgentDefaults(15.0f, 10, 10.0f, 10.0f, 1.5f, 2.0f, new Vector2(0.0f, 0.0f));

            /*
             * Add agents, specifying their start position, and store their
             * goals on the opposite side of the environment.
             */
            for (int i = 0; i < 250; ++i)
            {
                Simulator.Instance.AddAgent(200.0f *
                    new Vector2((float)Math.Cos(i * 2.0f * Math.PI / 250.0f),
                        (float)Math.Sin(i * 2.0f * Math.PI / 250.0f)));
                goals.Add(-Simulator.Instance.GetAgentPosition(i));
            }
        }

#if RVOCS_OUTPUT_TIME_AND_POSITIONS
        static void updateVisualization()
        {
            /* Output the current global time. */
            Console.Write(Simulator.Instance.GlobalTime);

            /* Output the current position of all the agents. */
            for (int i = 0; i < Simulator.Instance.NumAgents; ++i)
            {
                Console.Write(" {0}", Simulator.Instance.GetAgentPosition(i));
            }

            Console.WriteLine();
        }
#endif

        void setPreferredVelocities()
        {
            /*
             * Set the preferred velocity to be a vector of unit magnitude
             * (speed) in the direction of the goal.
             */
            for (int i = 0; i < Simulator.Instance.NumAgents; ++i)
            {
                Vector2 goalVector = goals[i] - Simulator.Instance.GetAgentPosition(i);

                if (RVOMath.AbsSq(goalVector) > 1.0f)
                {
                    goalVector = RVOMath.Normalize(goalVector);
                }

                Simulator.Instance.SetAgentPrefVelocity(i, goalVector);
            }
        }

        bool reachedGoal()
        {
            /* Check if all agents have reached their goals. */
            for (int i = 0; i < Simulator.Instance.NumAgents; ++i)
            {
                if (RVOMath.AbsSq(Simulator.Instance.GetAgentPosition(i) - goals[i]) > Simulator.Instance.GetAgentRadius(i) * Simulator.Instance.GetAgentRadius(i))
                {
                    return false;
                }
            }

            return true;
        }

        public static void Main(string[] args)
        {
            Circle circle = new();

            /* Set up the scenario. */
            circle.setupScenario();

            /* Perform (and manipulate) the simulation. */
            do
            {
#if RVOCS_OUTPUT_TIME_AND_POSITIONS
                updateVisualization();
#endif
                circle.setPreferredVelocities();
                Simulator.Instance.DoStep();
            }
            while (!circle.reachedGoal());
        }
    }
}
