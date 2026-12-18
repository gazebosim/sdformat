# Copyright (C) 2026 Open Source Robotics Foundation

# Licensed under the Apache License, version 2.0 (the "License")
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at

#       http://www.apache.org/licenses/LICENSE-2.0

# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import copy
from gz.math import Pose3d
from sdformat import (Actor, Animation, Joint, Link, Plugin, Root,
                      Trajectory, Waypoint)
import unittest


class ActorTEST(unittest.TestCase):

    def test_default_construction(self):
        actor = Actor()
        self.assertEqual("__default__", actor.name())
        self.assertEqual(Pose3d.ZERO, actor.raw_pose())
        self.assertEqual("", actor.pose_relative_to())
        self.assertEqual("__default__", actor.skin_filename())
        self.assertAlmostEqual(1.0, actor.skin_scale())
        self.assertEqual("", actor.file_path())

        self.assertEqual(0, actor.animation_count())
        self.assertEqual(None, actor.animation_by_index(0))
        self.assertEqual(None, actor.animation_by_index(1))
        self.assertFalse(actor.animation_name_exists(""))
        self.assertFalse(actor.animation_name_exists("default"))

        self.assertTrue(actor.script_loop())
        self.assertAlmostEqual(0.0, actor.script_delay_start())
        self.assertTrue(actor.script_auto_start())

        self.assertEqual(0, actor.trajectory_count())
        self.assertEqual(None, actor.trajectory_by_index(0))
        self.assertEqual(None, actor.trajectory_by_index(1))
        self.assertFalse(actor.trajectory_id_exists(0))
        self.assertFalse(actor.trajectory_id_exists(1))

        self.assertEqual(0, actor.link_count())
        self.assertEqual(None, actor.link_by_index(0))
        self.assertFalse(actor.link_name_exists(""))

        self.assertEqual(0, actor.joint_count())
        self.assertEqual(None, actor.joint_by_index(0))
        self.assertFalse(actor.joint_name_exists(""))

        self.assertEqual(0, len(actor.plugins()))

    def test_set(self):
        actor = Actor()
        actor.set_name("actor1")
        self.assertEqual("actor1", actor.name())
        actor.set_raw_pose(Pose3d(1, 2, 3, 0, 0, 0))
        self.assertEqual(Pose3d(1, 2, 3, 0, 0, 0), actor.raw_pose())
        actor.set_pose_relative_to("frame1")
        self.assertEqual("frame1", actor.pose_relative_to())
        actor.set_file_path("/tmp/actor.sdf")
        self.assertEqual("/tmp/actor.sdf", actor.file_path())
        actor.set_skin_filename("walk.dae")
        self.assertEqual("walk.dae", actor.skin_filename())
        actor.set_skin_scale(2.5)
        self.assertAlmostEqual(2.5, actor.skin_scale())
        actor.set_script_loop(False)
        self.assertFalse(actor.script_loop())
        actor.set_script_delay_start(1.5)
        self.assertAlmostEqual(1.5, actor.script_delay_start())
        actor.set_script_auto_start(False)
        self.assertFalse(actor.script_auto_start())

    def test_copy_construction(self):
        actor = Actor()
        actor.set_name("actor1")
        anim = Animation()
        anim.set_name("walking")
        actor.add_animation(anim)

        actor2 = Actor(actor)
        self.assertEqual("actor1", actor2.name())
        self.assertEqual(1, actor2.animation_count())

        actor3 = copy.deepcopy(actor)
        actor.set_name("actor2")
        self.assertEqual("actor1", actor3.name())
        self.assertEqual(1, actor3.animation_count())

    def test_add(self):
        actor = Actor()

        # Animation
        anim1 = Animation()
        anim1.set_name("animation1")
        anim1.set_filename("animation_filename1")
        actor.add_animation(anim1)
        self.assertEqual(1, actor.animation_count())
        self.assertEqual("animation1", actor.animation_by_index(0).name())
        self.assertEqual("animation_filename1",
                         actor.animation_by_index(0).filename())
        self.assertTrue(actor.animation_name_exists("animation1"))

        anim2 = Animation()
        anim2.set_name("animation2")
        anim2.set_filename("animation_filename2")
        actor.add_animation(anim2)
        self.assertEqual(2, actor.animation_count())
        self.assertEqual("animation2", actor.animation_by_index(1).name())

        # Waypoint
        traj1 = Trajectory()
        self.assertEqual(0, traj1.waypoint_count())

        way1 = Waypoint()
        way1.set_time(0.123)
        traj1.add_waypoint(way1)
        self.assertEqual(1, traj1.waypoint_count())
        self.assertAlmostEqual(0.123, traj1.waypoint_by_index(0).time())

        way2 = Waypoint()
        way2.set_time(0.456)
        traj1.add_waypoint(way2)
        self.assertEqual(2, traj1.waypoint_count())
        self.assertAlmostEqual(0.456, traj1.waypoint_by_index(1).time())

        # Trajectory
        traj1.set_id(123)
        traj1.set_type("trajectory1")
        actor.add_trajectory(traj1)
        self.assertEqual(1, actor.trajectory_count())
        self.assertEqual(123, actor.trajectory_by_index(0).id())
        self.assertEqual("trajectory1", actor.trajectory_by_index(0).type())
        self.assertTrue(actor.trajectory_id_exists(123))

        traj2 = Trajectory()
        traj2.set_id(456)
        traj2.set_type("trajectory2")
        actor.add_trajectory(traj2)
        self.assertEqual(2, actor.trajectory_count())
        self.assertEqual(456, actor.trajectory_by_index(1).id())
        self.assertEqual("trajectory2", actor.trajectory_by_index(1).type())

    def test_links_joints_plugins(self):
        actor = Actor()

        link = Link()
        link.set_name("link1")
        self.assertTrue(actor.add_link(link))
        self.assertFalse(actor.add_link(link))
        self.assertEqual(1, actor.link_count())
        self.assertEqual("link1", actor.link_by_index(0).name())
        self.assertTrue(actor.link_name_exists("link1"))
        actor.clear_links()
        self.assertEqual(0, actor.link_count())

        joint = Joint()
        joint.set_name("joint1")
        self.assertTrue(actor.add_joint(joint))
        self.assertFalse(actor.add_joint(joint))
        self.assertEqual(1, actor.joint_count())
        self.assertEqual("joint1", actor.joint_by_index(0).name())
        self.assertTrue(actor.joint_name_exists("joint1"))
        actor.clear_joints()
        self.assertEqual(0, actor.joint_count())

        plugin = Plugin()
        plugin.set_name("name1")
        plugin.set_filename("filename1")
        actor.add_plugin(plugin)
        self.assertEqual(1, len(actor.plugins()))
        self.assertEqual("name1", actor.plugins()[0].name())
        actor.clear_plugins()
        self.assertEqual(0, len(actor.plugins()))

    def test_getters_return_copies(self):
        actor = Actor()
        anim = Animation()
        anim.set_name("animation0")
        actor.add_animation(anim)
        link = Link()
        link.set_name("link0")
        actor.add_link(link)

        first_anim = actor.animation_by_index(0)
        first_link = actor.link_by_index(0)

        # Adding more elements may reallocate the vectors that hold them.
        # The objects returned earlier are copies, so they stay valid.
        for i in range(1, 50):
            anim.set_name("animation" + str(i))
            actor.add_animation(anim)
        actor.clear_links()
        self.assertEqual("animation0", first_anim.name())
        self.assertEqual("link0", first_link.name())

        # Changing a returned copy does not change the actor.
        first_anim.set_name("changed")
        self.assertEqual("animation0", actor.animation_by_index(0).name())

    def test_load_from_world(self):
        sdf = """<?xml version="1.0"?>
                 <sdf version="1.9">
                   <world name="default">
                     <actor name="walker">
                       <skin><filename>walk.dae</filename></skin>
                       <animation name="walking">
                         <filename>walk.dae</filename>
                       </animation>
                       <script>
                         <trajectory id="0" type="walking">
                           <waypoint>
                             <time>0</time>
                             <pose>0 0 0 0 0 0</pose>
                           </waypoint>
                           <waypoint>
                             <time>2</time>
                             <pose>1 0 0 0 0 0</pose>
                           </waypoint>
                         </trajectory>
                       </script>
                     </actor>
                   </world>
                 </sdf>"""
        root = Root()
        root.load_sdf_string(sdf)
        world = root.world_by_index(0)
        self.assertEqual(1, world.actor_count())

        actor = world.actor_by_index(0)
        self.assertNotEqual(None, actor)
        self.assertEqual("walker", actor.name())
        self.assertEqual("walker", world.actor_by_name("walker").name())
        self.assertEqual("walk.dae", actor.skin_filename())

        self.assertEqual(1, actor.animation_count())
        self.assertEqual("walking", actor.animation_by_index(0).name())

        self.assertEqual(1, actor.trajectory_count())
        traj = actor.trajectory_by_index(0)
        self.assertEqual(0, traj.id())
        self.assertEqual("walking", traj.type())
        self.assertEqual(2, traj.waypoint_count())
        self.assertAlmostEqual(2.0, traj.waypoint_by_index(1).time())
        self.assertEqual(Pose3d(1, 0, 0, 0, 0, 0),
                         traj.waypoint_by_index(1).pose())


class AnimationTEST(unittest.TestCase):

    def test_default_construction(self):
        anim = Animation()
        self.assertEqual("__default__", anim.name())
        self.assertEqual("", anim.file_path())
        self.assertEqual("__default__", anim.filename())
        self.assertAlmostEqual(1.0, anim.scale())
        self.assertFalse(anim.interpolate_x())

    def test_set(self):
        anim = Animation()
        anim.set_name("run")
        self.assertEqual("run", anim.name())
        anim.set_filename("run.dae")
        self.assertEqual("run.dae", anim.filename())
        anim.set_file_path("/tmp/actor.sdf")
        self.assertEqual("/tmp/actor.sdf", anim.file_path())
        anim.set_scale(0.5)
        self.assertAlmostEqual(0.5, anim.scale())
        anim.set_interpolate_x(True)
        self.assertTrue(anim.interpolate_x())

        anim2 = copy.deepcopy(anim)
        anim.set_name("walk")
        self.assertEqual("run", anim2.name())


class WaypointTEST(unittest.TestCase):

    def test_default_construction(self):
        way = Waypoint()
        self.assertAlmostEqual(0.0, way.time())
        self.assertEqual(Pose3d.ZERO, way.pose())

    def test_set(self):
        way = Waypoint()
        way.set_time(1.5)
        self.assertAlmostEqual(1.5, way.time())
        way.set_pose(Pose3d(1, 2, 3, 0, 0, 0))
        self.assertEqual(Pose3d(1, 2, 3, 0, 0, 0), way.pose())

        way2 = copy.deepcopy(way)
        way.set_time(2.5)
        self.assertAlmostEqual(1.5, way2.time())


class TrajectoryTEST(unittest.TestCase):

    def test_default_construction(self):
        traj = Trajectory()
        self.assertEqual(0, traj.id())
        self.assertEqual("__default__", traj.type())
        self.assertAlmostEqual(0.0, traj.tension())
        self.assertEqual(0, traj.waypoint_count())
        self.assertEqual(None, traj.waypoint_by_index(0))

    def test_set(self):
        traj = Trajectory()
        traj.set_id(7)
        self.assertEqual(7, traj.id())
        traj.set_type("walking")
        self.assertEqual("walking", traj.type())
        traj.set_tension(0.3)
        self.assertAlmostEqual(0.3, traj.tension())

        traj2 = copy.deepcopy(traj)
        traj.set_id(8)
        self.assertEqual(7, traj2.id())


if __name__ == '__main__':
    unittest.main()
