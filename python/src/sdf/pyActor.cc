/*
 * Copyright (C) 2026 Open Source Robotics Foundation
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
 */

#include "pyActor.hh"

#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "sdf/Actor.hh"
#include "sdf/Joint.hh"
#include "sdf/Link.hh"
#include "sdf/Plugin.hh"

using namespace pybind11::literals;

namespace sdf
{
// Inline bracket to help doxygen filtering.
inline namespace SDF_VERSION_NAMESPACE {
namespace python
{
/////////////////////////////////////////////////
void defineAnimation(pybind11::object module)
{
  pybind11::class_<sdf::Animation>(module, "Animation")
    .def(pybind11::init<>())
    .def(pybind11::init<sdf::Animation>())
    .def("name", &sdf::Animation::Name,
         "Get the animation's name.")
    .def("set_name", &sdf::Animation::SetName,
         "Set the animation's name.")
    .def("filename", &sdf::Animation::Filename,
         "Get the animation's file name.")
    .def("set_filename", &sdf::Animation::SetFilename,
         "Set the animation's file name.")
    .def("file_path", &sdf::Animation::FilePath,
         "The path to the file where this element was loaded from.")
    .def("set_file_path", &sdf::Animation::SetFilePath,
         "Set the path to the file where this element was loaded from.")
    .def("scale", &sdf::Animation::Scale,
         "Get the scale of the animation skeleton.")
    .def("set_scale", &sdf::Animation::SetScale,
         "Set the scale of the animation skeleton.")
    .def("interpolate_x", &sdf::Animation::InterpolateX,
         "Get whether the animation is interpolated on X.")
    .def("set_interpolate_x", &sdf::Animation::SetInterpolateX,
         "Set whether the animation is interpolated on X.")
    .def("__copy__", [](const sdf::Animation &self) {
      return sdf::Animation(self);
    })
    .def("__deepcopy__", [](const sdf::Animation &self, pybind11::dict) {
      return sdf::Animation(self);
    }, "memo"_a);
}

/////////////////////////////////////////////////
void defineWaypoint(pybind11::object module)
{
  pybind11::class_<sdf::Waypoint>(module, "Waypoint")
    .def(pybind11::init<>())
    .def(pybind11::init<sdf::Waypoint>())
    .def("time", &sdf::Waypoint::Time,
         "Get the time in seconds when the pose should be reached.")
    .def("set_time", &sdf::Waypoint::SetTime,
         "Set the time in seconds when the pose should be reached.")
    .def("pose", &sdf::Waypoint::Pose,
         "Get the pose of the waypoint.")
    .def("set_pose", &sdf::Waypoint::SetPose,
         "Set the pose of the waypoint.")
    .def("__copy__", [](const sdf::Waypoint &self) {
      return sdf::Waypoint(self);
    })
    .def("__deepcopy__", [](const sdf::Waypoint &self, pybind11::dict) {
      return sdf::Waypoint(self);
    }, "memo"_a);
}

/////////////////////////////////////////////////
void defineTrajectory(pybind11::object module)
{
  pybind11::class_<sdf::Trajectory>(module, "Trajectory")
    .def(pybind11::init<>())
    .def(pybind11::init<sdf::Trajectory>())
    .def("id", &sdf::Trajectory::Id,
         "Get the trajectory's id.")
    .def("set_id", &sdf::Trajectory::SetId,
         "Set the trajectory's id.")
    .def("type", &sdf::Trajectory::Type,
         "Get the type of the trajectory.")
    .def("set_type", &sdf::Trajectory::SetType,
         "Set the type of the trajectory.")
    .def("tension", &sdf::Trajectory::Tension,
         "Get the tension of the trajectory spline.")
    .def("set_tension", &sdf::Trajectory::SetTension,
         "Set the tension of the trajectory spline.")
    .def("waypoint_count", &sdf::Trajectory::WaypointCount,
         "Get the number of waypoints.")
    .def("waypoint_by_index", &sdf::Trajectory::WaypointByIndex,
         pybind11::return_value_policy::copy,
         "Get a copy of the waypoint at an index, or None if the index is "
         "out of range.")
    .def("add_waypoint", &sdf::Trajectory::AddWaypoint,
         "Add a waypoint to the trajectory.")
    .def("__copy__", [](const sdf::Trajectory &self) {
      return sdf::Trajectory(self);
    })
    .def("__deepcopy__", [](const sdf::Trajectory &self, pybind11::dict) {
      return sdf::Trajectory(self);
    }, "memo"_a);
}

/////////////////////////////////////////////////
void defineActor(pybind11::object module)
{
  pybind11::class_<sdf::Actor>(module, "Actor")
    .def(pybind11::init<>())
    .def(pybind11::init<sdf::Actor>())
    .def("name", &sdf::Actor::Name,
         "Get the name of the actor.")
    .def("set_name", &sdf::Actor::SetName,
         "Set the name of the actor.")
    .def("raw_pose", &sdf::Actor::RawPose,
         "Get the pose of the actor. This is the pose of the actor "
         "as specified in SDF (<actor> <pose> ... </pose></actor>).")
    .def("set_raw_pose", &sdf::Actor::SetRawPose,
         "Set the pose of the actor.")
    .def("pose_relative_to", &sdf::Actor::PoseRelativeTo,
         "Get the name of the coordinate frame relative to which this "
         "actor's pose is expressed. An empty value indicates that the frame "
         "is relative to the world frame.")
    .def("set_pose_relative_to", &sdf::Actor::SetPoseRelativeTo,
         "Set the name of the coordinate frame relative to which this "
         "actor's pose is expressed.")
    .def("file_path", &sdf::Actor::FilePath,
         "The path to the file where this element was loaded from.")
    .def("set_file_path", &sdf::Actor::SetFilePath,
         "Set the path to the file where this element was loaded from.")
    .def("skin_filename", &sdf::Actor::SkinFilename,
         "Get the file name of the actor's skin.")
    .def("set_skin_filename", &sdf::Actor::SetSkinFilename,
         "Set the file name of the actor's skin.")
    .def("skin_scale", &sdf::Actor::SkinScale,
         "Get the skin scale.")
    .def("set_skin_scale", &sdf::Actor::SetSkinScale,
         "Set the skin scale.")
    .def("animation_count", &sdf::Actor::AnimationCount,
         "Get the number of animations.")
    .def("animation_by_index", &sdf::Actor::AnimationByIndex,
         pybind11::return_value_policy::copy,
         "Get a copy of the animation at an index, or None if the index is "
         "out of range.")
    .def("animation_name_exists", &sdf::Actor::AnimationNameExists,
         "Get whether an animation name exists.")
    .def("add_animation", &sdf::Actor::AddAnimation,
         "Add an animation to the actor.")
    .def("script_loop", &sdf::Actor::ScriptLoop,
         "Get whether the animation plays in loop.")
    .def("set_script_loop", &sdf::Actor::SetScriptLoop,
         "Set whether the animation plays in loop.")
    .def("script_delay_start", &sdf::Actor::ScriptDelayStart,
         "Get the time (in seconds) of delay to start.")
    .def("set_script_delay_start", &sdf::Actor::SetScriptDelayStart,
         "Set the time (in seconds) of delay to start.")
    .def("script_auto_start", &sdf::Actor::ScriptAutoStart,
         "Get whether the animation plays when simulation starts.")
    .def("set_script_auto_start", &sdf::Actor::SetScriptAutoStart,
         "Set whether the animation plays when simulation starts.")
    .def("trajectory_count", &sdf::Actor::TrajectoryCount,
         "Get the number of trajectories.")
    .def("trajectory_by_index", &sdf::Actor::TrajectoryByIndex,
         pybind11::return_value_policy::copy,
         "Get a copy of the trajectory at an index, or None if the index is "
         "out of range.")
    .def("trajectory_id_exists", &sdf::Actor::TrajectoryIdExists,
         "Get whether a trajectory id exists.")
    .def("add_trajectory", &sdf::Actor::AddTrajectory,
         "Add a trajectory to the actor.")
    .def("link_count", &sdf::Actor::LinkCount,
         "Get the number of links.")
    .def("link_by_index", &sdf::Actor::LinkByIndex,
         pybind11::return_value_policy::copy,
         "Get a copy of the link at an index, or None if the index is "
         "out of range.")
    .def("link_name_exists", &sdf::Actor::LinkNameExists,
         "Get whether a link name exists.")
    .def("add_link", &sdf::Actor::AddLink,
         "Add a link to the actor. Returns false if a link with the same "
         "name already exists.")
    .def("clear_links", &sdf::Actor::ClearLinks,
         "Remove all links.")
    .def("joint_count", &sdf::Actor::JointCount,
         "Get the number of joints.")
    .def("joint_by_index", &sdf::Actor::JointByIndex,
         pybind11::return_value_policy::copy,
         "Get a copy of the joint at an index, or None if the index is "
         "out of range.")
    .def("joint_name_exists", &sdf::Actor::JointNameExists,
         "Get whether a joint name exists.")
    .def("add_joint", &sdf::Actor::AddJoint,
         "Add a joint to the actor. Returns false if a joint with the same "
         "name already exists.")
    .def("clear_joints", &sdf::Actor::ClearJoints,
         "Remove all joints.")
    .def("plugins",
         pybind11::overload_cast<>(&sdf::Actor::Plugins, pybind11::const_),
         "Get the plugins attached to this object.")
    .def("clear_plugins", &sdf::Actor::ClearPlugins,
         "Remove all plugins.")
    .def("add_plugin", &sdf::Actor::AddPlugin,
         "Add a plugin to this object.")
    .def("__copy__", [](const sdf::Actor &self) {
      return sdf::Actor(self);
    })
    .def("__deepcopy__", [](const sdf::Actor &self, pybind11::dict) {
      return sdf::Actor(self);
    }, "memo"_a);
}
}  // namespace python
}  // namespace SDF_VERSION_NAMESPACE
}  // namespace sdf
