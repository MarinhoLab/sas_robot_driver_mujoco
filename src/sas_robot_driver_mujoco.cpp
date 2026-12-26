/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2026 Juan Jose Quiroz Omana

This file is part of sas_robot_driver_mujoco, a SAS robot driver for MuJoCo scenes, based on
cpp-interface-mujoco (https://github.com/juanjqo/cpp-interface-mujoco).
*/

#include <sas_robot_driver_mujoco/sas_robot_driver_mujoco.hpp>
#include <dqrobotics_extensions/interfaces/mujoco/DQ_MujocoInterface.h>
#include <dqrobotics_extensions/interfaces/mujoco/DQ_MujocoSceneBuilder.h>
#include <mujoco/mujoco.h>
#include <sas_common/sas_object_server.hpp>
#include <sas_common/sas_simulator_server.hpp>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <functional>
#include <memory>
#include <set>
#include <stdexcept>
#include <utility>

using DQ_robotics_extensions::DQ_MujocoInterface;

namespace sas
{

static constexpr double MAX_TRAIL_LENGTH = 1000.0;  // meters

// The notice that the SAS classes print in the terminal (sas::Object), for the Messages panel of the GUI
static const std::string SAS_NOTICE = "SAS (c) Murilo M. Marinho (murilomarinho.info) 2016-2026 LGPLv3";

/**
 * @brief The material of cpp-interface-mujoco with the name used in the parameters.
 * @throws std::invalid_argument If there is none
 */
static DQ_robotics_extensions::DQ_MujocoSceneBuilder::MATERIAL _material(const std::string& name)
{
    using MATERIAL = DQ_robotics_extensions::DQ_MujocoSceneBuilder::MATERIAL;
    static const std::vector<std::pair<std::string, MATERIAL>> materials = {
        {"polished_metal", MATERIAL::POLISHED_METAL}, {"brushed_metal", MATERIAL::BRUSHED_METAL},
        {"metallic_paint", MATERIAL::METALLIC_PAINT}, {"glossy_plastic", MATERIAL::GLOSSY_PLASTIC},
        {"matte_plastic", MATERIAL::MATTE_PLASTIC},   {"rubber", MATERIAL::RUBBER},
        {"crystal", MATERIAL::CRYSTAL}};
    std::string names;
    for (const auto& [material_name, material] : materials)
    {
        if (material_name == name)
            return material;
        names += (names.empty() ? "\"" : ", \"") + material_name + "\"";
    }
    throw std::invalid_argument("RobotDriverMujoco::The robot_material \"" + name + "\" is not one of " + names + ".");
}

/**
 * @brief The names of the bodies of a robot that have geometries: those of its kinematic tree, from its base.
 * @param model_path The MJCF file of the scene
 * @param joint_name A joint of the robot
 */
static std::vector<std::string> _robot_bodies(const std::string& model_path, const std::string& joint_name)
{
    char error[1000] = "";
    const std::unique_ptr<mjSpec, void(*)(mjSpec*)> spec(mj_parseXML(model_path.c_str(), nullptr, error, sizeof(error)),
                                                         mj_deleteSpec);
    if (!spec)
        throw std::runtime_error("RobotDriverMujoco::Error reading \"" + model_path + "\": " + error);
    mjsElement* joint = mjs_findElement(spec.get(), mjOBJ_JOINT, joint_name.c_str());
    if (!joint)
        throw std::runtime_error("RobotDriverMujoco::There is no joint \"" + joint_name + "\" in the scene.");

    mjsBody* world = mjs_findBody(spec.get(), "world");
    mjsBody* base = mjs_getParent(joint);
    for (mjsBody* parent = mjs_getParent(base->element); parent && parent != world; parent = mjs_getParent(base->element))
        base = parent;

    std::vector<std::string> names;
    const std::function<void(mjsBody*)> add = [&names, &add](mjsBody* body)
    {
        const std::string name = mjs_getString(mjs_getName(body->element));
        if (!name.empty() && mjs_firstChild(body, mjOBJ_GEOM, 0))  // a body without a name cannot be changed
            names.push_back(name);
        for (mjsElement* child = mjs_firstChild(body, mjOBJ_BODY, 0); child; child = mjs_nextChild(body, child, 0))
            add(mjs_asBody(child));
    };
    add(base);
    return names;
}

/**
 * @brief RobotDriverMujoco::RobotDriverMujoco
 * @param node The node of the topics of the reference frames (that of RobotDriverROS, which spins it).
 * @param configuration The scene, the joints of the robot, their limits, the window, and the reference
 *        frames.
 * @param shutdown_signaler Signals the shutdown (e.g., on SIGINT); the driver also signals it when the
 *        window of the scene is closed.
 */
RobotDriverMujoco::RobotDriverMujoco(const std::shared_ptr<rclcpp::Node>& node,
                                     const RobotDriverMujocoConfiguration& configuration,
                                     const std::shared_ptr<ShutdownSignaler>& shutdown_signaler)
    : RobotDriver(shutdown_signaler), configuration_(configuration)
{
    if (configuration_.model_path.empty())
        throw std::invalid_argument("RobotDriverMujoco::The model_path is empty.");
    if (configuration_.robot_joint_names.empty())
        throw std::invalid_argument("RobotDriverMujoco::The robot_joint_names are empty.");
    const auto& [q_min, q_max] = configuration_.joint_limits;
    const auto n = static_cast<Eigen::Index>(configuration_.robot_joint_names.size());
    if (q_min.size() != n || q_max.size() != n)
        throw std::invalid_argument("RobotDriverMujoco::The joint limits must have one value per joint ("
                                    + std::to_string(n) + ").");
    set_joint_limits(configuration_.joint_limits);
    if (configuration_.window_width <= 0 || configuration_.window_height <= 0)
        throw std::invalid_argument("RobotDriverMujoco::The window size must be positive.");
    if (configuration_.reference_frames_publish_period < 0)
        throw std::invalid_argument("RobotDriverMujoco::The reference_frames_publish_period cannot be negative.");

    if (configuration_.renderer != "classic" && configuration_.renderer != "filament")
        throw std::invalid_argument("RobotDriverMujoco::The renderer must be \"classic\" or \"filament\", not \""
                                    + configuration_.renderer + "\".");

    if (!configuration_.robot_material.empty())
        _material(configuration_.robot_material);  // throws if it does not exist
    const Eigen::VectorXd& color = configuration_.robot_color;
    if (color.size() != 0 && (color.size() != 4 || color.minCoeff() < 0 || color.maxCoeff() > 1))
        throw std::invalid_argument("RobotDriverMujoco::The robot_color must be [red, green, blue, opacity], from 0.0 to 1.0.");

    // A sas::ObjectServer for each reference frame: <node name>/<frame>/get/pose and .../set/pose
    std::set<std::string> names;
    for (const auto& frame : configuration_.reference_frames)
    {
        if (frame.name.empty() || !names.insert(frame.name).second)
            throw std::invalid_argument("RobotDriverMujoco::The reference frames need distinct, non-empty names.");
        if (frame.trail && !(frame.trail_length > 0 && frame.trail_length <= MAX_TRAIL_LENGTH))
            throw std::invalid_argument("RobotDriverMujoco::The trail_length of \"" + frame.name + "\" must be positive, "
                                        "and " + std::to_string(static_cast<int>(MAX_TRAIL_LENGTH)) + " m at most.");
        reference_frame_servers_.push_back(
            std::make_unique<ObjectServer>(node, std::string(node->get_name()) + "/" + frame.name));
        last_target_poses_.push_back(DQ_robotics::DQ(0));
    }

    // A sas::SimulatorServer: <node name>/start_simulation and .../stop_simulation pause and resume the
    // simulation, without resetting it (initialize() resets it)
    simulator_server_ = std::make_unique<SimulatorServer>(node, std::string(node->get_name()));
    simulator_server_->set_start_simulation_callback([this]()
    {
        if (!mi_)
            return;
        mi_->start_simulation();
        mi_->log_message("Simulation resumed by a simulator client");
    });
    simulator_server_->set_stop_simulation_callback([this]()
    {
        if (!mi_)
            return;
        mi_->stop_simulation();
        mi_->log_message("Simulation paused by a simulator client");
    });

    // Run by RobotDriverROS at each iteration of its control loop
    set_control_loop_callback([this]()
    {
        if (!mi_)
            return;
        // Closing the window stops the driver, as a SIGINT does
        if (mi_->should_close_window())
            shutdown_signaler_->shutdown();
        _update_reference_frames();
    });
}

RobotDriverMujoco::~RobotDriverMujoco() = default;

/**
 * @brief The name of the handle of a draggable reference frame.
 */
static std::string _handle_name(const std::string& framename)
{
    return framename + "_handle";
}

/**
 * @brief The name of the trail of a reference frame.
 */
static std::string _trail_name(const std::string& framename)
{
    return framename + "_trail";
}

/**
 * @brief RobotDriverMujoco::_update_reference_frames moves each reference frame to a new pose
 *        received on its set/pose topic (if any), makes the draggable frames follow their handles, and
 *        publishes the poses of the frames on their get/pose topics, every reference_frames_publish_period.
 */
void RobotDriverMujoco::_update_reference_frames()
{
    for (std::size_t i = 0; i < reference_frame_servers_.size(); i++)
    {
        const auto& frame = configuration_.reference_frames[i];
        // Only a new pose moves the frame (and its handle), so that a draggable frame stays where it was dragged
        if (reference_frame_servers_[i]->is_enabled())  // a (unit) pose was received
        {
            const DQ_robotics::DQ target_pose = reference_frame_servers_[i]->get_target_pose();
            if (target_pose != last_target_poses_[i])
            {
                // The trail starts at the first pose received, without a line from the initial one
                if (frame.trail && last_target_poses_[i] == DQ_robotics::DQ(0))
                    mi_->clear_trajectory(_trail_name(frame.name));
                last_target_poses_[i] = target_pose;
                mi_->set_reference_frame_pose(frame.name, target_pose);
                if (frame.draggable)
                    mi_->set_body_pose(_handle_name(frame.name), target_pose);
            }
        }
        // A draggable frame follows its handle, which may have been dragged in the GUI
        if (frame.draggable)
            mi_->set_reference_frame_pose(frame.name, mi_->get_body_pose(_handle_name(frame.name)));
    }

    const auto now = std::chrono::steady_clock::now();
    if (reference_frame_servers_.empty() || now < next_reference_frames_publish_time_)
        return;
    for (std::size_t i = 0; i < reference_frame_servers_.size(); i++)
        reference_frame_servers_[i]->send_pose(mi_->get_reference_frame_pose(configuration_.reference_frames[i].name));
    // From the previous time, so that the period is exact on average (the loop has its own period);
    // after a delay of more than a period, from now
    const auto period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(configuration_.reference_frames_publish_period));
    next_reference_frames_publish_time_ += period;
    if (next_reference_frames_publish_time_ < now)
        next_reference_frames_publish_time_ = now + period;
}

void RobotDriverMujoco::_check_size(const Eigen::VectorXd& v, const std::string& function_name) const
{
    if (v.size() != static_cast<Eigen::Index>(configuration_.robot_joint_names.size()))
        throw std::invalid_argument("RobotDriverMujoco::" + function_name + "::Expected "
                                    + std::to_string(configuration_.robot_joint_names.size())
                                    + " values, got " + std::to_string(v.size()) + ".");
}

/**
 * @brief RobotDriverMujoco::connect loads the scene (and opens its window, unless headless, with the
 *        GUI if gui, drawn by the renderer), sets the material and the color of the robot, and adds the assets, and
 *        the reference frames, at their initial poses, and their trails. The Messages panel of the GUI has the states of
 *        the driver and, after initialize(), the notice of SAS.
 * @throws std::runtime_error If gui is set and cpp-interface-mujoco was built without the GUI
 */
void RobotDriverMujoco::connect()
{
    mi_ = std::make_unique<DQ_MujocoInterface>(configuration_.headless ? DQ_MujocoInterface::DISPLAY::HEADLESS
                                                                       : DQ_MujocoInterface::DISPLAY::WINDOW,
                                               "", configuration_.window_width, configuration_.window_height);
    // Only the end of the path, to fit in a line of the panel (e.g., "unitree_z1/scene.xml")
    const std::filesystem::path model(configuration_.model_path);
    mi_->log_message("Connecting: loading " + (model.parent_path().filename()/model.filename()).string());
    mi_->set_gui_enabled(configuration_.gui);  // the interface shows it by default
    // Before the model, so that the window opens with them
    mi_->set_shadows_enabled(configuration_.shadows);
    mi_->set_reflections_enabled(configuration_.reflections);
    if (configuration_.renderer == "filament" && !configuration_.headless)
    {
        if (DQ_MujocoInterface::is_renderer_available(DQ_MujocoInterface::RENDERER::FILAMENT))
            mi_->set_view_mode(DQ_MujocoInterface::VIEW_MODE::REALISTIC);
        else
            mi_->log_message("Filament is not available here (on Linux it needs Vulkan): using the classic renderer",
                             DQ_MujocoInterface::MESSAGE::WARNING);
    }
    mi_->load_model(configuration_.model_path);
    mi_->get_joint_positions(configuration_.robot_joint_names);  // throws if a joint is not in the scene
    // The handles of the draggable frames: kinematic bodies that do not collide, so they never push the robot. They
    // start at the initial pose of their frame (also after a reset), and are a bit thicker than the axes, to be easy to
    // click.
    const auto& frames = configuration_.reference_frames;
    const auto& assets = configuration_.assets;
    const std::string& material = configuration_.robot_material;
    const Eigen::VectorXd& color = configuration_.robot_color;
    std::vector<std::string> robot_bodies;  // those to change
    if (!material.empty() || color.size() != 0)
        robot_bodies = _robot_bodies(configuration_.model_path, configuration_.robot_joint_names.front());
    if (!robot_bodies.empty() || !assets.empty()
        || std::any_of(frames.begin(), frames.end(), [](const auto& frame) { return frame.draggable; }))
        mi_->edit_scene([&](DQ_robotics_extensions::DQ_MujocoSceneBuilder& scene) {
            for (const auto& body : robot_bodies)
            {
                if (!material.empty())
                    scene.set_material(body, _material(material));
                if (color.size() != 0)
                    scene.set_color(body, color);
            }
            for (const auto& asset : assets)
                scene.add_asset(asset.name, asset.asset, asset.pose);
            for (const auto& frame : frames)
            {
                if (!frame.draggable)
                    continue;
                scene.add_sphere(_handle_name(frame.name), frame.initial_pose, 3.0*frame.axis_width,
                                 DQ_robotics_extensions::DQ_MujocoSceneBuilder::BODY::KINEMATIC,
                                 Eigen::Vector4d(1.0, 0.6, 0.0, 0.35));
                scene.set_collisions(_handle_name(frame.name), false);
            }
        });
    for (const auto& frame : configuration_.reference_frames)
    {
        mi_->add_reference_frame(frame.name, frame.axis_length, frame.axis_width, frame.opacity, frame.show_label);
        mi_->set_reference_frame_pose(frame.name, frame.initial_pose);
        if (frame.trail)
        {
            // A point every 2 mm, or more in the long trails, as those added in the GUI
            const double min_distance = std::max(0.002, frame.trail_length/2000.0);
            const int max_points = std::max(2, static_cast<int>(std::lround(frame.trail_length/min_distance)) + 1);
            mi_->add_trail_trajectory(_trail_name(frame.name), frame.name,
                                      DQ_MujocoInterface::TRAIL_SOURCE::REFERENCE_FRAME,
                                      max_points, min_distance, frame.trail_color, frame.trail_width);
        }
    }
    mi_->log_message("Connected: robot with " + std::to_string(configuration_.robot_joint_names.size()) + " joints");
}

/**
 * @brief RobotDriverMujoco::disconnect closes the scene.
 */
void RobotDriverMujoco::disconnect()
{
    mi_.reset();
}

/**
 * @brief RobotDriverMujoco::initialize resets the scene (to the home keyframe, if any) and starts the
 *        simulation, in real time.
 */
void RobotDriverMujoco::initialize()
{
    if (!mi_)
        throw std::runtime_error("RobotDriverMujoco::initialize::Call connect() first.");
    if (configuration_.home_keyframe.empty())
        mi_->reset_simulation();
    else
        mi_->reset_simulation(configuration_.home_keyframe);
    mi_->start_simulation();
    mi_->log_message("Initialized: running from " + (configuration_.home_keyframe.empty()
                                                         ? "the initial state"
                                                         : "keyframe \"" + configuration_.home_keyframe + "\""));
    mi_->log_message(SAS_NOTICE);  // the last one, so that it is seen when the driver starts, also in a small window
}

/**
 * @brief RobotDriverMujoco::deinitialize stops the simulation.
 */
void RobotDriverMujoco::deinitialize()
{
    if (!mi_)
        return;
    mi_->stop_simulation();
    mi_->log_message("Deinitialized: the simulation is stopped");
}

Eigen::VectorXd RobotDriverMujoco::get_joint_positions()
{
    return mi_->get_joint_positions(configuration_.robot_joint_names);
}

void RobotDriverMujoco::set_target_joint_positions(const Eigen::VectorXd& desired_joint_positions_rad)
{
    _check_size(desired_joint_positions_rad, "set_target_joint_positions");
    mi_->set_joint_target_positions(configuration_.robot_joint_names, desired_joint_positions_rad);
}

Eigen::VectorXd RobotDriverMujoco::get_joint_velocities()
{
    return mi_->get_joint_velocities(configuration_.robot_joint_names);
}

void RobotDriverMujoco::set_target_joint_velocities(const Eigen::VectorXd& desired_joint_velocities)
{
    _check_size(desired_joint_velocities, "set_target_joint_velocities");
    mi_->set_joint_target_velocities(configuration_.robot_joint_names, desired_joint_velocities);
}

Eigen::VectorXd RobotDriverMujoco::get_joint_torques()
{
    return mi_->get_joint_forces(configuration_.robot_joint_names);
}

void RobotDriverMujoco::set_target_joint_torques(const Eigen::VectorXd& desired_joint_torques)
{
    _check_size(desired_joint_torques, "set_target_joint_torques");
    mi_->set_joint_target_forces(configuration_.robot_joint_names, desired_joint_torques);
}

}
