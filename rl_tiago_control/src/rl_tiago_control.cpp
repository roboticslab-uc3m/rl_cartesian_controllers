#include "rl_tiago_control/rl_tiago_control.hpp"

#include <algorithm> // std::copy
#include <string>

#include "controller_interface/helpers.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

#include <kdl_parser/kdl_parser.hpp>
#include <kdl/frames.hpp>
#include <kdl/chain.hpp>
#include <kdl/chainiksolvervel_pinv.hpp>

#include <urdf/model.h>

#if defined(__has_include) && __has_include(<controller_interface/version.h>)
  #include <controller_interface/version.h>
#endif

#if defined(__has_include) && __has_include(<hardware_interface/version.h>)
  #include <hardware_interface/version.h>
#endif

using namespace roboticslab;

constexpr auto UPDATE_LOG_THROTTLE = 1000.0; // [ms]

controller_interface::CallbackReturn TiagoController::on_init()
{
  try
  {
    // Create the parameter listener and get the parameters
    param_listener = std::make_shared<rl_tiago_controller::ParamListener>(get_node());
    params = param_listener->get_params();
  }
  catch (const std::exception & e)
  {
    RCLCPP_ERROR(get_node()->get_logger(), "Exception thrown during init stage with message: %s \n", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }

#if defined(CONTROLLER_INTERFACE_VERSION_GTE) && CONTROLLER_INTERFACE_VERSION_GTE(4, 0, 0)
  const std::string robot_desc_string = get_robot_description();
#else
  if (!get_node()->has_parameter("robot_description"))
  {
    get_node()->declare_parameter("robot_description", std::string(""));
  }

  const std::string robot_desc_string = get_node()->get_parameter("robot_description").as_string();
#endif

  if (robot_desc_string.empty())
  {
    RCLCPP_ERROR(get_node()->get_logger(), "The 'robot_description' parameter is empty");
    return controller_interface::CallbackReturn::ERROR;
  }

  KDL::Tree tree;

  if (!kdl_parser::treeFromString(robot_desc_string, tree))
  {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to construct KDL tree");
    return controller_interface::CallbackReturn::ERROR;
  }

  KDL::Chain chain;

  if (!tree.getChain(params.start_link, params.end_link, chain))
  {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to get chain from KDL tree");
    return controller_interface::CallbackReturn::ERROR;
  }

  RCLCPP_INFO_STREAM(get_node()->get_logger(), "Got chain with " << chain.getNrOfJoints() << " joints and " << chain.getNrOfSegments() << " segments");

  q.resize(chain.getNrOfJoints());

  ik_solver_vel = std::make_unique<KDL::ChainIkSolverVel_pinv>(chain, params.ik_solver_vel_eps, params.ik_solver_vel_max_iter);

  urdf::Model model;

  if (!model.initString(robot_desc_string))
  {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to parse robot description");
    return controller_interface::CallbackReturn::ERROR;
  }

  for (const auto & joint_name : params.arm_joint_names)
  {
    auto joint = model.getJoint(joint_name);
    arm_joint_limits.emplace_back(joint->limits->lower, joint->limits->upper);
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn TiagoController::on_configure(const rclcpp_lifecycle::State & previous_state)
{
  // update the dynamic map parameters
  param_listener->refresh_dynamic_parameters();

  // get parameters from the listener in case they were updated
  params = param_listener->get_params();

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration TiagoController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration conf;
  conf.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  conf.names.reserve(params.arm_joint_names.size() + params.gripper_joint_names.size());

  for (const auto & joint_name : params.arm_joint_names)
  {
    conf.names.push_back(joint_name + "/" + hardware_interface::HW_IF_POSITION);
  }

  for (const auto & joint_name : params.gripper_joint_names)
  {
    conf.names.push_back(joint_name + "/" + hardware_interface::HW_IF_POSITION);
  }

  return conf;
}

controller_interface::InterfaceConfiguration TiagoController::state_interface_configuration() const
{
  return command_interface_configuration();
}

controller_interface::CallbackReturn TiagoController::on_cleanup(const rclcpp_lifecycle::State & previous_state)
{
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn TiagoController::on_shutdown(const rclcpp_lifecycle::State & previous_state)
{
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn TiagoController::on_activate(const rclcpp_lifecycle::State & previous_state)
{
  std::string out = "Initial arm pose:";

  for (int i = 0; i < state_interfaces_.size(); i++)
  {
#if defined(HARDWARE_INTERFACE_VERSION_GTE) && HARDWARE_INTERFACE_VERSION_GTE(4, 27, 0)
    const auto op = state_interfaces_[i].get_optional();

    if (op.has_value())
    {
      q(i) = op.value();
      out += " " + std::to_string(q(i));
    }
    else
    {
      RCLCPP_WARN_STREAM(get_node()->get_logger(), "State interface " << state_interfaces_[i].get_name() << " has no value");
      return controller_interface::CallbackReturn::FAILURE;
    }
#else
    q(i) = state_interfaces_[i].get_value();
    out += " " + std::to_string(q(i));
#endif
  }

  RCLCPP_INFO_STREAM(get_node()->get_logger(), out);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn TiagoController::on_deactivate(const rclcpp_lifecycle::State & previous_state)
{
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn TiagoController::on_error(const rclcpp_lifecycle::State & previous_state)
{
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type TiagoController::update(const rclcpp::Time & time, const rclcpp::Duration & period)
{
  KDL::JntArray qdot(params.arm_joint_names.size());

  KDL::Twist tw;
  tw.vel = {joy_axes[0], joy_axes[1], joy_axes[2]};
  tw.rot = {joy_axes[3], joy_axes[4], joy_axes[5]};

  if (!checkReturnCode(ik_solver_vel->CartToJnt(q, tw, qdot)))
  {
    return controller_interface::return_type::ERROR;
  }

  KDL::JntArray q_temp(q); // look ahead in case we may have ended up in a singular point at `q`

  for (int i = 0; i < params.arm_joint_names.size(); i++)
  {
    q_temp(i) += qdot(i) * period.seconds() * params.joy_arm_scale;

    if (q_temp(i) < arm_joint_limits[i].first || q_temp(i) > arm_joint_limits[i].second)
    {
      RCLCPP_WARN_STREAM_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), UPDATE_LOG_THROTTLE,
      "Joint " << i << " out of limits: " << q_temp(i) <<
      " not in [" << arm_joint_limits[i].first << ", " << arm_joint_limits[i].second << "]");

      return controller_interface::return_type::ERROR;
    }
  }

  KDL::JntArray qdot_temp(params.arm_joint_names.size());

  if (!checkReturnCode(ik_solver_vel->CartToJnt(q_temp, tw, qdot_temp)))
  {
    return controller_interface::return_type::ERROR;
  }

  q = q_temp; // no singular point, so update the calculated pose

  for (int i = 0; i < params.arm_joint_names.size(); i++)
  {
#if defined(HARDWARE_INTERFACE_VERSION_GTE) && HARDWARE_INTERFACE_VERSION_GTE(4, 27, 0)
    if (!command_interfaces_[i].set_value(q(i), 1))
    {
      RCLCPP_WARN_STREAM_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), UPDATE_LOG_THROTTLE,
                                  "Failed to set command for joint " << state_interfaces_[i].get_name());
    }
#else
    command_interfaces_[i].set_value(q(i));
#endif
  }

  if (joy_buttons[0])
  {
    for (int i = params.arm_joint_names.size(); i < params.gripper_joint_names.size(); i++)
    {
#if defined(HARDWARE_INTERFACE_VERSION_GTE) && HARDWARE_INTERFACE_VERSION_GTE(4, 27, 0)
      auto value = state_interfaces_[i].get_optional().value() + params.joy_gripper_increment;

      if (!command_interfaces_[i].set_value(value, 1))
      {
        RCLCPP_WARN_STREAM_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), UPDATE_LOG_THROTTLE,
                                    "Failed to set command for joint " << state_interfaces_[i].get_name());
      }
#else
      auto value = state_interfaces_[i].get_value() + params.joy_gripper_increment;
      command_interfaces_[i].set_value(value);
#endif
    }
  }
  else if (joy_buttons[1])
  {
    for (int i = params.arm_joint_names.size(); i < params.gripper_joint_names.size(); i++)
    {
#if defined(HARDWARE_INTERFACE_VERSION_GTE) && HARDWARE_INTERFACE_VERSION_GTE(4, 27, 0)
      auto value = state_interfaces_[i].get_optional().value() - params.joy_gripper_increment;

      if (!command_interfaces_[i].set_value(value, 1))
      {
        RCLCPP_WARN_STREAM_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), UPDATE_LOG_THROTTLE,
                                    "Failed to set command for joint " << state_interfaces_[i].get_name());
      }
#else
      auto value = state_interfaces_[i].get_value() - params.joy_gripper_increment;
      command_interfaces_[i].set_value(value);
#endif
    }
  }

  return controller_interface::return_type::OK;
}

bool TiagoController::checkReturnCode(int ret)
{
  switch (ret)
  {
    case KDL::ChainIkSolverVel_pinv::E_CONVERGE_PINV_SINGULAR:
      RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), UPDATE_LOG_THROTTLE, "Convergence issue: pseudo-inverse is singular");
      return false;
    case KDL::SolverI::E_SVD_FAILED:
      RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), UPDATE_LOG_THROTTLE, "Convergence issue: SVD failed");
      return false;
    case KDL::SolverI::E_NOERROR:
      return true;
    default:
      RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), UPDATE_LOG_THROTTLE, "Convergence issue: unknown error");
      return false;
  }
}

PLUGINLIB_EXPORT_CLASS(roboticslab::TiagoController, controller_interface::ControllerInterface);
