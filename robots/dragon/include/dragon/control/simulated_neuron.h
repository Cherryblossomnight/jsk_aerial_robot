#pragma once

#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <spinal/ServoControlCmd.h>
#include <string>
#include <vector>

namespace dragon
{
// Minimal MIT backend for structural joints only. Run in the robot namespace.
// Input: servo_bridge's raw ServoControlCmd; feedback: Gazebo joint_states.
// Output: Nm to each JointEffortController. No PID is run by that controller.
// bringup.launch disables bridge's scalar Gazebo forwarding for joints only.
// Gimbals retain servo_bridge's normal Gazebo position-controller forwarding.
// Holds simulation/init_pose, then the last target. Optional target_watchdog
// under simulated_neuron defaults to zero (disabled).
// This prototype does not emulate torque-enable messages or encoder quantization.
class SimulatedNeuron
{
public:
  explicit SimulatedNeuron(ros::NodeHandle nh);

private:
  struct Servo
  {
    std::string name;
    int id;
    double sign, offset, angle_scale, velocity_scale, torque_scale;
    double kp, kd, limit;
    double target = 0, target_velocity = 0, feedforward = 0;
    double position = 0, velocity = 0;
    bool has_target = false, has_state = false;
    ros::Time target_stamp, state_stamp;
    ros::Publisher publisher;
  };

  void loadGroup(const std::string& group);
  void targetCallback(const spinal::ServoControlCmd::ConstPtr& msg);
  void stateCallback(const sensor_msgs::JointState::ConstPtr& msg);
  void update(const ros::TimerEvent& event);

  ros::NodeHandle nh_;
  std::vector<Servo> servos_;
  std::vector<ros::Subscriber> target_subs_;
  ros::Subscriber state_sub_;
  ros::Timer timer_;
  double watchdog_;
};
}  // namespace dragon
