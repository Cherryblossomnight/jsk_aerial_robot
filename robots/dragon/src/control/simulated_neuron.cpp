#include <dragon/control/simulated_neuron.h>
#include <std_msgs/Float64.h>
#include <xmlrpcpp/XmlRpcValue.h>
#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>
#include <utility>

namespace dragon
{
SimulatedNeuron::SimulatedNeuron(ros::NodeHandle nh) : nh_(std::move(nh))
{
  // Ordinary position commands may be sent once. Hold them until replaced;
  // opt into a timeout separately from the physical servo watchdog setting.
  nh_.param("simulated_neuron/target_watchdog", watchdog_, 0.0);
  double rate;
  nh_.param("simulated_neuron/control_rate", rate, 200.0);
  if (!std::isfinite(rate) || rate <= 0 ||
      !std::isfinite(watchdog_) || watchdog_ < 0)
    throw std::runtime_error("Invalid simulated neuron rate/watchdog");

  loadGroup("joints");

  // Match servo_bridge's common topic and optional per-group overrides.
  std::string common;
  nh_.param<std::string>("servo_controller/pos_pub_topic", common, "servo/target_states");
  std::set<std::string> topics;
  for (const std::string group : {"joints"})
  {
    std::string topic;
    nh_.param<std::string>("servo_controller/" + group + "/pos_pub_topic", topic, common);
    topics.insert(nh_.resolveName(topic));
  }
  for (const auto& topic : topics)
    target_subs_.push_back(nh_.subscribe(topic, 1, &SimulatedNeuron::targetCallback, this));
  state_sub_ = nh_.subscribe("joint_states", 1, &SimulatedNeuron::stateCallback, this);
  timer_ = nh_.createTimer(ros::Duration(1.0 / rate), &SimulatedNeuron::update, this);
}

void SimulatedNeuron::loadGroup(const std::string& group)
{
  const std::string base = "servo_controller/" + group + "/";
  XmlRpc::XmlRpcValue controllers;
  if (!nh_.getParam(base, controllers) ||
      controllers.getType() != XmlRpc::XmlRpcValue::TypeStruct)
    throw std::runtime_error("Missing servo group: " + group);

  for (auto it = controllers.begin(); it != controllers.end(); ++it)
  {
    const std::string key = it->first;
    if (key.compare(0, 10, "controller") != 0 ||
        it->second.getType() != XmlRpc::XmlRpcValue::TypeStruct ||
        !it->second.hasMember("name")) continue;
    const std::string path = base + key + "/";
    Servo servo;
    if (!nh_.getParam(path + "name", servo.name) || !nh_.getParam(path + "id", servo.id))
      throw std::runtime_error("Missing servo name/id: " + path);
    for (const auto& existing : servos_)
      if (existing.id == servo.id || existing.name == servo.name)
        throw std::runtime_error("Duplicate servo name/id: " + path);
    if (servo.id < 0 || servo.id > 255)
      throw std::runtime_error("Invalid servo id: " + path);

    // Per-controller values override group defaults, as in servo_bridge/Tracker.
    auto read = [&](const std::string& field) {
      double value;
      if (!nh_.getParam(path + field, value) && !nh_.getParam(base + field, value))
        throw std::runtime_error("Missing parameter: " + path + field);
      if (!std::isfinite(value)) throw std::runtime_error("Non-finite parameter: " + field);
      return value;
    };
    servo.sign = read("angle_sgn");
    servo.offset = read("zero_point_offset");
    servo.angle_scale = read("angle_scale");
    servo.velocity_scale = read("velocity_scale");
    // Require torque_scale when a raw current target is received below.
    nh_.param(base + "torque_scale", servo.torque_scale, 0.0);
    nh_.param(path + "torque_scale", servo.torque_scale, servo.torque_scale);
    servo.kp = read("simulation/mit_kp_si");
    servo.kd = read("simulation/mit_kd_si");
    servo.limit = read("simulation/effort_limit");
    // init_value is an effort command for JointEffortController, not an angle.
    nh_.param(base + "simulation/init_pose", servo.target, 0.0);
    nh_.param(path + "simulation/init_pose", servo.target, servo.target);
    if (!std::isfinite(servo.target))
      throw std::runtime_error("Invalid initial pose: " + path);
    servo.has_target = true;
    servo.target_stamp = ros::Time::now();
    std::string type;
    if (!nh_.getParam(path + "simulation/type", type))
      nh_.getParam(base + "simulation/type", type);
    if (type != "effort_controllers/JointEffortController" ||
        std::abs(servo.sign) != 1 || servo.angle_scale <= 0 ||
        servo.velocity_scale <= 0 || servo.kp < 0 || servo.kd < 0 || servo.limit < 0 ||
        !std::isfinite(servo.torque_scale) || servo.torque_scale < 0)
      throw std::runtime_error("Invalid effort servo configuration: " + path);
    servo.publisher = nh_.advertise<std_msgs::Float64>(path + "simulation/command", 1);
    servos_.push_back(std::move(servo));
  }
}

void SimulatedNeuron::targetCallback(const spinal::ServoControlCmd::ConstPtr& msg)
{
  const size_t count = msg->index.size();
  auto valid = [count](size_t size) { return size == 0 || size == count; };
  if (!count || !valid(msg->position.size()) || !valid(msg->velocity.size()) ||
      !valid(msg->current.size()) ||
      (msg->position.empty() && msg->velocity.empty() && msg->current.empty()))
  {
    ROS_ERROR_THROTTLE(1.0, "[SimulatedNeuron] Invalid target arrays");
    return;
  }
  for (size_t i = 0; i < count; ++i)
    for (auto& servo : servos_)
    {
      if (servo.id != msg->index[i]) continue;
      if (!msg->current.empty() && servo.torque_scale <= 0)
      {
        ROS_ERROR_THROTTLE(1.0, "[SimulatedNeuron] Current target requires torque_scale");
        continue;
      }
      if (!msg->position.empty())
      {
        servo.target = (static_cast<double>(msg->position[i]) - servo.offset) *
                       servo.angle_scale * servo.sign;
        servo.has_target = true;
      }
      // Match Neuron MIT: absent velocity/current fields mean zero.
      servo.target_velocity = msg->velocity.empty() ? 0 :
        msg->velocity[i] * servo.velocity_scale * servo.sign;
      servo.feedforward = msg->current.empty() ? 0 :
        msg->current[i] * servo.torque_scale * servo.sign;
      servo.target_stamp = ros::Time::now();
    }
}

void SimulatedNeuron::stateCallback(const sensor_msgs::JointState::ConstPtr& msg)
{
  const ros::Time stamp = msg->header.stamp.isZero() ? ros::Time::now() : msg->header.stamp;
  for (size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i)
    for (auto& servo : servos_)
    {
      if (servo.name != msg->name[i] || !std::isfinite(msg->position[i])) continue;
      double velocity = 0;
      if (i < msg->velocity.size()) velocity = msg->velocity[i];
      else if (servo.has_state && stamp > servo.state_stamp)
        velocity = (msg->position[i] - servo.position) / (stamp - servo.state_stamp).toSec();
      if (!std::isfinite(velocity)) continue;
      servo.position = msg->position[i];
      servo.velocity = velocity;
      servo.state_stamp = stamp;
      servo.has_state = true;
    }
}

void SimulatedNeuron::update(const ros::TimerEvent&)
{
  const ros::Time now = ros::Time::now();
  for (const auto& servo : servos_)
  {
    std_msgs::Float64 msg;
    msg.data = 0;
    const double age = (now - servo.target_stamp).toSec();
    if (servo.has_target && servo.has_state && age >= 0 &&
        (watchdog_ == 0 || age < watchdog_))
    {
      // Tracker PD, extended with MIT target velocity and feedforward.
      const double effort = servo.kp * (servo.target - servo.position) +
        servo.kd * (servo.target_velocity - servo.velocity) + servo.feedforward;
      if (std::isfinite(effort))
        msg.data = std::max(-servo.limit, std::min(effort, servo.limit));
    }
    servo.publisher.publish(msg);
  }
}
}  // namespace dragon

int main(int argc, char** argv)
{
  ros::init(argc, argv, "simulated_neuron");
  try
  {
    dragon::SimulatedNeuron neuron{ros::NodeHandle()};
    ros::spin();
  }
  catch (const std::exception& error)
  {
    ROS_FATAL("[SimulatedNeuron] %s", error.what());
    return 1;
  }
  return 0;
}
