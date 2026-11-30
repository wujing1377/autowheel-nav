#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <mutex>
#include <string>

#include <gz/math/Vector3.hh>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/twist.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/AngularVelocityCmd.hh>
#include <gz/sim/components/LinearVelocityCmd.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>

namespace autowheel {

class KinematicDrive final:
  public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate
{
public:
  void Configure(
    const gz::sim::Entity &,
    const std::shared_ptr<const sdf::Element> &,
    gz::sim::EntityComponentManager &,
    gz::sim::EventManager &) override
  {
    const char * flag = std::getenv("AUTOWHEEL_KINEMATIC");
    active_ = flag && std::string(flag) == "1";
    if (active_) {
      node_.Subscribe("/autowheel/fk_cmd", &KinematicDrive::on_command, this);
    }
    node_.Subscribe("/autowheel/hand_push", &KinematicDrive::on_hand_push, this);
    node_.Subscribe("/autowheel/hand_push_enabled", &KinematicDrive::on_push_enabled, this);
  }

  void PreUpdate(
    const gz::sim::UpdateInfo & info,
    gz::sim::EntityComponentManager & ecm) override
  {
    if (info.paused) {
      return;
    }
    if (!initialized_) {
      const auto entity = ecm.EntityByComponents(
        gz::sim::components::Model(), gz::sim::components::Name{"autowheel"});
      if (entity == gz::sim::kNullEntity) {
        return;
      }
      model_ = gz::sim::Model(entity);
      const gz::sim::Link link(model_.CanonicalLink(ecm));
      link.EnableVelocityChecks(ecm, true);
      initialized_ = true;
    }
    const double dt = std::chrono::duration<double>(info.dt).count();
    if (dt <= 0.0 || dt > 0.1) {
      return;
    }

    if (active_) {
      std::lock_guard<std::mutex> lock(mutex_);
      if (pending_command_) {
        last_command_ = info.simTime;
        pending_command_ = false;
      }
      if (!has_command_ || info.simTime - last_command_ > std::chrono::milliseconds(500)) {
        linear_ = 0.0;
        angular_ = 0.0;
      }
      const gz::sim::Link link(model_.CanonicalLink(ecm));
      link.SetLinearVelocity(ecm, gz::math::Vector3d(linear_, 0.0, 0.0));
      link.SetAngularVelocity(ecm, gz::math::Vector3d(0.0, 0.0, angular_));
      return;
    }

    double target_v = 0.0;
    double target_w = 0.0;
    bool enabled = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (pending_push_) {
        last_push_command_ = info.simTime;
        pending_push_ = false;
      }
      enabled = push_enabled_;
      const bool fresh =
        has_push_command_ && (info.simTime - last_push_command_ <= std::chrono::milliseconds(250));
      if (enabled && fresh) {
        target_v = push_target_linear_;
        target_w = push_target_angular_;
        if (std::abs(target_v) > 1e-4 || std::abs(target_w) > 1e-4) {
          push_engaged_ = true;
        }
      }
    }

    if (!push_engaged_) {
      const auto entity = model_.CanonicalLink(ecm);
      ecm.RemoveComponent<gz::sim::components::LinearVelocityCmd>(entity);
      ecm.RemoveComponent<gz::sim::components::AngularVelocityCmd>(entity);
      return;
    }

    push_vel_linear_ = enabled ?
      step_toward(push_vel_linear_, target_v, kPushLinearAccel * dt) : 0.0;
    push_vel_angular_ = enabled ?
      step_toward(push_vel_angular_, target_w, kPushAngularAccel * dt) : 0.0;
    const gz::sim::Link link(model_.CanonicalLink(ecm));
    link.SetLinearVelocity(ecm, gz::math::Vector3d(push_vel_linear_, 0.0, 0.0));
    link.SetAngularVelocity(ecm, gz::math::Vector3d(0.0, 0.0, push_vel_angular_));
    if (std::abs(target_v) <= 1e-4 && std::abs(target_w) <= 1e-4 &&
        std::abs(push_vel_linear_) <= 1e-4 && std::abs(push_vel_angular_) <= 1e-4) {
      push_engaged_ = false;
    }
  }

private:
  static double step_toward(double current, double target, double max_delta)
  {
    if (target > current) {
      return std::min(target, current + max_delta);
    }
    return std::max(target, current - max_delta);
  }

  void on_command(const gz::msgs::Twist & msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    linear_ = std::isfinite(msg.linear().x()) ? msg.linear().x() : 0.0;
    angular_ = std::isfinite(msg.angular().z()) ? msg.angular().z() : 0.0;
    has_command_ = true;
    pending_command_ = true;
  }

  void on_hand_push(const gz::msgs::Twist & msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const double v = std::isfinite(msg.linear().x()) ? msg.linear().x() : 0.0;
    const double w = std::isfinite(msg.angular().z()) ? msg.angular().z() : 0.0;
    push_target_linear_ = std::clamp(v, -1.2, 1.2);
    push_target_angular_ = std::clamp(w, -1.5, 1.5);
    has_push_command_ = true;
    pending_push_ = true;
  }

  void on_push_enabled(const gz::msgs::Boolean & msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    push_enabled_ = msg.data();
    if (!push_enabled_) {
      push_target_linear_ = 0.0;
      push_target_angular_ = 0.0;
      has_push_command_ = false;
      pending_push_ = false;
      last_push_command_ = {};
    }
  }

  static constexpr double kPushLinearAccel = 1.2;
  static constexpr double kPushAngularAccel = 2.0;
  bool active_{false};
  bool initialized_{false};
  bool push_enabled_{false};
  bool push_engaged_{false};
  bool has_command_{false};
  bool pending_command_{false};
  bool has_push_command_{false};
  bool pending_push_{false};
  gz::sim::Model model_;
  gz::transport::Node node_;
  std::mutex mutex_;
  double linear_{0.0};
  double angular_{0.0};
  double push_target_linear_{0.0};
  double push_target_angular_{0.0};
  double push_vel_linear_{0.0};
  double push_vel_angular_{0.0};
  std::chrono::steady_clock::duration last_command_{};
  std::chrono::steady_clock::duration last_push_command_{};
};

}

GZ_ADD_PLUGIN(
  autowheel::KinematicDrive,
  gz::sim::System,
  gz::sim::ISystemConfigure,
  gz::sim::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(autowheel::KinematicDrive, "kinematic_drive")
