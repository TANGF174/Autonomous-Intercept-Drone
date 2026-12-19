#include <algorithm>
#include <atomic>
#include <chrono>
#include <mutex>
#include <string>

#include <gz/common/Console.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/empty.pb.h>
#include <gz/msgs/vector3d.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/DetachableJoint.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/transport/Node.hh>

namespace rocket_launch
{
class RocketLaunchImpulse final
    : public gz::sim::System,
      public gz::sim::ISystemConfigure,
      public gz::sim::ISystemPreUpdate,
      public gz::sim::ISystemPostUpdate
{
  public: void Configure(
      const gz::sim::Entity &,
      const std::shared_ptr<const sdf::Element> &_sdf,
      gz::sim::EntityComponentManager &,
      gz::sim::EventManager &) override
  {
    this->aircraftModelName =
        _sdf->Get<std::string>("aircraft_model", "rocket_quadtailsitter_b_0").first;
    this->aircraftLinkName =
        _sdf->Get<std::string>("aircraft_link", "base_link").first;
    this->launchTopic =
        _sdf->Get<std::string>("launch_topic", "/rocket_launcher/launch").first;
    this->detachTopic =
        _sdf->Get<std::string>("detach_topic", "/rocket_launcher/release").first;
    this->launchDuration =
        _sdf->Get<double>("launch_duration", 0.2).first;

    this->detachPublisher =
        this->node.Advertise<gz::msgs::Empty>(this->detachTopic);
    if (!this->node.Subscribe(
            this->launchTopic, &RocketLaunchImpulse::OnLaunch, this))
    {
      gzerr << "[RocketLaunchImpulse] Cannot subscribe to "
            << this->launchTopic << std::endl;
      return;
    }

    gzmsg << "[RocketLaunchImpulse] Ready on " << this->launchTopic
          << "; aircraft=" << this->aircraftModelName << "::"
          << this->aircraftLinkName << std::endl;
  }

  public: void PreUpdate(
      const gz::sim::UpdateInfo &_info,
      gz::sim::EntityComponentManager &_ecm) override
  {
    if (_info.paused || this->state == State::Complete)
      return;

    if (this->aircraftModelEntity == gz::sim::kNullEntity)
    {
      this->aircraftModelEntity = _ecm.EntityByComponents(
          gz::sim::components::Model(),
          gz::sim::components::Name(this->aircraftModelName));
      if (this->aircraftModelEntity != gz::sim::kNullEntity)
      {
        const gz::sim::Model model(this->aircraftModelEntity);
        this->aircraftLinkEntity =
            model.LinkByName(_ecm, this->aircraftLinkName);
        for (const auto linkEntity : model.Links(_ecm))
          gz::sim::Link(linkEntity).EnableVelocityChecks(_ecm);
      }
    }

    if (this->requestPending.exchange(false))
    {
      if (this->state != State::Idle)
      {
        gzwarn << "[RocketLaunchImpulse] Ignoring repeated launch request"
               << std::endl;
        return;
      }
      if (this->aircraftLinkEntity == gz::sim::kNullEntity)
      {
        gzerr << "[RocketLaunchImpulse] Aircraft link not found; launch aborted"
              << std::endl;
        return;
      }

      gz::msgs::Empty empty;
      this->detachPublisher.Publish(empty);
      this->state = State::WaitingForDetach;
      gzmsg << "[RocketLaunchImpulse] Detach requested" << std::endl;
    }

    if (this->state == State::ApplyingImpulse)
    {
      this->ApplyImpulse(_info, _ecm);
      return;
    }

    if (this->state != State::WaitingForDetach)
      return;

    bool stillAttached = false;
    _ecm.Each<gz::sim::components::DetachableJoint>(
        [&](const gz::sim::Entity &,
            const gz::sim::components::DetachableJoint *_joint)
        {
          if (_joint->Data().childLink == this->aircraftLinkEntity)
            stillAttached = true;
          return true;
        });

    if (stillAttached)
    {
      this->detachObserved = false;
      return;
    }

    // Component removal and constraint removal reach the physics backend at
    // the end of this update. Wait one complete physics step so the old fixed
    // constraint cannot overwrite the velocity command.
    if (!this->detachObserved)
    {
      this->detachObserved = true;
      return;
    }

    this->state = State::ApplyingImpulse;
    this->ApplyImpulse(_info, _ecm);
  }

  public: void PostUpdate(
      const gz::sim::UpdateInfo &,
      const gz::sim::EntityComponentManager &_ecm) override
  {
    if ((this->state != State::ApplyingImpulse &&
         this->state != State::Complete) || this->verificationSamples >= 5)
      return;

    const auto measured =
        gz::sim::Link(this->aircraftLinkEntity).WorldLinearVelocity(_ecm);
    if (measured)
    {
      ++this->verificationSamples;
      gzmsg << "[RocketLaunchImpulse] measured ENU velocity sample "
            << this->verificationSamples << ": " << *measured
            << " m/s (speed=" << measured->Length() << " m/s)" << std::endl;
    }
  }

  private: void OnLaunch(const gz::msgs::Vector3d &_msg)
  {
    {
      std::lock_guard<std::mutex> lock(this->velocityMutex);
      this->requestedWorldVelocity.Set(_msg.x(), _msg.y(), _msg.z());
    }
    this->requestPending.store(true);
  }

  private: void ApplyImpulse(
      const gz::sim::UpdateInfo &_info,
      gz::sim::EntityComponentManager &_ecm)
  {
    gz::math::Vector3d worldVelocity;
    {
      std::lock_guard<std::mutex> lock(this->velocityMutex);
      worldVelocity = this->requestedWorldVelocity;
    }

    const double dt = std::chrono::duration<double>(_info.dt).count();
    if (dt <= 0.0)
      return;

    const gz::sim::Link baseLink(this->aircraftLinkEntity);
    const auto measuredVelocity = baseLink.WorldLinearVelocity(_ecm);
    const auto currentVelocity =
        measuredVelocity.value_or(gz::math::Vector3d::Zero);

    if (!this->initialVelocityCaptured)
    {
      this->initialWorldVelocity = currentVelocity;
      this->initialVelocityCaptured = true;
    }

    this->launchElapsed += dt;
    const double progress = std::min(
        this->launchElapsed / std::max(this->launchDuration, dt), 1.0);
    const gz::math::Vector3d desiredVelocity =
        this->initialWorldVelocity +
        progress * (worldVelocity - this->initialWorldVelocity);
    const gz::math::Vector3d velocityError =
        desiredVelocity - currentVelocity;

    // Apply a real, finite impulse rather than a kinematic velocity command.
    // Force is distributed by link mass, so its resultant passes through the
    // whole-aircraft centre of mass and does not create an artificial torque.
    // The target is reached through a fixed-duration linear velocity ramp.
    // Feedback compensates gravity, aerodynamic drag and the multi-body joint
    // solve; once the ramp ends, ordinary physics retains the momentum.
    const gz::sim::Model model(this->aircraftModelEntity);
    for (const auto linkEntity : model.Links(_ecm))
    {
      const gz::sim::Link link(linkEntity);
      const auto worldInertial = link.WorldInertial(_ecm);
      if (!worldInertial)
        continue;

      const double mass = worldInertial->MassMatrix().Mass();
      if (mass > 0.0)
        link.AddWorldForce(_ecm, mass * velocityError / dt);
    }

    ++this->impulseStepsApplied;
    if (progress >= 1.0)
    {
      this->state = State::Complete;
      gzmsg << "[RocketLaunchImpulse] Applied ENU launch impulse toward "
            << worldVelocity << " m/s for " << this->impulseStepsApplied
            << " steps over " << this->launchElapsed
            << " s (target speed=" << worldVelocity.Length()
            << " m/s)" << std::endl;
    }
  }

  private: enum class State
  {
    Idle,
    WaitingForDetach,
    ApplyingImpulse,
    Complete
  };

  private: gz::transport::Node node;
  private: gz::transport::Node::Publisher detachPublisher;
  private: std::string aircraftModelName;
  private: std::string aircraftLinkName;
  private: std::string launchTopic;
  private: std::string detachTopic;
  private: gz::sim::Entity aircraftModelEntity{gz::sim::kNullEntity};
  private: gz::sim::Entity aircraftLinkEntity{gz::sim::kNullEntity};
  private: std::atomic<bool> requestPending{false};
  private: std::mutex velocityMutex;
  private: gz::math::Vector3d requestedWorldVelocity{0.0, 0.0, 0.0};
  private: bool detachObserved{false};
  private: double launchDuration{0.2};
  private: double launchElapsed{0.0};
  private: gz::math::Vector3d initialWorldVelocity{0.0, 0.0, 0.0};
  private: bool initialVelocityCaptured{false};
  private: unsigned int impulseStepsApplied{0};
  private: unsigned int verificationSamples{0};
  private: State state{State::Idle};
};
}

GZ_ADD_PLUGIN(
    rocket_launch::RocketLaunchImpulse,
    gz::sim::System,
    gz::sim::ISystemConfigure,
    gz::sim::ISystemPreUpdate,
    gz::sim::ISystemPostUpdate)

GZ_ADD_PLUGIN_ALIAS(
    rocket_launch::RocketLaunchImpulse,
    "rocket_launch::RocketLaunchImpulse")
