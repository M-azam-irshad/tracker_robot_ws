// Redistribute one sprocket's available pull among equal-radius belt contacts.
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/JointVelocityCmd.hh>
#include <sdf/Element.hh>

namespace tracked_robot
{
class BeltTorqueBudget : public gz::sim::System,
                        public gz::sim::ISystemConfigure,
                        public gz::sim::ISystemPreUpdate
{
public:
  void Configure(const gz::sim::Entity &entity, const std::shared_ptr<const sdf::Element> &sdf,
                 gz::sim::EntityComponentManager &ecm, gz::sim::EventManager &) override
  {
    const gz::sim::Model model(entity);
    totalEffort = sdf->Get<double>("total_roller_effort");
    for (auto elem = sdf->FindElement("joint"); elem; elem = elem->GetNextElement("joint")) {
      const auto joint = model.JointByName(ecm, elem->Get<std::string>());
      if (joint == gz::sim::kNullEntity) {
        gzerr << "Missing belt contact joint " << elem->Get<std::string>() << std::endl;
        joints.clear();
        return;
      }
      joints.emplace_back(joint);
      joints.back().EnableVelocityCheck(ecm);
    }
    weights.resize(joints.size());
  }

  void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) override
  {
    if (info.paused) return;
    double sum = 0;
    for (size_t i = 0; i < joints.size(); ++i) {
      const auto cmd = ecm.Component<gz::sim::components::JointVelocityCmd>(joints[i].Entity());
      const auto speed = joints[i].Velocity(ecm);
      if (!cmd || cmd->Data().empty() || !speed || speed->empty()) return;
      // A roller slowed by a rock needs more of the shared torque. A small
      // speed tolerance leaves unloaded rollers enough torque to keep moving.
      weights[i] = 0.1 + std::abs(cmd->Data()[0] - speed->front());
      sum += weights[i];
    }
    for (size_t i = 0; i < joints.size(); ++i) {
      const double limit = totalEffort * weights[i] / sum;
      joints[i].SetEffortLimits(ecm, {{-limit, limit}});
    }
  }

private:
  double totalEffort{0};
  std::vector<gz::sim::Joint> joints;
  std::vector<double> weights;
};
}
GZ_ADD_PLUGIN(tracked_robot::BeltTorqueBudget, gz::sim::System,
              tracked_robot::BeltTorqueBudget::ISystemConfigure,
              tracked_robot::BeltTorqueBudget::ISystemPreUpdate)
