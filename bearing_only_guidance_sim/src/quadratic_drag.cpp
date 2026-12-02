// Isotropic still-air equivalent drag applied at base_link COM, no torque.
#include <cmath>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Inertial.hh>
#include <stdexcept>
namespace bearing_only_guidance {
    class QuadraticDrag : public gz::sim::System,
                          public gz::sim::ISystemConfigure,
                          public gz::sim::ISystemPreUpdate {
        gz::sim::Entity model{};
        double coefficient{};

      public:
        void Configure(const gz::sim::Entity &entity,
                       const std::shared_ptr<const sdf::Element> &sdf,
                       gz::sim::EntityComponentManager &,
                       gz::sim::EventManager &) override {
            model = entity;
            coefficient = sdf->Get<double>("coefficient");
            if (!std::isfinite(coefficient) || coefficient <= 0)
                throw std::runtime_error("invalid quadratic drag coefficient");
        }
        void PreUpdate(const gz::sim::UpdateInfo &info,
                       gz::sim::EntityComponentManager &ecm) override {
            if (info.paused)
                return;
            auto id = gz::sim::Model(model).LinkByName(ecm, "base_link");
            if (!id)
                return;
            gz::sim::Link link(id);
            link.EnableVelocityChecks(ecm);
            auto inertia = ecm.Component<gz::sim::components::Inertial>(id);
            if (!inertia)
                return;
            auto velocity =
                link.WorldLinearVelocity(ecm, inertia->Data().Pose().Pos());
            if (velocity && velocity->IsFinite())
                link.AddWorldForce(ecm, -coefficient * velocity->Length() *
                                            *velocity);
        }
    };
} // namespace bearing_only_guidance
GZ_ADD_PLUGIN(bearing_only_guidance::QuadraticDrag, gz::sim::System,
              bearing_only_guidance::QuadraticDrag::ISystemConfigure,
              bearing_only_guidance::QuadraticDrag::ISystemPreUpdate)
