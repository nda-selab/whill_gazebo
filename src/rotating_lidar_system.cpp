#include <chrono>
#include <cstdint>
#include <memory>
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/EntityComponentManager.hh>
#include <ignition/gazebo/components/Name.hh>
#include <ignition/gazebo/components/ParentEntity.hh>
#include <ignition/gazebo/components/Pose.hh>
#include <ignition/math/Pose3.hh>
#include <ignition/plugin/Register.hh>

namespace whill
{

class RotatingLidarSystem:
    public ignition::gazebo::System,
    public ignition::gazebo::ISystemConfigure,
    public ignition::gazebo::ISystemPreUpdate
{
public:
    void Configure(
        const ignition::gazebo::Entity &entity,
        const std::shared_ptr<const sdf::Element> &,
        ignition::gazebo::EntityComponentManager &,
        ignition::gazebo::EventManager &) override
    {
        model_entity_ = entity;
    }

    void PreUpdate(
        const ignition::gazebo::UpdateInfo &info,
        ignition::gazebo::EntityComponentManager &ecm) override
    {
        using namespace ignition::gazebo;

        if (info.paused)
            return;

        if (sensor_entity_ == kNullEntity)
        {
            const Model model(model_entity_);
            const auto link = model.LinkByName(ecm, "sensor_link");

            if (link == kNullEntity)
                return;

            sensor_entity_ = ecm.EntityByComponents(
                components::ParentEntity(link),
                components::Name("lidar_sensor"));

            if (sensor_entity_ == kNullEntity)
                return;
        }

        const auto stamp_ns =
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                info.simTime).count();

        if (stamp_ns < 0)
            return;

        // Determine the sector from simulation time.
        const int64_t slot = (stamp_ns + period_ns_ / 2) / period_ns_;

        const int sector = slot % sector_count_;

        if (sector == last_sector_)
            return;

        auto *pose = ecm.Component<components::Pose>(sensor_entity_);

        if (!pose)
            return;

        // Clockwise rotation around the fixed LiDAR origin.
        const double yaw = -(
            sector * sector_width_ + (sector_width_ - 1) * 0.5
        ) * angle_step_;

        auto sensor_pose = pose->Data();
        sensor_pose.Rot() = ignition::math::Quaterniond(0.0, 0.0, yaw);

        ecm.SetComponentData<components::Pose>(sensor_entity_, sensor_pose);

        last_sector_ = sector;
    }

private:
    static constexpr double pi_ = 3.14159265358979323846;
    static constexpr int horizontal_samples_ = 512;
    static constexpr int sector_count_ = 4;
    static constexpr int sector_width_ = horizontal_samples_ / sector_count_;
    static constexpr int64_t period_ns_ = 25000000;
    static constexpr double angle_step_ = 2.0 * pi_ / horizontal_samples_;
    ignition::gazebo::Entity model_entity_ = ignition::gazebo::kNullEntity;
    ignition::gazebo::Entity sensor_entity_ = ignition::gazebo::kNullEntity;
    int last_sector_ = -1;
};

}  // namespace whill

IGNITION_ADD_PLUGIN(
    whill::RotatingLidarSystem,
    ignition::gazebo::System,
    ignition::gazebo::ISystemConfigure,
    ignition::gazebo::ISystemPreUpdate)
