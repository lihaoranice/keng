#include "heading_estimator.hh"
#include "odometry.hh"

#include <cassert>
#include <cmath>
#include <cstdio>

namespace
{
    constexpr chassis::Config config{
        30.0f, 80.0f, 70.0f, {100.0f, 100.0f, 100.0f, 100.0f}
    };

    bool near(float lhs, float rhs, float tolerance = 0.05f)
    {
        return std::fabs(lhs - rhs) <= tolerance;
    }

    imu::Sample gyro_sample(float z_dps)
    {
        imu::Sample sample{};
        sample.gyro_dps.z = z_dps;
        return sample;
    }

    void test_heading_removes_z_bias()
    {
        heading::Estimator estimator(2, 1.0f, 20);
        for (int i = 0; i < 20; ++i) {
            estimator.add_bias_sample(gyro_sample(0.5f));
        }
        assert(estimator.bias_ready());
        assert(near(estimator.bias_dps(), 0.5f));
        estimator.update(gyro_sample(10.5f), 1.0f);
        assert(near(
            estimator.yaw_rad(),
            10.0f * 3.14159265f / 180.0f,
            0.001f));
    }

    void test_heading_normalizes_yaw()
    {
        heading::Estimator estimator(2, 1.0f, 1);
        estimator.add_bias_sample(gyro_sample(0.0f));
        estimator.update(gyro_sample(200.0f), 1.0f);
        assert(estimator.yaw_rad() >= -3.14159275f);
        assert(estimator.yaw_rad() <= 3.14159275f);
    }

    void test_heading_reset_preserves_bias()
    {
        heading::Estimator estimator(2, 1.0f, 1);
        estimator.add_bias_sample(gyro_sample(0.5f));
        estimator.update(gyro_sample(10.5f), 1.0f);
        assert(estimator.bias_ready());
        estimator.reset();
        assert(estimator.bias_ready());
        assert(near(estimator.yaw_rad(), 0.0f));
    }

    void test_odometry_straight_motion()
    {
        odometry::Estimator estimator(config);
        estimator.update({100.0f, 0.0f, 0.0f}, 0.0f, true, 1.0f);
        const auto pose = estimator.pose();
        assert(pose.x_mm == 100);
        assert(pose.y_mm == 0);
        assert(pose.yaw_deci_deg == 0);
    }

    void test_odometry_left_strafe()
    {
        odometry::Estimator estimator(config);
        estimator.update({0.0f, 100.0f, 0.0f}, 0.0f, true, 1.0f);
        const auto pose = estimator.pose();
        assert(pose.x_mm == 0);
        assert(pose.y_mm == 100);
    }

    void test_odometry_uses_gyro_and_falls_back_to_wheels()
    {
        odometry::Estimator estimator(config);
        estimator.update({0.0f, 0.0f, 1.0f}, 1.0f, true, 1.0f);
        assert(estimator.velocity().wz_rad_s == 1.0f);

        estimator.update({0.0f, 0.0f, -0.5f}, 1.0f, false, 1.0f);
        assert(estimator.velocity().wz_rad_s == -0.5f);
    }

    void test_odometry_normalizes_yaw()
    {
        odometry::Estimator estimator(config);
        estimator.set_pose({0, 0, 1800});
        estimator.update(
            {0.0f, 0.0f, 0.02f},
            0.02f,
            true,
            0.25f);
        const auto pose = estimator.pose();
        assert(pose.yaw_deci_deg > -1800);
        assert(pose.yaw_deci_deg <= 1800);
    }

    void test_origin_resets_all_pose_state()
    {
        odometry::Estimator estimator(config);
        estimator.update({100.0f, 20.0f, 0.1f}, 0.1f, true, 1.0f);
        estimator.set_pose({500, -300, 900});
        estimator.update({0.0f, 0.0f, 0.0f}, 0.0f, true, 1.0f);
        const auto pose = estimator.pose();
        assert(pose.x_mm == 500);
        assert(pose.y_mm == -300);
        assert(pose.yaw_deci_deg == 900);
    }
} // namespace

int main()
{
    test_heading_removes_z_bias();
    test_heading_normalizes_yaw();
    test_heading_reset_preserves_bias();
    test_odometry_straight_motion();
    test_odometry_left_strafe();
    test_odometry_uses_gyro_and_falls_back_to_wheels();
    test_odometry_normalizes_yaw();
    test_origin_resets_all_pose_state();
    std::puts("odometry tests passed");
    return 0;
}
