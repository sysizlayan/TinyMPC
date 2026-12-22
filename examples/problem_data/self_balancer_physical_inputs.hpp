#pragma once

namespace self_balancer {

/**
 * Initial physical inputs for the two-wheel self-balancing robot.
 *
 * The values are intentionally kept in one place so they can be replaced with
 * measurements from the finished robot without changing the code generator.
 */
struct PhysicalInputs {
    double sample_time_s;
    double gravity_m_s2;
    double chassis_mass_kg;
    double body_mass_kg;
    double body_com_height_m;
    double body_pitch_inertia_kg_m2;
    double wheel_mass_kg;
    double wheel_radius_m;
    double wheel_inertia_kg_m2;
    double gear_ratio;
    double motor_torque_limit_nm;
};

// Starter values for a small robot. Replace these with measured values.
constexpr PhysicalInputs physical_inputs{
    0.010,  // sample_time_s, 100 Hz MPC update
    9.81,   // gravity_m_s2
    0.85,   // chassis_mass_kg
    0.65,   // body_mass_kg
    0.18,   // body_com_height_m
    0.020,  // body_pitch_inertia_kg_m2
    0.080,  // wheel_mass_kg, each wheel
    0.050,  // wheel_radius_m
    0.0001, // wheel_inertia_kg_m2, each wheel
    1.0,    // gear_ratio
    0.20    // motor_torque_limit_nm, torque at each wheel
};

constexpr double effective_wheel_mass_kg(const PhysicalInputs& inputs)
{
    return inputs.wheel_mass_kg +
           inputs.wheel_inertia_kg_m2 /
               (inputs.wheel_radius_m * inputs.wheel_radius_m);
}

constexpr double effective_cart_mass_kg(const PhysicalInputs& inputs)
{
    return inputs.chassis_mass_kg + 2.0 * effective_wheel_mass_kg(inputs);
}

constexpr double body_pitch_inertia_about_wheel_axis_kg_m2(
    const PhysicalInputs& inputs)
{
    return inputs.body_pitch_inertia_kg_m2 +
           inputs.body_mass_kg * inputs.body_com_height_m *
               inputs.body_com_height_m;
}

// A common torque command is applied to both wheels. This converts torque at
// one wheel into the total longitudinal force on the robot.
constexpr double longitudinal_force_per_wheel_torque_n_per_nm(
    const PhysicalInputs& inputs)
{
    return 2.0 * inputs.gear_ratio / inputs.wheel_radius_m;
}

}  // namespace self_balancer
