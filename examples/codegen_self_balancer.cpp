// Generate a TinyMPC controller for a two-wheel self-balancing robot.
// The generated code is written to the
// `tinympc_generated_code_self_balancer_example` folder.

#include <cmath>
#include <filesystem>

#include <tinympc/codegen.hpp>
#include <tinympc/tiny_api.hpp>

#include "problem_data/self_balancer_physical_inputs.hpp"

#define NSTATES 4   // wheel position, body pitch, wheel speed, pitch rate
#define NINPUTS 1   // common torque command applied to both wheels [N m]
#define NHORIZON 20

namespace std_fs = std::filesystem;

extern "C" {

typedef Matrix<tinytype, NINPUTS, NHORIZON - 1> tiny_MatrixNuNhm1;
typedef Matrix<tinytype, NSTATES, NHORIZON> tiny_MatrixNxNh;
typedef Matrix<tinytype, NSTATES, 1> tiny_VectorNx;

std_fs::path output_dir_relative =
    "tinympc_generated_code_self_balancer_example/";

int main()
{
    using self_balancer::physical_inputs;

    TinySolver* solver;
    const tinytype rho_value = 0.5;

    // Linearized rigid-body model around the upright equilibrium. The state is
    // [wheel position, body pitch, wheel speed, pitch rate]. Wheel position and
    // speed are expressed at the ground contact point, in metres and m/s.
    const double cart_mass =
        self_balancer::effective_cart_mass_kg(physical_inputs);
    const double body_mass = physical_inputs.body_mass_kg;
    const double com_height = physical_inputs.body_com_height_m;
    const double body_inertia =
        self_balancer::body_pitch_inertia_about_wheel_axis_kg_m2(
            physical_inputs);
    const double coupling = body_mass * com_height;
    const double denominator =
        (cart_mass + body_mass) * body_inertia - coupling * coupling;
    const double force_per_torque =
        self_balancer::longitudinal_force_per_wheel_torque_n_per_nm(
            physical_inputs);

    // Continuous-time acceleration coefficients obtained from the linearized
    // inverted-pendulum equations. Forward Euler discretization is sufficient
    // for the initial 100 Hz model and can be replaced by measured identified
    // dynamics later.
    const double wheel_accel_per_pitch =
        -(body_mass * body_mass * physical_inputs.gravity_m_s2 *
          com_height * com_height) /
        denominator;
    const double wheel_accel_per_force = body_inertia / denominator;
    const double pitch_accel_per_pitch =
        ((cart_mass + body_mass) * body_mass *
         physical_inputs.gravity_m_s2 * com_height) /
        denominator;
    const double pitch_accel_per_force = -coupling / denominator;
    const double dt = physical_inputs.sample_time_s;

    tinytype Adyn_data[NSTATES * NSTATES] = {
        1.0, 0.0, dt, 0.0,
        0.0, 1.0, 0.0, dt,
        0.0, wheel_accel_per_pitch * dt, 1.0, 0.0,
        0.0, pitch_accel_per_pitch * dt, 0.0, 1.0};
    tinytype Bdyn_data[NSTATES * NINPUTS] = {
        0.0,
        0.0,
        wheel_accel_per_force * force_per_torque * dt,
        pitch_accel_per_force * force_per_torque * dt};

    // Cost weights prioritize keeping the body upright, then keeping the
    // robot close to its requested position and limiting drive torque.
    tinytype Q_data[NSTATES] = {1.0, 180.0, 2.0, 12.0};
    tinytype R_data[NINPUTS] = {0.10};

    tinyMatrix Adyn = Map<Matrix<tinytype, NSTATES, NSTATES, RowMajor>>(
        Adyn_data);
    // Keep the fixed-size 4 x 1 input matrix column-major. Eigen disallows a
    // row-major matrix whose compile-time shape is a single column.
    tinyMatrix Bdyn = Map<Matrix<tinytype, NSTATES, NINPUTS>>(Bdyn_data);
    tinyVector fdyn = tiny_VectorNx::Zero();
    tinyVector Q = Map<Matrix<tinytype, NSTATES, 1>>(Q_data);
    tinyVector R = Map<Matrix<tinytype, NINPUTS, 1>>(R_data);

    // Initial operating bounds. Tune these together with the final sensors,
    // motor driver, and mechanical travel limits.
    tinyMatrix x_min = tiny_MatrixNxNh::Zero();
    tinyMatrix x_max = tiny_MatrixNxNh::Zero();
    x_min.row(0).setConstant(-2.0);  // wheel position [m]
    x_max.row(0).setConstant(2.0);
    x_min.row(1).setConstant(-0.35); // body pitch [rad]
    x_max.row(1).setConstant(0.35);
    x_min.row(2).setConstant(-2.0);  // wheel speed [m/s]
    x_max.row(2).setConstant(2.0);
    x_min.row(3).setConstant(-8.0);  // pitch rate [rad/s]
    x_max.row(3).setConstant(8.0);

    tinyMatrix u_min = tiny_MatrixNuNhm1::Constant(
        -physical_inputs.motor_torque_limit_nm);
    tinyMatrix u_max = tiny_MatrixNuNhm1::Constant(
        physical_inputs.motor_torque_limit_nm);

    const int verbose = 0;
    int status = tiny_setup(&solver,
                            Adyn, Bdyn, fdyn, Q.asDiagonal(), R.asDiagonal(),
                            rho_value, NSTATES, NINPUTS, NHORIZON, verbose);
    if (status != 0) {
        return status;
    }

    status = tiny_set_bound_constraints(solver, x_min, x_max, u_min, u_max);
    if (status != 0) {
        return status;
    }

    solver->settings->abs_pri_tol = 1e-3;
    solver->settings->abs_dua_tol = 1e-3;
    solver->settings->max_iter = 100;
    solver->settings->check_termination = 1;

    return tiny_codegen(
        solver, std_fs::absolute(output_dir_relative).string().c_str(), verbose);
}

}  // extern "C"
