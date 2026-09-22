#pragma once

#include "motor_torque.h"
#include "brake.h"
#include "pid.h"
#include "filter.h"

#include "autonomous_utilities.hpp"
#include "autonomous_proto.hpp"
#include <algorithm>

// --------------------------------------
//  Acceleration to MotorTorque
// --------------------------------------

// ==== Pure Feedforward Control ====

double solveMotorTorque(const double &desired_acc,
                        const double &vel_x,
                        const double &pitch,
                        const double &torque_limit,
                        const double &torque_init,
                        const double &mass,
                        const bool &use_simple_algorithm) {
    // fmt::print("[solveMotorTorque] desired_acc: {:.3f}\n", desired_acc);

    // desired_acc -> desired motor torque
    double motor_torque = 0;
    if (use_simple_algorithm) {
        motor_torque = calculateMotorTorqueSimple(desired_acc, mass);
    } else {
        motor_torque = calculateMotorTorque(desired_acc, pitch, vel_x, mass);
    }

    // Apply torque limits
    if (motor_torque > torque_limit) {
        motor_torque = torque_limit;
        // fmt::print("[solveMotorTorque] motor_torque > {}! Set to {} instead.\n", torque_limit, torque_limit);
    } else if (motor_torque < 0) {
        motor_torque = 0;
        // fmt::print("[solveMotorTorque] motor_torque < 0! Set to 0 instead.\n");
    }

    // Low speed strategy
    if (vel_x < 1.0) {
        // Use a fixed starting torque for low speed
        motor_torque = torque_init;
        // fmt::print("[solveMotorTorque] vehicle speed < 1.0, use start torque strategy instead.\n");
    }

    return motor_torque;
}

// ==== Pure Feedback Control ====

VelAccFilter vel_acc_filter(30, 20);
ValueFilter pitch_filter(30);
double solveMotorTorqueFB(const double &desired_acc,
                          const double &vel_x,
                          const double &pitch,
                          const double &torque_limit,
                          const double &torque_init,
                          const bool &use_simple_algorithm) {

    // Update filters
    auto now_ns = get_now_ns();
    vel_acc_filter.update(vel_x, now_ns);
    pitch_filter.update(pitch);
    double vel_fil = vel_acc_filter.getVel();
    double acc_fil = vel_acc_filter.getAcc();
    double pitch_fil = pitch_filter.getValue();

    // PID feedback
    double t_kp = 100;   // Proportional gain TODO: tune PID parameters
    double t_ki = 0.5;   // Integral gain
    double t_kd = 2;     // Derivative gain
    double t_pid_min = 0;
    double t_pid_max = torque_limit;
    static PID t_pid(t_kp, t_ki, t_kd, t_pid_min, t_pid_max);
    double delta_acc = desired_acc - acc_fil;
    double torque_pid_comp = t_pid.calculate(delta_acc, now_ns);

    // fmt::print("[solveMotorTorqueFB] vel_fil: {:.2f}, acc_fil: {:.2f}, pitch_fil: {:.2f}\n",
    //     vel_fil, acc_fil, pitch_fil
    // );
    // fmt::print("[solveMotorTorqueFB] FB: {:.2f}, delta_acc: {:.2f}\n",
    //     torque_pid_comp,
    //     delta_acc
    // );

    // Apply torque limits
    if (torque_pid_comp > torque_limit) {
        torque_pid_comp = torque_limit;
        // fmt::print("[solveMotorTorqueFB] torque_pid_comp > {}! Set to {} instead.\n", torque_limit, torque_limit);
    } else if (torque_pid_comp < 0) {
        torque_pid_comp = 0;
        // fmt::print("[solveMotorTorqueFB] torque_pid_comp < 0! Set to 0 instead.\n");
    }

    // Low speed strategy
    if (vel_x < 1.0) {
        torque_pid_comp = torque_init;
        // fmt::print("[solveMotorTorqueFB] vehicle speed < 1.0, use start torque strategy instead.\n");
    }

    return torque_pid_comp;
}

// ==== Feedforward + Feedback Control ====
double solveMotorTorqueAll(const double &desired_acc,
                           const double &vel_x,
                           const double &pitch,
                           const double &torque_limit,
                           const double &torque_init,
                           const double &mass,
                           const bool &use_simple_algorithm) {
    // fmt::print("[solveMotorTorqueAll] desired_acc: {:.3f}\n", desired_acc);

    // TODO: upgrade later: allow negative torque at R gear

    // Feedforward: desired_acc -> desired motor torque
    double motor_torque_ff = 0;
    if (use_simple_algorithm) {
        motor_torque_ff = calculateMotorTorqueSimple(desired_acc, mass);
    } else {
        motor_torque_ff = calculateMotorTorque(desired_acc, pitch, vel_x, mass);
    }

    // Update filters
    auto now_ns = get_now_ns();
    vel_acc_filter.update(vel_x, now_ns);
    pitch_filter.update(pitch);
    double vel_fil = vel_acc_filter.getVel();
    double acc_fil = vel_acc_filter.getAcc();
    double pitch_fil = pitch_filter.getValue();
    
    // PID feedback
    double t_kp = 0;   // Proportional gain - TODO: tune PID parameters
    double t_ki = 1.0;   // Integral gain
    double t_kd = 0;     // Derivative gain
    double t_pid_min = -15;  // Allow negative compensation - TODO: tune PID parameters
    double t_pid_max = 15;   // Allow positive compensation
    static PID t_pid(t_kp, t_ki, t_kd, t_pid_min, t_pid_max);
    double delta_acc = desired_acc - acc_fil;
    double torque_pid_comp = t_pid.calculate(delta_acc, now_ns);
    double u_kp = t_pid.u_kp;
    double u_ki = t_pid.u_ki;
    double u_kd = t_pid.u_kd;

    // fmt::print("[solveMotorTorqueAll] FB: {:.2f}, u_kp: {:.2f}, u_ki: {:.2f}, u_kd: {:.2f}\n",
    //     torque_pid_comp, u_kp, u_ki, u_kd
    // );
    // fmt::print("[solveMotorTorqueAll] FF: {:.2f}, FB: {:.2f}, All: {:.2f}, delta_acc: {:.2f}\n",
    //     motor_torque_ff,
    //     torque_pid_comp,
    //     motor_torque_ff + torque_pid_comp,
    //     delta_acc
    // );

    // Combine feedforward and feedback
    double motor_torque = motor_torque_ff + torque_pid_comp;

    // Apply torque limits
    if (motor_torque > torque_limit) {
        motor_torque = torque_limit;
        // fmt::print("[solveMotorTorqueAll] motor_torque > {}! Set to {} instead.\n", torque_limit, torque_limit);
    } else if (motor_torque < 0) {
        motor_torque = 0;
        // fmt::print("[solveMotorTorqueAll] motor_torque < 0! Set to 0 instead.\n");
    }

    // Low speed strategy
    if (vel_x < 1.0) {
        motor_torque = torque_init;
        // fmt::print("[solveMotorTorqueAll] vehicle speed < 1.0, use start torque strategy instead.\n");
    }

    return motor_torque;
}

// --------------------------------------
//  Deceleration to Brake
// --------------------------------------

// ==== Pure Feedforward Control ====

double solveBrake(const double &desired_dec,
                  const double &vel_x,
                  const double &pitch,
                  const double &brake_limit,
                  const double &mass,
                  const bool &use_simple_algorithm) {
    // fmt::print("[solveBrake] desired_dec: {:.3f}\n", desired_dec);

    // desired_dec -> desired brake pedal command
    double brake_cmd = 0;
    if (use_simple_algorithm) {
        brake_cmd = calculateBrakeSimple(desired_dec, mass);
    } else {
        brake_cmd = calculateBrake(desired_dec, pitch, vel_x, mass);
    }

    // Apply brake limits
    if (brake_cmd > brake_limit) {
        brake_cmd = brake_limit;
        // fmt::print("[solveBrake] brake_cmd > {}! Set to {} instead.\n", brake_limit, brake_limit);
    } else if (brake_cmd < 0) {
        brake_cmd = 0;
        // fmt::print("[solveBrake] brake_cmd < 0! Set to 0 instead.\n");
    }

    return brake_cmd;
}
