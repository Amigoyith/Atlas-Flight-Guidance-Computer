/**
 * @file sim_rocket.h
 * @brief Host-test rocket simulator: rigid-body rotation driven by the CFD fin loads, point-mass
 *        translation (thrust along the nose, quadratic drag, gravity), first-order servos, and
 *        noisy LSM6DSV16B / ADXL375 / MS5611 measurements with an arbitrary IMU mounting.
 *
 * Truth is in body axes (Y nose, X fin 0) and ENU. The CFD model is the "real" aerodynamics,
 * scaled by fin_effectiveness to test model error; there is no static aerodynamic stability.
 *
 * Major functions: Sim_Init, Sim_Step, Sim_Imu, Sim_Adxl, Sim_Pressure, Sim_NoseEnu.
 */
#ifndef SIM_ROCKET_H
#define SIM_ROCKET_H

#include <stdbool.h>
#include <stdint.h>

/** @brief Simulator state. */
typedef struct
{
    float q[4];                /**< Body -> ENU. */
    float w[3];                /**< Body rates, rad/s. */
    float v[3], p[3];          /**< ENU, pad origin. */
    float inertia[3];          /**< Body principal inertia. */
    float cg_y;                /**< Real CG (CFD moments moved to it). */
    float servo[4], servo_tau; /**< Actual tab deflections and servo time constant. */
    float fin_effectiveness;   /**< Real/CFD moment ratio (model error). */
    float dist_moment[3];      /**< Constant disturbance torque (body). */
    float thrust_m_s2, burn_s; /**< Thrust acceleration along the nose until burn_s. */
    float drag_k;              /**< Drag acceleration = drag_k |v| v. */
    float pad_msl, t_s;
    float imu_from_body[3][3]; /**< Mounting: IMU vector = M * body vector. */
    float adxl_from_body[3][3];
    float gyro_bias[3], gyro_sigma, accel_sigma, baro_sigma_m;
    uint32_t rng;
} SimRocket;

/** @brief Pad state, upright, at rest. @param s Simulator. @param seed Noise seed. */
void Sim_Init(SimRocket *s, uint32_t seed);
/** @brief Advance dt with commanded deflections. @param s Simulator. @param cmd Deflections, deg.
 * @param dt Seconds. */
void Sim_Step(SimRocket *s, const float cmd[4], float dt);
/** @brief LSM6 sample (IMU axes, noisy, clipped at 16 g). @param s Simulator.
 * @param gyro rad/s. @param accel m/s^2. */
void Sim_Imu(SimRocket *s, float gyro[3], float accel[3]);
/** @brief ADXL375 sample (its axes, m/s^2). @param s Simulator. @param accel Result. */
void Sim_Adxl(SimRocket *s, float accel[3]);
/** @brief MS5611 pressure (ISA, noisy). @param s Simulator. @return Pa. */
float Sim_Pressure(SimRocket *s);
/** @brief True nose direction in ENU. @param s Simulator. @param n Result. */
void Sim_NoseEnu(const SimRocket *s, float n[3]);

#endif
