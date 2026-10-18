/******************************************************************************
 * Copyright (c) 2021
 * KELO Robotics GmbH
 *
 * Author:
 * Walter Nowak
 * Sebastian Blumenthal
 * Dharmin Bakaraniya
 * Nico Huebel
 * Arthur Ketels
 *
 *
 * This software is published under a dual-license: GNU Lesser General Public
 * License LGPL 2.1 and BSD license. The dual-license implies that users of this
 * code may choose which terms they prefer.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * * Redistributions of source code must retain the above copyright
 * notice, this list of conditions and the following disclaimer.
 * * Redistributions in binary form must reproduce the above copyright
 * notice, this list of conditions and the following disclaimer in the
 * documentation and/or other materials provided with the distribution.
 * * Neither the name of Locomotec nor the names of its
 * contributors may be used to endorse or promote products derived from
 * this software without specific prior written permission.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU Lesser General Public License LGPL as
 * published by the Free Software Foundation, either version 2.1 of the
 * License, or (at your option) any later version or the BSD license.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU Lesser General Public License LGPL and the BSD license for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License LGPL and BSD license along with this program.
 *
 ******************************************************************************/


#ifndef VELOCITY_PLATFORM_CONTROLLER_H
#define VELOCITY_PLATFORM_CONTROLLER_H

#include <kelo_tulip/Utils.h>
#include <kelo_tulip/Structs.h>
#include <kelo_tulip/WheelConfig.h>
#include <iostream>

namespace kelo
{

	class VelocityPlatformController
	{
		public:
			VelocityPlatformController();

			virtual ~VelocityPlatformController();

			void initialise(const std::vector<WheelConfig>& wheel_configs);

			void calculatePlatformRampedVelocities();

			void calculateWheelTargetVelocity(const size_t &wheel_index, const float &pivot_angle,
												float &target_ang_vel_l, float &target_ang_vel_r);

			void calculateWheelTargetVelocityPivotSteer(const size_t &wheel_index, const float &pivot_angle,
												float &target_ang_vel_l, float &target_ang_vel_r);

			void calculateWheelTargetVelocityKinematicProjection(const size_t &wheel_index, const float &pivot_angle,
												float &target_ang_vel_l, float &target_ang_vel_r);

			/**
			 * @brief: internal-force (null-space) correction over all wheel units.
			 *
			 * N wheel units push the 3-DoF platform; force patterns in the
			 * N - 3 dimensional null space of the wrench map G move nothing:
			 * the units fight each other for every small inconsistency (pivot
			 * calibration, tyre wear, slip) and the drives' velocity loops wind
			 * up against each other. The measured current (per unit, the mean of
			 * its two wheels; their difference steers the pivot) projected into
			 * null(G) is that fighting; subtracting it, scaled, from both wheel
			 * speed targets of each unit gives way to it without changing the
			 * platform motion (the correction stays in null(G)). Integral, so a
			 * lasting mismatch (tyre wear) is cancelled completely; a
			 * proportional correction can't, it would need a gain above the
			 * stability limit set by the drives' velocity loops.
			 *
			 * The correction keeps running at standstill, so the units can roll
			 * against each other to relax stress; the odometry pose at the stop
			 * is held meanwhile (the integral of the odometry velocity stays zero).
			 *
			 * Inputs per wheel unit, in wheel convention (left/right wheel,
			 * positive = rolling forward): the raw pivot encoder angle, the
			 * measured current and the target angular velocities from
			 * calculateWheelTargetVelocity(), which are corrected in place; and
			 * the odometry pose (x, y, a).
			 */
			void applyNullSpaceCorrection(const std::vector<float> &raw_pivot_angle,
												const std::vector<float> &current_l, const std::vector<float> &current_r,
												const std::vector<double> &odometry_pose,
												std::vector<float> &target_ang_vel_l, std::vector<float> &target_ang_vel_r);

			//! Null-space gain [(m/s) per currentlimit per s], the currents being
			//! given as a fraction of the model's currentlimit; 0 disables the
			//! correction. Default 0.3 (simulation, KD108).
			void setNullSpaceGain(float gain);
			//! Position hold at standstill while the correction runs [1/s].
			void setStandstillHoldGain(float gain);
			//! Clears the null-space correction (when the driver deactivates).
			void resetNullSpaceCorrection();
			/**
			 * @brief: how much the platform stands still, 0..1: 1 with nothing
			 * commanded and nothing left of the ramp, falling smoothly with
			 * speed, v0^2 / (v^2 + v0^2), v0 = 1 mm/s; v^2 sums the squared
			 * speeds of the ramp and the command (rotation at the farthest
			 * pivot). Everything that differs between standing and driving
			 * blends with it (current window, null-space yaw row, position
			 * hold, relaxation, pivot_steer's steering): no switches.
			 */
			float getStandstillWeight() const;

			/**
			 * @brief: pivot_steer turns the wheel units before the platform
			 * rolls. A unit far from its target direction can't follow the
			 * platform: the pivot rate the motion demands grows with platform
			 * speed until the pivot inertia limits it, with high forces and
			 * scrubbing. So the units turn while the platform is still slow:
			 * the velocity ramp runs towards the command scaled by the alignment
			 * of the worst unit (0 beyond 30 deg of pivot error, 1 at 0 deg), so
			 * speed builds only as the units align, at the normal ramp. Call once
			 * per control cycle with all raw pivot angles, before
			 * calculatePlatformRampedVelocities().
			 */
			void updateAlignment(const std::vector<float> &raw_pivot_angle);
			float getAlignment() const { return alignment; }
			//! Norm of the measured internal (null-space) current, a fighting/health
			//! indicator [fraction of currentlimit].
			float getInternalCurrentNorm() const;

			void setPlatformTargetVelocity(const float &vel_x, const float &vel_y, const float &vel_a);

			void setControlMethod(std::string method);

			void setMaxVelX(float x);
			void setMaxVelY(float x);
			void setMaxVelA(float x);
			void setMinVelX(float x);
			void setMinVelY(float x);
			void setMinVelA(float x);
			void setMaxAccX(float x);
			void setMaxAccY(float x);
			void setMaxAccA(float x);
			void setMaxDecX(float x);
			void setMaxDecY(float x);
			void setMaxDecA(float x);
			float getMaxVelX();
			float getMaxVelY();
			float getMaxVelA();

			friend std::ostream& operator << (std::ostream &out, const VelocityPlatformController& controller);

		private:

			std::vector<WheelParamVelocity> wheel_params_;

			Attitude2D platform_target_vel_;
			Attitude2D platform_ramped_vel_;           

			struct PlatformLimits {
				float max_vel_x;
				float max_vel_y;
				float max_vel_a;
				float min_vel_x;
				float min_vel_y;
				float min_vel_a;
				float max_acc_x;
				float max_acc_y;
				float max_acc_a;
				float max_dec_x;
				float max_dec_y;
				float max_dec_a;
			} platform_limits_;

			enum class ControlMethod {
				PIVOT_STEER,
				KINEMATIC_PROJECTION
			};

			ControlMethod control_method;

			Utils::Clock::time_point time_last_ramping;
			bool first_ramping_call;
			// kinematic_projection: speed at which its caster steering levels off [m/s]
			float pivot_steer_speed = 2.0f;

			// worst unit's alignment with its target direction, 0..1 (pivot_steer)
			float alignment = 1.0f;
			// pivot_steer's target direction per unit in the last cycle (NAN: none)
			std::vector<float> previous_target_angle;
			// its rate, low-pass filtered [rad/s]
			std::vector<float> target_angle_rate;

			// null-space correction
			float null_space_gain = 0.3f;
			float internal_current_norm = 0.0f;
			float last_time_delta = 0.0f;               // [s] of the last ramping step
			std::vector<float> null_space_correction;   // [m/s] per wheel unit, in null(G)
			float standstill_hold_gain = 1.0f;          // [1/s]
			bool hold_valid = false;                    // previous_pose set
			const float standstill_speed = 0.001f;      // [m/s] v0 of getStandstillWeight()
			float pivot_radius_max = 0.0f;              // [m]
			std::vector<float> standstill_relax;        // [m/s] per unit, right wheel +, left wheel -
			float previous_pose[3] = {0.0f, 0.0f, 0.0f}; // odometry pose of the last cycle
			float hold_error[3] = {0.0f, 0.0f, 0.0f};    // standstill-weighted unplanned motion
	};

} /* namespace kelo */

#endif /* VELOCITY_PLATFORM_CONTROLLER_H */
