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

namespace kelo {

	class VelocityPlatformController
	{
		public:
			VelocityPlatformController();

			virtual ~VelocityPlatformController();

			/**
			 * @brief: Geometry and wheel model of every wheel unit, in driver
			 * order.
			 */
			void initialise(const std::vector<WheelConfig>& wheel_configs);

			/**
			 * @brief: Steps the platform velocity towards the command, at the
			 * configured acceleration and deceleration limits and clipped to
			 * the velocity limits.
			 *
			 * Call once per control cycle, after updateAlignment() and before
			 * the wheel targets. With pivot_steer the ramp chases the command
			 * scaled by the alignment, so the platform only takes up the speed
			 * the units can deliver.
			 */
			void calculatePlatformRampedVelocities();

			/**
			 * @brief: Wheel speed targets of one unit [rad/s], left and right
			 * wheel, positive = rolling forward, from its raw pivot encoder
			 * angle. Dispatches on the control method.
			 */
			void calculateWheelTargetVelocity(const size_t &wheel_index, const float &pivot_angle,
												float &target_ang_vel_l, float &target_ang_vel_r);

			/**
			 * @brief: pivot_steer: the unit rolls at the platform velocity
			 * projected on its heading, while a difference between its two
			 * wheel speeds steers the pivot towards the direction it should
			 * roll in (steeringDirection()).
			 *
			 * The pivot is free, so that difference is the only way to turn the
			 * unit. It is k_p times the pivot error plus a feed-forward of the
			 * rate at which the direction itself turns. Without the
			 * feed-forward the proportional term lags whenever the turning
			 * radius changes (a curve, a figure 8), until the contact forces
			 * turn the pivot against the drives at their current limit. Three
			 * details of that rate: it is taken at the pivot and not at the
			 * contact point, whose position depends on the measured pivot angle
			 * and whose derivative would amplify encoder noise; it is low-pass
			 * filtered over 50 ms, because the ramp changes its acceleration in
			 * steps with every new command and an unfiltered rate makes the
			 * wheel difference jump further than the pivot inertia can follow
			 * (chatter at the current limit); and when the direction jumps by
			 * up to pi, as in a reversal, it is saturated rather than
			 * discarded, which leaves a small filtered blip instead of a step.
			 *
			 * Both steering terms fade out with the standstill weight: standing
			 * still the units would otherwise turn to face the front.
			 */
			void calculateWheelTargetVelocityPivotSteer(const size_t &wheel_index, const float &pivot_angle,
												float &target_ang_vel_l, float &target_ang_vel_r);

			/**
			 * @brief: The direction pivot_steer steers a wheel unit to: the
			 * velocity of its contact point, from the ramped platform velocity
			 * blended with the command while the ramp is still slow.
			 *
			 * The wheels roll without side slip only if they point along the
			 * velocity of their contact point, not of the pivot: the contact
			 * sits casteroffset behind the pivot, so when the platform turns
			 * the two differ (1.6 deg for 1 cm at 0.35 m from the centre) and
			 * holding the pivot's direction makes the tyres scrub sideways.
			 *
			 * Near zero speed the ramped velocity has no direction, so the
			 * command is blended in, weighted v0^2 / (v^2 + v0^2) by the ramped
			 * speed at the contact point (v0 = 2 cm/s): it shows where to turn
			 * to while the units turn round, and a reversal ramping through
			 * zero changes direction smoothly. At speed its weight has to
			 * vanish, because any offset from the actual motion makes the tyres
			 * scrub: 0.25 deg already doubles the current in a figure 8.
			 *
			 * The steering and the alignment gate both use this, so they cannot
			 * disagree about where a unit should point.
			 */
			Point2D steeringDirection(const size_t &wheel_index, const float &pivot_angle) const;

			/**
			 * @brief: kinematic_projection: the wheel speeds follow from the
			 * platform velocity at the pivot, projected on the unit's heading
			 * and normal to it.
			 *
			 * The normal component turns the unit about its pivot at normal /
			 * casteroffset, the full kinematic rate: a steering gain of speed /
			 * casteroffset, 100 per second at 1 m/s, which the drives cannot
			 * follow at speed. The correction is therefore scaled by 1 / (1 + v
			 * / v_c), so the steering speed levels off at v_c while the scale
			 * stays positive at any speed: a scale that can turn negative
			 * steers the unit away from its direction, to 180 deg with the
			 * caster leading, and it stays there. v_c = 2 m/s was taken from
			 * simulation (platform moves, and an 8-unit platform turning at 1
			 * m/s and 1 rad/s); lower values make the units lag in curves. Only
			 * the correction is scaled: a unit turning with the platform needs
			 * normal = va * casteroffset, and scaling that as well leaves a
			 * lasting pivot error, so the units lag the rotation and scrub.
			 *
			 * With nothing left of the ramp the wheels are commanded zero, or
			 * they would steer the units round to face the front.
			 */
			void calculateWheelTargetVelocityKinematicProjection(const size_t &wheel_index, const float &pivot_angle,
												float &target_ang_vel_l, float &target_ang_vel_r);

			/**
			 * @brief: Internal-force (null-space) correction over all wheel
			 * units.
			 *
			 * N wheel units push the 3-DoF platform; force patterns in the N -
			 * 3 dimensional null space of the wrench map G move nothing: the
			 * units fight each other for every small inconsistency (pivot
			 * calibration, tyre wear, slip) and the drives' velocity loops wind
			 * up against each other. The measured current (per unit, the mean
			 * of its two wheels; their difference steers the pivot) projected
			 * into null(G) is that fighting; subtracting it, scaled, from both
			 * wheel speed targets of each unit gives way to it without changing
			 * the platform motion (the correction stays in null(G)). Integral,
			 * so a lasting mismatch (tyre wear) is cancelled completely; a
			 * proportional correction can't, it would need a gain above the
			 * stability limit set by the drives' velocity loops. Force
			 * integrates to velocity, which is what the drives control: a unit
			 * pushing harder than its share slows down, one that brakes speeds
			 * up, both its wheels alike, until the fighting is gone.
			 *
			 * G is built per wheel unit, not per wheel, because the unit sits
			 * on a free pivot: only what it pushes as a whole takes part, along
			 * its heading h at its contact point p, so column i is [h_x, h_y, p
			 * x h]. When all units point the same way the platform cannot push
			 * sideways and G G^T is singular, so it is regularised; that is
			 * exactly the straight driving in which tyre-wear fighting shows
			 * up.
			 *
			 * Three things change as the platform comes to a stop, each
			 * weighted with the standstill weight so that none of them is a
			 * switch. Nothing has to be held on a flat floor, so every force is
			 * an opposing force: a yaw moment of the rolling forces, the
			 * wind-up of a turn, is then held by the contact side forces, and
			 * leaving the yaw row out of G makes it part of the null space;
			 * only what a slope needs, net force in x and y, stays. The two
			 * wheels of a unit may hold the pivot torque against each other, so
			 * they give way to their difference in current as well, one forward
			 * and one backward, until the pivot settles; while driving that
			 * difference is steering, so it decays. And since the units roll
			 * against each other while relaxing, the odometry pose at the stop
			 * is held: the integral of the odometry velocity has to stay zero.
			 * That hold acts on the motion the ramp did not ask for, odometry
			 * minus ramped velocity, not on the odometry alone, which would
			 * also count the last of a planned stop and then pull back against
			 * the rolling resistance for good.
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

			/**
			 * @brief: Null-space gain [(m/s) per currentlimit per s], the
			 * currents being given as a fraction of the model's currentlimit; 0
			 * disables the correction. Default 0.3 (simulation, KD108).
			 */
			void setNullSpaceGain(float gain);

			/**
			 * @brief: Position hold at standstill while the correction runs
			 * [1/s].
			 */
			void setStandstillHoldGain(float gain);

			/**
			 * @brief: Clears the null-space correction (when the driver
			 * deactivates).
			 */
			void resetNullSpaceCorrection();

			/**
			 * @brief: How much the platform stands still, 0..1: 1 with nothing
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
			 * rolls: a unit pointing the wrong way can't follow the platform,
			 * and pointing backwards it can't turn round at all, because the
			 * contact force then pushes it away from its direction instead of
			 * into it. So the velocity ramp runs towards the command scaled by
			 * the alignment of the worst unit, and speed builds only as the
			 * units align, at the normal ramp. Per unit the factor is the
			 * projection of the motion on its heading, cos(error) clipped at 0,
			 * the share of the platform velocity it can deliver by rolling.
			 *
			 * The error is measured against the direction the unit is steered
			 * to (steeringDirection()), not against the command: the command
			 * jumps while the motion follows the ramp, and a unit tracking the
			 * ramped direction is not scrubbing however far the command has
			 * moved away. Measured against the command, every change of
			 * direction throttled the platform instead.
			 *
			 * Call once per control cycle with all raw pivot angles, before
			 * calculatePlatformRampedVelocities().
			 */
			void updateAlignment(const std::vector<float> &raw_pivot_angle);

			/**
			 * @brief: How much of the command the worst wheel unit can follow,
			 * 0..1.
			 */
			float getAlignment() const { return alignment; }

			/**
			 * @brief: Pivot error at which a unit releases no speed any more
			 * [rad], clipped to 1 deg .. 90 deg. Default 90 deg (the plain
			 * projection); narrower holds the platform back harder while the
			 * units turn, at the price of speed dips.
			 */
			void setAlignmentRelease(float radians);

			/**
			 * @brief: Norm of the measured internal (null-space) current, a
			 * fighting/health indicator [fraction of currentlimit].
			 */
			float getInternalCurrentNorm() const;

			/**
			 * @brief: Commanded platform velocity [m/s, m/s, rad/s]; the ramp
			 * runs towards it. Values below 0.1 um/s are taken as zero.
			 */
			void setPlatformTargetVelocity(const float &vel_x, const float &vel_y, const float &vel_a);

			/**
			 * @brief: "pivot_steer" (the default) or "kinematic_projection";
			 * anything else is refused and leaves the current method in place.
			 */
			void setControlMethod(std::string method);

			/**
			 * @brief: Velocity, acceleration and deceleration limits of the
			 * ramp [m/s, m/s^2, rad/s, rad/s^2].
			 */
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

			/* speed at which kinematic_projection's caster steering levels off
			 * [m/s] (the name predates that controller) */
			float pivot_steer_speed = 2.0f;

			/* pivot_steer: alignment of the worst unit with the direction it is
			 * steered to, 0..1 */
			float alignment = 1.0f;

			/* pivot error releasing no speed any more [rad]
			 * (setAlignmentRelease) */
			float alignment_release = static_cast<float>(M_PI / 2.0);

			/* direction of the ramped velocity at each pivot in the last cycle,
			 * for the feed-forward rate below (NAN: none) */
			std::vector<float> previous_target_angle;

			/* that rate, low-pass filtered [rad/s] */
			std::vector<float> target_angle_rate;

			/* null-space correction */
			float null_space_gain = 0.3f;
			float internal_current_norm = 0.0f;
			float last_time_delta = 0.0f; /* [s] of the last ramping step */
			std::vector<float> null_space_correction; /* [m/s] per wheel unit, in null(G) */
			float standstill_hold_gain = 1.0f; /* [1/s] */
			bool hold_valid = false; /* previous_pose set */
			const float standstill_speed = 0.001f; /* [m/s] v0 of getStandstillWeight() */
			float pivot_radius_max = 0.0f; /* [m] */
			std::vector<float> standstill_relax; /* [m/s] per unit, right wheel +, left wheel - */
			float previous_pose[3] = {0.0f, 0.0f, 0.0f}; /* odometry pose of the last cycle */
			float hold_error[3] = {0.0f, 0.0f, 0.0f}; /* standstill-weighted unplanned motion */
	};

} /* namespace kelo */
#endif /* VELOCITY_PLATFORM_CONTROLLER_H */
