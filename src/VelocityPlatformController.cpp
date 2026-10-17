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


#include <kelo_tulip/VelocityPlatformController.h>
#include <algorithm>
#include <cmath>
#include <math.h>

namespace kelo
{

	VelocityPlatformController::VelocityPlatformController()
	{
		platform_target_vel_.x = 0.0f;
		platform_target_vel_.y = 0.0f;
		platform_target_vel_.a = 0.0f;

		platform_ramped_vel_.x = 0.0f;
		platform_ramped_vel_.y = 0.0f;
		platform_ramped_vel_.a = 0.0f;
        
        // set default limits
		platform_limits_.max_vel_x = 1.0;
		platform_limits_.max_vel_y = 1.0;
		platform_limits_.max_vel_a = 1.0;
		platform_limits_.min_vel_x = -1.0;
		platform_limits_.min_vel_y = -1.0;
		platform_limits_.min_vel_a = -1.0;
		platform_limits_.max_acc_x = 0.5;
		platform_limits_.max_acc_y = 0.5;
		platform_limits_.max_acc_a = 0.5;
		platform_limits_.max_dec_x = -0.5;
		platform_limits_.max_dec_y = -0.5;
		platform_limits_.max_dec_a = -0.5;
        
		first_ramping_call = true;
		control_method = ControlMethod::PIVOT_STEER;

	}

	VelocityPlatformController::~VelocityPlatformController()
	{
	}

	void VelocityPlatformController::initialise(const std::vector<WheelConfig>& wheel_configs)
	{
		unsigned int num_of_wheels = wheel_configs.size();

		wheel_params_.clear();

		for ( size_t i = 0; i < num_of_wheels; i++ )
		{
			float wheel_diameter = wheel_configs[i].model.diameter;
			float wheel_caster = wheel_configs[i].model.casteroffset;
			float wheel_distance = wheel_configs[i].model.wheeldistance;
			float velocity_limit = wheel_configs[i].model.velocitylimit;

			WheelParamVelocity wheel_param;
			wheel_param.relative_position_l.x = -1 * wheel_caster;
			wheel_param.relative_position_l.y = 0.5 * wheel_distance;
			wheel_param.relative_position_r.x = -1 * wheel_caster;
			wheel_param.relative_position_r.y = -0.5 * wheel_distance;
			wheel_param.angular_to_linear_velocity = 0.5 * wheel_diameter;
			wheel_param.linear_to_angular_velocity = 1.0 / wheel_param.angular_to_linear_velocity;
			wheel_param.max_linear_velocity = velocity_limit * wheel_param.angular_to_linear_velocity;
			wheel_param.pivot_kp = 0.2f;
			wheel_param.wheel_diameter = wheel_diameter;
			wheel_param.max_pivot_error = M_PI * 0.25f;

			wheel_param.pivot_position.x = wheel_configs[i].x;
			wheel_param.pivot_position.y = wheel_configs[i].y;
			wheel_param.pivot_offset = wheel_configs[i].a;
			wheel_param.reverse_velocity = wheel_configs[i].reverseVelocity;
            
			wheel_params_.push_back(wheel_param);
			pivot_radius_max = std::max(pivot_radius_max,
				static_cast<float>(std::hypot(wheel_configs[i].x, wheel_configs[i].y)));
		}
	}

	void VelocityPlatformController::calculatePlatformRampedVelocities()
	{
		Utils::Clock::time_point now = Utils::Clock::now();

		// if this is called the first time, calculating time delta that way makes no sense
		if (first_ramping_call) {
			first_ramping_call = false;
			time_last_ramping = now;
			return;
		}

		float time_delta = Utils::elapsedMs(time_last_ramping, now) / 1000.0f;
		last_time_delta = time_delta;

		// pivot_steer: no speed until the units are aligned (see updateAlignment)
		Attitude2D target = platform_target_vel_;
		target.x *= alignment;
		target.y *= alignment;
		target.a *= alignment;

		// velocity ramps
		if (platform_ramped_vel_.x >= 0) {
			platform_ramped_vel_.x = Utils::clip(target.x,
				platform_ramped_vel_.x + time_delta * platform_limits_.max_acc_x,
				platform_ramped_vel_.x + time_delta * platform_limits_.max_dec_x
			);
		} else {
			platform_ramped_vel_.x = Utils::clip(target.x,
				platform_ramped_vel_.x - time_delta * platform_limits_.max_dec_x,
				platform_ramped_vel_.x - time_delta * platform_limits_.max_acc_x
			);
		}

		if (platform_ramped_vel_.y >= 0) {
			platform_ramped_vel_.y = Utils::clip(target.y,
				platform_ramped_vel_.y + time_delta * platform_limits_.max_acc_y,
				platform_ramped_vel_.y + time_delta * platform_limits_.max_dec_y
			);
		} else {
			platform_ramped_vel_.y = Utils::clip(target.y,
				platform_ramped_vel_.y - time_delta * platform_limits_.max_dec_y,
				platform_ramped_vel_.y - time_delta * platform_limits_.max_acc_y
			);
		}

		if (platform_ramped_vel_.a >= 0) {
			platform_ramped_vel_.a = Utils::clip(target.a,
				platform_ramped_vel_.a + time_delta * platform_limits_.max_acc_a,
				platform_ramped_vel_.a + time_delta * platform_limits_.max_dec_a
			);
		} else {
			platform_ramped_vel_.a = Utils::clip(target.a,
				platform_ramped_vel_.a - time_delta * platform_limits_.max_dec_a,
				platform_ramped_vel_.a - time_delta * platform_limits_.max_acc_a
			);
		}
        
		// velocity limits
		platform_ramped_vel_.x = Utils::clip(platform_ramped_vel_.x, platform_limits_.max_vel_x, platform_limits_.min_vel_x);
		platform_ramped_vel_.y = Utils::clip(platform_ramped_vel_.y, platform_limits_.max_vel_y, platform_limits_.min_vel_y);
		platform_ramped_vel_.a = Utils::clip(platform_ramped_vel_.a, platform_limits_.max_vel_a, platform_limits_.min_vel_a);

		time_last_ramping = now;
	}

	void VelocityPlatformController::calculateWheelTargetVelocity(
			const size_t &wheel_index,
			const float &raw_pivot_angle,
			float &target_ang_vel_l,
			float &target_ang_vel_r)
	{
		if (control_method == ControlMethod::KINEMATIC_PROJECTION) {
			calculateWheelTargetVelocityKinematicProjection(
				wheel_index, raw_pivot_angle, target_ang_vel_l, target_ang_vel_r);
		} else {
			calculateWheelTargetVelocityPivotSteer(
				wheel_index, raw_pivot_angle, target_ang_vel_l, target_ang_vel_r);
		}
	}

	void VelocityPlatformController::calculateWheelTargetVelocityPivotSteer(
			const size_t &wheel_index,
			const float &raw_pivot_angle,
			float &target_ang_vel_l,
			float &target_ang_vel_r)
	{
		/* At standstill the units must not steer (they would turn to face
		 * the front): the steering terms fade out with the standstill
		 * weight, and with nothing commanded the wheel speeds are zero. */
		const float steer = 1.0f - getStandstillWeight();

		const WheelParamVelocity &wheel_param = wheel_params_[wheel_index];

		/* pivot angle w.r.t. front of platform (between -pi and pi) */
		float pivot_angle = Utils::clipAngle(raw_pivot_angle - wheel_param.pivot_offset);

		/* pivot angle to unity vector */
		Point2D unit_pivot_vector;
		unit_pivot_vector.x = cos(pivot_angle);
		unit_pivot_vector.y = sin(pivot_angle); 

		/* position of wheels relative to platform centre */
		Point2D position_l, position_r;
		position_l.x = (wheel_param.relative_position_l.x * unit_pivot_vector.x
						- wheel_param.relative_position_l.y * unit_pivot_vector.y)
						+ wheel_param.pivot_position.x;
		position_l.y = (wheel_param.relative_position_l.x * unit_pivot_vector.y
						+ wheel_param.relative_position_l.y * unit_pivot_vector.x)
						+ wheel_param.pivot_position.y;
		position_r.x = (wheel_param.relative_position_r.x * unit_pivot_vector.x
						- wheel_param.relative_position_r.y * unit_pivot_vector.y)
						+ wheel_param.pivot_position.x;
		position_r.y = (wheel_param.relative_position_r.x * unit_pivot_vector.y
						+ wheel_param.relative_position_r.y * unit_pivot_vector.x)
						+ wheel_param.pivot_position.y;

		/* The wheels roll without side slip only if they point along the
		 * velocity of their contact point, not of the pivot: the contact sits
		 * casteroffset behind the pivot, so when the platform turns the two
		 * differ (1.6 deg for 1 cm at 0.35 m from the centre), and holding the
		 * pivot's direction makes the tyres scrub sideways. Contact point
		 * from the current heading: midway between the wheels. */
		Point2D contact;
		contact.x = 0.5f * (position_l.x + position_r.x);
		contact.y = 0.5f * (position_l.y + position_r.y);
		/* The direction is the ramped velocity plus the command, weighted by
		 * v0^2 / (|v|^2 + v0^2) of the ramped speed at the contact point
		 * (v0 = 2 cm/s): while the units turn the ramp is held at zero (see
		 * updateAlignment) and the command shows where to turn to; when a
		 * reversal ramps through zero the direction changes over smoothly.
		 * At speed the command's weight is negligible: any offset from the
		 * actual motion makes the tyres scrub (0.25 deg doubles the current
		 * in a figure 8). */
		float ramped_x = platform_ramped_vel_.x - (platform_ramped_vel_.a * contact.y);
		float ramped_y = platform_ramped_vel_.y + (platform_ramped_vel_.a * contact.x);
		const float v0 = 0.02f;
		float command_share = v0 * v0 / (ramped_x * ramped_x + ramped_y * ramped_y + v0 * v0);
		Attitude2D blend;
		blend.x = platform_ramped_vel_.x + command_share * platform_target_vel_.x;
		blend.y = platform_ramped_vel_.y + command_share * platform_target_vel_.y;
		blend.a = platform_ramped_vel_.a + command_share * platform_target_vel_.a;
		Point2D direction;
		direction.x = blend.x - (blend.a * contact.y);
		direction.y = blend.y + (blend.a * contact.x);

		/* target pivot vector to angle */
		float target_pivot_angle = atan2(direction.y, direction.x);

		/* calculate error pivot angle as shortest route */
		float pivot_error = Utils::getShortestAngle(target_pivot_angle, pivot_angle);

		/* limit pivot velocity */
		pivot_error = Utils::clip(pivot_error, wheel_param.max_pivot_error, -wheel_param.max_pivot_error);

		/* target velocity vector at wheel position */
		Point2D target_vel_vec_l, target_vel_vec_r;
		target_vel_vec_l.x = platform_ramped_vel_.x - (platform_ramped_vel_.a * position_l.y);
		target_vel_vec_l.y = platform_ramped_vel_.y + (platform_ramped_vel_.a * position_l.x);
		target_vel_vec_r.x = platform_ramped_vel_.x - (platform_ramped_vel_.a * position_r.y);
		target_vel_vec_r.y = platform_ramped_vel_.y + (platform_ramped_vel_.a * position_r.x);

		/* differential correction speed to minimise pivot_error */
		float delta_vel = steer * pivot_error * wheel_param.pivot_kp;

		/* Feed-forward of the pivot rate. With velocity-controlled wheels the
		 * pivot turns exactly as fast as the wheel difference commands; when
		 * the turning radius changes (figure 8, curves) the target direction
		 * turns relative to the platform, and the P term alone lags until the
		 * contact forces turn the pivot against the drives, at their current
		 * limit. The rate is taken at the pivot: the contact point moves
		 * with the measured pivot angle, and differentiating that amplifies
		 * encoder noise. It
		 * is low-pass filtered (50 ms): the ramp changes its acceleration in
		 * steps with every new command, and an unfiltered rate makes the
		 * wheel difference jump that the pivot inertia can't follow
		 * (chatter at the current limit). */
		if (previous_target_angle.size() != wheel_params_.size()) {
			previous_target_angle.assign(wheel_params_.size(), NAN);
			target_angle_rate.assign(wheel_params_.size(), 0.0f);
		}
		float previous = previous_target_angle[wheel_index];
		/* from the ramped velocity only (the command changes in steps); its
		 * direction is undefined near zero speed, so the rate fades out
		 * there (weight |v|^2 / (|v|^2 + v0^2), v0 = 2 cm/s) */
		float pivot_vel_x = platform_ramped_vel_.x - (platform_ramped_vel_.a * wheel_param.pivot_position.y);
		float pivot_vel_y = platform_ramped_vel_.y + (platform_ramped_vel_.a * wheel_param.pivot_position.x);
		float rate_angle = atan2(pivot_vel_y, pivot_vel_x);
		float speed2 = pivot_vel_x * pivot_vel_x + pivot_vel_y * pivot_vel_y;
		float rate_weight = speed2 / (speed2 + 0.02f * 0.02f);
		previous_target_angle[wheel_index] = rate_angle;
		if (!std::isnan(previous) && last_time_delta > 0.0f) {
			/* saturated: a reversal turns the direction by up to pi in one
			 * cycle; that is no rate, and only leaves a small, filtered blip */
			const float max_rate = 2.0f;   // [rad/s]
			float step = Utils::getShortestAngle(rate_angle, previous);
			float rate = rate_weight * Utils::clip(step / last_time_delta, max_rate, -max_rate);
			float k = last_time_delta / (0.05f + last_time_delta);
			target_angle_rate[wheel_index] += k * (rate - target_angle_rate[wheel_index]);
			float wheel_distance = wheel_param.relative_position_l.y - wheel_param.relative_position_r.y;
			delta_vel += steer * 0.5f * wheel_distance * target_angle_rate[wheel_index];
		}

		/* target velocity of the wheel (dot product with unit pivot vector) */
		float vel_l = target_vel_vec_l.x * unit_pivot_vector.x + target_vel_vec_l.y * unit_pivot_vector.y;
		float vel_r = target_vel_vec_r.x * unit_pivot_vector.x + target_vel_vec_r.y * unit_pivot_vector.y;
        
		float target_vel_l = Utils::clip(vel_l - delta_vel,
													wheel_param.max_linear_velocity,
													-wheel_param.max_linear_velocity);
        
		float target_vel_r = Utils::clip(vel_r + delta_vel,
													wheel_param.max_linear_velocity,
													-wheel_param.max_linear_velocity);

		/* convert from linear to angular velocity */
		target_ang_vel_l = target_vel_l * wheel_param.linear_to_angular_velocity;
		target_ang_vel_r = target_vel_r * wheel_param.linear_to_angular_velocity;
	}
	
	void VelocityPlatformController::calculateWheelTargetVelocityKinematicProjection(
			const size_t &wheel_index,
			const float &raw_pivot_angle,
			float &target_ang_vel_l,
			float &target_ang_vel_r)
	{
		/* command 0 angular vel when platform has been commanded 0 vel
		 * If this is not done, then the wheels pivot to face front of platform
		 * even when the platform is commanded zero velocity.
		 */
		if ( platform_ramped_vel_.x == 0 && platform_ramped_vel_.y == 0 && platform_ramped_vel_.a == 0 )
		{
			target_ang_vel_l = 0.0f;
			target_ang_vel_r = 0.0f;
			return;
		}

		const WheelParamVelocity &wheel_param = wheel_params_[wheel_index];

		/* pivot angle w.r.t. front of platform (between -pi and pi) */
		float pivot_angle = Utils::clipAngle(raw_pivot_angle - wheel_param.pivot_offset);

		/* pivot angle to unity vector */
		Point2D unit_pivot_vector;
		unit_pivot_vector.x = cos(pivot_angle);
		unit_pivot_vector.y = sin(pivot_angle); 

		/* velocity target vector at pivot position */
		Point2D target_vel_at_pivot;
		target_vel_at_pivot.x = platform_ramped_vel_.x - (platform_ramped_vel_.a * wheel_param.pivot_position.y);
		target_vel_at_pivot.y = platform_ramped_vel_.y + (platform_ramped_vel_.a * wheel_param.pivot_position.x);

		/* Project on measured pivot angle */
		float target_vel_proj_at_pivot = ((target_vel_at_pivot.x * unit_pivot_vector.x) + (target_vel_at_pivot.y * unit_pivot_vector.y));
		float target_vel_normal_at_pivot = ((target_vel_at_pivot.y * unit_pivot_vector.x) - (target_vel_at_pivot.x * unit_pivot_vector.y));
        
		/* The normal velocity turns the unit about its pivot at
		 * normal / casteroffset: the full kinematic rate, a steering gain of
		 * speed / casteroffset (100/s per m/s) that the drives can't follow at
		 * speed. It is scaled by 1 / (1 + v / v_c): the steering speed
		 * (scale * v) levels off at v_c, and the scale never reaches zero.
		 * It used to be 1 - 0.9 * v / v_max with v_max from the translation
		 * limits (1.41 m/s), which turns negative above 1.57 m/s at a pivot
		 * (rotation adds to the translation): the unit was then steered away,
		 * to 180 deg, caster leading, and stayed there. v_c = 2 m/s from
		 * kelo_sim (GUIDO moves and an 8-unit platform turning at 1 m/s and
		 * 1 rad/s): lower values make the units lag in curves. */
		/* Only the correction is scaled: a unit turning with the platform
		 * (va) needs normal = va * casteroffset; scaling that too makes the
		 * units lag the platform's rotation with a lasting pivot error, and
		 * scrub. */
		float vel_lin = sqrt(target_vel_at_pivot.x * target_vel_at_pivot.x + target_vel_at_pivot.y * target_vel_at_pivot.y);
		float caster = -wheel_param.relative_position_l.x;
		float normal_with_platform = platform_ramped_vel_.a * caster;
		target_vel_normal_at_pivot = normal_with_platform
			+ (target_vel_normal_at_pivot - normal_with_platform) / (1.0f + vel_lin / pivot_steer_speed);
        
		/* Calculate wheel velocities*/
		float vel_l = target_vel_proj_at_pivot + (target_vel_normal_at_pivot * (wheel_param.relative_position_l.y / wheel_param.relative_position_l.x));
		float vel_r = target_vel_proj_at_pivot + (target_vel_normal_at_pivot * (wheel_param.relative_position_r.y / wheel_param.relative_position_r.x));

		float target_vel_l = Utils::clip(vel_l, wheel_param.max_linear_velocity, -wheel_param.max_linear_velocity);
		float target_vel_r = Utils::clip(vel_r, wheel_param.max_linear_velocity, -wheel_param.max_linear_velocity);

		/* convert from linear to angular velocity */
		target_ang_vel_l = target_vel_l * wheel_param.linear_to_angular_velocity;
		target_ang_vel_r = target_vel_r * wheel_param.linear_to_angular_velocity;
	}

	std::ostream& operator << (std::ostream &out, const VelocityPlatformController& controller)
	{
		out << "num_of_wheels: " << controller.wheel_params_.size() << std::endl;

		for ( size_t i = 0; i < controller.wheel_params_.size(); i++ )
		{
			out << "wheel: " << i << std::endl;
			out << controller.wheel_params_[i] << std::endl;
			out << "------------------" << std::endl;
		}

		out << "target_vel: " << controller.platform_target_vel_ << std::endl;
		out << "ramped_vel: " << controller.platform_ramped_vel_ << std::endl;
		return out;
	}

	namespace {

	// Inverts a symmetric 3x3 matrix; false if it is singular.
	bool invert3(const float m[3][3], float inv[3][3])
	{
		float c00 = m[1][1] * m[2][2] - m[1][2] * m[2][1];
		float c01 = m[1][2] * m[2][0] - m[1][0] * m[2][2];
		float c02 = m[1][0] * m[2][1] - m[1][1] * m[2][0];
		float det = m[0][0] * c00 + m[0][1] * c01 + m[0][2] * c02;
		if (fabs(det) < 1e-12f)
			return false;
		float k = 1.0f / det;
		inv[0][0] = c00 * k;
		inv[0][1] = (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * k;
		inv[0][2] = (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * k;
		inv[1][0] = c01 * k;
		inv[1][1] = (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * k;
		inv[1][2] = (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * k;
		inv[2][0] = c02 * k;
		inv[2][1] = (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * k;
		inv[2][2] = (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * k;
		return true;
	}

	// out = (I - G^T (G G^T)^-1 G) in: the part of `in` in null(G). g has 3 rows.
	void projectNull(const std::vector<float> g[3], const float ggt_inv[3][3],
			const std::vector<float> &in, std::vector<float> &out)
	{
		size_t m = in.size();
		float w[3] = {0.0f, 0.0f, 0.0f};
		for (int a = 0; a < 3; a++)
			for (size_t j = 0; j < m; j++)
				w[a] += g[a][j] * in[j];
		float l[3] = {0.0f, 0.0f, 0.0f};
		for (int a = 0; a < 3; a++)
			for (int b = 0; b < 3; b++)
				l[a] += ggt_inv[a][b] * w[b];
		out.resize(m);
		for (size_t j = 0; j < m; j++)
			out[j] = in[j] - (g[0][j] * l[0] + g[1][j] * l[1] + g[2][j] * l[2]);
	}

	} // namespace

	void VelocityPlatformController::applyNullSpaceCorrection(
			const std::vector<float> &raw_pivot_angle,
			const std::vector<float> &current_l,
			const std::vector<float> &current_r,
			const std::vector<double> &odometry_pose,
			std::vector<float> &target_ang_vel_l,
			std::vector<float> &target_ang_vel_r)
	{
		// Per wheel unit, not per wheel: the unit sits on a free pivot, so the
		// difference between its two wheels steers it, and that belongs to the
		// pivot controller. Only what the unit pushes as a whole, the mean of
		// its wheels, takes part: along its heading h at its contact point p,
		// so column i of the wrench map G is [h_x, h_y, p x h]. With N units
		// null(G) has N - 3 dimensions: the units pushing against each other.
		const size_t n = wheel_params_.size();

		std::vector<float> g[3] = {std::vector<float>(n), std::vector<float>(n), std::vector<float>(n)};
		for (size_t i = 0; i < n; i++) {
			const WheelParamVelocity &wp = wheel_params_[i];
			float pivot_angle = Utils::clipAngle(raw_pivot_angle[i] - wp.pivot_offset);
			float hx = cos(pivot_angle), hy = sin(pivot_angle);
			// contact point: midway between the wheels, behind the pivot
			float rx = 0.5f * (wp.relative_position_l.x + wp.relative_position_r.x);
			float ry = 0.5f * (wp.relative_position_l.y + wp.relative_position_r.y);
			float px = rx * hx - ry * hy + wp.pivot_position.x;
			float py = rx * hy + ry * hx + wp.pivot_position.y;
			g[0][i] = hx;
			g[1][i] = hy;
			g[2][i] = px * hy - py * hx;
		}
		// At standstill on a flat floor nothing needs to be held, so every
		// force is an opposing force and removing it moves nothing. A yaw
		// moment of the rolling forces is then held by the contact side forces
		// (e.g. the wind-up of a turn): make it part of the null space by
		// leaving out the yaw row. Only what a slope needs, net force in x/y,
		// stays; the regularisation below keeps G G^T invertible. Weighted
		// with the standstill weight, so it fades in as the platform stops.
		const float standstill = getStandstillWeight();
		for (float &v : g[2])
			v *= 1.0f - standstill;

		float ggt[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
		for (int a = 0; a < 3; a++)
			for (int b = 0; b < 3; b++)
				for (size_t i = 0; i < n; i++)
					ggt[a][b] += g[a][i] * g[b][i];
		// When all units point the same way the platform can't push sideways
		// and G G^T is singular; regularising keeps the projector defined in
		// exactly the straight driving where tyre-wear fighting shows up.
		for (int a = 0; a < 3; a++)
			ggt[a][a] += 1e-6f;
		float ggt_inv[3][3];
		if (!invert3(ggt, ggt_inv)) {
			internal_current_norm = 0.0f;
			return;
		}

		std::vector<float> current(n), internal;
		for (size_t i = 0; i < n; i++)
			current[i] = 0.5f * (current_l[i] + current_r[i]);
		projectNull(g, ggt_inv, current, internal);
		float s = 0.0f;
		for (size_t i = 0; i < n; i++)
			s += internal[i] * internal[i];
		internal_current_norm = sqrt(s);

		if (null_space_correction.size() != n || null_space_gain <= 0.0f) {
			null_space_correction.assign(n, 0.0f);
			hold_valid = false;
			return;
		}

		// Force integrates to velocity, and velocity is what the drives
		// control, so the correction is the integral of the internal current: a
		// unit that pushes harder than its share slows down, one that brakes
		// speeds up, both wheels alike, until the fighting is gone. Slow (the
		// gain), so the drives' velocity loops settle in between. It is kept in
		// null(G), which turns with the pivots, so it doesn't move the
		// platform. It also runs at standstill: the units may then roll against
		// each other to relax the stress the drives would otherwise hold.
		// resetNullSpaceCorrection() clears it when the driver deactivates.
		std::vector<float> kept;
		projectNull(g, ggt_inv, null_space_correction, kept);
		std::vector<float> du(n);
		for (size_t i = 0; i < n; i++) {
			null_space_correction[i] = kept[i] - null_space_gain * internal[i] * last_time_delta;
			du[i] = null_space_correction[i];
		}

		// At standstill the platform position is what counts: the integral of
		// the odometry velocity has to stay zero. The units' relaxation doesn't
		// move the platform in theory; slip and the odometry's own weighting
		// let some through, which this holds. The hold error is the motion the
		// ramp didn't ask for (odometry minus ramped velocity), integrated with
		// the standstill weight w; it decays while the platform moves (rate
		// (1 - w) / 10 ms), and the hold acts with w. Counting the odometry
		// alone would also count the last of a planned stop, and the hold would
		// then pull back against the rolling resistance for good.
		if (standstill_relax.size() != n)
			standstill_relax.assign(n, 0.0f);
		if (odometry_pose.size() >= 3) {
			if (!hold_valid) {
				hold_valid = true;
				for (int k = 0; k < 3; k++)
					previous_pose[k] = odometry_pose[k];
			}
			// motion the ramp didn't ask for: odometry step minus ramped step (world frame)
			float c = cos(odometry_pose[2]), s = sin(odometry_pose[2]);
			float dt = last_time_delta;
			float dx = odometry_pose[0] - previous_pose[0] - (c * platform_ramped_vel_.x - s * platform_ramped_vel_.y) * dt;
			float dy = odometry_pose[1] - previous_pose[1] - (s * platform_ramped_vel_.x + c * platform_ramped_vel_.y) * dt;
			float da = Utils::clipAngle(odometry_pose[2] - previous_pose[2]) - platform_ramped_vel_.a * dt;
			float decay = std::min(1.0f, (1.0f - standstill) * dt / 0.01f);
			hold_error[0] += standstill * dx - decay * hold_error[0];
			hold_error[1] += standstill * dy - decay * hold_error[1];
			hold_error[2] += standstill * da - decay * hold_error[2];
			for (int k = 0; k < 3; k++)
				previous_pose[k] = odometry_pose[k];
			// error in the platform frame
			float k = standstill * standstill_hold_gain;
			float twist[3] = {-k * (c * hold_error[0] + s * hold_error[1]),
			                  -k * (-s * hold_error[0] + c * hold_error[1]),
			                  -k * hold_error[2]};
			// the units' rolling speeds for that twist: u = G^T t
			for (size_t i = 0; i < n; i++)
				du[i] += g[0][i] * twist[0] + g[1][i] * twist[1] + g[2][i] * twist[2];
		}
		// The two wheels of a unit may also hold the pivot torque against
		// each other: let them give way to their difference in current the
		// same way, one forward and one backward, so the pivot settles. Only
		// at standstill (weight w); while driving that difference is steering,
		// so it decays then (rate (1 - w) / 10 ms).
		float decay = std::min(1.0f, (1.0f - standstill) * last_time_delta / 0.01f);
		for (size_t i = 0; i < n; i++)
			standstill_relax[i] += -standstill * null_space_gain * 0.5f * (current_r[i] - current_l[i]) * last_time_delta
			                       - decay * standstill_relax[i];

		for (size_t i = 0; i < n; i++) {
			float w = du[i] * wheel_params_[i].linear_to_angular_velocity;
			float d = standstill_relax[i] * wheel_params_[i].linear_to_angular_velocity;
			target_ang_vel_l[i] += w - d;
			target_ang_vel_r[i] += w + d;
		}
	}

	void VelocityPlatformController::setStandstillHoldGain(float gain)
	{
		standstill_hold_gain = gain;
	}

	void VelocityPlatformController::setNullSpaceGain(float gain)
	{
		null_space_gain = gain;
	}

	void VelocityPlatformController::updateAlignment(const std::vector<float> &raw_pivot_angle)
	{
		alignment = 1.0f;
		if (control_method != ControlMethod::PIVOT_STEER)
			return;
		// full speed when every unit is within 0 deg of its direction, none
		// beyond 30 deg, linear in cos(error) between
		const float release = cos(M_PI / 6.0);
		for (size_t i = 0; i < wheel_params_.size() && i < raw_pivot_angle.size(); i++) {
			const WheelParamVelocity &wp = wheel_params_[i];
			// target direction of the unit: the commanded platform velocity at its pivot
			float tx = platform_target_vel_.x - platform_target_vel_.a * wp.pivot_position.y;
			float ty = platform_target_vel_.y + platform_target_vel_.a * wp.pivot_position.x;
			float pivot_angle = Utils::clipAngle(raw_pivot_angle[i] - wp.pivot_offset);
			float error = Utils::getShortestAngle(atan2(ty, tx), pivot_angle);
			float a = std::max(0.0f, (cos(error) - release) / (1.0f - release));
			// a unit counts by how fast it is to move: one near the centre of
			// rotation (or with nothing commanded) has no direction to align with
			float v2 = tx * tx + ty * ty;
			float weight = v2 / (v2 + standstill_speed * standstill_speed);
			alignment = std::min(alignment, 1.0f - weight * (1.0f - a));
		}
	}

	void VelocityPlatformController::resetNullSpaceCorrection()
	{
		null_space_correction.clear();
		standstill_relax.clear();
		hold_valid = false;
		for (float &e : hold_error)
			e = 0.0f;
	}

	float VelocityPlatformController::getStandstillWeight() const
	{
		// squared speeds of the ramp and the command; rotation counted at the
		// farthest pivot
		float r = pivot_radius_max;
		float v2 = platform_ramped_vel_.x * platform_ramped_vel_.x + platform_ramped_vel_.y * platform_ramped_vel_.y
		         + platform_ramped_vel_.a * platform_ramped_vel_.a * r * r
		         + platform_target_vel_.x * platform_target_vel_.x + platform_target_vel_.y * platform_target_vel_.y
		         + platform_target_vel_.a * platform_target_vel_.a * r * r;
		return standstill_speed * standstill_speed / (v2 + standstill_speed * standstill_speed);
	}

	float VelocityPlatformController::getInternalCurrentNorm() const
	{
		return internal_current_norm;
	}

	void VelocityPlatformController::setPlatformTargetVelocity(
			const float &vel_x,
			const float &vel_y,
			const float &vel_a)
	{
		platform_target_vel_.x = ( fabs(vel_x) < 0.0000001 ) ? 0.0 : vel_x;
		platform_target_vel_.y = ( fabs(vel_y) < 0.0000001 ) ? 0.0 : vel_y;
		platform_target_vel_.a = ( fabs(vel_a) < 0.0000001 ) ? 0.0 : vel_a;
	}

	void VelocityPlatformController::setControlMethod(std::string method)
	{
		if (method == "pivot_steer") {
			control_method = ControlMethod::PIVOT_STEER;
		} else if (method == "kinematic_projection") {
			control_method = ControlMethod::KINEMATIC_PROJECTION;
		} else {
			std::cout << "Control method is not supported. Using the default controller" << std::endl;
		}
	}

	void VelocityPlatformController::setMaxVelX(float x)
	{
		platform_limits_.max_vel_x = x;
	}

	void VelocityPlatformController::setMaxVelY(float x)
	{
		platform_limits_.max_vel_y = x;
	}

	void VelocityPlatformController::setMaxVelA(float x)
	{
		platform_limits_.max_vel_a = x;
	}

	void VelocityPlatformController::setMinVelX(float x)
	{
		platform_limits_.min_vel_x = x;
	}

	void VelocityPlatformController::setMinVelY(float x)
	{
		platform_limits_.min_vel_y = x;
	}

	void VelocityPlatformController::setMinVelA(float x)
	{
		platform_limits_.min_vel_a = x;
	}

	void VelocityPlatformController::setMaxAccX(float x)
	{
		platform_limits_.max_acc_x = x;
	}

	void VelocityPlatformController::setMaxAccY(float x)
	{
		platform_limits_.max_acc_y = x;
	}

	void VelocityPlatformController::setMaxAccA(float x)
	{
		platform_limits_.max_acc_a = x;
	}

	void VelocityPlatformController::setMaxDecX(float x)
	{
		platform_limits_.max_dec_x = x;
	}

	void VelocityPlatformController::setMaxDecY(float x)
	{
		platform_limits_.max_dec_y = x;
	}

	void VelocityPlatformController::setMaxDecA(float x)
	{
		platform_limits_.max_dec_a = x;
	}

	float VelocityPlatformController::getMaxVelX()
	{
		return platform_limits_.max_vel_x;
	}

	float VelocityPlatformController::getMaxVelY()
	{
		return platform_limits_.max_vel_y;
	}

	float VelocityPlatformController::getMaxVelA()
	{
		return platform_limits_.max_vel_a;
	}

} /* namespace kelo */
