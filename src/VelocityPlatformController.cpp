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
		pivot_vel_damping_gain = 0.9;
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
		}
	}

	void VelocityPlatformController::calculatePlatformRampedVelocities()
	{
		boost::posix_time::ptime now = boost::posix_time::microsec_clock::local_time();

		// if this is called the first time, calculating time delta that way makes no sense
		if (first_ramping_call) {
			first_ramping_call = false;
			time_last_ramping = now;
			return;
		}

		float time_delta = (now - time_last_ramping).total_microseconds() / 1000000.0f;

		// velocity ramps
		if (platform_ramped_vel_.x >= 0) {
			platform_ramped_vel_.x = Utils::clip(platform_target_vel_.x,
				platform_ramped_vel_.x + time_delta * platform_limits_.max_acc_x,
				platform_ramped_vel_.x + time_delta * platform_limits_.max_dec_x
			);
		} else {
			platform_ramped_vel_.x = Utils::clip(platform_target_vel_.x,
				platform_ramped_vel_.x - time_delta * platform_limits_.max_dec_x,
				platform_ramped_vel_.x - time_delta * platform_limits_.max_acc_x
			);
		}

		if (platform_ramped_vel_.y >= 0) {
			platform_ramped_vel_.y = Utils::clip(platform_target_vel_.y,
				platform_ramped_vel_.y + time_delta * platform_limits_.max_acc_y,
				platform_ramped_vel_.y + time_delta * platform_limits_.max_dec_y
			);
		} else {
			platform_ramped_vel_.y = Utils::clip(platform_target_vel_.y,
				platform_ramped_vel_.y - time_delta * platform_limits_.max_dec_y,
				platform_ramped_vel_.y - time_delta * platform_limits_.max_acc_y
			);
		}

		if (platform_ramped_vel_.a >= 0) {
			platform_ramped_vel_.a = Utils::clip(platform_target_vel_.a,
				platform_ramped_vel_.a + time_delta * platform_limits_.max_acc_a,
				platform_ramped_vel_.a + time_delta * platform_limits_.max_dec_a
			);
		} else {
			platform_ramped_vel_.a = Utils::clip(platform_target_vel_.a,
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

		/* velocity target vector at pivot position */
		Point2D target_vel_at_pivot;
		target_vel_at_pivot.x = platform_ramped_vel_.x - (platform_ramped_vel_.a * wheel_param.pivot_position.y);
		target_vel_at_pivot.y = platform_ramped_vel_.y + (platform_ramped_vel_.a * wheel_param.pivot_position.x);

		/* target pivot vector to angle */
		float target_pivot_angle = atan2(target_vel_at_pivot.y, target_vel_at_pivot.x);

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
		float delta_vel = pivot_error * wheel_param.pivot_kp;

		/* target velocity of the wheel (dot product with unit pivot vector) */
		float vel_l = target_vel_vec_l.x * unit_pivot_vector.x + target_vel_vec_l.y * unit_pivot_vector.y;
		float vel_r = target_vel_vec_r.x * unit_pivot_vector.x + target_vel_vec_r.y * unit_pivot_vector.y;
		if (wheel_param.reverse_velocity) {
			vel_l *= -1;
			vel_r *= -1;
		}
        
		float target_vel_l = Utils::clip(vel_l + delta_vel,
													wheel_param.max_linear_velocity,
													-wheel_param.max_linear_velocity);
        
		float target_vel_r = Utils::clip(vel_r - delta_vel,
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
        
		/* Add damping to the normal velocity */
		float vel_lin = sqrt(target_vel_at_pivot.x * target_vel_at_pivot.x + target_vel_at_pivot.y * target_vel_at_pivot.y);
		float max_vx = std::max(platform_limits_.max_vel_x, fabs(platform_limits_.min_vel_x));
		float max_vy = std::max(platform_limits_.max_vel_y, fabs(platform_limits_.min_vel_y));
		float max_linear_vel = sqrt(max_vx * max_vx + max_vy * max_vy);
		float damping = pivot_vel_damping_gain * vel_lin / max_linear_vel;
		target_vel_normal_at_pivot -= damping * target_vel_normal_at_pivot;
        
		/* Calculate wheel velocities*/
		float vel_l = target_vel_proj_at_pivot + (target_vel_normal_at_pivot * (wheel_param.relative_position_l.y / wheel_param.relative_position_l.x));
		float vel_r = target_vel_proj_at_pivot + (target_vel_normal_at_pivot * (wheel_param.relative_position_r.y / wheel_param.relative_position_r.x));

		if (wheel_param.reverse_velocity)
		{
			vel_l *= -1;
			vel_r *= -1;
		}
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
		} 
		else if (method == "kinematic_projection") {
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
