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


#ifndef ODOMETRY_H_
#define ODOMETRY_H_

#include "kelo_tulip/Utils.h"
#include "kelo_tulip/WheelConfig.h"
#include <array>
#include <chrono>
#include <cstdint>
#include <string>
#include <fstream>
#include <vector>

namespace kelo {
	
	class Odometry {
	public:
		Odometry();
		virtual ~Odometry();
		void initialize(const std::vector<WheelConfig>& configs);
		void updateOdometry(std::vector<std::vector<double> > enc_pos, std::vector<std::vector<double> > enc_vel, std::vector<uint64_t> ts);
		void setOdometryPoseIntegrationMethod(std::string method);
		void setOdometryVelocityCalculationMethod(std::string method);
		//! Platform velocity, averaged over the velocity filter time.
		std::vector<double> getOdometryVelocity();
		//! Averaging time of getOdometryVelocity() [s]: the publish period
		//! (default 0.02 s, the 50 Hz ROS loop). 0: the last cycle's velocity.
		void setVelocityFilterTime(double seconds);
		std::vector<double> getOdometryPose();
		double getAbsEncDisplacement();

	protected:
		void calculateAbsoluteDisplacement();
		void calculateRobotVelocitySimple(double& dt);
		void calculateRobotVelocityWeighted();
		// platform velocity from the velocities at the pivot positions
		std::vector<double> calculatePlatformVelocity(const std::vector<double>& vx, const std::vector<double>& vy, bool weighted) const;
		void calculateRobotPoseArc(double dt);
		void calculateRobotPoseMidpoint(double dt);
		void filterVelocity(double dt);

		enum class VelocityCalculationMethod {
			SIMPLE,
			WEIGHTED
		};

		enum class PoseIntegrationMethod {
			MIDPOINT,
			ARC
		};
		VelocityCalculationMethod velocity_calculation_method;
		PoseIntegrationMethod pose_integration_method;

		int num_wheels;
		std::vector<WheelConfig> wheel_configs;
		std::vector<std::vector<double> > prev_encoder;
		std::vector<std::vector<double> > curr_encoder;
		std::vector<std::vector<double> > curr_enc_vel;
		std::vector<uint64_t> curr_ts;
		std::vector<uint64_t> prev_ts;
		std::vector<double> odom_vel;            // last cycle, used for the pose
		std::vector<double> odom_vel_filtered;   // mean over velocity_window, published
		double velocity_window = 0.02;
		static constexpr int window_capacity = 1024;   // > window / cycle (20 at 1 kHz)
		std::vector<std::array<double, 4> > window_samples;   // (v * dt, dt), ring
		int window_head = 0, window_count = 0;
		std::array<double, 4> window_sum = {0.0, 0.0, 0.0, 0.0};
		std::vector<double> odom_pose;
		double abs_displacement;
		bool encoder_initialized;
		Utils::Clock::time_point t_last_odom;
	};

} //namespace kelo

#endif //ODOMETRY_H_
