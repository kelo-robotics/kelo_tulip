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

		/**
		 * @brief: One sample of every wheel: hub encoder positions and
		 * velocities and the drive timestamp. The pose is integrated over the
		 * time since the last call, not over a drive's timestamp interval: with
		 * an update every EtherCAT cycle that interval can span two cycles
		 * after a repeated sample, and the motion would be counted twice.
		 */
		void updateOdometry(std::vector<std::vector<double> > enc_pos, std::vector<std::vector<double> > enc_vel, std::vector<uint64_t> ts);

		/**
		 * @brief: "euler" or "runge_kutta" (default).
		 */
		void setOdometryPoseIntegrationMethod(std::string method);

		/**
		 * @brief: "weighted" (default) or "simple", see
		 * calculatePlatformVelocity().
		 */
		void setOdometryVelocityCalculationMethod(std::string method);

		/**
		 * @brief: Platform velocity, averaged over the velocity filter time:
		 * the mean over the last filter period, as running sums over a ring
		 * buffer of (velocity * dt, dt). A moving average has zeros at the
		 * publish rate and its multiples, so the per-cycle noise does not alias
		 * into the published samples, and it is the platform's mean velocity
		 * between two of them.
		 */
		std::vector<double> getOdometryVelocity();

		/**
		 * @brief: Averaging time of getOdometryVelocity() [s]: the publish
		 * period (default 0.02 s, the 50 Hz ROS loop). 0: the last cycle's
		 * velocity.
		 */
		void setVelocityFilterTime(double seconds);
		std::vector<double> getOdometryPose();
		double getAbsEncDisplacement();

	protected:
		void calculateAbsoluteDisplacement();
		void calculateRobotVelocitySimple(double& dt);
		void calculateRobotVelocityWeighted();

		/**
		 * @brief: Platform velocity from the velocities at the pivot positions.
		 *
		 * The angular velocity is the velocity normal to the line from a pivot
		 * to the centroid of the pivots, divided by the distance to it. The
		 * weighted solution does not divide per wheel but sums the normal
		 * velocities and divides by the sum of the distances, which removes the
		 * sensitivity to pivots close to the centroid:
		 *
		 *      v1   v2   v3   v4
		 *      -- + -- + -- + --
		 *      d1   d2   d3   d4                               v1 + v2 + v3 + v4
		 * va = ------------------ (simple)                va = ----------------- (weighted)
		 *          num_wheels                                  d1 + d2 + d3 + d4
		 */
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
		std::vector<double> odom_vel; /* last cycle, used for the pose */
		std::vector<double> odom_vel_filtered; /* mean over velocity_window, published */
		double velocity_window = 0.02;
		static constexpr int window_capacity = 1024; /* > window / cycle (20 at 1 kHz) */
		std::vector<std::array<double, 4> > window_samples; /* (v * dt, dt), ring */
		int window_head = 0, window_count = 0;
		std::array<double, 4> window_sum = {0.0, 0.0, 0.0, 0.0};
		std::vector<double> odom_pose;
		double abs_displacement;
		bool encoder_initialized;
		Utils::Clock::time_point t_last_odom;
	};

} /* namespace kelo */
#endif /* ODOMETRY_H_ */
