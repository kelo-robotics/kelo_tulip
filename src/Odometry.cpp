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

#include "kelo_tulip/Odometry.h"
#include <iostream>

namespace kelo {

Odometry::Odometry()
{
	odom_vel.resize(3, 0);
	odom_pose.resize(3, 0);
	encoder_initialized = false;
	abs_displacement = 0;

	pose_integration_method = PoseIntegrationMethod::MIDPOINT;
	velocity_calculation_method = VelocityCalculationMethod::WEIGHTED;
}

Odometry::~Odometry() {
}

void Odometry::initialize(const std::vector<WheelConfig>& configs)
{
	wheel_configs = configs;
	num_wheels = configs.size();
	prev_encoder.resize(num_wheels, std::vector<double> (3, 0));
	curr_encoder.resize(num_wheels, std::vector<double> (3, 0));
	curr_enc_vel.resize(num_wheels, std::vector<double> (3, 0));
	prev_ts.resize(num_wheels, 0);
	curr_ts.resize(num_wheels, 0);
}

void Odometry::updateOdometry(std::vector<std::vector<double> > enc_pos, std::vector<std::vector<double> > enc_vel, std::vector<uint64_t> ts) {
	if (!encoder_initialized) {
		prev_encoder = enc_pos;
		prev_ts = ts;
		encoder_initialized = true;
		t_last_odom = std::chrono::steady_clock::now();
	}
	curr_encoder = enc_pos;
	curr_enc_vel = enc_vel;
	curr_ts = ts;

	calculateAbsoluteDisplacement();

	//calculate time since last odometry calculation
	std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
	double dt = std::chrono::duration<double>(now - t_last_odom).count();
	t_last_odom = now;
	
	//calculate robot velocity
	if (velocity_calculation_method == VelocityCalculationMethod::SIMPLE)
		calculateRobotVelocitySimple(dt);
	else
		calculateRobotVelocityWeighted(dt);

	//calculate robot displacement and current pose
	if (pose_integration_method == PoseIntegrationMethod::ARC)
		calculateRobotPoseArc(dt);
	else
		calculateRobotPoseMidpoint(dt);
}

void Odometry::calculateAbsoluteDisplacement() {
	//count accumulative encoder value
	for (int i = 0; i < num_wheels; i++) {
		for (int k = 0; k < 2; k++) {
			double delta = Utils::clipAngle(curr_encoder[i][k] - prev_encoder[i][k]);
			abs_displacement += 0.25 * wheel_configs[i].model.diameter * fabs(delta);
		}
	}
}

void Odometry::calculateRobotVelocitySimple(double& dt) {
	std::vector<double> vel(3, 0);

	if (dt > 0) {
		for (int i = 0; i < num_wheels; i++) {
			double r_w = wheel_configs[i].model.diameter / 2.0;
			double d_w = wheel_configs[i].model.wheeldistance;
			double s_w = wheel_configs[i].model.casteroffset;
			double s_d_ratio = s_w / d_w;
			double wl = Utils::clipAngle(curr_encoder[i][0] - prev_encoder[i][0]) / dt;
			double wr = -Utils::clipAngle(curr_encoder[i][1] - prev_encoder[i][1]) / dt;
			double theta = Utils::clipAngle(curr_encoder[i][2] - wheel_configs[i].a);
			double dx = wheel_configs[i].x;
			double dy = wheel_configs[i].y;
			double dist = sqrt(dx * dx + dy * dy);
			double wangle = atan2(dy, dx);
			int sign = wheel_configs[i].reverseVelocity ? -1 : 1;
			vel[2] += r_w * (2 * (wr - wl) * s_d_ratio * cos(theta - wangle) + sign * (wr + wl) * sin(theta - wangle)) / dist;
			vel[0] += sign * r_w * ((wl + wr) * cos(theta)) + dy * vel[2]; // + sign * 2 * s_d_ratio * (wl - wr) * sin(theta));
			vel[1] += sign * r_w * ((wl + wr) * sin(theta)) - dx * vel[2]; // - sign * 2 * s_d_ratio * (wl - wr) * cos(theta));
		}
		prev_encoder = curr_encoder;
	}

	// averaging the wheel velocity
	int num_hub_wheels = 2 * num_wheels;
	if (num_wheels > 0) {
		odom_vel[0] = vel[0] / num_hub_wheels;
		odom_vel[1] = vel[1] / num_hub_wheels;
		odom_vel[2] = vel[2] / num_hub_wheels;
	}
}

void Odometry::calculateRobotVelocityWeighted(double& dt) {
	std::vector<double> rx, ry;
	rx.resize(num_wheels, 0);
	ry.resize(num_wheels, 0);

	//initialize the variables
	std::vector<double> vel(3, 0);

	for (int i = 0; i < num_wheels; i++) {
		double wl, wr, wp;
		double delta_ts = (curr_ts[i] - prev_ts[i]) * 0.000000001;
		if((delta_ts <= 0.0) || (delta_ts > 0.1))
		{
			// delta time too large, or zero, to calculate velocities from encoder position, use drive velocities
			wl = curr_enc_vel[i][0];
			wr = -curr_enc_vel[i][1];
			wp = curr_enc_vel[i][2];
		}
		else
		{
			wl = Utils::clipAngle(curr_encoder[i][0] - prev_encoder[i][0]) / delta_ts;
			wr = -Utils::clipAngle(curr_encoder[i][1] - prev_encoder[i][1]) / delta_ts;
			wp = Utils::clipAngle(curr_encoder[i][2] - prev_encoder[i][2]) / delta_ts;
			if (fabs(curr_enc_vel[i][2]) > 10 * M_PI) 
				wp = curr_enc_vel[i][2];
			dt = delta_ts;
		}
		if (wheel_configs[i].reverseVelocity) {
			wl *= -1.0;
			wr *= -1.0;
		}
		double theta = Utils::clipAngle(curr_encoder[i][2] - wheel_configs[i].a); // encoder_offset can be obtained from the yaml file or smartWheelDriver class
		double sin_theta = sin(theta);
		double cos_theta = cos(theta);

		// calculate velocity components in wheel frame
		double cx = 0.5 * (0.5 * wheel_configs[i].model.diameter) * (wl + wr);
		double cy = wp * wheel_configs[i].model.casteroffset;

		// transform to robot frame at pivot position
		rx[i] = (cx * cos_theta) - (cy * sin_theta);
		ry[i] = (cx * sin_theta) + (cy * cos_theta);
		// sum cartesian velocities
		vel[0] += rx[i];
		vel[1] += ry[i];
	}

	// calcultate cartesian velocity of robot center from average of all wheel units
	if (num_wheels > 1) {
		vel[0] /= num_wheels;
		vel[1] /= num_wheels;
	}

	double d_sum = 0.0;
	double v_sum = 0.0;
	for (int i = 0; i < num_wheels; i++) {
		// substract cartesian robot velocity from wheel velocity.
		// use reminder to calculate robot angular velocity.
		rx[i] -= vel[0];
		ry[i] -= vel[1];

		// distance from wheel pivot position to robot center
		double d = sqrt((wheel_configs[i].x * wheel_configs[i].x) + (wheel_configs[i].y * wheel_configs[i].y));
		if(d > 0.0)
		{
			double cos_gamma = wheel_configs[i].x / d;
			double sin_gamma = wheel_configs[i].y / d;
			// Angular velocity around robot center equals the normal velocity component,
			// from wheel pivot position to robot center, divided by distance to robot center.
			// By not dividing directly by the distance, but doing this later for with sum of distances,
			// the sensitivity for wheel positions close to the robot center are compensated. 
			//
			//      v1   v2   v3   v4
			//      -- + -- + -- + --
			//      d1   d2   d3   d4                               v1 + v2 + v3 + v4
			// va = ------------------ (standard solution)     va = ----------------- (weighted solution)
			//          num_wheels                                     d1 + d2 + d3 + d4   
			v_sum += (ry[i] * cos_gamma) - (rx[i] * sin_gamma);
			d_sum += d; 
		}
	}
	// calculate angular velocity of robot center from average of all wheel units
	if(d_sum > 0.0) vel[2] = v_sum / d_sum;
	
	odom_vel = vel;
	prev_encoder = curr_encoder;
	prev_ts = curr_ts;
}

void Odometry::calculateRobotPoseArc(double dt) {
	double dx, dy;
	if (fabs(odom_vel[2]) > 0.001) {
		double vlin = sqrt(odom_vel[0] * odom_vel[0] + odom_vel[1] * odom_vel[1]);
		double direction = atan2(odom_vel[1], odom_vel[0]);
		double circleRadius = fabs(vlin / odom_vel[2]);
		double sign = (odom_vel[2] < 0) ? -1.0 : 1.0;

		//displacement relative to direction of movement
		double dx_rel = circleRadius * sin (fabs(odom_vel[2]) * dt);
		double dy_rel = sign * circleRadius * (1 - cos(fabs(odom_vel[2]) * dt));

		//transform displacement to previous robot frame
		dx = dx_rel * cos(direction) - dy_rel * sin(direction);
		dy = dx_rel * sin(direction) + dy_rel * cos(direction);
	}
	else {
		dx = odom_vel[0] * dt;
		dy = odom_vel[1] * dt;
	}

	//transform displacement to odom frame
	odom_pose[0] += dx * cos(odom_pose[2]) - dy * sin(odom_pose[2]);
	odom_pose[1] += dx * sin(odom_pose[2]) + dy * cos(odom_pose[2]);
	odom_pose[2] = Utils::clipAngle(odom_pose[2] + odom_vel[2] * dt);
}

void Odometry::calculateRobotPoseMidpoint(double dt) {
	double dx = odom_vel[0] * dt;
	double dy = odom_vel[1] * dt;
	// simplify circle movement by line between last and current location
	double a_average = Utils::clipAngle(odom_pose[2] + (0.5 * odom_vel[2] * dt));
	double sin_a = sin(a_average);
	double cos_a = cos(a_average);
	// transform displacement to odom frame
	odom_pose[0] += (dx * cos_a) - (dy * sin_a);
	odom_pose[1] += (dx * sin_a) + (dy * cos_a);
	odom_pose[2] = Utils::clipAngle(odom_pose[2] + (odom_vel[2] * dt));
}

void Odometry::setOdometryPoseIntegrationMethod(std::string method) {
	if (method == "midpoint") {
		pose_integration_method = PoseIntegrationMethod::MIDPOINT;
	} else if (method == "arc") {
		pose_integration_method = PoseIntegrationMethod::ARC;
	} else {
		std::cout << "Pose integration method is not supported. Using the default pose integration method" << std::endl;
	}
}

void Odometry::setOdometryVelocityCalculationMethod(std::string method) {
	if (method == "simple") {
		velocity_calculation_method = VelocityCalculationMethod::SIMPLE;
	} else if (method == "weighted") {
		velocity_calculation_method = VelocityCalculationMethod::WEIGHTED;
	} else {
		std::cout << "Velocity calculation method is not supported. Using the default velocity calculation method" << std::endl;
	}
}

std::vector<double> Odometry::getOdometryVelocity() {
	return odom_vel;
}

std::vector<double> Odometry::getOdometryPose() {
	return odom_pose;
}

double Odometry::getAbsEncDisplacement() {
	return abs_displacement;
}

} //namespace kelo
