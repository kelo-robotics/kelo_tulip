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
	odom_vel_filtered.resize(3, 0);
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
		t_last_odom = Utils::Clock::now();
	}
	curr_encoder = enc_pos;
	curr_enc_vel = enc_vel;
	curr_ts = ts;

	calculateAbsoluteDisplacement();

	//calculate time since last odometry calculation
	Utils::Clock::time_point now = Utils::Clock::now();
	double dt = std::chrono::duration<double>(now - t_last_odom).count();
	t_last_odom = now;
	
	//calculate robot velocity
	if (velocity_calculation_method == VelocityCalculationMethod::SIMPLE)
		calculateRobotVelocitySimple(dt);
	else
		calculateRobotVelocityWeighted();

	//calculate robot displacement and current pose
	if (pose_integration_method == PoseIntegrationMethod::ARC)
		calculateRobotPoseArc(dt);
	else
		calculateRobotPoseMidpoint(dt);

	filterVelocity(dt);
}

// The published velocity is the mean over the last velocity_window seconds
// (the publish period): a moving average has zeros at the publish rate and
// its multiples, so the per-cycle noise doesn't alias into the published
// samples, and it is the platform's mean velocity between two of them.
// Running sums over a ring buffer of (velocity * dt, dt).
void Odometry::filterVelocity(double dt) {
	if (dt <= 0.0)
		return;
	if (velocity_window <= 0.0) {
		odom_vel_filtered = odom_vel;
		return;
	}
	if (window_samples.empty())
		window_samples.assign(window_capacity, {0.0, 0.0, 0.0, 0.0});
	if (window_count == window_capacity) {   // full: drop the oldest regardless
		const std::array<double, 4>& old = window_samples[window_head];
		for (int k = 0; k < 4; k++)
			window_sum[k] -= old[k];
		window_head = (window_head + 1) % window_capacity;
		window_count--;
	}
	std::array<double, 4> sample = {odom_vel[0] * dt, odom_vel[1] * dt, odom_vel[2] * dt, dt};
	window_samples[(window_head + window_count) % window_capacity] = sample;
	window_count++;
	for (int k = 0; k < 4; k++)
		window_sum[k] += sample[k];
	// drop the oldest samples while the rest still covers the window
	while (window_count > 1 && window_sum[3] - window_samples[window_head][3] >= velocity_window) {
		const std::array<double, 4>& old = window_samples[window_head];
		for (int k = 0; k < 4; k++)
			window_sum[k] -= old[k];
		window_head = (window_head + 1) % window_capacity;
		window_count--;
	}
	for (int k = 0; k < 3; k++)
		odom_vel_filtered[k] = window_sum[k] / window_sum[3];
}

void Odometry::setVelocityFilterTime(double seconds) {
	velocity_window = seconds;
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
	if (dt <= 0) {
		odom_vel.assign(3, 0);
		return;
	}

	std::vector<double> vx(num_wheels, 0), vy(num_wheels, 0);
	for (int i = 0; i < num_wheels; i++) {
		double r_w = wheel_configs[i].model.diameter / 2.0;
		double d_w = wheel_configs[i].model.wheeldistance;
		double s_w = wheel_configs[i].model.casteroffset;
		double wl = Utils::clipAngle(curr_encoder[i][0] - prev_encoder[i][0]) / dt;
		double wr = -Utils::clipAngle(curr_encoder[i][1] - prev_encoder[i][1]) / dt;
		double theta = Utils::clipAngle(curr_encoder[i][2] - wheel_configs[i].a);

		// pivot velocity in wheel frame: rolling speed along the heading, and
		// caster offset times the rotation of the wheel unit normal to it
		double cx = 0.5 * r_w * (wl + wr);
		double cy = r_w * (wr - wl) * s_w / d_w;
		vx[i] = (cx * cos(theta)) - (cy * sin(theta));
		vy[i] = (cx * sin(theta)) + (cy * cos(theta));
	}
	prev_encoder = curr_encoder;

	odom_vel = calculatePlatformVelocity(vx, vy, false);
}

void Odometry::calculateRobotVelocityWeighted() {
	std::vector<double> rx, ry;
	rx.resize(num_wheels, 0);
	ry.resize(num_wheels, 0);

	for (int i = 0; i < num_wheels; i++) {
		double wl, wr, wp;
		// signed: a drive clock that went back (restart) counts as too large
		double delta_ts = (static_cast<int64_t>(curr_ts[i] - prev_ts[i])) * 0.000000001;
		if((delta_ts <= 0.0) || (delta_ts > 0.1))
		{
			// delta time too large, or zero, to calculate velocities from encoder position, use drive velocities
			wl = curr_enc_vel[i][0];
			wr = -curr_enc_vel[i][1];
			wp = curr_enc_vel[i][2];
			if (delta_ts > 0.0 || delta_ts < -0.1) {
				prev_encoder[i] = curr_encoder[i];
				prev_ts[i] = curr_ts[i];
			}
			// else the drive sent the same sample again (the drives aren't
			// synchronised to the master's cycle): keep the previous one, so
			// the next difference spans the whole interval
		}
		else
		{
			wl = Utils::clipAngle(curr_encoder[i][0] - prev_encoder[i][0]) / delta_ts;
			wr = -Utils::clipAngle(curr_encoder[i][1] - prev_encoder[i][1]) / delta_ts;
			wp = Utils::clipAngle(curr_encoder[i][2] - prev_encoder[i][2]) / delta_ts;
			if (fabs(curr_enc_vel[i][2]) > 10 * M_PI) 
				wp = curr_enc_vel[i][2];
			prev_encoder[i] = curr_encoder[i];
			prev_ts[i] = curr_ts[i];
		}
		double theta = Utils::clipAngle(curr_encoder[i][2] - wheel_configs[i].a);
		double sin_theta = sin(theta);
		double cos_theta = cos(theta);

		// calculate velocity components in wheel frame
		double cx = 0.5 * (0.5 * wheel_configs[i].model.diameter) * (wl + wr);
		double cy = wp * wheel_configs[i].model.casteroffset;

		// transform to robot frame at pivot position
		rx[i] = (cx * cos_theta) - (cy * sin_theta);
		ry[i] = (cx * sin_theta) + (cy * cos_theta);
	}

	// The pose is integrated over the time since the last update (dt), not
	// over one drive's timestamp interval: with an update every EtherCAT
	// cycle a drive's interval can span two cycles after a repeated sample,
	// and the motion would be counted twice.
	odom_vel = calculatePlatformVelocity(rx, ry, true);
}

std::vector<double> Odometry::calculatePlatformVelocity(const std::vector<double>& vx, const std::vector<double>& vy, bool weighted) const {
	std::vector<double> vel(3, 0);
	if (num_wheels == 0)
		return vel;

	// The mean of the pivot velocities is the velocity of the centroid of the
	// pivot positions, which is only the robot center for a symmetric layout.
	double x_c = 0.0, y_c = 0.0, vx_c = 0.0, vy_c = 0.0;
	for (int i = 0; i < num_wheels; i++) {
		x_c += wheel_configs[i].x;
		y_c += wheel_configs[i].y;
		vx_c += vx[i];
		vy_c += vy[i];
	}
	x_c /= num_wheels;
	y_c /= num_wheels;
	vx_c /= num_wheels;
	vy_c /= num_wheels;

	double d_sum = 0.0;
	double v_sum = 0.0;
	double w_sum = 0.0;
	int w_count = 0;
	for (int i = 0; i < num_wheels; i++) {
		// substract centroid velocity from wheel velocity.
		// use reminder to calculate robot angular velocity.
		double rx = vx[i] - vx_c;
		double ry = vy[i] - vy_c;

		// distance from wheel pivot position to the centroid
		double px = wheel_configs[i].x - x_c;
		double py = wheel_configs[i].y - y_c;
		double d = sqrt((px * px) + (py * py));
		if(d > 0.0)
		{
			double cos_gamma = px / d;
			double sin_gamma = py / d;
			// Angular velocity equals the normal velocity component, from wheel pivot
			// position to the centroid, divided by distance to the centroid.
			// By not dividing directly by the distance, but doing this later for with sum of distances,
			// the sensitivity for wheel positions close to the centroid are compensated.
			//
			//      v1   v2   v3   v4
			//      -- + -- + -- + --
			//      d1   d2   d3   d4                               v1 + v2 + v3 + v4
			// va = ------------------ (standard solution)     va = ----------------- (weighted solution)
			//          num_wheels                                     d1 + d2 + d3 + d4
			double v = (ry * cos_gamma) - (rx * sin_gamma);
			v_sum += v;
			d_sum += d;
			w_sum += v / d;
			w_count++;
		}
	}
	if (weighted) {
		if (d_sum > 0.0) vel[2] = v_sum / d_sum;
	} else {
		if (w_count > 0) vel[2] = w_sum / w_count;
	}

	// move the velocity from the centroid to the robot center: v = v_c - va x c
	vel[0] = vx_c + vel[2] * y_c;
	vel[1] = vy_c - vel[2] * x_c;
	return vel;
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
	return odom_vel_filtered;
}

std::vector<double> Odometry::getOdometryPose() {
	return odom_pose;
}

double Odometry::getAbsEncDisplacement() {
	return abs_displacement;
}

} //namespace kelo
