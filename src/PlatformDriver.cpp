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

#include "kelo_tulip/PlatformDriver.h"
#include <iostream>

extern "C" {
#include "kelo_tulip/soem/ethercat.h"
#include "kelo_tulip/soem/ethercattype.h"
#include "nicdrv.h"
#include "kelo_tulip/soem/ethercatbase.h"
#include "kelo_tulip/soem/ethercatmain.h"
#include "kelo_tulip/soem/ethercatconfig.h"
#include "kelo_tulip/soem/ethercatcoe.h"
#include "kelo_tulip/soem/ethercatdc.h"
#include "kelo_tulip/soem/ethercatprint.h"
}

namespace kelo {

PlatformDriver::PlatformDriver(const std::vector<WheelConfig>& wheelConfigs, const std::vector<WheelData>& wheelData)
	: wheelConfigs(wheelConfigs)
	, wheelData(wheelData)
{
	if (wheelConfigs.size() != wheelData.size()) { // should not happen
		std::cout << "Error: wheel data structs have inconsistent size\n";
	}

	nWheels = wheelConfigs.size();
	wheelEnabled.resize(nWheels, true);
	
	// status variables
	state = DRIVER_STATE_INIT;
	statusError = false;
	timestampError = false;
	canChangeActive = false;
	showedMessageChangeActive = false;
	stepCount = 0;

	wheelsetpointmin = 0.01;

	current_ts = 0;
	swErrorCount = 0;
	ethercatWkcError = false;

	flagReconnectSlave = false;

	encoderInitialized = false;
	encCalibrationTolerance = 100.0;
	abs_displacement = 0;
	prev_encoder.resize(nWheels, std::vector<double> (3, 0));
	prev_ts.resize(nWheels, 0);
	odom_vel.resize(3, 0);
	odom_pose.resize(3, 0);
	wheel_setpoint_ts.resize(nWheels, 0);
	wheel_sensor_ts.resize(nWheels, 0);
	processData.resize(nWheels);
	lastProcessData.resize(nWheels);

	velocityPlatformController.initialise(wheelConfigs);
	pose_integration_method = PoseIntegrationMethod::MIDPOINT;
	velocity_calculation_method = VelocityCalculationMethod::WEIGHTED;
}

PlatformDriver::~PlatformDriver() {
}

PlatformDriver::PlatformDriver(const PlatformDriver&) {
}

bool PlatformDriver::initEtherCAT2(ecx_contextt* ecx_context, int ecx_slavecount) {
	this->ecx_contextp = ecx_context;
	this->ecx_slavecount = ecx_slavecount;
	return true;
}

bool PlatformDriver::initEtherCAT(ec_slavet* ecx_slaves, int ecx_slavecount) {
	this->ecx_slaves = ecx_slaves;

	std::cout << "PlatformDriver InitEtherCAT\n";
	for (unsigned int i = 0; i < wheelConfigs.size(); i++) {
		int slave = wheelConfigs[i].ethercatNumber;
		std::cout << "Wheel #" << i << " is slave #" << slave << std::endl; 
		if (slave > ecx_slavecount) { // slaves start index 1
			std::cout << "Found only " << ecx_slavecount << " EtherCAT slaves, but config requires at least " << slave << std::endl; 
			return false;
		}

		if (ecx_slaves[slave].eep_id != 24137745 && ecx_slaves[slave].eep_id != 0 && ecx_slaves[slave].eep_id != 0x17010091 && ecx_slaves[slave].eep_id != 0x02001001) {
			std::cout << "EtherCAT slave #" << i << " has wrong id: " << ecx_slaves[slave].eep_id << std::endl;
			return false;
		}
	}

	return true;
}

bool PlatformDriver::step() {
	stepCount++;
	lastProcessData = processData;
	for (int i = 0; i < nWheels; i++)
		processData[i] = *getWheelProcessData(i);

	// TODO check if should take timestamp differently, or from each wheel separately
	if (nWheels > 0)
		current_ts = processData[0].sensor_ts; // TODO: atleast use firstWheel
	
	updateStatusError();

	switch (state) {
		case DRIVER_STATE_INIT:   return stepInit();
		case DRIVER_STATE_READY:  return stepReady();
		case DRIVER_STATE_ACTIVE: return stepActive();
		case DRIVER_STATE_ERROR:  return stepError();
		default: 
			doStop();
	}

	return true;
}

// in state init: wait and don't move until all wheels are enabled
bool PlatformDriver::stepInit() {
	doStop();

	bool ready = true;
	for (int wheel = 0; wheel < nWheels; wheel++)
		if (!hasWheelStatusEnabled(wheel) || hasWheelStatusError(wheel))
			ready = false;

	if (ready) {
		state = DRIVER_STATE_READY;
		initializeEncoders();
		std::cout << "PlatformDriver from INIT to READY" << std::endl;
	}

	if (stepCount > 500 && !ready) {
		std::cout << "Stopping platform driver, because wheels don't become ready." << std::endl;
		return false;
	}

	return true;
}

bool PlatformDriver::stepReady() {
	doStop();

	if (!statusError) {
		if (canChangeActive) {
			state = DRIVER_STATE_ACTIVE;
			std::cout << "PlatformDriver from READY to ACTIVE" << std::endl;
		}
		else if (!showedMessageChangeActive) {
			std::cout << "platform driver is ready, but waiting for signal to become active." << std::endl;
			showedMessageChangeActive = true;
		}
	}

	return true;
}

bool PlatformDriver::stepActive() {
	doControl();
	return true;
}

bool PlatformDriver::stepError() {
	// could check some condition if error has been resolved and change to ready state
	doStop();
	return true;
}

void PlatformDriver::reconnectSlave(int slave) {
	if(slave >= 0) flagReconnectSlave = true;
}

txpdo1_t* PlatformDriver::getWheelProcessData(unsigned int wheel) {
	// TODO: thread synchronization
	int slave = wheelConfigs[wheel].ethercatNumber;
	return (txpdo1_t*) ecx_slaves[slave].inputs;
}

void PlatformDriver::setWheelProcessData(unsigned int wheel, rxpdo1_t* data) {
	// TODO: thread synchronization
	int slave = wheelConfigs[wheel].ethercatNumber;
	rxpdo1_t* ecData = (rxpdo1_t*) ecx_slaves[slave].outputs;
	*ecData = *data;
}

const WheelData* PlatformDriver::getWheelData(unsigned int wheel) {
	return &wheelData[wheel];
}

bool PlatformDriver::hasWheelStatusEnabled(unsigned int wheel) {
	int status1 = processData[wheel].status1;
	return (status1 & STAT1_ENABLED1) > 0 && (status1 & STAT1_ENABLED2) > 0;
}

bool PlatformDriver::hasWheelStatusError(unsigned int wheel) {
	const int STATUS1a = 3;
	const int STATUS1b = 63;
	const int STATUS1disabled = 60;
	const int STATUS2 = 2051;

	int status1 = processData[wheel].status1;
	int status2 = processData[wheel].status2;

	//return (status1 != STATUS1a && status1 != STATUS1b && status1 != STATUS1disabled) || (status2 != STATUS2);
	return (status1 != STATUS1a && status1 != STATUS1b && status1 != STATUS1disabled) ||
			(status2 != STATUS2 && abs_displacement > encCalibrationTolerance);
}

void PlatformDriver::updateStatusError() {
	for (int i = 0; i < nWheels; i++) {
		if (hasWheelStatusError(i)) {
			int s1 = processData[i].status1;
			int s2 = processData[i].status2;		
			if (!statusError) {
				std::cout << "Status error: wheel=" << i << ", status1=" << s1 << ", status2=" << s2 << std::endl;
				statusError = true;
			}
		}

		if (!hasWheelStatusEnabled(i) && state != DRIVER_STATE_INIT) {
			int s1 = processData[i].status1;
			int s2 = processData[i].status2;		
			if (!statusError) {
				std::cout << "Wheel got disabled: wheel=" << i << ", status1=" << s1 << ", status2=" << s2 << std::endl;
				statusError = true;
			}
		}
	}
}

int PlatformDriver::getDriverStatus() {
	int status = (int) state;

	int errorTimestampCrit = checkSmartwheelTimestamp();
	if (errorTimestampCrit == 3)
		status = DRIVER_STATE_ERROR;

	if (timestampError)
		status |= DRIVER_ERROR_TIMESTAMP;

	if (ethercatWkcError)
		status |= DRIVER_ERROR_ETHERCAT_WKC;

	if (statusError)
		status |= DRIVER_ERROR_STATUS;

	return status;
}

void PlatformDriver::resetErrorFlags() {
	ethercatWkcError = false;
	statusError = false;
	timestampError = false;

	for (int i = 0; i < nWheels; i++) {
		txpdo1_t* swData = getWheelProcessData(i);
		wheel_sensor_ts[i] = swData->sensor_ts;
		wheel_setpoint_ts[i] = swData->setpoint_ts;
	}
}

void PlatformDriver::setWheelsEnable(std::vector<int> values) {
	if (wheelEnabled.size() != values.size()) {
		std::cout << "Number of wheels do not match. Ignoring enable command" << std::endl;
		return;
	}
	
	for (int i = 0; i < (int)wheelEnabled.size(); i++) {
		if (values[i] == 1)
			wheelEnabled[i] = true;
		else if (values[i] == 0)
			wheelEnabled[i] = false;
		else
			std::cout << "wheel enable value is invalid. Ignoring enable value" << std::endl;
	}
}

int PlatformDriver::checkSmartwheelTimestamp() {
	bool swOK = true;
	for (int i = 0; i < nWheels; i++) {
		txpdo1_t* swData = getWheelProcessData(i);
		bool error = false;

		if (wheel_sensor_ts[i] < swData->sensor_ts)
			wheel_sensor_ts[i] = swData->sensor_ts;
		else
			error = true;

		if (wheel_setpoint_ts[i] < swData->setpoint_ts)
			wheel_setpoint_ts[i] = swData->setpoint_ts;
		else
			error = true;

		if (error != wheelData[i].errorTimestamp) {
			if (error)
				std::cout << "Timestamp error wheel " << i << ".\n";
			else
				std::cout << "Timestamp wheel " << i << " is ok again.\n";
			wheelData[i].errorTimestamp = error;
		}

		swOK = swOK & !error;
	}
	
	int result = 4;
	if (swOK) {
		result = 2;
		timestampError = false;
	}

	if (!swOK)
		timestampError = true;

	return result;
}

void PlatformDriver::SetState(int wheel, uint16_t state) {
	int slave = wheelConfigs[wheel].ethercatNumber;
	std::cout << "SetState wheel " << wheel << " slave " << slave << " state " << std::hex << state << std::endl;
	ecx_context.slavelist[slave].state = state;
	ecx_writestate(ecx_contextp, slave);
	std::cout << " SetState done." << std::endl;
}

void PlatformDriver::updateOdometry() {
	updateEncoders();

	//calculate time since last odometry calculation
	std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
	double dt = std::chrono::duration<double>(now - tLastOdom).count();
	tLastOdom = now;
	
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

void PlatformDriver::initializeEncoders() {
	if(!encoderInitialized) {
		for (int i = 0; i < nWheels; i++) {
			txpdo1_t* wData = getWheelProcessData(i);
			prev_encoder[i][0] = wData->encoder_1;
			prev_encoder[i][1] = wData->encoder_2;
			prev_encoder[i][2] = wData->encoder_pivot;
		}
		encoderInitialized = true;
		tLastOdom = std::chrono::steady_clock::now();
	}
}

void PlatformDriver::updateEncoders() {
	//count accumulative encoder value
	for (int i = 0; i < nWheels; i++) {
		txpdo1_t* wData = getWheelProcessData(i);
		std::vector<double> curr_encoder = { wData->encoder_1, wData->encoder_2 };

		for (int k = 0; k < 2; k++) {
			double delta = Utils::clipAngle(curr_encoder[k] - prev_encoder[i][k]);
			abs_displacement += 0.25 * wheelConfigs[i].model.diameter * fabs(delta);
		}
	}
}

void PlatformDriver::calculateRobotVelocitySimple(double& dt) {
	std::vector<double> vel(3, 0);

	if (dt > 0) {
		for (int i = 0; i < nWheels; i++) {
			double r_w = wheelConfigs[i].model.diameter / 2.0;
			double d_w = wheelConfigs[i].model.wheeldistance;
			double s_w = wheelConfigs[i].model.casteroffset;
			double s_d_ratio = s_w / d_w;

			txpdo1_t* swData = getWheelProcessData(i);
			double wl = (swData->encoder_1 - prev_encoder[i][0]) / dt;
			double wr = -(swData->encoder_2 - prev_encoder[i][1]) / dt;
			prev_encoder[i][0] = swData->encoder_1;
			prev_encoder[i][1] = swData->encoder_2;
			prev_encoder[i][2] = swData->encoder_pivot;

			double theta = Utils::clipAngle(swData->encoder_pivot - wheelConfigs[i].a); // encoder_offset can be obtained from the yaml file or smartWheelDriver class
			double dx = wheelConfigs[i].x;
			double dy = wheelConfigs[i].y;
			double dist = sqrt(dx * dx + dy * dy);
			double wangle = atan2(dy, dx);
			int sign = wheelConfigs[i].reverseVelocity ? -1 : 1;
			vel[2] += r_w * (2 * (wr - wl) * s_d_ratio * cos(theta - wangle) + sign * (wr + wl) * sin(theta - wangle)) / dist;
			vel[0] += sign * r_w * ((wl + wr) * cos(theta)) + dy * vel[2]; // + sign * 2 * s_d_ratio * (wl - wr) * sin(theta));
			vel[1] += sign * r_w * ((wl + wr) * sin(theta)) - dx * vel[2]; // - sign * 2 * s_d_ratio * (wl - wr) * cos(theta));
		}
	}

	// averaging the wheel velocity
	int nHubWheels = 2 * nWheels;
	if (nWheels > 0) {
		odom_vel[0] = vel[0] / nHubWheels;
		odom_vel[1] = vel[1] / nHubWheels;
		odom_vel[2] = vel[2] / nHubWheels;
	}
}

void PlatformDriver::calculateRobotVelocityWeighted(double& dt) {
	std::vector<double> rx, ry;
	rx.resize(nWheels, 0);
	ry.resize(nWheels, 0);

	//initialize the variables
	std::vector<double> vel(3, 0);

	for (int i = 0; i < nWheels; i++) {
		volatile txpdo1_t* swData = getWheelProcessData(i);
		uint64_t sensor_ts;
		float encoder_1, encoder_2, encoder_pivot, velocity_1, velocity_2, velocity_pivot;
		int repcnt = 3;
		// read mutiple times if data has changed while reading
		do
		{
			sensor_ts = swData->sensor_ts;
			encoder_1 = swData->encoder_1;
			encoder_2 = swData->encoder_2;
			encoder_pivot = swData->encoder_pivot;
			velocity_1 = swData->velocity_1;
			velocity_2 = swData->velocity_2;
			velocity_pivot = swData->velocity_pivot;
		} while ((sensor_ts != swData->sensor_ts) && --repcnt);
		double delta_ts = (sensor_ts - prev_ts[i]) * 0.000000001;
		prev_ts[i] = sensor_ts;

		double wl, wr, wp;
		if((delta_ts <= 0.0) || (delta_ts > 0.1))
		{
			// delta time too large, or zero, to calculate velocities from encoder position, use drive velocities
			wl = velocity_1;
			wr = -velocity_2;
			wp = velocity_pivot;
		}
		else
		{
			wl = Utils::clipAngle(encoder_1 - prev_encoder[i][0]) / delta_ts;
			wr = -Utils::clipAngle(encoder_2 - prev_encoder[i][1]) / delta_ts;
			wp = Utils::clipAngle(encoder_pivot - prev_encoder[i][2]) / delta_ts;
			if(fabs(velocity_pivot) > 10 * M_PI) wp = velocity_pivot;
			dt = delta_ts;
		}
		prev_encoder[i][0] = encoder_1;
		prev_encoder[i][1] = encoder_2;
		prev_encoder[i][2] = encoder_pivot;
		if (wheelConfigs[i].reverseVelocity) {
			wl *= -1.0;
			wr *= -1.0;
		}
		double theta = Utils::clipAngle(encoder_pivot - wheelConfigs[i].a); // encoder_offset can be obtained from the yaml file or smartWheelDriver class
		double sin_theta = sin(theta);
		double cos_theta = cos(theta);

		// calculate velocity components in wheel frame
		double cx = 0.5 * (0.5 * wheelConfigs[i].model.diameter) * (wl + wr);
		double cy = wp * wheelConfigs[i].model.casteroffset;

		// transform to robot frame at pivot position
		rx[i] = (cx * cos_theta) - (cy * sin_theta);
		ry[i] = (cx * sin_theta) + (cy * cos_theta);
		// sum cartesian velocities
		vel[0] += rx[i];
		vel[1] += ry[i];
	}
	// calcultate cartesian velocity of robot center from average of all wheel units
	if (nWheels > 1) {
		vel[0] /= nWheels;
		vel[1] /= nWheels;
	}

	double d_sum = 0.0;
	double v_sum = 0.0;
	for (int i = 0; i < nWheels; i++) {
		// substract cartesian robot velocity from wheel velocity.
		// use reminder to calculate robot angular velocity.
		rx[i] -= vel[0];
		ry[i] -= vel[1];

		// distance from wheel pivot position to robot center
		double d = sqrt((wheelConfigs[i].x * wheelConfigs[i].x) + (wheelConfigs[i].y * wheelConfigs[i].y));
		if(d > 0.0)
		{
			double cos_gamma = wheelConfigs[i].x / d;
			double sin_gamma = wheelConfigs[i].y / d;
			// Angular velocity around robot center equals the normal velocity component,
			// from wheel pivot position to robot center, divided by distance to robot center.
			// By not dividing directly by the distance, but doing this later for with sum of distances,
			// the sensitivity for wheel positions close to the robot center are compensated. 
			//
			//      v1   v2   v3   v4
			//      -- + -- + -- + --
			//      d1   d2   d3   d4                               v1 + v2 + v3 + v4
			// va = ------------------ (standard solution)     va = ----------------- (weighted solution)
			//          nWheels                                     d1 + d2 + d3 + d4   
			v_sum += (ry[i] * cos_gamma) - (rx[i] * sin_gamma);
			d_sum += d; 
		}
	}
	// calculate angular velocity of robot center from average of all wheel units
	if(d_sum > 0.0) vel[2] = v_sum / d_sum;
	
	odom_vel[0] = vel[0];
	odom_vel[1] = vel[1];
	odom_vel[2] = vel[2];
}

void PlatformDriver::calculateRobotPoseArc(double dt) {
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

void PlatformDriver::calculateRobotPoseMidpoint(double dt) {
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

void PlatformDriver::doStop() {
	rxpdo1_t rxdata;
	rxdata.timestamp = current_ts + 100 * 1000; // TODO
	rxdata.setpoint1 = 0;
	rxdata.setpoint2 = 0;

	for (int i = 0; i < nWheels; i++) {
		if (wheelEnabled[i])
			rxdata.command1 = COM1_ENABLE1 | COM1_ENABLE2 | COM1_MODE_VELOCITY;
		else
			rxdata.command1 = COM1_MODE_VELOCITY;
		
		rxdata.command2 = COM2_UNUSED;
		rxdata.limit1_p = wheelConfigs[i].model.standbycurrent;
		rxdata.limit1_n = -wheelConfigs[i].model.standbycurrent;
		rxdata.limit2_p = wheelConfigs[i].model.standbycurrent;
		rxdata.limit2_n = -wheelConfigs[i].model.standbycurrent;

		setWheelProcessData(i, &rxdata);
	}
}

void PlatformDriver::doControl() {
	/* initialise struct to be sent to wheels */
	rxpdo1_t rxdata;
	rxdata.timestamp = current_ts + 100 * 1000; // TODO
	rxdata.setpoint1 = 0;
	rxdata.setpoint2 = 0;

	// update desired velocity of platform, based on target velocity and velocity ramps
	velocityPlatformController.calculatePlatformRampedVelocities();
	
	for (int i = 0; i < nWheels; i++) {
		if (wheelEnabled[i])
			rxdata.command1 = COM1_ENABLE1 | COM1_ENABLE2 | COM1_MODE_VELOCITY;
		else
			rxdata.command1 = COM1_MODE_VELOCITY;
		
		rxdata.command2 = COM2_UNUSED;
		rxdata.limit1_p = wheelConfigs[i].model.currentlimit;
		rxdata.limit1_n = -wheelConfigs[i].model.currentlimit;
		rxdata.limit2_p = wheelConfigs[i].model.currentlimit;
		rxdata.limit2_n = -wheelConfigs[i].model.currentlimit;

		txpdo1_t* wheel_data = getWheelProcessData(i);

		float setpoint1, setpoint2;

		/* calculate wheel target velocity */
		velocityPlatformController.calculateWheelTargetVelocity(i, wheel_data->encoder_pivot,
                                                                setpoint2, setpoint1);
		setpoint2 *= -1; // because of inverted frame

		/* avoid sending close to zero values */
		if ( fabs(setpoint1) < wheelsetpointmin )
		{
			setpoint1 = 0;
		}
		if ( fabs(setpoint2) < wheelsetpointmin )
		{
			setpoint2 = 0;
		}

		/* avoid sending very large values */
		setpoint1 = Utils::clip(setpoint1, wheelConfigs[i].model.velocitylimit, -wheelConfigs[i].model.velocitylimit);
		setpoint2 = Utils::clip(setpoint2, wheelConfigs[i].model.velocitylimit, -wheelConfigs[i].model.velocitylimit);

		/* send calculated target velocity values to EtherCAT */
		rxdata.setpoint1 = setpoint1;
		rxdata.setpoint2 = setpoint2;

		setWheelProcessData(i, &rxdata);
	}
}

void PlatformDriver::setTargetVelocity(double vx, double vy, double va) {
	velocityPlatformController.setPlatformTargetVelocity(vx, vy, va);
}

void PlatformDriver::setOdometryPoseIntegrationMethod(std::string method) {
	if (method == "midpoint") {
		pose_integration_method = PoseIntegrationMethod::MIDPOINT;
	} else if (method == "arc") {
		pose_integration_method = PoseIntegrationMethod::ARC;
	} else {
		std::cout << "Pose integration method is not supported. Using the default pose integration method" << std::endl;
	}
}

void PlatformDriver::setOdometryVelocityCalculationMethod(std::string method) {
	if (method == "simple") {
		velocity_calculation_method = VelocityCalculationMethod::SIMPLE;
	} else if (method == "weighted") {
		velocity_calculation_method = VelocityCalculationMethod::WEIGHTED;
	} else {
		std::cout << "Velocity calculation method is not supported. Using the default velocity calculation method" << std::endl;
	}
}

void PlatformDriver::setControlMethod(std::string method) {
	velocityPlatformController.setControlMethod(method);
}

std::vector<double> PlatformDriver::getOdometryVelocity() {
	return odom_vel;
}

std::vector<double> PlatformDriver::getOdometryPose() {
	return odom_pose;
}

void PlatformDriver::setCanChangeActive() {
	canChangeActive = true;
}

void PlatformDriver::setMaxVelX(double x) {
	velocityPlatformController.setMaxVelX(x);
}

void PlatformDriver::setMaxVelY(double x) {
	velocityPlatformController.setMaxVelY(x);
}

void PlatformDriver::setMaxVelA(double x) {
	velocityPlatformController.setMaxVelA(x);
}

float PlatformDriver::getMaxVelX() {
	return velocityPlatformController.getMaxVelX();
}

float PlatformDriver::getMaxVelY() {
	return velocityPlatformController.getMaxVelY();
}

float PlatformDriver::getMaxVelA() {
	return velocityPlatformController.getMaxVelA();
}

void PlatformDriver::setMinVelX(double x) {
	velocityPlatformController.setMinVelX(x);
}

void PlatformDriver::setMinVelY(double x) {
	velocityPlatformController.setMinVelY(x);
}

void PlatformDriver::setMinVelA(double x) {
	velocityPlatformController.setMinVelA(x);
}

void PlatformDriver::setMaxAccX(double x) {
	velocityPlatformController.setMaxAccX(x);
}

void PlatformDriver::setMaxAccY(double x) {
	velocityPlatformController.setMaxAccY(x);
}

void PlatformDriver::setMaxAccA(double x) {
	velocityPlatformController.setMaxAccA(x);
}

void PlatformDriver::setMaxDecX(double x) {
	velocityPlatformController.setMaxDecX(x);
}

void PlatformDriver::setMaxDecY(double x) {
	velocityPlatformController.setMaxDecY(x);
}

void PlatformDriver::setMaxDecA(double x) {
	velocityPlatformController.setMaxDecA(x);
}

} //namespace kelo
