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

// SOEM headers use anonymous structs (valid C11, a compiler extension in C++)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wpedantic"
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
#pragma GCC diagnostic pop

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
	encCalibrationTolerance = 20.0; // about 1 m of driving on a KD105
	absEncoderTravel1.resize(nWheels, 0.0);
	absEncoderTravel2.resize(nWheels, 0.0);

	current_ts = 0;
	swErrorCount = 0;
	ethercatWkcError = false;
	flagReconnectSlave = false;

	wheel_setpoint_ts.resize(nWheels, 0);
	wheel_sensor_ts.resize(nWheels, 0);
	processData.resize(nWheels);
	lastProcessData.resize(nWheels);

	velocityPlatformController.initialise(wheelConfigs);
	odometry.initialize(wheelConfigs);

	//recovery behavior
	wheelRecoveryEnabled = true;
	wheelState.resize(nWheels, WHEEL_NORMAL_OPERATION);
	recoveryAttempt.resize(nWheels, 0);
	// start the timers now, not at the clock epoch: otherwise the attempt
	// counter is reset right at the first recovery, and a wheel that is already
	// in error when the driver becomes active skips the tLatchErrorStatus debounce
	Utils::Clock::time_point now = Utils::Clock::now();
	lastWheelStateEntry.resize(nWheels, now);
	lastRecoveryAttempt.resize(nWheels, now);
	lastNormalStatus.resize(nWheels, now);
	lastTimestampCheck = now;
	odomEncoder.assign(nWheels, std::vector<double>(3, 0.0));
	odomVelocity.assign(nWheels, std::vector<double>(3, 0.0));
	odomTs.assign(nWheels, 0);
	maxRecoveryAttempts = 10;
	tRecoveryDisable = 10.0; //milliseconds
	tRecoveryReenable = 1.0; //milliseconds
	tRecoveryRetry = 100.0; //milliseconds
	tRecoveryCounterReset = 30000.0; //milliseconds
	tLatchErrorStatus = 10.0; //milliseconds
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

	// accumulate how far each hub wheel has turned, for the unreferenced wheel check
	if (stepCount > 1) {
		for (int i = 0; i < nWheels; i++) {
			absEncoderTravel1[i] += fabs(Utils::clipAngle(processData[i].encoder_1 - lastProcessData[i].encoder_1));
			absEncoderTravel2[i] += fabs(Utils::clipAngle(processData[i].encoder_2 - lastProcessData[i].encoder_2));
		}
	}

	// TODO check if should take timestamp differently, or from each wheel separately
	if (nWheels > 0)
		current_ts = processData[0].sensor_ts; // TODO: atleast use firstWheel

	// The timestamp check runs here, once per period, so reading the status
	// has no side effect (a second getDriverStatus() call in the same period
	// used to report a timestamp error). A reset re-syncs the timestamps and
	// restarts the period.
	Utils::Clock::time_point now = Utils::Clock::now();
	updateOdometry();

	if (wheelResetRequested.exchange(false)) {
		resetFailedWheels();
		for (int i = 0; i < nWheels; i++) {
			wheel_sensor_ts[i] = processData[i].sensor_ts;
			wheel_setpoint_ts[i] = processData[i].setpoint_ts;
			wheelData[i].errorTimestamp = false;
		}
		timestampError = false;
		lastTimestampCheck = now;
	} else if (Utils::elapsedMs(lastTimestampCheck, now) >= timestampCheckPeriodMs) {
		checkSmartwheelTimestamp();
		lastTimestampCheck = now;
	}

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
	// an unreferenced wheel (status2 != STATUS2) is only an error once both of its hub wheels have turned enough
	return (status1 != STATUS1a && status1 != STATUS1b && status1 != STATUS1disabled) ||
			(status2 != STATUS2 && absEncoderTravel1[wheel] > encCalibrationTolerance &&
			 absEncoderTravel2[wheel] > encCalibrationTolerance);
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

		// during recovery the wheel is disabled on purpose
		bool inRecovery = wheelState[i] == WHEEL_STATUS_RECOVERY_SENDING_DISABLE ||
				wheelState[i] == WHEEL_STATUS_RECOVERY_SENDING_ENABLE ||
				wheelState[i] == WHEEL_STATUS_RECOVERY_WAITIING_FOR_NORMAL_OPERATION;
		if (!hasWheelStatusEnabled(i) && state != DRIVER_STATE_INIT && !inRecovery) {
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

	// timestamps and failed wheels are reset by the EtherCAT thread, see step()
	wheelResetRequested = true;
}

// A reset is the operator's way to retry a wheel that has used up its recovery
// attempts. The wheel goes through the enable step of the recovery sequence,
// so it is only counted as healthy again once it reports enabled. Statuses are
// cleared here, in the EtherCAT thread, because a wheel that is still disabled
// in this cycle would otherwise latch the status error again right away.
void PlatformDriver::resetFailedWheels() {
	Utils::Clock::time_point now = Utils::Clock::now();
	for (int i = 0; i < nWheels; i++) {
		if (wheelState[i] == WHEEL_FAILURE) {
			std::cout << "Wheel " << i << " failure reset, enabling again" << std::endl;
			wheelState[i] = WHEEL_STATUS_RECOVERY_SENDING_ENABLE;
			recoveryAttempt[i] = 0;
			lastWheelStateEntry[i] = now;
			lastRecoveryAttempt[i] = now;
		}
	}
	statusError = false;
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

void PlatformDriver::doStop() {
	// not active: whatever the wheels compensated no longer applies
	velocityPlatformController.resetNullSpaceCorrection();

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
	checkCommandTimeout();

	/* pivot_steer: hold the speed until the units point the right way */
	std::vector<float> pivot(nWheels), targetL(nWheels), targetR(nWheels), currentL(nWheels), currentR(nWheels);
	for (int i = 0; i < nWheels; i++)
		pivot[i] = getWheelProcessData(i)->encoder_pivot;
	velocityPlatformController.updateAlignment(pivot);

	velocityPlatformController.calculatePlatformRampedVelocities();

	/* wheel target velocities and measured currents, left/right wheel, positive = forward.
	 * The currents as a fraction of the model's currentlimit: the drives
	 * report KD105 in A, KD108/KD165 in per unit, and the null-space gain is
	 * meant to act alike on all of them */
	for (int i = 0; i < nWheels; i++) {
		txpdo1_t* wheel_data = getWheelProcessData(i);
		velocityPlatformController.calculateWheelTargetVelocity(i, pivot[i], targetL[i], targetR[i]);
		float scale = wheelConfigs[i].model.currentlimit > 0.0 ? 1.0f / wheelConfigs[i].model.currentlimit : 1.0f;
		if (wheelConfigs[i].reverseVelocity) {
			currentL[i] = scale * wheel_data->current_2_q;
			currentR[i] = -scale * wheel_data->current_1_q;
		} else {
			currentL[i] = scale * wheel_data->current_1_q;
			currentR[i] = -scale * wheel_data->current_2_q;
		}
	}

	/* let the wheels give way to each other instead of fighting */
	velocityPlatformController.applyNullSpaceCorrection(pivot, currentL, currentR, odometry.getOdometryPose(), targetL, targetR);

	/* At standstill the motors are stalled: no back-EMF and no cooling air, so
	 * every amp is heat. With the full current window the velocity loops hold
	 * whatever stress driving left between the wheels (units stopped at
	 * different angles, tyre wear) for as long as the platform stands. The
	 * standby window, as in INIT/READY, bounds that; a wheel under more stress
	 * gives way until it is below the limit. Blended with the standstill
	 * weight, so the window narrows smoothly as the platform stops. */
	double standstill = velocityPlatformController.getStandstillWeight();

	for (int i = 0; i < nWheels; i++) {
		if (wheelRecoveryEnabled)
			doWheelCheckAndRecovery(i);

		if (wheelEnabled[i])
			rxdata.command1 = COM1_ENABLE1 | COM1_ENABLE2 | COM1_MODE_VELOCITY;
		else
			rxdata.command1 = COM1_MODE_VELOCITY;

		rxdata.command2 = COM2_UNUSED;
		double limit = standstill * wheelConfigs[i].model.standbycurrent
		               + (1.0 - standstill) * wheelConfigs[i].model.currentlimit;
		rxdata.limit1_p = limit;
		rxdata.limit1_n = -limit;
		rxdata.limit2_p = limit;
		rxdata.limit2_n = -limit;

		float setpoint1, setpoint2;

		/* map the wheels to the motors */
		if (wheelConfigs[i].reverseVelocity) {
			setpoint1 = -targetR[i];
			setpoint2 = targetL[i];
		} else {
			setpoint1 = targetL[i];
			setpoint2 = -targetR[i];
		}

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

void PlatformDriver::doWheelCheckAndRecovery(unsigned int wheel) {
	Utils::Clock::time_point now = Utils::Clock::now();
	double tStateMs = Utils::elapsedMs(lastWheelStateEntry[wheel], now);
	double tLastRecoveryMs = Utils::elapsedMs(lastRecoveryAttempt[wheel], now);
	double tErrorDetectionMs = Utils::elapsedMs(lastNormalStatus[wheel], now);

	switch (wheelState[wheel]) {
		case WHEEL_NORMAL_OPERATION:
			if ((processData[wheel].status1 == 60 && processData[wheel].status2 == 2051) && wheelEnabled[wheel]) {
				if (tErrorDetectionMs > tLatchErrorStatus) {
					recoveryAttempt[wheel]++;
					if(recoveryAttempt[wheel] <= maxRecoveryAttempts) {
						std::cout << "Start wheel " << wheel << " recovery" << std::endl;
						wheelState[wheel] = WHEEL_STATUS_RECOVERY_SENDING_DISABLE; // state in next cycle
						lastWheelStateEntry[wheel] = now;
						lastRecoveryAttempt[wheel] = now;
					} else {
						std::cout << "Wheel " << wheel << " could not be recovered. Stopping operation" << std::endl;
						wheelState[wheel] = WHEEL_FAILURE;
						lastWheelStateEntry[wheel] = now;
					}
				}
			} else {
				lastNormalStatus[wheel] = now;
			}

			/*
			 * Reset the number of attempts after a certain duration of normal operation.
			 * This is a form of error escalation.
			 */
			if(tLastRecoveryMs > tRecoveryCounterReset) {
				if (recoveryAttempt[wheel] > 0) {
					std::cout << "Wheel " << wheel << " recovery attempts are reset to 0." << std::endl;
					recoveryAttempt[wheel] = 0;
				}
			}
			break;

		case WHEEL_FAILURE:
			//stop trying to re-enable the wheel
			wheelEnabled[wheel] = false;
			break;

		case WHEEL_STATUS_RECOVERY_SENDING_DISABLE:
			wheelEnabled[wheel] = false;

			if(tStateMs > tRecoveryDisable) {
				wheelState[wheel] = WHEEL_STATUS_RECOVERY_SENDING_ENABLE;
				lastWheelStateEntry[wheel] = now;
			}
			break;

		case WHEEL_STATUS_RECOVERY_SENDING_ENABLE:
			wheelEnabled[wheel] = true;

			if(tStateMs > tRecoveryReenable) {
				wheelState[wheel] = WHEEL_STATUS_RECOVERY_WAITIING_FOR_NORMAL_OPERATION;
				lastWheelStateEntry[wheel] = now;
			}
			break;

		case WHEEL_STATUS_RECOVERY_WAITIING_FOR_NORMAL_OPERATION:
			if ((processData[wheel].status1 != 63 || processData[wheel].status2 != 2051) && wheelEnabled[wheel]) {
				if(tStateMs > tRecoveryRetry)
				{
					std::cout << "Wheel " << wheel << " recovery failed" << std::endl;
					wheelState[wheel] = WHEEL_NORMAL_OPERATION;
					lastWheelStateEntry[wheel]  = now;
				}
			} else {
				std::cout << "Wheel " << wheel << " recovery successful" << std::endl;
				wheelState[wheel] = WHEEL_NORMAL_OPERATION;
				lastWheelStateEntry[wheel] = now;
			}
			break;

		default:
			break;
	}
}

// Called by step() every EtherCAT cycle, from the process data step() copied
// at the start of the cycle (so control and odometry see the same sample).
// Integrating every cycle instead of every ROS loop (20 ms) halves the
// odometry error in kelo_sim (figure 8: 10 -> 5 mm, reversal 15 -> 7 mm):
// the wheel dynamics are in the 20 ms range.
void PlatformDriver::updateOdometry() {
	for (int i = 0; i < nWheels; i++) {
		const txpdo1_t& swData = processData[i];
		odomTs[i] = swData.sensor_ts;
		if (wheelConfigs[i].reverseVelocity) {
			odomEncoder[i][0] = swData.encoder_2;
			odomEncoder[i][1] = swData.encoder_1;
			odomVelocity[i][0] = swData.velocity_2;
			odomVelocity[i][1] = swData.velocity_1;
		} else {
			odomEncoder[i][0] = swData.encoder_1;
			odomEncoder[i][1] = swData.encoder_2;
			odomVelocity[i][0] = swData.velocity_1;
			odomVelocity[i][1] = swData.velocity_2;
		}
		odomEncoder[i][2] = swData.encoder_pivot;
		odomVelocity[i][2] = swData.velocity_pivot;
	}
	odometry.updateOdometry(odomEncoder, odomVelocity, odomTs);
}

void PlatformDriver::setOdometryPoseIntegrationMethod(std::string method) {
	odometry.setOdometryPoseIntegrationMethod(method);
}

void PlatformDriver::setOdometryVelocityCalculationMethod(std::string method) {
	odometry.setOdometryVelocityCalculationMethod(method);
}

void PlatformDriver::setOdometryVelocityFilterTime(double seconds) {
	odometry.setVelocityFilterTime(seconds);
}

std::vector<double> PlatformDriver::getOdometryVelocity() {
	return odometry.getOdometryVelocity();
}

std::vector<double> PlatformDriver::getOdometryPose() {
	return odometry.getOdometryPose();
}

void PlatformDriver::setCanChangeActive() {
	canChangeActive = true;
}

void PlatformDriver::setTargetVelocity(double vx, double vy, double va) {
	lastCommand = Utils::Clock::now().time_since_epoch().count();
	velocityPlatformController.setPlatformTargetVelocity(vx, vy, va);
}

void PlatformDriver::setNullSpaceGain(double gain) {
	velocityPlatformController.setNullSpaceGain(gain);
}

void PlatformDriver::setStandstillHoldGain(double gain) {
	velocityPlatformController.setStandstillHoldGain(gain);
}

double PlatformDriver::getInternalCurrentNorm() {
	return velocityPlatformController.getInternalCurrentNorm();
}

void PlatformDriver::setCommandTimeout(double seconds) {
	commandTimeout = seconds;
}

// Without fresh velocity commands (cmd_vel or joypad) the platform must not
// keep driving on the last one, e.g. when the commanding node died or the
// network dropped. The target goes to zero, so the platform stops along its
// deceleration ramps. A new command resumes motion.
void PlatformDriver::checkCommandTimeout() {
	double timeout = commandTimeout;
	Utils::Clock::rep last = lastCommand;
	if (timeout <= 0.0 || last == 0)
		return;

	Utils::Clock::time_point lastTime{Utils::Clock::duration(last)};
	bool expired = Utils::elapsedMs(lastTime, Utils::Clock::now()) > timeout * 1000.0;
	if (expired && !commandTimedOut) {
		std::cout << "No velocity command for " << timeout << " s, stopping the platform" << std::endl;
		velocityPlatformController.setPlatformTargetVelocity(0, 0, 0);
	}
	commandTimedOut = expired;
}

void PlatformDriver::setControlMethod(std::string method) {
	velocityPlatformController.setControlMethod(method);
}

void PlatformDriver::setWheelRecoveryEnabled(bool enable) {
	wheelRecoveryEnabled = enable;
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
