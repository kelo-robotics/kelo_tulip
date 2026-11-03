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


#ifndef PLATFORMDRIVER_H_
#define PLATFORMDRIVER_H_

/* SOEM headers use anonymous structs (valid C11, a compiler extension in C++) */
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wpedantic"
extern "C" {
#include "kelo_tulip/soem/ethercattype.h"
#include "kelo_tulip/EtherCATModule.h"
#include "kelo_tulip/KeloDriveAPI.h"

#include "nicdrv.h"
#include "kelo_tulip/soem/ethercatbase.h"
#include "kelo_tulip/soem/ethercatmain.h"
#include "kelo_tulip/soem/ethercatconfig.h"
#include "kelo_tulip/soem/ethercatcoe.h"
#include "kelo_tulip/soem/ethercatdc.h"
#include "kelo_tulip/soem/ethercatprint.h"
}
#pragma GCC diagnostic pop
#include "kelo_tulip/Odometry.h"
#include "kelo_tulip/VelocityPlatformController.h"
#include "kelo_tulip/Utils.h"
#include "kelo_tulip/WheelConfig.h"
#include <string>
#include <fstream>
#include <atomic>

namespace kelo {

struct WheelData {
	bool enable;
	bool error;
	bool errorTimestamp;
};

enum DriverState {
	DRIVER_STATE_UNDEFINED = 0x00,
	DRIVER_STATE_ACTIVE = 0x01,
	DRIVER_STATE_READY = 0x02,
	DRIVER_STATE_INIT = 0x04,
	DRIVER_STATE_ERROR = 0x10,
};

enum DriverError {
	DRIVER_ERROR_UNSPECIFIED = 0x0100,
	DRIVER_ERROR_ETHERCAT_WKC = 0x0200,
	DRIVER_ERROR_TIMESTAMP = 0x0400,
	DRIVER_ERROR_STATUS = 0x0800,
	DRIVER_ERROR_STALL = 0x1000,
	DRIVER_ERROR_SLIP = 0x2000
};

enum WheelState {
	WHEEL_NORMAL_OPERATION  = 1,
	WHEEL_FAILURE = 2, /* permanent failure */
	WHEEL_STATUS_RECOVERY_SENDING_DISABLE = 3,
	WHEEL_STATUS_RECOVERY_SENDING_ENABLE  = 4,
	WHEEL_STATUS_RECOVERY_WAITIING_FOR_NORMAL_OPERATION = 5
};

class PlatformDriver : public EtherCATModule {
public:
	PlatformDriver(const std::vector<WheelConfig>& wheelConfigs, const std::vector<WheelData>& wheelData);
	virtual ~PlatformDriver();

	virtual bool initEtherCAT2(ecx_contextt* ecx_context, int ecx_slavecount); 
	virtual bool initEtherCAT(ec_slavet* ecx_slaves, int ecx_slavecount);
	void reconnectSlave(int slave);
	txpdo1_t* getWheelProcessData(unsigned int wheel);
	void setWheelProcessData(unsigned int wheel, rxpdo1_t* data);

	virtual bool step();
	virtual bool stepInit();
	virtual bool stepReady();
	virtual bool stepActive();
	virtual bool stepError();

	virtual void setTargetVelocity(double vx, double vy, double va);
	void setOdometryPoseIntegrationMethod(std::string method);
	void setOdometryVelocityCalculationMethod(std::string method);
	std::vector<double> getOdometryVelocity();

	/**
	 * @brief: Averaging time of the odometry velocity [s], the publish period.
	 */
	void setOdometryVelocityFilterTime(double seconds);
	std::vector<double> getOdometryPose();
	void setControlMethod(std::string method);
	void setCanChangeActive();
	void setMaxVelX(double x);
	void setMaxVelY(double x);
	void setMaxVelA(double x);
	void setMinVelX(double x);
	void setMinVelY(double x);
	void setMinVelA(double x);
	void setMaxAccX(double x);
	void setMaxAccY(double x);
	void setMaxAccA(double x);
	void setMaxDecX(double x);
	void setMaxDecY(double x);
	void setMaxDecA(double x);
	float getMaxVelX();
	float getMaxVelY();
	float getMaxVelA();

	const WheelData* getWheelData(unsigned int wheel);

	int getDriverStatus();

	/**
	 * @brief: Clears the error flags and retries every wheel that has used up
	 * its recovery attempts. Such a wheel goes through the enable step of the
	 * recovery sequence, so it counts as healthy again only once it reports
	 * enabled; the timestamp check re-syncs with it. Requested here, carried
	 * out in the EtherCAT thread, where a wheel still disabled in this cycle
	 * cannot latch its status error again right away.
	 */
	void resetErrorFlags();
	void setWheelsEnable(std::vector<int> values);
	void setWheelRecoveryEnabled(bool enable);

	/**
	 * @brief: Stop the platform when no velocity command arrived for `seconds`
	 * (0 disables the watchdog). Default 0.5 s. The platform must not keep
	 * driving on the last command when the commanding node dies or the network
	 * drops: the target goes to zero and it stops along its deceleration ramps,
	 * and a new command resumes motion.
	 */
	void setCommandTimeout(double seconds);

	/**
	 * @brief: Let the wheels give way to internal (null-space) current, see
	 * VelocityPlatformController::applyNullSpaceCorrection. 0 disables it.
	 */
	void setNullSpaceGain(double gain);

	/**
	 * @brief: Odometry position hold at standstill while the null-space
	 * correction runs [1/s].
	 */
	void setStandstillHoldGain(double gain);

	/**
	 * @brief: How hard the wheels currently fight each other [fraction of
	 * currentlimit].
	 */
	double getInternalCurrentNorm();

	/**
	 * @brief: pivot_steer: pivot error at which a unit releases no speed any
	 * more [rad], see VelocityPlatformController::setAlignmentRelease.
	 */
	void setAlignmentRelease(double radians);

	/**
	 * @brief: pivot_steer: how much of the command the worst unit can follow,
	 * 0..1.
	 */
	double getAlignment();

	void SetState(int wheel, uint16_t state);

protected:
	/**
	 * @brief: Sensor and setpoint timestamps have to advance within each
	 * period. Checked once per period in step(), so that reading the status has
	 * no side effect; a reset re-syncs the timestamps and restarts the period.
	 */
	int checkSmartwheelTimestamp();

	/**
	 * @brief: Odometry update, from the process data sample step() copied at
	 * the start of the cycle, so control and odometry see the same one. Every
	 * EtherCAT cycle rather than every ROS loop (20 ms): the wheel dynamics are
	 * in that range, and integrating every cycle halves the odometry error in
	 * simulation (figure 8: 10 -> 5 mm, reversal 15 -> 7 mm).
	 */
	void updateOdometry();
	std::vector<std::vector<double> > odomEncoder, odomVelocity;
	std::vector<uint64_t> odomTs;
	virtual void doStop();

	/**
	 * @brief: One control cycle: alignment, velocity ramp, wheel targets,
	 * null-space correction and the current window, written to the drives.
	 *
	 * The measured currents are passed on as a fraction of the model's
	 * currentlimit, because the drives report KD105 in A and KD108/KD165 per
	 * unit, and the null-space gain is meant to act alike on all of them.
	 *
	 * The current window narrows to the standby value as the platform stops,
	 * blended with the standstill weight. At standstill the motors are stalled:
	 * no back-EMF and no cooling air, so every amp is heat, and with the full
	 * window the velocity loops would hold whatever stress driving left between
	 * the wheels (units stopped at different angles, tyre wear) for as long as
	 * the platform stands. Under the standby window a wheel gives way until it
	 * is below the limit.
	 */
	virtual void doControl();
	void doWheelCheckAndRecovery(unsigned int wheel);

	bool hasWheelStatusEnabled(unsigned int wheel);
	bool hasWheelStatusError(unsigned int wheel);
	virtual void updateStatusError();
	void resetFailedWheels();

	volatile DriverState state;
	std::ofstream logfile;
	bool canChangeActive;
	bool showedMessageChangeActive;
	int stepCount;

	ec_slavet* ecx_slaves;
	ecx_contextt* ecx_contextp;
	int ecx_slavecount;

	std::vector<EtherCATModule*> modules;

	std::vector<txpdo1_t> processData;
	std::vector<txpdo1_t> lastProcessData;
	long unsigned int current_ts;
	std::vector<long unsigned int> wheel_setpoint_ts;
	std::vector<long unsigned int> wheel_sensor_ts;
	unsigned int swErrorCount;
	volatile bool ethercatWkcError;
	volatile bool flagReconnectSlave;

	int nWheels;
	std::vector<WheelConfig> wheelConfigs;
	std::vector<WheelData> wheelData;

	std::vector<bool> wheelEnabled;
	volatile bool statusError;
	volatile bool timestampError;
	double wheelsetpointmin;
	double encCalibrationTolerance; /* [rad] per hub wheel before an unreferenced wheel is an error */
	std::vector<double> absEncoderTravel1; /* [rad] accumulated rotation of hub wheel 1, per wheel */
	std::vector<double> absEncoderTravel2; /* [rad] accumulated rotation of hub wheel 2, per wheel */
	/* recovery behavior */
	std::vector<WheelState> wheelState;
	std::vector<unsigned int> recoveryAttempt;
	std::vector<Utils::Clock::time_point> lastWheelStateEntry;
	std::vector<Utils::Clock::time_point> lastRecoveryAttempt;
	std::vector<Utils::Clock::time_point> lastNormalStatus;
	bool wheelRecoveryEnabled;

	/* set by resetErrorFlags() (ROS thread), handled in step() (EtherCAT
	 * thread) */
	std::atomic<bool> wheelResetRequested{false};

	/* timestamp check in step(): sensor and setpoint timestamps must advance
	 * within each period (the ROS loop's 20 ms, where it used to run) */
	Utils::Clock::time_point lastTimestampCheck;
	double timestampCheckPeriodMs = 20.0;

	/* command watchdog: lastCommand is set by setTargetVelocity() (ROS thread),
	 * checked in doControl() (EtherCAT thread) */
	void checkCommandTimeout();
	std::atomic<Utils::Clock::rep> lastCommand{0};
	std::atomic<double> commandTimeout{0.5}; /* seconds, 0: off */
	bool commandTimedOut = false;
	unsigned int maxRecoveryAttempts;
	double tRecoveryReenable;
	double tRecoveryDisable;
	double tRecoveryRetry;
	double tRecoveryCounterReset;
	double tLatchErrorStatus;

private:
	PlatformDriver(const PlatformDriver&);
	VelocityPlatformController velocityPlatformController;
	Odometry odometry;
};

} /* namespace kelo */
#endif /* PLATFORM_DRIVER_H_ */
