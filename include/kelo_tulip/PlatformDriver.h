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
#include "kelo_tulip/VelocityPlatformController.h"
#include "kelo_tulip/Utils.h"
#include "kelo_tulip/WheelConfig.h"
#include <boost/thread.hpp>
#include <string>
#include <fstream>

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

	void updateOdometry();
	void initializeEncoders();
	void calculateRobotVelocitySimple(double& dt);
	void calculateRobotVelocityWeighted(double& dt);
	void calculateRobotPoseArc(double dt);
	void calculateRobotPoseMidpoint(double dt);
	std::vector<double> getOdometryVelocity();
	std::vector<double> getOdometryPose();

	virtual void setTargetVelocity(double vx, double vy, double va);
	void setOdometryPoseIntegrationMethod(std::string method);
	void setOdometryVelocityCalculationMethod(std::string method);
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

	void resetErrorFlags();
	void setWheelsEnable(std::vector<int> values);

	void SetState(int wheel, uint16_t state);

protected:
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

	int checkSmartwheelTimestamp();
	void updateEncoders();
	void updateSetpoints();
	virtual void doStop();
	virtual void doControl();

	bool hasWheelStatusEnabled(unsigned int wheel);
	bool hasWheelStatusError(unsigned int wheel);
	virtual void updateStatusError();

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

	int firstWheel, nWheels;
	std::vector<WheelConfig> wheelConfigs;
	std::vector<WheelData> wheelData;

	double wheelsetpointmin;

	std::vector<bool> wheelEnabled;
	volatile bool statusError;
	volatile bool timestampError;

	bool encoderInitialized;
	double encCalibrationTolerance;
	std::vector<std::vector<double> > prev_encoder;
	std::vector<uint64_t> prev_ts;
	std::vector<double> odom_vel;
	std::vector<double> odom_pose;
	double abs_displacement;
	std::chrono::steady_clock::time_point tLastOdom;

private:
	PlatformDriver(const PlatformDriver&);
	VelocityPlatformController velocityPlatformController;
};

} //namespace kelo

#endif //PLATFORM_DRIVER_H_
