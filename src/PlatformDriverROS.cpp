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


#include "kelo_tulip/PlatformDriverROS.h"

namespace kelo {

/* Parameter declaration helper, used only here. */
namespace {

	/* ParameterDescriptor::dynamic_typing exists from Galactic on, together
	 * with static parameter types; Foxy types no parameter statically, so there
	 * is nothing to relax there. */
	template<typename D> auto allowAnyType(D& descriptor, int) -> decltype(descriptor.dynamic_typing, void())
	{
		descriptor.dynamic_typing = true;
	}

	template<typename D> void allowAnyType(D&, long) {}

} /* anonymous namespace */

PlatformDriverROS::PlatformDriverROS()
	: driver(NULL)
	, odom_broadcaster(nullptr)
{
	nWheels = 0;
	useJoy = false;
	debugMode = false;
	activeByJoypad = false;
	joyVelMax.resize(3);
	joyVelMin.resize(3);
	joyScale = 1.0;
	prev_axes.resize(6, 0.0);
}

PlatformDriverROS::~PlatformDriverROS() {
	if (driver)
		delete driver;

	if (odom_broadcaster)
		odom_broadcaster.reset();

		/* delete odom_broadcaster; */
}

bool PlatformDriverROS::init(rclcpp::Node::SharedPtr nh, std::string /*configPrefix*/) {
	this->nh = nh;
	nh->declare_parameter("num_wheels", 0);
	nh->declare_parameter("active_by_joypad", false);
	nh->declare_parameter("enable_wheel_recovery", true);
	nh->declare_parameter("odometry.velocity_calculation_method", "weighted");
	nh->declare_parameter("odometry.pose_integration_method", "midpoint");
	nh->declare_parameter("control.method", "pivot_steer");
	nh->declare_parameter("control.cmd_vel_timeout", 0.5); /* [s] stop without new commands, 0: off */
	nh->declare_parameter("control.null_space_gain", 0.3); /* [(m/s) per currentlimit per s], 0: off */
	nh->declare_parameter("control.standstill_hold_gain", 1.0); /* [1/s] odometry position hold at standstill */
	nh->declare_parameter("control.pivot_steer_release", 90.0); /* [deg] pivot error releasing no speed any more */

	rclcpp::Parameter num_wheels;
	if (!nh->get_parameter("num_wheels", num_wheels)) {
		RCLCPP_ERROR(nh->get_logger(), "Missing number of wheels in config file");
		return false;
	}
	nWheels = num_wheels.as_int();

	/* num_wheels is declared with default 0, so a missing entry ends up here */
	if (nWheels <= 0) {
		RCLCPP_ERROR(nh->get_logger(), "Missing or invalid number of wheels in config file");
		return false;
	}

	wheelConfigs.resize(nWheels);
	kelo::WheelData data = {};
	data.enable = true;
	data.error = false;
	data.errorTimestamp = false;
	wheelData.resize(nWheels, data);

	/* read all wheel configs */
	readWheelModels();
	readWheelConfig();

	driver = createDriver();

	/* set driver control parameters */
	driver->setControlMethod(nh->get_parameter("control.method").as_string());
	driver->setCommandTimeout(nh->get_parameter("control.cmd_vel_timeout").as_double());
	driver->setNullSpaceGain(nh->get_parameter("control.null_space_gain").as_double());
	driver->setStandstillHoldGain(nh->get_parameter("control.standstill_hold_gain").as_double());
	driver->setAlignmentRelease(nh->get_parameter("control.pivot_steer_release").as_double() * M_PI / 180.0);

	/* set odometry calculation parameters */
	driver->setOdometryVelocityCalculationMethod(nh->get_parameter("odometry.velocity_calculation_method").as_string());
	driver->setOdometryPoseIntegrationMethod(nh->get_parameter("odometry.pose_integration_method").as_string());
	
	/* odometry runs every EtherCAT cycle; the published velocity is averaged
	 * over one publish period (the ROS loop), against noise and aliasing */
	rclcpp::Parameter loopRate;
	if (nh->get_parameter("ros_loop_rate", loopRate) && loopRate.as_double() > 0.0)
		driver->setOdometryVelocityFilterTime(1.0 / loopRate.as_double());

	/* set platform velocity and acceleration limits */
	readControlLimits();
	readLegacyControlLimits();

	activeByJoypad = nh->get_parameter("active_by_joypad").as_bool();
	if (!activeByJoypad)
		driver->setCanChangeActive();

	/* set wheel recovery flag */
	driver->setWheelRecoveryEnabled(nh->get_parameter("enable_wheel_recovery").as_bool());

	/* publishers and subscribers */
	odomPublisher = nh->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
	odomInitializedPublisher = nh->create_publisher<std_msgs::msg::Empty>("/odom_initialized", 10);
	/* timestampPublisher = nh->create_publisher<std_msgs::msg::UInt64MultiArray>("timestamp", 10); */
	imuPublisher = nh->create_publisher<sensor_msgs::msg::Imu>("~/imu", 10);
	processDataInputPublisher = nh->create_publisher<kelo_tulip::msg::KeloDrivesInput>("~/wheels_input", 10);
	batteryPublisher = nh->create_publisher<std_msgs::msg::Float32>("~/battery", 10);
	errorPublisher = nh->create_publisher<std_msgs::msg::Int32>("~/error", 10);
	statusPublisher = nh->create_publisher<std_msgs::msg::Int32>("~/status", 10);
	joySubscriber = nh->create_subscription<sensor_msgs::msg::Joy>("/joy", 5, std::bind(&PlatformDriverROS::joyCallback, this, std::placeholders::_1));
	cmdVelSubscriber = nh->create_subscription<geometry_msgs::msg::Twist>("/cmd_vel", 5, std::bind(&PlatformDriverROS::cmdVelCallback, this, std::placeholders::_1));
	resetSubscriber = nh->create_subscription<std_msgs::msg::Empty>("~/reset", 1, std::bind(&PlatformDriverROS::resetCallback, this, std::placeholders::_1));
	enableSubscriber = nh->create_subscription<std_msgs::msg::Int32MultiArray>("~/wheels_enable", 10, std::bind(&PlatformDriverROS::enableCallback, this, std::placeholders::_1));

	odom_broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(*nh);

	return true;
}

bool PlatformDriverROS::step() {
	checkAndPublishSmartWheelStatus();

	/* publish the odometry (updated every EtherCAT cycle by the driver) */
	publishOdometry();

	/* broadcast odom-base_link transform */
	geometry_msgs::msg::TransformStamped odom_trans;
	createOdomToBaseLinkTransform(odom_trans);
	odom_broadcaster->sendTransform(odom_trans);

	publishProcessDataInput();
	publishBattery();

	/* publish IMU data */
	publishIMU();

	return true;
}

std::string PlatformDriverROS::getType() {
	return "platform_driver";
}

EtherCATModule* PlatformDriverROS::getEtherCATModule() {
	return driver;
}

kelo::PlatformDriver* PlatformDriverROS::createDriver() {
	return new kelo::PlatformDriver(wheelConfigs, wheelData);
}

void PlatformDriverROS::readWheelModels() {
	nh->declare_parameter("wheel_models.list", std::vector<std::string>{});
	rclcpp::Parameter list = nh->get_parameter("wheel_models.list");
	std::vector<std::string> parameterList = list.as_string_array();

	for (unsigned int i = 0; i < parameterList.size(); i++) {
		std::string name = parameterList[i];
		std::string prefix = "wheel_models." + name + ".";
		nh->declare_parameter(prefix + "active", true);
		nh->declare_parameter(prefix + "diameter", 0.105);
		nh->declare_parameter(prefix + "width", 0.040);
		nh->declare_parameter(prefix + "casteroffset", 0.010);
		nh->declare_parameter(prefix + "wheeldistance", 0.08);
		nh->declare_parameter(prefix + "canPivot", true);
		nh->declare_parameter(prefix + "velocitylimit", 100.0);
		nh->declare_parameter(prefix + "currentlimit", 10.0);
		nh->declare_parameter(prefix + "standbycurrent", 1.0);

		WheelModel wm;
		wm.name = name;
		wm.active = nh->get_parameter(prefix + "active").as_bool();
		wm.diameter = nh->get_parameter(prefix + "diameter").as_double();
		wm.width = nh->get_parameter(prefix + "width").as_double();
		wm.casteroffset = nh->get_parameter(prefix + "casteroffset").as_double();
		wm.wheeldistance = nh->get_parameter(prefix + "wheeldistance").as_double();
		wm.canPivot = nh->get_parameter(prefix + "canPivot").as_bool();
		wm.velocitylimit = nh->get_parameter(prefix + "velocitylimit").as_double();
		wm.currentlimit = nh->get_parameter(prefix + "currentlimit").as_double();
		wm.standbycurrent = nh->get_parameter(prefix + "standbycurrent").as_double();
		wheelModels[name] = wm;
	}
}

void PlatformDriverROS::readWheelConfig() {
	for (int i = 0; i < nWheels; i++) {
		std::stringstream ssGroupName;
		ssGroupName << "wheel" << i;
		std::string groupName = ssGroupName.str();
		nh->declare_parameter(groupName + ".ethercat_number", 0);
		nh->declare_parameter(groupName + ".model", "KD105");
		nh->declare_parameter(groupName + ".x", 0.0);
		nh->declare_parameter(groupName + ".y", 0.0);
		nh->declare_parameter(groupName + ".a", 0.0);
		nh->declare_parameter(groupName + ".model", "KD100");

		/* accepts true/false and the older 1/0 notation */
		rcl_interfaces::msg::ParameterDescriptor reverseDescriptor;
		reverseDescriptor.description = "true/1: motor 1 drives the right wheel, mounted mirrored (default)";
		allowAnyType(reverseDescriptor, 0);
		nh->declare_parameter(groupName + ".reverse_velocity", rclcpp::ParameterValue(true), reverseDescriptor);

		kelo::WheelConfig config;
		config.enable = true;
		config.reverseVelocity = true;
		rclcpp::Parameter ecatNr, wheelx, wheely, wheela;
		bool ok =
			   nh->get_parameter(groupName + ".ethercat_number", ecatNr)
			&& nh->get_parameter(groupName + ".x", wheelx)
			&& nh->get_parameter(groupName + ".y", wheely)
			&& nh->get_parameter(groupName + ".a", wheela);
		config.ethercatNumber = ecatNr.as_int();
		config.x = wheelx.as_double();
		config.y = wheely.as_double();
		config.a = wheela.as_double();

		rclcpp::Parameter reverseVelocity = nh->get_parameter(groupName + ".reverse_velocity");
		if (reverseVelocity.get_type() == rclcpp::ParameterType::PARAMETER_BOOL)
			config.reverseVelocity = reverseVelocity.as_bool();
		else if (reverseVelocity.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER)
			config.reverseVelocity = (reverseVelocity.as_int() != 0);
		else
			RCLCPP_WARN(nh->get_logger(), "%s.reverse_velocity must be a bool or 0/1, using true", groupName.c_str());

		if (!ok)
			RCLCPP_WARN(nh->get_logger(), "Missing config value for wheel %d", i);

		/* copy complete model data if provided */
		rclcpp::Parameter model;
		if (nh->get_parameter(groupName + ".model", model)) {
			if (wheelModels.count(model.as_string()) > 0) {
				config.model = wheelModels[model.as_string()];
			} else {
				std::cout << "Unknown wheel model: " << model.value_to_string().c_str() << ". Using the default KD105 parameters" << std::endl;
			}
		}
		wheelConfigs[i] = config;
	}
}

void PlatformDriverROS::readControlLimits() {
	nh->declare_parameter<std::vector<double>>("control.limits.vel_max", {1.0, 1.0, 1.0});
	nh->declare_parameter<std::vector<double>>("control.limits.vel_min", {-1.0, -1.0, -1.0});
	nh->declare_parameter<std::vector<double>>("control.limits.acc_max", {0.5, 0.5, 0.5});
	nh->declare_parameter<std::vector<double>>("control.limits.dec_max", {1.0, 1.0, 1.0});
	nh->declare_parameter<std::vector<double>>("control.limits.joy_vel_max", {1.0, 1.0, 1.0});
	nh->declare_parameter("control.limits.joy_scale", 1.0);

	std::vector<float> limits;
	if (getLimits("control.limits.vel_max", limits, LimitSign::Positive)) {
		driver->setMaxVel(limits);
		joyVelMax = limits;
	} 
	if (getLimits("control.limits.vel_min", limits, LimitSign::Negative)) {
		driver->setMinVel(limits);
		joyVelMin = limits;
	}
	if (getLimits("control.limits.acc_max", limits, LimitSign::Positive))
		driver->setMaxAcc(limits);
	if (getLimits("control.limits.dec_max", limits, LimitSign::Positive))
		driver->setMaxDec(limits);
}

bool PlatformDriverROS::getLimits(std::string name, std::vector<float> &limits, LimitSign sign) {
	std::vector<double> values;
	if (!nh->get_parameter(name, values))
		return false;

	if (values.size() != 3) {
		RCLCPP_ERROR(nh->get_logger(), "Parameter '%s' must contain exactly 3 elements.", name.c_str());
		return false;
	}

	if (!limits.empty())
		limits.clear();

	for (double value : values) {
		limits.push_back(sign == LimitSign::Positive ? std::fabs(value) : -std::fabs(value));
	}
	return true;
}

void PlatformDriverROS::readLegacyControlLimits() {
	nh->declare_parameter<float>("vlin_max", 1.0);
	nh->declare_parameter<float>("va_max", 1.0);
	nh->declare_parameter<float>("vlin_acc_max", 0.5);
	nh->declare_parameter<float>("va_acc_max", 0.5);
	nh->declare_parameter<float>("vlin_dec_max", 1.0);
	nh->declare_parameter<float>("va_dec_max", 1.0);

	float vlin, va, vlin_acc, vlin_dec, va_acc, va_dec;
	bool has_vlin = getLegacyOverride("vlin_max", vlin);
	bool has_va = getLegacyOverride("va_max", va);
	bool has_vlin_acc = getLegacyOverride("vlin_acc_max", vlin_acc);
	bool has_va_acc = getLegacyOverride("va_acc_max", va_acc);
	bool has_vlin_dec = getLegacyOverride("vlin_dec_max", vlin_dec);
	bool has_va_dec = getLegacyOverride("va_dec_max", va_dec);

	if (has_vlin || has_va) {
		std::vector<float> max_vel = driver->getMaxVel();
		std::vector<float> min_vel = driver->getMinVel();
		if (has_vlin) {
			max_vel[0] = vlin;
			max_vel[1] = vlin;
			min_vel[0] = -vlin;
			min_vel[1] = -vlin;
		}
		if (has_va) {
			max_vel[2] = va;
			min_vel[2] = -va;
		}
		driver->setMaxVel(max_vel);
		driver->setMinVel(min_vel);
		joyVelMax = max_vel;
		joyVelMin = min_vel;
	}
	if (has_vlin_acc || has_va_acc) {
		std::vector<float> max_acc = driver->getMaxAcc();
		if (has_vlin_acc) {
			max_acc[0] = vlin_acc;
			max_acc[1] = vlin_acc;
		}
		if (has_va_acc) {
			max_acc[2] = va_acc;
		}
		driver->setMaxAcc(max_acc);
	}
	if (has_vlin_dec || has_va_dec) {
		std::vector<float> max_dec = driver->getMaxDec();
		if (has_vlin_dec) {
			max_dec[0] = vlin_dec;
			max_dec[1] = vlin_dec;
		}
		if (has_va_dec) {
			max_dec[2] = va_dec;
		}
		driver->setMaxDec(max_dec);
	}
}

bool PlatformDriverROS::getLegacyOverride(const std::string name, float& value) {
	const std::map<std::string, rclcpp::ParameterValue>& overrides =
		nh->get_node_parameters_interface()->get_parameter_overrides();

	std::map<std::string, rclcpp::ParameterValue>::const_iterator it = overrides.find(name);
	if (it != overrides.end() && it->second.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
		RCLCPP_WARN(
			nh->get_logger(),
			"Parameter '%s' is a legacy parameter and has been superseded by 'control.limits.*'.",
			name.c_str());
		value = fabs(it->second.get<float>());
		return true;
	}
	return false;
}

void PlatformDriverROS::checkAndPublishSmartWheelStatus() {
	int status = driver->getDriverStatus();

	/* int state = (status & 0x000000ff); */
	int error = (status & 0xffffff00);

	std_msgs::msg::Int32 statusMsg;
	statusMsg.data = status;
	statusPublisher->publish(statusMsg);

	std_msgs::msg::Int32 errorMsg;
	if (error) {
		/* TODO correct stop navigation and start debug mode. Robot can only be
		 * moved with joystick */
		debugMode = true;
		errorMsg.data = status;
		errorPublisher->publish(errorMsg);
		statusPublisher->publish(statusMsg);
	} else {
		if (debugMode) {
			debugMode = false;
			errorMsg.data = 0;
			errorPublisher->publish(errorMsg);
		}
	}
}

void PlatformDriverROS::publishOdometry() {
	std::vector<double> odom_pose = driver->getOdometryPose();
	std::vector<double> odom_vel = driver->getOdometryVelocity();

	tf2::Quaternion odom_quat;
	odom_quat.setRPY(0, 0, odom_pose[2]);
	nav_msgs::msg::Odometry odom;

	odom.header.stamp = nh->get_clock()->now();

	/* odom.header.seq = sequence_id++; */
	odom.header.frame_id = "odom";
	odom.child_frame_id = "base_link";
	odom.pose.covariance[0] = 1e-3;
	odom.pose.covariance[7] = 1e-3;
	odom.pose.covariance[8] = 0.0;
	odom.pose.covariance[14] = 1e6;
	odom.pose.covariance[21] = 1e6;
	odom.pose.covariance[28] = 1e6;
	odom.pose.covariance[35] = 1e3;
	odom.twist.covariance[0] = 1e-3;
	odom.twist.covariance[7] = 1e-3;
	odom.twist.covariance[8] = 0.0;
	odom.twist.covariance[14] = 1e6;
	odom.twist.covariance[21] = 1e6;
	odom.twist.covariance[28] = 1e6;
	odom.twist.covariance[35] = 1e3;
	odom.pose.pose.position.x = odom_pose[0];
	odom.pose.pose.position.y = odom_pose[1];
	odom.pose.pose.position.z = 0.0;
	odom.pose.pose.orientation = tf2::toMsg(odom_quat);	
	odom.twist.twist.linear.x = odom_vel[0];
	odom.twist.twist.linear.y = odom_vel[1];
	odom.twist.twist.angular.z = odom_vel[2];
	odomPublisher->publish(odom);
}

void PlatformDriverROS::createOdomToBaseLinkTransform(geometry_msgs::msg::TransformStamped& odom_trans) {
	std::vector<double> odom_pose = driver->getOdometryPose();

	tf2::Quaternion odom_quat;
	odom_quat.setRPY(0, 0, odom_pose[2]);
	odom_trans.header.stamp = nh->get_clock()->now();
	odom_trans.header.frame_id = "odom";
	odom_trans.child_frame_id = "base_link";
	odom_trans.transform.translation.x = odom_pose[0];
	odom_trans.transform.translation.y = odom_pose[1];
	odom_trans.transform.translation.z = 0.0;
	odom_trans.transform.rotation = tf2::toMsg(odom_quat);
}

void PlatformDriverROS::publishProcessDataInput() {
	kelo_tulip::msg::KeloDrivesInput msg;
	for (int i = 0; i < nWheels; i++) {
		txpdo1_t* swData = driver->getWheelProcessData(i);
		kelo_tulip::msg::KeloDriveInput wheel;
		wheel.ddata = swData->ddata;
		wheel.status1 = swData->status1;
		wheel.status2 = swData->status2;
		wheel.sensor_ts = swData->sensor_ts;
		wheel.setpoint_ts = swData->setpoint_ts;
		wheel.encoder_1 = swData->encoder_1;
		wheel.velocity_1 = swData->velocity_1;
		wheel.current_1_d = swData->current_1_d;
		wheel.current_1_q = swData->current_1_q;
		wheel.current_1_u = swData->current_1_u;
		wheel.current_1_v = swData->current_1_v;
		wheel.current_1_w = swData->current_1_w;
		wheel.voltage_1 = swData->voltage_1;
		wheel.voltage_1_u = swData->voltage_1_u;
		wheel.voltage_1_v = swData->voltage_1_v;
		wheel.voltage_1_w = swData->voltage_1_w;
		wheel.temperature_1 = swData->temperature_1;
		wheel.encoder_2 = swData->encoder_2;
		wheel.velocity_2 = swData->velocity_2;
		wheel.current_2_d = swData->current_2_d;
		wheel.current_2_q = swData->current_2_q;
		wheel.current_2_u = swData->current_2_u;
		wheel.current_2_v = swData->current_2_v;
		wheel.current_2_w = swData->current_2_w;
		wheel.voltage_2 = swData->voltage_2;
		wheel.voltage_2_u = swData->voltage_2_u;
		wheel.voltage_2_v = swData->voltage_2_v;
		wheel.voltage_2_w = swData->voltage_2_w;
		wheel.temperature_2 = swData->temperature_2;
		wheel.encoder_pivot = swData->encoder_pivot;
		wheel.velocity_pivot = swData->velocity_pivot;
		wheel.voltage_bus = swData->voltage_bus;
		wheel.imu_ts = swData->imu_ts;
		wheel.accel_x = swData->accel_x;
		wheel.accel_y = swData->accel_y;
		wheel.accel_z = swData->accel_z;
		wheel.gyro_x = swData->gyro_x;
		wheel.gyro_y = swData->gyro_y;
		wheel.gyro_z = swData->gyro_z;
		wheel.temperature_imu = swData->temperature_imu;
		wheel.pressure = swData->pressure;
		wheel.current_in = swData->current_in;
		msg.wheels.push_back(wheel);
	}
	processDataInputPublisher->publish(msg);
}

void PlatformDriverROS::publishBattery() {
	std_msgs::msg::Float32 msg;
	double volt = 0;
	for (unsigned int i = 0; i < wheelConfigs.size(); i++) {
		double x = driver->getWheelProcessData(i)->voltage_bus;
		if (x > volt)
			volt = x;
	}	
	msg.data = volt;
	batteryPublisher->publish(msg);
}

void PlatformDriverROS::publishIMU() {
	for (unsigned int i=0; i<wheelConfigs.size(); i++) {
		/* TODO: add the wheel number to the IMU data to prevent confusion */
		/* txpdo1_t* swData = driver->getWheelProcessData(i); */
		/* sensor_msgs::Imu imu; */
		/* imu.angular_velocity.x = swData->gyro_x; */
		/* imu.angular_velocity.y = swData->gyro_y; */
		/* imu.angular_velocity.z = swData->gyro_z; */
		/* imu.linear_acceleration.x = swData->accel_x; */
		/* imu.linear_acceleration.y = swData->accel_y; */
		/* imu.linear_acceleration.z = swData->accel_z; */
		/* imuPublisher.publish(imu); */
	}
}

void PlatformDriverROS::joyCallback(const sensor_msgs::msg::Joy::SharedPtr joy) {
	joyCallbackImpl(joy);
}

void PlatformDriverROS::joyCallbackImpl(const sensor_msgs::msg::Joy::SharedPtr joy) {
	if (joy->buttons[5]) {
		useJoy = true;

		if (prev_axes[5] <= 0 && joy->axes[5] > 0.5 && joyScale < 1.0) {
			joyScale = joyScale * 2.0;
			if (joyScale > 1.0)
				joyScale = 1.0;
			std::cout << "New joypad maxvel = " << joyScale * joyVelMax[0] << " " << joyScale * joyVelMax[1] << " " << joyScale * joyVelMax[2] << std::endl;
		} else if (prev_axes[5] >= 0 && joy->axes[5] < -0.5 && joyScale > 0.001) {
			joyScale = joyScale / 2.0;
			std::cout << "New joypad maxvel = " << joyScale * joyVelMax[0] << " " << joyScale * joyVelMax[1] << " " << joyScale * joyVelMax[2] << std::endl;
		}

	} else {
		if (useJoy)
			driver->setTargetVelocity(0, 0, 0);

		useJoy = false;
	}

	if (useJoy) {
		float vx = joy->axes[1] * (joy->axes[1] >= 0.0f ? joyVelMax[0] : fabs(joyVelMin[0])) * joyScale;
		float vy = joy->axes[0] * (joy->axes[0] >= 0.0f ? joyVelMax[1] : fabs(joyVelMin[1])) * joyScale;
		float va = joy->axes[2] * (joy->axes[2] >= 0.0f ? joyVelMax[2] : fabs(joyVelMin[2])) * joyScale;
		driver->setTargetVelocity(vx, vy, va);

		if (activeByJoypad)
			driver->setCanChangeActive();
	}

	if (prev_axes.size() == joy->axes.size()) {
		prev_axes = joy->axes;
	} else {
		std::cout << "Joypad axes dimension does not match. Please check the joypad configuration!" << std::endl;
	}
}

void PlatformDriverROS::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg) const {
	/* if (!useJoy && !debugMode) */
	if (!useJoy)
		driver->setTargetVelocity(msg->linear.x, msg->linear.y, msg->angular.z);
}

void PlatformDriverROS::resetCallback(const std_msgs::msg::Empty::SharedPtr /*msg*/) const {
	/* only error flags are resetted so far */
	RCLCPP_INFO(nh->get_logger(), "Reset error flags.");
	driver->resetErrorFlags();
}

void PlatformDriverROS::enableCallback(const std_msgs::msg::Int32MultiArray::SharedPtr msg) const {
	driver->setWheelsEnable(msg->data);
}

} /* namespace kelo */
