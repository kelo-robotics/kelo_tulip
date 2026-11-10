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

#ifndef KELOTULIP_PLATFORMDRIVERROS_H
#define KELOTULIP_PLATFORMDRIVERROS_H

#include <memory>

#include "kelo_tulip/EtherCATModuleROS.h"
#include "kelo_tulip/PlatformDriver.h"
#include "kelo_tulip/msg/kelo_drives_input.hpp"
#if __has_include("tf2_ros/transform_broadcaster.hpp")
    #include "tf2_ros/transform_broadcaster.hpp"
#else
    #include "tf2_ros/transform_broadcaster.h"
#endif
#if __has_include("tf2/LinearMath/Quaternion.hpp")
    #include "tf2/LinearMath/Quaternion.hpp"
#else
    #include "tf2/LinearMath/Quaternion.h"
#endif

#if __has_include("tf2_geometry_msgs/tf2_geometry_msgs.hpp")
    #include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#else
    #include "tf2_geometry_msgs/tf2_geometry_msgs.h"
#endif
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>

namespace kelo {

class PlatformDriverROS : public EtherCATModuleROS {
public:
	/**
	 * @brief: Default constructor.
	 */
	PlatformDriverROS();

	/**
	 * @brief: Default destructor.
	 */
	virtual ~PlatformDriverROS();

	/**
	 * @brief: Initialize this module, must be overridden. Returns true if
	 * module could be successfully initialized.
	 */
	virtual bool init(rclcpp::Node::SharedPtr nh, std::string configPrefix);

	/**
	 * @brief: Function that is continuously called by the ROS main loop to
	 * publish or process data. Returns true if module can continue to run.
	 */
	virtual bool step();

	/**
	 * @brief: Return the type of this module as string.
	 */
	virtual std::string getType();

	/**
	 * @brief: Return internal EtherCAT module, must be overridden.
	 */
	virtual EtherCATModule* getEtherCATModule();

protected:
	enum class LimitSign {
		Positive,
		Negative
	};

	virtual kelo::PlatformDriver* createDriver();

	void readControlLimits() ;
	bool getLimits(std::string name, std::vector<float> &limits, LimitSign sign);
	void readLegacyControlLimits();
	bool getLegacyOverride(std::string name, float& value);
	void readWheelModels();
	void readWheelConfig();
	void checkAndPublishSmartWheelStatus();

	void publishOdometry();
	void createOdomToBaseLinkTransform(geometry_msgs::msg::TransformStamped& odom_trans);

	void publishProcessDataInput();
	void publishBattery();
	void publishIMU();

	void joyCallback(const sensor_msgs::msg::Joy::SharedPtr joy);
	void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg) const;
	void resetCallback(const std_msgs::msg::Empty::SharedPtr msg) const;
	void enableCallback(const std_msgs::msg::Int32MultiArray::SharedPtr msg) const;

	virtual void joyCallbackImpl(const sensor_msgs::msg::Joy::SharedPtr joy);

	kelo::PlatformDriver* driver;
	std::vector<kelo::WheelConfig> wheelConfigs;
	std::vector<kelo::WheelData> wheelData;
	std::vector<kelo::EtherCATModuleROS*> wheelModules;
	std::map<std::string, kelo::WheelModel> wheelModels;

	rclcpp::Publisher<kelo_tulip::msg::KeloDrivesInput>::SharedPtr processDataInputPublisher;
	rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odomPublisher;
	rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr odomInitializedPublisher;
	rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr mileagePublisher;
	rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imuPublisher;

	/* rclcpp::Publisher<>::SharedPtr valuesPublisher; */
	rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr batteryPublisher;
	rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr errorPublisher;

	/* rclcpp::Publisher<std_msgs::msg::UInt64MultiArray>::SharedPtr
	 * timestampPublisher; */
	rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr statusPublisher;

	std::unique_ptr<tf2_ros::TransformBroadcaster> odom_broadcaster;

	rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joySubscriber;
	rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmdVelSubscriber;
	rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr resetSubscriber;
	rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr enableSubscriber;

	int nWheels;

	bool useJoy;
	bool debugMode;
	bool activeByJoypad;

	std::vector <float> joyVelMax;
	std::vector <float> joyVelMin;
	float joyScale;
	std::vector<float> prev_axes;

	rclcpp::Node::SharedPtr nh;
};

} /* namespace kelo */
#endif /* KELOTULIP_PLATFORMDRIVERROS_H */
