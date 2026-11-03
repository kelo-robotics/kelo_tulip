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


#ifndef KELOTULIP_ETHERCATMASTER_H_
#define KELOTULIP_ETHERCATMASTER_H_

/* SOEM headers use anonymous structs (valid C11, a compiler extension in C++) */
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wpedantic"
extern "C" {
#include "kelo_tulip/soem/ethercattype.h"
#include "kelo_tulip/EtherCATModule.h"

#include "nicdrv.h"
#include "kelo_tulip/soem/ethercatbase.h"
#include "kelo_tulip/soem/ethercatmain.h"
#include "kelo_tulip/soem/ethercatconfig.h"
#include "kelo_tulip/soem/ethercatcoe.h"
#include "kelo_tulip/soem/ethercatdc.h"
#include "kelo_tulip/soem/ethercatprint.h"
}
#pragma GCC diagnostic pop
#include <string>
#include <fstream>
#include <atomic>
#include <thread>
#include <vector>

namespace kelo {

class EtherCATMaster {
public:
	EtherCATMaster(std::string device, std::vector<EtherCATModule*> modules);
	virtual ~EtherCATMaster();

	bool initEthercat();
	void closeEthercat();
	void pauseEthercat(int ms);
	void printEthercatStatus();
	void reconnectSlave(int slave);
	bool reinitializeEthercat();
	bool needsReinit();

	bool hasWkcError();
	void resetErrorFlags();

	/**
	 * @brief: SCHED_FIFO priority of the cyclic EtherCAT thread (1-99), applied
	 * when the thread starts; 0 keeps the default policy. Default 40. Above the
	 * ROS thread and ordinary processes, so they cannot delay the 1 ms cycle.
	 * Needs CAP_SYS_NICE (setcap at install, USE_SETCAP) or an rtprio limit;
	 * without it the thread keeps the default policy, with a warning.
	 */
	void setThreadPriority(int priority);

protected:
	/**
	 * @brief: Opens the network interface for SOEM (ecx_init on `device`). A
	 * simulation overrides this to attach a simulated segment to the port.
	 */
	virtual bool openNic();

	/**
	 * @brief: Stops and joins the EtherCAT and check threads.
	 */
	void stopThreads();

	/**
	 * @brief: Applies setThreadPriority() to the running EtherCAT thread.
	 */
	void applyThreadPriority();

	void ethercatHandler();
	void ethercatCheck();
	std::ofstream logfile;
	bool canChangeActive;
	bool showedMessageChangeActive;

	ec_slavet ecx_slave[EC_MAXSLAVE];
	int ecx_slavecount;
	ec_groupt ec_group[EC_MAXGROUP];
	uint8 esibuf[EC_MAXEEPBUF];
	uint32 esimap[EC_MAXEEPBITMAP];
	ec_eringt ec_elist;
	ec_idxstackT ec_idxstack;
	ec_SMcommtypet ec_SMcommtype;
	ec_PDOassignt ec_PDOassign;
	ec_PDOdesct ec_PDOdesc;
	ec_eepromSMt ec_SM;
	ec_eepromFMMUt ec_FMMU;
	boolean EcatError;
	int64 ec_DCtime;			   
	ecx_portt ecx_port;
	ecx_redportt ecx_redport;
	ecx_contextt ecx_context;
	int expectedWKC;
	volatile int wkc;
	bool inOP = false;
	char IOmap[16384];
	std::string device;
	bool ethercatInitialized;
	std::thread* ethercatThread;
	std::thread* ethercatCheckThread;
	int threadPriority = 40;
	volatile bool stopThread;
	volatile int threadPhase;
	volatile int pauseThreadMs;
	volatile bool ethercatWkcError;
	volatile bool flagReconnectSlave;

	std::atomic<bool> reinitializeFlag; /* set by the check thread, read by the main thread */
	int maxReinitializationAttempt;
	std::vector<EtherCATModule*> modules;

private:
	EtherCATMaster(const EtherCATMaster&);
};

} /* namespace kelo */
#endif /* KELOTULIP_ETHERCATMASTER */
