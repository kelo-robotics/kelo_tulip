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

#ifndef KELOTULIP_KELODRIVEAPI_H_
#define KELOTULIP_KELODRIVEAPI_H_

/* processdata structures and global user defined types */
#define STAT1_ENABLED1          0x0001
#define STAT1_ENABLED2          0x0002
#define STAT1_ENC_1_OK          0x0004
#define STAT1_ENC_2_OK          0x0008
#define STAT1_ENC_PIVOT_OK      0x0010
#define STAT1_UNDERVOLTAGE      0x0020
#define STAT1_OVERVOLTAGE       0x0040
#define STAT1_OVERCURRENT_1     0x0080
#define STAT1_OVERCURRENT_2     0x0100
#define STAT1_OVERTEMP_1        0x0200
#define STAT1_OVERTEMP_2        0x0400
#define STAT1_ENABLED_GRIP      0x0800
#define STAT1_INPOS_GRIP        0x1000
#define STAT1_OVERLOAD_GRIP     0x2000
#define STAT1_DETECT            0x4000

#define STAT2_UNUSED            0x0000

typedef struct PACKED{
  uint16_t      Ddata;
  uint16_t      Status1;    
  uint16_t      Status2;    
  uint64_t      Loop_ts;         
  uint64_t      Ecat_ts;       
  float         M1_position;       
  float         M1_velocity;     
  float         M1_torque;       
  float         M1_temperature;    
  float         M1_mv1;        
  float         M1_mv2;        
  float         M1_mv3;        
  float         M1_mv4;       
  float         M1_mv5;       
  float         M2_position;      
  float         M2_velocity;    
  float         M2_torque;     
  float         M2_temperature;    
  float         M2_mv1;        
  float         M2_mv2;       
  float         M2_mv3;     
  float         M2_mv4;      
  float         M2_mv5;        
  float         Pivot_position;    
  float         Pivot_velocity;    
  float         Sys_bus_voltage;     
  float         Sys_bus_current;      
  float         Sys_board_temperature;    
  float         Sys_ps_temperature;   
  float         Gen_mv1;    
  float         Gen_mv2;   
  float         Gen_mv3;   
  float         Gen_mv4;     
  float         Gen_mv5;      
  float         Gen_mv6;     
  float         Gen_mv7;         
  float         Gen_mv8;       
  float         Gen_mv9;          
  float         Gen_mv10;        
  float         Gen_mv11;    
  float         Gen_mv12;    
  float         Gen_mv13;    
}txpdo1_t;

/* SMARTWHEEL SETPOINT MODES

 Mode TORQUE
   Setpoint 1       = Current in Amp for motor 1
   Setpoint 2       = Current in Amp for motor 2
   Upper limit 1    = Most positive velocity (rad/s) allowed for motor 1
   Lower limit 1    = Most negative velocity (rad/s) allowed for motor 1
   Upper limit 2    = Most positive velocity (rad/s) allowed for motor 2
   Lower limit 2    = Most negative velocity (rad/s) allowed for motor 2

 Mode DTORQUE
   Setpoint 1       = Common current in Amp
   Setpoint 2       = Differential current in Amp
   Upper limit 1    = Most positive velocity (rad/s) allowed for linear motion
   Lower limit 1    = Most negative velocity (rad/s) allowed for linear motion
   Upper limit 2    = Most positive velocity (rad/s) allowed for pivot motion
   Lower limit 2    = Most negative velocity (rad/s) allowed for pivot motion

 Mode VELOCITY
   Setpoint 1       = Velocity in rad/s for motor 1
   Setpoint 2       = Velocity in rad/s for motor 2
   Upper limit 1    = Most positive current (amp) allowed for motor 1
   Lower limit 1    = Most negative current (amp) allowed for motor 1
   Upper limit 2    = Most positive current (amp) allowed for motor 2
   Lower limit 2    = Most negative current (amp) allowed for motor 2

 Mode DVELOCITY
   Setpoint 1       = Common velocity in rad/s
   Setpoint 2       = Differential velocity in rad/s
   Upper limit 1    = Most positive current (amp) allowed for linear motion
   Lower limit 1    = Most negative current (amp) allowed for linear motion
   Upper limit 2    = Most positive current (amp) allowed for pivot motion
   Lower limit 2    = Most negative current (amp) allowed for pivot motion

*/
#define COM1_ENABLE1          0x0001
#define COM1_ENABLE2          0x0002
#define COM1_MODE_TORQUE      (0x0 << 2)
#define COM1_MODE_DTORQUE     (0x1 << 2)
#define COM1_MODE_VELOCITY    (0x2 << 2)
#define COM1_MODE_DVELOCITY   (0x3 << 2)
#define COM1_EMERGENCY1       0x0010
#define COM1_EMERGENCY2       0x0020
#define COM1_ENABLESERVO      0x0400
#define COM1_SERVOCLOSE       0x0800
#define COM1_USE_TS           0x8000

#define COM2_MODE_VELOCITY         0x0000
#define COM2_MODE_TORQUE           0x0001
#define COM2_MODE_TORQUE_LIMITED   0x0002


typedef struct PACKED{
  uint16_t      dcmd;
  uint16_t      command1;          // Command bits as defined in COM1_
  uint16_t      command2;          // Command bits as defined in COM2_
  float         setpoint1;         // Setpoint 1
  float         setpoint2;         // Setpoint 2
  float         limit1_p;          // Upper limit 1
  float         limit1_n;          // Lower limit 1
  float         limit2_p;          // Upper limit 2
  float         limit2_n;          // Lower limit 2
  uint64_t      timestamp;         // EtherCAT timestamp (ns) setpoint execution
}rxpdo1_t;

#endif // KELOTULIP_KELODRIVEAPI_H_
