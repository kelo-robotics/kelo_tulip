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
#define STAT1_MOTOR_STATE_B0      0x0001  /* Motor state, 2-bit field B1:B0 */
#define STAT1_MOTOR_STATE_B1      0x0002  /* Motor state, 2-bit field B1:B0 */
#define STAT1_OSSD_OK             0x0004  /* OSSD signals are available (1 = OK) */
#define STAT1_PS_OK               0x0008  /* Power stage has no fault (1 = OK) */
#define STAT1_LOW_VOLTAGE_ERR     0x0040  /* Bus under-voltage flag */
#define STAT1_HIGH_VOLTAGE_ERR    0x0080  /* Bus over-voltage flag */
#define STAT1_HIGH_CURRENT_ERR    0x0100  /* Bus over-current flag */
#define STAT1_HIGH_TEMP_ERR       0x0200  /* Board temperature above 75 °C (identical to OVER_TEMP_ERR) */
#define STAT1_EXT_DISABLE_ERR     0x0400  /* External disable: one or both redundant OSSD signals interrupted or absent */ 
#define STAT1_OVER_SPEED_ERR      0x0800  /* Hubwheel overspeed flag */
#define STAT1_ECAT_WDOG_ERR       0x1000  /* EtherCAT watchdog: no valid process data received for 100 ms */
#define STAT1_M2_ENC_ERR          0x2000  /* Motor encoder error of motor 2 */
#define STAT1_M1_ENC_ERR          0x4000  /* Motor encoder error of motor 1 */
#define STAT1_RED_ENC_ERR         0x8000  /* Redundant encoder error (shared bit for both motors) */

/*
 MOTOR STATE (B1:B0)
 B1 == 0 && B0 == 0 -> Transitional state, no action required
 B1 == 0 && B0 == 1 -> Motors disabled
 B1 == 1 && B0 == 0 -> Transitional state, no action required
 B1 == 1 && B0 == 1 -> Motors operational
*/

#define STAT2_M2_SENSOR_OK        0x0001  /* Sensors of motor 2 initialised properly (1 = OK) */
#define STAT2_M1_SENSOR_OK        0x0002  /* Sensors of motor 1 initialised properly (1 = OK) */
#define STAT2_OVER_VOLTAGE_ERR    0x0004  /* Bus over-voltage flag */
#define STAT2_UNDER_VOLTAGE_ERR   0x0008  /* Bus under-voltage flag */
#define STAT2_OVER_CURRENT_ERR    0x0010  /* Bus over-current flag */
#define STAT2_OVER_TEMP_ERR       0x0020  /* Board temperature above 75 °C */
#define STAT2_UNDER_TEMP_ERR      0x0040  /* Board temperature below −15 °C */
#define STAT2_M2_UNDER_TEMP_ERR   0x0080  /* Under-temperature of motor 2 */
#define STAT2_M2_OVER_TEMP_ERR    0x0100  /* Over-temperature of motor 2 */
#define STAT2_M1_UNDER_TEMP_ERR   0x0200  /* Under-temperature of motor 1 */
#define STAT2_M1_OVER_TEMP_ERR    0x0400  /* Over-temperature of motor 1 */
#define STAT2_INT_SENSOR_ERR      0x0800  /* Internal sensor readings initialised properly (1 = OK) */
#define STAT2_DRIVE2_ERR          0x1000  /* Power stage error of motor 2 */
#define STAT2_DRIVE1_ERR          0x2000  /* Power stage error of motor 1 */
#define STAT2_OSSD2_ERR           0x4000  /* OSSD signal 2 interrupted or absent (STO) */
#define STAT2_OSSD1_ERR           0x8000  /* OSSD signal 1 interrupted or absent (STO) */

typedef struct PACKED{
  uint16_t      Ddata;                    /* Reserved – diagnostic data for internal use */
  uint16_t      Status1;                  /* Status word 1 */
  uint16_t      Status2;                  /* Status word 2 */
  uint64_t      Loop_ts;                  /* Time stamp, updated at the end of each iteration of the internal motor control loop */
  uint64_t      Ecat_ts;                  /* Time stamp, updated with each EtherCAT process data update */
  float         M1_position;              /* Position of motor 1 */
  float         M1_velocity;              /* Velocity of motor 1 */
  float         M1_torque;                /* Normalised torque of motor 1, range −1 … +1; sign gives direction, magnitude is relative to full motor torque */
  float         M1_temperature;           /* Temperature of motor 1 as raw value; convert with lookup table */
  float         M1_mv1;                   /* Reserved - diagnostic data for internal use */
  float         M1_mv2;                   /* Reserved - diagnostic data for internal use */
  float         M1_mv3;                   /* Reserved - diagnostic data for internal use */
  float         M1_mv4;                   /* Reserved - diagnostic data for internal use */
  float         M1_mv5;                   /* Reserved - diagnostic data for internal use */
  float         M2_position;              /* Position of motor 2 */
  float         M2_velocity;              /* Velocity of motor 2 */
  float         M2_torque;                /* Normalised torque of motor 2, range −1 … +1; sign gives direction, magnitude is relative to full motor torque */
  float         M2_temperature;           /* Temperature of motor 2 as raw value; convert with lookup table */
  float         M2_mv1;                   /* Reserved - diagnostic data for internal use */
  float         M2_mv2;                   /* Reserved - diagnostic data for internal use */
  float         M2_mv3;                   /* Reserved - diagnostic data for internal use */
  float         M2_mv4;                   /* Reserved - diagnostic data for internal use */
  float         M2_mv5;                   /* Reserved - diagnostic data for internal use */
  float         Pivot_position;           /* Absolute position of the pivot */
  float         Pivot_velocity;           /* Velocity of the pivot */
  float         Sys_bus_voltage;          /* Supply bus voltage */
  float         Sys_bus_current;          /* Supply bus current; negative during regenerative braking */
  float         Sys_board_temperature;    /* Temperature of the control board */
  float         Sys_ps_temperature;       /* Temperature of the power stage as raw value; convert with lookup table */
  float         Gen_mv1;                  /* Reserved - diagnostic data for internal use */
  float         Gen_mv2;                  /* Reserved - diagnostic data for internal use */
  float         Gen_mv3;                  /* Reserved - diagnostic data for internal use */
  float         Gen_mv4;                  /* Reserved - diagnostic data for internal use */
  float         Gen_mv5;                  /* Reserved - diagnostic data for internal use */
  float         Gen_mv6;                  /* Reserved - diagnostic data for internal use */
  float         Gen_mv7;                  /* Reserved - diagnostic data for internal use */
  float         Gen_mv8;                  /* Reserved - diagnostic data for internal use */
  float         Gen_mv9;                  /* Reserved - diagnostic data for internal use */
  float         Gen_mv10;                 /* Reserved - diagnostic data for internal use */
  float         Gen_mv11;                 /* Reserved - diagnostic data for internal use */
  float         Gen_mv12;                 /* Reserved - diagnostic data for internal use */
  float         Gen_mv13;                 /* Reserved - diagnostic data for internal use */
}txpdo1_t;

/* SMARTWHEEL SETPOINT MODES

 Mode VELOCITY
   Setpoint 1       = Velocity in rad/s for motor 1
   Setpoint 2       = Velocity in rad/s for motor 2
   Upper limit 1    = Most positive current (amp) allowed for motor 1
   Lower limit 1    = Most negative current (amp) allowed for motor 1
   Upper limit 2    = Most positive current (amp) allowed for motor 2
   Lower limit 2    = Most negative current (amp) allowed for motor 2

 Mode TORQUE
   Setpoint 1       = Current in Amp for motor 1
   Setpoint 2       = Current in Amp for motor 2
   Upper limit 1    = Most positive current (amp) allowed for motor 1
   Lower limit 1    = Most negative current (amp) allowed for motor 1
   Upper limit 2    = Most positive current (amp) allowed for motor 2
   Lower limit 2    = Most negative current (amp) allowed for motor 2

 Mode TORQUE_LIMITED
   Setpoint 1       = Current in Amp for motor 1
   Setpoint 2       = Current in Amp for motor 2
   Upper limit 1    = Most positive velocity (rad/s) allowed for motor 1
   Lower limit 1    = Most negative velocity (rad/s) allowed for motor 1
   Upper limit 2    = Most positive velocity (rad/s) allowed for motor 2
   Lower limit 2    = Most negative velocity (rad/s) allowed for motor 2

*/

#define COM1_ENABLE1               0x0001
#define COM1_ENABLE2               0x0002

#define COM2_MODE_VELOCITY         0x0000
#define COM2_MODE_TORQUE           0x0001
#define COM2_MODE_TORQUE_LIMITED   0x0002

typedef struct PACKED{
  uint16_t      dcmd;              /* Must be set to 0 */ 
  uint16_t      command1;          /* Command bits as defined in COM1_ */ 
  uint16_t      command2;          /* Command bits as defined in COM2_ */ 
  float         setpoint1;         /* Setpoint 1 */ 
  float         setpoint2;         /* Setpoint 2 */
  float         limit1_p;          /* Upper limit 1 */
  float         limit1_n;          /* Lower limit 1 */
  float         limit2_p;          /* Upper limit 2 */
  float         limit2_n;          /* Lower limit 2 */
  uint64_t      timestamp;         /* EtherCAT timestamp (ns) setpoint execution */
}rxpdo1_t;

#endif /* KELOTULIP_KELODRIVEAPI_H_ */
