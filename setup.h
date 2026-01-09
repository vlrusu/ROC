/*
 * setup.h
 *
 *  Created on: Jul 28, 2016
 *      Author: rbonvent
 */

#ifndef SETUP_H_
#define SETUP_H_

#include "MCP23S17.h"
#include "LTC2634.h"

enum MCPs{MCPCAL0, MCPCAL1, MCPCALIB, MCPCAL2, MCPCAL3, MCPHV0, MCPHV1, MCPHV2, MCPHV3, MCPFC0, MCPFC1, MCPFC2};

extern const uint8_t MCPCALIBCHAN[8];
extern const uint8_t default_delay; // delay between calibration pulses in us (add 20 us for pulse time)
extern const uint16_t default_caldac[8]; // calibration dac setting in dac counts
extern const uint8_t calpulse_chanmap[8]; //mapping between physical premap position and calibration channels as set by the MCP chip

//extern const int channel_map[20];

extern uint8_t pulserOn;//whether to send a calibration pulse every loop
extern uint32_t pulserDelay; //delay between calibration pulses
extern uint16_t dutyCycle;
extern uint8_t pulserOdd;

typedef struct {
	LTC2634 *_ltc;
	uint8_t _thresh;
	uint8_t _gain;
} Straw;

extern MCP preampMCP[12];
extern MCP sensorMCP;

extern LTC2634 dacs[96];
extern LTC2634 caldac0;
extern LTC2634 caldac1;

extern Straw strawsCal[96];
extern Straw strawsHV[96];



#endif /* SETUP_H_ */
