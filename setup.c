#include "setup.h"

uint8_t pulserOn;
uint32_t pulserDelay;
uint16_t dutyCycle;
uint8_t pulserOdd;

MCP preampMCP[12];
MCP sensorMCP;

LTC2634 dacs[96];
LTC2634 caldac0;
LTC2634 caldac1;

Straw strawsCal[96];
Straw strawsHV[96];

const uint16_t default_caldac[8] = {
        1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000
};

const uint8_t calpulse_chanmap[8] = { 1, 9, 2, 10, 3, 11, 4, 12 };
const uint8_t default_delay = 200;

const uint8_t MCPCALIBCHAN[8] = { 1, 2, 3, 4, 9, 10, 11, 12 };
