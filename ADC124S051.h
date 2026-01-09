/*
 * ADC124S051.h
 *
 *  Created on: Jul 24, 2020
 *      Author: yongyiwu
 */

#ifndef ADC124S051_H_
#define ADC124S051_H_

#include "drivers/CoreSPI/core_spi.h"

uint16_t ADC124S051_read(spi_instance_t *spi, uint8_t slave_num, uint8_t pin);//slave number being 0, 1, or 2

#endif /* ADC124S051_H_ */
