/*
 * ADC124S051.c
 *
 *  Created on: Jul 24, 2020
 *      Author: yongyiwu
 */

#include "ADC124S051.h"

uint16_t ADC124S051_read(spi_instance_t *spi, uint8_t slave_num, uint8_t pin){
	SPI_set_slave_select(spi, ((slave_num==2)?SPI_SLAVE_2:((slave_num==1)?SPI_SLAVE_1:SPI_SLAVE_0)));
	uint16_t addr = (pin <<11 );
	SPI_transfer_frame(spi, addr);
	uint16_t result = SPI_transfer_frame(spi, addr);
	SPI_clear_slave_select(spi, ((slave_num==2)?SPI_SLAVE_2:((slave_num==1)?SPI_SLAVE_1:SPI_SLAVE_0)));
	return result;
}
