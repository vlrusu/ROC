#include "roc_cmd_uart.h"

#include "roc_config.h"
#include "utils.h"
#include "setup.h"
#include "autobitslip.h"
#include "iaputils.h"
#include "ilps22qs.h"
#include "version.h"
#include "ADC124S051.h"
#include "drivers/CorePWM/core_pwm.h"
#include "drivers/CoreSPI/core_spi.h"
#include "drivers/CoreSysServices_PF/core_sysservices_pf.h"

void roc_handle_uart(void)
{
    size_t rx_size = UART_get_rx(&g_uart, rx_buff, sizeof(rx_buff));
    for (uint16_t j = 0; j < rx_size; j++) {
        buffer[writePtr] = rx_buff[j];
        writePtr++;
    }

    if (writePtr <= 3) {
        return;
    }
    if (writePtr > 0) {
        if ((buffer[0] != 0xAA) || buffer[1] != 0xAA) {
            writePtr = 0;
            UART_polled_tx_string(&g_uart,
            "Problem synchronizing command\n");
            return;
        }

        uint8_t numBytes = buffer[2];
        if (writePtr >= (uint32_t) numBytes) {
            uint8_t commandID = (uint8_t) buffer[3];
            bufcount = 0;

            //	    if (commandID < MAXCOM_MON)
            //	      UART_polled_tx_string( &g_uart, "monitoring\n" );

            if (commandID == RESETROC) {
                digi_write(DG_ADDR_RESET, 0, 0);
                digi_write(DG_ADDR_RESET, 1, 0);
                // Monica added 09/26/2019
                *(registers_0_addr + REG_ROC_RESET) = 0;
                outBuffer[bufcount++] = RESETROC;
                bufWrite(outBuffer, &bufcount, 0, 2);
                outBufSend(g_uart, outBuffer, bufcount);

#ifdef DIGITEST
            } else if (commandID == SETPREAMPGAIN) {
                uint16_t channel = readU16fromBytes(&buffer[4]);
                uint16_t value = readU16fromBytes(&buffer[6]);

                setPreampGain(channel, value);

                outBuffer[bufcount++] = SETPREAMPGAIN;
                bufWrite(outBuffer, &bufcount, 4, 2);
                bufWrite(outBuffer, &bufcount, channel, 2);
                bufWrite(outBuffer, &bufcount, value, 2);
                outBufSend(g_uart, outBuffer, bufcount);

                // Set preamp threshold
            } else if (commandID == SETPREAMPTHRESHOLD) {
                uint16_t channel = readU16fromBytes(&buffer[4]);

                uint16_t value = readU16fromBytes(&buffer[6]);

                setPreampThreshold(channel, value);

                outBuffer[bufcount++] = SETPREAMPTHRESHOLD;
                bufWrite(outBuffer, &bufcount, 4, 2);
                bufWrite(outBuffer, &bufcount, channel, 2);
                bufWrite(outBuffer, &bufcount, value, 2);
                outBufSend(g_uart, outBuffer, bufcount);

            } else if (commandID == SETCALDAC) {

                uint8_t chan_mask = (uint8_t) buffer[4];
                uint16_t value = readU16fromBytes(&buffer[5]);

                for (uint8_t i = 0; i < 8; i++) {
                    if (chan_mask & (0x1 << i)) {
                        if (i < 4)
                        LTC2634_write(&caldac0, i, default_caldac[i]);
                        else
                        LTC2634_write(&caldac1, i - 4,
                    default_caldac[i]);
                    }
                }

                outBuffer[bufcount++] = SETCALDAC;
                bufWrite(outBuffer, &bufcount, 3, 2);
                outBuffer[bufcount++] = chan_mask;
                bufWrite(outBuffer, &bufcount, value, 2);
                outBufSend(g_uart, outBuffer, bufcount);

                //				}else if (commandID == SENDONECALPULSE){
                //					uint8_t chan_mask = (uint8_t) buffer[4];
                //
                //					for (int i=0;i<8;i++){
                    //						if ((0x1<<i) & chan_mask){
                        //							MCP_pinWrite(&preampMCP[MCPCALIB],calpulse_chanmap[i],1);
                        //						}
                    //					}
                //
                //					if (togglecal)
                //						GPIO_write(CAL_CALEVEN,1);
                //					else
                //						GPIO_write(CAL_CALEVEN,0);
                //
                //					togglecal = !togglecal;
                //
                //					outBuffer[bufcount++] = SENDONECALPULSE;
                //					outBuffer[bufcount++] = 1;
                //					outBuffer[bufcount++] = chan_mask;
                //
                //					UART_send(&g_uart, outBuffer ,bufcount );
                //

            } else if (commandID == SETPULSERON) {

                for (uint8_t i = 0; i < 16; i++) {
                    MCP_pinWrite(&preampMCP[MCPCALIB], i + 1, 0);
                }
                uint8_t chan_mask = (uint8_t) buffer[4];
                pulserOdd = (uint8_t) buffer[5];
                for (uint8_t i = 0; i < 8; i++) {
                    if ((0x1 << i) & chan_mask) {
                        MCP_pinWrite(&preampMCP[MCPCALIB],
                        calpulse_chanmap[i], 1);
                    }
                }
                dutyCycle = readU16fromBytes(&buffer[6]);
                pulserDelay = readU32fromBytes(&buffer[8]);

                //granularity is clock period=25ns -- period is (gr+1)*1000=50us
                //PWM_PERIOD = PWM_GRANULARITY * (period + 1) = 25 *1000 = 25us
                PWM_init(&g_pwm, COREPWM_BASE_ADDR, 1, pulserDelay);
                PWM_set_duty_cycle(&g_pwm, PWM_1, dutyCycle);//duty cycle is 4 x 25 = 100ns

                PWM_enable(&g_pwm, PWM_1);

                outBuffer[bufcount++] = SETPULSERON;
                bufWrite(outBuffer, &bufcount, 8, 2);
                outBuffer[bufcount++] = chan_mask;
                outBuffer[bufcount++] = pulserOdd;
                bufWrite(outBuffer, &bufcount, dutyCycle, 2);
                bufWrite(outBuffer, &bufcount, pulserDelay, 4);
                outBufSend(g_uart, outBuffer, bufcount);

            } else if (commandID == SETPULSEROFF) {

                PWM_disable(&g_pwm, PWM_1);
                outBuffer[bufcount++] = SETPULSEROFF;
                bufWrite(outBuffer, &bufcount, 0, 2);
                outBufSend(g_uart, outBuffer, bufcount);

                //				}else if (commandID == WHOAREYOU){
                //
                //				 	outBuffer[bufcount++] = WHOAREYOU;
                //				 	bufWrite(outBuffer, &bufcount, 0, 2);
                //
                //				 	GPIO_set_output( &g_gpio, GPIO_0, 1);
                //				 	hwdelay(5000);
                //				 	GPIO_set_output( &g_gpio, GPIO_0, 0);
                //				 	outBufSend(g_uart, outBuffer, bufcount);

                //				}else if (commandID == ROCREADREG){
                //					outBuffer[bufcount++] = ROCREADREG;
                //					bufWrite(outBuffer,&bufcount,5,2);
                //					volatile uint32_t retv = 0xFFFFFFFF;
                //					uint32_t raddr = (uint32_t) buffer[4];
                //					retv = *(registers_0_addr + raddr);
                //					outBuffer[bufcount++] = raddr;
                //					bufWrite(outBuffer, &bufcount, retv, 4);
                //					outBufSend(g_uart, outBuffer, bufcount);

#endif
                //                }else if (commandID == RESETROC){

                //					digi_write(DG_ADDR_RESET,0,0);
                //					digi_write(DG_ADDR_RESET,1,0);
                //					// Monica added 09/26/2019
                //					*(registers_0_addr + REG_ROC_RESET) = 0;
                //					outBuffer[bufcount++] = RESETROC;
                //					bufWrite(outBuffer, &bufcount, 0, 2);
                //				 	outBufSend(g_uart, outBuffer, bufcount);
            } else if (commandID == INITDIGIS) {
                uint16_t calerr = 0;
                uint16_t hverr = 0;


                // make sure DIGIs are powered up
                digi_write(DG_ADDR_EWS, 0xDEAD, 1);
                uint32_t read_value = digi_read(DG_ADDR_EWS, 1);
                if (read_value != 0xDEAD) {
                    calerr |= 0x1;
                }
                digi_write(DG_ADDR_EWS, 0xDEAD, 2);
                read_value = digi_read(DG_ADDR_EWS, 2);
                if (read_value != 0xDEAD) {
                    hverr |= 0x1;
                }



                init_DIGIs();

                bufcount = 0;
                outBuffer[bufcount++] = INITDIGIS;
                bufWrite(outBuffer, &bufcount, 4, 2);
                bufWrite(outBuffer, &bufcount, calerr, 2);
                bufWrite(outBuffer, &bufcount, hverr, 2);
                outBufSend(g_uart, outBuffer, bufcount);

            } else if (commandID == RESETDEVICE) {

                // Monica added 09/26/2019
                *(registers_0_addr + REG_ROC_FIFO_RESET) = 0;
                delay_ms(10);
                *(registers_0_addr + REG_ROC_FIFO_RESET) = 1;
                outBuffer[bufcount++] = RESETDEVICE;
                bufWrite(outBuffer, &bufcount, 0, 2);
                outBufSend(g_uart, outBuffer, bufcount);

            } else if (commandID == DUMPSETTINGS) {
                uint16_t channel = (uint16_t) buffer[4];
                outBuffer[bufcount++] = DUMPSETTINGS;
                if (channel >= 0 && channel < 96) {

                    bufWrite(outBuffer, &bufcount, 10, 2);
                    bufWrite(outBuffer, &bufcount, channel, 2);

                    bufWrite(outBuffer, &bufcount,
                default_gains_hv[channel], 2);
                    bufWrite(outBuffer, &bufcount,
                default_threshs_hv[channel], 2);
                    bufWrite(outBuffer, &bufcount,
                default_gains_cal[channel], 2);
                    bufWrite(outBuffer, &bufcount,
                default_threshs_cal[channel], 2);
                }

                else {
                    bufWrite(outBuffer, &bufcount, 768, 2);
                    for (uint8_t ic = 0; ic < 96; ic++) {
                        bufWrite(outBuffer, &bufcount, default_gains_hv[ic],
                        2);
                        bufWrite(outBuffer, &bufcount,
                    default_threshs_hv[ic], 2);
                        bufWrite(outBuffer, &bufcount,
                    default_gains_cal[ic], 2);
                        bufWrite(outBuffer, &bufcount,
                    default_threshs_cal[ic], 2);
                    }
                }
                outBufSend(g_uart, outBuffer, bufcount);

            } else if (commandID == READMONADCS) {

                //read currents

                uint32_t rx0;

                outBuffer[bufcount++] = READMONADCS;
                bufWrite(outBuffer, &bufcount, 72, 2);
                for (uint8_t i = 0; i < 2; i++) {
                    for (uint8_t j = 0; j < 12; j++) {
                        SPI_set_slave_select(&g_spi[i],
                        ((j >= 8) ?
                        SPI_SLAVE_2 :
                        (j < 4 ? SPI_SLAVE_0 : SPI_SLAVE_1)));
                        uint16_t addr = (j % 4 << 11);
                        SPI_transfer_frame(&g_spi[i], addr);
                        SPI_transfer_frame(&g_spi[i], addr);
                        rx0 = SPI_transfer_frame(&g_spi[i], addr);
                        SPI_clear_slave_select(&g_spi[i],
                        ((j >= 8) ?
                        SPI_SLAVE_2 :
                        (j < 4 ? SPI_SLAVE_0 : SPI_SLAVE_1)));

                        bufWrite(outBuffer, &bufcount, rx0, 2);
                    }
                }

                uint16_t tvs_val[4] = { 0 };

                for (uint8_t i = 0; i < 4; i++) {
                    *(registers_0_addr + REG_ROC_TVS_ADDR) = i;
                    delayUs(1);
                    tvs_val[i] = *(registers_0_addr + REG_ROC_TVS_VAL);
                    bufWrite(outBuffer, &bufcount, tvs_val[i], 2);
                    delayUs(1);
                }

                for (uint8_t ihvcal = 1; ihvcal < 3; ihvcal++) {
                    for (uint8_t i = 0; i < 4; i++) {
                        digi_write(DG_ADDR_TVS_ADDR, i, ihvcal);
                        delayUs(1);
                        tvs_val[i] = digi_read(DG_ADDR_TVS_VAL, ihvcal);
                        bufWrite(outBuffer, &bufcount, tvs_val[i], 2);
                        delayUs(1);
                    }
                }

                outBufSend(g_uart, outBuffer, bufcount);
                //				}else if (commandID == MCPWRITEPIN){
                //
                //					uint16_t mcp = readU16fromBytes(&buffer[4]);;
                //					uint16_t channel = readU16fromBytes(&buffer[6]);
                //					uint8_t retv = 0;
                //
                //					if (mcp > MCPHV3) retv = 255;
                //				    MCP_pinWrite(&preampMCP[mcp], channel, 1);
                //				    MCP_pinMode(&preampMCP[mcp], channel, MCP_OUTPUT);
                //				    MCP_pinMode(&preampMCP[mcp], channel, MCP_INPUT);
                //				    retv = MCP_pinRead(&preampMCP[mcp], channel);
                //				    MCP_pinMode(&preampMCP[mcp], channel, MCP_OUTPUT);
                //
                //					outBuffer[bufcount++] = MCPWRITEPIN;
                //					outBuffer[bufcount++] = 4;
                //					outBuffer[bufcount++] = mcp;
                //					outBuffer[bufcount++] = retv;
                //					outBuffer[bufcount++] = channel & 0xff;
                //					outBuffer[bufcount++] = channel >> 8;
                //
                //					UART_send(&g_uart, outBuffer ,bufcount );

            } else if (commandID == READHISTO) {
                uint8_t channel = (uint8_t) buffer[4];
                uint8_t hv_or_cal = (uint8_t) buffer[5];
                uint16_t output[256];
                read_histogram(channel, hv_or_cal, output);

                outBuffer[bufcount++] = READHISTO;
                bufWrite(outBuffer, &bufcount, 512, 2);
                for (int i = 0; i < 256; i++) {
                    bufWrite(outBuffer, &bufcount, output[i], 2);
                }
                outBufSend(g_uart, outBuffer, bufcount);


            } else if (commandID == NVMWRITE) {
                uint8_t rw = (uint8_t) buffer[4];

                uint8_t user_key[24] = {0x00};
                uint8_t cmd = SNVM_NON_AUTHEN_TEXT_REQUEST_CMD;
                uint16_t addr = readU16fromBytes(&buffer[5]); //no need to pass more than 2 bytes. the writable part of the nvm starts at 0
                uint16_t data = readU16fromBytes(&buffer[7]);
                uint8_t nvmadmin[4] = {0x00};

                uint8_t text[280] = {0x0};
                text[0] = data & 0xFF;
                text[1] = (data >> 8) & 0xFF;
                uint8_t status = 0;

                outBuffer[bufcount++] = NVMWRITE;
                bufWrite(outBuffer, &bufcount, 5, 2);

                if (rw >0 ) {

                    status = SYS_secure_nvm_write(cmd, addr, &text[0], user_key, 0);
                }
                else{
                    status = SYS_secure_nvm_read(addr, 0, &nvmadmin[0], text, 252u, 0);
                }
                uint16_t reply = (text[1] << 8) | text[0];
                bufWrite(outBuffer, &bufcount, rw, 1);
                bufWrite(outBuffer, &bufcount, status, 2);
                bufWrite(outBuffer, &bufcount, reply, 2);

                outBufSend(g_uart, outBuffer, bufcount);

            } else if (commandID == DIGIRW) {
                uint8_t rw = (uint8_t) buffer[4];
                uint8_t thishvcal = (uint8_t) buffer[5];
                uint8_t address = (uint8_t) buffer[6];
                uint16_t adcaddress = address;
                if (rw & 0x2) {
                    adcaddress |= 0x100;
                    rw &= 0x1;
                }
                uint32_t data = readU32fromBytes(&buffer[7]);

                outBuffer[bufcount++] = DIGIRW;
                bufWrite(outBuffer, &bufcount, 7, 2);

                if (thishvcal < 3) {
                    if (rw == 0) {					//read
                        data = digi_read(address, thishvcal);
                    } else {
                        digi_write(address, data, thishvcal);
                    }
                } else {
                    if (thishvcal == 3) {
                        if (rw == 0) {					//read
                            data = *(registers_0_addr + address);
                        } else {
                            *(registers_0_addr + address) = data;
                        }
                    } else {
                        uint8_t adc_num = thishvcal - 4;
                        if (rw == 0) {
                            data = adc_read(adcaddress, adc_num);
                        } else {
                            uint16_t adc_mask = (0x1 << adc_num);
                            adc_write(adcaddress, data, adc_mask);
                        }
                    }
                }
                bufWrite(outBuffer, &bufcount, rw, 1);
                bufWrite(outBuffer, &bufcount, thishvcal, 1);
                bufWrite(outBuffer, &bufcount, address, 1);
                bufWrite(outBuffer, &bufcount, data, 4);
                outBufSend(g_uart, outBuffer, bufcount);

#ifndef	DTCDDRTEST  // Monica added for allowing all other DDR test functions

            } else if (commandID == GETDEVICEID) {

                uint8_t data_buffer[16];
                uint8_t dinfo_buffer[36];

                uint8_t status;
                status = SYS_get_serial_number(data_buffer, 0);
                status = SYS_get_design_info(dinfo_buffer, 0);

                outBuffer[bufcount++] = GETDEVICEID;
                bufWrite(outBuffer, &bufcount, 52, 2);
                for (uint8_t i = 0; i < 16; i++)
                outBuffer[bufcount++] = data_buffer[i];
                for (uint8_t i = 0; i < 36; i++)
                outBuffer[bufcount++] = dinfo_buffer[i];

                outBufSend(g_uart, outBuffer, bufcount);

            }else if (commandID == GETUSERCODE){
                uint8_t data1_buffer [1024];

                status = SYS_get_user_code(data1_buffer, 0u);
                outBuffer[bufcount++] = GETUSERCODE;
                bufWrite(outBuffer, &bufcount, 4, 2);
                for (uint8_t i = 0; i < 4; i++)
                outBuffer[bufcount++] = data1_buffer[i];
                outBufSend(g_uart, outBuffer, bufcount);

            } else if (commandID == GETILP) {
                outBuffer[bufcount++] = GETILP;
                bufWrite(outBuffer, &bufcount, 7, 2);

                ilp22qs_init();
                uint8_t ret = ilps22qs_id_get();
                bufWrite(outBuffer, &bufcount, ret, 1);
                ilps22qs_all_sources_t all_sources;
                ilps22qs_all_sources_get(&all_sources);
                ilps22qs_md_t md;
                md.odr = ILPS22QS_4Hz;
                md.avg = ILPS22QS_16_AVG;
                md.lpf = ILPS22QS_LPF_ODR_DIV_4;
                md.fs = ILPS22QS_4060hPa;
                ilps22qs_data_t data;
                ilps22qs_data_get(&md, &data);
                bufWrite(outBuffer, &bufcount, data.heat.raw, 2);
                bufWrite(outBuffer, &bufcount, data.pressure.raw, 4);

                outBufSend(g_uart, outBuffer, bufcount);

            }else if (commandID == GETGITREV){
                outBuffer[bufcount++] = GETGITREV;
                bufWrite(outBuffer, &bufcount, sizeof(LAST_GIT_REV)-1 , 2);
                for (uint8_t i = 0; i < sizeof(LAST_GIT_REV)-1; i++){
                    outBuffer[bufcount++] = LAST_GIT_REV[i];
                }
                outBufSend(g_uart, outBuffer, bufcount);

            } else if (commandID == SETFUSEON) {
                uint8_t preamp_number = (uint8_t) buffer[4];
                uint8_t time = (uint8_t) buffer[5];

                for (uint8_t i = 0; i < 48; i++) {
                    MCP_pinWrite(&preampMCP[MCPFC0 + i / 16], i % 16 + 1,
                    0);
                }

                MCP_pinWrite(&preampMCP[MCPFC0 + preamp_number / 16],
                preamp_number % 16 + 1, 1);

                if (time > 0) {
                    delay_ms(time * 1000);
                    MCP_pinWrite(&preampMCP[MCPFC0 + preamp_number / 16],
                    preamp_number % 16 + 1, 0);
                }

                outBuffer[bufcount++] = SETFUSEON;
                bufWrite(outBuffer, &bufcount, 2, 2);
                bufWrite(outBuffer, &bufcount, preamp_number, 1);
                bufWrite(outBuffer, &bufcount, time, 1);
                outBufSend(g_uart, outBuffer, bufcount);

            } else if (commandID == SETFUSEOFF) {

                for (uint8_t i = 0; i < 48; i++) {
                    MCP_pinWrite(&preampMCP[MCPFC0 + i / 16], i % 16 + 1,
                    0);
                }

                outBuffer[bufcount++] = SETFUSEOFF;
                bufWrite(outBuffer, &bufcount, 0, 2);
                outBufSend(g_uart, outBuffer, bufcount);

            } else if (commandID == READKEY) {
                outBuffer[bufcount++] = READKEY;
                bufWrite(outBuffer, &bufcount, 8, 2);

                uint16_t key_temp = ADC124S051_read(&g_spi[2], 0, 1);
                uint16_t v2p5 = ADC124S051_read(&g_spi[2], 0, 3);
                uint16_t v5p1 = ADC124S051_read(&g_spi[2], 0, 0);
                uint16_t dcdctemp = ADC124S051_read(&g_spi[2], 0, 2);

                bufWrite(outBuffer, &bufcount, key_temp, 2);
                bufWrite(outBuffer, &bufcount, v2p5, 2);
                bufWrite(outBuffer, &bufcount, v5p1, 2);
                bufWrite(outBuffer, &bufcount, dcdctemp, 2);
                outBufSend(g_uart, outBuffer, bufcount);

            } else if (commandID == DDRSTATUS) {
                outBuffer[bufcount++] = DDRSTATUS;
                bufWrite(outBuffer, &bufcount, 1, 2);
                bufWrite(outBuffer, &bufcount,
                *(registers_0_addr + REG_ROC_DDR_CTRLREADY), 1);
                outBufSend(g_uart, outBuffer, bufcount);

#endif

                //***********************************begin of DRAC Test commands****************************************************************************************
#ifdef  DRACTEST
            }else if (commandID == XCVRALIGN){
                uint8_t align   = (uint8_t) buffer[4];
                *(registers_0_addr + REG_ROC_DTC_ENABLE_RESET) = align; // enable PRBS data to Core_PCS

                outBuffer[bufcount++] = XCVRALIGN;
                bufWrite(outBuffer, &bufcount, 1, 2);
                bufWrite(outBuffer, &bufcount, align, 1);
                outBufSend(g_uart, outBuffer, bufcount);

            } else if (commandID == PRBSET) {
                uint8_t prbs_en = (uint8_t) buffer[4];
                *(registers_0_addr + REG_ROC_PRBS_EN) = prbs_en; // enable PRBS data to Core_PCS

                outBuffer[bufcount++] = PRBSET;
                bufWrite(outBuffer, &bufcount, 1, 2);
                bufWrite(outBuffer, &bufcount, prbs_en, 1);
                outBufSend(g_uart, outBuffer, bufcount);

            } else if (commandID == PRBSSTATUS) {
                outBuffer[bufcount++] = PRBSSTATUS;
                bufWrite(outBuffer, &bufcount, 6, 2);
                bufWrite(outBuffer, &bufcount,
                *(registers_0_addr + REG_ROC_PRBS_LOCK), 1);
                bufWrite(outBuffer, &bufcount,
                *(registers_0_addr + REG_ROC_PRBS_ON), 1);
                bufWrite(outBuffer, &bufcount,
                *(registers_0_addr + REG_ROC_PRBS_ERRORCNT), 4);
                outBufSend(g_uart, outBuffer, bufcount);

            } else if (commandID == PRBSSTART) {
                *(registers_0_addr + REG_ROC_PRBS_EN) = 1; // enable PRBS data to Core_PCS
                outBuffer[bufcount++] = PRBSSTART;
                bufWrite(outBuffer, &bufcount, 0, 2);
                outBufSend(g_uart, outBuffer, bufcount);

            } else if (commandID == PRBSSTOP) {
                *(registers_0_addr + REG_ROC_PRBS_EN) = 0; // disable PRBS data to Core_PCS
                outBuffer[bufcount++] = PRBSSTOP;
                bufWrite(outBuffer, &bufcount, 0, 2);
                outBufSend(g_uart, outBuffer, bufcount);

            } else if (commandID == PRBSERRORIN) {
                *(registers_0_addr + REG_ROC_PRBS_ERRORIN) = 1; // enable error as 0xEFFE in PRBS generator
                outBuffer[bufcount++] = PRBSERRORIN;
                bufWrite(outBuffer, &bufcount, 0, 2);
                outBufSend(g_uart, outBuffer, bufcount);

            } else if (commandID == PRBSERRORCLR) {
                *(registers_0_addr + REG_ROC_PRBS_ERRORCLR) = 1; // enable PRBS generator and checker logic
                outBuffer[bufcount++] = PRBSERRORCLR;
                bufWrite(outBuffer, &bufcount, 0, 2);
                outBufSend(g_uart, outBuffer, bufcount);

            } else if (commandID == DDRTESTEN) {
                uint8_t ddr_test_en = (uint8_t) buffer[4];
                *(registers_0_addr + REG_ROC_DDRTEST_EN) = ddr_test_en; // enable TEST DATA to DDR

                outBuffer[bufcount++] = DDRTESTEN;
                bufWrite(outBuffer, &bufcount, 1, 2);
                bufWrite(outBuffer, &bufcount, ddr_test_en, 1);
                outBufSend(g_uart, outBuffer, bufcount);

            } else if (commandID == DDRTESTSETUP) {
                uint32_t ddr_blockno = readU32fromBytes(&buffer[4]); //maximum is 256

                // PATTERN_EN must be set BEFORE page_no to prevent write to DDR3 from standard digififo
                *(registers_0_addr + REG_ROC_DDRTEST_BLKNO) = ddr_blockno;

                outBuffer[bufcount++] = DDRTESTSETUP;
                bufWrite(outBuffer, &bufcount, 4, 2);
                bufWrite(outBuffer, &bufcount, ddr_blockno, 4);
                outBufSend(g_uart, outBuffer, bufcount);

            } else if (commandID == DDRTESTWRITE) {

                *(registers_0_addr + REG_ROC_DDRTEST_EN) = 1; // enable TEST DATA to DDR
                delayUs(100);

                *(registers_0_addr + REG_ROC_DDRTEST_WREN) = 1;
                delayUs(100);

                *(registers_0_addr + REG_ROC_DDRTEST_EN) = 0; // disable TEST DATA to DDR

                //                     uint32_t ddr_blockno = *(registers_0_addr + REG_ROC_DDRTEST_BLKNO);

                outBuffer[bufcount++] = DDRTESTWRITE;
                bufWrite(outBuffer, &bufcount, 4, 2);
                //                    bufWrite(outBuffer, &bufcount, ddr_blockno, 4);
                bufWrite(outBuffer, &bufcount,
                *(registers_0_addr + REG_ROC_DDRTEST_BLKNO), 4);
                outBufSend(g_uart, outBuffer, bufcount);

            } else if (commandID == DDRTESTREAD) {

                *(registers_0_addr + REG_ROC_DDRTEST_EN) = 1; // enable TEST DATA from DDR
                delayUs(100);

                *(registers_0_addr + REG_ROC_DDRTEST_RDEN) = 1;
                delayUs(100);

                *(registers_0_addr + REG_ROC_DDRTEST_EN) = 0; // disable TEST DATA from DDR

                outBuffer[bufcount++] = DDRTESTREAD;
                bufWrite(outBuffer, &bufcount, 4, 2);
                bufWrite(outBuffer, &bufcount,
                *(registers_0_addr + REG_ROC_DDRTEST_BLKNO), 4);
                outBufSend(g_uart, outBuffer, bufcount);

            } else if (commandID == DDRTESTSTATUS) {
                outBuffer[bufcount++] = DDRTESTSTATUS;
                bufWrite(outBuffer, &bufcount, 10, 2);
                bufWrite(outBuffer, &bufcount,
                *(registers_0_addr + REG_ROC_DDR_CTRLREADY), 1);
                bufWrite(outBuffer, &bufcount,
                *(registers_0_addr + REG_ROC_DDRTEST_STATUS), 1);
                bufWrite(outBuffer, &bufcount,
                *(registers_0_addr + REG_ROC_DDRTEST_ERRCNT), 4);
                bufWrite(outBuffer, &bufcount,
                *(registers_0_addr + REG_ROC_DDRTEST_ERRLOC), 4);
                outBufSend(g_uart, outBuffer, bufcount);


#endif
                //***********************************begin of DDR commands****************************************************************************************
#ifdef	DTCDDRTEST

            }else if (commandID == DDRSTATUS){
                outBuffer[bufcount++] = DDRSTATUS;
                bufWrite(outBuffer, &bufcount, 1, 2);
                bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_CTRLREADY), 1);
                outBufSend(g_uart, outBuffer, bufcount);

            }else if (commandID == DDRRAMREAD){
                // MT 02/28/2021   simplified to pass a fixed size of RAM content to file, as specified by "ddr_addr2read"
                uint32_t ddr_addr2read = readU32fromBytes(&buffer[4]);

                outBuffer[bufcount++] = DDRRAMREAD;
                bufWrite(outBuffer, &bufcount, 4, 2);
                bufWrite(outBuffer, &bufcount, ddr_addr2read, 4);
                outBufSend(g_uart, outBuffer, bufcount);

                // read RAM
                readout_obloc = 0;
                bufWrite(dataBuffer, &readout_obloc, STARTTRG, 2);
                readout_obloc_place_holder = readout_obloc;
                readout_obloc += 2;

                for (uint32_t i= 0; i < ddr_addr2read; i++){
                    *(registers_0_addr + REG_ROC_DDR_RAM_ADDR) = i;
                    delayUs(100);

                    *(registers_0_addr + REG_ROC_DDR_RAM_REN) = 1;
                    delayUs(100);

                    volatile uint32_t ramdata = *(registers_0_addr + REG_ROC_DDR_RAM_DATA);
                    bufWrite(dataBuffer, &readout_obloc, ramdata, 4);
                }
                bufWrite(dataBuffer, &readout_obloc_place_holder, (readout_obloc-4), 2);
                UART_send(&g_uart, dataBuffer, readout_obloc);

                readout_obloc = 0;
                bufWrite(dataBuffer, &readout_obloc, ENDOFDATA, 2);
                UART_send(&g_uart, dataBuffer ,2);

            }else if (commandID == DDRSPEEDTEST){
                uint8_t ddr_option = (uint8_t) buffer[4]; 	// which test: 1 -> WR;  2 -> RD&test;  3 -> WR&RD(&test)
                uint8_t ddr_burst  = (uint8_t) buffer[5];  	// burst size: min=0, max=255)
                uint8_t ddr_pattern= (uint8_t) buffer[6];	// pattern to write/test
                uint32_t ddr_nhit   = readU32fromBytes(&buffer[7]);  // number of DDR bursts (1024 to fill FIFOs): max depends on burst size

                *(registers_0_addr + REG_ROC_DDR_BURST) 	= ddr_burst;
                *(registers_0_addr + REG_ROC_DDR_PATTERN) 	= ddr_pattern;
                *(registers_0_addr + REG_ROC_DDR_NHITS) 	= ddr_nhit;

                // PATTERN_EN needs to be 0 for this test and latched by SIM_EN (via DDR_CS)
                *(registers_0_addr + REG_ROC_DDR_PATTERN_EN) = 0;
                delayUs(100);

                if (ddr_option == 1) { 			// write speed test
                    *(registers_0_addr + REG_ROC_DDR_WEN) = 1;
                } else if (ddr_option == 2) { 	// read speed test
                    *(registers_0_addr + REG_ROC_DDR_REN) = 1;
                } else if (ddr_option == 3) { 	// write & read speed test
                    *(registers_0_addr + REG_ROC_DDR_RWEN) = 1;
                }

                delay_ms(100);

                // return FIFO status AFTER write
                uint16_t ddr_fifo_diagn = *(registers_0_addr + REG_ROC_DDR_FIFODIA);

                outBuffer[bufcount++] = DDRSPEEDTEST;
                bufWrite(outBuffer, &bufcount, 2, 2);
                bufWrite(outBuffer, &bufcount, ddr_fifo_diagn, 2);
                outBufSend(g_uart, outBuffer, bufcount);


            }else if (commandID == DDRSPEEDREAD){
                uint8_t ddr_option = (uint8_t) buffer[4]; 	// which test: 1 -> WR;  2 -> RD&test;  3 -> WR&RD(&test)

                //FIFO status BEFORE read
                outBuffer[bufcount++] = DDRSPEEDREAD;
                bufWrite(outBuffer, &bufcount, 2, 2);
                bufWrite(outBuffer, &bufcount,  *(registers_0_addr + REG_ROC_DDR_FIFODIA), 2);
                outBufSend(g_uart, outBuffer, bufcount);

                volatile uint16_t ddr_write_empty, ddr_read_empty;
                volatile uint32_t wrt_data, rdt_data;

                // start reading appropriate timer FIFO until empty. ie while VALID is high
                readout_obloc = 0;
                bufWrite(dataBuffer, &readout_obloc, STARTTRG, 2);
                readout_obloc_place_holder = readout_obloc;
                readout_obloc += 2;

                uint32_t wr_cnt = 0;
                uint32_t rd_cnt = 0;
                if (ddr_option == 1) {  			// write speed FIFO data

                    // loop to write to file only until FIFO is empty
                    for (uint32_t j=0;j<1000;j++) { // limiting to 1000 loops ensures that
                        // dataBuffer does not reach the size limit of 4096 bytes

                        volatile uint16_t ddr_fifo_diag = *(registers_0_addr + REG_ROC_DDR_FIFODIA);
                        ddr_write_empty = (ddr_fifo_diag & 0x0001);

                        if (ddr_write_empty == 0) {
                            wr_cnt++;
                            *(registers_0_addr + REG_ROC_DDR_WRT_REN) = 1;

                            delayUs(100);
                            wrt_data = *(registers_0_addr + REG_ROC_DDR_WRTIME);
                            bufWrite(dataBuffer, &readout_obloc, wrt_data, 4);
                        }
                    }

                } else if (ddr_option == 2) {  // read speed FIFO data

                    for (uint32_t j=0;j<1000;j++) { // limiting to 1000 loops ensures that
                        // dataBuffer does not reach the size limit of 4096 bytes

                        volatile uint16_t ddr_fifo_diag = *(registers_0_addr + REG_ROC_DDR_FIFODIA);
                        ddr_read_empty = (ddr_fifo_diag & 0x0010);

                        if (ddr_read_empty == 0) {
                            rd_cnt++;
                            *(registers_0_addr + REG_ROC_DDR_RDT_REN) = 1;

                            delayUs(100);
                            rdt_data = *(registers_0_addr + REG_ROC_DDR_RDTIME);
                            bufWrite(dataBuffer, &readout_obloc, rdt_data, 4);
                        }
                    }
                }
                bufWrite(dataBuffer, &readout_obloc_place_holder, (readout_obloc-4), 2);
                UART_send(&g_uart, dataBuffer, readout_obloc);

                readout_obloc = 0;
                bufWrite(dataBuffer, &readout_obloc, ENDOFDATA, 2);
                UART_send(&g_uart, dataBuffer ,2);

                // FIFO status AFTER read
                bufcount = 0;
                outBuffer[bufcount++] = DDRSPEEDREAD;
                bufWrite(outBuffer, &bufcount, 10, 2);
                bufWrite(outBuffer, &bufcount, wr_cnt, 4);
                bufWrite(outBuffer, &bufcount, rd_cnt, 4);
                bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_FIFODIA), 2);
                UART_send(&g_uart, outBuffer ,bufcount );


            }else if (commandID == DDRSPEEDERR){

                // report and number of errors found
                uint32_t ddr_error = *(registers_0_addr + REG_ROC_DDR_ERRCNT);

                outBuffer[bufcount++] = DDRSPEEDERR;
                bufWrite(outBuffer, &bufcount, 4, 2);
                bufWrite(outBuffer, &bufcount, ddr_error, 4);
                outBufSend(g_uart, outBuffer, bufcount);

                if (ddr_error==0) {

                    readout_obloc = 0;
                    bufWrite(dataBuffer, &readout_obloc, EMPTY, 2);
                    UART_send(&g_uart, dataBuffer, readout_obloc);

                } else {

                    readout_obloc = 0;
                    bufWrite(dataBuffer, &readout_obloc, STARTTRG, 2);
                    readout_obloc_place_holder = readout_obloc;
                    readout_obloc += 2;

                    volatile uint16_t ddr_fifo_diag, ddr_err_empty;
                    volatile uint32_t err_loc_data, true_data_l, true_data_h, expc_data_l, expc_data_h;

                    for (uint16_t j=0;j<128;j++) {  // size of DATA_FIFO

                        ddr_fifo_diag = *(registers_0_addr + REG_ROC_DDR_FIFODIA);
                        ddr_err_empty = (ddr_fifo_diag & 0x0100);

                        if (ddr_err_empty == 0) {

                            *(registers_0_addr + REG_ROC_DDR_ERR_REN) = 1;

                            delayUs(100);
                            err_loc_data = *(registers_0_addr + REG_ROC_DDR_ERRLOC);
                            true_data_l  = *(registers_0_addr + REG_ROC_DDR_TRUEL);
                            true_data_h  = *(registers_0_addr + REG_ROC_DDR_TRUEH);
                            expc_data_l  = *(registers_0_addr + REG_ROC_DDR_EXPCL);
                            expc_data_h  = *(registers_0_addr + REG_ROC_DDR_EXPCH);

                            delayUs(100);
                            bufWrite(dataBuffer, &readout_obloc, err_loc_data,4);
                            bufWrite(dataBuffer, &readout_obloc, true_data_l, 4);
                            bufWrite(dataBuffer, &readout_obloc, true_data_h, 4);
                            bufWrite(dataBuffer, &readout_obloc, expc_data_l, 4);
                            bufWrite(dataBuffer, &readout_obloc, expc_data_h, 4);
                            bufWrite(dataBuffer, &readout_obloc, 0xABBA, 2);
                        }
                    }

                    bufWrite(dataBuffer, &readout_obloc_place_holder, (readout_obloc-4), 2);
                    UART_send(&g_uart, dataBuffer, readout_obloc);

                    readout_obloc = 0;
                    bufWrite(dataBuffer, &readout_obloc, ENDOFDATA, 2);
                    UART_send(&g_uart, dataBuffer, 2);
                }


                //				}else if (commandID == DDRSTATUS){
                //					outBuffer[bufcount++] = DDRSTATUS;
                //					bufWrite(outBuffer, &bufcount, 37, 2);
                //					bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_CTRLREADY), 1);
                //					bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_CONV_DATA), 4);
                //					bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_FULL), 1);
                //					bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_PAGEWR), 4);
                //					bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_PAGERD), 4);
                //					bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_MEMFIFO_EMPTY), 1);
                //					bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_MEMFIFO_FULL), 1);
                //					bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_TEMPFIFO_EMPTY), 1);
                //					bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_TEMPFIFO_FULL), 1);
                //					bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_MEMFIFO_DATA0), 4);
                //					bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_MEMFIFO_DATA1), 4);
                //					bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_DIAG0), 4);
                //					bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_DIAG1), 4);
                //					outBufSend(g_uart, outBuffer, bufcount);

            }else if (commandID == DDRPATTERNREAD){
                // MT --same as DDRRAMREAD but only reads and returns location of error register
                //    It has only one parameter (ddroffset = memory offset in multiple of 1 kB).
                //    All other testDDR parameters fixed to write to DDR 1kB of increasing one data bits
                uint32_t ddroffset = readU32fromBytes(&buffer[4]);
                // MT 02/10/2020  add pattern parameter
                uint32_t ddrpattern = readU32fromBytes(&buffer[8]);

                *(registers_0_addr + REG_ROC_DDR_OFFSET) = ddroffset;
                delayUs(100);

                *(registers_0_addr + REG_ROC_DDR_NHITS) = 1;
                *(registers_0_addr + REG_ROC_DDR_PATTERN_EN) = 0;
                delayUs(100);

                *(registers_0_addr + REG_ROC_DDR_PATTERN) = ddrpattern;
                delayUs(100);

                // write pattern to DDR memory
                *(registers_0_addr + REG_ROC_DDR_WEN) = 1;
                delay_ms(10);

                //read pattern from DDR memory to RAM
                *(registers_0_addr + REG_ROC_DDR_REN) = 1;
                delay_ms(10);

                // read error location
                uint32_t errloc = *(registers_0_addr + REG_ROC_DDR_ERRLOC);

                outBuffer[bufcount++] = DDRPATTERNREAD;
                bufWrite(outBuffer, &bufcount, 4, 2);
                bufWrite(outBuffer, &bufcount, errloc, 4);
                outBufSend(g_uart, outBuffer, bufcount);


            }else if (commandID == DDRRAMFILL){
                // MT same as DDRSPEEDTEST for option 2 (read-only)
                //	  plus extra register to specify DDR read address to start dumping to RAM
                uint8_t ddrpattern = (uint8_t) buffer[4];
                uint8_t ddrburst  = (uint8_t) buffer[5];  	// burst size: min=0, max=255)
                uint32_t ddrnhit = readU32fromBytes(&buffer[6]);
                uint32_t ddroffset = readU32fromBytes(&buffer[10]);

                *(registers_0_addr + REG_ROC_DDR_PATTERN) 	= ddrpattern;
                *(registers_0_addr + REG_ROC_DDR_BURST) 	= ddrburst;
                *(registers_0_addr + REG_ROC_DDR_NHITS) 	= ddrnhit;
                *(registers_0_addr + REG_ROC_DDR_LOCRAM)  	= ddroffset;

                // PATTERN_EN needs to be 0 for this test and latched by SIM_EN (via DDR_CS)
                *(registers_0_addr + REG_ROC_DDR_PATTERN_EN) = 0;
                delayUs(100);

                // read speed test
                *(registers_0_addr + REG_ROC_DDR_REN) = 1;

                delay_ms(1000);

                outBuffer[bufcount++] = DDRRAMFILL;
                bufWrite(outBuffer, &bufcount, 0, 2);
                outBufSend(g_uart, outBuffer, bufcount);


            }else if (commandID == DDRBURSTREAD){
                // returns cnt of DDR WR-data and RD-data bursts
                outBuffer[bufcount++] = DDRBURSTREAD;
                bufWrite(outBuffer, &bufcount, 8, 2);
                bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_WRBCNT), 4);
                bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_RDBCNT), 4);
                outBufSend(g_uart, outBuffer, bufcount);


            }else if (commandID == DDRSIMUSET){
                // sets and returns ON/OFF status of DDR Simulator
                uint8_t ddrsimuset = (uint8_t) buffer[4];
                *(registers_0_addr + REG_ROC_DDR_SET) = ddrsimuset;

                outBuffer[bufcount++] = DDRSIMUSET;
                bufWrite(outBuffer, &bufcount, 1, 2);
                bufWrite(outBuffer, &bufcount, ddrsimuset, 1);
                outBufSend(g_uart, outBuffer, bufcount);

            }else if (commandID == SERIALSET){
                // set and returns enablew touse SERIAL commands to DDRInterface
                uint8_t ser_en   = (uint8_t) buffer[4];
                *(registers_0_addr + REG_ROC_DDR_CS) = ser_en; // enable DTCInterface signals to Core_PCS

                outBuffer[bufcount++] = SERIALSET;
                bufWrite(outBuffer, &bufcount, 1, 2);
                bufWrite(outBuffer, &bufcount, ser_en, 1);
                outBufSend(g_uart, outBuffer, bufcount);

            }else if (commandID == DDRSETUP){
                uint32_t ddr_pageno = readU32fromBytes(&buffer[4]); //maximum is 256
                uint8_t ddr_select = (uint8_t) buffer[8];   // unused since v12.6. Set when needed in DDRFILL/DDRREAD
                uint8_t ddr_set    = (uint8_t) buffer[9];   // unused since v12.4
                uint8_t ddr_pattern = (uint8_t) buffer[10];
                uint8_t ddr_pattern_en = (uint8_t) buffer[11];

                // PATTERN_EN must be set BEFORE page_no to prevent write to DDR3 from standard digififo
                *(registers_0_addr + REG_ROC_DDR_PATTERN_EN)= ddr_pattern_en;
                *(registers_0_addr + REG_ROC_DDR_PAGENO)    = ddr_pageno;
                *(registers_0_addr + REG_ROC_DDR_PATTERN)   = ddr_pattern;

                // latched configuration via SIM_EN (via DDR_CS)
                delayUs(100);

                outBuffer[bufcount++] = DDRSETUP;
                bufWrite(outBuffer, &bufcount, 6, 2);
                bufWrite(outBuffer, &bufcount, ddr_pageno, 4);
                bufWrite(outBuffer, &bufcount, ddr_pattern, 1);
                bufWrite(outBuffer, &bufcount, ddr_pattern_en, 1);
                outBufSend(g_uart, outBuffer, bufcount);


            }else if (commandID == DDRFILL){
                volatile uint32_t pages_read = *(registers_0_addr + REG_ROC_DDR_PAGERD);

                outBuffer[bufcount++] = DDRFILL;
                bufWrite(outBuffer, &bufcount, 8, 2);
                bufWrite(outBuffer, &bufcount, pages_read, 4);

                // enable simulated FIFO_RE
                *(registers_0_addr + REG_ROC_DDR_SEL) = 1;

                *(registers_0_addr + REG_ROC_DDR_FIFO_RE) = 1;
                delay_ms(1);

                // disable simulated FIFO_RE
                *(registers_0_addr + REG_ROC_DDR_SEL) = 0;

                pages_read = *(registers_0_addr + REG_ROC_DDR_PAGERD);
                bufWrite(outBuffer, &bufcount, pages_read, 4);
                outBufSend(g_uart, outBuffer, bufcount);

            }else if (commandID == DDRWRITE){

                *(registers_0_addr + REG_ROC_DDR_FIFOWEN) = 1;

                outBuffer[bufcount++] = DDRWRITE;
                bufWrite(outBuffer, &bufcount, 0, 2);
                outBufSend(g_uart, outBuffer, bufcount);

            }else if (commandID == DDRREAD){

                uint8_t iffull = *(registers_0_addr + REG_ROC_DDR_FULL);
                uint32_t pages_written = *(registers_0_addr + REG_ROC_DDR_PAGEWR);
                volatile uint32_t pages_read = *(registers_0_addr + REG_ROC_DDR_PAGERD);

                outBuffer[bufcount++] = DDRREAD;
                bufWrite(outBuffer, &bufcount, 6, 2);
                bufWrite(outBuffer, &bufcount, pages_read, 4);
                bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_MEMFIFO_EMPTY), 1);
                bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_MEMFIFO_FULL), 1);
                outBufSend(g_uart, outBuffer, bufcount);

                // read 1kB of MEMFIFO
                readout_obloc = 0;
                bufWrite(dataBuffer, &readout_obloc, STARTTRG, 2);
                readout_obloc_place_holder = readout_obloc;
                readout_obloc += 2;

                // enable simulated MEMFIFO_RE
                *(registers_0_addr + REG_ROC_DDR_SEL) = 1;

                for (uint16_t j=0;j<128;j++){ // 8kb in 64bit = 128 reads
                    volatile uint32_t digioutput0, digioutput1;
                    *(registers_0_addr + REG_ROC_DDR_MEMFIFO_RE) = 1;
                    delayUs(100);
                    //*(registers_0_addr + REG_ROC_DDR_MEMFIFO_RE) = 0; // this is a level now, not a pulse, to accommodate simulated clock

                    digioutput0 = *(registers_0_addr + REG_ROC_DDR_MEMFIFO_DATA0);
                    digioutput1 = *(registers_0_addr + REG_ROC_DDR_MEMFIFO_DATA1);
                    delayUs(100);

                    bufWrite(dataBuffer, &readout_obloc, ((digioutput0 & 0xFFFF0000)>>16), 2);
                    bufWrite(dataBuffer, &readout_obloc, (digioutput0 & 0xFFFF), 2);
                    bufWrite(dataBuffer, &readout_obloc, ((digioutput1 & 0xFFFF0000)>>16), 2);
                    bufWrite(dataBuffer, &readout_obloc, (digioutput1 & 0xFFFF), 2);
                }
                bufWrite(dataBuffer, &readout_obloc_place_holder, (readout_obloc-4), 2);

                UART_send(&g_uart, dataBuffer, readout_obloc);

                readout_obloc = 0;
                bufWrite(dataBuffer, &readout_obloc, ENDOFDATA, 2);
                UART_send(&g_uart, dataBuffer ,2);

                // disable simulated MEMFIFO_RE
                *(registers_0_addr + REG_ROC_DDR_SEL) = 0;

                bufcount = 0;
                outBuffer[bufcount++] = DDRREAD;
                bufWrite(outBuffer, &bufcount, 2, 2);
                bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_MEMFIFO_EMPTY), 1);
                bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_MEMFIFO_FULL), 1);
                UART_send(&g_uart, outBuffer ,bufcount );
#endif
                //*********************************** begin of DTC SIM commands****************************************************************************************
#ifdef DTCDDRTEST
            }else if (commandID == DCSREAD){
                uint16_t dtc_addr  = readU16fromBytes(&buffer[4]);

                // set Simulation Enable, DTC Simulator as output,
                // Packet Type to DCSRequest and OP_CODE to single read
                uint8_t dtc_output = 0;
                uint8_t dtc_opcode = 0;
                uint8_t dtc_packet_type = 0;

                // after adding CFO simulator, need to disable BEFORE any DCS simulation function!
                *(registers_0_addr + REG_ROC_DDR_CFO_EN)  = 0;

                // pass simulation parameters
                DCS_pass_sim_param(1, dtc_output, dtc_opcode, dtc_packet_type);

                // pass address
                DCS_pass_addr_data(dtc_addr, 0, 0);

                // send out simulated packet
                DCS_sim_packet_send();

                // read data after DCS reply
                delay_ms(10);
                uint32_t dtcsim_read_data = *(registers_0_addr + REG_ROC_DTC_SIM_DATA_READ);

                // clear simulation parameters
                //DCS_pass_sim_param(0, 0, 0, 0);
                DCS_pass_sim_param(0, dtc_output, dtc_opcode, dtc_packet_type);

                outBuffer[bufcount++] = DCSREAD;
                bufWrite(outBuffer, &bufcount, 4, 2);
                bufWrite(outBuffer, &bufcount, (dtcsim_read_data>>16) & 0xFFFF, 2);
                bufWrite(outBuffer, &bufcount, (dtcsim_read_data)     & 0xFFFF, 2);
                outBufSend(g_uart, outBuffer, bufcount);


            }else if (commandID == DCSWRITE){
                uint16_t dtc_addr  = readU16fromBytes(&buffer[4]);
                uint16_t dtc_data  = readU16fromBytes(&buffer[6]);

                // set Simulation Enable, DTC Simulator as output,
                // Packet Type to DCSRequest and OP_CODE to single write
                uint8_t dtc_output = 0;
                uint8_t dtc_opcode = 1;
                uint8_t dtc_packet_type = 0;

                // after adding CFO simulator, need to disable BEFORE any DCS simulation function!
                *(registers_0_addr + REG_ROC_DDR_CFO_EN)  = 0;

                // pass simulation parameters
                DCS_pass_sim_param(1, dtc_output, dtc_opcode, dtc_packet_type);

                // pass address
                DCS_pass_addr_data(dtc_addr, 0, 0);

                // pass data
                DCS_pass_addr_data(dtc_data, 0, 1);

                // send out simulated packet
                DCS_sim_packet_send();

                // clear simulation parameters
                //DCS_pass_sim_param(0, 0, 0, 0);
                DCS_pass_sim_param(0, dtc_output, dtc_opcode, dtc_packet_type);

                // read back all relevant parameters
                outBuffer[bufcount++] = DCSWRITE;
                bufWrite(outBuffer, &bufcount, 4, 2);
                bufWrite(outBuffer, &bufcount,  dtc_addr, 2);
                bufWrite(outBuffer, &bufcount,  dtc_data, 2);
                outBufSend(g_uart, outBuffer, bufcount);

            }else if (commandID == DCSMARKER){
                uint8_t dtc_marker_type = (uint8_t) buffer[4];
                uint8_t dtc_seq_num = (uint8_t) buffer[5];

                // set Simulation Enable and Marker Simulator as output
                uint8_t dtc_output = 1;

                // after adding CFO simulator, need to disable BEFORE any DCS simulation function!
                *(registers_0_addr + REG_ROC_DDR_CFO_EN)  = 0;

                // pass simulation parameters
                uint32_t dtc_sim_param = DCS_pass_sim_param(1, dtc_output, dtc_seq_num, dtc_marker_type);

                // pass non-zero address to avoid clearing all other registers
                DCS_pass_addr_data(0xFFFF, 0, 0);

                // send out simulated marker
                DCS_sim_packet_send();

                // clear simulation parameters
                //DCS_pass_sim_param(0, 0, 0, 0);
                DCS_pass_sim_param(0, dtc_output, dtc_seq_num, dtc_marker_type);

                // read back all relevant parameters
                outBuffer[bufcount++] = DCSMARKER;
                bufWrite(outBuffer, &bufcount, 2, 2);
                bufWrite(outBuffer, &bufcount, (dtc_sim_param>>4) &0x0F, 1);
                bufWrite(outBuffer, &bufcount, (dtc_sim_param>>8) &0x0F, 1);
                outBufSend(g_uart, outBuffer, bufcount);


            }else if (commandID == DCSHEARTBEAT){
                uint16_t dtc_evttag  = readU16fromBytes(&buffer[4]);
                uint8_t dtc_onspill  = (uint8_t) buffer[6];
                uint8_t dtc_rfmarker = (uint8_t) buffer[7];
                uint8_t dtc_evtmode  = (uint8_t) buffer[8];

                // set Simulation Enable, DTC Simulator as output and
                // Packet Type to Heartbeat
                uint8_t dtc_output = 0;
                uint8_t dtc_packet_type = 1;

                // after adding CFO simulator, need to disable BEFORE any DCS simulation function!
                *(registers_0_addr + REG_ROC_DDR_CFO_EN)  = 0;

                // pass simulation parameters
                DCS_pass_sim_param(1, dtc_output, 0, dtc_packet_type);

                // pass non-zero address to avoid clearing all other registers
                DCS_pass_addr_data(0xFFFF, 0, 0);

                // pass hearbeat packet info
                uint32_t dtc_sim_spill = (dtc_onspill<<31) | (dtc_rfmarker<<24) | (dtc_evtmode<<16) | dtc_evttag;
                *(registers_0_addr + REG_ROC_DTC_SIM_SPILL) = dtc_sim_spill;

                // send out simulated packet
                DCS_sim_packet_send();

                // clear simulation parameters
                //DCS_pass_sim_param(0, 0, 0, 0);
                DCS_pass_sim_param(0, dtc_output, 0, dtc_packet_type);

                // read back all relevant parameters
                outBuffer[bufcount++] = DCSHEARTBEAT;
                bufWrite(outBuffer, &bufcount, 6, 2);
                bufWrite(outBuffer, &bufcount, (dtc_sim_spill>>31)&0x01, 1);
                bufWrite(outBuffer, &bufcount, (dtc_sim_spill>>24)&0x7F, 1);
                bufWrite(outBuffer, &bufcount, (dtc_sim_spill>>16)&0xFF, 1);
                bufWrite(outBuffer, &bufcount, (dtc_sim_spill)  &0xFFFF, 2);
                outBufSend(g_uart, outBuffer, bufcount);


            }else if (commandID == DCSDATAREQ){
                uint16_t dtc_evttag  = readU16fromBytes(&buffer[4]);

                // set Simulation Enable, DTC Simulator as output and
                // Packet Type to Data Request
                uint8_t dtc_output = 0;
                uint8_t dtc_packet_type = 2;

                // after adding CFO simulator, need to disable it BEFORE any DCS simulation function!
                *(registers_0_addr + REG_ROC_DDR_CFO_EN)  = 0;

                // pass simulation parameters
                DCS_pass_sim_param(1, dtc_output, 0, dtc_packet_type);

                // pass non-zero address to avoid clearing all other registers
                DCS_pass_addr_data(0xFFFF, 0, 0);

                // pass event window
                uint32_t dtc_sim_spill = dtc_evttag & 0x0000FFFF;
                *(registers_0_addr + REG_ROC_DTC_SIM_SPILL) = dtc_sim_spill;
                delay_ms(1);


                // send out simulated packet
                DCS_sim_packet_send();


                // clear simulation parameters
                //DCS_pass_sim_param(0, 0, 0, 0);
                DCS_pass_sim_param(0, dtc_output, 0, dtc_packet_type);

                // read back all relevant parameters
                outBuffer[bufcount++] = DCSDATAREQ;
                bufWrite(outBuffer, &bufcount, 2, 2);
                bufWrite(outBuffer, &bufcount, dtc_evttag,  2);
                outBufSend(g_uart, outBuffer, bufcount);


            }else if (commandID == DCSREPLY){
                outBuffer[bufcount++] = DCSREPLY;

                uint32_t dtcsim_read_data = *(registers_0_addr + REG_ROC_DTC_SIM_DATA_READ);

                bufWrite(outBuffer, &bufcount, 4, 2);
                bufWrite(outBuffer, &bufcount, (dtcsim_read_data>>16) & 0xFFFF, 2);
                bufWrite(outBuffer, &bufcount, (dtcsim_read_data)     & 0xFFFF, 2);
                outBufSend(g_uart, outBuffer, bufcount);


            }else if (commandID == DCSBLKREAD){
                uint8_t  blk_type = (uint8_t)  buffer[4];
                uint16_t blk_word  = readU16fromBytes(&buffer[5]);
                uint16_t blk_addr  = readU16fromBytes(&buffer[7]);

                // set Simulation Enable, DTC Simulator as output,
                // Packet Type to DCSRequest and OP_CODE to appropriate Block Read
                uint8_t dtc_output = 0;
                uint8_t dtc_opcode;
                if      (blk_type==0)  dtc_opcode = 2;
                else if (blk_type==1)  dtc_opcode = 4;
                uint8_t dtc_packet_type = 0;

                // after adding CFO simulator, need to disable it BEFORE any DCS simulation function!
                *(registers_0_addr + REG_ROC_DDR_CFO_EN)  = 0;

                // pass simulation parameters
                DCS_pass_sim_param(1, dtc_output, dtc_opcode, dtc_packet_type);

                // pass starting address
                DCS_pass_addr_data(blk_addr, 0, 0);

                // pass block word count
                DCS_pass_addr_data(0, blk_word, 1);

                // send out simulated packet
                DCS_sim_packet_send();

                // clear simulation parameters
                //DCS_pass_sim_param(0, 0, 0, 0);
                DCS_pass_sim_param(0, dtc_output, dtc_opcode, dtc_packet_type);

                // read back all relevant parameters
                outBuffer[bufcount++] = DCSBLKREAD;
                bufWrite(outBuffer, &bufcount, 5, 2);
                bufWrite(outBuffer, &bufcount, blk_type, 1);
                bufWrite(outBuffer, &bufcount, blk_word, 2);
                bufWrite(outBuffer, &bufcount, blk_addr, 2);
                outBufSend(g_uart, outBuffer, bufcount);

            }else if (commandID == DCSBLKWRITE){

                uint8_t  blk_type = (uint8_t)  buffer[4];
                uint16_t blk_word  = readU16fromBytes(&buffer[5]);
                uint16_t blk_addr  = readU16fromBytes(&buffer[7]);
                //uint8_t  blk_word = (uint8_t)  buffer[5];
                //uint8_t  blk_addr = (uint8_t)  buffer[6];

                // set Simulation Enable, DTC Simulator as output,
                // Packet Type to DCSRequest and OP_CODE to appropriate Block Read
                uint8_t dtc_output = 0;
                uint8_t dtc_opcode;
                if      (blk_type==0)  dtc_opcode = 3;
                else if (blk_type==1)  dtc_opcode = 5;
                uint8_t dtc_packet_type = 0;

                // after adding CFO simulator, need to disable it BEFORE any DCS simulation function!
                *(registers_0_addr + REG_ROC_DDR_CFO_EN)  = 0;

                // pass simulation parameters
                DCS_pass_sim_param(1, dtc_output, dtc_opcode, dtc_packet_type);

                // pass starting address
                DCS_pass_addr_data(blk_addr, 0, 0);

                // pass block word count
                DCS_pass_addr_data(0, blk_word, 1);

                // send out simulated packet
                DCS_sim_packet_send();

                // clear simulation parameters
                //DCS_pass_sim_param(0, 0, 0, 0);
                DCS_pass_sim_param(0, dtc_output, dtc_opcode, dtc_packet_type);

                // read back all relevant parameters
                outBuffer[bufcount++] = DCSBLKWRITE;
                //bufWrite(outBuffer, &bufcount, 3, 2);
                //bufWrite(outBuffer, &bufcount, blk_type, 1);
                //bufWrite(outBuffer, &bufcount, blk_word, 1);
                //bufWrite(outBuffer, &bufcount, blk_addr, 1);
                bufWrite(outBuffer, &bufcount, 5, 2);
                bufWrite(outBuffer, &bufcount, blk_type, 1);
                bufWrite(outBuffer, &bufcount, blk_word, 2);
                bufWrite(outBuffer, &bufcount, blk_addr, 2);
                outBufSend(g_uart, outBuffer, bufcount);

            }else if (commandID == DCSMODREAD){
                uint8_t  dtc_module = (uint8_t)  buffer[4];
                uint16_t dtc_addr   = readU16fromBytes(&buffer[5]);

                // set Simulation Enable, DTC Simulator as output,
                // Packet Type to DCSRequest and OP_CODE to Module Read
                uint8_t dtc_output = 0;
                uint8_t dtc_opcode = 6;
                uint8_t dtc_packet_type = 0;

                // after adding CFO simulator, need to disable it BEFORE any DCS simulation function!
                *(registers_0_addr + REG_ROC_DDR_CFO_EN)  = 0;

                // pass simulation parameters
                DCS_pass_sim_param(1, dtc_output, dtc_opcode, dtc_packet_type);

                // pass address
                uint32_t dtc_sim_address = DCS_pass_addr_data(dtc_addr, (uint16_t)dtc_module, 0);

                // send out simulated packet
                DCS_sim_packet_send();

                delay_ms(10); // wait a bit longer to make sure DCS reply packets makes it back
                uint32_t dtcsim_read_data = *(registers_0_addr + REG_ROC_DTC_SIM_DATA_READ);

                // clear simulation parameters
                //DCS_pass_sim_param(0, 0, 0, 0);
                DCS_pass_sim_param(0, dtc_output, dtc_opcode, dtc_packet_type);

                // read back all relevant parameters
                outBuffer[bufcount++] = DCSMODREAD;
                bufWrite(outBuffer, &bufcount, 5, 2);
                bufWrite(outBuffer, &bufcount, (dtc_sim_address>>16)&0xFF,   1);
                bufWrite(outBuffer, &bufcount, (dtc_sim_address)    &0xFFFF, 2);
                bufWrite(outBuffer, &bufcount, (dtcsim_read_data)   & 0xFFFF,2);
                outBufSend(g_uart, outBuffer, bufcount);


            }else if (commandID == DCSMODWRITE){
                uint8_t  dtc_module = (uint8_t)  buffer[4];
                uint16_t dtc_addr   = readU16fromBytes(&buffer[5]);
                uint16_t dtc_data  = readU16fromBytes(&buffer[7]);


                // set Simulation Enable, DTC Simulator as output,
                // Packet Type to DCSRequest and OP_CODE to Module write
                uint8_t dtc_output = 0;
                uint8_t dtc_opcode = 7;
                uint8_t dtc_packet_type = 0;

                // after adding CFO simulator, need to disable it BEFORE any DCS simulation function!
                *(registers_0_addr + REG_ROC_DDR_CFO_EN)  = 0;

                // pass simulation parameters
                DCS_pass_sim_param(1, dtc_output, dtc_opcode, dtc_packet_type);

                // pass address
                uint32_t dtc_sim_address = DCS_pass_addr_data(dtc_addr, (uint16_t)dtc_module, 0);

                // pass data
                DCS_pass_addr_data(dtc_data, 0, 1);

                // send out simulated packet
                DCS_sim_packet_send();

                // clear simulation parameters
                //DCS_pass_sim_param(0, 0, 0, 0);
                DCS_pass_sim_param(0, dtc_output, dtc_opcode, dtc_packet_type);

                // read back all relevant parameters
                outBuffer[bufcount++] = DCSMODWRITE;
                bufWrite(outBuffer, &bufcount, 5, 2);
                bufWrite(outBuffer, &bufcount, (dtc_sim_address>>16)&0xFF,   1);
                bufWrite(outBuffer, &bufcount, (dtc_sim_address)    &0xFFFF, 2);
                bufWrite(outBuffer, &bufcount,  dtc_data,                	 2);
                outBufSend(g_uart, outBuffer, bufcount);

            }else if (commandID == DCSRAMWRITE){
                uint8_t blk_size   = (uint8_t) buffer[4];
                uint8_t blk_offset = (uint8_t) buffer[5];

                uint8_t blk_address = blk_offset;
                uint16_t blk_data;
                // pass 16-bit word to RAM_DATA and enable RAM_WE for increasing RAM_ADDR starting from offset
                for (uint8_t i=0; i<blk_size; i++) {

                    blk_data  = readU16fromBytes(&buffer[6+(i*2)]);
                    *(registers_0_addr + REG_ROC_DTC_SIM_BLK_DATA) = blk_data;

                    *(registers_0_addr + REG_ROC_DTC_SIM_BLK_ADDR) = blk_address;
                    if (i<(blk_size-1)) blk_address = blk_address + 1;

                    delay_ms(1);
                    *(registers_0_addr + REG_ROC_DTC_SIM_BLK_EN) = 1;
                    delay_ms(1);
                }

                outBuffer[bufcount++] = DCSRAMWRITE;
                bufWrite(outBuffer, &bufcount, 4, 2);
                bufWrite(outBuffer, &bufcount, blk_size,    1);
                bufWrite(outBuffer, &bufcount, blk_address, 1);
                bufWrite(outBuffer, &bufcount, blk_data,    2);
                outBufSend(g_uart, outBuffer, bufcount);

            }else if (commandID == FORCEDDRRD){
                uint8_t forcerd   = (uint8_t) buffer[4];
                *(registers_0_addr + REG_ROC_DDR_FORCE_RD) = forcerd; // enable PRBS data to Core_PCS

                outBuffer[bufcount++] = FORCEDDRRD;
                bufWrite(outBuffer, &bufcount, 0, 2);
                outBufSend(g_uart, outBuffer, bufcount);

            }else if (commandID == PRBSERRORDUMP){
                uint16_t error_cnt = *(registers_0_addr + REG_ROC_PRBS_CDCWRCNT);
                // read content of CDF FIFO and print number WRCNT before and after
                *(registers_0_addr + REG_ROC_PRBS_CDCRE) = 1;
                delayUs(100);
                volatile uint32_t dataout = *(registers_0_addr + REG_ROC_PRBS_CDCOUT);

                outBuffer[bufcount++] = PRBSERRORDUMP;
                bufWrite(outBuffer, &bufcount, 9, 2);
                bufWrite(outBuffer, &bufcount, error_cnt, 2);
                bufWrite(outBuffer, &bufcount, (dataout>>16) & 0xFFFF, 2);
                bufWrite(outBuffer, &bufcount, (dataout) & 0xFFFF, 2);
                bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_PRBS_CDCEMPTY), 1);
                bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_PRBS_CDCWRCNT), 2);
                outBufSend(g_uart, outBuffer, bufcount);

            }else if (commandID == VARSETUP){
                uint8_t var_pattern_en = (uint8_t) buffer[4];
                uint8_t use_lane = (uint8_t) buffer[5];
                uint8_t use_uart = (uint8_t) buffer[6];

                // enable variable pattern to DDR
                *(registers_0_addr + REG_ROC_DDR_PATTERN_EN) = var_pattern_en;

                // set which lanes are sending data
                *(registers_0_addr + REG_ROC_USE_LANE) = use_lane;

                // set data to serial FIFO
                *(registers_0_addr + REG_ROC_USE_UART) = use_uart;

                outBuffer[bufcount++] = VARSETUP;
                bufWrite(outBuffer, &bufcount, 3, 2);
                bufWrite(outBuffer, &bufcount, var_pattern_en, 1);
                bufWrite(outBuffer, &bufcount, use_lane, 1);
                bufWrite(outBuffer, &bufcount, use_uart, 1);
                outBufSend(g_uart, outBuffer, bufcount);

            }else if (commandID == VARERRORBACK){
                // report which error was found: bit[0]=1 => event error, bit[1]=1 => header1 error
                //                              bit[2]=1 => header2 error, bit[3]=1 => data error
                outBuffer[bufcount++] = VARERRORBACK;
                bufWrite(outBuffer, &bufcount, 1, 2);
                bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_ERROR_READ), 1);
                outBufSend(g_uart, outBuffer, bufcount);

            }else if (commandID == VARERRORSET){
                // set which error to be read
                uint8_t var_req_error = (uint8_t) buffer[4];
                *(registers_0_addr + REG_ROC_DDR_ERROR_REQ) = var_req_error;

                outBuffer[bufcount++] = VARERRORSET;
                bufWrite(outBuffer, &bufcount, 1, 2);
                bufWrite(outBuffer, &bufcount, var_req_error, 1);
                outBufSend(g_uart, outBuffer, bufcount);

            }else if (commandID == VARERRORREAD){
                // read first instance of observed and expected data for requested error
                outBuffer[bufcount++] = VARERRORREAD;
                bufWrite(outBuffer, &bufcount, 16, 2);
                bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_ERROR_SEENM), 4);
                bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_ERROR_SEENL), 4);
                bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_ERROR_EXPCM), 4);
                bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_ERROR_EXPCL), 4);
                outBufSend(g_uart, outBuffer, bufcount);

            }else if (commandID == VARSIZEREAD){
                outBuffer[bufcount++] = VARSIZEREAD;
                bufWrite(outBuffer, &bufcount, 8, 2);
                bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_SIZE_WR), 4);
                bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_SIZE_RD), 4);
                outBufSend(g_uart, outBuffer, bufcount);

            }else if (commandID == VARCNTREAD){
                outBuffer[bufcount++] = VARCNTREAD;
                bufWrite(outBuffer, &bufcount, 32, 2);
                bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_NULLHB_CNT), 4);
                bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_HB_CNT), 4);
                bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_ONHOLD_CNT), 4);
                bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_PREF_CNT), 4);
                bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_DREQ_CNT), 4);
                bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_DREQRD_CNT), 4);
                bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_DREQSENT), 4);
                bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_DREQNULL), 4);
                outBufSend(g_uart, outBuffer, bufcount);

            }else if (commandID == VARTAGREAD){
                outBuffer[bufcount++] = VARTAGREAD;
                bufWrite(outBuffer, &bufcount, 24, 2);
                bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_SPILL_TAG), 4);
                bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_HB_TAG), 4);
                bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_PRE_TAG), 4);
                bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_FETCH_TAG), 4);
                bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_DREQ_TAG), 4);
                bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_DDR_OFFSET_TAG), 4);
                outBufSend(g_uart, outBuffer, bufcount);

            }else if (commandID == READALIGN){
                outBuffer[bufcount++] = READALIGN;
                bufWrite(outBuffer, &bufcount, 3, 2);
                bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_READ_ALIGNED), 1);
                bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_READ_ALIGNMENT), 2);
                outBufSend(g_uart, outBuffer, bufcount);

#endif

#ifdef PROGRAMMING
            } else if (commandID == PROGRAMDIGIS) {

                uint8_t actionCodes[8] = {
                    DP_DEVICE_INFO_ACTION_CODE,
                    DP_READ_IDCODE_ACTION_CODE,
                    DP_ERASE_ACTION_CODE,
                    DP_PROGRAM_ACTION_CODE,
                    DP_VERIFY_ACTION_CODE,
                    DP_ENC_DATA_AUTHENTICATION_ACTION_CODE,
                    DP_VERIFY_DIGEST_ACTION_CODE };

                uint8_t indata = (uint8_t) buffer[4];
                _Bool whichdigi = indata & 0x80;
                uint8_t action = indata & 0xF;
                Action_code = actionCodes[action];
                device_family = G5M_DEVICE_FAMILY;
                UseUART = 1;
                outBuffer[bufcount++] = PROGRAMDIGIS;
                bufWrite(outBuffer, &bufcount, 0, 2);
                g_pro_spi = (whichdigi == 0 ? g_cal_pro_spi : g_hv_pro_spi);
                outBufSend(g_uart, outBuffer, bufcount);
                dp_top();
#endif

#ifdef IAP
            } else if (commandID == IAPROC) {

                clear_iap_data_buffer();
                uint32_t fd_buffer[16];
                uint16_t num_image = 0;

                uint8_t indata = (uint8_t) buffer[4];
                uint8_t action = indata & 0xF;
                uint32_t rindex =  readU32fromBytes(&buffer[5]); //this can have multiple meanings, look below in execute_iap
                uint32_t length = readU32fromBytes(&buffer[9]);


                if (action==9){
                    num_image = (uint16_t) rindex;
                    for (uint16_t i = 0; i < num_image; i++){
                        fd_buffer[i] = readU32fromBytes(&buffer[13+4*i]);
                    }
                }
                outBuffer[bufcount++] = IAPROC;
                bufWrite(outBuffer, &bufcount, 0, 2);
                outBufSend(g_uart, outBuffer, bufcount);

                switch (action) {
                case 1:
                    execute_bitstream_authenticate(rindex);
                    break;
                case 2:
                    execute_iap_image_authenticate(rindex);
                    break;
                case 3:
                    UART_polled_tx_string(&g_uart,
                    (const uint8_t*) "Erase the PolarFire device using the FlashPro ERASE action.\n\rNext Power cycle the board to initiate AutoProgramming on Blank device.\r\n");

                    break;
                case 4:
                case 5:
                case 6:
                    execute_iap(action, rindex);
                    break;
                case 7:
                    list_flash_dir(rindex, length);
                    break;
                case 8:
                    load_spi_flash_at_address(rindex); //this loads a single image at address index
                    break;


                case 9:


                    write_flash_directory(rindex, fd_buffer);

                    break;
                default:
                    //                        display_user_options();
                    break;
                }

#endif

#ifdef	FIXEDSIZETEST


            }else if (commandID == READERROR){
                uint8_t  count_addr = (uint8_t) buffer[4];

                // pass error addree, read error counter
                *(registers_0_addr + REG_ERROR_ADDRESS)  = count_addr;
                delay_ms(1);

                outBuffer[bufcount++] = READERROR;
                bufWrite(outBuffer, &bufcount, 3, 2);
                bufWrite(outBuffer, &bufcount, count_addr, 1);
                bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ERROR_COUNTER), 2);
                outBufSend(g_uart, outBuffer, bufcount);


            }else if (commandID == READALIGN){
                outBuffer[bufcount++] = READALIGN;
                bufWrite(outBuffer, &bufcount, 3, 2);
                bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_READ_ALIGNED), 1);
                bufWrite(outBuffer, &bufcount, *(registers_0_addr + REG_ROC_READ_ALIGNMENT), 2);
                outBufSend(g_uart, outBuffer, bufcount);
#endif

            } else if (commandID == SETDIGIRW) {

                // set if fiber (0) or serial (1) drives signals to DIGIs
                uint8_t digirw_sel = (uint8_t) buffer[4];
                *(registers_0_addr + REG_DIGIRW_SEL) = digirw_sel;

                outBuffer[bufcount++] = SETDIGIRW;
                bufWrite(outBuffer, &bufcount, 1, 2);
                bufWrite(outBuffer, &bufcount, digirw_sel, 1);
                outBufSend(g_uart, outBuffer, bufcount);

                //***********************************begin of control_digi commands*******************************************************************************

            } else if (commandID == ADCRWCMDID) {
                // adc read/write
                uint8_t adcnum  = (uint8_t) buffer[4];
                uint8_t adcrw   = (uint8_t) buffer[5];
                uint16_t address = readU16fromBytes(&buffer[6]);
                uint16_t data = readU16fromBytes(&buffer[8]);

                outBuffer[bufcount++] = ADCRWCMDID;
                bufWrite(outBuffer, &bufcount, 6, 2);

                if (adcrw == 1) {
                    uint8_t result = adc_read(address, adcnum);
                    //                      sprintf(outBuffer,"Read adc %d address %02x: %02x\n",adcnum,address,result);
                    //                      UART_polled_tx_string( &g_uart, outBuffer );

                    outBuffer[bufcount++] = adcrw;
                    outBuffer[bufcount++] = adcnum;
                    bufWrite(outBuffer, &bufcount, address, 2);
                    outBuffer[bufcount++] = result;
                    outBuffer[bufcount++] = 0;
                    outBufSend(g_uart, outBuffer, bufcount);
                } else {
                    adc_write(address, (uint8_t) data, (0x1 << adcnum));
                    //                      sprintf(outBuffer,"Wrote adc %d address %02x: %02x\n",adc_num,address,data);
                    //                      UART_polled_tx_string( &g_uart, outBuffer );

                    outBuffer[bufcount++] = adcrw;
                    outBuffer[bufcount++] = adcnum;
                    bufWrite(outBuffer, &bufcount, address, 2);
                    bufWrite(outBuffer, &bufcount, data, 2);
                    outBufSend(g_uart, outBuffer, bufcount);
                }

                //				}else if (commandID == BITSLIPCMDID){
                //
                ////					// bitslip
                ////					uint16_t num_bits = readU16fromBytes(&buffer[4]);
                ////					channel_mask[0] = readU32fromBytes(&buffer[6]);
                ////					channel_mask[1] = readU32fromBytes(&buffer[10]);
                ////					channel_mask[2] = readU32fromBytes(&buffer[14]);
                ////					get_mapped_channels();
                ////
                ////
                ////	      //for (int i=0;i<num_bits;i++){
                    ////					 *(registers_0_addr + 0x30) = ((mapped_channel_mask1 & 0xFF)>>0);
                    ////					 *(registers_0_addr + 0x31) = ((mapped_channel_mask1 & 0xFF00)>>8);
                    ////					 *(registers_0_addr + 0x32) = ((mapped_channel_mask1 & 0xFF0000)>>16);
                    ////					 *(registers_0_addr + 0x33) = ((mapped_channel_mask1 & 0xFF000000)>>24);
                    ////					 *(registers_0_addr + 0x34) = ((mapped_channel_mask2 & 0xFF)>>0);
                    ////					 *(registers_0_addr + 0x35) = ((mapped_channel_mask2 & 0xFF00)>>8);
                    ////					 *(registers_0_addr + 0x30) = 0x0;
                    ////					 *(registers_0_addr + 0x31) = 0x0;
                    ////					 *(registers_0_addr + 0x32) = 0x0;
                    ////					 *(registers_0_addr + 0x33) = 0x0;
                    ////					 *(registers_0_addr + 0x34) = 0x0;
                    ////					 *(registers_0_addr + 0x35) = 0x0;
                    ////	      delayUs(100);
                    ////	      //}
                ////
                ////	      sprintf(outBuffer,"Activated bitslip %d times for channels %08x %08x %08x\n",num_bits,channel_mask1,channel_mask2,channel_mask3);
                ////	      UART_polled_tx_string( &g_uart, outBuffer );
                //
                //					volatile uint32_t *empty_p = (registers_0_addr + REG_ROC_FIFO_EMPTY);
                //					volatile uint32_t *full_p = (registers_0_addr + REG_ROC_FIFO_FULL);
                //					volatile uint32_t *data_p = (registers_0_addr + REG_ROC_FIFO_DATA);
                //
                //					uint32_t empty = *(empty_p);
                //					uint32_t full = *(full_p);
                //					uint32_t data1 = *(data_p);
                //
                //					*(registers_0_addr + REG_ROC_FIFO_RE) = 1;
                //					uint32_t data2 = *(data_p);
                //
                //					//					sprintf(outBuffer,"Empty: %d, Full: %d, data1: %04x, data2: %04x\n",empty,full,data1,data2);
                //					//					UART_polled_tx_string( &g_uart, outBuffer );
                //					outBuffer[bufcount++] = BITSLIPCMDID;
                //					bufWrite(outBuffer, &bufcount, 32, 2);
                //					bufWrite(outBuffer, &bufcount, empty, 4);
                //					bufWrite(outBuffer, &bufcount, full, 4);
                //					bufWrite(outBuffer, &bufcount, data1, 4);
                //					bufWrite(outBuffer, &bufcount, data2, 4);
                //
                //					outBufSend(g_uart, outBuffer, bufcount);

#ifdef DIGITEST

            } else if (commandID == AUTOBITSLIPCMDID) {
                //reset the ADCs first, at this point, clock better be stable
                //digiRW(1,4+i,0x08,3)
                for (int i = 0; i < 12; i++) {
                    uint16_t adc_mask = (0x1 << i);
                    adc_write(0x08, 3, adc_mask);
                }

                for (int i = 0; i < 12; i++) {
                    uint16_t adc_mask = (0x1 << i);
                    adc_write(0x08, 0, adc_mask);
                }

                adc_write(ADC_ADDR_SRCTRL, 0xC3, 0xFFF); //set to LSB first

                autobitslip();

            } else if (commandID == READRATESCMDID) {
                uint16_t num_lookback = readU16fromBytes(&buffer[4]);
                uint16_t num_samples = readU16fromBytes(&buffer[6]);
                channel_mask[0] = readU32fromBytes(&buffer[8]);
                channel_mask[1] = readU32fromBytes(&buffer[12]);
                channel_mask[2] = readU32fromBytes(&buffer[16]);

                outBuffer[bufcount++] = READRATESCMDID;
                bufcount_place_holder = bufcount;
                bufWrite(outBuffer, &bufcount, 0, 2);

                // old GET_RATES functions used for serial
                // get_rates(num_lookback,num_samples,255,NULL);

                // new GET_RATES function with extra outputs to read rates via fiber
                // MUST initialize GET_RATES outputs!
                uint32_t total_time_counts[2] = {0};
                uint32_t total_hv[96] = {0};
                uint32_t total_cal[96] = {0};
                uint32_t total_coinc[96] = {0};
                uint32_t timecounts;

                get_rates(num_lookback,num_samples,255,&timecounts, total_hv, total_cal, total_coinc, total_time_counts);

                bufWrite(outBuffer, &bufcount_place_holder, (bufcount - 3),
                2);
                outBufSend(g_uart, outBuffer, bufcount);

            } else if (commandID == READDATACMDID) {
                *(registers_0_addr + 0xEE) = 0x1;
                delayUs(1);
                *(registers_0_addr + 0xEE) = 0x0;

                uint16_t adc_mode = (uint16_t) ((uint8_t) buffer[4]);
                uint16_t tdc_mode = (uint16_t) ((uint8_t) buffer[5]);
                uint16_t num_lookback = readU16fromBytes(&buffer[6]);
                uint16_t num_samples = readU16fromBytes(&buffer[8]);
                uint32_t num_triggers = readU32fromBytes(&buffer[10]);
                channel_mask[0] = readU32fromBytes(&buffer[14]);
                channel_mask[1] = readU32fromBytes(&buffer[18]);
                channel_mask[2] = readU32fromBytes(&buffer[22]);
                uint8_t clock = (uint8_t) buffer[26]; // ???? hard-coded in python
                uint8_t enable_pulser = (uint8_t) buffer[27];
                uint16_t max_total_delay = readU16fromBytes(&buffer[28]);
                //uint8_t mode = buffer[30];
                uint8_t mode = 0;
                uint8_t marker_clock = buffer[30];

                if (marker_clock & 0x1)
                *(registers_0_addr + REG_ROC_ENABLE_FIBER_CLOCK) = 1;
                else
                *(registers_0_addr + REG_ROC_ENABLE_FIBER_CLOCK) = 0;

                if (marker_clock & 0x2)
                *(registers_0_addr + REG_ROC_ENABLE_FIBER_MARKER) = 1;
                else
                *(registers_0_addr + REG_ROC_ENABLE_FIBER_MARKER) = 0;

                digi_write(DG_ADDR_ENABLE_PULSER, enable_pulser, 0);
                if ((mode & 0x1) == 0x0) {
                    get_mapped_channels();
                    uint32_t used_adcs = 0x0;
                    for (int i = 0; i < 12; i++) {
                        uint32_t test_mask = (0xFF << (8 * (i % 4)));
                        if (mapped_channel_mask[i / 4] & test_mask)
                        used_adcs |= (0x1 << i);
                    }
                    //used_adcs = 0x800;
                    for (uint8_t i = 0; i < 12; i++) {
                        if ((0x1 << i) & ENABLED_ADCS) {
                            if (clock < 99) {
                                //if ((0x1<<i) & used_adcs)
                                adc_write(ADC_ADDR_PHASE, clock,
                                (0x1 << i));
                                adc_write(ADC_ADDR_TESTIO, adc_mode,
                                (0x1 << i));
                            } else {
                                adc_write(ADC_ADDR_PHASE, adc_phases[i],
                                (0x1 << i));
                                adc_write(ADC_ADDR_TESTIO, adc_mode,
                                (0x1 << i));
                            }
                            //uint8_t readbackphase = adc_read(ADC_ADDR_PHASE,i);
                            //uint8_t readbackphase2 = adc_read(ADC_ADDR_PHASE,i);
                        }

                    }
                    //adc_write(ADC_ADDR_TESTIO,2,(0x1<<10));
                    //adc_write(ADC_ADDR_TESTIO,9,(0x1<<11));
                    //uint8_t phase[12];
                    //phase[0] = adc_read(ADC_ADDR_PHASE,0);
                    //phase[1] = adc_read(ADC_ADDR_PHASE,1);
                    //phase[2] = adc_read(ADC_ADDR_PHASE,2);
                    //phase[3] = adc_read(ADC_ADDR_PHASE,3);
                    //phase[4] = adc_read(ADC_ADDR_PHASE,4);
                    //phase[5] = adc_read(ADC_ADDR_PHASE,5);
                    //phase[6] = adc_read(ADC_ADDR_PHASE,6);
                    //phase[7] = adc_read(ADC_ADDR_PHASE,7);
                    //phase[8] = adc_read(ADC_ADDR_PHASE,8);
                    //phase[9] = adc_read(ADC_ADDR_PHASE,9);
                    //phase[10] = adc_read(ADC_ADDR_PHASE,10);
                    //phase[11] = adc_read(ADC_ADDR_PHASE,11);

                    hvcal = 1;
                    get_mapped_channels();

                    // DISABLE CALIBRATION BEFORE ANY CHANGES TO SETTINGS
                    digi_write(0x0F, 0, 0); // disable calibration

                    digi_write(DG_ADDR_SAMPLE, num_samples, 0);
                    digi_write(DG_ADDR_LOOKBACK, num_lookback, 0);
                    digi_write(DG_ADDR_MASK1,
                    (uint16_t) (mapped_channel_mask[0] & 0xFFFF),
                    1);
                    digi_write(DG_ADDR_MASK2,
                    (uint16_t) ((mapped_channel_mask[0] & 0xFFFF0000)
                    >> 16), 1);
                    digi_write(DG_ADDR_MASK3,
                    (uint16_t) (mapped_channel_mask[1] & 0xFFFF),
                    1);
                    digi_write(DG_ADDR_MASK1,
                    (uint16_t) ((mapped_channel_mask[1] & 0xFFFF0000)
                    >> 16), 2);
                    digi_write(DG_ADDR_MASK2,
                    (uint16_t) (mapped_channel_mask[2] & 0xFFFF),
                    2);
                    digi_write(DG_ADDR_MASK3,
                    (uint16_t) ((mapped_channel_mask[2] & 0xFFFF0000)
                    >> 16), 2);

                    if (tdc_mode < 4)
                    digi_write(DG_ADDR_TRIGGER_MODE, tdc_mode, 0);
                    digi_write(DG_ADDR_ENABLE_PULSER, enable_pulser, 0);

                    *(registers_0_addr + REG_ROC_EWW_PULSER) = 0;
                    //*(registers_0_addr + REG_ROC_EWM_T) = max_total_delay;
                    //*(registers_0_addr + REG_ROC_EWM_T) = 0x0FFF;

                    //					max_total_delay = 1;

                    *(registers_0_addr + REG_ROC_FIFO_HOWMANY) =
                    num_samples;

                    if ((mapped_channel_mask[2] != 0)
                    || ((mapped_channel_mask[1] >> 16) != 0))
                    hvcal = 2;

                    num_samples = digi_read(DG_ADDR_SAMPLE, hvcal);
                    enable_pulser = digi_read(DG_ADDR_ENABLE_PULSER, hvcal);
                }

                char tdc_string[8];
                if (enable_pulser == 0) {
                    //	strncpy(tdc_string, "REAL  \0", 7);
                    tdc_string[0] = 'R';
                    tdc_string[1] = 'E';
                    tdc_string[2] = 'A';
                    tdc_string[3] = 'L';
                    tdc_string[4] = ' ';
                    tdc_string[5] = ' ';
                    tdc_string[6] = '\0';
                } else {
                    //	strncpy(tdc_string, "PULSER\0", 7);
                    tdc_string[0] = 'P';
                    tdc_string[1] = 'U';
                    tdc_string[2] = 'L';
                    tdc_string[3] = 'S';
                    tdc_string[4] = 'E';
                    tdc_string[5] = 'R';
                    tdc_string[6] = '\0';
                }
                //sprintf(outBuffer,"Setup complete:\nSamples: %d\nLookback: %d\nChannel Mask: %08x\nADC Mode: %d\nTDC Mode: %d\nTrigger on: %s\nClock Mode: %d\nTriggers: %d\n",num_samples,num_lookback,channel_mask1,adc_mode,tdc_mode,tdc_string,clock,num_triggers);
                //UART_polled_tx_string( &g_uart, outBuffer );
                //sprintf(outBuffer,"CM: %08x %08x %08x, ep: %d\n",digi_read(0xb),digi_read(0xe),digi_read(0xd),digi_read(0xc));
                //UART_polled_tx_string( &g_uart, outBuffer );

                outBuffer[bufcount++] = READDATACMDID;
                //outBuffer[bufcount++] = 33;
                bufWrite(outBuffer, &bufcount, 35, 2);
                outBuffer[bufcount++] = enable_pulser;
                bufWrite(outBuffer, &bufcount, num_samples, 2);
                bufWrite(outBuffer, &bufcount, num_lookback, 2);
                bufWrite(outBuffer, &bufcount, channel_mask[0], 4);
                bufWrite(outBuffer, &bufcount, adc_mode, 2);
                bufWrite(outBuffer, &bufcount, tdc_mode, 2);
                for (uint8_t i = 0; i < 8; i++)
                outBuffer[bufcount++] = (uint8_t) tdc_string[i];
                outBuffer[bufcount++] = clock;
                bufWrite(outBuffer, &bufcount, num_triggers, 4);
                bufWrite(outBuffer, &bufcount,
                digi_read(DG_ADDR_MASK1, hvcal), 2);
                bufWrite(outBuffer, &bufcount,
                digi_read(DG_ADDR_MASK2, hvcal), 2);
                bufWrite(outBuffer, &bufcount,
                digi_read(DG_ADDR_MASK3, hvcal), 2);
                bufWrite(outBuffer, &bufcount,
                digi_read(DG_ADDR_ENABLE_PULSER, hvcal), 2);

                outBuffer[bufcount++] = mode;
                outBufSend(g_uart, outBuffer, bufcount);

                delayUs(10000);

                if ((mode & 0x1) == 0x0) {
                    // reset fifo
                    //						*(registers_0_addr + REG_ROC_USE_LANE) = 0xF;
                    resetFIFO();
                    resetFIFO();
                    delayUs(10000);
                    *(registers_0_addr + REG_ROC_EWW_PULSER) = 1;

                    digi_write(0x0F, enable_pulser, 0); // enable calibration IF running internal pulser

                    //readout_obloc = 6;
                    readout_obloc = 0;
                    //sprintf(dataBuffer,"start\n");
                    readout_maxDelay = max_total_delay * 50;
                    readout_mode = mode;
                    readout_wordsPerTrigger = 8; //NUMTDCWORDS + 4*num_samples;
                    readout_numTriggers = num_triggers;
                    readout_totalTriggers = 0;

                    readout_noUARTflag = 0;
                }
                readout_numTriggers = num_triggers;

                // During this mode, readout is disabled while triggers are enabled
                // readout occurs
                if ((mode & 0x2) != 0x0)
                readout_noUARTflag = 1;

                if ((mode & 0x1) == 0x0) {
                    int delay_count = 0;
                    int trigger_count = 0;

                    readout_requestedTriggers = num_triggers;

                    if (num_triggers == 0) {

                        readout_obloc = 0;
                        bufWrite(dataBuffer, &readout_obloc, ENDOFDATA, 2);
                        UART_send(&g_uart, dataBuffer, 2);
                        //sprintf(&dataBuffer[readout_obloc],"\nend\n");
                        //UART_polled_tx_string( &g_uart, dataBuffer );
                        bufcount = 0;
                        outBuffer[bufcount++] = READDATACMDID;
                        bufWrite(outBuffer, &bufcount, 5, 2);
                        outBuffer[bufcount++] =
                        (uint8_t) (readout_totalTriggers
                        == readout_requestedTriggers);
                        //sprintf(outBuffer,"SUCCESS! Delayed %d times\n",delay_count);
                        bufWrite(outBuffer, &bufcount,
                        (uint32_t) readout_totalDelays, 4);

                        UART_send(&g_uart, outBuffer, bufcount);
                        readout_requestedTriggers = 0;
                        readout_totalTriggers = 0;
                    }

                    /*
                    read_data(&delay_count,&trigger_count);

                    //sprintf(&dataBuffer[readout_obloc],"\nend\n");
                    //UART_polled_tx_string( &g_uart, dataBuffer );
                    bufcount = 0;
                    outBuffer[bufcount++] = READDATACMDID;
                    bufWrite(outBuffer, &bufcount, 5, 2);
                    outBuffer[bufcount++] = (uint8_t)(trigger_count == num_triggers);

                    if (trigger_count == num_triggers){
                        //sprintf(outBuffer,"SUCCESS! Delayed %d times\n",delay_count);
                        bufWrite(outBuffer, &bufcount, (uint32_t)delay_count, 4);
                    }else{
                        //sprintf(outBuffer,"FAILED! Read %d triggers\n",trigger_count);
                        bufWrite(outBuffer, &bufcount, (uint32_t)trigger_count, 4);
                    }

                    UART_send(&g_uart, outBuffer ,bufcount );
                    */

                    //UART_polled_tx_string( &g_uart, outBuffer );
                    //get_rates(0,10);
                } else {

                    readout_obloc = 0;

                    int delay_count = 0;
                    int trigger_count = 0;

                    read_data(&delay_count, &trigger_count);

                    //sprintf(&dataBuffer[readout_obloc],"\nend\n");
                    //UART_polled_tx_string( &g_uart, dataBuffer );
                    bufcount = 0;
                    outBuffer[bufcount++] = READDATACMDID;
                    bufWrite(outBuffer, &bufcount, 5, 2);
                    outBuffer[bufcount++] = (uint8_t) (trigger_count
                    == num_triggers);

                    if (trigger_count == num_triggers) {
                        //sprintf(outBuffer,"SUCCESS! Delayed %d times\n",delay_count);
                        bufWrite(outBuffer, &bufcount,
                        (uint32_t) delay_count, 4);
                    } else {
                        //sprintf(outBuffer,"FAILED! Read %d triggers\n",trigger_count);
                        bufWrite(outBuffer, &bufcount,
                        (uint32_t) trigger_count, 4);
                    }

                    UART_send(&g_uart, outBuffer, bufcount);

                    //readout_mode = 1;
                    //sprintf(outBuffer,"Run started\n");
                    //UART_polled_tx_string( &g_uart, outBuffer );
                    //outBuffer[0] = RUN_STARTED;
                    //UART_send(&g_uart, outBuffer ,1);

                }

                //				}else if (commandID == STOPRUNCMDID){
                //
                //					readout_mode = 0;
                //					// first send end data flag to break out of loop on python
                //					readout_obloc = 0;
                //					bufWrite(dataBuffer, &readout_obloc, ENDOFDATA, 2);
                //					UART_send(&g_uart, dataBuffer ,2);
                //
                //					// now send READDATACMDID response to finish there
                //					bufcount = 0;
                //					outBuffer[bufcount++] = READDATACMDID;
                //					bufWrite(outBuffer, &bufcount, 5, 2);
                //					outBuffer[bufcount++] = 0; // as a hack for now we have it fail so it tells us total number of triggers
                //					bufWrite(outBuffer, &bufcount, (uint32_t)readout_totalTriggers, 4);
                //					UART_send(&g_uart, outBuffer ,bufcount );
                //
                //					/*
                //					outBuffer[bufcount++] = STOPRUNCMDID;
                //					bufWrite(outBuffer, &bufcount, 3, 2);
                //					outBuffer[bufcount++] = readout_enabled;
                //
                //					if (readout_enabled == 0){
                    //						//sprintf(outBuffer,"Error: no run to stop\n");
                    //						//UART_polled_tx_string( &g_uart, outBuffer );
                    //						bufWrite(outBuffer, &bufcount, 0, 2);
                    //					}else{
                    //						readout_enabled = 0;
                    //						//sprintf(&dataBuffer[readout_obloc],"\nend\n");
                    //						//UART_polled_tx_string( &g_uart, dataBuffer );
                    //						//sprintf(outBuffer,"Run ended. Read %d triggers\n",readout_totalTriggers);
                    //						//UART_polled_tx_string( &g_uart, outBuffer );
                    //						bufWrite(outBuffer, &bufcount, readout_totalTriggers, 2);
                    //					}
                //					outBufSend(g_uart, outBuffer, bufcount);
                //					*/

                //				}else if (commandID == ADCINITINFOCMDID){
                //
                //					outBuffer[bufcount++] = ADCINITINFOCMDID;
                //					bufWrite(outBuffer, &bufcount, 30, 2);
                //					for (uint8_t i=0; i<30; i++)
                //						outBuffer[bufcount++] = init_buff[i];
                //					outBufSend(g_uart, outBuffer, bufcount);

                //				}else if (commandID == PACKAGETESTCMDID){
                //					outBuffer[bufcount++] = PACKAGETESTCMDID;
                //					outBuffer[bufcount++] = 0xCA;
                //					outBuffer[bufcount++] = 1;
                //					for (uint16_t i=0; i<458; i++)
                //						outBuffer[bufcount++] = i%256;
                //					outBufSend(g_uart, outBuffer, bufcount);

                //				}else if (commandID == FINDTHRESHOLDSCMDID){
                //					uint16_t num_lookback = readU16fromBytes(&buffer[4]);
                //					uint16_t num_samples = readU16fromBytes(&buffer[6]);
                //					channel_mask[0] = readU32fromBytes(&buffer[8]);
                //					channel_mask[1] = readU32fromBytes(&buffer[12]);
                //					channel_mask[2] = readU32fromBytes(&buffer[16]);
                //					uint16_t target_rate = readU16fromBytes(&buffer[20]);
                //					uint8_t verbose = (uint8_t) buffer[22];
                //					//if single channel, verbose = 1 prints the detailed process for cal/hv
                //
                //					outBuffer[bufcount++] = FINDTHRESHOLDSCMDID;
                //					bufcount_place_holder = bufcount;
                //					bufWrite(outBuffer, &bufcount, 0, 2);
                //					bufWrite(outBuffer, &bufcount, num_lookback, 2);
                //					bufWrite(outBuffer, &bufcount, num_samples, 2);
                //					bufWrite(outBuffer, &bufcount, target_rate, 2);
                //					bufWrite(outBuffer, &bufcount, verbose, 1);
                //
                //					//disable pulser
                //					digi_write(DG_ADDR_ENABLE_PULSER,0,0);
                //
                //					for (uint8_t channel=0; channel<96; channel++){
                    //						thischanmask = (((uint32_t) 0x1)<<(channel%32));
                    //						if 	( ((channel<32) && ((thischanmask & channel_mask[0]) == 0x0))||
                    //								((channel>=32) && (channel<64) && ((thischanmask & channel_mask[1]) == 0x0))||
                    //								((channel>=64) && ((thischanmask & channel_mask[2]) == 0x0))	){
                        //							continue;
                        //						}
                    //						//prints initial settings
                    //						bufWrite(outBuffer, &bufcount, channel, 1);
                    //						bufWrite(outBuffer, &bufcount, default_gains_cal[channel], 2);
                    //						bufWrite(outBuffer, &bufcount, default_threshs_cal[channel], 2);
                    //						bufWrite(outBuffer, &bufcount, default_gains_hv[channel], 2);
                    //						bufWrite(outBuffer, &bufcount, default_threshs_hv[channel], 2);
                    //
                    //						findChThreshold(num_lookback, num_samples, channel, target_rate, verbose);
                    //						findChThreshold(num_lookback, num_samples, channel+96, target_rate, verbose);
                    //					}
                //
                //					bufWrite(outBuffer, &bufcount_place_holder, (bufcount-3), 2);
                //					outBufSend(g_uart, outBuffer, bufcount);

            } else if (commandID == MEASURETHRESHOLDCMDID) {
                channel_mask[0] = readU32fromBytes(&buffer[4]);
                channel_mask[1] = readU32fromBytes(&buffer[8]);
                channel_mask[2] = readU32fromBytes(&buffer[12]);
                get_mapped_channels();

                outBuffer[bufcount++] = MEASURETHRESHOLDCMDID;
                bufcount_place_holder = bufcount;
                bufWrite(outBuffer, &bufcount, 0, 2);

                //enable pulser as readstrawcmd does
                digi_write(DG_ADDR_ENABLE_PULSER, 1, 0);

                uint16_t threshold_array[288];
                for (uint16_t i = 0; i < 288; i++)
                threshold_array[i] = 0xFFFF;

                for (uint8_t ihvcal = 1; ihvcal < 3; ihvcal++) {
                    for (uint8_t k = (48 * (ihvcal - 1)); k < 48 * ihvcal;
                    k++) {
                        uint8_t condition = 0;
                        uint8_t straw_num = channel_map[k];
                        if (ihvcal == 1)
                        condition =
                        ((k < 32
                        && ((0x1 << k)
                        & mapped_channel_mask[0]))
                        || (k >= 32
                        && ((0x1 << (k - 32))
                        & mapped_channel_mask[1])));
                        else if (ihvcal == 2)
                        condition =
                        ((k < 64
                        && ((0x1 << (k - 32))
                        & mapped_channel_mask[1]))
                        || (k >= 64
                        && ((0x1 << (k - 64))
                        & mapped_channel_mask[2])));

                        if (condition) {
                            uint16_t gain_cal[3] = { 0,
                            default_gains_cal[straw_num],
                            default_gains_cal[straw_num] };
                            uint16_t gain_hv[3] = {
                            default_gains_hv[straw_num], 0,
                            default_gains_hv[straw_num] };
                            //first zero cal, then hv, then both to default

                            digi_write(DG_ADDR_SELECTSMA, k % 48, ihvcal);
                            //select channel
                            for (uint8_t i = 0; i < 3; i++) {
                                setPreampGain(straw_num, gain_cal[i]);
                                setPreampGain(straw_num + 96, gain_hv[i]);
                                hwdelay(500000);//wait for 10ms gain to reach written value and for SMA to settle

                                digi_write(DG_ADDR_SMARDREQ, 1, ihvcal);
                                delayUs(5);	//write READREQ to 1 and freeze SMA module

                                threshold_array[96 * i + straw_num] =
                                digi_read(DG_ADDR_SMADATA, ihvcal);
                                digi_write(DG_ADDR_SMARDREQ, 0, ihvcal); //unfreeze SMA module
                            }
                        }
                    }
                }

                for (uint16_t i = 0; i < 288; i++)
                bufWrite(outBuffer, &bufcount, threshold_array[i], 2);

                bufWrite(outBuffer, &bufcount_place_holder, (bufcount - 3),
                2);
                outBufSend(g_uart, outBuffer, bufcount);

#endif
            } // end of commands if

            // If we didn't use the whole buffer, the rest must be the next command
            //memmove(&buffer[0],&buffer[numBytes],writePtr-numBytes);
            for (uint16_t j = 0; j < writePtr - numBytes; j++) {
                buffer[j] = buffer[j + numBytes];
            }
            writePtr -= numBytes;
        }
    }
}
