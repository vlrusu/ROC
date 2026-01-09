/* Kernel includes. */
#include "hw_platform.h"

// ALWAYS COMMENT this define in SoftConsole_variablesize
//#define DTCDDRTEST  // if uncommented, skips all code inside    #ifndef	DTCDDRTEST ... #endif
// if commented, skips all code inside      #ifdef  DTCDDRTEST ... #endif

// Comment this in SoftConsole_variablesize if code does not fit in uSVM
//#define FIXEDSIZETEST  // if commented, skips all code inside    #ifdef	FIXEDSIZETEST ... #endif

//END ALWAYS COMMENT


#include "setup.h"
//#include "Commands.h"

#include "utils.h"
#include "roc_config.h"
#include "roc_platform.h"
#include "roc_cmd_dtc.h"
#include "roc_cmd_rs485.h"
#include "roc_cmd_uart.h"

/* Adjust to your project */
//#define BAUD_VALUE 115200
//#define BAUD_VALUE 38400



int main() {
    roc_platform_init();

    uint8_t readout_enabled = 0;
    uint8_t calibration_enabled = 0;
    int readout_totalTriggers = 0;

    // outputs for calpulse enable

    for (uint8_t imcp = 0; imcp < 8; imcp++) {
        MCP_pinMode(&preampMCP[MCPCALIB], MCPCALIBCHAN[imcp], MCP_OUTPUT);
    }

    // outputs for fuse control enable, initial all to 0

    for (uint8_t i = 0; i < 48; i++) {
        MCP_pinMode(&preampMCP[MCPFC0 + i / 16], i % 16 + 1, MCP_OUTPUT);
    }

    for (uint8_t i = 0; i < 48; i++) {
        MCP_pinWrite(&preampMCP[MCPFC0 + i / 16], i % 16 + 1, 0);
    }

    //setup LTC2634, preamp DACs
    for (uint8_t idac = 0; idac < 96; idac++) {
        if (idac < 14)
            LTC2634_setup(&dacs[idac], &preampMCP[MCPCAL0], idac + 3,
                    &preampMCP[MCPCAL0], 2, &preampMCP[MCPCAL0], 1);
        else if (idac < 24)
            LTC2634_setup(&dacs[idac], &preampMCP[MCPCAL1], idac - 13,
                    &preampMCP[MCPCAL0], 2, &preampMCP[MCPCAL0], 1);
        else if (idac < 38)
            LTC2634_setup(&dacs[idac], &preampMCP[MCPCAL2], idac - 21,
                    &preampMCP[MCPCAL2], 2, &preampMCP[MCPCAL2], 1);
        else if (idac < 48)
            LTC2634_setup(&dacs[idac], &preampMCP[MCPCAL3], idac - 37,
                    &preampMCP[MCPCAL2], 2, &preampMCP[MCPCAL2], 1);
        else if (idac < 62)
            LTC2634_setup(&dacs[idac], &preampMCP[MCPHV0], idac - 45,
                    &preampMCP[MCPHV0], 2, &preampMCP[MCPHV0], 1);
        else if (idac < 72)
            LTC2634_setup(&dacs[idac], &preampMCP[MCPHV1], idac - 61,
                    &preampMCP[MCPHV0], 2, &preampMCP[MCPHV0], 1);
        else if (idac < 86)
            LTC2634_setup(&dacs[idac], &preampMCP[MCPHV2], idac - 69,
                    &preampMCP[MCPHV2], 2, &preampMCP[MCPHV2], 1);
        else
            LTC2634_setup(&dacs[idac], &preampMCP[MCPHV3], idac - 85,
                    &preampMCP[MCPHV2], 2, &preampMCP[MCPHV2], 1);
    }

    LTC2634_setup(&caldac0, &preampMCP[MCPCAL1], 12, &preampMCP[MCPCAL0], 2,
            &preampMCP[MCPCAL0], 1);
    LTC2634_setup(&caldac1, &preampMCP[MCPCAL1], 13, &preampMCP[MCPCAL0], 2,
            &preampMCP[MCPCAL0], 1);

    // Set default thresholds and gains
    for (uint8_t i = 0; i < 96; i++) {
        strawsCal[i]._ltc = &dacs[i / 2];
        strawsHV[i]._ltc = &dacs[48 + i / 2];
        if (i % 2 == 1) {
            strawsCal[i]._thresh = 1;
            strawsCal[i]._gain = 2;
            strawsHV[i]._thresh = 0;
            strawsHV[i]._gain = 2;
        } else {
            strawsCal[i]._thresh = 0;
            strawsCal[i]._gain = 3;
            strawsHV[i]._thresh = 1;
            strawsHV[i]._gain = 3;
        }
        LTC2634_write(strawsCal[i]._ltc, strawsCal[i]._gain,
                default_gains_cal[i]);
        LTC2634_write(strawsCal[i]._ltc, strawsCal[i]._thresh,
                default_threshs_cal[i]);
        LTC2634_write(strawsHV[i]._ltc, strawsHV[i]._gain, default_gains_hv[i]);
        LTC2634_write(strawsHV[i]._ltc, strawsHV[i]._thresh,
                default_threshs_hv[i]);
    }

    //set default caldac
    for (uint8_t i = 0; i < 4; i++) {
        LTC2634_write(&caldac0, i, default_caldac[i]);
        LTC2634_write(&caldac1, i, default_caldac[i + 4]);
    }



    // make sure DIGIs are powered up
    for (int i = 0; i < 4; i++) {
        digi_write(DG_ADDR_EWS, 0xDEAD, 1);
        uint32_t read_value = digi_read(DG_ADDR_EWS, 1);
        if (read_value != 0xDEAD) {
            *(registers_0_addr + DG_DEVICE_RESET) = 0;

            delayUs(100);
            *(registers_0_addr + DG_DEVICE_RESET) = 1;

            delayUs(1000000);
        } else {
            UART_polled_tx_string(&g_uart, "CAL OK\n");
            break;
        }
    }
    for (int i = 0; i < 4; i++) {
        digi_write(DG_ADDR_EWS, 0xDEAD, 2);
        uint32_t read_value = digi_read(DG_ADDR_EWS, 2);
        if (read_value != 0xDEAD) {
            *(registers_0_addr + DG_DEVICE_RESET) = 0;
            delayUs(100);
            *(registers_0_addr + DG_DEVICE_RESET) = 1;
            delayUs(1000000);
        } else {
            UART_polled_tx_string(&g_uart, "HV OK\n");
            break;
        }
    }



    //initialize the ADCs

    adc_write(ADC_ADDR_PWR, 0x01, 0xFFF);
    adc_write(ADC_ADDR_PWR, 0x00, ENABLED_ADCS);

    uint8_t errors = init_adc(ENABLED_ADCS, 0x02, 0x03);


    adc_write(0x100, 0x71, 0xFFF); // set to 10 bit, 40 MSPS
    adc_write(ADC_ADDR_SRCTRL, 0xC3, 0xFFF); //set to LSB first
    adc_write(0xFF, 0x01, 0xFFF); // latch the above change
    adc_write(0x14, 0x00, 0xFFF); // set to offset binary






    //are we still using those?
    *(registers_0_addr + REG_ROC_EWMSTART_PMT) = 0x0001;
    *(registers_0_addr + REG_ROC_EWMSTOP_PMT) = 0x0FFF;

    *(registers_0_addr + REG_ROC_EWM_T) = 0x13FD;


    //enable serdes reset from DTC
    *(registers_0_addr + 0xB4) = 0xF;



    init_DIGIs();

    uint8_t digierror = 0;
    uint32_t read_value = digi_read(0xC0, 1);
    if ((read_value & 0x3FF) != 0x047){
        digierror = 1;
        UART_polled_tx_string(&g_uart, "ROC->Cal X\n");
    }
    else
        UART_polled_tx_string(&g_uart, "ROC->Cal\n");
    read_value = digi_read(0xC0, 2);
    if ((read_value & 0x3FF) != 0x047){
        UART_polled_tx_string(&g_uart, "ROC->HV X\n");
        digierror = 1;
    }
    else
        UART_polled_tx_string(&g_uart, "ROC->HV\n");
    read_value = *(registers_0_addr + 0xC2);
    if ((read_value & 0xFF) != 0x11)
        UART_polled_tx_string(&g_uart, "CAL->ROC X\n");
    else
        UART_polled_tx_string(&g_uart, "CAL->ROC\n");
    if ((read_value & 0xFF00) != 0x1100)
        UART_polled_tx_string(&g_uart, "HV->ROC X\n");
    else
        UART_polled_tx_string(&g_uart, "HV->ROC\n");

    //try a single reset
    if (digierror) {
        *(registers_0_addr + DG_DEVICE_RESET) = 0;
        *(registers_0_addr + DG_DEVICE_RESET) = 1;

        init_DIGIs();
    }




    UART_polled_tx_string(&g_uart, "Initialization completed");

    GPIO_set_output(&g_gpio, GPIO_0, 0);
    GPIO_set_output(&g_gpio, GPIO_1, 0);

    //give TWI control back to fiber
    //*(registers_0_addr + REG_DIGIRW_SEL) = 0;

    int readout_requestedTriggers = 0;
    int readout_totalDelays = 0;
    uint16_t loopCount = 0;
    uint8_t ledPattern = 0x1;
    _Bool togglecal = 1;

    writePtr = 0;

    readout_totalTriggers = 0;
    while (1) {


        //if (readout_enabled) {
        if (readout_totalTriggers < readout_requestedTriggers) {
            uint16_t remaining = readout_requestedTriggers
                    - readout_totalTriggers;
            if (remaining > 50) {
                readout_numTriggers = 50;
            } else {
                readout_numTriggers = remaining;
            }
            int delay_count = 0;
            int trigger_count = 0;
            //UART_polled_tx_string( &g_uart, "datastream\n" );

            read_data(&delay_count, &trigger_count);
            readout_totalTriggers += trigger_count;
            readout_totalDelays += delay_count;
            if (readout_totalTriggers >= readout_requestedTriggers
                    || readout_totalDelays > readout_maxDelay) {
                if (readout_totalTriggers >= readout_requestedTriggers) {
                    readout_obloc = 0;
                    bufWrite(dataBuffer, &readout_obloc, ENDOFDATA, 2);
                    UART_send(&g_uart, dataBuffer, 2);
                } else {
                    readout_obloc = 0;
                    bufWrite(dataBuffer, &readout_obloc, EMPTY, 2);
                    UART_send(&g_uart, dataBuffer, 2);
                }
                //sprintf(&dataBuffer[readout_obloc],"\nend\n");
                //UART_polled_tx_string( &g_uart, dataBuffer );
                bufcount = 0;
                outBuffer[bufcount++] = READDATACMDID;
                bufWrite(outBuffer, &bufcount, 5, 2);
                outBuffer[bufcount++] = (uint8_t) (readout_totalTriggers
                        == readout_requestedTriggers);

                if (readout_totalTriggers == readout_requestedTriggers) {
                    //sprintf(outBuffer,"SUCCESS! Delayed %d times\n",delay_count);
                    bufWrite(outBuffer, &bufcount,
                            (uint32_t) readout_totalDelays, 4);
                } else {
                    //sprintf(outBuffer,"FAILED! Read %d triggers\n",trigger_count);
                    bufWrite(outBuffer, &bufcount,
                            (uint32_t) readout_totalTriggers, 4);
                }

                UART_send(&g_uart, outBuffer, bufcount);
                readout_requestedTriggers = 0;
                readout_totalTriggers = 0;
                readout_totalDelays = 0;
            }
        }

        if (loopCount == 20000) {
            ledPattern ^= 0x1;
            GPIO_set_output(&g_gpio, GPIO_0, (uint32_t) ledPattern);


            loopCount = 0;
        }
        delayUs(1);
        loopCount++;


        roc_handle_rs485(loopCount);


        // this is an example of a DCS WR/RD of addr 64 for a "static" register
        // via DTCInterface/DRACRegister
        /*
 volatile uint16_t example_prev_rd = 0;
 volatile uint16_t example_rd = *(registers_1_addr + CRDCS_EXAMPLE_RD);
 if (example_rd != example_prev_rd) {
         *(registers_1_addr + CRDCS_EXAMPLE_WR) = example_rd;
 }
 example_prev_rd = example_rd;
         */

        roc_handle_dtc();
        roc_handle_uart();

    }

    return 0;
}
