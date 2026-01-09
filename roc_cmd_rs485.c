#include "roc_cmd_rs485.h"

#include "roc_config.h"
#include "utils.h"
#include "setup.h"
#include "ADC124S051.h"
#include "ilps22qs.h"
#include "drivers/CoreSysServices_PF/core_sysservices_pf.h"

void roc_handle_rs485(uint16_t loopCount)
{
#ifdef RS485PROGRAM
    volatile uint16_t rs485_rx_ready = *(registers_2_addr + CRRS485_RX_READY);
    uint16_t rs485_rx_cmd = RS485_MAX_CMD;

    while (rs485_rx_ready == 1) {
        rs485_rx_cmd = *(registers_2_addr + CRRS485_RX_READ);
        rs485_rx_ready = 0;
        *(registers_2_addr + CRRS485_RX_ACK) = 1;
    }
    *(registers_2_addr + CRRS485_RX_ACK) = 0;

    delayUs(1);

    uint8_t rs485_hvcal;
    uint8_t rs485_i;

    if (rs485_rx_cmd < RS485_MAX_CMD) {
        if (rs485_rx_cmd < RS485_MAX_SPI) {
            uint8_t spibus = rs485_rx_cmd / 12;
            uint8_t spislave = (rs485_rx_cmd % 12) / 4;
            uint8_t adcpin = rs485_rx_cmd % 4;
            uint16_t adcread = ADC124S051_read(&g_spi[spibus], spislave, adcpin);
            *(registers_2_addr + CRRS485_TX_WRITE) = adcread;

        } else if (rs485_rx_cmd < RS485_MAX_SPI + RS485_TVS) {
            uint16_t tvscommand = rs485_rx_cmd - RS485_MAX_SPI;

            if (tvscommand < 4) {
                *(registers_0_addr + REG_ROC_TVS_ADDR) = rs485_rx_cmd - RS485_MAX_SPI;
                delayUs(1);
                *(registers_2_addr + CRRS485_TX_WRITE) =
                        *(registers_0_addr + REG_ROC_TVS_VAL);
            } else {
                rs485_hvcal = (tvscommand < 8) ? 1 : 2;
                rs485_i = (tvscommand < 8) ? tvscommand - 4 : tvscommand - 8;
                digi_write(DG_ADDR_TVS_ADDR, rs485_i, rs485_hvcal);
                delayUs(1);
                *(registers_2_addr + CRRS485_TX_WRITE) =
                        digi_read(DG_ADDR_TVS_VAL, rs485_hvcal);
            }

        } else if (rs485_rx_cmd < RS485_MAX_SPI + RS485_TVS + RS485_ILP) {
            uint8_t ret = ilps22qs_id_get();
            (void) ret;
            ilps22qs_all_sources_t all_sources;
            ilps22qs_all_sources_get(&all_sources);
            ilps22qs_md_t md;
            ilps22qs_data_t data;
            ilps22qs_data_get(&md, &data);
            uint16_t ilpcommand = rs485_rx_cmd - RS485_MAX_SPI - RS485_TVS;
            if (ilpcommand == 0) {
                *(registers_2_addr + CRRS485_TX_WRITE) = data.heat.raw;
            } else if (ilpcommand == 1) {
                *(registers_2_addr + CRRS485_TX_WRITE) =
                        (data.pressure.raw & 0xFFFF);
            } else if (ilpcommand == 1) {
                *(registers_2_addr + CRRS485_TX_WRITE) =
                        (data.pressure.raw & 0xFFFF0000) >> 16;
            }
        } else if (rs485_rx_cmd == RS485_TEST_CMD) {
            *(registers_2_addr + CRRS485_TX_WRITE) = 0xBEEF;
        } else if (rs485_rx_cmd == RS485_HB_CMD) {
            *(registers_2_addr + CRRS485_TX_WRITE) = loopCount & 0xFFFF;
        } else if (rs485_rx_cmd == RS485_ID_CMD) {
            uint8_t nvmadmin[4] = {0x00};
            uint8_t text[280] = {0x0};
            SYS_secure_nvm_read(PANELNVMADDRESS, 0, &nvmadmin[0], text, 252u,
                    0);
            uint16_t reply = (text[1] << 8) | text[0];
            *(registers_2_addr + CRRS485_TX_WRITE) = reply;
        } else {
            *(registers_2_addr + CRRS485_TX_WRITE) = 0xDEAD;
        }

        *(registers_2_addr + CRRS485_TX_START) = 1;
        *(registers_2_addr + CRRS485_TX_START) = 0;
    }
#else
    (void) loopCount;
#endif
}
