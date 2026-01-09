#include "roc_cmd_dtc.h"

#include "roc_config.h"
#include "utils.h"
#include "setup.h"
#include "autobitslip.h"
#include "iaputils.h"
#include "ilps22qs.h"
#include "dpuser.h"
#include "dputil.h"
#include "dpDUTspi.h"
#include "dpalg.h"
#include "dpcom.h"
#include "dpG5alg.h"
#include "drivers/CoreSPI/core_spi.h"
#include "drivers/CoreSysServices_PF/core_sysservices_pf.h"

void roc_handle_dtc(void)
{
#ifdef DTCPROGRAM
    //
    // decoding of DCS write command in address space 0x100-200 from DCX_RX_BUFFER:
    // - start on DTC_CMD_READY (driven by SlowControls/DCSRegisters) seen high
    // - ends on CMD_STATUS[15] set high
    //
    //  CMD_STATUS bit (read via DRACRegister register 128) report:
    // bit(15) means end of executing command    (add 0x8000)
    // bit(14) means start of executing command (add 0x4000)
    // bit(13) means end of decoding command    (add 0x2000)
    // bit(12) means start of decoding command (add 0x1000)
    // bit(5)  bad payload: overflowing MAX TX BUFFER SIZE
    // bit(4)  bad command trailer word
    // bit(3)  bad command ID word
    // bit(2)  bad length word: FIFO overflow
    // bit(1)  bad length word: zero length
    // bit(0)  bad command header word

    dtc_cmd_ready = *(registers_1_addr + CRDCS_CMD_READY);

    uint16_t get_cmd_rx = 0;
    uint16_t cmd_rx_cnt = 0;
    uint16_t cmd_rx_size = 0;
    uint16_t proc_commandID = 0;
    uint16_t data_to_write = 0;
    uint16_t data_zero = 0;
    uint16_t cmd_fail = 0;
    uint16_t dtcPtr = 0;
    uint16_t dtcbuffer[1024]; // size of DCS_RX(TX)_FIFO in firmware

    while (dtc_cmd_ready == 1) {

        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x1000 + cmd_fail;																	   
        // starts reading DCS_RX_BUFFER contents
        get_cmd_rx = *(registers_1_addr + CRDCS_READ_RX);

        if (cmd_rx_cnt == 0) {
            // upon starting WHILE loop for processor with CMD_READY seen,
            // clear status register and written words register
            *(registers_1_addr + CRDCS_CMD_STATUS) = 0;
            *(registers_1_addr + CRDCS_DIAG_DATA) = 0;
            cmd_fail = 0;
            data_zero = get_cmd_rx;

        } else if (cmd_rx_cnt == 1) {  // must be buffer HEADER word

            if (get_cmd_rx != CMDHEADER)
            cmd_fail = cmd_fail + 1;

        } else if (cmd_rx_cnt == 2) {  // must be buffer LENGTH word

            cmd_rx_size = get_cmd_rx;
            if (get_cmd_rx == 0) {
                cmd_fail = cmd_fail + 2;
            } else if (get_cmd_rx >= MAX_BUFFER_SIZE) {
                // limit DCX_TX_BUFFER size to FIFO size in firmware
                cmd_fail = cmd_fail + 4;
                cmd_rx_size = MAX_BUFFER_SIZE - 4;
            }

        } else if (cmd_rx_cnt == 3) {  // must be COMMAND ID word

            proc_commandID = get_cmd_rx & 0x0FFF;
            if ((get_cmd_rx & 0xF000) != 0xC000)
            cmd_fail = cmd_fail + 8;

        } else if (cmd_rx_cnt == (4 + cmd_rx_size)) { // must be at the end of buffer with TRAILER word

            dtc_cmd_ready = 0;
            *(registers_1_addr + CRDCS_DIAG_DATA) = dtcPtr; // DCS write payload size

            // pass number of payload words to DTCInterface/DRACRegister register 255
            // and CMD_FAIL to DTCInterface/DRACRegister register 128

            if (get_cmd_rx == CMDTRAILER) {
                *(registers_1_addr + CRDCS_CMD_STATUS) = 0x2000 + cmd_fail;
            } else {
                cmd_fail = cmd_fail + 16;
            }

        } else {  // must be payload => start filling DTCBUFFER

            // stop filling dtcbuffer when DCS_TX_BUFFER is overflowing
            if (cmd_rx_cnt > (MAX_BUFFER_SIZE - 1)) {
                cmd_fail = cmd_fail + 32;
            } else {
                dtcbuffer[dtcPtr] = get_cmd_rx;
            }

            dtcPtr++;

            data_to_write = dtcbuffer[0];
        }

        cmd_rx_cnt++;
    }
    delayUs(1);


    uint8_t  fiber_rw   = 0;        // 0 for read, 1 for write
    uint8_t  adc_num    = 0;
    uint8_t  chan_num   = 0;
    uint8_t  status     = 0xFF;
    uint16_t fiber_value= 0;
    uint16_t preamp_type= 0;
    //        uint8_t  chan_mask  = 16;
    uint8_t  chby8_mask  = 16;
    uint16_t progr_action  = 0;
    uint32_t progr_param_1 = 0;
    uint32_t progr_param_2 = 0;
    uint16_t which_digi  = 0;

    switch (proc_commandID) {

        // example of single data output to DCS_TX_BUFFER
    case TESTDCSNGL:

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x4000 + cmd_fail;

        // using only LBS 16-bit of 32 bits APB bus
        *(registers_1_addr + CRDCS_WRITE_TX) = CMDHEADER;
        *(registers_1_addr + CRDCS_WRITE_TX) = cmd_rx_size;
        *(registers_1_addr + CRDCS_WRITE_TX) = 0xC000 + proc_commandID;
        *(registers_1_addr + CRDCS_WRITE_TX) = data_to_write;
        *(registers_1_addr + CRDCS_WRITE_TX) = CMDTRAILER;

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x8000 + cmd_fail;

        break;


        // example of block data output to DCS_TX_BUFFER
    case TESTDCSBLK:

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x4000 + cmd_fail;

        // writing only LBS 16-bit of 32 bits APB bus
        *(registers_1_addr + CRDCS_WRITE_TX) = CMDHEADER;
        *(registers_1_addr + CRDCS_WRITE_TX) = data_to_write + 4;
        *(registers_1_addr + CRDCS_WRITE_TX) = 0xC000 + proc_commandID;
        // fill up payload
        for (uint16_t i = 0; i < data_to_write; i++) {
            *(registers_1_addr + CRDCS_WRITE_TX) = i + 1;
        }
        *(registers_1_addr + CRDCS_WRITE_TX) = CMDTRAILER;

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x8000 + cmd_fail;

        break;


        // write to DCS_TX Buffer data as in READMONADCS
    case READSPI:

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x4000 + cmd_fail;

        // write header
        *(registers_1_addr + CRDCS_WRITE_TX) = CMDHEADER;
        *(registers_1_addr + CRDCS_WRITE_TX) = 36;
        *(registers_1_addr + CRDCS_WRITE_TX) = 0xC000 + proc_commandID;

        // fill up payload with 16-bit words. NB: use only LBS 16-bit of 32 bits APB bus
        uint32_t spi32;
        for (uint8_t i = 0 ; i < 2; i++) {
            for (uint8_t j = 0 ; j < 12; j++) {
                SPI_set_slave_select( &g_spi[i] , ((j>=8)?SPI_SLAVE_2:(j<4?SPI_SLAVE_0:SPI_SLAVE_1)));

                uint16_t addr = (j%4 <<11 );
                SPI_transfer_frame( &g_spi[i], addr);
                SPI_transfer_frame( &g_spi[i], addr);
                spi32 = SPI_transfer_frame( &g_spi[i], addr);

                SPI_clear_slave_select( &g_spi[i] , ((j>=8)?SPI_SLAVE_2:(j<4?SPI_SLAVE_0:SPI_SLAVE_1)));

                *(registers_1_addr + CRDCS_WRITE_TX) = (0x0000FFFF & spi32);
            }
        }

        uint16_t tvs_val[4] = {0};
        for (uint8_t i =0; i<4; i++){
            *(registers_0_addr+REG_ROC_TVS_ADDR) = i;
            delayUs(1);
            tvs_val[i] = *(registers_0_addr + REG_ROC_TVS_VAL);

            *(registers_1_addr + CRDCS_WRITE_TX) = tvs_val[i];
            delayUs(1);
        }

        // give TWI control to uProc before calling DIGI_READ/WRITE
        //*(registers_0_addr + REG_DIGIRW_SEL) = 1;

        for (uint8_t ihvcal=1; ihvcal<3; ihvcal++){
            for (uint8_t i =0; i<4; i++){
                digi_write(DG_ADDR_TVS_ADDR, i, ihvcal);

                delayUs(1);
                tvs_val[i] = digi_read(DG_ADDR_TVS_VAL, ihvcal);

                *(registers_1_addr + CRDCS_WRITE_TX) = tvs_val[i];
                delayUs(1);
            }
        }
        // return TWI control to fiber
        //*(registers_0_addr + REG_DIGIRW_SEL) = 0;
        // write trailer
        *(registers_1_addr + CRDCS_WRITE_TX) = CMDTRAILER;

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x8000 + cmd_fail;

        break;


        // read back payload from DCS BLOCK WR
    case READBACKBLK:

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x4000 + cmd_fail;

        // writing only LBS 16-bit of 32 bits APB bus
        *(registers_1_addr + CRDCS_WRITE_TX) = CMDHEADER;
        *(registers_1_addr + CRDCS_WRITE_TX) = cmd_rx_size;
        *(registers_1_addr + CRDCS_WRITE_TX) = 0xC000 + proc_commandID;
        // fill up payload
        for (uint16_t i = 0; i < cmd_rx_size; i++) {
            *(registers_1_addr + CRDCS_WRITE_TX) = dtcbuffer[i];
        }
        *(registers_1_addr + CRDCS_WRITE_TX) = CMDTRAILER;

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x8000 + cmd_fail;

        break;


        // write to DCS_TX Buffer data as in GETDEVICEID
    case READDEVICE:

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x4000 + cmd_fail;

        // writing only LBS 16-bit of 32 bits APB bus
        *(registers_1_addr + CRDCS_WRITE_TX) = CMDHEADER;
        // not until we can deal with DIGI_WRITE while fiber is in control of DIGI registers
        *(registers_1_addr + CRDCS_WRITE_TX) = 52;
        *(registers_1_addr + CRDCS_WRITE_TX) = 0xC000 + proc_commandID;

        // fill payload with 16-bit words
        uint8_t data_buffer[16];
        uint8_t dinfo_buffer[36];

        status = SYS_get_serial_number(data_buffer, 0);
        status = SYS_get_design_info(dinfo_buffer, 0);

        for (uint16_t i = 0; i < 16; i++) {
            *(registers_1_addr + CRDCS_WRITE_TX) =
            (0x00FF & data_buffer[i]);
        }
        for (uint16_t i = 0; i < 36; i++) {
            *(registers_1_addr + CRDCS_WRITE_TX) =
            (0x00FF & dinfo_buffer[i]);
        }

        *(registers_1_addr + CRDCS_WRITE_TX) = CMDTRAILER;

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x8000 + cmd_fail;

        break;


    case READUSERCODE:

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x4000 + cmd_fail;

        // writing only LBS 16-bit of 32 bits APB bus
        *(registers_1_addr + CRDCS_WRITE_TX) = CMDHEADER;
        // not until we can deal with DIGI_WRITE while fiber is in control of DIGI registers
        *(registers_1_addr + CRDCS_WRITE_TX) = 4;
        *(registers_1_addr + CRDCS_WRITE_TX) = 0xC000 + proc_commandID;

        // fill payload with 16-bit words

        uint8_t duser_buffer [1024];
        status = SYS_get_user_code(duser_buffer, 0u);


        for (uint16_t i = 0; i < 4; i++) {
            *(registers_1_addr + CRDCS_WRITE_TX) =
            (0x00FF & duser_buffer[i]);
        }


        *(registers_1_addr + CRDCS_WRITE_TX) = CMDTRAILER;

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x8000 + cmd_fail;

        break;

        // service "adc_read/adc_write" via fiber
    case TALKTOADC:

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x4000 + cmd_fail;

        uint16_t adcaddr;
        uint16_t adcdata;
        uint8_t result;

        // for testing of ADC_READ:
        // ADC_ADDR_CONFIG = 0x00 should return result=0x18 for either ADCs
        // ADC_ADDR_CID1   = 0x01 should return result=0x08 for (old) ADC9212 and 0x93 for ADC9637
        /*
        fiber_rw = 0;                       // 0 for read, 1 for write
        adc_num = 0;
        //adcaddr =  ADC_ADDR_CID1;   // DOES NOT WORK, RETURNS 0???
        adcaddr =  ADC_ADDR_CONFIG;   // THIS WORKS
        */

        fiber_rw= (uint8_t) dtcbuffer[0];   // -w
        adc_num = (uint8_t) dtcbuffer[1];   // -A
        adcaddr = dtcbuffer[2];             // -a
        adcdata = dtcbuffer[3];             // -d

        // give TWI control to uProc before calling DIGI_READ/WRITE (called by ADC_READ/WRITE)
        //*(registers_0_addr + REG_DIGIRW_SEL) = 1;

        if (fiber_rw == 0) { // for READ, report result from SPI ADC_READ
            result = adc_read(adcaddr, adc_num);
        } else {  // for WRITE, pass
            adc_write(adcaddr, (uint8_t) adcdata, (0x1 << adc_num));
        }

        // return TWI control to fiber
        //*(registers_0_addr + REG_DIGIRW_SEL) = 0;

        // fill DCS_RX_BUFFER
        *(registers_1_addr + CRDCS_WRITE_TX) = CMDHEADER;
        *(registers_1_addr + CRDCS_WRITE_TX) = 1;
        *(registers_1_addr + CRDCS_WRITE_TX) = 0xC000 + proc_commandID;
        *(registers_1_addr + CRDCS_WRITE_TX) = result;
        *(registers_1_addr + CRDCS_WRITE_TX) = CMDTRAILER;

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x8000 + cmd_fail;

        break;


        // service "digi_read/digi_write" via fiber
    case TALKTODIGI:

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x4000 + cmd_fail;

        // defaults from Python
        fiber_rw = 0;                // (0 for RD, 1 for WR)
        uint8_t digi_hvcal = 0; // for DIGI selection:
        //  0 -> both CAL and HV, 1-> CAL only, 2 -> HV only)
        //  3 for specific register RW
        //  4-15 for ADC R/W to ADC channel 0-11
        uint16_t digi_addr = 16;
        uint32_t digi_data = 16;
        uint16_t data_low = 0;
        uint16_t data_high = 0;
        uint16_t adc_mask = 0;

        // used for testing read of addr=0 (read-only CHIP_configuration) of adc=1
        // Should return 0x18;
        /*
        fiber_rw = 0;
        digi_hvcal = 5;
        digi_addr =  ADC_ADDR_CONFIG;
        */

        fiber_rw    = (uint8_t) dtcbuffer[0];           // -w
        digi_hvcal  = (uint8_t) dtcbuffer[1];           // -h
        digi_addr   = dtcbuffer[2];                   // -a
        data_low    = dtcbuffer[3];                    // -d  (16 LSB)
        data_high   = dtcbuffer[4];                   // -d  (16 MSB)

        digi_data = ((data_high << 16) & 0XFFFF0000) + (data_low & 0x0000FFFF);

        // give TWI control to uProc before calling DIGI_READ/WRITE or ADC/READ_WRITE
        //*(registers_0_addr + REG_DIGIRW_SEL) = 1;

        // Fixed 02/24/2024: was overridingdigi_addrR!!!
        uint16_t adc_addr = digi_addr;
        if (fiber_rw & 0x2) {
            adc_addr |= 0x100;
            //digi_addr |= 0x100;
            fiber_rw &= 0x1;
        }
        if (digi_hvcal < 3) {
            if (fiber_rw == 0) {                  //read
                digi_data = digi_read(digi_addr, digi_hvcal);
            } else {
                digi_write(digi_addr, digi_data, digi_hvcal);
            }
        } else {
            if (digi_hvcal == 3) {
                if (fiber_rw == 0) {                //read
                    digi_data = *(registers_0_addr + digi_addr);
                } else {
                    *(registers_0_addr + digi_addr) = digi_data;
                }
            } else {
                adc_num = digi_hvcal - 4;
                if (fiber_rw == 0) {
                    digi_data = adc_read(adc_addr, adc_num);
                } else {
                    adc_mask = (0x1 << adc_num);
                    adc_write(adc_addr, digi_data, adc_mask);
                }
            }
        }

        // return TWI control to fiber
        //*(registers_0_addr + REG_DIGIRW_SEL) = 0;

        // fill DCS_RX_BUFFER
        *(registers_1_addr + CRDCS_WRITE_TX) = CMDHEADER;
        *(registers_1_addr + CRDCS_WRITE_TX) = 7;
        *(registers_1_addr + CRDCS_WRITE_TX) = 0xC000 + proc_commandID;
        *(registers_1_addr + CRDCS_WRITE_TX) = fiber_rw;
        *(registers_1_addr + CRDCS_WRITE_TX) = digi_hvcal;
        *(registers_1_addr + CRDCS_WRITE_TX) = digi_addr;
        *(registers_1_addr + CRDCS_WRITE_TX) = digi_data & 0xFFFF;
        *(registers_1_addr + CRDCS_WRITE_TX) = (digi_data >> 16);
        *(registers_1_addr + CRDCS_WRITE_TX) = adc_num;
        *(registers_1_addr + CRDCS_WRITE_TX) = adc_mask;
        *(registers_1_addr + CRDCS_WRITE_TX) = CMDTRAILER;

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x8000 + cmd_fail;

        break;


    case FINDALIGN:

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x4000 + cmd_fail;

        // give TWI control to uProc before calling DIGI_READ/WRITE or ADC/READ_WRITE
        //*(registers_0_addr + REG_DIGIRW_SEL) = 1;

        //reset the ADCs first, at this point, clock better be stable
        for (int i=0;i<12;i++){
            uint16_t adc_mask = (0x1 << i);
            adc_write(0x08, 3, adc_mask);
        }

        for (int i=0;i<12;i++){
            uint16_t adc_mask = (0x1 << i);
            adc_write(0x08, 0, adc_mask);
        }

        adc_write(ADC_ADDR_SRCTRL, 0xC3, 0xFFF); //set to LSB first

        // defaults from Python
        uint16_t eye_monitor_width = 4;
        uint16_t init_adc_phase = 0;
        uint16_t ifcheck = 1;

        // load parameters from DCS Block Write
        eye_monitor_width   = dtcbuffer[0];             // -w
        init_adc_phase      = dtcbuffer[1];             // -p
        ifcheck             =  dtcbuffer[2];            // -ck
        chan_num    = (uint8_t) dtcbuffer[3];           // -c
        adc_num     = (uint8_t) dtcbuffer[4];           // -a
        channel_mask[0]     = (dtcbuffer[6]<<16)  +  dtcbuffer[5];     // -C
        channel_mask[1]     = (dtcbuffer[8]<<16)  +  dtcbuffer[7];      // -D
        channel_mask[2]     = (dtcbuffer[10]<<16) +  dtcbuffer[9];      // -E

        // correct for parameters out of allowed values
        if (eye_monitor_width > 7) eye_monitor_width = 7;
        if (init_adc_phase > 11) init_adc_phase = 0;

        //
        // start channel mapping
        if (chan_num >=0 && chan_num<96) {
            for (int i=0;i<96;i++) {
                if (channel_map[i]==chan_num) adc_num = i/8;
            }
        }

        // new function to replace util.py/CHANNELMASK
        if( adc_num > 0 && adc_num<12 ) {
            for (int i=0; i<8; i++) mask_channels(channel_map[8*adc_num+i]);
        }


        *(registers_1_addr + CRDCS_WRITE_TX) = CMDHEADER;
        *(registers_1_addr + CRDCS_WRITE_TX) = 2+(1+24+96+6+1);   // payload is 130 = 0x82
        *(registers_1_addr + CRDCS_WRITE_TX) = 0xC000 + proc_commandID;

        *(registers_1_addr + CRDCS_WRITE_TX) = eye_monitor_width;
        *(registers_1_addr + CRDCS_WRITE_TX) = ifcheck;

        //
        // start copy of uncommented sections of AUTOBITSLIP.C
        get_mapped_channels();

        uint8_t iteration = 0;
        uint16_t faulted_adc = 0;

        while (1)
        {
            faulted_adc = 0;

            digi_write(DG_ADDR_BITALIGN_RSETN, 0, 0);
            delayUs(8);
            digi_write(DG_ADDR_BITALIGN_RSETN, 1, 0);

            digi_write(DG_ADDR_SAMPLE,1,0);
            digi_write(DG_ADDR_LOOKBACK,1,0);

            digi_write(DG_ADDR_TRIGGER_MODE,0,0);
            digi_write(DG_ADDR_ENABLE_PULSER,1,0);

            uint16_t activeADC = 0;
            for (uint8_t i=0;i<12;i++){
                if ((mapped_channel_mask[i/4] >> ((i%4)*8)) & 0xff){
                    activeADC |= (((uint16_t)0x1) << i);
                }
            }

            //using pattern #9 (0x155/0x2aa) for alignment
            for (uint8_t i=0;i<12;i++){
                if (((0x1<<i) & ENABLED_ADCS) & activeADC) {
                    //fix all adc at phase = 3 (default 180 deg)
                    adc_write(ADC_ADDR_PHASE,init_adc_phase,(0x1<<i));
                    adc_write(ADC_ADDR_TESTIO,0x9,(0x1<<i));
                }
                else //turn off the channels not in use
                mapped_channel_mask[i/4] &= (~((uint32_t)0xff << ((i%4)*8)));
            }

            *(registers_1_addr + CRDCS_WRITE_TX) = init_adc_phase;


            //turn on pulser, read one word a time
            *(registers_0_addr + REG_ROC_FIFO_HOWMANY) = 1;
            *(registers_0_addr + REG_ROC_EWW_PULSER) = 1;


            //set minimum eye monitor width
            digi_write(DG_ADDR_BITALIGN_EWM_WIDTH, (uint16_t)eye_monitor_width,0);

            uint16_t active_ch[6] = {0};
            active_ch[0] = (uint16_t)(mapped_channel_mask[0] & 0xffff);
            active_ch[1] = (uint16_t)((mapped_channel_mask[0] >> 16) & 0xffff);
            active_ch[2] = (uint16_t)(mapped_channel_mask[1] & 0xffff);
            active_ch[3] = (uint16_t)((mapped_channel_mask[1] >> 16) & 0xffff);
            active_ch[4] = (uint16_t)(mapped_channel_mask[2] & 0xffff);
            active_ch[5] = (uint16_t)((mapped_channel_mask[2] >> 16) & 0xffff);

            digi_write(DG_ADDR_MASK1, active_ch[0], 1);
            digi_write(DG_ADDR_MASK2, active_ch[1], 1);
            digi_write(DG_ADDR_MASK3, active_ch[2], 1);
            digi_write(DG_ADDR_MASK1, active_ch[3], 2);
            digi_write(DG_ADDR_MASK2, active_ch[4], 2);
            digi_write(DG_ADDR_MASK3, active_ch[5], 2);

            for (uint8_t i = 0; i < 6; i++){
                digi_write(DG_ADDR_RX_CH_MASK1+i%3, active_ch[i], 1+i/3);
                *(registers_1_addr + CRDCS_WRITE_TX) = active_ch[i];
            }

            //start bit align, set corresponding channel's restart to 1, then back to 0 after 8 ticks
            digi_write(DG_ADDR_BITALIGN_RSTRT, 1, 0);
            delayUs(8);
            digi_write(DG_ADDR_BITALIGN_RSTRT, 0, 0);

            volatile uint16_t completion[6] = {0};
            volatile uint16_t error[6] = {0};

            //wait until all channels are completed; timeout after 30 secs
            for (uint8_t i=0; i<3; i++){
                hwdelay(50000000);//check every 1 second if is done
                uint8_t bitalign_done = 1;
                for (uint8_t j = 0; j < 6; j++){
                    completion[j] = digi_read(DG_ADDR_BITALIGN_CMP1+j%3, 1+j/3);
                    error[j] = digi_read(DG_ADDR_BITALIGN_ERR1+j%3, 1+j/3);
                    if ((completion[j] & active_ch[j]) != active_ch[j])
                    bitalign_done = 0;
                }

                if (bitalign_done) break;
            }

            for (uint8_t i=0; i<6; i++){

                *(registers_1_addr + CRDCS_WRITE_TX) = completion[i];
                *(registers_1_addr + CRDCS_WRITE_TX) = error[i];

                if ((~completion[i]) & 0x00ff)
                faulted_adc |= ((uint16_t)0x1 << (2*i));
                if ((~completion[i]) & 0xff00)
                faulted_adc |= ((uint16_t)0x1 << (2*i+1));
            }

            ///////////////////////////////////
            //  DOING BITSLIP                //
            ///////////////////////////////////

            //switch to pattern #1 for bitslip
            for (uint8_t i=0;i<12;i++){
                if ((0x1<<i) & ENABLED_ADCS) {
                    adc_write(ADC_ADDR_TESTIO,0x1,(0x1<<i));
                }
            }

            uint8_t bitslipstep[96];
            for (uint8_t ichan=0; ichan<96; ichan++) bitslipstep[ichan] = 0xff;

            volatile uint16_t bitstlip_done[6] = {0};

            for (uint8_t i=0; i<10; i++){
                hwdelay(50);

                digi_write(DG_ADDR_BSC_OPERATION_TYPE, 0, 0);
                digi_write(DG_ADDR_BITSLIP_STRT, 1, 0);
                delayUs(10);
                digi_write(DG_ADDR_BITSLIP_STRT, 0, 0);

                for (uint8_t j = 0; j < 6; j++)
                bitstlip_done[j] = digi_read(DG_ADDR_BITSLIP_DONE1+j%3, 1+j/3);

                for (uint8_t ichan=0; ichan<96; ichan++){
                    uint16_t this_chan_mask = (uint16_t) 0x1 << (ichan%16);
                    if (((bitstlip_done[ichan/16] & this_chan_mask) != 0) && (bitslipstep[ichan] == 0xff))
                    bitslipstep[ichan] = i;
                }
            }

            for (uint8_t i=0; i<6; i++){
                *(registers_1_addr + CRDCS_WRITE_TX) = bitstlip_done[i];

                if ((~bitstlip_done[i]) & 0x00ff)
                faulted_adc |= ((uint16_t)0x1 << (2*i));
                if ((~bitstlip_done[i]) & 0xff00)
                faulted_adc |= ((uint16_t)0x1 << (2*i+1));
            }

            for (uint8_t i=0; i<96; i++) {
                // NB: these are reported as single byte via serial
                *(registers_1_addr + CRDCS_WRITE_TX) = (uint8_t) bitslipstep[i];
            }


            ///////////////////////////////////
            // CHECK RESULT                  //
            ///////////////////////////////////

            // check with mixed frequency ADC
            uint16_t pattern_match[6] = {0};
            if (ifcheck){
                for (uint8_t i=0;i<12;i++){
                    if ((0x1<<i) & ENABLED_ADCS) {
                        adc_write(ADC_ADDR_TESTIO,0xC,(0x1<<i));
                    }
                }

                digi_write(DG_ADDR_BSC_OPERATION_TYPE, 1, 0);
                digi_write(DG_ADDR_BITSLIP_STRT, 1, 0);
                delayUs(10);
                digi_write(DG_ADDR_BITSLIP_STRT, 0, 0);

                for (uint8_t j = 0; j < 6; j++){
                    pattern_match[j] = digi_read(DG_ADDR_BSC_PATTERN_MATCH1+j%3, 1+j/3);
                    *(registers_1_addr + CRDCS_WRITE_TX) = pattern_match[j];

                    if ((pattern_match[j] & active_ch[j] & 0x00ff) != (active_ch[j] & 0x00ff))
                    faulted_adc |= ((uint16_t)0x1 << (2*j));
                    if ((pattern_match[j] & active_ch[j] & 0xff00) != (active_ch[j] & 0xff00))
                    faulted_adc |= ((uint16_t)0x1 << (2*j+1));
                }
            }
            else{
                for (uint8_t i=0;i<6;i++) *(registers_1_addr + CRDCS_WRITE_TX) = 0;
            }

            // ALLOW ONLY ONE ITERATION! Return faulted_adc status
            *(registers_1_addr + CRDCS_WRITE_TX) = faulted_adc;
            break;

            iteration ++;

            if (faulted_adc == 0) break;
            if (iteration == 6) break; //maximum: 3 trials at phase 0, 3 for faulted adc at different phase
            if (iteration == 3) init_adc_phase = (init_adc_phase+3)%12;
            if (iteration >= 3){
                for (uint8_t i=0; i<3; i++) mapped_channel_mask[i] = 0;

                for (uint8_t i=0; i<12; i++){
                    if (faulted_adc & ((uint16_t)0x1 << (i))){
                        mapped_channel_mask[i/4] |= ((uint32_t)0x000000ff)<<((i%4)*8);
                    }
                }
            }

        } //end while(1)

        for (uint8_t i=0;i<12;i++){
            if ((0x1<<i) & ENABLED_ADCS) {
                adc_write(ADC_ADDR_TESTIO,0x0,(0x1<<i));
            }
            //make sure find_alignment exits with tracking incoming data not ADC pattern
        }
        // return TWI control to fiber
        // *(registers_0_addr + REG_DIGIRW_SEL) = 0;

        *(registers_1_addr + CRDCS_WRITE_TX) = CMDTRAILER;

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x8000 + cmd_fail;
        break;


    case READDATA:
        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x4000 + cmd_fail;

        *(registers_0_addr + 0xEE) = 0x1;
        delayUs(1);
        *(registers_0_addr + 0xEE) = 0x0;

        uint16_t adc_mode;
        uint16_t tdc_mode;
        uint16_t num_lookback;
        uint32_t num_triggers;
        uint16_t num_samples;
        uint8_t enable_pulser;
        uint8_t marker_clock;
        uint8_t mode;
        uint8_t clock;

        /*
        // pass test values as in command
        // read -a 0 -t 0 -s 1 -l 8 -T 10 -m 3 -p 1 -C 0 -D 1400 -E 880000
        adc_mode = 0;
        tdc_mode = 0;
        num_samples = 1;
        num_lookback = 8;
        num_triggers = 10;
        marker_clock = 3;
        enable_pulser = 1;
        channel_mask[0] = 0x00000000;
        channel_mask[1] = 0x1400;
        channel_mask[2] = 0x88000000;
        */

        // load parameters - Vadim says to ignore "message" (-M) and "chan_num" (-c)
        // also "max_total_delay" (-d) is not used
        adc_mode       = dtcbuffer[0];                             // -a
        tdc_mode       = dtcbuffer[1];                             // -t
        num_lookback   = dtcbuffer[2];                             // -l
        num_samples    = dtcbuffer[3];                             // -s
        num_triggers   = (dtcbuffer[5]<<16)  +  dtcbuffer[4];      // -T
        channel_mask[0]= (dtcbuffer[7]<<16)  +  dtcbuffer[6];      // -C
        channel_mask[1]= (dtcbuffer[9]<<16)  +  dtcbuffer[8];      // -D
        channel_mask[2]= (dtcbuffer[11]<<16) +  dtcbuffer[10];     // -E
        enable_pulser  = (uint8_t) dtcbuffer[12];                  // -p
        marker_clock   = (uint8_t) dtcbuffer[13];                  // -m
        mode           = (uint8_t) dtcbuffer[14];
        clock          = (uint8_t) dtcbuffer[15];

        if (marker_clock & 0x1)
        *(registers_0_addr + REG_ROC_ENABLE_FIBER_CLOCK) = 1;
        else
        *(registers_0_addr + REG_ROC_ENABLE_FIBER_CLOCK) = 0;

        if (marker_clock & 0x2)
        *(registers_0_addr + REG_ROC_ENABLE_FIBER_MARKER) = 1;
        else
        *(registers_0_addr + REG_ROC_ENABLE_FIBER_MARKER) = 0;

        // give TWI control to uProc before calling DIGI_READ/WRITE or ADC/READ_WRITE
        //*(registers_0_addr + REG_DIGIRW_SEL) = 1;

        digi_write(DG_ADDR_ENABLE_PULSER,enable_pulser,0);
        if ((mode & 0x1) == 0x0){
            get_mapped_channels();
            uint32_t used_adcs = 0x0;
            for (int i=0;i<12;i++){
                uint32_t test_mask = (0xFF<<(8*(i%4)));
                if (mapped_channel_mask[i/4] & test_mask)
                used_adcs |= (0x1<<i);
            }
            //used_adcs = 0x800;
            for (uint8_t i=0;i<12;i++){
                if ((0x1<<i) & ENABLED_ADCS){
                    if (clock < 99){
                        //if ((0x1<<i) & used_adcs)
                        adc_write(ADC_ADDR_PHASE,clock,(0x1<<i));
                        adc_write(ADC_ADDR_TESTIO,adc_mode,(0x1<<i));
                    }else{
                        adc_write(ADC_ADDR_PHASE,adc_phases[i],(0x1<<i));
                        adc_write(ADC_ADDR_TESTIO,adc_mode,(0x1<<i));
                    }
                }

            }

            hvcal = 1;
            get_mapped_channels();

            // DISABLE CALIBRATION BEFORE ANY CHANGES TO SETTINGS
            digi_write(0x0F,0,0); // disable calibration

            digi_write(DG_ADDR_SAMPLE,num_samples,0);
            digi_write(DG_ADDR_LOOKBACK,num_lookback,0);
            digi_write(DG_ADDR_MASK1,(uint16_t) (mapped_channel_mask[0] & 0xFFFF), 1);
            digi_write(DG_ADDR_MASK2,(uint16_t) ((mapped_channel_mask[0] & 0xFFFF0000)>>16), 1);
            digi_write(DG_ADDR_MASK3,(uint16_t) (mapped_channel_mask[1] & 0xFFFF), 1);
            digi_write(DG_ADDR_MASK1,(uint16_t) ((mapped_channel_mask[1] & 0xFFFF0000)>>16), 2);
            digi_write(DG_ADDR_MASK2,(uint16_t) (mapped_channel_mask[2] & 0xFFFF), 2);
            digi_write(DG_ADDR_MASK3,(uint16_t) ((mapped_channel_mask[2] & 0xFFFF0000)>>16), 2);
            digi_write(DG_ADDR_TRIGGER_MODE,tdc_mode,0);
            digi_write(DG_ADDR_ENABLE_PULSER,enable_pulser,0);

            *(registers_0_addr + REG_ROC_EWW_PULSER) = 0;

            *(registers_0_addr + REG_ROC_FIFO_HOWMANY) = num_samples;

            if ((mapped_channel_mask[2]!=0)||((mapped_channel_mask[1]>>16)!=0))
            hvcal = 2;

            num_samples = digi_read(DG_ADDR_SAMPLE, hvcal);
            enable_pulser = digi_read(DG_ADDR_ENABLE_PULSER, hvcal);
        }

        delayUs(10000);

        if ((mode & 0x1) == 0x0){
            // reset fifo
            resetFIFO();
            resetFIFO();
            delayUs(10000);
            *(registers_0_addr + REG_ROC_EWW_PULSER) = 1;


            digi_write(0x0F,enable_pulser,0); // enable calibration IF running internal pulser
            /*    Vadim says to ignore this
            readout_obloc = 0;
            readout_maxDelay = max_total_delay*50;
            readout_mode = mode;
            readout_wordsPerTrigger = 8;//NUMTDCWORDS + 4*num_samples;
            readout_numTriggers = num_triggers;
            readout_totalTriggers = 0;

            readout_noUARTflag = 0;
            */
        }

        // Vadim says to ignore the rest of READDATACMDID
        /*
    } else if (commandID == SETPREAMPGAIN){
        uint16_t channel = readU16fromBytes(&buffer[4]);
        uint16_t fiber_value = readU16fromBytes(&buffer[6]);

        setPreampGain(channel, fiber_value);

        outBuffer[bufcount++] = SETPREAMPGAIN;
        bufWrite(outBuffer, &bufcount, 4, 2);
        bufWrite(outBuffer, &bufcount, channel, 2);
        bufWrite(outBuffer, &bufcount, fiber_value, 2);
        outBufSend(g_uart, outBuffer, bufcount);

        // Set preamp threshold
    }else if (commandID == SETPREAMPTHRESHOLD){
        uint16_t channel = readU16fromBytes(&buffer[4]);

        uint16_t fiber_value = readU16fromBytes(&buffer[6]);

        setPreampThreshold(channel, fiber_value);

        outBuffer[bufcount++] = SETPREAMPTHRESHOLD;
        bufWrite(outBuffer, &bufcount, 4, 2);
        bufWrite(outBuffer, &bufcount, channel, 2);
        bufWrite(outBuffer, &bufcount, fiber_value, 2);
        outBufSend(g_uart, outBuffer, bufcount);
        */
        // return TWI control to fiber
        //*(registers_0_addr + REG_DIGIRW_SEL) = 0;

        *(registers_1_addr + CRDCS_WRITE_TX) = CMDHEADER;
        *(registers_1_addr + CRDCS_WRITE_TX) = 20;
        *(registers_1_addr + CRDCS_WRITE_TX) = 0xC000 + proc_commandID;
        *(registers_1_addr + CRDCS_WRITE_TX) = adc_mode;
        *(registers_1_addr + CRDCS_WRITE_TX) = tdc_mode;
        *(registers_1_addr + CRDCS_WRITE_TX) = num_lookback;
        *(registers_1_addr + CRDCS_WRITE_TX) = num_samples;
        *(registers_1_addr + CRDCS_WRITE_TX) = (num_triggers & 0xFFFF);
        *(registers_1_addr + CRDCS_WRITE_TX) = (num_triggers & 0xFFFF0000)>>16;
        *(registers_1_addr + CRDCS_WRITE_TX) = (channel_mask[0] & 0xFFFF);
        *(registers_1_addr + CRDCS_WRITE_TX) = (channel_mask[0] & 0xFFFF0000)>>16;
        *(registers_1_addr + CRDCS_WRITE_TX) = (channel_mask[1] & 0xFFFF);
        *(registers_1_addr + CRDCS_WRITE_TX) = (channel_mask[1] & 0xFFFF0000)>>16;
        *(registers_1_addr + CRDCS_WRITE_TX) = (channel_mask[2] & 0xFFFF);
        *(registers_1_addr + CRDCS_WRITE_TX) = (channel_mask[2] & 0xFFFF0000)>>16;
        *(registers_1_addr + CRDCS_WRITE_TX) = enable_pulser;
        *(registers_1_addr + CRDCS_WRITE_TX) = marker_clock;
        *(registers_1_addr + CRDCS_WRITE_TX) = mode;
        *(registers_1_addr + CRDCS_WRITE_TX) = clock;
        *(registers_1_addr + CRDCS_WRITE_TX) = digi_read(DG_ADDR_MASK1,hvcal);
        *(registers_1_addr + CRDCS_WRITE_TX) = digi_read(DG_ADDR_MASK2,hvcal);
        *(registers_1_addr + CRDCS_WRITE_TX) = digi_read(DG_ADDR_MASK3,hvcal);
        *(registers_1_addr + CRDCS_WRITE_TX) = digi_read(DG_ADDR_ENABLE_PULSER,hvcal);
        *(registers_1_addr + CRDCS_WRITE_TX) = CMDTRAILER;

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x8000 + cmd_fail;

        break;


        // set PREAMP GAINS
    case PREAMPGAIN:

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x4000 + cmd_fail;

        /*
        // for testing by hand
        chan_num  = 1;
        fiber_value = 370;   // N.B. Expect that float to integer conversion has already happened!
        preamp_type = 1;
        */

        chan_num    = (uint8_t) dtcbuffer[0];     // -c
        fiber_value =           dtcbuffer[1];     // -d
        preamp_type =           dtcbuffer[2];     // -hv

        if (preamp_type == 1)
        chan_num = chan_num + 96;

        setPreampGain(chan_num, fiber_value);

        *(registers_1_addr + CRDCS_WRITE_TX) = CMDHEADER;
        *(registers_1_addr + CRDCS_WRITE_TX) = 3;
        *(registers_1_addr + CRDCS_WRITE_TX) = 0xC000 + proc_commandID;
        *(registers_1_addr + CRDCS_WRITE_TX) = chan_num;
        *(registers_1_addr + CRDCS_WRITE_TX) = fiber_value;
        *(registers_1_addr + CRDCS_WRITE_TX) = preamp_type;
        *(registers_1_addr + CRDCS_WRITE_TX) = CMDTRAILER;

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x8000 + cmd_fail;

        break;


        // set PREAMP THRESHOLD
    case PREAMPTHRESH:

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x4000 + cmd_fail;

        // for testing by hand
        /*
        chan_num  = 1;
        fiber_value = 450;   // N.B. Expect that float to integer conversion has already happened!
        preamp_type = 1;
        */

        chan_num    = (uint8_t) dtcbuffer[0];     // -c
        fiber_value =           dtcbuffer[1];     // -d
        preamp_type =           dtcbuffer[2];     // -hv

        if (preamp_type == 1)
        chan_num = chan_num + 96;

        setPreampThreshold(chan_num, fiber_value);

        *(registers_1_addr + CRDCS_WRITE_TX) = CMDHEADER;
        *(registers_1_addr + CRDCS_WRITE_TX) = 3;
        *(registers_1_addr + CRDCS_WRITE_TX) = 0xC000 + proc_commandID;
        *(registers_1_addr + CRDCS_WRITE_TX) = chan_num;
        *(registers_1_addr + CRDCS_WRITE_TX) = fiber_value;
        *(registers_1_addr + CRDCS_WRITE_TX) = preamp_type;
        *(registers_1_addr + CRDCS_WRITE_TX) = CMDTRAILER;

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x8000 + cmd_fail;

        break;


    case PULSERON:

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x4000 + cmd_fail;

        // initialize as in Python defaults:
        // - ignore oddoreven and pulser_odd (unused)
        // - ignore definition of pulserDelay using the frequency parameter
        uint8_t chan_mask = 16;
        uint16_t dutyCycle = 10;
        uint32_t pulserDelay = 1000;

        chan_mask   = (uint8_t) dtcbuffer[0];   // -C
        dutyCycle   =           dtcbuffer[1];   // -y
        pulserDelay = (dtcbuffer[3]<<16)  +  dtcbuffer[2];   // -d  or  integer

        for (uint8_t i = 0; i < 16; i++) {
            MCP_pinWrite(&preampMCP[MCPCALIB], i + 1, 0);
        }

        for (uint8_t i = 0; i < 8; i++) {
            if ((0x1 << i) & chan_mask) {
                MCP_pinWrite(&preampMCP[MCPCALIB], calpulse_chanmap[i], 1);
            }
        }

        //granularity is clock period=25ns -- period is (gr+1)*1000=50us
        //PWM_PERIOD = PWM_GRANULARITY * (period + 1) = 25 *1000 = 25us
        PWM_init(&g_pwm, COREPWM_BASE_ADDR, 1, pulserDelay);
        PWM_set_duty_cycle(&g_pwm, PWM_1, dutyCycle); //duty cycle is 4 x 25 = 100ns

        PWM_enable(&g_pwm, PWM_1);

        // write output for BLOCK_READ
        *(registers_1_addr + CRDCS_WRITE_TX) = CMDHEADER;
        *(registers_1_addr + CRDCS_WRITE_TX) = 4;
        *(registers_1_addr + CRDCS_WRITE_TX) = 0xC000 + proc_commandID;
        *(registers_1_addr + CRDCS_WRITE_TX) = chan_mask;
        *(registers_1_addr + CRDCS_WRITE_TX) = dutyCycle;
        *(registers_1_addr + CRDCS_WRITE_TX) = (pulserDelay & 0xFFFF);
        *(registers_1_addr + CRDCS_WRITE_TX) = (pulserDelay & 0xFFFF0000)>> 16;
        *(registers_1_addr + CRDCS_WRITE_TX) = CMDTRAILER;

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x8000 + cmd_fail;

        break;


    case PULSEROFF:

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x4000 + cmd_fail;

        PWM_disable(&g_pwm, PWM_1);

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x8000 + cmd_fail;

        break;


    case MEASURETHRESH:

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x4000 + cmd_fail;

        // retrieve the parameters passed via BLOCK_WRITE
        channel_mask[0] = (dtcbuffer[1]<<16)  +  dtcbuffer[0];     // -C
        channel_mask[1] = (dtcbuffer[3]<<16)  +  dtcbuffer[2];     // -D
        channel_mask[2] = (dtcbuffer[5]<<16)  +  dtcbuffer[4];     // -E

        // this returns MAPPED_CHANNEL_MASK
        get_mapped_channels();

        // give TWI control to uProc before calling DIGI_READ/WRITE or ADC/READ_WRITE
        //*(registers_0_addr + REG_DIGIRW_SEL) = 1;

        //enable pulser as "readstrawcmd" does
        digi_write(DG_ADDR_ENABLE_PULSER, 1, 0);

        uint16_t threshold_array[288];
        for (uint16_t i = 0; i < 288; i++)
        threshold_array[i] = 0xFFFF;

        for (uint8_t ihvcal = 1; ihvcal < 3; ihvcal++) {
            for (uint8_t k = (48 * (ihvcal - 1)); k < 48 * ihvcal; k++) {
                uint8_t condition = 0;
                uint8_t straw_num = channel_map[k];
                if (ihvcal == 1)
                condition = ((k < 32
                && ((0x1 << k) & mapped_channel_mask[0]))
                || (k >= 32
                && ((0x1 << (k - 32))
                & mapped_channel_mask[1])));
                else if (ihvcal == 2)
                condition = ((k < 64
                && ((0x1 << (k - 32)) & mapped_channel_mask[1]))
                || (k >= 64
                && ((0x1 << (k - 64))
                & mapped_channel_mask[2])));

                if (condition) {
                    uint16_t gain_cal[3] = { 0,
                    default_gains_cal[straw_num],
                    default_gains_cal[straw_num] };
                    uint16_t gain_hv[3] = { default_gains_hv[straw_num], 0,
                    default_gains_hv[straw_num] };
                    //first zero cal, then hv, then both to default

                    digi_write(DG_ADDR_SELECTSMA, k % 48, ihvcal);
                    //select channel
                    for (uint8_t i = 0; i < 3; i++) {
                        setPreampGain(straw_num, gain_cal[i]);
                        setPreampGain(straw_num + 96, gain_hv[i]);
                        hwdelay(500000); //wait for 10ms gain to reach written value and for SMA to settle

                        digi_write(DG_ADDR_SMARDREQ, 1, ihvcal);
                        delayUs(5); //write READREQ to 1 and freeze SMA module

                        threshold_array[96 * i + straw_num] = digi_read(DG_ADDR_SMADATA, ihvcal);
                        digi_write(DG_ADDR_SMARDREQ, 0, ihvcal); //unfreeze SMA module
                    }
                }
            }
        }
        // return TWI control to fiber
        //*(registers_0_addr + REG_DIGIRW_SEL) = 0;

        // write output for BLOCK_READ
        *(registers_1_addr + CRDCS_WRITE_TX) = CMDHEADER;
        *(registers_1_addr + CRDCS_WRITE_TX) = 288;
        *(registers_1_addr + CRDCS_WRITE_TX) = 0xC000 + proc_commandID;
        for (uint16_t i = 0; i < 288; i++) {
            *(registers_1_addr + CRDCS_WRITE_TX) = threshold_array[i];
        }
        *(registers_1_addr + CRDCS_WRITE_TX) = CMDTRAILER;

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x8000 + cmd_fail;

        break;


    case READRATES:

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x4000 + cmd_fail;

        // initialize as in Python defaults
        uint16_t lookback_number  = 100;
        uint16_t samples_number   = 10;

        // retrieve the parameters passed via BLOCK_WRITE
        lookback_number = dtcbuffer[0];                            // -d
        samples_number  = dtcbuffer[1];                            // -s
        channel_mask[0] = (dtcbuffer[3]<<16)  +  dtcbuffer[2];     // -C
        channel_mask[1] = (dtcbuffer[5]<<16)  +  dtcbuffer[4];     // -D
        channel_mask[2] = (dtcbuffer[7]<<16)  +  dtcbuffer[6];     // -E

        // MUST initialize GET_RATES outputs!
        uint32_t total_time_counts[2] = {0};
        uint32_t total_hv[96] = {0};
        uint32_t total_cal[96] = {0};
        uint32_t total_coinc[96] = {0};
        uint32_t timecounts;

        // give TWI control to uProc before calling DIGI_READ/WRITE or ADC/READ_WRITE
        *(registers_0_addr + REG_DIGIRW_SEL) = 1;

        get_rates(lookback_number,samples_number,0, &timecounts, total_hv, total_cal, total_coinc, total_time_counts);

        // return TWI control to fiber
        *(registers_0_addr + REG_DIGIRW_SEL) = 0;

        // write output for BLOCK_READ
        *(registers_1_addr + CRDCS_WRITE_TX) = CMDHEADER;
        *(registers_1_addr + CRDCS_WRITE_TX) = 2*290;
        *(registers_1_addr + CRDCS_WRITE_TX) = 0xC000 + proc_commandID;
        for (uint16_t i=0; i<96; i++) {
            *(registers_1_addr + CRDCS_WRITE_TX) =  (total_hv[i] & 0xFFFF);
            *(registers_1_addr + CRDCS_WRITE_TX) =  (total_hv[i] & 0xFFFF0000)>>16;
            *(registers_1_addr + CRDCS_WRITE_TX) =  (total_cal[i] & 0xFFFF);
            *(registers_1_addr + CRDCS_WRITE_TX) =  (total_cal[i] & 0xFFFF0000)>>16;
            *(registers_1_addr + CRDCS_WRITE_TX) =  (total_coinc[i] & 0xFFFF);
            *(registers_1_addr + CRDCS_WRITE_TX) =  (total_coinc[i] & 0xFFFF0000)>>16;
        }
        *(registers_1_addr + CRDCS_WRITE_TX) = (total_time_counts[0] & 0xFFFF);
        *(registers_1_addr + CRDCS_WRITE_TX) = (total_time_counts[0] & 0xFFFF0000)>>16;
        *(registers_1_addr + CRDCS_WRITE_TX) = (total_time_counts[1] & 0xFFFF);
        *(registers_1_addr + CRDCS_WRITE_TX) = (total_time_counts[1] & 0xFFFF0000)>>16;
        *(registers_1_addr + CRDCS_WRITE_TX) = CMDTRAILER;

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x8000 + cmd_fail;

        break;


    case READGITREV:

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x4000 + cmd_fail;

        fibercount = 0;
        fiberBuffer[fibercount++] = CMDHEADER;

        // save index to overwrite and fill payload size with temporary value
        fibercount_place_holder = fibercount;
        fiberBuffer[fibercount++] = fibercount;

        fiberBuffer[fibercount++] = 0xC000 + proc_commandID;


        for (uint8_t i = 0; i < sizeof(LAST_GIT_REV)-1; i++){
            fiberBuffer[fibercount++] = LAST_GIT_REV[i];
        }

        fiberBuffer[fibercount++] = CMDTRAILER;

        // overwrite final payload size value
        if (fibercount > 4) {
            fiberBuffer[fibercount_place_holder] =  fibercount - 4;
        } else {
            fiberBuffer[fibercount_place_holder] = 1;
        }

        // pass FIBERBUFFER to output FIFO
        for (uint8_t ib = 0; ib < fibercount; ib++) {
            *(registers_1_addr + CRDCS_WRITE_TX) = fiberBuffer[ib];
        }

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x8000 + cmd_fail;

        break;


    case READILP:

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x4000 + cmd_fail;

        *(registers_1_addr + CRDCS_WRITE_TX) = CMDHEADER;
        // payload word
        *(registers_1_addr + CRDCS_WRITE_TX) = 4;
        // CMD ID
        *(registers_1_addr + CRDCS_WRITE_TX) = 0xC000 + proc_commandID;

        // payload
        ilp22qs_init();
        uint8_t ret = ilps22qs_id_get();
        *(registers_1_addr + CRDCS_WRITE_TX) = ret;

        ilps22qs_all_sources_t all_sources;
        ilps22qs_all_sources_get(&all_sources);
        ilps22qs_md_t md;
        md.odr = ILPS22QS_4Hz;
        md.avg = ILPS22QS_16_AVG;
        md.lpf = ILPS22QS_LPF_ODR_DIV_4;
        md.fs = ILPS22QS_4060hPa;
        ilps22qs_data_t data;
        ilps22qs_data_get(&md, &data);
        *(registers_1_addr + CRDCS_WRITE_TX) = data.heat.raw;
        *(registers_1_addr + CRDCS_WRITE_TX) = (data.pressure.raw & 0xFFFF);
        *(registers_1_addr + CRDCS_WRITE_TX) = (data.pressure.raw & 0xFFFF0000)>>16;

        //trailer
        *(registers_1_addr + CRDCS_WRITE_TX) = CMDTRAILER;

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x8000 + cmd_fail;

        break;


    case GETKEY:
        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x4000 + cmd_fail;

        // header
        *(registers_1_addr + CRDCS_WRITE_TX) = CMDHEADER;
        // payload word
        *(registers_1_addr + CRDCS_WRITE_TX) = 4;
        // CMD ID
        *(registers_1_addr + CRDCS_WRITE_TX) = 0xC000 + proc_commandID;
        // payload of diagnostic data

        uint16_t key_temp = ADC124S051_read(&g_spi[2], 0, 1);
        uint16_t v2p5 = ADC124S051_read(&g_spi[2], 0, 3);
        uint16_t v5p1 = ADC124S051_read(&g_spi[2], 0, 0);
        uint16_t dcdctemp = ADC124S051_read(&g_spi[2], 0, 2);

        *(registers_1_addr + CRDCS_WRITE_TX) = key_temp;
        *(registers_1_addr + CRDCS_WRITE_TX) = v2p5;
        *(registers_1_addr + CRDCS_WRITE_TX) = v5p1;
        *(registers_1_addr + CRDCS_WRITE_TX) = dcdctemp;

        //trailer
        *(registers_1_addr + CRDCS_WRITE_TX) = CMDTRAILER;

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x8000 + cmd_fail;

        break;


    case WRITEPREAMP:
        // set gains and thresholds for all 96 CAL&HV channels
        // expected order is: 96xgain CAL, 96xgain HV, 96xthres CAL, 96xthres HV

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x4000 + cmd_fail;

        for (uint8_t i=0;i<96;i++) {
            setPreampGain(i, dtcbuffer[i]);
            setPreampGain(i+96,dtcbuffer[i+96]);
            setPreampThreshold(i,dtcbuffer[i+2*96]);
            setPreampThreshold(i+96,dtcbuffer[i+3*96]);
        }

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x8000 + cmd_fail;

        break;


    case WRITECALDAC:

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x4000 + cmd_fail;

        // assume that CHAN_MASK and FIBER_VALUE parameters are derived from other Python command parameters as:
        // 1) if (channel >=0) chan_mask |= (0x1 << channel); where "channel" is passed by -c option
        // 2) if (fvalue >=0)  fiber_value = fvalue/3.3 * 1023; where "fvalue" is passed by  -v option
        //chan_mask      =  (uint8_t)dtcbuffer[0];   // -C
        chby8_mask     =  (uint8_t)dtcbuffer[0];   // -C
        fiber_value    =           dtcbuffer[1];   // -d

        for (uint8_t i = 0; i < 8; i++) {
            //if (chan_mask & (0x1 << i)) {
                if (chby8_mask & (0x1 << i)) {
                    if (i < 4)
                    LTC2634_write(&caldac0, i, fiber_value);
                    else
                    LTC2634_write(&caldac1, i - 4, fiber_value);
                }
            }

            // write copy of inputs as output for BLOCK_READ
            *(registers_1_addr + CRDCS_WRITE_TX) = CMDHEADER;
            *(registers_1_addr + CRDCS_WRITE_TX) = 2;
            *(registers_1_addr + CRDCS_WRITE_TX) = 0xC000 + proc_commandID;
            //*(registers_1_addr + CRDCS_WRITE_TX) = chan_mask;
            *(registers_1_addr + CRDCS_WRITE_TX) = chby8_mask;
            *(registers_1_addr + CRDCS_WRITE_TX) = fiber_value;
            *(registers_1_addr + CRDCS_WRITE_TX) = CMDTRAILER;

            // update CMD_STATUS
            *(registers_1_addr + CRDCS_CMD_STATUS) = 0x8000 + cmd_fail;

            break;


        case READPREAMP:

            // update CMD_STATUS
            *(registers_1_addr + CRDCS_CMD_STATUS) = 0x4000 + cmd_fail;

            // pass channel number
            chan_num   = (uint8_t) dtcbuffer[0];   // -c

            if (chan_num >= 0 && chan_num < 96) {

                *(registers_1_addr + CRDCS_WRITE_TX) = CMDHEADER;
                *(registers_1_addr + CRDCS_WRITE_TX) = 4;
                *(registers_1_addr + CRDCS_WRITE_TX) = 0xC000 + proc_commandID;
                *(registers_1_addr + CRDCS_WRITE_TX) = default_gains_cal[chan_num];
                *(registers_1_addr + CRDCS_WRITE_TX) = default_gains_hv[chan_num];
                *(registers_1_addr + CRDCS_WRITE_TX) = default_threshs_cal[chan_num];
                *(registers_1_addr + CRDCS_WRITE_TX) = default_threshs_hv[chan_num];
                *(registers_1_addr + CRDCS_WRITE_TX) = CMDTRAILER;
            }

            else {

                *(registers_1_addr + CRDCS_WRITE_TX) = CMDHEADER;
                *(registers_1_addr + CRDCS_WRITE_TX) = 384;
                *(registers_1_addr + CRDCS_WRITE_TX) = 0xC000 + proc_commandID;

                for (uint8_t ic = 0; ic < 96; ic++) {
                    *(registers_1_addr + CRDCS_WRITE_TX) = default_gains_cal[ic];
                    *(registers_1_addr + CRDCS_WRITE_TX) = default_gains_hv[ic];
                    *(registers_1_addr + CRDCS_WRITE_TX) = default_threshs_cal[ic];
                    *(registers_1_addr + CRDCS_WRITE_TX) = default_threshs_hv[ic];
                }
                *(registers_1_addr + CRDCS_WRITE_TX) = CMDTRAILER;
            }

            // update CMD_STATUS
            *(registers_1_addr + CRDCS_CMD_STATUS) = 0x8000 + cmd_fail;

            break;


        case INITBYFIBER:

            // update CMD_STATUS
            *(registers_1_addr + CRDCS_CMD_STATUS) = 0x4000 + cmd_fail;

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

            *(registers_1_addr + CRDCS_WRITE_TX) = CMDHEADER;
            *(registers_1_addr + CRDCS_WRITE_TX) = 2;
            *(registers_1_addr + CRDCS_WRITE_TX) = 0xC000 + proc_commandID;
            *(registers_1_addr + CRDCS_WRITE_TX) = calerr;
            *(registers_1_addr + CRDCS_WRITE_TX) = hverr;
            *(registers_1_addr + CRDCS_WRITE_TX) = CMDTRAILER;

            // update CMD_STATUS
            *(registers_1_addr + CRDCS_CMD_STATUS) = 0x8000 + cmd_fail;

            break;


            // write to DCS_TX Buffer data as in RS485_ID_CMD
        case GETPANELID:

            // update CMD_STATUS
            *(registers_1_addr + CRDCS_CMD_STATUS) = 0x4000 + cmd_fail;

            uint8_t nvmadmin[4] = {0x00};
            uint8_t text[280] = {0x0};
            SYS_secure_nvm_read(PANELNVMADDRESS, 0, &nvmadmin[0], text, 252u, 0);

            uint16_t reply = (text[1] << 8) | text[0];


            // fill DCS_RX_BUFFER
            *(registers_1_addr + CRDCS_WRITE_TX) = CMDHEADER;
            *(registers_1_addr + CRDCS_WRITE_TX) = 1;
            *(registers_1_addr + CRDCS_WRITE_TX) = 0xC000 + proc_commandID;
            *(registers_1_addr + CRDCS_WRITE_TX) = reply;
            *(registers_1_addr + CRDCS_WRITE_TX) = CMDTRAILER;

            // update CMD_STATUS
            *(registers_1_addr + CRDCS_CMD_STATUS) = 0x8000 + cmd_fail;

            break;


        case REMOTEPROG:   // ROC remote programming

            // update CMD_STATUS
            *(registers_1_addr + CRDCS_CMD_STATUS) = 0x4000 + cmd_fail;

            // reset PROG_RETURN variable;
            *(registers_1_addr + CRCDS_PROG_RETURN) = 0;

            // read ACTION from first 16-bit word
            progr_action = dtcbuffer[0];

            // set variable PROGR_PARAM_1 from second and third 16-bit word of BLOCK_WRITE
            progr_param_1 = (dtcbuffer[2]<<16) + dtcbuffer[1];

            // set variable PROGR_PARAM_2 from fourth and fifth 16-bit word of BLOCK_WRITE
            progr_param_2 = (dtcbuffer[4]<<16) + dtcbuffer[3];

            uint32_t startAddr  = 0;
            uint32_t nBytes     = 0;
            uint32_t nWords     = 0;
            uint32_t fileSizeinbyte = 0;
            uint32_t spiaddr_or_idx = 0;
            uint16_t nImages    = 0;
            uint16_t failMask   = 0;
            uint16_t failCount  = 0;
            uint8_t  cmd        = 0;
            uint8_t  manufacturer_id;
            uint8_t  device_id;
            uint8_t  iap_status = 0xFF;

            uint32_t erase_address = 0;
            uint32_t erase_count=0;

            // FLASH_READ_BUF contains words read from FLASH: max number is 254*2
            uint16_t flash_read_buf[512] = {0};
            // FLASH_WRITE_BUF contains words to write to FLASH as uint8_t: max number is 1024 (1KB)
            uint8_t flash_write_buf[1024] = {0};
            // DIR_BUFFER contains starting address for up to 16 images written to FLASH (see FLASH_MAP file)
            // Is is filled starting with the sixth word of BLOCK_WRITE
            uint32_t dir_buffer[16] = {0};

            //clear_iap_data_buffer();

            // start responding to Remote Programming ACTIONS
            switch (progr_action) {

            case 1:
                //execute_bitstream_authenticate(rindex);
                break;

            case 2:
                //execute_iap_image_authenticate(rindex);
                break;

            case 3:
                startAddr       = progr_param_1;
                fileSizeinbyte  = progr_param_2;

                FLASH_init();

                FLASH_global_unprotect();
                FLASH_read_device_id
                (
                &manufacturer_id,
                &device_id
                );

                uint32_t file_size_in_blocks = 1 + fileSizeinbyte / 65536;
                erase_address = startAddr; //only erase starting at  address
                for(erase_count = 0;erase_count<file_size_in_blocks;erase_count++)
                {
                    FLASH_erase_64k_block(erase_address);
                    delay1(100000);
                    erase_address+=0x10000;
                }
                break;

            case 4:
                cmd             = IAP_PROGRAM_BY_SPIIDX_CMD;
                spiaddr_or_idx  = progr_param_1;

                iap_status = SYS_iap_service(cmd, spiaddr_or_idx);

                // see CoreSysServices_PF/core_sysservices_pf.h  for meaning of STATUS word
                *(registers_1_addr + CRCDS_PROG_RETURN) = iap_status;
                break;

            case 5:
                cmd             = IAP_PROGRAM_BY_SPIADDR_CMD;
                spiaddr_or_idx  = progr_param_1;

                iap_status = SYS_iap_service(cmd, spiaddr_or_idx);

                // see CoreSysServices_PF/core_sysservices_pf.h  for meaning of STATUS word
                *(registers_1_addr + CRCDS_PROG_RETURN) = iap_status;
                break;

            case 6:
                cmd = IAP_AUTOUPDATE_CMD;

                iap_status = SYS_iap_service(cmd, spiaddr_or_idx);

                // see CoreSysServices_PF/core_sysservices_pf.h  for meaning of STATUS word
                *(registers_1_addr + CRCDS_PROG_RETURN) = iap_status;
                break;

            case 7:
                startAddr   = progr_param_1;    // start reading address
                nBytes      = progr_param_2;    // no. of bytes to read from SPI
                //                if (nWords>=255) nWords = 254;  // maximum allowed number of words to be read from FLASH

                list_flash_dir_fiber(startAddr, nBytes, flash_read_buf);

                // fill up payload
                *(registers_1_addr + CRDCS_WRITE_TX) = CMDHEADER;
                *(registers_1_addr + CRDCS_WRITE_TX) = nBytes/2;  // two consecutive 8-bit words from FLASH are packed in one 16-bit word
                *(registers_1_addr + CRDCS_WRITE_TX) = 0xC000 + proc_commandID;
                for (uint16_t i = 0; i < nBytes/2; i++) {
                    *(registers_1_addr + CRDCS_WRITE_TX) = flash_read_buf[i];
                }
                *(registers_1_addr + CRDCS_WRITE_TX) = CMDTRAILER;

                break;

            case 8:
                startAddr = progr_param_1;  // start writing address
                nWords    = progr_param_2;  // no. of payload programming words: each encodes two 8-bit for the FLASH
                for (int i=0;i<nWords;i++) {
                    flash_write_buf[i*2]    = (uint8_t) (dtcbuffer[i+5] & 0XFF);
                    flash_write_buf[i*2+1]  = (uint8_t) (dtcbuffer[i+5] >>8);
                }

                *(registers_1_addr + CRCDS_PROG_RETURN) = 0xFFFF;  // this is set to all 1's and overwritten later

                load_spi_flash_at_address_fiber(startAddr, flash_write_buf, &failMask); //this loads a single image at address index

                // "failMask" is an 8-bit mask returning 1 if the Nth subblock written to FLASH fails verification
                // A sub-block is a write of 128B to FLASH
                *(registers_1_addr + CRCDS_PROG_RETURN) = failMask;
                break;

            case 9:
                nImages = (uint16_t) progr_param_1;  // no of images pointer to write to SPI directory
                // each image pointer (max 16) is a 32-bit word
                for (int i=0;i<16;i++) {
                    dir_buffer[i] = (dtcbuffer[2*i+6]<<16) + dtcbuffer[2*i+5];
                }

                write_flash_directory_fiber(nImages, dir_buffer, &failCount);

                // failCount increases by 1 for every DIR_BUFFER word that is not validated
                *(registers_1_addr + CRCDS_PROG_RETURN) = failCount;
                break;

            default:
                break;
            }

            // update CMD_STATUS
            *(registers_1_addr + CRDCS_CMD_STATUS) = 0x8000 + cmd_fail;

            break;


        case DIGIPROG:   // digi REMOTE PROGRAMMING

            // read which DIGI from first 16-bit word
            which_digi   =  dtcbuffer[0];
            // read ACTION from second 16-bit word
            progr_action = dtcbuffer[1];

            uint8_t actionCodes[7] = {
                DP_DEVICE_INFO_ACTION_CODE,
                DP_READ_IDCODE_ACTION_CODE,
                DP_ERASE_ACTION_CODE,
                DP_PROGRAM_ACTION_CODE,
                DP_VERIFY_ACTION_CODE,
                DP_ENC_DATA_AUTHENTICATION_ACTION_CODE,
                DP_VERIFY_DIGEST_ACTION_CODE };

            Action_code = actionCodes[progr_action];
            device_family = G5M_DEVICE_FAMILY;
            UseUART = 0;

            g_pro_spi = (which_digi == 0 ? g_cal_pro_spi : g_hv_pro_spi);

            // dpalg.c/dp_top(): initializes start/end of page addresses, initializes and fills "device_ID" and "device_rev", flushes spi_buffers
            //                   and calls dp5Galg.c/dp_top_g5m() -> dp_G5M_perform_action()
            //dp_top();
            dp_init_com_vars();
            dp_init_vars();
            dp_G5M_read_idcode();

            // from dpG5alg.c/dp_top_g5m BEFORE calling "dp_G5M_perform_action();"
            dp_G5M_init_vars();
            dp_G5M_check_action();

            // start responding to Remote Programming ACTIONS
            switch (Action_code) {

            case DP_DEVICE_INFO_ACTION_CODE:  // action 0
                // update CMD_STATUS
                *(registers_1_addr + CRDCS_CMD_STATUS) = 0x4000 + cmd_fail;

                dp_G5M_device_info_action();
                // return data called by dpG5alg.c/dp_G5M_device_info_action()
                *(registers_1_addr + CRDCS_WRITE_TX) = CMDHEADER;
                *(registers_1_addr + CRDCS_WRITE_TX) = 3+4+30+2+2+80+16+16;
                *(registers_1_addr + CRDCS_WRITE_TX) = 0xC000 + proc_commandID;
                *(registers_1_addr + CRDCS_WRITE_TX) = which_digi;
                *(registers_1_addr + CRDCS_WRITE_TX) = progr_action;
                *(registers_1_addr + CRDCS_WRITE_TX) = error_code;

                // first 4 SPI_OUTPUT_FIBER_BUFFER bytes filled by dpG5alg.c/dp_G5M_read_user_code()
                for (int i=0; i<4; i++) { // "SILSIG:"
                    *(registers_1_addr + CRDCS_WRITE_TX) = spi_output_fiber_buffer[i];
                }
                // first 3x16 bytes filled by "dp_G5M_read_shared_buffer(3u)" called in dpG5alg.c/dp_G5M_read_design_info()
                for (int i=2; i<32; i++) { // "Design Name:"   after translating hex->dec->char:  CortexM1_Subsystem
                    *(registers_1_addr + CRDCS_WRITE_TX) = G5M_shared_fiber_buf[i];
                }
                for (int i=0; i<2; i++) {  // "Checksum:"
                    *(registers_1_addr + CRDCS_WRITE_TX) = G5M_shared_fiber_buf[1-i];
                }
                *(registers_1_addr + CRDCS_WRITE_TX) = G5M_shared_fiber_buf[32]; // "DESIGNVER:"
                *(registers_1_addr + CRDCS_WRITE_TX) = G5M_shared_fiber_buf[34]; // "BACKLEVEL:"
                // next 5x16 bytes filled by "dp_G5M_read_shared_buffer(5u)" called in dpG5alg.c/dp_G5M_read_debug_info()
                for (int i=0; i<80; i++) {  // "Debug Info:"
                    *(registers_1_addr + CRDCS_WRITE_TX) = G5M_shared_fiber_buf[48+i];
                }
                // next 1x16 bytes filled by "dp_G5M_read_shared_buffer(51)" called in dpG5alg.c/dp_G5M_query_security()
                for (int i=0; i<16; i++) {  // "Security locks Configuration Settings:"
                    *(registers_1_addr + CRDCS_WRITE_TX) = G5M_shared_fiber_buf[48+80+i];
                }

                dp_G5M_exit();
                // returns 16 SPI_OUTPUT_FIBER_BUFFER bytes filled by dpG5alg.c/dp_G5M_exit() reporting "DSN(Device Serial Number):"
                for (int i=0; i<16; i++) {
                    *(registers_1_addr + CRDCS_WRITE_TX) = spi_output_buffer[i];
                }
                *(registers_1_addr + CRDCS_WRITE_TX) = CMDTRAILER;

                // update CMD_STATUS
                *(registers_1_addr + CRDCS_CMD_STATUS) = 0x8000 + cmd_fail;
                break;


            case DP_READ_IDCODE_ACTION_CODE:  // action 1
                // update CMD_STATUS
                *(registers_1_addr + CRDCS_CMD_STATUS) = 0x4000 + cmd_fail;

                // return data called by dpG5alg.c/dp_read_idcode_action()
                *(registers_1_addr + CRDCS_WRITE_TX) = CMDHEADER;
                *(registers_1_addr + CRDCS_WRITE_TX) = 3+3+16;
                *(registers_1_addr + CRDCS_WRITE_TX) = 0xC000 + proc_commandID;
                *(registers_1_addr + CRDCS_WRITE_TX) = which_digi;
                *(registers_1_addr + CRDCS_WRITE_TX) = progr_action;
                *(registers_1_addr + CRDCS_WRITE_TX) = error_code;

                // simulate and expand dpG5alg.c/dp_G5M_read_idcode()
                // by returning "Device ID" (32 bit), and "Device Rev (Microsemi ID)" (8 bit)
                *(registers_1_addr + CRDCS_WRITE_TX) = device_ID & 0XFFFF;
                *(registers_1_addr + CRDCS_WRITE_TX) = (device_ID >> 16) & 0xFFFF;
                *(registers_1_addr + CRDCS_WRITE_TX) = device_rev;

                dp_G5M_exit();

                // returns 16 SPI_OUTPUT_FIBER_BUFFER bytes filled by dpG5alg.c/dp_G5M_exit() reporting "DSN(Device Serial Number):"
                for (int i=0; i<16; i++) {
                    *(registers_1_addr + CRDCS_WRITE_TX) = spi_output_buffer[i];
                }

                *(registers_1_addr + CRDCS_WRITE_TX) = CMDTRAILER;

                // update CMD_STATUS
                *(registers_1_addr + CRDCS_CMD_STATUS) = 0x8000 + cmd_fail;
                break;


            case DP_ERASE_ACTION_CODE:  // action 2 is not supported
                break;


            case DP_PROGRAM_ACTION_CODE:  // action 3

                dp_check_device_ID();

                dp_G5M_program_action();
                // action is now moved to "dp_get_page_data" inside DirectC/dpcom.c  with address DIGIPROG=386
                // it will exit only after DIGI images are fully passed
                dp_G5M_exit();
                break;


            case DP_VERIFY_ACTION_CODE:  // action 4 is not supported
                break;


            case DP_ENC_DATA_AUTHENTICATION_ACTION_CODE:  // action 5 is not supported
                break;


            case DP_VERIFY_DIGEST_ACTION_CODE:  // action 6 is not supported
                break;


            default:
                *(registers_1_addr + CRDCS_WRITE_TX) = CMDHEADER;
                *(registers_1_addr + CRDCS_WRITE_TX) = 3;
                *(registers_1_addr + CRDCS_WRITE_TX) = 0xC000 + proc_commandID;
                *(registers_1_addr + CRDCS_WRITE_TX) = progr_action;
                *(registers_1_addr + CRDCS_WRITE_TX) = which_digi;
                *(registers_1_addr + CRDCS_WRITE_TX) = error_code;  // should return DPE_ACTION_NOT_SUPPORTED
                *(registers_1_addr + CRDCS_WRITE_TX) = CMDTRAILER;
                break;
            }

            break;


        case DIAGDATA:  // read assorted diagnostic registers
            // update CMD_STATUS
            *(registers_1_addr + CRDCS_CMD_STATUS) = 0x4000 + cmd_fail;

            // header
            *(registers_1_addr + CRDCS_WRITE_TX) = CMDHEADER;
            // payload word
            *(registers_1_addr + CRDCS_WRITE_TX) = 9;
            // CMD ID
            *(registers_1_addr + CRDCS_WRITE_TX) = 0xC000 + proc_commandID;
            // payload of diagnostic data
            *(registers_1_addr + CRDCS_WRITE_TX) = data_zero;
            *(registers_1_addr + CRDCS_WRITE_TX) = cmd_rx_size; // buffer length
            *(registers_1_addr + CRDCS_WRITE_TX) = cmd_fail;  // diagnostic word
            *(registers_1_addr + CRDCS_WRITE_TX) = cmd_rx_cnt; // number of word written to TX_BUFFER
            *(registers_1_addr + CRDCS_WRITE_TX) = data_to_write; // ie dtcbuffer[0]
            *(registers_1_addr + CRDCS_WRITE_TX) = dtcbuffer[1];
            *(registers_1_addr + CRDCS_WRITE_TX) = dtcbuffer[2];
            *(registers_1_addr + CRDCS_WRITE_TX) = dtcPtr; // number of words in payload
            *(registers_1_addr + CRDCS_WRITE_TX) = get_cmd_rx; // last read word
            //trailer
            *(registers_1_addr + CRDCS_WRITE_TX) = CMDTRAILER;

            // update CMD_STATUS
            *(registers_1_addr + CRDCS_CMD_STATUS) = 0x8000 + cmd_fail;
            break;


        default:
            break;
        }

        delayUs(1);

#endif
    }
