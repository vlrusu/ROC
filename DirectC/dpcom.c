/* ************ MICROSEMI SOC CORP. DIRECTC LICENSE AGREEMENT ************* */
/* ------------------------------------------------------------------------ 
PLEASE READ: BEFORE INSTALLING THIS SOFTWARE, CAREFULLY READ THE FOLLOWING 
MICROSEMI SOC CORP LICENSE AGREEMENT REGARDING THE USE OF THIS SOFTWARE. 
INSTALLING THIS SOFTWARE INDICATES THAT YOU ACCEPT AND UNDERSTAND THIS AGREEMENT 
AND WILL ABIDE BY IT. 

Note: This license agreement (�License�) only includes the following software: 
DirectC. DirectC is licensed under the following terms and conditions.

Hereinafter, Microsemi SoC Corp. shall be referred to as �Licensor� or �Author,� 
whereas the other party to this License shall be referred to as �Licensee.� Each 
party to this License shall be referred to, singularly, as a �Party,� or, 
collectively, as the �Parties.�

Permission to use, copy, modify, and/or distribute DirectC for any purpose, with
or without fee, is hereby granted by Licensor to Licensee, provided that the 
above Copyright notice and this permission notice appear in all copies, 
modifications and/or distributions of DirectC.

DIRECTC IS PROVIDED "AS IS" AND THE AUTHOR/LICENSOR DISCLAIMS ALL WARRANTIES 
WITH REGARD TO DIRECTC INCLUDING ALL IMPLIED WARRANTIES OF MERCHANTABILITY AND 
FITNESS. IN NO EVENT SHALL AUTHOR/LICENSOR BE LIABLE TO LICENSEE FOR ANY DAMAGES, 
INCLUDING SPECIAL, DIRECT,INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES 
WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN ACTION OF 
CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF OR IN CONNECTION 
WITH THE USE OR PERFORMANCE OF DIRECTC.

Export Control: Information furnished to Licensee may include United States 
origin technical data. Accordingly, Licensee is responsible for complying with, 
and warrants to Licensor that it will comply with, all U.S. export control laws 
and regulations, including the provisions of the Export Administration Act of 
1979 and the Export Administration Regulations promulgated thereunder, the Arms 
Export Control Act, and the sanctions laws administered by the Office of Foreign 
Assets Control including any other U.S. Government regulation applicable to the 
export, re-export, or disclosure of such controlled technical data (or the 
products thereof) to Foreign Nationals, whether within or without the U.S., 
including those employed by, or otherwise associated with, Licensee. Licensee 
shall obtain Licensor�s written consent prior to submitting any request for 
authority to export any such technical data.

ADR: Any dispute between the Parties arising from or related to this License or 
the subject matter hereof, including its validity, construction or performance 
thereunder, shall be exclusively resolved through arbitration by a mutually 
acceptable impartial and neutral arbitrator appointed by the Judicial 
Arbitration and Mediation Services (JAMS) in accordance with its rules and 
procedures. If the Parties are not able to agree on an arbitrator within 10 days 
of the date of request for mediation is served, then JAMS shall appoint an 
arbitrator. Notice of arbitration shall be served and filed with the JAMS main 
offices in Irvine, California. Each Party shall be responsible for all costs 
associated with the preparation and representation by attorneys, or any other 
persons retained thereby, to assist in connection with any such Arbitration. 
However, all costs charged by the mutually agreed upon Arbitration entity shall 
be equally shared by the Parties. The Party seeking Mediation and/or Arbitration 
as provided herein agrees that the venue for any such Mediation and Arbitration 
shall be selected by the other Party and that such venue must be Los Angeles, 
California; New York, New York; or Chicago, Illinois; whereby the applicable law 
and provisions of the Evidence Code of the State selected thereby shall be 
applicable and shall govern the validity, construction and performance of this 
License.

Governing Law: This license will be governed by the laws of the State of 
California, without regard to its conflict of law provisions.

Entire Agreement: This document constitutes the entire agreement between the 
Parties with respect to the subject matter herein and supersedes all other 
communications whether written or oral.                                     */

/* ************************************************************************ */
/*                                                                          */
/*  SPI_DirectC     Copyright (C) Microsemi Corporation                     */
/*  Version 2.1     Release date January 29, 2018                           */
/*                                                                          */
/* ************************************************************************ */
/*                                                                          */
/*  Module:         dpcom.c                                                 */
/*                                                                          */
/*  Description:    Contains functions for data table initialization &      */
/*  pointers passing of the various data blocks needed                      */
/*                                                                          */
/* ************************************************************************ */
#include "dpuser.h"
#include "dpcom.h"
#include "dputil.h"
/* MT adds 10/2025 */
#include "dpalg.h"


/*
* Paging System Specific Implementation.  User attention required:
*/
DPUCHAR *image_buffer; /* Pointer to the image in the system memory */
DPUCHAR *page_buffer_ptr;
#ifdef USE_PAGING
DPUCHAR page_global_buffer[PAGE_BUFFER_SIZE];  /* Page_global_buffer simulating the global_buf1fer that is accessible by DirectC code*/
DPULONG page_address_offset;
DPULONG start_page_address = 0u;
DPULONG end_page_address = 0u;
#endif

DPULONG return_bytes;
DPULONG requested_bytes;
/*
* current_block_address holds the data block starting address in the image file that the page global_buf1fer data is currently holding
*/
DPULONG current_block_address=0U;
DPUCHAR current_var_ID=Header_ID;
DPULONG image_size=MIN_IMAGE_SIZE;

/*
* Module: dp_init_com_vars(void)
* 		purpose: This function is called at the begining to initialize starting and ending page addresses.
* Arguments: 
*		None. 
* Return value: 
* 		None.
* 
*/
void dp_init_com_vars(void)
{
    #ifdef USE_PAGING
    start_page_address = 0u;
    end_page_address = 0u;
    #endif
    return;
}

/*
* Module: dp_get_data
* 		purpose: This function is called only when access to the any data block within the image is needed.
*		It is designed to return the pointer address of the first byte containing bit_index in the data block
*		requested by the var_identifier (var_ID).
* Arguments:
*		DPUCHAR * var_ID, an unsigned integer variable contains an identifier specifying which
* 		block address to return.
*		DPULONG bit_index: The bit location of the first bit to be processed (clocked in) within the data block specified by Var_ID.
* Return value:
* 		Address point to the first element in the block.
*
*/
DPUCHAR* dp_get_data(DPUCHAR var_ID,DPULONG bit_index)
{
    DPUCHAR * data_address = (DPUCHAR*)DPNULL;
    dp_get_data_block_address(var_ID);
    if ((current_block_address == 0U) && (var_ID != Header_ID))
    {
        return_bytes = 0U;
    }
    else
    {
        data_address = dp_get_data_block_element_address(bit_index);
    }
    return data_address;
}
/*
* Module: dp_get_header_data
* 		purpose: This function is called only when access to the header data block within the image is needed.
*		It is designed to return the pointer address of the first byte containing bit_index in the header block.
* Arguments:
*		DPULONG bit_index: The bit location of the first bit to be processed (clocked in) within the data block specified by Var_ID.
* Return value:
* 		Address point to the first element in the block.
*
*/
DPUCHAR* dp_get_header_data(DPULONG bit_index)
{
    /* The first block in the image is the header.  There is no need to get the address of its block.  It is zero. */
    current_block_address = 0U;
    
    /* Calculating the relative address of the data block needed within the image */
    return dp_get_data_block_element_address(bit_index);
}

/*
* User attention:
* Module: dp_get_page_data
* 		purpose: This function is called by dp_get_data function.  This is done every time a new data block is needed
*		or when requested data is not in the current page.  This function expects the location of the first byte to return
*		and will fill the entire page with valid data.
* Arguments:
*		DPULONG image_requested_address, a ulong variable containing the relative address location of the first needed byte
* Return value:
* 		None.
*
*/
#ifdef USE_PAGING
void dp_get_page_data(DPULONG image_requested_address)
{
    return_bytes = PAGE_BUFFER_SIZE;
    /* Image size will initially be the header size which is part of the image file.
    * This must be done to avoid accessing data that is outside the image boundaries in case the
    * page_global_buffer size is greater than the image itself
    * image_size variable will be read from the image file at a later time.
    */
    
    /* This is needed to avoid out of bound memory access*/
    if (image_requested_address + return_bytes > image_size)
    {
        return_bytes = image_size - image_requested_address;
    }
    

    // MT 10/2025: add if/else condition
    if (UseUART == 1) {  // fill  page_global_buffer  with UART

    /* 
    *  Add a funciton call here to get the page data from the external storage device.
    */
    
    /* User defined */
    //#ifdef ENABLE_UART_HOSTLOADER
    //{
        DPUCHAR addressOffset[4]={0x0, 0x0, 0x0, 0x0};
        DPUCHAR numBytes[4];
        DPULONG rx_size = 0;

        // Send the command to request data
        UART_polled_tx_string (&g_uart, "ProgRequest\n");
        //           while(MSS_UART_tx_complete(gp_my_uart) == 0);

        addressOffset[0] = image_requested_address & 0xff;
        addressOffset[1] = (image_requested_address >> 8) & 0xff;
        addressOffset[2] = (image_requested_address >> 16) & 0xff;
        addressOffset[3] = (image_requested_address >> 24) & 0xff;

        UART_send (&g_uart, addressOffset, 4);
        //           while(MSS_UART_tx_complete(gp_my_uart) == 0);

        numBytes[0] = return_bytes & 0xff;
        numBytes[1] = (return_bytes >> 8) & 0xff;
        numBytes[2] = (return_bytes >> 16) & 0xff;
        numBytes[3] = (return_bytes >> 24) & 0xff;


        UART_send (&g_uart, numBytes, 4);
        //            while(MSS_UART_tx_complete(gp_my_uart) == 0);



        // Get the number of valid bytes sent
        rx_size = 0;
        while (rx_size < 4)
        {
            rx_size += UART_get_rx(&g_uart, &numBytes[rx_size],4);
        }
        return_bytes = numBytes[0];
        return_bytes |= (numBytes[1] << 8);
        return_bytes |= (numBytes[2] << 16);
        return_bytes |= (numBytes[3] << 24);

        rx_size = 0;
        while (rx_size < return_bytes)
        {
            rx_size += UART_get_rx(&g_uart, &page_global_buffer[rx_size],return_bytes);
        }

        // MT moves outside of if/else condition
        //start_page_address = image_requested_address;
        //end_page_address = image_requested_address + return_bytes - 1u;
    //}
    //#endif
    /* End of User defined */


    } else  {

        // start passing "image_requested_address" and "return_bytes" to DTC.
        // DTC will respond with requested number of bytes at requested address
        // THIS IS DONE ALWAYS FOR REGISTER 0x182 except for the first time
        uint16_t get_cmd_rx = 0;
        uint16_t cmd_fail = 0;
        uint16_t cmd_rx_cnt = 0;
        uint16_t cmd_rx_size = 0;
        uint16_t proc_commandID = 0;
        uint16_t dtcPtr = 0;
        uint16_t dtcbuffer[1024]; // size of DCS_RX(TX)_FIFO in firmware
        uint16_t buffer_read = 0;

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x4000 + cmd_fail;

        *(registers_1_addr + CRDCS_WRITE_TX) = CMDHEADER;
        *(registers_1_addr + CRDCS_WRITE_TX) = 4;
        *(registers_1_addr + CRDCS_WRITE_TX) = 0xC000 + DIGIPROG;
        *(registers_1_addr + CRDCS_WRITE_TX) = image_requested_address & 0XFFFF;
        *(registers_1_addr + CRDCS_WRITE_TX) = (image_requested_address >> 16) & 0xFFFF;
        *(registers_1_addr + CRDCS_WRITE_TX) = return_bytes & 0XFFFF;
        *(registers_1_addr + CRDCS_WRITE_TX) = (return_bytes >> 16) & 0xFFFF;
        *(registers_1_addr + CRDCS_WRITE_TX) = CMDTRAILER + cmd_fail;

        // update CMD_STATUS
        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x8000;


        // now wait for fiber to respond
        while (dtc_cmd_ready == 0) {

            if (buffer_read == 1) break;

            delayUs(1);
            dtc_cmd_ready = *(registers_1_addr + CRDCS_CMD_READY);

            while (dtc_cmd_ready == 1) {

                *(registers_1_addr + CRDCS_CMD_STATUS) = 0x1000 + cmd_fail;
                // starts reading DCS_RX_BUFFER contents
                get_cmd_rx = *(registers_1_addr + CRDCS_READ_RX);

                if (cmd_rx_cnt == 0) {
                    // upon starting WHILE loop for processor with CMD_READY seen,
                    // clear status register and written words register
                    cmd_fail = 0;
                    *(registers_1_addr + CRDCS_CMD_STATUS) = 0;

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

                    *(registers_1_addr + CRDCS_DIAG_DATA) = dtcPtr; // DCS write payload size

                    // pass number of payload words to DTCInterface/DRACRegister register 255
                    // and CMD_FAIL to DTCInterface/DRACRegister register 128

                    if (get_cmd_rx == CMDTRAILER) {
                        *(registers_1_addr + CRDCS_CMD_STATUS) = 0x2000 + cmd_fail;
                    } else {
                        cmd_fail = cmd_fail + 16;
                    }

                    dtc_cmd_ready = 0;
                    buffer_read   = 1;
                    break;

                } else {  // must be payload => start filling DTCBUFFER

                    // stop filling dtcbuffer when DCS_TX_BUFFER is overflowing
                    if (cmd_rx_cnt > (MAX_BUFFER_SIZE - 1)) {
                        cmd_fail = cmd_fail + 32;
                    } else {
                        dtcbuffer[dtcPtr] = get_cmd_rx;
                    }

                    dtcPtr++;
                }   // end if (cmd_rx_cnt)

                cmd_rx_cnt++;
            }   // end while (dtc_cmd_ready == 1)
        }   // end while (dtc_cmd_ready == 0)

        // fill PAGE_GLOBAL_BUFFER and exit
        for (int i=0;i<cmd_rx_size;i++) {
            page_global_buffer[i*2]    = (uint8_t) (dtcbuffer[i] & 0XFF);
            page_global_buffer[i*2+1]  = (uint8_t) (dtcbuffer[i] >> 8);
        }

    } // end  if (UseUART == 1)
    
    start_page_address = image_requested_address;
    end_page_address = image_requested_address + return_bytes - 1u;

    return;
}
#endif

    
    /*
    * Module: dp_get_data_block_address
    * 		purpose: This function sets current_block_address to the first relative address of the requested
    *       data block within the data file.
    * Return value:
    * 		None.
    */
    void dp_get_data_block_address(DPUCHAR requested_var_ID)
    {
        DPUINT var_idx;
        DPULONG image_index;
        DPUINT num_vars;
        DPUCHAR variable_ID;
        
        /* If the current data block ID is the same as the requested one, there is no need to caluclate its starting address.
        *  it is already calculated.
        */
        if (current_var_ID != requested_var_ID)
        {
            current_block_address=0U;
            current_var_ID=Header_ID;
            if (requested_var_ID != Header_ID)
            {
                /*The lookup table is at the end of the header*/
                image_index = dp_get_header_bytes((HEADER_SIZE_OFFSET),1U);
                image_size = dp_get_header_bytes(IMAGE_SIZE_OFFSET,4U);
                
                /* The last byte in the header is the number of data blocks in the dat file */
                num_vars = (DPUINT) dp_get_header_bytes(image_index-1U,1U);
                
                for (var_idx=0U;var_idx<num_vars;var_idx++)
                {
                    variable_ID = (DPUCHAR) dp_get_header_bytes(image_index+BTYES_PER_TABLE_RECORD*var_idx,1U);
                    if (variable_ID == requested_var_ID)
                    {
                        current_block_address = dp_get_header_bytes(image_index+BTYES_PER_TABLE_RECORD*var_idx+1U,4U);
                        current_var_ID = variable_ID;
                        break;
                    }
                }
            }
        }
        return;
    }
    
    /*
    * Module: dp_get_data_block_element_address
    * 		purpose: This function return unsigned char pointer of the byte containing bit_index
    *       within the data file.
    * Return value:
    * 		DPUCHAR *: unsigned character pointer to the byte containing bit_index.
    */
    DPUCHAR * dp_get_data_block_element_address(DPULONG bit_index)
    {
        DPULONG image_requested_address;
        /* Calculating the relative address of the data block needed within the image */
        image_requested_address = current_block_address + bit_index / 8U;
        
        #ifdef USE_PAGING
        /* If the data is within the page, adjust the pointer to point to the particular element requested */
        /* For first load, start_page_address = end_page_address = 0u */
        if (
        (start_page_address != end_page_address) &&
        (image_requested_address >= start_page_address) && (image_requested_address <= end_page_address) &&
        ((image_requested_address + MIN_VALID_BYTES_IN_PAGE) <= end_page_address)
        )
        {
            page_address_offset = image_requested_address - start_page_address;
            return_bytes = end_page_address - image_requested_address + 1u;
        }
        /* Otherwise, call dp_get_page_data which would fill the page with a new data block */
        else
        {
            dp_get_page_data(image_requested_address);
            page_address_offset = 0u;
        }
        return &page_global_buffer[page_address_offset];
        #else
        return_bytes=image_size - image_requested_address;
        /*
        Misra - C 2004 deviation:
        image_buffer is a pointer that is being treated as an array.
        Refer to DirectC user guide for more information.
        */
        return &image_buffer[image_requested_address];
        #endif
    }
    
    /*
    * Module: dp_get_bytes
    * 		purpose: This function is designed to return all the requested bytes specified.  Maximum is 4.
    *		DPINT * var_ID, an integer variable contains an identifier specifying which
    * 		block address to return.
    *		DPULONG byte_index: The relative address location of the first byte in the specified data block.
    *		DPULONG requested_bytes: The number of requested bytes.
    * Return value:
    * 		DPULONG:  The combined value of all the requested bytes.
    * Restrictions:
    *		requested_bytes cannot exceed 4 bytes since DPULONG can only hold 4 bytes.
    *
    */
    DPULONG dp_get_bytes(DPUCHAR var_ID,DPULONG byte_index,DPUCHAR bytes_requested)
    {
        DPULONG ret = 0U;
        DPUCHAR i;
        DPUCHAR j;
        j=0U;
        
        while (bytes_requested)
        {
            page_buffer_ptr = dp_get_data(var_ID,byte_index*8U);
            /* If Data block does not exist, need to exit */
            if (return_bytes == 0u)
            {
                break;
            }
            if (return_bytes > (DPULONG) bytes_requested )
            {
                return_bytes = (DPULONG) bytes_requested;
            }
            for (i=0u; i < (DPUCHAR) return_bytes;i++)
            {
                /*
                Misra - C 2004 deviation:
                page_buffer_ptr is a pointer that is being treated as an array.
                Refer to DirectC user guide for more information.
                */
                ret |= ((DPULONG) (page_buffer_ptr[i])) << ( j++ * 8U);
            }
            byte_index += return_bytes;
            bytes_requested = bytes_requested - (DPUCHAR) return_bytes;
        }
        return ret;
    }
    
    /*
    * Module: dp_get_header_bytes
    * 		purpose: This function is designed to return all the requested bytes specified from the header section.
    *      Maximum is 4.
    *		DPINT * var_ID, an integer variable contains an identifier specifying which
    * 		block address to return.
    *		DPULONG byte_index: The relative address location of the first byte in the specified data block.
    *		DPULONG requested_bytes: The number of requested bytes.
    * Return value:
    * 		DPULONG:  The combined value of all the requested bytes.
    * Restrictions:
    *		requested_bytes cannot exceed 4 bytes since DPULONG can only hold 4 bytes.
    *
    */
    DPULONG dp_get_header_bytes(DPULONG byte_index,DPUCHAR bytes_requested)
    {
        DPULONG ret = 0U;
        DPUCHAR i;
        DPUCHAR j=0u;
        
        while (bytes_requested)
        {
            page_buffer_ptr = dp_get_header_data(byte_index*8U);
            /* If Data block does not exist, need to exit */
            if (return_bytes == 0U)
            {
                break;
            }
            if (return_bytes > (DPULONG) bytes_requested )
            {
                return_bytes = (DPULONG) bytes_requested;
            }
            for (i=0u; i < (DPUCHAR)return_bytes; i++)
            {
                /*
                Misra - C 2004 deviation:
                page_buffer_ptr is a pointer that is being treated as an array.
                Refer to DirectC user guide for more information.
                */
                ret |= (((DPULONG) page_buffer_ptr[i])) << ( j++ * 8U);
            }
            byte_index += return_bytes;
            bytes_requested = bytes_requested - (DPUCHAR) return_bytes;
        }
        return ret;
    }
    /*   *************** End of File *************** */
    
