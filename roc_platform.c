#include "roc_platform.h"

#include "hw_platform.h"
#include "drivers/CoreGPIO/core_gpio.h"
#include "drivers/CoreUARTapb/core_uart_apb.h"
#include "drivers/CoreSPI/core_spi.h"
#include "drivers/CoreSysServices_PF/core_sysservices_pf.h"
#include "roc_config.h"
#include "setup.h"
#include "utils.h"

static inline void set_mtvec(void *addr)
{
    asm volatile("csrw mtvec, %0" :: "r"(addr));
}

void external_irq_handler_no_plic(void)
{
    *(registers_0_addr + REG_IRQCLEAR) = 1;

    extern void _start(void);
    asm volatile("csrc mstatus, %0" :: "r"(1u << 3));
    asm volatile("csrw mie, zero");
    asm volatile("fence.i");
    ((void (*)(void))&_start)();
}

void trap_entry(void) __attribute__((interrupt));
void trap_entry(void)
{
    uintptr_t mcause;
    asm volatile("csrr %0, mcause" : "=r"(mcause));
    const int is_irq = (mcause >> (sizeof(uintptr_t) * 8 - 1)) & 1;
    const int code = mcause & 0xFF;

    if (is_irq && code == 11) {
        external_irq_handler_no_plic();
        return;
    }
}

static void init_irqs_no_plic(void)
{
    set_mtvec(trap_entry);
    asm volatile("csrs mie, %0" :: "r"(1u << 11));
    asm volatile("csrs mstatus, %0" :: "r"(1u << 3));
}

void roc_platform_init(void)
{
    UART_init(&g_uart, UART_BASE_ADDRESS,
            (SYS_CLK_FREQ / (16 * BAUD_VALUE)) - 1, (DATA_8_BITS | NO_PARITY));

    const uint8_t greeting[] = "\n\r\"Welcome to the ROC\"\n"
            "\t - Sean Connery\n";
    UART_polled_tx_string(&g_uart, greeting);

    GPIO_init(&g_gpio, COREGPIO_BASE_ADDR, GPIO_APB_32_BITS_BUS);
    GPIO_set_output(&g_gpio, GPIO_0, 0);

    registers_0_addr = (volatile uint32_t*) REGISTERBASEADDR;
    init_irqs_no_plic();

#ifdef DTCPROGRAM
    registers_1_addr = (volatile uint32_t*) DTC_BASE_ADDR;
#endif

#ifdef RS485PROGRAM
    registers_2_addr = (volatile uint32_t*) RS485_BASE_ADDR;
#endif

    *(registers_0_addr + REG_TIMERENABLE) = 1;
    *(registers_0_addr + REG_TIMERRESET) = 0;

    SYS_init(CSS_PF_BASE_ADDRESS);

    SPI_init(&g_spi[0], SPI0_BASE_ADDR, 8);
    SPI_configure_master_mode(&g_spi[0]);
    SPI_init(&g_spi[1], SPI1_BASE_ADDR, 8);
    SPI_configure_master_mode(&g_spi[1]);
    SPI_init(&g_spi[2], SPI2_BASE_ADDR, 8);
    SPI_configure_master_mode(&g_spi[2]);

    SPI_init(&g_spi[3], HVSPI_BASE_ADDR, 8);
    SPI_configure_master_mode(&g_spi[3]);
    SPI_init(&g_spi[4], CALSPI_BASE_ADDR, 8);
    SPI_configure_master_mode(&g_spi[4]);

    SPI_init(&g_cal_pro_spi, SPI_CAL_PROG_BASE_ADDR, 8);
    SPI_configure_master_mode(&g_cal_pro_spi);
    SPI_init(&g_hv_pro_spi, SPI_HV_PROG_BASE_ADDR, 8);
    SPI_configure_master_mode(&g_hv_pro_spi);

    for (int imcp = MCPCAL0; imcp <= MCPFC2; imcp++) {
        if (imcp < MCPHV0) {
            MCP_setup(&preampMCP[imcp], g_spi[4], 0, 0x20 + imcp, 0);
        } else if (imcp < MCPFC0) {
            MCP_setup(&preampMCP[imcp], g_spi[3], 0, 0x20 + imcp - MCPHV0, 0);
        } else {
            MCP_setup(&preampMCP[imcp], g_spi[3], 1, 0x20 + imcp - MCPFC0, 0);
        }
    }
    MCP_setup(&sensorMCP, g_spi[3], 2, 0x20, 1);
}
