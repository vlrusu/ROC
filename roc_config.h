#ifndef ROC_CONFIG_H_
#define ROC_CONFIG_H_

// Build-time feature toggles.
#define DIGITEST
#define DTCPROGRAM
#define RS485PROGRAM
#define DRACTEST
#define PROGRAMMING
#define IAP

// Platform defaults.
#define HART_ID 0u
#define EXT_IRQn External_1_IRQn

// UART configuration.
#define BAUD_VALUE 57600

#endif /* ROC_CONFIG_H_ */
