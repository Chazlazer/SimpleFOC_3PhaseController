#ifndef HARDWARE_CFG_H
#define HARDWARE_CFG_H

#include "Arduino.h"

// EEPROM
#define EEPROM_ADDR_DIRECTION 0

// GPIO
#define LED_BUILTIN PD2

// SPI
#define SPI_CS PA15
#define SPI_MOSI PB5
#define SPI_MISO PB4
#define SPI_SCK PB3

// I2C
#define I2C_SDA PA8
#define I2C_SCL PA9

// Analog
#define V_SENSE PA0
#define V_TEMP PC2
#define OP1_OUT PA2
#define OP2_OUT PA6

// CAN
#define CAN_SHDN PB1 // CAN_VIO
#define CAN_TERM PC5
#define FDCAN_RX PB8
#define FDCAN_TX PB9

// UART & SERIAL
#define UART_RX PB7
#define UART_TX PB6

// Driver
#define PHASE_UL PE8
#define PHASE_UH PE9
#define PHASE_VL PE10
#define PHASE_VH PE11
#define PHASE_WL PE12
#define PHASE_WH PE13

#endif //HARDWARE_CFG_H