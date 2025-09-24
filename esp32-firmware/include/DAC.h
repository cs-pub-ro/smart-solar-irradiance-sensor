// Texas Instruments DAC70501 library for i2c communication

#include <Arduino.h>
#include <Wire.h>
#include <inttypes.h>

#define DAC_ADDR            0x4B        // device address
#define DAC_COMM_SPEED      100000      // 100kHz
#define DAC_COMM_TIMEOUT    2000        // timeout in ms

// Device registers address
#define DAC_REG_NOOP        0x00
#define DAC_REG_DEVID       0x01
#define DAC_REG_SYNC        0x02
#define DAC_REG_CONFIG      0x03
#define DAC_REG_GAIN        0x04
#define DAC_REG_TRIGGER     0x05
#define DAC_REG_STATUS      0x07
#define DAC_REG_DAC         0x08

// Implemented functions
uint16_t dac_read_reg(uint8_t);
int dac_power_down();
int dac_power_up();
int dac_reset();
int dac_noop();
int dac_set_output(uint16_t);           // set DAC value
int dac_set_gain();                     // set div to 2, gain to 2
int dac_set_sp_current(float);       // set solar panell load current in A