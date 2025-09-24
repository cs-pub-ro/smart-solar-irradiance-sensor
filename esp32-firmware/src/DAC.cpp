#include "DAC.h"

uint16_t dac_read_reg(uint8_t reg_addr) {
  uint16_t response = 0;
  uint8_t rsp[2];
  int k=0;

  Wire.setClock(DAC_COMM_SPEED);
  Wire.setTimeOut(DAC_COMM_TIMEOUT);
  Wire.beginTransmission(DAC_ADDR);
  Wire.write(reg_addr); // request DEVID
  Wire.endTransmission();
  
  Wire.requestFrom(DAC_ADDR, 2);    // Request 6 bytes from slave device number two

  // Slave may send less than requested
  while(Wire.available() && k < 2) {
      rsp[k] = Wire.read();
      k++;
  }
  
  response = (uint16_t(rsp[0]) << 8) | (uint16_t)rsp[1];

  return response;
}

int dac_power_down() {
  int write_ok = 1;

  Wire.setClock(DAC_COMM_SPEED);
  Wire.setTimeOut(DAC_COMM_TIMEOUT);
  Wire.beginTransmission(DAC_ADDR);
  
  if(!Wire.write(DAC_REG_CONFIG))     // write CONFIG register
    write_ok = 0;

  if(!Wire.write(0x01))
    write_ok = 0;

  if(!Wire.write(0x01))
    write_ok = 0;

  Wire.endTransmission();

  return write_ok;
}

int dac_power_up() {
  int write_ok = 1;

  Wire.setClock(DAC_COMM_SPEED);
  Wire.setTimeOut(DAC_COMM_TIMEOUT);
  Wire.beginTransmission(DAC_ADDR);
  
  if(!Wire.write(DAC_REG_CONFIG))     // write CONFIG register
    write_ok = 0;

  if(!Wire.write(0x00))
    write_ok = 0;

  if(!Wire.write(0x00))
    write_ok = 0;

  Wire.endTransmission();

  return write_ok;
}

int dac_reset() {
  int write_ok = 1;

  Wire.setClock(DAC_COMM_SPEED);
  Wire.setTimeOut(DAC_COMM_TIMEOUT);
  Wire.beginTransmission(DAC_ADDR);
  
  if(!Wire.write(DAC_REG_TRIGGER))     // write TRIGGER register
    write_ok = 0;

  if(!Wire.write(0x00))
    write_ok = 0;

  if(!Wire.write(0x0A))
    write_ok = 0;

  Wire.endTransmission();

  return write_ok;
}

int dac_noop() {
  int write_ok = 1;

  Wire.setClock(DAC_COMM_SPEED);
  Wire.setTimeOut(DAC_COMM_TIMEOUT);
  Wire.beginTransmission(DAC_ADDR);
  
  if(!Wire.write(DAC_REG_NOOP))     // write NOOP register
    write_ok = 0;

  if(!Wire.write(0x00))
    write_ok = 0;

  if(!Wire.write(0x00))
    write_ok = 0;

  Wire.endTransmission();

  return write_ok;
}

int dac_set_output(uint16_t reg_val) {
  int write_ok = 1;
  uint16_t reg_read = 0;

  uint8_t reg_low = 0;
  uint8_t reg_high = 0;

  reg_val = reg_val << 2;
  reg_high = (uint8_t)((reg_val >> 8) & 0xff);
  reg_low = (uint8_t)(reg_val & 0xff);

  Wire.setClock(DAC_COMM_SPEED);
  Wire.setTimeOut(DAC_COMM_TIMEOUT);
  Wire.beginTransmission(DAC_ADDR);
  
  if(!Wire.write(DAC_REG_DAC))     // write DAC register
    write_ok = 0;

  if(!Wire.write(reg_high))
    write_ok = 0;

  if(!Wire.write(reg_low))
    write_ok = 0;

  Wire.endTransmission();

  delay(1);

  // Check if register is set
  reg_read = dac_read_reg(DAC_REG_DAC);

  if(reg_read != reg_val)
    write_ok = 0;

  delay(1);

  // Check if alarm flag is set
  reg_read = dac_read_reg(DAC_REG_STATUS);

  if (reg_read != 0x00)
    write_ok = 0;

  return write_ok;
}

int dac_set_gain() {

  Wire.setClock(DAC_COMM_SPEED);
  Wire.setTimeOut(DAC_COMM_TIMEOUT);
  Wire.beginTransmission(DAC_ADDR);
  Wire.write(DAC_REG_GAIN);     // write GAIN register

  Wire.write(0x01);   // DIV = 1
  Wire.write(0x01);   // GAIN = 2

  Wire.endTransmission();

  delay(1);

  // Check if register is set

  uint16_t reg_read = dac_read_reg(DAC_REG_GAIN);

  if(reg_read == 0x101)
    return 1;
  else
    return 0;
}

int dac_set_sp_current(float current) {
  uint16_t reg_val = 0;
  float temp = 0;
  int call_result = 0;

  temp = (current * 16384.0) / 2.5;
  reg_val = (uint16_t)temp;

  if(reg_val < 0)
    reg_val = 0;

  if (reg_val > 16383)
    reg_val = 16383;

  call_result = dac_set_output(reg_val);

  return call_result;
  
}