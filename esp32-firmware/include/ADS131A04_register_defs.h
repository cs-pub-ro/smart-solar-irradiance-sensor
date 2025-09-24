#pragma once

// DEVICE READ ONLY ID REGISTERS
#define ADS131A04_ID_MSB                                            0x00
#define ADS131A04_ID_LSB                                            0x01

// DEVICE STATUS REGISTERS
#define ADS131A04_STAT_1                                            0x02
#define ADS131A04_STAT_P                                            0x03
#define ADS131A04_STAT_N                                            0x04
#define ADS131A04_STAT_S                                            0x05
#define ADS131A04_ERROR_CNT                                         0x06
#define ADS131A04_STAT_M2                                           0x07

// GLOBAL SETTINGS ACROSS CHANNELS
#define ADS131A04_A_SYS_CFG                                         0x0B
#define ADS131A04_D_SYS_CFG                                         0x0C
#define ADS131A04_CLK1                                              0x0D
#define ADS131A04_CLK2                                              0x0E
#define ADS131A04_ADC_ENA                                           0x0F
#define ADS131A04_ADC1_GAIN                                         0x11
#define ADS131A04_ADC2_GAIN                                         0x12
#define ADS131A04_ADC3_GAIN                                         0x13
#define ADS131A04_ADC4_GAIN                                         0x14


// ADC Command Types
#define CMD_NULL                                                    0x00
#define CMD_RESET                                                   0x11
#define CMD_RESET_FIXED                                             0x12
#define CMD_STANDBY                                                 0x22
#define CMD_WAKEUP                                                  0x33
#define CMD_WAKEUP_FIXED                                            0x34
#define CMD_LOCK                                                    0x0555
#define CMD_LOCK_FIXED                                              0x0556
#define CMD_UNLOCK                                                  0x0655
#define CMD_RREG                                                    0x2000
//#define CMD_RREGS                                                 0x2000    
#define CMD_WREG                                                    0x4000
#define CMD_WREG_FIXED                                              0x4001
#define CMD_WREGS                                                   0x6000

// ADC Command Default Response                                             
#define CMD_RESET_RSP                                               0xFF04     
#define CMD_STANDBY_RSP                                             0x22
#define CMD_WAKEUP_RSP                                              0x33
#define CMD_LOCK_RSP                                                0x0555
#define CMD_UNLOCK_RSP                                              0x0655
#define CMD_RREGS_RSP                                               0x6000    
#define CMD_WREGS_RSP                                               0x4000   
