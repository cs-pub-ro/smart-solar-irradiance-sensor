#pragma once

#define SENSOR_ID       1

// ESP32 pins
#define SPI_SCLK        14
#define SPI_MOSI        13
#define SPI_MISO        12
#define CS_Flash        15
#define CS_ADC          27
#define IRQ_Pin         36
#define EN_5V           18
#define EN_CHARGE       19
#define EN_RS485        25

#define RS485_DIR       26
#define RS485_TX        33
#define RS485_RX        34
#define RS485_BAUD      9600
#define XBEE_SLEEP      4


#define XBEE_BAUD       9600
#define zigbee_Rx       16
#define zigbee_Tx       17

#define RS485_BAUD      19200
#define RS485_FORMAT    SERIAL_8N1

#define DEBUG_BAUD      9600

#define ADC_standby     0x00
#define ADC_conversion  0x01



// Temperature sensors
#define CELL_TEMP_SENSOR_ADDR 0x4A
#define AMBIENT_TEMP_SENSOR_ADDR 0x48
#define INTERNAL_TEMP_SENSOR_ADDR 0x49


// State machine

#define STATE_WAKEUP                0x00
#define STATE_CHECK_LIGHT           0x01
#define STATE_READ_TEMP             0x02
#define STATE_INIT_ADC              0x03
#define STATE_READ_ADC              0x04
#define STATE_ENABLE_SP_LOAD        0x05
#define STATE_DISABLE_SP_LOAD       0x06
#define STATE_TRANSMIT_DATA         0x07
#define STATE_SLEEP                 0x08
#define STATE_MPPT_DAC_ENABLE       0x09
#define STATE_MPPT_DAC_STEP         0x0A
#define STATE_MPPT_READ_ADC         0x0B
#define STATE_SKIP_CHECKS           0x0C

// System settings
#define LIGHT_THRESHOLD_DAY         5.0
#define LIGHT_THRESHOLD_NIGHT       2.0
#define RADIATOR_MAX_TEMP           65.0
#define BATT_MINIMUM_VOLTAGE        8.0
#define SP_MINIMUM_VOLTAGE          8.0
#define SP_MAX_CURRENT              0.6
#define MAX_MPPT_DAC_STEPS          40

// Sleep reasons
#define SLEEP_NO_SUN                0x00
#define SLEEP_HIGH_TEMP             0x01
#define SLEEP_NO_BATT_VOLTAGE       0x02
#define SLEEP_NO_SP_VOLTAGE         0x03
#define SLEEP_SHORT                 0x04

// Sleep time in seconds
#define SLEEP_TIME_NO_SUN           7200UL
#define SLEEP_TIME_HIGH_TEMP        600UL
#define SLEEP_TIME_NO_BATT_VOLTAGE  1200UL
#define SLEEP_TIME_NO_SP_VOLTAGE    1200UL
#define SLEEP_TIME_SHORT            60UL



// For DeepSleep
#define uS_TO_S_FACTOR              1000000ULL      /* Conversion factor for micro seconds to seconds */
#define TIME_TO_SLEEP               300              /* Time ESP32 will go to sleep (in seconds) */



// Protocols defines
#define PROTO_MB_RTU_SLAVE          1
#define PROTO_MB_TCP_SLAVE          2
#define PROTO_MQTT                  3
#define PROTO_XBEE                  4

// Protocols settings
#define SLAVE_ID 1
#define MQTT_SERVER_IP              "IP address"
#define MQTT_SERVER_PORT            1883            
#define WIFI_SSID                   "WiFi SSID"
#define WIFI_PASSWORD               "WiFi Password"


typedef struct __attribute__((packed)) {
    /* Packet type / command */
    uint8_t Sensor_ID;
    float Irradiance;
    float Ambient_Temp;
    float Cell_Temp;
    float Internal_Temp_BL;
    float Internal_Temp_AL;
    float Light_Level;    
    
    float Batt_Voltage_BL;
    float Batt_Current_BL;
    float SP_Voltage_BL;
    float SP_Current_BL; 

    float Batt_Voltage_AL;
    float Batt_Current_AL;
    float SP_Voltage_AL;
    float SP_Current_AL;

    float MPPT_P;
    float MPPT_U;
    float MPPT_I; 
} SensorPacket;