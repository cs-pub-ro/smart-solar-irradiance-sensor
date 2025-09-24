#include <Arduino.h>
#include <SPI.h>
#include <WiFi.h>
#include "ADS131A04_register_defs.h"
#include "CRC16_BUYPASS.h"
#include "TMP117.h"
#include <BH1750.h>
#include "defines.h"
#include "DAC.h"
#include "framing_protocol.h"
#include "protocol.h"
#include "utils.h"
#include "usart.h"
#include "ModbusRTU.h"
#include "ModbusIP_ESP8266.h"
#include "MBRegisters.h"
#include <ArduinoJson.h>
#include <PubSubClient.h>

// Switch the transmission protocol used
uint8_t transmission_protocol = PROTO_XBEE;

// WiFi
WiFiClient client;

// Modbus protocol
TaskHandle_t MB_Server;
ModbusRTU mb_rtu;
ModbusIP mb_tcp;

// MQTT protocol
IPAddress mqtt_server;           
uint16_t mqtt_port;               
PubSubClient mqttClient(client);
char output[1024];
StaticJsonDocument<32> doc;

// Temperature sensors
TMP117 cell_temp_sensor(CELL_TEMP_SENSOR_ADDR);
TMP117 ambient_temp_sensor(AMBIENT_TEMP_SENSOR_ADDR);
TMP117 internal_temp_sensor(INTERNAL_TEMP_SENSOR_ADDR);

// Light sensor
BH1750 light_sensor(0x23);

// ADC configuration
uint8_t currentMUXconfig = 0x00;
uint8_t currentADCstatus = 0;
int32_t value_signed = 0;
static const int ADC_spiClk = 16384000; // 16.384MHz
SPISettings ADCSettings(ADC_spiClk, MSBFIRST, SPI_MODE1);
SPIClass *vspi = NULL;


// Other variables
int i = 0;
uint8_t temp_uint8_t = 0;
uint8_t test_cmd = 0;
uint8_t register_address = 0;
uint8_t temp_conv = 0;
float ch0_val = 0;
float ch1_val = 0;
float ch2_val = 0;
float ch3_val = 0;
int32_t temp_int32 = 0;
uint8_t read_done = 0;
uint8_t print_debug_info = 0;
uint8_t force_allways_on = 1;
int after_adc_read_state = 0;
RTC_DATA_ATTR int bootCount = 0;
int sleep_reason = SLEEP_NO_SUN;
uint64_t esp_sleep_time = SLEEP_TIME_SHORT;
SensorPacket SensorData;
int dac_steps_count = 0;
float dac_mppt_value = 0;
float *sp_volt_buff;
float *sp_curr_buff;
float *mppt_buff;
float *batt_volt_buff;
float *batt_curr_buff;
float max_mppt_p = 0;
int max_mppt_index = 0;



typedef struct ADC_result
{
  uint8_t b2;
  uint8_t b1;
  uint8_t b0;
  bool crcError;
};

typedef struct ADC_response
{
  uint32_t response;
  bool crcError;
};

typedef struct TexasADC_response
{
  uint32_t cmd_response;
  uint32_t ch0;
  uint32_t ch1;
  uint32_t ch2;
  uint32_t ch3;
  uint16_t crc;
  bool crcError;
  bool cmd_error;
};

TexasADC_response interruptRead;
TexasADC_response testADCrsp;


// Interrupt routines defion
void IRAM_ATTR ReadInterruptRequest()
{

  read_done = 0;

  interruptRead = ADC_QuickRead();

  read_done = 1;
}



void print_wakeup_reason(){
  esp_sleep_wakeup_cause_t wakeup_reason;

  wakeup_reason = esp_sleep_get_wakeup_cause();

  switch(wakeup_reason)
  {
    case ESP_SLEEP_WAKEUP_EXT0 : Serial.println("Wakeup caused by external signal using RTC_IO"); break;
    case ESP_SLEEP_WAKEUP_EXT1 : Serial.println("Wakeup caused by external signal using RTC_CNTL"); break;
    case ESP_SLEEP_WAKEUP_TIMER : Serial.println("Wakeup caused by timer"); break;
    case ESP_SLEEP_WAKEUP_TOUCHPAD : Serial.println("Wakeup caused by touchpad"); break;
    case ESP_SLEEP_WAKEUP_ULP : Serial.println("Wakeup caused by ULP program"); break;
    default : Serial.printf("Wakeup was not caused by deep sleep: %d\n",wakeup_reason); break;
  }
}


void enable_batt_charge() {
  digitalWrite(EN_CHARGE, 0); 
}

void disable_batt_charge() {
  digitalWrite(EN_CHARGE, 1); 
}

void enable_xbee() {
  digitalWrite(XBEE_SLEEP, 0); 
}

void disable_xbee() {
  digitalWrite(XBEE_SLEEP, 1); 
}



static RecvFrameState recv_frame;
static volatile uint8_t cur_command = COMM_IDLE;


// Modbus registers init and udpdate
void init_mb_registers() {

  if (transmission_protocol == PROTO_MB_RTU_SLAVE) {
    mb_rtu.addHreg(MB_SENSOR_ID, 0, 2);
    mb_rtu.addHreg(MB_IRRADIANCE, 0, 2);
    mb_rtu.addHreg(MB_AMBIENT_TEMP, 0, 2);
    mb_rtu.addHreg(MB_CELL_TEMP, 0, 2);
    mb_rtu.addHreg(MB_INT_TEMP, 0, 2);
    mb_rtu.addHreg(MB_BATT_VOLT, 0, 2);
    mb_rtu.addHreg(MB_SP_VOLT, 0, 2);
  }
  else
    if (transmission_protocol == PROTO_MB_TCP_SLAVE) {
      mb_tcp.addHreg(MB_SENSOR_ID, 0, 2);
      mb_tcp.addHreg(MB_IRRADIANCE, 0, 2);
      mb_tcp.addHreg(MB_AMBIENT_TEMP, 0, 2);
      mb_tcp.addHreg(MB_CELL_TEMP, 0, 2);
      mb_tcp.addHreg(MB_INT_TEMP, 0, 2);
      mb_tcp.addHreg(MB_BATT_VOLT, 0, 2);
      mb_tcp.addHreg(MB_SP_VOLT, 0, 2);
    }
}

void update_mb_registers() {
  
  float converted_float;
  uint16_t ui16ModbusRegister[2];

  if (transmission_protocol == PROTO_MB_RTU_SLAVE) {
    // Sensor ID
    converted_float = (float)SENSOR_ID;
    memcpy(ui16ModbusRegister, &converted_float, 4);  

    mb_rtu.Hreg(MB_SENSOR_ID, ui16ModbusRegister[1]);
    mb_rtu.Hreg(MB_SENSOR_ID+1, ui16ModbusRegister[0]);

     // Irradiance
    converted_float = SensorData.Irradiance;
    memcpy(ui16ModbusRegister, &converted_float, 4);  

    mb_rtu.Hreg(MB_IRRADIANCE, ui16ModbusRegister[1]);
    mb_rtu.Hreg(MB_IRRADIANCE+1, ui16ModbusRegister[0]);

    // Ambient temperature
    converted_float = SensorData.Ambient_Temp;
    memcpy(ui16ModbusRegister, &converted_float, 4);  

    mb_rtu.Hreg(MB_AMBIENT_TEMP, ui16ModbusRegister[1]);
    mb_rtu.Hreg(MB_AMBIENT_TEMP+1, ui16ModbusRegister[0]);

    // Cell temperature
    converted_float = SensorData.Cell_Temp;
    memcpy(ui16ModbusRegister, &converted_float, 4);  

    mb_rtu.Hreg(MB_CELL_TEMP, ui16ModbusRegister[1]);
    mb_rtu.Hreg(MB_CELL_TEMP+1, ui16ModbusRegister[0]);

    // Internal temperature
    converted_float = SensorData.Internal_Temp_BL;
    memcpy(ui16ModbusRegister, &converted_float, 4);  

    mb_rtu.Hreg(MB_INT_TEMP, ui16ModbusRegister[1]);
    mb_rtu.Hreg(MB_INT_TEMP+1, ui16ModbusRegister[0]);

    // Battery voltage
    converted_float = SensorData.Batt_Voltage_BL;
    memcpy(ui16ModbusRegister, &converted_float, 4);  

    mb_rtu.Hreg(MB_BATT_VOLT, ui16ModbusRegister[1]);
    mb_rtu.Hreg(MB_BATT_VOLT+1, ui16ModbusRegister[0]);

    // Solar panel voltage
    converted_float = SensorData.SP_Voltage_BL;
    memcpy(ui16ModbusRegister, &converted_float, 4);  

    mb_rtu.Hreg(MB_SP_VOLT, ui16ModbusRegister[1]);
    mb_rtu.Hreg(MB_SP_VOLT+1, ui16ModbusRegister[0]);
  }
  else
    if (transmission_protocol == PROTO_MB_TCP_SLAVE) {
      // Sensor ID
      converted_float = (float)SENSOR_ID;
      memcpy(ui16ModbusRegister, &converted_float, 4);  

      mb_tcp.Hreg(MB_SENSOR_ID, ui16ModbusRegister[1]);
      mb_tcp.Hreg(MB_SENSOR_ID+1, ui16ModbusRegister[0]);

      // Irradiance
      converted_float = SensorData.Irradiance;
      memcpy(ui16ModbusRegister, &converted_float, 4);  

      mb_tcp.Hreg(MB_IRRADIANCE, ui16ModbusRegister[1]);
      mb_tcp.Hreg(MB_IRRADIANCE+1, ui16ModbusRegister[0]);

      // Ambient temperature
      converted_float = SensorData.Ambient_Temp;
      memcpy(ui16ModbusRegister, &converted_float, 4);  

      mb_tcp.Hreg(MB_AMBIENT_TEMP, ui16ModbusRegister[1]);
      mb_tcp.Hreg(MB_AMBIENT_TEMP+1, ui16ModbusRegister[0]);

      // Cell temperature
      converted_float = SensorData.Cell_Temp;
      memcpy(ui16ModbusRegister, &converted_float, 4);  

      mb_tcp.Hreg(MB_CELL_TEMP, ui16ModbusRegister[1]);
      mb_tcp.Hreg(MB_CELL_TEMP+1, ui16ModbusRegister[0]);

      // Internal temperature
      converted_float = SensorData.Internal_Temp_BL;
      memcpy(ui16ModbusRegister, &converted_float, 4);  

      mb_tcp.Hreg(MB_INT_TEMP, ui16ModbusRegister[1]);
      mb_tcp.Hreg(MB_INT_TEMP+1, ui16ModbusRegister[0]);

      // Battery voltage
      converted_float = SensorData.Batt_Voltage_BL;
      memcpy(ui16ModbusRegister, &converted_float, 4);  

      mb_tcp.Hreg(MB_BATT_VOLT, ui16ModbusRegister[1]);
      mb_tcp.Hreg(MB_BATT_VOLT+1, ui16ModbusRegister[0]);

      // Solar panel voltage
      converted_float = SensorData.SP_Voltage_BL;
      memcpy(ui16ModbusRegister, &converted_float, 4);  

      mb_tcp.Hreg(MB_SP_VOLT, ui16ModbusRegister[1]);
      mb_tcp.Hreg(MB_SP_VOLT+1, ui16ModbusRegister[0]);
    }
}

void mqttCallback(char* topic, byte* payload, unsigned int length) {
  Serial.print("Message arrived [");
  Serial.print(topic);
  Serial.print("] ");
  for (int i = 0; i < length; i++) {
    Serial.print((char)payload[i]);
  }
  Serial.println();
}

void mqttReconnect() {
  // Loop until we're reconnected
  while (!mqttClient.connected()) {
    Serial.print("Attempting MQTT connection...");
    // Create a random client ID
    String clientId = "ESP32IrradianceSensor-";
    clientId += String(SENSOR_ID, DEC);
    // Attempt to connect
    if (mqttClient.connect(clientId.c_str())) {
      Serial.println("connected");
      // Once connected, publish an announcement...
      mqttClient.publish("outTopic", "connected!");
      // ... and resubscribe
      mqttClient.subscribe("inTopic");
    } else {
      Serial.print("failed, rc=");
      Serial.print(mqttClient.state());
      Serial.println(" try again in 5 seconds");
      // Wait 5 seconds before retrying
      delay(5000);
    }
  }
}


void setup()
{

  // Pini I/O
  pinMode(CS_Flash, OUTPUT);   
  pinMode(EN_5V, OUTPUT);       // EN 5V Supply
  pinMode(EN_CHARGE, OUTPUT);   // ~EN Charge
  pinMode(EN_RS485, OUTPUT);    // RS485 EN
  pinMode(RS485_DIR, OUTPUT);   // RS485 DIR
  pinMode(XBEE_SLEEP, OUTPUT);  // Xbee module sleep pin

  digitalWrite(CS_Flash, HIGH); // Deactivate/Lock flash memory
  digitalWrite(EN_5V, 1);
  digitalWrite(EN_CHARGE, 0);   
  digitalWrite(EN_RS485, 0);
  digitalWrite(RS485_DIR, 0);
  digitalWrite(XBEE_SLEEP, 1);  // put Xbee to sleep

  pinMode(CS_ADC, OUTPUT);      // ADC SS
  pinMode(IRQ_Pin, INPUT);
  digitalWrite(CS_ADC, HIGH);

  delay(1000);

  // Init ADC SPI
  vspi = new SPIClass(VSPI);
  vspi->begin(SPI_SCLK, SPI_MISO, SPI_MOSI, CS_ADC); // SCLK, MISO, MOSI, SS
  delay(5);

  // Debug Serial init
  Serial.begin(DEBUG_BAUD);

  while (!Serial)
  {
    ;
  }
  Serial.println();
  Serial.println();
  Serial.println("---Debug Serial interface initalized---");
  

  // Communication protocol selection
  if (transmission_protocol == PROTO_MB_RTU_SLAVE) {
    digitalWrite(EN_RS485, 1);
    Serial2.begin(RS485_BAUD, RS485_FORMAT, RS485_RX, RS485_TX);
    mb_rtu.begin(&Serial2);

    mb_rtu.slave(SLAVE_ID);
    init_mb_registers();
  }
  else 
    if (transmission_protocol == PROTO_MB_TCP_SLAVE) {
      Serial.println(" ");
      Serial.println("Connecting to WiFi network ...");
      WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    
      while (WiFi.status() != WL_CONNECTED) {
        delay(500);
        Serial.print(".");
      }
    
      Serial.println("");
      Serial.println("WiFi connected!");  
      Serial.print("IP address: ");
      Serial.println(WiFi.localIP());

      mb_tcp.server();
      init_mb_registers();
    }
    else
      if (transmission_protocol == PROTO_MQTT) {
        Serial.println(" ");
        Serial.println("Connecting to WiFi network ...");
        WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    
        while (WiFi.status() != WL_CONNECTED) {
          delay(500);
          Serial.print(".");
        }
      
        Serial.println("");
        Serial.println("WiFi connected!");
        Serial.print("IP address: ");
        Serial.println(WiFi.localIP());

        mqtt_server.fromString(MQTT_SERVER_IP);
        mqtt_port = MQTT_SERVER_PORT;    

        // Initiate MQTT client
        mqttClient.setServer(mqtt_server, mqtt_port);
        mqttClient.setCallback(mqttCallback);
        delay(500);
      }

  delay(100);


  //Increment boot number and print it every reboot
  ++bootCount;
  Serial.println(" ");
  Serial.println("Boot number: " + String(bootCount));

  //Print the wakeup reason for ESP32
  print_wakeup_reason();


  // Allocate memory for MPPT buffers
  sp_volt_buff = (float *)malloc((MAX_MPPT_DAC_STEPS + 1) * sizeof(float));
  sp_curr_buff = (float *)malloc((MAX_MPPT_DAC_STEPS + 1) * sizeof(float));
  mppt_buff = (float *)malloc((MAX_MPPT_DAC_STEPS + 1) * sizeof(float));
  batt_volt_buff = (float *)malloc((MAX_MPPT_DAC_STEPS + 1) * sizeof(float));
  batt_curr_buff = (float *)malloc((MAX_MPPT_DAC_STEPS + 1) * sizeof(float));


  if(transmission_protocol == PROTO_MB_RTU_SLAVE || transmission_protocol == PROTO_MB_TCP_SLAVE) {
  
      xTaskCreatePinnedToCore(
                    MB_Server_Proc,    // Task function.
                    "MB_Server",       // name of task. 
                    10000,             // Stack size of task
                    NULL,              // parameter of the task 
                    3,                 // priority of the task
                    &MB_Server,        // Task handle to keep track of created task
                    0);                // pin task to core 0                
    delay(500); 

    Serial.println("---Modbus server/slave task created successfully!---\n");
  }


  if (print_debug_info)
    Serial.println("Starting...");

}


void MB_Server_Proc(void * pvParameters) {
  Serial.print("MB Server/Slave running on core ");
  Serial.println(xPortGetCoreID());

  while(1) {
    if(transmission_protocol == PROTO_MB_RTU_SLAVE)
      mb_rtu.task();
    else
      mb_tcp.task();
    delay(10);
  }
}


bool ADC_init()
{
  bool adc_init_ok = 1;

  testADCrsp = write_CMD(0, CMD_UNLOCK);
  if (testADCrsp.cmd_error == 1)
  {
    adc_init_ok = 0;
  }
  delay(100);

  // Read ADC channels number
  testADCrsp = read_RREG(0, ADS131A04_ID_MSB);
  if (testADCrsp.cmd_error == 1 || adc_init_ok == 0)
  {
    delay(1000); // wait one sencond, then reset

    testADCrsp = write_CMD(0, CMD_RESET);
    if (testADCrsp.cmd_error == 0)
      if (print_debug_info)
        Serial.println("ADC reset OK!");
      else if (print_debug_info)
        Serial.println("ADC reset ERROR!");

    delay(100);

    testADCrsp = write_CMD(0, CMD_UNLOCK);
    if (testADCrsp.cmd_error == 0)
      if (print_debug_info)
        Serial.println("ADC unlock OK!");
    else
      if (print_debug_info)
        Serial.println("ADC unlock ERROR!");
    delay(100);
  }

  // Initial readings
  if (print_debug_info){
    Serial.println();
    Serial.println("---ADC before config---");

    // Read number of channels
    testADCrsp = read_RREG(0, ADS131A04_ID_MSB);
    if (testADCrsp.cmd_error == 0)
    {
      Serial.print("ADC channels number: ");
      Serial.println(testADCrsp.cmd_response);
    }
    else
      Serial.println("Read ADC channels number ERROR!!!");

    delay(100);

    // Chip revision read
    testADCrsp = read_RREG(0, ADS131A04_ID_LSB);
    if (testADCrsp.cmd_error == 0)
    {
      Serial.print("ADC revision number: ");
      Serial.println(testADCrsp.cmd_response);
    }
    else
      Serial.println("Read ADC revision number ERROR!!!");

    delay(100);

    // Read analog system config
    testADCrsp = read_RREG(0, ADS131A04_A_SYS_CFG);
    if (testADCrsp.cmd_error == 0)
    {
      Serial.print("ADC analog system config: ");
      Serial.println(testADCrsp.cmd_response, BIN);
    }
    else
      Serial.println("Read analog system config ERROR!!!");

    delay(100);

    // Read digital system config
    testADCrsp = read_RREG(0, ADS131A04_D_SYS_CFG);
    if (testADCrsp.cmd_error == 0)
    {
      Serial.print("ADC digital system config: ");
      Serial.println(testADCrsp.cmd_response, BIN);
    }
    else
      Serial.println("Read digital system config ERROR!!!");

    delay(100);

    // Read adc channel enable
    testADCrsp = read_RREG(0, ADS131A04_ADC_ENA);
    if (testADCrsp.cmd_error == 0)
    {
      Serial.print("ADC enabled channels: ");
      Serial.println(testADCrsp.cmd_response, BIN);
    }
    else
      Serial.println("Read enabled channels ERROR!!!");

    delay(100);

    // Read ADS131A04_STAT_1
    testADCrsp = read_RREG(0, ADS131A04_STAT_1);
    if (testADCrsp.cmd_error == 0)
    {
      Serial.print("ADC STAT_1: ");
      Serial.println(testADCrsp.cmd_response, BIN);
    }
    else
      Serial.println("Read STAT_1 ERROR!!!");

    delay(100);

    // Read ADS131A04_STAT_P
    testADCrsp = read_RREG(0, ADS131A04_STAT_P);
    if (testADCrsp.cmd_error == 0)
    {
      Serial.print("ADC STAT_P: ");
      Serial.println(testADCrsp.cmd_response, BIN);
    }
    else
      Serial.println("Read STAT_P ERROR!!!");

    delay(100);

    // Read ADS131A04_STAT_N
    testADCrsp = read_RREG(0, ADS131A04_STAT_N);
    if (testADCrsp.cmd_error == 0)
    {
      Serial.print("ADC STAT_N: ");
      Serial.println(testADCrsp.cmd_response, BIN);
    }
    else
      Serial.println("Read STAT_N ERROR!!!");

    delay(100);

    // Read ADS131A04_STAT_S
    testADCrsp = read_RREG(0, ADS131A04_STAT_S);
    if (testADCrsp.cmd_error == 0)
    {
      Serial.print("ADC STAT_S: ");
      Serial.println(testADCrsp.cmd_response, BIN);
    }
    else
      Serial.println("Read STAT_S ERROR!!!");

    delay(100);

    // Read ADS131A04_ERROR_CNT
    testADCrsp = read_RREG(0, ADS131A04_ERROR_CNT);
    if (testADCrsp.cmd_error == 0)
    {
      Serial.print("ADC ERROR_CNT ");
      Serial.println(testADCrsp.cmd_response, BIN);
    }
    else
      Serial.println("Read ERROR_CNT ERROR!!!");

    delay(100);

    // Read ADS131A04_STAT_M2
    testADCrsp = read_RREG(0, ADS131A04_STAT_M2);
    if (testADCrsp.cmd_error == 0)
    {
      Serial.print("ADC STAT_M2: ");
      Serial.println(testADCrsp.cmd_response, BIN);
    }
    else
      Serial.println("Read STAT_M2 ERROR!!!");

    delay(100);

    // 0xF8, charge pump, internal ref 4V
  }

  


  // Configure the ADC
  testADCrsp = write_WREG(0, ADS131A04_A_SYS_CFG, 0xE0); // 0x68-no charge pump, internal reference 2.422V, 0xE0-charge pump enabled, external voltage reference; 0xE8-charge pump enabled, internal reference enabled
  if (testADCrsp.cmd_error == 0)
  {
    if (print_debug_info)
      Serial.println("ADC write analog config OK!");
  }
  else {
    adc_init_ok = 0;
    if (print_debug_info)
      Serial.println("Write analog config ERROR!!!");
  }

  delay(100);

  testADCrsp = write_WREG(0, ADS131A04_D_SYS_CFG, 0x3C); // 0x3c-default, dynamic frame format, 0x3E-fixed frame format, crc disabled
  if (testADCrsp.cmd_error == 0)
  {
    if (print_debug_info)
      Serial.println("ADC write digital config OK!");
  }
  else {
    adc_init_ok = 0;
    if (print_debug_info)
      Serial.println("Write digital config ERROR!!!");
  }
    
  delay(100);

  testADCrsp = write_WREG(0, ADS131A04_CLK1, 0x0E); // CLKIN = 14
  if (testADCrsp.cmd_error == 0)
  {
    if (print_debug_info)
      Serial.println("ADC write CLK1 config OK!");
  }
  else {
    adc_init_ok = 0;
    if (print_debug_info)
      Serial.println("Write CLK1 config ERROR!!!");
  }

  delay(100);

  testADCrsp = write_WREG(0, ADS131A04_CLK2, 0xE0); // OSR = 4096, ICLK = 14
  if (testADCrsp.cmd_error == 0)
  {
    if (print_debug_info)
      Serial.println("ADC write CLK2 config OK!");
  }
  else {
    adc_init_ok = 0;
    if (print_debug_info)
      Serial.println("Write CLK2 config ERROR!!!");
  }

  delay(100);

  testADCrsp = write_WREG(1, ADS131A04_ADC_ENA, 0x0F); // all channels enabled
  if (testADCrsp.cmd_error == 0)
  {
    if (print_debug_info)
      Serial.println("ADC write enabled channels config OK!");
  }
  else {
    adc_init_ok = 0;
    if (print_debug_info)
      Serial.println("Write enabled channels config ERROR!!!");
  }

  delay(100);

  // Read again the config to check if set ok
  if (print_debug_info) {
  
    Serial.println();
    Serial.println("---ADC config after SETTING---");
    // Read channels number
    testADCrsp = read_RREG(1, ADS131A04_ID_MSB);
    if (testADCrsp.cmd_error == 0)
    {
      Serial.print("ADC channels number: ");
      Serial.println(testADCrsp.cmd_response);
    }
    else
      Serial.println("Read ADC channels number ERROR!!!");

    delay(100);

    // Read chip revision
    testADCrsp = read_RREG(1, ADS131A04_ID_LSB);
    if (testADCrsp.cmd_error == 0)
    {
      Serial.print("ADC revision number: ");
      Serial.println(testADCrsp.cmd_response);
    }
    else
      Serial.println("Read ADC revision number ERROR!!!");

    delay(100);

    // Read analog system config
    testADCrsp = read_RREG(1, ADS131A04_A_SYS_CFG);
    if (testADCrsp.cmd_error == 0)
    {
      Serial.print("ADC analog system config: ");
      Serial.println(testADCrsp.cmd_response, BIN);
    }
    else
      Serial.println("Read analog system config ERROR!!!");

    delay(100);

    // Read digital system config
    testADCrsp = read_RREG(1, ADS131A04_D_SYS_CFG);
    if (testADCrsp.cmd_error == 0)
    {
      Serial.print("ADC digital system config: ");
      Serial.println(testADCrsp.cmd_response, BIN);
    }
    else
      Serial.println("Read digital system config ERROR!!!");

    delay(100);

    // Read adc channel enable
    testADCrsp = read_RREG(1, ADS131A04_ADC_ENA);
    if (testADCrsp.cmd_error == 0)
    {
      Serial.print("ADC enabled channels: ");
      Serial.println(testADCrsp.cmd_response, BIN);
    }
    else
      Serial.println("Read enabled channels ERROR!!!");

    delay(100);

    // Read ADS131A04_STAT_1
    testADCrsp = read_RREG(1, ADS131A04_STAT_1);
    if (testADCrsp.cmd_error == 0)
    {
      Serial.print("ADC STAT_1: ");
      Serial.println(testADCrsp.cmd_response, BIN);
    }
    else
      Serial.println("Read STAT_1 ERROR!!!");

    delay(100);

    // Read ADS131A04_STAT_P
    testADCrsp = read_RREG(1, ADS131A04_STAT_P);
    if (testADCrsp.cmd_error == 0)
    {
      Serial.print("ADC STAT_P: ");
      Serial.println(testADCrsp.cmd_response, BIN);
    }
    else
      Serial.println("Read STAT_P ERROR!!!");

    delay(100);

    // Read ADS131A04_STAT_N
    testADCrsp = read_RREG(1, ADS131A04_STAT_N);
    if (testADCrsp.cmd_error == 0)
    {
      Serial.print("ADC STAT_N: ");
      Serial.println(testADCrsp.cmd_response, BIN);
    }
    else
      Serial.println("Read STAT_N ERROR!!!");

    delay(100);

    // Read ADS131A04_STAT_S
    testADCrsp = read_RREG(1, ADS131A04_STAT_S);
    if (testADCrsp.cmd_error == 0)
    {
      Serial.print("ADC STAT_S: ");
      Serial.println(testADCrsp.cmd_response, BIN);
    }
    else
      Serial.println("Read STAT_S ERROR!!!");

    delay(100);

    // Read ADS131A04_ERROR_CNT
    testADCrsp = read_RREG(1, ADS131A04_ERROR_CNT);
    if (testADCrsp.cmd_error == 0)
    {
      Serial.print("ADC ERROR_CNT ");
      Serial.println(testADCrsp.cmd_response, BIN);
    }
    else
      Serial.println("Read ERROR_CNT ERROR!!!");

    delay(100);

    // Read ADS131A04_STAT_M2
    testADCrsp = read_RREG(1, ADS131A04_STAT_M2);
    if (testADCrsp.cmd_error == 0)
    {
      Serial.print("ADC STAT_M2: ");
      Serial.println(testADCrsp.cmd_response, BIN);
    }
    else
      Serial.println("Read STAT_M2 ERROR!!!");

    delay(100);
    Serial.println();
  }

  // Execute ADC Wakeup
  testADCrsp = write_CMD(1, CMD_WAKEUP);
  if (testADCrsp.cmd_error == 0)
    if (print_debug_info)
      Serial.println("ADC Wakeup OK!");
  else {
    adc_init_ok = 0;
    if (print_debug_info)
      Serial.println("ADC Wakeup ERROR!");
  }
    
  delay(100);

  // Execute ADC Lock
  testADCrsp = write_CMD(1, CMD_LOCK);
  if (testADCrsp.cmd_error == 0)
    if (print_debug_info)
      Serial.println("ADC Lock OK!");
  else {
    adc_init_ok = 0;
    if (print_debug_info)
      Serial.println("ADC Lock ERROR!");
  }


  if (print_debug_info) {
    Serial.println();
    Serial.println("---ADC ready to operate---");
    Serial.println();
  }

  return adc_init_ok;
}

float calculate_voltage(uint32_t ch_val)
{

  float temp_float = 0.0;

  if (ch_val & (1 << 23))
  {
    ch_val |= 0xFF000000;
  }

  value_signed = *(int32_t *)(&ch_val);
  temp_float = float(value_signed) * 2.048 / 8388608;

  return temp_float;
}


int state = STATE_WAKEUP;
float val_canal = 0;
float sp_voltage = 0;
float sp_current = 0;
float batt_voltage = 0;
float batt_current = 0;
float lux = 0;
float ambient_temp = 0;
float cell_temp = 0;
float internal_temp = 0;
uint16_t dac_response;
int dac_return = 0;



void loop()
{
  delay(10);

  switch(state) {


    case STATE_WAKEUP:
      enable_batt_charge();   // Enable charge

      // Clear SensorData values
      memset(&SensorData, 0, sizeof(SensorData));

      if(force_allways_on == 1)
        state = STATE_SKIP_CHECKS;
      else
        state = STATE_CHECK_LIGHT;
      break;


    case STATE_CHECK_LIGHT:
      // Initialize wire library for i2c communication
      Wire.begin();
      delay(10);

      // Initialize light sensor
      // begin returns a boolean that can be used to detect setup problems.
      if (light_sensor.begin(BH1750::ONE_TIME_HIGH_RES_MODE))
      {
        if (print_debug_info)
          Serial.println(F("BH1750 Advanced begin"));

        // Light sensor is available
        // Read light sensor
        light_sensor.configure(BH1750::ONE_TIME_HIGH_RES_MODE);
        while (!light_sensor.measurementReady(true))
        {
          yield();
        }
        lux = light_sensor.readLightLevel();

        // Check if sun is up
        if (lux > LIGHT_THRESHOLD_DAY) {

          // Init temperature sensors and check if radiator temp is ok
          cell_temp_sensor.init(NULL);
          delay(1);
          ambient_temp_sensor.init(NULL);
          delay(1);
          internal_temp_sensor.init(NULL);
          delay(1);

          state = STATE_READ_TEMP;
        }    
        else { // Sun is down
          Serial.println("No sun->going to sleep");
          sleep_reason = SLEEP_NO_SUN;
          state = STATE_SLEEP;
        }
      }
      else
      { 
        if (print_debug_info)
          Serial.println(F("Error initialising BH1750"));

        state = STATE_CHECK_LIGHT;
      }

      break;

    case STATE_READ_TEMP:

      // Read temperature sensors
      cell_temp_sensor.setConvMode(TMP117_CMODE::CONTINUOUS);
      delay(1);
      cell_temp = cell_temp_sensor.getTemperature();
      Serial.println(" ");
      Serial.print("Cell temperature : ");
      Serial.print(cell_temp);
      Serial.println(" °C");
      cell_temp_sensor.setConvMode(TMP117_CMODE::SHUTDOWN);
      delay(1);

      ambient_temp_sensor.setConvMode(TMP117_CMODE::CONTINUOUS);
      delay(1);
      ambient_temp = ambient_temp_sensor.getTemperature();
      Serial.print("Ambient temperature : ");
      Serial.print(ambient_temp);
      Serial.println(" °C");
      ambient_temp_sensor.setConvMode(TMP117_CMODE::SHUTDOWN);
      delay(1);

      internal_temp_sensor.setConvMode(TMP117_CMODE::CONTINUOUS);
      delay(1);
      internal_temp = internal_temp_sensor.getTemperature();
      Serial.print("Internal temperature : ");
      Serial.print(internal_temp);
      Serial.println(" °C");
      internal_temp_sensor.setConvMode(TMP117_CMODE::SHUTDOWN);
      delay(1);

      // If the radiator temperature is ok, continue, else sleep
      if (internal_temp <= RADIATOR_MAX_TEMP) {
        state = STATE_INIT_ADC;
      }
      else {
        Serial.println("High radiator temperature->going to sleep");
        sleep_reason = SLEEP_HIGH_TEMP;
        state = STATE_SLEEP;
      }

      break;

    case STATE_SKIP_CHECKS:
      // Initialize wire library for i2c communication
      Wire.begin();
      delay(10);

      // Initialize light sensor
      if (light_sensor.begin(BH1750::ONE_TIME_HIGH_RES_MODE))
      {
        if (print_debug_info)
          Serial.println(F("BH1750 Advanced begin"));

        // Light sensor is available
        // Read light sensor
        light_sensor.configure(BH1750::ONE_TIME_HIGH_RES_MODE);
        while (!light_sensor.measurementReady(true))
        {
          yield();
        }
        lux = light_sensor.readLightLevel();
      }
      else
      { 
        if (print_debug_info) {
          Serial.println(F("Error initialising BH1750"));
          lux = 0;
        }
      }

      // Init temperature sensors and check if radiator temp is ok
      cell_temp_sensor.init(NULL);
      delay(1);
      ambient_temp_sensor.init(NULL);
      delay(1);
      internal_temp_sensor.init(NULL);
      delay(1);

      // Read temperature sensors
      cell_temp_sensor.setConvMode(TMP117_CMODE::CONTINUOUS);
      delay(1);
      cell_temp = cell_temp_sensor.getTemperature();
      Serial.println(" ");
      Serial.print("Cell temperature : ");
      Serial.print(cell_temp);
      Serial.println(" °C");
      cell_temp_sensor.setConvMode(TMP117_CMODE::SHUTDOWN);
      delay(1);

      ambient_temp_sensor.setConvMode(TMP117_CMODE::CONTINUOUS);
      delay(1);
      ambient_temp = ambient_temp_sensor.getTemperature();
      Serial.print("Ambient temperature : ");
      Serial.print(ambient_temp);
      Serial.println(" °C");
      ambient_temp_sensor.setConvMode(TMP117_CMODE::SHUTDOWN);
      delay(1);

      internal_temp_sensor.setConvMode(TMP117_CMODE::CONTINUOUS);
      delay(1);
      internal_temp = internal_temp_sensor.getTemperature();
      Serial.print("Internal temperature : ");
      Serial.print(internal_temp);
      Serial.println(" °C");
      internal_temp_sensor.setConvMode(TMP117_CMODE::SHUTDOWN);
      delay(1);


      state = STATE_INIT_ADC;

      break;

    case STATE_INIT_ADC:

      // Init ADC
      ADC_init();
      delay(200);

      // Attach ADC data ready interrupt
      read_done = 0;
      attachInterrupt(digitalPinToInterrupt(IRQ_Pin), ReadInterruptRequest, FALLING);

      Serial.println(" ");
      Serial.println("----------ADC values with LOAD disabled----------");

      after_adc_read_state = STATE_MPPT_DAC_ENABLE;
      state = STATE_READ_ADC;

      break;

    case STATE_READ_ADC:

      if (read_done == 0)
      {
        state = STATE_READ_ADC;
        break;
      }
      else
      {

        // Deactivate the intrerrupt
        detachInterrupt(IRQ_Pin);
        delay(10);

        if (print_debug_info) {
          Serial.println();
          Serial.println("-------------------------------------");
          Serial.print("Read command status: ");
          Serial.println(interruptRead.cmd_response, BIN);

          Serial.print("CH1 raw value: ");
          Serial.println(interruptRead.ch0, BIN);
          Serial.print("CH2 raw value: ");
          Serial.println(interruptRead.ch1, BIN);
          Serial.print("CH3 raw value: ");
          Serial.println(interruptRead.ch2, BIN);
          Serial.print("CH4 raw value: ");
          Serial.println(interruptRead.ch3, BIN);
        }

        // Channel 0
        val_canal = calculate_voltage(interruptRead.ch0); 
        sp_voltage = val_canal * 11.0;              // ch0 voltage divider ratio = 11
        Serial.print("Solar pannel voltage: ");
        Serial.println(sp_voltage);

        // Channel 1
        val_canal = calculate_voltage(interruptRead.ch1); 
        batt_voltage = val_canal * 11.0;            // ch1 voltage divider ratio = 11
        Serial.print("Battery voltage: ");
        Serial.println(batt_voltage);

        // Channel 2
        val_canal = calculate_voltage(interruptRead.ch2); 
        sp_current = val_canal / 0.1;               // ch2 100mOhm shunt resistor
        Serial.print("Solar pannel current: ");
        Serial.println(sp_current);

        // Channel 3
        val_canal = calculate_voltage(interruptRead.ch3);
        batt_current = val_canal / 0.1;             // ch3 100mOhm shunt resistor
        Serial.print("Battery current: ");
        Serial.println(batt_current);

        Serial.println();

        delay(100);

        if (print_debug_info) {
          // Read ADS131A04_STAT_1
          testADCrsp = read_RREG(1, ADS131A04_STAT_1);
          if (testADCrsp.cmd_error == 0)
          {
            Serial.print("ADC STAT_1: ");
            Serial.println(testADCrsp.cmd_response, BIN);
          }
          else
            Serial.println("Read STAT_1 ERROR!!!");

          delay(100);

          // Read ADS131A04_STAT_P
          testADCrsp = read_RREG(1, ADS131A04_STAT_P);
          if (testADCrsp.cmd_error == 0)
          {
            Serial.print("ADC STAT_P: ");
            Serial.println(testADCrsp.cmd_response, BIN);
          }
          else
            Serial.println("Read STAT_P ERROR!!!");

          delay(100);

          // Read ADS131A04_STAT_N
          testADCrsp = read_RREG(1, ADS131A04_STAT_N);
          if (testADCrsp.cmd_error == 0)
          {
            Serial.print("ADC STAT_N: ");
            Serial.println(testADCrsp.cmd_response, BIN);
          }
          else
            Serial.println("Read STAT_N ERROR!!!");

          delay(100);

          // Read ADS131A04_STAT_S
          testADCrsp = read_RREG(1, ADS131A04_STAT_S);
          if (testADCrsp.cmd_error == 0)
          {
            Serial.print("ADC STAT_S: ");
            Serial.println(testADCrsp.cmd_response, BIN);
          }
          else
            Serial.println("Read STAT_S ERROR!!!");

          delay(100);

          // Read ADS131A04_ERROR_CNT
          testADCrsp = read_RREG(1, ADS131A04_ERROR_CNT);
          if (testADCrsp.cmd_error == 0)
          {
            Serial.print("ADC ERROR_CNT ");
            Serial.println(testADCrsp.cmd_response, BIN);
          }
          else
            Serial.println("Read ERROR_CNT ERROR!!!");

          delay(100);

          // Read ADS131A04_STAT_M2
          testADCrsp = read_RREG(1, ADS131A04_STAT_M2);
          if (testADCrsp.cmd_error == 0)
          {
            Serial.print("ADC STAT_M2: ");
            Serial.println(testADCrsp.cmd_response, BIN);
          }
          else
            Serial.println("Read STAT_M2 ERROR!!!");

          Serial.println("-------------------------------------");

          delay(100);
        }

        delay(50);
      }

      // If we ended here for the initial ADC read
      if (after_adc_read_state == STATE_ENABLE_SP_LOAD)
        if (force_allways_on == 1){
          state = STATE_ENABLE_SP_LOAD;
        }
        else {
          if (batt_voltage >= BATT_MINIMUM_VOLTAGE && sp_voltage >= SP_MINIMUM_VOLTAGE) {
            state = STATE_ENABLE_SP_LOAD;
          }
          else {
            if (batt_voltage < BATT_MINIMUM_VOLTAGE) {
              Serial.println("Low battery voltage->going to sleep");
              sleep_reason = SLEEP_NO_BATT_VOLTAGE;          
            }
            else
              if (sp_voltage < SP_MINIMUM_VOLTAGE) {
                Serial.println("Low solar panel voltage->going to sleep");
                sleep_reason = SLEEP_NO_SP_VOLTAGE;
              }

            state = STATE_SLEEP;
          }
        }
      else
        if(after_adc_read_state == STATE_MPPT_DAC_ENABLE)
          state = STATE_MPPT_DAC_ENABLE;
        else
          // We ended here after the load activation
          state = STATE_DISABLE_SP_LOAD;
      
      break;

    case STATE_ENABLE_SP_LOAD:

      // Reset DAC
      dac_reset();
      delay(1);

      // Configure DAC
      dac_return = dac_set_gain();
      delay(1);

      // Disable battery charge
      disable_batt_charge();
      delay(2);

      dac_return = dac_set_sp_current(0.1);
      delay(1000);
      
      // Re-attach ADC data ready interrupt
      read_done = 0;
      attachInterrupt(digitalPinToInterrupt(IRQ_Pin), ReadInterruptRequest, FALLING);
      
      Serial.println("----------ADC values with LOAD enabled----------");

      after_adc_read_state = STATE_DISABLE_SP_LOAD;
      state = STATE_READ_ADC;

      break;


    case STATE_DISABLE_SP_LOAD:

      // Disable DAC output
      dac_return = dac_set_sp_current(0);
      Serial.print("Dac set output result: ");
      Serial.println(dac_return);
      delay(1);

      // Enable battery charging
      enable_batt_charge();

      // Put DAC in standby
      dac_return = dac_power_down();
      Serial.print("Dac power down result ");
      Serial.println(dac_return);
      delay(1);

      // Put ADC to sleep
      ADC_Standby();

      state = STATE_TRANSMIT_DATA;
      break;

    case STATE_MPPT_DAC_ENABLE:
      Serial.println("Started MPPT procedure");

      // Reset DAC
      dac_reset();
      delay(1);

      // Configure DAC
      dac_return = dac_set_gain();
      delay(1);

      // Disable battery charge
      disable_batt_charge();
      delay(2);

      dac_steps_count = 0;
      dac_mppt_value = 0;

      state = STATE_MPPT_DAC_STEP;
      break;

    case STATE_MPPT_DAC_STEP:

      if (dac_steps_count == 0) {   // First Step -> read ADC without battery and load
        dac_steps_count++;
        // Re-attach ADC data ready interrupt
        read_done = 0;
        attachInterrupt(digitalPinToInterrupt(IRQ_Pin), ReadInterruptRequest, FALLING);
      
        state = STATE_MPPT_READ_ADC;
      }
      else
        // Apply DAC steps
        if (dac_steps_count <= MAX_MPPT_DAC_STEPS) {
          dac_steps_count++;
          dac_mppt_value += (float)((float)SP_MAX_CURRENT / (float)(MAX_MPPT_DAC_STEPS));

          dac_return = dac_set_sp_current(dac_mppt_value);
          delay(10);

          // Re-attach ADC data ready interrupt
          read_done = 0;
          attachInterrupt(digitalPinToInterrupt(IRQ_Pin), ReadInterruptRequest, FALLING);
        
          state = STATE_MPPT_READ_ADC;
        }
        else {
          // Disable DAC
          dac_return = dac_set_sp_current(0);
          delay(1);

          // Enable battery charging
          enable_batt_charge();

          // Put DAC in standby
          dac_return = dac_power_down();
          delay(1);

          // Put ADC to sleep
          ADC_Standby();

          // Reset counters
          dac_steps_count = 0;
          dac_mppt_value = 0;

          state = STATE_TRANSMIT_DATA;

          Serial.println("Ended MPPT procedure");
        }

      break;

    case STATE_MPPT_READ_ADC:

      if (read_done == 0)
      {
        state = STATE_MPPT_READ_ADC;
        break;
      }
      else
      {

        // Deactivate the interrupt
        detachInterrupt(IRQ_Pin);
        delay(1);

        if (print_debug_info) {
          Serial.println();
          Serial.println("-------------------------------------");
          Serial.print("Read command status: ");
          Serial.println(interruptRead.cmd_response, BIN);

          Serial.print("CH1 raw value: ");
          Serial.println(interruptRead.ch0, BIN);
          Serial.print("CH2 raw value: ");
          Serial.println(interruptRead.ch1, BIN);
          Serial.print("CH3 raw value: ");
          Serial.println(interruptRead.ch2, BIN);
          Serial.print("CH4 raw value: ");
          Serial.println(interruptRead.ch3, BIN);
        }

        // Channel 0
        val_canal = calculate_voltage(interruptRead.ch0);
        sp_voltage = val_canal * 11.0;              // ch0 voltage divider ration = 11

        float volt_raw_low = 0.4565;
        float volt_raw_high = 22.63;
        float volt_raw_range = volt_raw_high - volt_raw_low;
        float volt_ref_low = 0.5;
        float volt_ref_high = 23;
        float volt_ref_range = volt_ref_high - volt_ref_low;

        sp_voltage = (sp_voltage - volt_raw_low) * (volt_ref_range / volt_raw_range) + volt_ref_low;

        // Channel 1
        val_canal = calculate_voltage(interruptRead.ch1); 
        batt_voltage = val_canal * 11.0;            // ch1 voltage divider ration = 11

        // Channel 2
        val_canal = calculate_voltage(interruptRead.ch2);
        sp_current = val_canal / 0.1;               // ch2 100mOhm shunt resistor
 
        // Channel 3
        val_canal = calculate_voltage(interruptRead.ch3); 
        batt_current = val_canal / 0.1;             // ch3 100mOhm shunt resistor

        if (print_debug_info) {
          // Read ADS131A04_STAT_1
          testADCrsp = read_RREG(1, ADS131A04_STAT_1);
          if (testADCrsp.cmd_error == 0)
          {
            Serial.print("ADC STAT_1: ");
            Serial.println(testADCrsp.cmd_response, BIN);
          }
          else
            Serial.println("Read STAT_1 ERROR!!!");

          delay(100);

          // Read ADS131A04_STAT_P
          testADCrsp = read_RREG(1, ADS131A04_STAT_P);
          if (testADCrsp.cmd_error == 0)
          {
            Serial.print("ADC STAT_P: ");
            Serial.println(testADCrsp.cmd_response, BIN);
          }
          else
            Serial.println("Read STAT_P ERROR!!!");

          delay(100);

          // Read ADS131A04_STAT_N
          testADCrsp = read_RREG(1, ADS131A04_STAT_N);
          if (testADCrsp.cmd_error == 0)
          {
            Serial.print("ADC STAT_N: ");
            Serial.println(testADCrsp.cmd_response, BIN);
          }
          else
            Serial.println("Read STAT_N ERROR!!!");

          delay(100);

          // Read ADS131A04_STAT_S
          testADCrsp = read_RREG(1, ADS131A04_STAT_S);
          if (testADCrsp.cmd_error == 0)
          {
            Serial.print("ADC STAT_S: ");
            Serial.println(testADCrsp.cmd_response, BIN);
          }
          else
            Serial.println("Read STAT_S ERROR!!!");

          delay(100);

          // Read ADS131A04_ERROR_CNT
          testADCrsp = read_RREG(1, ADS131A04_ERROR_CNT);
          if (testADCrsp.cmd_error == 0)
          {
            Serial.print("ADC ERROR_CNT ");
            Serial.println(testADCrsp.cmd_response, BIN);
          }
          else
            Serial.println("Read ERROR_CNT ERROR!!!");

          delay(100);

          // Read ADS131A04_STAT_M2
          testADCrsp = read_RREG(1, ADS131A04_STAT_M2);
          if (testADCrsp.cmd_error == 0)
          {
            Serial.print("ADC STAT_M2: ");
            Serial.println(testADCrsp.cmd_response, BIN);
          }
          else
            Serial.println("Read STAT_M2 ERROR!!!");

          Serial.println("-------------------------------------");

          delay(100);
        }

      
        // Save data in buffers

        sp_volt_buff[dac_steps_count-1] = sp_voltage;
        sp_curr_buff[dac_steps_count-1] = sp_current;    
        batt_volt_buff[dac_steps_count-1] = batt_voltage;
        batt_curr_buff[dac_steps_count-1] = batt_current;
      }


      state = STATE_MPPT_DAC_STEP;
      break;

    case STATE_TRANSMIT_DATA:

      // Calculate MPPT
      max_mppt_p = 0;
      max_mppt_index = 0;

      for (int k=1; k<=MAX_MPPT_DAC_STEPS; k++) {
        sp_curr_buff[k] = abs(abs(sp_curr_buff[k]));
        sp_volt_buff[k] = abs(sp_volt_buff[k]);
        mppt_buff[k] = sp_volt_buff[k] * sp_curr_buff[k];

        if(mppt_buff[k] > max_mppt_p) {
          max_mppt_p = mppt_buff[k];
          max_mppt_index = k;
        }

        if(print_debug_info) {
          Serial.print("SP Voltage: ");
          Serial.print(sp_volt_buff[k]);
          Serial.print("\t");
          Serial.print("Sp Current: ");
          Serial.print(sp_curr_buff[k]);
          Serial.print("\t");
          Serial.print("Sp Power: ");
          Serial.println(mppt_buff[k]);
        }

      }

      if(max_mppt_p < 0.01)
        SensorData.Irradiance = 0;
      else {
        SensorData.Irradiance = 28.7679 + 321.674*max_mppt_p - 4.6531*cell_temp - 42.2376*pow(max_mppt_p,2) - 3.4057*max_mppt_p*cell_temp + 0.218*pow(cell_temp,2) - 0.3392*pow(max_mppt_p,3) + 1.2227*pow(max_mppt_p,2)*cell_temp + 0.0085*max_mppt_p*pow(cell_temp,2) - 0.0024*pow(cell_temp,3);                    //TODO
        
        if(SensorData.Irradiance < 0)
          SensorData.Irradiance = 0;
        else
          if(SensorData.Irradiance > 1200)
            SensorData.Irradiance = 1200;
      }
      
      SensorData.Sensor_ID = (uint8_t)SENSOR_ID;
      SensorData.Ambient_Temp = ambient_temp;
      SensorData.Cell_Temp = cell_temp;
      SensorData.Internal_Temp_AL = internal_temp;  
      SensorData.Internal_Temp_BL = internal_temp;
      SensorData.Light_Level = lux;

      SensorData.Batt_Voltage_BL = batt_volt_buff[0];    
      SensorData.Batt_Current_BL = batt_curr_buff[0];    
      SensorData.SP_Voltage_BL = sp_volt_buff[0];        
      SensorData.SP_Current_BL = sp_curr_buff[0];        
      SensorData.Batt_Voltage_AL = batt_volt_buff[MAX_MPPT_DAC_STEPS];    
      SensorData.Batt_Current_AL = batt_curr_buff[MAX_MPPT_DAC_STEPS];   
      SensorData.SP_Voltage_AL = sp_volt_buff[MAX_MPPT_DAC_STEPS];        
      SensorData.SP_Current_AL = sp_curr_buff[MAX_MPPT_DAC_STEPS];        

      SensorData.MPPT_P = max_mppt_p;                        
      SensorData.MPPT_U = sp_volt_buff[max_mppt_index];      
      SensorData.MPPT_I = sp_curr_buff[max_mppt_index];     
      
      // Update MB registers
      if (transmission_protocol == PROTO_MB_RTU_SLAVE || transmission_protocol == PROTO_MB_TCP_SLAVE)
        update_mb_registers();


      if (transmission_protocol == PROTO_XBEE) {
        USART_init(XBEE_BAUD);   // init xbee UART
        delay(100);

        enable_xbee();
        delay(500);

        Packet_TransmitFullPacket(COMM_TEST,(uint8_t *)&SensorData, sizeof(SensorData));
        Serial.println(" ");
        Serial.println("Xbee message transmitted!");
        delay(500);
        disable_xbee();

        delay(5000);
      }


      if (transmission_protocol == PROTO_MQTT) {
          // Send data to MQTT server
        if (!mqttClient.connected()) {
          mqttReconnect();
        }
        
        mqttClient.loop();
          
        doc["id"] = SENSOR_ID;
        doc["irradiance"] = SensorData.Irradiance;
        doc["amb_t"] = SensorData.Ambient_Temp;
        doc["cell_t"] = SensorData.Cell_Temp;
        doc["int_t"] = SensorData.Internal_Temp_BL;
        doc["batt_v"] = SensorData.Batt_Voltage_BL;
        doc["sp_v"] = SensorData.SP_Voltage_BL;

        serializeJson(doc, output);
        mqttClient.publish("/irr_sensors/data", output);
      }


      if (transmission_protocol == PROTO_MB_RTU_SLAVE || transmission_protocol == PROTO_MB_TCP_SLAVE || transmission_protocol == PROTO_MQTT)
        state = STATE_SKIP_CHECKS;
      else {
        sleep_reason = SLEEP_SHORT;
        state = STATE_SLEEP;
      }


      
      break;

    case STATE_SLEEP:

      Serial.println(" ");

      switch(sleep_reason) {
        
        case SLEEP_NO_SUN:
          esp_sleep_time = uS_TO_S_FACTOR * SLEEP_TIME_NO_SUN;
          Serial.println("Setup ESP32 to sleep for every " + String(SLEEP_TIME_NO_SUN) + " seconds");
          break;

        case SLEEP_HIGH_TEMP:
          esp_sleep_time = uS_TO_S_FACTOR * SLEEP_TIME_HIGH_TEMP;
          Serial.println("Setup ESP32 to sleep for every " + String(SLEEP_TIME_HIGH_TEMP) + " seconds");
          break;
        
        case SLEEP_NO_BATT_VOLTAGE:
          esp_sleep_time = uS_TO_S_FACTOR * SLEEP_TIME_NO_BATT_VOLTAGE;
          Serial.println("Setup ESP32 to sleep for every " + String(SLEEP_TIME_NO_BATT_VOLTAGE) + " seconds");
          break;

        case SLEEP_NO_SP_VOLTAGE:
          esp_sleep_time = uS_TO_S_FACTOR * SLEEP_TIME_NO_SP_VOLTAGE;
          Serial.println("Setup ESP32 to sleep for every " + String(SLEEP_TIME_NO_SP_VOLTAGE) + " seconds");
          break;

        case SLEEP_SHORT:
          esp_sleep_time = uS_TO_S_FACTOR * SLEEP_TIME_SHORT;
          Serial.println("Setup ESP32 to sleep for every " + String(SLEEP_TIME_SHORT) + " seconds");
          break;

        default:
          esp_sleep_time = uS_TO_S_FACTOR * SLEEP_TIME_SHORT;
          Serial.println("Setup ESP32 to sleep for every " + String(SLEEP_TIME_SHORT) + " seconds");
          break;
      }
      

      esp_sleep_enable_timer_wakeup(esp_sleep_time);
      


      Serial.println("Going to sleep now");
      Serial.flush(); 
      esp_deep_sleep_start();
      Serial.println("This will never be printed");


      state = STATE_WAKEUP;
      break;
    
    default:
      break;
  }


  
}




void serialEventRun()
{
  
  
	while (Serial1.available()) {
    
    uint8_t b = Serial1.read(); // fetch the received byte

    Frame_Recv_Data(&recv_frame, b);
    if (Frame_Recv_IsComplete(&recv_frame)) {
      if (cur_command != COMM_IDLE) {
        // the previous request was not yet satisfied... just discard this one
      } else {
        // we have a packet! analyze it
        int8_t err = Packet_CheckFrame(recv_frame.payload, recv_frame.len);

        if (err == PACKET_VALID) {
          // yay! check the type of the request
          PacketHeader *header = Packet_Get_Header(recv_frame.payload);
          cur_command = header->type;
          
        } else if (err == PACKET_CRC_ERROR) {
          // should reply with NACK for fail-fast behavior
          cur_command = COMM_CRC_ERROR;
          Serial.println("comm_crc_error");
          
        } else {
            cur_command = COMM_NACK;
            Serial.println("comm_nack");
          }
        // DEBUG: reflect back the packet
        /* Packet_TransmitFullPacket(0, 0x66, recv_frame.payload, recv_frame.len); */
        /* cur_command = COMM_IDLE; */
        /* Frame_Recv_Discard(&recv_frame); */
      }
    }
    else
      ;
  }
}





void execute_command(uint8_t command)
{
	uint8_t* payload = Packet_Get_Data(recv_frame.payload);
	
	if (command == COMM_IDLE) {
    Serial.println("idle");
		return;
  }
	if (command == COMM_EMERGENCY) {
    Serial.println("emergency");
		return;
	}
	
	if (command == COMM_NACK) {
    Serial.println("nack");
		return;
	}
	if (command == COMM_CRC_ERROR) {
    Serial.println("error");
		return;
	}
	
}











TexasADC_response ADC_QuickRead()
{
  TexasADC_response ADC_response;
  uint8_t in_buffer[15];
  uint8_t temp1 = 0;
  uint8_t temp0 = 0;
  int i = 0;

  vspi->beginTransaction(ADCSettings);
  digitalWrite(CS_ADC, LOW); // pull SS slow to prep other end for transfer

  // Transmit 6 dummy words
  for (i = 0; i < 15; i++)
    in_buffer[i] = vspi->transfer(0x00);

  digitalWrite(CS_ADC, HIGH); // pull ss high to signify end of data transfer
  vspi->endTransaction();

  ADC_response.cmd_response = (uint32_t)((in_buffer[0] << 8) | (in_buffer[1]));

  ADC_response.ch0 = (uint32_t)(((uint32_t)in_buffer[3] << 16) | ((uint32_t)in_buffer[4] << 8) | ((uint32_t)in_buffer[5]));
  ADC_response.ch1 = (uint32_t)(((uint32_t)in_buffer[6] << 16) | ((uint32_t)in_buffer[7] << 8) | ((uint32_t)in_buffer[8]));
  ADC_response.ch2 = (uint32_t)(((uint32_t)in_buffer[9] << 16) | ((uint32_t)in_buffer[10] << 8) | ((uint32_t)in_buffer[11]));
  ADC_response.ch3 = (uint32_t)(((uint32_t)in_buffer[12] << 16) | ((uint32_t)in_buffer[13] << 8) | ((uint32_t)in_buffer[14]));

  // Calculate CRC and compare with received CRC
  ADC_response.crcError = 0;

  return ADC_response;
}

TexasADC_response ADC_Write(uint16_t write_val)
{
  TexasADC_response ADC_response;
  uint8_t in_buffer[15];
  uint8_t temp1 = 0;
  uint8_t temp0 = 0;
  int i = 0;

  vspi->beginTransaction(ADCSettings);
  digitalWrite(CS_ADC, LOW); // pull SS slow to prep other end for transfer

  temp1 = (uint8_t)((write_val >> 8) & 0xff);
  temp0 = (uint8_t)(write_val & 0xff);

  in_buffer[0] = vspi->transfer(temp1);
  in_buffer[1] = vspi->transfer(temp0);
  in_buffer[2] = vspi->transfer(0x00);

  // Transmit the following words (4xDummy Words)
  for (i = 0; i < 12; i++)
    in_buffer[i + 3] = vspi->transfer(0x00);

  digitalWrite(CS_ADC, HIGH); // pull ss high to signify end of data transfer
  vspi->endTransaction();

  // Read the command response

  vspi->beginTransaction(ADCSettings);
  digitalWrite(CS_ADC, LOW); // pull SS slow to prep other end for transfer

  // 5 Words with 3 bytes each
  for (i = 0; i < 15; i++)
    in_buffer[i] = vspi->transfer(0x00);

  digitalWrite(CS_ADC, HIGH); // pull ss high to signify end of data transfer
  vspi->endTransaction();

  ADC_response.cmd_response = (uint32_t)((in_buffer[0] << 8) | (in_buffer[1]));


  ADC_response.ch0 = (uint32_t)(((uint32_t)in_buffer[3] << 16) | ((uint32_t)in_buffer[4] << 8) | ((uint32_t)in_buffer[5]));
  ADC_response.ch1 = (uint32_t)(((uint32_t)in_buffer[6] << 16) | ((uint32_t)in_buffer[7] << 8) | ((uint32_t)in_buffer[8]));
  ADC_response.ch2 = (uint32_t)(((uint32_t)in_buffer[9] << 16) | ((uint32_t)in_buffer[10] << 8) | ((uint32_t)in_buffer[11]));
  ADC_response.ch3 = (uint32_t)(((uint32_t)in_buffer[12] << 16) | ((uint32_t)in_buffer[13] << 8) | ((uint32_t)in_buffer[14]));
  ADC_response.crc = (uint16_t)((in_buffer[15] << 8) | (in_buffer[16]));

  // Calculate CRC and compare with received CRC
  ADC_response.crcError = 0;

  return ADC_response;
}

TexasADC_response ADC_Write_init(uint16_t write_val)
{
  TexasADC_response ADC_response;
  uint8_t in_buffer[3];
  uint8_t temp1 = 0;
  uint8_t temp0 = 0;
  int i = 0;

  vspi->beginTransaction(ADCSettings);
  digitalWrite(CS_ADC, LOW); // pull SS slow to prep other end for transfer

  temp1 = (uint8_t)((write_val >> 8) & 0xff);
  temp0 = (uint8_t)(write_val & 0xff);

  in_buffer[0] = vspi->transfer(temp1);
  in_buffer[1] = vspi->transfer(temp0);
  in_buffer[2] = vspi->transfer(0x00);

  digitalWrite(CS_ADC, HIGH); // pull ss high to signify end of data transfer
  vspi->endTransaction();

  // Read the command response

  vspi->beginTransaction(ADCSettings);
  digitalWrite(CS_ADC, LOW); // pull SS slow to prep other end for transfer

  for (i = 0; i < 3; i++)
    in_buffer[i] = vspi->transfer(0x00);

  // delay(10);

  digitalWrite(CS_ADC, HIGH); // pull ss high to signify end of data transfer
  vspi->endTransaction();

  ADC_response.cmd_response = (uint32_t)((in_buffer[0] << 8) | (in_buffer[1]));

  ADC_response.ch0 = 0;
  ADC_response.ch1 = 0;
  ADC_response.ch2 = 0;
  ADC_response.ch3 = 0;
  ADC_response.crc = 0;

  // Calculate CRC and compare with received CRC
  ADC_response.crcError = 0;

  return ADC_response;
}

TexasADC_response read_RREG(uint16_t cmd_type, uint16_t reg_addr)
{
  TexasADC_response write_response;
  uint16_t cmd_word = 0;

  cmd_word = (uint16_t)((uint16_t)CMD_RREG | (uint16_t)(reg_addr << 8));

  if (cmd_type == 0)
  { // Dinamic format

    write_response = ADC_Write_init(cmd_word);
  }
  else
  { // Fixed format
    write_response = ADC_Write(cmd_word);
  }

  write_response.cmd_error = 0;

  switch (reg_addr)
  {

  case ADS131A04_ID_MSB:
    if ((uint8_t)((write_response.cmd_response >> 8) & 0xff) != (uint8_t)((cmd_word >> 8) & 0xff))
    {
      write_response.cmd_response = write_response.cmd_response + 0x100000;
      write_response.cmd_error = 1;
    }
    else
      write_response.cmd_response = write_response.cmd_response & 0xff;
    break;

  case ADS131A04_ID_LSB:
    if ((uint8_t)((write_response.cmd_response >> 8) & 0xff) != (uint8_t)((cmd_word >> 8) & 0xff))
    {
      write_response.cmd_response = write_response.cmd_response + 0x100000; 
      write_response.cmd_error = 1;
    }
    else
      write_response.cmd_response = write_response.cmd_response & 0xff; 
    break;

  case ADS131A04_STAT_1:
    if ((uint8_t)((write_response.cmd_response >> 8) & 0xff) != (uint8_t)((cmd_word >> 8) & 0xff))
    {
      write_response.cmd_response = write_response.cmd_response + 0x100000;
      write_response.cmd_error = 1;
    }
    else
      write_response.cmd_response = write_response.cmd_response & 0xff; 
    break;

  case ADS131A04_STAT_P:
    if ((uint8_t)((write_response.cmd_response >> 8) & 0xff) != (uint8_t)((cmd_word >> 8) & 0xff))
    {
      write_response.cmd_response = write_response.cmd_response + 0x100000; 
      write_response.cmd_error = 1;
    }
    else
      write_response.cmd_response = write_response.cmd_response & 0xff; 
    break;

  case ADS131A04_STAT_N:
    if ((uint8_t)((write_response.cmd_response >> 8) & 0xff) != (uint8_t)((cmd_word >> 8) & 0xff))
    {
      write_response.cmd_response = write_response.cmd_response + 0x100000; 
      write_response.cmd_error = 1;
    }
    else
      write_response.cmd_response = write_response.cmd_response & 0xff; 
    break;

  case ADS131A04_STAT_S:
    if ((uint8_t)((write_response.cmd_response >> 8) & 0xff) != (uint8_t)((cmd_word >> 8) & 0xff))
    {
      write_response.cmd_response = write_response.cmd_response + 0x100000; 
      write_response.cmd_error = 1;
    }
    else
      write_response.cmd_response = write_response.cmd_response & 0xff;
    break;

  case ADS131A04_ERROR_CNT:
    if ((uint8_t)((write_response.cmd_response >> 8) & 0xff) != (uint8_t)((cmd_word >> 8) & 0xff))
    {
      write_response.cmd_response = write_response.cmd_response + 0x100000;
      write_response.cmd_error = 1;
    }
    else
      write_response.cmd_response = write_response.cmd_response & 0xff;
    break;

  case ADS131A04_STAT_M2:
    if ((uint8_t)((write_response.cmd_response >> 8) & 0xff) != (uint8_t)((cmd_word >> 8) & 0xff))
    {
      write_response.cmd_response = write_response.cmd_response + 0x100000;
      write_response.cmd_error = 1;
    }
    else
      write_response.cmd_response = write_response.cmd_response & 0xff;
    break;

  case ADS131A04_A_SYS_CFG:
    if ((uint8_t)((write_response.cmd_response >> 8) & 0xff) != (uint8_t)((cmd_word >> 8) & 0xff))
    {
      write_response.cmd_response = write_response.cmd_response + 0x100000;
      write_response.cmd_error = 1;
    }
    else
      write_response.cmd_response = write_response.cmd_response & 0xff;
    break;

  case ADS131A04_D_SYS_CFG:
    if ((uint8_t)((write_response.cmd_response >> 8) & 0xff) != (uint8_t)((cmd_word >> 8) & 0xff))
    {
      write_response.cmd_response = write_response.cmd_response + 0x100000;
      write_response.cmd_error = 1;
    }
    else
      write_response.cmd_response = write_response.cmd_response & 0xff;
    break;

  case ADS131A04_ADC_ENA:
    if ((uint8_t)((write_response.cmd_response >> 8) & 0xff) != (uint8_t)((cmd_word >> 8) & 0xff))
    {
      write_response.cmd_response = write_response.cmd_response + 0x100000;
      write_response.cmd_error = 1;
    }
    else
      write_response.cmd_response = write_response.cmd_response & 0xff;
    break;

  default:
    break;
  }

  return write_response;
}

TexasADC_response write_WREG(uint16_t cmd_type, uint16_t reg_addr, uint8_t reg_val)
{
  TexasADC_response write_response;
  uint16_t cmd_word = 0;

  cmd_word = (uint16_t)((uint16_t)CMD_WREG | (uint16_t)(reg_addr << 8) | (uint16_t)reg_val);

  if (cmd_type == 0)
  { // Dinamic format

    write_response = ADC_Write_init(cmd_word);
  }
  else
  { // Fixed format
    write_response = ADC_Write(cmd_word);
  }

  if ((uint8_t)(write_response.cmd_response & 0xFF) != reg_val)
    write_response.cmd_error = 1;
  else
    write_response.cmd_error = 0;

  return write_response;
}

TexasADC_response write_CMD(uint16_t cmd_type, uint16_t reg_addr)
{
  TexasADC_response write_response;
  uint16_t cmd_word = 0;

  cmd_word = reg_addr;

  if (cmd_type == 0)
  { // Dinamic format

    write_response = ADC_Write_init(cmd_word);
  }
  else
  { // Fixed format
    write_response = ADC_Write(cmd_word);
  }

  write_response.cmd_error = 0;

  switch (reg_addr)
  {

  case CMD_RESET:
    if (write_response.cmd_response != CMD_RESET_RSP)
    {
      write_response.cmd_response = write_response.cmd_response + 0x100000;
      write_response.cmd_error = 1;
    }
    break;

  case CMD_UNLOCK:
    if (write_response.cmd_response != CMD_UNLOCK_RSP)
    {
      write_response.cmd_response = write_response.cmd_response + 0x100000;
      write_response.cmd_error = 1;
    }
    break;

  case CMD_LOCK:
    if (write_response.cmd_response != CMD_LOCK_RSP)
    {
      write_response.cmd_response = write_response.cmd_response + 0x100000;
      write_response.cmd_error = 1;
    }
    break;

  case CMD_STANDBY:
    if (write_response.cmd_response != CMD_STANDBY_RSP)
    {
      write_response.cmd_response = write_response.cmd_response + 0x100000;
      write_response.cmd_error = 1;
    }
    break;

  case CMD_WAKEUP:
    if (write_response.cmd_response != CMD_WAKEUP_RSP)
    {
      write_response.cmd_response = write_response.cmd_response + 0x100000;
      write_response.cmd_error = 1;
    }
    break;

  default:
    break;
  }

  return write_response;
}


int  ADC_Standby() {
  TexasADC_response testADCrsp;
  int adc_standby_ok = 1;

  // Execute ADC unlock
  testADCrsp = write_CMD(0, CMD_UNLOCK);
  if (testADCrsp.cmd_error == 1)
  {
    adc_standby_ok = 0;
  }
  delay(5);

  // Execute ADC Standby
  testADCrsp = write_CMD(1, CMD_STANDBY);
  if (testADCrsp.cmd_error == 0)
      ;
  else {
    adc_standby_ok = 0;
    Serial.println("ADC STANDBY ERROR!");
  }

  delay(5);

  // Deactivate channels

  testADCrsp = write_WREG(1, ADS131A04_ADC_ENA, 0x00); // all channels disabled
  if (testADCrsp.cmd_error == 0)
  {
    ;
  }
  else {
    adc_standby_ok = 0;
    Serial.println("Write disable channels config ERROR!!!");
  }

  delay(5);

  return adc_standby_ok;
}