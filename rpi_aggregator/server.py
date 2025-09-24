from framing import FramingProtocol
from driver import SerialDriver
from libcrc import check_crc
import crcmod
from paho.mqtt import client as mqtt_client
import paho.mqtt.publish as publish
from paho.mqtt.enums import MQTTProtocolVersion
import json

import mysql.connector
import time, sys, datetime
import os
import struct
global frame
global serialDriver

global db_connected
global serial_connected

global STATE_SERIAL_CONNEC
global STATE_SERIAL_DISCONNECT
global STATE_DB_CONNECT
global STATE_DB_DISCONNECT
global STATE_READ_DATA
global STATE_INSERT_DB

global state

db_connected = False
serial_connected = False

STATE_SERIAL_CONNECT = 0
STATE_SERIAL_DISCONNECT = 1
STATE_DB_CONNECT = 2
STATE_DB_DISCONNECT = 3
STATE_READ_DATA = 4
STATE_INSERT_DB = 5
STATE_MQTT_TRANSMIT = 6

state = STATE_SERIAL_CONNECT

WRITE_DB_MYSQL = 1      # If 0, the collected data will be transmitted through MQTT
MQTT_SERVER = "IP address"
MQTT_PORT = 1883
MQTT_TOPIC = "MQTT_TOPIC"
CLIENT_ID = "Irradiance_Gateway"


mqtt_sensor_data = {
    "id": 1,
    "irradiance": 0,
    "amb_t": 0,
    "cell_t": 0,
    "int_t": 0,
    "batt_v": 0,
    "sp_v": 0
}


def connect_mqtt():
    def on_connect(client, userdata, flags, rc, properties):
        if rc == 0:
            print("Connected to MQTT Broker!")
        else:
            print("Failed to connect, return code %d\n", rc)

    client = mqtt_client.Client(client_id=CLIENT_ID, callback_api_version=mqtt_client.CallbackAPIVersion.VERSION2)

    client.on_connect = on_connect
    client.connect(MQTT_SERVER, MQTT_PORT)
    return client


def publish(client, topic, msg):
    result = client.publish(topic, msg)
    status = result[0]
    
    if status == 0:
        print(f"Message published to MQTT topic {topic} !")
    else:
        print(f"Failed to publish message to topic {topic}")



if __name__ == '__main__':

    if (WRITE_DB_MYSQL == 1):
        print("Gateway started with MySQL DB connection! \n")
    else:
        print("Gateway started with MQTT connection! \n")

    try:
        while (True):

            
                if (state == STATE_SERIAL_CONNECT):
                    if(not serial_connected):
                        try:
                            serialDriver = SerialDriver("/dev/ttyUSBX", baud_rate = 9600)

                            """ Open the comm port"""
                            serialDriver.open()

                            """ Check if the port is open"""
                            if(serialDriver.is_open()):
                                print("Com port connected!")
                            else:
                                print("Error! Com port not available!")

                            """ Glush the input buffer"""
                            frame = FramingProtocol(serialDriver)
                            frame.flush_input()

                            serial_connected = True

                            if (WRITE_DB_MYSQL == 1):
                                state = STATE_DB_CONNECT
                            else:
                                state = STATE_READ_DATA
                        except Exception as ex:
                            serial_connected = False
                            print("Serial port open failed " + str(ex))
                            state = STATE_SERIAL_CONNECT

                elif (state == STATE_SERIAL_DISCONNECT):
                    try:
                        SerialDriver.close()
                        serial_connected = False
                        print("Serial port closed!")
                    except Exception as ex:
                        serial_connected = False
                        print("Serial port close failed: " + str(ex))
                    
                    state = STATE_SERIAL_CONNECT
                    
                elif (state == STATE_DB_CONNECT):
                    # Connect to database
                    if(not db_connected):
                        try:
                            mydb = mysql.connector.connect(
                            host="DB IP address",
                            user="username",
                            password="password",
                            database="database"
                            )

                            mycursor = mydb.cursor()

                            db_connected = True
                            state = STATE_READ_DATA

                            print("DB connected!")
                        except Exception as ex:
                            db_connected = False
                            state = STATE_DB_CONNECT
                            print("DB connection error: " + str(ex))

                elif (state == STATE_DB_DISCONNECT):
                    try:
                        mydb.close()
                        mycursor.close()
                        db_connected = False
                        print("DB disconnected")
                    except Exception as ex:
                        db_connected = False
                        print("DB connection close failed: " + str(ex))

                    state = STATE_DB_CONNECT

                elif (state == STATE_READ_DATA):                   
                            
                    try:
                        data = bytearray()
                        data = frame.read_frame(False, 5)


                        if (data is not None):
                            if (len(data) >= 3):

                                try:
                                    rezultat = check_crc(data)
                                
                                
                                    if (rezultat == True):
                                        ct = datetime.datetime.now()
                                        SensorData = struct.unpack("<Bfffffffffffffffff",data[1:len(data)-2])

                                        if (WRITE_DB_MYSQL == 1):
                                            state = STATE_INSERT_DB
                                        else:
                                            state = STATE_MQTT_TRANSMIT

                                    else:
                                        ct = datetime.datetime.now()
                                        print("CRC Error!", ct)

                                except Exception as e:
                                    print("Call exception: %s" %str(e))
                            else:
                                print("Waiting for a command...")

                    except Exception as e:
                        print("Exception: %s" %str(e))

                elif (state == STATE_INSERT_DB):

                    if (len(SensorData) == 18 and db_connected):
                        try:
                            sql = "INSERT INTO measured_values (sensor_id, irradiance, ambient_temp, cell_temp, internal_temp_bl, internal_temp_al, light_level, batt_voltage_bl, batt_current_bl, sp_voltage_bl, sp_current_bl, batt_voltage_al, batt_current_al, sp_voltage_al, sp_current_al, MPPT_P, MPPT_U, MPPT_I) VALUES (%s, %s, %s, %s, %s, %s, %s, %s, %s, %s, %s, %s, %s, %s, %s, %s, %s, %s)"
                            val = (SensorData[0], SensorData[1], SensorData[2], SensorData[3], SensorData[4], SensorData[5], SensorData[6], SensorData[7], SensorData[8], SensorData[9], SensorData[10], SensorData[11], SensorData[12], SensorData[13], SensorData[14], SensorData[15], SensorData[16], SensorData[17])
                            mycursor.execute(sql, val)
                            mydb.commit()
                            print(mycursor.rowcount, "record inserted.")

                            try:
                                # Transmit response
                                out = bytearray(3)
                                out[0] = 0xF2
                                out[1] = 0x00
                                out[2] = 0x00

                                calc_crc = crcmod.crcmod.predefined.Crc('xmodem')
                                calc_crc.update(out[:-2])
                                calc_crc = calc_crc.crcValue

                                out[1] = calc_crc & 0xff
                                out[2] = (calc_crc >> 8) & 0xff

                                frame.write_frame(out, True)
                                print("Response transmitted!")

                                state = STATE_READ_DATA
                            except Exception as ex:
                                print("Response transmission error: " + str(ex))
                                state = STATE_READ_DATA

                        except Exception as ex:
                            state = STATE_DB_DISCONNECT
                            print("DB insert error: " + str(ex))

                elif (state == STATE_MQTT_TRANSMIT):

                    try:
                        mqtt_sensor_data["id"] = SensorData[0]
                        mqtt_sensor_data["irradiance"] = SensorData[1]
                        mqtt_sensor_data["amb_t"] = SensorData[2]
                        mqtt_sensor_data["cell_t"] = SensorData[3]
                        mqtt_sensor_data["int_t"] = SensorData[4]
                        mqtt_sensor_data["batt_v"] = SensorData[7]
                        mqtt_sensor_data["sp_v"] = SensorData[9]

                        mqtt_packed_data = json.dumps(mqtt_sensor_data)
                        client = connect_mqtt()
                        client.loop_start()
                        publish(client, MQTT_TOPIC, mqtt_packed_data)
                        client.loop_stop()
                    except Exception as ex:
                        print("MQTT publish error: " + str(ex))

                    state = STATE_READ_DATA

                else:
                    state = STATE_SERIAL_CONNECT



    except KeyboardInterrupt:
        print("Keyboard stop command!")
        pass

    finally:
        sys.exit()	
