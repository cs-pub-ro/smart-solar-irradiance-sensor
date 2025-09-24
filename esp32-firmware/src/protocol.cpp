#include "crc.h"
#include <string.h>

#include "protocol.h"
#include "framing_protocol.h"
/* The CRC computed so far for the current packet */
uint16_t packet_crc = 0;


/**
 * Begins the transmission of a packet over the serial line.
 * 
 * Only the packet header gets sent immediately. 
 * The data must be written using the `Packet_Transmit_Data` function. 
 g The CRC is automatically calculated as the data is written using the 
 * `Packet_Transmit_*` routines.
 * 
 * @param header The packet header to use (with all required fields filled).
 */
void Packet_Transmit_Start(const PacketHeader* header)
{
    packet_crc = 0x0000;
    Frame_Transmit_Start();
    // send the packet header
    Packet_Transmit_Data((uint8_t*) header, sizeof(PacketHeader));
}

/**
 * Ends a packet transmission, automatically writing the calculated CRC field and 
 * finishing the frame.
 * 
 * @param usart_idx The index of the USART module to use.
 */
void Packet_Transmit_End()
{
    // write the CRC and end the frame
    Packet_Transmit_Data((uint8_t*)(&packet_crc), 2);
    Frame_Transmit_End();
}

/**
 * Writes packet data to the serial line.
 * 
 * You can call this multiple times (if you have separate chunks of data that make 
 * up a packet), just make sure to correctly fill out the header length field to the 
 * total size of the packet data that will be sent. 
 * 
 * @param usart_idx The index of the USART module to use.
 * @param data The data to send.
 * @param len The length of the source buffer to write.
 */
void Packet_Transmit_Data(const uint8_t *data, uint16_t len)
{
    Frame_Transmit_Data(data, len);
    uint16_t i = 0;
    for (i=0; i<len; i++) {
        packet_crc = update_crc_ccitt(packet_crc, data[i]);
    }
}

/**
 * Calculates the CRC of a packet that was just received.
 * 
 * @param  The received frame payload.
 * @param len The length of the frame.
 * @return The calculated CRC value.
 */
uint16_t Packet_CalculateCRC(volatile uint8_t *payload, uint16_t len)
{
    uint16_t crc = 0x0000, i;
    for (i=0; i<(len - sizeof(crc)); i++) {
        crc = update_crc_ccitt(crc, payload[i]);
    }
    return crc;
}

/**
 * Checks whether a received frame is a valid packet.
 * 
 * @param payload The received payload.
 * @param len The length of the frame.
 * @return 0 if the packet is valid, an error code otherwise.
 */
int8_t Packet_CheckFrame(volatile uint8_t *payload, uint16_t len)
{
    PacketHeader *header = Packet_Get_Header(payload);
    //return PACKET_VALID;
    if (header->type == COMM_EMERGENCY)
        return PACKET_VALID; // no CRC required
    
    uint16_t crc;
    
    // 1. Calculate the actual CRC and check it
    crc = Packet_CalculateCRC(payload, len);

    //Serial.println(crc);

    uint8_t *received_crc_b = Packet_Get_CRC_bin(payload, len);
    // convert CRC from big to little endian
    uint16_t received_crc = (received_crc_b[1] << 8) | (received_crc_b[0]);
    // and check it!
    if (received_crc != crc)
        return PACKET_CRC_ERROR;
    
    // all is good!
    return PACKET_VALID;
}

/**
 * Sends a packet with optional data.
 * 
 * @param type The simple packet type.
 * @param data The data to send. Null to disable.
 * @param len The length of the data. Zero to send nothing as data.
 */
void Packet_TransmitFullPacket(uint16_t type, 
        uint8_t *data, uint16_t len)
{
    PacketHeader packet_header;
    packet_header.type = type;
    
    Packet_Transmit_Start(&packet_header);
    if (len > 0)
        Packet_Transmit_Data(data, len);
    Packet_Transmit_End();
}

/**
 * Sends a simple reply packet (a packet with no data, just a type).
 * 
 * @param usart_idx The index of the USART module to use.
 * @param type The simple packet type.
 */
void Packet_TransmitSimpleType(uint16_t type)
{
    Packet_TransmitFullPacket(type, NULL, 0);
}

