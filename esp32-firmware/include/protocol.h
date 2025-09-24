#ifndef PROTOCOL_H_
#define PROTOCOL_H_


/* Packet type constants */

#define PKT_ACK 0xF1
#define PKT_NACK 0xF2
#define PKT_CRC_ERROR 0xFE
#define PKT_NOT_IMPLEMENTED 0xF3

#define COMM_EMERGENCY 0xFF
#define COMM_TEST 0xF4
#define COMM_IDLE 0xFF
#define COMM_CRC_ERROR PKT_CRC_ERROR
#define COMM_NACK PKT_NACK

#define PKT_ANALOG_RESULT 0x11

// Packet error codes
#define PACKET_VALID 0
#define PACKET_CRC_ERROR -1
#define PACKET_EMERGENCY_STOP -66


/**
 * Data structure that encapsulates a packet's headers.
 */
typedef struct __attribute__((packed)) {
    /* Packet type / command */
    uint8_t type;
    
} PacketHeader;


// Macros for extracting packet sections given a frame payload

#define Packet_Get_Header(payload) ((PacketHeader*) payload)
#define Packet_Get_Data(payload) ((uint8_t*) (payload + sizeof(PacketHeader)))
#define Packet_Get_CRC_bin(payload, len) (uint8_t*)(payload + (len - sizeof(uint16_t)))

// Packet transmission routines

/**
 * Begins the transmission of a packet over the serial line.
 * 
 * Only the packet header gets sent immediately. 
 * The data must be written using the `Packet_Transmit_Data` function. 
 * The CRC is automatically calculated as the data is written using the 
 * `Packet_Transmit_*` routines.
 * 
 * @param usart_idx The index of the USART module to use.
 * @param header The packet header to use (with all required fields filled).
 */
void Packet_Transmit_Start(const PacketHeader* header);

/**
 * Ends a packet transmission, automatically writing the calculated CRC field and 
 * finishing the frame.
 * 
 * @param usart_idx The index of the USART module to use.
 */
void Packet_Transmit_End();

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
void Packet_Transmit_Data(const uint8_t *data, uint16_t len);

// Packet check functions

/**
 * Checks whether a received frame is a valid packet.
 * 
 * @param payload The received payload.
 * @param len The length of the frame.
 * @return 0 if the packet is valid, an error code otherwise.
 */
int8_t Packet_CheckFrame(volatile uint8_t *payload, uint16_t len);

/**
 * Calculates the CRC of a packet that was just received.
 * 
 * @param payload The received frame payload.
 * @param len The length of the frame.
 * @return The calculated CRC value.
 */
uint16_t Packet_CalculateCRC(volatile uint8_t *payload, uint16_t len);
    
/**
 * Sends a packet with optional data.
 * 
 * @param usart_idx The index of the USART module to use.
 * @param type The simple packet type.
 * @param data The data to send. Null to disable.
 * @param len The length of the data. Zero to send nothing as data.
 */
void Packet_TransmitFullPacket(uint16_t type, 
        uint8_t *data, uint16_t len);

/**
 * Sends a simple reply packet (a packet with no data, just a type).
 * 
 * @param usart_idx The index of the USART module to use.
 * @param type The simple packet type.
 */
void Packet_TransmitSimpleType(uint16_t type);

#endif
