#ifndef FRAMING_PROTOCOL_H_
#define FRAMING_PROTOCOL_H_

#include <Arduino.h>

// Frame finite state machine constants
#define FRAME_STATE_WAITING 0
#define FRAME_STATE_CAPTURING 1
#define FRAME_STATE_ESCAPED 10
#define FRAME_STATE_COMPLETE 100
#define FRAME_STATE_COMPLETE_DELAY 101

// Frame data constants
#define FRAME_DELIMITER 0x7E
#define FRAME_DELIMITER_ESC 0x5E
#define FRAME_ESCAPE 0x7D
#define FRAME_ESCAPE_ESC 0x5D

// Frame receive buffer size (bytes)

// Frame pause threshold (bytes) and delay (ms) for re-synchronization
#define FRAME_PAUSE_THRESHOLD 50
#define FRAME_PAUSE_DELAY 10

#ifndef USE_INTERRUPTS
#define FRAME_VOLATILE
#else
#define FRAME_VOLATILE volatile
#endif
#define FRAME_RECV_MAX_SIZE 400

/**
 * Data structure that encapsulates a received frame state.
 */
typedef FRAME_VOLATILE struct __attribute__((packed)) {
    /* The current state of the FSM */
    uint8_t state;
    
    /* The current frame length */
    uint16_t len;
    
    /* The current receive buffer */
    uint8_t payload[FRAME_RECV_MAX_SIZE];
    
} RecvFrameState;

// Frame manipulation routines:

/**
 * Initializes a new RecvFrameState object.
 */
void Frame_Recv_InitState(RecvFrameState *recv);

/**
 * Receives a byte of data for the current frame.
 * 
 * Automatically manages the frame's state machine.
 * You should always check whether a frame is complete (and send it to the
 * next level of the stack) after running this method.
 * 
 * Note: if the frame's state was complete before calling this, this data byte 
 * will be discarded so it doesn't corrupt the frame which can be being currently 
 * processed.
 */
void Frame_Recv_Data(RecvFrameState *recv, uint8_t b);
    

/**
 * Appends a data byte to the current RecvFrameState object.
 * Note: if the frame buffer is full, it will discard the byte.
 */
void Frame_Recv_AppendData(RecvFrameState *recv, uint8_t b);

/**
 * Discards everything received so far for the provided frame object and 
 * resets the state.
 */
void Frame_Recv_Discard(RecvFrameState *recv);

/**
 * Returns whether the given frame has been completely received.
 * 
 * When this is true, you should process the payload.
 * Don't forget to discard the frame data after this.
 * 
 * @return 1 if the frame can be processed, 0 otherwise.
 */
uint8_t Frame_Recv_IsComplete(RecvFrameState *recv);

// Frame transmission routines

/**
 * Required for half-duplex lines. Call before starting the transmission.
 */
void Frame_Transmit_Start();

/**
 * Required for half-duplex lines. 
 * Call at the end of the transmission to set the communication direction to receive.
 */
void Frame_Transmit_End();

/**
 * Transmit frame data. Automatically escapes the special bytes.
 */
void Frame_Transmit_Data(const uint8_t *data, uint16_t len);

#endif