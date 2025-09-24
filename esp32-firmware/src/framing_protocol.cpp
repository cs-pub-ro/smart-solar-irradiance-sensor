#include "framing_protocol.h"
#include "usart.h"


/**
 * Initializes a new RecvFrameState object.
 */
void Frame_Recv_InitState(RecvFrameState *recv)
{
    recv->state = FRAME_STATE_WAITING;
    recv->len = 0;
}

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
void Frame_Recv_Data(RecvFrameState *recv, uint8_t b)
{
    // use a loop for managing multiple state transitions
    for (;;) {
        if (recv->state == FRAME_STATE_WAITING) {
            if (b == FRAME_DELIMITER) {
                // start capturing!
                recv->state = FRAME_STATE_CAPTURING;
            } // else: remain in this state
        }
        else if (recv->state == FRAME_STATE_CAPTURING) {
            if (b == FRAME_DELIMITER) {
                // at frame's end? check!
                if (recv->len > 0) {
                    // we have a complete frame!
                    recv->state = FRAME_STATE_COMPLETE;
                } else {
                    // discard the frame aka do nothing
                }
            } else if (b == FRAME_ESCAPE) {
                // wait for the next byte, then unescape it
                recv->state = FRAME_STATE_ESCAPED;
            } else {
                // append the byte to the frame payload buffer
                Frame_Recv_AppendData(recv, b);
            }
        }
        else if (recv->state == FRAME_STATE_ESCAPED) {
            if (b == FRAME_DELIMITER_ESC) {
                Frame_Recv_AppendData(recv, FRAME_DELIMITER);
                recv->state = FRAME_STATE_CAPTURING;
            } else if (b == FRAME_ESCAPE_ESC) {
                Frame_Recv_AppendData(recv, FRAME_ESCAPE);
                recv->state = FRAME_STATE_CAPTURING;
            } else {
                // invalid escape sequence... just skip it
            }
        }
        else if (recv->state == FRAME_STATE_COMPLETE) {
            if (b == FRAME_DELIMITER) {
                // we need to start a new frame, reuse this state
            } else {
                // discard this byte, mark the frame as partial
                recv->state = FRAME_STATE_COMPLETE_DELAY;
            }
        }
        else if (recv->state == FRAME_STATE_COMPLETE_DELAY) {
            // also discard this byte
        }
        break;
    }
}

/**
 * Appends a data byte to the current RecvFrameState object.
 * Note: if the frame buffer is full, it will discard the byte.
 */
void Frame_Recv_AppendData(RecvFrameState *recv, uint8_t b)
{
    if (recv->len >= FRAME_RECV_MAX_SIZE) {
        // Houston, we have a problem... okay, simply don't append it
        return;
    }
    recv->payload[recv->len++] = b;
}

/**
 * Discards everything received so far for the provided frame object and 
 * resets the state.
 */
void Frame_Recv_Discard(RecvFrameState *recv)
{
    if (recv->state == FRAME_STATE_COMPLETE_DELAY) {
        // we already started capturing another frame which we'll need to discard
        recv->state = FRAME_STATE_WAITING;
    } else if (!(recv->state == FRAME_STATE_WAITING ||
            recv->state == FRAME_STATE_CAPTURING)) {
        recv->state = FRAME_STATE_CAPTURING;
    }
    recv->len = 0;
}

/**
 * Returns whether the given frame has been completely received.
 * 
 * When this is true, you should process the payload.
 * Don't forget to discard the frame data after this.
 * 
 * @return 1 if the frame can be processed, 0 otherwise.
 */
uint8_t Frame_Recv_IsComplete(RecvFrameState *recv)
{
    return (recv->state == FRAME_STATE_COMPLETE || \
            recv->state == FRAME_STATE_COMPLETE_DELAY) && \
        (recv->len > 0);
}

/**
 * Prepares the serial line for transmission and sends the frame start header.
 * 
 * Call before starting the transmission.
 */
void Frame_Transmit_Start()
{
    // Note: USART_* are macros that use concatenation, 
    // so we need to use constants for the USART index parameter.

    /* USART0_Transmit_Start(); */
    USART_transmit(FRAME_DELIMITER);
}

/**
 * Call to end the current frame's transmission.
 */
void Frame_Transmit_End()
{
    // Note: USART_* are macros that use concatenation, 
    // so we need to use constants for the USART index parameter.

    USART_transmit(FRAME_DELIMITER);
}

/**
 * Transmit frame data. Automatically escapes the special bytes.
 */
void Frame_Transmit_Data(const uint8_t *data, uint16_t len)
{
    uint16_t i = 0;
    uint8_t b, eb;
    for (; i<len; ++i) {
        b = data[i];
        eb = 0;
        // check if the current byte needs escaping
        if (b == FRAME_DELIMITER) {
            eb = 1;
            b = FRAME_DELIMITER_ESC;
        } else if (b == FRAME_ESCAPE) {
            eb = 1;
            b = FRAME_ESCAPE_ESC;
        }
        

        if (eb) {
            USART_transmit(FRAME_ESCAPE);
        }
        USART_transmit(b);

      
    }
}