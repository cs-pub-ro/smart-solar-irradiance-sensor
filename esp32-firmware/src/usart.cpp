#include "usart.h"
#include "defines.h"

/*
 * USART Init
 */
void USART_init(uint16_t baud)
{
  Serial1.begin(baud, SERIAL_8N1, zigbee_Rx, zigbee_Tx);
}

/*
 * Sending one char through USART
 *
 * @param data - char to be sent
 */
void USART_transmit(char data)
{
    delay(10);
    Serial1.write(data);
}

/*
 * Receiving one char through USART
 *
 * @return - received char
 */
char USART_receive()
{
    while(!Serial1.available());

    return Serial1.read();
}

/*
 * Sending a char array through USART
 *
 * @param data - The char string (ended with '\0') to be sent
 */
void USART_print(const char *data)
{
    while(*data != '\0')
        USART_transmit(*data++);
}

/*
 * Sending one char through USART
 *
 * @param data - char to be sent
 * @param stream - unused
 *
 * @return - always returns 0
 */
int USART_printf(char data, FILE *stream)
{
    while(!Serial1.available());

    Serial1.write(data);
    return 0;
}