#ifndef USART_H_
#define USART_H_

#include <Arduino.h>
#include <inttypes.h>

/*
 * USART Init
 */
void USART_init(uint16_t baud);

/*
 * Sending one char through USART
 *
 * @param data - char to be sent
 */
void USART_transmit(char data);

/*
 * Receiving one char through USART
 *
 * @return - received char
 */
char USART_receive();

/*
 * Sending a char array through USART
 *
 * @param data - The char string (ended with '\0') to be sent
 */
void USART_print(const char *data); 


#endif // 

