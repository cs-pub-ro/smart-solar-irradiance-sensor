#include "crc.h"


uint16_t update_crc_ccitt( uint16_t crc, uint8_t c ) {

    uint16_t tmp, short_c;

    short_c  = 0x00ff & (uint16_t) c;

    if ( ! crc_tabccitt_init ) init_crcccitt_tab();

    tmp = (crc >> 8) ^ short_c;
    crc = (crc << 8) ^ crc_tabccitt[tmp];

    return crc;

}  /* update_crc_ccitt */

void init_crcccitt_tab( void ) {

    int i, j;
    uint16_t crc, c;

    for (i=0; i<256; i++) {

        crc = 0;
        c   = ((unsigned short) i) << 8;

        for (j=0; j<8; j++) {

            if ( (crc ^ c) & 0x8000 ) crc = ( crc << 1 ) ^ P_CCITT;
            else                      crc =   crc << 1;

            c = c << 1;
        }

        crc_tabccitt[i] = crc;
    }

    crc_tabccitt_init = 1;

}  /* init_crcccitt_tab */