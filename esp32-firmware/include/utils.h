#ifndef UTILS_H_
#define UTILS_H_

// Macro expansion goodies: 
// https://github.com/pfultz2/Cloak/wiki/C-Preprocessor-tricks,-tips,-and-idioms

#define PRINTF(...) if (DEBUG) printf(__VA_ARGS__)

#define STRINGIFY(X) PRIMITIVE_STRINGIFY(X)
#define PRIMITIVE_STRINGIFY(X) #X

#define CAT(a, ...) PRIMITIVE_CAT(a, __VA_ARGS__)
#define PRIMITIVE_CAT(a, ...) a ## __VA_ARGS__
#define CAT3(a, b, c) CAT(a, CAT(b, c))
#define CAT5(a, b, c, d, e) CAT(a, CAT(b, CAT(c, CAT(d, e))))


#define CONCAT(a,b) a #b

#define IIF(c) PRIMITIVE_CAT(IIF_, c)
#define IIF_0(t, ...) __VA_ARGS__
#define IIF_1(t, ...) t

#define COMPL(b) PRIMITIVE_CAT(COMPL_, b)
#define COMPL_0 1
#define COMPL_1 0
#define BITAND(x) PRIMITIVE_CAT(BITAND_, x)
#define BITAND_0(y) 0
#define BITAND_1(y) y

#define CHECK_N(x, n, ...) n
#define CHECK(...) CHECK_N(__VA_ARGS__, 0,)
#define PROBE(x) x, 1,

#define NOT(x) CHECK(PRIMITIVE_CAT(NOT_, x))
#define NOT_0 PROBE(~)

#define ISNULL(x) CHECK(PRIMITIVE_CAT(ISNULL_, x))
#define ISNULL_ PROBE(~)

// Bit / byte operations
#define SET_BIT(PORT,BIT) {PORT|=_BV(BIT);}
#define CLEAR_BIT(PORT, BIT) {PORT &=~(_BV(BIT));}

#define R_LSB(WORD) (WORD&0xFF)
#define R_MSB(WORD)	((WORD>>8)&0xFF)

#define W_LSB(WORD,BYTE) {WORD|=(BYTE&0xFF);}
#define W_MSB(WORD,BYTE) {WORD|=((BYTE&0xFF)<<8);}

// AVR register composition macros
#define AVR_DDR(port) CAT(DDR, port)
#define AVR_DDB(bit) CAT(DDB, bit)
#define AVR_DDBV(bit) _BV(AVR_DDB(bit))
#define AVR_DDR_SET(port, pin) SET_BIT(AVR_DDR(port), pin)
#define AVR_DDR_CLEAR(port, pin) CLEAR_BIT(AVR_DDR(port), pin)
//
#define AVR_PORT(port) CAT(PORT, port)
#define AVR_PORTN(port, pin) CAT3(PORT, port, pin)
#define AVR_BIT(PORT) CAT(PORT,_BIT)
#define AVR_PIN(port) CAT(PIN, port)
#define AVR_PINN(port, pin) CAT3(PIN, port, pin)
#define AVR_PORT_SET(port, pin) SET_BIT(AVR_PORT(port), AVR_PORTN(port, pin))
#define AVR_PORT_CLEAR(port, pin) CLEAR_BIT(AVR_PORT(port), AVR_PORTN(port, pin))


#define DDR_SET(port) AVR_DDR_SET(CAT(port,_PORT),CAT(port, _BIT))
#define DDR_CLEAR(port) AVR_DDR_CLEAR(CAT(port,_PORT),CAT(port,_BIT))
#define PORT_VAR(x) CAT(x,_PORT)
#define BIT_VAR(x) CAT(x,_BIT)
#define PIN_VAR(x) CAT(x,_PIN)
#define PORT_SET(port) AVR_PORT_SET(CAT(port,_PORT),CAT(port,_BIT))
#define PORT_CLEAR(port) AVR_PORT_CLEAR(CAT(port,_PORT),CAT(port,_BIT))


#define BIT_VAL(port,pin) ((port&_BV(pin))?1:0) 

#define PIN_VAL(port) BIT_VAL(CAT(PIN, CAT(port,_PORT)),CAT(port,_BIT))

#endif

