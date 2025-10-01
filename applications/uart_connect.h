#ifndef UART_CONNECT_H
#define UART_CONNECT_H

#include "main.h"
#include <string.h>
#include "usart.h"

#define HEADER 0xAA
#define FOOTER 0x55

#pragma pack(1) // 1Byte对齐!不可删除! 
typedef struct
{
    uint8_t  head;
    float    pitch;
    float    yaw;
    uint16_t speed;
    uint8_t  crc;
    uint8_t  foot;
}camera_data_t;

#pragma pack() // 结束 1Byte对齐


#define PACKET_HEADER   0xAA
#define PACKET_FOOTER   0x55
#define PACKET_SIZE     13  // AA + Version + pitch(4) + yaw(4) + speed(2) + CRC + 55

typedef enum {
    WAIT_HEADER,
    RECEIVING_DATA,
    CHECK_FOOTER
} ParserState;

typedef struct
{
    uint8_t buffer[PACKET_SIZE];
    ParserState state;
    uint16_t index;
    uint32_t lastRxTime;
    float  pitch_angle;
    float  yaw_angle;
    uint16_t shoot_speed;
    uint8_t  correct;
}Jetson_data;

//#define camera_data_len 10
extern uint8_t rx_buffer[PACKET_SIZE];
extern Jetson_data Jetson_r;
void Jetson_Parse(Jetson_data *Jetson_r);
extern uint8_t newPacketFlag ;
//uint8_t crc8_ccitt(uint8_t init_value,volatile const uint8_t *data, uint8_t len);
#endif
