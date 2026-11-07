#ifndef WIRELESS_H_
#define WIRELESS_H_

#include <stdint.h>
#include <stdbool.h>

#define CRC(val) (((val)^((val)>>4)^((val)>>8))&0x0F)

#define MAX_NRF_PACKET_SIZE 32
#define RESERVED_SIZE ((MAX_NRF_PACKET_SIZE)-6)

#define WIRELESS_FLAG_DATA      0x01
#define WIRELESS_FLAG_BUTTON_0  0x02

#pragma pack(push)
#pragma pack(1)
typedef struct {
    int8_t pitch, roll, throttle, yaw;
    uint8_t zero:6;
    uint8_t flags:2;
    uint8_t crc;
    uint8_t reserved[RESERVED_SIZE] ; //always 0
} NRF_Packet;
#pragma pack(pop)

enum {
    PITCH=0,        //RY
    ROLL=1,         //RX
    THROTTLE=2,     //LY
    YAW=3           //LX
};

void initWireless(uint8_t channel, const uint8_t address[5]);
bool validate(NRF_Packet *packet);
void form_payload(NRF_Packet *packet, uint8_t pitch, uint8_t roll, uint8_t throttle, uint8_t yaw, uint8_t flags);

#endif//WIRELESS_H_
