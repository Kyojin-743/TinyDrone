
//C-Std Lib.
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <math.h>

#include "nrf24l01.h"
#include "wireless.h"

void initWireless(uint8_t channel, const uint8_t address[5]) {
    nrfInit();
    nrfConfigureTx(channel, address);
    nrfConfigureRx(channel, address);
}

uint8_t crc(const NRF_Packet *packet) {
    uint8_t bitfield_byte = (packet->zero & 0x3F) | ((packet->flags & 0x03) << 6);
    uint32_t val = (uint32_t)(uint8_t)packet->pitch |
                       ((uint32_t)(uint8_t)packet->roll << 4) |
                       ((uint32_t)(uint8_t)packet->throttle << 8) |
                       ((uint32_t)(uint8_t)packet->yaw << 12) |
                       ((uint32_t)bitfield_byte << 16);
    return CRC(val);
}

bool validate(NRF_Packet *packet) {

    if (packet->zero != 0) {
        return false;
    }

    uint8_t obtained = crc(packet);
    if (packet->crc != obtained) {
        return false;
    }

    return packet->flags & WIRELESS_FLAG_DATA;//has meaningful data
}

void form_payload(NRF_Packet *packet, uint8_t pitch, uint8_t roll, uint8_t throttle, uint8_t yaw, uint8_t flags) {
    packet->pitch = pitch;
    packet->roll = roll;
    packet->throttle = throttle;
    packet->zero = 0;
    packet->flags = flags | WIRELESS_FLAG_DATA;

    packet->crc = crc(packet);

}
