// CRSF serial protocol: the radio receiver sends it, and the link to the flight
// computer reuses it. Frame: sync, length, type, payload, CRC-8 over type and payload.
#ifndef SUPERVISOR_CRSF_H
#define SUPERVISOR_CRSF_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum {
    CRSF_BAUD = 420000,
    CRSF_SYNC = 0xC8,
    CRSF_MAX_FRAME = 64,
    CRSF_CHANNELS = 16,
    CRSF_CHANNELS_FRAME = 26,  // bytes on the wire for one channels frame
    CRSF_TYPE_LINK_STATISTICS = 0x14,
    CRSF_TYPE_CHANNELS = 0x16,
    CRSF_RAW_MAX = 2047
};

typedef struct {
    uint8_t type;
    uint8_t size;  // payload bytes
    uint8_t payload[CRSF_MAX_FRAME];
} CrsfFrame;

typedef struct {
    uint8_t buffer[CRSF_MAX_FRAME];
    size_t count;
} CrsfParser;

void crsf_parser_init(CrsfParser *parser);

// Adds one received byte. Returns true when it completes a valid frame.
// After damaged data the parser finds the next frame by itself.
bool crsf_parser_feed(CrsfParser *parser, uint8_t byte, CrsfFrame *frame);

// Unpacks a channels frame into raw 11-bit values. False if it is not one.
bool crsf_decode_channels(const CrsfFrame *frame, uint16_t raw[CRSF_CHANNELS]);
void crsf_encode_channels(const uint16_t raw[CRSF_CHANNELS], uint8_t out[CRSF_CHANNELS_FRAME]);

// Uplink link quality in percent. False if the frame holds no link statistics.
bool crsf_decode_link_quality(const CrsfFrame *frame, uint8_t *percent);

// Raw 172..1811 corresponds to servo pulses of 988..2012 microseconds.
uint16_t crsf_raw_to_us(uint16_t raw);
uint16_t crsf_us_to_raw(uint16_t us);

#endif
