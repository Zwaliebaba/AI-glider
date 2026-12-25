#include "supervisor/crsf.h"

#include <string.h>

enum { LENGTH_MIN = 2, LENGTH_MAX = CRSF_MAX_FRAME - 2, CHANNELS_PAYLOAD = 22, STATISTICS_PAYLOAD = 10 };

static uint8_t crc8(const uint8_t *data, size_t size) {
    uint8_t crc = 0;
    for (size_t i = 0; i < size; ++i) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit) {
            crc = (uint8_t)((crc & 0x80u) ? ((unsigned)crc << 1) ^ 0xD5u : (unsigned)crc << 1);
        }
    }
    return crc;
}

static void drop(CrsfParser *parser, size_t bytes) {
    parser->count -= bytes;
    memmove(parser->buffer, parser->buffer + bytes, parser->count);
}

void crsf_parser_init(CrsfParser *parser) { memset(parser, 0, sizeof *parser); }

bool crsf_parser_feed(CrsfParser *parser, uint8_t byte, CrsfFrame *frame) {
    parser->buffer[parser->count++] = byte;
    for (;;) {
        const uint8_t *b = parser->buffer;
        if (parser->count >= 1 && b[0] != CRSF_SYNC) {
            drop(parser, 1);
            continue;
        }
        if (parser->count < 2) return false;
        const size_t length = b[1];
        if (length < LENGTH_MIN || length > LENGTH_MAX) {
            drop(parser, 1);
            continue;
        }
        if (parser->count < length + 2) return false;
        if (crc8(b + 2, length - 1) != b[length + 1]) {
            // Keep the rest: a real frame may start inside the damaged one.
            drop(parser, 1);
            continue;
        }
        frame->type = b[2];
        frame->size = (uint8_t)(length - 2);
        memcpy(frame->payload, b + 3, frame->size);
        drop(parser, length + 2);
        return true;
    }
}

bool crsf_decode_channels(const CrsfFrame *frame, uint16_t raw[CRSF_CHANNELS]) {
    if (frame->type != CRSF_TYPE_CHANNELS || frame->size != CHANNELS_PAYLOAD) return false;
    uint32_t bits = 0;
    unsigned available = 0;
    size_t next = 0;
    for (size_t i = 0; i < CRSF_CHANNELS; ++i) {
        while (available < 11) {
            bits |= (uint32_t)frame->payload[next++] << available;
            available += 8;
        }
        raw[i] = (uint16_t)(bits & CRSF_RAW_MAX);
        bits >>= 11;
        available -= 11;
    }
    return true;
}

void crsf_encode_channels(const uint16_t raw[CRSF_CHANNELS], uint8_t out[CRSF_CHANNELS_FRAME]) {
    out[0] = CRSF_SYNC;
    out[1] = CHANNELS_PAYLOAD + 2;
    out[2] = CRSF_TYPE_CHANNELS;
    uint32_t bits = 0;
    unsigned available = 0;
    size_t next = 3;
    for (size_t i = 0; i < CRSF_CHANNELS; ++i) {
        bits |= (uint32_t)(raw[i] & CRSF_RAW_MAX) << available;
        available += 11;
        while (available >= 8) {
            out[next++] = (uint8_t)(bits & 0xFFu);
            bits >>= 8;
            available -= 8;
        }
    }
    out[next] = crc8(out + 2, CHANNELS_PAYLOAD + 1);
}

bool crsf_decode_link_quality(const CrsfFrame *frame, uint8_t *percent) {
    if (frame->type != CRSF_TYPE_LINK_STATISTICS || frame->size != STATISTICS_PAYLOAD) return false;
    *percent = frame->payload[2];
    return true;
}

uint16_t crsf_raw_to_us(uint16_t raw) {
    const int us = 1500 + ((int)raw - 992) * 5 / 8;
    return (uint16_t)(us < 988 ? 988 : us > 2012 ? 2012 : us);
}

uint16_t crsf_us_to_raw(uint16_t us) {
    const int raw = 992 + ((int)us - 1500) * 8 / 5;
    return (uint16_t)(raw < 172 ? 172 : raw > 1811 ? 1811 : raw);
}
