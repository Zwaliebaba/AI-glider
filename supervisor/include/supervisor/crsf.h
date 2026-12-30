// CRSF serial protocol: the radio receiver sends it, and the link to the flight
// computer reuses it. Frame: sync, length, type, payload, CRC-8 over type and payload.
#ifndef SUPERVISOR_CRSF_H
#define SUPERVISOR_CRSF_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum
{
  CrsfBaud = 420000,
  CrsfSync = 0xC8,
  CrsfMaxFrame = 64,
  CrsfChannels = 16,
  CrsfChannelsFrame = 26, // bytes on the wire for one channels frame
  CrsfTypeLinkStatistics = 0x14,
  CrsfTypeChannels = 0x16,
  CrsfRawMax = 2047
};

typedef struct
{
  uint8_t type;
  uint8_t size; // payload bytes
  uint8_t payload[CrsfMaxFrame];
} CrsfFrame;

typedef struct
{
  uint8_t buffer[CrsfMaxFrame];
  size_t count;
} CrsfParser;

void CrsfParserInit(CrsfParser* _parser);

// Adds one received byte. Returns true when it completes a valid frame.
// After damaged data the parser finds the next frame by itself.
bool CrsfParserFeed(CrsfParser* _parser, uint8_t _byte, CrsfFrame* _frame);

// Adds sync, length and CRC. Returns the bytes on the wire, 0 if the payload is too long.
size_t CrsfEncodeFrame(const CrsfFrame* _frame, uint8_t _out[CrsfMaxFrame]);

// Unpacks a channels frame into raw 11-bit values. False if it is not one.
bool CrsfDecodeChannels(const CrsfFrame* _frame, uint16_t _raw[CrsfChannels]);
void CrsfEncodeChannels(const uint16_t _raw[CrsfChannels], uint8_t _out[CrsfChannelsFrame]);

// Uplink link quality in percent. False if the frame holds no link statistics.
bool CrsfDecodeLinkQuality(const CrsfFrame* _frame, uint8_t* _percent);

// Raw 172..1811 corresponds to servo pulses of 988..2012 microseconds.
uint16_t CrsfRawToUs(uint16_t _raw);
uint16_t CrsfUsToRaw(uint16_t _us);

#endif
