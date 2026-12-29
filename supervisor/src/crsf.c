#include "supervisor/crsf.h"

#include <string.h>

enum
{
  LengthMin = 2,
  LengthMax = CrsfMaxFrame - 2,
  ChannelsPayload = 22,
  StatisticsPayload = 10
};

static uint8_t Crc8(const uint8_t* _data, size_t _size)
{
  uint8_t crc = 0;
  for (size_t i = 0; i < _size; ++i)
  {
    crc ^= _data[i];
    for (int bit = 0; bit < 8; ++bit)
    {
      crc = (uint8_t)((crc & 0x80u) ? ((unsigned)crc << 1) ^ 0xD5u : (unsigned)crc << 1);
    }
  }
  return crc;
}

static void Drop(CrsfParser* _parser, size_t _bytes)
{
  _parser->count -= _bytes;
  memmove(_parser->buffer, _parser->buffer + _bytes, _parser->count);
}

void CrsfParserInit(CrsfParser* _parser)
{
  memset(_parser, 0, sizeof *_parser);
}

bool CrsfParserFeed(CrsfParser* _parser, uint8_t _byte, CrsfFrame* _frame)
{
  _parser->buffer[_parser->count++] = _byte;
  for (;;)
  {
    const uint8_t* b = _parser->buffer;
    if (_parser->count >= 1 && b[0] != CrsfSync)
    {
      Drop(_parser, 1);
      continue;
    }
    if (_parser->count < 2)
      return false;
    const size_t length = b[1];
    if (length < LengthMin || length > LengthMax)
    {
      Drop(_parser, 1);
      continue;
    }
    if (_parser->count < length + 2)
      return false;
    if (Crc8(b + 2, length - 1) != b[length + 1])
    {
      // Keep the rest: a real frame may start inside the damaged one.
      Drop(_parser, 1);
      continue;
    }
    _frame->type = b[2];
    _frame->size = (uint8_t)(length - 2);
    memcpy(_frame->payload, b + 3, _frame->size);
    Drop(_parser, length + 2);
    return true;
  }
}

size_t CrsfEncodeFrame(const CrsfFrame* _frame, uint8_t _out[CrsfMaxFrame])
{
  const size_t length = _frame->size + 2u;
  if (length > LengthMax)
    return 0;
  _out[0] = CrsfSync;
  _out[1] = (uint8_t)length;
  _out[2] = _frame->type;
  memcpy(_out + 3, _frame->payload, _frame->size);
  _out[length + 1] = Crc8(_out + 2, length - 1);
  return length + 2;
}

bool CrsfDecodeChannels(const CrsfFrame* _frame, uint16_t _raw[CrsfChannels])
{
  if (_frame->type != CrsfTypeChannels || _frame->size != ChannelsPayload)
    return false;
  uint32_t bits = 0;
  unsigned available = 0;
  size_t next = 0;
  for (size_t i = 0; i < CrsfChannels; ++i)
  {
    while (available < 11)
    {
      bits |= (uint32_t)_frame->payload[next++] << available;
      available += 8;
    }
    _raw[i] = (uint16_t)(bits & CrsfRawMax);
    bits >>= 11;
    available -= 11;
  }
  return true;
}

void CrsfEncodeChannels(const uint16_t _raw[CrsfChannels], uint8_t _out[CrsfChannelsFrame])
{
  _out[0] = CrsfSync;
  _out[1] = ChannelsPayload + 2;
  _out[2] = CrsfTypeChannels;
  uint32_t bits = 0;
  unsigned available = 0;
  size_t next = 3;
  for (size_t i = 0; i < CrsfChannels; ++i)
  {
    bits |= (uint32_t)(_raw[i] & CrsfRawMax) << available;
    available += 11;
    while (available >= 8)
    {
      _out[next++] = (uint8_t)(bits & 0xFFu);
      bits >>= 8;
      available -= 8;
    }
  }
  _out[next] = Crc8(_out + 2, ChannelsPayload + 1);
}

bool CrsfDecodeLinkQuality(const CrsfFrame* _frame, uint8_t* _percent)
{
  if (_frame->type != CrsfTypeLinkStatistics || _frame->size != StatisticsPayload)
    return false;
  *_percent = _frame->payload[2];
  return true;
}

uint16_t CrsfRawToUs(uint16_t _raw)
{
  const int us = 1500 + ((int)_raw - 992) * 5 / 8;
  return (uint16_t)(us < 988 ? 988 : us > 2012 ? 2012 : us);
}

uint16_t CrsfUsToRaw(uint16_t _us)
{
  const int raw = 992 + ((int)_us - 1500) * 8 / 5;
  return (uint16_t)(raw < 172 ? 172 : raw > 1811 ? 1811 : raw);
}
