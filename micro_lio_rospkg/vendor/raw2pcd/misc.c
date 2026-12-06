#include "misc.h"

uint16_t get_u16(const uint8_t *data)
{
  return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

void put_u16(uint8_t *data, uint16_t value)
{
  data[0] = (uint8_t)value;
  data[1] = (uint8_t)(value >> 8);
}

void put_u32(uint8_t *data, uint32_t value)
{
  put_u16(data, (uint16_t)value);
  put_u16(data + 2U, (uint16_t)(value >> 16));
}
