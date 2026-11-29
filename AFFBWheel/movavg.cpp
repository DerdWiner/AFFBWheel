#include "movavg.h"
#include "config.h"

/*
 * Filter buffers are taken from a static arena instead of the heap:
 * on AVR, malloc() shares memory with the stack (no protection against
 * collision/fragmentation). All buffers are allocated once at startup and
 * never freed, and their sizes are compile-time constants derived from the
 * smoothing levels in config.h, so the arena size is exact and can be
 * checked at compile time.
 */
namespace {
  constexpr uint32_t maBytes32(uint8_t lv) { return (1u<<lv)*sizeof(int32_t); }
  constexpr uint32_t maBytes16(uint8_t lv) { return (1u<<lv)*sizeof(int16_t); }

  constexpr uint32_t MA_ARENA_SIZE =
      maBytes32(MA_LEVEL_WHEEL_POSITION)
    + maBytes16(MA_LEVEL_WHEEL_VELOCITY)
    + maBytes16(MA_LEVEL_WHEEL_ACCELERATION)
    + maBytes16(MA_LEVEL_AXIS_ACC)
    + maBytes16(MA_LEVEL_AXIS_BRAKE)
    + maBytes16(MA_LEVEL_AXIS_CLUTCH)
    + maBytes16(MA_LEVEL_AXIS_AUX1)
    + maBytes16(MA_LEVEL_AXIS_AUX2)
    + maBytes16(MA_LEVEL_AXIS_AUX3)
    + maBytes16(MA_LEVEL_AXIS_AUX4);

  //guard against accidentally configuring huge smoothing windows on a 2.5 KB-RAM part
  static_assert(MA_ARENA_SIZE <= 1024, "config.h: moving average smoothing levels are too large for RAM");

  //MovingAverage*::size is uint8_t, so 1<<level must stay inside 8 bits:
  //level 8 would store size 0, maAlloc(0) hands out a zero length buffer and
  //the filter would write past it into the next arena block.
  static_assert((MA_LEVEL_WHEEL_POSITION < 8) && (MA_LEVEL_WHEEL_VELOCITY < 8)
             && (MA_LEVEL_WHEEL_ACCELERATION < 8) && (MA_LEVEL_AXIS_ACC < 8)
             && (MA_LEVEL_AXIS_BRAKE < 8) && (MA_LEVEL_AXIS_CLUTCH < 8)
             && (MA_LEVEL_AXIS_AUX1 < 8) && (MA_LEVEL_AXIS_AUX2 < 8)
             && (MA_LEVEL_AXIS_AUX3 < 8) && (MA_LEVEL_AXIS_AUX4 < 8),
                "config.h: MA_LEVEL_* must be below 8 (filter size is stored in uint8_t)");

  alignas(int32_t) uint8_t maArena[MA_ARENA_SIZE];
  uint32_t maArenaUsed=0;

  void* maAlloc(uint32_t bytes)
  {
    //sizes come from the same config.h constants as MA_ARENA_SIZE,
    //so the arena can never overflow
    void* p=maArena+maArenaUsed;
    maArenaUsed+=(bytes+3u) & ~3u; //keep 4-byte aligned
    memset(p, 0, bytes);           //like calloc, buffers start zeroed
    return p;
  }
}

MovingAverage32::MovingAverage32(uint8_t _lv)
{
  level=_lv;
  size=1<<_lv;
  
  values=(int32_t*)maAlloc(size*sizeof(int32_t));
  index=0;
  total=0;
}
int32_t MovingAverage32::setValue(int32_t _value)
{
  total-=values[index];
  total+=_value;
  values[index]=_value;

  index++;
  if (index==size)
    index=0;

  return total>>level;
}
int32_t MovingAverage32::getValue()
{
  return total>>level;
}
void MovingAverage32::reset()
{
  memset(values, 0, size*sizeof(*values));
  total=0;
}

MovingAverage16::MovingAverage16(uint8_t _lv)
{
  level=_lv;
  size=1<<_lv;
  values=(int16_t*)maAlloc(size*sizeof(int16_t));
  index=0;
  total=0;
}
int16_t MovingAverage16::setValue(int16_t _value)
{
  total-=values[index];
  total+=_value;
  values[index]=_value;

  index++;
  if (index==size)
    index=0;

  return total>>level;
}
int16_t MovingAverage16::getValue()
{
  return total>>level;
}
void MovingAverage16::reset()
{
  memset(values, 0, size*sizeof(*values));
  total=0;
}
