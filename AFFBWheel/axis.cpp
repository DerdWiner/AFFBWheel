#include "axis.h"

AxisWheel::AxisWheel()
{
  filterPosition=new MovingAverage32(MA_LEVEL_WHEEL_POSITION);
  filterVelocity=new MovingAverage16(MA_LEVEL_WHEEL_VELOCITY);
  filterAcceleration=new MovingAverage16(MA_LEVEL_WHEEL_ACCELERATION);
}

void AxisWheel::setValue(int32_t rawValue_)
{
  #ifdef STEER_TM_RATIO_ENABLED
     rawValue=rawValue_ * ((float)STEER_TM_RATIO_MUL / (float)STEER_TM_RATIO_DIV);
  #else
     rawValue= rawValue_;
  #endif
  
  int32_t val=constrain(rawValue, -axisMax, axisMax);

  value=(int16_t)(((int32_t)val * rangeFactorQ) >> 15);
  
  //Velocity and acceleration calculation for damper/friction/inertia effects
  //These parameters do not depend on wheel range

  absValue = filterPosition->setValue(val);
  
  uint32_t tmpUs=micros();
  uint32_t td=tmpUs-lastUs;
  lastUs=tmpUs;

  //skip velocity/acceleration update if no time has passed (same-microsecond
  //call); unsigned arithmetic stays correct across the ~71 minute micros()
  //rollover and long loop stalls
  if (td>0)
  {
    int16_t newVelocity;
    //32-bit math with explicit sign: the position delta is a difference of
    //two uint16 readings, so |delta|<=65535 and (delta<<15) fits in uint32;
    //still correct after long stalls (unsigned td, see above)
    int32_t d=(int32_t)absValue-(int32_t)lastPosition;
    uint32_t ad=(d<0)?(uint32_t)(-d):(uint32_t)d;
    int32_t mag=(int32_t)((ad<<15)/td);
    int32_t rawVelocity=(d<0)?-mag:mag;
    newVelocity=filterVelocity->setValue(constrain(rawVelocity, -32767, 32767));
    lastPosition=absValue;

    int32_t rawAcceleration=((int32_t)(newVelocity-velocity)<<15)/td;
    acceleration=filterAcceleration->setValue(constrain(rawAcceleration, -32767, 32767));
    velocity=newVelocity;
  }
}

void AxisWheel::setRange(uint16_t _deg)
{
    if (_deg<1)
      _deg=1;
    range=_deg;
    rangeFactorQ=((int32_t)1<<(16-STEER_BITDEPTH))*360*32768/(int32_t)range; //Q15
    axisMax=(((int32_t)1<<(STEER_BITDEPTH-1)))*range/360-1;
}
void AxisWheel::center()
{
  value=0;
  lastPosition=0;
  velocity=0;
  acceleration=0;
  filterPosition->reset();
  filterVelocity->reset();
  filterAcceleration->reset();
}

//Остальные оси
Axis::Axis(uint8_t smoothLevel)
{
    filter=new MovingAverage16(smoothLevel);
}

void Axis::setValue(int16_t rawValue_)
{
  rawValue=rawValue_;

  if (autoLimit)
  {
      //by design: auto limits only ever widen, so mid-game sensor noise
      //or drift cannot silently remap the axis. To re-calibrate (e.g. a
      //stuck pedal), toggle autolimit again - setAutoLimits(true) resets
      //the limits to the current raw value.
      if (rawValue<axisMin)
         setLimits(rawValue, axisMax, true);
      if (rawValue>axisMax)
         setLimits(axisMin, rawValue, true);
  }

  value=constrain(rawValue, axisMin, axisMax);
  value=filter->setValue(value);

  if (bitTrim)
  {
     if (value>=0)
        value=value>>bitTrim<<bitTrim;
     else
        value=-(-value>>bitTrim<<bitTrim);
  }

  if (value<axisCenterN)
    value=(int16_t)((((int32_t)value - axisCenterN) * rangeFactorNegQ) >> 15);
  else
  if (value>axisCenterP)
    value=(int16_t)((((int32_t)value - axisCenterP) * rangeFactorPosQ) >> 15);
  else
    value=0;
}

int16_t Axis::getCenter()
{
  return ((int32_t)axisCenterN+axisCenterP)>>1;
}
int16_t Axis::getDZ()
{
  return (axisCenterP-axisCenterN)>>1;
}
void Axis::setCenter(int16_t center)
{
    autoCenter=false;
    int16_t dz=getDZ();
    axisCenterN=center-dz;
    axisCenterP=center+dz;
    updateRangeFactor();
}

void Axis::setDZ(int16_t dz)
{
    autoCenter=false;
    int16_t center=getCenter();
    axisCenterN=center-dz;
    axisCenterP=center+dz;
    updateRangeFactor();
}
void Axis::setLimits(int16_t _min, int16_t _max, bool _auto)
{
    axisMin=_min;
    axisMax=_max;
      
    if (!_auto)
       autoLimit=false;

    updateRangeFactor();
}
void Axis::setAutoLimits(bool _auto)
{
  if (_auto)
  {
    axisMin=rawValue;
    axisMax=rawValue;
    autoCenter=true;
    updateRangeFactor(); 
  }
  autoLimit=_auto;    
}

void Axis::updateRangeFactor()
{
    if ((axisCenterN<axisMin) || (axisCenterP>axisMax))
      autoCenter=true;
      
    if (autoCenter)
    {
      axisCenterN=axisCenterP=(axisMin+axisMax)>>1;
    }
  
    rangeFactorNegQ=(axisCenterN>axisMin)?(((int32_t)32767<<15)/((int32_t)axisCenterN-axisMin)):0; //Q15
    rangeFactorPosQ=(axisMax>axisCenterP)?(((int32_t)32767<<15)/((int32_t)axisMax-axisCenterP)):0; //Q15
}
