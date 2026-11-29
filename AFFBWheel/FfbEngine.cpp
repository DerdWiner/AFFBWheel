/*
  Force Feedback Joystick Math
  Joystick model specific code for calculating force feedback.
  Copyright 2016  Jaka Simonic
  Copyright 2019  hoantv
  Copyright 2022  Sulako
  Permission to use, copy, modify, distribute, and sell this
  software and its documentation for any purpose is hereby granted
  without fee, provided that the above copyright notice appear in
  all copies and that both that the copyright notice and this
  permission notice and warranty disclaimer appear in supporting
  documentation, and that the name of the author not be used in
  advertising or publicity pertaining to distribution of the
  software without specific, written prior permission.
  The author disclaim all warranties with regard to this
  software, including all implied warranties of merchantability
  and fitness.  In no event shall the author be liable for any
  special, indirect or consequential damages or any damages
  whatsoever resulting from loss of use, data or profits, whether
  in an action of contract, negligence or other tortious action,
  arising out of or in connection with the use or performance of
  this software.
*/

#include "FfbEngine.h"
#include "HIDReportType.h"

FfbEngine::FfbEngine() {
  settings=nullptr;
  prevTime=millis();
}

void FfbEngine::SetSettings(SettingsData* settings_) {
  settings=settings_;
}

//advance a uint16_t phase field. periodTime is a free running phase: it
//wraps modulo 65536 and is reduced modulo the effect period in
//periodicForce(). Saturating here instead froze every periodic effect
//(sine/square/triangle/sawtooth) after 65 s of run time.
static void addTime16(volatile uint16_t* field, uint32_t dt)
{
  *field=(uint16_t)((uint32_t)*field+dt);
}

void FfbEngine::SetFfb(FfbReportHandler* reporthandler) {
  ffbReportHandler = reporthandler;
}


//returns 15-bit force value in range [-16384..16384]
int16_t FfbEngine::calculateForce(AxisWheel* axis)
{
  if (!ffbReportHandler || !settings)
    return 0;

  int32_t totalForce = 0;
  int32_t tmpForce;

  volatile TEffectState* effect;

  //unsigned wrap-safe delta; capped so a long main loop stall
  //(AFC, debug printing) cannot overflow the uint16_t time fields
  uint32_t _millis=millis();
  uint32_t timeDiff=_millis-prevTime;
  prevTime=_millis;
  if (timeDiff>1000)
    timeDiff=1000;

  uint8_t lastPlaying=0;

  for (uint8_t id = 0; id <= MAX_EFFECTS; id++)
  {
    effect = &ffbReportHandler->gEffectStates[id];
    tmpForce=0;

    //stop effect if it reached duration
    if ((effect->state & MEFFECTSTATE_PLAYING) && !ffbReportHandler->devicePaused)
    {
      
      //duration is checked in 32 bit. elapsedTime is uint16_t, so the old
      //16-bit sum wrapped: effects longer than 65 s never reached their
      //duration and shorter ones were cut at 65 s.
      uint32_t elapsed=effect->elapsedTime;
      if (effect->duration != USB_DURATION_INFINITE)
        elapsed+=timeDiff;

      if ((effect->duration != USB_DURATION_INFINITE) && (elapsed > effect->duration))
      {
        ffbReportHandler->StopEffect(id);
      }
      else
      {
        if (effect->duration != USB_DURATION_INFINITE)
          effect->elapsedTime=(elapsed>65535)?65535:(uint16_t)elapsed;

        lastPlaying=id;

        //ignore effects with unknown type (invalid value from the host)
        if ((effect->effectType < USB_EFFECT_CONSTANT) || (effect->effectType > USB_EFFECT_FRICTION))
          continue;
          
        switch (effect->effectType)
        {
          case USB_EFFECT_CONSTANT:
            tmpForce = constantForce(effect);
            break;
          case USB_EFFECT_RAMP:
            addTime16(&effect->periodTime, timeDiff);
            tmpForce = rampForce(effect);
            break;
          case USB_EFFECT_SQUARE:
          case USB_EFFECT_SINE:
          case USB_EFFECT_TRIANGLE:
          case USB_EFFECT_SAWTOOTHDOWN:
          case USB_EFFECT_SAWTOOTHUP:
            addTime16(&effect->periodTime, timeDiff);
            tmpForce = periodicForce(effect);
            break;
          case USB_EFFECT_SPRING:
            tmpForce = springForce(effect, axis->value);
            break;
          case USB_EFFECT_DAMPER:
            tmpForce = damperForce(effect, axis->velocity);
            break;
          case USB_EFFECT_INERTIA:
            tmpForce = inertiaForce(effect, axis);
            break;
          case USB_EFFECT_FRICTION:
            tmpForce = frictionForce(effect, axis->velocity);
            break;
        }
        
        //applying effect gains
        if ((effect->gain==0)||(settings->gain[effect->effectType]==0))
          tmpForce = 0;
        else
        {
          
          if (effect->gain!=255)
            tmpForce = ((int32_t)tmpForce * (effect->gain+1)) >> 8;

          if (settings->gain[effect->effectType]!=1024)
            tmpForce = applyGain(tmpForce, settings->gain[effect->effectType]);

          tmpForce = constrain(tmpForce, -16383, 16383);
        }

        totalForce+=tmpForce;
        
      }  
    }
  }

  //PID spec: bit7 of the PID status effectBlockIndex = an effect is playing,
  //low bits = index of the most recently played effect
  ffbReportHandler->pidState.effectBlockIndex = lastPlaying ? (uint8_t)(lastPlaying | 0x80) : 0;

  //actuators disabled
  if (!(ffbReportHandler->pidState.status & 2 ) || (!totalForce))
    return 0;

  //applying global gains
  if ((ffbReportHandler->deviceGain==0) || (settings->gain[GAIN_TOTAL]==0))
    return 0;
  else
  {
    if (ffbReportHandler->deviceGain!=255)
      totalForce = (totalForce * (ffbReportHandler->deviceGain +1)) >> 8;

    if (settings->gain[GAIN_TOTAL]!=1024)
      totalForce = applyGain(totalForce, settings->gain[GAIN_TOTAL]);
  }

  return constrain(totalForce, -16383, 16383);
}

int16_t FfbEngine::constantForce(volatile TEffectState*  effect)
{
    return  envelope(effect);
}

int16_t FfbEngine::rampForce(volatile TEffectState*  effect)
{
  int16_t magnitude=envelope(effect);
  
  if (effect->duration==USB_DURATION_INFINITE)
  {
    return effect->offset - magnitude;
  }
  else
  {
    return effect->offset + (int32_t)((int32_t)magnitude * effect->elapsedTime * effect->periodC ) - magnitude;
  }
}

int32_t FfbEngine::periodicForce(volatile TEffectState* effect)
{
  //reduce the free running phase modulo the period. The old loop
  //subtracted period one at a time and could iterate up to 1000 times per
  //call (timeDiff is capped at 1000 ms, period may be 1 ms).
  if (effect->period)
    effect->periodTime=(uint16_t)(effect->periodTime % effect->period);  
  int16_t magnitude=envelope(effect);
  
  switch (effect->effectType)
  {
    case USB_EFFECT_SQUARE:
      return effect->offset + square(effect, magnitude);
    case USB_EFFECT_SINE:
      return effect->offset + sinefix(effect, magnitude);
    case USB_EFFECT_TRIANGLE:
      return effect->offset + triangle(effect, magnitude);
    case USB_EFFECT_SAWTOOTHDOWN:
      return effect->offset + stdown(effect, magnitude);
    case USB_EFFECT_SAWTOOTHUP:
      return effect->offset - stdown(effect, magnitude);
  }

  return 0;
}

int16_t FfbEngine::envelope(volatile TEffectState* effect)
{
    if (effect->attackTime)
    if (effect->elapsedTime < effect->attackTime)
    {
       return ffbsign(effect->magnitude) *(effect->attackLevel + (int32_t)(abs(effect->magnitude) - (int16_t)effect->attackLevel) * (int32_t)effect->elapsedTime * effect->attackTimeC);
    }

    if (effect->duration!=USB_DURATION_INFINITE)
    if (effect->fadeTime)
    if (effect->elapsedTime > effect->duration - effect->fadeTime)
    {
       return ffbsign(effect->magnitude) * (effect->fadeLevel + (int32_t)(abs(effect->magnitude) - (int16_t)effect->fadeLevel) * (int32_t)(effect->duration-effect->elapsedTime) * effect->fadeTimeC);
    }

    return effect->magnitude;
}
  
int16_t FfbEngine::square(volatile TEffectState*  effect, int16_t magnitude)
{
    if (effect->periodTime < effect->halfPeriod)
      return magnitude;
    else
      return -magnitude;
}

int16_t FfbEngine::sinefix(volatile TEffectState*  effect, int16_t magnitude)
{
    return (int32_t)magnitude * sin_fix(effect->periodTime * effect->periodC) >>14;
}

int32_t FfbEngine::triangle(volatile TEffectState*  effect, int32_t magnitude)
{
    if (effect->periodTime < effect->halfPeriod)
      return -magnitude + (int32_t)((int32_t)magnitude * effect->periodTime * effect->periodC);
    else
      return 3 * magnitude - (int32_t)((int32_t)magnitude * effect->periodTime * effect->periodC);
}

//returns int32_t: the intermediate products are wider than int16_t, so
//returning int16_t was an implementation defined narrowing conversion
int32_t FfbEngine::stdown(volatile TEffectState*  effect, int32_t magnitude)
{
    return magnitude - (int32_t)((int32_t)magnitude * effect->periodTime * effect->periodC);
}

int16_t FfbEngine::springForce(volatile TEffectState*  effect, int16_t position) 
{
  int32_t  tempForce;

  position = position >>1;

  if (position < (effect->cpOffset - (int16_t)effect->deadBand)) 
  {
    tempForce = ((position - (effect->cpOffset - (int32_t)effect->deadBand)) * effect->negativeCoefficient) >> 14;
    tempForce = constrain(tempForce, -(int16_t)effect->negativeSaturation, effect->negativeSaturation);
  }
  else 
  if (position > (effect->cpOffset + (int16_t)effect->deadBand)) 
  {
    tempForce = ((position - (effect->cpOffset + (int32_t)effect->deadBand)) * effect->positiveCoefficient) >> 14;
    tempForce = constrain(tempForce, -(int16_t)effect->positiveSaturation, effect->positiveSaturation);
  }
  else
    return 0;
  
  return tempForce;
}


/*
 * damper, inertia, friction 
 * 
 * Про эти эффекты внятного описания найти не удалось
 * возможно, реализация неверна
 * 
 * Could not find any decent information about these effects
 * implementation may be incorrect.
 */

/*
 * damper creates force agains velocity. 
 * Maximum value for velocity is needed for scaling, so it is set with maxVelocityDamper
 */
int16_t FfbEngine::damperForce(volatile TEffectState*  effect, int16_t velocity) 
{
    int32_t  tempForce;

    //scale velocity to condition-effect units, saturating instead of wrapping
    float sVel=velocity * maxVelocityDamperC;
    if (sVel>32767.0)
      sVel=32767.0;
    if (sVel<-32767.0)
      sVel=-32767.0;
    int32_t sVelocity=(int32_t)sVel;
    
    if (sVelocity < (effect->cpOffset - (int32_t)effect->deadBand)) 
    {
        tempForce = ((sVelocity - (effect->cpOffset - (int32_t)effect->deadBand)) * effect->negativeCoefficient) >>14;
        tempForce = constrain(tempForce, -(int16_t)effect->negativeSaturation, effect->negativeSaturation);
    }
    else 
    if (sVelocity > (effect->cpOffset + (int32_t)effect->deadBand)) 
    {
        tempForce = ((sVelocity - (effect->cpOffset + (int32_t)effect->deadBand)) * effect->positiveCoefficient)>>14;
        tempForce = constrain(tempForce, -(int16_t)effect->positiveSaturation, effect->positiveSaturation);
    }
    else
      return 0;

    return tempForce;
}


/*
 * Inertia effect should oppose acceleration.
 * maximum value for acceleration is set with maxAccelerationInertia
*/
int16_t FfbEngine::inertiaForce(volatile TEffectState*  effect, AxisWheel* axis) 
{
    int32_t  tempForce;
    
    //inertia effect works only for deceleration
    if (ffbsign(axis->acceleration)==ffbsign(axis->velocity))
      return 0;
      
    //scale acceleration to condition-effect units, saturating instead of wrapping
    float sAcc=axis->acceleration * maxAccelerationInertiaC;
    if (sAcc>32767.0)
      sAcc=32767.0;
    if (sAcc<-32767.0)
      sAcc=-32767.0;
    int32_t acceleration=(int32_t)sAcc;
   
    if (acceleration < (effect->cpOffset - (int16_t)effect->deadBand)) 
    {
        tempForce = ((acceleration - (effect->cpOffset - (int32_t)effect->deadBand)) * effect->negativeCoefficient)>>14;

        //Saturation ignored if is 0
        if (effect->negativeSaturation)
          tempForce = constrain(tempForce, -(int16_t)effect->negativeSaturation, effect->negativeSaturation);
    }
    else 
    if (acceleration > (effect->cpOffset + (int16_t)effect->deadBand)) 
    {
        tempForce = ((acceleration - (effect->cpOffset + (int32_t)effect->deadBand)) * effect->positiveCoefficient)>>14;
      
        if (effect->positiveSaturation)
          tempForce = constrain(tempForce, -(int16_t)effect->positiveSaturation, effect->positiveSaturation);
    }
    else
      return 0;

    return tempForce;
}



/*
 * Friction effect must create constant force against movement.
 * At tiny values of velocity constant force causes overshoot and wheel jerking, so a small slope is added
 * again, maximum value for velocity is set with maxVelocityFriction
 * 
 * cpOffset and saturation ignored
 */
int16_t FfbEngine::frictionForce(volatile TEffectState*  effect, int16_t velocity) 
{
       
    if (velocity==0)
      return 0;
   
    //scale velocity to condition-effect units, saturating instead of wrapping
    float sVel=velocity * maxVelocityFrictionC;
    if (sVel>32767.0)
      sVel=32767.0;
    if (sVel<-32767.0)
      sVel=-32767.0;
    int32_t sVelocity=(int32_t)sVel;

    int16_t coefficient;
    int32_t tVelocity;

    if (sVelocity>0)
    {
      coefficient=effect->positiveCoefficient;
      tVelocity=sVelocity-effect->deadBand;
    }
    else
    {
      coefficient=-effect->negativeCoefficient;
      tVelocity=-sVelocity-effect->deadBand;
    }

    if (tVelocity > 256)
    {
      return coefficient;
    }
    else
    if (tVelocity>0)
    {
      return (int16_t)(((int32_t)tVelocity * coefficient) >> 8);
    }

    return 0;
}

int16_t applyGain(int32_t force, int16_t gain)
{
    //32-bit saturating math (avoids libgcc 64-bit helpers): the output is
    //constrained to +/-16383, so any product of (16383<<10) or more has the
    //same result after the shift. Saturating before multiplying keeps the
    //product under (16383<<10), which fits in int32.
    bool neg=(force<0)^(gain<0);
    int32_t f=(force<0)?-force:force;
    int32_t g=(gain<0)?-gain:gain;
    const int32_t SAT=16383L<<10;

    if (g==0)
      return 0;

    if (f>=SAT/g)      //product would saturate the constrained output
      return neg?-16383:16383;

    int32_t r=(f*g)>>10;
    return (int16_t)(neg?-r:r);
}
