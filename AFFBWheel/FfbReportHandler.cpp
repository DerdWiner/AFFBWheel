/*
  Force Feedback Joystick
  Joystick model specific code for handling force feedback data.
  Copyright 2012  Tero Loimuneva (tloimu [at] gmail [dot] com)
  Copyright 2013  Saku Kekkonen
  Copyright 2016  Jaka Simonic    (telesimke [at] gmail [dot] com)
  Copyright 2019  Hoan Tran (tranvanhoan206 [at] gmail [dot] com)
  Copyright 2021  Sulako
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

#include "FfbReportHandler.h"

//Effect block indices are 1..MAX_EFFECTS; 0 is reserved and 0xFF means "all"
//in Block Free. The host is free to send anything in the 8 bit field, so
//every index that comes off the wire has to be validated before it is used
//to address gEffectStates[] (MAX_EFFECTS+1 entries).
static inline bool validEffectIndex(uint8_t eid)
{
  return (eid >= 1) && (eid <= MAX_EFFECTS);
}

FfbReportHandler::FfbReportHandler() {
  nextEID = 1;
  devicePaused = 0;
  deviceGain=255;
  //the RAM pool starts out completely free. Without this the first pool
  //query (PID Block Load, report 2) reported 0 bytes available while the
  //device was empty, and every CreateNewEffect looked like it was eating
  //the last bytes of a full pool.
  pidBlockLoad.ramPoolAvailable = MEMORY_SIZE;
}

FfbReportHandler::~FfbReportHandler() {
  FreeAllEffects();
}

uint8_t FfbReportHandler::GetNextFreeEffect(void)
{
  //effect IDs are 1..MAX_EFFECTS (0 is reserved)
  if (nextEID > MAX_EFFECTS)
    return 0;

  uint8_t id = nextEID++;

  // Find the next free effect ID for next time
  while (nextEID <= MAX_EFFECTS)
  {
    if (gEffectStates[nextEID].state == 0)
      break;
    nextEID++;
  }

  gEffectStates[id].state = MEFFECTSTATE_ALLOCATED;

  return id;
}

void FfbReportHandler::StopAllEffects(void)
{
  for (uint8_t id = 0; id <= MAX_EFFECTS; id++)
    StopEffect(id);
}

void FfbReportHandler::StartEffect(uint8_t id)
{
  if (id > MAX_EFFECTS)
    return;
  gEffectStates[id].state = MEFFECTSTATE_PLAYING;
  gEffectStates[id].elapsedTime = 0;
  //restart periodic phase from the offset set by SetPeriodic
  gEffectStates[id].periodTime = gEffectStates[id].phaseOffset;
}

void FfbReportHandler::StopEffect(uint8_t id)
{
  if (id > MAX_EFFECTS)
    return;
  //stopping does not free the effect block, only BlockFree does
  gEffectStates[id].state &= ~MEFFECTSTATE_PLAYING;
}

void FfbReportHandler::FreeEffect(uint8_t id)
{
  if (id > MAX_EFFECTS)
    return;
  if (gEffectStates[id].state == 0)
    return;
  gEffectStates[id].state = 0;
  pidBlockLoad.ramPoolAvailable += SIZE_EFFECT;
  if (id < nextEID)
    nextEID = id;
}

void FfbReportHandler::FreeAllEffects(void)
{
  nextEID = 1;
  memset((void*)&gEffectStates, 0, sizeof(gEffectStates));
  pidBlockLoad.ramPoolAvailable = MEMORY_SIZE;
}

void FfbReportHandler::FfbHandle_EffectOperation(USB_FFBReport_EffectOperation_Output_Data_t* data)
{
  //an out of range block index would address past gEffectStates[]
  if (!validEffectIndex(data->effectBlockIndex))
    return;

  if (data->operation == 1)
  { // Start
    volatile TEffectState* effect = &gEffectStates[data->effectBlockIndex];
    //loop scale applies to this playback only: always derive the duration
    //from the base duration set by SetEffect, so repeated Start does not
    //compound the scaling
    if (data->loopCount == 0xFF)
      effect->duration = USB_DURATION_INFINITE;
    else if (data->loopCount > 1)
    {
      int32_t d=(int32_t)effect->baseDuration * data->loopCount;
      effect->duration = (d >= USB_DURATION_INFINITE) ? USB_DURATION_INFINITE : (uint16_t)d;
    }
    else
      effect->duration = effect->baseDuration;
    StartEffect(data->effectBlockIndex);
  }
  else if (data->operation == 2)
  { // StartSolo

    // Stop all first
    StopAllEffects();

    // Then start the given effect
    StartEffect(data->effectBlockIndex);
  }
  else if (data->operation == 3)
  { // Stop

    StopEffect(data->effectBlockIndex);
  }
  else
  {
  }
}

void FfbReportHandler::FfbHandle_BlockFree(USB_FFBReport_BlockFree_Output_Data_t* data)
{
  uint8_t eid = data->effectBlockIndex;

  if (eid == 0xFF)
  { // all effects
    FreeAllEffects();
  }
  else
  {
    //only a valid index may be freed; 0xFF (all) is handled above
    if (validEffectIndex(eid))
      FreeEffect(eid);
  }
}

void FfbReportHandler::FfbHandle_DeviceControl(USB_FFBReport_DeviceControl_Output_Data_t* data)
{
  uint8_t control = data->control;

  if (control == 0x01)
  { // 1=Enable Actuators
    pidState.status |= 2;
  }
  else if (control == 0x02)
  { // 2=Disable Actuators
    pidState.status &= ~(0x02);
  }
  else if (control == 0x03)
  { // 3=Stop All Effects
    StopAllEffects();
  }
  else if (control == 0x04)
  { //  4=Reset
    FreeAllEffects();
  }
  else if (control == 0x05)
  { // 5=Pause
    devicePaused = 1;
    pidState.status |= 0x01;   //bit0 = Device Paused
  }
  else if (control == 0x06)
  { // 6=Continue
    devicePaused = 0;
    pidState.status &= (uint8_t)~0x01;
  }
  else
  { //every other control code is reserved by the PID report and ignored
    //(the old `control & (0xFF - 0x3F)` test was always true and empty)
  }
}

void FfbReportHandler::FfbHandle_DeviceGain(USB_FFBReport_DeviceGain_Output_Data_t* data)
{
   deviceGain = data->gain;
}

void FfbReportHandler::FfbHandle_SetCustomForce(USB_FFBReport_SetCustomForce_Output_Data_t* data)
{
}
void FfbReportHandler::FfbHandle_SetCustomForceData(USB_FFBReport_SetCustomForceData_Output_Data_t* data)
{
}
void FfbReportHandler::FfbHandle_SetDownloadForceSample(USB_FFBReport_SetDownloadForceSample_Output_Data_t* data)
{
}

void FfbReportHandler::FfbHandle_SetEffect(USB_FFBReport_SetEffect_Output_Data_t* data)
{
  //the descriptor declares 1..MAX_EFFECTS, but the field is 8 bit wide
  if (!validEffectIndex(data->effectBlockIndex))
    return;

  volatile TEffectState* effect = &gEffectStates[data->effectBlockIndex];

  effect->duration = data->duration;
  effect->baseDuration = data->duration;
  effect->directionX = data->directionX;
  effect->directionY = data->directionY;
  effect->effectType = data->effectType;
  effect->gain = data->gain;
  effect->enableAxis = data->enableAxis;

  
  if (effect->period==0)
    effect->period=1;
    
  switch (effect->effectType)
  {
      case USB_EFFECT_RAMP:
        effect->periodC = effect->duration ? (2.0 / effect->duration) : 0.0;
        break;
      case USB_EFFECT_SINE:
        effect->periodC = 65535.0 / effect->period;
        break;
      case USB_EFFECT_TRIANGLE: 
        effect->periodC = 4.0 / effect->period;
        break;
      case USB_EFFECT_SAWTOOTHUP:
      case USB_EFFECT_SAWTOOTHDOWN:
        effect->periodC = 2.0 / effect->period;
        break;
  }

  if (effect->fadeTime || effect->attackTime)
  {
    //clamp so (duration - attackTime) cannot wrap around
    if (effect->attackTime > effect->duration)
      effect->attackTime = effect->duration;
    if (effect->fadeTime > effect->duration - effect->attackTime)
      effect->fadeTime = effect->duration - effect->attackTime;
  
     effect->fadeTimeC=effect->fadeTime ? (1.0/effect->fadeTime) : 0.0;
     effect->attackTimeC=effect->attackTime ? (1.0/effect->attackTime) : 0.0;
  }
 
}

void FfbReportHandler::SetEnvelope(USB_FFBReport_SetEnvelope_Output_Data_t* data, volatile TEffectState* effect)
{
  effect->attackLevel = abs(data->attackLevel);
  effect->fadeLevel = abs(data->fadeLevel);
  effect->attackTime = data->attackTime;
  effect->fadeTime = data->fadeTime;
  
  if (effect->fadeTime || effect->attackTime)
  {
    if (effect->duration)
    {
      //clamp so (duration - attackTime) cannot wrap around
      if (effect->attackTime > effect->duration)
        effect->attackTime = effect->duration;
      if (effect->fadeTime > effect->duration - effect->attackTime)
        effect->fadeTime = effect->duration - effect->attackTime;
    }
  
    effect->attackTimeC=effect->attackTime ? (1.0/effect->attackTime) : 0.0;
    effect->fadeTimeC=effect->fadeTime ? (1.0/effect->fadeTime) : 0.0;
  }

}

void FfbReportHandler::SetCondition(USB_FFBReport_SetCondition_Output_Data_t* data, volatile TEffectState* effect)
{
  if ((data->parameterBlockOffset & 0x0F) !=0) //ignore Y axis
    return;
  effect->cpOffset = data->cpOffset;
  effect->positiveCoefficient = data->positiveCoefficient;
  effect->negativeCoefficient = data->negativeCoefficient;
  effect->positiveSaturation = data->positiveSaturation;
  effect->negativeSaturation = data->negativeSaturation;
  effect->deadBand = data->deadBand;

}

void FfbReportHandler::SetPeriodic(USB_FFBReport_SetPeriodic_Output_Data_t* data, volatile TEffectState* effect)
{

  effect->magnitude = data->magnitude;
  effect->offset = data->offset;

  effect->period = data->period;
  if (effect->period==0)
    effect->period=1;
  effect->halfPeriod = effect->period>>1;

  //every derived value must use the normalized period. Using the raw
  //data->period here divided by zero for period==0 (periodC=inf/NaN fed
  //the waveform) and produced a phase offset of 0 for any short period.
  effect->phaseOffset=(uint16_t)((uint32_t)effect->period * data->phase * (1.0 / 36000));
  effect->periodTime=effect->phaseOffset;

  switch (effect->effectType)
  {
      case USB_EFFECT_SINE:
        effect->periodC = 65535.0 / effect->period;
        break;
      case USB_EFFECT_TRIANGLE:
        effect->periodC = 4.0 / effect->period;
        break;
      case USB_EFFECT_SAWTOOTHUP:
      case USB_EFFECT_SAWTOOTHDOWN:
        effect->periodC = 2.0 / effect->period;
        break;
  }

}

void FfbReportHandler::SetConstantForce(USB_FFBReport_SetConstantForce_Output_Data_t* data, volatile TEffectState* effect)
{
  effect->magnitude = data->magnitude;
}

void FfbReportHandler::SetRampForce(USB_FFBReport_SetRampForce_Output_Data_t* data, volatile TEffectState* effect)
{
  effect->offset=((int32_t)data->endMagnitude + data->startMagnitude) >> 1;
  effect->magnitude=((int32_t)data->endMagnitude - data->startMagnitude) >> 1;
}

void FfbReportHandler::FfbOnCreateNewEffect(USB_FFBReport_CreateNewEffect_Feature_Data_t* inData)
{
  pidBlockLoad.reportId = 6;

  //the pool is a real budget: MEMORY_SIZE bytes, SIZE_EFFECT per block.
  //Checking it before allocating keeps ramPoolAvailable from wrapping
  //around (it is uint16_t) once more than MEMORY_SIZE/SIZE_EFFECT blocks
  //have been created without being freed.
  if (pidBlockLoad.ramPoolAvailable < SIZE_EFFECT)
  {
    pidBlockLoad.effectBlockIndex = 0;
    pidBlockLoad.loadStatus = 2;    // 1=Success,2=Full,3=Error
    return;
  }

  pidBlockLoad.effectBlockIndex = GetNextFreeEffect();

  if (pidBlockLoad.effectBlockIndex == 0)
  {
    pidBlockLoad.loadStatus = 2;    // 1=Success,2=Full,3=Error
  }
  else
  {
    pidBlockLoad.loadStatus = 1;    // 1=Success,2=Full,3=Error

    volatile TEffectState* effect = &gEffectStates[pidBlockLoad.effectBlockIndex];

    memset((void*)effect, 0, sizeof(TEffectState));
    effect->state = MEFFECTSTATE_ALLOCATED;
    pidBlockLoad.ramPoolAvailable -= SIZE_EFFECT;
  }
}

uint8_t* FfbReportHandler::FfbOnPIDPool()
{
  //pool query must not reset effects
  pidPoolReport.reportId = 7;
  pidPoolReport.ramPoolSize = MEMORY_SIZE;
  pidPoolReport.maxSimultaneousEffects = MAX_EFFECTS;
  pidPoolReport.memoryManagement = 3;
  return (uint8_t*)&pidPoolReport;
}

uint8_t* FfbReportHandler::FfbOnPIDBlockLoad()
{
  return (uint8_t*)&pidBlockLoad;
}

uint8_t* FfbReportHandler::FfbOnPIDStatus()
{
  return (uint8_t*)&pidState;
}


void FfbReportHandler::FfbOnUsbData(uint8_t* data, uint16_t len)
{
  uint8_t effectId = data[1]; // effectBlockIndex is always the second byte.

  //reports that address an effect slot (SetEffect, SetEnvelope, SetCondition,
  //SetPeriodic, SetConstantForce, SetRampForce, EffectOperation) must carry a
  //valid effect index (1..MAX_EFFECTS, 0 is reserved). Without this check a
  //malformed report would read/write past the end of gEffectStates[].
  //BlockFree (11) is excluded: it handles 0xFF = "free all" itself.
  if (((data[0] >= 1) && (data[0] <= 6)) || (data[0] == 10))
  {
    if ((effectId == 0) || (effectId > MAX_EFFECTS))
      return;
  }

  switch (data[0])    // reportID
  {
    case 1:
      FfbHandle_SetEffect((USB_FFBReport_SetEffect_Output_Data_t*)data);
      break;
    case 2:
      SetEnvelope((USB_FFBReport_SetEnvelope_Output_Data_t*)data, &gEffectStates[effectId]);
      break;
    case 3:
      SetCondition((USB_FFBReport_SetCondition_Output_Data_t*)data, &gEffectStates[effectId]);
      break;
    case 4:
      SetPeriodic((USB_FFBReport_SetPeriodic_Output_Data_t*)data, &gEffectStates[effectId]);
      break;
    case 5:
      SetConstantForce((USB_FFBReport_SetConstantForce_Output_Data_t*)data, &gEffectStates[effectId]);
      break;
    case 6:
      SetRampForce((USB_FFBReport_SetRampForce_Output_Data_t*)data, &gEffectStates[effectId]);
      break;
    case 7:
      //FfbHandle_SetCustomForceData((USB_FFBReport_SetCustomForceData_Output_Data_t*)data);
      break;
    case 8:
      //FfbHandle_SetDownloadForceSample((USB_FFBReport_SetDownloadForceSample_Output_Data_t*)data);
      break;
    case 9:
      break;
    case 10:
      FfbHandle_EffectOperation((USB_FFBReport_EffectOperation_Output_Data_t*)data);
      break;
    case 11:
      FfbHandle_BlockFree((USB_FFBReport_BlockFree_Output_Data_t*)data);
      break;
    case 12:
      FfbHandle_DeviceControl((USB_FFBReport_DeviceControl_Output_Data_t*)data);
      break;
    case 13:
      FfbHandle_DeviceGain((USB_FFBReport_DeviceGain_Output_Data_t*)data);
      break;
    case 14:
      //FfbHandle_SetCustomForce((USB_FFBReport_SetCustomForce_Output_Data_t*)data);
      break;
    case 15:
      //commands from GUI. memcpy, not a cast: data comes from the USB
      //buffer and need not be aligned for a 16-bit member.
      memcpy((void*)&usbCommand, (const void*)data, sizeof(USB_GUI_Command));
      break;
    default:
      break;
  }
};
