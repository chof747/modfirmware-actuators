#include "servo.h"

#ifdef ESP32
#include <esp_arduino_version.h>
#endif

#define LOGTAG "servo"

#ifdef ESP32
#define INTERVAL pwmFrequency*2
#else
#define INTERVAL 50*
#endif  

using namespace ModFirmWare;

#ifdef ESP32
Servo::Servo(uint8_t controlPin, uint8_t pwmChannel, uint8_t resolution, u_int frequency, u_int minPulse, u_int maxPulse) : Component()
//****************************************************************************************
{
  initialize(controlPin, 0, false, minPulse, maxPulse);
  this->pwmChannel = pwmChannel;
  this->pwmFrequency = frequency;
  this->pwmResolution = resolution;
  speed = calcPulseWidth((maxPulse - minPulse) / 4);  //speed is initialized in half of the pulse width per second

}

Servo::Servo(uint8_t controlPin, uint8_t enablePin, uint8_t pwmChannel, uint8_t resolution, u_int frequency, u_int minPulse, u_int maxPulse)
    : Component()
//****************************************************************************************
{
  initialize(controlPin, enablePin, true, minPulse, maxPulse);
  this->pwmChannel = pwmChannel;
  this->pwmFrequency = frequency;
  this->pwmResolution = resolution;
  speed = calcPulseWidth((maxPulse - minPulse) / 8);  //speed is initialized in quarter of the pulse width per second
  speed = (50 < speed) ? 50 : speed;
}
#else
Servo::Servo(uint8_t controlPin, u_int minPulse, u_int maxPulse)
//****************************************************************************************
{
  initialize(controlPin, 0, false, minPulse, maxPulse);
}

Servo::Servo(uint8_t controlPin, uint8_t enablePin, u_int minPulse, u_int maxPulse)
//****************************************************************************************
{
  initialize(controlPin, enablePin, true, minPulse, maxPulse);
}
#endif // ESP32

bool Servo::setup(Application *app)
//****************************************************************************************
{
  if (!Component::setup(app))
  {
    return false;
  }

#ifdef ESP32
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  if (!ledcAttachChannel(controlPin, pwmFrequency, pwmResolution, pwmChannel))
  {
    return false;
  }
#else
  ledcSetup(pwmChannel, pwmFrequency, pwmResolution);
  // Attach the PWM channel to the specified GPIO pin
  ledcAttachPin(controlPin, pwmChannel);
#endif
  logger->debug(LOGTAG, "Attaching servo to pwm channel = %d via pin %d (f:%d, r:%d)",
                pwmChannel, controlPin, pwmFrequency, pwmResolution);
#else
  pinMode(controlPin, OUTPUT);
  logger->debug(LOGTAG, "Attaching servo to pwm enabled pin %d", controlPin);
#endif // ESP32

  if (enabling)
  {
    pinMode(enablePin, OUTPUT);
    logger->debug(LOGTAG, "Attaching servo on/off to pin %d", enablePin);
  }

  return true;
}

void Servo::loop()
//****************************************************************************************
{

  if (INTERVAL > (millis() - lastChange))
  {
     return;
  }

  if (currentPulse == targetPulse)
  {
    if (parking)
    {
      disable();
      parking = false;
    }
    return;
  }

  int delta = (int)((targetPulse > currentPulse) ? 1 : -1)  * (int)(speed * INTERVAL) / 1000;
  u_int pwm = currentPulse + delta;

  logger->debug(LOGTAG, "Incrementing %i to target = %d from %d", delta, targetPulse, currentPulse);


  if (delta > 0)
  {
    pwm = (targetPulse < pwm) ? targetPulse : (delta + currentPulse);
  }  
  else
  {
    pwm = (targetPulse > pwm) ? targetPulse : (delta + currentPulse);
  }

  #ifdef ESP32
  #if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(controlPin, pwm);
  #else
  ledcWrite(pwmChannel, pwm);
  #endif
  #else
  analogWriteFrequency(50);
  analogWrite(controlPin, pwm);  
  #endif
  currentPulse = pwm;
  lastChange = millis();

}

void Servo::invert(bool inverted)
//****************************************************************************************
{
  this->inverted = inverted;
}

void Servo::setMaxAngle(float maxAngle)
//****************************************************************************************
{
  this->maxAngle = ((360 >= maxAngle) && (0 < maxAngle)) ? (long)(maxAngle * 100) : this->maxAngle;
  logger->debug(LOGTAG, "changed maxAngle of servo to %.2f", maxAngle / 100.0);
}

void Servo::addCalibrationPoint(int val, int mappedTo)
//****************************************************************************************
{
  scale.addCalibrationPoint(val, mappedTo);
}

void Servo::clearCalibration()
//****************************************************************************************
{
  scale.clearCalibration();
}


void Servo::moveToAngle(float angle, bool parkAfter)
//****************************************************************************************
{
  long a = (long)round(angle * 100);
  applyPulseWidth(map(a, 0, maxAngle, minPulse, maxPulse));
  parking = parkAfter;
}

void Servo::moveToPosition(long position, bool parkAfter)
//****************************************************************************************
{
  if (scale.empty())
  {
    logger->warn(LOGTAG, "Cannot move servo without calibration points");
    return;
  }
  applyPulseWidth(scale(position));
  parking = parkAfter;
}

void Servo::disable()
//****************************************************************************************
{
  digitalWrite(enablePin, LOW);
}

void Servo::enable()
//****************************************************************************************
{
  digitalWrite(enablePin, HIGH);
}


void Servo::initialize(uint8_t cp, uint8_t ep, bool en, u_int minpw, u_int maxpw)
//****************************************************************************************
{
  controlPin = cp;
  enablePin = ep;
  enabling = en;
  parking = false;

  minPulse = minpw;
  maxPulse = maxpw;
  currentPulse = 0;
  targetPulse = 0;
  lastChange = 0;

  maxAngle = 18000;
  inverted = false;

  speed = 1;

}

void Servo::applyPulseWidth(int pw)
//****************************************************************************************
{  
  enable();
  targetPulse = calcPulseWidth(pw);
}

long Servo::calcPulseWidth(int pw)
{
#ifdef ESP32  
  int maxDutyCycle = (1 << pwmResolution) - 1; // Maximum duty cycle value based on resolution
  //long pwm = (pw * maxDutyCycle) / (1000000 / pwmFrequency);
  long pwm = (pw * maxDutyCycle * pwmFrequency) / (1000000);

  logger->info(LOGTAG, "Applying pulse width of %d resulting in duty of %d -- maxduty = %d", pw, pwm, maxDutyCycle);
#else
  long pwm = (pw * 1023) / 20000;
#endif // ESP32

  return pwm;
}
