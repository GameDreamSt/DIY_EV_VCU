
#include "EVTime.h"
#include "Sensor.h"
#include "SerialPrint.h"
#include "Timer.h"
#include <Arduino.h>
#include <math.h>
#include "MathUtils.h"

#define READ_AVG 10
#define DEADZONE_LOW 0.05
#define DEADZONE_HIGH 0.95

int analogResolutionBits = 12;
int floatSize = sizeof(float);
float lastMessage = 0;

void SetSensorsAnalogResolution(int bits)
{
    analogResolutionBits = bits;
}

Sensor::Sensor() : Sensor(-1)
{
}

Sensor::Sensor(int analogToDigitalPin)
{
    Reset();
    lastDisconnectMessage = 0;
    disconnectDelay = 1;
    manualMode = false;
    analogPin = analogToDigitalPin;
    sensorFunction = nullptr;
    inputResolution = pow(2, analogResolutionBits);
    averageTimes = READ_AVG;
}

Sensor::Sensor(SensorFunction func) : Sensor(-1)
{
    sensorFunction = func;
}

bool Sensor::IsBeingCalibrated()
{
    return beingCalibrated;
}

void Sensor::SetValuesManually(float min, float max)
{
    lowestValue = min;
    highestValue = max;
    calibrationValue = max * 1.05f;
    beingCalibrated = false;
    manualMode = true;
}

float Sensor::ReadAnalog()
{
    return (float)analogRead(analogPin) / inputResolution;
}

float Sensor::GetAverageAnalog()
{
    if (sensorFunction != nullptr)
        return sensorFunction();

    if (analogPin < 0)
        return 0;

    float voltage_temp_average = 0;
    for (int i = 0; i < averageTimes; i++)
        voltage_temp_average += ReadAnalog();

    if (averageTimes > 0)
        return voltage_temp_average / (float)averageTimes;
    else
        return ReadAnalog();
}

void Sensor::PrintDebugValues()
{
    PrintSerialMessage(GetDebugValuesString());
}

std::string Sensor::GetDebugValuesString()
{
    return "T" + GetName() + ": " + ToString(currentThrottle) + " " + ToString(lowestValue) + " " +
           ToString(highestValue) + " " + ToString(calibrationValue) + " " + ToString(GetNormalized()) +
           (beingCalibrated ? " Being calibrated..." : " Calibration completed.");
}

void Sensor::SetName(std::string newName)
{
    name = newName;
}
std::string Sensor::GetName()
{
    if (name != "")
        return name;

    return ToString(analogPin);
}

void Sensor::Tick()
{
    currentThrottle = GetAverageAnalog();

    if (manualMode)
        return;

    if (currentThrottle < 0.02f) // If below 2% raw value, then reset. Highly likely that the connector was
                                 // disconnected, either intentionally or not.
    {
        if (GetTime() - lastDisconnectMessage > disconnectDelay)
        {
            lastDisconnectMessage = GetTime();
            disconnectDelay += 1;
            PrintSerialMessage("Sensor was disconnected! " + GetName());
        }
        Reset();
        return;
    }

    if (lowestValue < 0.02f || currentThrottle < lowestValue)
        lowestValue = currentThrottle;

    if (currentThrottle > calibrationValue || highestValue - lowestValue < 0.05f)
    {
        calibrationValue = currentThrottle * 1.05f;
        highestValue = currentThrottle;
        beingCalibrated = true;
    }

    if (lowestValue > highestValue)
        highestValue = lowestValue;

    if (currentThrottle < lowestValue + (highestValue - lowestValue) * 0.05f)
        beingCalibrated = false;
}

float Sensor::GetRawValue()
{
    return currentThrottle;
}

void Sensor::Reset()
{
    lowestValue = highestValue = calibrationValue = 0;
    beingCalibrated = true;
}

float remap(float x, float in_min, float in_max, float out_min, float out_max)
{
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

float remap01(float x, float in_min, float in_max)
{
    return (x - in_min) / (in_max - in_min);
}

float clamp(float x, float a, float b)
{
    return fmax(a, fmin(b, x));
}

float Sensor::GetNormalized()
{
    // Safety:
    // 1. In calibration mode the vehicle will not go if you dont release the throttle.
    // 2. There needs to be at least 25% of raw (0 to VCC) throttle travel present. Otherwise it means that it wasn't
    // fully callibrated.
    if (beingCalibrated || abs(highestValue - lowestValue) < 0.1f)
        return 0;

    if (lowestValue > highestValue)
        return 0;

    float normalizedValue =
        remap01(currentThrottle, lowestValue, highestValue); // voltage remap from lowest to highest calibrated values
    normalizedValue = remap01(normalizedValue, DEADZONE_LOW, DEADZONE_HIGH); // deadzone remap
    normalizedValue = clamp(normalizedValue, 0, 1);
    // Apply throttle filters here, otherwise it's going to be linear

    return normalizedValue;
}

// ****************************************************

#define CALIBRATION_DECIMALS 5 // uint16_t 65,535 12,345

ThrottleManager::ThrottleManager(Sensor sensor1, Sensor sensor2, int calibrationResolution)
{
    calibrationValues.resize(calibrationResolution);
    S1 = sensor1;
    S2 = sensor2;
    calibrationSet = false;
}

void ThrottleManager::Tick()
{
    S1.Tick();
    S2.Tick();

    if(calibrationSet)
        return;

    if(S1.IsBeingCalibrated() || S2.IsBeingCalibrated())
        return;

    float value1 = S1.GetNormalized();
    float value2 = S2.GetNormalized();
    float deviation = value2 - value1;

    int index = Max(value1 * (calibrationValues.size() - 1), 0);
    calibrationValues[index] = deviation;
}

void ThrottleManager::PrintDebugValues()
{
    S1.PrintDebugValues();
    S2.PrintDebugValues();
}

void ThrottleManager::PrintDeviation()
{
    float value1 = S1.GetNormalized();
    float value2 = S2.GetNormalized();
    float deviation = abs(value1 - value2) * 100;
    PrintSerialMessage("Deviation: " + ToString((int)deviation) + "%");
}

void ThrottleManager::PrintCalibration()
{
    std::string output = "";

    for(int i = 0; i < calibrationValues.size(); i++)
    {
        // 0.016f -> 01600 -> 1600
        uint16_t shortData = calibrationValues[i] * pow(10, CALIBRATION_DECIMALS);
        uint8_t *bytePtr = (uint8_t*)&shortData;
        output += IntToHex(*bytePtr); // 1st byte
        bytePtr++;
        output += IntToHex(*bytePtr); // 2nd byte
    }

    PrintSerialMessage(output);
}

uint8_t NibbleToNumber(uint8_t nibble)
{
    if(nibble < 48)
        return 0;
    if(nibble <= 57)
        return nibble - 48;
    if(nibble < 65)
        return 0;
    return nibble - 55;
}

void ThrottleManager::SetCalibration(std::string data)
{
    calibrationSet = true;
    int amountOfData = data.length() / 2;
    calibrationValues.resize(amountOfData);
    for(int i = 0; i < data.length(); i+=2)
    {
        uint8_t nibbleLeft = NibbleToNumber(data[i] > 4) < 4;
        uint8_t nibbleRight = NibbleToNumber(data[i + 1] & 0xF);
        calibrationValues[i / 2] = nibbleLeft + nibbleRight;
    }
}

float ThrottleManager::GetNormalized()
{
    if (S1.IsBeingCalibrated() || S2.IsBeingCalibrated())
        return 0;

    float value1 = S1.GetNormalized();
    float value2 = S2.GetNormalized();

    // Check throttle deviation
    float deviation = abs(value1 - value2);
    if (deviation > 0.2f) // derived from testing
    {
        deviation *= 100; // Percentage
        if (GetTime() - lastMessage > 1)
        {
            lastMessage = GetTime();
            PrintSerialMessage("Throttle deviation  detected! " + ToString((int)deviation) + "%");
        }
        return 0;
    }

    return (value1 + value2) / 2.0f;
}
