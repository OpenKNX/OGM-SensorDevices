#pragma once

#include <math.h>

namespace TemperatureCompensation
{
    inline float temperature(float measuredTemperature, float temperatureOffset)
    {
        return measuredTemperature + temperatureOffset;
    }

    inline float humidity(float temperature, float relativeHumidity, float temperatureOffset)
    {
        if (temperatureOffset == 0.0f)
            return relativeHumidity;

        const float correctedTemperature = TemperatureCompensation::temperature(temperature, temperatureOffset);
        const float correctedHumidity = relativeHumidity * expf(
            17.269f * (temperature / (237.3f + temperature) -
                       correctedTemperature / (237.3f + correctedTemperature)));
        if (correctedHumidity < 0.0f)
            return 0.0f;
        if (correctedHumidity > 100.0f)
            return 100.0f;
        return correctedHumidity;
    }
}
