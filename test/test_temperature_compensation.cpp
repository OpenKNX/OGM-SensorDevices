#include "../src/TemperatureCompensation.h"

#include <cassert>
#include <cmath>

int main()
{
    using TemperatureCompensation::humidity;
    using TemperatureCompensation::temperature;

    assert(temperature(20.0f, 0.0f) == 20.0f);
    assert(temperature(20.0f, 1.0f) == 21.0f);
    assert(temperature(20.0f, -1.0f) == 19.0f);
    assert(humidity(20.0f, 50.0f, 0.0f) == 50.0f);
    assert(std::fabs(humidity(20.0f, 50.0f, 1.0f) - 46.99f) < 0.1f);
    assert(std::fabs(humidity(20.0f, 50.0f, -1.0f) - 53.20f) < 0.1f);
    assert(humidity(20.0f, 98.0f, -10.0f) == 100.0f);
    assert(humidity(20.0f, 0.0f, 10.0f) == 0.0f);
}
