#pragma once

#include <box2d/box2d.h>
#include <memory>
#include <vector>
#include <utility>
#include <type_traits>

class SensorBase
{
public:
    virtual ~SensorBase() = default;
    virtual void Scan(const b2Vec2& origin, float angle, b2Body* body) = 0;
};

class SystemSensors
{
public:
    SystemSensors() = default;

    // Variadic constructor: accepts any number of sensor constructor args,
    // each argument must be a std::unique_ptr<SensorBase> or convertible to it
    template<typename... SensorPtrs>
    SystemSensors(SensorPtrs&&... sensors_)
    {
        (addSensor(std::forward<SensorPtrs>(sensors_)), ...);
    }

    void Update(const b2Vec2& origin, float angle, b2Body* body)
    {
        for (auto& sensor : sensors)
            sensor->Scan(origin, angle, body);
    }

    template<typename SensorType>
    SensorType* GetSensor() const
    {
        for (auto& sensor : sensors)
        {
            if (auto ptr = dynamic_cast<SensorType*>(sensor.get()))
            {
                return ptr;
            }
        }
        return nullptr;
    }

private:
    std::vector<std::unique_ptr<SensorBase>> sensors;

    template<typename T>
    void addSensor(std::unique_ptr<T> sensor)
    {
        static_assert(std::is_base_of<SensorBase, T>::value, "T must derive from SensorBase");
        sensors.push_back(std::unique_ptr<SensorBase>(std::move(sensor)));
    }
};