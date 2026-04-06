// ============================================================================
// Полный код системы автоматического полива
// Среда: CoDeSys 3.5 C++ Module
// Контроллер: ПЛК200
// ============================================================================

// ============================================================================
// SensorManager.h
// ============================================================================

#pragma once
#include <vector>
#include <deque>
#include <cmath>

enum class SensorIndex : int {
    SOIL_MOISTURE = 0,
    AIR_TEMP = 1,
    AIR_HUMIDITY = 2,
    WATER_LEVEL = 3,
    PRESSURE = 4
};

class SensorManager {
private:
    static constexpr int FILTER_WINDOW = 10;
    static constexpr float INVALID_THRESHOLD = 5;

    struct SensorData {
        float raw_value = 0.0f;
        float filtered_value = 0.0f;
        std::deque<float> history;
        bool is_valid = true;
        unsigned int error_count = 0;
    };

    std::vector<SensorData> sensors;

    float lowPassFilter(float new_value, std::deque<float>& history) {
        history.push_back(new_value);
        if (history.size() > FILTER_WINDOW) {
            history.pop_front();
        }
        float sum = 0.0f;
        for (float val : history) {
            sum += val;
        }
        return sum / history.size();
    }

public:
    explicit SensorManager(int num_sensors) : sensors(num_sensors) {}

    void updateSensor(SensorIndex index, float raw_value) {
        int idx = static_cast<int>(index);
        if (idx >= static_cast<int>(sensors.size())) return;

        sensors[idx].raw_value = raw_value;
        sensors[idx].filtered_value = lowPassFilter(raw_value, sensors[idx].history);

        bool out_of_range = false;
        if (index == SensorIndex::SOIL_MOISTURE) {
            out_of_range = (raw_value < 0.0f || raw_value > 100.0f);
        }
        else if (index == SensorIndex::AIR_TEMP) {
            out_of_range = (raw_value < -40.0f || raw_value > 80.0f);
        }
        else if (index == SensorIndex::AIR_HUMIDITY) {
            out_of_range = (raw_value < 0.0f || raw_value > 100.0f);
        }
        else if (index == SensorIndex::WATER_LEVEL) {
            out_of_range = (raw_value < 0.0f || raw_value > 100.0f);
        }
        else if (index == SensorIndex::PRESSURE) {
            out_of_range = (raw_value < 0.0f || raw_value > 10.0f);
        }

        if (out_of_range) {
            sensors[idx].error_count++;
            if (sensors[idx].error_count >= INVALID_THRESHOLD) {
                sensors[idx].is_valid = false;
            }
        }
        else {
            sensors[idx].error_count = 0;
            sensors[idx].is_valid = true;
        }
    }

    float getFilteredValue(SensorIndex index) const {
        int idx = static_cast<int>(index);
        if (idx >= static_cast<int>(sensors.size())) return 0.0f;
        return sensors[idx].filtered_value;
    }

    float getRawValue(SensorIndex index) const {
        int idx = static_cast<int>(index);
        if (idx >= static_cast<int>(sensors.size())) return 0.0f;
        return sensors[idx].raw_value;
    }

    bool isSensorValid(SensorIndex index) const {
        int idx = static_cast<int>(index);
        if (idx >= static_cast<int>(sensors.size())) return false;
        return sensors[idx].is_valid;
    }

    void resetSensor(SensorIndex index) {
        int idx = static_cast<int>(index);
        if (idx >= static_cast<int>(sensors.size())) return;
        sensors[idx].error_count = 0;
        sensors[idx].is_valid = true;
        sensors[idx].history.clear();
    }
};

// ============================================================================
// SoilMoistureModel.h
// ============================================================================

#pragma once
#include <array>
#include <cmath>

class SoilMoistureModel {
private:
    float kc;
    float dt;
    float field_capacity;
    float wilting_point;

    float calculateET0(float temperature, float humidity) const {
        float et0 = 0.0023f * (temperature + 17.8f) * std::sqrt(std::abs(temperature - 20.0f));
        if (et0 < 0.0f) et0 = 0.0f;
        if (temperature > 35.0f) et0 *= 1.2f;
        if (humidity > 80.0f) et0 *= 0.7f;
        if (et0 > 1.5f) et0 = 1.5f;
        return et0;
    }

public:
    explicit SoilMoistureModel(float culture_coefficient = 0.85f,
        float time_step = 1.0f,
        float fc = 70.0f,
        float wp = 30.0f)
        : kc(culture_coefficient), dt(time_step),
        field_capacity(fc), wilting_point(wp) {
    }

    std::array<float, 24> predictMoisture(float current_moisture,
        float temperature,
        float humidity,
        int horizon_hours) const {
        std::array<float, 24> prediction;
        prediction.fill(0.0f);

        float et0 = calculateET0(temperature, humidity);
        float et = kc * et0;
        float moisture = current_moisture;

        for (int i = 0; i < horizon_hours && i < 24; ++i) {
            moisture -= et * dt;
            if (moisture < 0.0f) moisture = 0.0f;
            if (moisture > field_capacity) moisture = field_capacity;
            prediction[i] = moisture;
        }
        return prediction;
    }

    int getTimeToThreshold(float current_moisture,
        float temperature,
        float humidity,
        float threshold) const {
        if (current_moisture <= threshold) return 0;

        float et0 = calculateET0(temperature, humidity);
        float et = kc * et0;

        if (et <= 0.001f) return 24;

        float delta = current_moisture - threshold;
        int hours = static_cast<int>(delta / (et * dt));
        if (hours < 0) return 0;
        if (hours > 24) return 24;
        return hours;
    }

    void updateCultureCoefficient(float new_kc) {
        if (new_kc >= 0.3f && new_kc <= 1.2f) {
            kc = new_kc;
        }
    }

    float getFieldCapacity() const { return field_capacity; }
    float getWiltingPoint() const { return wilting_point; }
    float getCultureCoefficient() const { return kc; }
};

// ============================================================================
// AdaptivePID.h
// ============================================================================

#pragma once
#include <cmath>
#include <algorithm>

class AdaptivePID {
private:
    float Kp, Ki, Kd;
    float setpoint;
    float integral;
    float prev_error;
    float output_min;
    float output_max;
    float adaptation_rate;

    float clamp(float value, float min_val, float max_val) {
        return std::max(min_val, std::min(max_val, value));
    }

public:
    AdaptivePID(float kp = 2.0f, float ki = 0.5f, float kd = 1.0f,
        float min_out = 0.0f, float max_out = 100.0f,
        float adapt_rate = 0.01f)
        : Kp(kp), Ki(ki), Kd(kd),
        output_min(min_out), output_max(max_out),
        adaptation_rate(adapt_rate),
        integral(0.0f), prev_error(0.0f) {
        setpoint = 60.0f;
    }

    void setSetpoint(float sp) {
        setpoint = clamp(sp, 30.0f, 80.0f);
    }

    float getSetpoint() const {
        return setpoint;
    }

    float calculate(float process_value, float dt_sec) {
        if (dt_sec <= 0.0f) return 0.0f;

        float error = setpoint - process_value;
        float p_term = Kp * error;

        integral += error * dt_sec;
        if (Ki > 0.001f) {
            integral = clamp(integral, -output_max / Ki, output_max / Ki);
        }
        float i_term = Ki * integral;

        float derivative = (error - prev_error) / dt_sec;
        float d_term = Kd * derivative;

        float output = p_term + i_term + d_term;
        output = clamp(output, output_min, output_max);

        prev_error = error;
        return output;
    }

    void adapt(float error, float error_derivative) {
        if (std::abs(error) > 10.0f && error_derivative > 0.0f) {
            Kp *= (1.0f + adaptation_rate);
            Kp = clamp(Kp, 0.1f, 10.0f);
        }
        else if (std::abs(error) < 5.0f && std::abs(error_derivative) < 0.1f) {
            Ki *= (1.0f - adaptation_rate * 0.5f);
            Ki = clamp(Ki, 0.01f, 2.0f);
        }
        if (std::abs(error_derivative) > 2.0f) {
            Kd *= (1.0f + adaptation_rate * 0.5f);
            Kd = clamp(Kd, 0.1f, 5.0f);
        }
    }

    void reset() {
        integral = 0.0f;
        prev_error = 0.0f;
    }

    float getKp() const { return Kp; }
    float getKi() const { return Ki; }
    float getKd() const { return Kd; }
};

// ============================================================================
// IrrigationLogic.h
// ============================================================================

#pragma once
#include <cstdint>

struct ZoneControl {
    bool active = false;
    float setpoint_low = 40.0f;
    float setpoint_high = 70.0f;
    uint32_t on_delay_counter = 0;
    uint32_t off_delay_counter = 0;
    bool pending_on = false;
    bool pending_off = false;

    ZoneControl() = default;
    ZoneControl(float low, float high) : setpoint_low(low), setpoint_high(high) {}
};

class IrrigationLogic {
private:
    static constexpr uint32_t DELAY_CYCLES = 30;
    static constexpr float HYSTERESIS = 5.0f;

    ZoneControl drip_zone;
    ZoneControl sprinkler_zone;

    float water_level = 100.0f;
    float min_water_level = 15.0f;
    bool emergency_stop = false;

    bool updateZone(ZoneControl& zone, float current_value, bool condition_on) {
        bool should_be_on = condition_on;

        if (should_be_on && !zone.active && !zone.pending_on) {
            zone.pending_on = true;
            zone.on_delay_counter = 0;
        }

        if (zone.pending_on) {
            zone.on_delay_counter++;
            if (zone.on_delay_counter >= DELAY_CYCLES) {
                zone.active = true;
                zone.pending_on = false;
            }
        }

        if (!should_be_on && zone.active && !zone.pending_off) {
            zone.pending_off = true;
            zone.off_delay_counter = 0;
        }

        if (zone.pending_off) {
            zone.off_delay_counter++;
            if (zone.off_delay_counter >= DELAY_CYCLES) {
                zone.active = false;
                zone.pending_off = false;
            }
        }

        return zone.active;
    }

public:
    IrrigationLogic(float drip_low = 40.0f, float drip_high = 70.0f,
        float sprinkler_low = 40.0f, float sprinkler_high = 60.0f,
        float min_water = 15.0f)
        : drip_zone(drip_low, drip_high),
        sprinkler_zone(sprinkler_low, sprinkler_high),
        min_water_level(min_water) {
    }

    void update(float soil_moisture, float air_humidity, float current_water_level) {
        water_level = current_water_level;
        emergency_stop = (water_level < min_water_level);

        if (emergency_stop) {
            drip_zone.active = false;
            sprinkler_zone.active = false;
            return;
        }

        bool drip_condition_raw = (soil_moisture < drip_zone.setpoint_low);
        bool drip_condition = drip_condition_raw ||
            (drip_zone.active && soil_moisture < drip_zone.setpoint_high + HYSTERESIS);

        bool sprinkler_condition_raw = (air_humidity < sprinkler_zone.setpoint_low);
        bool sprinkler_condition = sprinkler_condition_raw ||
            (sprinkler_zone.active && air_humidity < sprinkler_zone.setpoint_high + HYSTERESIS);

        bool final_sprinkler_condition = sprinkler_condition && !drip_zone.active;

        updateZone(drip_zone, soil_moisture, drip_condition);
        updateZone(sprinkler_zone, air_humidity, final_sprinkler_condition);
    }

    bool isDripActive() const { return drip_zone.active; }
    bool isSprinklerActive() const { return sprinkler_zone.active; }
    bool isEmergencyStop() const { return emergency_stop; }

    void setDripThresholds(float low, float high) {
        if (low >= 20.0f && low <= 80.0f && high > low && high <= 90.0f) {
            drip_zone.setpoint_low = low;
            drip_zone.setpoint_high = high;
        }
    }

    void setSprinklerThresholds(float low, float high) {
        if (low >= 30.0f && low <= 70.0f && high > low && high <= 80.0f) {
            sprinkler_zone.setpoint_low = low;
            sprinkler_zone.setpoint_high = high;
        }
    }

    float getDripLow() const { return drip_zone.setpoint_low; }
    float getDripHigh() const { return drip_zone.setpoint_high; }
    float getSprinklerLow() const { return sprinkler_zone.setpoint_low; }
    float getSprinklerHigh() const { return sprinkler_zone.setpoint_high; }
};

// ============================================================================
// IrrigationController.cpp (главный модуль интеграции с CoDeSys)
// ============================================================================

#include "SensorManager.h"
#include "SoilMoistureModel.h"
#include "AdaptivePID.h"
#include "IrrigationLogic.h"

extern "C" {
    // Входные переменные (из CoDeSys)
    float g_AI_SoilMoisture = 60.0f;
    float g_AI_AirTemp = 25.0f;
    float g_AI_AirHumidity = 50.0f;
    float g_AI_WaterLevel = 80.0f;
    float g_AI_Pressure = 4.0f;

    // Выходные переменные (в CoDeSys)
    bool g_DO_DripValve = false;
    bool g_DO_SprinklerValve = false;
    bool g_Alarm_LowWater = false;
    bool g_Alarm_SensorFault = false;

    // Отладочные переменные
    float g_Debug_TimeToIrrigation = 0.0f;
    float g_Debug_PID_Output = 0.0f;
    float g_Debug_CurrentMoisture = 0.0f;
    float g_Debug_TargetMoisture = 60.0f;
    bool g_Debug_EmergencyStop = false;
}

static SensorManager* g_sensors = nullptr;
static SoilMoistureModel* g_model = nullptr;
static AdaptivePID* g_pid = nullptr;
static IrrigationLogic* g_logic = nullptr;
static uint32_t cycle_counter = 0;

extern "C" void IrrigationController_Init() {
    g_sensors = new SensorManager(5);
    g_model = new SoilMoistureModel(0.85f, 1.0f, 70.0f, 30.0f);
    g_pid = new AdaptivePID(2.0f, 0.5f, 1.0f, 0.0f, 100.0f, 0.01f);
    g_pid->setSetpoint(60.0f);
    g_logic = new IrrigationLogic(40.0f, 70.0f, 40.0f, 60.0f, 15.0f);
}

extern "C" void IrrigationController_Cyclic() {
    if (!g_sensors || !g_model || !g_pid || !g_logic) {
        return;
    }

    // 1. Опрос датчиков
    g_sensors->updateSensor(SensorIndex::SOIL_MOISTURE, g_AI_SoilMoisture);
    g_sensors->updateSensor(SensorIndex::AIR_TEMP, g_AI_AirTemp);
    g_sensors->updateSensor(SensorIndex::AIR_HUMIDITY, g_AI_AirHumidity);
    g_sensors->updateSensor(SensorIndex::WATER_LEVEL, g_AI_WaterLevel);
    g_sensors->updateSensor(SensorIndex::PRESSURE, g_AI_Pressure);

    // 2. Получение отфильтрованных значений
    float soil_moisture = g_sensors->getFilteredValue(SensorIndex::SOIL_MOISTURE);
    float air_temp = g_sensors->getFilteredValue(SensorIndex::AIR_TEMP);
    float air_humidity = g_sensors->getFilteredValue(SensorIndex::AIR_HUMIDITY);
    float water_level = g_sensors->getFilteredValue(SensorIndex::WATER_LEVEL);
    float pressure = g_sensors->getFilteredValue(SensorIndex::PRESSURE);

    // 3. Диагностика датчиков
    bool sensor_fault = false;
    if (!g_sensors->isSensorValid(SensorIndex::SOIL_MOISTURE)) sensor_fault = true;
    if (!g_sensors->isSensorValid(SensorIndex::AIR_TEMP)) sensor_fault = true;
    if (!g_sensors->isSensorValid(SensorIndex::AIR_HUMIDITY)) sensor_fault = true;
    if (!g_sensors->isSensorValid(SensorIndex::WATER_LEVEL)) sensor_fault = true;
    g_Alarm_SensorFault = sensor_fault;

    // 4. Прогнозирование (каждые 10 циклов)
    int hours_to_threshold = 24;
    if (cycle_counter % 10 == 0) {
        hours_to_threshold = g_model->getTimeToThreshold(soil_moisture, air_temp, air_humidity, 40.0f);
    }
    g_Debug_TimeToIrrigation = static_cast<float>(hours_to_threshold);

    // 5. Расчёт ПИД-регулятора
    float pid_output = g_pid->calculate(soil_moisture, 1.0f);
    g_Debug_PID_Output = pid_output;
    g_Debug_CurrentMoisture = soil_moisture;
    g_Debug_TargetMoisture = g_pid->getSetpoint();

    // 6. Адаптация коэффициентов (каждые 5 циклов)
    if (cycle_counter % 5 == 0) {
        float error = g_pid->getSetpoint() - soil_moisture;
        float error_derivative = (cycle_counter > 0) ? (error - g_Debug_CurrentMoisture) : 0.0f;
        g_pid->adapt(error, error_derivative);
    }

    // 7. Логика комбинированного полива
    g_logic->update(soil_moisture, air_humidity, water_level);

    // 8. Управление исполнительными механизмами
    g_DO_DripValve = g_logic->isDripActive();
    g_DO_SprinklerValve = g_logic->isSprinklerActive();
    g_Alarm_LowWater = g_logic->isEmergencyStop();
    g_Debug_EmergencyStop = g_logic->isEmergencyStop();

    // 9. Контроль давления (дополнительная диагностика)
    if (pressure < 1.0f && (g_logic->isDripActive() || g_logic->isSprinklerActive())) {
        // Низкое давление при работающих клапанах — возможная утечка
        // Здесь может быть дополнительная логика или аварийный сигнал
    }

    cycle_counter++;
    if (cycle_counter >= 1000) cycle_counter = 0;
}

extern "C" void IrrigationController_Finish() {
    delete g_sensors;
    delete g_model;
    delete g_pid;
    delete g_logic;

    g_sensors = nullptr;
    g_model = nullptr;
    g_pid = nullptr;
    g_logic = nullptr;
}