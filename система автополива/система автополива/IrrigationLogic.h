// ============================================================================
// IrrigationLogic.h
// Логика комбинированного управления капельным поливом и дождеванием
// ============================================================================

#pragma once
#include <cstdint>

// Структура для управления одной зоной полива (капельной или дождевальной)
struct ZoneControl {
    bool active = false;               // Текущее состояние (включена/выключена)
    float setpoint_low = 40.0f;        // Нижний порог включения (%)
    float setpoint_high = 70.0f;       // Верхний порог отключения (%)

    uint32_t on_delay_counter = 0;     // Счётчик задержки включения
    uint32_t off_delay_counter = 0;    // Счётчик задержки отключения
    bool pending_on = false;           // Ожидание включения
    bool pending_off = false;          // Ожидание отключения

    // Конструктор с параметрами порогов
    ZoneControl() = default;
    ZoneControl(float low, float high) : setpoint_low(low), setpoint_high(high) {}
};

// Класс управления логикой полива
class IrrigationLogic {
private:
    static constexpr uint32_t DELAY_CYCLES = 30;   // Задержка 30 циклов (30 секунд при 1 Гц)
    static constexpr float HYSTERESIS = 5.0f;      // Гистерезис 5% для предотвращения "дребезга"

    ZoneControl drip_zone;        // Зона капельного полива
    ZoneControl sprinkler_zone;   // Зона дождевания

    float water_level = 100.0f;           // Текущий уровень воды в баке (%)
    float min_water_level = 15.0f;        // Минимально допустимый уровень воды (%)
    bool emergency_stop = false;          // Флаг аварийной остановки

    // Внутренний метод обновления состояния зоны полива с задержками
    // Параметры: zone - ссылка на структуру управления зоной,
    //            current_value - текущее значение контролируемого параметра,
    //            condition_on - условие, при котором зона должна быть включена
    // Возвращает: текущее состояние зоны (включена/выключена)
    bool updateZone(ZoneControl& zone, float current_value, bool condition_on) {
        bool should_be_on = condition_on;

        // Логика включения с задержкой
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

        // Логика отключения с задержкой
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
    // Конструктор с параметрами пороговых значений
    IrrigationLogic(float drip_low = 40.0f, float drip_high = 70.0f,
        float sprinkler_low = 40.0f, float sprinkler_high = 60.0f,
        float min_water = 15.0f)
        : drip_zone(drip_low, drip_high),
        sprinkler_zone(sprinkler_low, sprinkler_high),
        min_water_level(min_water) {
    }

    // Основной метод управления поливом (вызывается циклически)
    void update(float soil_moisture, float air_humidity, float current_water_level) {
        water_level = current_water_level;
        emergency_stop = (water_level < min_water_level);

        // При аварии принудительно отключаем оба контура
        if (emergency_stop) {
            drip_zone.active = false;
            sprinkler_zone.active = false;
            return;
        }

        // Условия включения капельного полива с гистерезисом
        bool drip_condition_raw = (soil_moisture < drip_zone.setpoint_low);
        bool drip_condition = drip_condition_raw ||
            (drip_zone.active && soil_moisture < drip_zone.setpoint_high + HYSTERESIS);

        // Условия включения дождевания с гистерезисом
        bool sprinkler_condition_raw = (air_humidity < sprinkler_zone.setpoint_low);
        bool sprinkler_condition = sprinkler_condition_raw ||
            (sprinkler_zone.active && air_humidity < sprinkler_zone.setpoint_high + HYSTERESIS);

        // Приоритет капельного полива: если капельный активен, дождевание не включается
        bool final_sprinkler_condition = sprinkler_condition && !drip_zone.active;

        // Обновление состояния зон с учётом задержек
        updateZone(drip_zone, soil_moisture, drip_condition);
        updateZone(sprinkler_zone, air_humidity, final_sprinkler_condition);
    }

    // Геттеры текущего состояния
    bool isDripActive() const { return drip_zone.active; }
    bool isSprinklerActive() const { return sprinkler_zone.active; }
    bool isEmergencyStop() const { return emergency_stop; }

    // Динамическая настройка порогов (для адаптации под тип растений)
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

    // Геттеры текущих порогов (для отображения на HMI)
    float getDripLow() const { return drip_zone.setpoint_low; }
    float getDripHigh() const { return drip_zone.setpoint_high; }
    float getSprinklerLow() const { return sprinkler_zone.setpoint_low; }
    float getSprinklerHigh() const { return sprinkler_zone.setpoint_high; }
};