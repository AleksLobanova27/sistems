// ============================================================================
// SoilMoistureModel.h
// Модель динамики влажности почвы и прогнозирование
// ============================================================================

#pragma once
#include <array>
#include <cmath>

// Класс модели влажности почвы
class SoilMoistureModel {
private:
    float kc;                  // Коэффициент культуры (зависит от типа растений)
    float dt;                  // Шаг дискретизации (часы)
    float field_capacity;      // Полевая влагоёмкость (%)
    float wilting_point;       // Влажность завядания (нижний порог)

    // Расчёт эталонной эвапотранспирации (ET0) по упрощённой формуле Харгривса
    // Параметры: temperature - температура воздуха (°C), humidity - влажность воздуха (%)
    // Возвращает: ET0 (мм/час)
    float calculateET0(float temperature, float humidity) const {
        // Базовый расчёт
        float et0 = 0.0023f * (temperature + 17.8f) * std::sqrt(std::abs(temperature - 20.0f));
        if (et0 < 0.0f) et0 = 0.0f;

        // Корректировка при высокой температуре (увеличение испарения)
        if (temperature > 35.0f) et0 *= 1.2f;

        // Корректировка при высокой влажности (уменьшение испарения)
        if (humidity > 80.0f) et0 *= 0.7f;

        // Ограничение максимального значения
        if (et0 > 1.5f) et0 = 1.5f;

        return et0;
    }

public:
    // Конструктор с параметрами по умолчанию
    explicit SoilMoistureModel(float culture_coefficient = 0.85f,
        float time_step = 1.0f,
        float fc = 70.0f,
        float wp = 30.0f)
        : kc(culture_coefficient), dt(time_step),
        field_capacity(fc), wilting_point(wp) {
    }

    // Прогнозирование влажности на заданный горизонт (часы)
    // Возвращает: массив прогнозных значений влажности (почасово, до 24 часов)
    std::array<float, 24> predictMoisture(float current_moisture,
        float temperature,
        float humidity,
        int horizon_hours) const {
        std::array<float, 24> prediction;
        prediction.fill(0.0f);

        float et0 = calculateET0(temperature, humidity);
        float et = kc * et0;                     // Фактическое испарение
        float moisture = current_moisture;

        // Пошаговый прогноз
        for (int i = 0; i < horizon_hours && i < 24; ++i) {
            moisture -= et * dt;                 // Уменьшение влажности за счёт испарения
            if (moisture < 0.0f) moisture = 0.0f;
            if (moisture > field_capacity) moisture = field_capacity;
            prediction[i] = moisture;
        }
        return prediction;
    }

    // Определение времени до достижения нижнего порога
    // Возвращает: количество часов до полива (0-24)
    int getTimeToThreshold(float current_moisture,
        float temperature,
        float humidity,
        float threshold) const {
        // Если текущая влажность уже ниже порога, полив требуется немедленно
        if (current_moisture <= threshold) return 0;

        float et0 = calculateET0(temperature, humidity);
        float et = kc * et0;

        // Если испарение отсутствует, полив не требуется
        if (et <= 0.001f) return 24;

        float delta = current_moisture - threshold;
        int hours = static_cast<int>(delta / (et * dt));

        // Ограничение результата
        if (hours < 0) return 0;
        if (hours > 24) return 24;
        return hours;
    }

    // Обновление коэффициента культуры (при смене типа растений)
    void updateCultureCoefficient(float new_kc) {
        if (new_kc >= 0.3f && new_kc <= 1.2f) {
            kc = new_kc;
        }
    }

    // Геттеры
    float getFieldCapacity() const { return field_capacity; }
    float getWiltingPoint() const { return wilting_point; }
    float getCultureCoefficient() const { return kc; }
};