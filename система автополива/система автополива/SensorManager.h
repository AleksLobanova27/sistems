// ============================================================================
// SensorManager.h
// Управление датчиками: опрос, фильтрация, контроль достоверности
// ============================================================================

#pragma once
#include <vector>
#include <deque>
#include <cmath>

// Перечисление индексов датчиков для удобства обращения
enum class SensorIndex : int {
    SOIL_MOISTURE = 0,   // Влажность почвы (%)
    AIR_TEMP = 1,        // Температура воздуха (°C)
    AIR_HUMIDITY = 2,    // Влажность воздуха (%)
    WATER_LEVEL = 3,     // Уровень воды в баке (%)
    PRESSURE = 4         // Давление в трубопроводе (бар)
};

// Класс управления датчиками
class SensorManager {
private:
    static constexpr int FILTER_WINDOW = 10;        // Размер окна фильтрации
    static constexpr float INVALID_THRESHOLD = 5;   // Кол-во ошибок для признания датчика неисправным

    // Структура для хранения данных одного датчика
    struct SensorData {
        float raw_value = 0.0f;           // Сырое значение (без обработки)
        float filtered_value = 0.0f;      // Отфильтрованное значение
        std::deque<float> history;        // Очередь истории для фильтрации
        bool is_valid = true;             // Признак достоверности данных
        unsigned int error_count = 0;     // Счётчик последовательных ошибок
    };

    std::vector<SensorData> sensors;      // Массив датчиков

    // Метод фильтрации скользящим средним (Low-pass filter)
    float lowPassFilter(float new_value, std::deque<float>& history) {
        history.push_back(new_value);                     // Добавляем новое значение
        if (history.size() > FILTER_WINDOW) {
            history.pop_front();                          // Удаляем самое старое
        }

        float sum = 0.0f;
        for (float val : history) {
            sum += val;                                   // Суммируем значения
        }
        return sum / history.size();                      // Возвращаем среднее арифметическое
    }

public:
    // Конструктор: инициализация массива датчиков
    explicit SensorManager(int num_sensors) : sensors(num_sensors) {}

    // Обновление значения датчика (вызывается циклически)
    void updateSensor(SensorIndex index, float raw_value) {
        int idx = static_cast<int>(index);
        if (idx >= static_cast<int>(sensors.size())) return;

        // Сохраняем сырое значение и вычисляем фильтрованное
        sensors[idx].raw_value = raw_value;
        sensors[idx].filtered_value = lowPassFilter(raw_value, sensors[idx].history);

        // Проверка достоверности значения (выход за допустимые пределы)
        bool out_of_range = false;
        switch (index) {
        case SensorIndex::SOIL_MOISTURE:
            out_of_range = (raw_value < 0.0f || raw_value > 100.0f);
            break;
        case SensorIndex::AIR_TEMP:
            out_of_range = (raw_value < -40.0f || raw_value > 80.0f);
            break;
        case SensorIndex::AIR_HUMIDITY:
            out_of_range = (raw_value < 0.0f || raw_value > 100.0f);
            break;
        case SensorIndex::WATER_LEVEL:
            out_of_range = (raw_value < 0.0f || raw_value > 100.0f);
            break;
        case SensorIndex::PRESSURE:
            out_of_range = (raw_value < 0.0f || raw_value > 10.0f);
            break;
        }

        if (out_of_range) {
            sensors[idx].error_count++;
            if (sensors[idx].error_count >= INVALID_THRESHOLD) {
                sensors[idx].is_valid = false;           // Датчик признан неисправным
            }
        }
        else {
            sensors[idx].error_count = 0;
            sensors[idx].is_valid = true;
        }
    }

    // Получение отфильтрованного значения датчика
    float getFilteredValue(SensorIndex index) const {
        int idx = static_cast<int>(index);
        if (idx >= static_cast<int>(sensors.size())) return 0.0f;
        return sensors[idx].filtered_value;
    }

    // Получение сырого значения датчика (для диагностики)
    float getRawValue(SensorIndex index) const {
        int idx = static_cast<int>(index);
        if (idx >= static_cast<int>(sensors.size())) return 0.0f;
        return sensors[idx].raw_value;
    }

    // Проверка достоверности датчика
    bool isSensorValid(SensorIndex index) const {
        int idx = static_cast<int>(index);
        if (idx >= static_cast<int>(sensors.size())) return false;
        return sensors[idx].is_valid;
    }

    // Сброс состояния датчика после устранения неисправности
    void resetSensor(SensorIndex index) {
        int idx = static_cast<int>(index);
        if (idx >= static_cast<int>(sensors.size())) return;
        sensors[idx].error_count = 0;
        sensors[idx].is_valid = true;
        sensors[idx].history.clear();
    }
};