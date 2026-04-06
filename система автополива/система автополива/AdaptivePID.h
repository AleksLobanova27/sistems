// ============================================================================
// AdaptivePID.h
// Адаптивный ПИД-регулятор с автоподстройкой коэффициентов
// ============================================================================

#pragma once
#include <cmath>
#include <algorithm>

class AdaptivePID {
private:
    float Kp;                  // Пропорциональный коэффициент
    float Ki;                  // Интегральный коэффициент
    float Kd;                  // Дифференциальный коэффициент

    float setpoint;            // Заданное значение (уставка), %
    float integral;            // Накопленная интегральная ошибка
    float prev_error;          // Ошибка на предыдущем шаге

    float output_min;          // Минимальное выходное значение
    float output_max;          // Максимальное выходное значение

    float adaptation_rate;     // Скорость адаптации (0.001 - 0.1)

    // Вспомогательный метод ограничения значения
    float clamp(float value, float min_val, float max_val) {
        return std::max(min_val, std::min(max_val, value));
    }

public:
    // Конструктор с параметрами по умолчанию
    AdaptivePID(float kp = 2.0f, float ki = 0.5f, float kd = 1.0f,
        float min_out = 0.0f, float max_out = 100.0f,
        float adapt_rate = 0.01f)
        : Kp(kp), Ki(ki), Kd(kd),
        output_min(min_out), output_max(max_out),
        adaptation_rate(adapt_rate),
        integral(0.0f), prev_error(0.0f) {
        setpoint = 60.0f;   // Целевая влажность по умолчанию (60%)
    }

    // Установка заданного значения (уставки)
    void setSetpoint(float sp) {
        setpoint = clamp(sp, 30.0f, 80.0f);   // Ограничение допустимых значений
    }

    // Получение текущей уставки
    float getSetpoint() const {
        return setpoint;
    }

    // Основной метод расчёта управляющего воздействия
    // Параметры: process_value - текущее значение (влажность, %), dt_sec - время с предыдущего вызова (сек)
    // Возвращает: управляющий сигнал (0-100%)
    float calculate(float process_value, float dt_sec) {
        if (dt_sec <= 0.0f) return 0.0f;

        // Расчёт ошибки регулирования
        float error = setpoint - process_value;

        // Пропорциональная составляющая
        float p_term = Kp * error;

        // Интегральная составляющая с защитой от насыщения (anti-windup)
        integral += error * dt_sec;
        if (Ki > 0.001f) {
            integral = clamp(integral, -output_max / Ki, output_max / Ki);
        }
        float i_term = Ki * integral;

        // Дифференциальная составляющая
        float derivative = (error - prev_error) / dt_sec;
        float d_term = Kd * derivative;

        // Суммарный выход
        float output = p_term + i_term + d_term;
        output = clamp(output, output_min, output_max);

        // Сохранение ошибки для следующего шага
        prev_error = error;

        return output;
    }

    // Адаптация коэффициентов на основе динамики ошибки
    void adapt(float error, float error_derivative) {
        // Условие: ошибка велика и быстро растёт -> увеличиваем Kp
        if (std::abs(error) > 10.0f && error_derivative > 0.0f) {
            Kp *= (1.0f + adaptation_rate);
            Kp = clamp(Kp, 0.1f, 10.0f);
        }
        // Условие: ошибка мала и стабильна -> плавно уменьшаем Ki
        else if (std::abs(error) < 5.0f && std::abs(error_derivative) < 0.1f) {
            Ki *= (1.0f - adaptation_rate * 0.5f);
            Ki = clamp(Ki, 0.01f, 2.0f);
        }
        // Условие: высокая скорость изменения ошибки -> увеличиваем Kd
        if (std::abs(error_derivative) > 2.0f) {
            Kd *= (1.0f + adaptation_rate * 0.5f);
            Kd = clamp(Kd, 0.1f, 5.0f);
        }
    }

    // Сброс интегральной составляющей (при смене уставки)
    void reset() {
        integral = 0.0f;
        prev_error = 0.0f;
    }

    // Геттеры для диагностики
    float getKp() const { return Kp; }
    float getKi() const { return Ki; }
    float getKd() const { return Kd; }
};