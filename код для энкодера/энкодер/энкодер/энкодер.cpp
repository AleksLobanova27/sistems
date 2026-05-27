// encoder_driver.c
#include "encoder_driver.h"
#include "stm32f4xx_hal.h"
#include "FreeRTOS.h"
#include "semphr.h"

static TIM_HandleTypeDef htim2;
static SemaphoreHandle_t xEncoderMutex;
static volatile int32_t g_encoder_raw_count = 0;

void encoder_init(void) {
    // Настройка таймера TIM2 в режим Encoder Mode
    __HAL_RCC_TIM2_CLK_ENABLE();
    htim2.Instance = TIM2;
    htim2.Init.Prescaler = 0;
    htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim2.Init.Period = 0xFFFFFFFF; // 32-битный счётчик (максимальное значение)
    HAL_TIM_Encoder_Init(&htim2, &tim_encoder_config);

    // Создание мьютекса для защиты счётчика
    xEncoderMutex = xSemaphoreCreateMutex();

    HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
}

int32_t encoder_get_raw(void) {
    int32_t val;
    if (xSemaphoreTake(xEncoderMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        val = g_encoder_raw_count;
        xSemaphoreGive(xEncoderMutex);
    }
    else {
        val = -1; // ошибка захвата мьютекса
    }
    return val;
}

// Прерывание по переполнению таймера (обновление направления)
void TIM2_IRQHandler(void) {
    if (TIM2->SR & TIM_SR_UIF) {
        TIM2->SR = ~TIM_SR_UIF;
        if (TIM2->CR1 & TIM_CR1_DIR) {
            g_encoder_raw_count += 0xFFFFFFFF;
        }
        else {
            g_encoder_raw_count -= 0xFFFFFFFF;
        }
    }
    portYIELD_FROM_ISR(pdFALSE);
}