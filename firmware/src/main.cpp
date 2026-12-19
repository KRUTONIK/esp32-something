#include <Arduino.h>

// Итерация 2: управление одним MG90S потенциометром B10K.
// ESP32-S3, PlatformIO espressif32 6.x / Arduino Core 2.x.

constexpr uint8_t SERVO_PIN = 4;
constexpr uint8_t POT_PIN = 1;

constexpr uint8_t PWM_CHANNEL = 0;
constexpr uint32_t PWM_FREQUENCY = 50;
constexpr uint8_t PWM_RESOLUTION = 14;

constexpr int MIN_PULSE_US = 1000;
constexpr int MAX_PULSE_US = 2000;
constexpr int MIN_ANGLE = 60;
constexpr int MAX_ANGLE = 120;

constexpr uint32_t UPDATE_INTERVAL_MS = 20;
constexpr uint32_t PRINT_INTERVAL_MS = 250;

int current_angle = 90;
float filtered_adc = 2048.0f;

void set_servo_angle(int angle)
{
    angle = constrain(angle, MIN_ANGLE, MAX_ANGLE);

    const int pulse_us = map(angle, 0, 180, MIN_PULSE_US, MAX_PULSE_US);
    const uint32_t period_us = 1000000UL / PWM_FREQUENCY;
    const uint32_t max_duty = (1UL << PWM_RESOLUTION) - 1UL;
    const uint32_t duty = static_cast<uint32_t>(
        (static_cast<uint64_t>(pulse_us) * max_duty) / period_us
    );

    ledcWrite(PWM_CHANNEL, duty);
}

int read_potentiometer()
{
    // Усреднение уменьшает случайный шум аналогового входа.
    uint32_t sum = 0;
    for (int i = 0; i < 8; ++i)
        sum += analogRead(POT_PIN);

    return sum / 8;
}

void setup()
{
    Serial.begin(115200);

    analogReadResolution(12);
    pinMode(POT_PIN, INPUT);

    ledcSetup(PWM_CHANNEL, PWM_FREQUENCY, PWM_RESOLUTION);
    ledcAttachPin(SERVO_PIN, PWM_CHANNEL);

    filtered_adc = static_cast<float>(read_potentiometer());
    // Без резкого стартового рывка: сначала задаём середину.
    set_servo_angle(current_angle);

    Serial.println("MG90S + B10K: ручное управление");
    Serial.println("GPIO1: средний контакт B10K, крайние: 3V3 и GND");
}

void loop()
{
    static uint32_t last_update = 0;
    static uint32_t last_print = 0;
    const uint32_t now = millis();

    if (now - last_update >= UPDATE_INTERVAL_MS)
    {
        last_update = now;

        const int raw_adc = read_potentiometer();
        filtered_adc = filtered_adc * 0.8f + raw_adc * 0.2f;

        const int desired_angle = map(
            constrain(static_cast<int>(filtered_adc + 0.5f), 0, 4095),
            0, 4095, MIN_ANGLE, MAX_ANGLE
        );

        // Не реагируем на разницу в 1 градус: меньше дрожания.
        if (abs(desired_angle - current_angle) >= 2)
        {
            // Ограничиваем скорость: не более 1 градуса за 20 мс.
            current_angle += (desired_angle > current_angle) ? 1 : -1;
            set_servo_angle(current_angle);
        }

        if (now - last_print >= PRINT_INTERVAL_MS)
        {
            last_print = now;
            Serial.printf("ADC: %4d | Цель: %3d° | Серво: %3d°\n",
                          raw_adc, desired_angle, current_angle);
        }
    }
}
