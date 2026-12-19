#include <Arduino.h>

// Первый стенд манипулятора: один MG90S без механической нагрузки.
// Для ESP32-S3 с Arduino Core 2.x (PlatformIO espressif32 6.x).

constexpr uint8_t SERVO_PIN = 4;
constexpr uint8_t PWM_CHANNEL = 0;
constexpr uint32_t PWM_FREQUENCY = 50;
constexpr uint8_t PWM_RESOLUTION = 14;

constexpr int MIN_PULSE_US = 1000;
constexpr int MAX_PULSE_US = 2000;
constexpr int MIN_ANGLE = 60;
constexpr int MAX_ANGLE = 120;
constexpr int STEP_DELAY_MS = 30;

int current_angle = 90;
int direction = 1;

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

void setup()
{
    Serial.begin(115200);

    ledcSetup(PWM_CHANNEL, PWM_FREQUENCY, PWM_RESOLUTION);
    ledcAttachPin(SERVO_PIN, PWM_CHANNEL);

    set_servo_angle(current_angle);
    delay(1500);

    Serial.println("Стенд MG90S запущен.");
}

void loop()
{
    current_angle += direction;

    if (current_angle >= MAX_ANGLE || current_angle <= MIN_ANGLE)
        direction = -direction;

    set_servo_angle(current_angle);
    delay(STEP_DELAY_MS);
}
