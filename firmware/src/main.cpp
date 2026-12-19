#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>

// Логика:
// - джойстик X задаёт направление и скорость движения
// - потенциометр задаёт скорость движения сервопривода
// - OLED показывает угол, цель и скорость
// - зелёный LED: питание / готовность
// - синий LED: нажата кнопка джойстика
// - жёлтый LED: сервопривод движется

constexpr uint8_t SERVO_PIN = 4;
constexpr uint8_t POT_PIN = 1;
constexpr uint8_t JOY_X_PIN = 2;
constexpr uint8_t JOY_Y_PIN = 3;
constexpr uint8_t JOY_SW_PIN = 5;

constexpr uint8_t LED_READY_PIN = 16;   // зелёный
constexpr uint8_t LED_JOY_PIN = 7;     // синий
constexpr uint8_t LED_MOVE_PIN = 15;   // жёлтый

constexpr uint8_t OLED_SDA_PIN = 8;
constexpr uint8_t OLED_SCL_PIN = 9;
constexpr uint8_t OLED_ADDRESS = 0x3C;

constexpr uint8_t PWM_CHANNEL = 0;
constexpr uint32_t PWM_FREQUENCY = 50;
constexpr uint8_t PWM_RESOLUTION = 14;

constexpr int MIN_PULSE_US = 1000;
constexpr int MAX_PULSE_US = 2000;

constexpr int MIN_ANGLE = 0;
constexpr int MAX_ANGLE = 180;

// Скорость, задаваемая потенциометром
constexpr float MIN_SPEED_DPS = 10.0f;   // градусов в секунду
constexpr float MAX_SPEED_DPS = 180.0f;

// Периоды обновления
constexpr uint32_t CONTROL_PERIOD_MS = 20;
constexpr uint32_t DISPLAY_PERIOD_MS = 100;
constexpr uint32_t LOG_PERIOD_MS = 500;
constexpr uint32_t DEBOUNCE_MS = 40;

// Мёртвая зона джойстика
constexpr int JOYSTICK_DEADZONE = 250;

U8G2_SSD1306_128X64_NONAME_F_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE);

bool oled_found = false;

float current_angle = 90.0f;
float target_angle = 90.0f;
float speed_dps = 60.0f;
float joystick_direction = 0.0f;
bool returning_to_center = false;
bool servo_moving = false;

int pot_value = 2048;
int joy_x = 2048;
int joy_y = 2048;

int joy_center_x = 2048;
int joy_center_y = 2048;

bool last_button_reading = HIGH;
bool stable_button_state = HIGH;
uint32_t button_changed_at = 0;

int read_average(uint8_t pin)
{
    uint32_t sum = 0;
    for (int i = 0; i < 8; ++i)
        sum += analogRead(pin);
    return static_cast<int>(sum / 8);
}

void set_servo_angle(float angle)
{
    angle = constrain(angle, static_cast<float>(MIN_ANGLE), static_cast<float>(MAX_ANGLE));

    const int pulse_us = map(static_cast<int>(angle + 0.5f), 0, 180, MIN_PULSE_US, MAX_PULSE_US);
    const uint32_t period_us = 1000000UL / PWM_FREQUENCY;
    const uint32_t max_duty = (1UL << PWM_RESOLUTION) - 1UL;
    const uint32_t duty = static_cast<uint32_t>(
        (static_cast<uint64_t>(pulse_us) * max_duty) / period_us
    );

    ledcWrite(PWM_CHANNEL, duty);
}

void update_button(uint32_t now)
{
    const bool reading = digitalRead(JOY_SW_PIN);

    if (reading != last_button_reading)
        button_changed_at = now;

    if (now - button_changed_at >= DEBOUNCE_MS && reading != stable_button_state)
    {
        stable_button_state = reading;

        if (stable_button_state == LOW)
        {
            // Нажатие кнопки джойстика: вернуть цель в центр
            returning_to_center = true;
            target_angle = 90.0f;
        }
    }

    last_button_reading = reading;
}

void update_inputs()
{
    pot_value = read_average(POT_PIN);
    joy_x = read_average(JOY_X_PIN);
    joy_y = read_average(JOY_Y_PIN);

    // Потенциометр -> скорость
    speed_dps = MIN_SPEED_DPS +
        (static_cast<float>(pot_value) / 4095.0f) * (MAX_SPEED_DPS - MIN_SPEED_DPS);

    const int offset = joy_x - joy_center_x;
    joystick_direction = 0.0f;
    if (offset > JOYSTICK_DEADZONE)
        joystick_direction = float(offset - JOYSTICK_DEADZONE) /
            max(1, 4095 - joy_center_x - JOYSTICK_DEADZONE);
    else if (offset < -JOYSTICK_DEADZONE)
        joystick_direction = float(offset + JOYSTICK_DEADZONE) /
            max(1, joy_center_x - JOYSTICK_DEADZONE);

    joystick_direction = constrain(joystick_direction, -1.0f, 1.0f);
}

void update_servo(float dt_seconds)
{
    dt_seconds = min(dt_seconds, 0.05f);
    const float previous_angle = current_angle;

    if (returning_to_center)
    {
        const float diff = 90.0f - current_angle;
        const float step = speed_dps * dt_seconds;
        if (fabs(diff) <= step)
        {
            current_angle = 90.0f;
            returning_to_center = false;
        }
        else
            current_angle += diff > 0 ? step : -step;
    }
    else if (stable_button_state == HIGH)
        current_angle += joystick_direction * speed_dps * dt_seconds;

    current_angle = constrain(current_angle, float(MIN_ANGLE), float(MAX_ANGLE));
    target_angle = returning_to_center ? 90.0f : current_angle;
    servo_moving = fabs(current_angle - previous_angle) > 0.0001f;
    set_servo_angle(current_angle);
}

void update_leds()
{
    digitalWrite(LED_READY_PIN, HIGH);
    digitalWrite(LED_JOY_PIN, stable_button_state == LOW ? HIGH : LOW);
    digitalWrite(LED_MOVE_PIN, servo_moving ? HIGH : LOW);
}

void update_display()
{
    if (!oled_found)
        return;

    oled.clearBuffer();
    oled.setFont(u8g2_font_6x10_tf);

    oled.drawStr(0, 10, "ROBOT ARM / TEST 04");
    oled.drawHLine(0, 13, 128);

    oled.setCursor(0, 25);
    oled.print("MODE: JOYSTICK");

    oled.setCursor(0, 37);
    oled.print("SERVO: ");
    oled.print(static_cast<int>(current_angle + 0.5f));
    oled.print("  GOAL: ");
    oled.print(static_cast<int>(target_angle + 0.5f));

    oled.setCursor(0, 49);
    oled.print("SPEED: ");
    oled.print(static_cast<int>(speed_dps + 0.5f));
    oled.print(" d/s");

    oled.setCursor(0, 61);
    oled.print("P:");
    oled.print(pot_value);
    oled.print(" X:");
    oled.print(joy_x);

    oled.sendBuffer();
}

void setup()
{
    Serial.begin(115200);

    analogReadResolution(12);

    pinMode(POT_PIN, INPUT);
    pinMode(JOY_X_PIN, INPUT);
    pinMode(JOY_Y_PIN, INPUT);
    pinMode(JOY_SW_PIN, INPUT_PULLUP);

    pinMode(LED_READY_PIN, OUTPUT);
    pinMode(LED_JOY_PIN, OUTPUT);
    pinMode(LED_MOVE_PIN, OUTPUT);

    Serial.println("BOOT: GPIO test");
    // По очереди проверяем все три LED до PWM и I2C.
    digitalWrite(LED_READY_PIN, HIGH);
    delay(300);
    digitalWrite(LED_READY_PIN, LOW);
    digitalWrite(LED_JOY_PIN, HIGH);
    delay(300);
    digitalWrite(LED_JOY_PIN, LOW);
    digitalWrite(LED_MOVE_PIN, HIGH);
    delay(300);
    digitalWrite(LED_MOVE_PIN, LOW);
    digitalWrite(LED_READY_PIN, HIGH);

    Serial.println("BOOT: PWM");

    ledcSetup(PWM_CHANNEL, PWM_FREQUENCY, PWM_RESOLUTION);
    ledcAttachPin(SERVO_PIN, PWM_CHANNEL);
    set_servo_angle(current_angle);

    Serial.println("BOOT: I2C");
    Wire.begin(OLED_SDA_PIN, OLED_SCL_PIN);
    Wire.beginTransmission(OLED_ADDRESS);
    oled_found = (Wire.endTransmission() == 0);

    if (oled_found)
    {
        oled.setI2CAddress(OLED_ADDRESS << 1);
        Serial.println("BOOT: OLED begin");
        oled.begin();
        Serial.println("BOOT: OLED ready");
    }

    Serial.println("BOOT: ADC calibration");
    pot_value = read_average(POT_PIN);
    joy_center_x = read_average(JOY_X_PIN);
    joy_center_y = read_average(JOY_Y_PIN);
    joy_x = joy_center_x;
    joy_y = joy_center_y;

    last_button_reading = digitalRead(JOY_SW_PIN);
    stable_button_state = last_button_reading;
    button_changed_at = millis();

    update_inputs();
    set_servo_angle(current_angle);
    update_display();

    Serial.println("TEST 04 FIX: joystick -> direction, potentiometer -> speed");
    Serial.printf("OLED 0x%02X: %s\n", OLED_ADDRESS, oled_found ? "OK" : "NOT FOUND");
    Serial.printf("Joystick center X: %d, Y: %d\n", joy_center_x, joy_center_y);
    Serial.println("Joystick button -> center position (90 deg)");
}

void loop()
{
    static uint32_t last_control = millis();
    static uint32_t last_display = millis();
    static uint32_t last_log = millis();

    const uint32_t now = millis();

    update_button(now);

    if (now - last_control >= CONTROL_PERIOD_MS)
    {
        const float dt_seconds = (now - last_control) / 1000.0f;
        last_control = now;

        update_inputs();
        update_servo(dt_seconds);
        update_leds();
    }

    if (now - last_display >= DISPLAY_PERIOD_MS)
    {
        last_display = now;
        update_display();
    }

    if (now - last_log >= LOG_PERIOD_MS)
    {
        last_log = now;
        Serial.printf(
            "Servo:%3d  Goal:%3d  Speed:%3d d/s  POT:%4d  X:%4d  Y:%4d\n",
            static_cast<int>(current_angle + 0.5f),
            static_cast<int>(target_angle + 0.5f),
            static_cast<int>(speed_dps + 0.5f),
            pot_value,
            joy_x,
            joy_y
        );
    }
}