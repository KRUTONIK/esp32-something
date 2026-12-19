#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>

// Третий стенд: MG90S + B10K + джойстик + 3 светодиода + OLED.
// ESP32-S3, Arduino Core 2.x (PlatformIO espressif32 6.x).

constexpr uint8_t SERVO_PIN = 4;
constexpr uint8_t POT_PIN = 1;
constexpr uint8_t JOY_X_PIN = 2;
constexpr uint8_t JOY_Y_PIN = 3;
constexpr uint8_t JOY_SW_PIN = 5;

constexpr uint8_t LED_POT_PIN = 6;   // Зелёный: потенциометр
constexpr uint8_t LED_JOY_PIN = 7;   // Синий: джойстик
constexpr uint8_t LED_MOVE_PIN = 15; // Жёлтый: двигатель движется

constexpr uint8_t OLED_SDA_PIN = 8;
constexpr uint8_t OLED_SCL_PIN = 9;
constexpr uint8_t OLED_ADDRESS = 0x3C;

constexpr uint8_t PWM_CHANNEL = 0;
constexpr uint32_t PWM_FREQUENCY = 50;
constexpr uint8_t PWM_RESOLUTION = 14;
constexpr int MIN_PULSE_US = 1000;
constexpr int MAX_PULSE_US = 2000;
constexpr int MIN_ANGLE = 60;
constexpr int MAX_ANGLE = 120;

constexpr uint32_t CONTROL_PERIOD_MS = 20;
constexpr uint32_t DISPLAY_PERIOD_MS = 100;
constexpr uint32_t LOG_PERIOD_MS = 500;
constexpr uint32_t DEBOUNCE_MS = 40;
constexpr int JOYSTICK_DEADZONE = 350;

U8G2_SSD1306_128X64_NONAME_F_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE);

enum class ControlMode { Potentiometer, Joystick };
ControlMode mode = ControlMode::Potentiometer;

int current_angle = 90;
int target_angle = 90;
int pot_value = 2048;
int joy_x = 2048;
int joy_y = 2048;
int joy_center_x = 2048;
bool oled_found = false;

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
            mode = (mode == ControlMode::Potentiometer)
                ? ControlMode::Joystick : ControlMode::Potentiometer;
            target_angle = current_angle;
        }
    }

    last_button_reading = reading;
}

void update_control()
{
    pot_value = read_average(POT_PIN);
    joy_x = read_average(JOY_X_PIN);
    joy_y = read_average(JOY_Y_PIN);

    if (mode == ControlMode::Potentiometer)
    {
        target_angle = map(pot_value, 0, 4095, MIN_ANGLE, MAX_ANGLE);
    }
    else
    {
        const int offset = joy_x - joy_center_x;
        if (abs(offset) > JOYSTICK_DEADZONE)
        {
            // Чем сильнее отклонён джойстик, тем быстрее меняется угол.
            const int step = (abs(offset) > 1250) ? 2 : 1;
            target_angle += (offset > 0) ? step : -step;
        }
    }

    target_angle = constrain(target_angle, MIN_ANGLE, MAX_ANGLE);
    const int difference = target_angle - current_angle;
    if (abs(difference) >= 2)
        current_angle += (difference > 0) ? 1 : -1;
    else if (difference != 0 && mode == ControlMode::Joystick)
        current_angle = target_angle;

    set_servo_angle(current_angle);

    digitalWrite(LED_POT_PIN, mode == ControlMode::Potentiometer ? HIGH : LOW);
    digitalWrite(LED_JOY_PIN, mode == ControlMode::Joystick ? HIGH : LOW);
    digitalWrite(LED_MOVE_PIN, current_angle != target_angle ? HIGH : LOW);
}

void update_display()
{
    if (!oled_found)
        return;

    oled.clearBuffer();
    oled.setFont(u8g2_font_6x10_tf);

    oled.drawStr(0, 10, "ROBOT ARM / TEST 03");
    oled.drawHLine(0, 13, 128);
    oled.setCursor(0, 25);
    oled.print("MODE: ");
    oled.print(mode == ControlMode::Potentiometer ? "POT" : "JOYSTICK");
    oled.setCursor(0, 37);
    oled.print("SERVO: ");
    oled.print(current_angle);
    oled.print("  GOAL: ");
    oled.print(target_angle);
    oled.setCursor(0, 49);
    oled.print("POT: ");
    oled.print(pot_value);
    oled.setCursor(0, 61);
    oled.print("X:");
    oled.print(joy_x);
    oled.print(" Y:");
    oled.print(joy_y);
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

    pinMode(LED_POT_PIN, OUTPUT);
    pinMode(LED_JOY_PIN, OUTPUT);
    pinMode(LED_MOVE_PIN, OUTPUT);
    digitalWrite(LED_POT_PIN, HIGH);
    digitalWrite(LED_JOY_PIN, LOW);
    digitalWrite(LED_MOVE_PIN, LOW);

    ledcSetup(PWM_CHANNEL, PWM_FREQUENCY, PWM_RESOLUTION);
    ledcAttachPin(SERVO_PIN, PWM_CHANNEL);
    set_servo_angle(current_angle);

    Wire.begin(OLED_SDA_PIN, OLED_SCL_PIN);
    Wire.beginTransmission(OLED_ADDRESS);
    oled_found = (Wire.endTransmission() == 0);
    if (oled_found)
    {
        oled.setI2CAddress(OLED_ADDRESS << 1);
        oled.begin();
    }

    pot_value = read_average(POT_PIN);
    joy_center_x = read_average(JOY_X_PIN);
    joy_x = joy_center_x;
    joy_y = read_average(JOY_Y_PIN);

    Serial.println("Стенд 03: POT / JOYSTICK, OLED, LEDs");
    Serial.printf("OLED 0x%02X: %s\n", OLED_ADDRESS, oled_found ? "OK" : "NOT FOUND");
    Serial.printf("Joystick X center: %d\n", joy_center_x);
    Serial.println("Нажатие на джойстик переключает режим.");
}

void loop()
{
    static uint32_t last_control = 0;
    static uint32_t last_display = 0;
    static uint32_t last_log = 0;
    const uint32_t now = millis();

    update_button(now);

    if (now - last_control >= CONTROL_PERIOD_MS)
    {
        last_control = now;
        update_control();
    }

    if (now - last_display >= DISPLAY_PERIOD_MS)
    {
        last_display = now;
        update_display();
    }

    if (now - last_log >= LOG_PERIOD_MS)
    {
        last_log = now;
        Serial.printf("Mode:%s  Servo:%d  Target:%d  POT:%d  X:%d  Y:%d\n",
            mode == ControlMode::Potentiometer ? "POT" : "JOY",
            current_angle, target_angle, pot_value, joy_x, joy_y);
    }
}
