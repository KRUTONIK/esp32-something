
#include <Arduino.h>
#include <FS.h>
#include <USB.h>
#include <USBHIDGamepad.h>

USBHIDGamepad gamepad;

constexpr int BUTTON_COUNT = 7;

constexpr int BUTTON_PINS[BUTTON_COUNT] = {
    4,  // Зелёный
    5,  // Красный
    6,  // Жёлтый
    7,  // Синий
    15, // Оранжевый
    16, // Strum Up
    17  // Strum Down
};

void setup()
{
    for (int i = 0; i < BUTTON_COUNT; ++i)
        pinMode(BUTTON_PINS[i], INPUT_PULLUP);

    gamepad.begin();
    USB.begin();
}

void loop()
{
    for (int i = 0; i < BUTTON_COUNT; ++i)
    {
        if (digitalRead(BUTTON_PINS[i]) == LOW)
            gamepad.pressButton(i);
        else
            gamepad.releaseButton(i);
    }

    delay(5);
}
