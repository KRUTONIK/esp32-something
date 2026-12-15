#include <Arduino.h>
#include <FS.h>
#include <USB.h>
#include <USBHIDGamepad.h>

USBHIDGamepad gamepad;

void setup()
{
    gamepad.begin();
    USB.begin();
}

void loop()
{
    gamepad.pressButton(0);
    delay(1000);

    gamepad.releaseButton(0);
    delay(1000);
}
