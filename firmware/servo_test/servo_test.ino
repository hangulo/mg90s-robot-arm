/*
  Servo test: try one servo at a time, before you build anything.

  With USB unplugged, connect ONE servo:
    brown -> GND rail     red -> 5V rail     orange -> 1
  Plug in USB. One small servo with nothing attached can run from USB. Four can't.

  A good servo swings a quarter turn back and forth three times, then stops at its
  middle. If it keeps spinning, it's a continuous servo and can't be used in the arm.
  Unplug USB, connect the next servo, and repeat. Leave every shaft at its middle.

  Board: Freenove ESP32-S3 WROOM, Arduino ESP32 core 3.x, no extra libraries.
*/

const int SERVO_PIN = 1;

// 500 microseconds is 0 degrees and 2500 is 180. The pulse repeats every 20,000.
void turnTo(int degrees) {
  const long us = map(degrees, 0, 180, 500, 2500);
  ledcWrite(SERVO_PIN, us * 16384 / 20000);
  Serial.printf("%d degrees\n", degrees);
}

void setup() {
  Serial.begin(115200);
  ledcAttach(SERVO_PIN, 50, 14);
  for (int i = 0; i < 3; i++) {
    turnTo(45);
    delay(900);
    turnTo(135);
    delay(900);
  }
  turnTo(90);
  Serial.println("Centered. Unplug USB before you swap servos.");
}

void loop() {}
