#include <Arduino.h>

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("community-poolcontrol-bridge starting...");
}

void loop() {
  static unsigned long last = 0;
  const unsigned long now = millis();

  if (now - last >= 5000) {
    last = now;
    Serial.println("bridge alive");
  }
}
