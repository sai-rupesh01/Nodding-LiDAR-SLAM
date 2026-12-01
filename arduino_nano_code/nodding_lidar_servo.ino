// triangular waveform arduino nano

#include <Servo.h>

Servo myServo;

// --- Pins ---
const int servoPin = 9;
const int feedbackPin = A0;

// --- Calibration Values ---
const int minAnalog = 43;
const int maxAnalog = 586;

// --- Triangle Wave Settings (now runtime-configurable via serial) ---
float midPoint = 85.0;
float amplitude = 55.0;   // Swings from (midPoint-amplitude) to (midPoint+amplitude)
float frequency = 0.1;    // Oscillations per second

// --- Filter Settings ---
float filteredFeedback = 85.0;
const float alpha = 0.15;

// --- Serial config parsing buffer ---
String serialBuffer = "";

void setup() {
  Serial.begin(115200);
  myServo.attach(servoPin);

  // Initialize filter
  int startRaw = analogRead(feedbackPin);
  filteredFeedback = map(startRaw, minAnalog, maxAnalog, 0, 180);
}

void loop() {
  // 0. Check for incoming config string from ROS2 (arduino_bridge.py)
  //    Expected format: "S,frequency,amplitude,midpoint\n"
  readConfigFromSerial();

  // 1. Calculate Triangle Wave Position
  // Using micros() for higher resolution timing
  unsigned long nowMicros = micros();
  float time = nowMicros / 1000000.0;

  float period = 1.0 / frequency;
  // phase goes from 0.0 to 1.0 within every cycle
  float phase = fmod(time, period) / period;

  float targetAngle;
  if (phase < 0.5) {
    // First half of cycle: Moving from Min to Max
    // Map 0.0 -> 0.5 to (midPoint-amplitude) -> (midPoint+amplitude)
    targetAngle = (midPoint - amplitude) + (phase * 4.0 * amplitude);
  } else {
    // Second half of cycle: Moving from Max to Min
    // Map 0.5 -> 1.0 to (midPoint+amplitude) -> (midPoint-amplitude)
    targetAngle = (midPoint + amplitude) - ((phase - 0.5) * 4.0 * amplitude);
  }

  // 2. Command the servo
  myServo.write(targetAngle);

  // 3. Read and Filter the Feedback
  int rawValue = analogRead(feedbackPin);
  float currentActual = map(rawValue, minAnalog, maxAnalog, 0, 180);
  filteredFeedback = (currentActual * alpha) + (filteredFeedback * (1.0 - alpha));

  // 4. Output in the CSV format expected by arduino_bridge.py:
  //    "<micros>,<angle_deg>"
  //    We report the FILTERED FEEDBACK angle (actual measured position),
  //    not the commanded target, since that's the true sensor pose used
  //    for 3D reconstruction.
  Serial.print(nowMicros);
  Serial.print(",");
  Serial.println(filteredFeedback, 2);

  delay(20);
}

// Reads bytes from serial as they arrive, accumulates a line, and applies
// any "S,frequency,amplitude,midpoint" configuration line it receives.
// Non-blocking: only acts once a full line (terminated by '\n') is available.
void readConfigFromSerial() {
  while (Serial.available() > 0) {
    char c = Serial.read();

    if (c == '\n') {
      serialBuffer.trim();
      if (serialBuffer.length() > 0 && serialBuffer.charAt(0) == 'S') {
        applyConfig(serialBuffer);
      }
      serialBuffer = "";
    } else if (c != '\r') {
      serialBuffer += c;
      // Guard against runaway buffer growth on garbage input
      if (serialBuffer.length() > 64) {
        serialBuffer = "";
      }
    }
  }
}

// Parses "S,frequency,amplitude,midpoint" and updates the triangle wave
// parameters in place. Malformed lines are ignored.
void applyConfig(const String &line) {
  // Expected: S,<freq>,<amp>,<mid>
  int firstComma = line.indexOf(',');
  if (firstComma < 0) return;

  int secondComma = line.indexOf(',', firstComma + 1);
  if (secondComma < 0) return;

  int thirdComma = line.indexOf(',', secondComma + 1);
  if (thirdComma < 0) return;

  String freqStr = line.substring(firstComma + 1, secondComma);
  String ampStr  = line.substring(secondComma + 1, thirdComma);
  String midStr  = line.substring(thirdComma + 1);

  float newFreq = freqStr.toFloat();
  float newAmp  = ampStr.toFloat();
  float newMid  = midStr.toFloat();

  // Basic sanity checks before accepting new values
  if (newFreq > 0.0 && newFreq < 5.0 &&
      newAmp > 0.0 && newAmp <= 90.0 &&
      newMid >= 0.0 && newMid <= 180.0) {
    frequency = newFreq;
    amplitude = newAmp;
    midPoint = newMid;
  }
}
