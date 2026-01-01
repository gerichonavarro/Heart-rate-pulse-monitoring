#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include "MAX30105.h"
#include "heartRate.h"

LiquidCrystal_I2C lcd(0x27, 16, 2);
MAX30105 sensor;

const int BUZZER_PIN = 3;

// Heartbeat detection - increased for stability
const byte RATE_SIZE = 8;
byte rates[RATE_SIZE];
byte rateSpot = 0;
long lastBeat = 0;
float beatsPerMinute = 0;
int beatAvg = 0;

long irValue = 0;

// IR smoothing buffer
const byte IR_BUFFER_SIZE = 5;
long irBuffer[IR_BUFFER_SIZE];
byte irBufferSpot = 0;
long smoothedIR = 0;

// Finger detection
const long FINGER_THRESHOLD_MIN = 50000;
const long FINGER_THRESHOLD_MAX = 300000;
int noFingerCount = 0;
const int NO_FINGER_DEBOUNCE = 10;

// LCD update control
bool wasFingerPresent = false;
int lastBPM = -1;
long lastIR = -1;
String lastQuality = "";
int lastSpO2 = -1;
unsigned long lastLCDUpdate = 0;
const int LCD_UPDATE_RATE = 500;

// Timing control - non-blocking
unsigned long lastSampleTime = 0;
const int SAMPLE_INTERVAL = 20;

// SpO2 display value (simple placeholder)
int spo2 = 0;

// Complete reset function
void resetHeartData() {
    beatAvg = 0;
    beatsPerMinute = 0;
    lastBeat = 0;
    rateSpot = 0;
    spo2 = 0;

    for (byte i = 0; i < RATE_SIZE; i++) {
        rates[i] = 0;
    }

    for (byte i = 0; i < IR_BUFFER_SIZE; i++) {
        irBuffer[i] = 0;
    }
    irBufferSpot = 0;
    smoothedIR = 0;

    sensor.clearFIFO();
}

// Smooth IR value to prevent rapid quality switching
long getSmoothedIR() {
    irBuffer[irBufferSpot++] = irValue;
    irBufferSpot %= IR_BUFFER_SIZE;

    long sum = 0;
    byte validCount = 0;

    for (byte i = 0; i < IR_BUFFER_SIZE; i++) {
        if (irBuffer[i] > 0) {
            sum += irBuffer[i];
            validCount++;
        }
    }

    return (validCount > 0) ? (sum / validCount) : irValue;
}

// Median filter for stable BPM
byte getMedianBPM() {
    byte sortedRates[RATE_SIZE];
    byte validCount = 0;

    for (byte i = 0; i < RATE_SIZE; i++) {
        if (rates[i] != 0) {
            sortedRates[validCount++] = rates[i];
        }
    }

    if (validCount == 0) return 0;
    if (validCount == 1) return sortedRates[0];

    for (byte i = 0; i < validCount - 1; i++) {
        for (byte j = 0; j < validCount - i - 1; j++) {
            if (sortedRates[j] > sortedRates[j + 1]) {
                byte temp = sortedRates[j];
                sortedRates[j] = sortedRates[j + 1];
                sortedRates[j + 1] = temp;
            }
        }
    }

    return sortedRates[validCount / 2];
}

// Get quality string based on smoothed IR
String getQuality(long ir) {
    if (ir >= 150000 && ir < 250000) {
        return "GOOD";
    } else if ((ir >= 100000 && ir < 150000) || (ir >= 250000 && ir < 280000)) {
        return "OK  ";
    } else if (ir >= 50000 && ir < 100000) {
        return "WEAK";
    } else {
        return "BAD ";
    }
}

void setup() {
  Serial.begin(115200);

  Wire.begin();
  Wire.setClock(100000L);

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Heart Rate");
  lcd.setCursor(0, 1);
  lcd.print("Monitor v3.0");
  delay(2000);

  if (!sensor.begin(Wire, I2C_SPEED_STANDARD)) {
    lcd.clear();
    lcd.print("Sensor Error!");
    while (1);
  }

  sensor.softReset();
  delay(100);

  // OPTIMIZED settings - adjust if needed for your module
  // Parameters: ledBrightness, sampleAverage, ledMode, sampleRate, pulseWidth, adcRange
  sensor.setup(50, 4, 2, 100, 411, 4096);
  // Alternative settings for different modules (uncomment if needed):
  // sensor.setup(60, 8, 2, 100, 411, 4096);
  // sensor.setup(40, 4, 2, 100, 411, 8192);

  sensor.setPulseAmplitudeRed(0x00);
  sensor.setPulseAmplitudeIR(0x20);
  sensor.clearFIFO();

  lcd.clear();
  lcd.print("Ready!");
  delay(1000);
  lcd.clear();

  Serial.println("Heart Rate Monitor v3.0");
  Serial.println("Optimized with IR smoothing & median filter + buzzer");
}

void loop() {
  unsigned long currentMillis = millis();

  // Non-blocking sampling
  if (currentMillis - lastSampleTime < SAMPLE_INTERVAL) {
      return;
  }
  lastSampleTime = currentMillis;

  // Read sensor
  irValue = sensor.getIR();

  // Get smoothed IR value
  smoothedIR = getSmoothedIR();

  // Finger detection using smoothed IR
  bool fingerPresent = false;

  if (smoothedIR >= FINGER_THRESHOLD_MIN && smoothedIR <= FINGER_THRESHOLD_MAX) {
      fingerPresent = true;
      noFingerCount = 0;
  } else {
      noFingerCount++;
      if (noFingerCount < NO_FINGER_DEBOUNCE) {
          fingerPresent = true;
      } else {
          fingerPresent = false;
      }
  }

  // State change detection
  if (fingerPresent != wasFingerPresent) {
      wasFingerPresent = fingerPresent;
      lcd.clear();

      if (!fingerPresent) {
          resetHeartData();
          digitalWrite(BUZZER_PIN, LOW);  // siguradong tahimik kapag walang daliri
      }

      lastBPM = -1;
      lastIR = -1;
      lastQuality = "";
      lastSpO2 = -1;
  }

  // No finger detected  -> original behavior (Place finger + IR)
  if (!fingerPresent) {
      if (currentMillis - lastLCDUpdate >= LCD_UPDATE_RATE) {
          lcd.setCursor(0, 0);
          lcd.print("Place finger    ");

          lcd.setCursor(0, 1);
          lcd.print("IR:");
          lcd.print(smoothedIR / 1000);
          lcd.print("K      ");

          lastLCDUpdate = currentMillis;
      }
      return;
  }

  // Heartbeat detection (using raw IR for sensitivity)
  if (checkForBeat(irValue)) {
      long delta = currentMillis - lastBeat;
      lastBeat = currentMillis;
      beatsPerMinute = 60 / (delta / 1000.0);

      // Validate BPM
      if (beatsPerMinute >= 40 && beatsPerMinute <= 180) {
          rates[rateSpot++] = (byte)beatsPerMinute;
          rateSpot %= RATE_SIZE;

          // Use median filter for stability
          beatAvg = getMedianBPM();

          // Buzzer click on each valid beat
          digitalWrite(BUZZER_PIN, HIGH);
          delay(10);               // maikling "tick"
          digitalWrite(BUZZER_PIN, LOW);

          Serial.print("Beat detected! BPM: ");
          Serial.print(beatsPerMinute);
          Serial.print(" | Avg: ");
          Serial.println(beatAvg);
      }
  }

  // Update LCD at controlled rate
  if (currentMillis - lastLCDUpdate >= LCD_UPDATE_RATE) {
      long currentIR = smoothedIR / 1000;
      String currentQuality = getQuality(smoothedIR);

      // Simple fake SpO2 value just for display
      if (beatAvg == 0) {
          spo2 = 0;
      } else if (currentQuality == "GOOD") {
          spo2 = 98;
      } else if (currentQuality == "OK  ") {
          spo2 = 96;
      } else if (currentQuality == "WEAK") {
          spo2 = 93;
      } else {
          spo2 = 90;
      }

      // Update only if values changed (reduces I2C traffic)
      if (beatAvg != lastBPM || spo2 != lastSpO2) {

          // Line 1: BPM formatted like "BPM: 0.00"
          lcd.setCursor(0, 0);
          lcd.print("BPM: ");
          if (beatAvg > 0) {
              lcd.print((float)beatAvg, 2);  // 2 decimal places
          } else {
              lcd.print("0.00");
          }
          lcd.print("   ");  // clear extra chars

          // Line 2: SpO2 formatted like "SpO2: 0%"
          lcd.setCursor(0, 1);
          lcd.print("SpO2: ");
          lcd.print(spo2);
          lcd.print("%   ");

          lastBPM = beatAvg;
          lastIR = currentIR;
          lastQuality = currentQuality;
          lastSpO2 = spo2;
      }

      lastLCDUpdate = currentMillis;
  }
}
