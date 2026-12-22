
#include <Wire.h>
#include <math.h>

// Sensor libraries
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_SHT4x.h>
#include <Adafruit_MLX90614.h>

#include "MAX30105.h"
#include "heartRate.h"
#include "spo2_algorithm.h"
// OLED libraries
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>


// ==================================================
// 1. PIN CONFIGURATION
// ==================================================

#define SDA_PIN 4
#define SCL_PIN 5

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
#define OLED_ADDRESS 0x3C


// ==================================================
// 2. SENSOR OBJECTS
// ==================================================

Adafruit_MPU6050 mpu;
Adafruit_SHT4x sht4;
Adafruit_MLX90614 mlx;

MAX30105 particleSensor;

Adafruit_SSD1306 display(
  SCREEN_WIDTH,
  SCREEN_HEIGHT,
  &Wire,
  OLED_RESET
);


// ==================================================
// 3. SENSOR STATUS
// ==================================================

bool mpuOK = false;
bool shtOK = false;
bool mlxOK = false;
bool maxOK = false;
bool oledOK = false;


// ==================================================
// 4. SENSOR DATA
// ==================================================

// MPU6050
float accelX = 0;
float accelY = 0;
float accelZ = 0;

float gyroX = 0;
float gyroY = 0;
float gyroZ = 0;

float accelerationMagnitude = 0;
// MPU6050 values for AI model
float aiAccX = 0;
float aiAccY = 0;
float aiAccZ = 0;

float aiGyroX = 0;
float aiGyroY = 0;
float aiGyroZ = 0;


// SHT41
float airTemperature = 0;
float humidity = 0;


// MLX90614
float ambientTemperature = 0;
float objectTemperature = 0;


// MAX30102
long irValue = 0;
long redValue = 0;
//SpO2 calculation
#define SPO2_BUFFER_SIZE 100

uint32_t irBuffer[SPO2_BUFFER_SIZE];
uint32_t redBuffer[SPO2_BUFFER_SIZE];

int32_t spo2 = 0;
int8_t validSPO2 = 0;
int32_t algorithmHeartRate = 0;
int8_t validAlgorithmHeartRate = 0;
int32_t spo2SampleCount = 0;

float heartRate = 0;
int averageHeartRate = 0;

bool fingerDetected = false;
bool heartRateAvailable = false;


// ==================================================
// 5. HEART RATE SETTINGS
// ==================================================

const byte RATE_SIZE = 4;

byte rates[RATE_SIZE];

byte rateSpot = 0;
byte rateCount = 0;

long lastBeat = 0;


// ==================================================
// 6. PPG GRAPH SETTINGS
// ==================================================

// 128 points for 128 OLED pixels
#define GRAPH_WIDTH 128

long ppgBuffer[GRAPH_WIDTH];

int graphIndex = 0;
int graphCount = 0;


// ==================================================
// 7. TIMING
// ==================================================

unsigned long lastSensorRead = 0;
unsigned long lastDisplayUpdate = 0;
unsigned long lastSerialUpdate = 0;

const unsigned long SENSOR_INTERVAL = 500;
const unsigned long DISPLAY_INTERVAL = 100;
const unsigned long SERIAL_INTERVAL = 1000;
// Heat Risk System
float heatIndexC = 0.0;
String heatRiskLevel = "NORMAL";
// Fall Detection System
bool fallDetected = false;
unsigned long fallDetectionTime = 0;
bool possibleFall = false;
bool fallAlertPrinted = false;
unsigned long stillnessStartTime = 0;
bool stillnessStarted = false;
bool testFallMode = false;
bool testFallPrinted = false;
// ==================================================
// 8. ADD SAMPLE TO GRAPH
// ==================================================

void addPPGSample(long value) {

  ppgBuffer[graphIndex] = value;

  graphIndex++;

  if (graphIndex >= GRAPH_WIDTH) {
    graphIndex = 0;
  }

  if (graphCount < GRAPH_WIDTH) {
    graphCount++;
  }
}


// ==================================================
// 9. INITIALIZE SENSORS
// ==================================================

void setup() {

  Serial.begin(115200);
  Serial.println("SERIAL INPUT TEST READY");
  
  delay(1000);

  Serial.println();
  Serial.println("================================");
  Serial.println("WEARABLE HEAT ALERT PROTOTYPE");
  Serial.println("Starting all sensors...");
  Serial.println("================================");

  // Start I2C
  Wire.begin(SDA_PIN, SCL_PIN);

  Wire.setClock(100000);


  // ---------------- OLED ----------------

  if (display.begin(
        SSD1306_SWITCHCAPVCC,
        OLED_ADDRESS
      )) {

    oledOK = true;

    display.clearDisplay();

    display.setTextColor(SSD1306_WHITE);

    display.setTextSize(1);

    display.setCursor(0, 0);

    display.println("WEARABLE DEVICE");

    display.println();

    display.println("Starting sensors...");

    display.display();

    Serial.println("OLED: READY");

  } else {

    Serial.println("OLED: NOT FOUND");
  }


  // ---------------- MPU6050 ----------------

  if (mpu.begin(0x68, &Wire)) {

    mpuOK = true;

  } else if (mpu.begin(0x69, &Wire)) {

    mpuOK = true;
  }

  if (mpuOK) {

    mpu.setAccelerometerRange(
      MPU6050_RANGE_4_G
    );

    mpu.setGyroRange(
      MPU6050_RANGE_500_DEG
    );

    mpu.setFilterBandwidth(
      MPU6050_BAND_21_HZ
    );

    Serial.println("MPU6050: READY");

  } else {

    Serial.println("MPU6050: ERROR");
  }


  // ---------------- SHT41 ----------------

  if (sht4.begin(&Wire)) {

    shtOK = true;

    sht4.setPrecision(
      SHT4X_HIGH_PRECISION
    );

    sht4.setHeater(
      SHT4X_NO_HEATER
    );

    Serial.println("SHT41: READY");

  } else {

    Serial.println("SHT41: ERROR");
  }


  // ---------------- MLX90614 ----------------

  if (mlx.begin(0x5A, &Wire)) {

    mlxOK = true;

    Serial.println("MLX90614: READY");

  } else {

    Serial.println("MLX90614: ERROR");
  }


  // ---------------- MAX30102 ----------------

  if (particleSensor.begin(
        Wire,
        I2C_SPEED_STANDARD
      )) {

    maxOK = true;

    particleSensor.setup(
      60,       // LED brightness
      4,        // Sample average
      2,        // Red + IR
      100,      // Sample rate
      411,      // Pulse width
      4096      // ADC range
    );

    particleSensor.setPulseAmplitudeRed(0x1F);

    particleSensor.setPulseAmplitudeIR(0x1F);

    particleSensor.setPulseAmplitudeGreen(0);

    Serial.println("MAX30102: READY");

  } else {

    Serial.println("MAX30102: ERROR");
  }


  // ---------------- STATUS ----------------

  Serial.println();
  Serial.println("========== SENSOR STATUS ==========");

  Serial.print("MPU6050: ");
  Serial.println(mpuOK ? "READY" : "ERROR");

  Serial.print("SHT41: ");
  Serial.println(shtOK ? "READY" : "ERROR");

  Serial.print("MLX90614: ");
  Serial.println(mlxOK ? "READY" : "ERROR");

  Serial.print("MAX30102: ");
  Serial.println(maxOK ? "READY" : "ERROR");

  Serial.print("OLED: ");
  Serial.println(oledOK ? "READY" : "ERROR");

  Serial.println("===================================");

  delay(1000);
}


// ==================================================
// 10. READ MPU6050
// ==================================================

void readMPU6050() {

  if (!mpuOK) return;

  sensors_event_t a;
  sensors_event_t g;
  sensors_event_t temp;

  mpu.getEvent(&a, &g, &temp);

  accelX = a.acceleration.x;
  accelY = a.acceleration.y;
  accelZ = a.acceleration.z;

  gyroX = g.gyro.x;
  gyroY = g.gyro.y;
  gyroZ = g.gyro.z;
  // Convert acceleration from m/s^2 to g
  aiAccX = accelX / 9.80665;
  aiAccY = accelY / 9.80665;
  aiAccZ = accelZ / 9.80665;

  // Convert gyroscope from rad/s to deg/s
  aiGyroX = gyroX * 180.0 / PI;
  aiGyroY = gyroY * 180.0 / PI;
  aiGyroZ = gyroZ * 180.0 / PI;
  Serial.print("AI Acc X: "); Serial.print(aiAccX);
  Serial.print(" Y: "); Serial.print(aiAccY);
  Serial.print(" Z: "); Serial.println(aiAccZ);

  Serial.print("AI Gyro X: "); Serial.print(aiGyroX);
  Serial.print(" Y: "); Serial.print(aiGyroY);
  Serial.print(" Z: "); Serial.println(aiGyroZ);

  accelerationMagnitude = sqrt(
    accelX * accelX +
    accelY * accelY +
    accelZ * accelZ
  );
  // Fall Detection Check
  if (accelerationMagnitude < 3.0 && !possibleFall) {
    possibleFall = true;
    fallDetectionTime = millis();

    stillnessStartTime = 0;
    stillnessStarted = false;
 }
}

// ==================================================
// 11. READ SHT41
// ==================================================

void readSHT41() {

  if (!shtOK) return;

  sensors_event_t humidityEvent;
  sensors_event_t temperatureEvent;

  sht4.getEvent(
    &humidityEvent,
    &temperatureEvent
  );

  airTemperature = temperatureEvent.temperature;

  humidity = humidityEvent.relative_humidity;
}


// ==================================================
// 12. READ MLX90614
// ==================================================

void readMLX90614() {

  if (!mlxOK) return;

  ambientTemperature = mlx.readAmbientTempC();

  objectTemperature = mlx.readObjectTempC();
}


// ==================================================
// 13. PROCESS MAX30102 SAMPLES
// ==================================================

void readMAX30102() {

  if (!maxOK) return;

  particleSensor.check();

  while (particleSensor.available()) {
    

    irValue = particleSensor.getIR();

    redValue = particleSensor.getRed();
    

    // Preserve PPG graph
    addPPGSample(irValue);

    // Finger detection
    fingerDetected = (irValue > 50000);

    if (fingerDetected) {

      // Collect 100 samples
      if (spo2SampleCount < SPO2_BUFFER_SIZE) {

      redBuffer[spo2SampleCount] = (uint32_t)redValue;
      irBuffer[spo2SampleCount]= (uint32_t)irValue;

      spo2SampleCount++;
    }

    // Run Maxim algorithm
    if (spo2SampleCount == SPO2_BUFFER_SIZE) {

      maxim_heart_rate_and_oxygen_saturation(
        irBuffer,
        SPO2_BUFFER_SIZE,
        redBuffer,
        &spo2,
        &validSPO2,
        &algorithmHeartRate,
        &validAlgorithmHeartRate
      );

      // Update Spo2 status
      if (validSPO2) {

        Serial.print("SpO2: ");
        Serial.print(spo2);
        Serial.println("%");
      } else {
        Serial.println("SpO2: Invalid");
      }

      // Update Heart Rate
      if (validAlgorithmHeartRate &&
          algorithmHeartRate >= 40 &&
          algorithmHeartRate <= 200) {

        averageHeartRate = algorithmHeartRate;
        heartRateAvailable = true;

        Serial.print("Heart Rate: ");
        Serial.print(averageHeartRate);
        Serial.println(" BPM");

      } else {

        heartRateAvailable = false;
        Serial.println("Heart Rate: Invalid");
      }

      spo2SampleCount = 0;
    }

  } else {

    // No finger detected
    spo2SampleCount = 0;

    validSPO2 = 0;
    validAlgorithmHeartRate = 0;

    heartRateAvailable = false;
    averageHeartRate = 0;

  }

  particleSensor.nextSample();
 }
}


// ==================================================
// 14. DRAW PPG GRAPH
// ==================================================

void drawPPGGraph() {

  // Graph label
  display.setTextSize(1);

  display.setCursor(0, 51);

  display.print("PULSE");

  if (!maxOK) {

    display.setCursor(0, 51);

    display.print("MAX30102 ERROR");

    return;
  }

  if (!fingerDetected) {

    display.setCursor(0, 51);

    display.print("Place finger");

    return;
  }

  if (graphCount < 2) {

    display.setCursor(0, 51);

    display.print("Reading signal...");

    return;
  }


  // Find minimum and maximum values
  long minValue = ppgBuffer[0];

  long maxValue = ppgBuffer[0];

  int startIndex =
    (graphIndex - graphCount + GRAPH_WIDTH)
    % GRAPH_WIDTH;

  for (int i = 0; i < graphCount; i++) {

    int index =
      (startIndex + i) % GRAPH_WIDTH;

    long value = ppgBuffer[index];

    if (value < minValue) {
      minValue = value;
    }

    if (value > maxValue) {
      maxValue = value;
    }
  }


  // Prevent division by a very small range
  if (maxValue - minValue < 1000) {

    maxValue = minValue + 1000;
  }


  // Draw graph between Y=52 and Y=63
  int previousX = 0;
  int previousY = 57;

  for (int i = 0; i < graphCount; i++) {

    int index =
      (startIndex + i) % GRAPH_WIDTH;

    long value = ppgBuffer[index];

    int x = map(
      i,
      0,
      graphCount - 1,
      0,
      127
    );

    int y = map(
      value,
      minValue,
      maxValue,
      62,
      55
    );

    y = constrain(y, 55, 62);

    if (i > 0) {

      display.drawLine(
        previousX,
        previousY,
        x,
        y,
        SSD1306_WHITE
      );
    }

    previousX = x;

    previousY = y;
  }
}


// ==================================================
// 15. UPDATE OLED DISPLAY
// ==================================================

void updateOLED() {

  if (!oledOK) return;

  display.clearDisplay();
  
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);

  // Header
  display.setCursor(0, 0);
  display.print("WEARABLE PROTOTYPE");

  display.drawLine(0, 10, 127, 10, SSD1306_WHITE);

  // Air temperature
  display.setCursor(0, 13);
  display.print("Air:");

  if (shtOK) {
    display.print(airTemperature, 1);
    display.print("C");
  } else{
    display.print("--");
  }

  // Humidity
  display.setCursor(68, 13);
  display.print("RH:");

  if (shtOK) {
    display.print(humidity, 0);
    display.print("%");
  } else {
    display.print("--");
  }

  // Surface temperature
  display.setCursor(0, 24);
  display.print("Surface:");

  if (mlxOK) {
    display.print(objectTemperature, 1);
    display.print("C");
  } else {
    display.print("--");
  }

  // Heart rate
  display.setCursor(0, 33);

  if (fingerDetected && heartRateAvailable) {
    display.print("Heart: ");
    display.print(averageHeartRate);
    display.print(" BPM");
  } else if (fingerDetected) {
    display.print("Heart: Reading...");
  } else {
    display.print("Heart: Place finger");
  }

  // Heat Risk / Fall Alert
  display.setCursor(0, 42);

  if (fallDetected) {
    display.print("FALL ALERT!");
  } else{
    display.print("Risk: ");
    display.print(heatRiskLevel);
  }
  

  // Separator above pulse graph
  display.drawLine(0, 50, 127, 50, SSD1306_WHITE);

  // Draw live pulse graph
  drawPPGGraph();

  display.display();
}



// ==================================================
// 16. SERIAL MONITOR OUTPUT
// ==================================================

void printSerialData() {

  Serial.println();

  Serial.println("========== LIVE SENSOR DATA ==========");


  // MPU6050
  Serial.println("[MPU6050]");

  if (mpuOK) {

    Serial.print("Acceleration X: ");
    Serial.print(accelX);

    Serial.print(" | Y: ");
    Serial.print(accelY);

    Serial.print(" | Z: ");
    Serial.println(accelZ);

    Serial.print("Total Acceleration: ");
    Serial.println(accelerationMagnitude);

    Serial.print("Gyroscope X: ");
    Serial.print(gyroX);

    Serial.print(" | Y: ");
    Serial.print(gyroY);

    Serial.print(" | Z: ");
    Serial.println(gyroZ);

  } else {

    Serial.println("Sensor unavailable");
  }


  // SHT41
  Serial.println("[SHT41]");

  if (shtOK) {

    Serial.print("Air Temperature: ");

    Serial.print(airTemperature);

    Serial.println(" C");

    Serial.print("Humidity: ");

    Serial.print(humidity);

    Serial.println(" %");

  } else {

    Serial.println("Sensor unavailable");
  }


  // MLX90614
  Serial.println("[MLX90614]");

  if (mlxOK) {

    Serial.print("Ambient Temperature: ");

    Serial.print(ambientTemperature);

    Serial.println(" C");

    Serial.print("Object Temperature: ");

    Serial.print(objectTemperature);

    Serial.println(" C");

  } else {

    Serial.println("Sensor unavailable");
  }


  // MAX30102
  Serial.println("[MAX30102]");

  if (maxOK) {

    Serial.print("IR: ");

    Serial.println(irValue);

    Serial.print("RED: ");

    Serial.println(redValue);

     if (!fingerDetected) {

      Serial.println("Place finger on sensor");

    } else {
      if (heartRateAvailable) {
        Serial.print("Average Heart Rate: ");
        Serial.print(averageHeartRate);
        Serial.println(" BPM");
      } else {
        Serial.println("Calculating Heart Rate...");
      }

      if (validSPO2) {
        Serial.print("SpO2: ");
        Serial.print(spo2);
        Serial.println("%");
      } else {
        Serial.println("Calculating SpO2...");
      }
    }

      
  } else {

    Serial.println("Sensor unavailable");
  }


  Serial.println("======================================");
}

// ==================================================
// HEAT RISK CALCULATION
// ==================================================
void calculateHeatRisk() {
  if (!shtOK ||
      !isfinite(airTemperature) ||
      !isfinite(humidity) ||
      humidity < 0 || humidity > 100) {

    heatRiskLevel = "SENSOR ERROR";
    return;
  }
  
  float tempF = airTemperature * 9.0 / 5.0 + 32.0;
  float hiF = tempF;

  if (tempF >= 80 && humidity >= 40) {

    hiF = -42.379
      + 2.04901523 * tempF
      + 10.14333127 * humidity
      - 0.22475541 * tempF * humidity
      - 0.00683783 * tempF * tempF
      - 0.05481717 * humidity * humidity
      + 0.00122874 * tempF * tempF * humidity
      + 0.00085282 * tempF * humidity * humidity
      - 0.00000199 * tempF * tempF * humidity * humidity;
  }

  heatIndexC = (hiF - 32.0) * 5.0 / 9.0;

  if (heatIndexC < 27) {
    heatRiskLevel = "NORMAL";
  }
  else if (heatIndexC < 32) {
    heatRiskLevel = "CAUTION";
  }
  else if (heatIndexC < 40) {
    heatRiskLevel = "HIGH";
  }
  else {
    heatRiskLevel = "DANGER";
  }
}


// ==================================================
// 17. MAIN LOOP
// ==================================================

void loop() {

  unsigned long currentMillis = millis();
  // Manual Fall Alert Reset
  if (Serial.available()) {
    char command = Serial.read();
    Serial.println("COMMAND RECEIVED");

    if (command == 'r' || command == 'R') {
      fallDetected = false;
      fallAlertPrinted = false;
      possibleFall = false;
      stillnessStarted = false;
      stillnessStartTime = 0;
      fallDetectionTime = 0;

      Serial.println("Fall Alert Reset");
    }
  }


  // Read MAX30102 continuously
  readMAX30102();


  // Read other sensors every 500 ms
  if (
    currentMillis - lastSensorRead
    >= SENSOR_INTERVAL
  ) {

    lastSensorRead = currentMillis;

    readMPU6050();
    // Fall Confirmation
    if (possibleFall) {
      
      bool isStill =
        accelerationMagnitude > 7.5 &&
        accelerationMagnitude < 12.0 &&
        fabs(gyroX) < 0.5 &&
        fabs(gyroY) < 0.5 &&
        fabs(gyroZ) < 0.5;

      if (isStill) {

        if (!stillnessStarted) {
          stillnessStarted = true;
          stillnessStartTime = millis();
        }
        if (millis() - stillnessStartTime >= 2000) {
          fallDetected = true;
          possibleFall = false;
          stillnessStarted = false;
        }
      } else {
        stillnessStarted = false;
      }

      if (millis() - fallDetectionTime >= 5000) {
        possibleFall = false;
        stillnessStarted = false;
      }
    }
    // OLED Fall Alert Test
    if (testFallMode) {
      fallDetected = true;
    }
    // Fall Alert

    if (fallDetected && !fallAlertPrinted) {
      Serial.println("FALL DETECTED!");
      fallAlertPrinted = true;
    }

    readSHT41();
    calculateHeatRisk();

    readMLX90614();
  }


  // Update OLED every 100 ms
  if (
    currentMillis - lastDisplayUpdate
    >= DISPLAY_INTERVAL
  ) {

    lastDisplayUpdate = currentMillis;

    updateOLED();
  }


  // Print Serial data every second
  if (
    currentMillis - lastSerialUpdate
    >= SERIAL_INTERVAL
  ) {

    lastSerialUpdate = currentMillis;

    printSerialData();
  }
}
