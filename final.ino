// ======================================================
// TOMÓGRAFO NIR - ESP32
// Control de motores + adquisición 250 Hz
// ======================================================

#include <Arduino.h>

// ======================================================
// MOTOR ROTACIONAL
// ======================================================

const int dirPinRot  = 27;
const int stepPinRot = 14;
const int ms1Rot     = 16;
const int ms2Rot     = 17;
const int ms3Rot     = 5;
const int enableRot  = 22;

// ======================================================
// MOTOR LINEAL
// ======================================================

const int dirPinLin  = 19;
const int stepPinLin = 18;
const int ms1Lin     = 26;
const int ms2Lin     = 25;
const int ms3Lin     = 4;
const int enableLin  = 23;

// ======================================================
// FOTODIODOS
// ======================================================

const int PD1 = 34;
const int PD2 = 35;
const int PD3 = 32;
const int PD4 = 33;

// ======================================================
// LEDS
// ======================================================

const int LED_ENABLE = 13;

// ======================================================
// PARÁMETROS TOMÓGRAFO
// ======================================================

const long LINEAR_TRAVEL_STEPS = 34000;
const int  ANGULAR_STEP = 8;
const int  NUM_PROJECTIONS = 200;

// ======================================================
// VELOCIDADES
// ======================================================

const int STEP_DELAY_START = 100;
const int STEP_DELAY_MIN   = 15;
const int ACCEL_STEPS      = 1000;

// ======================================================
// ADQUISICIÓN
// ======================================================

const unsigned long SAMPLE_PERIOD_US = 4000; // 250 Hz

// ======================================================
// VARIABLES COMPARTIDAS
// ======================================================

volatile long linearPosition = 0;
volatile int projection = 0;

volatile bool acquiring = false;
volatile bool calibrating = false;
volatile bool scanRequested = false;
volatile bool scanFinished = false;

// ======================================================
// MOTORES
// ======================================================

void stepMotor(int stepPin, int delay_us)
{
  digitalWrite(stepPin, HIGH);
  delayMicroseconds(delay_us);

  digitalWrite(stepPin, LOW);
  delayMicroseconds(delay_us);
}

void moveMotorSteps(int stepPin, long steps)
{
  for(long i = 0; i < steps; i++)
  {
    stepMotor(stepPin, STEP_DELAY_MIN);
  }
}

void moveMotorWithRamp(long steps, int direction)
{
  digitalWrite(dirPinLin, direction);

  for(long i = 0; i < steps; i++)
  {
    int currentDelay;

    if(i < ACCEL_STEPS)
    {
      currentDelay =
      STEP_DELAY_START -
      (int)((float)i / ACCEL_STEPS *
      (STEP_DELAY_START - STEP_DELAY_MIN));
    }
    else if(i > steps - ACCEL_STEPS)
    {
      currentDelay =
      STEP_DELAY_MIN +
      (int)((float)(i - (steps - ACCEL_STEPS)) /
      ACCEL_STEPS *
      (STEP_DELAY_START - STEP_DELAY_MIN));
    }
    else
    {
      currentDelay = STEP_DELAY_MIN;
    }

    digitalWrite(stepPinLin, HIGH);
    delayMicroseconds(currentDelay);

    digitalWrite(stepPinLin, LOW);
    delayMicroseconds(currentDelay);

    if(direction == HIGH)
      linearPosition++;
    else
      linearPosition--;
  }
}

// ======================================================
// TAREA DE ADQUISICIÓN (CORE 0)
// ======================================================

void AcquisitionTask(void *parameter)
{
  unsigned long lastSample = micros();

  while(true)
  {
    if(acquiring)
    {
      unsigned long now = micros();

      if(now - lastSample >= SAMPLE_PERIOD_US)
      {
        lastSample += SAMPLE_PERIOD_US;

        int adc1 = analogRead(PD1);
        int adc2 = analogRead(PD2);
        int adc3 = analogRead(PD3);
        int adc4 = analogRead(PD4);

        if(calibrating)
        {
          Serial.print("CAL_DATA,");

          Serial.print(adc1); Serial.print(",");
          Serial.print(adc2); Serial.print(",");
          Serial.print(adc3); Serial.print(",");
          Serial.println(adc4);
        }
        else
        {
          Serial.print("D,");

          Serial.print(projection);
          Serial.print(",");

          Serial.print(linearPosition);
          Serial.print(",");

          Serial.print(adc1);
          Serial.print(",");

          Serial.print(adc2);
          Serial.print(",");

          Serial.print(adc3);
          Serial.print(",");

          Serial.println(adc4);
        }
      }
    }

    vTaskDelay(1);
  }
}

// ======================================================
// CALIBRACIÓN
// ======================================================

void runCalibration()
{
  Serial.println("CAL_START");

  calibrating = true;
  acquiring = true;

  unsigned long t0 = millis();

  while(millis() - t0 < 5000)
  {
    delay(1);
  }

  acquiring = false;
  calibrating = false;

  Serial.println("CAL_END");
}

// ======================================================
// ESCANEO
// ======================================================

void runScan()
{
  Serial.println("SCAN_START");

  projection = 0;
  linearPosition = 0;

  acquiring = true;

  digitalWrite(enableRot, LOW);
  digitalWrite(enableLin, LOW);

  for(projection = 0;
      projection < NUM_PROJECTIONS;
      projection++)
  {
    if(projection % 2 == 0)
    {
      moveMotorWithRamp(
        LINEAR_TRAVEL_STEPS,
        HIGH
      );
    }
    else
    {
      moveMotorWithRamp(
        LINEAR_TRAVEL_STEPS,
        LOW
      );
    }

    digitalWrite(dirPinRot, HIGH);

    moveMotorSteps(
      stepPinRot,
      ANGULAR_STEP
    );
  }

  acquiring = false;

  digitalWrite(enableRot, HIGH);
  digitalWrite(enableLin, HIGH);

  scanFinished = true;

  Serial.println("SCAN_END");
}

// ======================================================
// TAREA MOTORES (CORE 1)
// ======================================================

void MotorTask(void *parameter)
{
  while(true)
  {
    if(Serial.available())
    {
      String cmd = Serial.readStringUntil('\n');
      cmd.trim();

      if(cmd == "CAL")
      {
        runCalibration();
      }

      else if(cmd == "SCAN")
      {
        runScan();
      }
    }

    vTaskDelay(10);
  }
}

// ======================================================
// SETUP
// ======================================================

void setup()
{
  Serial.begin(921600);

  analogReadResolution(12);

  pinMode(LED_ENABLE, OUTPUT);
  digitalWrite(LED_ENABLE, HIGH);

  pinMode(dirPinRot, OUTPUT);
  pinMode(stepPinRot, OUTPUT);

  pinMode(dirPinLin, OUTPUT);
  pinMode(stepPinLin, OUTPUT);

  pinMode(ms1Rot, OUTPUT);
  pinMode(ms2Rot, OUTPUT);
  pinMode(ms3Rot, OUTPUT);

  pinMode(ms1Lin, OUTPUT);
  pinMode(ms2Lin, OUTPUT);
  pinMode(ms3Lin, OUTPUT);

  pinMode(enableRot, OUTPUT);
  pinMode(enableLin, OUTPUT);

  // 1/16 microstepping

  digitalWrite(ms1Rot, HIGH);
  digitalWrite(ms2Rot, HIGH);
  digitalWrite(ms3Rot, HIGH);

  digitalWrite(ms1Lin, HIGH);
  digitalWrite(ms2Lin, HIGH);
  digitalWrite(ms3Lin, HIGH);

  digitalWrite(enableRot, HIGH);
  digitalWrite(enableLin, HIGH);

  xTaskCreatePinnedToCore(
    AcquisitionTask,
    "AcquisitionTask",
    4096,
    NULL,
    1,
    NULL,
    0
  );

  xTaskCreatePinnedToCore(
    MotorTask,
    "MotorTask",
    8192,
    NULL,
    1,
    NULL,
    1
  );

  Serial.println("READY");
}

void loop()
{
  vTaskDelay(portMAX_DELAY);
}