/*
 * Firmware Pengujian & Kendali Kecepatan PID Diskrit - Motor DC Gearbox TT (4WD)
 * Tugas Besar Sistem Kendali dan Mekanika (ACK3AAB3) - Tahap 2
 *
 * Pemetaan Hardware (sesuai v0.2 autocar.cpp):
 *   - Mikrokontroler : Arduino Uno R3 (ATmega328P, 16 MHz)
 *   - Driver Motor   : L293D Motor Driver Shield v1 (library AFMotor.h, M1..M4)
 *   - Sensor Encoder : Optocoupler LM393 (MH-Sensor-Series) pada pin D2 (RISING)
 *   - Cakram Encoder : 20 slot/putaran (stepCount = 20.0)
 *
 * Baud Rate Serial Monitor : 115200 baud (Line ending: Newline)
 * Periode Sampling PID (Ta): 20 ms (50 Hz)
 *
 * Perintah Serial:
 *   HELP                  -> Tampilkan daftar perintah
 *   INFO                  -> Tampilkan parameter PID & channel aktif
 *   STOP                  -> Hentikan motor & reset status PID
 *   PWM <0-255>           -> Uji Open-Loop konstan (reset t_ms = 0)
 *   LIN                   -> Uji Linearitas Open-Loop otomatis (10,25,50,75,100%)
 *   PID <setpoint_rpm>    -> Uji Closed-Loop PID (default 120 RPM, reset t_ms = 0)
 *   GAIN <kp> <ki> <kd>   -> Ubah gain PID secara langsung (tanpa re-upload)
 *   MOTOR <0-4>           -> 0 = semua 4 motor, 1..4 = hanya motor kanal M1..M4
 *   LOG <0|1>             -> Matikan (0) / aktifkan (1) output CSV 50 Hz
 */

#include <AFMotor.h>
#include <string.h>
#include <stdlib.h>

// -----------------------------------------------------------------------------
// 1. KONFIGURASI HARDWARE & KONSTANTA SISTEM
// -----------------------------------------------------------------------------
AF_DCMotor motor1(1);
AF_DCMotor motor2(2);
AF_DCMotor motor3(3);
AF_DCMotor motor4(4);

const byte ENCODER_PIN   = 2;       // Pin interupsi eksternal Arduino Uno (D2)
const float SLOTS_PER_REV = 20.0f;  // Jumlah celah pada cakram encoder optik

// Konstanta kontroler (disamakan dengan model simulasi MATLAB/Python)
const unsigned long TA_MS  = 20UL;        // Periode sampling Ta = 0.02 s (50 Hz)
const float TA_SEC         = 0.02f;
const float V_MIN_EFF      = 0.0f;
const float V_MAX_EFF      = 6.0f;        // 2S 18650 (7.4V) - drop L293D (~1.4V)

// Filter & proteksi encoder optik LM393
const unsigned long MIN_PULSE_PERIOD_US = 3000UL;    // Debounce (<3 ms = >1000 RPM)
const unsigned long STOP_TIMEOUT_US     = 250000UL;  // Anggap 0 RPM jika >250 ms tanpa pulsa
const float EMA_ALPHA                   = 0.35f;     // Koefisien filter EMA RPM

// -----------------------------------------------------------------------------
// 2. VARIABEL GLOBAL & ISR ENCODER
// -----------------------------------------------------------------------------
enum ControlMode {
  MODE_IDLE = 0,
  MODE_OPEN_LOOP = 1,
  MODE_PID = 2,
  MODE_LINEARITY = 3
};

ControlMode currentMode = MODE_IDLE;
byte activeMotor        = 0;      // 0 = M1..M4 bersama; 1..4 = kanal tunggal
bool loggingEnabled     = true;

// Variabel bersama ISR (wajib volatile)
volatile unsigned long isrLastPulseUs  = 0;
volatile unsigned long isrLastPeriodUs = 0;
volatile unsigned long isrPulseCount   = 0;

// Parameter PID (nilai awal = Variasi 5 PID Optimal hasil simulasi Tahap 1)
float kp = 0.08f;
float ki = 0.65f;
float kd = 0.001f;

float setpointRpm = 120.0f;
int openLoopPwm   = 0;

// State internal PID & filter
float filtRpm      = 0.0f;
float prevFiltRpm  = 0.0f;
float integralSum  = 0.0f;
float lastOutputV  = 0.0f;
int lastOutputPwm  = 0;

unsigned long testStartMs  = 0;
unsigned long lastSampleMs = 0;

// State untuk sweep linearitas otomatis (LIN)
const int LIN_PWM_LEVELS[5]  = {26, 64, 128, 191, 255};  // ~10%, 25%, 50%, 75%, 100%
const byte LIN_DUTY_PCT[5]   = {10, 25, 50, 75, 100};
const unsigned long LIN_STEP_MS   = 4000UL;  // 4 detik per level
const unsigned long LIN_SETTLE_MS = 2000UL;  // Rata-rata diambil pada 2 detik terakhir
byte linStepIdx       = 0;
unsigned long linStepStartMs = 0;
double linRpmAccum    = 0.0;
int linSampleCount    = 0;

// Buffer penerima perintah Serial (tanpa String agar bebas fragmentasi RAM)
const byte CMD_BUF_SIZE = 64;
char cmdBuf[CMD_BUF_SIZE];
byte cmdIdx = 0;

// -----------------------------------------------------------------------------
// 3. INTERRUPT SERVICE ROUTINE (ENCODER PIN D2)
// -----------------------------------------------------------------------------
void isrEncoder() {
  unsigned long nowUs = micros();
  if (isrLastPulseUs == 0) {
    isrLastPulseUs = nowUs;
    isrPulseCount++;
    return;
  }

  unsigned long dtUs = nowUs - isrLastPulseUs;
  if (dtUs >= MIN_PULSE_PERIOD_US) {
    isrLastPeriodUs = dtUs;
    isrLastPulseUs  = nowUs;
    isrPulseCount++;
  }
}

// -----------------------------------------------------------------------------
// 4. UTILITAS AKTUATOR & PENGUKURAN RPM
// -----------------------------------------------------------------------------
void applyMotorPwm(int pwm) {
  if (pwm < 0) pwm = 0;
  if (pwm > 255) pwm = 255;
  lastOutputPwm = pwm;

  if (pwm == 0) {
    motor1.setSpeed(0); motor1.run(RELEASE);
    motor2.setSpeed(0); motor2.run(RELEASE);
    motor3.setSpeed(0); motor3.run(RELEASE);
    motor4.setSpeed(0); motor4.run(RELEASE);
    return;
  }

  if (activeMotor == 0 || activeMotor == 1) { motor1.setSpeed(pwm); motor1.run(FORWARD); }
  else { motor1.setSpeed(0); motor1.run(RELEASE); }

  if (activeMotor == 0 || activeMotor == 2) { motor2.setSpeed(pwm); motor2.run(FORWARD); }
  else { motor2.setSpeed(0); motor2.run(RELEASE); }

  if (activeMotor == 0 || activeMotor == 3) { motor3.setSpeed(pwm); motor3.run(FORWARD); }
  else { motor3.setSpeed(0); motor3.run(RELEASE); }

  if (activeMotor == 0 || activeMotor == 4) { motor4.setSpeed(pwm); motor4.run(FORWARD); }
  else { motor4.setSpeed(0); motor4.run(RELEASE); }
}

void resetPidAndEncoder() {
  noInterrupts();
  isrLastPulseUs  = 0;
  isrLastPeriodUs = 0;
  isrPulseCount   = 0;
  interrupts();

  filtRpm     = 0.0f;
  prevFiltRpm = 0.0f;
  integralSum = 0.0f;
  lastOutputV = 0.0f;
  applyMotorPwm(0);
}

float readEncoderRpm() {
  unsigned long lastPulseUs;
  unsigned long periodUs;

  noInterrupts();
  lastPulseUs = isrLastPulseUs;
  periodUs    = isrLastPeriodUs;
  interrupts();

  if (lastPulseUs == 0 || periodUs == 0) {
    return 0.0f;
  }

  unsigned long elapsedUs = micros() - lastPulseUs;
  if (elapsedUs > STOP_TIMEOUT_US) {
    return 0.0f;
  }

  // Gunakan selang terbesar agar perlambatan langsung terdeteksi sebelum pulsa berikutnya
  unsigned long effectivePeriodUs = (elapsedUs > periodUs) ? elapsedUs : periodUs;
  float rpm = 60000000.0f / (SLOTS_PER_REV * (float)effectivePeriodUs);
  return rpm;
}

int voltsToPwm(float v) {
  if (v <= V_MIN_EFF) return 0;
  if (v >= V_MAX_EFF) return 255;
  return (int)((v / V_MAX_EFF) * 255.0f + 0.5f);
}

void printCsvHeader() {
  Serial.println(F("time_ms,mode,setpoint_rpm,raw_rpm,filt_rpm,u_volts,pwm"));
}

void printHelp() {
  Serial.println(F("\n=== PERINTAH FIRMWARE PID MOTOR TT ==="));
  Serial.println(F("  HELP                : Tampilkan bantuan"));
  Serial.println(F("  INFO                : Lihat parameter aktif"));
  Serial.println(F("  STOP                : Hentikan motor & reset PID"));
  Serial.println(F("  PWM <0-255>         : Uji Open-Loop konstan"));
  Serial.println(F("  LIN                 : Uji Linearitas 10/25/50/75/100%"));
  Serial.println(F("  PID <rpm>           : Uji Closed-Loop PID (mis. PID 120)"));
  Serial.println(F("  GAIN <kp> <ki> <kd> : Ubah gain (mis. GAIN 0.08 0.65 0.001)"));
  Serial.println(F("  MOTOR <0-4>         : 0=Semua, 1..4=M1..M4"));
  Serial.println(F("  LOG <0|1>           : Matikan/nyalakan output CSV"));
}

void printInfo() {
  Serial.print(F("# INFO motor=")); Serial.print(activeMotor);
  Serial.print(F(" kp="));         Serial.print(kp, 4);
  Serial.print(F(" ki="));         Serial.print(ki, 4);
  Serial.print(F(" kd="));         Serial.print(kd, 4);
  Serial.print(F(" sp="));         Serial.print(setpointRpm, 1);
  Serial.print(F(" log="));        Serial.println(loggingEnabled ? 1 : 0);
}

// -----------------------------------------------------------------------------
// 5. PARSER PERINTAH SERIAL
// -----------------------------------------------------------------------------
void handleCommand(char* line) {
  char* cmd = strtok(line, " \t\r\n");
  if (cmd == NULL) return;

  if (strcasecmp(cmd, "HELP") == 0) {
    printHelp();
  } else if (strcasecmp(cmd, "INFO") == 0) {
    printInfo();
  } else if (strcasecmp(cmd, "STOP") == 0) {
    currentMode = MODE_IDLE;
    resetPidAndEncoder();
    Serial.println(F("# STOPPED"));
  } else if (strcasecmp(cmd, "PWM") == 0) {
    char* arg = strtok(NULL, " \t\r\n");
    int val = (arg != NULL) ? atoi(arg) : 153;
    if (val < 0) val = 0;
    if (val > 255) val = 255;

    resetPidAndEncoder();
    openLoopPwm = val;
    lastOutputV = ((float)val / 255.0f) * V_MAX_EFF;
    currentMode = MODE_OPEN_LOOP;
    testStartMs = millis();
    lastSampleMs = testStartMs;
    applyMotorPwm(openLoopPwm);

    Serial.print(F("# START OPEN_LOOP pwm="));
    Serial.println(openLoopPwm);
    if (loggingEnabled) printCsvHeader();
  } else if (strcasecmp(cmd, "LIN") == 0) {
    resetPidAndEncoder();
    linStepIdx     = 0;
    linRpmAccum    = 0.0;
    linSampleCount = 0;
    currentMode    = MODE_LINEARITY;
    testStartMs    = millis();
    linStepStartMs = testStartMs;
    lastSampleMs   = testStartMs;
    openLoopPwm    = LIN_PWM_LEVELS[0];
    lastOutputV    = ((float)openLoopPwm / 255.0f) * V_MAX_EFF;
    applyMotorPwm(openLoopPwm);

    Serial.println(F("# START LINEARITY_SWEEP (10,25,50,75,100%)"));
    Serial.println(F("# LIN_HEADER: duty_pct,pwm,v_eff_est,avg_rpm"));
  } else if (strcasecmp(cmd, "PID") == 0) {
    char* arg = strtok(NULL, " \t\r\n");
    if (arg != NULL) {
      float sp = (float)atof(arg);
      if (sp >= 0.0f && sp <= 300.0f) {
        setpointRpm = sp;
      }
    }
    resetPidAndEncoder();
    currentMode  = MODE_PID;
    testStartMs  = millis();
    lastSampleMs = testStartMs;

    Serial.print(F("# START PID sp=")); Serial.print(setpointRpm, 1);
    Serial.print(F(" kp="));            Serial.print(kp, 4);
    Serial.print(F(" ki="));            Serial.print(ki, 4);
    Serial.print(F(" kd="));            Serial.println(kd, 4);
    if (loggingEnabled) printCsvHeader();
  } else if (strcasecmp(cmd, "GAIN") == 0) {
    char* a1 = strtok(NULL, " ,\t\r\n");
    char* a2 = strtok(NULL, " ,\t\r\n");
    char* a3 = strtok(NULL, " ,\t\r\n");
    if (a1 != NULL && a2 != NULL && a3 != NULL) {
      kp = (float)atof(a1);
      ki = (float)atof(a2);
      kd = (float)atof(a3);
      Serial.print(F("# GAIN UPDATED kp=")); Serial.print(kp, 4);
      Serial.print(F(" ki="));               Serial.print(ki, 4);
      Serial.print(F(" kd="));               Serial.println(kd, 4);
    } else {
      Serial.println(F("# ERR: Format GAIN <kp> <ki> <kd>"));
    }
  } else if (strcasecmp(cmd, "MOTOR") == 0) {
    char* arg = strtok(NULL, " \t\r\n");
    int ch = (arg != NULL) ? atoi(arg) : 0;
    if (ch >= 0 && ch <= 4) {
      activeMotor = (byte)ch;
      Serial.print(F("# ACTIVE_MOTOR="));
      Serial.println(activeMotor);
    } else {
      Serial.println(F("# ERR: MOTOR harus 0..4"));
    }
  } else if (strcasecmp(cmd, "LOG") == 0) {
    char* arg = strtok(NULL, " \t\r\n");
    loggingEnabled = (arg != NULL && atoi(arg) != 0);
    Serial.print(F("# LOG="));
    Serial.println(loggingEnabled ? 1 : 0);
  } else {
    Serial.print(F("# ERR: Perintah tidak dikenal: "));
    Serial.println(cmd);
  }
}

void pollSerialCommands() {
  while (Serial.available() > 0) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (cmdIdx > 0) {
        cmdBuf[cmdIdx] = '\0';
        handleCommand(cmdBuf);
        cmdIdx = 0;
      }
    } else if (cmdIdx < CMD_BUF_SIZE - 1) {
      cmdBuf[cmdIdx++] = ch;
    } else {
      cmdIdx = 0;  // Reset jika overflow
      Serial.println(F("# ERR: Command buffer overflow"));
    }
  }
}

// -----------------------------------------------------------------------------
// 6. SETUP & LOOP UTAMA (50 Hz FIXED TIMESTEP)
// -----------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  pinMode(ENCODER_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENCODER_PIN), isrEncoder, RISING);

  resetPidAndEncoder();
  lastSampleMs = millis();

  Serial.println(F("# Firmware PID Motor DC TT Siap (115200 baud)."));
  printHelp();
  printInfo();
}

void loop() {
  pollSerialCommands();

  unsigned long nowMs = millis();
  if ((nowMs - lastSampleMs) < TA_MS) {
    return;
  }
  lastSampleMs += TA_MS;

  if (currentMode == MODE_IDLE) {
    return;
  }

  float rawRpm = readEncoderRpm();
  filtRpm = EMA_ALPHA * rawRpm + (1.0f - EMA_ALPHA) * filtRpm;

  if (currentMode == MODE_PID) {
    float error  = setpointRpm - filtRpm;
    float pTerm  = kp * error;
    float iCand  = integralSum + ki * TA_SEC * error;
    // Turunan pada pengukuran (menghindari derivative kick saat setpoint step)
    float dTerm  = -kd * (filtRpm - prevFiltRpm) / TA_SEC;
    float uUnsat = pTerm + iCand + dTerm;

    // Clamping anti-windup (sama dengan implementasi simulasi Tahap 1)
    if (uUnsat > V_MAX_EFF && error > 0.0f) {
      float cap = V_MAX_EFF - pTerm - dTerm;
      float keep = (integralSum > cap) ? integralSum : cap;
      integralSum = (iCand < keep) ? iCand : keep;
    } else if (uUnsat < V_MIN_EFF && error < 0.0f) {
      float cap = V_MIN_EFF - pTerm - dTerm;
      float keep = (integralSum < cap) ? integralSum : cap;
      integralSum = (iCand > keep) ? iCand : keep;
    } else {
      integralSum = iCand;
    }

    float uOut = uUnsat;
    if (uOut > V_MAX_EFF) uOut = V_MAX_EFF;
    if (uOut < V_MIN_EFF) uOut = V_MIN_EFF;

    lastOutputV = uOut;
    applyMotorPwm(voltsToPwm(uOut));
    prevFiltRpm = filtRpm;
  } else if (currentMode == MODE_OPEN_LOOP) {
    applyMotorPwm(openLoopPwm);
  } else if (currentMode == MODE_LINEARITY) {
    unsigned long stepElapsed = nowMs - linStepStartMs;
    if (stepElapsed >= LIN_SETTLE_MS) {
      linRpmAccum += filtRpm;
      linSampleCount++;
    }

    if (stepElapsed >= LIN_STEP_MS) {
      float avgRpm = (linSampleCount > 0) ? (float)(linRpmAccum / linSampleCount) : 0.0f;
      Serial.print(F("# LIN_RESULT,"));
      Serial.print(LIN_DUTY_PCT[linStepIdx]); Serial.print(',');
      Serial.print(LIN_PWM_LEVELS[linStepIdx]); Serial.print(',');
      Serial.print(lastOutputV, 2); Serial.print(',');
      Serial.println(avgRpm, 2);

      linStepIdx++;
      if (linStepIdx >= 5) {
        currentMode = MODE_IDLE;
        resetPidAndEncoder();
        Serial.println(F("# LINEARITY_SWEEP_DONE"));
        return;
      }

      linStepStartMs = nowMs;
      linRpmAccum    = 0.0;
      linSampleCount = 0;
      openLoopPwm    = LIN_PWM_LEVELS[linStepIdx];
      lastOutputV    = ((float)openLoopPwm / 255.0f) * V_MAX_EFF;
      applyMotorPwm(openLoopPwm);
    }
    return;
  }

  if (loggingEnabled) {
    unsigned long tRelMs = nowMs - testStartMs;
    float spOut = (currentMode == MODE_PID) ? setpointRpm : 0.0f;
    Serial.print(tRelMs);             Serial.print(',');
    Serial.print((int)currentMode);   Serial.print(',');
    Serial.print(spOut, 1);           Serial.print(',');
    Serial.print(rawRpm, 2);          Serial.print(',');
    Serial.print(filtRpm, 2);         Serial.print(',');
    Serial.print(lastOutputV, 3);     Serial.print(',');
    Serial.println(lastOutputPwm);
  }
}
