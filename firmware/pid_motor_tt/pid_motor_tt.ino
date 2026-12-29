/*
 * Firmware Pengujian & Kendali Kecepatan PID Diskrit - Motor DC Gearbox TT (4WD)
 * Tugas Besar Sistem Kendali dan Mekanika (ACK3AAB3) - Tahap 2
 *
 * Pemetaan Hardware (sesuai v0.2 autocar.cpp):
 *   - Mikrokontroler : Arduino Uno R3 (ATmega328P, 16 MHz)
 *   - Driver Motor   : L293D Motor Driver Shield v1 (library AFMotor.h, M1..M4)
 *   - Sensor Encoder : Optocoupler LM393 (MH-Sensor-Series) pada pin D2 (RISING)
 *   - Cakram Encoder : 20 slot/putaran (stepCount = 20.0)
 *   - Bluetooth      : SoftwareSerial RX=A1, TX=A0 @ 9600 baud (HC-05/HC-06)
 *
 * Baud Rate Serial Monitor : 115200 baud (Line ending: Newline atau ';')
 * Baud Rate Bluetooth      : 9600 baud (Line ending: Newline atau ';')
 * Periode Sampling PID (Ta): 20 ms (50 Hz)
 *
 * Perintah Serial / Bluetooth:
 *   HELP                  -> Tampilkan daftar perintah
 *   INFO                  -> Tampilkan parameter PID, channel & status BT
 *   DBG                   -> Tampilkan snapshot diagnostik encoder/PID/BT
 *   STOP                  -> Hentikan motor & reset status PID
 *   PWM <0-255>           -> Uji Open-Loop konstan (reset t_ms = 0)
 *   LIN                   -> Uji Linearitas Open-Loop otomatis (10,25,50,75,100%)
 *   PID <setpoint_rpm>    -> Uji Closed-Loop PID (default 120 RPM, reset t_ms = 0)
 *   GAIN <kp> <ki> <kd>   -> Ubah gain PID secara langsung (tanpa re-upload)
 *   MOTOR <0-4>           -> 0 = semua 4 motor, 1..4 = hanya motor kanal M1..M4
 *   LOG <0|1>             -> Matikan (0) / aktifkan (1) output CSV 50 Hz
 *   BT <0|1> [ms]         -> Matikan (0) / aktifkan (1) output BT & interval CSV (ms)
 */

#include <AFMotor.h>
#include <SoftwareSerial.h>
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

// Konfigurasi Bluetooth (sesuai v0.2 autocar.cpp)
const byte BT_RX_PIN         = A1;      // Pin RX Arduino <- TX modul Bluetooth
const byte BT_TX_PIN         = A0;      // Pin TX Arduino -> RX modul Bluetooth
const unsigned long BT_BAUD  = 9600UL;  // Baud rate default HC-05/HC-06
SoftwareSerial blu(BT_RX_PIN, BT_TX_PIN);

// Konstanta kontroler (disamakan dengan model simulasi MATLAB/Python)
const unsigned long TA_MS  = 20UL;        // Periode sampling Ta = 0.02 s (50 Hz)
const float TA_SEC         = 0.02f;
const float V_MIN_EFF      = 0.0f;
const float V_MAX_EFF      = 6.0f;        // 2S 18650 (7.4V) - drop L293D (~1.4V)

// Ring buffer TX Bluetooth (non-blocking pacing agar loop PID 20 ms tidak molor)
const byte BT_TX_BUF_SIZE    = 128;     // Harus pangkat 2
const byte BT_TX_BUF_MASK    = BT_TX_BUF_SIZE - 1;
const byte BT_CSV_MIN_FREE   = 56;      // Ruang minimum buffer sebelum antre 1 baris CSV
const unsigned long BT_DEFAULT_INTERVAL_MS = 100UL;  // 10 Hz default untuk CSV via BT
const unsigned long BT_MIN_INTERVAL_MS     = 60UL;
const unsigned long BT_MAX_INTERVAL_MS     = 5000UL;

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

enum CmdSource {
  SRC_SERIAL = 0,
  SRC_BT = 1
};

ControlMode currentMode = MODE_IDLE;
byte activeMotor        = 0;      // 0 = M1..M4 bersama; 1..4 = kanal tunggal
bool loggingEnabled     = true;
bool btLogEnabled       = true;   // Mirror balasan & stream CSV terdesimasi via BT
byte btLogDivider       = (byte)(BT_DEFAULT_INTERVAL_MS / TA_MS);  // default 5 (100 ms / 10 Hz)
byte btLogTickCount     = 0;
unsigned long btDroppedFrames = 0;
CmdSource activeCmdSource = SRC_SERIAL;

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

// Buffer penerima perintah terpisah agar byte USB & BT tidak bercampur
const byte CMD_BUF_SIZE = 64;
char serialCmdBuf[CMD_BUF_SIZE];
byte serialCmdIdx = 0;
char btCmdBuf[CMD_BUF_SIZE];
byte btCmdIdx = 0;

// Ring buffer TX Bluetooth
uint8_t btTxBuf[BT_TX_BUF_SIZE];
byte btTxHead = 0;
byte btTxTail = 0;

byte btTxUsed() {
  return (byte)((btTxHead - btTxTail) & BT_TX_BUF_MASK);
}

byte btTxFree() {
  return (byte)((BT_TX_BUF_SIZE - 1) - btTxUsed());
}

void btFlushOneByte() {
  if (btTxHead != btTxTail) {
    blu.write(btTxBuf[btTxTail]);
    btTxTail = (byte)((btTxTail + 1) & BT_TX_BUF_MASK);
  }
}

void btEnqueueByte(uint8_t b, bool allowFlush) {
  byte nextHead = (byte)((btTxHead + 1) & BT_TX_BUF_MASK);
  if (nextHead == btTxTail) {
    if (allowFlush) {
      btFlushOneByte();
    } else {
      return;
    }
  }
  btTxBuf[btTxHead] = b;
  btTxHead = nextHead;
}

void pumpBluetoothTx(unsigned long nowMs) {
  if (btTxHead == btTxTail) {
    return;
  }
  // Jaga deadline tick PID 20 ms agar tidak molor karena tx SoftwareSerial (~1.04 ms/byte)
  if (currentMode != MODE_IDLE && (nowMs - lastSampleMs) > (TA_MS - 3UL)) {
    return;
  }
  btFlushOneByte();
}

// Subclass Print untuk output Bluetooth ter-buffer (menghindari batas snprintf %f pada AVR)
class BtBufferedPrint : public Print {
public:
  bool allowFlush;
  explicit BtBufferedPrint(bool flushOnFull) : allowFlush(flushOnFull) {}
  size_t write(uint8_t b) override {
    btEnqueueByte(b, allowFlush);
    return 1;
  }
};

// Subclass Print ganda untuk mengirim balasan ke Serial dan/atau Bluetooth sekaligus
class DualPrint : public Print {
public:
  bool toSerial;
  bool toBt;
  bool btFlush;
  DualPrint(bool serialOut, bool btOut, bool flushBtOnFull)
    : toSerial(serialOut), toBt(btOut), btFlush(flushBtOnFull) {}
  size_t write(uint8_t b) override {
    if (toSerial) {
      Serial.write(b);
    }
    if (toBt) {
      btEnqueueByte(b, btFlush);
    }
    return 1;
  }
};

BtBufferedPrint btOutNonBlocking(false);

// Deklarasi eksplisit setelah tipe user-defined (mencegah auto-prototype Arduino salah urut)
DualPrint makeReplyPrinter(CmdSource src);
const __FlashStringHelper* modeToStr(ControlMode m);
void printCsvHeader(Print& out);
void printCsvRow(Print& out, unsigned long tRelMs, ControlMode mode, float spOut,
                 float rawRpm, float filtRpmVal, float uVolts, int pwmVal);
void printHelp(Print& out);
void printInfo(Print& out);
void printDebug(Print& out);
void handleCommand(char* line, CmdSource src);
void pollStreamCommands(Stream& port, char* buf, byte& idx, CmdSource src);
void pollAllCommands();

DualPrint makeReplyPrinter(CmdSource src) {
  return DualPrint(true, (src == SRC_BT) || btLogEnabled, true);
}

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

const __FlashStringHelper* modeToStr(ControlMode m) {
  switch (m) {
    case MODE_OPEN_LOOP: return F("OPEN_LOOP");
    case MODE_PID:       return F("PID");
    case MODE_LINEARITY: return F("LINEARITY");
    default:             return F("IDLE");
  }
}

void printCsvHeader(Print& out) {
  out.println(F("time_ms,mode,setpoint_rpm,raw_rpm,filt_rpm,u_volts,pwm"));
}

void printCsvRow(Print& out, unsigned long tRelMs, ControlMode mode, float spOut,
                 float rawRpm, float filtRpmVal, float uVolts, int pwmVal) {
  out.print(tRelMs);       out.print(',');
  out.print((int)mode);    out.print(',');
  out.print(spOut, 1);     out.print(',');
  out.print(rawRpm, 2);    out.print(',');
  out.print(filtRpmVal, 2); out.print(',');
  out.print(uVolts, 3);    out.print(',');
  out.println(pwmVal);
}

void printHelp(Print& out) {
  out.println(F("\n=== PERINTAH FIRMWARE PID MOTOR TT ==="));
  out.println(F("  HELP                : Tampilkan bantuan"));
  out.println(F("  INFO                : Lihat parameter aktif"));
  out.println(F("  DBG                 : Snapshot diagnostik encoder/PID/BT"));
  out.println(F("  STOP                : Hentikan motor & reset PID"));
  out.println(F("  PWM <0-255>         : Uji Open-Loop konstan"));
  out.println(F("  LIN                 : Uji Linearitas 10/25/50/75/100%"));
  out.println(F("  PID <rpm>           : Uji Closed-Loop PID (mis. PID 120)"));
  out.println(F("  GAIN <kp> <ki> <kd> : Ubah gain (mis. GAIN 0.08 0.65 0.001)"));
  out.println(F("  MOTOR <0-4>         : 0=Semua, 1..4=M1..M4"));
  out.println(F("  LOG <0|1>           : Matikan/nyalakan output CSV"));
  out.println(F("  BT <0|1> [ms]       : Output BT & interval CSV (default 100 ms)"));
}

void printInfo(Print& out) {
  out.print(F("# INFO motor=")); out.print(activeMotor);
  out.print(F(" kp="));         out.print(kp, 4);
  out.print(F(" ki="));         out.print(ki, 4);
  out.print(F(" kd="));         out.print(kd, 4);
  out.print(F(" sp="));         out.print(setpointRpm, 1);
  out.print(F(" log="));        out.print(loggingEnabled ? 1 : 0);
  out.print(F(" bt="));         out.print(btLogEnabled ? 1 : 0);
  out.print(F(" bt_ms="));      out.println((unsigned long)btLogDivider * TA_MS);
}

void printDebug(Print& out) {
  unsigned long pulses;
  unsigned long periodUs;
  unsigned long lastPulseUs;
  noInterrupts();
  pulses      = isrPulseCount;
  periodUs    = isrLastPeriodUs;
  lastPulseUs = isrLastPulseUs;
  interrupts();

  unsigned long ageMs = (lastPulseUs > 0) ? ((micros() - lastPulseUs) / 1000UL) : 0UL;
  float rawRpmNow = readEncoderRpm();

  out.print(F("# DBG mode="));     out.print(modeToStr(currentMode));
  out.print(F(" motor="));         out.print(activeMotor);
  out.print(F(" up_ms="));         out.println(millis());

  out.print(F("# DBG enc_pulses=")); out.print(pulses);
  out.print(F(" period_us="));       out.print(periodUs);
  out.print(F(" age_ms="));          out.println(ageMs);

  out.print(F("# DBG raw_rpm="));  out.print(rawRpmNow, 2);
  out.print(F(" filt_rpm="));      out.print(filtRpm, 2);
  out.print(F(" sp="));            out.println(setpointRpm, 1);

  out.print(F("# DBG u_v="));      out.print(lastOutputV, 3);
  out.print(F(" pwm="));           out.print(lastOutputPwm);
  out.print(F(" integ="));         out.println(integralSum, 3);

  out.print(F("# DBG kp="));       out.print(kp, 4);
  out.print(F(" ki="));            out.print(ki, 4);
  out.print(F(" kd="));            out.println(kd, 4);

  out.print(F("# DBG log="));      out.print(loggingEnabled ? 1 : 0);
  out.print(F(" bt="));            out.print(btLogEnabled ? 1 : 0);
  out.print(F(" bt_ms="));         out.print((unsigned long)btLogDivider * TA_MS);
  out.print(F(" bt_drop="));       out.println(btDroppedFrames);
}

// -----------------------------------------------------------------------------
// 5. PARSER PERINTAH SERIAL & BLUETOOTH
// -----------------------------------------------------------------------------
void handleCommand(char* line, CmdSource src) {
  if (src == SRC_BT) {
    Serial.print(F("# BT_CMD: "));
    Serial.println(line);
  }

  DualPrint out = makeReplyPrinter(src);
  char* cmd = strtok(line, " \t\r\n");
  if (cmd == NULL) return;

  if (strcasecmp(cmd, "HELP") == 0) {
    printHelp(out);
  } else if (strcasecmp(cmd, "INFO") == 0) {
    printInfo(out);
  } else if (strcasecmp(cmd, "DBG") == 0) {
    printDebug(out);
  } else if (strcasecmp(cmd, "STOP") == 0) {
    currentMode = MODE_IDLE;
    resetPidAndEncoder();
    out.println(F("# STOPPED"));
  } else if (strcasecmp(cmd, "PWM") == 0) {
    char* arg = strtok(NULL, " \t\r\n");
    int val = (arg != NULL) ? atoi(arg) : 153;
    if (val < 0) val = 0;
    if (val > 255) val = 255;

    resetPidAndEncoder();
    openLoopPwm = val;
    lastOutputV = ((float)val / 255.0f) * V_MAX_EFF;
    currentMode = MODE_OPEN_LOOP;
    activeCmdSource = src;
    btLogTickCount = 0;
    testStartMs = millis();
    lastSampleMs = testStartMs;
    applyMotorPwm(openLoopPwm);

    out.print(F("# START OPEN_LOOP pwm="));
    out.println(openLoopPwm);
    if (loggingEnabled) {
      DualPrint hdrOut(true, btLogEnabled, true);
      printCsvHeader(hdrOut);
    }
  } else if (strcasecmp(cmd, "LIN") == 0) {
    resetPidAndEncoder();
    linStepIdx      = 0;
    linRpmAccum     = 0.0;
    linSampleCount  = 0;
    currentMode     = MODE_LINEARITY;
    activeCmdSource = src;
    testStartMs     = millis();
    linStepStartMs  = testStartMs;
    lastSampleMs    = testStartMs;
    openLoopPwm     = LIN_PWM_LEVELS[0];
    lastOutputV     = ((float)openLoopPwm / 255.0f) * V_MAX_EFF;
    applyMotorPwm(openLoopPwm);

    out.println(F("# START LINEARITY_SWEEP (10,25,50,75,100%)"));
    out.println(F("# LIN_HEADER: duty_pct,pwm,v_eff_est,avg_rpm"));
  } else if (strcasecmp(cmd, "PID") == 0) {
    char* arg = strtok(NULL, " \t\r\n");
    if (arg != NULL) {
      float sp = (float)atof(arg);
      if (sp >= 0.0f && sp <= 300.0f) {
        setpointRpm = sp;
      }
    }
    resetPidAndEncoder();
    currentMode     = MODE_PID;
    activeCmdSource = src;
    btLogTickCount  = 0;
    testStartMs     = millis();
    lastSampleMs    = testStartMs;

    out.print(F("# START PID sp=")); out.print(setpointRpm, 1);
    out.print(F(" kp="));            out.print(kp, 4);
    out.print(F(" ki="));            out.print(ki, 4);
    out.print(F(" kd="));            out.println(kd, 4);
    if (loggingEnabled) {
      DualPrint hdrOut(true, btLogEnabled, true);
      printCsvHeader(hdrOut);
    }
  } else if (strcasecmp(cmd, "GAIN") == 0) {
    char* a1 = strtok(NULL, " ,\t\r\n");
    char* a2 = strtok(NULL, " ,\t\r\n");
    char* a3 = strtok(NULL, " ,\t\r\n");
    if (a1 != NULL && a2 != NULL && a3 != NULL) {
      kp = (float)atof(a1);
      ki = (float)atof(a2);
      kd = (float)atof(a3);
      out.print(F("# GAIN UPDATED kp=")); out.print(kp, 4);
      out.print(F(" ki="));               out.print(ki, 4);
      out.print(F(" kd="));               out.println(kd, 4);
    } else {
      out.println(F("# ERR: Format GAIN <kp> <ki> <kd>"));
    }
  } else if (strcasecmp(cmd, "MOTOR") == 0) {
    char* arg = strtok(NULL, " \t\r\n");
    int ch = (arg != NULL) ? atoi(arg) : 0;
    if (ch >= 0 && ch <= 4) {
      activeMotor = (byte)ch;
      out.print(F("# ACTIVE_MOTOR="));
      out.println(activeMotor);
    } else {
      out.println(F("# ERR: MOTOR harus 0..4"));
    }
  } else if (strcasecmp(cmd, "LOG") == 0) {
    char* arg = strtok(NULL, " \t\r\n");
    loggingEnabled = (arg != NULL && atoi(arg) != 0);
    out.print(F("# LOG="));
    out.println(loggingEnabled ? 1 : 0);
  } else if (strcasecmp(cmd, "BT") == 0) {
    char* arg1 = strtok(NULL, " \t\r\n");
    if (arg1 == NULL) {
      out.println(F("# ERR: Format BT <0|1> [interval_ms]"));
    } else {
      btLogEnabled = (atoi(arg1) != 0);
      char* arg2 = strtok(NULL, " \t\r\n");
      if (arg2 != NULL) {
        long intervalMs = atol(arg2);
        if (intervalMs < (long)BT_MIN_INTERVAL_MS) intervalMs = (long)BT_MIN_INTERVAL_MS;
        if (intervalMs > (long)BT_MAX_INTERVAL_MS) intervalMs = (long)BT_MAX_INTERVAL_MS;
        byte div = (byte)(((unsigned long)intervalMs + (TA_MS / 2UL)) / TA_MS);
        btLogDivider = (div < 3) ? 3 : div;
        btLogTickCount = 0;
      }
      DualPrint confirmOut(true, true, true);
      confirmOut.print(F("# BT="));
      confirmOut.print(btLogEnabled ? 1 : 0);
      confirmOut.print(F(" bt_ms="));
      confirmOut.println((unsigned long)btLogDivider * TA_MS);
    }
  } else {
    out.print(F("# ERR: Perintah tidak dikenal: "));
    out.println(cmd);
  }
}

void pollStreamCommands(Stream& port, char* buf, byte& idx, CmdSource src) {
  while (port.available() > 0) {
    char ch = (char)port.read();
    if (ch == '\n' || ch == '\r' || ch == ';') {
      if (idx > 0) {
        buf[idx] = '\0';
        handleCommand(buf, src);
        idx = 0;
      }
    } else if (idx < CMD_BUF_SIZE - 1) {
      buf[idx++] = ch;
    } else {
      idx = 0;  // Reset jika overflow
      DualPrint out = makeReplyPrinter(src);
      out.println(F("# ERR: Command buffer overflow"));
    }
  }
}

void pollAllCommands() {
  pollStreamCommands(Serial, serialCmdBuf, serialCmdIdx, SRC_SERIAL);
  pollStreamCommands(blu, btCmdBuf, btCmdIdx, SRC_BT);
}

// -----------------------------------------------------------------------------
// 6. SETUP & LOOP UTAMA (50 Hz FIXED TIMESTEP)
// -----------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  blu.begin(BT_BAUD);
  pinMode(ENCODER_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENCODER_PIN), isrEncoder, RISING);

  resetPidAndEncoder();
  lastSampleMs = millis();

  DualPrint bootOut(true, true, true);
  bootOut.println(F("# Firmware PID Motor DC TT Siap (USB 115200 / BT 9600)."));
  printHelp(bootOut);
  printInfo(bootOut);
  // Motor masih diam saat setup(), aman untuk menguras banner startup ke Bluetooth
  while (btTxHead != btTxTail) {
    btFlushOneByte();
  }
}

void loop() {
  pollAllCommands();

  unsigned long nowMs = millis();
  pumpBluetoothTx(nowMs);

  if ((nowMs - lastSampleMs) < TA_MS) {
    return;
  }
  lastSampleMs += TA_MS;
  if ((nowMs - lastSampleMs) > (TA_MS * 5UL)) {
    lastSampleMs = nowMs;
  }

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
      DualPrint linOut = makeReplyPrinter(activeCmdSource);
      linOut.print(F("# LIN_RESULT,"));
      linOut.print(LIN_DUTY_PCT[linStepIdx]); linOut.print(',');
      linOut.print(LIN_PWM_LEVELS[linStepIdx]); linOut.print(',');
      linOut.print(lastOutputV, 2); linOut.print(',');
      linOut.println(avgRpm, 2);

      linStepIdx++;
      if (linStepIdx >= 5) {
        currentMode = MODE_IDLE;
        resetPidAndEncoder();
        linOut.println(F("# LINEARITY_SWEEP_DONE"));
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
    printCsvRow(Serial, tRelMs, currentMode, spOut, rawRpm, filtRpm, lastOutputV, lastOutputPwm);

    if (btLogEnabled) {
      if (btLogTickCount == 0) {
        if (btTxFree() >= BT_CSV_MIN_FREE) {
          printCsvRow(btOutNonBlocking, tRelMs, currentMode, spOut, rawRpm, filtRpm, lastOutputV, lastOutputPwm);
        } else {
          btDroppedFrames++;
        }
      }
      btLogTickCount++;
      if (btLogTickCount >= btLogDivider) {
        btLogTickCount = 0;
      }
    }
  }
}
