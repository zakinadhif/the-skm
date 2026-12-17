#include <SoftwareSerial.h>
#include <QMC5883LCompass.h>
#include <AFMotor.h>

#define BUFFER_SIZE 64
#define EVENT_QUEUE_MAX 10
#define PATHWAY_MAX 10

SoftwareSerial blu(A1, A0);
QMC5883LCompass compass;
AF_DCMotor motor1(1);
AF_DCMotor motor2(2);
AF_DCMotor motor3(3);
AF_DCMotor motor4(4);

const byte encoderSensorPin = 2;
const float stepCount = 20.00;
const float wheelDiameter = 66.10;
volatile int counter = 0;

// Ultrasonic
const int trigPin = A2;
const int echoPin = A3;

float distance;
long duration;
const float maxObstacleDistance = 50.00;
bool obstacleInDistance = false;

struct Event {
  enum EventType {
    CmdHalt,
    CmdListen,
    CmdTest,
    CmdReset
  };

  EventType type;
};

template<typename T, size_t N>
class CircularQueue {
private:
  T queue[N];
  int head = 0;   // Points to the next element to dequeue
  int tail = 0;   // Points to the next free slot for enqueue
  int count = 0;  // Number of elements in the queue

public:
  bool enqueue(const T& item) {
    if (count == N) {
      // Queue is full
      return false;
    }
    queue[tail] = item;
    tail = (tail + 1) % N;
    count++;
    return true;
  }

  bool dequeue(T& item) {
    if (count == 0) {
      // Queue is empty
      return false;
    }
    item = queue[head];
    head = (head + 1) % N;
    count--;
    return true;
  }

  bool dequeue() {
    if (count == 0) {
      // Queue is empty
      return false;
    }
    head = (head + 1) % N;
    count--;
    return true;
  }

  bool peek(T& item) const {
    if (count == 0) {
      return false;
    }

    item = queue[head];
    return true;
  }

  bool at(size_t index, T& item) const {
    if (index >= count) {
      return false;  // Index out of bounds
    }
    size_t actualIndex = (head + index) % N;
    item = queue[actualIndex];
    return true;
  }

  int size() const {
    return count;
  }

  bool pop() {
    if (count == 0) {
      return false;
    }

    tail = (tail - 1 + N) % N;
    count--;

    return true;
  }

  void clear() {
    head = 0;
    tail = 0;
    count = 0;
  }

  bool isEmpty() const {
    return count == 0;
  }

  bool isFull() const {
    return count == N;
  }
};

CircularQueue<Event, EVENT_QUEUE_MAX> eventQueue;

struct Routine {
  const char* name;
  void (*init)();
  void (*execute)();
  void (*destruct)();
};

void jumpRoutine(const Routine& routine);

extern Routine listenRoutine;
extern Routine haltRoutine;

struct Pathway {
  enum PathType {
    LINEAR = 'L',
    ROTATIONAL = 'R',
    HEAD_TO = 'H'
  };

  PathType type;

  union {
    int distance;
    int azimuth;
  };
};

CircularQueue<Pathway, PATHWAY_MAX> pathways;

enum MotionState { IDLE,
                   MOVING_FORWARD,
                   MOVING_REVERSE,
                   SPINNING_LEFT,
                   SPINNING_RIGHT };
MotionState motionState = IDLE;
int defaultMotorSpeed = 190;
int _motorSpeed = 0;

int compassTolerance = 5;

void setMotorSpeed(int motorSpeed) {
  _motorSpeed = motorSpeed;

  motor1.setSpeed(_motorSpeed);
  motor2.setSpeed(_motorSpeed);
  motor3.setSpeed(_motorSpeed);
  motor4.setSpeed(_motorSpeed);
}

void stopMove() {
  setMotorSpeed(0);
  motor1.run(RELEASE);
  motor2.run(RELEASE);
  motor3.run(RELEASE);
  motor4.run(RELEASE);

  motionState = IDLE;
}

void startMove(MotionState newState, int mspeed) {
  motionState = newState;

  switch (newState) {
    case MOVING_FORWARD:
      setMotorSpeed(mspeed);
      motor1.run(FORWARD);
      motor2.run(FORWARD);
      motor3.run(FORWARD);
      motor4.run(FORWARD);
      break;

    case MOVING_REVERSE:
      setMotorSpeed(mspeed);
      motor1.run(BACKWARD);
      motor2.run(BACKWARD);
      motor3.run(BACKWARD);
      motor4.run(BACKWARD);
      break;

    case SPINNING_LEFT:
      setMotorSpeed(mspeed);
      motor1.run(FORWARD);
      motor2.run(FORWARD);
      motor3.run(BACKWARD);
      motor4.run(BACKWARD);
      break;

    case SPINNING_RIGHT:
      setMotorSpeed(mspeed);
      motor1.run(BACKWARD);
      motor2.run(BACKWARD);
      motor3.run(FORWARD);
      motor4.run(FORWARD);
      break;

    default:
      stopMove();
      break;
  }
}

Routine listenRoutine{
  .name = "LISTEN",
  .init = [] {
    Serial.println("[Listen Routine]");
  },

  .execute = [] {
    Event event;
    while (eventQueue.dequeue(event)) {
      switch (event.type) {
        case Event::CmdTest:
          Serial.println("Testing...");
          blu.println("Testing...");

          blu.println("Motor 1...");
          motor1.setSpeed(defaultMotorSpeed);
          motor1.run(FORWARD);
          delay(1000);
          motor1.setSpeed(0);
          motor1.run(RELEASE);

          blu.println("Motor 2...");
          motor2.setSpeed(defaultMotorSpeed);
          motor2.run(FORWARD);
          delay(1000);
          motor2.setSpeed(0);
          motor2.run(RELEASE);

          blu.println("Motor 3...");
          motor3.setSpeed(defaultMotorSpeed);
          motor3.run(FORWARD);
          delay(1000);
          motor3.setSpeed(0);
          motor3.run(RELEASE);

          blu.println("Motor 4...");
          motor4.setSpeed(defaultMotorSpeed);
          motor4.run(FORWARD);
          delay(1000);
          motor4.setSpeed(0);
          motor4.run(RELEASE);

          Serial.println("Testing Done");
          blu.println("Testing Done");

          break;
        case Event::CmdHalt:
          Serial.println("Switching to halt state...");
          return jumpRoutine(haltRoutine);
      }
    }

    static unsigned long previousMillis = 0;
    unsigned long currentMillis = millis();
    if (currentMillis - previousMillis > 200) { // 5 hz obstacle avoidance detection 
      digitalWrite(trigPin, LOW);
      delayMicroseconds(2);
      digitalWrite(trigPin, HIGH);
      delayMicroseconds(10);
      digitalWrite(trigPin, LOW);

      duration = pulseIn(echoPin, HIGH, 10000); // 10ms timeout
      distance = (duration*.0343)/2;

      if (distance > 0 && distance < maxObstacleDistance) {
        obstacleInDistance = true;
      } else {
        obstacleInDistance = false;
      }

      previousMillis = currentMillis;
    }

    // Return early if no pathway is waiting
    Pathway pathway;
    if (!pathways.peek(pathway)) {
      return;
    }

    // Check if target has been achieved!
    if (pathway.type == Pathway::LINEAR || pathway.type == Pathway::ROTATIONAL) {
      if (counter > abs(pathway.distance)) {
        stopMove();
        pathways.dequeue();
        counter = 0;
        return;
      }
    } else if (pathway.type == Pathway::HEAD_TO) {

      compass.read();
      int azimuth = compass.getAzimuth();
      int setpoint = pathway.azimuth;
      int error = setpoint - azimuth;

      if (error > 180) error -= 360;
      if (error < -180) error += 360;

      if (error > compassTolerance) {
        startMove(SPINNING_LEFT, defaultMotorSpeed);
      } else if (error < -compassTolerance) {
        startMove(SPINNING_RIGHT, defaultMotorSpeed);
      } else {
        stopMove();
        pathways.dequeue();
        counter = 0;
        return;
      }
    }

    if (
      obstacleInDistance
      && pathway.type == Pathway::LINEAR
      && pathway.distance > 0
    ) {
      stopMove();
      return;
    }

    if (motionState == IDLE) {
      if (pathway.type == Pathway::LINEAR) {
        bool forward = pathway.distance > 0;

        if (forward) {
          startMove(MOVING_FORWARD, defaultMotorSpeed);
        } else {
          startMove(MOVING_REVERSE, defaultMotorSpeed);
        }
      } else if (pathway.type == Pathway::ROTATIONAL) {
        bool ccw = pathway.distance > 0;

        if (ccw) {
          startMove(SPINNING_LEFT, defaultMotorSpeed);
        } else {
          startMove(SPINNING_RIGHT, defaultMotorSpeed);
        }
      }
    }
  },

  .destruct = [] {
    stopMove();
  },
};

Routine haltRoutine{
  .name = "HALT",
  .init = [] {
    Serial.println("[Halt Routine]");
  },

  .execute = [] {
    Event event;
    while (eventQueue.dequeue(event)) {
      switch (event.type) {
        case Event::CmdListen:
          Serial.println("Jumping to listen routine...");
          return jumpRoutine(listenRoutine);
        case Event::CmdReset:
          counter = 0;
          break;
      }
    }
  },

  .destruct = [] {}
};

Routine* routine = &haltRoutine;

void jumpRoutine(const Routine& newRoutine) {
  routine->destruct();
  routine = &newRoutine;
  routine->init();
}

void ISR_count() {
  counter++;
}

int cmToSteps(float cm) {
  int result;                                         // Final calculation result
  float circumference = (wheelDiameter * 3.14) / 10;  // Calculate wheel circumference in cm
  float cm_step = circumference / stepCount;          // CM per Step

  float f_result = cm / cm_step;  // Calculate result as a float
  result = (int)f_result;         // Convert to an integer (note this is NOT rounded)

  return result;  // End and return result
}

char buffer[BUFFER_SIZE];  // Buffer to store incoming data
int bufferIndex = 0;

void processPathConfigCommand(const char* buf) {
  enum ParseState {
    WAIT_KEYWORD,
    PARSE_TYPE,
    PARSE_AMOUNT,
    PARSE_UNIT,
    PARSE_HEADING,
    COMPLETE,
    ERROR
  };

  ParseState state = WAIT_KEYWORD;
  char* token = strtok(buf, " ");

  Pathway pathway;
  bool push = false;
  bool inCm = false;

  while (token != NULL) {
    switch (state) {
      case WAIT_KEYWORD:
      {
        if (strcmp(token, "POP") == 0) {
          pathways.pop();
          state = COMPLETE;
        } else if (strcmp(token, "CLEAR") == 0) {
          pathways.clear();
          state = COMPLETE;
        } else if (strcmp(token, "PUSH") == 0) {
          push = true;
          state = PARSE_TYPE;
        } else {
          blu.println("E: Invalid keyword");
          state = ERROR;
        }
        break;
      }
      case PARSE_TYPE:
      {
        switch (*token) {
          case 'L':
            pathway.type = Pathway::LINEAR;
            state = PARSE_UNIT;
            break;
          case 'R':
            pathway.type = Pathway::ROTATIONAL;
            state = PARSE_UNIT;
            break;
          case 'H':
            pathway.type = Pathway::HEAD_TO;
            state = PARSE_HEADING;
            break;
          default:
            blu.println("E: Invalid movement type");
            state = ERROR;
        }
        break;
      }
      case PARSE_UNIT:
      {
        if (strcmp(token, "CM") == 0) {
          inCm = true;
        }
        state = PARSE_AMOUNT;
        break;
      }
      case PARSE_AMOUNT:
      {
        if (inCm) {
          float distanceCm = atof(token);
          pathway.distance = cmToSteps(distanceCm);
        } else {
          pathway.distance = atoi(token);
        }
        state = COMPLETE;
        break;
      }
      case PARSE_HEADING:
      {
        if (isAlpha(*token)) {
          char heading = *token;

          switch(heading) {
            case 'N':
              pathway.azimuth = 0;
              state = COMPLETE;
              break;
            case 'E':
              pathway.azimuth = 90;
              state = COMPLETE;
              break;
            case 'S':
              pathway.azimuth = 180;
              state = COMPLETE;
              break;
            case 'W':
              pathway.azimuth = -90;
              state = COMPLETE;
              break;
            default:
              blu.println("E: Invalid direction");
              state = ERROR;
              break;
          }
        } else {
          pathway.azimuth = atoi(token);
          state = COMPLETE;
        }
        break;
      }
      case COMPLETE:
      {
        blu.println("E: Excessive input!");
        state = ERROR;
        break;
      }
      case ERROR:
      {
        blu.println("E: Parsing failed.");
        return;
      }
    }

    token = strtok(NULL, ",");
  }

  if (state == COMPLETE) {
    if (push) {
      if (pathways.isFull()) {
        blu.println("E: Pathway data full!");
        return;
      }

      pathways.enqueue(pathway);
    }
  } else {
    blu.println("E: Parsing incomplete!");
  }
}

void calibrateCompass() {
  blu.println("Calibration in 3 seconds.");
  delay(3000);

  blu.println("Keep moving your sensor...");
  compass.calibrate();

  blu.print("offsets(");
  blu.print(compass.getCalibrationOffset(0));
  blu.print(", ");
  blu.print(compass.getCalibrationOffset(1));
  blu.print(", ");
  blu.print(compass.getCalibrationOffset(2));
  blu.println(");");
  blu.print("scales(");
  blu.print(compass.getCalibrationScale(0));
  blu.print(", ");
  blu.print(compass.getCalibrationScale(1));
  blu.print(", ");
  blu.print(compass.getCalibrationScale(2));
  blu.println(");");
}

void processCommand(const char* buf) {
  if (strcmp(buf, "HALT") == 0) {
    eventQueue.enqueue(Event{ Event::CmdHalt });
  } else if (strcmp(buf, "LISTEN") == 0) {
    eventQueue.enqueue(Event{ Event::CmdListen });
  } else if (strcmp(buf, "RESET") == 0) {
    eventQueue.enqueue(Event{ Event::CmdReset });
  } else if (strcmp(buf, "TEST") == 0) {
    eventQueue.enqueue(Event{ Event::CmdTest });
  } else if (strcmp(buf, "CALIBRATE") == 0) {
    calibrateCompass();
  } else if (
    strncmp(buf, "PUSH", 4) == 0
    || strncmp(buf, "POP", 3) == 0
    || strncmp(buf, "CLEAR", 5) == 0) {
    processPathConfigCommand(buf);
  } else if (strncmp(buf, "SET_SPEED ", strlen("SET_SPEED ")) == 0) {
    const char* number_part = buf + strlen("SET_SPEED ");

    int mspeed = atoi(number_part);

    if (0 < mspeed && mspeed <= 255) {
      defaultMotorSpeed = mspeed;
    } else {
      blu.println("E: Invalid speed");
    }
  } else if (strncmp(buf, "SET_COMPASS_TOLERANCE ", strlen("SET_COMPASS_TOLERANCE ")) == 0) {
    const char* number_part = buf + strlen("SET_COMPASS_TOLERANCE ");

    int comptolerance = atoi(number_part);

    if (0 < comptolerance && comptolerance <= 20) {
      compassTolerance = comptolerance;
    } else {
      blu.println("E: Invalid value");
    }
  } else if (strcmp(buf, "DBG") == 0) {
    blu.print("Active Routine: ");
    blu.println(routine->name);

    compass.read();
    char direction[3];
    int azimuth = compass.getAzimuth();
    blu.print("Compass: ");
    blu.print(azimuth);
    blu.print(" ");
    blu.print(azimuth < 0 ? azimuth + 360 : azimuth);
    blu.println("°");

    compass.getDirection(direction, azimuth);

    blu.print("Direction: ");
    blu.print(direction[0]);
    blu.print(direction[1]);
    blu.println(direction[2]);

    blu.print("Step Counter: ");
    blu.println(counter);

    blu.print("Default Motor Speed: ");
    blu.println(defaultMotorSpeed);

    blu.print("HEAD_TO tolerance: ");
    blu.println(compassTolerance);

    blu.print("Obstructed: ");
    blu.println(obstacleInDistance);

    blu.print("Pathway Count: ");
    blu.println(pathways.size());

    for (int i = 0; i < pathways.size(); i++) {
      Pathway pathway;
      pathways.at(i, pathway);

      blu.print("Pathway #");
      blu.println(i);
      blu.print((char)pathway.type);
      blu.print(" ");
      if (pathway.type == Pathway::HEAD_TO) {
        blu.print(pathway.azimuth);
        blu.print(" ");
        blu.print(pathway.azimuth < 0 ? pathway.azimuth + 360 : pathway.azimuth);
        blu.print("° ");

        compass.getDirection(direction, pathway.azimuth);
        blu.print(direction[0]);
        blu.print(direction[1]);
        blu.println(direction[2]);
      } else {
        blu.println(pathway.distance);
      }
    }
  }
}

void setup() {
  Serial.begin(9600);
  blu.begin(9600);

  Serial.println("Initializing...");

  attachInterrupt(digitalPinToInterrupt(encoderSensorPin), ISR_count, RISING);

  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);

  compass.setMagneticDeclination(0, 31);
  compass.setCalibrationOffsets(-573.00, -1092.00, -157.00);
  compass.setCalibrationScales(0.92, 0.94, 1.19);
  compass.init();

  delay(500);

  Serial.println("Device ready!");

  routine->init();
}

void loop() {
  while (blu.available()) {
    char incomingChar = blu.read();

    if (incomingChar == ';') {
      buffer[bufferIndex] = '\0';
      Serial.print("Event reqistered: ");
      Serial.println(buffer);
      processCommand(buffer);
      bufferIndex = 0;
    } else if (bufferIndex < BUFFER_SIZE - 1) {
      if (incomingChar != '\n' && incomingChar != '\r') {
        buffer[bufferIndex++] = incomingChar;
      }
    } else {
      // Handle buffer overflow
      Serial.println("Buffer overflow!");
      bufferIndex = 0;  // Reset buffer
    }
  }

  routine->execute();
}
