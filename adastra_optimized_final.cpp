#include <Arduino.h>
#include "ArduinoSTL.h"
#define pb push_back


enum State {
  LIFT,
  RETRACT,
  IDLE
};

class Point {
public:
  double pos;
  boolean isLocking;

  Point(double pos = -1, boolean isLocking = false) {
    this->pos = pos;
    this->isLocking = isLocking;
  }
};

class Trajectory {
public:
  std::vector<Point> points;
  int currentIndex;

  Trajectory(std::vector<Point> points) {
    this->points = points;
    this->currentIndex = 0;
  }

  Point getCurrentPoint() {
    if (currentIndex < points.size()) {
      return points[currentIndex];
    }
    return Point(-1, false); // Indicate that there are no more points
  }

  void nextPoint() {
    if (currentIndex < points.size()) {
      currentIndex++;
    }
  }

  bool isFinished() {
    return currentIndex >= points.size();
  }

  void reset() {
    currentIndex = 0;
  }
};

class Driver {
public:
  int in1, in2, ena, in3, in4, enb;
  int id;

  Driver(int in1, int in2, int ena, int in3, int in4, int enb, int id) {
    this->in1 = in1;
    this->in2 = in2;
    this->ena = ena;
    this->in3 = in3;
    this->in4 = in4;
    this->enb = enb;
    this->id = id;
    pinMode(in1, OUTPUT);
    pinMode(in2, OUTPUT);
    pinMode(ena, OUTPUT);
    pinMode(in3, OUTPUT);
    pinMode(in4, OUTPUT);
    pinMode(enb, OUTPUT);
  }
};

const double maxPos = 1023.0;
const double minPos = 0.0;
const double tolerance = 20.0;

class Actuator {
public:
  int IN1, IN2, ENA;
  Driver *driver;
  int potPin;
  State state;
  int outNum;
  Trajectory *trajectory;

  Actuator(Driver *driver, int potPin, int outNum, Trajectory *trajectory) {
    if (driver == NULL) {
      Serial.println("Driver cannot be null");
      return;
    }
    this->driver = driver;
    this->potPin = potPin;
    if (outNum == 1 || outNum == 2) {
      this->outNum = outNum;
    } else {
      Serial.println("Invalid OUT number. Must be 1 or 2");
      return;
    }
    this->IN1 = outNum == 1 ? driver->in1 : driver->in3;
    this->IN2 = outNum == 1 ? driver->in2 : driver->in4;
    this->ENA = outNum == 1 ? driver->ena : driver->enb;
    state = IDLE;
    this->trajectory = trajectory;
  }

  void setTrajectory(Trajectory *trajectory) {
    this->trajectory = trajectory;
  }

  bool reachedSetpoint(double tolerance) {
    int sensorValue = analogRead(potPin);
    double currentSetpoint = trajectory->getCurrentPoint().pos;
    return abs(currentSetpoint - sensorValue) <= tolerance;
  }
};

class PIDFController {
public:
  double kp, ki, kd, kf;
  double setpoint;
  double error;
  double prevError;
  double prevTime;
  double totalError;
  double measuredValue;
  double period;

  PIDFController(double kp, double ki, double kd, double kf) {
    this->kp = kp;
    this->ki = ki;
    this->kd = kd;
    this->kf = kf;
    this->prevTime = 0;
    this->totalError = 0;
    this->prevError = 0;
    this->period = 0;
    this->measuredValue = 0;
  }

  PIDFController(double kp) {
    this->kp = kp;
    this->ki = 0;
    this->kd = 0;
    this->kf = 0;
    this->prevTime = 0;
    this->totalError = 0;
    this->prevError = 0;
    this->period = 0;
    this->measuredValue = 0;
  }

  void setSetpoint(double setpoint) {
    this->setpoint = setpoint;
  }

  void setPIDF(double kp, double ki, double kd, double kf) {
    this->kp = kp;
    this->ki = ki;
    this->kd = kd;
    this->kf = kf;
  }

  double calculate(double curDistance, double setDistance) {
    if (setDistance > maxPos) {
      setDistance = maxPos;
    }
    if (setDistance < minPos) {
      setDistance = minPos;
    }
    prevError = error;
    double curTime = millis();
    if (this->prevTime == 0.0) {
      this->prevTime = curTime;
    }
    this->period = curTime - this->prevTime;
    this->prevTime = curTime;
    this->measuredValue = curDistance;
    this->error = setDistance - curDistance;
    this->totalError += error;

    double p = this->kp * this->error;
    double i = this->ki * this->totalError;
    double d = this->kd * (this->error - this->prevError) / this->period;
    double f = this->kf * setDistance;

    return p + i + d + f;
  }
};

void updateActuatorSetpoint(Actuator *actuator, PIDFController *pidf, double tolerance) {
  int in1 = actuator->IN1;
  int in2 = actuator->IN2;
  int ena = actuator->ENA;
  int sensorValue = analogRead(actuator->potPin);
  double setpoint = actuator->trajectory->getCurrentPoint().pos;
  float power = pidf->calculate(sensorValue, setpoint);
  power = constrain(power, -255, 255);

  if (actuator->reachedSetpoint(tolerance)) {
    if (actuator->trajectory->getCurrentPoint().isLocking) {
      Serial.print("Actuator ");
      Serial.print(actuator->outNum);
      Serial.println(" at locking point, waiting for others.");
      if (!checkAllReached(setpoint)) {
        return; // Wait until all actuators reach the setpoint
      }
      Serial.println("All actuators reached locking point.");
    }
    actuator->trajectory->nextPoint();
    Serial.print("Actuator ");
    Serial.print(actuator->outNum);
    Serial.println(" moving to next setpoint.");
  } else {
    actuator->state = setpoint > sensorValue ? LIFT : RETRACT;
    switch (actuator->state) {
      case LIFT:
        digitalWrite(in1, LOW);
        digitalWrite(in2, HIGH);
        analogWrite(ena, abs(power));
        Serial.print("Actuator ");
        Serial.print(actuator->outNum);
        Serial.println(" LIFT");
        break;
      case RETRACT:
        digitalWrite(in1, HIGH);
        digitalWrite(in2, LOW);
        analogWrite(ena, abs(power));
        Serial.print("Actuator ");
        Serial.print(actuator->outNum);
        Serial.println(" RETRACT");
        break;
      case IDLE:
        Serial.print("Actuator ");
        Serial.print(actuator->outNum);
        Serial.println(" IDLE");
        break;
    }
  }
}


void updateActuator(Actuator* actuator, PIDFController* pidf, int setPoint){
  int in1 = actuator->IN1;
  int in2 = actuator->IN2;
  int ena = actuator->ENA;
  int potPin = actuator->potPin;
  int sensorValue = analogRead(actuator->potPin);
  // float distance = map(sensorValue, 0, 1023, 0, 7380) / 100.0;
  //
  // double dist = analogRead(actuator->potPin);
  // dist = map(dist, 0, 1023, 0, 7380) / 100.0;
  double power = pidf->calculate(sensorValue, setPoint);
  power = constrain(power, -255, 255);
  //
  bool upLimReached = (abs(maxPos - sensorValue) <= tolerance);
  bool lowLimReached = (abs(minPos - sensorValue) <= tolerance);
  bool targetReached = (abs(setPoint - sensorValue) <= tolerance);
  // Serial.print(targetReached);
  // Serial.print(". ");
  // Serial.print(abs(setPoint - distance));
  // Serial.print(". ");
  // Serial.print(setPoint);
  // Serial.print(". ");
  // Serial.println(distance);
  // if(upLimReached && actuator == actuator6){
  //   slowestIter++;
  // }
   if(!targetReached || actuator->state == IDLE){
     actuator->state = setPoint > sensorValue ? LIFT : RETRACT;
   }
  //  }else{
  //       actuator->state = IDLE;
  //  }
  //  showTelemetry(actuator->driver->id, actuator->outNum, sensorValue, distance, upLimReached, lowLimReached, actuator->state, power, setPoint);
  // showTelemetry(actuator, sensorValue);
  //  graphPID(setPoint, distance);

   switch(actuator->state){
    case LIFT:
      digitalWrite(in1, LOW);
      digitalWrite(in2, HIGH);
      analogWrite(ena, abs(power));
      if(targetReached){
        actuator->state = IDLE;
      }
      break;
    case RETRACT:
      digitalWrite(in1, HIGH);
      digitalWrite(in2, LOW);
      analogWrite(ena, abs(power));
      if(targetReached){
        actuator->state = IDLE;
      }
      break;
    case IDLE:
      // Implement any IDLE state behavior if needed
      // Serial.print("Actuator at pin ");
      //   Serial.print(potPin);
      //   Serial.println(" is now IDLE");
      // delay(1000);
      break;
   }
}

void updateActuatorSetpointSpeed(Actuator *actuator, PIDFController *pidf, double tolerance, double speed) {
  int in1 = actuator->IN1;
  int in2 = actuator->IN2;
  int ena = actuator->ENA;
  int sensorValue = analogRead(actuator->potPin);
  double setpoint = actuator->trajectory->getCurrentPoint().pos;
  float power = pidf->calculate(sensorValue, setpoint);
  power = constrain(power, -speed, speed);

  if (actuator->reachedSetpoint(tolerance)) {
    if (actuator->trajectory->getCurrentPoint().isLocking) {
      // Do not move to the next point until all actuators have reached the locking point
      return;
    } else {
      actuator->trajectory->nextPoint();
      Serial.print("Actuator ");
      Serial.print(actuator->outNum);
      Serial.println(" reached setpoint. Moving to next setpoint.");
    }
  } else {
    actuator->state = setpoint > sensorValue ? LIFT : RETRACT;
    switch (actuator->state) {
      case LIFT:
        digitalWrite(in1, LOW);
        digitalWrite(in2, HIGH);
        analogWrite(ena, abs(power));
        Serial.print("Actuator ");
        Serial.print(actuator->outNum);
        Serial.println(" LIFT");
        break;
      case RETRACT:
        digitalWrite(in1, HIGH);
        digitalWrite(in2, LOW);
        analogWrite(ena, abs(power));
        Serial.print("Actuator ");
        Serial.print(actuator->outNum);
        Serial.println(" RETRACT");
        break;
      case IDLE:
        break;
    }
  }
}

Driver* driver1;
Driver* driver2;
Driver* driver3;
Actuator* actuator0;
Actuator* actuator1;
Actuator* actuator2;
Actuator* actuator5;
Actuator* actuator6;
Actuator* actuator7;
PIDFController* pidf1;
PIDFController* pidf2;
PIDFController* pidf3;
PIDFController* pidf4;
PIDFController* pidf5;
PIDFController* pidf6;
Trajectory* trajectory0;
Trajectory* trajectory1;
Trajectory* trajectory2;
Trajectory* trajectory5;
Trajectory* trajectory6;
Trajectory* trajectory7;


int potPins[] = {A0, A1, A2, A5, A6, A7};

bool checkAllReached(double setpoint) {
  return actuator0->reachedSetpoint(tolerance) &&
         actuator1->reachedSetpoint(tolerance) &&
         actuator2->reachedSetpoint(tolerance) &&
         actuator5->reachedSetpoint(tolerance) &&
         actuator6->reachedSetpoint(tolerance) &&
         actuator7->reachedSetpoint(tolerance);
}


void setup() {
  Serial.begin(9600);
  driver1 = new Driver(43, 41, 2, 34, 32, 7, 1);
  driver2 = new Driver(42, 40, 3, 37, 39, 6, 2);
  driver3 = new Driver(38, 36, 4, 44, 45, 46, 3);
  std::vector<Point> points0;
  std::vector<Point> points1;
  std::vector<Point> points2;
  std::vector<Point> points5;
  std::vector<Point> points6;
  std::vector<Point> points7;

  points0.pb(Point(1023, true));
  points0.pb(Point(0, true));
  points1.pb(Point(1023, false));
  points1.pb(Point(0, false));
  points5.pb(Point(1023, false));
  points5.pb(Point(0, false));
  points6.pb(Point(1023, false));
  points6.pb(Point(0, false));
  points7.pb(Point(1023, false));
  points7.pb(Point(0, false));
  points2.pb(Point(0, false));
  trajectory0 = new Trajectory(points0);
  trajectory1 = new Trajectory(points1);
  trajectory2 = new Trajectory(points2);
  trajectory5 = new Trajectory(points5);
  trajectory6 = new Trajectory(points6);
  trajectory7 = new Trajectory(points7);

  actuator0 = new Actuator(driver1, A0, 1, trajectory2);
  actuator6 = new Actuator(driver1, A6, 2, trajectory0);
  actuator1 = new Actuator(driver2, A1, 1, trajectory0);
  actuator5 = new Actuator(driver2, A5, 2, trajectory0);
  actuator2 = new Actuator(driver3, A2, 1, trajectory0);
  actuator7 = new Actuator(driver3, A7, 2, trajectory0);
  pidf1 = new PIDFController(10, 0, 0, 0);
  pidf2 = new PIDFController(2.2, 0, 0, 0);
  pidf3 = new PIDFController(2.2, 0, 0, 0);
  pidf4 = new PIDFController(2.2, 0, 0, 0);
  pidf5 = new PIDFController(2.2, 0, 0, 0);
  pidf6 = new PIDFController(2.2, 0, 0, 0);
}

double mult(double min, int ord) {
  return min + (6 - ord) * (255.0 - min) / 5.0;
}

double minSpeed = 120.0;

void loop() {
  for (int i = 0; i <= 5; i++) {
    Serial.print(analogRead(potPins[i]));
    if (i != 5) {
      Serial.print(",");
    } else {
      Serial.println();
    }
  }
  updateActuatorSetpoint(actuator0, pidf1, tolerance);
  updateActuatorSetpoint(actuator1, pidf1, tolerance);
  updateActuatorSetpoint(actuator2, pidf1, tolerance);
  updateActuatorSetpoint(actuator5, pidf1, tolerance);
  updateActuatorSetpoint(actuator6, pidf1, tolerance);
  updateActuatorSetpoint(actuator7, pidf1, tolerance);
  // updateActuatorSetpointSpeed(actuator0, pidf1, tolerance, mult(minSpeed, 1));
  // updateActuatorSetpointSpeed(actuator1, pidf2, tolerance, mult(minSpeed, 3));
  // updateActuatorSetpointSpeed(actuator2, pidf3, tolerance, mult(minSpeed, 5));
  // updateActuatorSetpointSpeed(actuator5, pidf4, tolerance, mult(minSpeed, 4));
  // updateActuatorSetpointSpeed(actuator6, pidf5, tolerance, mult(minSpeed, 2));
  // updateActuatorSetpointSpeed(actuator7, pidf6, tolerance, mult(minSpeed, 6));
  
}
