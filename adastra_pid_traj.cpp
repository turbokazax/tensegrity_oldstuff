//@arniujuba
#include <Arduino.h>
// #include <ArduinoSTL.h>
#define pb push_back
#define u1 updateActuator(actuator1, pidf, setPoint);
#define u2 updateActuator(actuator2, pidf, setPoint);
#define u3 updateActuator(actuator3, pidf, setPoint);
#define u4 updateActuator(actuator4, pidf, setPoint);
#define u5 updateActuator(actuator5, pidf, setPoint);
#define u6 updateActuator(actuator6, pidf, setPoint);

int slowestIter = 0;

enum State {
  LIFT,
  RETRACT,
  IDLE
};

#define controlPin A7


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
    // Serial.println("Driver initialized and pin modes set");
  }
};

const double maxPos = 73.80;
const double minPos = 0.0;
const double tolerance = 0.1;

class Actuator {
public:
  int IN1, IN2, ENA;
  Driver* driver;
  int potPin;
  State state;
  int outNum;

  Actuator(Driver* driver, int potPin, int outNum) {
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

    int xyi = analogRead(potPin);
    float distance = map(xyi, 0, 1023, 0, 7380) / 100.0;
    if (distance > 10) {
      state = RETRACT;
    }else{
      state = LIFT;
    }
    // Serial.print("Setup done for actuator at pin ");
    // Serial.println(potPin);
  }
};


class PIDFController{
    public:
    double kp, ki, kd, kf;
    double setpoint;
    double error;
    double prevError;
    double prevTime;
    double totalError;
    double measuredValue;
    double period;

    PIDFController(double kp, double ki, double kd, double kf){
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

    PIDFController(double kp){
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

    double setSetpoint(double setpoint){
        this->setpoint = setpoint;
    }

    double setPIDF(double kp, double ki, double kd, double kf){
        this->kp = kp;
        this->ki = ki;
        this->kd = kd;
        this->kf = kf;
    }

    double calculate(double curDistance, double setDistance){
        if(setDistance > maxPos){
            setDistance = maxPos;
        }
        if(setDistance < minPos){
            setDistance = minPos;
        }
        prevError = error;
        double curTime = millis();
        if(this->prevTime == 0.0){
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
    
    boolean setpointReached(){
        return abs(setpoint - measuredValue) <= tolerance;
    }
    
};
void showTelemetry(int driverId, int actuatorId, int sensorValue, float distance, bool upreached, bool minreached, State state, double power, double target) {
    Serial.print("Driver ID: ");
    Serial.print(driverId);
    Serial.print(". ");
  Serial.print("Actuator ID: ");
  Serial.print(actuatorId);
  // Serial.print("Analog Pin: ");
  // Serial.print(analogPin);
  Serial.print(". Sensor Value: ");
  Serial.print(sensorValue);
  Serial.print(" -> Distance: ");
  Serial.print(distance);
  Serial.print(" mm. ");
  Serial.print(" Uplim reached? ");
  Serial.print(upreached);
  Serial.print(" Minlim reached? ");
  Serial.print(minreached);
  Serial.print(" State? ");
  switch (state) {
    case LIFT:
      Serial.print("LIFT. ");
      break;
    case RETRACT:
      Serial.print("RETRACT. ");
      break;
    case IDLE:
      Serial.print("IDLE. ");
      break;
  }
    Serial.print("Power: ");
    Serial.print(power);
    Serial.print(" Target: ");
    Serial.print(target);
    Serial.print(" Error: ");
    Serial.print(target - distance);
    Serial.println(" mm.");
}
void showTelemetry(Actuator* actuator, double distance) {
  int potpin = actuator->potPin;
  Serial.print(distance);
  if(potpin == 61){
    Serial.print("\n");
  }else{
    Serial.print(",");
  }
}



boolean bool_updateActuator(Actuator* actuator, PIDFController* pidf, double setPoint){
  int in1 = actuator->IN1;
  int in2 = actuator->IN2;
  int ena = actuator->ENA;
  int potPin = actuator->potPin;
  int sensorValue = analogRead(actuator->potPin);
  float distance = map(sensorValue, 0, 1023, 0, 7380) / 100.0;
  //
  double dist = analogRead(actuator->potPin);
  dist = map(dist, 0, 1023, 0, 7380) / 100.0;
  double power = pidf->calculate(dist, setPoint);
  power = constrain(power, -255, 255);
  //
  bool upLimReached = (abs(maxPos - distance) <= tolerance);
  bool lowLimReached = (abs(minPos - distance) <= tolerance);
  bool targetReached = (abs(pidf->setpoint - distance) <= tolerance);
   if(!targetReached && actuator->state == IDLE){
     actuator->state = pidf->setpoint > distance ? LIFT : RETRACT;
   }
   if(power > 0){
        actuator->state = LIFT;
   }else if(power < 0){
        actuator->state = RETRACT;
   }
   if(targetReached){
        actuator->state = IDLE;
   }
  //  }else{
  //       actuator->state = IDLE;
  //  }
   showTelemetry(actuator->driver->id, actuator->outNum, sensorValue, distance, upLimReached, lowLimReached, actuator->state, power, setPoint);
  //  graphPID(setPoint, distance);

   switch(actuator->state){
    case LIFT:
      digitalWrite(in1, LOW);
      digitalWrite(in2, HIGH);
      analogWrite(ena, abs(power));
      if(targetReached){
        actuator->state = IDLE;
      }
      return true;
      break;
    case RETRACT:
      digitalWrite(in1, HIGH);
      digitalWrite(in2, LOW);
      analogWrite(ena, abs(power));
      if(targetReached){
        actuator->state = IDLE;
      }
      return true;
      break;
    case IDLE:
      // Implement any IDLE state behavior if needed
      // Serial.print("Actuator at pin ");
      //   Serial.print(potPin);
      //   Serial.println(" is now IDLE");
      // delay(1000);
      
      return false;
      break;
   }
}

// class Trajectory{
//   public:
//     std::vector<double> points;
//     int currentIndex;
//     void addPoint(double point){
//       points.pb(point);
//     }

//     double getCurrentPoint(){
//       if(currentIndex < points.size()){
//         return points[currentIndex];
//      }else{
//         return -1;
//       }
//     }

//     void moveToNextPoint(){
//       if(currentIndex < points.size()){
//         currentIndex++;
//       }
//     }

//     bool isFinished(){
//       return currentIndex >= points.size();
    
//     }

//     void reset(){
//        currentIndex = 0;
//     }

// };
// class TrajectoryManager {
// public:
//   struct ActuatorTrajectory {
//     Actuator* actuator;
//     PIDFController* pidf;
//     Trajectory* trajectory;
//   };

//   std::vector<ActuatorTrajectory> actuatorTrajectories;

//   void addActuatorTrajectory(Actuator* actuator, PIDFController* pidf, Trajectory* trajectory) {
//     actuatorTrajectories.pb({actuator, pidf, trajectory});
//   }

//   void updateAll() {
//     for (auto& at : actuatorTrajectories) {
//       if (!at.trajectory->isFinished()) {
//         double currentTarget = at.trajectory->getCurrentPoint();
//         bool reached = bool_updateActuator(at.actuator, at.pidf, currentTarget);
//         if (reached) {
//           at.trajectory->moveToNextPoint();
//         }
//       } else {
//         Serial.print("Trajectory complete for actuator ");
//         Serial.println(at.actuator->potPin);
//         at.trajectory->reset();
//       }
//     }
//   }
// };

void updateActuator(Actuator* actuator, PIDFController* pidf, double setPoint){
  int in1 = actuator->IN1;
  int in2 = actuator->IN2;
  int ena = actuator->ENA;
  int potPin = actuator->potPin;
  int sensorValue = analogRead(actuator->potPin);
  float distance = map(sensorValue, 0, 1023, 0, 7380) / 100.0;
  //
  double dist = analogRead(actuator->potPin);
  dist = map(dist, 0, 1023, 0, 7380) / 100.0;
  double power = pidf->calculate(dist, setPoint);
  power = constrain(power, -255, 255);
  //
  bool upLimReached = (abs(maxPos - distance) <= tolerance);
  bool lowLimReached = (abs(minPos - distance) <= tolerance);
  bool targetReached = (abs(setPoint - distance) <= tolerance);
  // Serial.print(targetReached);
  // Serial.print(". ");
  // Serial.print(abs(setPoint - distance));
  // Serial.print(". ");
  // Serial.print(setPoint);
  // Serial.print(". ");
  // Serial.println(distance);
  if(upLimReached && actuator == actuator6){
    slowestIter++;
  }
   if(!targetReached || actuator->state == IDLE){
     actuator->state = setPoint > distance ? LIFT : RETRACT;
   }
  //  }else{
  //       actuator->state = IDLE;
  //  }
  //  showTelemetry(actuator->driver->id, actuator->outNum, sensorValue, distance, upLimReached, lowLimReached, actuator->state, power, setPoint);
  showTelemetry(actuator, sensorValue);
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

Driver* driver1;
Driver* driver2;
Driver* driver3;
Actuator* actuator1;
Actuator* actuator2;
Actuator* actuator3;
Actuator* actuator4;
Actuator* actuator5;
Actuator* actuator6;
TrajectoryManager trajectoryManager;

void upDownPow(Actuator* actuator, double speed){
  int in1 = actuator->IN1;
  int in2 = actuator->IN2;
  int ena = actuator->ENA;
  int potPin = actuator->potPin;
  int sensorValue = analogRead(actuator->potPin);
  float distance = map(sensorValue, 0, 1023, 0, 7380) / 100.0;
  bool upLimReached = (abs(maxPos - distance) <= tolerance);
  bool lowLimReached = (abs(minPos - distance) <= tolerance);
  if(upLimReached && actuator == actuator6){
    slowestIter++;
  }
//   showTelemetry(actuator->outNum, sensorValue, distance, upLimReached, lowLimReached, actuator->state);
  // showTelemetry(actuator->driver->id, actuator->outNum, sensorValue, distance, upLimReached, lowLimReached, actuator->state, speed, -1);
  showTelemetry(actuator, sensorValue);
  // showTelemetry(actuator, distasnce);
  switch (actuator->state) {
    case LIFT:
      digitalWrite(in1, LOW);
      digitalWrite(in2, HIGH);
      analogWrite(ena, speed);
      if (upLimReached) {
        actuator->state = RETRACT;
      }
      break;
    case RETRACT:
      digitalWrite(in1, HIGH);
      digitalWrite(in2, LOW);
      analogWrite(ena, speed);
      if (lowLimReached) {
        actuator->state = LIFT;
      }
      break;
    case IDLE:
      // Implement any IDLE state behavior if needed
      break;
  }
}

PIDFController* pidf1;
PIDFController* pidf2;
PIDFController* pidf3;
PIDFController* pidf4;
PIDFController* pidf5;
PIDFController* pidf6;

// Trajectory* traj1;

double sp;
double pv;

void graphPID(double x, double y){
    sp = x;
    pv = y;
}

double setPoint = 50;

void readControlPin(){
    double val = analogRead(controlPin);
    setPoint = map(val, 0, 1023, 0, 7380) / 100.0;
}

void setup() {
  Serial.begin(9600);
  // driver1 = new Driver(9, 10, 8, 40, 42, 44, 1);  // Pins for driver 1 // a0, a5
  driver1 = new Driver(43,41,2, 34, 32, 7, 1);
  driver2 = new Driver(42, 40, 3, 37, 39, 6, 2); // Pins for driver 2 // a4, a1
  driver3 = new Driver(38,36, 4,44,45,46, 3);
   
  actuator1 = new Actuator(driver1, A0, 1);
  actuator2 = new Actuator(driver1, A6, 2); // a3
  actuator3 = new Actuator(driver2, A1, 1);
  actuator4 = new Actuator(driver2, A5, 2); //a4
  actuator5 = new Actuator(driver3, A2, 1);
  actuator6 = new Actuator(driver3, A7, 2);//a5 Added actuator3 for driver2

  // actuator3_pidf = new PIDFController(58, 0, 3.5, 0);
  // actuator3_pidf = new PIDFController(52, 0.00001, 5, 0.0);
  // pidf = new PIDFController(100, 0, 0, 0);
  pidf1 = new PIDFController(100, 0, 0, 0);
  pidf2 = new PIDFController(100, 0, 0, 0);
  pidf3 = new PIDFController(100, 0, 0, 0);
  pidf4 = new PIDFController(100, 0, 0, 0);
  pidf5 = new PIDFController(100, 0, 0, 0);
  pidf6 = new PIDFController(100, 0, 0, 0);
  // traj1->addPoint(30.0);
  // traj1->addPoint(50.0);
  Trajectory* trajectory = new Trajectory();
  trajectory->addPoint(30.0);
  // trajectory->addPoint(50.0);
  trajectory->addPoint(70.0);

  trajectoryManager.addActuatorTrajectory(actuator1, pidf1, trajectory);
  trajectoryManager.addActuatorTrajectory(actuator2, pidf2, trajectory);
  trajectoryManager.addActuatorTrajectory(actuator3, pidf3, trajectory);
  trajectoryManager.addActuatorTrajectory(actuator4, pidf4, trajectory);
  trajectoryManager.addActuatorTrajectory(actuator5, pidf5, trajectory);
  trajectoryManager.addActuatorTrajectory(actuator6, pidf6, trajectory);
}
double mult(double min, int ord){ 
  return min+(6-ord)*(255.0-min)/5.0;
}
double minSpeed = 120.0;

void loop() {  
    // tall();
    // zall();
    // updateActuator(actuator1, pidf1, maxPos);
    // updateActuator(actuator2, pidf2, maxPos);
    // updateActuator(actuator3, pidf3, maxPos);
    // updateActuator(actuator4, pidf4, maxPos);
    // updateActuator(actuator5, pidf5, maxPos);
    // updateActuator(actuator6, pidf6, maxPos);
    // trajectoryManager.updateAll();
    // tall();
    if(slowestIter < 6){
        upDownPow(actuator1, mult(minSpeed, 1)); 
    upDownPow(actuator3, mult(minSpeed, 3)); 
    upDownPow(actuator5, mult(minSpeed, 5)); 
    upDownPow(actuator4, mult(minSpeed, 4)); 
    upDownPow(actuator2, mult(minSpeed, 2)); 
    upDownPow(actuator6, mult(minSpeed, 6));
    }else if(slowestIter == 6){
      tall();
    }else{
      zall();
    }
    delay(1000.0/120);
}

void zero(Actuator* actuator){
    updateActuator(actuator, pidf1, 0.0);
}
void top(Actuator* actuator){
  updateActuator(actuator, pidf1, maxPos);
}

void tall(){
  top(actuator1);
  top(actuator2);
  top(actuator3);
  top(actuator4);
  top(actuator5);
  top(actuator6);
}
void zall(){
  zero(actuator1);
  zero(actuator2);
  zero(actuator3);
  zero(actuator4);
  zero(actuator5);
  zero(actuator6);  
}
void justMoveItToSetTarget(Actuator* actuator, double target){
    int in1 = actuator->IN1;
    int in2 = actuator->IN2;
    int ena = actuator->ENA;
    double distance = analogRead(actuator->potPin);
    distance = map(distance, 0, 1023, 0, 7380) / 100.0;
    // showTelemetry(actuator->driver->id, actuator->outNum, analogRead(actuator->potPin), distance, false, false, actuator->state, 255, target);
    if(!(abs(distance - target) <= tolerance)){
        if(target > distance){
            digitalWrite(in1, LOW);
            digitalWrite(in2, HIGH);
            analogWrite(ena, 255);
        }else{
            digitalWrite(in1, HIGH);
            digitalWrite(in2, LOW);
            analogWrite(ena, 255);
        }
    }else{
        analogWrite(ena, 0);
    }
}
//Current workflow:

//worked witgh actuator 1, 2
//workes for 1,2,3 SOLO
//worekd FOR 1,2,3 MULTI !!!!!!!!!!!!!! lessgooooo
//worked for 4 SOLO
//worked for 1,2,3,4 MULTI !!!!!!!!!!!!
//worked for 5 SOLO
//worked for 6 solo
//worked for 1,2,3,4,5,6 MULTI!!!!!
//DONE

