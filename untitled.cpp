// // Define L298N connections
// // #define IN1 9
// // #define IN2 8
// // #define ENA 10
#include <Arduino.h>
// // const int potentiometerPin = A0; // Pin where the potentiometer is connected
// // const float maxDistance = 73.8;  // Maximum distance in mm
// // const float minDistance = 0;
// // const float tolerance = 1;

// возможные стейты (поднять/опустить)
enum State
{
    LIFT,
    RETRACT
};

void showTelemetry(int actuatorId, int sensorValue, float distance, bool upreached, bool minreached, State state)
{   
    Serial.print("Actuator ID: ");
    Serial.print(actuatorId);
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
    switch(state){
      case LIFT: 
        Serial.println("LIFT");
        break;
      case RETRACT:
        Serial.println("RETRACT");
        break;
    }
}
// State state = LIFT;
class Driver
{
public:
    Driver(int id, int IN1, int IN2, int IN3, int IN4, int ENA, int ENB)
    {
        this->id = id;
        this->IN1 = IN1;
        this->IN2 = IN2;
        this->IN3 = IN3;
        this->IN4 = IN4;
        this->ENA = ENA;
        this->ENB = ENB;
    }
    void setup()
    {
        pinMode(this->IN1, OUTPUT);
        pinMode(this->IN2, OUTPUT);
        pinMode(this->ENA, OUTPUT);
        pinMode(this->IN3, OUTPUT);
        pinMode(this->IN4, OUTPUT);
        pinMode(this->ENB, OUTPUT);
    }
    int getID(){
      return this->id;
    }
    int getIN1()
    {
        return this->IN1;
    }
    int getIN2()
    {
        return this->IN2;
    }
    int getENA()
    {
        return this->ENA;
    }
    int getIN3()
    {
        return this->IN3;
    }
    int getIN4()
    {
        return this->IN4;
    }
    int getENB()
    {
        return this->ENB;
    }
private:
    int id;
    int IN1;
    int IN2;
    int ENA;
    int IN3;
    int IN4;
    int ENB;
}; 

class Actuator
{
public:
    int id;
    Actuator(int id, int potentiometerPin, Driver *driver)
    {
        this->id = id;
        this->potentiometerPin = potentiometerPin;
        maxDistance = 73.8;
        minDistance = 0;
        tolerance = 1;
        this->driver = driver;
        this->driverId = driver->getID();
        this->state = LIFT;
        // switch(id){
        //   case 1:
        //     this->driverId = 1;
        //     this->potentiometerPin = A0;
        //     break;
        //   case 2:
        //     this->driverId = 2;
        // }
    }
    void setup(){
      int sensorValue = analogRead(potentiometerPin);
      float distance = map(sensorValue, 0, 1023, 0, 7380) / 100.0;
      if (distance > tolerance)
        {
            state = RETRACT;
        }
        else
        {
            state = LIFT;
        }

    }
    void loop()
    {   
        int IN1, IN2, ENA;
        if(id % 2 == 0){
            IN1 = driver->getIN1();
            IN2 = driver->getIN2();
            ENA = driver->getENA();
        }else{
            IN1 = driver->getIN3();
            IN2 = driver->getIN4();
            ENA = driver->getENB();
        }
        // int IN1 = driver->getIN1();
        // int IN2 = driver->getIN2();
        // int ENA = driver->getENA();
        int sensorValue = analogRead(potentiometerPin);
        float distance = map(sensorValue, 0, 1023, 0, 7380) / 100.0;

        
        // чекаем на верхний и нижний лимиты (толеранс тут просто как мера против рандомных неточностей)
        bool upLimReached = (abs(maxDistance - distance) < tolerance);
        bool lowLimReached = (abs(distance - minDistance) < tolerance);
        showTelemetry(id, sensorValue, distance, upLimReached, lowLimReached, state);
        switch (state)
        {
        case LIFT:
            digitalWrite(IN1, LOW);
            digitalWrite(IN2, HIGH);
            // digitalWrite(IN2, LOW);
            // digitalWrite(IN1, HIGH);
            analogWrite(ENA, 255);
            // если достигнут верхний лимит, переводим стейт на опускание
            if (upLimReached)
            {
                state = RETRACT;
            }
            break;
        case RETRACT:
            digitalWrite(IN2, LOW);
            digitalWrite(IN1, HIGH);
            // digitalWrite(IN1, LOW);
            // digitalWrite(IN2, HIGH);
            // наоборот
            if (lowLimReached)
            {
                state = LIFT;
            }
            break;
        }
    }

private:
    int potentiometerPin;
    float maxDistance;
    float minDistance;
    float tolerance;
    int driverId;
    Driver *driver;
    State state;
};

// class PID{
//   public:
//     PID(float kp, float ki, float kd){
//       this->kp = kp;
//       this->ki = ki;
//       this->kd = kd;
//       this->integral = 0;
//       this->lasterror = 0;
//     };
//     double calculate(double target, double current)
//     {
//         unsigned long now = millis();
//         double dt = (now - lasttime) / 1000.0;
//         double error = target - current;
//         integral += error * dt; 
//         double derivative = (error - lasterror) / dt;
//         double output = kp * error + ki * integral + kd * derivative;
//         lasterror = error;
//         lasttime = now;
//         return output;
//     };
//     private:
//         float ki;
//         float kp;
//         float kd;
//         double integral;
//         double lasterror;
//         unsigned long lasttime;
// };
Driver *driver1;
Driver *driver2;
Driver *driver3;
//driver 1:
Actuator *actuator1;
Actuator *actuator2;
//driver 2:
Actuator *actuator3;
Actuator *actuator4;
//driver 3:
Actuator *actuator5;
Actuator *actuator6;

void setup()
{
    // Set all the motor control pins to outputs
    Serial.begin(9600); // Initialize serial communication at 9600 bits per second

    // pinMode(IN1, OUTPUT);
    // pinMode(IN2, OUTPUT);
    // pinMode(ENA, OUTPUT);
    
    //ID, in1, in2, in3, in4, ena, enb
    // driver1 = new Driver(1, 24, 26, 48, 50, 22, 52);
    driver1 = new Driver(1, 51,53,48,50, 49, 52);
    // driver2 = new Driver(2, 34, 36, 33, 35, 32, 37);
    driver2 = new Driver(2, 42, 44, 43, 45, 40, 41);
    // driver3 = new Driver(3, 44, 46, 43, 45, 42, 47);
    driver3 = new Driver(3, 32, 34, 37, 39, 36, 35);
    driver1->setup();
    driver2->setup();
    driver3->setup();
    //id, potentiometerPin, driver
    actuator1 = new Actuator(1, A1, driver1);
    actuator2 = new Actuator(2,A2,driver1);
    actuator3 = new Actuator(3,A3,driver2);
    actuator4 = new Actuator(4, A4 , driver2);
    actuator5 = new Actuator(5, A5, driver3);
    actuator6 = new Actuator(6, A6, driver3);
    actuator1->setup();
    actuator2->setup();
    actuator3->setup();
    actuator4->setup();
    actuator5->setup();
    actuator6->setup();
}

void loop()
{
    actuator1->loop();
    actuator2->loop();
    actuator3->loop();
    actuator4->loop();
    actuator5->loop();
    actuator6->loop();
}
