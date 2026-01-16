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
    Driver(int id, int IN1, int IN2, int ENA)
    {
        this->id = id;
        this->IN1 = IN1;
        this->IN2 = IN2;
        this->ENA = ENA;
    }
    void setup()
    {
        pinMode(this->IN1, OUTPUT);
        pinMode(this->IN2, OUTPUT);
        pinMode(this->ENA, OUTPUT);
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
private:
    int id;
    int IN1;
    int IN2;
    int ENA;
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
    void loop(PID *pid, float target = maxDistance)
    {   
        int IN1 = driver->getIN1();
        int IN2 = driver->getIN2();
        int ENA = driver->getENA();
        int sensorValue = analogRead(potentiometerPin);
        float distance = map(sensorValue, 0, 1023, 0, 7380) / 100.0;
        double output = pid->calculate(target, distance);
        
        // чекаем на верхний и нижний лимиты (толеранс тут просто как мера против рандомных неточностей)
        bool upLimReached = (abs(maxDistance - distance) < tolerance);
        bool lowLimReached = (abs(distance - minDistance) < tolerance);
        showTelemetry(id, sensorValue, distance, upLimReached, lowLimReached, state);
        switch (state)
        {
        case LIFT:
            digitalWrite(IN1,LOW);
            analogWrite(IN2, output);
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

class PID{
  public:
    PID(float kp, float ki, float kd){
      this->kp = kp;
      this->ki = ki;
      this->kd = kd;
      this->integral = 0;
      this->lasterror = 0;
    };
    double calculate(double target, double current)
    {
        unsigned long now = millis();
        double dt = (now - lasttime) / 1000.0;
        double error = target - current;
        integral += error * dt; 
        double derivative = (error - lasterror) / dt;
        double output = kp * error + ki * integral + kd * derivative;
        lasterror = error;
        lasttime = now;
        return output;
    };
    private:
        float ki;
        float kp;
        float kd;
        double integral;
        double lasterror;
        unsigned long lasttime;
};
Driver *driver1;
Actuator *actuator1;
PID *pid1;
void setup()
{
    // Set all the motor control pins to outputs
    Serial.begin(9600); // Initialize serial communication at 9600 bits per second

    // pinMode(IN1, OUTPUT);
    // pinMode(IN2, OUTPUT);
    // pinMode(ENA, OUTPUT);

    driver1 = new Driver(1, 9, 8, 10);
    driver1->setup();
    actuator1 = new Actuator(1, A0, driver1);
    actuator1->setup();
    pid1 = new PID(0.1, 0, 0);
}

void loop()
{
    actuator1->loop();
}
