// Define L298N connections
#include <Arduino.h>
//2
const int IN1 = 6;
const int IN2 = 7;
const int ENA = 5;
const int ENB = 4;
const int IN3 = 2;
const int IN4 = 3;
//3
const int driver3_IN1 = 9;
const int driver3_IN2 = 10;
const int driver3_ENA = 8;
const int driver3_IN3 = 40;
const int driver3_IN4 = 42;
const int driver3_ENB = 44;
//1
const int driver2_IN1 = 12;
const int driver2_IN2 = 11;
const int driver2_ENA = 13;
const int driver2_IN3 = 50;
const int driver2_IN4 = 48;
const int driver2_ENB = 46;
const int potPin6 = A5;
const int potPin5 = A4;
const int potentiometerPin = A2;
const int potPin2 = A0;
const int potPin3 = A1;
const int potPin4 = A3;
const float maxDistance = 73.8;   // Maximum distance in mm
const float minDistance = 0;
const float tolerance = 1;

// Possible states (lift/retract)
enum State {LIFT, RETRACT};

State state1;
State state2;
State state3;
State state4;
State state5;
State state6;

void setup() {
  // Set all the motor control pins to outputs
  Serial.begin(9600);                  // Initialize serial communication at 9600 bits per second
  
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENA, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENB, OUTPUT);
  //pinmode for driver2 in3,4,enb
    pinMode(driver2_IN3, OUTPUT);
    pinMode(driver2_IN4, OUTPUT);
    pinMode(driver2_ENB, OUTPUT);
//pinmode for driver3 in3,4,enb:
    pinMode(driver3_IN3, OUTPUT);
    pinMode(driver3_IN4, OUTPUT);
    pinMode(driver3_ENB, OUTPUT);
  pinMode(driver3_IN1, OUTPUT);
  pinMode(driver3_IN2, OUTPUT);
  pinMode(driver3_ENA, OUTPUT);
  pinMode(driver2_IN1, OUTPUT);
  pinMode(driver2_IN2, OUTPUT);
  pinMode(driver2_ENA, OUTPUT);
  
  int sensorValue1 = analogRead(potentiometerPin);  
  float distance1 = map(sensorValue1, 0, 1023, 0, 7380) / 100.0; 
  int sensorValue2 = analogRead(potPin2);  
  float distance2 = map(sensorValue2, 0, 1023, 0, 7380) / 100.0; 
  int sensorValue3 = analogRead(potPin3);
  float distance3 = map(sensorValue3, 0, 1023, 0, 7380) / 100.0;
    int sensorValue4 = analogRead(potPin4);
    float distance4 = map(sensorValue4, 0, 1023, 0, 7380) / 100.0;
  //distance and sensorvalue for potpin5
    int sensorValue5 = analogRead(potPin5);
    float distance5 = map(sensorValue5, 0, 1023, 0, 7380) / 100.0;
    //distance and sensorvalue for potpin6
    int sensorValue6 = analogRead(potPin6);
    float distance6 = map(sensorValue6, 0, 1023, 0, 7380) / 100.0;

  if (distance1 >= tolerance) {
    state1 = LIFT;
  } else {
    state1 = RETRACT;
  }
  if (distance2 >= tolerance) {
    state2 = LIFT;
  } else {
    state2 = RETRACT;
  }
  if (distance3 >= tolerance) {
    state3 = LIFT;
  } else {
    state3 = RETRACT;
  }
  //same condition for state4
    if (distance4 >= tolerance) {
        state4 = LIFT;
    } else {
        state4 = RETRACT;
    }
//condiiton for state5
    if (distance5 >= tolerance) {
        state5 = LIFT;
    } else {
        state5 = RETRACT;
    }
    //condifiton for distance6
    if (distance6 >= tolerance) {
        state6 = LIFT;
    } else {
        state6 = RETRACT;
    }
}

void loop() {
  // Read the potentiometer values and calculate distances
  int sensorValue1 = analogRead(potentiometerPin);  
  float distance1 = map(sensorValue1, 0, 1023, 0, 7380) / 100.0; 
  int sensorValue2 = analogRead(potPin2);  
  float distance2 = map(sensorValue2, 0, 1023, 0, 7380) / 100.0; 
  int sensorValue3 = analogRead(potPin3);  
  float distance3 = map(sensorValue3, 0, 1023, 0, 7380) / 100.0; 
  //sensorvalue and distance for potpin4 
    int sensorValue4 = analogRead(potPin4);
    float distance4 = map(sensorValue4, 0, 1023, 0, 7380) / 100.0;
    //sensorvalue and distance for potpin5
    int sensorValue5 = analogRead(potPin5);
    float distance5 = map(sensorValue5, 0, 1023, 0, 7380) / 100.0;
//sensorvalue and distance for potpin6
    int sensorValue6 = analogRead(potPin6);
    float distance6 = map(sensorValue6, 0, 1023, 0, 7380) / 100.0;
  // Print sensor value and distance to serial monitor
  Serial.print("Sensor1 Value: ");
  Serial.print(sensorValue1);
  Serial.print(" -> Distance: ");
  Serial.print(distance1);
  Serial.print(" mm. ");
  Serial.print("Sensor2 Value: ");
  Serial.print(sensorValue2);
  Serial.print(" -> Distance: ");
  Serial.print(distance2);
  Serial.print(" mm. ");
  Serial.print("Sensor3 Value: ");
  Serial.print(sensorValue3);
  Serial.print(" -> Distance: ");
  Serial.print(distance3);
  Serial.println(" mm");
  //serials for distance4, 5
    Serial.print("Sensor4 Value: ");
    Serial.print(sensorValue4);
    Serial.print(" -> Distance: ");
    Serial.print(distance4);
    Serial.print(" mm. ");
    Serial.print("Sensor5 Value: ");
    Serial.print(sensorValue5);
    Serial.print(" -> Distance: ");
    Serial.print(distance5);
    Serial.print(" mm");
    //serials for distnace 6
    Serial.print("Sensor6 Value: ");
    Serial.print(sensorValue6);
    Serial.print(" -> Distance: ");
    Serial.print(distance6);
    Serial.println(" mm");
  // Check for upper and lower limits (tolerance is used to avoid random inaccuracies)
  bool upLimReached1 = (abs(maxDistance - distance1) <= tolerance);
  bool lowLimReached1 = (abs(distance1 - minDistance) <= tolerance);
  bool upLimReached2 = (abs(maxDistance - distance2) <= tolerance);
  bool lowLimReached2 = (abs(distance2 - minDistance) <= tolerance);
  bool upLimReached3 = (abs(maxDistance - distance3) <= tolerance);
  bool lowLimReached3 = (abs(distance3 - minDistance) <= tolerance);
  //condition for distance4
    bool upLimReached4 = (abs(maxDistance - distance4) <= tolerance);
    bool lowLimReached4 = (abs(distance4 - minDistance) <= tolerance);
    //condition for distance5
    bool upLimReached5 = (abs(maxDistance - distance5) <= tolerance);
    bool lowLimReached5 = (abs(distance5 - minDistance) <= tolerance);
    //condition for distance6
    bool upLimReached6 = (abs(maxDistance - distance6) <= tolerance);
    bool lowLimReached6 = (abs(distance6 - minDistance) <= tolerance);

  // Check state for each actuator
  switch (state1) {
    case LIFT:
      digitalWrite(IN1, LOW);
      digitalWrite(IN2, HIGH);
      analogWrite(ENA, 255);
      // If the upper limit is reached, switch to retract state
      if (upLimReached1) {
        state1 = RETRACT;
      }
      break;
    case RETRACT:
      digitalWrite(IN2, LOW);
      digitalWrite(IN1, HIGH);
      // If the lower limit is reached, switch to lift state
      if (lowLimReached1) {
        state1 = LIFT;
      }
      break;        
  }

  switch (state2) {
    case LIFT:
      digitalWrite(driver3_IN1, LOW);
      digitalWrite(driver3_IN2, HIGH);
      analogWrite(driver3_ENA, 255);
      // If the upper limit is reached, switch to retract state
      if (upLimReached2) {
        state2 = RETRACT;
      }
      break;
    case RETRACT:
      digitalWrite(driver3_IN2, LOW);
      digitalWrite(driver3_IN1, HIGH);
      // If the lower limit is reached, switch to lift state
      if (lowLimReached2) {
        state2 = LIFT;
      }
      break;        
  }

  switch (state3) {
    case LIFT:
      digitalWrite(driver2_IN1, LOW);
      digitalWrite(driver2_IN2, HIGH);
      analogWrite(driver2_ENA, 255);
      // If the upper limit is reached, switch to retract state
      if (upLimReached3) {
        state3 = RETRACT;
      }
      break;
    case RETRACT:
      digitalWrite(driver2_IN2, LOW);
      digitalWrite(driver2_IN1, HIGH);
      // If the lower limit is reached, switch to lift state
      if (lowLimReached3) {
        state3 = LIFT;
      }
      break;
  }
  //switch for state4
    switch (state4) {
    case LIFT:
      digitalWrite(IN3, LOW);
      digitalWrite(IN4, HIGH);
      analogWrite(ENB, 255);
      // If the upper limit is reached, switch to retract state
      if (upLimReached4) {
        state4 = RETRACT;
      }
      break;
    case RETRACT:
      digitalWrite(IN4, LOW);
      digitalWrite(IN3, HIGH);
      // If the lower limit is reached, switch to lift state
      if (lowLimReached4) {
        state4 = LIFT;
      }
      break;
  }
  //state check for state5, use driver2's in3,in4,enb
    switch (state5) {
    case LIFT:
      digitalWrite(driver2_IN3, LOW);
      digitalWrite(driver2_IN4, HIGH);
      analogWrite(driver2_ENB, 255);
      // If the upper limit is reached, switch to retract state
      if (upLimReached5) {
        state5 = RETRACT;
      }
      break;
    case RETRACT:
      digitalWrite(driver2_IN4, LOW);
      digitalWrite(driver2_IN3, HIGH);
      // If the lower limit is reached, switch to lift state
      if (lowLimReached5) {
        state5 = LIFT;
      }
      break;
  }
  //state check for state6, use driver3's in3,4,enb
    switch (state6) {
    case LIFT:
      digitalWrite(driver3_IN3, LOW);
      digitalWrite(driver3_IN4, HIGH);
      analogWrite(driver3_ENB, 255);
      // If the upper limit is reached, switch to retract state
      if (upLimReached6) {
        state6 = RETRACT;
      }
      break;
    case RETRACT:
      digitalWrite(driver3_IN4, LOW);
      digitalWrite(driver3_IN3, HIGH);
      // If the lower limit is reached, switch to lift state
      if (lowLimReached6) {
        state6 = LIFT;
      }
      break;
  }
  
}
