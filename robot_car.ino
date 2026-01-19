// ANASTASIA YANG
// ECE 3 PROJECT CAR

#include <ECE3.h>

// arrays for values, minimums, maximums, weights
uint16_t sensorValues[8]; // right -> left, 0 -> 7
const uint16_t minimum[] = {707, 655, 619, 665, 665, 664, 734, 665};
const uint16_t maximum[] = {1793, 1845, 1631, 1419, 1835, 1836, 1766, 1835};
int weights[8];
const int weights_original[] = {-15, -14, -12, -8, 8, 12, 14, 15};
const int weights_left[] = {-15, -14, -12, -8, 16, 24, 28, 30};

// count for how many black bars
int black_bars = 0;
// count for trying to figure out black bars
int count = 0;

// variables for the speed
int leftSpd, rightSpd;
int baseSpd = 30;

// variables for changing velocity based on sensors
int error=0, prevError = 0;
const double kP=0.01635;
const double kD = 0.013;

// pins for left wheel
const int left_nslp_pin=31; // nslp ==> awake & ready for PWM
const int left_dir_pin=29;
const int left_pwm_pin=40;

// pins for right wheel
const int right_nslp_pin=11;
const int right_dir_pin=30;
const int right_pwm_pin=39;

///////////////////////////////////
void setup() {
// put your setup code here, to run once:

// setup the wheels + direction
// left wheel
  pinMode(left_nslp_pin,OUTPUT);
  pinMode(left_dir_pin,OUTPUT);
  pinMode(left_pwm_pin,OUTPUT);

  digitalWrite(left_dir_pin,LOW);
  digitalWrite(left_nslp_pin,HIGH);

// right wheel
  pinMode(right_nslp_pin, OUTPUT);
  pinMode(right_dir_pin,OUTPUT);
  pinMode(right_pwm_pin,OUTPUT);

  digitalWrite(right_dir_pin,LOW);
  digitalWrite(right_nslp_pin,HIGH);
  
  ECE3_Init();

// initialize left and right wheels to baseSpeed
  leftSpd = baseSpd;
  rightSpd = baseSpd;

// set the data rate in bits/second for serial data transmission
  Serial.begin(9600); 

  changeWeightingScheme(1);

  delay(2000); //Wait 2 seconds before starting 

  analogWrite(left_pwm_pin,baseSpd);
  analogWrite(right_pwm_pin, baseSpd);

  delay(500);

  error = findError(); // find error first
  
}

///////////////////////////////////

void loop() {
  // put your main code here, to run repeatedly: 
  // happens every 6 ms

  ECE3_read_IR(sensorValues); // reads values

  // the previous error will now read what error WAS
  // find the new error
  prevError = error;
  error = findError();
  // only runs to change velocity if the velocity doesn't do a full stop
  if(baseSpd != 0) {
    // change velocity of the wheels based on PID, kP, and kD
    changeVelocity();
  }


// the wheels will continuously spin at speeds
  analogWrite(left_pwm_pin,leftSpd);
  analogWrite(right_pwm_pin, rightSpd);


}

///////////////////////////////////

/*
FUNCTION: findError
Parameters: None
Return: integer error value
Description: Finds the error value of all 8 values in sensorValues
             using 15-14-12-8 weight scale
*/
  int findError() {
    int sum = 0;
    for(int i = 0; i < 8; i++) {
      sum += ((1000.00/maximum[i])*(sensorValues[i] - minimum[i])*weights[i]);
    }
    return ((sum) / 8);
  }

/*
FUNCTION: changeVelocity
Parameters: None
Return: None
Description: Use diffSum to calculate kD and use that to determine
  how much to change the wheels of the speed/tilt the project car
*/
  void changeVelocity() {
    double diffSum = (error - prevError);
    int PIDSum = (kP * error) + (kD * diffSum);
    leftSpd = baseSpd - PIDSum;
    rightSpd = baseSpd + PIDSum;

    // change direction of left wheel if negative
    if(leftSpd < 0) {
      digitalWrite(left_dir_pin,HIGH);
      leftSpd *= -1;
    }
    // reset left wheel
    else if(leftSpd > 0) {
      digitalWrite(left_dir_pin,LOW);
    }

    // reset right wheel
    if(rightSpd > 0) {
      digitalWrite(right_dir_pin,LOW);
    }
    // change direction of right wheel if negative
    else if(rightSpd < 0) {
      digitalWrite(right_dir_pin,HIGH);
      rightSpd *= -1;
    }

    // encoder count change
    ISR_LEFT();
    ISR_RIGHT();

// if reads black
int x = 0;
for(int i = 0; i < 8; i++) {
 if(sensorValues[i] > 2200) {
      x++;
      if(x >= 6) {
        count++;
      }
      
    }
}
if(count >= 3) {
        black_bars++;
        count = 0;
        if(black_bars == 1) {
          turnCar225();
          changeWeightingScheme(2);
        }
        else if(black_bars == 2) {
          changeWeightingScheme(1);
          baseSpd = 50;
          goForward();
        }
        else if(black_bars == 3) {
          changeWeightingScheme(2);
          baseSpd = 50;
          goForward();
        }
        else if (black_bars >= 4) {
          stopMotors();
        }
      }
  }

/*
FUNCTION: stopMotors
Parameters: None
Return: None
Description: Stops the motors
*/
void stopMotors() {
  leftSpd = rightSpd = 0;
  baseSpd = 0;
  analogWrite(left_pwm_pin,baseSpd);
  analogWrite(right_pwm_pin, baseSpd);
}

/*
FUNCTION: turnCar225
Parameters: None
Return: None
Description: Turns the car 225 degrees and moves forward slightly
*/
void turnCar225() {
  digitalWrite(right_dir_pin, LOW);
      digitalWrite(left_dir_pin, HIGH);
      analogWrite(left_pwm_pin,70);
      analogWrite(right_pwm_pin, 70);
      delay(1100);
      goForward();
}

/*
FUNCTION: goForward
Parameters: None
Return: None
Description: goes forward for 1 second
*/
void goForward() {
    digitalWrite(right_dir_pin, LOW);
      digitalWrite(left_dir_pin, LOW);
      analogWrite(left_pwm_pin,baseSpd);
      analogWrite(right_pwm_pin, baseSpd);
      delay(300);
}

/*
FUNCTION: changeWeightingScheme
Parameters: int i - which weighting scheme they want
Return: None
Description: Changes weighting scheme to value center vs left track more
*/
void changeWeightingScheme(int i) {
  if(i == 1) {
    for(int i = 0; i < 8; i++) {
      weights[i] = weights_original[i];
    }
  }
  if(i == 2) {
    for(int i = 0; i < 8; i++) {
      weights[i] = weights_left[i];
    }
  }
}
