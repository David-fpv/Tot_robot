#include <Arduino.h>

// Floor sensors
#define BLACK_FLOOR 0 // If white - 0

#define FLOOR_DIGITAL_RIGHT 9
#define FLOOR_ANALOG_RIGHT A1
#define MIN_BLACK_VALUE_ANALOG_SENSOR_RIGHT 800
#define MAX_WHITE_VALUE_ANALOG_SENSOR_RIGHT 600

#define FLOOR_DIGITAL_LEFT 8
#define FLOOR_ANALOG_LEFT A0
#define MIN_BLACK_VALUE_ANALOG_SENSOR_LEFT 800
#define MAX_WHITE_VALUE_ANALOG_SENSOR_LEFT 600

// HC-SR04
#define HC_SR04_TRIG 4
#define HC_SR04_ECHO 7
#define MAX_DISTANCE 100
#define SHORT_DISTANCE 35

#define IR_RECEIVER 2
#define IR_RECEIVER_INTERRUPT_NUMBER 0 // for pin D2

#define MOTOR_RIGHT_1 10
#define MOTOR_RIGHT_2 11
#define MOTOR_LEFT_1 5
#define MOTOR_LEFT_2 6

#define TURN_DELAY_FOR_MOTORS 300
#define BACKWARD_DELAY_FOR_MOTORS 300

#define SLOW_SPEED 50
#define HALF_SPEED 100
#define HIGH_SPEED 150

// IR receiver codes
#define IR_1    0xA2
#define IR_0    0x98
#define IR_UP   0x18
#define IR_LEFT 0x10
#define IR_OK   0x38
#define IR_RIGHT 0x5A
#define IR_DOWN 0x4A

// Libraries
#include <NecDecoder.h>
#include <GyverMotor2.h>

enum ProgramStatus {
  READY,
  RUN,
  SHUTDOWN,
};

enum FloorStatus {
  WHITE,
  GREY, // if the robot has been lifted
  BLACK,
};

enum MoveStatus
{
  FORWARD,
  FAST_FORWARD,
  BACKWARD_RIGTH,
  BACKWARD_LEFT,
  BACKWARD,
  STOP,
  TURN_RIGHT,
  TURN_LEFT,
};

//Global variables
NecDecoder ir;
GMotor2<DRIVER2WIRE_PWM_POWER> motor_left(5, 6);
GMotor2<DRIVER2WIRE_PWM_POWER> motor_right(11, 10);
uint32_t timer_for_test;
uint32_t timer_update_move_status;
uint32_t distance_value;
ProgramStatus program_status;
MoveStatus move_status, last_move_status;
FloorStatus left_floor;
FloorStatus right_floor;

// Declaring functions
void irIsr();
void ir_loop();
int get_distance();
void test_sensor();
void adjust_movement();
void stop_robot();
FloorStatus get_floor_status(uint32_t pin, uint32_t max_white, uint32_t min_black);
void update_global_variables();
void update_move_status_1();
void set_move_status(MoveStatus status);


void setup() {
  Serial.begin(115200);
  
  pinMode(FLOOR_DIGITAL_RIGHT, INPUT);
  pinMode(FLOOR_DIGITAL_LEFT, INPUT);
  pinMode(FLOOR_ANALOG_RIGHT, INPUT);
  pinMode(FLOOR_ANALOG_LEFT, INPUT);
  
  attachInterrupt(IR_RECEIVER_INTERRUPT_NUMBER, irIsr, FALLING);
  
  pinMode(HC_SR04_ECHO, INPUT);
  pinMode(HC_SR04_TRIG, OUTPUT);

  // The motor library does this
  //pinMode(MOTOR_RIGHT_1, OUTPUT);
  //pinMode(MOTOR_RIGHT_2, OUTPUT);
  //pinMode(MOTOR_LEFT_1, OUTPUT);
  //pinMode(MOTOR_LEFT_2, OUTPUT);
  motor_right.setMinDuty(70);
  motor_left.setMinDuty(70);

  timer_for_test = millis();
  timer_update_move_status = millis();
  program_status = ProgramStatus::READY;
  last_move_status = MoveStatus::FORWARD;
  move_status = MoveStatus::FORWARD;
}

void loop() {
  //test_sensor();
  ir_loop();

  if (program_status == ProgramStatus::RUN)
  {
    //update_global_variables();
    //update_move_status_1();
    adjust_movement();
  } else if (program_status == ProgramStatus::SHUTDOWN)
  {
    stop_robot();
  }
}







void test_sensor()
{
  if (millis() - timer_for_test < 1000)
  {
    return;
  }
  timer_for_test = millis();
  
  Serial.print("FLOOR_DIGITAL_RIGHT: ");
  Serial.println(digitalRead(FLOOR_DIGITAL_RIGHT));
  Serial.print("FLOOR_DIGITAL_LEFT: ");
  Serial.println(digitalRead(FLOOR_DIGITAL_LEFT));

  Serial.print("FLOOR_ANALOG_RIGHT: ");
  Serial.println(analogRead(FLOOR_ANALOG_RIGHT));
  Serial.print("FLOOR_ANALOG_LEFT: ");
  Serial.println(analogRead(FLOOR_ANALOG_LEFT));

  int distance = get_distance();
  Serial.print("HC_SRO4 distance: ");
  Serial.println(distance);

  Serial.print("program_status: ");
  Serial.println(program_status);
  
  Serial.print("\n\n\n");
}

int get_distance() {
  digitalWrite(HC_SR04_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(HC_SR04_TRIG, LOW);

  uint32_t us = pulseIn(HC_SR04_ECHO, HIGH);

  return int(us / 58.2 * 10);
}

void irIsr() {
  ir.tick();
}

void ir_loop()
{
  if (ir.available()) {
    switch (ir.readCommand()) {
      // выводим в порт, тут может быть ваш код
      case IR_1: 
        Serial.println("Pressed 1");
        if (program_status == ProgramStatus::READY)
        {
          program_status = ProgramStatus::RUN;
          Serial.println("program_status: change to RUN");
        }
        break;
        
      case IR_0:
        Serial.println("Pressed 0");
        if (program_status == ProgramStatus::RUN)
        {
          program_status = ProgramStatus::SHUTDOWN;
          Serial.println("program_status: change to STOP");
        }
        break;

      case IR_UP: Serial.println("Pressed up"); set_move_status(MoveStatus::FORWARD); break;
      case IR_LEFT: Serial.println("Pressed left"); set_move_status(MoveStatus::TURN_LEFT); break;
      case IR_OK: Serial.println("Pressed ok"); set_move_status(MoveStatus::STOP); break;
      case IR_RIGHT: Serial.println("Pressed right");set_move_status(MoveStatus::TURN_RIGHT); break;
      case IR_DOWN: Serial.println("Pressed down");set_move_status(MoveStatus::BACKWARD); break;
    }
  }
}

void  nbadjust_movement()
{
  switch (move_status)
  {
  case MoveStatus::FORWARD:
    motor_right.setSpeed(HALF_SPEED);
    motor_left.setSpeed(HALF_SPEED);
    break;

  case MoveStatus::FAST_FORWARD:
    motor_right.setSpeed(HIGH_SPEED);
    motor_left.setSpeed(HIGH_SPEED);
    break;

  case MoveStatus::BACKWARD_RIGTH:
    motor_right.setSpeed(-1 * HALF_SPEED);
    motor_left.setSpeed(-1 * HALF_SPEED);
    break;
    
  case MoveStatus::BACKWARD_LEFT:
    motor_right.setSpeed(-1 * HALF_SPEED);
    motor_left.setSpeed(-1 * HALF_SPEED);
    break;

  case MoveStatus::BACKWARD:
    motor_right.setSpeed(-1 * HALF_SPEED);
    motor_left.setSpeed(-1 * HALF_SPEED);
    break;

  case MoveStatus::STOP:
    motor_right.brake();
    motor_left.brake();
    break;

  case MoveStatus::TURN_RIGHT:
    motor_right.setSpeed(-1 * HALF_SPEED);
    motor_left.setSpeed(HALF_SPEED);
    break;

  case MoveStatus::TURN_LEFT:
  default:
    motor_right.setSpeed(HALF_SPEED);
    motor_left.setSpeed(-1 * HALF_SPEED);
    break;
  }
}

void stop_robot()
{
  motor_right.brake();
  motor_left.brake();
}

FloorStatus get_floor_status(uint32_t pin, uint32_t max_white, uint32_t min_black)
{
  uint32_t value = analogRead(pin);
  if (value <= max_white)
  {
    return FloorStatus::WHITE;
  }
  else if (value >= min_black)
  {
    return FloorStatus::BLACK;
  }
  else
  {
    return FloorStatus::BLACK;
  }
}

void update_global_variables()
{
  left_floor = get_floor_status(FLOOR_ANALOG_LEFT, MAX_WHITE_VALUE_ANALOG_SENSOR_LEFT, MIN_BLACK_VALUE_ANALOG_SENSOR_LEFT);
  right_floor = get_floor_status(FLOOR_ANALOG_RIGHT, MAX_WHITE_VALUE_ANALOG_SENSOR_RIGHT, MIN_BLACK_VALUE_ANALOG_SENSOR_RIGHT);
  distance_value = get_distance();
}
 
void update_move_status_1()
{
  if (BLACK_FLOOR == 1) { 
    if (right_floor != FloorStatus::BLACK)
    {
      set_move_status(MoveStatus::BACKWARD_RIGTH);
      timer_update_move_status = millis();
      return;
    }
    if (left_floor != FloorStatus::BLACK)
    {
      set_move_status(MoveStatus::BACKWARD_LEFT);
      timer_update_move_status = millis();
      return;
    }
  }
  else
  {
    if (right_floor != FloorStatus::WHITE)
    {
      set_move_status(MoveStatus::BACKWARD_RIGTH);
      timer_update_move_status = millis();
      return;
    }
    if (left_floor != FloorStatus::WHITE)
    {
      set_move_status(MoveStatus::BACKWARD_LEFT);
      timer_update_move_status = millis();
      return;
    }
  }

  if (distance_value < SHORT_DISTANCE)
  {
    set_move_status(MoveStatus::FAST_FORWARD);
    timer_update_move_status = millis();
    return;
  }
  if (distance_value < MAX_DISTANCE)
  {
    set_move_status(MoveStatus::FORWARD);
    timer_update_move_status = millis();
    return;
  }

  if (move_status == MoveStatus::TURN_RIGHT || move_status == MoveStatus::TURN_LEFT)
  {
    if (millis() - timer_update_move_status < TURN_DELAY_FOR_MOTORS)
    {
      return;
    }

    set_move_status(MoveStatus::FORWARD);
    timer_update_move_status = millis();
    return;
  }


  if (move_status == MoveStatus::BACKWARD_RIGTH || move_status == MoveStatus::BACKWARD_LEFT)
  {
    if (millis() - timer_update_move_status < BACKWARD_DELAY_FOR_MOTORS)
    {
      return;
    }

    if (move_status == MoveStatus::BACKWARD_RIGTH)
    {
      set_move_status(MoveStatus::TURN_LEFT);
      timer_update_move_status = millis();
      return;
    }
    else
    {
      set_move_status(MoveStatus::TURN_RIGHT);
      timer_update_move_status = millis();
      return;
    }
  }

  set_move_status(MoveStatus::FORWARD);
  timer_update_move_status = millis();
}

void set_move_status(MoveStatus status)
{
  last_move_status = move_status;
  move_status = status;

  Serial.print("Changed move status ");
  Serial.print(int(last_move_status));
  Serial.print(" to ");
  Serial.println(int(move_status));
}