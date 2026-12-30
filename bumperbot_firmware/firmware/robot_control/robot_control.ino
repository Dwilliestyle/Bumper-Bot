#include <PID_v1.h>

// L298N H-Bridge Connection PINs
#define L298N_enA 9  // PWM
#define L298N_enB 11  // PWM
#define L298N_in4 8  // Dir Motor B
#define L298N_in3 7  // Dir Motor B
#define L298N_in2 13  // Dir Motor A
#define L298N_in1 12  // Dir Motor A

// Wheel Encoders Connection PINs
#define right_encoder_phaseA 2  // Interrupt
#define right_encoder_phaseB 4
#define left_encoder_phaseA 3   // Interrupt
#define left_encoder_phaseB 5

// Encoders
volatile int right_encoder_dir = 0;  // net pulses, + is forward
volatile int left_encoder_dir = 0;
String right_wheel_sign = "p";  // 'p' = positive, 'n' = negative
String left_wheel_sign = "p";  // 'p' = positive, 'n' = negative
volatile bool right_last_a = LOW;     // last phase A level seen
volatile bool left_last_a = LOW;
// 621 pulses per wheel turn, counted on both edges
const double TICKS_PER_REV = 1242.0;
unsigned long last_millis = 0;
const unsigned long interval = 100;

// Interpret Serial Messages
bool is_right_wheel_cmd = false;
bool is_left_wheel_cmd = false;
bool is_right_wheel_forward = true;
bool is_left_wheel_forward = true;
char value[] = "00.00";
uint8_t value_idx = 0;
bool is_cmd_complete = false;

// PID
// Setpoint - Desired
double right_wheel_cmd_vel = 0.0;     // rad/s
double left_wheel_cmd_vel = 0.0;      // rad/s
// Input - Measurement
double right_wheel_meas_vel = 0.0;    // rad/s
double left_wheel_meas_vel = 0.0;     // rad/s
// Output - Command
double right_wheel_cmd = 0.0;             // 0-255
double left_wheel_cmd = 0.0;              // 0-255
// Tuning
double Kp_r = 3.0;
double Ki_r = 7.5;
double Kd_r = 0.0;
double Kp_l = 3.0;
double Ki_l = 8.3;
double Kd_l = 0.0;
// Controller
PID rightMotor(&right_wheel_meas_vel, &right_wheel_cmd, &right_wheel_cmd_vel, Kp_r, Ki_r, Kd_r, DIRECT);
PID leftMotor(&left_wheel_meas_vel, &left_wheel_cmd, &left_wheel_cmd_vel, Kp_l, Ki_l, Kd_l, DIRECT);

/// Feedforward: speed (rad/s) reached at PWM 15, 30, 45 ... 255.
// Measured on Rubibot with the wheels lifted.
const int FF_N = 17;
const double FF_SPEED[FF_N] = {
   0.00,  1.59,  6.57,  9.67, 11.79, 13.26, 14.30, 15.05, 15.61,
  16.05, 16.39, 16.69, 16.92, 17.14, 17.30, 17.45, 17.84
};

double feedforward(double target)
{
  if (target <= 0.0) return 0.0;
  for (int i = 1; i < FF_N; i++) {
    if (target <= FF_SPEED[i]) {
      double frac = (target - FF_SPEED[i - 1]) / (FF_SPEED[i] - FF_SPEED[i - 1]);
      return 15.0 * i + 15.0 * frac;
    }
  }
  return 255.0;
}

// Lowest PWM used while a wheel is turning. Below this it stalls on the floor.
const double MIN_RUN_PWM = 35.0;
// Kick for a stuck wheel: starts here and grows every 100 ms until it moves
const double KICK_START = 60.0;
const double KICK_STEP = 15.0;
const double KICK_MAX = 160.0;
// A wheel counts as stuck below this fraction of its commanded speed
const double STUCK_FRACTION = 0.3;

double right_kick = 0.0;
double left_kick = 0.0;
bool right_was_forward = true;
bool left_was_forward = true;

// Clear the PID so nothing from the previous move carries over
void resetPID(PID &pid, double &out)
{
  pid.SetMode(MANUAL);
  out = 0.0;
}

// Work out the PWM for one wheel. Runs once per 100 ms window.
int wheelPwm(PID &pid, double target, double measured, double &pid_out,
             double &kick, bool forward, bool &was_forward)
{
  // Stopped, or just changed direction: start fresh
  if (target == 0.0 || forward != was_forward)
  {
    resetPID(pid, pid_out);
    kick = 0.0;
    was_forward = forward;
    if (target == 0.0) return 0;
  }

  double ff = feedforward(target);

  // Stuck: push harder each window, and pause the PID so it can't wind up
  if (measured < STUCK_FRACTION * target)
  {
    pid.SetMode(MANUAL);
    if (pid_out < 0.0) pid_out = 0.0;
    kick = (kick == 0.0) ? KICK_START : min(kick + KICK_STEP, KICK_MAX);
    return (int)constrain(max(ff, kick), 0.0, 255.0);
  }

  // Turning: feedforward plus PID
  kick = 0.0;
  pid.SetMode(AUTOMATIC);
  pid.Compute();
  return (int)constrain(ff + pid_out, MIN_RUN_PWM, 255.0);
}

void setup() {
  // Init L298N H-Bridge Connection PINs
  pinMode(L298N_enA, OUTPUT);
  pinMode(L298N_enB, OUTPUT);
  pinMode(L298N_in1, OUTPUT);
  pinMode(L298N_in2, OUTPUT);
  pinMode(L298N_in3, OUTPUT);
  pinMode(L298N_in4, OUTPUT);

  // Set Motor Rotation Direction
  digitalWrite(L298N_in1, HIGH);
  digitalWrite(L298N_in2, LOW);
  digitalWrite(L298N_in3, HIGH);
  digitalWrite(L298N_in4, LOW);

  rightMotor.SetMode(AUTOMATIC);
  leftMotor.SetMode(AUTOMATIC);
  rightMotor.SetSampleTime(90);
  leftMotor.SetSampleTime(90);
  rightMotor.SetOutputLimits(-255, 255);
  leftMotor.SetOutputLimits(-255, 255);
  Serial.begin(115200);

  // Init encoders
  pinMode(right_encoder_phaseA, INPUT);
  pinMode(left_encoder_phaseA, INPUT);
  pinMode(right_encoder_phaseB, INPUT);
  pinMode(left_encoder_phaseB, INPUT);
  right_last_a = digitalRead(right_encoder_phaseA);
  left_last_a = digitalRead(left_encoder_phaseA);
  // Set Callback for Wheel Encoders Pulse
  attachInterrupt(digitalPinToInterrupt(right_encoder_phaseA), rightEncoderCallback, CHANGE);
  attachInterrupt(digitalPinToInterrupt(left_encoder_phaseA), leftEncoderCallback, CHANGE);
}

void loop() {
  // Read and Interpret Wheel Velocity Commands
  if (Serial.available())
  {
    char chr = Serial.read();
    // Right Wheel Motor
    if(chr == 'l')
    {
      is_right_wheel_cmd = true;
      is_left_wheel_cmd = false;
      value_idx = 0;
      is_cmd_complete = false;
    }
    // Left Wheel Motor
    else if(chr == 'r')
    {
      is_right_wheel_cmd = false;
      is_left_wheel_cmd = true;
      value_idx = 0;
    }
    // Positive direction
    else if(chr == 'p')
    {
      if(is_right_wheel_cmd && !is_right_wheel_forward)
      {
        // change the direction of the rotation
        digitalWrite(L298N_in1, HIGH - digitalRead(L298N_in1));
        digitalWrite(L298N_in2, HIGH - digitalRead(L298N_in2));
        is_right_wheel_forward = true;
      }
      else if(is_left_wheel_cmd && !is_left_wheel_forward)
      {
        // change the direction of the rotation
        digitalWrite(L298N_in3, HIGH - digitalRead(L298N_in3));
        digitalWrite(L298N_in4, HIGH - digitalRead(L298N_in4));
        is_left_wheel_forward = true;
      }
    }
    // Negative direction
    else if(chr == 'n')
    {
      if(is_right_wheel_cmd && is_right_wheel_forward)
      {
        // change the direction of the rotation
        digitalWrite(L298N_in1, HIGH - digitalRead(L298N_in1));
        digitalWrite(L298N_in2, HIGH - digitalRead(L298N_in2));
        is_right_wheel_forward = false;
      }
      else if(is_left_wheel_cmd && is_left_wheel_forward)
      {
        // change the direction of the rotation
        digitalWrite(L298N_in3, HIGH - digitalRead(L298N_in3));
        digitalWrite(L298N_in4, HIGH - digitalRead(L298N_in4));
        is_left_wheel_forward = false;
      }
    }
    // Separator
    else if(chr == ',')
    {
      if(is_right_wheel_cmd)
      {
        right_wheel_cmd_vel = atof(value);
      }
      else if(is_left_wheel_cmd)
      {
        left_wheel_cmd_vel = atof(value);
        is_cmd_complete = true;
      }
      // Reset for next command
      value_idx = 0;
      value[0] = '0';
      value[1] = '0';
      value[2] = '.';
      value[3] = '0';
      value[4] = '0';
      value[5] = '\0';
    }
    // Command Value
    else
    {
      if(value_idx < 5)
      {
        value[value_idx] = chr;
        value_idx++;
      }
    }
  }

  // Encoder
  unsigned long current_millis = millis();
  if(current_millis - last_millis >= interval)
  {
    // Copy and clear the counts together so no pulse is lost
    noInterrupts();
    int right_dir = right_encoder_dir;
    int left_dir = left_encoder_dir;
    right_encoder_dir = 0;
    left_encoder_dir = 0;
    interrupts();

    // Net pulses, so a wheel that is only jittering reads as about zero
    double right_vel = (10 * right_dir * (60.0/TICKS_PER_REV)) * 0.10472;
    double left_vel  = (10 * left_dir  * (60.0/TICKS_PER_REV)) * 0.10472;

    // Speed in the commanded direction, for the PID (negative = wrong way)
    right_wheel_meas_vel = is_right_wheel_forward ? right_vel : -right_vel;
    left_wheel_meas_vel  = is_left_wheel_forward  ? left_vel  : -left_vel;

    // Direction = sign of the net pulses in this window.
    // If there were no pulses, keep the previous sign.
    if(right_dir > 0) right_wheel_sign = "p";
    else if(right_dir < 0) right_wheel_sign = "n";
    if(left_dir > 0) left_wheel_sign = "p";
    else if(left_dir < 0) left_wheel_sign = "n";

    // SWAP: report physical wheels under the names ROS expects
    String encoder_read = "r" + left_wheel_sign + String(fabs(left_vel)) + ",l" + right_wheel_sign + String(fabs(right_vel)) + ",";
    Serial.println(encoder_read);
    last_millis = current_millis;

    analogWrite(L298N_enA, wheelPwm(rightMotor, right_wheel_cmd_vel, right_wheel_meas_vel, right_wheel_cmd,
                                  right_kick, is_right_wheel_forward, right_was_forward));
    analogWrite(L298N_enB, wheelPwm(leftMotor, left_wheel_cmd_vel, left_wheel_meas_vel, left_wheel_cmd,
                                  left_kick, is_left_wheel_forward, left_was_forward));
  }
}

// Both encoder callbacks run on every phase A edge, up and down.
// A wheel resting on an edge flickers up and down, so its counts cancel out.
void rightEncoderCallback()
{
  bool a = digitalRead(right_encoder_phaseA);
  if(a == right_last_a) return;  // glitch already over, nothing changed
  right_last_a = a;

  if(a == digitalRead(right_encoder_phaseB)) right_encoder_dir++;
  else right_encoder_dir--;
}

void leftEncoderCallback()
{
  bool a = digitalRead(left_encoder_phaseA);
  if(a == left_last_a) return;  // glitch already over, nothing changed
  left_last_a = a;

  if(a == digitalRead(left_encoder_phaseB)) left_encoder_dir--;
  else left_encoder_dir++;
}