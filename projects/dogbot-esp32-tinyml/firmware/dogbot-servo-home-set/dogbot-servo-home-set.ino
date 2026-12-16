#include <Arduino.h>
#include <ESP32Servo.h>

// ================= HARDWARE PIN MAP =================
#define SERVO_HL 14 // 1: High Left (Front Left)
#define SERVO_HR 19 // 2: High Right (Front Right)
#define SERVO_LL 18 // 3: Low Left (Back Left)
#define SERVO_LR 27 // 4: Low Right (Back Right)

Servo high_left;
Servo high_right;
Servo low_left;
Servo low_right;

// Starting at theoretical home (90 degrees)
int posHL = 90;
int posHR = 90;
int posLL = 90;
int posLR = 90;

void setup() {
  Serial.begin(115200);
  delay(1000);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  high_left.attach(SERVO_HL, 500, 2400);
  high_right.attach(SERVO_HR, 500, 2400);
  low_left.attach(SERVO_LL, 500, 2400);
  low_right.attach(SERVO_LR, 500, 2400);

  // Send to initial 90
  high_left.write(posHL);
  high_right.write(posHR);
  low_left.write(posLL);
  low_right.write(posLR);

  printStatus();
}

void printStatus() {
  Serial.println("\n=====================================");
  Serial.println("      SERVO CALIBRATION TOOL         ");
  Serial.println("=====================================");
  Serial.printf(" ID 1 (Front Left)  : %d deg\n", posHL);
  Serial.printf(" ID 2 (Front Right) : %d deg\n", posHR);
  Serial.printf(" ID 3 (Back Left)   : %d deg\n", posLL);
  Serial.printf(" ID 4 (Back Right)  : %d deg\n", posLR);
  Serial.println("-------------------------------------");
  Serial.println("HOW TO USE:");
  Serial.println("Type the Servo ID, a space, and the Angle (0-180), then press Enter.");
  Serial.println("Example: Type '2 85' to nudge the Front Right leg.");
  Serial.println("Waiting for command...");
}

void loop() {
  // Wait for user to type something in the Serial Monitor
  if (Serial.available() > 0) {
    
    int servoID = Serial.parseInt();
    int angle = Serial.parseInt();

    // Clear the rest of the serial buffer (like Enter keys)
    while(Serial.available() > 0) Serial.read();

    // Ensure the input is valid
    if (servoID >= 1 && servoID <= 4 && angle >= 0 && angle <= 180) {
      
      if (servoID == 1) { posHL = angle; high_left.write(posHL); }
      else if (servoID == 2) { posHR = angle; high_right.write(posHR); }
      else if (servoID == 3) { posLL = angle; low_left.write(posLL); }
      else if (servoID == 4) { posLR = angle; low_right.write(posLR); }
      
      Serial.printf("\n>>> SUCCESS: Moved Servo %d to %d degrees! <<<\n", servoID, angle);
      delay(500); // Give it half a second to move before re-printing menu
      printStatus();
      
    } else {
       if (servoID != 0) {
         Serial.println("\n[ERROR] Invalid input. Use format: ID Angle (Example: 2 85)");
       }
    }
  }
}
