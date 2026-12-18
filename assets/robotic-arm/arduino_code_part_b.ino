#include <Servo.h>

// 1. Create Servo objects to control the physical motors
Servo baseServo;   // Controls theta 1
Servo elbowServo;  // Controls theta 2

// 2. Define the physical link lengths (in inches)
const float l1 = 3.125;
const float l3 = 3.25;
const float l4 = 1.5;

void setup() {
  // Start the serial monitor for debugging
  Serial.begin(9600);
  
  // Attach the servos to their respective Arduino pins (e.g., pins 9 and 10)
  baseServo.attach(9);
  elbowServo.attach(10);
  
  // Send the arm to a safe starting coordinate (rx = 5.0, ry = 5.0)
  Serial.println("Initializing arm...");
  moveToTarget(5.0, 5.0);
  delay(2000); // Wait 2 seconds
}

void loop() {
  // Example: Command the arm to trace a path between two points
  moveToTarget(6.0, 3.0);
  delay(1500); 
  
  moveToTarget(3.0, 6.0);
  delay(1500);
}

// --- The Core Inverse Kinematics Function ---
void moveToTarget(float rx, float ry) {
  
  // Apply intermediate derivations
  float a = rx - l4;
  float b = ry;
  float c = sqrt(a*a + b*b);
  
  // Calculate arguments inside the inverse cosine functions
  float arg_A = (l1*l1 + l3*l3 - c*c) / (2.0 * l3 * l1);
  float arg_B = (c*c + l1*l1 - l3*l3) / (2.0 * c * l1);
  
  // Safety Check: Is the point geometrically reachable? 
  // (Inverse cosine arguments MUST be between -1 and 1)
  if (arg_A >= -1.0 && arg_A <= 1.0 && arg_B >= -1.0 && arg_B <= 1.0) {
    
    // C++ uses radians by default, so we calculate in radians first
    float A_rad = acos(arg_A);
    float B_rad = acos(arg_B);
    float theta3_rad = atan2(b, a);
    
    // Convert radians to degrees for the servo motors
    float A_deg = A_rad * (180.0 / PI);
    float B_deg = B_rad * (180.0 / PI);
    float theta3_deg = theta3_rad * (180.0 / PI);
    
    // Final motor angles based on your derivations
    float theta1 = 180.0 - B_deg - theta3_deg;
    float theta2 = 100 - theta2;
    
    // Constrain the angles to your physical servo limits to prevent hardware damage
    theta1 = constrain(theta1, 45, 190);
    theta2 = constrain(theta2, -40, 70);
    
    // Command the actual motors to move!
    baseServo.write((90)-20); //subtract 20 to get true value
    elbowServo.write(100-(0)); //subtract by angle you want to get it
    
    Serial.print("Success! Moved to X: "); Serial.print(rx);
    Serial.print(" Y: "); Serial.println(ry);
    
  } else {
    // If the math fails, the point is out of reach. Print an error instead of crashing.
    Serial.print("Error: Coordinate ("); Serial.print(rx); 
    Serial.print(", "); Serial.print(ry); Serial.println(") is out of reach!");
  }
}