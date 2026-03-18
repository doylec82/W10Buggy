

const int enA = 9;  // Left motor enable (PWM)
const int in1 = 8; // Left motor direction 1
const int in2 = 7; // Left motor direction 2

const int enB = 3; // Right motor enable (PWM)
const int in3 = 5;// Right motor direction 1
const int in4 = 4;

// Speeds
int baseSpeed = 180;
int k = 2.2;

void setup() {
  pinMode(enA, OUTPUT); 
  pinMode(in1, OUTPUT); 
  pinMode(in2, OUTPUT);
  pinMode(enB, OUTPUT); 
  pinMode(in3, OUTPUT); 
  pinMode(in4, OUTPUT);
  Serial.begin(9600);  // For debugging
}

void loop() {

  analogWrite(enA, (baseSpeed * k));  
  digitalWrite(in1, HIGH); 
  digitalWrite(in2, LOW);
  analogWrite(enB, (baseSpeed)); 
  digitalWrite(in3, HIGH); 
  digitalWrite(in4, LOW);
}