#include <Arduino.h>
#include <SPI.h>
#include <mcp_can.h>

/* ========= FUNCTION PROTOTYPES ========= */
void readSerialTarget();
void sendTorqueCommand(int16_t torque);
void readMotorFeedback();
int16_t speedPID(int16_t target, int16_t measured);

/* ========= MCP2515 PINS ========= */
#define CAN_CS   5
#define CAN_INT  4

MCP_CAN CAN(CAN_CS);

/* ========= PID PARAMETERS ========= */
float Kp = 5;
float Ki = 8;
float Kd = 1;

/* ========= PID VARIABLES ========= */
int16_t targetRPM = 300;
int16_t currentRPM = 0;

float pid_integral = 0;
float pid_prev_error = 0;

/* ========= LIMITS ========= */
#define MAX_TORQUE  16384
#define LOOP_TIME   0.01    // 10ms (100Hz)

/* ========= CAN BUFFERS ========= */
uint8_t txBuf[8];
uint8_t rxBuf[8];
unsigned long rxId;
uint8_t rxLen;

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("=== RoboMaster Speed PID Control ===");
  Serial.println("Enter target RPM and press ENTER");

  while (CAN.begin(MCP_ANY, CAN_1000KBPS, MCP_8MHZ) != CAN_OK) {
    Serial.println("CAN init failed, retrying...");
    delay(100);
  }

  CAN.setMode(MCP_NORMAL);
  Serial.println("CAN init success");
}

void loop() {
  readSerialTarget();
  readMotorFeedback();

  int16_t torqueCmd = speedPID(targetRPM, currentRPM);
  sendTorqueCommand(torqueCmd);

  delay(10);  // 100 Hz loop
}

/* ========= SERIAL INPUT ========= */
void readSerialTarget() {
  if (Serial.available()) {
    targetRPM = Serial.parseInt();
    Serial.print("Target RPM set to: ");
    Serial.println(targetRPM);
  }
}

/* ========= SPEED PID ========= */
int16_t speedPID(int16_t target, int16_t measured) {
  float error = target - measured;

  pid_integral += error * LOOP_TIME;
  float derivative = (error - pid_prev_error) / LOOP_TIME;

  float output = (Kp * error) +
                 (Ki * pid_integral) +
                 (Kd * derivative);

  pid_prev_error = error;

  output = constrain(output, -MAX_TORQUE, MAX_TORQUE);
  return (int16_t)output;
}

/* ========= SEND TORQUE COMMAND ========= */
void sendTorqueCommand(int16_t torque) {
  txBuf[0] = torque >> 8;
  txBuf[1] = torque & 0xFF;

  txBuf[2] = 0; txBuf[3] = 0;
  txBuf[4] = 0; txBuf[5] = 0;
  txBuf[6] = 0; txBuf[7] = 0;

  CAN.sendMsgBuf(0x200, 0, 8, txBuf);
}

/* ========= READ MOTOR FEEDBACK ========= */
void readMotorFeedback() {
  if (CAN.checkReceive() == CAN_MSGAVAIL) {
    CAN.readMsgBuf(&rxId, &rxLen, rxBuf);

    if (rxId == 0x201 && rxLen == 8) {
      int16_t angle   = (rxBuf[0] << 8) | rxBuf[1];
      currentRPM      = (rxBuf[2] << 8) | rxBuf[3];
      int16_t current = (rxBuf[4] << 8) | rxBuf[5];
      uint8_t temp    = rxBuf[6];

      Serial.print("RPM: ");
      Serial.print(currentRPM);
      Serial.print(" | TorqueCmd: ");
      Serial.print(speedPID(targetRPM, currentRPM));
      Serial.print(" | Temp: ");
      Serial.print(temp);
      Serial.println(" C");
    }
  }
}
