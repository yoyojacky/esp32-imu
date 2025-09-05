#include <Arduino.h>
#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"
#include "Wire.h"
#include <ESP32Servo.h>
#include <WiFi.h>
#include <WiFiUdp.h>

#define INTERRUPT_PIN 16

const char *ssid     = "HUAWEI-B4NKSR";
const char *password = "stm32f429";
WiFiUDP        udp;
const uint16_t udpPort = 3000;          // 任意>1024
IPAddress      broadcastIp;             // 自动计算

void setup_UDP(){
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) delay(500);
  // 计算广播地址 192.168.x.255
  IPAddress ip = WiFi.localIP();
  IPAddress mask = WiFi.subnetMask();
  broadcastIp = ip | ~mask;
  udp.begin(udpPort);
}

MPU6050 mpu;
volatile bool mpuInterrupt = false;
bool dmpReady = false;
uint8_t mpuIntStatus;
uint8_t devStatus;
uint16_t packetSize;
uint8_t fifoBuffer[64];

Quaternion q;
VectorFloat gravity;
float ypr[3]; // [yaw, pitch, roll]

Servo servoYaw, servoPitch, servoRoll;

const uint8_t PIN_YAW = 25;
const uint8_t PIN_PITCH = 26;
const uint8_t PIN_ROLL = 27;

// RGB led light
const uint8_t Blue = 5;
const uint8_t Green = 19;
const uint8_t Red = 18;

void IRAM_ATTR dmpDataReady() {
    mpuInterrupt = true;
}

void setup() {
    Serial.begin(115200);
    Wire.begin(21, 22);
    Wire.setClock(400000);

	servoYaw.attach(PIN_YAW);
	servoPitch.attach(PIN_PITCH);
	servoRoll.attach(PIN_ROLL);

	servoYaw.write(90);
	servoPitch.write(90);
	servoRoll.write(90);

	pinMode(Blue, OUTPUT);
	pinMode(Green, OUTPUT);
	pinMode(Red, OUTPUT);
	digitalWrite(Blue, LOW);
	digitalWrite(Green, LOW);
	digitalWrite(Red, LOW);
	digitalWrite(Red, HIGH);

    mpu.initialize();
    if (!mpu.testConnection()) {
        Serial.println("MPU6050连接失败！");
        while (1);
    }

    devStatus = mpu.dmpInitialize();
    if (devStatus != 0) {
        Serial.printf("DMP初始化失败，状态码：%d\n", devStatus);
        while (1);
    }

    mpu.setXGyroOffset(220);
    mpu.setYGyroOffset(76);
    mpu.setZGyroOffset(-85);
    mpu.setZAccelOffset(1788);

    mpu.CalibrateAccel(6);
    mpu.CalibrateGyro(6);
    mpu.setDMPEnabled(true);

    pinMode(INTERRUPT_PIN, INPUT);
    attachInterrupt(digitalPinToInterrupt(INTERRUPT_PIN), dmpDataReady, RISING);
    mpuIntStatus = mpu.getIntStatus();
    dmpReady = true;
    packetSize = mpu.dmpGetFIFOPacketSize();

    Serial.println("ESP32 + MPU6050 DMP 初始化完成！");
	digitalWrite(Red, LOW);
	digitalWrite(Green, HIGH);
	delay(2000);
	setup_UDP();
}

void sendYPR(float y,float p,float r){
  char buf[64];
  snprintf(buf,sizeof(buf),"Y%.2fP%.2fR%.2f",y,p,r);
  udp.beginPacket(broadcastIp, udpPort);
  udp.write((uint8_t*)buf, strlen(buf));
  udp.endPacket();
}

void loop() {
	digitalWrite(Green, LOW);
	digitalWrite(Blue, HIGH);

    if (!dmpReady) return;

	uint16_t fifoCount = mpu.getFIFOCount();

    if (!mpuInterrupt && fifoCount < packetSize) return;

    mpuInterrupt = false;
    mpuIntStatus = mpu.getIntStatus();

    if ((mpuIntStatus & 0x10) || fifoCount == 1024) {
        mpu.resetFIFO();
        Serial.println("FIFO溢出！");
        return;
    }

    if (mpuIntStatus & 0x02) {
        while (fifoCount < packetSize) fifoCount = mpu.getFIFOCount();
        mpu.getFIFOBytes(fifoBuffer, packetSize);
        fifoCount -= packetSize;

        mpu.dmpGetQuaternion(&q, fifoBuffer);
        mpu.dmpGetGravity(&gravity, &q);
        mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);

        //Serial.print("Yaw: "); Serial.print(ypr[0] * 180/M_PI);
        //Serial.print(" Pitch: "); Serial.print(ypr[1] * 180/M_PI);
        //Serial.print(" Roll: "); Serial.println(ypr[2] * 180/M_PI);

		// 替换原来的 3 行 Serial.print
		Serial.printf("Y%.2fP%.2fR%.2f\n",   // 以 Y 开头，固定大写
              ypr[0] * 180 / M_PI,
              ypr[1] * 180 / M_PI,
              ypr[2] * 180 / M_PI);

		sendYPR(ypr[0]*180/M_PI, ypr[1]*180/M_PI, ypr[2]*180/M_PI);
		
		int yawDeg = constrain((int)(ypr[0] * 180 / M_PI) + 90, 0, 180);
		int pitchDeg = constrain((int)(ypr[1] * 180 / M_PI) + 90, 0, 180);
		int rollDeg = constrain((int)(ypr[2] * 180 / M_PI) + 90, 0, 180);

		servoYaw.write(yawDeg);
		servoPitch.write(pitchDeg);
		servoRoll.write(rollDeg);
		digitalWrite(Blue, LOW);
    }
}
