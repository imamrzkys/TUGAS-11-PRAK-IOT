#include <WiFi.h>
#include <PubSubClient.h>
#include <ESP32Servo.h>
#include <Wire.h>
#include <math.h>

// Konfigurasi Wi-Fi Virtual Wokwi
const char* ssid = "Wokwi-GUEST";
const char* password = "";

// Konfigurasi Broker MQTT Publik
const char* mqtt_server = "broker.hivemq.com";
const int mqtt_port = 1883;

// Ganti dengan ID unik masing-masing (harus sama dengan di index.html)
const String DEVICE_ID = "drone_iot_01";

WiFiClient espClient;
PubSubClient client(espClient);

// 4 Objek Servo sebagai representasi sinyal ESC BLDC
Servo escM1, escM2, escM3, escM4;

// Pemetaan Pin GPIO ESP32 (sesuai diagram.json sebelumnya)
const int pinM1 = 32; // Front-Left (CW)
const int pinM2 = 33; // Front-Right (CCW)
const int pinM3 = 25; // Rear-Right (CW)
const int pinM4 = 26; // Rear-Left (CCW)
const int pinLedArm = 4;

// Alamat I2C Sensor IMU MPU6050
const int MPU_ADDR = 0x68;

// Variabel status dan perintah terbang dari Web Dashboard
bool isArmed = false;
bool stabEnabled = true;

int cmdThrottle = 0;   // 0 - 100 %
float cmdRoll = 0.0;   // -30 hingga +30 derajat
float cmdPitch = 0.0;  // -30 hingga +30 derajat
float cmdYaw = 0.0;    // -30 hingga +30 deg/s

// Variabel hasil pembacaan sensor MPU6050
float actualRoll = 0.0;
float actualPitch = 0.0;
float actualGyroZ = 0.0;

// Nilai PWM ESC aktif (1000 - 2000 us)
int pwmM1 = 1000, pwmM2 = 1000, pwmM3 = 1000, pwmM4 = 1000;

// Penguatan kendali proporsional (Kp) untuk Auto-Level
const float KP_ROLL = 3.5;
const float KP_PITCH = 3.5;
const float KP_YAW = 2.0;

// Timer & flag pembaruan non-blocking
unsigned long lastTelemetryMs = 0;
unsigned long lastLoopMs = 0;
bool needMixerUpdate = false;
bool forceTelemetry = false;

int16_t readInt16I2C() {
  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();
  return (int16_t)((hi << 8) | lo);
}

void initMPU6050() {
  Wire.begin(21, 22);
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B); // Register PWR_MGMT_1
  Wire.write(0x00); // Bangunkan MPU6050 dari mode sleep
  Wire.endTransmission(true);
}

void readMPU6050() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B); // Register awal ACCEL_XOUT_H
  if (Wire.endTransmission(false) != 0) {
    return;
  }

  Wire.requestFrom(MPU_ADDR, 14, true);
  if (Wire.available() < 14) {
    return;
  }

  float ax = readInt16I2C() / 16384.0;
  float ay = readInt16I2C() / 16384.0;
  float az = readInt16I2C() / 16384.0;
  readInt16I2C(); // Lewati register suhu internal
  readInt16I2C(); // Gyro X
  readInt16I2C(); // Gyro Y
  float gz = readInt16I2C() / 131.0;

  actualRoll = atan2(ay, az) * 180.0 / PI;
  actualPitch = atan2(-ax, sqrt(ay * ay + az * az)) * 180.0 / PI;
  actualGyroZ = gz;
}

void disarmDrone() {
  isArmed = false;
  cmdThrottle = 0;
  pwmM1 = pwmM2 = pwmM3 = pwmM4 = 1000;
  escM1.writeMicroseconds(1000);
  escM2.writeMicroseconds(1000);
  escM3.writeMicroseconds(1000);
  escM4.writeMicroseconds(1000);
  digitalWrite(pinLedArm, LOW);
}

void updateMotorMixer() {
  if (!isArmed || cmdThrottle <= 0) {
    pwmM1 = pwmM2 = pwmM3 = pwmM4 = 1000;
    digitalWrite(pinLedArm, isArmed ? HIGH : LOW);
  } else {
    digitalWrite(pinLedArm, HIGH);

    // Konversi persen throttle (0-100%) ke rentang pulsa ESC (1000-2000 us)
    int basePWM = 1000 + (cmdThrottle * 10);

    float rollOut = 0.0;
    float pitchOut = 0.0;
    float yawOut = 0.0;

    if (stabEnabled) {
      // Koreksi otomatis berdasarkan selisih sudut perintah vs MPU6050
      rollOut = (cmdRoll - actualRoll) * KP_ROLL;
      pitchOut = (cmdPitch - actualPitch) * KP_PITCH;
      yawOut = (cmdYaw - actualGyroZ) * KP_YAW;
    } else {
      // Mode manual langsung tanpa umpan balik IMU
      rollOut = cmdRoll * 3.0;
      pitchOut = cmdPitch * 3.0;
      yawOut = cmdYaw * 2.5;
    }

    // Rumus Quadcopter X-Frame Motor Mixing
    pwmM1 = constrain((int)(basePWM + rollOut - pitchOut - yawOut), 1000, 2000); // FL (CW)
    pwmM2 = constrain((int)(basePWM - rollOut - pitchOut + yawOut), 1000, 2000); // FR (CCW)
    pwmM3 = constrain((int)(basePWM - rollOut + pitchOut - yawOut), 1000, 2000); // RR (CW)
    pwmM4 = constrain((int)(basePWM + rollOut + pitchOut + yawOut), 1000, 2000); // RL (CCW)
  }

  escM1.writeMicroseconds(pwmM1);
  escM2.writeMicroseconds(pwmM2);
  escM3.writeMicroseconds(pwmM3);
  escM4.writeMicroseconds(pwmM4);
}

void publishTelemetry() {
  if (!client.connected()) return;

  char payload[160];
  snprintf(
    payload,
    sizeof(payload),
    "{\"arm\":%d,\"stab\":%d,\"thr\":%d,\"m1\":%d,\"m2\":%d,\"m3\":%d,\"m4\":%d,\"r\":%.1f,\"p\":%.1f,\"gz\":%.1f}",
    isArmed ? 1 : 0,
    stabEnabled ? 1 : 0,
    cmdThrottle,
    pwmM1, pwmM2, pwmM3, pwmM4,
    actualRoll, actualPitch, actualGyroZ
  );

  String teleTopic = "praktikum/" + DEVICE_ID + "/telemetry";
  client.publish(teleTopic.c_str(), payload);
}

void setup_wifi() {
  Serial.print("Menghubungkan ke Wi-Fi ");
  Serial.println(ssid);
  WiFi.begin(ssid, password);

  while (WiFi.status() != WL_CONNECTED) {
    delay(400);
    Serial.print(".");
  }

  Serial.println("\nWi-Fi Terhubung! IP: " + WiFi.localIP().toString());
}

void callback(char* topic, byte* payload, unsigned int length) {
  String topik = String(topic);
  String pesan = "";
  for (unsigned int i = 0; i < length; i++) {
    pesan += (char)payload[i];
  }
  pesan.trim();

  if (topik.endsWith("/failsafe") || pesan.equalsIgnoreCase("STOP")) {
    disarmDrone();
    forceTelemetry = true;
    Serial.println("[FAILSAFE] EMERGENCY STOP diaktifkan!");
    return;
  }

  if (topik.endsWith("/arm")) {
    if (pesan == "1") {
      isArmed = true;
      Serial.println("[STATUS] Drone ARMED.");
    } else {
      disarmDrone();
      Serial.println("[STATUS] Drone DISARMED.");
    }
    needMixerUpdate = true;
    forceTelemetry = true;
  } else if (topik.endsWith("/stab")) {
    stabEnabled = (pesan == "1");
    Serial.println(stabEnabled ? "[MODE] Auto-Level AKTIF" : "[MODE] Manual (Acro)");
    needMixerUpdate = true;
    forceTelemetry = true;
  } else if (topik.endsWith("/throttle")) {
    cmdThrottle = constrain(pesan.toInt(), 0, 100);
    needMixerUpdate = true;
    forceTelemetry = true;
  } else if (topik.endsWith("/roll")) {
    cmdRoll = constrain(pesan.toFloat(), -30.0, 30.0);
    needMixerUpdate = true;
    forceTelemetry = true;
  } else if (topik.endsWith("/pitch")) {
    cmdPitch = constrain(pesan.toFloat(), -30.0, 30.0);
    needMixerUpdate = true;
    forceTelemetry = true;
  } else if (topik.endsWith("/yaw")) {
    cmdYaw = constrain(pesan.toFloat(), -30.0, 30.0);
    needMixerUpdate = true;
    forceTelemetry = true;
  }
}

void reconnect() {
  // Jika koneksi terputus saat terbang, langsung aktifkan Failsafe DISARM
  if (isArmed) {
    disarmDrone();
    Serial.println("[FAILSAFE] Koneksi MQTT putus! Motor dimatikan otomatis.");
  }

  while (!client.connected()) {
    Serial.print("Menghubungkan ke Broker MQTT...");
    String clientId = "ESP32Drone-" + String(random(0xffff), HEX);

    if (client.connect(clientId.c_str())) {
      Serial.println(" Terhubung!");
      String subTopic = "praktikum/" + DEVICE_ID + "/cmd/#";
      client.subscribe(subTopic.c_str());
      Serial.println("Subscribe: " + subTopic);
      forceTelemetry = true;
    } else {
      Serial.print(" Gagal, rc=");
      Serial.println(client.state());
      delay(2000);
    }
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(pinLedArm, OUTPUT);
  digitalWrite(pinLedArm, LOW);

  initMPU6050();

  // Konfigurasi sinyal PWM 50 Hz standar ESC (1000 - 2000 us)
  escM1.setPeriodHertz(50);
  escM2.setPeriodHertz(50);
  escM3.setPeriodHertz(50);
  escM4.setPeriodHertz(50);

  escM1.attach(pinM1, 1000, 2000);
  escM2.attach(pinM2, 1000, 2000);
  escM3.attach(pinM3, 1000, 2000);
  escM4.attach(pinM4, 1000, 2000);

  disarmDrone();
  setup_wifi();
  client.setServer(mqtt_server, mqtt_port);
  client.setKeepAlive(60); // Lebih tahan terhadap kecepatan simulasi Wokwi yang rendah
  client.setCallback(callback);
}

void loop() {
  if (!client.connected()) {
    reconnect();
  }
  client.loop();

  unsigned long now = millis();

  // Pembacaan MPU6050 setiap 100 ms (lebih ringan di simulasi browser)
  if (now - lastLoopMs >= 100) {
    lastLoopMs = now;
    readMPU6050();
    needMixerUpdate = true;
  }

  // Hitung ulang Motor Mixer segera saat ada perintah baru atau pembaruan sensor
  if (needMixerUpdate) {
    needMixerUpdate = false;
    updateMotorMixer();
  }

  // Kirim telemetri cepat saat ada perubahan perintah (maks. tiap 100 ms), atau periodik tiap 1000 ms
  if ((forceTelemetry && (now - lastTelemetryMs >= 100)) || (now - lastTelemetryMs >= 1000)) {
    lastTelemetryMs = now;
    forceTelemetry = false;
    publishTelemetry();
  }
}