// ===================== モータードライバ設定 =====================
// DRV8833 No.1 (左側モーター用)
const int Motor_L1_F_PIN = 12; // 左前輪モーター Forward
const int Motor_L1_B_PIN = 13; // 左前輪モーター Backward
const int Motor_L2_F_PIN = 14; // 左後輪モーター Forward
const int Motor_L2_B_PIN = 27; // 左後輪モーター Backward
const int CONTROL_PIN_15 = 15; // 左側DRV8833のnSLEEP/STBY

// DRV8833 No.2 (右側モーター用)
const int Motor_R1_F_PIN = 32; // 右前輪モーター Forward
const int Motor_R1_B_PIN = 33; // 右前輪モーター Backward
const int Motor_R2_F_PIN = 26; // 右後輪モーター Forward
const int Motor_R2_B_PIN = 25; // 右後輪モーター Backward
const int CONTROL_PIN_2  = 2;  // 右側DRV8833のnSLEEP/STBY

// PWM 設定
const int PWM_FREQ       = 20000; // 20 kHz
const int PWM_RESOLUTION = 8;     // 8-bit -> 0..255
const int MIN_DUTY       = 180;   // モータが動き出す下限（0..255）
const int MAX_DUTY       = 252;   // 通常走行時のDuty上限（0..255）

// ===================== フォトリフレクタ設定 =====================
// 必要に応じてピン番号は変更
#define PR_1_PIN 23
#define PR_2_PIN 22
#define PR_3_PIN 21
#define PR_4_PIN 19
#define PR_5_PIN 18
#define PR_6_PIN 5
#define PR_7_PIN 17
#define PR_8_PIN 16

const int sensor_pins[8] = {
  PR_1_PIN, PR_2_PIN, PR_3_PIN, PR_4_PIN,
  PR_5_PIN, PR_6_PIN, PR_7_PIN, PR_8_PIN
};

// センサの重み（左がマイナス、右がプラス）
// センサの並びが [一番左 ... 一番右] になるように配線すると扱いやすい
const int sensor_weights[8] = {-3, -2, -1, 0, 0, 1, 2, 3};

// センサーの論理反転が必要な場合は 1 にする
// 例: 白 = 1, 黒 = 0 のモジュール → 1にして使う
const int INVERT_SENSOR_LOGIC = 0;  // 0: そのまま, 1: 0/1を反転

// ===================== ライントレース用パラメータ =====================
const int   BASE_SPEED = 200;   // 基本速度（0〜255）: 速すぎたら下げる
const float KP         = 35.0;  // ラインからのズレに対する「曲がり量」係数（大きいほどキビキビ）

// ラインを見失った時の捜索用
const int LOST_LINE_TURN_SPEED = 120;  // 探すときの旋回速度

// 内部状態
float lastError = 0.0;

// ===================== モーター制御関数 =====================
// pinF: 正転用ピン / pinB: 逆転用ピン
// speedValue: -255〜+255（+で正転、-で逆転、0で停止）
void setMotorSpeed(int pinF, int pinB, int speedValue) {
  if (speedValue == 0) {
    ledcWrite(pinF, 0);
    ledcWrite(pinB, 0);
    return;
  }

  int absSpeed = constrain(abs(speedValue), 0, 255);

  int duty = MIN_DUTY + (absSpeed * (MAX_DUTY - MIN_DUTY)) / 255;
  duty = constrain(duty, MIN_DUTY, MAX_DUTY);

  if (speedValue > 0) {
    // 正転
    ledcWrite(pinF, duty);
    ledcWrite(pinB, 0);
  } else {
    // 逆転
    ledcWrite(pinF, 0);
    ledcWrite(pinB, duty);
  }
}

// ===================== setup =====================
void setup() {
  // モーター制御ピンを出力設定
  pinMode(Motor_L1_F_PIN, OUTPUT);
  pinMode(Motor_L1_B_PIN, OUTPUT);
  pinMode(Motor_L2_F_PIN, OUTPUT);
  pinMode(Motor_L2_B_PIN, OUTPUT);
  pinMode(Motor_R1_F_PIN, OUTPUT);
  pinMode(Motor_R1_B_PIN, OUTPUT);
  pinMode(Motor_R2_F_PIN, OUTPUT);
  pinMode(Motor_R2_B_PIN, OUTPUT);

  // ESP32 PWM 初期化（ピン直指定の新しい書き方）
  int motorPins[] = {
    Motor_L1_F_PIN, Motor_L1_B_PIN,
    Motor_L2_F_PIN, Motor_L2_B_PIN,
    Motor_R1_F_PIN, Motor_R1_B_PIN,
    Motor_R2_F_PIN, Motor_R2_B_PIN
  };
  for (int i = 0; i < 8; ++i) {
    int p = motorPins[i];
    ledcAttach(p, PWM_FREQ, PWM_RESOLUTION);
    ledcWrite(p, 0); // 初期は停止
  }

  // フォトリフレクタのピンを入力設定
  for (int i = 0; i < 8; i++) {
    // オープンコレクタ型なら INPUT_PULLUP にした方が良い場合もある
    pinMode(sensor_pins[i], INPUT);
  }

  // DRV8833 の nSLEEP/STBY を有効化
  pinMode(CONTROL_PIN_2, OUTPUT);
  pinMode(CONTROL_PIN_15, OUTPUT);
  digitalWrite(CONTROL_PIN_2, HIGH);
  digitalWrite(CONTROL_PIN_15, HIGH);

  Serial.begin(115200);
  Serial.println("Line Tracer Start");
}

// ===================== センサ読み取り & 誤差計算 =====================
bool readLineError(float &errorOut) {
  int sensor_value[8];
  int sumActive = 0;
  int weightedSum = 0;

  Serial.print("S: [");
  for (int i = 0; i < 8; i++) {
    int v = digitalRead(sensor_pins[i]);
    if (INVERT_SENSOR_LOGIC) {
      v = 1 - v;  // 論理反転（必要な場合）
    }
    sensor_value[i] = v;

    Serial.print(v);
    if (i < 7) Serial.print(",");

    if (v == 1) {
      sumActive += 1;
      weightedSum += sensor_weights[i];
    }
  }
  Serial.print("]  ");

  if (sumActive == 0) {
    // 1個もラインを検出していない → ラインロスト扱い
    Serial.println("No line detected");
    return false;
  }

  // センサ重みの平均値 → error
  // 左に寄ると負の値、右に寄ると正の値になる
  errorOut = (float)weightedSum / (float)sumActive;
  Serial.print("error = ");
  Serial.println(errorOut);
  return true;
}

// ===================== loop（メイン制御） =====================
void loop() {
  float error;
  bool hasLine = readLineError(error);

  int leftSpeed  = 0;
  int rightSpeed = 0;

  if (hasLine) {
    // ラインを検出している場合：P制御で左右の速度を変える
    float steer = KP * error;  // errorに比例して曲がる量を計算

    // 左右のモーター速度に反映（右にライン → 右を遅く/左を速く、など）
    leftSpeed  = BASE_SPEED - (int)steer;
    rightSpeed = BASE_SPEED + (int)steer;

    // 速度を安全範囲に制限
    leftSpeed  = constrain(leftSpeed,  -255, 255);
    rightSpeed = constrain(rightSpeed, -255, 255);

    lastError = error;
  } else {
    // ラインを見失ったとき：最後に見えていた方向に少し旋回して探す
    if (lastError >= 0) {
      // ラインは右側にあった → 右回りでぐるっと探す
      leftSpeed  =  LOST_LINE_TURN_SPEED;
      rightSpeed = -LOST_LINE_TURN_SPEED;
    } else {
      // ラインは左側にあった → 左回りで探す
      leftSpeed  = -LOST_LINE_TURN_SPEED;
      rightSpeed =  LOST_LINE_TURN_SPEED;
    }
  }

  // 計算した速度で4輪を駆動（左右は同じ速度を使う）
  setMotorSpeed(Motor_L1_F_PIN, Motor_L1_B_PIN, leftSpeed);
  setMotorSpeed(Motor_L2_F_PIN, Motor_L2_B_PIN, leftSpeed);
  setMotorSpeed(Motor_R1_F_PIN, Motor_R1_B_PIN, rightSpeed);
  setMotorSpeed(Motor_R2_F_PIN, Motor_R2_B_PIN, rightSpeed);

  // ループ周期（10〜20msくらいが目安）
  delay(20);
}
