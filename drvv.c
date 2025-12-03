// モータードライバピン定義 (DRV8833 x2 を想定)
// 必要に応じて変更してください
// DRV8833 No.1 (左側モーター用)
const int Motor_L1_F_PIN = 12; // 左前輪モーター Forward (ESP32のGPIOピン)
const int Motor_L1_B_PIN = 13; // 左前輪モーター Backward (ESP32のGPIOピン)
const int Motor_L2_F_PIN = 14; // 左後輪モーター Forward (ESP32のGPIOピン)
const int Motor_L2_B_PIN = 27; // 左後輪モーター Backward (ESP32のGPIOピン)
const int CONTROL_PIN_15 = 15; // STBY ピン (ESP32のGPIOピン)

// DRV8833 No.2 (右側モーター用)
const int Motor_R1_F_PIN = 32; // 右前輪モーター Forward (ESP32のGPIOピン)
const int Motor_R1_B_PIN = 33; // 右前輪モーター Backward (ESP32のGPIOピン)
const int Motor_R2_F_PIN = 26; // 右後輪モーター Forward (ESP32のGPIOピン)
const int Motor_R2_B_PIN = 25; // 右後輪モーター Backward (ESP32のGPIOピン)
const int CONTROL_PIN_2 = 2;   // STBY ピン (ESP32のGPIOピン)

// 動作状態を定義
enum RobotState {
  STOP,
  FORWARD,
  BACKWARD
  // その他の動作状態は必要に応じて追加してください
};

RobotState currentState = STOP; // 現在のロボットの状態
int Speed = 150;                // モーターの基本速度 (0-255)

// PWM 設定
const int PWM_FREQ = 20000; // 20 kHz
const int PWM_RESOLUTION = 8; // 8-bit -> 0..255
const int MIN_DUTY = 180;    // モータが動き出す下限（0..255）
const int MAX_DUTY = 252;    // 通常走行時のDuty上限（0..255）

// モーター速度設定関数
// pinF: 正転用ピン
// pinB: 逆転用ピン
// speedValue: 速度 (-255 から 255 をとる、0で停止、正で正転、負で逆転)
void setMotorSpeed(int pinF, int pinB, int speedValue) {
  if (speedValue == 0) {
    ledcWrite(pinF, 0);
    ledcWrite(pinB, 0);
    return;
  }

  // speedValue は -255..+255 の範囲を想定
  // ここでは絶対値を取り 0..255 に制限し、PWM の実際のデューティ値 (MIN_DUTY..MAX_DUTY)に線形マッピング
  // 理由:
  // - 小さな PWM 値ではモータが動き出さないため MIN_DUTY を最低値に設定
  // - MAX_DUTY で最大出力に到達するようにマップ
  // ステップの説明:
  // 1) absSpeed: speedValue の絶対値を取り、0..255 に収める (マイナス符号は回転方向で扱う)
  int absSpeed = constrain(abs(speedValue), 0, 255);
  // 2) duty: 0..255 の absSpeed を MIN_DUTY..MAX_DUTY の範囲へ線形変換
  //    式: duty = MIN_DUTY + (absSpeed / 255) * (MAX_DUTY - MIN_DUTY)
  int duty = MIN_DUTY + (absSpeed * (MAX_DUTY - MIN_DUTY)) / 255;
  // 3) 念のため最終的に duty を MIN_DUTY..MAX_DUTY に制限（安全策）
  duty = constrain(duty, MIN_DUTY, MAX_DUTY);

  if (speedValue > 0) {
    // 正転: pinFにPWM、pinBは0
    ledcWrite(pinF, duty);
    ledcWrite(pinB, 0);
  } else {
    // 逆転: pinFは0、pinBにPWM
    ledcWrite(pinF, 0);
    ledcWrite(pinB, duty);
  }
}

void setup() {
  // モーター制御ピンを出力に設定
  pinMode(Motor_L1_F_PIN, OUTPUT);
  pinMode(Motor_L1_B_PIN, OUTPUT);
  pinMode(Motor_L2_F_PIN, OUTPUT);
  pinMode(Motor_L2_B_PIN, OUTPUT);
  pinMode(Motor_R1_F_PIN, OUTPUT);
  pinMode(Motor_R1_B_PIN, OUTPUT);
  pinMode(Motor_R2_F_PIN, OUTPUT);
  pinMode(Motor_R2_B_PIN, OUTPUT);

  // ESP32用PWM(LEDC)の初期化
  // 8つのピンそれぞれにチャネルを割り当てる
  int motorPins[] = {Motor_L1_F_PIN, Motor_L1_B_PIN, Motor_L2_F_PIN, Motor_L2_B_PIN,
                     Motor_R1_F_PIN, Motor_R1_B_PIN, Motor_R2_F_PIN, Motor_R2_B_PIN};
  for (int i = 0; i < 8; ++i) {
    int p = motorPins[i];
    // ledcAttach(pin, freq, resolution) を使い、ピンを直接 PWM 管理下に置く
    ledcAttach(p, PWM_FREQ, PWM_RESOLUTION);
    // 初期は0出力
    ledcWrite(p, 0);
  }

  Serial.begin(115200);
  Serial.println("ESP32 4WD Motor Control - Based on discussion");
  Serial.println("Send command (0-2) or (s,f,b):"); // 動作状態を追加したら、コマンドに加える
  Serial.println("0/s: STOP, 1/f: FORWARD, 2/b: BACKWARD");

  // 初期状態は停止
  setMotorSpeed(Motor_L1_F_PIN, Motor_L1_B_PIN, 0);
  setMotorSpeed(Motor_L2_F_PIN, Motor_L2_B_PIN, 0);
  setMotorSpeed(Motor_R1_F_PIN, Motor_R1_B_PIN, 0);
  setMotorSpeed(Motor_R2_F_PIN, Motor_R2_B_PIN, 0);

  // STBY ピンを有効化
  pinMode(CONTROL_PIN_2, OUTPUT);
  pinMode(CONTROL_PIN_15, OUTPUT);
  digitalWrite(CONTROL_PIN_2, HIGH);
  digitalWrite(CONTROL_PIN_15, HIGH);
}

void loop() {
  // シリアルポートからコマンドを受信して状態を変更する
  if (Serial.available() > 0) {
    char command = Serial.read();
    // 改行文字は無視
    if (command == '\r' || command == '\n') {
      return;
    }
    switch (command) {
      case '0': case 's': currentState = STOP; break;
      case '1': case 'f': currentState = FORWARD; break;
      case '2': case 'b': currentState = BACKWARD; break;
      default:
        Serial.println("Invalid command"); // 必要に応じてコメント解除
        return; 
    }
    // Serial.print("Command received: "); // 必要に応じてコメント解除
    // Serial.print(command); // 必要に応じてコメント解除
  }
  // 現在の状態に基づいてモーターを制御
  switch (currentState) {
    case STOP:
      setMotorSpeed(Motor_L1_F_PIN, Motor_L1_B_PIN, 0);
      setMotorSpeed(Motor_L2_F_PIN, Motor_L2_B_PIN, 0);
      setMotorSpeed(Motor_R1_F_PIN, Motor_R1_B_PIN, 0);
      setMotorSpeed(Motor_R2_F_PIN, Motor_R2_B_PIN, 0);
      // Serial.println("State: STOP"); // 必要に応じてコメント解除
      break;
    case FORWARD:
      setMotorSpeed(Motor_L1_F_PIN, Motor_L1_B_PIN, Speed);
      setMotorSpeed(Motor_L2_F_PIN, Motor_L2_B_PIN, Speed);
      setMotorSpeed(Motor_R1_F_PIN, Motor_R1_B_PIN, Speed);
      setMotorSpeed(Motor_R2_F_PIN, Motor_R2_B_PIN, Speed);
      // Serial.println("State: FORWARD"); // 必要に応じてコメント解除
      break;
    case BACKWARD:
      setMotorSpeed(Motor_L1_F_PIN, Motor_L1_B_PIN, -Speed);
      setMotorSpeed(Motor_L2_F_PIN, Motor_L2_B_PIN, -Speed);
      setMotorSpeed(Motor_R1_F_PIN, Motor_R1_B_PIN, -Speed);
      setMotorSpeed(Motor_R2_F_PIN, Motor_R2_B_PIN, -Speed);
      // Serial.println("State: BACKWARD"); // 必要に応じてコメント解除
    // 動作状態を追加する場合は上と同様に記述する
      break;
  }
  // 状態表示のためのシリアル出力を有効にしている場合、
  // loopの最後に短いdelayを入れるとシリアルモニタが見やすくなります。
  // 実際のロボット制御では、このdelayは不要な場合や、より短い値にする場合があります。
  if (Serial) { // Serialが初期化されているか確認 (ESP32では通常問題ない)
      // 頻繁な状態変化がない限り、delayは最小限にするか、他の処理と組み合わせる
      // delay(50); // デバッグ用に一時的に有効化する場合
  }
}