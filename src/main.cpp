#include <esp_timer.h>
#include <Arduino.h>

const int frequency = 30000;      // Частота ШИМ (30 кГц)
const int resolution = 8;         // Разрешение ШИМ (8 бит -> 0..255)
const int PPR = 278;               // Количество импульсов энкодера на оборот
const int pullingSpeed = 200;     // Скорость наматывания (макс)
const int unwindingSpeed = 100;   // Скорость разматывания (чуть меньше для натяжения)
const int minRPM = 100;           // Минимальные обороты для определения "зажевания"

const int MOTOR1_PIN1 = 26;
const int MOTOR1_PIN2 = 25;
const int MOTOR1_ENABLE = 17;
const int MOTOR1_HALL1 = 23;
const int MOTOR1_HALL2 = 19;   
const int MOTOR1_BUTTON = 21;


const int MOTOR2_PIN1 = 33;
const int MOTOR2_PIN2 = 32;
const int MOTOR2_ENABLE = 27;
const int MOTOR2_HALL1 = 18;
const int MOTOR2_HALL2 = 16;
const int MOTOR2_BUTTON = 22;

class Motor {
public:
  const int pinA, pinB;
  const int pwmPin;
  const int hallPin;
  const int btnPin;
  const int pwmChannel;

  volatile unsigned long pulseCount = 0;
  unsigned long lastPulseTime = 0;
  float currentRPM = 0.0;
  bool isMoving = false;

  Motor(int a, int b, int pwm, int hall, int btn, int channel)
    : pinA(a), pinB(b), pwmPin(pwm), hallPin(hall), btnPin(btn), pwmChannel(channel) {}

  void init() {
    pinMode(pinA, OUTPUT);
    pinMode(pinB, OUTPUT);
    pinMode(pwmPin, OUTPUT);
    pinMode(btnPin, INPUT);           // Кнопка на 3.3V
    pinMode(hallPin, INPUT_PULLUP);

    ledcSetup(pwmChannel, frequency, resolution);
    ledcAttachPin(pwmPin, pwmChannel);
    ledcWrite(pwmChannel, 0);
  }

  void pull(int speed) {
    digitalWrite(pinA, HIGH);
    digitalWrite(pinB, LOW);
    ledcWrite(pwmChannel, constrain(speed, 0, 255));
    isMoving = true;
  }

  void unwind(int speed) {
    digitalWrite(pinA, LOW);
    digitalWrite(pinB, HIGH);
    ledcWrite(pwmChannel, constrain(speed, 0, 255));
    isMoving = true;
  }

  void stop() {
    digitalWrite(pinA, LOW);
    digitalWrite(pinB, LOW);
    ledcWrite(pwmChannel, 0);
    isMoving = false;
  }

  bool isButtonPressed() {
    int sum = 0;
    for (int i = 0; i < 30; i++) {
      sum += digitalRead(btnPin);  // HIGH (1) при нажатии на 3.3V
      delay(1);
    }
    return (sum > 25);
  }
};


Motor motor1(MOTOR1_PIN1, MOTOR1_PIN2, MOTOR1_ENABLE, MOTOR1_HALL1, MOTOR1_BUTTON, 0);
Motor motor2(MOTOR2_PIN1, MOTOR2_PIN2, MOTOR2_ENABLE, MOTOR2_HALL1, MOTOR2_BUTTON, 1);


esp_timer_handle_t speedCalcTimer = nullptr;
esp_timer_handle_t controlLoopTimer = nullptr;


volatile bool speedCalcFlag = false;
volatile bool controlLoopFlag = false;


enum GripperState {
  IDLE,
  START_GRAB,
  GRABBING,
  HOLDING,
  RELEASING
};
GripperState state = IDLE;
unsigned long stateStartTime = 0;


void IRAM_ATTR hallISR_motor1() {
  motor1.pulseCount++;
  motor1.lastPulseTime = micros();
}

void IRAM_ATTR hallISR_motor2() {
  motor2.pulseCount++;
  motor2.lastPulseTime = micros();
}


float calculateRPM(Motor &m, unsigned long timeDelta_ms) {
  if (timeDelta_ms < 50) return m.currentRPM;

  unsigned long pulses;
  
  noInterrupts();
  pulses = m.pulseCount;
  m.pulseCount = 0;
  interrupts();

  if (pulses == 0) {
    
    if (millis() - m.lastPulseTime > 500) {
      m.currentRPM = 0.0;
    }
  } else {
    float timeMin = timeDelta_ms / 60000.0;
    float revolutions = pulses / (float)PPR;
    m.currentRPM = revolutions / timeMin;
  }
  return m.currentRPM;
}


void onSpeedTimer(void *arg) {
  speedCalcFlag = true;
}

void onControlTimer(void *arg) {
  controlLoopFlag = true;
}


void updateGripper() {
  static unsigned long lastCalcTime1 = 0, lastCalcTime2 = 0;
  unsigned long now = millis();

  // Расчёт RPM для каждого мотора не чаще чем раз в 100 мс
  if (now - lastCalcTime1 >= 100) {
    calculateRPM(motor1, now - lastCalcTime1);
    lastCalcTime1 = now;
  }
  if (now - lastCalcTime2 >= 100) {
    calculateRPM(motor2, now - lastCalcTime2);
    lastCalcTime2 = now;
  }

  // Конечный автомат
  switch (state) {
    case IDLE:
      if (now - stateStartTime < 500) {
          break;  // Игнорируем ложные срабатывания
      }
      
      if (motor1.isButtonPressed()) {
        state = START_GRAB;
        stateStartTime = now;
      }
      break;

    case START_GRAB:
      // Оба мотора наматывают трос (спираль сжимается)
      motor1.pull(pullingSpeed);
      motor2.pull(pullingSpeed);
      if (now - stateStartTime > 300) { // 300 мс начальной активации
        state = GRABBING;
        stateStartTime = now;
      }
      break;

    case GRABBING:
      // Продолжаем наматывать, следим за оборотами
      // Если обороты упали ниже minRPM - объект схвачен
      if (motor1.currentRPM < minRPM && motor2.currentRPM < minRPM) {
        state = HOLDING;
        stateStartTime = now;
        
        motor1.pull(100);    // Удерживающий момент
        motor2.pull(100);
      }
    
      if (now - stateStartTime > 3000) {
        state = HOLDING;
      }
      break;

    case HOLDING:
      
      if (now - stateStartTime > 3000) {
        state = RELEASING;
        stateStartTime = now;
      }
      break;

    case RELEASING:
      
      motor1.unwind(unwindingSpeed);
      motor2.unwind(unwindingSpeed);
      if (now - stateStartTime > 4000) {
        motor1.stop();
        motor2.stop();
        state = IDLE;
        stateStartTime = now;
      }
      break;
  }

  
  static unsigned long lastPrint = 0;
  if (now - lastPrint > 500) {
    Serial.print("State: ");
    Serial.print(state);
    Serial.print("  RPM1: ");
    Serial.print(motor1.currentRPM);
    Serial.print("  RPM2: ");
    Serial.println(motor2.currentRPM);
    lastPrint = now;
  }
}


void setup() {
    pinMode(MOTOR1_PIN1, OUTPUT);
  pinMode(MOTOR1_PIN2, OUTPUT);
  pinMode(MOTOR1_ENABLE, OUTPUT);
  
  pinMode(MOTOR2_PIN1, OUTPUT);
  pinMode(MOTOR2_PIN2, OUTPUT);
  pinMode(MOTOR2_ENABLE, OUTPUT);
  
  
  digitalWrite(MOTOR1_PIN1, LOW);
  digitalWrite(MOTOR1_PIN2, LOW);
  digitalWrite(MOTOR1_ENABLE, LOW);
  
  digitalWrite(MOTOR2_PIN1, LOW);
  digitalWrite(MOTOR2_PIN2, LOW);
  digitalWrite(MOTOR2_ENABLE, LOW);
  
  
  Serial.begin(115200);
  Serial.println("Initializing...");
  
  
  delay(100);  
  
  
  ledcSetup(0, frequency, resolution);
  ledcAttachPin(MOTOR1_ENABLE, 0);
  ledcAttachPin(MOTOR2_ENABLE, 1);  
  ledcWrite(0, 0);
  ledcWrite(1, 0);
  Serial.begin(115200);
  Serial.println("Гибкий захват-щупальце v2.0 (таймеры+прерывания)");

  // Инициализация моторов
  motor1.init();
  motor2.init();

  
  attachInterrupt(digitalPinToInterrupt(motor1.hallPin), hallISR_motor1, FALLING);
  attachInterrupt(digitalPinToInterrupt(motor2.hallPin), hallISR_motor2, FALLING);

  
  const esp_timer_create_args_t speedTimerArgs = {
      .callback = &onSpeedTimer,
      .name = "speedTimer"
  };
  esp_timer_create(&speedTimerArgs, &speedCalcTimer);
  esp_timer_start_periodic(speedCalcTimer, 100000); // 100 мс

  const esp_timer_create_args_t controlTimerArgs = {
      .callback = &onControlTimer,
      .name = "controlTimer"
  };
  esp_timer_create(&controlTimerArgs, &controlLoopTimer);
  esp_timer_start_periodic(controlLoopTimer, 20000); // 20 мс — быстрый контроль

  Serial.println("Инициализация завершена");
}

void loop() {
  
  if (speedCalcFlag) {
    speedCalcFlag = false;
    
  }

  if (controlLoopFlag) {
    controlLoopFlag = false;
    updateGripper();   
  }

  
  delay(5);
}