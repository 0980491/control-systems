#include <Arduino.h>

// ─── PINES ───────────────────────────────────────────
#define TRIG_PIN     2    // D2
#define ECHO_PIN     5    // D5
#define ESC_PIN      14 

#define ESC_MIN_US   1000
#define ESC_VUELO_US 1300 

#define TIEMPO_ARMADO_MS  3000
#define TIEMPO_MOTOR_MS   8000

// ─── PWM ─────────────────────────────────────────────
#define PWM_CHANNEL    0
#define PWM_FREQ       50
#define PWM_BITS       16
// Período = 1/50Hz = 20000µs → duty = us * 65535 / 20000
#define US_TO_DUTY(us) ((uint32_t)((uint32_t)(us) * 65535UL / 20000UL))

// ─────────────────────────────────────────────────────

long medirDistanciaCM() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duracion = pulseIn(ECHO_PIN, HIGH, 30000);
  if (duracion == 0) return -1;
  return duracion / 58;
}

void setESC(int us) {
  ledcWrite(PWM_CHANNEL, US_TO_DUTY(us));
}

void setup() {
  Serial.begin(115200);
  Serial.println("=== Tower Copter Init ===");

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  ledcSetup(PWM_CHANNEL, PWM_FREQ, PWM_BITS);
  ledcAttachPin(ESC_PIN, PWM_CHANNEL);

  Serial.println("[ESC] Armando...");
  setESC(ESC_MIN_US);
  delay(TIEMPO_ARMADO_MS);
  Serial.println("[ESC] Listo");

  Serial.println("[ESC] Subiendo potencia...");
  setESC(ESC_VUELO_US);
  delay(TIEMPO_MOTOR_MS);

  Serial.println("[ESC] Apagando");
  setESC(ESC_MIN_US);
}

void loop() {
  long dist = medirDistanciaCM();

  if (dist == -1) {
    Serial.println("Distancia: [sin señal]");
  } else {
    Serial.print("Distancia: ");
    Serial.print(dist);
    Serial.println(" cm");
  }

  delay(100);
}