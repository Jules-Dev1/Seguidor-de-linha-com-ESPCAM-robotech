/*
 * ============================================================
 *  motor_pid.h  —  Controlador PID de Motores DC com Encoder
 *  Robocar Robotech V2  |  IFES / Grupo GAIN
 * ============================================================
 *
 *  VISÃO GERAL
 *  -----------
 *  Este arquivo define a classe MotorPID e instancia dois
 *  objetos globais (motorA = Esquerdo, motorB = Direito).
 *
 *  Cada motor possui:
 *    • Ponte H controlada por 3 sinais: PWM, IN1, IN2
 *    • Encoder de quadratura (dois canais A e B) para
 *      medir velocidade angular em RPM
 *    • Controlador PID discreto executado a cada 100 ms
 *      por um Ticker (timer de software do ESP32)
 *
 *  CONTROLADOR PID
 *  ---------------
 *  O PID calcula a saída de controle u(t) como:
 *
 *    u(t) = Kp * e(t)  +  Ki * integral(e)  +  Kd * delta(e)
 *
 *  onde:
 *    e(t)         = setpoint_rpm - rpm_medido
 *    integral(e)  = soma acumulada do erro (com anti-windup)
 *    delta(e)     = variação do erro desde o último ciclo
 *
 *  O anti-windup desativa a integração quando o PWM está
 *  saturado (em 100% ou 0%), evitando acúmulo excessivo.
 *
 *  INTERFACE DE USO
 *  ----------------
 *    setVelocidade("E", 50);  → Motor Esquerdo a 50% (frente)
 *    setVelocidade("D", -30); → Motor Direito a 30% (ré)
 *    setVelocidade("E", 0);   → Motor Esquerdo para
 *
 *  AJUSTE DO PID
 *  -------------
 *    KP  : Resposta proporcional. Aumente para reagir mais rápido;
 *           diminua se o motor oscilar/tremer.
 *    KI  : Elimina erro em regime permanente. Aumente se o motor
 *           não atingir o setpoint; diminua se houver overshoot.
 *    KD  : Amortece variações bruscas. Geralmente próximo de 0
 *           em ambientes com ruído de encoder.
 * ============================================================
 */

#ifndef MOTOR_PID_H
#define MOTOR_PID_H

#include <Ticker.h>

// ── Constantes do encoder e motor ────────────────────────────
#define PULSOS_POR_VOLTA  11       // Pulsos por volta do encoder
#define REDUCAO           103.0   // Relação de redução da caixa
#define PWM_FREQ          7000    // Frequência PWM em Hz
#define PWM_RESOLUCAO     12      // Resolução PWM em bits (0–4095)
#define PWM_MAX           4000    // Limite prático (evita saturação mecânica)
#define STBY              7       // Pino STANDBY da ponte H

// ── Pinos do Motor A (Esquerdo) ───────────────────────────────
#define PWM_A   4    // Sinal PWM de velocidade
#define IN1_A   6    // Direção 1
#define IN2_A   5    // Direção 2
#define ENC_A1  11   // Encoder canal A (interrupção)
#define ENC_A2  14   // Encoder canal B (leitura de direção)

// ── Pinos do Motor B (Direito) ────────────────────────────────
#define PWM_B   17
#define IN1_B   15
#define IN2_B   16
#define ENC_B1  41
#define ENC_B2  42

// ── Ganhos PID — Motor A (Esquerdo) ──────────────────────────
#define KP_A  1.0
#define KI_A  0.6
#define KD_A  0.0

// ── Ganhos PID — Motor B (Direito) ───────────────────────────
#define KP_B  1.0
#define KI_B  0.6
#define KD_B  0.0


// ─────────────────────────────────────────────────────────────
//  Classe MotorPID
// ─────────────────────────────────────────────────────────────
class MotorPID {
  public:
    String nome;
    int pwm_pin, in1_pin, in2_pin;
    int encoderA_pin, encoderB_pin;

    volatile long pulsos  = 0;   // Contador de pulsos (incrementado pela ISR)
    volatile int  direcao = 1;   // Direção lida pelo encoder (+1 / -1)

    float setpoint_rpm   = 0;    // Velocidade desejada (% de RPM máximo)
    float erro_acumulado = 0;    // Termo integral
    float erro_anterior  = 0;    // Para cálculo do termo derivativo

    float Kp = 1.0, Ki = 0.0, Kd = 0.0;

    // Construtor
    MotorPID(String nomeMotor, int pwm, int in1, int in2, int encA, int encB)
      : nome(nomeMotor), pwm_pin(pwm), in1_pin(in1), in2_pin(in2),
        encoderA_pin(encA), encoderB_pin(encB) {}

    void setGanhoPID(float kp, float ki, float kd) {
      Kp = kp; Ki = ki; Kd = kd;
    }

    // Inicializa pinos e anexa a ISR ao encoder
    void iniciar(void (*isr)()) {
      pinMode(in1_pin, OUTPUT);
      pinMode(in2_pin, OUTPUT);
      pinMode(encoderA_pin, INPUT_PULLUP);
      pinMode(encoderB_pin, INPUT_PULLUP);
      ledcAttach(pwm_pin, PWM_FREQ, PWM_RESOLUCAO);
      attachInterrupt(digitalPinToInterrupt(encoderA_pin), isr, RISING);
    }

    // Executado a cada 100 ms pelo Ticker — núcleo do PID
    void atualizarControle() {
      // ── Motor em repouso ──────────────────────────────────
      if (setpoint_rpm == 0) {
        digitalWrite(in1_pin, LOW);
        digitalWrite(in2_pin, LOW);
        ledcWrite(pwm_pin, 0);
        pulsos = 0;
        erro_acumulado = 0;
        return;
      }

      digitalWrite(STBY, HIGH);

      // Lê e zera pulsos de forma atômica (apenas para debug se necessário)
      noInterrupts();
      long pulsos_atual = pulsos;
      pulsos = 0;
      interrupts();

      // ==============================================================
      // HACK: PID DESATIVADO (CONTROLE DIRETO DE PWM / MALHA ABERTA)
      // ==============================================================
      // Como a câmera (visão computacional) já faz o controle PD
      // do robô inteiro, o PID de roda pode causar conflito e 
      // saturação se os encoders não estiverem perfeitos.
      
      float controle = setpoint_rpm; // -100 a 100
      int   pwm      = constrain(map(abs(controle), 0, 100, 0, PWM_MAX), 0, PWM_MAX);

      // Define direção e aplica PWM
      if (controle > 0) {
        digitalWrite(in1_pin, LOW);
        digitalWrite(in2_pin, HIGH);
      } else if (controle < 0) {
        digitalWrite(in1_pin, HIGH);
        digitalWrite(in2_pin, LOW);
      } else {
        digitalWrite(in1_pin, LOW);
        digitalWrite(in2_pin, LOW);
      }
      
      ledcWrite(pwm_pin, pwm);
    }
};

// ─────────────────────────────────────────────────────────────
//  Instâncias globais dos motores
// ─────────────────────────────────────────────────────────────
MotorPID motorA("E", PWM_A, IN1_A, IN2_A, ENC_A1, ENC_A2);  // Esquerdo
MotorPID motorB("D", PWM_B, IN1_B, IN2_B, ENC_B1, ENC_B2);  // Direito

// ─────────────────────────────────────────────────────────────
//  ISRs dos encoders (executadas por interrupção de hardware)
// ─────────────────────────────────────────────────────────────
void IRAM_ATTR isrEncoderA() {
  bool sinalA = digitalRead(motorA.encoderA_pin);
  bool sinalB = digitalRead(motorA.encoderB_pin);
  // Lógica de quadratura: determina sentido de rotação
  if (sinalA == sinalB) { motorA.pulsos--; motorA.direcao = -1; }
  else                  { motorA.pulsos++; motorA.direcao =  1; }
}

void IRAM_ATTR isrEncoderB() {
  bool sinalA = digitalRead(motorB.encoderA_pin);
  bool sinalB = digitalRead(motorB.encoderB_pin);
  if (sinalA == sinalB) { motorB.pulsos--; motorB.direcao = -1; }
  else                  { motorB.pulsos++; motorB.direcao =  1; }
}

// ─────────────────────────────────────────────────────────────
//  Ticker: executa o PID a cada 100 ms
// ─────────────────────────────────────────────────────────────
Ticker controleTicker;

void inicializarMotores() {
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);

  motorA.iniciar(isrEncoderA);
  motorB.iniciar(isrEncoderB);

  motorA.setGanhoPID(KP_A, KI_A, KD_A);
  motorB.setGanhoPID(KP_B, KI_B, KD_B);

  // Agenda a atualização do PID para cada 100 ms
  controleTicker.attach_ms(100, []() {
    motorA.atualizarControle();
    motorB.atualizarControle();
  });
}

// ─────────────────────────────────────────────────────────────
//  Interface de alto nível para definir velocidade
//  motor      : "E" (esquerdo) ou "D" (direito)
//  porcentagem: -100 a 100 (negativo = ré)
// ─────────────────────────────────────────────────────────────
inline void setVelocidade(String motor, int porcentagem) {
  porcentagem = constrain(porcentagem, -100, 100);
  if (motor == "E") motorA.setpoint_rpm = porcentagem;
  if (motor == "D") motorB.setpoint_rpm = porcentagem;
}

#endif // MOTOR_PID_H
