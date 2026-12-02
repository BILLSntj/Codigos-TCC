#ifndef CONTROLADOR_PID_H
#define CONTROLADOR_PID_H

#include <Arduino.h>

// === CONFIGURAÇÕES FÍSICAS DO ATUADOR (WEG CFW-09) ===
const uint8_t PINO_PWM = 25;
const uint32_t FREQUENCIA_PWM = 1000; // 1 kHz
const uint8_t RESOLUCAO_PWM = 16;     // 16 bits (0 a 65535)

const uint32_t DUTY_MAXIMO = 65535;
const uint32_t DUTY_MAXIMO_SEGURO = (uint32_t)(DUTY_MAXIMO * 1.0);

// === VARIÁVEIS DE CONTROLE ===
extern float signalControl;

// === FUNÇÕES DO ATUADOR ===
inline void initAtuadorPWM()
{
  ledcAttach(PINO_PWM, FREQUENCIA_PWM, RESOLUCAO_PWM);
  ledcWrite(PINO_PWM, 0);
}

inline void applyControlSignal(float u)
{
  if (u < 0.0) { u = 0.0; }
  if (u > 1.0) { u = 1.0; }

  uint32_t dutyCycle = (uint32_t)(u * DUTY_MAXIMO_SEGURO);
  ledcWrite(PINO_PWM, dutyCycle);
}

// === FLAG COMPARTILHADA DE REINICIALIZAÇÃO DO PID ===
inline bool& pidResetFlag() {
  static bool flag = false;
  return flag;
}

inline void resetPID() {
  pidResetFlag() = true;
}

// === ALGORITMO PID DISCRETO (ANTI-WINDUP CONDICIONAL DIRETO) ===
inline float computePID(float setpoint, float rpmAtual, float kp, float ki, float kd, float Ts, bool motorAtivo) {
  static float erro_anterior = 0.0;
  static float termo_integral = 0.0;
  static bool primeiro_ciclo = true;
  
  const float MAXIMO = 1.0; 
  const float MINIMO = 0.0;

  // Parada ou pedido de reset vindo da Serial: descarrega a memória do controlador
  if (!motorAtivo || pidResetFlag()) {
    erro_anterior = 0.0;
    termo_integral = 0.0;
    primeiro_ciclo = true;
    pidResetFlag() = false;
    return 0.0;
  }

  // Limpa resíduo integral caso Ki seja zerado durante a operação
  if (ki == 0.0) {
    termo_integral = 0.0;
  }

  // 1. Cálculo do erro dinâmico
  float erro = setpoint - rpmAtual;

  if (primeiro_ciclo) {
    erro_anterior = erro;
    primeiro_ciclo = false;
  }

  // 2. Cálculo dos termos Proporcional e Derivativo
  float P = kp * erro;
  float D = kd * (erro - erro_anterior) / Ts;

  // 3. Calcula a saída bruta (u) com o termo integral acumulado
  float u = P + termo_integral + D;

  // 4. Saturação matemática (Clamping) 
  if (u > MAXIMO) {
    u = MAXIMO;
  } else if (u < MINIMO) {
    u = MINIMO;
  }

  // 5. Anti-Windup Condicional
  if ((erro > 0 && u == MAXIMO) || (erro < 0 && u == MINIMO)) {
    // Termo integral congelado na saturação
  } else {
    termo_integral += ki * erro * Ts;
  }

  // 6. Atualiza a memória de erro e retorna a ação de controle real
  erro_anterior = erro;

  return u;
}

#endif // CONTROLADOR_PID_H