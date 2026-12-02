/*
 * TCC - Controle de Velocidade MIT
 * Módulo: Código Principal e Controle (Core 1)
 * Placa: ESP32
 */

#include <Arduino.h>
#include "CalculationRPM.h"
#include "ControladorPID.h"
#include "readSerial.h"

// === ALOCAÇÃO DAS VARIÁVEIS GLOBAIS ===
HallSensor s1 = {33};
HallSensor s2 = {32};
float global_rpmFinal = 0.0;
portMUX_TYPE rpmMux = portMUX_INITIALIZER_UNLOCKED;

float signalControl = 0.0; 
float setpoint = 0.0; 
float kp = 0.00044;
float ki = 0.00176;
float kd = 0.00003;
bool motorAtivo = false; 

// NOVAS VARIÁVEIS PARA O MODO DE CONTROLE
bool malhaFechada = true; // Inicia em Malha Fechada por padrão
float manualPWM = 0.0;    // Valor base em Malha Aberta

const unsigned long printIntervalMs = 10;

void setup() {
  Serial.begin(115200);
  initCore0_RPM();
  initAtuadorPWM();
}

void loop() {
  checkSerial();
  static unsigned long lastPrint = 0;

  if (millis() - lastPrint >= printIntervalMs) {
    lastPrint = millis();

    float rpmAtual = 0.0;
    portENTER_CRITICAL(&rpmMux);
    rpmAtual = global_rpmFinal; 
    portEXIT_CRITICAL(&rpmMux);

    float Ts = 0.01;  
    float erro = 0.0;

    // ROTEAMENTO: MALHA ABERTA vs MALHA FECHADA
    if (motorAtivo) {
      if (malhaFechada) {
        // Modo PID Normal
        signalControl = computePID(setpoint, rpmAtual, kp, ki, kd, Ts, true);
        erro = setpoint - rpmAtual; 
      } else {
        // Modo Manual: Joga o valor direto para a saída!
        signalControl = manualPWM; 
        erro = 0.0; // Sem erro matemático em malha aberta
        
        // Mantém a memória do PID zerada enquanto operamos em manual
        computePID(setpoint, rpmAtual, kp, ki, kd, Ts, false);
      }
    } else {
      // Motor em Parada de Emergência
      signalControl = 0.0;
      erro = 0.0;
      computePID(setpoint, rpmAtual, kp, ki, kd, Ts, false);
    }

    // Aplica a tensão física no inversor
    applyControlSignal(signalControl);

    // Envio dos dados para o Python (Gráfico e CSV)
    float pwmSaida = signalControl * 100.0; 

    Serial.print(millis()); Serial.print(',');
    Serial.print(setpoint, 1); Serial.print(',');
    Serial.print(rpmAtual, 1); Serial.print(',');
    Serial.print(erro, 1);     Serial.print(',');
    Serial.print(pwmSaida, 1); Serial.print(',');
    Serial.print(kp, 5);       Serial.print(',');
    Serial.print(ki, 5);       Serial.print(',');
    Serial.println(kd, 5);
  }
}