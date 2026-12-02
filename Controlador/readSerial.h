#ifndef READ_SERIAL_H
#define READ_SERIAL_H

#include <Arduino.h>

// === DECLARAÇÃO DAS VARIÁVEIS E FUNÇÕES EXTERNAS ===
extern float setpoint;
extern float kp;
extern float ki;
extern float kd;
extern bool motorAtivo;
extern bool malhaFechada; // Chave de Modo (true = Fechada, false = Aberta)
extern float manualPWM;   // Sinal PWM em Malha Aberta (0.0 a 1.0)
void resetPID();          // Definida no arquivo do controlador PID

// === PROCESSAMENTO DOS COMANDOS ===
inline void processSerialCommand(String cmd) {
  cmd.trim();
  if (cmd.length() < 1) return;

  char commandType = toupper(cmd.charAt(0));
  String valueStr = cmd.substring(1);
  float value = valueStr.toFloat();

  switch (commandType) {
    case 'S':
      if (malhaFechada) {
        setpoint = constrain(value, 800.0, 1720.0); // Faixa nominal do PID
      } else {
        // Permite qualquer valor contínuo de 0 a 1800 RPM em malha aberta
        setpoint = constrain(value, 0.0, 1800.0);
        if (setpoint <= 0.0) {
          manualPWM = 0.0;
        }
      }
      break;

    case 'P':
      kp = value;
      break;

    case 'I':
      ki = value;
      if (ki == 0.0) {
        resetPID(); // Limpa resíduo do integrador ao zerar Ki
      }
      break;

    case 'D':
      kd = value;
      break;

    case 'M':
      malhaFechada = (value > 0.5);
      resetPID(); // Evita salto na saída ao trocar de malha
      if (malhaFechada && setpoint > 0.0) {
        setpoint = constrain(setpoint, 800.0, 1720.0);
      } else if (!malhaFechada) {
        setpoint = 0.0;
        manualPWM = 0.0;
      }
      break;

    case 'O':
      manualPWM = constrain(value / 100.0, 0.0, 1.0);
      break;

    case 'A':
      resetPID(); // Garante partida limpa
      motorAtivo = true;
      Serial.println("STATUS: ATIVO");
      break;

    case 'X':
      motorAtivo = false;
      manualPWM = 0.0;
      resetPID(); // Descarrega o integrador na parada
      Serial.println("STATUS: INATIVO");
      break;

    default:
      break;
  }
}

// === LEITURA DA PORTA SERIAL ===
inline void checkSerial() {
  static String inputLine = ""; 

  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (inputLine.length() > 0) {
        processSerialCommand(inputLine);
        inputLine = ""; 
      }
    } else {
      inputLine += c;
    }
  }
}

#endif // READ_SERIAL_H