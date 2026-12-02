#ifndef CALCULATION_RPM_H
#define CALCULATION_RPM_H

#include <Arduino.h>

// === CONFIGURAÇÕES E CONSTANTES ===
constexpr int sizeFilter = 5;                   // tamanho filtro
constexpr float pulsesPerRev = 1.0f;            // pulsos do Hall por volta do eixo
constexpr float maxRPM = 3600.0f;               // rotação máxima esperada no ensaio
constexpr unsigned long deadTimeEighths = 5;    // tempo morto = 5/8 (62,5%) do último intervalo
constexpr unsigned long timeoutMicros = 1500000; // sem pulso por esse tempo => RPM = 0

// Intervalo mínimo físico entre pulsos (20% de folga sobre a rotação máxima).
// Calculado em tempo de compilação: a ISR usa só inteiros (sem float).
constexpr unsigned long minIntervalUs = (unsigned long)(60000000.0f / (maxRPM * 1.2f * pulsesPerRev));

// === ESTRUTURA DO SENSOR HALL ===
struct HallSensor
{
  int pin;
  volatile unsigned long fallTime;       
  volatile unsigned long lastValidTime;  // instante da última borda aceita
  volatile unsigned long pulseInterval;  // último intervalo aceito (us)
  volatile bool newPulseFlag;
  volatile bool lowNow;                 
  volatile unsigned long acceptedCount;  // conta TODAS as bordas que dispararam a ISR
  float readingsRPM[sizeFilter];
  int indexFilter;
  float sumRPM;                          
  float filteredRPM;
  // --- novos campos ---
  volatile unsigned long lastGoodInterval; // base do tempo morto adaptativo
  volatile unsigned long rejectedCount;    // bordas descartadas (diagnóstico de ruído)
  int filled;                              // quantas amostras válidas há na janela
};

// === INSTÂNCIAS DOS SENSORES ===
extern HallSensor s1;
extern HallSensor s2;

// === VARIÁVEL COMPARTILHADA (GLOBAL) E PROTEÇÃO MUTEX/SPINLOCK ===
extern float global_rpmFinal;
extern portMUX_TYPE rpmMux;

// === MEDIANA DE n VALORES (n pequeno) ===
inline float medianOf(const float *a, int n)
{
  float t[sizeFilter];
  for (int i = 0; i < n; i++)
    t[i] = a[i];
  for (int i = 1; i < n; i++) // ordenação por inserção
  {
    float v = t[i];
    int j = i - 1;
    while (j >= 0 && t[j] > v)
    {
      t[j + 1] = t[j];
      j--;
    }
    t[j + 1] = v;
  }
  return t[n / 2];
}

// === FUNÇÃO DE ATUALIZAÇÃO DO SENSOR ===
inline void updateSensor(HallSensor &s, portMUX_TYPE &mux)
{
  if (s.newPulseFlag)
  {
    portENTER_CRITICAL(&mux);
    unsigned long currentInterval = s.pulseInterval;
    s.newPulseFlag = false;
    portEXIT_CRITICAL(&mux);

    float nowRPM = 60000000.0f / ((float)currentInterval * pulsesPerRev);

    s.readingsRPM[s.indexFilter] = nowRPM;
    s.indexFilter = (s.indexFilter + 1) % sizeFilter;
    if (s.filled < sizeFilter)
      s.filled++;

    if (s.filled < 3)
      s.filteredRPM = nowRPM; // início: ainda não dá pra mediana
    else
      s.filteredRPM = medianOf(s.readingsRPM, s.filled);
  }

  portENTER_CRITICAL(&mux);
  unsigned long lastTime = s.lastValidTime;
  portEXIT_CRITICAL(&mux);

  if (lastTime != 0 && (micros() - lastTime) > timeoutMicros)
  {
    s.filteredRPM = 0.0f;
    for (int i = 0; i < sizeFilter; i++)
      s.readingsRPM[i] = 0.0f;
    s.filled = 0;
    s.indexFilter = 0;

    // Zera a referência: o primeiro pulso após a parada só marca o tempo,
    // em vez de gerar um intervalo gigante (RPM ~ 0) que sujaria a janela.
    portENTER_CRITICAL(&mux);
    s.lastValidTime = 0;
    s.lastGoodInterval = 0;
    s.newPulseFlag = false;
    portEXIT_CRITICAL(&mux);
  }
}

// === ROTINA DE INTERRUPÇÃO (Roda no Core 0) ===
// FALLING. Filtros:
//  1) confirma que o pino ainda está em LOW (descarta glitch que já passou)
//  2) tempo morto: ignora borda antes do mínimo físico E antes de 60% do último intervalo
// === ROTINA DE INTERRUPÇÃO (Roda no Core 0) ===
inline void IRAM_ATTR isrSensorHall(void *arg)
{
  HallSensor *s = (HallSensor *)arg;
  s->acceptedCount++;

  // Confirma que o pino ainda está em LOW (descarta ruídos extremamente curtos)
  if (digitalRead(s->pin) != LOW)
  {
    s->rejectedCount++;
    return;
  }

  unsigned long now = micros();

  if (s->lastValidTime != 0)
  {
    unsigned long dt = now - s->lastValidTime;

    // USA APENAS O LIMITE FÍSICO ABSOLUTO
    if (dt < minIntervalUs) 
    {
      s->rejectedCount++;
      return; 
    }

    s->pulseInterval = dt;
    s->lastGoodInterval = dt;
    s->newPulseFlag = true;
  }
  s->lastValidTime = now;
}

// === TASK DO CORE 0 (Motor de Aquisição) ===
inline void vTaskLeituraSensores(void *pvParameters)
{
  pinMode(s1.pin, INPUT_PULLUP);
  pinMode(s2.pin, INPUT_PULLUP);
  attachInterruptArg(digitalPinToInterrupt(s1.pin), isrSensorHall, &s1, FALLING);
  attachInterruptArg(digitalPinToInterrupt(s2.pin), isrSensorHall, &s2, FALLING);

  while (true)
  {
    updateSensor(s1, rpmMux);
    updateSensor(s2, rpmMux);

    float local_rpmFinal = 0.0f;
    int valid = 0;

    if (s1.filteredRPM > 0.0f)
    {
      local_rpmFinal += s1.filteredRPM;
      valid++;
    }
    if (s2.filteredRPM > 0.0f)
    {
      local_rpmFinal += s2.filteredRPM;
      valid++;
    }
    if (valid > 0)
      local_rpmFinal /= valid;

    portENTER_CRITICAL(&rpmMux);
    global_rpmFinal = local_rpmFinal;
    portEXIT_CRITICAL(&rpmMux);

    vTaskDelay(1 / portTICK_PERIOD_MS);
  }
}

// === FUNÇÃO DE INICIALIZAÇÃO DO CORE 0 ===
inline void initCore0_RPM()
{
  xTaskCreatePinnedToCore(
      vTaskLeituraSensores,
      "TaskLeitura",
      4096,
      NULL,
      1,
      NULL,
      0);
}

#endif // CALCULATION_RPM_H