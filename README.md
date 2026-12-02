# Controle PID Discreto de Velocidade para Motor de Indução Trifásico (MIT)

Repositório contendo o **firmware embarcado (ESP32)** e o **sistema supervisório / datalogger (Python)** desenvolvidos para o Trabalho de Conclusão de Curso (TCC) em **Engenharia de Controle e Automação** pelo **Instituto Federal de Mato Grosso (IFMT) — Campus Cuiabá**.

---

## 📋 Visão Geral do Projeto

O sistema realiza o controle de velocidade em malha fechada (PID discreto) e a caracterização dinâmica em malha aberta de um **Motor de Indução Trifásico (MIT)** acionado por inversor de frequência **WEG CFW-09**, utilizando:

* **Microcontrolador:** ESP32-WROOM-32 responsável pela leitura de pulsos magnéticos via interrupção externa, cálculo da lei de controle PID discreto (com filtragem derivativa e *anti-windup*) e geração de sinal PWM de alta frequência.
* **Condicionamento de Sinal:** Filtro passa-baixas RC e estágio amplificador não inversor baseado no CI **LM358**, convertendo o PWM (0–3,3 V) em referência analógica linear de **0 a 10 Vcc** aplicada à entrada `AI1+` (borne 12) do inversor WEG CFW-09.
* **Realimentação de Velocidade:** Sensores de Efeito Hall modelo **44E** acoplados ao eixo mecânico, com filtragem digital por largura de pulso e média móvel.
* **Sistema de Carga (Ensaios de Perturbação):** Freio eletromagnético de Foucault (bancada De Lorenzo) monitorado por célula de carga **MK Controle MKSP-10** ($0\text{ a }10\text{ kgf}$, resolução de $0{,}01\text{ kgf}$) e indicador digital **ID-02B/ESP**.
* **Sistema Supervisório (IHM):** Aplicação desktop desenvolvida em **Python (`CustomTkinter` + `Matplotlib`)** para sintonia dinâmica dos ganhos $K_p$, $K_i$ e $K_d$, visualização gráfica em tempo real e exportação automática de ensaios em formato `.csv`.

---

## 📂 Estrutura do Repositório

```text
C-digos-TCC/
├── Controlador.ino        # Programa principal do ESP32 (setup, periféricos e malha de controle)
├── CalculationRPM.h       # Interrupções dos sensores Hall, filtro de ruído e cálculo de RPM
├── controladorPID.h       # Algoritmo do controlador PID discreto com anti-windup
├── readSerial.h           # Protocolo de comunicação serial (recepção de comandos e telemetria)
├── supervisorio.py        # Interface Gráfica (IHM), monitoramento em tempo real e datalogger CSV
└── README.md              # Documentação do repositório
