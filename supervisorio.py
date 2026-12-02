import os
import sys
import time
import csv
from datetime import datetime
import threading
import queue
import serial
import serial.tools.list_ports

import customtkinter as ctk
from tkinter import messagebox, filedialog
import matplotlib.pyplot as plt
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from collections import deque

# --- CONFIGURAÇÕES VISUAIS DO CUSTOMTKINTER ---
ctk.set_appearance_mode("Light")  
ctk.set_default_color_theme("blue")  


class SupervisorioGUI(ctk.CTk):
    MAX_PONTOS_GRAFICO = 1500
    TEMPO_JANELA_S = 8
    RPM_MIN_OPERACIONAL = 800.0
    RPM_MAX_OPERACIONAL = 1720.0
    RPM_MIN_MALHA_ABERTA = 0.0
    RPM_MAX_MALHA_ABERTA = 1800.0
    TENSAO_FUNDO_ESCALA_PCB = 10.5  # Tensão máxima medida na saída do LM358 (100% PWM)
    TIMEOUT_SERIAL_S = 1.5          # Tempo sem dados para detectar desconexão física do USB
    
    COR_FUNDO_CUSTOM = ("#C3C3C3", "#2A2A2A")
    COR_GANHOS = ("#000000", "#FFFFFF")
    ultimo_desenho_t = 0
    
    def __init__(self):
        super().__init__()
        
        self.start_time = 0
        self.title("Sistema Supervisório do Controle PID de MIT - Angelo Nascimento")
        self.geometry("1220x800")
        self.protocol("WM_DELETE_WINDOW", self.sair)
        self.configure(fg_color=self.COR_FUNDO_CUSTOM)

        base_recursos = getattr(sys, "_MEIPASS", os.path.dirname(os.path.abspath(__file__)))
        self.caminho_icone = os.path.join(base_recursos, "img", "icone_supervisorio_PID.ico")
        if os.path.exists(self.caminho_icone):
            self.iconbitmap(self.caminho_icone)
            self.after(250, lambda: self.iconbitmap(self.caminho_icone))

        # Referência para a janela de ajuda (evita abrir múltiplas janelas duplicadas)
        self.janela_ajuda = None

        # Diretório padrão de salvamento dos logs CSV (pasta do .exe ou do script .py)
        if getattr(sys, "frozen", False):
            self.pasta_salvar_csv = os.path.dirname(os.path.abspath(sys.executable))
        else:
            self.pasta_salvar_csv = os.path.dirname(os.path.abspath(__file__))

        self.var_pasta_csv = ctk.StringVar(value=self.pasta_salvar_csv)

        self.serial_connection = None
        self.serial_thread = None
        self.data_queue = queue.Queue()
        self.thread_is_running = False
        self.ultimo_rx_t = 0.0
        self.desconexao_notificada = False
        self._after_relogio = None
        self._after_fila = None

        # Controle de estado operacional para intertravamento de troca de malha
        self.motor_em_operacao = False
        self.modo_anterior = 1

        # Variável que guarda o caminho completo do arquivo CSV atual
        self.arquivo_log_atual = None

        self.COR_REF = ("#020A76", "#2049FF")
        self.COR_VP = ("#076111", "#1EFF7C")
        self.COR_ERRO = ("#850101", "#F92D17")
        self.COR_PWM = ("#42035B", "#C739FF")
        self.COR_OUT = ("#000000", "#FFFFFF")

        self.var_status_comunicacao = ctk.StringVar(value="DESCONECTADO")
        self.var_status_controlador = ctk.StringVar(value="INATIVO")
        self.var_relogio = ctk.StringVar(value="--/--/---- --:--:--")

        self.esp_t0_ms = None
        self.var_setpoint_atual = ctk.StringVar(value="0.0 RPM")
        self.var_rpm_atual = ctk.StringVar(value="0.0 RPM")
        self.var_erro = ctk.StringVar(value="0.0 RPM")
        self.var_saida_pwm = ctk.StringVar(value="0.0 %")
        self.var_tensao_analogica = ctk.StringVar(value="0.00 V")
        self.var_kp = ctk.StringVar(value="0.00000")
        self.var_ki = ctk.StringVar(value="0.00000")
        self.var_kd = ctk.StringVar(value="0.00000")

        self.tempos_grafico = deque(maxlen=self.MAX_PONTOS_GRAFICO)
        self.rpm_grafico = deque(maxlen=self.MAX_PONTOS_GRAFICO)
        self.setpoints_grafico = deque(maxlen=self.MAX_PONTOS_GRAFICO)
        self.erros_grafico = deque(maxlen=self.MAX_PONTOS_GRAFICO)
        self.pwms_grafico = deque(maxlen=self.MAX_PONTOS_GRAFICO)

        self.criar_layout_principal()
        self.processar_fila_serial()
        self.atualizar_relogio()

    def calcular_tensao_analogica(self, pwm_pct):
        """Converte o ciclo de trabalho PWM (%) na tensão analógica (0 a 10 V) enviada à AI1."""
        tensao = (pwm_pct / 100.0) * self.TENSAO_FUNDO_ESCALA_PCB
        return min(10.0, max(0.0, tensao))

    def selecionar_pasta_csv(self):
        pasta_escolhida = filedialog.askdirectory(
            initialdir=self.pasta_salvar_csv,
            title="Selecione a pasta para salvar os arquivos CSV"
        )
        if pasta_escolhida:
            self.pasta_salvar_csv = os.path.normpath(pasta_escolhida)
            self.var_pasta_csv.set(self.pasta_salvar_csv)

    def abrir_pasta_csv(self):
        if os.path.isdir(self.pasta_salvar_csv):
            os.startfile(self.pasta_salvar_csv)
        else:
            messagebox.showwarning("Aviso", "A pasta selecionada ainda não existe.")

    def abrir_janela_ajuda(self):
        """Abre uma janela explicativa com o guia completo de funcionalidades do software."""
        if self.janela_ajuda is not None and self.janela_ajuda.winfo_exists():
            self.janela_ajuda.lift()
            self.janela_ajuda.focus()
            return

        janela = ctk.CTkToplevel(self)
        janela.title("Ajuda — Guia de Funcionalidades do Supervisório")
        janela.geometry("760x620")
        janela.minsize(640, 480)
        janela.transient(self)
        janela.grab_set()
        self.janela_ajuda = janela

        if os.path.exists(self.caminho_icone):
            janela.after(200, lambda: janela.iconbitmap(self.caminho_icone))

        header_frame = ctk.CTkFrame(janela, corner_radius=8)
        header_frame.pack(fill="x", padx=15, pady=(15, 8))

        ctk.CTkLabel(
            header_frame,
            text="Manual Rápido — Sistema Supervisório PID de MIT",
            font=("Arial", 18, "bold"),
            text_color=("#1F538D", "#5DADE2")
        ).pack(pady=(10, 2))

        ctk.CTkLabel(
            header_frame,
            text="Controle de velocidade de Motor de Indução Trifásico via ESP32 e Inversor WEG CFW-09",
            font=("Arial", 12, "italic")
        ).pack(pady=(0, 10))

        scroll = ctk.CTkScrollableFrame(janela, corner_radius=8)
        scroll.pack(fill="both", expand=True, padx=15, pady=5)

        secoes_ajuda = [
            (
                "1. Conexão Serial, Monitoramento USB e Comandos de Partida",
                "• Porta COM e Botão (↻): Selecione a porta serial correspondente ao ESP32 (115200 bps). Caso conecte o cabo USB com o programa já aberto, clique em (↻) para atualizar a lista.\n"
                "• Conectar / Desconectar: Inicia ou encerra a comunicação serial com o microcontrolador.\n"
                "• Monitoramento da Comunicação: Indica em tempo real se o enlace USB está CONECTADO, DESCONECTADO ou se houve PERDA DE CONEXÃO caso o cabo do ESP32 seja removido, restaurando automaticamente o botão 'Conectar'.\n"
                "• INICIAR MOTOR / PARADA: Habilita ou interrompe imediatamente o acionamento do motor."
            ),
            (
                "2. Modos de Operação e Intertravamento de Segurança",
                "• Malha Fechada (Controle PID): Utiliza a realimentação dos sensores de Efeito Hall 44E instalados no eixo para corrigir automaticamente o escorregamento do motor (faixa de 800 a 1720 RPM).\n"
                "• Malha Aberta (Tensão Direta): Envia um ciclo de trabalho PWM fixo proporcional à velocidade digitada na faixa contínua de 0 a 1800 RPM, sem correção automática de erro.\n"
                "• Intertravamento: Por segurança operacional, não é permitido alternar entre Malha Aberta e Malha Fechada enquanto o motor estiver girando. Acione PARADA antes de trocar o modo."
            ),
            (
                "3. Variáveis de Processo e Tensão Analógica (0 a 10 V)",
                "• Velocidade Medida (PV): Rotação instantânea do eixo em RPM obtida pelos sensores Hall.\n"
                "• Referência (Setpoint): Velocidade alvo comandada ao sistema.\n"
                "• Erro Dinâmico: Diferença entre a referência e a velocidade medida (Erro = SP - PV).\n"
                "• Esforço de Controle (PWM): Ciclo de trabalho (0% a 100%) gerado pelo ESP32.\n"
                "• Tensão Analógica (0 a 10 V): Estimativa em tempo real da tensão contínua entregue pelo circuito condicionador (filtro RC + LM358) à entrada analógica AI1+ (borne 12) do inversor WEG CFW-09."
            ),
            (
                "4. Sintonia do Controlador PID em Tempo Real",
                "• Disponível exclusivamente no modo Malha Fechada.\n"
                "• Permite ajustar os ganhos Proporcional (Kp), Integral (Ki) e Derivativo (Kd) em tempo de execução, sem necessidade de recompilar ou regravar o firmware no ESP32."
            ),
            (
                "5. Injeção de Degrau e Rotação Manual",
                "• Malha Fechada: Setpoint limitado entre 800 RPM e 1720 RPM para garantir estabilidade de torque escalar (V/f) e atualização adequada dos pulsos magnéticos.\n"
                "• Malha Aberta: Rotação manual ajustável continuamente de 0 RPM (repouso) até 1800 RPM."
            ),
            (
                "6. Análise Gráfica em Tempo Real e Gravação CSV",
                "• Aba 'Análise Gráfica (Tempo Real)': Exibe três gráficos sincronizados (Velocidade x Referência, Erro e Sinal PWM) em uma janela deslizante de 8 segundos.\n"
                "• Pasta de Salvamento (CSV): Na parte inferior da tela principal, escolha onde os ensaios serão salvos ('Selecionar Pasta...') ou abra o diretório diretamente ('Abrir Pasta')."
            ),
        ]

        for titulo_secao, texto_secao in secoes_ajuda:
            card = ctk.CTkFrame(scroll, border_width=1, corner_radius=6)
            card.pack(fill="x", padx=6, pady=6)

            ctk.CTkLabel(
                card,
                text=titulo_secao,
                font=("Arial", 14, "bold"),
                text_color=("#1F538D", "#5DADE2"),
                anchor="w"
            ).pack(fill="x", padx=12, pady=(8, 4))

            ctk.CTkLabel(
                card,
                text=texto_secao,
                font=("Arial", 12),
                justify="left",
                wraplength=670,
                anchor="w"
            ).pack(fill="x", padx=12, pady=(0, 10))

        btn_fechar = ctk.CTkButton(
            janela,
            text="Fechar Ajuda",
            width=140,
            font=("Arial", 13, "bold"),
            command=janela.destroy
        )
        btn_fechar.pack(pady=(8, 12))

    def atualizar_relogio(self):
        now_str = datetime.now().strftime("%d/%m/%Y %H:%M:%S")
        self.var_relogio.set(now_str)
        self._after_relogio = self.after(1000, self.atualizar_relogio)

    def mudar_tema(self):
        if self.switch_tema.get() == 1:
            ctk.set_appearance_mode("Dark")
            self.switch_tema.configure(text="Modo Escuro")
        else:
            ctk.set_appearance_mode("Light")
            self.switch_tema.configure(text="Modo Claro")

    def criar_layout_principal(self):
        conexao_frame = ctk.CTkFrame(self, fg_color="transparent")
        conexao_frame.pack(pady=10, padx=10, fill="x")
        
        ctk.CTkLabel(conexao_frame, text="Porta COM:", font=("Arial", 13, "bold")).pack(side="left", padx=(8, 4), pady=10)
        self.combo_ports = ctk.CTkComboBox(conexao_frame, width=105)
        self.combo_ports.pack(side="left", padx=3)
        
        self.btn_atualizar_com = ctk.CTkButton(conexao_frame, text="↻", width=28, fg_color="#3498DB", hover_color="#2980B9", text_color="white", command=self.atualizar_portas_com)
        self.btn_atualizar_com.pack(side="left", padx=(0, 6))
        self.atualizar_portas_com()
        
        self.btn_conectar = ctk.CTkButton(conexao_frame, text="Conectar", width=95, command=self.conectar_desconectar_serial)
        self.btn_conectar.pack(side="left", padx=4)

        self.btn_iniciar = ctk.CTkButton(conexao_frame, text="INICIAR MOTOR", width=115, fg_color="#2ECC71", hover_color="#27AE60", text_color="white", state="disabled", command=self.iniciar_controle)
        self.btn_iniciar.pack(side="left", padx=6)
        
        self.btn_parar = ctk.CTkButton(conexao_frame, text="PARADA", width=85, fg_color="#E74C3C", hover_color="#C0392B", text_color="white", state="disabled", command=self.parar_controle)
        self.btn_parar.pack(side="left", padx=4)

        # Monitoramento da Comunicação USB/Serial
        ctk.CTkLabel(conexao_frame, text="Comunicação:", font=("Arial", 13, "bold")).pack(side="left", padx=(10, 3))
        self.label_comunicacao = ctk.CTkLabel(conexao_frame, textvariable=self.var_status_comunicacao, font=("Arial", 13, "bold"), text_color="#E74C3C")
        self.label_comunicacao.pack(side="left", padx=(0, 8))

        # Status operacional do motor/controlador
        ctk.CTkLabel(conexao_frame, text="Motor:", font=("Arial", 13, "bold")).pack(side="left", padx=(6, 3))
        self.label_status = ctk.CTkLabel(conexao_frame, textvariable=self.var_status_controlador, font=("Arial", 13, "bold"), text_color="#E74C3C")
        self.label_status.pack(side="left", padx=3)
        
        # Controles à direita: Ajuda, Relógio e Tema
        self.btn_ajuda = ctk.CTkButton(
            conexao_frame,
            text="Ajuda",
            width=76,
            font=("Arial", 13, "bold"),
            fg_color="#2980B9",
            hover_color="#1F618D",
            text_color="white",
            command=self.abrir_janela_ajuda
        )
        self.btn_ajuda.pack(side="right", padx=(6, 10))

        ctk.CTkLabel(conexao_frame, textvariable=self.var_relogio, font=("Arial", 12, "italic")).pack(side="right", padx=6)
        self.switch_tema = ctk.CTkSwitch(conexao_frame, text="Modo Claro", command=self.mudar_tema)
        self.switch_tema.pack(side="right", padx=6)
        self.switch_tema.deselect() 

        self.tabview = ctk.CTkTabview(self, fg_color=self.COR_FUNDO_CUSTOM)
        self.tabview.pack(expand=True, fill="both", padx=10, pady=(0, 10))
        
        self.tabview.add("Monitoramento & Setup PID")
        self.tabview.add("Análise Gráfica (Tempo Real)")
        
        self.criar_widgets_monitoramento(self.tabview.tab("Monitoramento & Setup PID"))
        self.criar_widgets_grafico(self.tabview.tab("Análise Gráfica (Tempo Real)"))

    def criar_widgets_monitoramento(self, parent):
        parent.grid_columnconfigure(0, weight=1)
        parent.grid_columnconfigure(1, weight=1)
        parent.grid_rowconfigure(0, weight=1)
        parent.grid_rowconfigure(1, weight=1)

        # LINHA 1, COLUNA 0: Quadro de Variáveis
        dados_frame = ctk.CTkFrame(parent, fg_color="transparent", border_width=1)
        dados_frame.grid(row=0, column=0, padx=10, pady=8, sticky="nsew")
        ctk.CTkLabel(dados_frame, text="Variáveis de Processo", font=("Arial", 18, "bold")).pack(pady=(8, 4))
        
        self.criar_linha_dado(dados_frame, "Velocidade Medida (PV):", self.var_rpm_atual, self.COR_REF)
        self.criar_linha_dado(dados_frame, "Referência (Setpoint):", self.var_setpoint_atual, self.COR_VP)
        self.criar_linha_dado(dados_frame, "Erro Dinâmico:", self.var_erro, self.COR_ERRO)
        self.criar_linha_dado(dados_frame, "Esforço de Controle (PWM):", self.var_saida_pwm, self.COR_PWM)
        self.criar_linha_dado(dados_frame, "Tensão Analógica (0 a 10 V):", self.var_tensao_analogica, self.COR_OUT)

        # LINHA 1, COLUNA 1: Quadro de Sintonia PID (Malha Fechada)
        pid_frame = ctk.CTkFrame(parent, fg_color="transparent", border_width=1)
        pid_frame.grid(row=0, column=1, padx=10, pady=8, sticky="nsew")
        ctk.CTkLabel(pid_frame, text="Sintonia do Controlador PID", font=("Arial", 18, "bold")).grid(row=0, column=0, columnspan=3, pady=10)
        
        self.entry_kp = self.criar_linha_pid(pid_frame, "Ganho Proporcional (Kp):", self.var_kp, 1)
        self.entry_ki = self.criar_linha_pid(pid_frame, "Ganho Integral (Ki):", self.var_ki, 2)
        self.entry_kd = self.criar_linha_pid(pid_frame, "Ganho Derivativo (Kd):", self.var_kd, 3)
        
        self.btn_enviar_pid = ctk.CTkButton(pid_frame, text="Atualizar Ganhos", command=self.enviar_ganhos_pid_gui)
        self.btn_enviar_pid.grid(row=4, column=0, columnspan=3, pady=18)

        # LINHA 2, COLUNA 0: Quadro de Modo & Malha Aberta
        modo_frame = ctk.CTkFrame(parent, fg_color="transparent", border_width=1)
        modo_frame.grid(row=1, column=0, padx=10, pady=8, sticky="nsew")
        ctk.CTkLabel(modo_frame, text="Modo de Operação da Malha", font=("Arial", 18, "bold")).pack(pady=(8, 4))
        
        self.var_modo = ctk.IntVar(value=1)
        
        self.rb_fechada = ctk.CTkRadioButton(modo_frame, text="Malha Fechada (Controle PID)", variable=self.var_modo, value=1, command=self.enviar_modo_controle)
        self.rb_fechada.pack(pady=4)
        
        self.rb_aberta = ctk.CTkRadioButton(modo_frame, text="Malha Aberta (Tensão Direta)", variable=self.var_modo, value=0, command=self.enviar_modo_controle)
        self.rb_aberta.pack(pady=4)
        
        ctk.CTkLabel(modo_frame, text="Velocidade em Malha Aberta (RPM):", font=("Arial", 14)).pack(pady=(8, 0))
        ctk.CTkLabel(modo_frame, text="Faixa operacional: 0 a 1800 RPM", font=("Arial", 12, "italic")).pack(pady=(0, 4))
        self.entry_pwm_manual = ctk.CTkEntry(modo_frame, placeholder_text="0 a 1800", font=("Arial", 16), width=150, justify="center")
        self.entry_pwm_manual.pack(pady=6)
        self.entry_pwm_manual.bind("<Return>", lambda event: self.enviar_pwm_manual())
        
        self.btn_enviar_pwm = ctk.CTkButton(modo_frame, text="Aplicar Rotação", font=("Arial", 14, "bold"), fg_color="#9B59B6", hover_color="#8E44AD", command=self.enviar_pwm_manual)
        self.btn_enviar_pwm.pack(pady=8)

        # LINHA 2, COLUNA 1: Quadro de Setpoint (Malha Fechada)
        sp_frame = ctk.CTkFrame(parent, fg_color="transparent", border_width=1)
        sp_frame.grid(row=1, column=1, padx=10, pady=8, sticky="nsew")
        ctk.CTkLabel(sp_frame, text="Injeção de Degrau (Rastreamento)", font=("Arial", 18, "bold")).pack(pady=(8, 2))
        ctk.CTkLabel(sp_frame, text="Faixa operacional: 800 a 1720 RPM", font=("Arial", 12, "italic")).pack(pady=(0, 6))
        
        self.entry_setpoint = ctk.CTkEntry(sp_frame, placeholder_text="800 a 1720", font=("Arial", 20), width=150, justify="center")
        self.entry_setpoint.pack(pady=10)
        self.entry_setpoint.bind("<Return>", lambda event: self.enviar_setpoint())
        
        self.btn_enviar_sp = ctk.CTkButton(sp_frame, text="Aplicar Setpoint (RPM)", font=("Arial", 14, "bold"), command=self.enviar_setpoint)
        self.btn_enviar_sp.pack(pady=10)

        # LINHA 3, COLUNAS 0-1: Seleção do Diretório de Salvamento dos CSVs
        csv_frame = ctk.CTkFrame(parent, fg_color="transparent", border_width=1)
        csv_frame.grid(row=2, column=0, columnspan=2, padx=10, pady=(4, 8), sticky="ew")

        ctk.CTkLabel(csv_frame, text="Pasta de Salvamento (CSV):", font=("Arial", 14, "bold")).pack(side="left", padx=(12, 8), pady=10)
        
        self.entry_pasta_csv = ctk.CTkEntry(csv_frame, textvariable=self.var_pasta_csv, state="readonly", font=("Arial", 12))
        self.entry_pasta_csv.pack(side="left", fill="x", expand=True, padx=(0, 8), pady=10)

        self.btn_escolher_pasta = ctk.CTkButton(
            csv_frame,
            text="Selecionar Pasta...",
            width=145,
            font=("Arial", 13, "bold"),
            fg_color="#3498DB",
            hover_color="#2980B9",
            command=self.selecionar_pasta_csv
        )
        self.btn_escolher_pasta.pack(side="left", padx=(0, 6), pady=10)

        self.btn_abrir_pasta = ctk.CTkButton(
            csv_frame,
            text="Abrir Pasta",
            width=105,
            font=("Arial", 13),
            fg_color="#7F8C8D",
            hover_color="#616A6B",
            command=self.abrir_pasta_csv
        )
        self.btn_abrir_pasta.pack(side="left", padx=(0, 12), pady=10)

        # Aplica o bloqueio inicial correspondente ao modo selecionado (Malha Fechada)
        self.atualizar_estado_controles_modo()

    def atualizar_estado_controles_modo(self):
        modo_fechado = (self.var_modo.get() == 1)
        estado_mf = "normal" if modo_fechado else "disabled"
        estado_ma = "disabled" if modo_fechado else "normal"
        estado_troca_modo = "disabled" if self.motor_em_operacao else "normal"

        self.rb_fechada.configure(state=estado_troca_modo)
        self.rb_aberta.configure(state=estado_troca_modo)

        for widget_mf in (
            self.entry_kp,
            self.entry_ki,
            self.entry_kd,
            self.btn_enviar_pid,
            self.entry_setpoint,
            self.btn_enviar_sp,
        ):
            widget_mf.configure(state=estado_mf)

        for widget_ma in (
            self.entry_pwm_manual,
            self.btn_enviar_pwm,
        ):
            widget_ma.configure(state=estado_ma)

    def enviar_modo_controle(self):
        if self.motor_em_operacao:
            self.var_modo.set(self.modo_anterior)
            messagebox.showwarning(
                "Operação Bloqueada",
                "Não é permitido alterar entre Malha Aberta e Malha Fechada com o motor em operação.\nAcione PARADA primeiro."
            )
            return

        self.modo_anterior = self.var_modo.get()
        self.atualizar_estado_controles_modo()
        if self.serial_connection and self.serial_connection.is_open:
            modo = self.var_modo.get()
            self.enviar_comando_serial(f"M{modo}\n")

    def enviar_pwm_manual(self):
        if self.var_modo.get() != 0:
            return
        if not self.serial_connection or not self.serial_connection.is_open:
            messagebox.showerror("Erro", "Equipamento não conectado.")
            return
        try:
            rpm_alvo = float(self.entry_pwm_manual.get().replace(',', '.'))
            
            if rpm_alvo < self.RPM_MIN_MALHA_ABERTA or rpm_alvo > self.RPM_MAX_MALHA_ABERTA:
                raise ValueError("A velocidade em malha aberta deve estar entre 0 e 1800 RPM.")
            
            if rpm_alvo == 0.0:
                val_pwm = 0.0
            else:
                val_pwm = (rpm_alvo / self.RPM_MAX_MALHA_ABERTA) * 100.0
                val_pwm = min(100.0, max(0.0, val_pwm))

            tensao_v = self.calcular_tensao_analogica(val_pwm)

            self.var_tensao_analogica.set(f"{tensao_v:.2f} V")
            self.enviar_comando_serial(f"S{rpm_alvo:.1f}\n")
            self.enviar_comando_serial(f"O{val_pwm:.2f}\n")
            print(f"Malha Aberta: {rpm_alvo:.1f} RPM -> {val_pwm:.2f}% de PWM ({tensao_v:.2f} V) enviado ao ESP32.")
            
        except ValueError as ve:
            messagebox.showerror("Erro de Valor", str(ve))

    def criar_linha_dado(self, parent, texto, variavel, cor):
        frame = ctk.CTkFrame(parent, fg_color="transparent")
        frame.pack(fill="x", padx=20, pady=8)
        ctk.CTkLabel(frame, text=texto, font=("Arial", 16)).pack(side="left")
        ctk.CTkLabel(frame, textvariable=variavel, font=("Arial", 22, "bold"), text_color=cor).pack(side="right")

    def criar_linha_pid(self, parent, texto, var_atual, row):
        ctk.CTkLabel(parent, text=texto, font=("Arial", 14)).grid(row=row, column=0, padx=10, pady=9, sticky="e")
        entry = ctk.CTkEntry(parent, width=110)
        entry.grid(row=row, column=1, padx=10, pady=9)
        entry.bind("<Return>", lambda event: self.enviar_ganhos_pid_gui())
        ctk.CTkLabel(parent, textvariable=var_atual, font=("Arial", 15, "bold"), text_color=self.COR_GANHOS).grid(row=row, column=2, padx=(5, 15), sticky="w")
        return entry

    def criar_widgets_grafico(self, parent_frame):
        frame_grafico = ctk.CTkFrame(parent_frame, fg_color="transparent")
        frame_grafico.pack(side="left", fill="both", expand=True)

        frame_tabela = ctk.CTkFrame(parent_frame, width=280, border_width=1)
        frame_tabela.pack(side="right", fill="y", padx=10, pady=10)

        self.vis_sp = ctk.IntVar(value=1)
        self.vis_rpm = ctk.IntVar(value=1)
        self.vis_erro = ctk.IntVar(value=1)
        self.vis_pwm = ctk.IntVar(value=1)

        def criar_linha_tabela(parent, texto, variavel_check, variavel_valor, cor):
            linha = ctk.CTkFrame(parent, fg_color="transparent")
            linha.pack(fill="x", padx=15, pady=12)
            chk = ctk.CTkCheckBox(linha, text=texto, variable=variavel_check, command=self.toggle_visibilidade_linhas, 
                                  text_color=cor, fg_color=cor, hover_color=cor, font=("Arial", 14, "bold"))
            chk.pack(side="left")
            lbl = ctk.CTkLabel(linha, textvariable=variavel_valor, text_color=cor, font=("Arial", 14, "bold"))
            lbl.pack(side="right")

        criar_linha_tabela(frame_tabela, "Ref (SP)", self.vis_sp, self.var_setpoint_atual, self.COR_REF)
        criar_linha_tabela(frame_tabela, "Velocidade", self.vis_rpm, self.var_rpm_atual, self.COR_VP)
        criar_linha_tabela(frame_tabela, "Erro", self.vis_erro, self.var_erro, self.COR_ERRO)
        criar_linha_tabela(frame_tabela, "Saída PWM", self.vis_pwm, self.var_saida_pwm, self.COR_PWM)

        linha_tensao = ctk.CTkFrame(frame_tabela, fg_color="transparent")
        linha_tensao.pack(fill="x", padx=15, pady=(18, 12))
        ctk.CTkLabel(linha_tensao, text="Tensão AI1:", text_color=self.COR_OUT, font=("Arial", 14, "bold")).pack(side="left")
        ctk.CTkLabel(linha_tensao, textvariable=self.var_tensao_analogica, text_color=self.COR_OUT, font=("Arial", 15, "bold")).pack(side="right")

        plt.style.use('default')
        self.figura_grafico = plt.Figure(figsize=(8, 12), dpi=80, facecolor='white')
        self.axes_grafico = self.figura_grafico.subplots(3, 1, sharex=True)
        self.canvas_grafico = FigureCanvasTkAgg(self.figura_grafico, master=frame_grafico)
        self.canvas_grafico.get_tk_widget().pack(side="top", fill="both", expand=True)

        self.ax_rpm, self.ax_erro, self.ax_pwm = self.axes_grafico

        self.ax_rpm.set_title("Comportamento Dinâmico: Velocidade Mecânica", fontsize=14, color='black')
        self.ax_rpm.set_ylabel("Velocidade (RPM)", fontsize=12, color='black')
        self.ax_rpm.grid(True, alpha=0.5, color='gray')
        
        self.linha_rpm, = self.ax_rpm.plot([], [], color='#3498DB', linewidth=2.5)
        self.ponto_rpm, = self.ax_rpm.plot([], [], marker='o', color='#3498DB', markersize=6)
        self.linha_setpoint, = self.ax_rpm.plot([], [], color='#2ECC71', linestyle='--', linewidth=2.5)
        self.ponto_setpoint, = self.ax_rpm.plot([], [], marker='o', color='#2ECC71', markersize=6)
        
        self.ax_rpm.set_ylim(-50, 1950)
        self.ax_rpm.tick_params(colors='black')
        self.ax_rpm.set_facecolor('white')

        self.ax_erro.set_ylabel("Erro (RPM)", fontsize=12, color='black')
        self.ax_erro.grid(True, alpha=0.5, color='gray')
        self.linha_erro, = self.ax_erro.plot([], [], color='#E74C3C', linewidth=2.5)
        self.ponto_erro, = self.ax_erro.plot([], [], marker='o', color='#E74C3C', markersize=6)
        self.ax_erro.set_ylim(-1900, 1900)
        self.ax_erro.tick_params(colors='black')
        self.ax_erro.set_facecolor('white')

        self.ax_pwm.set_ylabel("Sinal PWM (%)", fontsize=12, color='black')
        self.ax_pwm.set_xlabel("Tempo de Ensaio (s)", fontsize=12, color='black')
        self.ax_pwm.grid(True, alpha=0.5, color='gray')
        self.ax_pwm.set_ylim(-5, 110) 
        self.linha_pwm, = self.ax_pwm.plot([], [], color='#9B59B6', linewidth=2.5)
        self.ponto_pwm, = self.ax_pwm.plot([], [], marker='o', color='#9B59B6', markersize=6)
        self.ax_pwm.tick_params(colors='black')
        self.ax_pwm.set_facecolor('white')

        for ax in self.axes_grafico:
            for spine in ax.spines.values():
                spine.set_color('black')

        self.figura_grafico.subplots_adjust(left=0.08, right=0.97, bottom=0.08, top=0.94, hspace=0.15)

    def toggle_visibilidade_linhas(self):
        status_sp = bool(self.vis_sp.get())
        status_rpm = bool(self.vis_rpm.get())
        status_erro = bool(self.vis_erro.get())
        status_pwm = bool(self.vis_pwm.get())

        self.linha_setpoint.set_visible(status_sp)
        self.ponto_setpoint.set_visible(status_sp)
        self.linha_rpm.set_visible(status_rpm)
        self.ponto_rpm.set_visible(status_rpm)
        self.linha_erro.set_visible(status_erro)
        self.ponto_erro.set_visible(status_erro)
        self.linha_pwm.set_visible(status_pwm)
        self.ponto_pwm.set_visible(status_pwm)
        self.canvas_grafico.draw()

    def enviar_setpoint(self):
        if self.var_modo.get() != 1:
            return
        if not self.serial_connection or not self.serial_connection.is_open:
            messagebox.showerror("Erro", "Equipamento não conectado.")
            return
        try:
            setpoint = float(self.entry_setpoint.get().replace(',', '.'))
            if setpoint < self.RPM_MIN_OPERACIONAL or setpoint > self.RPM_MAX_OPERACIONAL:
                raise ValueError("O Setpoint em malha fechada deve estar entre 800 e 1720 RPM.")
            self.enviar_comando_serial(f"S{setpoint:.1f}\n")
        except ValueError as ve:
            messagebox.showerror("Erro de Valor", str(ve))

    def atualizar_portas_com(self):
        ports = serial.tools.list_ports.comports()
        valores = [port.device for port in ports]
        if valores:
            self.combo_ports.configure(values=valores)
            if self.combo_ports.get() not in valores:
                self.combo_ports.set(valores[0])
        else:
            self.combo_ports.configure(values=[""])
            self.combo_ports.set("")

    def desconectar_serial(self, atualizar_ui=True, motivo_perda=False):
        """Encerra a leitura serial com segurança e restaura a interface para 'Conectar'."""
        self.thread_is_running = False
        if self.serial_thread and self.serial_thread.is_alive() and threading.current_thread() != self.serial_thread:
            self.serial_thread.join(timeout=0.5)
        self.serial_thread = None

        if self.serial_connection is not None:
            try:
                if self.serial_connection.is_open:
                    self.serial_connection.close()
            except Exception:
                pass
            self.serial_connection = None

        self.motor_em_operacao = False

        if atualizar_ui:
            if motivo_perda:
                self.var_status_comunicacao.set("PERDA DE CONEXÃO")
                self.label_comunicacao.configure(text_color="#E74C3C")
            else:
                self.var_status_comunicacao.set("DESCONECTADO")
                self.label_comunicacao.configure(text_color="#E74C3C")

            self.var_status_controlador.set("INATIVO")
            self.label_status.configure(text_color="#E74C3C")
            self.btn_iniciar.configure(state="disabled")
            self.btn_parar.configure(state="disabled")
            self.combo_ports.configure(state="normal")
            self.btn_atualizar_com.configure(state="normal")
            self.atualizar_portas_com()
            self.atualizar_estado_controles_modo()
            self.btn_conectar.configure(
                text="Conectar",
                fg_color=["#3a7ebf", "#1f538d"],
                hover_color=["#325882", "#14375e"],
                state="normal",
            )

    def tratar_perda_conexao_usb(self):
        """Chamado na thread principal quando o cabo USB do ESP32 é desconectado."""
        if self.desconexao_notificada:
            return
        self.desconexao_notificada = True
        self.desconectar_serial(atualizar_ui=True, motivo_perda=True)
        messagebox.showwarning(
            "Comunicação Interrompida",
            "A conexão USB com o ESP32 foi perdida!\nVerifique o cabo e clique em 'Conectar' novamente."
        )

    def conectar_desconectar_serial(self):
        if self.serial_connection is None:
            port = self.combo_ports.get().strip()
            if not port:
                messagebox.showwarning("Aviso", "Nenhuma porta COM selecionada.")
                return
            try:
                self.serial_connection = serial.Serial(port, 115200, timeout=1)
                self.desconexao_notificada = False
                self.ultimo_rx_t = time.time()
                self.limpar_dados_grafico()
                self.start_time = time.time()
                self.thread_is_running = True

                self.var_status_comunicacao.set("CONECTANDO...")
                self.label_comunicacao.configure(text_color="#F39C12")
                self.btn_conectar.configure(text="Conectando...", state="disabled")
                self.combo_ports.configure(state="disabled")
                self.btn_atualizar_com.configure(state="disabled")
                
                self.serial_thread = threading.Thread(target=self.ler_da_serial, daemon=True)
                self.serial_thread.start()
            except Exception as e:
                messagebox.showerror("Erro de Conexão", f"Falha na COM:\n{e}")
                self.serial_connection = None
                self.var_status_comunicacao.set("DESCONECTADO")
                self.label_comunicacao.configure(text_color="#E74C3C")
                self.combo_ports.configure(state="normal")
                self.btn_atualizar_com.configure(state="normal")
        else:
            self.desconectar_serial(atualizar_ui=True, motivo_perda=False)

    def ler_da_serial(self):
        for _ in range(20):
            if not self.thread_is_running:
                return
            time.sleep(0.1)
        
        if self.thread_is_running and self.serial_connection and self.serial_connection.is_open:
            porta_nome = self.serial_connection.port
            self.ultimo_rx_t = time.time()
            self.after(0, lambda: self.on_conexao_estabelecida(porta_nome))

        while self.thread_is_running and self.serial_connection:
            try:
                if self.serial_connection.in_waiting > 0:
                    line = self.serial_connection.readline().decode('utf-8', errors='ignore').strip()
                    self.ultimo_rx_t = time.time()
                    if line:
                        self.data_queue.put(line)
                else:
                    time.sleep(0.005)
            except (serial.SerialException, OSError, PermissionError) as e:
                if self.thread_is_running:
                    print(f"Perda de conexão USB na Serial: {e}")
                    self.thread_is_running = False
                    self.after(0, self.tratar_perda_conexao_usb)
                break
            except Exception as e:
                if self.thread_is_running:
                    print(f"Erro na Serial: {e}")
                    self.thread_is_running = False
                    self.after(0, self.tratar_perda_conexao_usb)
                break

    def on_conexao_estabelecida(self, porta_nome):
        if not self.thread_is_running:
            return
        self.var_status_comunicacao.set(f"CONECTADO ({porta_nome})")
        self.label_comunicacao.configure(text_color="#2ECC71")
        self.btn_conectar.configure(text="Desconectar", fg_color="#E74C3C", hover_color="#C0392B", state="normal")
        self.btn_iniciar.configure(state="normal")
        self.btn_parar.configure(state="normal")
        self.enviar_modo_controle()

    def processar_fila_serial(self):
        if not hasattr(self, 'ultimo_desenho_t'):
            self.ultimo_desenho_t = 0

        try:
            # Watchdog de comunicação: detecta desconexão silenciosa do USB no Windows
            if (
                self.thread_is_running
                and self.serial_connection is not None
                and self.ultimo_rx_t > 0
                and (time.time() - self.ultimo_rx_t) > self.TIMEOUT_SERIAL_S
            ):
                portas_ativas = {p.device for p in serial.tools.list_ports.comports()}
                if self.serial_connection.port not in portas_ativas:
                    self.tratar_perda_conexao_usb()

            linhas_processadas = 0
            ultimo_sp, ultimo_rpm, ultimo_erro, ultimo_pwm = None, None, None, None
            ultimo_kp, ultimo_ki, ultimo_kd = None, None, None
            linhas_csv = []
            
            while not self.data_queue.empty() and linhas_processadas < 200: 
                line = self.data_queue.get_nowait()
                
                if line.startswith("STATUS:"):
                    novo_status = line.split(':')[1].strip()
                    if novo_status == "ATIVO":
                        self.var_status_controlador.set("EM OPERAÇÃO")
                        self.label_status.configure(text_color="#2ECC71")
                        if not self.motor_em_operacao:
                            self.motor_em_operacao = True
                            self.atualizar_estado_controles_modo()
                    elif novo_status == "INATIVO":
                        self.var_status_controlador.set("PARADO")
                        self.label_status.configure(text_color="#E74C3C")
                        if self.motor_em_operacao:
                            self.motor_em_operacao = False
                            self.atualizar_estado_controles_modo()
                else:
                    parts = line.split(',')
                    if len(parts) == 8:
                        try:
                            t_ms, sp, rpm, erro, pwm, kp, ki, kd = map(float, parts)

                            if self.esp_t0_ms is None:
                                self.esp_t0_ms = t_ms

                            t_s = (t_ms - self.esp_t0_ms) / 1000.0

                            self.tempos_grafico.append(t_s)
                            self.setpoints_grafico.append(sp)
                            self.rpm_grafico.append(rpm)
                            self.erros_grafico.append(erro)
                            self.pwms_grafico.append(pwm)

                            ultimo_sp, ultimo_rpm, ultimo_erro, ultimo_pwm = sp, rpm, erro, pwm
                            ultimo_kp, ultimo_ki, ultimo_kd = kp, ki, kd

                            tempo_formatado = f"{t_s:.3f}"
                            linhas_csv.append([
                                tempo_formatado,
                                sp,
                                rpm,
                                erro,
                                pwm,
                                f"{kp:.5f}",
                                f"{ki:.5f}",
                                f"{kd:.5f}",
                            ])
                            linhas_processadas += 1
                        except ValueError:
                            pass
            
            if linhas_processadas > 0:
                if self.arquivo_log_atual:
                    try:
                        with open(self.arquivo_log_atual, 'a', newline='', encoding='utf-8') as f:
                            writer = csv.writer(f, delimiter=';')
                            writer.writerows(linhas_csv) 
                    except Exception as e:
                        print(f"Erro CSV: {e}")

                if ultimo_sp is not None:
                    tensao_v = self.calcular_tensao_analogica(ultimo_pwm)
                    self.var_setpoint_atual.set(f"{ultimo_sp:.1f} RPM")
                    self.var_rpm_atual.set(f"{ultimo_rpm:.1f} RPM")
                    self.var_erro.set(f"{ultimo_erro:.1f} RPM")
                    self.var_saida_pwm.set(f"{ultimo_pwm:.1f} %")
                    self.var_tensao_analogica.set(f"{tensao_v:.2f} V")
                    self.var_kp.set(f"{ultimo_kp:.5f}")
                    self.var_ki.set(f"{ultimo_ki:.5f}")
                    self.var_kd.set(f"{ultimo_kd:.5f}")

                lista_t = list(self.tempos_grafico)
                self.linha_rpm.set_data(lista_t, list(self.rpm_grafico))
                self.linha_setpoint.set_data(lista_t, list(self.setpoints_grafico))
                self.linha_erro.set_data(lista_t, list(self.erros_grafico))
                self.linha_pwm.set_data(lista_t, list(self.pwms_grafico))

                if lista_t:
                    self.ponto_rpm.set_data([lista_t[-1]], [self.rpm_grafico[-1]])
                    self.ponto_setpoint.set_data([lista_t[-1]], [self.setpoints_grafico[-1]])
                    self.ponto_erro.set_data([lista_t[-1]], [self.erros_grafico[-1]])
                    self.ponto_pwm.set_data([lista_t[-1]], [self.pwms_grafico[-1]])

                agora = time.time()
                if (agora - self.ultimo_desenho_t) > 0.05:
                    eixo_x_max = lista_t[-1]
                    eixo_x_min = max(0, eixo_x_max - self.TEMPO_JANELA_S)
                    self.ax_rpm.set_xlim(eixo_x_min, eixo_x_max + (self.TEMPO_JANELA_S * 0.05))
                    
                    if self.rpm_grafico:
                        pico_atual = max(max(self.rpm_grafico), max(self.setpoints_grafico))
                        limite_y = max(100, pico_atual * 1.15)
                        self.ax_rpm.set_ylim(-20, limite_y)

                    self.canvas_grafico.draw()
                    self.ultimo_desenho_t = agora

        except Exception as e:
            print(f"Erro fila: {e}")
        finally:
            self._after_fila = self.after(20, self.processar_fila_serial)

    def limpar_dados_grafico(self):
        self.esp_t0_ms = None
        self.var_tensao_analogica.set("0.00 V")
        self.tempos_grafico.clear()
        self.rpm_grafico.clear()
        self.setpoints_grafico.clear()
        self.erros_grafico.clear()
        self.pwms_grafico.clear()
        self.ax_rpm.set_xlim(0, self.TEMPO_JANELA_S)

    def enviar_ganhos_pid_gui(self):
        if self.var_modo.get() != 1:
            return
        if not self.serial_connection or not self.serial_connection.is_open:
            messagebox.showerror("Erro", "Equipamento não conectado.")
            return

        kp_txt = self.entry_kp.get().strip()
        ki_txt = self.entry_ki.get().strip()
        kd_txt = self.entry_kd.get().strip()

        if not kp_txt and not ki_txt and not kd_txt:
            messagebox.showwarning("Aviso", "Digite pelo menos um ganho (Kp, Ki ou Kd) para atualizar.")
            return

        try:
            novos_ganhos = {}
            if kp_txt:
                novos_ganhos["P"] = float(kp_txt.replace(',', '.'))
            if ki_txt:
                novos_ganhos["I"] = float(ki_txt.replace(',', '.'))
            if kd_txt:
                novos_ganhos["D"] = float(kd_txt.replace(',', '.'))
        except ValueError:
            messagebox.showerror("Erro de Valor", "Digite apenas valores numéricos válidos nos ganhos.")
            return

        if "P" in novos_ganhos:
            kp = novos_ganhos["P"]
            self.enviar_comando_serial(f"P{kp:.5f}\n")
            self.var_kp.set(f"{kp:.5f}")
            self.entry_kp.delete(0, "end")

        if "I" in novos_ganhos:
            ki = novos_ganhos["I"]
            self.enviar_comando_serial(f"I{ki:.5f}\n")
            self.var_ki.set(f"{ki:.5f}")
            self.entry_ki.delete(0, "end")

        if "D" in novos_ganhos:
            kd = novos_ganhos["D"]
            self.enviar_comando_serial(f"D{kd:.5f}\n")
            self.var_kd.set(f"{kd:.5f}")
            self.entry_kd.delete(0, "end")
    
    def iniciar_controle(self):
        if self.serial_connection and self.serial_connection.is_open:
            agora = datetime.now().strftime("%Y%m%d_%H%M%S")
            nome_arquivo = f"ensaio_motor_{agora}.csv"
            self.arquivo_log_atual = os.path.join(self.pasta_salvar_csv, nome_arquivo)
            
            try:
                os.makedirs(self.pasta_salvar_csv, exist_ok=True)
                with open(self.arquivo_log_atual, 'w', newline='', encoding='utf-8') as f:
                    writer = csv.writer(f, delimiter=';')
                    writer.writerow([
                        'Tempo(s)',
                        'Setpoint(RPM)',
                        'Velocidade_Medida(RPM)',
                        'Erro(RPM)',
                        'SaidaPWM(%)',
                        'Kp',
                        'Ki',
                        'Kd',
                    ])
                print(f"Gravando novo ensaio em: {self.arquivo_log_atual}")
            except Exception as e:
                self.arquivo_log_atual = None
                messagebox.showerror("Erro ao Salvar CSV", f"Não foi possível criar o arquivo na pasta escolhida:\n{e}")

            self.enviar_comando_serial(f"M{self.var_modo.get()}\n")
            self.enviar_comando_serial("A\n")
            self.motor_em_operacao = True
            self.atualizar_estado_controles_modo()
            self.limpar_dados_grafico()
            self.start_time = time.time()
    
    def parar_controle(self):
        if self.serial_connection and self.serial_connection.is_open:
            self.enviar_comando_serial("X\n")

    def enviar_comando_serial(self, comando):
        if self.serial_connection and self.serial_connection.is_open:
            try:
                self.serial_connection.write(comando.encode('utf-8'))
                time.sleep(0.05)
            except (serial.SerialException, OSError, PermissionError) as e:
                print(f"Falha ao enviar comando serial: {e}")
                self.tratar_perda_conexao_usb()

    def sair(self):
        if self._after_relogio is not None:
            try:
                self.after_cancel(self._after_relogio)
            except Exception:
                pass
        if self._after_fila is not None:
            try:
                self.after_cancel(self._after_fila)
            except Exception:
                pass

        self.desconectar_serial(atualizar_ui=False)
        self.quit()
        self.destroy()


if __name__ == "__main__":
    app = SupervisorioGUI()
    app.mainloop()