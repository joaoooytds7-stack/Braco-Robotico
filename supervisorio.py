"""
Sistema Supervisório em PC - Braço Robótico de 4 GDL
Universidade de Uberaba (UNIUBE) - Robótica e Controle Digital (2026/2)
Requisitos: pip install pyserial matplotlib
"""

import tkinter as tk
from tkinter import ttk, messagebox
import serial
import serial.tools.list_ports
from collections import deque
import csv
from datetime import datetime
import matplotlib.pyplot as plt
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg


class SupervisorioBraco:
    def __init__(self, root):
        self.root = root
        self.root.title("Supervisório - Braço Robótico 4 GDL (Controle Digital)")
        self.root.geometry("1050x680")

        self.ser = None
        self.gravando_csv = False
        self.arquivo_csv = None
        self.writer_csv = None

        # Buffers circulares para plotagem em tempo real (últimas 250 amostras = 5s a 50Hz)
        max_pts = 250
        self.t_buf = deque(maxlen=max_pts)
        self.sp_buf = deque(maxlen=max_pts)
        self.med_buf = deque(maxlen=max_pts)
        self.cmd_buf = deque(maxlen=max_pts)
        self.raw_deg_buf = deque(maxlen=max_pts)

        self.t0 = None
        self.sp_atual = 90.0
        self.kp_atual = 0.15

        self._construir_interface()
        self._atualizar_portas()
        self.root.after(20, self._loop_serial)

    def _construir_interface(self):
        frame_top = ttk.LabelFrame(self.root, text="Conexão Serial (115200 bps)", padding=8)
        frame_top.pack(fill="x", padx=10, pady=5)

        ttk.Label(frame_top, text="Porta COM:").pack(side="left", padx=5)
        self.combo_porta = ttk.Combobox(frame_top, width=15, state="readonly")
        self.combo_porta.pack(side="left", padx=5)

        ttk.Button(frame_top, text="Atualizar", command=self._atualizar_portas).pack(side="left", padx=5)
        self.btn_conectar = ttk.Button(frame_top, text="Conectar", command=self._alternar_conexao)
        self.btn_conectar.pack(side="left", padx=5)

        self.btn_csv = ttk.Button(frame_top, text="Iniciar Gravação CSV", command=self._alternar_csv)
        self.btn_csv.pack(side="right", padx=5)

        # Painel de Comandos e Parâmetros
        frame_ctrl = ttk.LabelFrame(self.root, text="Operação, Setpoint (SP) e Ganho Proporcional (Kp)", padding=8)
        frame_ctrl.pack(fill="x", padx=10, pady=5)

        ttk.Button(frame_ctrl, text="Gatilho Ciclo Autônomo ('1')", command=lambda: self._enviar("1")).pack(side="left", padx=5)
        ttk.Button(frame_ctrl, text="Degrau Sem Correção ('2')", command=lambda: self._enviar("2")).pack(side="left", padx=5)
        ttk.Button(frame_ctrl, text="Degrau Com Correção ('3')", command=lambda: self._enviar("3")).pack(side="left", padx=5)
        ttk.Button(frame_ctrl, text="Alternar Malha ('4')", command=lambda: self._enviar("4")).pack(side="left", padx=5)
        ttk.Button(frame_ctrl, text="Repouso ('r')", command=lambda: self._enviar("r")).pack(side="left", padx=5)

        frame_ajuste = ttk.Frame(self.root, padding=5)
        frame_ajuste.pack(fill="x", padx=10)

        self.lbl_sp = ttk.Label(frame_ajuste, text=f"Setpoint (SP): {self.sp_atual:.1f}°", font=("Arial", 10, "bold"))
        self.lbl_sp.pack(side="left", padx=10)
        ttk.Button(frame_ajuste, text="SP -5° ('-')", command=lambda: self._ajustar_sp(-5.0)).pack(side="left", padx=3)
        ttk.Button(frame_ajuste, text="SP +5° ('+')", command=lambda: self._ajustar_sp(5.0)).pack(side="left", padx=3)

        self.lbl_kp = ttk.Label(frame_ajuste, text=f"Ganho Kp: {self.kp_atual:.2f}", font=("Arial", 10, "bold"))
        self.lbl_kp.pack(side="left", padx=20)
        ttk.Button(frame_ajuste, text="Kp -0.05 ('j')", command=lambda: self._ajustar_kp(-0.05)).pack(side="left", padx=3)
        ttk.Button(frame_ajuste, text="Kp +0.05 ('k')", command=lambda: self._ajustar_kp(0.05)).pack(side="left", padx=3)

        self.lbl_status = ttk.Label(frame_ajuste, text="Malha: ATIVA | Ângulo: --.-°", foreground="blue", font=("Arial", 10, "bold"))
        self.lbl_status.pack(side="right", padx=10)

        # Gráfico em tempo real com 4 curvas simultâneas
        fig, self.ax = plt.subplots(figsize=(9.5, 4.5), dpi=100)
        self.ax.set_title("Monitoramento em Tempo Real da Junta da Base (50 Hz)")
        self.ax.set_xlabel("Tempo (s)")
        self.ax.set_ylabel("Ângulo / Sinal Equivalente (°)")
        self.ax.set_ylim(35, 145)
        self.ax.grid(True, linestyle="--", alpha=0.6)

        (self.line_raw,) = self.ax.plot([], [], label="Entrada Bruta (ADC eq. °)", color="#bbbbbb", linewidth=1.0)
        (self.line_med,) = self.ax.plot([], [], label="Entrada Filtrada IIR (°)", color="#007acc", linewidth=2.0)
        (self.line_sp,)  = self.ax.plot([], [], label="Setpoint SP (°)", color="#d9534f", linestyle="--", linewidth=1.8)
        (self.line_cmd,) = self.ax.plot([], [], label="Sinal de Controle u[k] (°)", color="#2ca02c", linewidth=1.5)
        self.ax.legend(loc="upper right")

        self.canvas = FigureCanvasTkAgg(fig, master=self.root)
        self.canvas.get_tk_widget().pack(fill="both", expand=True, padx=10, pady=5)

    def _atualizar_portas(self):
        portas = [p.device for p in serial.tools.list_ports.comports()]
        self.combo_porta["values"] = portas
        if portas:
            self.combo_porta.current(0)

    def _alternar_conexao(self):
        if self.ser and self.ser.is_open:
            self.ser.close()
            self.btn_conectar.config(text="Conectar")
            return

        porta = self.combo_porta.get()
        if not porta:
            messagebox.showwarning("Aviso", "Selecione uma porta COM.")
            return
        try:
            self.ser = serial.Serial(porta, 115200, timeout=0.05)
            self.t0 = None
            self.btn_conectar.config(text="Desconectar")
        except Exception as e:
            messagebox.showerror("Erro", f"Falha ao conectar: {e}")

    def _enviar(self, cmd):
        if self.ser and self.ser.is_open:
            self.ser.write(cmd.encode("ascii"))

    def _ajustar_sp(self, delta):
        self.sp_atual = max(45.0, min(135.0, self.sp_atual + delta))
        self.lbl_sp.config(text=f"Setpoint (SP): {self.sp_atual:.1f}°")
        self._enviar("+" if delta > 0 else "-")

    def _ajustar_kp(self, delta):
        self.kp_atual = max(0.0, min(0.30, round(self.kp_atual + delta, 2)))
        self.lbl_kp.config(text=f"Ganho Kp: {self.kp_atual:.2f}")
        self._enviar("k" if delta > 0 else "j")

    def _alternar_csv(self):
        if not self.gravando_csv:
            nome = f"ensaio_braco_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
            self.arquivo_csv = open(nome, "w", newline="", encoding="utf-8")
            self.writer_csv = csv.writer(self.arquivo_csv)
            self.writer_csv.writerow(["tempo_ms", "sp_deg", "adc_bruto", "angulo_medido_deg", "comando_deg", "malha_ativa", "adc_filtrado"])
            self.gravando_csv = True
            self.btn_csv.config(text="Parar Gravação CSV")
        else:
            self.gravando_csv = False
            if self.arquivo_csv:
                self.arquivo_csv.close()
            self.btn_csv.config(text="Iniciar Gravação CSV")

    def _loop_serial(self):
        if self.ser and self.ser.is_open:
            while self.ser.in_waiting > 0:
                try:
                    linha = self.ser.readline().decode("utf-8", errors="ignore").strip()
                    partes = linha.split(",")
                    if len(partes) == 7:
                        t_ms = int(partes[0])
                        sp_deg = int(partes[1]) / 10.0
                        adc_bruto = int(partes[2])
                        med_deg = int(partes[3]) / 10.0
                        cmd_deg = int(partes[4]) / 10.0
                        malha = int(partes[5])
                        adc_filt = int(partes[6]) / 10.0

                        if self.t0 is None:
                            self.t0 = t_ms
                        t_s = (t_ms - self.t0) / 1000.0

                        # Converte ADC bruto para equivalente em graus usando a reta calibrada
                        raw_deg = 45.0 + ((adc_bruto - 501.67) / (212.31 - 501.67)) * 90.0

                        self.t_buf.append(t_s)
                        self.sp_buf.append(sp_deg)
                        self.med_buf.append(med_deg)
                        self.cmd_buf.append(cmd_deg)
                        self.raw_deg_buf.append(raw_deg)

                        estado_txt = "ATIVA" if malha == 1 else "ABERTA"
                        self.lbl_status.config(text=f"Malha: {estado_txt} | Ângulo: {med_deg:.1f}°")

                        if self.gravando_csv and self.writer_csv:
                            self.writer_csv.writerow([t_ms, sp_deg, adc_bruto, med_deg, cmd_deg, malha, adc_filt])
                except ValueError:
                    pass

            if len(self.t_buf) > 2:
                self.line_raw.set_data(self.t_buf, self.raw_deg_buf)
                self.line_med.set_data(self.t_buf, self.med_buf)
                self.line_sp.set_data(self.t_buf, self.sp_buf)
                self.line_cmd.set_data(self.t_buf, self.cmd_buf)
                self.ax.set_xlim(self.t_buf[0], max(self.t_buf[-1], self.t_buf[0] + 1.0))
                self.canvas.draw_idle()

        self.root.after(20, self._loop_serial)


if __name__ == "__main__":
    root = tk.Tk()
    app = SupervisorioBraco(root)
    root.mainloop()
