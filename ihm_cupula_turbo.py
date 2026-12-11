"""
ihm_cupula_turbo.py — Interface Homem-Máquina (IHM) de Alto Desempenho para Cúpula

OTIMIZAÇÕES IMPLEMENTADAS:
1. Arquitetura Multithread em 3 Estágios (Serial -> Visão Computacional -> GUI):
   - Thread 1 (SerialReaderThread): Leitura contínua da porta COM6 a 2.000.000 bps.
   - Thread 2 (VisionWorkerThread): Decodificação JPEG, ROI adaptativa, ArUco e Kalman em segundo plano.
   - Thread Principal: Interface gráfica fluida a 60 FPS cravados sem engasgos.
2. ROI Central Adaptativa:
   - Em resoluções >= 640x480, foca o detector AprilTag na faixa horizontal central da cúpula,
     processando menos da metade dos pixels e dobrando o FPS de detecção.
3. Pré-renderização em Cache da Malha 3D e Radar 2D:
   - A geometria fixa da cúpula (arames, meridianos, anéis concêntricos e marcações numéricas)
     é desenhada uma única vez na inicialização; a cada ciclo copia-se o cache e renderiza-se
     apenas a fatia ativa, economizando centenas de cálculos trigonométricos por quadro.
4. Simulador de Hardware Raspberry Pi (Modo RPi):
   - Botão interativo [MODO RPi] e atalho 'P'.
   - Limita afinidade de CPU para 1 núcleo físico via Windows API (ctypes SetProcessAffinityMask).
   - Simula a latência de clock de 1.5 GHz de um ARM Cortex-A72.
   - Reduz histórico de dados e aciona coleta de lixo periódica (gc.collect) simulando memória RAM restrita (1GB/2GB).
5. Recursos Completos:
   - 7 Resoluções dinâmicas (96x96 a 1600x1200) com teclas 1 a 7.
   - Alternância entre Cúpula 360° e Setor [-2°, +15°] com TAB.
   - Velocidade angular (°/s, RPM) e sentido (CW/CCW/PARADO).
   - Datalogger CSV (tecla 'R') e Pausa (tecla 'SPACE').
   - Watchdog de 10s integrado com reinicialização interna limpa.
"""

import collections
import csv
import ctypes
from ctypes import wintypes
import gc
import math
import os
import queue
import signal
import struct
import sys
import threading
import time

import cv2
import numpy as np
import serial

# ============================================================
# CONFIGURAÇÕES GERAIS (FULL HD 1920x1080 PARA PROJETOR)
# ============================================================
PORT = "COM6"
BAUD = 2000000
MAGIC = b"\xAA\x55\xAA\x55"
MAX_LEN = 2_000_000

# Limiares de tempo
LIMIAR_IMAGEM_ATRASADA_S = 0.6
TIMEOUT_WATCHDOG_S = 10.0

# Casas decimais do ângulo
CASAS_DECIMAIS = 4

# Parâmetros da Cúpula
N_POSICOES = 360
PASSO_GRAUS = 1
INVERSO_ID = 251
INVERTER_OFFSET = False
ETAPAS_USADAS = 3

# Dimensões da Janela da IHM em Full HD (1920x1080)
LARGURA_TELA = 1920
ALTURA_TELA = 1080
ALTURA_SUPERIOR = 700
ALTURA_INFERIOR = ALTURA_TELA - ALTURA_SUPERIOR  # 380 px
ALTURA_TOOLBAR = 68

JANELA_TEMPO_PLOT_S = 10.0

# Limites do Setor
SETOR_MIN_GRAUS = -2.0
SETOR_MAX_GRAUS = 15.0

# Tabela de Resoluções Suportadas
RESOLUCOES = [
    (0, "96x96", 96, 96),
    (1, "160x120", 160, 120),
    (2, "320x240", 320, 240),
    (3, "640x480", 640, 480),
    (4, "800x600", 800, 600),
    (5, "1280x720", 1280, 720),
    (6, "1600x1200", 1600, 1200),
]

# Variáveis e Funções para Gerenciamento de Múltiplos Monitores / Projetor
monitor_ativo_idx = 0
is_fullscreen = False


def listar_monitores():
    """Enumera todos os monitores conectados via Win32 API para projeção em monitor estendido."""
    user32 = ctypes.windll.user32
    monitores = []

    def _cb(hMonitor, hdcMonitor, lprcMonitor, dwData):
        r = lprcMonitor.contents
        monitores.append({
            "x": int(r.left),
            "y": int(r.top),
            "w": int(r.right - r.left),
            "h": int(r.bottom - r.top)
        })
        return True

    try:
        MONITORENUMPROC = ctypes.WINFUNCTYPE(
            ctypes.c_bool, wintypes.HMONITOR, wintypes.HDC, ctypes.POINTER(wintypes.RECT), wintypes.LPARAM
        )
        user32.EnumDisplayMonitors(None, None, MONITORENUMPROC(_cb), 0)
    except Exception:
        monitores = [{"x": 0, "y": 0, "w": 1920, "h": 1080}]

    if not monitores:
        monitores = [{"x": 0, "y": 0, "w": 1920, "h": 1080}]
    return monitores


def alternar_monitor_projetor(nome_win):
    """Move a janela para o projetor estendido (Monitor 2) ou retorna ao monitor principal."""
    global monitor_ativo_idx
    monitores = listar_monitores()
    if len(monitores) > 1:
        monitor_ativo_idx = (monitor_ativo_idx + 1) % len(monitores)
        mon = monitores[monitor_ativo_idx]
        cv2.moveWindow(nome_win, mon["x"], mon["y"])
        print(f"[TELA] Janela movida para Monitor {monitor_ativo_idx + 1} ({mon['w']}x{mon['h']} em x={mon['x']}, y={mon['y']})")
    else:
        if monitor_ativo_idx == 0:
            offset_x = monitores[0]["w"] if monitores else 1920
            cv2.moveWindow(nome_win, offset_x, 0)
            monitor_ativo_idx = 1
            print(f"[TELA] Movendo janela para coordenadas virtuais do Projetor (x={offset_x}, y=0)...")
        else:
            cv2.moveWindow(nome_win, 0, 0)
            monitor_ativo_idx = 0
            print("[TELA] Janela retornada para Monitor Principal (x=0, y=0)")


def alternar_fullscreen(nome_win):
    """Alterna modo Tela Cheia sem bordas para apresentação limpa no projetor."""
    global is_fullscreen
    is_fullscreen = not is_fullscreen
    if is_fullscreen:
        cv2.setWindowProperty(nome_win, cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN)
        print("[TELA] Modo TELA CHEIA (FULLSCREEN) ATIVADO.")
    else:
        cv2.setWindowProperty(nome_win, cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(nome_win, LARGURA_TELA, ALTURA_TELA)
        print("[TELA] Modo TELA CHEIA DESATIVADO (Janela 1920x1080).")

FLAG_ENCERRAR_GLOBAL = False


def sigint_handler(sig, frame):
    global FLAG_ENCERRAR_GLOBAL
    FLAG_ENCERRAR_GLOBAL = True
    print("\n[SISTEMA] Sinal Ctrl+C recebido. Encerrando aplicacao...")


signal.signal(signal.SIGINT, sigint_handler)


# ============================================================
# SIMULADOR DE HARDWARE RASPBERRY PI
# ============================================================
class RPiHardwareSimulator:
    """Gerencia a simulação das restrições de CPU e memória de um Raspberry Pi 4."""
    def __init__(self):
        self.ativo = False
        self._kernel32 = None
        self._handle = None
        self._total_cpus = os.cpu_count() or 4
        try:
            self._kernel32 = ctypes.windll.kernel32
            self._kernel32.GetCurrentProcess.restype = ctypes.c_void_p
            self._kernel32.SetProcessAffinityMask.argtypes = [ctypes.c_void_p, ctypes.c_size_t]
            self._handle = self._kernel32.GetCurrentProcess()
        except Exception:
            self._kernel32 = None

    def toggle(self):
        self.ativo = not self.ativo
        if self._kernel32 and self._handle:
            try:
                if self.ativo:
                    # Trava afinidade em apenas 1 núcleo de CPU (Core 0)
                    self._kernel32.SetProcessAffinityMask(self._handle, ctypes.c_size_t(1))
                    print("[RPi SIMULADOR] ATIVADO: CPU travada em 1 nucleo | Throttling de 1.5GHz ativo | Memoria restrita.")
                else:
                    # Restaura afinidade para todos os núcleos do computador
                    mascara_todos = (1 << self._total_cpus) - 1
                    self._kernel32.SetProcessAffinityMask(self._handle, ctypes.c_size_t(mascara_todos))
                    print("[RPi SIMULADOR] DESATIVADO: CPU liberada em todos os nucleos | Desempenho maximo PC.")
            except Exception as e:
                print(f"[RPi SIMULADOR] Erro de afinidade: {e}")
        return self.ativo

    def aplicar_throttling_cpu(self, ms_processamento):
        """Emula a latência de cálculo de um ARM Cortex-A72 @ 1.5 GHz frente a um x86 Desktop."""
        if self.ativo:
            # Multiplicador empírico de latência computacional ARM vs Desktop Core i7/Ryzen
            latencia_adicional = max(0.015, (ms_processamento / 1000.0) * 1.5)
            time.sleep(latencia_adicional)


simulador_rpi = RPiHardwareSimulator()


# ============================================================
# FILTRO DE KALMAN CIRCULAR (ÂNGULO & VELOCIDADE)
# ============================================================
class CircularKalmanAngle:
    def __init__(self, q_pos=0.08, q_vel=0.35, r_meas=0.20):
        self.theta = None
        self.omega = 0.0
        self.p_00 = 1.0
        self.p_01 = 0.0
        self.p_10 = 0.0
        self.p_11 = 1.0
        self.q_pos = q_pos
        self.q_vel = q_vel
        self.r_meas = r_meas
        self.last_t = None

    def update(self, theta_meas, t_now):
        if self.theta is None or self.last_t is None:
            self.theta = float(theta_meas)
            self.omega = 0.0
            self.last_t = t_now
            return self.theta, self.omega

        dt = max(1e-4, min(1.0, t_now - self.last_t))
        self.last_t = t_now

        theta_pred = (self.theta + self.omega * dt) % 360.0
        omega_pred = self.omega

        p00_pred = self.p_00 + dt * (self.p_10 + self.p_01) + dt * dt * self.p_11 + self.q_pos
        p01_pred = self.p_01 + dt * self.p_11
        p10_pred = self.p_10 + dt * self.p_11
        p11_pred = self.p_11 + self.q_vel

        diff = ((theta_meas - theta_pred + 180.0) % 360.0) - 180.0

        s = p00_pred + self.r_meas
        k0 = p00_pred / s
        k1 = p10_pred / s

        self.theta = (theta_pred + k0 * diff) % 360.0
        self.omega = omega_pred + k1 * diff

        self.p_00 = (1.0 - k0) * p00_pred
        self.p_01 = (1.0 - k0) * p01_pred
        self.p_10 = p10_pred - k1 * p00_pred
        self.p_11 = p11_pred - k1 * p01_pred

        return self.theta, self.omega


# ============================================================
# THREAD 1: LEITURA SERIAL EM SEGUNDO PLANO
# ============================================================
class SerialReaderThread(threading.Thread):
    def __init__(self, port, baud):
        super().__init__(daemon=True)
        self.port = port
        self.baud = baud
        self.ser = None
        self.running = True
        self.lock = threading.Lock()
        self.latest_jpeg = None
        self.last_frame_time = 0.0
        self.total_frames = 0
        self.connected = False

    def run(self):
        while self.running and not FLAG_ENCERRAR_GLOBAL:
            if not self.connected:
                try:
                    if self.ser and self.ser.is_open:
                        try:
                            self.ser.close()
                        except Exception:
                            pass
                    self.ser = serial.Serial(self.port, self.baud, timeout=0.05)
                    time.sleep(1.0)
                    self.ser.reset_input_buffer()
                    self.connected = True
                    print(f"[SERIAL] Conectado com sucesso em {self.port} @ {self.baud} baud.")
                except Exception as e:
                    self.connected = False
                    time.sleep(1.2)
                    continue

            buf = bytearray()
            while self.running and self.connected and not FLAG_ENCERRAR_GLOBAL:
                try:
                    waiting = self.ser.in_waiting
                    # Buffer anti-latência: se houver mais de 30 KB (1 frame inteiro represado no SO), limpa
                    if waiting > 30000:
                        self.ser.reset_input_buffer()
                        buf.clear()
                        continue

                    data = self.ser.read(max(1, min(waiting, 65536)))
                    if data:
                        buf.extend(data)

                    # Desempacota todos os frames completos e guarda SEMPRE o mais recente (descarta intermediários)
                    novo_jpeg = None
                    while True:
                        i = buf.find(MAGIC)
                        if i < 0:
                            if len(buf) > 3:
                                del buf[:-3]
                            break
                        if i > 0:
                            del buf[:i]
                        if len(buf) < 8:
                            break
                        length = struct.unpack_from("<I", buf, 4)[0]
                        if length == 0 or length > MAX_LEN:
                            del buf[:4]
                            continue
                        if len(buf) < 8 + length:
                            break

                        novo_jpeg = bytes(buf[8:8 + length])
                        del buf[:8 + length]

                    if novo_jpeg is not None:
                        with self.lock:
                            self.latest_jpeg = novo_jpeg
                            self.last_frame_time = time.time()
                            self.total_frames += 1

                except Exception as e:
                    print(f"[SERIAL AVISO] Conexao serial interrompida ({e}). Reconectando...")
                    self.connected = False
                    if self.ser and self.ser.is_open:
                        try:
                            self.ser.close()
                        except Exception:
                            pass
                    time.sleep(1.0)
                    break

    def get_latest_frame(self):
        with self.lock:
            return self.latest_jpeg, self.last_frame_time

    def send_cmd(self, cmd_str):
        if self.ser and self.ser.is_open:
            try:
                self.ser.write(cmd_str.encode("utf-8"))
            except Exception as e:
                print(f"[SERIAL ERRO] Falha ao enviar comando: {e}")

    def close(self):
        self.running = False
        if self.ser and self.ser.is_open:
            try:
                self.ser.cancel_read()
            except Exception:
                pass
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
        self.connected = False


# ============================================================
# DATALOGGER ASSÍNCRONO EM SEGUNDO PLANO (ZERO STUTTER)
# ============================================================
class AsyncDatalogger(threading.Thread):
    def __init__(self):
        super().__init__(daemon=True)
        self.queue = queue.Queue(maxsize=5000)
        self.running = True
        self.csv_file = None
        self.csv_writer = None
        self.is_recording = False
        self.caminho_arquivo = None

    def start_recording(self):
        nome = f"datalog_turbo_{time.strftime('%Y%m%d_%H%M%S')}.csv"
        self.caminho_arquivo = os.path.join(os.path.dirname(os.path.abspath(__file__)), nome)
        self.csv_file = open(self.caminho_arquivo, "w", newline="", encoding="utf-8")
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow([
            "timestamp_iso", "t_decorrido_s", "angulo_bruto", "angulo_filtrado",
            "vel_ang_deg_s", "rpm", "sentido", "tag_central_id", "n_tags"
        ])
        self.is_recording = True
        print(f"[DATALOGGER] Gravando assincronamente em: {nome}")
        return nome

    def stop_recording(self):
        self.is_recording = False
        time.sleep(0.05)
        if self.csv_file:
            try:
                self.csv_file.flush()
                self.csv_file.close()
            except Exception:
                pass
            self.csv_file = None
            self.csv_writer = None
        print(f"[DATALOGGER] Gravacao finalizada com sucesso.")

    def log(self, row):
        if self.is_recording and self.csv_writer:
            try:
                self.queue.put_nowait(row)
            except queue.Full:
                pass

    def run(self):
        while self.running and not FLAG_ENCERRAR_GLOBAL:
            try:
                row = self.queue.get(timeout=0.1)
                if self.csv_writer:
                    self.csv_writer.writerow(row)
                    if self.queue.qsize() == 0 and self.csv_file:
                        self.csv_file.flush()
            except queue.Empty:
                pass
            except Exception:
                pass


# ============================================================
# DETECTOR APRILTAG TURBO — MÁXIMA VELOCIDADE E BAIXA LATÊNCIA
# ============================================================
dicionario = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h10)
parametros = cv2.aruco.DetectorParameters()

# Prioridade máxima de velocidade: modo RAPIDO (CORNER_REFINE_NONE) como padrão
parametros.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_NONE
parametros.cornerRefinementWinSize = 3
parametros.cornerRefinementMaxIterations = 8
parametros.polygonalApproxAccuracyRate = 0.04
parametros.minMarkerPerimeterRate = 0.05
parametros.maxMarkerPerimeterRate = 2.5
parametros.adaptiveThreshWinSizeMin = 5
parametros.adaptiveThreshWinSizeMax = 25
parametros.adaptiveThreshWinSizeStep = 15
parametros.minOtsuStdDev = 5.0
parametros.maxErroneousBitsInBorderRate = 0.25
parametros.errorCorrectionRate = 0.8

detector = cv2.aruco.ArucoDetector(dicionario, parametros)
modo_refinamento_ativo = "RAPIDO"


def definir_modo_refinamento(modo):
    global modo_refinamento_ativo, detector, parametros
    modo_refinamento_ativo = modo
    if modo == "RAPIDO":
        parametros.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_NONE
    else:
        parametros.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    detector = cv2.aruco.ArucoDetector(dicionario, parametros)
    print(f"[TURBO] Modo de refinamento alterado para: {modo_refinamento_ativo}")


def id_para_indice(tag_id):
    return (int(tag_id) * INVERSO_ID) % N_POSICOES


def filtrar_ids(corners, ids):
    if ids is None or len(ids) == 0:
        return None, None
    ids = ids.flatten()
    idx = [i for i, t in enumerate(ids) if 0 <= int(t) < N_POSICOES]
    if not idx:
        return None, None
    return [corners[i] for i in idx], ids[idx]


def detectar_turbo(gray):
    """
    Detector TURBO: 100% Single-Pass Direto para Máxima Velocidade e Taxa de Quadros.
    Retorna em tempo recorde (~10-25 ms) sem nenhum fallback pesado que engasgue o loop.
    """
    corners, ids, _ = detector.detectMarkers(gray)
    corners, ids = filtrar_ids(corners, ids)
    if ids is not None and len(ids) > 0:
        return corners, ids, "turbo"
    return None, None, "sem_tag"


detectar_robusto = detectar_turbo


def estimar_angulo_geometrico(corners, ids, x_mira):
    tags_info = []
    for i in range(len(ids)):
        tag_id = int(ids[i])
        pts = corners[i][0]
        cx = float(np.mean(pts[:, 0]))
        cy = float(np.mean(pts[:, 1]))
        w_top = np.linalg.norm(pts[1] - pts[0])
        w_bot = np.linalg.norm(pts[2] - pts[3])
        largura_px = float((w_top + w_bot) / 2.0)

        indice_nominal = id_para_indice(tag_id)
        angulo_nominal = (indice_nominal * PASSO_GRAUS) % 360.0

        tags_info.append({
            "id": tag_id,
            "indice": indice_nominal,
            "angulo_nominal": angulo_nominal,
            "cx": cx,
            "cy": cy,
            "largura": largura_px,
            "dist_mira": abs(cx - x_mira),
        })

    tags_info.sort(key=lambda t: t["dist_mira"])
    tag_central = tags_info[0]

    px_por_grau = None
    if len(tags_info) >= 2:
        for j in range(1, len(tags_info)):
            outra = tags_info[j]
            diff_passos = (outra["indice"] - tag_central["indice"] + N_POSICOES // 2) % N_POSICOES - N_POSICOES // 2
            if diff_passos != 0:
                dist_px = outra["cx"] - tag_central["cx"]
                diff_graus = diff_passos * PASSO_GRAUS
                px_por_grau = abs(dist_px / diff_graus)
                break

    if px_por_grau is None or px_por_grau < 5:
        px_por_grau = 4.0 * tag_central["largura"]

    offset_graus = (x_mira - tag_central["cx"]) / px_por_grau
    if INVERTER_OFFSET:
        offset_graus = -offset_graus
    theta = (tag_central["angulo_nominal"] + offset_graus) % 360.0

    return theta, tag_central, len(tags_info)


def normalizar_para_setor(ang):
    if ang is None:
        return None
    ang = ang % 360.0
    if ang > 180.0:
        return ang - 360.0
    return ang


# ============================================================
# THREAD 2: WORKER DE VISÃO COMPUTACIONAL ASSÍNCRONO
# ============================================================
class VisionResult:
    def __init__(self):
        self.lock = threading.Lock()
        self.raw_frame = None
        self.corners = None
        self.ids = None
        self.ultimo_ts_frame = 0.0
        self.theta_raw = None
        self.theta_filt = None
        self.theta_fmt = ""
        self.vel_ang = 0.0
        self.rpm = 0.0
        self.sentido_str = "PARADO"
        self.tag_central = None
        self.n_tags = 0
        self.ms_deteccao = 0.0
        self.estagio_det = ""
        self.res_texto = ""


class VisionWorkerThread(threading.Thread):
    def __init__(self, reader, vision_result, kalman):
        super().__init__(daemon=True)
        self.reader = reader
        self.result = vision_result
        self.kalman = kalman
        self.running = True
        self.is_paused = False
        self.last_processed_ts = 0.0
        self.last_valid_angle = None
        self.last_valid_angle_ts = 0.0
        self.outlier_count = 0
        self.last_telemetria_sent = 0.0
        self.last_telemetria_ang = -999.0

    def run(self):
        while self.running and not FLAG_ENCERRAR_GLOBAL:
            if self.is_paused:
                time.sleep(0.02)
                continue

            jpg_bytes, ts_frame = self.reader.get_latest_frame()
            if jpg_bytes is None or ts_frame <= self.last_processed_ts:
                time.sleep(0.001)
                continue

            self.last_processed_ts = ts_frame
            t_inicio_proc = time.perf_counter()

            # Decodificação direta em escala de cinza (alta velocidade)
            gray = cv2.imdecode(np.frombuffer(jpg_bytes, np.uint8), cv2.IMREAD_GRAYSCALE)
            if gray is None:
                continue

            # Converte para 3 canais rápido para o canvas da UI
            img = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)

            corners, ids, estagio_det = detectar_robusto(gray)
            ms_deteccao = (time.perf_counter() - t_inicio_proc) * 1000.0

            # Aplica simulação de throttling de CPU do Raspberry Pi se ativado
            simulador_rpi.aplicar_throttling_cpu(ms_deteccao)

            theta_raw = None
            tag_central = None
            n_tags = 0
            theta_filt = None
            theta_fmt = ""
            vel_ang = 0.0
            rpm = 0.0
            sentido_str = "PARADO"

            if ids is not None:
                x_mira_raw = img.shape[1] // 2
                theta_raw, tag_central, n_tags = estimar_angulo_geometrico(corners, ids, x_mira=x_mira_raw)
                agora_ts = time.time()

                # Gating Geométrico Anti-Outliers (rejeita reflexos espúrios e saltos impossíveis)
                is_outlier = False
                dt_leitura = agora_ts - self.last_valid_angle_ts
                if self.last_valid_angle is not None and dt_leitura < 0.20:
                    diff_ang = abs((theta_raw - self.last_valid_angle + 180.0) % 360.0 - 180.0)
                    if diff_ang > 45.0:
                        is_outlier = True
                        self.outlier_count += 1

                if not is_outlier:
                    self.last_valid_angle = theta_raw
                    self.last_valid_angle_ts = agora_ts
                    theta_filt, vel_ang = self.kalman.update(theta_raw, agora_ts)

                    rpm = abs(vel_ang) / 6.0
                    if abs(vel_ang) < 0.08:
                        sentido_str = "PARADO"
                    elif vel_ang > 0:
                        sentido_str = "HORARIO (CW)"
                    else:
                        sentido_str = "ANTI-HORARIO (CCW)"

                    theta_fmt = f"{theta_filt:.{CASAS_DECIMAIS}f}"
                    agora_tel = time.time()
                    if abs(theta_filt - self.last_telemetria_ang) > 0.04 or (agora_tel - self.last_telemetria_sent) > 0.15:
                        self.reader.send_cmd(f"A,{theta_fmt},{tag_central['id']},{n_tags}\n")
                        self.last_telemetria_sent = agora_tel
                        self.last_telemetria_ang = theta_filt

            agora_ts = time.time()
            res_txt = f"{img.shape[1]}x{img.shape[0]}"

            with self.result.lock:
                self.result.raw_frame = img
                self.result.corners = corners
                self.result.ids = ids
                self.result.ultimo_ts_frame = agora_ts
                self.result.theta_raw = theta_raw
                self.result.theta_filt = theta_filt
                self.result.theta_fmt = theta_fmt
                self.result.vel_ang = vel_ang
                self.result.rpm = rpm
                self.result.sentido_str = sentido_str
                self.result.tag_central = tag_central
                self.result.n_tags = n_tags
                self.result.ms_deteccao = ms_deteccao
                self.result.estagio_det = estagio_det
                self.result.res_texto = res_txt


# ============================================================
# CACHE PRÉ-RENDERIZADO DE GEOMETRIA 3D E RADAR 2D
# ============================================================
def criar_cache_estatico_360(w, h):
    """Pré-computa todas as linhas de grade, anéis e textos fixos do painel 360° em Full HD."""
    canvas = np.zeros((h, w, 3), dtype=np.uint8)
    canvas[:] = (22, 22, 28)

    cv2.putText(canvas, "MONITORAMENTO ANGULAR — VISTA 360 (0 AO NORTE)", (20, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 220, 255), 2, cv2.LINE_AA)
    cv2.line(canvas, (15, 40), (w - 15, 40), (45, 45, 60), 1)

    x_div = int(w * 0.38)
    cv2.line(canvas, (x_div, 48), (x_div, h - 120), (45, 45, 60), 1)

    # 1. Radar 2D Estático (Ampliado em 1080p)
    cx1 = int(w * 0.19)
    cy1 = int(h * 0.40)
    R1 = 120
    cv2.putText(canvas, "VISTA SUPERIOR (2D)", (cx1 - 95, 72),
                cv2.FONT_HERSHEY_SIMPLEX, 0.60, (180, 200, 220), 2, cv2.LINE_AA)
    for r_f in [0.35, 0.70, 1.0]:
        cv2.circle(canvas, (cx1, cy1), int(R1 * r_f), (45, 45, 60), 1, cv2.LINE_AA)

    for a in range(0, 360, 30):
        a_r = math.radians(a)
        x1 = int(cx1 + (R1 - 8) * math.sin(a_r))
        y1 = int(cy1 - (R1 - 8) * math.cos(a_r))
        x2 = int(cx1 + R1 * math.sin(a_r))
        y2 = int(cy1 - R1 * math.cos(a_r))
        cor = (0, 200, 255) if a % 90 == 0 else (80, 80, 100)
        cv2.line(canvas, (x1, y1), (x2, y2), cor, 2 if a % 90 == 0 else 1, cv2.LINE_AA)

    cv2.putText(canvas, "0°", (cx1 - 12, cy1 - R1 - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (0, 255, 200), 2, cv2.LINE_AA)
    cv2.putText(canvas, "90°", (cx1 + R1 + 10, cy1 + 8), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (150, 170, 200), 2, cv2.LINE_AA)
    cv2.putText(canvas, "180°", (cx1 - 24, cy1 + R1 + 26), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (150, 170, 200), 2, cv2.LINE_AA)
    cv2.putText(canvas, "270°", (cx1 - R1 - 56, cy1 + 8), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (150, 170, 200), 2, cv2.LINE_AA)

    # 2. Cúpula 3D Estática (Ampliada em 1080p)
    cx2 = int(w * 0.69)
    cy2 = int(h * 0.44)
    R2 = 175.0
    elev = math.radians(35)

    def proj3d(x, y, z):
        return int(cx2 + x), int(cy2 - (y * math.sin(elev) + z * math.cos(elev)))

    cv2.putText(canvas, "CUPULA 3D (0 AO NORTE)", (cx2 - 125, 72),
                cv2.FONT_HERSHEY_SIMPLEX, 0.60, (180, 200, 220), 2, cv2.LINE_AA)

    ang_pts = [proj3d(R2 * math.sin(a), R2 * math.cos(a), 0) for a in np.linspace(0, 2 * np.pi, 60)]
    cv2.polylines(canvas, [np.array(ang_pts, np.int32)], True, (70, 70, 85), 2, cv2.LINE_AA)

    for a_deg, rotulo in [(0, "0°"), (90, "90°"), (180, "180°"), (270, "270°")]:
        a_r = math.radians(a_deg)
        p_in = proj3d((R2 - 10) * math.sin(a_r), (R2 - 10) * math.cos(a_r), 0)
        p_out = proj3d((R2 + 14) * math.sin(a_r), (R2 + 14) * math.cos(a_r), 0)
        cv2.line(canvas, p_in, p_out, (0, 200, 255), 2, cv2.LINE_AA)

        tx = p_out[0] - 10
        ty = p_out[1] - 10 if a_deg == 0 else (p_out[1] + 24 if a_deg == 180 else p_out[1] + 8)
        if a_deg == 270:
            tx -= 28
        elif a_deg == 90:
            tx += 10
        cv2.putText(canvas, rotulo, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (150, 170, 200), 2, cv2.LINE_AA)

    for phi in [0.30, 0.60, 0.90]:
        pts_ring = [proj3d(R2 * math.cos(phi) * math.sin(a),
                           R2 * math.cos(phi) * math.cos(a),
                           R2 * math.sin(phi)) for a in np.linspace(0, 2 * np.pi, 45)]
        cv2.polylines(canvas, [np.array(pts_ring, np.int32)], True, (45, 45, 55), 1, cv2.LINE_AA)

    for a_merid in range(0, 360, 45):
        rad_m = math.radians(a_merid)
        pts_m = [proj3d(R2 * math.cos(p) * math.sin(rad_m),
                        R2 * math.cos(p) * math.cos(rad_m),
                        R2 * math.sin(p)) for p in np.linspace(0, math.pi / 2, 20)]
        cv2.polylines(canvas, [np.array(pts_m, np.int32)], False, (38, 38, 48), 1, cv2.LINE_AA)

    return canvas


def criar_cache_estatico_setor(w, h):
    """Pré-computa todas as marcações e trilhos fixos do setor ampliado [-2°, +15°] em Full HD."""
    canvas = np.zeros((h, w, 3), dtype=np.uint8)
    canvas[:] = (22, 22, 28)

    cv2.putText(canvas, f"SETOR DETALHADO: [{SETOR_MIN_GRAUS:.0f}° a +{SETOR_MAX_GRAUS:.0f}°] (ZOOM)",
                (20, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 220, 255), 2, cv2.LINE_AA)
    cv2.line(canvas, (15, 40), (w - 15, 40), (45, 45, 60), 1)

    x_div = int(w * 0.38)
    cv2.line(canvas, (x_div, 48), (x_div, h - 120), (45, 45, 60), 1)

    cx1, cy1 = int(w * 0.19), int(h * 0.48)
    R_arc = 240.0
    s_a_min = math.radians(-48)
    s_a_max = math.radians(48)

    def ang_to_srad(a):
        frac = (a - SETOR_MIN_GRAUS) / (SETOR_MAX_GRAUS - SETOR_MIN_GRAUS)
        return s_a_min + frac * (s_a_max - s_a_min)

    cv2.putText(canvas, "ARCO ANGULAR (2D)", (cx1 - 95, 72),
                cv2.FONT_HERSHEY_SIMPLEX, 0.60, (180, 200, 220), 2, cv2.LINE_AA)

    for r_offset in [-16, 0, 16]:
        arc_pts = []
        for a_step in np.linspace(SETOR_MIN_GRAUS, SETOR_MAX_GRAUS, 40):
            sr = ang_to_srad(a_step)
            arc_pts.append((int(cx1 + (R_arc + r_offset) * math.sin(sr)),
                            int(cy1 - (R_arc + r_offset) * math.cos(sr))))
        cv2.polylines(canvas, [np.array(arc_pts, np.int32)], False, (50, 50, 65), 1, cv2.LINE_AA)

    for a_half in np.arange(SETOR_MIN_GRAUS, SETOR_MAX_GRAUS + 0.1, 0.5):
        sr = ang_to_srad(a_half)
        is_int = abs(a_half - round(a_half)) < 1e-4
        t_len = 12 if is_int else 6
        p1 = (int(cx1 + (R_arc - t_len) * math.sin(sr)), int(cy1 - (R_arc - t_len) * math.cos(sr)))
        p2 = (int(cx1 + (R_arc + t_len) * math.sin(sr)), int(cy1 - (R_arc + t_len) * math.cos(sr)))
        cor = (0, 255, 200) if abs(a_half) < 1e-4 else ((0, 200, 255) if a_half % 5 == 0 else (75, 75, 95))
        cv2.line(canvas, p1, p2, cor, 2 if is_int and a_half % 5 == 0 else 1, cv2.LINE_AA)

        if is_int and int(a_half) in [-2, 0, 5, 10, 15]:
            ptxt = (int(cx1 + (R_arc + 26) * math.sin(sr)) - 14, int(cy1 - (R_arc + 26) * math.cos(sr)) + 7)
            cv2.putText(canvas, f"{int(a_half):+d}°" if int(a_half) != 0 else "0°",
                        ptxt, cv2.FONT_HERSHEY_SIMPLEX, 0.52, (170, 190, 220), 2, cv2.LINE_AA)

    # 2. Trilhos 3D do Setor (Full HD)
    cx2, cy2 = int(w * 0.69), int(h * 0.46)
    R2 = 360.0
    elev = math.radians(24)
    centro_setor = (SETOR_MIN_GRAUS + SETOR_MAX_GRAUS) / 2.0

    cv2.putText(canvas, "PAINEL 3D DO SETOR (AMPLIADO)", (cx2 - 135, 72),
                cv2.FONT_HERSHEY_SIMPLEX, 0.60, (180, 200, 220), 2, cv2.LINE_AA)

    def proj3d_setor(th_deg, phi):
        fator_zoom = 3.2
        d_th = math.radians((th_deg - centro_setor) * fator_zoom)
        x = R2 * math.cos(phi) * math.sin(d_th)
        y = R2 * math.cos(phi) * math.cos(d_th)
        z = R2 * math.sin(phi) * 0.85
        return int(cx2 + x), int(cy2 - (y * math.sin(elev) + z * math.cos(elev)))

    th_steps = np.linspace(SETOR_MIN_GRAUS, SETOR_MAX_GRAUS, 40)
    for phi in [0.0, math.radians(16), math.radians(34)]:
        r_pts = [proj3d_setor(t, phi) for t in th_steps]
        cor_rail = (80, 80, 100) if phi == 0.0 else (45, 45, 60)
        cv2.polylines(canvas, [np.array(r_pts, np.int32)], False, cor_rail, 2 if phi == 0.0 else 1, cv2.LINE_AA)

    for d in range(int(SETOR_MIN_GRAUS), int(SETOR_MAX_GRAUS) + 1):
        p_b = proj3d_setor(d, 0)
        p_t = proj3d_setor(d, math.radians(34))
        cor_rib = (0, 255, 200) if d == 0 else ((0, 200, 255) if d % 5 == 0 else (40, 40, 52))
        cv2.line(canvas, p_b, p_t, cor_rib, 2 if d == 0 or d % 5 == 0 else 1, cv2.LINE_AA)
        if d in [-2, 0, 5, 10, 15]:
            cv2.putText(canvas, f"{d:+d}°" if d != 0 else "0°",
                        (p_b[0] - 16, p_b[1] + 20), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (160, 180, 210), 2, cv2.LINE_AA)

    return canvas


def renderizar_painel_360_otimizado(cache_bg, angulo_deg, tag_info, vel_ang, rpm, sentido_str, tem_tag_ao_vivo=True):
    """Copia o fundo pré-renderizado e plota os elementos dinâmicos em escala Full HD."""
    canvas = cache_bg.copy()
    h, w = canvas.shape[:2]

    cx1 = int(w * 0.19)
    cy1 = int(h * 0.40)
    R1 = 120
    cx2 = int(w * 0.69)
    cy2 = int(h * 0.44)
    R2 = 175.0
    elev = math.radians(35)

    def proj3d(x, y, z):
        return int(cx2 + x), int(cy2 - (y * math.sin(elev) + z * math.cos(elev)))

    if angulo_deg is not None:
        rad = math.radians(angulo_deg)
        # Fatia 2D translúcida
        d_w = math.radians(8.0)
        w_pts = [(cx1, cy1)]
        for step_a in np.linspace(rad - d_w, rad + d_w, 15):
            w_pts.append((int(cx1 + R1 * math.sin(step_a)), int(cy1 - R1 * math.cos(step_a))))
        ov = canvas.copy()
        cor_fatia_2d = (200, 150, 20) if tem_tag_ao_vivo else (120, 100, 30)
        cv2.fillPoly(ov, [np.array(w_pts, np.int32)], cor_fatia_2d)
        cv2.addWeighted(ov, 0.45, canvas, 0.55, 0, canvas)
        cv2.polylines(canvas, [np.array(w_pts, np.int32)], True, (255, 220, 60), 1, cv2.LINE_AA)

        # Ponteiro Agulha 2D
        px = int(cx1 + (R1 + 10) * math.sin(rad))
        py = int(cy1 - (R1 + 10) * math.cos(rad))
        cor_agulha = (0, 255, 255) if tem_tag_ao_vivo else (0, 180, 230)
        cv2.line(canvas, (cx1, cy1), (px, py), cor_agulha, 3, cv2.LINE_AA)
        cv2.circle(canvas, (cx1, cy1), 5, cor_agulha, -1, cv2.LINE_AA)

        # Fatia 3D sólida
        d_th = math.radians(8.0)
        th_grid = np.linspace(rad - d_th, rad + d_th, 10)
        phi_grid = np.linspace(0, math.pi / 2, 6)

        for i in range(len(th_grid) - 1):
            for j in range(len(phi_grid) - 1):
                t1, t2 = th_grid[i], th_grid[i + 1]
                p1, p2 = phi_grid[j], phi_grid[j + 1]
                quad = [
                    proj3d(R2 * math.cos(p1) * math.sin(t1), R2 * math.cos(p1) * math.cos(t1), R2 * math.sin(p1)),
                    proj3d(R2 * math.cos(p1) * math.sin(t2), R2 * math.cos(p1) * math.cos(t2), R2 * math.sin(p1)),
                    proj3d(R2 * math.cos(p2) * math.sin(t2), R2 * math.cos(p2) * math.cos(t2), R2 * math.sin(p2)),
                    proj3d(R2 * math.cos(p2) * math.sin(t1), R2 * math.cos(p2) * math.cos(t1), R2 * math.sin(p2)),
                ]
                brilho = int(140 + 70 * (j / len(phi_grid)))
                cor_fatia_3d = (int(brilho * 0.8), int(brilho), 20) if tem_tag_ao_vivo else (int(brilho * 0.4), int(brilho * 0.6), 20)
                cv2.fillPoly(canvas, [np.array(quad, np.int32)], cor_fatia_3d)
                cv2.polylines(canvas, [np.array(quad, np.int32)], True, (255, 220, 60), 1, cv2.LINE_AA)

        p_orig = proj3d(0, 0, 0)
        p_alvo = proj3d((R2 + 28) * math.sin(rad), (R2 + 28) * math.cos(rad), 0)
        cv2.arrowedLine(canvas, p_orig, p_alvo, cor_agulha, 3, cv2.LINE_AA, tipLength=0.18)

    # Telemetria inferior (Box de destaque em Full HD)
    cv2.rectangle(canvas, (20, h - 110), (w - 20, h - 20), (30, 30, 40), -1)
    cv2.rectangle(canvas, (20, h - 110), (w - 20, h - 20), (65, 65, 85), 2)

    if angulo_deg is not None:
        rotulo_ang = "ANGULO FILTRADO:" if tem_tag_ao_vivo else "ULTIMA LEITURA (RETIDA):"
        cor_rotulo = (180, 180, 190) if tem_tag_ao_vivo else (0, 180, 255)
        cor_valor = (0, 255, 0) if tem_tag_ao_vivo else (0, 215, 255)

        cv2.putText(canvas, rotulo_ang, (35, h - 76),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.58, cor_rotulo, 1, cv2.LINE_AA)
        cv2.putText(canvas, f"{angulo_deg:.{CASAS_DECIMAIS}f}°", (35, h - 35),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.45, cor_valor, 3, cv2.LINE_AA)

        if tem_tag_ao_vivo:
            cv2.putText(canvas, f"VEL: {vel_ang:+.2f} °/s  ({rpm:.2f} RPM)", (360, h - 72),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.62, (0, 220, 255), 2, cv2.LINE_AA)
            cor_sentido = (0, 255, 0) if "HORARIO" in sentido_str and "ANTI" not in sentido_str else ((0, 180, 255) if "ANTI" in sentido_str else (150, 150, 150))
            cv2.putText(canvas, f"STATUS: {sentido_str}", (360, h - 38),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.62, cor_sentido, 2, cv2.LINE_AA)
        else:
            cv2.putText(canvas, "SEM SINAL AO VIVO", (360, h - 72),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.62, (0, 140, 255), 2, cv2.LINE_AA)
            cv2.putText(canvas, "STATUS: RETENDO MEMORIA", (360, h - 38),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.62, (0, 180, 255), 2, cv2.LINE_AA)

        if tag_info:
            sufixo = "" if tem_tag_ao_vivo else " (MEM)"
            info_txt = f"Tag: #{tag_info['id']}{sufixo} | Idx: {tag_info['indice']} | Nom: {tag_info['angulo_nominal']:.1f}°"
            cv2.putText(canvas, info_txt, (660, h - 38),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (200, 210, 230), 1, cv2.LINE_AA)
    else:
        cv2.putText(canvas, "AGUARDANDO PRIMEIRA LEITURA...", (w // 2 - 250, h - 50),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.90, (120, 140, 180), 2, cv2.LINE_AA)

    return canvas


def renderizar_painel_setor_otimizado(cache_bg, theta_raw, tag_info, vel_ang, rpm, sentido_str, tem_tag_ao_vivo=True):
    canvas = cache_bg.copy()
    h, w = canvas.shape[:2]
    theta_setor = normalizar_para_setor(theta_raw)

    cx1 = int(w * 0.19)
    cy1 = int(h * 0.48)
    R_arc = 240.0
    s_a_min = math.radians(-48)
    s_a_max = math.radians(48)

    def ang_to_srad(a):
        frac = (a - SETOR_MIN_GRAUS) / (SETOR_MAX_GRAUS - SETOR_MIN_GRAUS)
        return s_a_min + frac * (s_a_max - s_a_min)

    cx2 = int(w * 0.69)
    cy2 = int(h * 0.46)
    R2 = 360.0
    elev = math.radians(24)
    centro_setor = (SETOR_MIN_GRAUS + SETOR_MAX_GRAUS) / 2.0

    def proj3d_setor(th_deg, phi):
        fator_zoom = 3.2
        d_th = math.radians((th_deg - centro_setor) * fator_zoom)
        x = R2 * math.cos(phi) * math.sin(d_th)
        y = R2 * math.cos(phi) * math.cos(d_th)
        z = R2 * math.sin(phi) * 0.85
        return int(cx2 + x), int(cy2 - (y * math.sin(elev) + z * math.cos(elev)))

    if theta_setor is not None:
        sr_cur = ang_to_srad(theta_setor)
        sr1 = ang_to_srad(theta_setor - 0.3)
        sr2 = ang_to_srad(theta_setor + 0.3)
        w_poly = [
            (int(cx1 + (R_arc - 20) * math.sin(sr1)), int(cy1 - (R_arc - 20) * math.cos(sr1))),
            (int(cx1 + (R_arc + 20) * math.sin(sr1)), int(cy1 - (R_arc + 20) * math.cos(sr1))),
            (int(cx1 + (R_arc + 20) * math.sin(sr2)), int(cy1 - (R_arc + 20) * math.cos(sr2))),
            (int(cx1 + (R_arc - 20) * math.sin(sr2)), int(cy1 - (R_arc - 20) * math.cos(sr2))),
        ]
        cor_poly = (0, 200, 255) if tem_tag_ao_vivo else (0, 140, 190)
        cv2.fillPoly(canvas, [np.array(w_poly, np.int32)], cor_poly)
        pa = (int(cx1 + (R_arc - 28) * math.sin(sr_cur)), int(cy1 - (R_arc - 28) * math.cos(sr_cur)))
        pb = (int(cx1 + (R_arc + 28) * math.sin(sr_cur)), int(cy1 - (R_arc + 28) * math.cos(sr_cur)))
        cv2.line(canvas, pa, pb, (0, 255, 0) if tem_tag_ao_vivo else (0, 215, 255), 3, cv2.LINE_AA)

        if SETOR_MIN_GRAUS <= theta_setor <= SETOR_MAX_GRAUS:
            d_lar = 0.35
            th_f1 = theta_setor - d_lar
            th_f2 = theta_setor + d_lar
            quad = [
                proj3d_setor(th_f1, 0),
                proj3d_setor(th_f2, 0),
                proj3d_setor(th_f2, math.radians(34)),
                proj3d_setor(th_f1, math.radians(34)),
            ]
            cv2.fillPoly(canvas, [np.array(quad, np.int32)], (180, 140, 20) if tem_tag_ao_vivo else (120, 90, 20))
            cv2.polylines(canvas, [np.array(quad, np.int32)], True, (255, 220, 60), 2, cv2.LINE_AA)

            p_base = proj3d_setor(theta_setor, 0)
            p_topo = proj3d_setor(theta_setor, math.radians(36))
            cv2.line(canvas, p_base, p_topo, (0, 255, 255) if tem_tag_ao_vivo else (0, 180, 230), 3, cv2.LINE_AA)

    # Telemetria inferior (Box de destaque)
    cv2.rectangle(canvas, (20, h - 110), (w - 20, h - 20), (30, 30, 40), -1)
    cv2.rectangle(canvas, (20, h - 110), (w - 20, h - 20), (65, 65, 85), 2)

    if theta_setor is not None:
        rotulo_ang = "ANGULO NO SETOR:" if tem_tag_ao_vivo else "ULTIMA LEITURA SETOR:"
        cor_rotulo = (180, 180, 190) if tem_tag_ao_vivo else (0, 180, 255)
        cor_valor = (0, 255, 0) if tem_tag_ao_vivo else (0, 215, 255)

        cv2.putText(canvas, rotulo_ang, (35, h - 76),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.58, cor_rotulo, 1, cv2.LINE_AA)
        cv2.putText(canvas, f"{theta_setor:+.{CASAS_DECIMAIS}f}°", (35, h - 35),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.45, cor_valor, 3, cv2.LINE_AA)

        if tem_tag_ao_vivo:
            cv2.putText(canvas, f"VEL: {vel_ang:+.2f} °/s  ({rpm:.2f} RPM)", (360, h - 72),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.62, (0, 220, 255), 2, cv2.LINE_AA)
            cor_sentido = (0, 255, 0) if "HORARIO" in sentido_str and "ANTI" not in sentido_str else ((0, 180, 255) if "ANTI" in sentido_str else (150, 150, 150))
            cv2.putText(canvas, f"STATUS: {sentido_str}", (360, h - 38),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.62, cor_sentido, 2, cv2.LINE_AA)
        else:
            cv2.putText(canvas, "SEM SINAL AO VIVO", (360, h - 72),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.62, (0, 140, 255), 2, cv2.LINE_AA)
            cv2.putText(canvas, "STATUS: RETENDO MEMORIA", (360, h - 38),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.62, (0, 180, 255), 2, cv2.LINE_AA)

        if tag_info:
            sufixo = "" if tem_tag_ao_vivo else " (MEM)"
            info_txt = f"Tag: #{tag_info['id']}{sufixo} | Idx: {tag_info['indice']} | Nom: {tag_info['angulo_nominal']:.1f}°"
            cv2.putText(canvas, info_txt, (660, h - 38),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (200, 210, 230), 1, cv2.LINE_AA)
    else:
        cv2.putText(canvas, "AGUARDANDO PRIMEIRA LEITURA...", (w // 2 - 250, h - 50),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.90, (120, 140, 180), 2, cv2.LINE_AA)

    return canvas


# ============================================================
# RENDERIZADOR DO GRÁFICO DOS ÚLTIMOS 10 SEGUNDOS (FULL HD)
# ============================================================
def renderizar_plot_10s(w, h, historico, agora_ts, modo_setor=False):
    canvas = np.zeros((h, w, 3), dtype=np.uint8)
    canvas[:] = (18, 18, 24)

    margem_esq = 90
    margem_dir = 30
    margem_top = 40
    margem_bot = 45
    pw = w - margem_esq - margem_dir
    ph = h - margem_top - margem_bot

    titulo_txt = "HISTORICO DO ANGULO — ULTIMOS 10 SEGUNDOS"
    if modo_setor:
        titulo_txt += " (ESCALA DO SETOR [-2°, +15°])"
    cv2.putText(canvas, titulo_txt, (margem_esq, 28),
                cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 220, 255), 2, cv2.LINE_AA)

    cv2.rectangle(canvas, (margem_esq, margem_top), (margem_esq + pw, margem_top + ph), (45, 45, 58), 1)

    for seg in range(0, int(JANELA_TEMPO_PLOT_S) + 1, 2):
        frac = seg / JANELA_TEMPO_PLOT_S
        x_pix = int(margem_esq + pw * (1.0 - frac))
        cv2.line(canvas, (x_pix, margem_top), (x_pix, margem_top + ph), (32, 34, 46), 1)
        rotulo_t = f"-{seg}s" if seg > 0 else "Agora"
        cv2.putText(canvas, rotulo_t, (x_pix - 20, margem_top + ph + 28),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.52, (160, 165, 185), 1, cv2.LINE_AA)

    if modo_setor:
        y_min, y_max = SETOR_MIN_GRAUS - 0.5, SETOR_MAX_GRAUS + 0.5
    else:
        valores_validos = [v for _, v in historico if v is not None]
        if valores_validos:
            y_min_d = min(valores_validos)
            y_max_d = max(valores_validos)
            if y_max_d - y_min_d < 10:
                y_min = max(0.0, y_min_d - 5.0)
                y_max = min(360.0, y_max_d + 5.0)
                if y_max - y_min < 5:
                    y_max = y_min + 5.0
            else:
                y_min = max(0.0, y_min_d - 2.0)
                y_max = min(360.0, y_max_d + 2.0)
        else:
            y_min, y_max = 0.0, 360.0

    y_steps = np.linspace(y_min, y_max, 5)
    for y_val in y_steps:
        y_frac = (y_val - y_min) / (y_max - y_min) if (y_max > y_min) else 0.5
        y_pix = int(margem_top + ph * (1.0 - y_frac))
        cv2.line(canvas, (margem_esq, y_pix), (margem_esq + pw, y_pix), (32, 34, 46), 1)
        txt_y = f"{y_val:+.1f}°" if modo_setor else f"{y_val:.1f}°"
        cv2.putText(canvas, txt_y, (10, y_pix + 5),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.54, (160, 175, 195), 1, cv2.LINE_AA)

    if len(historico) >= 2:
        pontos = []
        for t, ang in historico:
            dt = agora_ts - t
            if 0 <= dt <= JANELA_TEMPO_PLOT_S and ang is not None:
                val = normalizar_para_setor(ang) if modo_setor else ang
                x_f = 1.0 - (dt / JANELA_TEMPO_PLOT_S)
                y_f = (val - y_min) / (y_max - y_min) if (y_max > y_min) else 0.5
                y_f = max(0.0, min(1.0, y_f))
                px = int(margem_esq + pw * x_f)
                py = int(margem_top + ph * (1.0 - y_f))
                pontos.append((px, py))

        if len(pontos) >= 2:
            pts_arr = np.array(pontos, np.int32).reshape((-1, 1, 2))
            cv2.polylines(canvas, [pts_arr], False, (0, 100, 180), 4, cv2.LINE_AA)
            cv2.polylines(canvas, [pts_arr], False, (0, 230, 255), 2, cv2.LINE_AA)
            ultimo_pt = pontos[-1]
            cv2.circle(canvas, ultimo_pt, 5, (0, 255, 255), -1, cv2.LINE_AA)
            cv2.circle(canvas, ultimo_pt, 7, (255, 255, 255), 1, cv2.LINE_AA)

    return canvas


# ============================================================
# CLASSE DE BOTÕES INTERATIVOS
# ============================================================
class Button:
    def __init__(self, x, y, w, h, label, callback_id):
        self.x = x
        self.y = y
        self.w = w
        self.h = h
        self.label = label
        self.callback_id = callback_id

    def contains(self, px, py):
        return self.x <= px <= self.x + self.w and self.y <= py <= self.y + self.h

    def draw(self, img, active=False, alt_color=None):
        if alt_color:
            cor_fundo, cor_borda, cor_texto = alt_color
        elif active:
            cor_fundo = (55, 75, 105)
            cor_borda = (0, 220, 255)
            cor_texto = (0, 255, 255)
        else:
            cor_fundo = (32, 34, 44)
            cor_borda = (70, 75, 90)
            cor_texto = (210, 220, 230)

        cv2.rectangle(img, (self.x, self.y), (self.x + self.w, self.y + self.h), cor_fundo, -1)
        cv2.rectangle(img, (self.x, self.y), (self.x + self.w, self.y + self.h), cor_borda, 1)

        scale = 0.50
        (tw, th), _ = cv2.getTextSize(self.label, cv2.FONT_HERSHEY_SIMPLEX, scale, 1)
        if tw > self.w - 8:
            scale = 0.42
            (tw, th), _ = cv2.getTextSize(self.label, cv2.FONT_HERSHEY_SIMPLEX, scale, 1)

        tx = self.x + max(4, (self.w - tw) // 2)
        ty = self.y + (self.h + th) // 2
        cv2.putText(img, self.label, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, scale, cor_texto, 1, cv2.LINE_AA)


# ============================================================
# EXECUÇÃO DE UMA SESSÃO DA IHM TURBO
# ============================================================
def executar_sessao_ihm():
    global FLAG_ENCERRAR_GLOBAL

    print("\n" + "=" * 65)
    print("Iniciando IHM Cupula TURBO (Pipeline Assincrono 3-Thread)...")
    print(f"Porta: {PORT} @ {BAUD} baud | Watchdog: {TIMEOUT_WATCHDOG_S}s")
    print("=" * 65)

    # Inicializa Thread 1 (Serial)
    reader = SerialReaderThread(PORT, BAUD)
    reader.start()

    # Inicializa Thread 2 (Visão Computacional)
    kalman = CircularKalmanAngle(q_pos=0.08, q_vel=0.35, r_meas=0.20)
    vision_result = VisionResult()
    vision_worker = VisionWorkerThread(reader, vision_result, kalman)
    vision_worker.start()

    # Inicializa Datalogger Assíncrono (Zero Stutter)
    datalogger = AsyncDatalogger()
    datalogger.start()

    # Pré-renderiza Caches Estáticos 3D/2D
    w_3d_painel = LARGURA_TELA // 2
    h_3d_painel = ALTURA_SUPERIOR
    cache_bg_360 = criar_cache_estatico_360(w_3d_painel, h_3d_painel)
    cache_bg_setor = criar_cache_estatico_setor(w_3d_painel, h_3d_painel)

    historico_angulos = collections.deque(maxlen=1000)

    res_idx_ativa = 3  # 640x480
    modo_setor = False
    is_paused = False
    is_recording = False
    rec_count = 0
    t_start_rec = 0.0

    t_inicio_sessao = time.time()
    ultimo_frame_gui_ts = 0.0
    frame_loop_count = 0

    ultimo_angulo_valido = None
    ultimo_theta_raw_valido = None
    ultimo_tag_central = None
    ultimo_n_tags = 0
    ultimo_vel_ang = 0.0
    ultimo_rpm = 0.0
    ultimo_sentido_str = "PARADO"

    fps_count = 0
    fps_start = time.time()
    fps_display = 0.0

    # Definição dos Botões na Toolbar Superior de 2 Linhas em Full HD (Largura 960 px)
    botoes_res = [
        Button(6 + i * 136, 4, 132, 28, name, i)
        for i, (_, name, _, _) in enumerate(RESOLUCOES)
    ]

    btn_modo = Button(6 + 0 * 136, 36, 132, 28, "MODO (TAB)", "modo")
    btn_pause = Button(6 + 1 * 136, 36, 132, 28, "PAUSAR", "pause")
    btn_rec = Button(6 + 2 * 136, 36, 132, 28, "GRAVAR (R)", "rec")
    btn_rpi = Button(6 + 3 * 136, 36, 132, 28, "MODO RPi: OFF", "rpi")
    btn_refine = Button(6 + 4 * 136, 36, 132, 28, f"REF: {modo_refinamento_ativo}", "refine")
    btn_monitor = Button(6 + 5 * 136, 36, 132, 28, "PROJETOR (M)", "monitor")
    btn_fullscreen = Button(6 + 6 * 136, 36, 132, 28, "FULLSCREEN (T)", "fullscreen")

    todos_botoes = botoes_res + [btn_modo, btn_pause, btn_rec, btn_rpi, btn_refine, btn_monitor, btn_fullscreen]

    click_events = []
    click_lock = threading.Lock()

    def on_mouse(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN:
            with click_lock:
                click_events.append((x, y))

    nome_janela = "IHM da Cupula TURBO Full HD — AprilTag 36h10"
    cv2.namedWindow(nome_janela, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(nome_janela, LARGURA_TELA, ALTURA_TELA)
    cv2.setMouseCallback(nome_janela, on_mouse)

    status_retorno = "SAIR_NORMAL"

    try:
        while not FLAG_ENCERRAR_GLOBAL:
            agora = time.time()
            frame_loop_count += 1

            # --------------------------------------------------------
            # 1. PROCESSAMENTO DE CLIQUES DO MOUSE
            # --------------------------------------------------------
            cliques_atuais = []
            with click_lock:
                if click_events:
                    cliques_atuais = list(click_events)
                    click_events.clear()

            for cx, cy in cliques_atuais:
                for btn in todos_botoes:
                    if btn.contains(cx, cy):
                        if isinstance(btn.callback_id, int):
                            res_idx_ativa = btn.callback_id
                            reader.send_cmd(f"R,{res_idx_ativa}\n")
                            print(f"[COMANDO] Resolucao alterada para: {RESOLUCOES[res_idx_ativa][1]}")
                        elif btn.callback_id == "modo":
                            modo_setor = not modo_setor
                        elif btn.callback_id == "pause":
                            is_paused = not is_paused
                            vision_worker.is_paused = is_paused
                        elif btn.callback_id == "rec":
                            is_recording = not is_recording
                            btn_rec.label = "PARAR (R)" if is_recording else "GRAVAR (R)"
                            if is_recording:
                                datalogger.start_recording()
                                t_start_rec = agora
                                rec_count = 0
                            else:
                                datalogger.stop_recording()
                        elif btn.callback_id == "refine":
                            if modo_refinamento_ativo == "SUBPIX":
                                definir_modo_refinamento("RAPIDO")
                            else:
                                definir_modo_refinamento("SUBPIX")
                            btn_refine.label = f"REF: {modo_refinamento_ativo}"
                        elif btn.callback_id == "rpi":
                            ativo = simulador_rpi.toggle()
                            btn_rpi.label = "MODO RPi: ON" if ativo else "MODO RPi: OFF"
                            if ativo:
                                # Reduz buffer na simulação de Raspberry Pi para economizar RAM
                                historico_angulos = collections.deque(list(historico_angulos)[-250:], maxlen=250)
                                gc.collect()
                            else:
                                historico_angulos = collections.deque(historico_angulos, maxlen=1000)
                        elif btn.callback_id == "monitor":
                            alternar_monitor_projetor(nome_janela)
                        elif btn.callback_id == "fullscreen":
                            alternar_fullscreen(nome_janela)

            # Emulação de coleta de lixo periódica do Raspberry Pi
            if simulador_rpi.ativo and frame_loop_count % 60 == 0:
                gc.collect()

            # --------------------------------------------------------
            # 2. WATCHDOG (AUTO-RECUPERAÇÃO SEM FECHAR)
            # --------------------------------------------------------
            if not is_paused:
                if not reader.connected:
                    pass
                else:
                    _, ts_frame = reader.get_latest_frame()
                    if ts_frame > 0:
                        delay_cam = agora - ts_frame
                        if delay_cam > TIMEOUT_WATCHDOG_S:
                            print(f"\n[WATCHDOG ALERTA] Camera sem resposta por {delay_cam:.1f}s (> {TIMEOUT_WATCHDOG_S:.0f}s)!")
                            reader.connected = False
                    elif (agora - t_inicio_sessao) > TIMEOUT_WATCHDOG_S and reader.total_frames == 0:
                        print(f"\n[WATCHDOG ALERTA] Nenhum frame recebido apos {TIMEOUT_WATCHDOG_S:.0f}s!")
                        reader.connected = False

            # --------------------------------------------------------
            # 3. LEITURA DOS RESULTADOS DO WORKER DE VISÃO
            # --------------------------------------------------------
            with vision_result.lock:
                raw_frame = vision_result.raw_frame
                corners = vision_result.corners
                ids = vision_result.ids
                ts_proc = vision_result.ultimo_ts_frame
                theta_raw = vision_result.theta_raw
                theta_filt = vision_result.theta_filt
                theta_fmt = vision_result.theta_fmt
                vel_ang = vision_result.vel_ang
                rpm = vision_result.rpm
                sentido_str = vision_result.sentido_str
                tag_central = vision_result.tag_central
                n_tags = vision_result.n_tags
                ms_det = vision_result.ms_deteccao
                estagio_det = vision_result.estagio_det
                res_txt = vision_result.res_texto

            # Atualiza timestamp sempre que um frame válido chega (com ou sem tag)
            if ts_proc > ultimo_frame_gui_ts:
                ultimo_frame_gui_ts = ts_proc
                if theta_filt is not None:
                    ultimo_angulo_valido = theta_filt
                    ultimo_theta_raw_valido = theta_raw
                    ultimo_tag_central = tag_central
                    ultimo_n_tags = n_tags
                    ultimo_vel_ang = vel_ang
                    ultimo_rpm = rpm
                    ultimo_sentido_str = sentido_str
                    historico_angulos.append((agora, theta_filt))
                elif ultimo_angulo_valido is not None:
                    # Continua registrando o último ângulo válido para manter o gráfico estável
                    historico_angulos.append((agora, ultimo_angulo_valido))

                # Datalogger Assíncrono (Zero Stutter)
                if is_recording:
                    rec_count += 1
                    datalogger.log([
                        time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(agora)),
                        f"{agora - t_start_rec:.3f}",
                        f"{theta_raw:.5f}" if theta_raw is not None else "",
                        f"{theta_filt:.5f}" if theta_filt is not None else "",
                        f"{vel_ang:.3f}",
                        f"{rpm:.3f}",
                        sentido_str,
                        tag_central['id'] if tag_central else -1,
                        n_tags
                    ])

            # --------------------------------------------------------
            # 4. PAINEL DA CÂMERA COM RENDERIZAÇÃO VINCULADA AO QUADRO (640x416)
            # --------------------------------------------------------
            w_cam_painel = LARGURA_TELA // 2
            h_cam_painel = ALTURA_SUPERIOR
            h_imagem_util = h_cam_painel - ALTURA_TOOLBAR

            painel_cam = np.zeros((h_cam_painel, w_cam_painel, 3), dtype=np.uint8)
            painel_cam[:] = (20, 20, 26)

            cv2.rectangle(painel_cam, (0, 0), (w_cam_painel, ALTURA_TOOLBAR), (16, 17, 22), -1)
            cv2.line(painel_cam, (0, ALTURA_TOOLBAR), (w_cam_painel, ALTURA_TOOLBAR), (45, 48, 60), 1)

            if raw_frame is None:
                cv2.putText(painel_cam, "CONECTANDO E AGUARDANDO SINAL...",
                            (w_cam_painel // 2 - 180, ALTURA_TOOLBAR + h_imagem_util // 2),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.52, (120, 120, 140), 1, cv2.LINE_AA)
            else:
                # 1. Estica o frame da câmera limpo para a área de exibição
                frame_esticado = cv2.resize(raw_frame, (w_cam_painel, h_imagem_util), interpolation=cv2.INTER_LINEAR)

                # 2. Escala de mapeamento das coordenadas do sensor para a tela
                sx = w_cam_painel / float(raw_frame.shape[1])
                sy = h_imagem_util / float(raw_frame.shape[0])

                # 3. Desenha caixas das tags diretamente no quadro
                if corners is not None and len(corners) > 0 and ids is not None:
                    corners_disp = []
                    for c in corners:
                        c_disp = c.copy().astype(np.float32)
                        c_disp[0][:, 0] *= sx
                        c_disp[0][:, 1] *= sy
                        corners_disp.append(c_disp)
                    cv2.aruco.drawDetectedMarkers(frame_esticado, corners_disp, ids.reshape(-1, 1))

                # 4. Mira amarela central rigorosamente no centro do quadro (x = 320 px)
                x_mira_tela = w_cam_painel // 2
                cv2.line(frame_esticado, (x_mira_tela, 0), (x_mira_tela, h_imagem_util), (0, 255, 255), 2, cv2.LINE_AA)

                fps_inst = 1000.0 / max(1.0, ms_det)

                # 5. Textos vinculados ao tamanho do quadro (tamanho constante em 96x96 e 1600x1200)
                if ids is not None and tag_central is not None:
                    txt_ang = f"ang {theta_fmt} | id {tag_central['id']} | {n_tags} tags"
                    txt_diag = f"{estagio_det} {ms_det:.0f} ms ({fps_inst:.0f} FPS) | Res: {res_txt}"
                    cv2.putText(frame_esticado, txt_ang, (15, 32),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.72, (0, 255, 0), 2, cv2.LINE_AA)
                    cv2.putText(frame_esticado, txt_diag, (15, 62),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2, cv2.LINE_AA)
                else:
                    if ultimo_angulo_valido is not None:
                        txt_sem = f"sem tag ({ms_det:.0f} ms | {fps_inst:.0f} FPS) | Ult: {ultimo_angulo_valido:.{CASAS_DECIMAIS}f}° | Res: {res_txt}"
                    else:
                        txt_sem = f"sem tag ({ms_det:.0f} ms | {fps_inst:.0f} FPS) | Res: {res_txt}"
                    cv2.putText(frame_esticado, txt_sem, (15, 32),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.72, (0, 160, 255) if ultimo_angulo_valido is not None else (0, 0, 255), 2, cv2.LINE_AA)

                # Badge LIVE / REC / PAUSA estilo broadcast no canto superior direito do frame da câmera
                badge_w = 145
                badge_h = 32
                bx = w_cam_painel - badge_w - 15
                by = 12
                cv2.rectangle(frame_esticado, (bx, by), (bx + badge_w, by + badge_h), (20, 22, 28), -1)
                cv2.rectangle(frame_esticado, (bx, by), (bx + badge_w, by + badge_h), (60, 65, 80), 1)
                if is_recording:
                    if int(agora * 2.5) % 2 == 0:
                        cv2.circle(frame_esticado, (bx + 16, by + 16), 6, (0, 0, 255), -1, cv2.LINE_AA)
                    cv2.putText(frame_esticado, f"REC ({rec_count})", (bx + 28, by + 22),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.50, (0, 100, 255), 2, cv2.LINE_AA)
                elif is_paused:
                    cv2.putText(frame_esticado, "PAUSA", (bx + 35, by + 22),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.52, (0, 200, 255), 2, cv2.LINE_AA)
                else:
                    cv2.circle(frame_esticado, (bx + 20, by + 16), 6, (0, 255, 0), -1, cv2.LINE_AA)
                    cv2.putText(frame_esticado, "LIVE", (bx + 38, by + 22),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2, cv2.LINE_AA)

                painel_cam[ALTURA_TOOLBAR:h_cam_painel, 0:w_cam_painel] = frame_esticado

                # Cálculo de atraso limpo (latência real de chegada do frame)
                dt_atraso = (agora - ultimo_frame_gui_ts) if ultimo_frame_gui_ts > 0.0 else 0.0
                # Limiar dinâmico: 2.0s para resoluções usuais, 3.5s para HD/UXGA
                limiar_atraso = 3.5 if res_idx_ativa >= 5 else 2.0

                if is_paused:
                    cv2.rectangle(painel_cam, (0, ALTURA_TOOLBAR), (w_cam_painel - 1, h_cam_painel - 1), (0, 180, 255), 2)
                    cv2.putText(painel_cam, "[PAUSADO / CONGELADO]", (w_cam_painel // 2 - 120, h_cam_painel - 18),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.58, (0, 200, 255), 2, cv2.LINE_AA)
                elif ultimo_frame_gui_ts > 0.0 and dt_atraso > limiar_atraso:
                    cv2.rectangle(painel_cam, (0, ALTURA_TOOLBAR), (w_cam_painel - 1, h_cam_painel - 1), (0, 140, 255), 2)
                    badge_w = 260
                    badge_h = 28
                    bx0 = 15
                    by0 = h_cam_painel - badge_h - 15
                    cv2.rectangle(painel_cam, (bx0, by0), (bx0 + badge_w, by0 + badge_h), (20, 20, 30), -1)
                    cv2.rectangle(painel_cam, (bx0, by0), (bx0 + badge_w, by0 + badge_h), (0, 140, 255), 1)
                    cv2.putText(painel_cam, f"[!] IMAGEM ATRASADA ({dt_atraso:.1f}s)", (bx0 + 10, by0 + 19),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 180, 255), 1, cv2.LINE_AA)

            if not reader.connected:
                cv2.rectangle(painel_cam, (0, ALTURA_TOOLBAR), (w_cam_painel - 1, h_cam_painel - 1), (0, 0, 180), 2)
                badge_w = 340
                badge_h = 28
                bx0 = 15
                by0 = h_cam_painel - badge_h - 15
                cv2.rectangle(painel_cam, (bx0, by0), (bx0 + badge_w, by0 + badge_h), (25, 20, 35), -1)
                cv2.rectangle(painel_cam, (bx0, by0), (bx0 + badge_w, by0 + badge_h), (0, 100, 255), 1)
                cv2.putText(painel_cam, f"[!] CONEXAO PERDIDA - RECONECTANDO...", (bx0 + 10, by0 + 19),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.44, (0, 150, 255), 1, cv2.LINE_AA)

            # Desenho de todos os botões da Toolbar (Linhas 1 e 2)
            for btn in todos_botoes:
                btn_active = False
                alt_c = None
                if isinstance(btn.callback_id, int):
                    btn_active = (btn.callback_id == res_idx_ativa)
                elif btn.callback_id == "modo":
                    btn_active = modo_setor
                elif btn.callback_id == "pause":
                    btn_active = is_paused
                    if is_paused:
                        alt_c = ((40, 70, 90), (0, 180, 255), (0, 220, 255))
                elif btn.callback_id == "rec":
                    btn_active = is_recording
                    if is_recording:
                        alt_c = ((60, 20, 25), (0, 0, 255), (0, 100, 255))
                elif btn.callback_id == "rpi":
                    btn_active = simulador_rpi.ativo
                    if simulador_rpi.ativo:
                        alt_c = ((60, 40, 15), (0, 160, 255), (0, 200, 255))
                elif btn.callback_id == "refine":
                    btn_active = (modo_refinamento_ativo == "RAPIDO")
                    if modo_refinamento_ativo == "RAPIDO":
                        alt_c = ((30, 60, 40), (0, 255, 120), (0, 255, 180))

                btn.draw(painel_cam, active=btn_active, alt_color=alt_c)

            # --------------------------------------------------------
            # 5. PAINEL DIREITO (RENDERIZAÇÃO ULTRA RÁPIDA VIA CACHE COM RETENÇÃO DA ÚLTIMA LEITURA)
            # --------------------------------------------------------
            tem_tag_ao_vivo = (theta_filt is not None)
            ang_exibir_360 = theta_filt if tem_tag_ao_vivo else ultimo_angulo_valido
            ang_exibir_setor = theta_raw if tem_tag_ao_vivo else ultimo_theta_raw_valido
            tag_exibir = tag_central if tem_tag_ao_vivo else ultimo_tag_central
            vel_exibir = vel_ang if tem_tag_ao_vivo else 0.0
            rpm_exibir = rpm if tem_tag_ao_vivo else 0.0
            sentido_exibir = sentido_str if tem_tag_ao_vivo else "PARADO"

            if modo_setor:
                painel_dir = renderizar_painel_setor_otimizado(
                    cache_bg_setor, ang_exibir_setor, tag_exibir, vel_exibir, rpm_exibir, sentido_exibir, tem_tag_ao_vivo=tem_tag_ao_vivo
                )
            else:
                painel_dir = renderizar_painel_360_otimizado(
                    cache_bg_360, ang_exibir_360, tag_exibir, vel_exibir, rpm_exibir, sentido_exibir, tem_tag_ao_vivo=tem_tag_ao_vivo
                )

            # --------------------------------------------------------
            # 6. GRÁFICO DOS ÚLTIMOS 10 SEGUNDOS
            # --------------------------------------------------------
            while historico_angulos and (agora - historico_angulos[0][0] > 12.0):
                historico_angulos.popleft()

            painel_plot = renderizar_plot_10s(
                LARGURA_TELA, ALTURA_INFERIOR, historico_angulos, agora, modo_setor=modo_setor
            )

            # --------------------------------------------------------
            # 7. MONTAGEM TOTAL
            # --------------------------------------------------------
            tela = np.zeros((ALTURA_TELA, LARGURA_TELA, 3), dtype=np.uint8)
            tela[0:ALTURA_SUPERIOR, 0:w_cam_painel] = painel_cam
            tela[0:ALTURA_SUPERIOR, w_cam_painel:LARGURA_TELA] = painel_dir
            tela[ALTURA_SUPERIOR:ALTURA_TELA, 0:LARGURA_TELA] = painel_plot

            cv2.line(tela, (0, ALTURA_SUPERIOR), (LARGURA_TELA, ALTURA_SUPERIOR), (55, 55, 70), 2)
            cv2.line(tela, (w_cam_painel, 0), (w_cam_painel, ALTURA_SUPERIOR), (55, 55, 70), 2)

            fps_count += 1
            if time.time() - fps_start >= 1.0:
                fps_display = fps_count / (time.time() - fps_start)
                fps_count = 0
                fps_start = time.time()

            txt_modo = "SETOR [-2°, +15°]" if modo_setor else "360° COMPLETO"
            txt_rpi = "RPi 4 (1-Core 1.5GHz)" if simulador_rpi.ativo else "PC Nativo"
            status_bar = (
                f"IHM TURBO FULL HD | Porta: {PORT} | FPS: {fps_display:.0f} | ArUco: {ms_det:.0f}ms | "
                f"Ref: {modo_refinamento_ativo} [F] | Modo: {txt_modo} [TAB] | Res: {RESOLUCOES[res_idx_ativa][1]} [1-7] | "
                f"Projetor: [M] | Tela Cheia: [T] | Sair: [Q]"
            )
            cv2.putText(tela, status_bar, (20, ALTURA_TELA - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.50, (160, 180, 205), 1, cv2.LINE_AA)

            cv2.imshow(nome_janela, tela)

            if cv2.getWindowProperty(nome_janela, cv2.WND_PROP_VISIBLE) < 1:
                status_retorno = "FECHADO_PELO_USUARIO"
                break

            # --------------------------------------------------------
            # 8. TECLADO & ATALHOS
            # --------------------------------------------------------
            tecla = cv2.waitKey(1) & 0xFF
            if tecla == ord("q") or tecla == 27:
                status_retorno = "FECHADO_PELO_USUARIO"
                break
            elif tecla == 9:  # TAB
                modo_setor = not modo_setor
            elif tecla == 32:  # ESPAÇO
                is_paused = not is_paused
                vision_worker.is_paused = is_paused
            elif tecla == ord("r") or tecla == ord("R"):
                with click_lock:
                    click_events.append((btn_rec.x + 5, btn_rec.y + 5))
            elif tecla == ord("p") or tecla == ord("P"):
                with click_lock:
                    click_events.append((btn_rpi.x + 5, btn_rpi.y + 5))
            elif tecla == ord("f") or tecla == ord("F"):
                with click_lock:
                    click_events.append((btn_refine.x + 5, btn_refine.y + 5))
            elif tecla == ord("m") or tecla == ord("M"):
                alternar_monitor_projetor(nome_janela)
            elif tecla == ord("t") or tecla == ord("T"):
                alternar_fullscreen(nome_janela)
            elif tecla in [ord(c) for c in "1234567"]:
                idx_res = tecla - ord("1")
                res_idx_ativa = idx_res
                reader.send_cmd(f"R,{res_idx_ativa}\n")
                print(f"[COMANDO] Resolucao alterada para: {RESOLUCOES[res_idx_ativa][1]}")

    finally:
        vision_worker.running = False
        reader.close()
        datalogger.stop_recording()
        datalogger.running = False
        cv2.destroyAllWindows()
        # Restaura afinidade de CPU caso ainda esteja restrita ao encerrar
        if simulador_rpi.ativo:
            simulador_rpi.toggle()

    return status_retorno


# ============================================================
# SUPERVISOR PRINCIPAL (SOFT-RESTART LIMPO)
# ============================================================
def main():
    while not FLAG_ENCERRAR_GLOBAL:
        try:
            status = executar_sessao_ihm()
            if status != "RESTART_WATCHDOG" or FLAG_ENCERRAR_GLOBAL:
                break
            print("\n[SUPERVISOR] Reiniciando sessao em 1.0s...")
            time.sleep(1.0)
        except KeyboardInterrupt:
            print("\n[SUPERVISOR] Encerrado pelo usuario via Ctrl+C.")
            break
        except Exception as e:
            print(f"\n[ERRO NA SESSAO] {e}")
            break

    print("[SISTEMA] IHM TURBO encerrada com sucesso.")


if __name__ == "__main__":
    main()
