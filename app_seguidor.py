"""
app_seguidor.py  —  Robocar Robotech V2
Seguidor de Linha via ESP-CAM + Flask

Servidor web que recebe o stream de vídeo da ESP-CAM,
processa a imagem para seguir uma linha preta em chão claro,
e envia comandos de motor para o ESP32 (Robotech) via HTTP.

Descoberta automática dos dispositivos via UDP:
  - ESP-CAM envia "CAM_PRONTO"   → Python guarda o IP da câmera
  - Motor   envia "MOTOR_PRONTO" → Python guarda o IP do motor

Uso:
    python app_seguidor.py

Acesse: http://localhost:5000
"""

import cv2
from flask import Flask, render_template, Response, request, jsonify
import numpy as np
import requests
import time
import socket
import threading
import math
import sys
import io

# Fix unicode print on Windows console
sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding='utf-8')
sys.stderr = io.TextIOWrapper(sys.stderr.buffer, encoding='utf-8')

app = Flask(__name__)


# ─────────────────────────────────────────────────────────────────────────────
#  Descoberta UDP — escuta CAM_PRONTO e MOTOR_PRONTO em thread daemon
# ─────────────────────────────────────────────────────────────────────────────

class UDPDiscovery:
    """
    Thread daemon que escuta na porta UDP 5005.
    Quando recebe "CAM_PRONTO"   → guarda o IP remetente como cam_ip.
    Quando recebe "MOTOR_PRONTO" → guarda o IP remetente como motor_ip.
    Roda continuamente — se um ESP32 reiniciar, o IP é atualizado.
    """

    def __init__(self, port=5005):
        self.port = port
        self.cam_ip = None
        self.motor_ip = None
        self._lock = threading.Lock()
        self._thread = threading.Thread(target=self._listen, daemon=True)

    def start(self):
        self._thread.start()
        print(f"📡 UDP Discovery escutando na porta {self.port}...")

    def _listen(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(("0.0.0.0", self.port))

        while True:
            try:
                data, addr = sock.recvfrom(1024)
                msg = data.decode("utf-8", errors="ignore").strip()
                ip = addr[0]

                with self._lock:
                    if msg == "CAM_PRONTO":
                        self.cam_ip = ip
                        print(f"📷 ESP-CAM detectada em: {ip}")
                    elif msg == "MOTOR_PRONTO":
                        self.motor_ip = ip
                        print(f"🔧 Motor ESP32 detectado em: {ip}")
                    else:
                        print(f"❓ UDP desconhecido de {ip}: '{msg}'")
            except Exception as e:
                print(f"⚠️ Erro no UDP listener: {e}")
                time.sleep(1)

    @property
    def cam_connected(self):
        return self.cam_ip is not None

    @property
    def motor_connected(self):
        return self.motor_ip is not None


# ─────────────────────────────────────────────────────────────────────────────
#  Controlador do Robô — envia comandos HTTP para o ESP32 (motores)
# ─────────────────────────────────────────────────────────────────────────────

class RobotController:
    """
    Envia comandos de velocidade para os dois motores do robô via HTTP.
    Usa uma thread em background para não travar o loop de vídeo.
    """

    def __init__(self, ip):
        self.base_url = f"http://{ip}"
        self.last_cmd_e = None
        self.last_cmd_d = None
        
        # Fila de comandos para evitar bloquear o processamento de imagem
        self._target_cmd = None
        self._lock = threading.Lock()
        self._sender_thread = threading.Thread(target=self._sender_loop, daemon=True)
        self._sender_thread.start()

    def _sender_loop(self):
        """Thread em background para enviar requests HTTP sem travar o vídeo."""
        while True:
            cmd = None
            with self._lock:
                if self._target_cmd is not None:
                    cmd = self._target_cmd
                    self._target_cmd = None
            
            if cmd:
                speed_e, speed_d = cmd
                try:
                    requests.get(f"{self.base_url}/motor?m=A&s={speed_e}", timeout=0.3)
                    time.sleep(0.01)
                    requests.get(f"{self.base_url}/motor?m=B&s={speed_d}", timeout=0.3)
                except Exception as e:
                    pass # Ignore timeouts to keep it fast
            else:
                time.sleep(0.02)  # Pausa leve se não houver comandos novos

    def send_command(self, speed_e: int, speed_d: int):
        """Envia comando para motores E(squerdo) e D(ireito)."""
        speed_e = max(-100, min(100, int(speed_e)))
        speed_d = max(-100, min(100, int(speed_d)))

        # Evita spam: só envia se a velocidade mudou significativamente (Deadband de 3)
        if (self.last_cmd_e is not None and abs(self.last_cmd_e - speed_e) <= 3 and
            self.last_cmd_d is not None and abs(self.last_cmd_d - speed_d) <= 3):
            return True

        self.last_cmd_e = speed_e
        self.last_cmd_d = speed_d

        with self._lock:
            self._target_cmd = (speed_e, speed_d)
        return True

    def stop(self):
        self.last_cmd_e = 0
        self.last_cmd_d = 0
        with self._lock:
            self._target_cmd = (0, 0)

    def move_forward(self, speed=40):
        self.send_command(speed, speed)

    def move_backward(self, speed=40):
        self.send_command(-speed, -speed)

    def turn_left(self, speed=40):
        self.send_command(-speed, speed)

    def turn_right(self, speed=40):
        self.send_command(speed, -speed)


# ─────────────────────────────────────────────────────────────────────────────
#  Seguidor de Linha — processamento de imagem + controle PD
# ─────────────────────────────────────────────────────────────────────────────

# ─────────────────────────────────────────────────────────────────────────────
#  Seguidor de Linha — processamento de imagem + controle PD (HSV e Contornos)
# ─────────────────────────────────────────────────────────────────────────────

class LineFollower:
    def __init__(self):
        # ── Parâmetros ajustáveis via interface ──────────────────
        self.threshold = 80       # Agora controla o Limite de Brilho (Value) do preto
        self.base_speed = 40      # Velocidade base dos motores (0–100)
        self.kp = 0.35            # Ganho Proporcional
        self.kd = 0.50            # Ganho Derivativo
        self.roi_top = 0.20       # Fração do topo a ignorar (0.0–0.8)
        self.roi_bottom = 0.0     # Fração da base a ignorar (0.0–0.8) — corta ruído do chassi/sombra
        self.invert_steering = False # Inverte o cálculo se a câmera estiver espelhada

        # ── Resolução de processamento ───────────────────────────
        self.frame_width = 320
        self.frame_height = 240

        # ── Estado interno ───────────────────────────────────────
        self.is_following = False
        self.erro_anterior = 0
        self.last_erro = 0
        self.last_speed_e = 0
        self.last_speed_d = 0
        self.line_detected = False
        self.cx = 0

        # ── Estado da busca em zigzag (linha perdida) ────────────
        # Sem isso o robô só chutava UMA direção com base no último
        # erro e ficava girando pra ela pra sempre — se o chute
        # estivesse errado, nunca mais achava a linha.
        self.recovery_active = False
        self.recovery_start_time = 0.0
        self.recovery_phase_start = 0.0
        self.recovery_phase_index = 0
        self.recovery_direction = 1          # 1 = direita, -1 = esquerda
        self.recovery_base_duration = 0.25   # s da primeira fase de giro
        self.recovery_speed = 35
        self.recovery_timeout = 4.0          # s totais antes de desistir e parar

        self.ki = 0.01
        self.erro_acumulado = 0

    def process_frame(self, frame, robot=None):
        frame = cv2.resize(frame, (self.frame_width, self.frame_height))
        display = frame.copy()
        h, w = frame.shape[:2]
        centro = w // 2

        # ── 1. Recorte da ROI (banda entre topo e base) ──────────
        roi_start = int(h * self.roi_top)
        roi_end = h - int(h * self.roi_bottom)
        # Garante uma banda mínima de 10px mesmo se os dois sliders se encostarem
        if roi_end - roi_start < 10:
            roi_end = min(h, roi_start + 10)
        roi = frame[roi_start:roi_end, 0:w]

        cv2.line(display, (0, roi_start), (w, roi_start), (0, 255, 255), 1)
        cv2.putText(display, f"ROI topo ({int(self.roi_top*100)}%)",
                    (5, roi_start - 5),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 255, 255), 1)

        if self.roi_bottom > 0:
            cv2.line(display, (0, roi_end), (w, roi_end), (0, 255, 255), 1)
            cv2.putText(display, f"ROI base ({int(self.roi_bottom*100)}%)",
                        (5, roi_end + 14),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 255, 255), 1)

        # ── 2. Filtro HSV para Linha Preta ───────────────────────
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        
        # O slider 'threshold' da interface ajusta o brilho máximo permitido
        # Formato: [Matiz, Saturação, Valor(Brilho)]
        lower_black = np.array([0, 0, 0])
        upper_black = np.array([180, 255, self.threshold])
        
        mask_black = cv2.inRange(hsv, lower_black, upper_black)

        # ── 3. Busca por Contornos (Filtro Anti-Chuvisco) ────────
        contornos, _ = cv2.findContours(mask_black, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        if contornos:
            # Encontra o MAIOR contorno branco (a verdadeira linha)
            maior_contorno = max(contornos, key=cv2.contourArea)
            area = cv2.contourArea(maior_contorno)

            # Filtro extra: só processa se a mancha for grande o suficiente (ignora ruídos residuais)
            if area > 150:
                momentos = cv2.moments(maior_contorno)
                
                if momentos["m00"] > 0:
                    self.cx = int(momentos["m10"] / momentos["m00"])
                    cy_roi = int(momentos["m01"] / momentos["m00"])
                    self.line_detected = True

                    # Desenha o contorno realçado da linha (Rosa)
                    contorno_display = maior_contorno + np.array([0, roi_start])
                    cv2.drawContours(display, [contorno_display], -1, (255, 0, 255), 2)

                    # Desenha o alvo (Bolinha)
                    cv2.circle(display, (self.cx, roi_start + cy_roi), 8, (0, 0, 255), -1)
                    cv2.circle(display, (self.cx, roi_start + cy_roi), 8, (255, 255, 255), 2)
                else:
                    self.line_detected = False
            else:
                self.line_detected = False
        else:
            self.line_detected = False

        # Linha central de referência (Verde)
        cv2.line(display, (centro, roi_start), (centro, roi_end), (0, 255, 0), 1)

        # ── 4. Controle PD e Movimentação ────────────────────────
        if self.line_detected:
            if self.invert_steering:
                erro = centro - self.cx
            else:
                erro = self.cx - centro
                
            self.last_erro = erro

            # Se estava em busca (linha sumiu por um tempo), o erro_anterior
            # está velho — usar ele no termo D agora geraria um pico gigante
            # e chutaria o robô pro lado errado bem na hora que reencontrou
            # a linha. Zera a referência antes de calcular o D.
            if self.recovery_active:
                self.erro_anterior = erro
                self.recovery_active = False

            self.erro_acumulado += erro
            # Limite o erro acumulado (anti-windup) para não crescer infinitamente
            self.erro_acumulado = max(-1000, min(1000, self.erro_acumulado)) 

            P = erro * self.kp
            I = self.erro_acumulado * self.ki
            D = (erro - self.erro_anterior) * self.kd
            turn = P + I + D

            self.erro_anterior = erro

            limite_curva = 75
            turn = max(-limite_curva, min(limite_curva, turn))

            # Frenagem automática nas curvas fortes
            if abs(erro) > 15: 
                brake = abs(turn) * 0.75
            else:
                brake = 0.0 
            # ─────────────────────────────

            active_base = max(0, self.base_speed - brake)

            speed_e = active_base + turn
            speed_d = active_base - turn
            
            # Trava para não dar marcha ré nas curvas (diferencial)
            speed_e = max(0, min(100, int(speed_e)))
            speed_d = max(0, min(100, int(speed_d)))
            
            self.last_speed_e = speed_e
            self.last_speed_d = speed_d

            if self.is_following and robot:
                robot.send_command(speed_e, speed_d)

            # ── Overlays de Interface ────────────────────────────
            bar_y = 15
            bar_w = int(abs(erro) * 0.8)
            bar_w = min(bar_w, w // 2 - 5)
            
            if abs(erro) < 20:
                bar_color = (0, 255, 0)
            elif abs(erro) < 60:
                bar_color = (0, 200, 255)
            else:
                bar_color = (0, 0, 255)

            if erro > 0:
                cv2.rectangle(display, (centro, bar_y - 6), (centro + bar_w, bar_y + 6), bar_color, -1)
            else:
                cv2.rectangle(display, (centro - bar_w, bar_y - 6), (centro, bar_y + 6), bar_color, -1)

            cv2.line(display, (centro, bar_y - 8), (centro, bar_y + 8), (255, 255, 255), 2)
            
            status_txt = f"Err:{erro:+4d} | E:{speed_e:3d} D:{speed_d:3d}"
            cv2.putText(display, status_txt, (5, h - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 255, 255), 1)

            if abs(erro) < 20:
                dir_txt = "FRENTE"
                dir_color = (0, 255, 0)
            elif erro > 0:
                dir_txt = ">> DIREITA"
                dir_color = (0, 200, 255)
            else:
                dir_txt = "ESQUERDA <<"
                dir_color = (0, 200, 255)

            cv2.putText(display, dir_txt, (w - 120, h - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.42, dir_color, 1)

        else:
            # ── Estratégia de Recuperação: busca em ZIGZAG ───────
            # Gira pro lado do último erro conhecido por uma fase curta,
            # depois inverte e aumenta a duração da fase (leque de busca).
            # Se estourar o timeout sem achar a linha, para de vez.
            status_recuperando = "RECUPERANDO..."

            if self.is_following and robot:
                now = time.time()

                if not self.recovery_active:
                    self.recovery_active = True
                    self.recovery_start_time = now
                    self.recovery_phase_start = now
                    self.recovery_phase_index = 0
                    self.recovery_direction = 1 if self.last_erro >= 0 else -1

                elapsed_total = now - self.recovery_start_time

                if elapsed_total > self.recovery_timeout:
                    robot.stop()
                    status_recuperando = "LINHA PERDIDA - PARADO"
                else:
                    fase_duracao = self.recovery_base_duration * (1 + self.recovery_phase_index // 2)
                    if now - self.recovery_phase_start > fase_duracao:
                        self.recovery_phase_start = now
                        self.recovery_phase_index += 1
                        self.recovery_direction *= -1

                    if self.recovery_direction > 0:
                        robot.turn_right(self.recovery_speed)
                    else:
                        robot.turn_left(self.recovery_speed)

            overlay = display.copy()
            cv2.rectangle(overlay, (0, h // 2 - 25), (w, h // 2 + 25), (0, 0, 180), -1)
            display = cv2.addWeighted(display, 0.7, overlay, 0.3, 0)
            cv2.putText(display, status_recuperando, (w // 2 - 95, h // 2 + 7),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)

        # ── Miniatura da Máscara HSV no Canto ────────────────────
        mask_bgr = cv2.cvtColor(mask_black, cv2.COLOR_GRAY2BGR)
        thumb_h, thumb_w = 48, 64
        thumb = cv2.resize(mask_bgr, (thumb_w, thumb_h))
        display[4:4 + thumb_h, w - thumb_w - 4:w - 4] = thumb
        cv2.rectangle(display, (w - thumb_w - 5, 3), (w - 3, 5 + thumb_h), (255, 255, 255), 1)
        cv2.putText(display, f"Val:{self.threshold}", (w - thumb_w - 4, 5 + thumb_h + 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.3, (200, 200, 200), 1)

        if self.is_following:
            cv2.circle(display, (12, 12), 6, (0, 255, 0), -1)
            cv2.putText(display, "SEGUINDO", (22, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 0), 1)
        else:
            cv2.circle(display, (12, 12), 6, (128, 128, 128), -1)
            cv2.putText(display, "PARADO", (22, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (128, 128, 128), 1)

        return display

# ─────────────────────────────────────────────────────────────────────────────
#  Estado global e gerador de frames
# ─────────────────────────────────────────────────────────────────────────────

class CameraThread:
    """
    Thread dedicada para consumir os frames da ESP-CAM o mais rápido possível.
    Evita que o cv2.VideoCapture faça buffer de frames antigos quando o 
    processamento (ou a rede) sofre algum delay.
    """
    def __init__(self):
        self.cap = None
        self.latest_frame = None
        self.running = False
        self._thread = None
        self.lock = threading.Lock()

    def start(self, url):
        self.stop()
        self.cap = cv2.VideoCapture(url)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1) # Tenta forçar buffer mínimo
        if self.cap.isOpened():
            self.running = True
            self._thread = threading.Thread(target=self._update, daemon=True)
            self._thread.start()
            return True
        return False

    def _update(self):
        while self.running and self.cap and self.cap.isOpened():
            ret, frame = self.cap.read()
            if ret and frame is not None:
                with self.lock:
                    self.latest_frame = frame
            else:
                time.sleep(0.01)

    def get_frame(self):
        with self.lock:
            if self.latest_frame is not None:
                return self.latest_frame.copy()
            return None

    def stop(self):
        self.running = False
        if self._thread:
            self._thread.join(timeout=1.0)
        if self.cap:
            self.cap.release()
        self.cap = None
        self.latest_frame = None
        
    def is_opened(self):
        return self.running and self.cap is not None and self.cap.isOpened()

discovery = UDPDiscovery()
robot = None
follower = LineFollower()
camera = CameraThread()
is_connected = False    # Se câmera e motor estão conectados
current_speed = 40      # Velocidade padrão para controle manual


def generate_frames():
    """Gerador MJPEG: captura do ESP-CAM, processa com LineFollower, serve."""
    global follower, robot, camera

    while True:
        if not camera.is_opened():
            # Sem câmera — pequena pausa para não queimar CPU
            time.sleep(0.1)
            continue

        frame = camera.get_frame()
        if frame is None:
            time.sleep(0.05)
            continue

        # Processa (sempre desenha overlays; só comanda motor se is_following)
        active_robot = robot if follower.is_following else None
        display = follower.process_frame(frame, active_robot)

        ret, buffer = cv2.imencode('.jpg', display)
        if not ret:
            continue

        yield (b'--frame\r\n'
               b'Content-Type: image/jpeg\r\n\r\n'
               + buffer.tobytes() + b'\r\n')
               
        # Limita framerate para ~30 FPS para não afogar o Flask e a CPU
        time.sleep(0.03)


# ─────────────────────────────────────────────────────────────────────────────
#  Rotas Flask
# ─────────────────────────────────────────────────────────────────────────────

@app.route('/')
def index():
    """Página principal — interface do seguidor de linha."""
    return render_template('seguidor.html')


@app.route('/video_feed')
def video_feed():
    """Stream MJPEG processado."""
    return Response(generate_frames(),
                    mimetype='multipart/x-mixed-replace; boundary=frame')


@app.route('/api/status')
def get_status():
    """Retorna estado completo para atualização da interface."""
    global follower, discovery, robot, camera

    data = {
        # Conexão
        "cam_ip": discovery.cam_ip,
        "motor_ip": discovery.motor_ip,
        "cam_connected": discovery.cam_connected,
        "motor_connected": discovery.motor_connected,
        "is_streaming": camera.is_opened(),

        # Seguimento
        "is_following": follower.is_following,
        "line_detected": follower.line_detected,
        "erro": follower.last_erro,
        "speed_e": follower.last_speed_e,
        "speed_d": follower.last_speed_d,

        # Parâmetros atuais
        "threshold": follower.threshold,
        "base_speed": follower.base_speed,
        "kp": follower.kp,
        "kd": follower.kd,
        "roi_top": follower.roi_top,
        "roi_bottom": follower.roi_bottom,
        "invert_steering": follower.invert_steering,
    }
    return jsonify(data)


@app.route('/api/connect', methods=['POST'])
def connect():
    """Conecta na câmera (VideoCapture) e no motor (RobotController)."""
    global robot, is_connected, camera

    errors = []

    # ── Câmera ────────────────────────────────────────────────
    if discovery.cam_ip:
        stream_url = f"http://{discovery.cam_ip}/stream"
        print(f"🎥 Conectando na ESP-CAM: {stream_url}")

        if camera.start(stream_url):
            print(f"✅ Stream da ESP-CAM aberto com sucesso!")
        else:
            errors.append(f"Falha ao abrir stream: {stream_url}")
    else:
        errors.append("ESP-CAM não detectada (aguardando CAM_PRONTO via UDP)")

    # ── Motor ─────────────────────────────────────────────────
    if discovery.motor_ip:
        robot = RobotController(discovery.motor_ip)
        print(f"✅ Motor conectado em: {discovery.motor_ip}")
    else:
        errors.append("Motor não detectado (aguardando MOTOR_PRONTO via UDP)")

    is_connected = len(errors) == 0

    if errors:
        return jsonify({
            "status": "partial" if (camera.is_opened() or robot) else "error",
            "message": " | ".join(errors),
            "cam_ok": camera.is_opened(),
            "motor_ok": robot is not None,
        }), 200 if (camera.is_opened() or robot) else 400
    else:
        return jsonify({
            "status": "success",
            "message": f"Câmera ({discovery.cam_ip}) e Motor ({discovery.motor_ip}) conectados!",
            "cam_ok": True,
            "motor_ok": True,
        })


@app.route('/api/disconnect', methods=['POST'])
def disconnect():
    """Desconecta câmera e para os motores."""
    global robot, is_connected, camera

    follower.is_following = False

    if robot:
        robot.stop()

    camera.stop()

    is_connected = False
    return jsonify({"status": "success", "message": "Desconectado"})


@app.route('/api/start', methods=['POST'])
def start_following():
    """Inicia o seguimento de linha."""
    global follower, robot, camera

    if not camera.is_opened():
        return jsonify({"status": "error",
                        "message": "Câmera não conectada"}), 400

    if robot is None:
        return jsonify({"status": "error",
                        "message": "Motor não conectado"}), 400

    follower.is_following = True
    follower.erro_anterior = 0
    follower.recovery_active = False
    follower.recovery_phase_index = 0
    return jsonify({"status": "success", "message": "Seguimento iniciado"})


@app.route('/api/stop', methods=['POST'])
def stop_following():
    """Para o seguimento e os motores."""
    global follower, robot

    follower.is_following = False
    follower.erro_anterior = 0
    follower.recovery_active = False

    if robot:
        robot.stop()

    return jsonify({"status": "success", "message": "Parado"})


@app.route('/api/params', methods=['POST'])
def set_params():
    """Atualiza parâmetros de calibração em tempo real."""
    global follower
    data = request.json

    if 'threshold' in data:
        follower.threshold = max(0, min(255, int(data['threshold'])))
    if 'base_speed' in data:
        follower.base_speed = max(0, min(100, int(data['base_speed'])))
    if 'kp' in data:
        follower.kp = max(0.0, min(5.0, float(data['kp'])))
    if 'kd' in data:
        follower.kd = max(0.0, min(5.0, float(data['kd'])))
    if 'roi_top' in data:
        follower.roi_top = max(0.0, min(0.8, float(data['roi_top'])))
    if 'roi_bottom' in data:
        follower.roi_bottom = max(0.0, min(0.8, float(data['roi_bottom'])))
    if 'invert_steering' in data:
        follower.invert_steering = bool(data['invert_steering'])

    return jsonify({
        "status": "success",
        "threshold": follower.threshold,
        "base_speed": follower.base_speed,
        "kp": follower.kp,
        "kd": follower.kd,
        "roi_top": follower.roi_top,
        "roi_bottom": follower.roi_bottom,
        "invert_steering": follower.invert_steering,
    })


@app.route('/api/manual', methods=['POST'])
def manual_control():
    """Controle manual direto dos motores (D-pad)."""
    global robot, current_speed

    if not robot:
        return jsonify({"status": "error",
                        "message": "Motor não conectado"}), 400

    cmd = request.json.get('command', '')

    if cmd == 'forward':
        robot.move_forward(current_speed)
    elif cmd == 'backward':
        robot.move_backward(current_speed)
    elif cmd == 'left':
        robot.turn_left(current_speed)
    elif cmd == 'right':
        robot.turn_right(current_speed)
    elif cmd == 'stop':
        robot.stop()

    return jsonify({"status": "success", "command": cmd})


@app.route('/api/set_speed', methods=['POST'])
def set_speed():
    """Atualiza velocidade do controle manual."""
    global current_speed
    current_speed = max(0, min(100, int(request.json.get('speed', 40))))
    return jsonify({"status": "success", "speed": current_speed})


# ─────────────────────────────────────────────────────────────────────────────
#  Inicialização
# ─────────────────────────────────────────────────────────────────────────────

if __name__ == '__main__':
    discovery.start()
    print("=" * 60)
    print("  SEGUIDOR DE LINHA — IFES / Grupo GAIN")
    print("  Acesse: http://localhost:5000")
    print("=" * 60)
    print()
    print("  Aguardando dispositivos na rede...")
    print("  • ESP-CAM  → envia 'CAM_PRONTO'   via UDP:5005")
    print("  • Motor    → envia 'MOTOR_PRONTO'  via UDP:5005")
    print()
    app.run(host='0.0.0.0', port=5000, debug=False, threaded=True)