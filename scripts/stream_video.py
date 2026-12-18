#export GZ_SIM_SYSTEM_PLUGIN_PATH="$HOME/gz_ws/src/ardupilot_gazebo/build:$GZ_SIM_SYSTEM_PLUGIN_PATH"

import threading
import time
import cv2
import numpy as np
import subprocess
import os
import gi
gi.require_version('Gst', '1.0')
gi.require_version('GstApp', '1.0')
from gi.repository import Gst, GstApp
Gst.init(None)

class StreamVideo:
    def __init__(self):
        self.PIPELINE_GST = (
            "udpsrc port=5600 caps=application/x-rtp,media=video,clock-rate=90000,encoding-name=H264 "
            "! rtph264depay ! avdec_h264 ! videoconvert ! video/x-raw,format=BGR "
            "! appsink name=sink emit-signals=false sync=false max-buffers=1 drop=true"
        )
        os.environ["OPENCV_FFMPEG_CAPTURE_OPTIONS"] = (
            "protocol_whitelist;file,udp,rtp|"
            "fflags;nobuffer|"
            "flags;low_delay|"
            "analyzeduration;0|"
            "threads;1|"
            "max_delay;0|"
            "reorder_queue_size;0"
        )
        self.sdp_path = "/tmp/stream.sdp" # necessario per usare FFMPEG
        sdp = (
            "v=0\n"
            "o=- 0 0 IN IP4 127.0.0.1\n"
            "s=No Name\n"
            "c=IN IP4 127.0.0.1\n"
            "t=0 0\n"
            "a=tool:libavformat\n"
            "m=video 5600 RTP/AVP 96\n"
            "a=rtpmap:96 H264/90000\n"
        )
        with open(self.sdp_path, "w") as f: # creo il file se non già presente
            f.write(sdp)
        self.aruco_dict = cv2.aruco.getPredefinedDictionary( # dizionario dei marker
            cv2.aruco.DICT_4X4_50
        )

        self.detector_params = cv2.aruco.DetectorParameters()

        self.detector = cv2.aruco.ArucoDetector(
            self.aruco_dict,
            self.detector_params
        )

        self.dist_coeffs = np.zeros((5, 1)) # coefficienti distorsione della telecamera
        self.HFOV = 2.0 # fov telecamera (letto da sdf)
        self.TOPIC = ("/world/iris_runway/model/iris_with_gimbal/model/gimbal/link/"         "pitch_link/sensor/camera/image/enable_streaming")
        #self.TOPIC = ("/world/iris_runway/model/dji_f450/model/gimbal/link/"
        #            "pitch_link/sensor/camera/image/enable_streaming")

        self.flag_stream_attivo = False # flag che evita che il drone parta fino a quando lo stream non è online

        def quadrato(lato):
            h = lato / 2
            return np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float32)

        self.marker_points_1 = quadrato(1.0)    # ID 0, 1 x 1 metri
        self.marker_points_2 = quadrato(0.4)    # ID 1-4, 40 x 40 cm
        self.marker_points_3 = quadrato(0.1)    # ID 5-8, 10 x 10


        self._frame_lock = threading.Lock() # lock per proteggere l'accesso all'ultimo frame
        self._ultimo_frame = None
        self._frame_id = 0

        self._lock = threading.Lock()
        self._marker = {}                        # {id: dict(tvec, angolo, t)}

    def punti_per_id(self, mid):
        if mid == 0:
            return self.marker_points_1
        if mid in (1, 2, 3, 4):
            return self.marker_points_2
        if mid in (5, 6, 7, 8):
            return self.marker_points_3
        return None

    # Funzione per la copia dei marker dell'ultimo frame, sicura da qualsiasi thread
    def snapshot(self):
        with self._lock:
            return dict(self._marker)


    def abilita_streaming(self):
        print("Pubblicazione topic...")
        r = subprocess.run(["gz", "topic", "-t", self.TOPIC, "-m", "gz.msgs.Boolean", "-p", "data: 1"], # comando che altrimenti lancerei da terminale
                        capture_output=True, text=True, timeout=10)
        if r.returncode != 0 or r.stderr:
            print("gz topic:", r.returncode, r.stderr.strip())

    # Funzione che continua a provare a pubblicare il topic finché lo stream non parte
    def richiedi_stream(self, stop_event, frame_arrivato): 
        while not stop_event.is_set() and not frame_arrivato.is_set():
            try:
                self.abilita_streaming()
            except subprocess.TimeoutExpired:
                pass
            frame_arrivato.wait(3)          # riprova ogni 3s finché non arriva un frame


    def cattura_loop_gst(self, stop_event):
        pipeline = Gst.parse_launch(self.PIPELINE_GST)
        appsink = pipeline.get_by_name("sink")
        pipeline.set_state(Gst.State.PLAYING)
        try:
            while not stop_event.is_set():
                sample = appsink.try_pull_sample(Gst.SECOND)
                if sample is None:
                    continue
                buf = sample.get_buffer()
                caps = sample.get_caps().get_structure(0)
                w, h = caps.get_value("width"), caps.get_value("height")
                ok, mapinfo = buf.map(Gst.MapFlags.READ)
                if not ok:
                    continue
                frame = np.frombuffer(mapinfo.data, dtype=np.uint8).reshape((h, w, 3)).copy()
                buf.unmap(mapinfo)
                with self._frame_lock:
                    self._ultimo_frame = frame
                    self._frame_id += 1
        finally:
            pipeline.set_state(Gst.State.NULL)

    def avvio_streaming(self, stop_event, timeout=90):
        print("Avvio streaming...")
        try:
            self.abilita_streaming()
        except subprocess.TimeoutExpired:
            pass
        time.sleep(1)

        # accendo lo stream, riprovando finché non arriva un frame
        frame_arrivato = threading.Event()
        threading.Thread(target=self.richiedi_stream, args=(stop_event, frame_arrivato),
                        daemon=True).start()

        # avvio il thread di sola cattura, che tiene sempre il frame più recente
        threading.Thread(target=self.cattura_loop_gst, args=(stop_event,), daemon=True).start()
        # attendo il primo frame disponibile
        t0 = time.time()
        frame = None
        while not stop_event.is_set():
            with self._frame_lock:
                frame = self._ultimo_frame
            if frame is not None:
                frame_arrivato.set()
                break
            if time.time() - t0 > timeout:
                print("Errore: nessun frame ricevuto")
                stop_event.set()
                return
            time.sleep(0.01)
        if stop_event.is_set():
            return

        self.flag_stream_attivo = True
        H, W = frame.shape[:2]
        fx = (W / 2) / np.tan(self.HFOV / 2)
        camera_matrix = np.array([[fx, 0, W / 2], [0, fx, H / 2], [0, 0, 1]], dtype=np.float64)

        last_id = -1
        while not stop_event.is_set():
            with self._frame_lock:
                frame = self._ultimo_frame
                fid = self._frame_id
            if frame is None or fid == last_id:
                time.sleep(0.005)
                continue
            last_id = fid

            corners, ids, _ = self.detector.detectMarkers(frame)

            attuali = {}
            if ids is not None:
                for corner, marker_id in zip(corners, ids):
                    mid = int(np.ravel(marker_id)[0])
                    cv2.polylines(frame, [corner.astype(np.int32)], True, (0, 255, 255), 3, cv2.LINE_AA)
                    pts = self.punti_per_id(mid)
                    if pts is None:
                        continue
                    ok, rvec, tvec = cv2.solvePnP(pts, corner[0], camera_matrix, self.dist_coeffs,
                                                  flags=cv2.SOLVEPNP_IPPE_SQUARE)
                    if not ok:
                        continue
                    dx, dy = corner[0][1] - corner[0][0]
                    attuali[mid] = dict(tvec=tvec.flatten(), angolo=np.arctan2(dy, dx), t=time.time())
            with self._lock:
                self._marker = attuali

            cv2.imshow("Drone Camera", frame)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                stop_event.set()
                break
        cv2.destroyAllWindows()