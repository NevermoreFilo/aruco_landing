import sys
from pathlib import Path

DEPS_DIR = Path(__file__).resolve().parent / "python_deps"
sys.path.insert(0, str(DEPS_DIR))

import pymap3d as pm
import math
import threading
import numpy as np
from pymavlink import mavutil
import time
import geopy.distance

import utils

class ArucoLanding:
    def __init__(self, master, stream, stazione):
        self.master = master
        self.stream = stream


        # Di quanto si scosta il primo marker rispetto la stazione
        self.OFFSET_STAZIONE_DESTRA = 0
        self.OFFSET_STAZIONE_AVANTI = 1.5
        self.OFFSET_MARKER_2 = {
            1: np.array([0.3, 0.3, 0]),   # marker in alto a destra
            2: np.array([ 0.3, -0.3, 0]),   # in basso a destra
            3: np.array([-0.3, 0.3, 0]),   # in alto a sinistra
            4: np.array([-0.3, -0.3, 0]),   # in basso a sinistra
        }
        self.OFFSET_MARKER_3 = {
            5: np.array([0.55, 0.55, 0]),   # marker in alto a destra
            6: np.array([ 0.55, -0.55, 0]),   # in basso a destra
            7: np.array([-0.55, 0.55, 0]),   # in alto a sinistra
            8: np.array([-0.55, -0.55, 0]),   # in basso a sinistra
        }

        self.HFOV = 1.047 # letto dal .sdf

        # Costanti 

        self.ZONA_STAZIONE = [stazione[0], stazione[1], -15]

        self.COORDINATE_ESATTE_STAZIONE = stazione


        self.ID_ATTESI_1 = {0} # marker da riconoscere nella prima fase
        self.ID_ATTESI_2 = [1, 2, 3, 4] # marker da riconoscere nella seconda fase
        self.ID_ATTESI_3 = [5, 6, 7, 8] # marker da riconoscere nella terza fase

        self.KP_1 = 0.6 #m/s, proportional gain
        self.VMAX_1 = 0.8 # m/s
        self.ANGOLO_CALIBRAZIONE_YAW_1 = 0            # angolo tra due spigoli di un marker quando questo è allineato con la camera 
        self.TOL_YAW_1 = np.radians(10) # tolleranza errore nello yaw
        self.TOL_POS_1 = 0.5 # tolleranza nell'errore di x/y per la fase 1

        self.KP_2 = 0.4 #m/s
        self.VMAX_2 = 0.4 # m/s
        self.ANGOLO_CALIBRAZIONE_YAW_2 = 0  # angolo
        self.TOL_YAW_2 = np.radians(5) # tolleranza errore nello yaw
        self.TOL_POS_2 = 0.1 # tolleranza nell'errore di x/y per la fase 2, 10 cm

        self.KP_3 = 0.3 #m/s
        self.VMAX_3 = 1 # m/s
        self.ANGOLO_CALIBRAZIONE_YAW_3 = 0  # angolo
        self.TOL_YAW_3 = np.radians(3) # tolleranza errore nello yaw
        self.TOL_POS_3 = 0.02 # tolleranza nell'errore di x/y per la fase 3, 2 cm

        self.KP_YAW = 0.5        # velocità di correzzione (1/s)
        self.YAW_RATE_MAX = 0.8        # rad/s 

        self.FRAME_FASE2 = 5
        self.FRAME_FASE3 = 10 # numero di frame in cui il drone deve rispettare l'allineamento (essere dentro le soglie)

        self.KI_1 = 0.1 # integrali per la correzione della posizione
        self.KI_2 = 0.05 
        self.KI_3 = 0.02  

        self.LIMITE_ACCUMOLO = 2.0

        # Variabili globali
        self.coordinate_globali_stazione = [0,0,0]
        self.coordinate_origine = [0,0,0] # Vettore lat long alt per le coordinate globali
        self.lock = threading.Lock()    # lock per marker_individuati
        self.marker_individuati = {}    # {id: dict(tvec=..., err_yaw=..., t=...)}

        self.integrale_destra = 0
        self.integrale_avanti = 0

        self.stato = {} # mantiene lo stato dei messaggi (viene usato poi per svuotare il buffer)


# Funzione per la gestione della fase 1: allineamento grossolano e prima discesa di quota
    def fase_1(self):
        print("Allineamento fase 1")
        _,_,alt = self.get_global_pos() # prelevo la quota attuale
        if alt < 10: # se sono al di sotto di una certa quota, passo direttamente alla fase 2
            return
        t0 = time.time()
        while True:
            if(time.time()-t0) > 60:
                raise Exception
            d = self.stream.snapshot().get(0)
            if d is None or time.time() - d['t'] > 0.5:
                self.allinea_drone(0,0,0)             # marker perso: fermo
                time.sleep(0.1)
                continue

            err_yaw = utils.wrap(d['angolo'] - self.ANGOLO_CALIBRAZIONE_YAW_1)                         
            tvec = d['tvec']
            # offset nel sistema marker: (ox_dx, ox_av) = (destra, avanti)
            offset_destra = self.OFFSET_STAZIONE_DESTRA
            offset_avanti = self.OFFSET_STAZIONE_AVANTI
            err_destra = tvec[0] - offset_destra
            err_avanti = -tvec[1] - offset_avanti

            x_ok = abs (err_avanti) < self.TOL_POS_1
            y_ok = abs(err_destra) < self.TOL_POS_1
            yaw_ok = abs(err_yaw) < self.TOL_YAW_1
            # se tutti i parametri sono nella soglia di tolleranza, sono allineato
            if x_ok and y_ok and yaw_ok:
                print("Primo allineamento completato, discesa...")
                self.movimento_verticale_drone(-4)                    # scendo a 5m per la fase 2
                self.attendi_quota(-4)
                print("Fase 1 completata")
                return
            else:
                vx = np.clip(self.KP_1 * err_avanti, -self.VMAX_1, self.VMAX_1)
                vy = np.clip(self.KP_1 * err_destra, -self.VMAX_1, self.VMAX_1)
                yaw_rate = np.clip(self.KP_YAW * err_yaw, -self.YAW_RATE_MAX, self.YAW_RATE_MAX)
                # se la posizione è giusta ma lo yaw no, allineo e basta
                if not yaw_ok:
                    vx = vy = 0
                else:
                    yaw_rate = 0
                
            self.allinea_drone(vx,vy,yaw_rate)
            self.aggiorna_stato()
            time.sleep(0.1)                       # 10 Hz

    # Funzione per la gestione della fase 2: allineamento più preciso ed ultima discesa di quota prima dell'atterraggio
    def fase_2(self):
        _,_,alt = self.get_global_pos() # prelevo la quota attuale
        if alt < 3: # se sono al di sotto di una certa quota, passo direttamente alla fase 3
            return
        contatore_frame = 0
        self.set_param('LAND_SPEED', 80)   # cm/s
        ids = self.ID_ATTESI_2
        t0=time.time()
        print("Allineamento fase 2")
        while True:
            if(time.time()-t0) > 180:
                raise Exception
            snap = self.stream.snapshot()
            ora = time.time()
            if not all(i in snap and ora - snap[i]['t'] < 0.5 for i in ids): # marker perso: failsafe
                #self.allinea_drone(0,0,0)            
                #time.sleep(0.1)
                disponibili = [i for i in ids if i in snap and ora - snap[i]['t']<0.5] # prendo gli id disponibili
                if len(disponibili)==0: # singoli casi
                        contatore_frame = 0
                        self.allinea_drone(0, 0, 0)   # nessun marker, rimango fermo (caso degenere)
                        time.sleep(0.1)
                        continue
                if len(disponibili) < 4: # failsafe
                    contatore_frame = 0
                    destra_lista = []
                    avanti_lista = []
                    for i in disponibili:
                        tx, ty, _ = snap[i]['tvec']
                        odx, oav, _ = self.OFFSET_MARKER_2[i]
                        destra_lista.append(tx - odx)
                        avanti_lista.append(-ty - oav) # la y della camera cresce verso il basso

                    err_destra = float(np.mean(destra_lista))
                    err_avanti = float(np.mean(avanti_lista))
                    vx = np.clip(self.KP_3 * err_avanti, -self.VMAX_3, self.VMAX_3)
                    vy = np.clip(self.KP_3 * err_destra, -self.VMAX_3, self.VMAX_3)
                    self.allinea_drone(vx, vy, 0)   # lo yaw non lo correggo perché richiederebbe vari casi a se stanti
                    time.sleep(0.1)
                    continue
            p = {i: np.array(snap[i]['tvec']) for i in ids}   
            cx, cy, cz = np.mean([p[i] for i in ids], axis=0) # centro stimato
            # Coppia parallela
            v = (p[1] - p[3]) + (p[2] - p[4])

            err_destra = cx
            err_avanti = -cy
            print("Errore avanti: ", err_avanti, " errore destra: ", err_destra)
            err_yaw = utils.wrap(np.arctan2(v[1], v[0]) - self.ANGOLO_CALIBRAZIONE_YAW_2)               

            self.integrale_destra = np.clip(self.integrale_destra + err_destra * 0.1, -self.LIMITE_ACCUMOLO, self.LIMITE_ACCUMOLO)
            self.integrale_avanti = np.clip(self.integrale_avanti + err_avanti * 0.1, -self.LIMITE_ACCUMOLO, self.LIMITE_ACCUMOLO)         

            # se tutti i parametri sono nella soglia di tolleranza, sono allineato
            if abs (err_avanti) < self.TOL_POS_2 and abs(err_destra) < self.TOL_POS_2 and abs(err_yaw) < self.TOL_YAW_2:
                if contatore_frame >= self.FRAME_FASE2:
                    print("Secondo allineamento completato, discesa...")
                    self.movimento_verticale_drone(-0.7)                    # scendo a 0.7m per la fase 3
                    self.attendi_quota(-0.7)
                    print("Fase 2 completata")
                    return
                else: # frame insufficienti
                    contatore_frame += 1
                    self.allinea_drone(0, 0, 0)   # nessun marker: fermo
                    time.sleep(0.1)
                    continue
            else:
                contatore_frame = 0
                vx = np.clip(self.KP_2*err_avanti + self.KI_2*self.integrale_avanti, -self.VMAX_2, self.VMAX_2)
                vy = np.clip(self.KP_2*err_destra + self.KI_2*self.integrale_destra, -self.VMAX_2, self.VMAX_2)
                yaw_rate = np.clip(self.KP_YAW * err_yaw, -self.YAW_RATE_MAX, self.YAW_RATE_MAX)
                # se la posizione è giusta ma lo yaw no, allineo e basta
                if abs(err_avanti) < self.TOL_POS_2 and abs(err_destra) < self.TOL_POS_2:
                    vx = vy = 0
                # Viceversa
                if abs(err_yaw) < self.TOL_YAW_2:
                    yaw_rate = 0
            self.allinea_drone(vx,vy,yaw_rate)
            self.aggiorna_stato()
            time.sleep(0.1)                       # 10 Hz


    # Funzione per la gestione della fase 3: allineamento finale ed atterraggio
    def fase_3(self):
        contatore_frame = 0
        _,_,alt = self.get_global_pos() # prelevo la quota attuale
        if alt < 0.5: # se sono al di sotto di una certa quota rischio di non vedere i marker, quindi risalgo 
            self.movimento_verticale_drone(-0.7) # vado a quota 0.7 m
            self.attendi_quota(-0.7)
        t0=time.time()
        self.set_param('LAND_SPEED', 10)   # cm/s
        time.sleep(2)
        ids = self.ID_ATTESI_3
        print("Allineamento fase 3")
        while True:
            if(time.time()-t0) > 180:
                raise Exception
            _,_,alt = self.get_global_pos()
            if alt < 0.5:   # un po' sotto 0.7 per non innescarlo di continuo per rumore
                self.movimento_verticale_drone(-0.7)
                self.attendi_quota(-0.7)
                continue
            snap = self.stream.snapshot()
            ora = time.time()
            if not all(i in snap and ora - snap[i]['t'] < 0.5 for i in ids): # marker perso: failsafe
                #self.allinea_drone(0,0,0)            
                #time.sleep(0.1)
                disponibili = [i for i in ids if i in snap and ora - snap[i]['t']<0.5] # prendo gli id disponibili
                if len(disponibili)==0: # singoli casi
                        contatore_frame = 0
                        self.allinea_drone(0, 0, 0)   # nessun marker, rimango fermo (caso degenere)
                        time.sleep(0.1)
                        continue
                if len(disponibili) < 4: # failsafe
                    contatore_frame = 0
                    destra_lista = []
                    avanti_lista = []
                    for i in disponibili:
                        tx, ty, _ = snap[i]['tvec']
                        odx, oav, _ = self.OFFSET_MARKER_3[i]
                        destra_lista.append(tx - odx)
                        avanti_lista.append(-ty - oav) # la y della camera cresce verso il basso

                    err_destra = float(np.mean(destra_lista))
                    err_avanti = float(np.mean(avanti_lista))
                    vx = np.clip(self.KP_3 * err_avanti, -self.VMAX_3, self.VMAX_3)
                    vy = np.clip(self.KP_3 * err_destra, -self.VMAX_3, self.VMAX_3)
                    self.allinea_drone(vx, vy, 0)   # lo yaw non lo correggo perché richiederebbe vari casi a se stanti
                    time.sleep(0.1)
                    continue
            # Caso base/ideale: vedo tutti i marker
            p = {i: np.array(snap[i]['tvec']) for i in ids}   
            cx, cy, cz = np.mean([p[i] for i in ids], axis=0) # centro stimato
            # Coppia parallela
            v = (p[5] - p[7]) + (p[6] - p[8])
            err_destra = cx
            err_avanti = -cy
            err_yaw = utils.wrap(np.arctan2(v[1], v[0]) - self.ANGOLO_CALIBRAZIONE_YAW_3)                        

            # se tutti i parametri sono nella soglia di tolleranza, sono allineato
            if abs (err_avanti) < self.TOL_POS_3 and abs(err_destra) < self.TOL_POS_3 and abs(err_yaw) < self.TOL_YAW_3:
                if contatore_frame < self.FRAME_FASE3:
                    contatore_frame += 1
                    self.allinea_drone(0, 0, 0)   # nessun marker: fermo
                    time.sleep(0.1)
                    continue
                else: 
                    print("Terzo allineamento completato, atterraggio...")
                    roll_preatterraggio, pitch_preatterraggio, yaw_preatterraggio = self.get_local_attitude()
                    print("Attitudine pre-atterraggio roll: ", roll_preatterraggio, " pitch: ", pitch_preatterraggio, " yaw: ", yaw_preatterraggio)
                    x_preatterraggio,y_preatterraggio,z_preatterraggio = utils.posizione_reale_gazebo() # leggo la posizione subito prima di atterrare per poter misurare l'effetto del vento
                    #x_preatterraggio,y_preatterraggio,z_preatterraggio = utils.posizione_reale_gazebo(modello="dji_f450") # leggo la posizione subito prima di atterrare per poter misurare l'effetto del vento
                    lat_preatterraggio, long_preatterraggio, _ = pm.ned2geodetic(
                        y_preatterraggio, x_preatterraggio, z_preatterraggio, # conversione ENU -> NED
                        self.coordinate_origine[0], self.coordinate_origine[1], self.coordinate_origine[2]
                    )
                    lat, long, _ = pm.ned2geodetic(
                        y_preatterraggio, x_preatterraggio, -z_preatterraggio, # conversione ENU -> NED
                        self.coordinate_origine[0], self.coordinate_origine[1], self.coordinate_origine[2]
                    )
                    yaw = self.stato['ATTITUDE'].yaw
                    errore = geopy.distance.geodesic(   
                        (lat, long),
                        (self.coordinate_globali_stazione[0], self.coordinate_globali_stazione[1])
                    ).meters
                    atterrato = self.atterraggio_drone()

                    if (not atterrato): # forzo disarm e loggo la posizione
                        print("Motori disarmati forzatamente")
                        self.master.mav.command_long_send(
                            self.master.target_system,  # target_system
                            self.master.target_component,
                            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, # command
                            0, # confirmation
                            0, # param1 (0 to indicate disarm)
                            21196, # param2 (forza disarm)
                            0, # param3
                            0, # param4
                            0, # param5
                            0, # param6
                            0) # param7
                        return dict(esito="fallito_disarmo", errore=errore, lat_pre_land = lat_preatterraggio, long_pre_land = long_preatterraggio, 
                                    yaw_pre_land = yaw_preatterraggio, roll_pre_land = roll_preatterraggio, pitch_pre_land = pitch_preatterraggio,
                                    lat=lat, long=long, yaw=yaw)
                        

                    print("Posizione pre-atterraggio lat: ", lat_preatterraggio, " long: ", long_preatterraggio)
                    print("Atterraggio avvenuto alle coordinate lat: ", lat, " long: ", long, " e con yaw: ", yaw)
                    print("Errore nell'atterraggio: ", errore)
                    print("Fase 3 completata")
                    return dict(esito="ok", errore=errore, lat_pre_land = lat_preatterraggio, long_pre_land = long_preatterraggio, 
                                yaw_pre_land = yaw_preatterraggio, roll_pre_land = roll_preatterraggio, pitch_pre_land = pitch_preatterraggio,
                                lat=lat, long=long, yaw=yaw)
            else :
                contatore_frame = 0
                vx = np.clip(self.KP_3 * err_avanti, -self.VMAX_3, self.VMAX_3)
                vy = np.clip(self.KP_3 * err_destra, -self.VMAX_3, self.VMAX_3)
                yaw_rate = np.clip(self.KP_YAW * err_yaw, -self.YAW_RATE_MAX, self.YAW_RATE_MAX)
                # se la posizione è giusta ma lo yaw no, allineo e basta
                if abs(err_avanti) < self.TOL_POS_3 and abs(err_destra) < self.TOL_POS_3:
                    vx = vy = 0
                # Viceversa
                if abs(err_yaw) < self.TOL_YAW_3:
                    yaw_rate = 0
            self.allinea_drone(vx,vy,yaw_rate)
            self.aggiorna_stato()
            time.sleep(0.1)                       # 10 Hz

    # Funzione per avvicinarsi alla generale zona della stazione di atterraggio
    def avvicinamento_zona_stazione(self): 
        t0 = time.time()
        _,_,alt = self.get_global_pos() # prelevo la quota attuale
        _,_,alt_ned = self.get_local_pos()
        if alt < self.coordinate_globali_stazione[2]: # se sono più basso della zona della stazione, rimango basso
            quota = alt
            
        else:
            alt_ned = self.ZONA_STAZIONE[2]
            quota = self.coordinate_globali_stazione[2] # se sono più alto della zona della stazione, scendo a quota 15 metri
        print("Drone scarico, avvicinamento alla zona della stazione...")
        self.master.mav.set_position_target_global_int_send(
        0,
        self.master.target_system,
        self.master.target_component,
        mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
        0b110111111000,              # posizione
        int(self.coordinate_globali_stazione[0] *1e7,), int(self.coordinate_globali_stazione[1]*1e7),  quota,
        0, 0, 0,
        0, 0, 0,
        0, 0
    )
        # Attesa fino a quando la zona target è (quasi raggiunta)
        while True:
            if(time.time()-t0) > 120:
                raise RuntimeError
            x,y,z = self.get_local_pos() # prelevo la quota attuale
            dist = math.sqrt((x-self.ZONA_STAZIONE[0])**2 + (y-self.ZONA_STAZIONE[1])**2 + (z-alt_ned)**2)
            if dist < 5:
                print("Zona stazione raggiunta")
                break
            time.sleep(0.1) # per evitare di saturare la CPU con un loop troppo veloce

    # Funzione che riposiziona il drone (x/y) usando messaggi di velocità
    def allinea_drone(self, vx, vy, yaw_rate):
        self.master.mav.set_position_target_global_int_send(
        0, self.master.target_system, self.master.target_component,
        mavutil.mavlink.MAV_FRAME_BODY_NED,
        0b0000011111000111,          # velocità + yaw_rate
        0, 0, 0,
        vx, vy, 0,
        0, 0, 0,
        0, yaw_rate)                 # yaw ignorato, yaw_rate usato


     # Funzione ausiliaria che attende che il drone raggiunga una certa quota   
    def attendi_quota(self, quota, tol=0.15, timeout=30):
        t0 = time.time()
        while time.time() - t0 < timeout:
            self.aggiorna_stato()
            m = self.stato.get('LOCAL_POSITION_NED')
            if m is not None and abs(m.z - quota) < tol:
                print("Altitudine target raggiunta")
                return
            time.sleep(0.1)
        print("Timeout: quota non raggiunta")

    # Funzione ausiliaria che muove il drone verticalmente, mantenendo le altre coordinate ferme
    def movimento_verticale_drone(self, quota):
        x, y, _ = self.get_local_pos()
        yaw = self.stato['ATTITUDE'].yaw     
        self.master.mav.set_position_target_local_ned_send(
            0, self.master.target_system, self.master.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            0b100111111000,          # posizione + yaw (yaw_rate ignorato)
            x, y, quota,
            0, 0, 0,
            0, 0, 0,
            yaw, 0)

    # Funzione ausiliaria che imposta il drone in modalità di atterraggio e attende che i motori siano disarmati
    def atterraggio_drone(self, timeout=60):
        self.master.set_mode('LAND')
        t0 = time.time()
        while time.time() - t0 < timeout:
            hb = self.master.recv_match(type='HEARTBEAT', blocking=True, timeout=1)
            if hb is not None and hb.get_srcSystem() == self.master.target_system:
                armato = bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                if not armato:
                    print("Drone disarmato, atterraggio completato")
                    return True
        print("Timeout: il drone non si è disarmato")
        return False

    # Funzione per impostare un certo parametro su ARDUPILOT (usato per cambiare la velocità di discesa)
    def set_param(self, nome, valore):
        self.master.mav.param_set_send(
            self.master.target_system, self.master.target_component,
            nome.encode(), float(valore), mavutil.mavlink.MAV_PARAM_TYPE_REAL32)

    # Funzione ausiliaria che vuota il buffer, tenendo l'ultimo messaggio di ogni tipo
    def aggiorna_stato(self):
        while (m := self.master.recv_match(type=['LOCAL_POSITION_NED', 'ATTITUDE',
                                                'GLOBAL_POSITION_INT'], blocking=False)):
            self.stato[m.get_type()] = m


    # Funzione ausiliaria per ottenere la poszione attuale locale
    def get_local_pos(self, timeout=2):
        t0 = time.time()
        while True:
            self.aggiorna_stato()
            m = self.stato.get('LOCAL_POSITION_NED')
            if m is not None:
                return m.x, m.y, m.z
            if time.time() - t0 > timeout:
                raise TimeoutError("Nessun LOCAL_POSITION_NED ricevuto")
            
            time.sleep(0.02)

    # Funzione ausiliaria per ottenere la attitudine attuale locale
    def get_local_attitude(self, timeout=2):
        t0 = time.time()
        while True:
            self.aggiorna_stato()
            m = self.stato.get('ATTITUDE')
            if m is not None:
                return m.roll, m.pitch, m.yaw
            if time.time() - t0 > timeout:
                raise TimeoutError("Nessun ATTITUDE ricevuto")


    # Funzione ausiliaria per ottenere la posizione attuale globale
    def get_global_pos(self, timeout=2):
        t0 = time.time()
        while True:
            self.aggiorna_stato()
            m = self.stato.get('GLOBAL_POSITION_INT')
            if m is not None:
                return m.lat / 1e7, m.lon / 1e7, m.relative_alt / 1000.0
            if time.time() - t0 > timeout:
                raise TimeoutError("Nessun GLOBAL_POSITION_INT ricevuto")
            time.sleep(0.02)

    # Funzione ausiliaria per simulare l'errore nei GPS reali
    def set_gps_bias(self, err_n_m, err_e_m, lat_deg):
        dlat = err_n_m / 111_000.0
        dlon = err_e_m / (111_000.0 * math.cos(math.radians(lat_deg)))
        self.set_param('SIM_GPS1_GLTCH_X', dlat)   
        self.set_param('SIM_GPS1_GLTCH_Y', dlon)

    # Funzione che imposta l'origine delle coordinate globali alla posizione di partenza del drone

    def set_origine_coordinate(self):
        msg = self.master.recv_match(
            type="GLOBAL_POSITION_INT",
            blocking=True,
            timeout=10
        )

        if msg is None:
            raise RuntimeError("Nessuna posizione GPS ricevuta")

        self.coordinate_origine[0] = msg.lat / 1e7
        self.coordinate_origine[1] = msg.lon / 1e7
        self.coordinate_origine[2] = msg.relative_alt / 1000.0
        lat, lon, alt = pm.ned2geodetic(
            self.ZONA_STAZIONE[0], self.ZONA_STAZIONE[1], self.ZONA_STAZIONE[2],
            self.coordinate_origine[0], self.coordinate_origine[1], self.coordinate_origine[2]
        )
        self.coordinate_globali_stazione = [lat,lon,alt]
        print(self.coordinate_globali_stazione)