# Per testare il comportamento del drone in presenza di vento, eseguendo più volte il main.py con diversi seed e registrando i risultati in un file csv
import subprocess
import os
import time
import signal
from pymavlink import mavutil
import csv

ARDUPILOT_DIR = os.path.expanduser("~/ardupilot/Tools/autotest")   # adatta
PYTHON_VENV = os.path.expanduser("~/arucoenv/bin/python3")          # interprete del virtualenv, usato direttamente
VALORE_SIGMA = 3  # facciamo i test con il GPS nel caso peggiore
RIPETIZIONI = 20
CSV_OUT = "risultati_vento_basso.csv"
CAMPI = ["livello_vento", "sigma", "seed", "esito", "errore", "lat_pre_land", "long_pre_land", "yaw_pre_land", "roll_pre_land", "pitch_pre_land", "lat", "long", "yaw"]
PARAMETRI_CAMERA = os.path.expanduser("~/gz_ws/src/ardupilot_gazebo/config/gazebo-iris-gimbal.parm")

VALORE_VENTO = "BASSO"      # etichetta del vento di base (deve corrispondere al <mean> impostato a mano nell'SDF, vedi nota in fondo)
INTENSITA_FOLATA_MIN = "0.70"   # ~5 nodi aggiuntivi
INTENSITA_FOLATA_MAX = "1.01" # ~6 nodi

sitl_log = open("sitl.log", "w")

# Funzione che crea l'ambiente di simulazione, attivando gazebo e SITL
def crea_ambiente_simulazione():
    print("Creazione ambiente di simulazione...")
    procs = []
    procs.append(subprocess.Popen(
        ["gz", "sim", "-v4", "-r", "iris_runway.sdf"],
        preexec_fn=os.setsid, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))
    time.sleep(10)
    procs.append(subprocess.Popen(
        ["./sim_vehicle.py", "-D", "-v", "ArduCopter", "-f", "JSON", "-w", "--no-rebuild",
         f"--add-param-file={PARAMETRI_CAMERA}"],
        stdin=subprocess.PIPE,
        cwd=ARDUPILOT_DIR, preexec_fn=os.setsid,
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))
    time.sleep(5)

    print("Ambiente preparato")
    return procs

def distruggi_ambiente_simulazione(processi):
    print("Distruzione ambiente simulazione...")
    for p in reversed(processi):  # reversed per chiudere prima SITL di gazebo
        try:
            os.killpg(os.getpgid(p.pid), signal.SIGTERM)  # invio un segnale di terminazione all'ambiente
        except ProcessLookupError:
            pass
    time.sleep(3)
    for p in processi:
        try:
            p.wait(timeout=5)  # do qualche secondo di tempo al processo per terminare
        except subprocess.TimeoutExpired:
            try:
                os.killpg(os.getpgid(p.pid), signal.SIGKILL)  # se qualcuno non è terminato, lo distruggo forzatamente
            except ProcessLookupError:
                pass
            p.wait()
    subprocess.run(["pkill", "-9", "-f", "arducopter"])  # debug / misura di sicurezza
    subprocess.run(["pkill", "-9", "-f", "gz sim"])
    time.sleep(5)

def ambiente_pronto(timeout=120):
    m = mavutil.mavlink_connection('udpin:0.0.0.0:14550')
    print("TESTING - Attesa hearbeat")
    try:
        if m.wait_heartbeat(timeout=10) is None:  # aspetto heartbeat
            print("timeout")
            return False
        print("TESTING - Hearbeat ricevuto")
        t0 = time.time()
        while time.time() - t0 < timeout:
            g = m.recv_match(type='GPS_RAW_INT', blocking=True, timeout=2)  # aspetto di ricevere un messaggio con lo stato del gps
            if g and g.fix_type >= 3:  # se è >=3 vuoldire che la qualità è almeno 3D
                return True
        return False
    except Exception:
        return False
    finally:
        m.close()  # in ogni caso la porta viene liberata perchè pubblica nella stessa del main

# Funzione per segnare nel file csv quando un tentativo fallisce a monte
def registra_fallito(livello_vento, seed, motivo=""):
    nuovo = not os.path.exists(CSV_OUT)
    with open(CSV_OUT, "a", newline="") as f:
        w = csv.DictWriter(f, fieldnames=CAMPI)
        if nuovo:
            w.writeheader()
        w.writerow({"livello_vento": livello_vento, "sigma": VALORE_SIGMA, "seed": seed, "esito": "fallito",
                    "errore": "N/A", "lat_pre_land":"N/A", "long_pre_land":"N/A", 
                         "yaw_pre_land":"N/A", "roll_pre_land":"N/A", "pitch_pre_land":"N/A",
                         "lat":"N/A", "long":"N/A", "yaw":"N/A"})

# Funzione ausiliaria per controllare che non esista una riga nel file con un certo sigma/seed
def riga_presente(sigma, seed):
    if not os.path.exists(CSV_OUT):
        return False
    with open(CSV_OUT, newline="") as f:
        for riga in csv.DictReader(f):
            try:  # è necessario convertire esplicitamente a float il contenuto di riga["sigma"] per evitare problemi di tipi
                if float(riga["sigma"]) == float(sigma) and int(riga["seed"]) == int(seed):
                    return True
            except (ValueError, KeyError):
                continue
    return False


for seed in range(RIPETIZIONI):
    processi = crea_ambiente_simulazione()
    time.sleep(10)
    main_proc = None
    folate_proc = None
    try:
        if not ambiente_pronto():
            print("Ambiente non pronto")
            registra_fallito(VALORE_VENTO, seed, "Ambiente di simulazione non pronto")
            continue

        print("Run del main...")
        main_proc = subprocess.Popen([PYTHON_VENV, "main.py", "--vento", VALORE_VENTO,
                                       "--sigma", str(VALORE_SIGMA), "--seed", str(seed),
                                       "--output", CSV_OUT])

        time.sleep(3)  # attendo che la fase 1 sia partita prima di iniziare con le folate, cosi' agiscono DURANTE il volo
        folate_proc = subprocess.Popen([PYTHON_VENV, "folate_vento.py", "--peso", "1.5",
                                         "--intensita-min", INTENSITA_FOLATA_MIN,
                                         "--intensita-max", INTENSITA_FOLATA_MAX,
                                         "--intervallo-min", "5.0", "--intervallo-max", "15.0",
                                         "--durata-min", "0.3", "--durata-max", "0.8",
                                         "--rampa", "0.3"])

        try:
            ret = main_proc.wait(timeout=300)
        except subprocess.TimeoutExpired:
            print(f"Timeout vento={VALORE_VENTO} seed={seed}")
            main_proc.kill()
            main_proc.wait()
    finally:
        if folate_proc is not None:
            folate_proc.terminate()  # SIGTERM, gia' gestito in folate_vento.py (azzera la wrench prima di uscire)
            try:
                folate_proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                folate_proc.kill()
                folate_proc.wait()
        distruggi_ambiente_simulazione(processi)

    if ret != 0:
        registra_fallito(VALORE_VENTO, seed, "main.py terminato con errore o timeout")

#    if not riga_presente(VALORE_SIGMA, seed):  # se non c'è la riga nel file vuoldire che il main non è arrivato a fine blocco e c'è stato un arresto anomalo, come un timeout
#        registra_fallito(VALORE_VENTO, seed, "Arresto anomalo")