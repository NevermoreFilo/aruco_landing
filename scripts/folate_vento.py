# File per la simulazione di folate di vento all'interno della simulazione di volo su gazebo

#!/usr/bin/env python3
"""
Generatore di raffiche di vento per Gazebo tramite ApplyLinkWrench.
Pubblica una wrench orizzontale persistente sul link del drone, con
direzione casuale, intensita scalata sul peso del drone (tramite
F = m*g*tan(theta), coerente con la stima fatta sui log reali) e
rampa di salita/discesa per evitare discontinuita numeriche brusche.
"""

import argparse
import math
import random
import subprocess
import time
import threading
import signal

MONDO = "iris_runway"
ENTITA = "iris_with_gimbal::iris_with_standoffs::base_link"
TOPIC_PERSISTENT = f"/world/{MONDO}/wrench/persistent"
TOPIC_CLEAR = f"/world/{MONDO}/wrench/clear"

G = 9.80665


def invia_wrench(fx, fy, fz=0.0, tx=0.0, ty=0.0, tz=0.0):
    payload = (
        f'entity: {{ name: "{ENTITA}", type: LINK }}, '
        f'wrench: {{ force: {{x: {fx:.4f}, y: {fy:.4f}, z: {fz:.4f}}}, '
        f'torque: {{x: {tx:.4f}, y: {ty:.4f}, z: {tz:.4f}}} }}'
    )
    subprocess.run(
        ["gz", "topic", "-t", TOPIC_PERSISTENT, "-m", "gz.msgs.EntityWrench", "-p", payload],
        check=False, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    )


def cancella_wrench():
    payload = f'name: "{ENTITA}", type: LINK'
    subprocess.run(
        ["gz", "topic", "-t", TOPIC_CLEAR, "-m", "gz.msgs.Entity", "-p", payload],
        check=False, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    )


def forza_da_intensita(peso_kg, intensita_gradi):
    """Converte un 'livello di intensita' (angolo di inclinazione
    equivalente atteso a regime, in gradi) nella forza orizzontale
    necessaria a produrlo: F = m*g*tan(theta)."""
    theta = math.radians(intensita_gradi)
    return peso_kg * G * math.tan(theta)


def esegui_raffica(args):
    intensita = args.intensita if args.intensita is not None else random.uniform(args.intensita_min, args.intensita_max) # intensità specificata da terminale o casuale tra min e max
    f_max = forza_da_intensita(args.peso, intensita)
    if args.max_forza is not None:
        f_max = min(f_max, args.max_forza)
    angolo = random.uniform(0, 2 * math.pi)
    fx_dir, fy_dir = math.cos(angolo), math.sin(angolo)
    durata = random.uniform(args.durata_min, args.durata_max)
    rampa_eff = min(args.rampa, durata / 2)   # la rampa non supera mai meta' della folata
    passi = 8

    print(f"[raffica] intensita={intensita:.1f} deg  F={f_max:.2f} N  "
          f"direzione={math.degrees(angolo):.0f} deg  durata={durata:.2f}s  rampa={rampa_eff:.2f}s")

    for i in range(1, passi + 1):
        f = f_max * i / passi
        invia_wrench(f * fx_dir, f * fy_dir)
        time.sleep(rampa_eff / passi)

    time.sleep(max(0.0, durata - 2 * rampa_eff))   # mantenimento, al netto delle due rampe

    for i in range(passi - 1, -1, -1):
        f = f_max * i / passi
        invia_wrench(f * fx_dir, f * fy_dir)
        time.sleep(rampa_eff / passi)

    cancella_wrench()


def loop_raffiche(stop_event, args):
    try:
        while not stop_event.is_set():
            attesa = random.uniform(args.intervallo_min, args.intervallo_max)
            if stop_event.wait(attesa):
                break
            esegui_raffica(args)
    finally:
        cancella_wrench()


def main():
    parser = argparse.ArgumentParser(description="Generatore di raffiche di vento via ApplyLinkWrench")
    parser.add_argument("--peso", type=float, default=1.5, help="massa del drone in kg")
    parser.add_argument("--intensita", type=float, help="intensità delle folate: 0.70 per 5 nodi, 1.01 per 6 nodi")
    parser.add_argument("--intensita-min", type=float, default=0.5, help="angolo equivalente minimo (gradi)") # circa 4 nodi per l'iris
    parser.add_argument("--intensita-max", type=float, default=2.8, help="angolo equivalente massimo (gradi)") # circa 10 nodi per l'iris
    parser.add_argument("--intervallo-min", type=float, default=5.0, help="intervallo minimo tra raffiche (s)")
    parser.add_argument("--intervallo-max", type=float, default=15.0, help="intervallo massimo tra raffiche (s)")
    parser.add_argument("--durata-min", type=float, default=0.3, help="durata minima raffica (s)")
    parser.add_argument("--durata-max", type=float, default=0.8, help="durata massima raffica (s)")
    parser.add_argument("--rampa", type=float, default=0.3, help="durata rampa salita/discesa (s)")
    parser.add_argument("--max-forza", type=float, default=0.72, help="tetto di sicurezza sulla massima forza esprimibile, in Newton (opzionale)")
    args = parser.parse_args()

    stop_event = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop_event.set())
    signal.signal(signal.SIGTERM, lambda *_: stop_event.set())

    print("Generatore di raffiche avviato (Ctrl+C per fermare)")
    loop_raffiche(stop_event, args)
    print("Raffiche fermate, wrench azzerata.")


if __name__ == "__main__":
    main()