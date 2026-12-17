# Script di test per verificare la connessione con il drone e l'armamento dei motorimaster = mavutil.mavlink_connection('udpin:0.0.0.0:14550')
from pymavlink import mavutil
import time

import inizializzazione

master = mavutil.mavlink_connection('udpin:0.0.0.0:14550')
print("MAIN - Attesa heartbeat")
master.wait_heartbeat()
print("MAIN - Heartbeat ricevuto")
inizializzatore = inizializzazione.Inizializzazione(master, altitudine_iniziale=1, coordinate_iniziali=(-13, -43, -20)) # la z è negativa perché il drone parte da un'altezza di 10 metri e quindi la posizione locale NED è -10
inizializzatore.avvio_drone()
time.sleep(7)
master.mav.command_long_send(
    master.target_system,  # target_system
    master.target_component,
    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, # command
    0, # confirmation
    0, # param1 (0 to indicate disarm)
    21196, # param2 (forza disarm)
    0, # param3
    0, # param4
    0, # param5
    0, # param6
                            0) # param7
