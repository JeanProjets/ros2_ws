#!/usr/bin/env python3
"""
takeoff_land.py

Script minimal pour Crazyflie : décoller, hover, redescendre.
URI utilisée par défaut : radio://0/80/2M
"""

import time
import logging

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.utils import uri_helper
from cflib.positioning.motion_commander import MotionCommander

# Réduire le log pour ne garder que les erreurs
logging.basicConfig(level=logging.ERROR)


def main():
    # Initialiser les drivers bas-niveau
    cflib.crtp.init_drivers(enable_debug_driver=False)

    # URI par défaut — tu as indiqué "/80/2M", on utilise radio://0/80/2M.
    # Si tu as l'UID du Crazyflie, tu peux mettre 'radio://0/80/2M/XXXXXXXXXX'
    uri = uri_helper.uri_from_env(default='radio://0/80/2M')

    print(f"Connexion au Crazyflie sur {uri} ...")

    # SyncCrazyflie transforme l'API asynchrone en blocante — pratique pour des scripts simples
    with SyncCrazyflie(uri, cf=Crazyflie(rw_cache='./cache')) as scf:
        # MotionCommander propose des commandes haut-niveau (up, down, forward, stop, ...)
        with MotionCommander(scf) as mc:
            print("Décollage (montée de 0.3 m)...")
            mc.up(0.3)            # monter de 0.3 m par rapport à la hauteur par défaut
            time.sleep(2)         # attendre 2 s pour stabiliser

            print("Stabilisation / hover 3 s...")
            time.sleep(3)

            print("Descente (retour) et atterrissage...")
            # descendre (faire l'inverse de up)
            mc.down(0.3)
            time.sleep(1)

            # stop arrête les setpoints ; le contexte fermer/exit land automatiquement
            mc.stop()
            print("Fin du vol. Le Crazyflie doit être posé en sécurité.")

if __name__ == "__main__":
    main()
