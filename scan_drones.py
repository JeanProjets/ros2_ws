"""
Script pour scanner et trouver les URIs des drones Crazyflie connectés
"""

import cflib.crtp
from cflib.crazyflie import Crazyflie

def scan_drones():
    print("Initialisation des drivers...")
    cflib.crtp.init_drivers()
    
    print("\nRecherche des drones Crazyflie...")
    available = cflib.crtp.scan_interfaces()
    
    if len(available) == 0:
        print("❌ Aucun drone trouvé!")
        print("\nVérifiez que :")
        print("  - Le Crazyradio 2.0 est bien branché")
        print("  - Les drones sont allumés")
        print("  - Les drones sont à portée")
    else:
        print(f"\n✅ {len(available)} drone(s) trouvé(s) :\n")
        for i, drone in enumerate(available):
            print(f"  Drone {i+1}: {drone[0]}")
            
    return available

if __name__ == "__main__":
    drones = scan_drones()