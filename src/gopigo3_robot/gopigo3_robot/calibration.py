#!/usr/bin/env python3
import sys
import time
from gopigo3 import GoPiGo3

def calibrate_distance():
    gpg = GoPiGo3()
    print("\n=== Calibration Distance ===")
    input("Place le robot à un point de départ. Appuie sur Entrée pour commencer...")

    gpg.reset_motor_encoder(gpg.MOTOR_LEFT)
    gpg.reset_motor_encoder(gpg.MOTOR_RIGHT)

    speed = 300
    gpg.set_motor_dps(gpg.MOTOR_LEFT, -speed)
    gpg.set_motor_dps(gpg.MOTOR_RIGHT, -speed)

    input("Appuie sur Entrée quand le robot a parcouru EXACTEMENT 1 mètre (mesuré au sol)...")

    gpg.set_motor_dps(gpg.MOTOR_LEFT, 0)
    gpg.set_motor_dps(gpg.MOTOR_RIGHT, 0)
    time.sleep(0.5)

    left_ticks = gpg.get_motor_encoder(gpg.MOTOR_LEFT)
    right_ticks = gpg.get_motor_encoder(gpg.MOTOR_RIGHT)
    avg_ticks = (abs(left_ticks) + abs(right_ticks)) / 2.0

    ticks_per_meter = avg_ticks / 1.0
    print(f"\nTicks gauche: {left_ticks}  droite: {right_ticks}  → moyenne: {avg_ticks:.2f}")
    print(f"TICKS_PER_METER = {ticks_per_meter:.2f}")
    return ticks_per_meter

def calibrate_rotation():
    gpg = GoPiGo3()
    print("\n=== Calibration Rotation ===")
    input("Appuie sur Entrée pour commencer la rotation...")

    gpg.reset_motor_encoder(gpg.MOTOR_LEFT)
    gpg.reset_motor_encoder(gpg.MOTOR_RIGHT)

    speed = 200
    gpg.set_motor_dps(gpg.MOTOR_LEFT, speed)
    gpg.set_motor_dps(gpg.MOTOR_RIGHT, -speed)

    input("Appuie sur Entrée quand le robot a fait EXACTEMENT 360°...")

    gpg.set_motor_dps(gpg.MOTOR_LEFT, 0)
    gpg.set_motor_dps(gpg.MOTOR_RIGHT, 0)
    time.sleep(0.5)

    left_ticks = gpg.get_motor_encoder(gpg.MOTOR_LEFT)
    right_ticks = gpg.get_motor_encoder(gpg.MOTOR_RIGHT)
    delta_ticks = (abs(left_ticks) + abs(right_ticks)) / 2.0

    print(f"Ticks gauche: {left_ticks}  droite: {right_ticks}  → delta moyen: {delta_ticks:.2f}")
    print(f"TICKS_PER_360 = {delta_ticks:.2f}")
    return delta_ticks

def main():
    print("=== Calibration des encodeurs GoPiGo3 ===")
    wheel_base = float(input("Entrez l'écartement des roues en mètres (ex: 0.12) : "))

    ticks_m = calibrate_distance()
    ticks_rot = calibrate_rotation()

    print("\n" + "="*50)
    print("CONSTANTES À UTILISER DANS VOTRE NŒUD :")
    print("="*50)
    print(f"TICKS_PER_METER = {ticks_m:.2f}")
    print(f"TICKS_PER_360 = {ticks_rot:.2f}")
    print(f"WHEEL_BASE = {wheel_base:.3f}  # mètres")
    print("="*50)

    with open('/tmp/gopigo3_calibration.txt', 'w') as f:
        f.write(f"TICKS_PER_METER = {ticks_m:.2f}\n")
        f.write(f"TICKS_PER_360 = {ticks_rot:.2f}\n")
        f.write(f"WHEEL_BASE = {wheel_base:.3f}\n")
    print("\nConstantes sauvegardées dans /tmp/gopigo3_calibration.txt")

if __name__ == "__main__":
    main()