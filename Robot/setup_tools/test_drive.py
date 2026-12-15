#!/usr/bin/env python3
# test_drive.py - first check of the GoPiGo3 chassis: battery, wheels, turning.
#     python3 test_drive.py
# Put the robot on the floor with about 1 m of free space in front of it.
import time
import easygopigo3

gpg = easygopigo3.EasyGoPiGo3()
v = gpg.volt()
print("Battery: %.1f V" % v)
if v < 7.0:
    print("That's low (or the battery pack is off). Use fresh AA batteries first.")

gpg.set_speed(250)
gpg.set_eye_color((0, 255, 0))
gpg.open_eyes()

print("Forward 30 cm ...")
gpg.reset_encoders()
gpg.drive_cm(30)
print("  encoders (left, right):", gpg.read_encoders(), "- both should be about 510")
time.sleep(0.5)

print("Back 30 cm ...")
gpg.drive_cm(-30)
time.sleep(0.5)

print("Turn right 90 degrees ...")
gpg.turn_degrees(90)
time.sleep(0.5)
print("Turn left 90 degrees ...")
gpg.turn_degrees(-90)

gpg.close_eyes()
gpg.stop()
print()
print("Did it go straight forward and back to the same spot, then turn a")
print("quarter RIGHT and back? If it turned LEFT first, the two motor plugs")
print("are in the wrong ports on the red board: swap them.")
