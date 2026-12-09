from machine import reset_cause
from sys import implementation

print("[remote] Boot", implementation.version, "reset cause", reset_cause())

from controller import run

run()
