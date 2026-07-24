# ASCENT

A rocket design and launch simulator, written in Python with pygame for the
A-level project. Build a multi-stage rocket, launch it, and try to get it into
orbit without breaking it.

Work in progress. Right now it is mostly the flight model: a layered ISA
atmosphere, drag that changes with Mach number, and an RK4 integrator.

```
pip install pygame
python ascent.py
```
