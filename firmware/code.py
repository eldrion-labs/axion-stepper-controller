"""
code.py -- starts the CSV motor sequence runner.

The runner itself is lib/axion_runner.py (precompiled to axion_runner.mpy
on the board, which saves RAM); its docstring lists every CSV command.
Copy to the CIRCUITPY drive together with /lib, /config.json and your
sequence as /sequence.csv.
"""
import axion_runner  # noqa: F401  (runs the sequence on import)
