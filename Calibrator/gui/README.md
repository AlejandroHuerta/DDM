# Calibrator GUI

Walks through every calibration step for the RA and Dec axes and exports what
the dual-board mount firmware needs. It needs Python 3 on Linux and nothing else.

```bash
python3 ddm_calibrator.py              # the real board
python3 ddm_calibrator.py --simulate   # a pretend board, to look around
```

It opens in your browser. The board must run the `Calibrator` sketch with
`FIRMWARE_VERSION` 4. **Stop motor** (or Esc) works at any time. If the page or
the program dies, every motor movement still ends by itself.

Results are saved in `results/` after each step, so you can quit and carry on
later. **Export files** writes there:

| File | What it is |
|---|---|
| `mount_axes.h` | both axes' settings as C++ constants |
| `mount_report.md` | the same in readable form, with friction and tracking results |
| `mount_calibration.json` | everything, including the full-turn map |

Both axes are calibrated one after the other on the MKS ODrive Mini. Keep each
motor's wires on the same letters (A, B, C) when moving to the dual board.

## How it talks to the board

The firmware prints one JSON line starting with `@` for each result, next to its
normal text: `info`, `enc`, `sense`, `resist`, `spin`, `cal_attempt`, `cal`,
`follow`, `align`, `motion`, `motion_end`, `map`, `event`, and `done`, which ends
each command.

| File | Job |
|---|---|
| `board.py` | USB serial link |
| `steps.py` | the steps, their order and pass limits |
| `results.py` | saving and exporting |
| `ddm_calibrator.py`, `index.html` | local web server and page |
| `sim.py`, `test_gui.py` | pretend board and tests: `python3 -m unittest` |
