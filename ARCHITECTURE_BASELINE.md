# Handheld Controller Baseline Map

## Current Responsibilities

- `Handheld_Controller_nrf24.ino`
  - Button and trigger input sampling/debounce.
  - Local mode state machine (`RIJDEN`, `CAL_MODE`, `NRF_MODE`, `VMIN_MODE`).
  - Trigger shaping and output speed calculations.
  - NRF transport and pairing interactions.
  - EEPROM-backed controller id and calibration persistence.

## Coupling Hotspots

- Mixed concerns in one file (UI state + signal shaping + transport + storage).
- Transport protocol constants and payload encoding inline with application logic.
- Pin definitions and feature tuning constants mixed with runtime state.

## Refactor Intent

1. Keep wire protocol compatibility unchanged.
2. Extract static configuration into a dedicated config module.
3. Isolate transport helpers from input/signal-shaping logic.
