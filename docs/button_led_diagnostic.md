# D23 button LED diagnostic

Based on 9557fe9. D23 is LED index 4 after USB, USR, OUT, IN.

- `DIAG:LED:BUTTON R,G,B`: integer raw PWM channels, each 0..63 (limited brightness).
- `DIAG:LED:BUTTON?`: returns the requested RGB tuple, not optical verification.
- `DIAG:LED:BUTTON 0,0,0`: off. Reset also clears the request.

The indication task alone renders all five pixels; D23 does not alter status LEDs or power control.
For HW-44, keep output off, show red/green/blue at 32, white at 16, then off. Record operator observations separately from SCPI acknowledgments. Repeat with the button cap fitted.

Native regression: `cd tests/button_led && python -m pytest -q` (requires gcc).
