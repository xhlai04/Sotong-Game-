## Sotong Game

Developed an interactive “Referee Unit” as part of EE2028 coursework, a module focused on microcontroller programming and hardware interfacing.

Core features:
- Double press on Push Button to switch gamemodes between Catch and Run with Red Light, Green Light
- Red Light: Board detect movements and game is over if there is movement deteceted
- Green Light: Board allows movements
- Catch and Run: Simulate player runnning away from board through magnetic field intensity, single press will capture the player

Additional features:
- Buzzer for sound output
- OLED display for visual effects
- LED matrix for visual cues
- Earthquake mode triggered when a tilt is detected using interrupts in the board
- Double tap to access easter egg features
- WiFi module to stream sensor output data values in real-time
