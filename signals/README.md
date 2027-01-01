# signals: lamps and sounds

What the chair shows and sounds to the people around it: left and right blinkers, stop lamp, tail light, reversing light, a friendly
chime, a horn, soft beeps while backing. There is no front light. `signals.hh` holds the rules, without Theia; `signals_c.cc` gives the
same code to the simulators. The node `ChairSignals` (`system/vehicle`) feeds it and sends `SignalState` (chariot-contracts, `system.signals`).
**All numbers are proposals until the lamps and the sounder exist and were tried with people.** They are parameters (`Params`).

| What | When |
|---|---|
| blinker left / right | a source is about to turn. A person's wish wins over the chair's. At least three blinks once begun; 1.5 Hz, half on |
| both blinkers | a source reports a fault, or the link to the controller is lost |
| stop lamp | slows by more than 0.3 m/s2, and 0.5 s longer; stands while armed |
| tail light | light ON, or AUTO and dark. A person's ON or OFF wins over the chair's |
| reversing light, beeps | goes backwards (faster than 0.03 m/s) or is about to; a beep a second |
| chime | stands for somebody for 2 s; again after 4 s; three times at one place at most, then quiet until it has moved on by 1 m |
| horn | a person's press: 0.4 s, at most one a second. Automatic never sounds it |

- One sound at a time: horn, then chime, then beeps. The horn cuts the others off; a chime waits for the horn; a beep under another sound is left out.
- A request is forgotten when its time is over, counted from when it was made. A lost source leaves no blinker on.
- Blinkers end with a whole blink. The other side, or both, begins at once: three blinks of the wrong side would mislead.
- The link is lost when it was up and is not any more, or the connector itself has been silent for 1 s. One that was never up is unknown: no
  blinking on a bench. Without any `MavState` the chair counts as not armed.
- Without a fresh `EgoState` the speed is unknown. That is no fault: indoors the chair has no position. The stop lamp then shows what the
  connector says of an armed chair: HOLD, the parking brake set, the sticks let go in MANUAL, or a stop under way. If it says nothing of
  that, the lamp is off. No reversing light unless a source asks for it; the chime believes the source that it stands.
- The speed is noisy, so it is judged over 0.5 s (mean and slope). The stop lamp comes 0.2 to 0.3 s after the chair begins to slow by 1 m/s2.
- A horn press too soon after the last is dropped. The first `horn_seq` a service hears is no press, so that its restart never sounds the
  horn; neither is a return to 0, when the sender starts again. In the simulators (`sig_new`) the count begins at 0, and the first press counts.
- The sources of a person (stick, phone, radio) need one sender: two that count `horn_seq` for themselves would sound the horn in turns.
- A listener plays a sound when `sound_seq` is another number than before, not only a larger one: after a restart of the service it begins at 0 again.
- If time jumps back, everything timed begins anew; `seq` and `sound_seq` go on.
- Lamps never take part in driving: nothing waits for this service, and its end stops nothing.
- Connected to nothing yet; lamps and sounder are two adapters (`output.hh`), both "none". The lamps are 12 V LED strips at the camera
  controllers (an ESP32-C3 at each camera), reached by SPI, most likely from Linux; frames: chariot-device, `camera-node/SPI-FRAME.md`. Horn, chime and
  beeps come from one sounder at the chair controller (R5F). `outputs` has a bit for each lamp node that answers.
