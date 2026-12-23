# Axon settings for the turret

Two Axon MAX MK2 servos on one gear. Write these with the Axon programmer. **Same settings on both.**
Not written to the servos yet (2026-12-23). Worked out from Axon's documentation, not tested on ours.

## Settings

| Setting | Use | Why |
|---|---|---|
| Mode | **Servo** | not continuous rotation |
| Servo Angle | **255** (the most) | full range, about 350 degrees |
| Servo Neutral | **leave it alone** | big changes cause odd behavior. We center by moving the gear instead |
| Inversion | **off on both** | they turn the same way. Reversing one makes them fight |
| Lose PWM Protection | **Release** | if a signal wire comes off, that servo goes limp instead of fighting the other |
| PWM Power | **66%** plugged into the hub (4.8 V); **85%** on a Servo Power Module (6 V) | Axon's numbers for those voltages |
| Sensitivity | **Ultra high** (1 µs) | smallest aiming steps |
| Dampening | default | change only if it shakes when it stops |
| Overload Protection | default | |
| Soft Start | default | makes it start slower. Try more only if the turret jerks |

## Center

**1500 µs = position 0.5 in code = 175 degrees of 350.** That should be the turret facing straight forward, so it can turn about 170 degrees each way.

Right now forward is at 0.85, about 122 degrees off center. To fix it:

1. Take the big turret gear off.
2. Setup page, **5. Turret**, "Center the servos". Both go to 0.5 and hold.
3. Put the gear on with the turret facing forward. Press Stop.
4. Finish the steps and copy the code it gives you. It sets `TURRET_LOCK_LEFT_POS` to 0.5.

Changing `TURRET_LOCK_LEFT_POS` **before** moving the gear points the turret the wrong way.

## Using the programmer

1. Unplug the servo from the robot. One servo at a time.
2. Plug it in with the grey signal wire on the right side.
3. **Read** first and take a photo of what was there, so it can be put back.
4. Set the table above, write, then read again to check it stuck.
5. Do the second one the same way.
