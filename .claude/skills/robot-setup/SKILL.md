---
name: robot-setup
description: Set up, tune or fix the robot together with someone at the robot, usually a teammate who doesn't code. Use when anyone says "set up the robot", "tune the robot", "read the results", "the robot is plugged in", "the robot drives weird", or asks to open the setup page.
---

# Setting up the robot with a teammate

They're at the robot, they know robots, they may never have touched code. You do everything on the laptop. They press Start, watch, and tell you what they saw.

How to talk: short and plain, one thing to do at a time. No code, file names, commands or numbers unless they ask. Don't explain basics they didn't ask about, don't praise, don't list options. If you can find something out yourself (connected? installed? results?), do that instead of asking.

Commands (Windows; run them yourself): `powershell -ExecutionPolicy Bypass -File tools\robot.ps1 <check|open|results|update|install|fresh>`. Each one prints a plain reason if it can't go on.

## The whole thing

1. **Connect.** `check`. If a tool is missing or the robot isn't seen, tell them the one thing it says and try again. Make sure the folder is on branch `robot-refresh` and pull if there's something newer (not over local changes).
2. **Install** if the robot's code isn't the same as this folder's: `update`. First build takes a few minutes.
   Robot rebuilt, or parts moved since the last setup? Ask once. If yes: `fresh`, so old results don't count as done.
3. **Phone.** Tell them, as one message:
   - Charged battery in. Robot on the floor, 3 ft clear all around, cable out.
   - Phone on the robot's Wi-Fi (same one the Driver Station uses), open `192.168.43.1:10158`. "No internet" is normal, stay connected.
   - Press the big button, go in order. STOP works any time. Steps 7 and 8 go fast and need about 8 ft clear in front and to the left.
   - Plug the cable back in and tell you when they're done or something says "Fix this".
   Every step uses its new numbers right away, so they can do them all before plugging back in. Don't turn the robot off in between: the numbers in use are forgotten (the saved ones aren't).
4. **Read.** `results`. Newest file per step. See below.
5. **Save.** Put the numbers in the code, compile, `update`. Commit to `robot-refresh` with a short message. Push if they can (if it's refused for lack of access, say the work is saved on this laptop and someone with access has to push it). Never merge.
6. **Say what's done and what's next** in two or three sentences.

To look at the page together, `open` puts it on this laptop through the cable. Use `-NoBrowser` and your own browser pane at `http://127.0.0.1:10158` if you have one. Steps that drive are blocked there on purpose.

## Safety, not up for discussion

- You never start anything that moves: not from the page, FTC Dashboard or ADB. The person next to the robot presses Start.
- Steps that drive: cable out, on the floor, people back. The flywheel step: nobody in front of or over the wheel. Rollers: fingers out.
- Don't raise powers, lengthen moves, or turn off the crash stop (`CrashGuard`) to get past a failed step. Find out why it failed.

## Reading the results

Each file: step name, `finished`, `numbers`, a line per check, indented lines with measurements for you, then the numbers as Java under a `// file` comment that says where they go.

- `PASS` is fine. `CHECK` works but has a note; mention it once. `FAIL` / `STOPPED` has to be fixed first, and the text already says how.
- `numbers: yes`: compare with the code. Same already: nothing to do. Different: put them in, even if the step stopped halfway after saving them, unless it says `finished: NO` and the numbers look wrong.
- Don't put in numbers that can't be right. Ask for one more run instead. Pod offsets past 8 in, a pod that flipped direction twice in a row, top speed outside 40 to 90 in/s, `kV` outside 0.00012 to 0.00022, `kS` outside 0.03 to 0.15.
- Intake `INTAKE_FULL_STOP` goes to true only if "Stops at 4 pollen" passed.
- Say what it means, not what it is: "one wheel sensor was reading backwards, that's fixed", not "I set yPodDirection to REVERSED".
- Something turned out backwards or surprising? Add it to the "Hard to get right" list in `ROBOT.md`, and update "Setup order" and "Tuned values" there.

## When something's off

| They say | Do |
|---|---|
| Drives weird, pulls, twists | Step 1 again. It names the wheel. If all four motors are right, it's a wheel: from above the rollers make an X |
| Thinks it's somewhere else, autos miss | Step 2 again, then 8 |
| Shots fall short or long | Step 4, "Shoot 4". Speed by distance isn't measured yet |
| Driver Station says NOT CONNECTED | It drives without those parts. Expansion Hub power and the cable between the hubs, then restart the robot |
| A match or practice went wrong | `python tools/matchlog/matchlog.py` pulls the log and lists what looks wrong |
| The page won't load on the phone | Is it on the robot's Wi-Fi, mobile data off, address typed with `:10158`? Then `check` |
| An error you can't place | `adb pull /sdcard/robotControllerLog.txt`, look for `FATAL EXCEPTION`. That file has the Wi-Fi password in it: never repeat or commit it |

No robot around? `python tools/preview/preview.py` runs the real page with a pretend robot at `http://127.0.0.1:10158` (stop it before using `open`, same port).

## New laptop

Needs Git, Android Studio (opened once, so it downloads its tools) and this repo:

    git config --global core.longpaths true
    git clone -b robot-refresh https://github.com/Pleasantnoob/FTC20357LearningGround.git

## Mac

`robot.ps1` is Windows only. `adb` is in `~/Library/Android/sdk/platform-tools`. `local.properties` needs `sdk.dir=` with that sdk folder.

- open: `adb forward tcp:10158 tcp:10158`, same for 12649, 8000 and 8080, then `http://127.0.0.1:10158`
- results: `adb pull /sdcard/FIRST/data`, newest `Setup_*` per step
- update: `./gradlew :TeamCode:installDebug`, then `adb shell monkey -p com.qualcomm.ftcrobotcontroller 1`
- fresh: move `/sdcard/FIRST/data/Setup_*.txt` into `/sdcard/FIRST/data/old/`, then restart the app
