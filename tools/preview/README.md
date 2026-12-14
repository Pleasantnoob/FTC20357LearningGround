# Preview without the robot

A pretend robot on the laptop, so you can click through the setup steps and see the dashboard
field check without a Control Hub.

```powershell
python tools/preview/preview.py
```

Then open, in any browser (use `127.0.0.1`, not `localhost`):

| Page | Address |
|---|---|
| Pedro tuner page (setup steps 1-4) | http://127.0.0.1:10158 |
| FTC Dashboard (field check) | http://127.0.0.1:8080/dash, then pick the **Field** layout at the top |
| Panels (field check) | http://127.0.0.1:8001 |

Ctrl+C in the terminal stops it.

- The pages are the real ones, unpacked from the Pedro tuning and FTC Dashboard libraries in
  the Gradle cache into `%TEMP%\biobuzz-preview` (outside the repo, short path). Build the
  project once first. After a library update, delete that folder so it unpacks the new pages.
- **Everything behind them is pretend.** The tuner page plays a script of our steps; Continue,
  Submit and Stop move to the next screen, but answers change nothing and every number is an
  example. FTC Dashboard loops the step 5 field check: the robot pushed along the red wall from
  the audience corner to the far corner, and the green ring where it should end. Panels shows
  the same thing on its built-in BioBuzz field picture.
- It doesn't run our Java code. When a step in `pedro/procedures/` changes, change its script in
  `preview.py` too.
- Pedro's own tuners (Mecanum, Tests, Pinpoint, Foresight) show in the list but aren't scripted.
- Needs only Python 3, nothing to install.
