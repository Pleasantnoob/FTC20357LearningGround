# Try the setup page without the robot

```powershell
python tools/preview/preview.py
```

Then open http://127.0.0.1:10158 (use `127.0.0.1`, not `localhost`). Ctrl+C in the terminal stops it.

To see what happens when the robot hits something:

```powershell
python tools/preview/preview.py --crash
```

- The page is the real one, straight from `TeamCode/src/main/assets/pedro/index.html`. Edit it and
  reload.
- **Everything behind it is pretend.** The numbers are made up, and your answers change nothing.
- It doesn't run our Java. When a step in `pedro/procedures/` changes, change it in `preview.py` too.
- FTC Dashboard is at http://127.0.0.1:8080/dash and gets the same pretend numbers (build the
  project once first, its page comes from the library).
- Needs only Python 3, nothing to install.
