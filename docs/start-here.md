# Start here

New to AURORA? Start with the simulated cup transfer. You can run it without a robot, camera, wearable or Orin.

## First run

1. Open the project folder containing `Setup.bat`. Run **Setup.bat** once with internet access. On macOS or Linux use **Setup.command**. Allow setup to finish checking models and building firmware. It leaves the boards untouched.
2. Open **Start.bat** or **Start.command**. After setup this works offline. If startup fails, check the [setup notes](../scripts/README.md) before changing packages.
3. Choose **Robot → Show demos → Simulator demos → Cup transfer (V11)**. From the front, the arm reaches for marker **2** on the right, carries the cup to **3** on the left, releases it and returns. Allow about 76 simulated seconds. **Space** pauses, **R** restarts and **Q** exits.
4. Check **Activity** and `outputs/v11/cup/result.json`. Look for `"passed": true` and `"released": true`. Review a failure in [V11 offline checks](mug-pickup.md#v11-offline-checks). The next GUI run can replace these files. Use the [local validation command](validation.md) to keep separate runs.

## Pick the next task

| Goal | Start with | What to check |
| --- | --- | --- |
| Understand the code | [System map](architecture.md#system-map) | Trace one input through its owner to its output. |
| Rehearse the controls offline | **Robot → Practise bench controls → Manual homing…** | The preview uses simulated angles and leaves the taught limits alone. |
| Record a person | [Workflow](workflow-guide.md) and [cup protocol](cup-transfer-protocol.md) | Check calibration, the trial manifest and missing data before analysis. |
| Compare algorithms | [Local validation](validation.md) | Keep synthetic, simulated and measured results separate. |
| Work on the arm | [Bench checklist](bench-checklist.md) | Identify the installed boards, firmware, physical marks and limits with the lab lead. |
| Continue the project | [Open work](open-work.md) | Pick an unresolved question and the measurement that would answer it. |

## Keep the next session reproducible

- Keep the entire recording folder together, including timestamps and metadata. Work on a derived copy. Follow the lab's storage rules for participant data and video.
- `outputs/` is local and ignored by Git. Back up the runs you need before moving to another PC. A fresh checkout contains the [inherited data](../data/README.md) and models only.
- Keep `.aurora/` private to the workstation. It may contain SSH credentials, saved poses and installation-specific limits. A copied profile cannot establish where an arm is physically positioned.
- Before handing over, record the revision, environment, successful commands and any failures. Use [troubleshooting](troubleshooting-guide.md) for connection or replay problems.
